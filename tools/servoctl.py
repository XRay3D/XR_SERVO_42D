#!/usr/bin/env python3
"""Клиент Modbus RTU для прошивки XR_SERVO_42D: состояние, параметры, команды, осциллограф.

Запуск (нужен pyserial; он есть в ~/tools/servo42d-venv):
    servoctl.py -p /dev/ttyUSB0 status
    servoctl.py -p /dev/ttyUSB0 params
    servoctl.py -p /dev/ttyUSB0 get "Vel BW"
    servoctl.py -p /dev/ttyUSB0 set "Vel BW" 150
    servoctl.py -p /dev/ttyUSB0 cmd tune
    servoctl.py -p /dev/ttyUSB0 scope iq iq_ref pos_err vel --trig test --decim 5 -o run.csv
    servoctl.py -p /dev/ttyUSB0 flash ~/build/servo42d-fw/target/xr_servo_42d.bin

Имена параметров, команд и сигналов берутся из regmap.json (строится программой gen_map).
"""
import argparse
import json
import pathlib
import struct
import sys
import time
import zlib

import serial

MAP = json.loads((pathlib.Path(__file__).parent / "regmap.json").read_text(encoding="utf-8"))
STATES = ["INIT", "OFF", "RUN", "OPEN", "CAL", "FAULT"]
FAULTS = ["overcurrent", "overvoltage", "undervoltage", "encoder: no magnet", "encoder: comm", "following error",
          "overtemperature", "ADC offset", "overrun", "watchdog", "bus lost", "line alarm"]
STATUS_BITS = ["enabled", "drive_on", "fault", "in_pos", "calibrated", "i2t_limit", "dirty", "reboot_needed",
               "service", "test", "busy", "bus"]
EXCEPTIONS = {1: "нет такой функции", 2: "нет такого адреса", 3: "значение вне диапазона",
              4: "ошибка исполнения", 6: "занято"}
SIGNED = {"pos_err", "speed", "iq", "id", "iq_ref", "temp", "bus_clk"}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class ModbusError(Exception):
    pass


class Bus:
    def __init__(self, port: str, baud: int, addr: int, parity: str):
        self.addr = addr
        if port == "bridge":  # прозрачный порт RS485 моста XRbus (master/src/pass.hpp)
            from serial.tools import list_ports  # не «import serial.tools…»: имя serial стало бы локальным
            ps = [p for p in list_ports.comports() if p.vid == 0x28E9 and p.pid == 0x018A and
                  ("rs485" in (p.interface or "").lower() or (p.location or "").endswith(".2"))]
            if not ps:
                sys.exit("порт RS485 моста не найден (xrmaster.py ports)")
            port = ps[0].device
        self.ser = serial.Serial(port, baud, parity=parity, timeout=0.3)

    def _xfer(self, pdu: bytes, resp_len: int) -> bytes:
        frame = bytes([self.addr]) + pdu
        frame += struct.pack("<H", crc16(frame))
        self.ser.reset_input_buffer()
        self.ser.write(frame)
        head = self.ser.read(3)
        # Перед ответом бывает мусор (линия, пока её никто не держит, читается как «0»: байт 0x80,
        # 0xC0, 0x00… до включения передатчика привода): ответ начинается с адреса и кода запроса.
        for _ in range(8):
            if len(head) < 3 or (head[0] == self.addr and head[1] & 0x7F == pdu[0]):
                break
            head = head[1:] + self.ser.read(1)
        if len(head) < 3:
            raise ModbusError("нет ответа")
        if head[1] & 0x80:
            rest = self.ser.read(2)
            raise ModbusError("исключение %d: %s" % (head[2], EXCEPTIONS.get(head[2], "?")))
        rest = self.ser.read(resp_len - 3)
        resp = head + rest
        if len(resp) != resp_len or crc16(resp[:-2]) != struct.unpack("<H", resp[-2:])[0]:
            raise ModbusError("искажённый ответ: " + resp.hex())
        return resp[1:-2]

    def _read(self, fn: int, addr: int, count: int) -> list[int]:
        out = []
        while count:
            n = min(count, 120)
            r = self._xfer(struct.pack(">BHH", fn, addr, n), 5 + 2 * n)
            out += list(struct.unpack(">%dH" % n, r[2:]))
            addr += n
            count -= n
        return out

    def holding(self, addr: int, count: int = 1) -> list[int]:
        return self._read(3, addr, count)

    def inputs(self, addr: int, count: int = 1) -> list[int]:
        return self._read(4, addr, count)

    def write(self, addr: int, value: int) -> None:
        self._xfer(struct.pack(">BHH", 6, addr, value & 0xFFFF), 8)

    def write_regs(self, addr: int, regs: list[int]) -> None:
        pdu = struct.pack(">BHHB", 0x10, addr, len(regs), 2 * len(regs)) + struct.pack(">%dH" % len(regs), *regs)
        self._xfer(pdu, 8)


def s16(v: int) -> int:
    return v - 0x10000 if v & 0x8000 else v


def find_param(name: str) -> dict:
    key = name.replace(" ", "").replace("_", "").lower()
    for p in MAP["params"]:
        if p["name"].replace(" ", "").replace("_", "").lower() == key or str(p["addr"]) == name:
            return p
    sys.exit("нет параметра «%s» (список: servoctl.py params)" % name)


def fmt_param(p: dict, raw: int) -> str:
    if p["opts"]:
        return p["opts"][raw] if raw < len(p["opts"]) else str(raw)
    return ("%.*f" % (p["dec"], raw / 10 ** p["dec"])) + (" " + p["unit"] if p["unit"] else "")


def cmd_status(bus: Bus, _args) -> None:
    v = dict(zip((i["name"] for i in MAP["inputs"]), bus.inputs(0, len(MAP["inputs"]))))
    pos = struct.unpack(">i", struct.pack(">HH", v["pos_hi"], v["pos_lo"]))[0]
    cmd = struct.unpack(">i", struct.pack(">HH", v["cmd_hi"], v["cmd_lo"]))[0]
    st = v["state"]
    print("состояние : %s   [%s]" % (STATES[st] if st < len(STATES) else st,
                                     ", ".join(n for b, n in enumerate(STATUS_BITS) if v["status"] >> b & 1)))
    if v["faults"]:
        print("аварии    : " + ", ".join(n for b, n in enumerate(FAULTS) if v["faults"] >> b & 1))
    unit = "1/4096 об" if v["status"] >> STATUS_BITS.index("bus") & 1 else "шагов"  # сборка «шина»
    print("положение : %d %s (задано %d), ошибка %.2f°" % (pos, unit, cmd, s16(v["pos_err"]) * 0.01))
    print("скорость  : %.1f об/мин" % (s16(v["speed"]) * 0.1))
    print("токи      : iq %d мА (задание %d), id %d мА" % (s16(v["iq"]), s16(v["iq_ref"]), s16(v["id"])))
    print("питание   : %.2f В;  кристалл %.1f °C;  контур %.1f %% периода;  I²t %d %%" %
          (v["vbus"] * 0.01, s16(v["temp"]) * 0.1, v["cpu_load"] * 0.1, v["i2t"]))
    print("энкодер   : код %d, угол %.3f°, сбоев %d" % (v["enc_raw"], v["angle"] * 360 / 65536, v["enc_errors"]))
    print("калибровка: этап %d, %d %%, ошибка %d; нелинейность %.2f°, разброс %.2f°, гистерезис %.2f°" %
          (v["cal_stage"], v["cal_progress"], v["cal_error"], v["cal_nonlin"] * 0.01, v["cal_resid"] * 0.01,
           v["cal_hyst"] * 0.01))
    print("Tune      : %s, ускорение на ампер %d" % (["не выполнялась", "идёт", "готово", "ошибка"][v["tune_state"] & 3],
                                                    v["tune_result"]))
    print("прошивка  : %#06x, работает %d с" % (v["fw_version"], v["uptime"]))


def cmd_params(bus: Bus, _args) -> None:
    vals = bus.holding(0, len(MAP["params"]))
    group = None
    for p, raw in zip(MAP["params"], vals):
        if p["group"] != group:
            group = p["group"]
            print("[%s]" % group)
        mark = "" if raw == p["def"] else "   (по умолчанию %s)" % fmt_param(p, p["def"])
        print("  %-11s %s%s" % (p["name"], fmt_param(p, raw), mark))


def cmd_get(bus: Bus, args) -> None:
    p = find_param(args.name)
    print(fmt_param(p, bus.holding(p["addr"])[0]))


def cmd_set(bus: Bus, args) -> None:
    p = find_param(args.name)
    if p["opts"] and args.value.lower() in [o.lower() for o in p["opts"]]:
        raw = [o.lower() for o in p["opts"]].index(args.value.lower())  # «MB baud 2000000» — вариант, не номер
    elif p["opts"] and not args.value.lstrip("-").replace(".", "").isdigit():
        low = [o.lower() for o in p["opts"]]
        if args.value.lower() not in low:
            sys.exit("варианты: " + ", ".join(p["opts"]))
        raw = low.index(args.value.lower())
    else:
        raw = round(float(args.value) * 10 ** p["dec"])
    bus.write(p["addr"], raw)
    print("%s = %s (не забудьте: cmd save)" % (p["name"], fmt_param(p, bus.holding(p["addr"])[0])))


def cmd_cmd(bus: Bus, args) -> None:
    if args.name not in MAP["commands"]:
        sys.exit("команды: " + ", ".join(MAP["commands"]))
    bus.write(MAP["holding"]["cmd"], MAP["commands"][args.name])
    if args.name in ("save", "defaults", "calibrate", "erase_cal"):
        t0 = time.time()
        while time.time() - t0 < 120:
            time.sleep(0.3)
            r = bus.holding(MAP["holding"]["cmd"])[0]
            if r != 1:
                print("готово" if r == 0 else "ОШИБКА (см. status)")
                return
            if args.name == "calibrate":
                print("  %d %%" % bus.inputs(next(i["addr"] for i in MAP["inputs"] if i["name"] == "cal_progress"))[0],
                      end="\r", flush=True)
        print("не дождались конца")
    else:
        print("принято")


def cmd_scope(bus: Bus, args) -> None:
    h = MAP["holding"]
    sig = [MAP["signals"][s] for s in args.signals]
    if len(sig) > MAP["scope_channels"]:
        sys.exit("каналов не больше %d" % MAP["scope_channels"])
    bus.write(h["scope_ctl"], 0)
    for k in range(MAP["scope_channels"]):
        bus.write(h["scope_ch"] + k, sig[k] if k < len(sig) else 0)
    bus.write(h["scope_decim"], args.decim)
    bus.write(h["scope_trig"], {"now": 0, "test": 1, "step": 2}[args.trig])
    bus.write(h["scope_ctl"], 1)
    print("взведён, жду запись…", file=sys.stderr)
    idx = {i["name"]: i["addr"] for i in MAP["inputs"]}
    t0 = time.time()
    while bus.inputs(idx["scope_state"])[0] != 3:
        if time.time() - t0 > args.timeout:
            sys.exit("запись не закончилась за %g с" % args.timeout)
        time.sleep(0.1)
    count, nch = bus.inputs(idx["scope_count"], 2)
    data = [s16(x) for x in bus.inputs(MAP["scope_data"], count)]
    out = open(args.output, "w", encoding="utf-8") if args.output else sys.stdout
    print("n," + ",".join(args.signals), file=out)
    for n in range(count // nch):
        print("%d," % n + ",".join(str(x) for x in data[n * nch:(n + 1) * nch]), file=out)
    print("строк: %d" % (count // nch), file=sys.stderr)


def fw_version(bus: Bus) -> int:
    return bus.inputs(next(i["addr"] for i in MAP["inputs"] if i["name"] == "fw_version"))[0]


def is_boot(ver: int) -> bool:
    return ver & 0xF000 == 0xB000


def boot_cmd(bus: Bus, regs: list[int], tries: int = 3, timeout: float = 0.3) -> None:
    """Команда загрузчику с повтором: команды повторяемы (запись того же куска проходит)."""
    bus.ser.timeout = timeout
    try:
        for k in range(tries):
            try:
                bus.write_regs(MAP["boot"]["reg"], regs)
                return
            except ModbusError as e:
                if "исключение" in str(e) or k == tries - 1:
                    raise
    finally:
        bus.ser.timeout = 0.3


def hi_lo(v: int) -> list[int]:
    return [v >> 16 & 0xFFFF, v & 0xFFFF]


def cmd_flash(bus: Bus, args) -> None:
    B = MAP["boot"]
    img = pathlib.Path(args.file).read_bytes()
    img += b"\xff" * (-len(img) % 4)
    sp, pc = struct.unpack("<II", img[:8])
    if len(img) > B["app_max"] or not (0x20000400 <= sp <= 0x20008000 and pc & 1 and
                                       B["app_base"] < pc < B["app_base"] + B["app_max"]):
        sys.exit("это не образ прошивки для адреса %#010x (нужен xr_servo_42d.bin сборки с загрузчиком)" % B["app_base"])

    # В загрузчик: командой из прошивки либо, если она не отвечает, — включением питания.
    try:
        ver = fw_version(bus)
    except ModbusError:
        ver = None
    if ver is None:
        # Загрузчик после включения ждёт команду HOLD несколько сотен миллисекунд.
        print("прошивка не отвечает: выключите и включите питание привода (жду 60 с)…", file=sys.stderr)
        bus.ser.timeout = 0.05
        t0 = time.time()
        while time.time() - t0 < 60:
            try:
                bus.write_regs(B["reg"], [B["hold"]])
                break
            except ModbusError:
                pass
        bus.ser.timeout = 0.3
        try:
            ver = fw_version(bus)
        except ModbusError:
            sys.exit("загрузчик не ответил")
    if not is_boot(ver):
        print("прошивка %#06x: перехожу в загрузчик" % ver, file=sys.stderr)
        bus.write(MAP["holding"]["cmd"], MAP["commands"]["bootloader"])
        t0 = time.time()
        while time.time() - t0 < 5:
            time.sleep(0.2)
            try:
                ver = fw_version(bus)
            except ModbusError:
                continue
            if is_boot(ver):
                break
        else:
            sys.exit("загрузчик не ответил (мотор вращается? команда принимается только при стоящем вале)")
    print("загрузчик %#06x: пишу %d байт" % (ver, len(img)), file=sys.stderr)

    boot_cmd(bus, [B["erase"]] + hi_lo(len(img)))
    step = B["write_max"]
    for off in range(0, len(img), step):
        chunk = img[off:off + step]
        boot_cmd(bus, [B["write"]] + hi_lo(off) + list(struct.unpack(">%dH" % (len(chunk) // 2), chunk)))
        print("  %3d %%" % ((off + len(chunk)) * 100 // len(img)), end="\r", file=sys.stderr, flush=True)
    print(file=sys.stderr)
    try:
        boot_cmd(bus, [B["finish"]] + hi_lo(len(img)) + hi_lo(zlib.crc32(img)), timeout=3.0)
        boot_cmd(bus, [B["run"]])
    except ModbusError as e:
        # Ответ потерялся, а повтор принял уже запущенный образ: так бывает, когда старый
        # загрузчик сбросил сторожевой таймер в проверке CRC (0,2 с) и после сброса запустил
        # записанное. Образ в порядке, если отвечает прошивка; иначе — ошибка записи.
        try:
            ver = fw_version(bus)
        except ModbusError:
            raise e
        if is_boot(ver):
            raise
        print("ответ загрузчика потерялся (%s), но прошивка уже работает; "
              "проверьте аварию watchdog (cmd clear_fault)" % e, file=sys.stderr)
    t0 = time.time()
    while time.time() - t0 < 5:
        time.sleep(0.3)
        try:
            ver = fw_version(bus)
        except ModbusError:
            continue
        if not is_boot(ver):
            print("готово: работает прошивка %#06x" % ver)
            return
    sys.exit("образ записан, но прошивка не ответила")


def main() -> None:
    ap = argparse.ArgumentParser(description="Клиент Modbus RTU для прошивки XR_SERVO_42D")
    ap.add_argument("-p", "--port", required=True, help="последовательный порт адаптера RS485; bridge — порт RS485 моста XRbus")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-a", "--addr", type=int, default=1, help="адрес устройства")
    ap.add_argument("--parity", choices="NEO", default="N")
    sub = ap.add_subparsers(dest="action", required=True)
    sub.add_parser("status", help="состояние привода").set_defaults(fn=cmd_status)
    sub.add_parser("params", help="все параметры").set_defaults(fn=cmd_params)
    g = sub.add_parser("get", help="прочитать параметр")
    g.add_argument("name")
    g.set_defaults(fn=cmd_get)
    s = sub.add_parser("set", help="записать параметр (в ОЗУ; во flash — cmd save)")
    s.add_argument("name")
    s.add_argument("value")
    s.set_defaults(fn=cmd_set)
    c = sub.add_parser("cmd", help="команда: " + ", ".join(MAP["commands"]))
    c.add_argument("name")
    c.set_defaults(fn=cmd_cmd)
    o = sub.add_parser("scope", help="записать осциллограмму в CSV; сигналы: " + ", ".join(MAP["signals"]))
    o.add_argument("signals", nargs="+", choices=list(MAP["signals"]), metavar="signal")
    o.add_argument("--trig", choices=["now", "test", "step"], default="now")
    o.add_argument("--decim", type=int, default=1, help="писать каждый N-й период ШИМ")
    o.add_argument("--timeout", type=float, default=30.0)
    o.add_argument("-o", "--output")
    o.set_defaults(fn=cmd_scope)
    f = sub.add_parser("flash", help="обновить прошивку по RS485 (файл xr_servo_42d.bin)")
    f.add_argument("file")
    f.set_defaults(fn=cmd_flash)
    args = ap.parse_args()
    try:
        args.fn(Bus(args.port, args.baud, args.addr, args.parity), args)
    except ModbusError as e:
        sys.exit("Modbus: %s" % e)


if __name__ == "__main__":
    main()
