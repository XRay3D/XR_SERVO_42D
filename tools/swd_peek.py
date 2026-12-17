#!/usr/bin/env python3
"""Снимок состояния прошивки по SWD без остановки ядра (для запуска на плате, пока нет RS485).

Адреса переменных берутся из xr_servo_42d.elf отладчиком gdb, память читается через pyOCD.
Нужна сборка с включённым SWD (target-swd) или сервисный режим.

    ~/tools/servo42d-venv/bin/python tools/swd_peek.py            # один снимок
    ~/tools/servo42d-venv/bin/python tools/swd_peek.py -n 10      # десять снимков через 0,5 с
    ~/tools/servo42d-venv/bin/python tools/swd_peek.py g_ctl.obs.w:f   # свои выражения
    ~/tools/servo42d-venv/bin/python tools/swd_peek.py --cmd calibrate # команда, как по Modbus
    ~/tools/servo42d-venv/bin/python tools/swd_peek.py --set Bright 3  # параметр, как по Modbus (3 — 40 %)

Ядро не останавливается. Останавливать его отладчиком при включённом моторе нельзя: ШИМ
замрёт в случайном состоянии и на обмотке останется постоянное напряжение.
"""
import argparse
import json
import os
import pathlib
import re
import struct
import subprocess
import sys
import time

from pyocd.core.helpers import ConnectHelper

HOME = pathlib.Path.home()
PACK = HOME / "tools/n32l40x/pack/Nationstech.N32L40x_DFP.1.4.0.pack"
# Программатор платы — часть уникального номера (pyocd list); нужен, когда подключён ещё один.
PROBE = os.environ.get("PROBE", "geehy")
STATES = ["INIT", "OFF", "RUN", "OPEN", "CAL", "FAULT"]
FAULTS = ["overcurrent", "overvoltage", "undervoltage", "no magnet", "encoder comm", "following error",
          "overtemperature", "ADC offset", "overrun", "watchdog", "bus lost", "line alarm"]

# выражение C++ : формат (f — float, B/H/I — беззнаковые 8/16/32 бита, b/h/i — со знаком)
DEFAULT = [
    "g_ctl.state:B", "g_ctl.faults:I", "g_ctl.ticks:I", "g_ctl.calibrated:B",
    "g_ctl.vbus:f", "g_ctl.i.a:f", "g_ctl.i.b:f", "g_ctl.off_a:f", "g_ctl.off_b:f",
    "g_ctl.enc_raw:H", "g_ctl.enc_errors:I", "g_ctl.step_delta:i", "g_ctl.obs.w:f",
    "board::g_fast.adc_vbus:H", "board::g_fast.count:I", "app::g_status.temp_c:f", "app::g_status.enabled:B",
]
SIZE = {"f": 4, "I": 4, "i": 4, "H": 2, "h": 2, "B": 1, "b": 1}
MAP = json.loads((pathlib.Path(__file__).parent / "regmap.json").read_text(encoding="utf-8"))
COMMANDS = MAP["commands"]
ERRORS = {0: "принято", 2: "нет такого адреса", 3: "значение вне диапазона", 4: "ошибка исполнения", 6: "занято"}


def write_holding(t, elf, addr, value, what):
    """Запись регистра хранения через почтовый ящик отладчика (src/main.cpp, только target-swd)."""
    a_req, a_res = resolve(elf, ["g_swd_req", "g_swd_result"])
    t.write_memory(a_res, 0, 8)
    t.write_memory(a_req, 0x80000000 | (addr << 16) | (value & 0xFFFF), 32)
    for _ in range(50):
        time.sleep(0.01)
        res = t.read_memory(a_res, 8)
        if res:
            print(f"{what}: {ERRORS.get(res - 1, res - 1)}")
            return
    print(f"{what}: прошивка не ответила")


def find_param(name):
    for p in MAP["params"]:
        if p["name"].lower() == name.lower():
            return p
    sys.exit(f"нет параметра «{name}»; есть: " + ", ".join(p["name"] for p in MAP["params"]))


def resolve(elf, exprs):
    cmd = ["gdb-multiarch", "-q", "-batch", str(elf)]
    for e in exprs:
        cmd += ["-ex", f"print/x (unsigned long)&{e}"]
    out = subprocess.run(cmd, capture_output=True, text=True).stdout
    addrs = [int(m, 16) for m in re.findall(r"^\$\d+ = (0x[0-9a-f]+)", out, re.M)]
    if len(addrs) != len(exprs):
        sys.exit("gdb не нашёл часть переменных:\n" + out)
    return addrs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("items", nargs="*", help="выражение:формат, например g_ctl.vbus:f")
    ap.add_argument("--elf", default=HOME / "build/servo42d-fw/target-swd/xr_servo_42d.elf")
    ap.add_argument("-n", type=int, default=1, help="число снимков")
    ap.add_argument("-t", type=float, default=0.5, help="пауза между снимками, с")
    ap.add_argument("--cmd", help="перед снимком дать команду: " + ", ".join(COMMANDS))
    ap.add_argument("--set", nargs=2, action="append", metavar=("ПАРАМЕТР", "ЗНАЧЕНИЕ"), default=[],
                    help="записать параметр (в ОЗУ; во flash — --cmd save), значение — как в регистре Modbus")
    args = ap.parse_args()

    items = [i.rsplit(":", 1) for i in (args.items or DEFAULT)]
    addrs = resolve(args.elf, [e for e, _ in items])

    with ConnectHelper.session_with_chosen_probe(
            unique_id=PROBE, target_override="n32l403kb", pack=str(PACK), connect_mode="attach",
            frequency=1000000) as s:
        t = s.target
        for name, value in args.set:
            p = find_param(name)
            write_holding(t, args.elf, p["addr"], int(value, 0), f"{p['name']} = {value}")
        if args.cmd:
            code = COMMANDS[args.cmd] if args.cmd in COMMANDS else int(args.cmd, 0)
            write_holding(t, args.elf, MAP["holding"]["cmd"], code, f"команда {args.cmd}")
        for k in range(args.n):
            if k:
                time.sleep(args.t)
                print()
            for (expr, fmt), addr in zip(items, addrs):
                raw = bytes(t.read_memory_block8(addr, SIZE[fmt]))
                val = struct.unpack("<" + fmt, raw)[0]
                text = f"{val:.4g}" if fmt == "f" else str(val)
                if expr == "g_ctl.state" and val < len(STATES):
                    text += f" ({STATES[val]})"
                if expr == "g_ctl.faults":
                    text += " (" + (", ".join(n for b, n in enumerate(FAULTS) if val >> b & 1) or "нет") + ")"
                print(f"{expr:28s} {text}")


if __name__ == "__main__":
    main()
