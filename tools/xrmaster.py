#!/usr/bin/env python3
"""Испытательный мастер XRbus на мосту GD32F303 (master/): команды по USB, замеры, запись хода.

Мост виден как виртуальный COM-порт (USB 28e9:018a), порт находится сам; иначе -p /dev/ttyACMx.
Нужен pyserial (есть в ~/tools/servo42d-venv).

    xrmaster.py info
    xrmaster.py cfg 1 1000 2000000        # 1 ось, цикл 1000 мкс, 2 Мбит/с (при остановленном цикле)
    xrmaster.py run
    xrmaster.py watch                     # статистика раз в секунду (Ctrl-C — выход)
    xrmaster.py get 1 "MB baud"           # параметр узла 1 через почтовый ящик
    xrmaster.py set 1 "Vel BW" 150
    xrmaster.py ri 1 bus_clk              # входной регистр
    xrmaster.py cmd 1 save
    xrmaster.py ena 1                     # включить узел 1
    xrmaster.py move 1 1 10 60 --wait          # 1 оборот, 10 об/с, 60 об/с²
    xrmaster.py mon 1 -t 3 -o run.csv     # отсчёты каждый цикл, 3 с
    xrmaster.py sig pulse                 # импульс 15 мкс на общей линии J3.3
    xrmaster.py sig at 200 10             # импульс через 200 мкс от начала цикла, каждый 10-й цикл
    xrmaster.py sig hold 5                # линия в «0» 5 мс — авария для всех
    xrmaster.py tp 1                      # защёлка узла 1: номер, положение, время от начала кадра
    xrmaster.py ports                     # какой /dev/ttyACM* — команды, какой — RS485
    servoctl.py -p bridge -b 2000000 -a 2 status   # второй порт моста — адаптер RS485, пока цикл стоит
    xrmaster.py raw "pos" "stat"

Положения — в оборотах вала привода (Steps/rev в сборке «шина» не действует), в кадрах —
1/2²⁰ оборота. Для станка: мм = обороты × шаг винта (мм/об).
"""
import argparse
import json
import pathlib
import sys
import time

import serial
import serial.tools.list_ports

MAP = json.loads((pathlib.Path(__file__).parent / "regmap.json").read_text(encoding="utf-8"))
VID, PID = 0x28E9, 0x018A
MBX_ERRORS = {1: "нет такой функции", 2: "нет такого адреса", 3: "значение вне диапазона",
              4: "ошибка исполнения", 6: "занято"}
STATUS_BITS = ["OP", "FAULT", "IN_POS", "MBX", "MBX_ERR", "ALIGN", "EN", "TP"]
UNITS = 1 << 20  # единиц положения в обороте (doc/xrbus.md)


def bridge_ports() -> dict[str, str]:
    """Порты моста: «cmd» — команды (интерфейс «XRbus master»), «rs485» — прозрачный RS485."""
    out = {}
    for p in serial.tools.list_ports.comports():
        if p.vid != VID or p.pid != PID:
            continue
        name = (p.interface or "").lower()
        loc = p.location or ""
        if "rs485" in name or loc.endswith(".2"):
            out["rs485"] = p.device
        elif "master" in name or loc.endswith(".0") or not loc:
            out["cmd"] = p.device
    return out


def find_port() -> str:
    port = bridge_ports().get("cmd")
    if port is None:
        sys.exit("мост не найден (USB %04x:%04x); укажите -p" % (VID, PID))
    return port


class Master:
    def __init__(self, port: str):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = b""

    def line(self, timeout: float) -> str | None:
        end = time.monotonic() + timeout
        while True:
            if b"\n" in self.buf:
                ln, self.buf = self.buf.split(b"\n", 1)
                return ln.decode(errors="replace").rstrip("\r")
            if time.monotonic() > end:
                return None
            self.buf += self.ser.read(self.ser.in_waiting or 1)

    def send(self, cmd: str) -> None:
        self.ser.write((cmd + "\n").encode())

    def cmd(self, cmd: str, until=("OK", "ERR"), timeout: float = 1.0) -> list[str]:
        """Команда; строки ответа до строки, начинающейся с одного из until (включительно)."""
        self.send(cmd)
        out = []
        while True:
            ln = self.line(timeout)
            if ln is None:
                raise TimeoutError("нет ответа на «%s»" % cmd)
            if ln.startswith("M "):
                continue
            out.append(ln)
            if ln.startswith(until):
                return out

    def ok(self, cmd: str) -> None:
        r = self.cmd(cmd)
        if not r[-1].startswith("OK"):
            sys.exit("%s: %s" % (cmd, r[-1]))

    def info(self) -> dict:
        r = self.cmd("info", until=("INFO",))[-1]
        return {k: v for k, v in (f.split("=") for f in r.split()[1:])}

    def stat(self) -> list[str]:
        n = int(self.info()["n"])
        r = self.cmd("stat", until=("STAT",))
        for _ in range(n):
            ln = self.line(1.0)
            if ln is not None:
                r.append(ln)
        return r

    def mbx(self, cmd: str) -> int:
        r = self.cmd(cmd, until=("MBX", "ERR"), timeout=3.0)[-1]
        f = r.split()
        if f[0] == "ERR":
            sys.exit("%s: %s (цикл запущен? узел в кадре?)" % (cmd, r))
        if f[3] == "ERR":
            code = int(f[4])
            sys.exit("%s: ошибка узла %d — %s" % (cmd, code, MBX_ERRORS.get(code, "?")))
        if f[3] == "TIMEOUT":
            sys.exit("%s: узел не ответил" % cmd)
        return int(f[4])


def find_param(name: str) -> dict:
    key = name.replace(" ", "").replace("_", "").lower()
    for p in MAP["params"]:
        if p["name"].replace(" ", "").replace("_", "").lower() == key or str(p["addr"]) == name:
            return p
    sys.exit("нет параметра «%s»" % name)


def fmt_param(p: dict, raw: int) -> str:
    if p["opts"]:
        return p["opts"][raw] if raw < len(p["opts"]) else str(raw)
    if p["min"] < 0 and raw >= 0x8000:
        raw -= 0x10000
    return ("%.*f" % (p["dec"], raw / 10 ** p["dec"])) + (" " + p["unit"] if p["unit"] else "")


def status_str(st: int) -> str:
    return ",".join(n for b, n in enumerate(STATUS_BITS) if st >> b & 1) or "-"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", help="порт моста (по умолчанию — найти по USB)")
    sub = ap.add_subparsers(dest="op", required=True)
    sub.add_parser("info")
    c = sub.add_parser("cfg", help="осей в кадре, цикл (мкс), скорость линии")
    c.add_argument("n", type=int)
    c.add_argument("period_us", type=int)
    c.add_argument("baud", type=int, nargs="?")
    sub.add_parser("run")
    sub.add_parser("stop")
    sub.add_parser("stat")
    sub.add_parser("pos")
    w = sub.add_parser("watch", help="статистика раз в период")
    w.add_argument("--every", type=float, default=1.0)
    e = sub.add_parser("ena", help="маска включения: бит k — узел k+1")
    e.add_argument("mask", type=lambda s: int(s, 0))
    for name in ("get", "set"):
        g = sub.add_parser(name)
        g.add_argument("node", type=int)
        g.add_argument("name")
        if name == "set":
            g.add_argument("value")
    r = sub.add_parser("ri", help="входной регистр по имени или адресу")
    r.add_argument("node", type=int)
    r.add_argument("name")
    k = sub.add_parser("cmd", help="команда узлу: " + ", ".join(MAP["commands"]))
    k.add_argument("node", type=int)
    k.add_argument("name", choices=list(MAP["commands"]))
    m = sub.add_parser("move", help="ход: обороты, скорость об/с, ускорение об/с²")
    m.add_argument("node", type=int)
    m.add_argument("revs", type=float)
    m.add_argument("vel", type=float)
    m.add_argument("acc", type=float)
    m.add_argument("--wait", action="store_true", help="ждать конца хода")
    j = sub.add_parser("jog", help="постоянная скорость об/с (0 — стоп), ускорение об/с²")
    j.add_argument("node", type=int)
    j.add_argument("vel", type=float)
    j.add_argument("acc", type=float)
    o = sub.add_parser("mon", help="записать отсчёты (задание, положение, состояние) в CSV")
    o.add_argument("div", type=int, help="каждые div циклов")
    o.add_argument("-t", "--time", type=float, default=2.0)
    o.add_argument("-o", "--out", default="-")
    q = sub.add_parser("sig", help="общая линия J3.3: pulse | at <мкс> [N] | hold <мс> | off | probe 0|1; "
                                   "без слов — уровень и счётчики")
    q.add_argument("words", nargs="*")
    t = sub.add_parser("tp", help="защёлка узла по общей линии: номер, положение (об), время от начала кадра")
    t.add_argument("node", type=int)
    sub.add_parser("ports", help="порты моста: команды и прозрачный RS485")
    x = sub.add_parser("raw", help="строки команд как есть")
    x.add_argument("lines", nargs="+")
    args = ap.parse_args()

    if args.op == "ports":
        ps = bridge_ports()
        print("команды : %s" % ps.get("cmd", "нет"))
        print("RS485   : %s  (servoctl.py -p bridge … или -p %s; работает, пока цикл стоит)"
              % (ps.get("rs485", "нет"), ps.get("rs485", "?")))
        return
    mst = Master(args.port or find_port())
    op = args.op
    if op == "info":
        print(mst.cmd("info", until=("INFO",))[-1])
    elif op == "cfg":
        mst.ok("cfg %d %d%s" % (args.n, args.period_us, " %d" % args.baud if args.baud else ""))
    elif op in ("run", "stop"):
        mst.ok(op)
    elif op == "stat":
        print("\n".join(mst.stat()))
    elif op == "pos":
        n = int(mst.info()["n"])
        mst.send("pos")
        for _ in range(n):
            print(mst.line(1.0))
    elif op == "watch":
        mst.stat()
        try:
            while True:
                time.sleep(args.every)
                print(time.strftime("%H:%M:%S"), "\n".join(mst.stat()), flush=True)
        except KeyboardInterrupt:
            pass
    elif op == "ena":
        mst.ok("ena %d" % args.mask)
    elif op == "get":
        p = find_param(args.name)
        print(fmt_param(p, mst.mbx("rd %d %d" % (args.node, p["addr"]))))
    elif op == "set":
        p = find_param(args.name)
        low = [o.lower() for o in p["opts"]]
        if args.value.lower() in low:  # вариант по имени («2000000» у MB baud — имя, не номер)
            raw = low.index(args.value.lower())
        elif p["opts"] and not args.value.isdigit():
            sys.exit("варианты: " + ", ".join(p["opts"]))
        else:
            raw = round(float(args.value) * 10 ** p["dec"]) & 0xFFFF
        if p["name"] == "MB baud":
            # Узел переходит на новую скорость сразу: подтверждение может не дойти.
            r = mst.cmd("wr %d %d %d" % (args.node, p["addr"], raw), until=("MBX", "ERR"), timeout=3.0)[-1]
            print(r)
            print("узел — на %s бит/с; мост: xrmaster.py stop; xrmaster.py cfg <n> <период> %s; xrmaster.py run"
                  % (p["opts"][raw], p["opts"][raw]))
            return
        mst.mbx("wr %d %d %d" % (args.node, p["addr"], raw))
        print("%s = %s (не забудьте: cmd %d save)" % (p["name"], fmt_param(p, mst.mbx("rd %d %d" % (args.node, p["addr"]))),
                                                      args.node))
    elif op == "ri":
        addr = next((i["addr"] for i in MAP["inputs"] if i["name"] == args.name), None)
        if addr is None:
            addr = int(args.name, 0)
        print(mst.mbx("ri %d %d" % (args.node, addr)))
    elif op == "sig":
        if args.words:
            mst.ok("sig " + " ".join(args.words))
        else:
            print(mst.cmd("sig", until=("SIG", "ERR"))[-1])
    elif op == "tp":
        reg = {i["name"]: i["addr"] for i in MAP["inputs"]}
        count = mst.mbx("ri %d %d" % (args.node, reg["tp_count"]))  # запоминает защёлку, гасит TP
        hi = mst.mbx("ri %d %d" % (args.node, reg["tp_pos_hi"]))
        lo = mst.mbx("ri %d %d" % (args.node, reg["tp_pos_lo"]))
        tm = mst.mbx("ri %d %d" % (args.node, reg["tp_time"]))
        pos = (hi << 16 | lo) - ((1 << 32) if hi & 0x8000 else 0)
        print("TP %d: защёлка %d, положение %.6f об (%d), %.1f мкс от начала кадра"
              % (args.node, count, pos / UNITS, pos, tm / 10))
    elif op == "cmd":
        mst.mbx("wr %d %d %d" % (args.node, MAP["holding"]["cmd"], MAP["commands"][args.name]))
        print("отправлено")
    elif op == "move":
        mst.ok("move %d %g %g %g" % (args.node, args.revs, args.vel, args.acc))
        if args.wait:
            n = int(mst.info()["n"])
            while True:
                time.sleep(0.05)
                mst.send("pos")
                lines = [mst.line(1.0) for _ in range(n)]
                ln = next(x for x in lines if x and x.startswith("N%d " % args.node))
                if ln.endswith(" v=0.00000"):
                    print(ln)
                    break
    elif op == "jog":
        mst.ok("jog %d %g %g" % (args.node, args.vel, args.acc))
    elif op == "mon":
        info = mst.info()
        period = int(info["period"].rstrip("us")) * 1e-6
        mst.ok("mon %d" % args.div)
        out = sys.stdout if args.out == "-" else open(args.out, "w", encoding="utf-8")
        n = int(info["n"])
        out.write("t," + ",".join("tgt%d,pos%d,diff%d,st%d" % (k, k, k, k) for k in range(1, n + 1)) + "\n")
        end = time.monotonic() + args.time
        c0 = None
        count = 0
        while time.monotonic() < end:
            ln = mst.line(0.2)
            if not ln or not ln.startswith("M "):
                continue
            f = ln.split()
            cyc = int(f[1])
            c0 = cyc if c0 is None else c0
            row = ["%.6f" % ((cyc - c0) * period)]
            for k in range(n):
                tgt, pos, st = int(f[2 + 3 * k]), int(f[3 + 3 * k]), int(f[4 + 3 * k], 16)
                row += ["%.6f" % (tgt / UNITS), "%.6f" % (pos / UNITS), "%.6f" % ((pos - tgt) / UNITS), status_str(st)]
            out.write(",".join(row) + "\n")
            count += 1
        mst.ok("mon 0")
        if out is not sys.stdout:
            out.close()
            print("отсчётов: %d → %s" % (count, args.out))
    elif op == "raw":
        for ln in args.lines:
            mst.send(ln)
            while (r := mst.line(0.3)) is not None:
                print(r)


if __name__ == "__main__":
    main()
