#!/usr/bin/env python3
"""Прошивка через загрузчик ПЗУ чипа N32L403 по UART (запасной путь, когда нет SWD).

Загрузчик ПЗУ запускается, если при сбросе на выводе 31 (BOOT0, цепь синего светодиода)
высокий уровень. Работает через USART1: PA9 — TX, PA10 — RX, начинает на 9600 бод. По RS485
платы с ним не связаться: направлением трансивера он не управляет. Нужен USB-UART на 3,3 В,
подключённый к выводам чипа в обход трансивера (doc/bringup.md, «Загрузчик ПЗУ»).

Протокол — doc/N32L40x_BOOT_Interface_Guide_EN_V2.0.pdf. Кадр запроса:
    AA 55 | CMD_H CMD_L | LEN (2, младший первым) | Par (4) | DAT (LEN) | XOR всех байтов
ответа:
    AA 55 | CMD_H CMD_L | LEN (2) | DAT (LEN) | CR1 CR2 | XOR;  A0 00 — успех, B0 xx — отказ.

    rom_flash.py -p /dev/ttyUSB1 info          # версия загрузчика, идентификаторы, байты опций
    rom_flash.py -p /dev/ttyUSB1 flash FILE.hex  # стереть страницы под образ, записать, сверить
    rom_flash.py -p /dev/ttyUSB1 reset         # перезапуск (с BOOT0 = 1 — снова в загрузчик)

Страницы данных (калибровка и параметры, с 0x0801E000) программа не трогает: стирает только
страницы, занятые образом.

Через RS485 платы (трансивер SP485E, выводы 2 и 3 — RE и DE — соединены и идут на PD15, которым
загрузчик ПЗУ не управляет) есть два способа:
    --dir swclk   направление переключает программатор CMSIS-DAP: его вывод (swclk, swdio или
                  nrst) припаивается к RE/DE; ноль — чип слушает, единица — отвечает. Начало
                  ответа при переключении может потеряться, конец с кодом итога читается.
    --blind       RE/DE притянут к земле: чип слышит, ответить не может. Команды идут без
                  ответов, каждая порция пишется со всеми видами CRC32 по очереди; итог виден
                  только по тому, запустилась ли прошивка.
RE/DE трогать только когда чип в загрузчике ПЗУ: под прошивкой эту линию держит сам чип.
"""
import argparse
import pathlib
import struct
import sys
import time
import zlib

import serial

FLASH_BASE = 0x08000000
PAGE_SIZE = 0x800
DATA_BASE = 0x0801E000  # страницы калибровки и параметров — не трогать
BLOCK = 128             # наибольшая порция данных в одной команде
ALIGN = 16              # адрес и длина порции кратны 16
CRC_MIN = 0x800         # CMD_DATA_CRC_CHECK: не меньше 2 КБ

CMD_SET_BR, CMD_GET_INF, CMD_ERASE, CMD_DWNLD, CMD_CRC, CMD_OPT, CMD_RESET = 0x01, 0x10, 0x30, 0x31, 0x32, 0x40, 0x50

STATUS = {
    (0xA0, 0x00): "успех",
    (0xB0, 0x00): "отказ (формат команды или время вышло)",
    (0xB0, 0x20): "ключ не принят",
    (0xB0, 0x21): "исчерпаны попытки ключа",
    (0xB0, 0x30): "страница закрыта защитой чтения (RDP)",
    (0xB0, 0x31): "страница закрыта защитой записи (WRP)",
    (0xB0, 0x32): "адрес закрыт разделом",
    (0xB0, 0x33): "диапазон пересекает границу разделов",
    (0xB0, 0x34): "адрес за пределами flash",
    (0xB0, 0x35): "адрес не кратен 16",
    (0xB0, 0x36): "длина не кратна 16",
    (0xB0, 0x37): "стирание или запись flash не удались",
    (0xB0, 0x38): "контрольная сумма не сошлась",
    (0xB0, 0x3F): "не обновилась служебная запись",
    (0xBB, 0xCC): "нет такой команды",
}


class BootError(Exception):
    def __init__(self, text, status=None):
        super().__init__(text)
        self.status = status


def crc_mpeg2(data: bytes) -> int:
    """CRC-32 как у аппаратного блока чипа: полином 0x04C11DB7, старший бит первым, без
    отражения и без завершающей инверсии."""
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b << 24
        for _ in range(8):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def crc_words(data: bytes) -> int:
    """То же, но словами по 32 бита, как считает аппаратный блок из памяти чипа."""
    swapped = b"".join(data[i:i + 4][::-1] for i in range(0, len(data), 4))
    return crc_mpeg2(swapped)


# В описании протокола вид CRC32 не назван — подбирается на первой порции.
CRC_KINDS = [("zlib", lambda d: zlib.crc32(d) & 0xFFFFFFFF), ("MPEG-2 побайтно", crc_mpeg2),
             ("MPEG-2 словами", crc_words)]


def xor(data: bytes) -> int:
    x = 0
    for b in data:
        x ^= b
    return x


class Rom:
    def __init__(self, port: str, parity: str = "N", verbose: bool = False, direction=None, blind: bool = False):
        self.ser = serial.Serial(port, 9600, parity=parity, timeout=0.5)
        self.verbose = verbose
        self.direction = direction  # функция(bool): True — трансивер платы на передачу
        self.blind = blind

    def cmd(self, cmd_h: int, cmd_l: int = 0, par: bytes = bytes(4), dat: bytes = b"", timeout: float = 1.0,
            rlen: int = 0, wait: float = 0.1) -> bytes:
        """Команда и ответ. Возвращает данные ответа, при отказе бросает BootError.
        rlen — ожидаемая длина данных ответа, wait — пауза после команды в режиме без ответов."""
        frame = bytes((0xAA, 0x55, cmd_h, cmd_l)) + struct.pack("<H", len(dat)) + par + dat
        frame += bytes((xor(frame),))
        if self.direction:
            self.direction(False)
        self.ser.reset_input_buffer()
        t_end = time.monotonic() + len(frame) * (11 if self.ser.parity != "N" else 10) / self.ser.baudrate
        self.ser.write(frame)
        self.ser.flush()
        if self.verbose:
            print(f"  > {frame[:24].hex(' ')}{' …' if len(frame) > 24 else ''}", file=sys.stderr)
        if self.blind or self.direction:  # дождаться, пока последний байт уйдёт в линию
            time.sleep(max(t_end - time.monotonic(), 0) + 0.002)
        if self.blind:
            time.sleep(wait)
            return b""
        if self.direction:
            self.direction(True)
            resp = self.read_tail(bytes((0xAA, 0x55, cmd_h, cmd_l)), rlen, timeout)
        else:
            resp = self.read_frame(cmd_h, timeout)
        if self.verbose:
            print(f"  < {resp[:40].hex(' ')}{' …' if len(resp) > 40 else ''}", file=sys.stderr)
        st = (resp[-3], resp[-2])
        if st != (0xA0, 0x00):
            raise BootError(f"команда {cmd_h:#04x}: {STATUS.get(st, 'неизвестный код')} "
                            f"({st[0]:02X} {st[1]:02X})", st)
        return resp[6:-3]

    def read_tail(self, head: bytes, rlen: int, timeout: float) -> bytes:
        """Ответ, у которого начало могло потеряться при переключении направления, а перед ним
        мог появиться лишний байт. Заголовок известен заранее, поэтому кадр восстанавливается по
        хвосту и проверяется по XOR; потерять можно не больше шести байтов заголовка."""
        t_end = time.monotonic() + timeout
        buf, t_last = b"", None
        while time.monotonic() < t_end:
            self.ser.timeout = 0.02
            d = self.ser.read(256)
            if d:
                buf += d
                t_last = time.monotonic()
            elif t_last and time.monotonic() - t_last > 0.15:  # кадр кончился
                break
        if not buf:
            raise BootError("нет ответа")
        for n in dict.fromkeys((rlen, 0)):  # при отказе данных в ответе может не быть
            full = head + struct.pack("<H", n)
            total = 6 + n + 3
            if len(buf) > total + 2:  # хвост длинного ответа не принимать за короткий
                continue
            for k in range(min(len(buf), total), 2, -1):
                if total - k > 6:
                    break
                cand = full[:total - k] + buf[-k:]
                if cand[:6] == full and xor(cand[:-1]) == cand[-1]:
                    return cand
        raise BootError(f"ответ не разобран: {buf.hex(' ')}")

    def read_frame(self, cmd_h: int, timeout: float) -> bytes:
        t_end = time.monotonic() + timeout
        buf = b""

        def need(n):
            nonlocal buf
            while len(buf) < n:
                left = t_end - time.monotonic()
                if left <= 0:
                    raise BootError("нет ответа" if not buf else f"ответ оборван: {buf.hex(' ')}")
                self.ser.timeout = min(left, 0.5)
                buf += self.ser.read(n - len(buf))

        while True:  # поиск начала кадра: до него возможен мусор
            need(2)
            if buf[0] == 0xAA and buf[1] == 0x55:
                break
            buf = buf[1:]
        need(6)
        n = buf[4] | buf[5] << 8
        if n > 512:
            raise BootError(f"ответ с неправдоподобной длиной: {buf.hex(' ')}")
        need(6 + n + 3)
        if xor(buf[:-1]) != buf[-1]:
            raise BootError(f"не сошёлся XOR ответа: {buf.hex(' ')}")
        if buf[2] != cmd_h:
            raise BootError(f"ответ на другую команду: {buf.hex(' ')}")
        return buf

    # --- команды -------------------------------------------------------------------------
    def info(self) -> bytes:
        return self.cmd(CMD_GET_INF, rlen=51)

    def options(self) -> bytes:
        return self.cmd(CMD_OPT, 0, dat=bytes(20), rlen=20)

    def set_baud(self, baud: int) -> bool:
        """Сменить скорость. Если загрузчик отказал или на новой скорости не ответил —
        вернуться на 9600 и сообщить об этом (False): работать можно и так, только дольше."""
        try:
            self.cmd(CMD_SET_BR, par=struct.pack("<I", baud))
        except BootError as e:
            print(f"скорость {baud} не принята ({e}) — остаюсь на 9600")
            return False
        time.sleep(0.05)
        self.ser.baudrate = baud
        time.sleep(0.05)
        for _ in range(3):
            try:
                self.info()  # проверка связи на новой скорости
                return True
            except BootError:
                pass
        self.ser.baudrate = 9600
        time.sleep(0.3)
        self.info()  # если и тут тишина — исключение уйдёт наверх до всякого стирания
        print(f"на скорости {baud} ответа нет — остаюсь на 9600")
        return False

    def erase(self, page: int, count: int):
        self.cmd(CMD_ERASE, 0, struct.pack("<HH", page, count), bytes(16), timeout=2.0 + 0.2 * count,
                 wait=0.3 + 0.1 * count)

    def write_block(self, addr: int, data: bytes, crc_fn):
        dat = bytes(16) + data + struct.pack("<I", crc_fn(data))
        self.cmd(CMD_DWNLD, 0, struct.pack("<I", addr), dat, timeout=2.0, wait=0.08)

    def check(self, addr: int, data: bytes, crc_fn):
        self.cmd(CMD_CRC, 0, struct.pack("<I", crc_fn(data)), bytes(16) + struct.pack("<II", addr, len(data)),
                 timeout=5.0)

    def reset(self):
        self.cmd(CMD_RESET)


def load_hex(path: pathlib.Path) -> dict[int, int]:
    """Intel HEX → {адрес: байт}."""
    mem, base = {}, 0
    for n, line in enumerate(path.read_text().splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if line[0] != ":":
            sys.exit(f"{path}:{n}: не строка Intel HEX")
        raw = bytes.fromhex(line[1:])
        if sum(raw) & 0xFF or len(raw) != raw[0] + 5:
            sys.exit(f"{path}:{n}: неверная контрольная сумма или длина")
        addr, kind, data = raw[1] << 8 | raw[2], raw[3], raw[4:-1]
        if kind == 0:
            for i, b in enumerate(data):
                mem[base + addr + i] = b
        elif kind == 4:
            base = (data[0] << 8 | data[1]) << 16
        elif kind == 2:
            base = (data[0] << 8 | data[1]) << 4
        elif kind == 1:
            break
    return mem


def segments(mem: dict[int, int]) -> list[tuple[int, bytes]]:
    """Сплошные участки образа, выровненные по 16 байт (дополнение — 0xFF)."""
    blocks = sorted({a & ~(ALIGN - 1) for a in mem})
    out, start, prev = [], None, None
    for b in blocks + [None]:
        if start is not None and b != prev + ALIGN:
            out.append((start, bytes(mem.get(a, 0xFF) for a in range(start, prev + ALIGN))))
            start = None
        if start is None:
            start = b
        prev = b
    return out


DIR_PINS = {"swclk": 0x01, "swdio": 0x02, "nrst": 0x80}


def probe_direction(pin: str, probe: str):
    """Управление направлением трансивера выводом программатора CMSIS-DAP."""
    from pyocd.probe.pydapaccess import DAPAccess
    links = [d for d in DAPAccess.get_connected_devices() if probe.lower() in d.get_unique_id().lower()]
    if not links:
        sys.exit(f"программатор «{probe}» не найден")
    link, mask = links[0], DIR_PINS[pin]
    link.open()
    link.connect(DAPAccess.PORT.SWD)  # включает выходы программатора
    link.pin_access(mask, 0)
    return lambda tx: link.pin_access(mask, mask if tx else 0)


def connect(args) -> Rom:
    """Найти загрузчик: формат байта в описании не назван, пробуем 8N1 и 8E1."""
    if args.blind:
        rom = Rom(args.port, args.parity or "N", args.verbose, blind=True)
        rom.inf = None
        return rom
    direction = probe_direction(args.dir, args.probe) if args.dir else None
    last = None
    for parity in ([args.parity] if args.parity else ["N", "E"]):
        rom = Rom(args.port, parity, args.verbose, direction)
        for _ in range(3):
            try:
                rom.inf = rom.info()
                return rom
            except BootError as e:
                last = e
        rom.ser.close()
    sys.exit(f"загрузчик ПЗУ не отвечает ({last}). Проверьте: BOOT0 (вывод 31) = 3,3 В в момент включения, "
             f"TX адаптера → PA10, RX адаптера ← PA9, общий GND.")


def show_info(rom: Rom):
    d = rom.inf
    if d is None:
        print("режим без ответов: сведения о чипе недоступны")
        return None
    print(f"загрузчик ПЗУ: формат 8{rom.ser.parity}1, индекс чипа {d[0]:#04x}, набор команд {d[1] >> 4}.{d[1] & 15}, "
          f"версия {d[2] >> 4}.{d[2] & 15}")
    if len(d) >= 35:
        print(f"  UCID  {d[3:19].hex(' ')}")
        print(f"  UID   {d[19:31].hex(' ')}")
        print(f"  DBGMCU_IDCODE {d[31:35].hex(' ')}")
    try:
        o = rom.options()
    except BootError as e:
        print(f"  байты опций не прочитаны: {e}")
        return None
    names = ["RDP", "USER", "Data0", "Data1", "WRP0", "WRP1", "WRP2", "WRP3", "RDP2", "резерв"]
    print("  байты опций: " + ", ".join(f"{nm} {o[2 * i]:02X}/{o[2 * i + 1]:02X}" for i, nm in enumerate(names)))
    rdp, rdp2 = o[0], o[16]
    level = "L2 (отладка отключена навсегда)" if rdp2 == 0xCC else "L0 (снята)" if rdp == 0xA5 else "L1"
    print(f"  защита чтения: {level}")
    return o


def cmd_info(args):
    show_info(connect(args))


def cmd_reset(args):
    connect(args).reset()
    print("перезапущен")


def flash_blind(rom: Rom, segs, pages, total):
    """Запись без ответов, на 9600. Вид CRC32 узнать нельзя, поэтому каждая порция уходит три
    раза с разными CRC32: загрузчик примет одну, остальные отвергнет. Весь проход делается
    дважды — на случай потерянной команды; порции, уже записанные, второй раз не лягут."""
    for n in (1, 2):
        rom.info()  # пустая команда: загрузчик входит в ритм обмена
    t0 = time.monotonic()
    for p in pages:
        rom.erase(p, 1)
        rom.erase(p, 1)
    print(f"команды стирания отправлены ({time.monotonic() - t0:.0f} с)")
    for n in (1, 2):
        done, t0 = 0, time.monotonic()
        for addr, data in segs:
            for off in range(0, len(data), BLOCK):
                chunk = data[off:off + BLOCK]
                for _, fn in CRC_KINDS:
                    rom.write_block(addr + off, chunk, fn)
                done += len(chunk)
                print(f"\rпроход {n}: {done * 100 // total:3d} %", end="", flush=True)
        print(f"\rпроход {n}: отправлено {total} Б за {time.monotonic() - t0:.0f} с")
    print("отправлено без подтверждений. Уберите землю с RE/DE и 3,3 В с BOOT0, перезапустите плату "
          "питанием и проверьте ответ по Modbus (servoctl.py status).")


def cmd_flash(args):
    path = pathlib.Path(args.file).expanduser()
    segs = segments(load_hex(path))
    if not segs:
        sys.exit("образ пуст")
    for addr, data in segs:
        if addr < FLASH_BASE or addr + len(data) > DATA_BASE:
            sys.exit(f"участок {addr:#010x}…{addr + len(data):#010x} вне области программы "
                     f"({FLASH_BASE:#010x}…{DATA_BASE:#010x}): страницы данных не трогаю")
    pages = {(a - FLASH_BASE) // PAGE_SIZE for addr, data in segs for a in range(addr, addr + len(data), ALIGN)}
    if args.erase:  # дополнительно стереть страницы, не занятые образом (остатки прежней прошивки)
        first, _, last = args.erase.partition("-")
        extra = range(int(first), int(last or first) + 1)
        if extra.start < 0 or extra.stop > (DATA_BASE - FLASH_BASE) // PAGE_SIZE:
            sys.exit("--erase: страницы данных (с 60-й) не трогаю")
        pages |= set(extra)
    pages = sorted(pages)
    total = sum(len(d) for _, d in segs)
    print(f"образ: {', '.join(f'{a:#010x} + {len(d)} Б' for a, d in segs)}; страниц к стиранию {len(pages)} "
          f"({pages[0]}…{pages[-1]})")

    rom = connect(args)
    show_info(rom)
    if rom.blind:
        return flash_blind(rom, segs, pages, total)
    if args.baud != 9600 and rom.set_baud(args.baud):
        print(f"скорость {args.baud}")

    def erase_pages(pp):
        run = []  # подряд идущие страницы — одной командой, не больше 8 за раз
        for p in pp + [None]:
            if run and (p != run[-1] + 1 or len(run) == 8):
                rom.erase(run[0], len(run))
                run = []
            if p is not None:
                run.append(p)

    t0 = time.monotonic()
    erase_pages(pages)
    print(f"стёрто за {time.monotonic() - t0:.1f} с")

    # Вид CRC32 подбирается на первой порции; после неудачной попытки страница стирается заново.
    addr0, data0 = segs[0]
    first = data0[:BLOCK]
    crc = None
    for name, fn in CRC_KINDS:
        try:
            rom.write_block(addr0, first, fn)
            crc = (name, fn)
            break
        except BootError as e:
            print(f"  CRC32 «{name}» не принят: {e}")
            erase_pages([(addr0 - FLASH_BASE) // PAGE_SIZE])
    if crc is None:
        sys.exit("ни один вид CRC32 не подошёл — flash стёрта, но не записана; плату не выключать, разбираться")
    print(f"вид CRC32: {crc[0]}")

    done, t0 = len(first), time.monotonic()
    for addr, data in segs:
        for off in range(BLOCK if addr == addr0 else 0, len(data), BLOCK):
            chunk = data[off:off + BLOCK]
            for attempt in range(3):
                try:
                    rom.write_block(addr + off, chunk, crc[1])
                    break
                except BootError as e:
                    # Повтор безопасен только при потере запроса: если порция уже записана,
                    # загрузчик откажет, и это видно по коду.
                    if attempt == 2 or e.status is not None:
                        sys.exit(f"\nзапись {addr + off:#010x}: {e}. Flash записана частично — повторите flash.")
            done += len(chunk)
            print(f"\rзапись {done * 100 // total:3d} %", end="", flush=True)
    print(f"\rзаписано {total} Б за {time.monotonic() - t0:.1f} с")

    ok = True
    for addr, data in segs:
        if len(data) < CRC_MIN:
            print(f"  {addr:#010x}: участок короче 2 КБ, сверка загрузчиком невозможна")
            continue
        for name, fn in [crc] + [k for k in CRC_KINDS if k[0] != crc[0]]:
            try:
                rom.check(addr, data, fn)
                print(f"  {addr:#010x} + {len(data)} Б: сверка сошлась (CRC32 «{name}»)")
                break
            except BootError as e:
                err = e
        else:
            ok = False
            print(f"  {addr:#010x} + {len(data)} Б: СВЕРКА НЕ СОШЛАСЬ: {err}")
    if not ok:
        sys.exit("сверка не сошлась — прошивку не запускать, повторить flash")
    print("готово. Снимите 3,3 В с BOOT0 и перезапустите плату питанием.")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-p", "--port", required=True)
    ap.add_argument("--parity", choices="NE", help="формат байта; по умолчанию пробуются оба")
    ap.add_argument("-v", "--verbose", action="store_true", help="печатать кадры")
    ap.add_argument("--dir", choices=sorted(DIR_PINS), help="вывод программатора, припаянный к RE/DE трансивера")
    ap.add_argument("--probe", default="geehy", help="часть номера программатора для --dir")
    ap.add_argument("--blind", action="store_true", help="без ответов: RE/DE трансивера на земле")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info", help="версия загрузчика и байты опций (ничего не меняет)").set_defaults(fn=cmd_info)
    f = sub.add_parser("flash", help="стереть страницы под образ, записать и сверить")
    f.add_argument("file", help="образ Intel HEX (xr_servo_42d_full.hex)")
    f.add_argument("--erase", metavar="A-B", help="стереть ещё и страницы с A по B (по 2 КБ, с нуля)")
    f.add_argument("-b", "--baud", type=int, default=115200, help="скорость после согласования (9600 — не менять)")
    f.set_defaults(fn=cmd_flash)
    sub.add_parser("reset", help="перезапуск чипа").set_defaults(fn=cmd_reset)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
