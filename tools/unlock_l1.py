#!/usr/bin/env python3
"""Снятие защиты чтения L1 у N32L403 на плате с заводской прошивкой MKS (по SWD, Geehy CMSIS-DAP).

Нужен провод nRST программатора (к C35). Заводская прошивка сразу отдаёт выводы SWD кнопкам,
а под сбросом шина памяти у этого чипа стоит (доступ к памяти отвечает WAIT). Поэтому чип
ловится так: под сбросом включается отладочный узел, сброс отпускается, и в первые же
обращения ядро останавливается (DHCSR) — заводская прошивка успевает пройти несколько сотен
команд, выводы SWD ещё свободны.

Защита снимается кодом в ОЗУ (unlock_l1.S, порядок FLASH_EraseOB из SDK Nations 2.3.0):
стирание байтов опций и запись RDP = 0xA5. Те же записи в контроллер flash прямо из
отладчика вешают его: BUSY не снимается, пока не снять питание (15.12.2026). После сброса
чип загружает новые опции и сам стирает всю основную flash. **Заводская прошивка теряется,
сохранить её при L1 нечем**: отладчик flash не читает.

    tools/unlock_l1.py          — прочитать защиту; если L1 — снять
    tools/unlock_l1.py --check  — только прочитать (чип сбрасывается и работает дальше)
    tools/unlock_l1.py --halt   — поймать и оставить ядро стоять (запись — tools/flash.sh)

Дальше — FREQ=200000 sh tools/flash.sh target. Подробно — doc/bringup.md, «Плата с заводской
прошивкой».
"""
import argparse
import struct
import sys
import time

from pyocd.core.session import Session
from pyocd.probe.aggregator import DebugProbeAggregator
from pyocd.probe.debug_probe import DebugProbe

FL = 0x40022000
FL_OB = FL + 0x1C
OPT = 0x1FFFF800
DHCSR, DCRSR, DCRDR, DEMCR = 0xE000EDF0, 0xE000EDF4, 0xE000EDF8, 0xE000EDFC
CODE_AT = 0x20000100
# Машинный код tools/unlock_l1.S (arm-none-eabi-as -mcpu=cortex-m4 -mthumb, -Ttext=0x20000100).
CODE = bytes.fromhex(
    "72b615481549164a41604260816082607c23c360036943f02003036143f04003"
    "0361c468e407fcd1c468a0467c23c360036923f06003036143f010030361094d"
    "094e2e60c468e407fcd1c468a146036923f01003036100be0020024023016745"
    "ab89efcd00f8ff1fa500ffff"
)


class Swd:
    def __init__(self, probe_id: str, freq: int):
        found = DebugProbeAggregator.get_all_connected_probes(unique_id=probe_id)
        if not found:
            sys.exit("программатор %s не найден" % probe_id)
        self.p = found[0]
        # Geehy теряет порядок ответов на пачках команд (см. pyocd.yaml)
        self.p.session = Session(self.p, options={"cmsis_dap.limit_packets": True})
        self.p.open()
        self.pins = self.p._link._protocol.set_swj_pins  # DAP_SWJ_Pins: бит 7 — nRESET
        self.p.connect(DebugProbe.Protocol.SWD)
        self.p.set_clock(freq)

    def close(self):
        try:
            self.p.disconnect()
        except Exception:
            pass
        self.p.close()

    def rd(self, a: int) -> int:
        self.p.write_ap(0x04, a)
        return self.p.read_ap(0x0C)

    def wr(self, a: int, v: int) -> None:
        self.p.write_ap(0x04, a)
        self.p.write_ap(0x0C, v)
        self.p.read_dp(0x4)

    def catch(self) -> None:
        """Сброс проводом nRST и останов ядра сразу после него."""
        p = self.p
        self.pins(0x00, 0x80)
        time.sleep(0.1)
        p.swj_sequence(51, 0xFFFFFFFFFFFFFF)
        p.swj_sequence(16, 0xE79E)
        p.swj_sequence(51, 0xFFFFFFFFFFFFFF)
        p.swj_sequence(8, 0)
        try:
            dpidr = p.read_dp(0x0)
        except Exception:
            dpidr = None
        if dpidr != 0x2BA01477:
            self.pins(0x80, 0x80)
            sys.exit("чип не отвечает под сбросом: питание платы, провода SWCLK/SWDIO (не перепутаны ли), nRST")
        p.write_dp(0x0, 0x1E)            # ABORT: сбросить ошибки
        p.write_dp(0x4, 0x50000000)      # включить отладочный узел и систему
        p.read_dp(0x4)
        self.pins(0x80, 0x80)            # отпустить сброс — и сразу остановить ядро
        p.write_dp(0x8, 0)
        p.read_dp(0x4)
        p.write_ap(0x00, 0x23000052)     # CSW: слова, автоинкремента нет
        self.wr(DHCSR, 0xA05F0003)
        self.wr(DEMCR, 0x01000001)
        if not self.rd(DHCSR) & (1 << 17):
            sys.exit("ядро не остановилось")

    def reg(self, n: int, v: int | None = None) -> int:
        if v is not None:
            self.wr(DCRDR, v)
        self.wr(DCRSR, n | (0x10000 if v is not None else 0))
        while not self.rd(DHCSR) & (1 << 16):
            pass
        return self.rd(DCRDR) if v is None else v


def state(s: Swd) -> str:
    ob = s.rd(FL_OB)
    level = "L2" if ob & 0x80000000 else "L1" if ob & 2 else "L0"
    return "%s (FLASH_OB %08x, опции %08x)" % (level, ob, s.rd(OPT))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="только прочитать уровень защиты")
    ap.add_argument("--halt", action="store_true",
                    help="поймать чип и оставить ядро остановленным (для записи pyocd с connect_mode=attach)")
    ap.add_argument("-u", "--probe", default="geehy")
    ap.add_argument("-f", "--freq", type=int, default=200000)
    a = ap.parse_args()
    s = Swd(a.probe, a.freq)
    try:
        s.catch()
        st = state(s)
        print("защита:", st)
        if a.halt:
            print("ядро остановлено после сброса nRST")
            return
        if a.check or not st.startswith("L1"):
            if st.startswith("L2"):
                print("L2 необратим: отладочный интерфейс закрыт навсегда")
            if not st.startswith("L1"):  # при L1 чтение flash даёт отказ шины
                print("начало flash: %08x %08x" % (s.rd(0x08000000), s.rd(0x08000004)))
            s.wr(DEMCR, 0)
            s.wr(DHCSR, 0xA05F0000)  # чип только что сброшен по-настоящему — пусть работает
            return
        code = CODE + b"\0" * (-len(CODE) % 4)
        for i in range(0, len(code), 4):
            s.wr(CODE_AT + i, struct.unpack_from("<I", code, i)[0])
        if any(s.rd(CODE_AT + i) != struct.unpack_from("<I", code, i)[0] for i in range(0, len(code), 4)):
            sys.exit("код в ОЗУ не записался")
        s.reg(13, 0x20004000)
        s.reg(15, CODE_AT)
        s.reg(16, 0x01000000)
        s.wr(DHCSR, 0xA05F0009)  # пуск с замаскированными прерываниями
        t0 = time.time()
        while not s.rd(DHCSR) & (1 << 17):
            if time.time() - t0 > 30:
                sys.exit("код в ОЗУ не закончил за 30 с: снимите и подайте питание")
        r8, r9 = s.reg(8), s.reg(9)
        print("стирание опций: STS %08x, запись RDP: STS %08x" % (r8, r9))
        if (r8 | r9) & 0x5C:
            sys.exit("контроллер flash сообщил об ошибке")
        s.catch()  # новые опции загружаются при сбросе; чип стирает flash
        time.sleep(0.3)
        print("после сброса:", state(s), ", flash %08x" % s.rd(0x08000000))
    finally:
        s.close()


if __name__ == "__main__":
    main()
