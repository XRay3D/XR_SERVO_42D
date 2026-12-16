#!/usr/bin/env python3
"""Поймать плату с обычной сборкой (target) по SWD в первые 3 с после подачи питания.

В обычной сборке выводы SWD (PA13/PA14) через 3 с после включения отдаются кнопкам NEXT и
MENU. Если к концу этого окна отладчик подключён (в DHCSR стоит C_DEBUGEN), прошивка
оставляет SWD включённым до выключения питания (src/hal/gpio.cpp, end_swd_window). Скрипт
непрерывно стучится в отладочный порт чипа, при ответе ставит C_DEBUGEN, не останавливая
ядро, и держит связь, пока окно не кончится. После этого с платой работают как со сборкой
target-swd: swd_peek.py, POWER_CYCLE=1 tools/flash.sh (так и делает POWER_CYCLE=catch
tools/flash.sh).

Обмен — прямо командами отладочного порта, без сеанса pyOCD: сеанс открывается около секунды,
а неудачная попытка занимает столько же, так что в окно попадало две-три попытки, и
12.12.2026 плата дважды не поймалась. Здесь попытка — несколько миллисекунд.

Пока плата работает с выводами, отданными кнопкам, попытки видны ей как нажатия NEXT и MENU
(меню на экране перелистывается) — это безвредно: ENTER на этих выводах нет.

    ~/tools/servo42d-venv/bin/python tools/swd_catch.py   # затем снять и подать питание платы
"""
import argparse
import logging
import os
import sys
import time

from pyocd.core.session import Session
from pyocd.probe.aggregator import DebugProbeAggregator
from pyocd.probe.debug_probe import DebugProbe

PROBE = os.environ.get("PROBE", "geehy")
DHCSR = 0xE000EDF0
DBGKEY = 0xA05F0000
C_DEBUGEN = 1 << 0
WINDOW_S = 3.0  # SWD_WINDOW_MS в src/hal/gpio.cpp

# Регистры отладочного порта (DP) и порта доступа к памяти (AP 0).
DP_IDR, DP_CTRL_STAT, DP_SELECT = 0x0, 0x4, 0x8
AP_CSW, AP_TAR, AP_DRW = 0x00, 0x04, 0x0C
PWR_REQ, PWR_ACK = 0x50000000, 0xA0000000
CSW_WORD = 0x23000052  # 32 бита, без автоувеличения адреса


def reset_probe():
    """Программатор Geehy после переподключения разъёма или сбоя обмена перестаёт отвечать
    (pyOCD: «expected DAP_SWJ_SEQUENCE»), и тогда все попытки проваливаются, не дойдя до чипа.
    Лечится сбросом по USB; делаем его заранее, пока плату ещё не включили."""
    try:
        import usb.core
        dev = usb.core.find(idVendor=0x314B, idProduct=0x0101)
        if dev is None:
            return
        dev.reset()
        time.sleep(4.0)  # пока определится заново
    except Exception as e:  # нет pyusb или прав — работаем как есть
        print(f"сброс программатора по USB не удался: {e}", file=sys.stderr)


def open_probe():
    probes = DebugProbeAggregator.get_all_connected_probes(unique_id=PROBE)
    if not probes:
        sys.exit(f"программатор «{PROBE}» не найден")
    p = probes[0]
    # Сеанс нужен пробнику только как источник настроек: чип через него не открывается.
    Session(p, auto_open=False, target_override="cortex_m")
    p.open()
    p.connect(DebugProbe.Protocol.SWD)
    p.set_clock(1_000_000)
    return p


def knock(p):
    """Одна попытка: вернуть идентификатор отладочного порта или бросить исключение."""
    p.swj_sequence(51, 0x0007FFFFFFFFFFFF)  # сброс линии
    p.swj_sequence(16, 0xE79E)              # JTAG → SWD
    p.swj_sequence(51, 0x0007FFFFFFFFFFFF)
    p.swj_sequence(8, 0x00)
    return p.read_dp(DP_IDR)


def mem_write(p, addr, value):
    p.write_ap(AP_TAR, addr)
    p.write_ap(AP_DRW, value)
    p.flush()


def mem_read(p, addr):
    p.write_ap(AP_TAR, addr)
    return p.read_ap(AP_DRW)


def enable_debug(p):
    """Включить питание отладки и поставить C_DEBUGEN (без C_HALT: ядро не останавливается)."""
    p.write_dp(0x0, 0x1E)  # ABORT: снять липкие ошибки прошлых попыток
    p.write_dp(DP_SELECT, 0)
    p.write_dp(DP_CTRL_STAT, PWR_REQ)
    t = time.monotonic()
    while p.read_dp(DP_CTRL_STAT) & PWR_ACK != PWR_ACK:
        if time.monotonic() - t > 0.2:
            raise RuntimeError("питание отладки не включилось")
    p.write_ap(AP_CSW, CSW_WORD)
    mem_write(p, DHCSR, DBGKEY | C_DEBUGEN)
    return mem_read(p, DHCSR)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-t", "--timeout", type=float, default=120, help="сколько ждать подачи питания, с")
    args = ap.parse_args()
    logging.disable(logging.CRITICAL)  # неудачные попытки pyOCD сыплет в лог сотнями

    reset_probe()
    p = open_probe()
    print(f"жду плату {args.timeout:.0f} с: снимите и подайте питание", file=sys.stderr, flush=True)
    t_start = time.monotonic()
    t_end   = t_start + args.timeout
    tries, last, t_fail, seen = 0, "", None, False
    try:
        while time.monotonic() < t_end:
            tries += 1
            try:
                idr = knock(p)
                if t_fail is None:
                    # Плата ещё не выключалась и отвечает (сервисный режим): ждём, пока
                    # пропадёт связь.
                    if not seen:
                        print("чип отвечает — жду, пока снимут питание", file=sys.stderr, flush=True)
                        seen = True
                    time.sleep(0.05)
                    continue
                t0 = time.monotonic()
                dhcsr = enable_debug(p)
                print(f"ответил через {t0 - t_fail:.3f} с после последней неудачной попытки "
                      f"(DPIDR {idr:08x}, DHCSR {dhcsr:08x}); держу связь {WINDOW_S + 1:.0f} с",
                      file=sys.stderr, flush=True)
                # Держим отладку включённой, пока прошивка не проверит её в конце окна.
                while time.monotonic() - t0 < WINDOW_S + 1.0:
                    mem_write(p, DHCSR, DBGKEY | C_DEBUGEN)
                    time.sleep(0.05)
                dhcsr = mem_read(p, DHCSR)  # SWD ещё жив — значит, прошивка его оставила
                print(f"поймана: DHCSR {dhcsr:08x}. SWD останется до выключения питания, кнопки "
                      f"NEXT и MENU до тех пор не работают.", file=sys.stderr, flush=True)
                return 0
            except Exception as e:  # нет питания, нет ответа, вывод уже отдан кнопке
                msg = f"{type(e).__name__}: {str(e)[:90]}"
                if t_fail is None:
                    print("связи с чипом нет — жду подачи питания", file=sys.stderr, flush=True)
                if msg != last:  # вид отказа сменился: видно, чип молчит или обрыв на полпути
                    print(f"  {time.monotonic() - t_start:7.2f} с, попытка {tries}: {msg}",
                          file=sys.stderr, flush=True)
                last, t_fail = msg, time.monotonic()
                time.sleep(0.005)
    finally:
        try:
            p.disconnect()
            p.close()
        except Exception:
            pass
    print(f"не поймана за {args.timeout:.0f} с ({tries} попыток; последняя ошибка: {last})", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
