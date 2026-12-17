#!/bin/sh
# Собрать и прошить через CMSIS-DAP (pyOCD с паком Nations).
#   tools/flash.sh          — сборка target-swd: SWD остаётся включённым, кнопки MENU и NEXT не работают
#   tools/flash.sh target   — обычная сборка: все кнопки работают, SWD — только первые 3 с после включения
#   IMAGE=bus tools/flash.sh target — сборка «шина» (xr_servo_42d_bus, XRbus вместо STEP/DIR)
#   POWER_CYCLE=1 tools/flash.sh — без провода nRST: записать и оставить ядро остановленным;
#                             новая прошивка запустится после выключения и включения питания
#   POWER_CYCLE=catch tools/flash.sh — то же, когда на плате обычная сборка (target): скрипт ждёт,
#                             пока снимут и подадут питание, ловит плату по SWD в первые 3 с
#                             (tools/swd_catch.py) и после этого пишет, как POWER_CYCLE=1
#                             (ждёт CATCH_TIMEOUT секунд, по умолчанию 120)
#
# Про сброс. Прошивать можно только после настоящего сброса чипа — линией nRST программатора
# (на плате провод паяется к C35). Внутренние сбросы на этой плате не действуют, а без провода
# «аппаратный» сброс программатора Geehy перезапускает одно ядро: тактирование, таймеры и кэш
# инструкций остаются как были. Тогда ШИМ продолжает держать последние напряжения, а после
# записи ядро берёт из кэша куски старой прошивки вплоть до вектора сброса, и новая не
# запускается (так было 11 и 12.12.2026, см. doc/bringup.md). Поэтому скрипт до и после записи
# проверяет, что сброс настоящий: сразу после него ФАПЧ и кэш инструкций должны быть выключены.
set -eu
PRESET=${1:-target-swd}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PYOCD=${PYOCD:-$HOME/tools/servo42d-venv/bin/pyocd}
PACK=${PACK:-$HOME/tools/n32l40x/pack/Nationstech.N32L40x_DFP.1.4.0.pack}
# Полный образ: загрузчик (0x08000000) и прошивка (0x08002000).
case "${IMAGE:-stepdir}" in
stepdir) HEX=$HOME/build/servo42d-fw/$PRESET/xr_servo_42d_full.hex ;;
bus) HEX=$HOME/build/servo42d-fw/$PRESET/xr_servo_42d_bus_full.hex ;;
*) echo "IMAGE: stepdir или bus" >&2; exit 1 ;;
esac
# Программатор платы: часть его уникального номера (pyocd list). Без него, когда подключён
# ещё один программатор (например, ST-LINK отладочной платы), pyOCD спросит, какой брать.
PROBE=${PROBE:-geehy}
# Частота SWD, Гц. На длинных или навесных проводах запись обрывается с «No ACK» — тогда
# снизить: FREQ=200000 tools/flash.sh target.
FREQ=${FREQ:-1000000}

cd "$ROOT"
[ -d "$HOME/build/servo42d-fw/$PRESET" ] || cmake --preset "$PRESET"
cmake --build --preset "$PRESET"

run() { "$PYOCD" "$@" -u "$PROBE" --pack "$PACK" -t n32l403kb -f "$FREQ" -O reset_type=hardware -O connect_mode=under-reset; }

# Подключение с удержанием nRST и остановкой на векторе сброса. Ответ: 0 — сброс настоящий
# (RCC_CTRL: ФАПЧ выключена, FLASH_AC: кэш инструкций выключен), 1 — перезапустилось только
# ядро, 2 — связи нет. При отключении от чипа ядро продолжает работу с вектора сброса.
fresh_reset() {
    out=$(run commander -c "reset -h hardware" -c "read32 0x40021000 4" -c "read32 0x40022000 4" \
        2>/dev/null) || return 2
    rcc=$(printf '%s\n' "$out" | sed -n 's/^40021000: *\([0-9a-f]\{8\}\).*/\1/p')
    fac=$(printf '%s\n' "$out" | sed -n 's/^40022000: *\([0-9a-f]\{8\}\).*/\1/p')
    [ -n "$rcc" ] && [ -n "$fac" ] || return 2
    [ $(( 0x$rcc & 0x01000000 )) -eq 0 ] && [ $(( 0x$fac & 0x80 )) -eq 0 ]
}

# Без провода nRST. Сбросить чип нечем, поэтому ядро останавливается (программатор при этом
# перезапускает его, периферия работает дальше), flash пишется, и ядро остаётся стоять до
# выключения питания: запускать его нельзя, в кэше инструкций старая прошивка. ШИМ всё это
# время держит последние напряжения, поэтому сначала проверяется, что на обмотках почти ноль:
# заполнения двух плеч каждой обмотки (TIM3, CCDAT1..4) различаются меньше чем на 1/64
# периода (0,4 В при 24 В; отключённый откалиброванный привод держит нулевой ток, и
# заполнения гуляют на 2–4 отсчёта). Нужен включённый SWD.
if [ -n "${POWER_CYCLE:-}" ]; then
    if [ "$POWER_CYCLE" = catch ]; then
        "$(dirname "$PYOCD")/python" "$ROOT/tools/swd_catch.py" -t "${CATCH_TIMEOUT:-120}" || exit 1
    fi
    cc=$("$PYOCD" commander -u "$PROBE" --pack "$PACK" -t n32l403kb -f "$FREQ" -O connect_mode=attach \
        -c "read32 0x4000042c 4" -c "read32 0x40000434 16" 2>/dev/null |
        sed -n -e 's/^4000042c: *\([0-9a-f]\{8\}\).*/\1/p' -e 's/^40000434: *\([0-9a-f ]\{35\}\).*/\1/p' |
        tr '\n' ' ')
    set -- $cc
    [ $# -eq 5 ] || { echo "нет связи с чипом по SWD" >&2; exit 1; }
    lim=$(( 0x$1 / 64 )); da=$(( 0x$2 - 0x$3 )); db=$(( 0x$4 - 0x$5 ))
    if [ "${da#-}" -gt "$lim" ] || [ "${db#-}" -gt "$lim" ]; then
        echo "на обмотках напряжение (мотор включён): отключите привод и повторите" >&2
        exit 1
    fi
    "$PYOCD" flash --no-reset -u "$PROBE" --pack "$PACK" -t n32l403kb -f "$FREQ" -O reset_type=hardware \
        -O connect_mode=halt -O resume_on_disconnect=false "$HEX"
    echo "записано, ядро остановлено. Снимите и подайте питание — запустится новая прошивка." >&2
    exit 0
fi

rc=0
fresh_reset || rc=$?
if [ "$rc" -eq 2 ]; then
    # pyOCD под сбросом к плате с рабочей прошивкой (заводской или нашей) часто не успевает:
    # шина памяти под сбросом стоит, а сразу после сброса прошивка отдаёт выводы SWD кнопкам.
    # unlock_l1.py ловит чип в момент отпускания nRST и оставляет ядро стоять; после записи —
    # снова настоящий сброс проводом nRST, и прошивка запускается (15.12.2026).
    PY="$(dirname "$PYOCD")/python"
    if "$PY" "$ROOT/tools/unlock_l1.py" --halt -u "$PROBE" -f "$FREQ"; then
        "$PYOCD" flash --no-reset -u "$PROBE" --pack "$PACK" -t n32l403kb -f "$FREQ" \
            -O connect_mode=attach -O resume_on_disconnect=false "$HEX"
        "$PY" "$ROOT/tools/unlock_l1.py" --check -u "$PROBE" -f "$FREQ"
        echo "прошито, сброс линией nRST прошёл" >&2
        exit 0
    fi
    echo "нет связи с чипом: проверьте программатор, питание и провод nRST (к C35)." >&2
    echo "Обычная сборка отдаёт выводы SWD кнопкам — без провода nRST к ней не подключиться." >&2
    exit 1
elif [ "$rc" -ne 0 ]; then
    echo "линия nRST до чипа не доходит: перезапустилось только ядро, периферия не сброшена." >&2
    echo "Прошивка не записана. Работавшая прошивка при этом сбита — снимите и подайте питание." >&2
    echo "Дальше — подключить провод nRST программатора к C35 либо POWER_CYCLE=1 tools/flash.sh." >&2
    exit 1
fi

run flash --no-reset "$HEX"

rc=0
fresh_reset || rc=$?
if [ "$rc" -ne 0 ]; then
    echo "прошивка записана, но сброс после записи не прошёл: снимите и подайте питание." >&2
    exit 1
fi
echo "прошито, сброс линией nRST прошёл" >&2
