#!/bin/sh
# Запись испытательного мастера XRbus в мост GD32F303CGT6 по SWD (программатор CMSIS-DAP Geehy,
# OpenOCD с драйвером stm32f1x — у GD32F30x та же flash-периферия).
#
#   sh tools/flash_master.sh            — записать ~/build/servo42d-fw/master/xr_master.elf
#   sh tools/flash_master.sh check      — только опознать чип (без остановки ядра)
#   ELF=путь sh tools/flash_master.sh   — другой образ
#
# Перед записью чип опознаётся по слову 0x1FFFF7E0 (объёмы flash и ОЗУ): у GD32F303CG это
# 0x00600400 (96 КБ, 1024 КБ). Иначе запись не начинается — тот же программатор подключают и к
# плате привода (N32L403), её OpenOCD стёр бы чужим драйвером. До проверки в чип ничего не
# пишется и ядро не останавливается (запись DBGMCU после опознания у stm32f1x.cfg снята).
set -eu

ELF=${ELF:-$HOME/build/servo42d-fw/master/xr_master.elf}
FREQ=${FREQ:-1000}
MODE=${1:-flash}
WANT=0x00600400

case "$MODE" in
check) ACTION='shutdown' ;;
flash)
    [ -f "$ELF" ] || { echo "нет образа $ELF (cmake --build --preset master в master/)"; exit 1; }
    ACTION="program {$ELF} verify; reset run; shutdown"
    ;;
*) echo "неизвестный режим: $MODE"; exit 1 ;;
esac

exec openocd -d1 \
    -f interface/cmsis-dap.cfg \
    -c "adapter usb vid_pid 0x314b 0x0101" \
    -c "transport select swd" \
    -c "adapter speed $FREQ" \
    -c "set CPUTAPID 0" \
    -f target/stm32f1x.cfg \
    -c "stm32f1x.cpu configure -event examine-end {}" \
    -c "init" \
    -c "set id [lindex [read_memory 0x1FFFF7E0 32 1] 0]" \
    -c "echo [format {flash/RAM: 0x%08X} \$id]" \
    -c "if {\$id != $WANT} { echo {не GD32F303CG — запись отменена}; shutdown error } else { $ACTION }"
