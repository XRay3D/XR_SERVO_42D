#!/usr/bin/env bash
# Обновляет снимки gui/doc/images в светлой теме без вывода на экран (offscreen),
# с удвоенной плотностью пикселей (QT_SCALE_FACTOR=2): 1 логический пиксель = 2 пикселя PNG.
# Вместо платы — виртуальная плата sim_pty (пресет host прошивки): идеальная калибровка,
# параметры мотора модели и отставание потока 8° + 4 мкс, чтобы «Подбор» показал результат.
# Настройки программы — во временном каталоге, рабочие не меняются.
# Использование: gui/doc/tools/make-screenshots.sh
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
gui=$(cd "$here/../.." && pwd)
root=$(cd "$gui/.." && pwd)
exe=${GUI_EXE:-$HOME/build/servo42d-fw/gui/xr_servo_42d_gui}
sim=${SIM_PTY:-$HOME/build/servo42d-fw/host/sim_pty}
py=${PYTHON:-$HOME/tools/servo42d-venv/bin/python}

tmp=$(mktemp -d)
mkdir -p "$tmp/cfg" "$tmp/out"
# Путь к виртуальной плате виден на снимках в поле «Порт» — короткий и без имени пользователя.
vb=/tmp/xr_servo_42d
"$sim" --link "$vb" --calibrated --lag 8,4 >/dev/null &
simpid=$!
trap 'kill $simpid 2>/dev/null; rm -f "$vb"; rm -rf "$tmp"' EXIT
for _ in $(seq 50); do [[ -e $vb ]] && break; sleep 0.1; done

# Параметры мотора модели (вместо калибровки и Tune) и тестового хода — в ОЗУ виртуальной платы
ctl() { "$py" "$root/tools/servoctl.py" -p "$vb" set "$@" >/dev/null; }
ctl "R phase" 1800; ctl "L phase" 3.0; ctl "Flux" 3340; ctl "Accel/Amp" 4922
ctl "Test vel" 600; ctl "Test acc" 200; ctl "Test dist" 3

g++ -std=c++20 -fPIC -shared -O1 "$here/shooter.cpp" -o "$tmp/libshooter.so" \
  $(pkg-config --cflags --libs Qt6Widgets)

XDG_CONFIG_HOME="$tmp/cfg" SHOT_OUT="$tmp/out" \
  QT_SCALE_FACTOR=2 QT_QPA_PLATFORM="offscreen:configfile=$here/screen.json" LD_PRELOAD="$tmp/libshooter.so" \
  timeout 180 "$exe" -p "$vb" -b 115200 -a 1 -c 2>&1 | grep '^SHOT' || true

rm -f "$tmp/out/msg_"*.png
mkdir -p "$gui/doc/images"
cp "$tmp/out/"*.png "$gui/doc/images/"
echo "Снимки обновлены: $gui/doc/images"
