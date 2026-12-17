# GD32F30x — файлы GigaDevice для моста XRbus

Источник: GD32F30x Firmware Library (GigaDevice Semiconductor Inc., лицензия BSD-3-Clause —
текст в заголовке каждого файла), копия из
https://github.com/CommunityGD32Cores/gd32-pio-spl-package (скачано 17.12.2026), без изменений.

- `cmsis/` — описание чипа (`gd32f30x.h`) и тактирование (`system_gd32f30x.c`: 120 МГц от
  кварца 8 МГц, повышенная нагрузка стабилизатора PMU HDEN/HDS);
- `spl/` — заголовки стандартной библиотеки и нужные ей части (RCU, GPIO, PMU, NVIC);
- `usbd/` — USB-устройство (USBD) и класс CDC ACM (виртуальный COM-порт).

Ядро Cortex-M4 (CMSIS) — общее с прошивкой привода, `vendor/cmsis/`.
