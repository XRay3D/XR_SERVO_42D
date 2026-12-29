# Источники

Локальные копии — в `doc/` и `doc/sdk/`.

В репозитории на GitHub этих копий нет: документы и SDK принадлежат производителям. Скачайте их
по ссылкам ниже и положите под указанными именами; пак для pyOCD — сразу в
`~/tools/n32l40x/pack/`.

## Микроконтроллер N32L403 (NSING / Nations)

Страница продукта: https://www.nsing.com.sg/product/General/cortexm4/N32L403/

Файлы лежат под `https://www.nsing.com.sg/uploads/Microcontrollers/N32L40xxx_V2.6.0/`:

| Документ | Путь на сайте | Локальная копия |
|---|---|---|
| Даташит V2.2.0 | `2-Datasheet/EN_DS_N32L40x_Series_Datasheet_V2.2.0.pdf` | `EN_DS_N32L40x_Series_Datasheet_V2.2.0.pdf` |
| Руководство пользователя V2.6.0 | `3-User_Manual/EN_UM_N32L40x_Series_User_Manual_V2.6.0.pdf` | `EN_UM_N32L40x_Series_User_Manual_V2.6.0.pdf` и текст `N32L40x_UserManual_EN_V2.6.0.txt` |
| Errata V2.1.0 | `4-Errata_Sheet/EN_ES_N32L40x_series_errata_sheet_V2.1.0.pdf` | `EN_ES_N32L40x_series_errata_sheet_V2.1.0.pdf` |
| SDK 2.3.0 | `6-Software_Development_Kit/Nations.N32L40x_Library.2.3.0.zip` | `doc/sdk/` |
| Пак DFP 1.4.0 | `6-Software_Development_Kit/Nationstech.N32L40x_DFP.1.4.0.pack` | `doc/sdk/` |
| Руководства BOOT, PLL, hardware | `8-User_Guide/` | `N32L40x_*_Guide_EN_*.pdf` |
| Заметки GCC и подстройка HSI | раздел Application Note | `N32L40x_*_AppNote_EN_*.pdf` |

Прочее:

- Зеркало SDK: https://github.com/NSING-Community/N32L40x-SDK
- J-Link: https://www.segger.com/supported-devices/nations/n32l4xx/n32l403kb/ ; дополнение
  Nations для J-Link с утилитой разблокировки — `JLink_tool_adds_Nations_chip_V1.8.0.zip`
  на сайте NSING (не скопировано, для CMSIS-DAP не нужно).
- RT-Thread: `bsp/n32/n32gxx_lxx/n32l40xcl-stb`.

## Компоненты

- MT6816 Rev 2.0 (англ.): https://www.zagroselec.ir/stfiles/getappdocument/1/true/e502684e-80de-41cc-b220-f331621c8763.pdf
- MT6816 v2.1 (кит.): https://atta.szlcsc.com/upload/public/pdf/source/20260616/7B5B85BD0A72E727B12CDDEDD24092AD.pdf
- MT6816 Rev 1.9 (англ., с пакетным чтением): https://atta.szlcsc.com/upload/public/pdf/source/20220425/8C4FA5078DAA03A6453D0085CD0FDDFE.pdf
- EG3013: https://www.egmicro.com/products/detail?name=EG3013 ; англ. копия https://dosya.motorobit.com/pdf/EG3013.pdf
- AP4008QD: https://datasheet.lcsc.com/datasheet/pdf/600f7b7c656d48e533632054f0b48804.pdf?productCode=C2828588
- GS8632: https://static.chipdip.ru/lib/230/DOC013230069.pdf

## MKS

- Репозиторий: https://github.com/makerbase-motor/MKS-SERVO42D-57D
- В `doc/`: схема `MKS SERVO42D_485 V1.0_002 Schematic.pdf`, руководства RS485
  V1.0.4 и V1.0.6.

## Открытые прошивки для плат MKS SERVO42D/57D

- https://github.com/eyime/MKS-Servo-42D---Custom-Firmware (GPL-3.0)
- https://github.com/HeroesLament/servo4257-rs
- https://github.com/Delsian/servo57d (GPL-3.0)

## Образцы алгоритмов

- SimpleFOC: https://github.com/simplefoc/Arduino-FOC , https://github.com/simplefoc/Arduino-FOC-drivers
- CLN17: https://github.com/AntonEvmenenko/CLN-SimpleFOC , https://github.com/creapunk/CLN-ClosedLoopNemaDriver
- Mechaduino: https://github.com/jcchurch13/Mechaduino-Firmware
- BTT S42B: https://github.com/bigtreetech/BIGTREETECH-S42B-V1.0 ; порт SimpleFOC https://github.com/jajmangold/btt-s42b-s57b-foc
- TrueStep: https://github.com/vc/TrueStep
- Ctrl-Step: https://github.com/peng-zhihui/Dummy-Robot ; XDrive https://github.com/unlir/XDrive
- StepperServoCAN: https://github.com/dzid26/StepperServoCAN
- Klipper, чтение MT6816: https://github.com/Klipper3d/klipper/blob/master/src/sensor_angle.c

## Что в `doc/` откуда

- Положены пользователем: схема и руководства MKS, `EG3013.pdf`,
  `EN_DS_N32L40x_Series_Datasheet_V2.2.0.pdf`, `EN_ES_N32L40x_series_errata_sheet_V2.1.0.pdf`,
  `EN_UM_N32L40x_Series_User_Manual_V2.6.0.pdf`, `1662535481104330.pdf` (более старая
  редакция даташита N32L40x, 94 с.).
- Добавлены при исследовании: `MT6816_*.pdf`, `AP4008QD.pdf`, `N32L40x_*_Guide_*.pdf`,
  `N32L40x_*_AppNote_*.pdf`, `N32L40x_UserManual_EN_V2.6.0.txt`, каталоги `research/` и `sdk/`.
- Даташит GS8632 не скачан — только ссылка выше.
