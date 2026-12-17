// Два виртуальных COM-порта по USB (CDC ACM, класс — usb_cdc2.c): команды моста и прозрачный RS485.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace cdc {

// Порты устройства USB: команды моста (в Linux — первый /dev/ttyACM* моста, имя интерфейса
// «XRbus master») и прозрачный RS485 («XRbus RS485», pass.hpp).
enum Port : unsigned { CMD = 0, LINE = 1, PORTS = 2 };

void init();
// Фон: принятые пакеты — в очереди портов, очереди передачи — в USB.
void poll();
// Байт с ПК; -1 — нет.
int  getc(Port p = CMD);
// В очередь передачи; строка целиком или никак (ПК не читает порт — лишнее отбрасывается).
void write(std::string_view s, Port p = CMD);
// В порт команд.
void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// Своё форматирование вместо snprintf из newlib (та тянет stdio и кучу): %d %u %x %X %s %c %%,
// ширина с нулями или пробелами, длина l. Возвращает длину без нуля в конце.
int  format(char *buf, size_t size, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
size_t tx_free(Port p = CMD);
bool connected(); // устройство настроено ПК
bool is_open(Port p); // порт открыт программой на ПК (DTR)
// Настройка порта, которую задала программа на ПК (SET_LINE_CODING): скорость и чётность
// (0 — нет, 1 — нечёт, 2 — чёт). Прозрачному порту она задаёт линию RS485.
uint32_t line_baud(Port p);
uint8_t  line_parity(Port p);
// С прошлого вызова пришёл пакет короче 64 байт — конец записи программы на ПК (запрос с ПК
// разбит на пакеты по 64, последний — короче).
bool take_eot(Port p);

} // namespace cdc
