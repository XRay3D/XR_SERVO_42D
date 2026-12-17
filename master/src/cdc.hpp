// Виртуальный COM-порт по USB (CDC ACM): текстовые команды с ПК и ответы.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace cdc {

void init();
// Фон: принятые байты — в очередь, очередь передачи — в USB.
void poll();
// Байт с ПК; -1 — нет.
int  getc();
// В очередь передачи; при переполнении лишнее отбрасывается (ПК не читает порт).
void write(std::string_view s);
void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
// Своё форматирование вместо snprintf из newlib (та тянет stdio и кучу): %d %u %x %X %s %c %%,
// ширина с нулями или пробелами, длина l. Возвращает длину без нуля в конце.
int  format(char *buf, size_t size, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
size_t tx_free();
bool connected(); // устройство настроено ПК

} // namespace cdc
