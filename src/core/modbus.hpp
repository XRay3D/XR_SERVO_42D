// Modbus RTU, ведомое устройство. Функции: 03 (чтение регистров хранения),
// 04 (чтение входных), 06 (запись одного), 10h (запись нескольких).
#pragma once
#include "util.hpp"

namespace modbus {

inline constexpr unsigned MAX_FRAME = 256;

// Разобрать запрос и построить ответ. Возвращает длину ответа; 0 — отвечать не нужно
// (чужой адрес, ошибка CRC, широковещательный запрос).
unsigned handle(std::span<const uint8_t> req, std::span<uint8_t, MAX_FRAME> resp, uint8_t own_addr);

// Фон: принять кадр, ответить.
void poll();

// Адрес, на котором устройство отвечает сейчас (параметр MB addr действует после перезапуска).
uint8_t address();

} // namespace modbus
