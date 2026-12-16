// CRC16 (Modbus RTU) и CRC32 (для хранения во flash).
#pragma once
#include "util.hpp"
#include <array>

constexpr uint16_t crc16_modbus(std::span<const uint8_t> data)
{
    // Полутабличный вариант (по 4 бита): 32 байта таблицы вместо 512.
    constexpr std::array<uint16_t, 16> TAB = {
        0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
        0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400,
    };
    uint16_t crc = 0xFFFF;
    for (uint8_t b : data) {
        crc ^= b;
        crc = static_cast<uint16_t>((crc >> 4) ^ TAB[crc & 0x0F]);
        crc = static_cast<uint16_t>((crc >> 4) ^ TAB[crc & 0x0F]);
    }
    return crc;
}

// Шаг CRC32 на байт; начальное значение 0xFFFFFFFF, итог — с инверсией.
constexpr uint32_t crc32_update(uint32_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++)
        crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    return crc;
}

constexpr uint32_t crc32_ieee(std::span<const uint8_t> data)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint8_t b : data)
        crc = crc32_update(crc, b);
    return ~crc;
}

// Проверка на этапе компиляции по эталонной строке "123456789".
namespace crc_selftest {
inline constexpr std::array<uint8_t, 9> REF = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
static_assert(crc16_modbus(REF) == 0x4B37);
static_assert(crc32_ieee(REF) == 0xCBF43926u);
} // namespace crc_selftest
