// Коррекция нелинейности энкодера.
//
// Таблица: для сырого кода raw = i·64 (14 бит) хранит истинный механический угол
// в единицах 1/65536 оборота, отсчитанный в «электрически положительную» сторону от
// электрического нуля. Тем самым таблица несёт сразу три вещи: линеаризацию,
// направление энкодера и электрический ноль. Электрический угол = истинный × число пар.
#pragma once
#include "angle.hpp"

namespace enc {
inline constexpr unsigned RAW_BITS = 14;
inline constexpr uint16_t RAW_MASK = (1u << RAW_BITS) - 1;
inline constexpr unsigned LUT_SIZE = 256;
} // namespace enc

struct EncLut {
    std::array<uint16_t, enc::LUT_SIZE> t;

    // Таблица «один к одному» (энкодер не откалиброван).
    constexpr void identity()
    {
        for (unsigned i = 0; i < enc::LUT_SIZE; i++)
            t[i] = static_cast<uint16_t>(i << 8);
    }

    // Сырой код (14 бит) → истинный угол.
    constexpr Angle apply(uint16_t raw) const
    {
        uint32_t i = (raw >> 6) & (enc::LUT_SIZE - 1);
        int32_t  f = raw & 63;
        uint16_t a = t[i];
        auto     d = static_cast<int16_t>(static_cast<uint16_t>(t[(i + 1) & (enc::LUT_SIZE - 1)] - a));
        // a — 16 бит оборота, d·f/64 — добавка между узлами; всё приводится к Q32.
        return Angle{ (static_cast<uint32_t>(a) << 16) + static_cast<uint32_t>(d * f * 1024) };
    }
};

extern EncLut g_enc_lut;

// Проверка интерполяции на этапе компиляции: середина между узлами, переход через оборот.
static_assert([] {
    EncLut l{};
    l.identity();
    return l.apply(0).q == 0 && l.apply(32).q == 0x0080'0000u && l.apply(16383).q == 0xFFFC'0000u;
}());
