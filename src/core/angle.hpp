// Угол как доля оборота в формате Q32 и тригонометрия по таблице.
#pragma once
#include "util.hpp"
#include <array>
#include <numbers>

// Полный оборот = 2^32; переполнение uint32 и есть заворот через оборот.
// Отдельный тип не даёт перепутать отсчёты угла с радианами, оборотами и шагами.
struct Angle {
    uint32_t q = 0;

    static constexpr float PER_TURN = 4294967296.0f;

    constexpr Angle() = default;
    constexpr explicit Angle(uint32_t raw) : q(raw) {}

    // Из долей оборота со знаком; |t| < 0,5.
    static constexpr Angle from_turns(float t) { return Angle{ static_cast<uint32_t>(static_cast<int32_t>(t * PER_TURN)) }; }

    constexpr float   turns() const { return static_cast<float>(q) * (1.0f / PER_TURN); } // 0..1
    constexpr int32_t as_signed() const { return static_cast<int32_t>(q); }                // −пол-оборота..+пол-оборота
    constexpr float   signed_turns() const { return static_cast<float>(as_signed()) * (1.0f / PER_TURN); }

    constexpr Angle operator+(Angle o) const { return Angle{ q + o.q }; }
    constexpr Angle operator-(Angle o) const { return Angle{ q - o.q }; } // кратчайшая разность: .as_signed()
    constexpr Angle operator*(uint32_t n) const { return Angle{ q * n }; } // напр. механический → электрический
    constexpr Angle &operator+=(Angle o) { q += o.q; return *this; }
    constexpr bool   operator==(const Angle &) const = default;
};

namespace trig {
inline constexpr unsigned TAB_BITS = 8;
inline constexpr unsigned TAB_SIZE = 1u << TAB_BITS;

// Таблица считается компилятором и лежит во flash.
inline constexpr auto TABLE = [] {
    std::array<float, TAB_SIZE + 1> t{};
    for (unsigned i = 0; i <= TAB_SIZE; i++)
        t[i] = static_cast<float>(std::sin(2.0 * std::numbers::pi * i / TAB_SIZE));
    // Точные нули и единицы, чтобы нулевое задание давало ровно ноль.
    t[0] = t[TAB_SIZE / 2] = t[TAB_SIZE] = 0.0f;
    t[TAB_SIZE / 4]     = 1.0f;
    t[3 * TAB_SIZE / 4] = -1.0f;
    return t;
}();
} // namespace trig

// Синус с линейной интерполяцией; погрешность ≈ 2·10⁻⁵.
constexpr float sin(Angle a)
{
    uint32_t idx  = a.q >> (32 - trig::TAB_BITS);
    float    frac = static_cast<float>((a.q >> (32 - trig::TAB_BITS - 16)) & 0xFFFFu) * (1.0f / 65536.0f);
    float    y0   = trig::TABLE[idx];
    return y0 + (trig::TABLE[idx + 1] - y0) * frac;
}

constexpr float cos(Angle a)
{
    return sin(a + Angle{ 0x40000000u });
}

struct SinCos {
    float s, c;
};

// Косинус — синус со сдвигом на четверть оборота: узлы таблицы разные, а доля между
// узлами общая, и считается она один раз. Значения — в точности sin(a) и cos(a).
constexpr SinCos sincos(Angle a)
{
    const uint32_t i = a.q >> (32 - trig::TAB_BITS);
    const uint32_t j = (i + trig::TAB_SIZE / 4) & (trig::TAB_SIZE - 1);
    const float    f = static_cast<float>((a.q >> (32 - trig::TAB_BITS - 16)) & 0xFFFFu) * (1.0f / 65536.0f);
    const float    s0 = trig::TABLE[i], c0 = trig::TABLE[j];
    return { s0 + (trig::TABLE[i + 1] - s0) * f, c0 + (trig::TABLE[j + 1] - c0) * f };
}

static_assert(sin(Angle{}) == 0.0f && sin(Angle{ 0x40000000u }) == 1.0f && cos(Angle{ 0x80000000u }) == -1.0f);
static_assert([] {
    for (uint32_t q : { 0u, 0x12345678u, 0x3FFFFFFFu, 0x40000000u, 0xBFFF0123u, 0xFFFFFFFFu }) {
        const SinCos sc = sincos(Angle{ q });
        if (sc.s != sin(Angle{ q }) || sc.c != cos(Angle{ q }))
            return false;
    }
    return true;
}());
