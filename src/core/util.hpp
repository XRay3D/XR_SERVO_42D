// Общие мелочи переносимого ядра.
#pragma once
#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

// Крупные буферы, не требующие начального значения, — во вторую область ОЗУ (8 КБ).
#ifdef HOST_BUILD
#define RAM2
#else
#define RAM2 [[gnu::section(".ram2")]]
#endif

inline constexpr float TWO_PI = 6.28318530718f;

// float → целое с насыщением. std::saturating_cast умеет только «целое → целое».
template <std::integral T>
constexpr T sat_cast(float x)
{
    constexpr float LO = static_cast<float>(std::numeric_limits<T>::min());
    constexpr float HI = static_cast<float>(std::numeric_limits<T>::max());
    if (!(x == x)) // NaN
        return 0;
    if (x >= HI)
        return std::numeric_limits<T>::max();
    if (x <= LO)
        return std::numeric_limits<T>::min();
    return static_cast<T>(x);
}

// Округление к ближайшему с насыщением.
template <std::integral T>
constexpr T sat_round(float x)
{
    return sat_cast<T>(x + (x >= 0.0f ? 0.5f : -0.5f));
}

#include <atomic>

// Значение, которое читают и пишут и быстрый контур (прерывание), и фон.
// Ядро одно, поэтому порядок relaxed достаточен; atomic нужен ради неделимых операций
// «прочитать-изменить-записать» (fetch_or, take) без запрета прерываний.
template <typename T>
class Shared {
public:
    constexpr Shared() = default;
    constexpr Shared(T v) : v_(v) {}

    T    get() const { return v_.load(std::memory_order_relaxed); }
    void set(T x) { v_.store(x, std::memory_order_relaxed); }
    // Забрать значение, оставив взамен repl.
    T take(T repl = T{}) { return v_.exchange(repl, std::memory_order_relaxed); }
    T fetch_or(T bits) { return v_.fetch_or(bits, std::memory_order_relaxed); }
    T fetch_and(T bits) { return v_.fetch_and(bits, std::memory_order_relaxed); }
    T fetch_add(T n) { return v_.fetch_add(n, std::memory_order_relaxed); }

    operator T() const { return get(); }
    Shared &operator=(T x)
    {
        set(x);
        return *this;
    }

private:
    std::atomic<T> v_{};
};
