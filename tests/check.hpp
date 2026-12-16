// Минимальная обвязка тестов: без сторонних библиотек.
#pragma once
#include <cmath>
#include <cstdio>

inline int g_failed = 0;
inline int g_checked = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        g_checked++;                                                             \
        if (!(cond)) {                                                           \
            g_failed++;                                                          \
            std::printf("  ПРОВАЛ %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
        }                                                                        \
    } while (0)

// Проверка с печатью измеренного значения: |value| <= limit.
#define CHECK_ABS_LE(value, limit)                                                              \
    do {                                                                                        \
        g_checked++;                                                                            \
        const double v_ = (value), l_ = (limit);                                                \
        if (!(std::fabs(v_) <= l_)) {                                                           \
            g_failed++;                                                                         \
            std::printf("  ПРОВАЛ %s:%d: |%s| = %g > %g\n", __FILE__, __LINE__, #value, v_, l_); \
        }                                                                                       \
    } while (0)

#define CHECK_NEAR(value, expect, tol) CHECK_ABS_LE((value) - (expect), tol)

inline void section(const char *name)
{
    std::printf("[%s]\n", name);
}

inline int finish()
{
    std::printf("%s: проверок %d, провалов %d\n", g_failed ? "ПРОВАЛ" : "OK", g_checked, g_failed);
    return g_failed ? 1 : 0;
}
