// Тракт задания положения: приращения шагов → сглаживание → положение, скорость, ускорение.
//
// Вход — приращения в долях шага (1/sub шага): шаги со входа STEP достраиваются между
// фронтами по времени (StepInterp), тестовый генератор выдаёт доли шага сам.
// Сглаживание — два скользящих средних подряд, реализованных как бегущие суммы над
// целыми приращениями. Выход второй суммы — приращение положения в единицах
// 1/(sub·n1·n2) шага, поэтому положение накапливается в целых числах: округлений нет,
// дрейфа нет. Задержка постоянна и равна (n1 + n2 − 2)/2 периодов.
//
// Положение задания хранится как «целые обороты + остаток по модулю оборота».
#pragma once
#include "util.hpp"
#include <array>

// Сумма последних n значений (n ≤ N). T — тип ячейки истории.
template <std::signed_integral T, unsigned N>
struct RunningSum {
    std::array<T, N> buf{};
    uint16_t         n = 1, i = 0;
    int32_t          sum = 0;

    constexpr void reset(unsigned len)
    {
        n = static_cast<uint16_t>(std::clamp(len, 1u, N));
        // Обнуляется только рабочая часть: ячейки дальше n не читаются. Сброс идёт и из
        // быстрого контура (включение мотора), лишняя сотня байт там заметна.
        std::fill_n(buf.begin(), n, T{});
        i   = 0;
        sum = 0;
    }
    constexpr int32_t push(int32_t x)
    {
        sum += x - buf[i];
        buf[i] = static_cast<T>(x);
        if (++i >= n)
            i = 0;
        return sum;
    }
};

struct CmdFilter {
    static constexpr unsigned MAX_N     = 64;     // наибольшая длина одного окна, периодов
    static constexpr float    ACC_TAU_S = 1.0e-3f; // постоянная времени сглаживания ускорения

    static constexpr int32_t  SUB_MAX   = 256;    // долей шага на входе, не больше
    RunningSum<int32_t, MAX_N> s1; // сумма приращений, 1/sub шага
    RunningSum<int32_t, MAX_N> s2; // сумма значений s1 = приращение положения за период
    int32_t sum2_prev = 0;

    int32_t rev  = 0; // целые обороты задания
    int32_t frac = 0; // остаток, 0..mod−1, в единицах 1/(n1·n2) шага
    int32_t mod  = 1; // steps_per_rev · sub · n1 · n2
    int32_t sub  = 1; // долей шага на входе: наибольшая степень двойки до SUB_MAX, при которой mod < 2^30
    float   inv_mod   = 1.0f;
    float   vel_scale = 0.0f; // sum2 → об/с
    float   acc_scale = 0.0f; // разность sum2 → об/с²

    float vel = 0.0f; // скорость задания, об/с
    float acc = 0.0f; // ускорение задания, об/с² (точная разность скоростей за период)
    // Сглаженное ускорение для упреждения по току: разность целых приращений меняется
    // крупными ступенями (один отсчёт — сотни об/с²), в ток её подавать нельзя.
    float acc_smooth = 0.0f;
    float acc_alpha  = 1.0f;

    // Настроить фильтр. Сбрасывает историю, положение задания обнуляется.
    constexpr void config(uint32_t steps_per_rev, unsigned n1, unsigned n2, float f_ctl)
    {
        s1.reset(n1);
        s2.reset(n2);
        // steps_per_rev ≤ 65535, окна ≤ 64: без долей шага модуль не больше 2^28; доли — пока
        // модуль меньше 2^30 (при 3200 шагах и сглаживании 1 мс — все 256).
        const uint32_t base = steps_per_rev * s1.n * s2.n;
        sub = SUB_MAX;
        while (sub > 1 && static_cast<uint64_t>(base) * static_cast<uint32_t>(sub) >= (1ull << 30))
            sub >>= 1;
        mod       = static_cast<int32_t>(base * static_cast<uint32_t>(sub));
        inv_mod   = 1.0f / static_cast<float>(mod);
        vel_scale = f_ctl * inv_mod;
        acc_scale = f_ctl * f_ctl * inv_mod;
        acc_alpha = std::min(1.0f, 1.0f / (ACC_TAU_S * f_ctl));
        set_position(0, 0.0f);
    }

    // Сбросить историю и поставить задание в указанное положение (обороты + доля 0..1).
    constexpr void set_position(int32_t rev_, float frac_turn_)
    {
        s1.reset(s1.n);
        s2.reset(s2.n);
        sum2_prev = 0;
        vel = acc = acc_smooth = 0.0f;
        rev  = rev_;
        frac = std::clamp<int32_t>(static_cast<int32_t>(frac_turn_ * static_cast<float>(mod)), 0, mod - 1);
    }

    // Один период: delta — приращение задания со знаком, 1/sub шага.
    constexpr void update(int32_t delta)
    {
        sum2_prev    = s2.sum;
        int32_t sum2 = s2.push(s1.push(delta));
        frac += sum2;
        while (frac >= mod) {
            frac -= mod;
            rev++;
        }
        while (frac < 0) {
            frac += mod;
            rev--;
        }
        vel = static_cast<float>(sum2) * vel_scale;
        acc = static_cast<float>(sum2 - sum2_prev) * acc_scale;
        acc_smooth += acc_alpha * (acc - acc_smooth);
    }

    constexpr bool  moving() const { return s2.sum != 0; }
    constexpr float frac_turn() const { return static_cast<float>(frac) * inv_mod; } // 0..1

    // Положение задания в шагах (младшие 32 бита; для телеметрии).
    constexpr int32_t position_steps(uint32_t steps_per_rev) const
    {
        // Обороты × шагов на оборот заворачиваются по модулю 2^32 — для телеметрии это нормально.
        return static_cast<int32_t>(static_cast<uint32_t>(rev) * steps_per_rev +
                                    static_cast<uint32_t>(frac / (sub * s1.n * s2.n)));
    }
};

// Шаги со входа STEP, достроенные между фронтами по времени.
//
// Целые шаги за период при частоте шагов, близкой к частоте контура или её доле, идут «то
// один, то два»: задание становится зубчатым с частотой биений, упреждение по ускорению
// гонит зубцы в ток, и мотор гудит на отдельных скоростях (doc/bringup.md, «Гул на отдельных
// скоростях»). Время каждого фронта засекает таймер (на плате — TIM5, сброс по фронту), и
// задание строится так: после k-го шага оно идёт от k − 1 к k с темпом последнего интервала
// между шагами и доходит до k к моменту следующего фронта. При ровной частоте шагов задание
// растёт по прямой без зубцов; цена — отставание на один интервал между шагами (не больше
// шага). Шаги кончились — задание встаёт ровно на k. Первый шаг после остановки (интервал
// неизвестен) отрабатывается за T_MAX периодов.
struct StepInterp {
    static constexpr float T_MAX = 50.0f; // наибольший интервал для достройки, периоды (2 мс при 25 кГц)

    int32_t s     = 0;     // знак последнего шага; 0 — шагов не было
    float   age   = 1e6f;  // периодов от последнего шага до замера
    float   inv_t = 1.0f / T_MAX; // 1 / интервал между шагами, 1/периоды
    int32_t off   = 0;     // выданное смещение от целого счёта, 1/sub шага (знак — против s)

    constexpr void reset()
    {
        s     = 0;
        age   = 1e6f;
        inv_t = 1.0f / T_MAX;
        off   = 0;
    }

    // Период без шагов, когда задание уже на последнем шаге (то же, что update(0, …) = 0).
    constexpr void idle()
    {
        if (age < 1e6f)
            age += 1.0f;
    }

    // n — шагов за период со знаком; a — доля периода от последнего шага до замера (0..1,
    // смысл есть, только если n ≠ 0). Возвращает приращение задания, 1/sub шага.
    constexpr int32_t update(int32_t n, float a, int32_t sub)
    {
        if (n != 0) {
            a                 = std::clamp(a, 0.0f, 1.0f);
            const int32_t sn  = n > 0 ? 1 : -1;
            const float   gap = 1.0f + age - a; // от прошлого последнего шага до нынешнего
            inv_t             = std::max(static_cast<float>(n * sn) / gap, 1.0f / T_MAX);
            age               = a;
            s                 = sn;
        } else {
            if (age < 1e6f)
                age += 1.0f;
            if (off == 0) // задание уже на последнем шаге (стоянка, удержание): считать нечего
                return 0;
        }
        const float   f  = std::min(age * inv_t, 1.0f);
        const int32_t o  = -s * static_cast<int32_t>((1.0f - f) * static_cast<float>(sub) + 0.5f);
        const int32_t in = n * sub + o - off;
        off              = o;
        return in;
    }
};
