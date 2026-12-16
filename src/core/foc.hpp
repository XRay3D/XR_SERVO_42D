// Контур тока двухфазного мотора в осях d/q и модулятор H-мостов.
// Всё в заголовке: вызывается из быстрого прерывания и должно встраиваться.
//
// Преобразования (двухфазные, без масштабных множителей):
//   id =  ia·cos + ib·sin        va = vd·cos − vq·sin
//   iq = −ia·sin + ib·cos        vb = vd·sin + vq·cos
// Момент = pp·psi·iq; мощность = vd·id + vq·iq.
#pragma once
#include "angle.hpp"
#include <array>

// Пара величин по обмоткам A и B.
struct Vec2 {
    float a = 0.0f, b = 0.0f;
};

// ПИ-регулятор с ограничением выхода. Интегратор стоит, пока выход в ограничении
// и ошибка толкает дальше в него (условное интегрирование).
struct PiSat {
    float integ = 0.0f;
    float raw   = 0.0f; // выход до ограничения

    constexpr void reset() { integ = raw = 0.0f; }

    constexpr float step(float err, float kp, float ki_dt, float ff, float out_lo, float out_hi, float int_lim)
    {
        raw       = kp * err + integ + ff;
        float out = std::clamp(raw, out_lo, out_hi);
        if (out == raw || err * raw < 0.0f)
            integ = std::clamp(integ + ki_dt * err, -int_lim, int_lim);
        return out;
    }
};

// На сколько снижается допустимая мощность рекуперации на каждый вольт выше мягкого порога.
inline constexpr float REGEN_W_PER_V = 20.0f;

// Всплески рекуперации принимает штатный TVS платы D2 (SMF26A, пробой 28,9…31,9 В): к Regen
// max прибавляется D2_PEAK_W, пока средняя мощность возврата (фильтр D2_TAU_S, за вычетом
// потребления платы) меньше половины D2_AVG_W; дальше прибавка убывает и при D2_AVG_W
// пропадает. Пределы — по даташитам серии SMF в SOD-123FL: импульс 200 Вт на 1 мс, 100 Вт на
// 4 мс, ≈ 50 Вт на 20 мс; до воздуха 220…300 °C/Вт, то есть 0,2 Вт — это уже 45…60 °C.
// Разовый запас D2_AVG_W·D2_TAU_S = 0,6 Дж — четыре остановки голого ротора с 3000 об/мин.
inline constexpr float D2_PEAK_W  = 12.0f;
inline constexpr float D2_AVG_W   = 0.2f;
inline constexpr float D2_TAU_S   = 3.0f;
inline constexpr float BOARD_W    = 0.4f; // берёт из шины сама плата

// Защита контура тока от защёлкивания включается, когда X = ωэ·L больше R во столько раз.
inline constexpr float TORQUE_GUARD_X = 3.0f;
// …и допускает лишний ток q по ходу вращения не больше этого, А.
inline constexpr float TORQUE_GUARD_I = 0.05f;

struct FocCfg {
    float kp;         // В/А
    float ki_dt;      // В/А за период
    float r, l;       // Ом, Гн
    float inv_r;      // 1/Ом
    float psi;        // потокосцепление, В·с на электрический рад/с; 0 — неизвестно
    float i_char;     // psi / l — ток, полностью гасящий поток, А
    float u_max;      // предельная модуляция, доля напряжения питания
    float fw_i_max;   // наибольший ток ослабления поля, А
    float fw_w_dt;    // полоса контура ослабления поля, рад/с × период
    float regen_w;    // допустимая мощность рекуперации, Вт
    float burn_i_max; // наибольший ток рассеивания, А
};

struct CurrentLoop {
    PiSat pi_d, pi_q;
    float vd = 0.0f, vq = 0.0f; // выданные напряжения, В
    float id = 0.0f, iq = 0.0f; // измеренные токи, А
    float v_req   = 0.0f;       // запрошенная амплитуда напряжения до ограничения, В
    float id_fw   = 0.0f;       // ток ослабления поля, ≤ 0
    float id_burn = 0.0f;       // ток рассеивания энергии торможения, ≥ 0
    float id_lim  = 0.0f;       // самый отрицательный ток d, на который хватает напряжения, ≤ 0

    constexpr void reset()
    {
        pi_d.reset();
        pi_q.reset();
        vd = vq = v_req = id_fw = id_burn = id_lim = 0.0f;
    }

    // Один шаг контура тока.
    // m — синус и косинус угла на момент замера токов, o — угла, под которым выдаётся
    // напряжение (с учётом задержки). w_e — электрическая скорость, рад/с.
    // Возвращает напряжения обмоток, В.
    constexpr Vec2 step(const FocCfg &c, Vec2 i, SinCos m, SinCos o, float id_ref, float iq_ref,
                        float w_e, float vbus)
    {
        id = i.a * m.c + i.b * m.s;
        iq = -i.a * m.s + i.b * m.c;

        const float vmax = c.u_max * vbus;
        // Развязка осей по заданиям: на шаговом моторе w·L на скорости больше R в разы.
        // ЭДС вращения — упреждением: иначе на разгоне интегратор отстаёт от её роста,
        // и ток q недобирает пропорционально ускорению.
        const float wl = w_e * c.l;
        // На скорости оси связаны накрест: ток q задаётся напряжением d, установившийся
        // iq = (R·id − vd) / X. Регулятор оси d, не получив своего тока (задание недостижимо
        // по напряжению — параметры мотора неточны), уводит vd в предел, и ток q оказывается
        // какой получится: на торможении — тянущий, мотор разгоняется вместо остановки
        // (плата, 14.12.2026: разнос за 3300 об/мин при заниженной индуктивности в параметрах).
        // Поэтому интегратору регулятора d не даём уйти туда, где установившийся ток q больше
        // заданного по ходу вращения больше чем на TORQUE_GUARD_I. С упреждением −X·iq_ref в
        // установившемся режиме интегратор равен R·id − X·(iq − iq_ref), и условие
        //   (iq − iq_ref)·sign(X) ≤ I   ⇔   интегратор ≥ R·id − |X|·I.
        // Ограничен только интегратор: пропорциональная часть свободна, и ток d по-прежнему
        // быстро идёт за заданием. Ограничение всего vd (так было сначала) отнимало у контура
        // почти всё напряжение для переходов тока d: с тяжёлой неуравновешенной нагрузкой ток d
        // не шёл за заданием и уходил в плюс до 0,5 А (плата, 14.12.2026). Обратная ошибка
        // (тока q меньше заданного) безопасна — мотор отстаёт, и защита её не трогает.
        // Ниже TORQUE_GUARD_X·R связь осей слаба, и защита молчит.
        const float ff_d = -wl * iq_ref;
        vd = pi_d.step(id_ref - id, c.kp, c.ki_dt, ff_d, -vmax, vmax, vmax);
        if (std::fabs(wl) > TORQUE_GUARD_X * c.r) {
            const float floor = c.r * id - std::fabs(wl) * TORQUE_GUARD_I;
            if (pi_d.integ < floor) {
                pi_d.integ = floor;
                pi_d.raw   = c.kp * (id_ref - id) + floor + ff_d;
                vd         = std::clamp(pi_d.raw, -vmax, vmax);
            }
        }
        const float vq_lim = std::sqrt(vmax * vmax - vd * vd);
        vq    = pi_q.step(iq_ref - iq, c.kp, c.ki_dt, wl * id_ref + w_e * c.psi, -vq_lim, vq_lim, vmax);
        v_req = std::sqrt(pi_d.raw * pi_d.raw + pi_q.raw * pi_q.raw);

        return { vd * o.c - vq * o.s, vd * o.s + vq * o.c };
    }

    // Задание тока по оси d для серворежима: ослабление поля и рассеивание энергии
    // торможения. Вызывается перед step(), использует напряжения и токи прошлого периода.
    // p_allow — мощность, которую сейчас можно вернуть в шину, Вт (Ctl::run_step).
    constexpr float id_ref(const FocCfg &c, float w_e, float vbus, float p_allow)
    {
        // Ослабление поля: держим запрошенное напряжение чуть ниже предела.
        //
        // Отрицательный ток d снижает нужное напряжение, только пока поток не погашен
        // (id > −ψ/L); дальше оно снова растёт. Где эта граница на самом деле, по параметрам
        // точно не узнать: у мотора платы на скорости поток гасится при −0,68 А, а по
        // параметрам — при −0,87 А. Признак есть в самом контуре: напряжение q того же знака,
        // что скорость, — поток ещё не погашен. Если напряжения не хватает, а знак уже другой,
        // ток d слишком велик — его надо убавлять, а не прибавлять.
        const float vmax  = c.u_max * vbus;
        const float z     = std::max(std::fabs(w_e) * c.l, c.r);
        const float room  = (c.fw_w_dt / z) * (0.95f * vmax - v_req); // < 0 — напряжения не хватает
        const bool  past  = vq * w_e <= 0.0f;                         // поток погашен или перекрыт
        id_fw = std::clamp(id_fw + (room < 0.0f && past ? -room : room), -c.fw_i_max, 0.0f);
        // Предел для тока рассеивания (он может быть и левее границы — пока хватает напряжения).
        id_lim = std::clamp(id_lim - (room < 0.0f && !past ? 0.0f : room), -c.burn_i_max, 0.0f);

        // Рассеивание: мощность из моста в мотор без потерь в меди от тока d.
        // Отрицательная — энергия идёт в шину; излишек сжигаем в обмотках током d.
        const float p     = vd * id + vq * iq - c.r * id * id;
        const float need  = -p - p_allow;
        const float burn  = need > 0.0f ? std::min(std::sqrt(need * c.inv_r), c.burn_i_max) : 0.0f;
        id_burn += 0.2f * (burn - id_burn);

        // Оба тока направлены в минус по оси d: берём больший по модулю, но не дальше того,
        // на что хватает напряжения.
        return std::min(std::max(-id_burn, id_lim), id_fw);
    }
};

// ------------------------------------------------------------------ модулятор

// Регистры сравнения четырёх плеч: [0] = A+, [1] = A−, [2] = B+, [3] = B−.
using PwmDuty = std::array<uint16_t, 4>;

// Расчёт — в целых числах, в единицах 1/65536 отсчёта таймера: у ядра нет команд выбора
// меньшего и большего для float, и каждое сравнение там — четыре такта, а здесь — два.
struct PwmMod {
    std::array<uint16_t, 4> res{}; // дробные остатки скважностей (дизеринг первого порядка)

    static constexpr float UNIT = 65536.0f; // единиц на отсчёт таймера

    constexpr void reset() { res.fill(0); }

    // Напряжения обмоток, приведённые к единицам модулятора: доля питания (−1…1) × период
    // таймера × unit; mid и top — половина периода и наибольшая скважность плеча в тех же
    // единицах. Итог — регистры сравнения.
    //
    // Симметричная модуляция d = 0,5 ± u/2 со сдвигом общего уровня вниз у предела:
    // верхнее плечо не выше top (окно для замера тока), нижнее = верхнее − |u|.
    constexpr PwmDuty compute(Vec2 x, int32_t mid, int32_t top)
    {
        PwmDuty d{};
        winding(static_cast<int32_t>(x.a), mid, top, 0, d);
        winding(static_cast<int32_t>(x.b), mid, top, 2, d);
        return d;
    }

    // То же по долям питания, наибольшей скважности и периоду таймера (тесты, проверки).
    constexpr PwmDuty compute(Vec2 u, float d_max, float ar)
    {
        const float k = ar * UNIT;
        return compute({ u.a * k, u.b * k }, static_cast<int32_t>(0.5f * k), static_cast<int32_t>(d_max * k));
    }

private:
    constexpr void winding(int32_t x, int32_t mid, int32_t top, unsigned n, PwmDuty &d)
    {
        const int32_t mag = x < 0 ? -x : x;
        const int32_t hi  = std::min(mid + (mag >> 1), top);
        const int32_t lo  = std::max<int32_t>(hi - mag, 0);
        d[n]     = quant(x < 0 ? lo : hi, res[n]);
        d[n + 1] = quant(x < 0 ? hi : lo, res[n + 1]);
    }

    static constexpr uint16_t quant(int32_t v, uint16_t &r)
    {
        const uint32_t acc = static_cast<uint32_t>(v) + r;
        r = static_cast<uint16_t>(acc);
        return static_cast<uint16_t>(acc >> 16);
    }
};

// Нулевое напряжение — ровно половина периода на всех плечах; предел — верх не выше d_max.
static_assert(PwmMod{}.compute({ 0.0f, 0.0f }, 0.9f, 640.0f) == PwmDuty{ 320, 320, 320, 320 });
static_assert(PwmMod{}.compute({ 1.0f, -1.0f }, 0.875f, 640.0f) == PwmDuty{ 560, 0, 0, 560 });
