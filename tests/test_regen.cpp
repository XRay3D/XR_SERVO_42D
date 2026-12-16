// Тестовый ход «туда-обратно» на скоростях, где ЭДС мотора выше напряжения питания, и с
// ускорением больше того, что мотор может: разные моторы и напряжения питания.
//
// Что проверяется: нет аварий (перенапряжение при торможении, ошибка слежения), шина не
// подходит к порогу, задание не убегает от мотора, ход не проскакивает свои концы.
// Параметры мотора в прошивке — те же, что у модели: так их и задают калибровка и Tune.
// Отдельно — случаи, где мотор модели отличается от параметров (kl, kpsi): у настоящего мотора
// индуктивность на скорости не та, что измерена на стоящем (плата, 14.12.2026: 4,3 мГн против
// 3,37), и контур, рассчитанный на точные параметры, на торможении разгонял мотор.
#include "check.hpp"
#include "core/ctl.hpp"
#include "core/params.hpp"
#include "hal_host.hpp"
#include "sim_rig.hpp"
#include <algorithm>
#include <numbers>

namespace {

struct Case {
    const char *name;
    double r, l, psi, j; // Ом, Гн, В·с, кг·м²
    int    i_max_ma;
    double v_supply;
    int    rpm, acc, dist; // Test vel, Test acc, Test dist (сотые оборота)
    double kl = 1.0, kpsi = 1.0; // индуктивность и поток мотора модели относительно параметров
    double lag_deg = 0.0, lag_us = 0.0; // отставание потока от ротора у мотора модели: градусы, мкс
    bool   lag_known = false;           // …и записано ли оно в параметры (Flux lag, Flux delay)
    double v_d2 = 30.4;                 // штатный диод шины D2 (SMF26A): напряжение пробоя, В; 0 — нет
    double v_tvs = 0.0;                 // припаянный вдобавок SMCJ24A; 0 — нет
};

// Момент на ампер — pp·psi; у всех 50 пар полюсов.
constexpr Case CASES[] = {
    // Мотор платы 12.12.2026 (R 2,55 Ом, L 3,44 мГн, поток 2,94 мВб) с настройками, на которых
    // до исправления каждый ход кончался аварией по перенапряжению.
    { "плата, 24 В, 3000 об/мин", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 24.0, 3000, 4000, 300 },
    { "плата, короткий ход", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 24.0, 3000, 5000, 50 },
    { "плата, инерция ×4", 2.551, 3.44e-3, 2.942e-3, 4 * 4.74e-6, 1598, 24.0, 2000, 2000, 500 },
    { "плата, 12 В", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 12.0, 3000, 4000, 300 },
    // Типовой 42-й мотор модели.
    { "модель по умолчанию", 1.8, 3.0e-3, 0.167 / 50, 5.4e-6, 1600, 24.0, 3000, 4000, 300 },
    // Низкоомный 2 А.
    { "1,1 Ом / 1,8 мГн, 2 А", 1.1, 1.8e-3, 2.2e-3, 5.4e-6, 2000, 24.0, 3000, 5000, 300 },
    // Высокоомный 0,4 А: ЭДС выше питания уже с ~350 об/мин.
    { "30 Ом / 37 мГн, 0,4 А", 30.0, 37e-3, 13e-3, 3.5e-6, 400, 24.0, 3000, 4000, 300 },
    // 57-й мотор с тяжёлым ротором.
    { "0,9 Ом / 2,5 мГн, 3 А, 57 мм", 0.9, 2.5e-3, 6.0e-3, 3.0e-5, 3000, 24.0, 2000, 3000, 300 },
    // Мотор платы 14.12.2026 на 21 В: параметры после калибровки, а индуктивность у мотора
    // на скорости больше (до исправления — разнос за 3300 об/мин и авария по ошибке слежения).
    { "плата, L мотора ×1,28", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 21.4, 3000, 4000, 300, 1.28, 1.0 },
    { "плата, L мотора ×1,5", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 21.4, 3000, 4000, 300, 1.5, 1.0 },
    { "плата, L мотора ×0,8", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 24.0, 3000, 4000, 300, 0.8, 1.0 },
    { "плата, поток мотора ×0,8", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 21.4, 3000, 4000, 300, 1.0, 0.8 },
    { "плата, поток мотора ×1,15", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 24.0, 3000, 1000, 300, 1.0, 1.15 },
    // Поток отстаёт от ротора (потери в стали; у мотора платы — 8° и 4 мкс). Без поправки ток
    // рассеивания тормозит мотор рывками; аварий при этом быть не должно. С поправкой — как у
    // мотора без отставания.
    { "плата, поток отстаёт, поправки нет", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 21.4, 3000, 1000, 300, 1.28, 1.0, 8.0, 4.0, false },
    { "плата, поток отстаёт, поправка есть", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 21.4, 3000, 1000, 300, 1.28, 1.0, 8.0, 4.0, true },
    { "плата, поток отстаёт, поправка, 4000", 2.208, 3.37e-3, 2.942e-3, 4.75e-6, 2000, 21.4, 3000, 4000, 300, 1.28, 1.0, 8.0, 4.0, true },
    // Крайние значения пробоя D2, диод сгорел в обрыв (ход хуже, но без аварий) и припаянный
    // вдобавок SMCJ24A.
    { "плата, D2 28,9 В", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 24.0, 3000, 4000, 300, 1.0, 1.0, 0.0, 0.0, false, 28.9 },
    { "плата, D2 31,9 В", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 24.0, 3000, 4000, 300, 1.0, 1.0, 0.0, 0.0, false, 31.9 },
    { "плата, D2 нет", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 24.0, 3000, 4000, 300, 1.0, 1.0, 0.0, 0.0, false, 0.0 },
    { "плата, SMCJ24A", 2.551, 3.44e-3, 2.942e-3, 4.74e-6, 1598, 24.0, 3000, 4000, 300, 1.0, 1.0, 0.0, 0.0, false, 30.4, 28.1 },
    { "плата, 1000 об/с², инерция ×4", 2.551, 3.44e-3, 2.942e-3, 4 * 4.74e-6, 1598, 24.0, 3000, 1000, 2000 },
};

void run_case(const Case &k)
{
    section(k.name);
    host::reset();
    params::set_defaults();
    params::set(P_I_MAX, k.i_max_ma, false);
    params::set(P_I_CONT, std::min(k.i_max_ma, 1200), false);
    params::set(P_R_MOHM, static_cast<int>(std::lround(k.r * 1e3)), false);
    params::set(P_L_10UH, static_cast<int>(std::lround(k.l * 1e5)), false);
    params::set(P_FLUX, static_cast<int>(std::lround(k.psi * 1e6)), false);
    const double accel_a = 50 * k.psi / (2 * std::numbers::pi * k.j); // (об/с²)/А
    params::set(P_ACCEL_A, static_cast<int>(std::lround(accel_a)), false);
    params::set(P_TEST_VEL, k.rpm, false);
    params::set(P_TEST_ACC, k.acc, false);
    params::set(P_TEST_DIST, k.dist, false);
    if (k.lag_known) {
        params::set(P_FLUX_LAG, static_cast<int>(std::lround(k.lag_deg * 10)), false);
        params::set(P_FLUX_DLY, static_cast<int>(std::lround(k.lag_us)), false);
    }

    Rig rig;
    rig.m          = Motor{};
    rig.init_bare();
    rig.m.r        = k.r;
    rig.m.l        = k.l * k.kl;
    rig.m.psi      = k.psi * k.kpsi;
    rig.m.j        = k.j;
    rig.m.flux_lag   = k.lag_deg * std::numbers::pi / 180.0;
    rig.m.flux_delay = k.lag_us * 1e-6;
    rig.m.v_supply = k.v_supply;
    rig.m.v_d2     = k.v_d2;
    rig.m.v_tvs    = k.v_tvs;
    rig.m.vbus     = k.v_supply - rig.m.v_diode;
    rig.vbus_meas  = rig.m.vbus;
    rig.substeps   = 16;
    rig.ideal_lut();
    g_ctl.calibrated = true;
    g_ctl.req_enable = true;
    rig.run(0.3);
    CHECK(g_ctl.state == ctl::State::run);

    const double ov    = static_cast<double>(g_ctl.cfg().ov_limit);
    const double dist  = k.dist * 0.01;
    const double start = rig.m.turns();
    double       vmax = 0, emax = 0, lo = 0, hi = 0, wmax = 0;
    int          passes = 0;
    bool         moving = false;
    g_ctl.request_test(ctl::TestReq::move);
    // Три секунды или шесть ходов — что раньше.
    for (long n = static_cast<long>(3.0 / rig.period); n > 0 && passes < 6; n--) {
        rig.tick();
        if (g_ctl.state != ctl::State::run)
            break;
        const double pos = rig.m.turns() - start;
        vmax = std::max(vmax, rig.m.vbus);
        emax = std::max(emax, std::fabs(g_ctl.pos_err * 360.0));
        wmax = std::max(wmax, std::fabs(rig.m.w) / (2 * std::numbers::pi));
        lo   = std::min(lo, pos);
        hi   = std::max(hi, pos);
        const bool now = g_ctl.cmdf.moving();
        if (moving && !now)
            passes++;
        moving = now;
    }
    std::printf("  ходов %d, скорость до %.0f об/мин, шина до %.2f В (порог %.1f), ошибка до %.2f°, "
                "положение %.3f…%.3f об.\n",
                passes, wmax * 60, vmax, ov, emax, lo, hi);
    CHECK(g_ctl.faults == 0 && g_ctl.state == ctl::State::run);
    CHECK(passes >= 2);                 // ходы идут, а не висят
    CHECK(vmax <= ov - (k.v_d2 > 0.0 ? 1.5 : 0.5)); // до порога аварии остаётся запас
    // При неточных параметрах тормозной путь рассчитан неверно: мотор тормозит слабее, чем
    // ждал генератор, отстаёт и может проскочить конец хода. Это допустимо — требуется только,
    // чтобы не было аварий, разноса и перенапряжения.
    const bool exact = k.kl == 1.0 && k.kpsi == 1.0 && k.lag_deg == 0.0 && k.v_d2 > 0.0;
    CHECK_ABS_LE(emax, exact ? 3.6 : 7.2);   // Err limit по умолчанию — 3,6°
    const double over = exact ? 0.02 : 0.5;
    CHECK(lo >= -over && hi <= dist + over); // концы хода не проскакивает
    CHECK(wmax * 60 <= k.rpm * 1.06);        // мотор не разгоняется сверх заданной скорости

    g_ctl.req_test = ctl::TestReq::stop;
    CHECK(rig.run_until([] { return g_ctl.test.mode == ctl::Test::off; }, 2.0));
    CHECK(g_ctl.faults == 0);
}

} // namespace

// Нагрев штатного диода D2: минута ходов без пауз с тяжёлой нагрузкой. Средняя мощность в нём
// за любые пять секунд не выше предела, ходы идут без аварий.
void run_d2_heat()
{
    section("нагрев D2: ходы без пауз, инерция ×4");
    host::reset();
    host::en_pin = true;
    params::set_defaults();
    params::set(P_R_MOHM, 2551, false);
    params::set(P_L_10UH, 344, false);
    params::set(P_FLUX, 2942, false);
    const double j = 4 * 4.74e-6;
    params::set(P_ACCEL_A, static_cast<int>(std::lround(50 * 2.942e-3 / (2 * std::numbers::pi * j))), false);
    params::set(P_I_CONT, 1600, false);
    params::set(P_TEST_VEL, 2500, false);
    params::set(P_TEST_ACC, 1000, false);
    params::set(P_TEST_DIST, 500, false);
    params::set(P_TEST_PAUSE, 0, false);
    Rig rig;
    rig.m = Motor{};
    rig.init_bare();
    rig.m.r = 2.551, rig.m.l = 3.44e-3, rig.m.psi = 2.942e-3, rig.m.j = j;
    rig.substeps = 8;
    rig.ideal_lut();
    g_ctl.calibrated = true;
    g_ctl.req_enable = true;
    rig.run(0.3);
    g_ctl.request_test(ctl::TestReq::move);
    double worst = 0.0, e0 = 0.0, emax = 0.0;
    for (int n = 0; n < 12 && g_ctl.state == ctl::State::run; n++) {
        for (long t = std::lround(5.0 / rig.period); t > 0; t--) {
            rig.tick();
            emax = std::max(emax, std::fabs(g_ctl.pos_err * 360.0));
        }
        const double p = (rig.m.e_d2 - e0) / 5.0;
        e0             = rig.m.e_d2;
        if (n > 0) // первые пять секунд — разовый запас по нагреву
            worst = std::max(worst, p);
    }
    std::printf("  в диоде в среднем до %.2f Вт, наибольшая %.0f Вт, всего %.1f Дж; оценка прошивки %.2f Вт, "
                "ошибка до %.2f°\n",
                worst, rig.m.p_d2, rig.m.e_d2, static_cast<double>(g_ctl.regen_avg), emax);
    CHECK(g_ctl.faults == 0 && g_ctl.state == ctl::State::run);
    CHECK(worst <= 0.3); // 0,2 Вт всплесков и часть постоянного Regen max
    CHECK(worst > 0.05); // диод действительно работает
}

int main()
{
    for (const Case &k : CASES)
        run_case(k);
    run_d2_heat();
    return finish();
}
