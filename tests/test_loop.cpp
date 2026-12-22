// Сквозная проверка на модели мотора: загрузка, калибровка, измерение инерции,
// слежение за шагами, защиты, разомкнутый режим, сохранение между перезагрузками.
#include "check.hpp"
#include "core/app.hpp"
#include "core/ctl.hpp"
#include "core/enc_lut.hpp"
#include "core/params.hpp"
#include "hal_host.hpp"
#include "sim_rig.hpp"
#include <numbers>

using ctl::State;
namespace flt = ctl::flt;

static Rig rig;

static bool state_is(State s) { return g_ctl.state == s; }

// Наибольшая ошибка таблицы коррекции относительно истинного угла модели, градусы.
// Электрический ноль таблицы произволен в пределах механического оборота / pp — он
// исключается сравнением электрического угла.
static double lut_error_deg()
{
    double worst = 0;
    for (unsigned raw = 0; raw < 16384; raw += 13) {
        double truth = rig.m.true_turns_for_raw(raw / 16384.0);
        double got   = g_enc_lut.apply(static_cast<uint16_t>(raw)).turns();
        double e     = (got - truth) * rig.m.pp; // электрические обороты
        e -= std::round(e);
        worst = std::max(worst, std::fabs(e) / rig.m.pp);
    }
    return worst * 360.0;
}

struct MoveResult {
    double max_err_deg = 0, final_err_deg = 0, max_vbus = 0, max_current = 0;
    bool   fault = false;
};

// Ход «как от ЧПУ»: трапеция скорости шагами. Ошибки — по истинному положению вала модели.
// SETTLE_S — сколько ждать после последнего шага, прежде чем мерить конечную ошибку.
static MoveResult move(double revs, double rpm, double acc_rps2, double SETTLE_S = 0.3)
{
    const double spr = g_par[P_STEPS_REV];
    StepGen      g;
    MoveResult   res;
    g.move(revs * spr, rpm / 60.0 * spr, acc_rps2 * spr);
    const double start = rig.m.turns();
    long         after = 0;
    while (after < SETTLE_S / rig.period) {
        const int32_t n = g.tick(rig.period);
        rig.tick(n, g.age);
        res.max_err_deg = std::max(res.max_err_deg, std::fabs(g_ctl.pos_err * 360.0));
        res.max_vbus    = std::max(res.max_vbus, rig.m.vbus);
        res.max_current = std::max(res.max_current, std::hypot(rig.m.ia, rig.m.ib));
        if (g.done())
            after++;
        if (state_is(State::fault)) {
            res.fault = true;
            break;
        }
    }
    res.final_err_deg = (rig.m.turns() - start - revs) * 360.0;
    return res;
}

static bool wait_job(double timeout)
{
    return rig.run_until([] { return app::last_result() != app::Last::in_progress; }, timeout) &&
           app::last_result() == app::Last::ok;
}

static void test_calibration(int enc_dir, double j_scale)
{
    host::reset();
    host::en_pin = true; // вход EN не подключён: при настройке по умолчанию мотор разрешён
    rig.init_app();
    rig.m.enc_dir = enc_dir;
    rig.m.j *= j_scale;
    rig.m.th = 1.234; // произвольное начальное положение
    rig.substeps = 16;

    rig.run(0.3);
    CHECK(state_is(State::off));       // без калибровки серворежим не включается
    CHECK(!g_ctl.calibrated && g_ctl.faults == 0);
    CHECK_NEAR(g_ctl.off_a, 2048 + 7, 1.0);
    CHECK_NEAR(g_ctl.off_b, 2048 - 11, 1.0);
    CHECK_ABS_LE(std::hypot(rig.m.ia, rig.m.ib), 0.02); // «свободен»: ток нулевой

    CHECK(app::command(app::cmd_calibrate) == app::Result::ok);
    CHECK(app::command(app::cmd_calibrate) == app::Result::busy);
    const bool ok = wait_job(90.0);
    CHECK(ok);
    if (!ok) {
        std::printf("  калибровка: этап %d, ошибка %d\n", static_cast<int>(app::g_status.cal_stage),
                    static_cast<int>(app::g_status.cal_error));
        return;
    }
    CHECK(app::g_status.cal_stage == app::CalStage::ok);
    CHECK(g_par[P_POLE_PAIRS] == 50);
    CHECK_NEAR(g_par[P_R_MOHM], rig.m.r * 1e3, 0.08 * rig.m.r * 1e3);
    CHECK_NEAR(g_par[P_L_10UH], rig.m.l * 1e5, 0.12 * rig.m.l * 1e5);
    CHECK_ABS_LE(lut_error_deg(), 0.06);
    CHECK_NEAR(app::g_status.cal_nonlin, 60, 20); // 0,5° + 0,2° + 0,05° в модели
    std::printf("  dir %+d: R %.2f Ом, L %.2f мГн, ошибка таблицы %.3f°, нелинейность %.2f°, гистерезис %.2f°\n",
                enc_dir, g_par[P_R_MOHM] * 1e-3, g_par[P_L_10UH] * 1e-2, lut_error_deg(),
                app::g_status.cal_nonlin * 0.01, app::g_status.cal_hyst * 0.01);

    // После калибровки привод включается сам (EN разрешён) и держит положение.
    rig.run(0.3);
    CHECK(state_is(State::run) && g_ctl.calibrated);
}

int main()
{
    section("калибровка, прямое направление энкодера");
    test_calibration(+1, 1.0);

    section("измерение инерции");
    const double k_true = rig.m.pp * rig.m.psi / rig.m.j / (2 * std::numbers::pi);
    const double tune_from = rig.m.turns();
    CHECK(app::command(app::cmd_tune) == app::Result::ok);
    CHECK(app::g_status.tune == app::Tune::running);
    CHECK(app::command(app::cmd_jog_pos) == app::Result::busy);
    CHECK(rig.run_until([] { return app::g_status.tune != app::Tune::running; }, 10.0));
    CHECK(app::g_status.tune == app::Tune::ok);
    rig.run(0.2);
    CHECK_NEAR(g_par[P_ACCEL_A], k_true, 0.05 * k_true);
    CHECK_NEAR(g_par[P_FLUX], rig.m.psi * 1e6, 0.03 * rig.m.psi * 1e6);
    CHECK_NEAR(g_par[P_COG_AMP], rig.m.m_detent / (rig.m.pp * rig.m.psi) * 1e3, 8.0);
    CHECK(g_par[P_COG_PH] <= 5 || g_par[P_COG_PH] >= 355); // в модели момент −M·sin(4·θэл)
    CHECK(state_is(State::run));
    std::printf("  ускорение на ампер: измерено %u, истинное %.0f (об/с²)/А; поток %u мкВб; фикс. момент %u мА, %u°\n",
                g_par[P_ACCEL_A], k_true, g_par[P_FLUX], g_par[P_COG_AMP], g_par[P_COG_PH]);
    // После Tune вал — там же, где стоял: толчок идёт в одну сторону, без возврата повторные
    // Tune уводили бы ось к концу хода.
    std::printf("  вал после Tune: %+.4f оборота от исходной точки\n", rig.m.turns() - tune_from);
    CHECK_ABS_LE(rig.m.turns() - tune_from, 0.01);

    section("Tune на собранной оси: трение, вес, инерция");
    {
        // Постоянный момент (трение, вес оси) Tune вычитает: разгон и выбег сравниваются по
        // наклону скорости. Если первый замер (0,15·Imax = 0,24 А) вал не трогает, Tune
        // повторяет с 0,48 и 0,96 А. Момент на ампер модели — 0,167 Н·м/А.
        struct Load {
            const char *name;
            double      coulomb, load, jmul; // Н·м, Н·м, множитель инерции
            double      visc = 0.0;          // вязкое трение, Н·м·с/рад (густая смазка винта)
        };
        const auto saved = g_par; // дальше тесты — на голом моторе, с его Tune
        const Motor m0   = rig.m;
        for (const Load &l : { Load{ "трение 0,3 А", 0.05, 0.0, 1.0 }, Load{ "трение 0,7 А", 0.12, 0.0, 1.0 },
                               Load{ "вес против хода 0,2 А", 0.004, 0.035, 1.0 },
                               Load{ "вес по ходу 0,2 А", 0.004, -0.035, 1.0 },
                               Load{ "инерция ×20, трение 0,15 А", 0.025, 0.0, 20.0 },
                               // Трение растёт со скоростью: 0,4 А на месте и ещё 0,12 А на 10 об/с
                               // (ось с густой смазкой, 22.12.2026): разгон идёт по кривой.
                               Load{ "трение 0,4 А + вязкое", 0.067, 0.0, 1.0, 3.2e-4 },
                               // То же, но ток замера едва больше трения на конечной скорости:
                               // толчок добирает её по затухающей кривой.
                               Load{ "трение 0,36 А + вязкое", 0.060, 0.0, 1.0, 2.2e-4 },
                               // Как у оси 22.12.2026: 0,33 А на месте и 0,5 А на 10 об/с. Быстрый
                               // толчок идёт в основном на малой скорости, второй участок — на
                               // большой: без учёта роста трения выходило +55 %.
                               Load{ "трение 0,33 А, сильное вязкое", 0.055, 0.0, 1.0, 4.5e-4 } }) {
            rig.m.m_coulomb = l.coulomb;
            rig.m.b_visc    = l.visc > 0.0 ? l.visc : m0.b_visc;
            rig.m.m_load    = l.load;
            rig.m.j         = m0.j * l.jmul;
            rig.run(0.3);
            const double k = rig.m.pp * rig.m.psi / rig.m.j / (2 * std::numbers::pi);
            const double from = rig.m.turns();
            CHECK(app::command(app::cmd_tune) == app::Result::ok);
            CHECK(rig.run_until([] { return app::g_status.tune != app::Tune::running; }, 30.0));
            CHECK(app::g_status.tune == app::Tune::ok);
            rig.run(0.2);
            std::printf("  %-28s ток замера %.2f·Imax, ускорение на ампер %5u (истинное %5.0f, %+.1f %%), поток %u мкВб (%+.1f %%)\n",
                        l.name, static_cast<double>(g_ctl.ident_frac), g_par[P_ACCEL_A], k, (g_par[P_ACCEL_A] / k - 1) * 100,
                        g_par[P_FLUX], (g_par[P_FLUX] / (rig.m.psi * 1e6) - 1) * 100);
            CHECK_NEAR(g_par[P_ACCEL_A], k, 0.08 * k);
            CHECK_NEAR(g_par[P_FLUX], rig.m.psi * 1e6, 0.05 * rig.m.psi * 1e6);
            CHECK_ABS_LE(rig.m.turns() - from, 0.01); // вал вернулся
            CHECK(state_is(State::run) && g_ctl.faults == 0);
        }
        rig.m = Motor(m0);
        rig.m.w = 0.0;
        for (unsigned id : { P_ACCEL_A, P_FLUX, P_COG_AMP, P_COG_PH })
            params::set(id, saved[id], false);
        rig.run(0.3);
    }

    section("слежение за шагами");
    {
        const ctl::Position p0 = g_ctl.position();
        MoveResult a = move(2.0, 600, 100);
        CHECK(!a.fault);
        CHECK_ABS_LE(a.max_err_deg, 1.0);
        CHECK_ABS_LE(a.final_err_deg, 0.05);
        MoveResult b = move(-5.0, 1500, 300);
        CHECK(!b.fault);
        CHECK_ABS_LE(b.max_err_deg, 2.5);
        CHECK_ABS_LE(b.final_err_deg, 0.05);
        MoveResult c = move(0.01, 30, 20); // 32 шага
        CHECK_ABS_LE(c.final_err_deg, 0.05);
        std::printf("  600 об/мин: ошибка до %.2f°, в конце %.3f°; 1500 об/мин: до %.2f°, в конце %.3f°\n",
                    a.max_err_deg, a.final_err_deg, b.max_err_deg, b.final_err_deg);
        CHECK(g_ctl.in_pos);
        const ctl::Position p = g_ctl.position();
        CHECK(p.cmd - p0.cmd == static_cast<int32_t>(std::lround((2.0 - 5.0 + 0.01) * 3200)));
        CHECK(std::abs(p.actual - p.cmd) <= 1);
    }

    section("сохранение и перезагрузка");
    CHECK(app::command(app::cmd_save) == app::Result::ok);
    CHECK(wait_job(1.0));
    {
        const uint16_t k = g_par[P_ACCEL_A];
        const double   th = rig.m.th, vb = rig.m.vbus;
        rig.init_app(); // «перезагрузка»: flash тот же
        rig.m.th   = th;
        rig.m.vbus = vb;
        rig.substeps = 16;
        rig.run(0.3);
        CHECK(app::g_status.params_valid && g_par[P_ACCEL_A] == k && g_ctl.calibrated);
        CHECK(state_is(State::run));
        CHECK_ABS_LE(lut_error_deg(), 0.06);
        MoveResult a = move(1.0, 600, 100);
        CHECK(!a.fault);
        CHECK_ABS_LE(a.final_err_deg, 0.05);
    }

    section("торможение с большой инерцией: напряжение шины");
    {
        rig.m.j *= 4.0;
        params::set(P_ACCEL_A, g_par[P_ACCEL_A] / 4, false);
        rig.run(0.05);
        MoveResult a = move(5.0, 1500, 300);
        CHECK(!a.fault);
        CHECK_ABS_LE(a.max_vbus, 32.0);
        CHECK_ABS_LE(a.final_err_deg, 0.05);
        std::printf("  шина до %.1f В, ток до %.2f А, ошибка до %.2f°\n", a.max_vbus, a.max_current, a.max_err_deg);
        rig.m.j /= 4.0;
        params::set(P_ACCEL_A, g_par[P_ACCEL_A] * 4, false);
        rig.run(0.05);
    }

    section("вход EN и режим отключения");
    host::en_pin = false;
    rig.run(0.05);
    CHECK(state_is(State::off));
    CHECK_ABS_LE(std::hypot(rig.m.ia, rig.m.ib), 0.03);
    rig.tick(100); // шаги при отключённом моторе не копятся
    host::en_pin = true;
    rig.run(0.1);
    CHECK(state_is(State::run));
    CHECK_ABS_LE(g_ctl.pos_err * 360, 0.1);

    section("защиты");
    // Заклиненный вал: ошибка слежения.
    {
        rig.m.locked = true; // вал «в тисках»
        MoveResult a = move(1.0, 600, 100);
        CHECK(a.fault && g_ctl.faults == flt::FOLLOW);
        rig.run(0.002);
        CHECK(host::alarm); // выход аварии активен (высокий уровень открывает транзистор)
        rig.m.locked = false;
        rig.run(0.05);
        CHECK_ABS_LE(std::hypot(rig.m.ia, rig.m.ib), 0.05); // мост в тормозе, ток спал
        host::en_pin = false; // сброс аварии повторным включением EN
        rig.run(0.02);
        host::en_pin = true;
        rig.run(0.1);
        CHECK(g_ctl.faults == 0 && state_is(State::run) && !host::alarm);
    }
    // Пропал магнит энкодера.
    rig.m.enc_no_magnet = true;
    rig.run(0.01);
    CHECK(state_is(State::fault) && g_ctl.faults == flt::ENC_MAGNET);
    rig.m.enc_no_magnet = false;
    CHECK(app::command(app::cmd_clear_fault) == app::Result::ok);
    rig.run(0.1);
    CHECK(state_is(State::run));
    // Одиночные сбои чтения энкодера привод переживает.
    for (int k = 0; k < 2000; k++) {
        rig.parity_error = k % 50 < 3;
        rig.tick();
    }
    rig.parity_error = false;
    CHECK(state_is(State::run) && g_ctl.enc_errors >= 100);
    // Просадка питания.
    rig.m.v_supply = 6.0;
    rig.run(0.3);
    CHECK(state_is(State::fault) && (g_ctl.faults & flt::UNDERVOLT));
    rig.m.v_supply = 24.0;
    rig.run(0.2);
    app::command(app::cmd_clear_fault);
    rig.run(0.1);
    CHECK(state_is(State::run));
    // Перенапряжение на входе.
    rig.m.v_supply = 36.0;
    rig.run(0.05);
    CHECK(state_is(State::fault) && (g_ctl.faults & flt::OVERVOLT));
    rig.m.v_supply = 24.0;
    rig.m.vbus     = 23.5;
    rig.run(0.05);
    app::command(app::cmd_clear_fault);
    rig.run(0.1);
    CHECK(state_is(State::run));

    section("тестовый ход из меню");
    {
        const double start = rig.m.turns();
        CHECK(app::command(app::cmd_test_move) == app::Result::ok);
        rig.run(0.6);
        CHECK(g_ctl.test.mode == ctl::Test::move);
        double far = 0;
        for (int k = 0; k < 60000; k++) {
            rig.tick();
            far = std::max(far, std::fabs(rig.m.turns() - start));
        }
        CHECK_NEAR(far, g_par[P_TEST_DIST] * 0.01, 0.01);
        app::command(app::cmd_stop);
        CHECK(rig.run_until([] { return g_ctl.test.mode == ctl::Test::off; }, 2.0));
        CHECK(state_is(State::run) && g_ctl.faults == 0);
    }

    section("разомкнутый режим");
    {
        host::en_pin = false;
        rig.run(0.05);
        CHECK(params::set(P_MODE, 1, g_ctl.drive_on()) == params::SetResult::ok);
        host::en_pin = true;
        rig.run(0.5);
        CHECK(state_is(State::open));
        CHECK_NEAR(std::hypot(rig.m.ia, rig.m.ib), g_par[P_I_OPEN] * 1e-3, 0.05);
        MoveResult a = move(1.0, 300, 50);
        CHECK(!a.fault);
        CHECK_ABS_LE(a.final_err_deg, 0.3); // точность разомкнутого микрошага
        host::en_pin = false;
        rig.run(0.05);
        params::set(P_MODE, 0, false);
    }

    section("калибровка, обратное направление энкодера, тяжёлая нагрузка");
    test_calibration(-1, 5.0);
    {
        // Инерция впятеро больше той, под которую настроен контур скорости. Без Tune вал в
        // модели не встаёт, а качается около цели на ±0,5° с периодом около секунды, так что
        // ошибку в конце хода проверять бессмысленно (раньше проверка проходила или нет в
        // зависимости от того, на какой момент качания выпадал замер). После Tune — стоит.
        CHECK(app::command(app::cmd_tune) == app::Result::ok);
        CHECK(rig.run_until([] { return app::g_status.tune != app::Tune::running; }, 20.0));
        CHECK(app::g_status.tune == app::Tune::ok);
        rig.run(0.5);
        MoveResult a = move(1.0, 300, 50);
        CHECK(!a.fault);
        CHECK_ABS_LE(a.final_err_deg, 0.05);
        // …и стоит дальше: за следующую секунду не уходит.
        const double hold = rig.m.turns();
        double       drift = 0.0;
        for (int k = 0; k < 100; k++) {
            rig.run(0.01);
            drift = std::max(drift, std::fabs(rig.m.turns() - hold) * 360.0);
        }
        CHECK_ABS_LE(drift, 0.05);
    }

    section("повторная калибровка при включённом моторе");
    // Команда приходит, пока в обмотках есть ток. Калибровка обязана дождаться, пока он спадёт:
    // иначе её первая проверка обмотки принимает остаток тока за неисправность.
    for (int variant = 0; variant < 4; variant++) {
        // 0: серворежим, удержание; 1: разомкнутый режим, ток удержания I open;
        // 2 и 3: то же при Off mode = Brake.
        const bool open = variant & 1;
        host::en_pin = false;
        rig.run(0.05);
        params::set(P_MODE, open, false);
        params::set(P_OFF_MODE, variant >> 1, false);
        host::en_pin = true;
        rig.run(0.5);
        CHECK(state_is(open ? State::open : State::run));
        if (open) {
            // Шагаем, пока вектор тока не встанет так, что в обмотке A ток отрицательный, а в
            // B — заметный: такой остаток проверка обмоток бракует по обоим признакам.
            const long turn = std::lround(g_par[P_STEPS_REV] / rig.m.pp); // шагов на электрический оборот
            for (long k = 0; k < turn && !(rig.m.ia < -0.5 && std::fabs(rig.m.ib) > 0.5); k++) {
                rig.tick(1);
                rig.run(0.01);
            }
            CHECK(rig.m.ia < -0.5 && std::fabs(rig.m.ib) > 0.5);
        }
        CHECK(app::command(app::cmd_calibrate) == app::Result::ok);
        const bool ok = wait_job(90.0);
        CHECK(ok);
        if (!ok)
            std::printf("  вариант %d: этап %d, ошибка %d\n", variant, static_cast<int>(app::g_status.cal_stage),
                        static_cast<int>(app::g_status.cal_error));
        CHECK_ABS_LE(lut_error_deg(), 0.06);
        rig.run(0.3);
        CHECK(state_is(open ? State::open : State::run) && g_ctl.faults == 0);
    }
    host::en_pin = false;
    rig.run(0.05);
    params::set(P_MODE, 0, false);
    params::set(P_OFF_MODE, 0, false);

    section("калибровка без мотора");
    host::reset();
    host::en_pin = true;
    rig.init_app();
    rig.substeps = 8;
    rig.m.open_circuit = true; // обмотки не подключены
    rig.run(0.3);
    CHECK(app::command(app::cmd_calibrate) == app::Result::ok);
    CHECK(!wait_job(10.0));
    CHECK(app::g_status.cal_stage == app::CalStage::failed && app::g_status.cal_error == cal::Error::coil_a);
    CHECK(state_is(State::off) && !g_ctl.calibrated);

    return finish();
}
