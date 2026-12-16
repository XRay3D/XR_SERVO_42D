// Модули ядра по отдельности: тригонометрия, тракт задания, таблица коррекции,
// построение калибровки, параметры и хранение, модулятор.
#include "check.hpp"
#include "core/angle.hpp"
#include "core/calib.hpp"
#include "core/cmd_filter.hpp"
#include "core/ctl.hpp"
#include "core/foc.hpp"
#include "core/params.hpp"
#include "core/storage.hpp"
#include "hal_host.hpp"
#include <numbers>
#include <random>
#include <vector>

using std::numbers::pi;

static void test_trig()
{
    section("тригонометрия");
    double worst = 0;
    for (uint32_t k = 0; k < 100000; k++) {
        Angle a{ k * 42949u + 12345u };
        double x = a.q / 4294967296.0 * 2 * pi;
        worst = std::max({ worst, std::fabs(sin(a) - std::sin(x)), std::fabs(cos(a) - std::cos(x)) });
    }
    CHECK_ABS_LE(worst, 1e-4);
    CHECK((Angle{ 0xFFFFFFF0u } + Angle{ 0x20u }).q == 0x10u);               // заворот
    CHECK((Angle{ 0x10u } - Angle{ 0xFFFFFFF0u }).as_signed() == 0x20);      // кратчайшая разность
    CHECK((Angle{ 0x02000000u } * 50u).q == 0x64000000u);                    // электрический угол
    CHECK_NEAR(Angle::from_turns(-0.25f).turns(), 0.75, 1e-6);
}

static void test_cmd_filter()
{
    section("тракт задания");
    std::mt19937 rng(1);
    for (auto [n1, n2] : { std::pair{ 1u, 1u }, { 13u, 12u }, { 64u, 64u }, { 5u, 1u } }) {
        CmdFilter f;
        f.config(3200, n1, n2, 25000.0f);
        f.set_position(3, 0.25f);
        const int32_t start = f.position_steps(3200);
        // Случайные шаги в обе стороны, потом тишина на длину фильтра.
        long sum = 0;
        std::uniform_int_distribution<int> d(-20, 20);
        for (int k = 0; k < 200000; k++) {
            int x = d(rng);
            sum += x;
            f.update(x * f.sub);
        }
        for (unsigned k = 0; k < n1 + n2; k++)
            f.update(0);
        // Ни одного шага не потеряно и не добавлено.
        CHECK(f.position_steps(3200) - start == sum);
        CHECK(!f.moving() && f.vel == 0.0f && f.acc == 0.0f);
    }
    // Постоянная скорость: 2 шага за период при 3200 шагов/об и 25 кГц = 15,625 об/с.
    CmdFilter f;
    f.config(3200, 13, 12, 25000.0f);
    CHECK(f.sub == CmdFilter::SUB_MAX);
    for (int k = 0; k < 100; k++)
        f.update(2 * f.sub);
    CHECK_NEAR(f.vel, 15.625, 1e-3);
    CHECK_NEAR(f.acc, 0.0, 1e-3);
    {
        CmdFilter s = f; // сглаженное ускорение затухает с постоянной времени 1 мс
        for (int k = 0; k < 400; k++)
            s.update(2 * s.sub);
        CHECK_NEAR(s.acc_smooth, 0.0, 0.5);
    }
    // Задержка фильтра: (n1 + n2 − 2)/2 периодов.
    const double pos = f.rev * 3200.0 + f.frac_turn() * 3200.0;
    CHECK_NEAR(pos, 2.0 * (100 - (13 + 12 - 2) / 2.0), 1e-2);
    // Отрицательное направление через ноль оборота.
    f.set_position(0, 0.0f);
    for (int k = 0; k < 50; k++)
        f.update(-f.sub);
    CHECK(f.rev == -1 && f.frac >= 0 && f.frac < f.mod);
    // Долей шага столько, чтобы модуль положения поместился в int32 с запасом.
    CmdFilter g;
    g.config(65535, 64, 64, 16000.0f);
    CHECK(g.sub >= 1 && static_cast<int64_t>(g.mod) < (1ll << 30));
}

// Шаги, достроенные по времени: генератор шагов с точными моментами фронтов.
static void test_step_interp()
{
    section("достройка шагов по времени");
    constexpr int32_t SUB = 256;
    // Частота шагов 1,05 от частоты контура: целые шаги за период — «1, 1, …, 2» (биения).
    // Достроенное задание растёт по прямой: приращения за период почти равны.
    for (double rate : { 1.05, 0.37, 2.6, 0.02 }) {
        StepInterp si;
        double   x = 0.3; // положение «как у ЧПУ», шаги
        long     n_total = 0;
        int64_t  out     = 0;
        int32_t  lo = INT32_MAX, hi = INT32_MIN;
        for (int k = 0; k < 4000; k++) {
            const double x1 = x + rate;
            const auto   n  = static_cast<int32_t>(std::floor(x1) - std::floor(x));
            const float  a  = n ? static_cast<float>((x1 - std::floor(x1)) / rate) : 0.0f;
            x = x1;
            n_total += n;
            const int32_t d = si.update(n, a, SUB);
            out += d;
            if (k > 200 && rate > 0.1) {
                lo = std::min(lo, d);
                hi = std::max(hi, d);
            }
            CHECK(out <= static_cast<int64_t>(n_total) * SUB && out >= (static_cast<int64_t>(n_total) - 1) * SUB);
        }
        if (rate > 0.1) // разброс приращения — округление, а не целый шаг
            CHECK(hi - lo <= 2);
        for (int k = 0; k < 200; k++) // остановка: задание доходит ровно до последнего шага
            out += si.update(0, 0.0f, SUB);
        CHECK(out == static_cast<int64_t>(n_total) * SUB);
        std::printf("  %.2f шага за период: приращение %d…%d (1/%d шага), после остановки — ровно %ld шагов\n", rate,
                    rate > 0.1 ? lo : 0, rate > 0.1 ? hi : 0, SUB, n_total);
    }
    // Смена направления и сброс: ничего не теряется.
    StepInterp si;
    int64_t    out = 0;
    for (int k = 0; k < 100; k++)
        out += si.update(1, 0.3f, SUB);
    for (int k = 0; k < 60; k++)
        out += si.update(-2, 0.6f, SUB);
    for (int k = 0; k < 100; k++)
        out += si.update(0, 0.0f, SUB);
    CHECK(out == (100 - 120) * SUB);
}

static void test_enc_lut()
{
    section("таблица коррекции");
    EncLut l;
    l.identity();
    for (unsigned raw = 0; raw < 16384; raw += 7)
        CHECK(l.apply(static_cast<uint16_t>(raw)).q == static_cast<uint32_t>(raw) << 18);
    // Обратное направление и сдвиг: интерполяция через заворот остаётся непрерывной.
    for (unsigned i = 0; i < enc::LUT_SIZE; i++)
        l.t[i] = static_cast<uint16_t>(1000u - (i << 8));
    int32_t worst = 0;
    for (unsigned raw = 0; raw < 16383; raw++) {
        int32_t step = (l.apply(static_cast<uint16_t>(raw + 1)) - l.apply(static_cast<uint16_t>(raw))).as_signed();
        worst = std::max(worst, std::abs(step + (1 << 18)));
    }
    CHECK(worst == 0);
}

// Синтетический калибровочный проход: энкодер с гармониками, мотор с погрешностью
// внутри электрического периода и трением (гистерезис между проходами).
static void test_calib(int dir, unsigned pole_pairs, double offset)
{
    const unsigned n = pole_pairs * 4;
    auto enc_of = [&](double mech) { // истинный угол (обороты) → показание энкодера (обороты)
        double a = dir * mech + offset;
        return a + 0.5 / 360 * std::sin(2 * pi * a + 0.3) + 0.2 / 360 * std::sin(4 * pi * a + 1.0);
    };
    std::vector<uint16_t> fwd(n), back(n);
    for (unsigned k = 0; k < n; k++) {
        double ideal = static_cast<double>(k) / n;
        // погрешность мотора: 4-я и 2-я гармоники по точкам электрического периода
        double mot = ideal + (0.05 / 360) * std::sin(2 * pi * k / 4.0) + (0.03 / 360) * std::cos(2 * pi * k / 2.0);
        double fr  = 0.02 / 360; // трение: вперёд недотягивает, назад — в другую сторону
        fwd[k]  = static_cast<uint16_t>(std::llround(enc_of(mot - fr) * 65536.0) & 0xFFFF);
        back[k] = static_cast<uint16_t>(std::llround(enc_of(mot + fr) * 65536.0) & 0xFFFF);
    }
    storage::CalData cal{};
    CHECK(cal::build(fwd, back, cal));
    CHECK(cal.pole_pairs == pole_pairs);
    CHECK(cal::build_steps() <= 2 * n + enc::LUT_SIZE); // и при энкодере навстречу полю
    CHECK_NEAR(cal.nonlin_cdeg, 55, 12);  // ≈ 0,5° + 0,2° по амплитуде
    CHECK_NEAR(cal.hyst_cdeg, 4, 2);

    // Таблица должна возвращать истинный угол с точностью до сотых градуса.
    EncLut l;
    l.t = cal.lut;
    double worst = 0;
    for (int k = 0; k < 4000; k++) {
        double mech = k / 4000.0;
        double e    = enc_of(mech);
        e -= std::floor(e);
        double got = l.apply(static_cast<uint16_t>(e * 16384.0)).turns();
        double err = got - mech;
        err -= std::round(err);
        worst = std::max(worst, std::fabs(err));
    }
    std::printf("  pp %u, dir %+d: ошибка таблицы %.4f° (%.2f° эл.), шагов поиска %u\n", pole_pairs, dir, worst * 360,
                worst * 360 * pole_pairs, cal::build_steps());
    // Точность нужна в электрических градусах: при малом числе пар полюсов точек меньше.
    CHECK_ABS_LE(worst * 360 * pole_pairs, 3.5);
}

static void test_calib_reject()
{
    section("калибровка: негодные данные");
    storage::CalData cal{};
    std::vector<uint16_t> fwd(200), back(200);
    for (unsigned k = 0; k < 200; k++)
        fwd[k] = back[k] = static_cast<uint16_t>(k * 100); // вал прошёл треть оборота
    CHECK(!cal::build(fwd, back, cal));
    for (unsigned k = 0; k < 200; k++)
        fwd[k] = back[k] = static_cast<uint16_t>((k % 2 ? k + 20 : k) * 327); // пилит назад
    CHECK(!cal::build(fwd, back, cal));
    CHECK(!cal::build(std::span(fwd).first(10), std::span(back).first(10), cal)); // мало точек
    CHECK(!cal::build(std::span(fwd).first(18), std::span(back).first(18), cal)); // не кратно 4
}

static void test_params_storage()
{
    section("параметры и хранение");
    host::reset();
    CHECK(!storage::load_params()); // чистый flash: умолчания
    for (unsigned i = 0; i < P_COUNT; i++)
        CHECK(g_par[i] == G_PARAM_DESC[i].def);

    using params::SetResult;
    CHECK(params::set(P_POS_KP, 300, true) == SetResult::ok);
    CHECK(params::set(P_POS_KP, 0, false) == SetResult::range);
    CHECK(params::set(P_POS_KP, 70000, false) == SetResult::range);
    CHECK(params::set(P_COUNT, 1, false) == SetResult::bad_id);
    CHECK(params::set(P_STEPS_REV, 1600, true) == SetResult::busy); // только при отключённом моторе
    CHECK(params::set(P_STEPS_REV, 1600, false) == SetResult::ok);
    CHECK(G_PARAM_DESC[P_EN_MODE].opt_name(2) == "Always");
    CHECK(G_PARAM_DESC[P_EN_MODE].opt_name(3).empty());
    CHECK(G_PARAM_DESC[P_EN_MODE].opt_name(0) == "Low" && G_PARAM_DESC[P_EN_MODE].opt_name(1) == "High");
    CHECK(G_PARAM_DESC[P_MB_BAUD].opt_name(7) == "921600" && G_PARAM_DESC[P_ROTATE].opt_name(1) == "180");
    for (unsigned id = 0; id < P_COUNT; id++) // у каждого перечисления имён ровно столько, сколько значений
        if (!G_PARAM_DESC[id].opts.empty())
            CHECK(!G_PARAM_DESC[id].opt_name(G_PARAM_DESC[id].max).empty() &&
                  G_PARAM_DESC[id].opt_name(G_PARAM_DESC[id].max + 1u).empty());
    CHECK(params::baud() == 115200);

    CHECK(storage::save_params());
    params::set_defaults();
    CHECK(storage::load_params());
    CHECK(g_par[P_POS_KP] == 300 && g_par[P_STEPS_REV] == 1600);

    // Второе сохранение идёт в другой слот; порча нового слота возвращает к прежнему.
    params::set(P_POS_KP, 400, false);
    CHECK(storage::save_params());
    CHECK(storage::load_params() && g_par[P_POS_KP] == 400);
    const unsigned newer = host::flash[storage::PAGE_PARAM_A][8] > host::flash[storage::PAGE_PARAM_B][8]
                               ? storage::PAGE_PARAM_A : storage::PAGE_PARAM_B;
    host::flash[newer][20] ^= 0x01;
    CHECK(storage::load_params() && g_par[P_POS_KP] == 300);

    // Сбой записи: старые данные целы.
    params::set(P_POS_KP, 500, false);
    host::flash_fail = 1;
    CHECK(!storage::save_params());
    CHECK(storage::load_params() && g_par[P_POS_KP] == 300);

    // Калибровка.
    storage::CalData c{}, r{};
    CHECK(!storage::load_cal(r));
    for (unsigned i = 0; i < enc::LUT_SIZE; i++)
        c.lut[i] = static_cast<uint16_t>(i * 257);
    c.pole_pairs = 50;
    CHECK(storage::save_cal(c));
    CHECK(storage::load_cal(r) && r.lut == c.lut && r.pole_pairs == 50);
    host::flash[storage::PAGE_CAL][100] ^= 0x10;
    CHECK(!storage::load_cal(r));
    CHECK(storage::erase_cal() && !storage::load_cal(r));
}

static void test_pwm()
{
    section("модулятор");
    // Дизеринг: среднее за много периодов равно заданию точнее шага таймера.
    PwmMod m;
    const float u = 0.123456f, ar = 640.0f;
    double acc = 0;
    const int n = 4000;
    for (int k = 0; k < n; k++) {
        PwmDuty d = m.compute({ u, -u }, 0.8875f, ar);
        acc += (d[0] - d[1]) / ar;
        CHECK(d[0] <= 0.8875f * ar + 1 && d[2] <= d[3]);
    }
    CHECK_NEAR(acc / n, u, 2e-5);
    // У предела общий уровень сдвигается вниз, размах сохраняется.
    PwmMod m2;
    PwmDuty d = m2.compute({ 0.85f, 0.0f }, 0.8875f, ar);
    CHECK_NEAR((d[0] - d[1]) / ar, 0.85, 2.0 / ar);
    CHECK(d[0] <= 0.8875f * ar + 1);
    // Насыщение: больше d_max выдать нельзя.
    d = m2.compute({ 1.5f, -1.5f }, 0.8875f, ar);
    CHECK(d[1] == 0 && d[2] == 0 && d[0] <= 0.8875f * ar + 1);
}

// Ходы туда-обратно: пауза между ходами по Test pause, при нуле разворот сразу.
static void test_gen_pause(uint32_t pause)
{
    ctl::Cfg c{};
    c.f_ctl     = 25000.0f;
    c.dt        = 1.0f / c.f_ctl;
    c.steps_rev = 3200;
    c.test_vel  = 32000.0f;
    c.test_acc  = 320000.0f;
    c.test_dist = 3200;
    c.test_pause = pause;
    ctl::TestGen g;
    g.start(ctl::Test::move, 1, c.test_vel, c.test_acc, 0.0f, c.test_dist, 4, pause);
    int32_t pos = 0, max_pos = 0;
    uint32_t idle = 0, longest = 0;
    for (int k = 0; k < 200000 && g.mode == ctl::Test::move; k++) {
        const int32_t n = g.tick(c, ctl::TestReq::none, 0, 0.0f, 0.0f);
        pos += n;
        max_pos = std::max(max_pos, pos);
        if (n == 0) {
            idle++;
        } else {
            longest = std::max(longest, idle);
            idle    = 0;
        }
    }
    CHECK(g.mode == ctl::Test::off);
    // Два раза туда и обратно; в концах допустим перебег на шаг (ход проходит цель, если
    // пришёл к ней быстрее 3·dv), он не копится: обратный ход идёт к прежнему концу.
    CHECK(std::abs(pos) <= 1 && max_pos >= 3200 && max_pos <= 3201);
    // Самый длинный простой — пауза плюс разгон с места до первого шага (~110 периодов).
    CHECK(longest >= pause && longest <= pause + 150);
}

// Правка параметров на ходу: скорость, длина хода и пауза меняются без перезапуска; обратный ход
// возвращается к началу, а не на прежнюю длину.
static void test_gen_live()
{
    ctl::Cfg c{};
    c.f_ctl      = 25000.0f;
    c.dt         = 1.0f / c.f_ctl;
    c.steps_rev  = 3200;
    c.test_vel   = 16000.0f;  // 5 об/с
    c.test_acc   = 160000.0f;
    c.test_dist  = 32000;     // 10 об.
    c.test_pause = 0;
    ctl::TestGen g;
    g.start(ctl::Test::move, 1, c.test_vel, c.test_acc, 0.0f, c.test_dist, 0, c.test_pause);
    int32_t pos = 0, max_pos = 0;
    float   v_before = 0, v_after = 0;
    int     k = 0;
    auto run = [&](int periods) {
        for (int n = 0; n < periods; n++, k++) {
            pos += g.tick(c, ctl::TestReq::none, 0, 0.0f, 0.0f);
            max_pos = std::max(max_pos, pos);
        }
    };
    run(12500); // 0,5 с: разгон до 5 об/с, ход идёт
    v_before = g.v;
    c.test_vel  = 32000.0f;  // 10 об/с
    c.test_dist = 48000;     // 15 об.
    run(12500);
    v_after = g.v;
    CHECK_ABS_LE(v_before - 16000.0f, 1.0f);
    CHECK_ABS_LE(v_after - 32000.0f, 1.0f); // новая скорость — без перезапуска
    // Доходит до новой длины и возвращается к началу.
    bool back = false;
    for (int n = 0; n < 400000 && !back; n++) {
        const int32_t d = g.tick(c, ctl::TestReq::none, 0, 0.0f, 0.0f);
        pos += d;
        max_pos = std::max(max_pos, pos);
        back = max_pos >= 48000 && pos <= 0 && g.v == 0.0f;
    }
    CHECK(back);
    CHECK(max_pos >= 48000 && max_pos <= 48001);
    CHECK(std::abs(pos) <= 1);
    // Длину укоротили посреди хода «туда» за уже пройденное: ход тормозит, проходит цель и
    // возвращается к началу.
    g.start(ctl::Test::move, 1, c.test_vel, c.test_acc, 0.0f, c.test_dist, 0, 0);
    pos = max_pos = 0;
    k   = 0;
    run(25000); // 1 с: пройдено около 7,5 об.
    c.test_dist = 3200;
    back = false;
    for (int n = 0; n < 400000 && !back; n++) {
        pos += g.tick(c, ctl::TestReq::none, 0, 0.0f, 0.0f);
        max_pos = std::max(max_pos, pos);
        back = pos <= 0 && g.v == 0.0f && max_pos > 3200;
    }
    CHECK(back);
    CHECK(std::abs(pos) <= 1);
    // Скорость уменьшили на ходу: снижается с заданным ускорением, без скачка.
    c.test_dist = 320000;
    g.start(ctl::Test::move, 1, c.test_vel, c.test_acc, 0.0f, c.test_dist, 0, 0);
    run(25000);
    CHECK_ABS_LE(g.v - 32000.0f, 1.0f);
    c.test_vel = 8000.0f;
    float worst = 0, prev = g.v;
    for (int n = 0; n < 10000; n++) {
        g.tick(c, ctl::TestReq::none, 0, 0.0f, 0.0f);
        worst = std::max(worst, prev - g.v);
        prev  = g.v;
    }
    CHECK(worst <= c.test_acc * c.dt * 1.01f);
    CHECK_ABS_LE(g.v - 8000.0f, 1.0f);
    // То же у вращения.
    g.start(ctl::Test::jog, -1, c.test_vel, c.test_acc, 0.0f, 0, 0, 0);
    run(5000);
    CHECK_ABS_LE(g.v - 8000.0f, 1.0f);
    c.test_vel = 24000.0f;
    run(5000);
    CHECK_ABS_LE(g.v - 24000.0f, 1.0f);
}

int main()
{
    test_trig();
    test_cmd_filter();
    test_step_interp();
    test_enc_lut();
    section("построение калибровки");
    test_calib(+1, 50, 0.123);
    test_calib(-1, 50, 0.9);
    test_calib(+1, 100, 0.5);
    test_calib(-1, 4, 0.01);
    test_calib(-1, 100, 0.37);
    test_calib_reject();
    test_params_storage();
    test_pwm();
    section("пауза тестового хода");
    test_gen_pause(0);
    test_gen_pause(25000);
    section("правка тестового хода на ходу");
    test_gen_live();
    return finish();
}
