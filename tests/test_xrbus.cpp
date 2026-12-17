// XRbus (doc/xrbus.md): узел отдельно — часы с уходом частоты, достройка задания, пропуски
// кадров, потеря шины, почтовый ящик; затем узел в приложении на модели мотора — включение
// мастером, ход по заданию шины, отказ при далёком задании, авария при потере кадров.
#include "check.hpp"
#include "core/app.hpp"
#include "core/ctl.hpp"
#include "core/params.hpp"
#include "core/regs.hpp"
#include "core/xrbus.hpp"
#include "hal_host.hpp"
#include "sim_rig.hpp"
#include <cmath>
#include <numbers>
#include <random>

using namespace xrbus;

namespace {

constexpr double T_CYC = 1e-3; // цикл мастера, с

std::array<uint8_t, MAX_FRAME> frame(const Cycle &c, unsigned &len)
{
    std::array<uint8_t, MAX_FRAME> buf{};
    len = encode_cycle(c, buf);
    return buf;
}

// Наклон для поля VEL: скорость v (шаг/с) на цикле T → 1/VEL_SCALE шага за цикл.
int16_t vel_field(double v, double T)
{
    return static_cast<int16_t>(std::clamp<long long>(std::llround(v * T * VEL_SCALE), -32768, 32767));
}

// ------------------------------------------------------------------ узел без мотора

void test_slave_clock()
{
    section("узел: часы, достройка, пропуски, потеря");
    params::set_defaults();
    Slave s;
    s.config(2);
    // Часы узла на 2,5 % быстрее мастера, засечки с разбросом ±0,3 мкс.
    const double  ratio = 1.025;
    std::mt19937  rng(5);
    std::uniform_real_distribution<double> jit(-0.3e-6, 0.3e-6);
    const double  v   = 3.7 * 3200 * 256; // 1/256 шага в секунду
    const auto    loc = [&](double t) { return static_cast<uint32_t>(static_cast<uint64_t>(t * TICK_HZ * ratio)); };

    Cycle c;
    c.n   = 3;
    c.ena = 0b010;
    int64_t out = 0;   // сумма приращений узла
    int32_t lo = INT32_MAX, hi = INT32_MIN;
    double  worst = 0;
    unsigned replies = 0;
    const double dt = 40e-6;
    long    k_next = 0;
    for (long i = 0; i < 300 * 25; i++) {
        const double t = i * dt;
        // Кадр k: начало в k·T, целиком принят через длину кадра.
        while (k_next * T_CYC + frame_len(c.n) * BYTE_NS * 1e-9 <= t) {
            const double t0 = k_next * T_CYC + jit(rng);
            c.seq       = static_cast<uint8_t>(k_next);
            c.target[1] = static_cast<int32_t>(std::llround(v * (k_next + 1) * T_CYC)); // к началу следующего кадра
            c.vel[1]    = vel_field(v / 256.0, T_CYC);
            unsigned len;
            auto     buf = frame(c, len);
            const bool drop = k_next == 150 || k_next == 151; // два кадра пропали
            if (!drop) {
                const uint32_t lt0 = loc(t0);
                // Окно ответа — по заголовку, если номер кадра идёт следом за прошлым: первый кадр
                // и кадр после пропуска остаются без ответа.
                uint32_t   at   = 0;
                const bool slot = s.reply_slot(buf[1], lt0, at);
                CHECK(slot == (k_next != 0 && k_next != 152));
                if (slot) {
                    CHECK(at == lt0 + reply_delay(3, 2));
                    replies++;
                }
                CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), lt0));
            }
            k_next++;
        }
        const int32_t d = s.advance(loc(t));
        out += d;
        if (i > 50 * 25 && (i < 149 * 25 || i > 160 * 25)) { // ровный ход, кроме окрестности пропуска
            lo = std::min(lo, d);
            hi = std::max(hi, d);
            // Узел начал с задания первого кадра (v·T); к моменту t он должен быть в v·t.
            worst = std::max(worst, std::fabs(v * T_CYC + static_cast<double>(out) - v * t));
        }
        CHECK(!s.lost(loc(t)));
    }
    // Ровно с отставанием в один цикл: положение узла в момент t — задание кадра, начавшегося
    // в t − T (а значит, v·t).
    std::printf("  период по узлу %.1f тиков (истинный %.1f), приращение за период %d…%d (1/256 шага), "
                "отклонение до %.1f (1/256 шага), пропущено кадров %u\n",
                static_cast<double>(s.period()), T_CYC * TICK_HZ * ratio, lo, hi, worst, s.missed);
    CHECK_NEAR(s.period(), T_CYC * TICK_HZ * ratio, 0.002 * T_CYC * TICK_HZ * ratio);
    CHECK(hi - lo <= 3);
    CHECK(worst < 0.01 * v * T_CYC); // меньше 1 % хода за цикл
    CHECK(s.missed == 2);
    CHECK(replies > 290 && s.frames == replies + 2 && s.bad_frames == 0);
    CHECK(s.ena());

    // Кадры кончились: через 3,5 цикла после начала последнего — потеря.
    const double t_last = (k_next - 1) * T_CYC;
    CHECK(!s.lost(loc(t_last + 3.0 * T_CYC)));
    CHECK(s.lost(loc(t_last + 4.0 * T_CYC)));
    s.tick_ms(loc(t_last + 20e-3));
    CHECK(!s.active() && !s.ena());
}

// Ход по кривой x(t) (шаги, скорость — xv): кадры PV раз в T, узел опрашивается каждые 40 мкс.
// Ошибка узла — против x(t) (задание кадра k достигается к (k + 1)·T, то есть узел идёт по x(t)),
// ошибка прямой — та же кривая, достроенная по прямой между точками кадров.
struct CurveRes {
    double  node = 0, lin = 0;            // наибольшая ошибка, шаги
    int32_t dmin = INT32_MAX, dmax = INT32_MIN; // приращение узла за период, 1/256 шага
};
template <class X, class V>
CurveRes run_curve(double T, double dur, X x, V xv, long drop = -1, double from = 0.0)
{
    Slave s;
    s.config(1);
    Cycle c;
    c.n   = 1;
    c.ena = 1;
    const auto loc = [](double t) { return static_cast<uint32_t>(static_cast<uint64_t>(t * TICK_HZ)); };
    const double dt = 40e-6, t_rx = frame_len(1) * BYTE_NS * 1e-9;
    CurveRes res;
    long     k = 0;
    double   start = 0;  // задание первого кадра, шаги
    int64_t  out   = 0;  // сумма приращений, 1/256 шага
    for (long i = 0; i * dt < dur; i++) {
        const double t = i * dt;
        while (k * T + t_rx <= t) {
            const double te = (k + 1) * T; // конец цикла кадра k
            c.seq       = static_cast<uint8_t>(k);
            c.target[0] = static_cast<int32_t>(std::llround(x(te) * 256.0));
            c.vel[0]    = vel_field(xv(te), T);
            if (k == 0)
                start = c.target[0] / 256.0;
            if (k != drop) {
                unsigned len;
                auto     buf = frame(c, len);
                CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), loc(k * T)));
            }
            k++;
        }
        const int32_t d = s.advance(loc(t));
        out += d;
        if (t < std::max(from, 5 * T))
            continue; // период цикла ещё не измерен
        res.dmin = std::min(res.dmin, d);
        res.dmax = std::max(res.dmax, d);
        res.node = std::max(res.node, std::fabs(start + static_cast<double>(out) / 256.0 - x(t)));
        const double k0 = std::floor(t / T), f = t / T - k0;
        res.lin = std::max(res.lin, std::fabs(x(k0 * T) + (x((k0 + 1) * T) - x(k0 * T)) * f - x(t)));
    }
    return res;
}

void test_slave_curve()
{
    section("узел: кривая Эрмита по положению и скорости");
    params::set_defaults();
    // Окружность R 1 мм при 1600 шагах/мм, 1000 мм/мин — координата X.
    const double R = 1600.0, w = (1000.0 / 60.0) / 1.0;
    const auto   x  = [&](double t) { return R * std::cos(w * t); };
    const auto   xv = [&](double t) { return -R * w * std::sin(w * t); };
    for (const double T : { 1e-3, 4e-3 }) {
        const CurveRes r = run_curve(T, 0.5, x, xv);
        std::printf("  окружность R 1 мм, 1000 мм/мин, цикл %.0f мкс: ошибка узла %.4f шага, по прямой %.4f шага\n",
                    T * 1e6, r.node, r.lin);
        CHECK(r.node < 0.02);
        CHECK(r.node < r.lin / 3.0);
    }
    // Разгон с постоянным ускорением — кубическая кривая его повторяет.
    const double a  = 100.0 * 3200.0; // шаг/с²
    const auto   xa = [&](double t) { return 0.5 * a * t * t; };
    const auto   va = [&](double t) { return a * t; };
    const CurveRes ra = run_curve(1e-3, 0.3, xa, va);
    std::printf("  разгон 100 об/с²: ошибка узла %.4f шага, по прямой %.4f шага\n", ra.node, ra.lin);
    CHECK(ra.node < 0.02);
    // Постоянная скорость, один кадр пропал: узел проходит его по касательной, без рывка.
    const double v  = 5.0 * 3200.0;
    const auto   xc = [&](double t) { return v * t; };
    const auto   vc = [&](double) { return v; };
    const CurveRes rc = run_curve(1e-3, 0.3, xc, vc, 150, 0.05);
    std::printf("  ход 5 об/с, пропал кадр: приращение за период %d…%d (1/256 шага), ошибка %.4f шага\n",
                rc.dmin, rc.dmax, rc.node);
    CHECK(rc.dmax - rc.dmin <= 2);
    CHECK(rc.node < 0.02);
}

void test_slave_frames()
{
    section("узел: чужие и испорченные кадры, почтовый ящик");
    params::set_defaults();
    Slave s;
    s.config(3);
    Cycle c;
    c.n = 2; // узла 3 в кадре нет
    unsigned len;
    auto     buf = frame(c, len);
    uint32_t at;
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 0)); // кадр годен, но узла 3 в нём нет
    CHECK(s.frames == 1 && !s.ena());
    c.seq = 1;
    buf   = frame(c, len);
    CHECK(!s.reply_slot(buf[1], 0, at)); // и окна ответа нет
    c.n = 4;
    c.ena = 0b0100;
    c.seq = 2;
    buf   = frame(c, len);
    buf[9] ^= 0x10;
    CHECK(!s.on_frame(std::span<const uint8_t>(buf).first(len), 0));
    CHECK(s.bad_frames == 1);

    // Чтение параметра: флажок, ответ в одном из следующих кадров.
    c.mbx = { 3, mbx_read_holding, true, P_STEPS_REV, 0 };
    buf   = frame(c, len);
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 1000));
    Reply r;
    CHECK(decode_reply(3, s.build_reply(), r));
    CHECK(!(r.status & st::MBX)); // ещё не выполнен
    s.poll();
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 33000));
    CHECK(decode_reply(3, s.build_reply(), r));
    CHECK((r.status & st::MBX) && !(r.status & st::MBX_ERR) && r.mbx_val == G_PARAM_DESC[P_STEPS_REV].def);

    // Запись: новый флажок.
    c.mbx = { 3, mbx_write_holding, false, P_VEL_BW, 120 };
    buf   = frame(c, len);
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 65000));
    s.poll();
    CHECK(g_par[P_VEL_BW] == 120);
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 97000));
    CHECK(decode_reply(3, s.build_reply(), r));
    CHECK(!(r.status & st::MBX) && !(r.status & st::MBX_ERR));
    // Повтор того же запроса не выполняется второй раз.
    params::set(P_VEL_BW, 100, false);
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 129000));
    s.poll();
    CHECK(g_par[P_VEL_BW] == 100);

    // Ошибка: нет такого регистра.
    c.mbx = { 3, mbx_read_holding, true, 0x7FFF, 0 };
    buf   = frame(c, len);
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 161000));
    s.poll();
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), 193000));
    CHECK(decode_reply(3, s.build_reply(), r));
    CHECK((r.status & st::MBX) && (r.status & st::MBX_ERR) && r.mbx_val == static_cast<uint16_t>(regs::Err::address));
    // Чужой ответ не принимается как свой.
    Reply other;
    CHECK(!decode_reply(2, s.reply(), other));
}

// ------------------------------------------------------------------ узел в приложении

struct Bench {
    Rig      rig;
    Cycle    c;
    long     k = 0;      // номер следующего кадра
    double   t = 0;      // время модели
    bool     send = true;
    int64_t  target = 0; // задание мастера, 1/256 шага
    double   vel    = 0; // скорость задания на конце цикла, шаг/с
    Reply    last{};

    void tick()
    {
        // Кадр k начинается в k·T и принимается целиком к концу кадра.
        const double t_rx = k * T_CYC + frame_len(c.n) * BYTE_NS * 1e-9;
        if (t + rig.period > t_rx) {
            if (send) {
                c.seq       = static_cast<uint8_t>(k);
                c.target[0] = static_cast<int32_t>(target);
                c.vel[0]    = vel_field(vel, T_CYC);
                unsigned len;
                auto     buf = frame(c, len);
                const uint32_t t0 = rig.bus_time(k * T_CYC - t);
                uint32_t       at;
                const bool     slot = g_xrbus.reply_slot(buf[1], t0, at);
                g_xrbus.on_frame(std::span<const uint8_t>(buf).first(len), t0);
                if (slot)
                    decode_reply(1, g_xrbus.build_reply(), last);
            }
            k++;
        }
        rig.tick();
        t += rig.period;
    }
    void run(double sec)
    {
        for (long n = std::lround(sec / rig.period); n > 0; n--)
            tick();
    }
    double shaft_steps() const { return rig.m.turns() * g_par[P_STEPS_REV]; }
};

void test_app()
{
    section("привод по шине: включение, ход, потеря кадров");
    g_host_bus_mode = true;
    host::reset();
    host::en_pin = true;
    params::set_defaults();
    static Bench b;
    b.rig.init_app();
    b.rig.ideal_lut();
    b.rig.bus_ratio = 0.98; // HSI узла на 2 % медленнее
    g_ctl.calibrated = true;
    b.c.n = 1;

    // Кадры без ENA: мотор выключен, положение приходит в ответах.
    b.c.ena = 0;
    b.run(0.3);
    CHECK(g_ctl.state == ctl::State::off && g_xrbus.active() && !(b.last.status & st::OP));
    CHECK(b.last.status & st::EN);
    const int32_t p0 = b.last.pos;
    std::printf("  положение по шине %d (1/256 шага), вал %.3f шага\n", p0, b.shaft_steps());
    // Ноль энкодера модели — с точностью до целого оборота: сравнение по модулю оборота.
    const double spr = g_par[P_STEPS_REV];
    const double dp  = std::remainder(p0 / 256.0 - b.shaft_steps(), spr);
    CHECK_ABS_LE(dp, 0.2);

    // Задание далеко от положения: включение отклонено.
    b.target = p0 + 10 * 256;
    b.c.ena  = 1;
    b.run(0.05);
    CHECK(g_ctl.state == ctl::State::off && (b.last.status & st::ALIGN));
    // Задание = положению: включается.
    b.target = p0;
    b.run(0.1);
    CHECK(g_ctl.state == ctl::State::run && (b.last.status & st::OP) && !(b.last.status & st::ALIGN));

    // Ход по трапеции: 3 оборота, 600 об/мин, 100 об/с² — задание мастера раз в цикл.
    const double steps = 3.0 * g_par[P_STEPS_REV], vmax = 10.0 * g_par[P_STEPS_REV], acc = 100.0 * g_par[P_STEPS_REV];
    const double start_shaft = b.shaft_steps();
    double  pos = 0, vel = 0, worst = 0;
    int64_t base = b.target;
    const long cycles = static_cast<long>(1.0 / T_CYC);
    for (long i = 0; i < cycles; i++) {
        const double left = steps - pos;
        vel = std::min({ vel + acc * T_CYC, vmax, std::sqrt(2.0 * acc * std::max(left, 0.0)) });
        pos = std::min(pos + vel * T_CYC, steps);
        b.target = base + std::llround(pos * 256.0);
        b.vel    = pos < steps ? vel : 0.0;
        for (int n = 0; n < 25; n++) {
            b.tick();
            // Задание мастера отстаёт на цикл; ошибка — от задания на момент t − T.
            worst = std::max(worst, std::fabs(g_ctl.pos_err * 360.0));
        }
    }
    b.run(0.3);
    const double moved = b.shaft_steps() - start_shaft;
    std::printf("  ход: %.3f шага из %.0f, ошибка слежения до %.3f°, отчёт узла %d, задание %lld\n", moved, steps,
                worst, b.last.pos, static_cast<long long>(b.target));
    CHECK_NEAR(moved, steps, 0.05);
    CHECK_ABS_LE(worst, 1.0);
    CHECK(std::abs(static_cast<int32_t>(static_cast<uint32_t>(b.last.pos) - static_cast<uint32_t>(b.target))) <= 64);
    CHECK(g_ctl.state == ctl::State::run && (b.last.status & st::IN_POS));

    // Почтовый ящик по ходу работы: чтение регистра команд не мешает.
    b.c.mbx = { 1, mbx_read_holding, !(b.last.status & st::MBX), P_POLE_PAIRS, 0 };
    b.run(0.01);
    CHECK(((b.last.status & st::MBX) != 0) == b.c.mbx.flag && b.last.mbx_val == 50);

    // Кадры перестали приходить: авария через ~3,5 цикла, мотор остановлен.
    // Последний кадр мог начаться почти за цикл до остановки: через 2 мс мотор ещё ведётся,
    // через 4,5 мс от последнего кадра — авария.
    b.send = false;
    b.run(0.002);
    CHECK(g_ctl.state == ctl::State::run);
    b.run(0.004);
    CHECK(g_ctl.state == ctl::State::fault && (g_ctl.faults & ctl::flt::BUS_LOST));

    // Кадры вернулись: ENA снят, затем поднят с заданием = положению — авария сброшена, мотор включён.
    b.send  = true;
    b.c.ena = 0;
    b.run(0.05);
    b.target = b.last.pos;
    b.c.ena  = 1;
    b.run(0.1);
    CHECK(g_ctl.state == ctl::State::run && g_ctl.faults == 0);

    // Dir invert: задание и положение в ответе — в одних координатах, вал идёт в обратную
    // сторону (на плате с Dir invert положение в ответе шло против задания — 16.12.2026).
    b.c.ena = 0;
    b.run(0.05);
    CHECK(regs::write_holding(P_DIR_INV, 1) == regs::Err::ok);
    b.run(0.05);
    b.target = b.last.pos;
    b.c.ena  = 1;
    b.run(0.1);
    CHECK(g_ctl.state == ctl::State::run && g_ctl.faults == 0);
    {
        const double  s0 = b.shaft_steps();
        const int64_t q0 = b.target;
        const long    n  = static_cast<long>(0.5 / T_CYC);
        for (long i = 0; i <= n; i++) {
            const double x = 0.5 - 0.5 * std::cos(std::numbers::pi * static_cast<double>(i) / static_cast<double>(n));
            b.target       = q0 + std::llround(spr * 256.0 * x);
            b.vel          = spr * 0.5 * std::numbers::pi / (static_cast<double>(n) * T_CYC) *
                    std::sin(std::numbers::pi * static_cast<double>(i) / static_cast<double>(n));
            for (int k = 0; k < 25; k++)
                b.tick();
        }
        b.run(0.3);
        std::printf("  Dir invert: вал %.3f шага на задание +%.0f, отчёт узла − задание %d\n", b.shaft_steps() - s0,
                    spr, static_cast<int32_t>(static_cast<uint32_t>(b.last.pos) - static_cast<uint32_t>(b.target)));
        CHECK_NEAR(b.shaft_steps() - s0, -spr, 0.05);
        CHECK(std::abs(static_cast<int32_t>(static_cast<uint32_t>(b.last.pos) - static_cast<uint32_t>(b.target))) <= 64);
    }
    g_host_bus_mode = false;
}

// step — отклик часов модели на шаг подстройки (знак и величину узел узнаёт сам).
void test_hsi_trim(double step)
{
    char name[80];
    std::snprintf(name, sizeof name, "подстройка HSI по периоду мастера: шаг %+.2f %%", step * 100.0);
    section(name);
    g_host_bus_mode = true;
    host::reset();
    host::hsi_step = step;
    host::en_pin   = true;
    params::set_defaults();
    static Bench benches[2];
    static int   used = 0;
    Bench       &b    = benches[used++ % 2];
    b.rig.init_app();
    b.rig.ideal_lut();
    b.rig.bus_ratio = 1.012; // HSI узла спешит на 1,2 %
    g_ctl.calibrated = true;
    b.c.n   = 1;
    b.c.ena = 0;

    // Период не сообщён: подстройки нет, окна — по своим часам.
    b.run(1.5);
    CHECK(host::hsi_trim == 16 && g_xrbus.nominal_ns() == 0);

    // Период в полях свободного ящика: за несколько окон часы сходятся к кварцу мастера.
    const auto ns = static_cast<uint32_t>(std::lround(T_CYC * 1e9));
    b.c.mbx       = { 0, mbx_read_holding, false, static_cast<uint16_t>(ns), static_cast<uint16_t>(ns >> 16) };
    b.run(0.1);
    CHECK(g_xrbus.nominal_ns() == ns);
    // Окно ответа — по часам мастера ещё до подстройки: узел 1 при одной оси — через 17 байт
    // мастера от начала кадра, в тиках узла — с поправкой на их уход.
    const auto slot_err = [&] {
        uint32_t       at  = 0;
        const uint32_t t0  = 1000;
        const bool     ok  = g_xrbus.reply_slot(static_cast<uint8_t>(1u | (b.k & 0x0Fu) << 4), t0, at);
        const double   exp = static_cast<double>(reply_offset_bytes(1, 1)) * (TICK_HZ / (params::baud() / 10)) *
                           b.rig.clock_ratio();
        return ok ? static_cast<double>(at - t0) - exp : 1e9;
    };
    b.run(0.5);
    CHECK(host::hsi_trim == 16);
    CHECK_ABS_LE(slot_err(), 4.0);
    b.run(8.0);
    CHECK_ABS_LE(slot_err(), 4.0);
    const double r = b.rig.clock_ratio();
    std::printf("  подстройка %d, отклик на шаг %+.3f %%, часы узла/мастера %.5f, уход в последнем окне %+.4f %%\n",
                host::hsi_trim, static_cast<double>(g_xrbus.hsi_gain()) * 100.0, r,
                static_cast<double>(g_xrbus.clock_err()) * 100.0);
    CHECK_NEAR(static_cast<double>(g_xrbus.hsi_gain()), step, std::fabs(step) * 0.05);
    CHECK_ABS_LE(r - 1.0, 0.6 * std::fabs(step));
    CHECK(std::fabs(static_cast<double>(g_xrbus.clock_err())) <= 0.6 * std::fabs(step));

    // Запросы ящика (в его полях не период) прежнее значение не сбрасывают и часы не сбивают.
    const int trim = host::hsi_trim;
    b.c.mbx = { 1, mbx_read_holding, !(b.last.status & st::MBX), P_POLE_PAIRS, 0 };
    b.run(2.5);
    CHECK(g_xrbus.nominal_ns() == ns && host::hsi_trim == trim);
    g_host_bus_mode = false;
}

} // namespace

int main()
{
    test_slave_clock();
    test_slave_curve();
    test_slave_frames();
    test_app();
    test_hsi_trim(0.0025);
    test_hsi_trim(-0.01);
    return finish();
}
