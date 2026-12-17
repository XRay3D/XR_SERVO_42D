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

constexpr double U = UNITS_PER_REV; // единиц положения в обороте

// Наклон для поля VEL: скорость v (единиц положения в секунду) на цикле T.
int16_t vel_field(double v, double T)
{
    return static_cast<int16_t>(std::clamp<long long>(std::llround(v * T / VEL_SCALE), -32768, 32767));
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
    const double  v   = 3.7 * U; // единиц положения в секунду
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
            c.vel[1]    = vel_field(v, T_CYC);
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
    std::printf("  период по узлу %.1f тиков (истинный %.1f), приращение за период %d…%d (1/2^20 оборота), "
                "отклонение до %.1f (1/2^20 оборота), пропущено кадров %u\n",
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

// Ход по кривой x(t) (обороты, скорость — xv): кадры PV раз в T, узел опрашивается каждые 40 мкс.
// Ошибка узла — против x(t) (задание кадра k достигается к (k + 1)·T, то есть узел идёт по x(t)),
// ошибка прямой — та же кривая, достроенная по прямой между точками кадров.
struct CurveRes {
    double  node = 0, lin = 0;            // наибольшая ошибка, обороты
    int32_t dmin = INT32_MAX, dmax = INT32_MIN; // приращение узла за период, единицы положения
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
    double   start = 0;  // задание первого кадра, обороты
    int64_t  out   = 0;  // сумма приращений, единицы положения
    for (long i = 0; i * dt < dur; i++) {
        const double t = i * dt;
        while (k * T + t_rx <= t) {
            const double te = (k + 1) * T; // конец цикла кадра k
            c.seq       = static_cast<uint8_t>(k);
            c.target[0] = static_cast<int32_t>(std::llround(x(te) * U));
            c.vel[0]    = vel_field(xv(te) * U, T);
            if (k == 0)
                start = c.target[0] / U;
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
        res.node = std::max(res.node, std::fabs(start + static_cast<double>(out) / U - x(t)));
        const double k0 = std::floor(t / T), f = t / T - k0;
        res.lin = std::max(res.lin, std::fabs(x(k0 * T) + (x((k0 + 1) * T) - x(k0 * T)) * f - x(t)));
    }
    return res;
}

void test_slave_curve()
{
    section("узел: кривая Эрмита по положению и скорости");
    params::set_defaults();
    // Ошибки — в микрометрах на винте 2 мм/об.
    constexpr double UM = 2000.0;
    // Окружность R 1 мм, 1000 мм/мин — координата X, в оборотах винта.
    const double R = 1.0 / 2.0, w = (1000.0 / 60.0) / 1.0;
    const auto   x  = [&](double t) { return R * std::cos(w * t); };
    const auto   xv = [&](double t) { return -R * w * std::sin(w * t); };
    for (const double T : { 1e-3, 4e-3 }) {
        const CurveRes r = run_curve(T, 0.5, x, xv);
        std::printf("  окружность R 1 мм, 1000 мм/мин, цикл %.0f мкс: ошибка узла %.4f мкм, по прямой %.4f мкм\n",
                    T * 1e6, r.node * UM, r.lin * UM);
        CHECK(r.node * UM < 0.01);
        CHECK(r.node < r.lin / 3.0);
    }
    // Разгон с постоянным ускорением — кубическая кривая его повторяет.
    const double a  = 100.0; // об/с²
    const auto   xa = [&](double t) { return 0.5 * a * t * t; };
    const auto   va = [&](double t) { return a * t; };
    const CurveRes ra = run_curve(1e-3, 0.3, xa, va);
    std::printf("  разгон 100 об/с²: ошибка узла %.4f мкм, по прямой %.4f мкм\n", ra.node * UM, ra.lin * UM);
    CHECK(ra.node * UM < 0.01);
    // Постоянная скорость, один кадр пропал: узел проходит его по касательной, без рывка.
    const double v  = 5.0;
    const auto   xc = [&](double t) { return v * t; };
    const auto   vc = [&](double) { return v; };
    const CurveRes rc = run_curve(1e-3, 0.3, xc, vc, 150, 0.05);
    std::printf("  ход 5 об/с, пропал кадр: приращение за период %d…%d (1/2^20 оборота), ошибка %.4f мкм\n",
                rc.dmin, rc.dmax, rc.node * UM);
    CHECK(rc.dmax - rc.dmin <= 2);
    CHECK(rc.node * UM < 0.02); // по касательной копится округление VEL (до 8 единиц за цикл)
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

void test_slave_line()
{
    section("узел: защёлка и авария по общей линии J3.3");
    params::set_defaults();
    Slave s;
    s.config(1);
    Cycle    c;
    c.n = 1;
    unsigned len;
    auto     buf = frame(c, len);
    const uint32_t t0 = 100'000;
    s.frame_edge(t0);
    CHECK(s.on_frame(std::span<const uint8_t>(buf).first(len), t0));
    Reply r;

    // Спад между отсчётами контура: положение — по прямой между ними.
    s.line_track(t0 + 1000, 5000);
    s.line_fall(t0 + 1000 + 320); // через 10 мкс после отсчёта
    CHECK(s.latch().count == 0);
    s.line_track(t0 + 1000 + 1280, 5000 + 4000); // следующий отсчёт через 40 мкс
    Slave::Latch l = s.latch();
    std::printf("  защёлка: %u, положение %d, время %u (0,1 мкс)\n", l.count, l.pos, l.time);
    CHECK(l.count == 1 && l.pos == 5000 + 1000 && l.time == 413); // 1320 тиков = 41,25 мкс
    CHECK(decode_reply(1, s.build_reply(), r) && (r.status & st::TP));
    s.latch_ack(l.count);
    CHECK(decode_reply(1, s.build_reply(), r) && !(r.status & st::TP));

    // Отрицательное направление и переход через 2^31.
    s.line_track(t0 + 10'000, INT32_MAX - 100);
    s.line_fall(t0 + 10'000 + 640);
    s.line_track(t0 + 10'000 + 1280, INT32_MIN + 99); // +200 единиц через край
    l = s.latch();
    CHECK(l.count == 2 && l.pos == INT32_MAX); // середина хода через край

    // Спад засечён позже отсчёта (прерывание вклинилось перед записью отсчёта) — в следующем периоде.
    s.line_track(t0 + 20'000, 0);
    s.line_fall(t0 + 20'000 + 1300);
    s.line_track(t0 + 20'000 + 1280, -1280);
    CHECK(s.latch().count == 2);
    s.line_track(t0 + 20'000 + 2560, -2560);
    l = s.latch();
    CHECK(l.count == 3 && l.pos == -1300);

    // Второй спад через 15 мкс (помеха на подъёме линии) — не событие: время и положение — от
    // первого. Спад через 50 мкс — уже новое событие.
    s.line_track(t0 + 30'000, 0);
    s.line_fall(t0 + 30'000 + 320);
    s.line_fall(t0 + 30'000 + 320 + 480);
    s.line_track(t0 + 30'000 + 1280, 1280);
    l = s.latch();
    CHECK(l.count == 4 && l.pos == 320);
    s.line_fall(t0 + 30'000 + 320 + 1600);
    s.line_track(t0 + 30'000 + 2560, 2560);
    l = s.latch();
    CHECK(l.count == 5 && l.pos == 1920);

    // Авария — по опросу фона раз в 1 мс, начало «0» — по засечке спада. Импульс 20 мкс,
    // попавший на опрос, аварией не считается.
    uint32_t t = t0 + 40'000;
    s.line_fall(t);
    s.line_poll(t + 320, true);
    s.line_poll(t + 32'000, false);
    CHECK(!s.line_alarm());
    // «0» без перерыва: авария на первом опросе через 1 мс от спада, «1» — снята.
    t += 100'000;
    s.line_fall(t);
    uint32_t u = t + 5000;
    for (; u - t < LINE_ALARM; u += 7000) {
        s.line_poll(u, true);
        CHECK(!s.line_alarm());
    }
    s.line_poll(u, true);
    CHECK(s.line_alarm());
    s.line_poll(u + 32'000, false);
    CHECK(!s.line_alarm());
    // Новый спад между опросами — «0» прерывался: отсчёт заново.
    t = u + 100'000;
    s.line_poll(t, true);
    s.line_fall(t + 31'000);
    s.line_poll(t + 32'000, true);
    CHECK(!s.line_alarm());
    s.line_poll(t + 62'000, true);
    CHECK(!s.line_alarm());
    s.line_poll(t + 63'000, true);
    CHECK(s.line_alarm());
    // «0» без засечки (линия была в «0» до включения прерывания) — от первого опроса.
    s.line_poll(t + 100'000, false);
    s.line_poll(t + 110'000, true);
    s.line_poll(t + 110'000 + LINE_ALARM - 1, true);
    CHECK(!s.line_alarm());
    s.line_poll(t + 110'000 + LINE_ALARM, true);
    CHECK(s.line_alarm());
}

// ------------------------------------------------------------------ узел в приложении

struct Bench {
    Rig      rig;
    Cycle    c;
    long     k = 0;      // номер следующего кадра
    double   t = 0;      // время модели
    bool     send = true;
    int64_t  target = 0; // задание мастера, единицы положения (1/2^20 оборота)
    double   vel    = 0; // скорость задания на конце цикла, единиц/с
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
    double shaft_revs() const { return rig.m.turns(); }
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
    std::printf("  положение по шине %d (1/2^20 оборота), вал %.5f оборота\n", p0, b.shaft_revs());
    // Ноль энкодера модели — с точностью до целого оборота: сравнение по модулю оборота.
    const double dp = std::remainder(p0 / U - b.shaft_revs(), 1.0);
    CHECK_ABS_LE(dp, 1e-4);
    // Steps/rev в сборке «шина» не действует: положение в оборотах при любом значении.
    CHECK(g_par[P_STEPS_REV] == 3200 && g_ctl.cfg().steps_rev == BUS_STEPS_REV);

    // Задание далеко от положения: включение отклонено.
    b.target = p0 + static_cast<int64_t>(U / 320); // 1/320 оборота
    b.c.ena  = 1;
    b.run(0.05);
    CHECK(g_ctl.state == ctl::State::off && (b.last.status & st::ALIGN));
    // Задание = положению: включается.
    b.target = p0;
    b.run(0.1);
    CHECK(g_ctl.state == ctl::State::run && (b.last.status & st::OP) && !(b.last.status & st::ALIGN));

    // Ход по трапеции: 3 оборота, 600 об/мин, 100 об/с² — задание мастера раз в цикл.
    const double revs = 3.0, vmax = 10.0, acc = 100.0;
    const double start_shaft = b.shaft_revs();
    double  pos = 0, vel = 0, worst = 0;
    int64_t base = b.target;
    const long cycles = static_cast<long>(1.0 / T_CYC);
    for (long i = 0; i < cycles; i++) {
        const double left = revs - pos;
        vel = std::min({ vel + acc * T_CYC, vmax, std::sqrt(2.0 * acc * std::max(left, 0.0)) });
        pos = std::min(pos + vel * T_CYC, revs);
        b.target = base + std::llround(pos * U);
        b.vel    = pos < revs ? vel * U : 0.0;
        for (int n = 0; n < 25; n++) {
            b.tick();
            // Задание мастера отстаёт на цикл; ошибка — от задания на момент t − T.
            worst = std::max(worst, std::fabs(g_ctl.pos_err * 360.0));
        }
    }
    b.run(0.3);
    const double moved = b.shaft_revs() - start_shaft;
    std::printf("  ход: %.5f оборота из %.0f, ошибка слежения до %.3f°, отчёт узла %d, задание %lld\n", moved, revs,
                worst, b.last.pos, static_cast<long long>(b.target));
    CHECK_NEAR(moved, revs, 2e-5);
    CHECK_ABS_LE(worst, 1.0);
    CHECK(std::abs(static_cast<int32_t>(static_cast<uint32_t>(b.last.pos) - static_cast<uint32_t>(b.target))) <= 82); // 1/12800 оборота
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
        const double  s0 = b.shaft_revs();
        const int64_t q0 = b.target;
        const long    n  = static_cast<long>(0.5 / T_CYC);
        for (long i = 0; i <= n; i++) {
            const double x = 0.5 - 0.5 * std::cos(std::numbers::pi * static_cast<double>(i) / static_cast<double>(n));
            b.target       = q0 + std::llround(U * x);
            b.vel          = U * 0.5 * std::numbers::pi / (static_cast<double>(n) * T_CYC) *
                    std::sin(std::numbers::pi * static_cast<double>(i) / static_cast<double>(n));
            for (int k = 0; k < 25; k++)
                b.tick();
        }
        b.run(0.3);
        std::printf("  Dir invert: вал %.5f оборота на задание +1, отчёт узла − задание %d\n", b.shaft_revs() - s0,
                    static_cast<int32_t>(static_cast<uint32_t>(b.last.pos) - static_cast<uint32_t>(b.target)));
        CHECK_NEAR(b.shaft_revs() - s0, -1.0, 2e-5);
        CHECK(std::abs(static_cast<int32_t>(static_cast<uint32_t>(b.last.pos) - static_cast<uint32_t>(b.target))) <= 82); // 1/12800 оборота
    }

    // Общая линия J3.3, ход на постоянной скорости: защёлка ложится на прямую между отсчётами.
    {
        const int64_t q0 = b.target;
        const double  v  = 2.0 * U; // 2 об/с
        b.vel            = v;
        long long lw     = 0;
        for (long i = 0; i < 200; i++) {
            b.target = q0 + std::llround(v * T_CYC * static_cast<double>(i + 1));
            for (int n = 0; n < 25; n++) {
                if (i > 50 && n == 7) {
                    const uint32_t ta = g_ctl.bus_now;
                    const int32_t  pa = g_xrbus.position();
                    const uint32_t tf = ta + static_cast<uint32_t>(i % 40) * 32; // 0…39 мкс после отсчёта
                    g_xrbus.line_fall(tf);
                    b.tick();
                    const uint32_t tb = g_ctl.bus_now;
                    const int32_t  pb = g_xrbus.position();
                    const double   e  = pa + static_cast<double>(pb - pa) * (tf - ta) / static_cast<double>(tb - ta);
                    const Slave::Latch l = g_xrbus.latch();
                    uint16_t           cnt = 0;
                    CHECK(regs::read_input(regs::i_tp_count, cnt) == regs::Err::ok && cnt == l.count); // и подтвердить
                    lw = std::max(lw, std::llabs(std::llround(e) - l.pos));
                } else {
                    b.tick();
                }
            }
        }
        std::printf("  защёлка на ходу 2 об/с: отклонение от прямой до %lld (1/2^20 оборота)\n", lw);
        CHECK(lw <= 1);
        b.vel = 0;
        b.run(0.2);
        CHECK(g_ctl.state == ctl::State::run && !(b.last.status & st::TP));
    }

    // Импульс 20 мкс на линии — не авария; «0» дольше 1 мс — авария LINE, линию привод не держит.
    // Спад засекает прерывание (EXTI12) — здесь вызов line_fall; авария — через 1–2 мс (опрос фона).
    host::line_ext = true;
    g_xrbus.line_fall(b.rig.bus_time());
    b.run(20e-6);
    host::line_ext = false;
    b.run(0.01);
    CHECK(g_ctl.state == ctl::State::run && host::alarm);
    host::line_ext = true;
    g_xrbus.line_fall(b.rig.bus_time());
    b.run(0.0009);
    CHECK(g_ctl.state == ctl::State::run);
    b.run(0.0013);
    CHECK(g_ctl.state == ctl::State::fault && g_ctl.faults == ctl::flt::LINE && host::alarm);
    // ENA снят и поднят, пока линия в «0»: авария сброшена, но включиться нельзя.
    b.c.ena = 0;
    b.run(0.05);
    b.target = b.last.pos;
    b.c.ena  = 1;
    b.run(0.05);
    CHECK(g_ctl.state == ctl::State::off && g_ctl.faults == 0);
    host::line_ext = false;
    b.run(0.05);
    CHECK(g_ctl.state == ctl::State::run);

    // Своя авария (кадры пропали) держит линию в «0».
    b.send = false;
    b.run(0.006);
    CHECK(g_ctl.state == ctl::State::fault && (g_ctl.faults & ctl::flt::BUS_LOST) && !host::alarm && hal::line_low());
    b.send  = true;
    b.c.ena = 0;
    b.run(0.05);
    CHECK(!host::alarm); // авария не сброшена — линия держится
    b.target = b.last.pos;
    b.c.ena  = 1;
    b.run(0.1);
    CHECK(g_ctl.state == ctl::State::run && g_ctl.faults == 0 && host::alarm);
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
    test_slave_line();
    test_app();
    test_hsi_trim(0.0025);
    test_hsi_trim(-0.01);
    return finish();
}
