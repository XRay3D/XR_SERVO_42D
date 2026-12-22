#include "ctl.hpp"
#include "calrun.hpp"
#include "enc_lut.hpp"
#include "hal/hal.hpp"
#include "hw_const.hpp"
#include "params.hpp"
#include "scope.hpp"
#include "xrbus.hpp"
#include <bit>
#include <memory>

Ctl g_ctl;

using namespace ctl;

namespace {

constexpr unsigned INIT_SAMPLES = 2048;   // усреднение смещений усилителей тока
constexpr float    OFFSET_TOL   = 160.0f; // допуск смещения, отсчёты АЦП (≈ 0,39 А)
constexpr unsigned ENC_BAD_LIMIT = 8;     // столько сбоев энкодера подряд — авария
constexpr float    OPEN_RAMP_S  = 0.1f;   // нарастание тока в разомкнутом режиме
constexpr float    COG_PAUSE_S  = 0.3f;   // пауза перед ходами замера фиксирующего момента и между ними
constexpr float    FW_BW_HZ     = 100.0f; // полоса контура ослабления поля
// Доли радиуса круга достижимых токов (см. run_step): задание тока q, упреждение
// ослабления поля, ток рассеивания.
constexpr float    IQ_V_MARGIN  = 0.97f;
constexpr float    FW_FF_MARGIN = 0.90f;
constexpr float    BURN_MARGIN  = 0.80f;
constexpr float    LAG_W0       = 2.0f;   // об/с: скорость, к которой отставание оси потока набирает постоянную часть
constexpr float    WANT_TAU_S   = 0.002f; // сглаживание запроса тока q для упреждения ослабления поля
constexpr float    TEST_DEC_SHARE = 0.7f; // доля расчётного торможения, на которую рассчитывает тестовый ход
constexpr float    IDENT_W       = 10.0f;  // до какой скорости разгонять, об/с
constexpr float    IDENT_W_FLUX  = 3.0f;   // поток меряется, если толчок набрал не меньше этого, об/с
constexpr float    IDENT_B_MAX   = 300.0f; // рост трения со скоростью — не больше этого, (об/с²)/(об/с)
constexpr float    IDENT_MAX_S   = 0.5f;   // предел времени разгона
constexpr float    IDENT_COAST_S = 0.03f;  // выбег не короче этого и не длиннее толчка (тяжёлой оси — дольше)
constexpr float    IDENT_SETTLE  = 5.0f;   // после смены тока отсчёты не берутся 5/ωн наблюдателя
constexpr uint32_t IDENT_MIN_N   = 30;     // отсчётов на участок не меньше этого
// Возврат вала после Tune (TestReq::ret): скорость и ускорение, об/с и об/с².
constexpr float    RET_VEL      = 2.0f;
constexpr float    RET_ACC      = 20.0f;
// Измерение фиксирующего момента: медленный ход туда и обратно.
constexpr float    COG_HZ       = 30.0f;  // частота фиксирующего момента на этом ходу
constexpr float    COG_PERIODS  = 30.0f;  // столько его периодов усредняется на каждом ходу
constexpr unsigned COG_PASSES   = 4;      // ходов: две пары «туда-обратно»
constexpr float    COG_SKIP     = 1.5f;   // периоды в начале хода — разгон, не учитываются
constexpr float    COG_RAMP_S   = 0.05f;  // время разгона
constexpr unsigned COG_HARM     = 4;      // номер гармоники электрического угла

} // namespace

// ------------------------------------------------------------------ конфигурация

void Ctl::init(uint16_t pwm_ar)
{
    std::construct_at(this); // все поля — в начальные значения
    pwm_ar_ = pwm_ar;
}

void Ctl::build_cfg(Cfg &c) const
{
    const auto par = [](Par id) { return static_cast<float>(g_par[id]); };
    c = {};

    c.pwm_ar = static_cast<float>(pwm_ar_);
    c.f_ctl  = static_cast<float>(hw::PWM_TIM_HZ) / (2.0f * c.pwm_ar);
    c.dt     = 1.0f / c.f_ctl;
    c.d_max  = 1.0f - hw::ADC_WINDOW_S * c.f_ctl;
    c.pwm_scale = c.pwm_ar * PwmMod::UNIT;
    c.pwm_mid   = static_cast<int32_t>(0.5f * c.pwm_scale);
    c.pwm_top   = static_cast<int32_t>(c.d_max * c.pwm_scale);

    // Контур тока: компенсация полюса мотора, kp = L·wc, ki = R·wc.
    // Задержка расчёта и ШИМ — 1,5 периода: полоса выше f/12 теряет запас по фазе.
    const float r  = par(P_R_MOHM) * 1e-3f;
    const float l  = par(P_L_10UH) * 1e-5f;
    const float wc = std::min(TWO_PI * par(P_CUR_BW), TWO_PI * c.f_ctl / 12.0f);
    c.i_max  = par(P_I_MAX) * 1e-3f;
    c.i_cont = std::min(par(P_I_CONT) * 1e-3f, c.i_max);
    c.foc = {
        .kp         = l * wc,
        .ki_dt      = r * wc * c.dt,
        .r          = r,
        .l          = l,
        .inv_r      = 1.0f / r,
        .psi        = par(P_FLUX) * 1e-6f,
        .i_char     = par(P_FLUX) * 1e-6f / l,
        .u_max      = c.d_max - 0.01f,
        .fw_i_max   = std::min(par(P_FW_IMAX) * 1e-3f, 0.9f * c.i_max),
        .fw_w_dt    = TWO_PI * FW_BW_HZ * c.dt,
        .regen_w    = par(P_REGEN_W) * 0.1f,
        .burn_i_max = c.i_max,
    };
    // Контур скорости задаётся полосой: kp = 2π·f / (ускорение на ампер). Ускорение на ампер
    // (отношение момента к инерции) измеряет команда Tune.
    c.pos_kp    = par(P_POS_KP);
    c.vel_kp    = TWO_PI * par(P_VEL_BW) / par(P_ACCEL_A);
    c.vel_ki_dt = c.vel_kp * par(P_VEL_KI) * c.dt;
    c.vel_ff    = par(P_VEL_FF) * 0.01f;
    c.acc_ff    = par(P_ACC_FF) * 0.01f / par(P_ACCEL_A);
    c.accel_a   = par(P_ACCEL_A);
    c.vbus_lead = hw::VBUS_TAU_S * c.f_ctl;

    // Компенсация фиксирующего момента. Ток доходит до обмотки с задержкой расчёта и
    // контура тока — фаза упреждается по скорости; выше полосы контура тока компенсация
    // бесполезна (и не нужна: инерция сглаживает) — к этой частоте она сходит на нет.
    const float cog_per_rev = static_cast<float>(COG_HARM) * par(P_POLE_PAIRS);
    c.cog_amp   = par(P_COG_AMP) * 1e-3f;
    c.cog_phase = Angle{ static_cast<uint32_t>(par(P_COG_PH) * (Angle::PER_TURN / 360.0f)) };
    c.cog_lead  = cog_per_rev * (hw::CTL_DELAY_PERIODS * c.dt + 1.0f / wc);
    c.cog_fade  = cog_per_rev * TWO_PI / wc;
    c.cog_kw    = std::numbers::pi_v<float> * cog_per_rev / par(P_ACCEL_A);

    // Наблюдатель: критическое демпфирование; частота ограничена устойчивостью
    // дискретной схемы «прогноз-поправка».
    const float wn = std::min(TWO_PI * par(P_OBS_BW), 0.4f * c.f_ctl);
    c.obs_kp   = 2.0f * wn * c.dt;
    c.obs_ki_q = wn * wn * c.dt / Angle::PER_TURN;

    c.pole_pairs = g_par[P_POLE_PAIRS];
    c.w_e_scale  = TWO_PI * par(P_POLE_PAIRS);
    // Упреждение электрического угла не должно выходить за ±0,4 оборота (диапазон int32).
    c.delay_turns = par(P_POLE_PAIRS) * c.dt * hw::CTL_DELAY_PERIODS;
    c.lag_max     = par(P_FLUX_LAG) * (0.1f / 360.0f);
    c.lag_k       = c.lag_max * (1.0f / LAG_W0);
    c.lag_dly     = par(P_POLE_PAIRS) * par(P_FLUX_DLY) * 1e-6f;
    c.w_max       = std::clamp(0.4f / c.delay_turns, 1.0f, 200.0f);

    c.i2t_alpha   = c.dt / par(P_I2T_TAU);
    c.i_open      = std::min(par(P_I_OPEN) * 1e-3f, c.i_max);
    c.oc_trip     = par(P_OC_TRIP) * 1e-3f;
    c.ov_limit    = par(P_OV_LIMIT) * 0.1f;
    c.ov_soft     = c.ov_limit - 3.0f;
    c.d2_alpha    = c.dt / D2_TAU_S;
    c.regen_v_inv = 1.0f / 2.0f; // тормозящий ток падает до нуля за 1 В до порога аварии
    c.uv_limit    = par(P_UV_LIMIT) * 0.1f;
    c.uv_ticks    = static_cast<uint32_t>(0.005f * c.f_ctl);
    c.init_settle = static_cast<uint32_t>(0.1f * c.f_ctl);
    c.err_limit   = par(P_ERR_LIMIT) * (0.1f / 360.0f);
    c.err_ticks   = static_cast<uint32_t>(par(P_ERR_TIME) * 1e-3f * c.f_ctl) + 1u;
    c.inpos_win   = par(P_INPOS_WIN) * (0.01f / 360.0f);

    c.steps_rev = xrbus::bus_mode() ? xrbus::BUS_STEPS_REV : g_par[P_STEPS_REV];
    const auto n = static_cast<unsigned>(par(P_SMOOTH) * 1e-4f * c.f_ctl + 0.5f);
    c.smooth_n1 = static_cast<uint16_t>(std::clamp((n + 1u) / 2u, 1u, CmdFilter::MAX_N));
    c.smooth_n2 = static_cast<uint16_t>(std::clamp(n / 2u, 1u, CmdFilter::MAX_N));
    c.dir_sign  = g_par[P_DIR_INV] ? -1 : 1;
    c.off_brake = g_par[P_OFF_MODE] != 0;
    c.mode_open = g_par[P_MODE] != 0;

    const auto spr = static_cast<float>(c.steps_rev);
    c.test_vel  = par(P_TEST_VEL) * (1.0f / 60.0f) * spr;
    c.test_acc  = par(P_TEST_ACC) * spr;
    c.test_dist = std::max<int32_t>(1, static_cast<int32_t>(par(P_TEST_DIST) * 0.01f * spr + 0.5f));
    c.test_pause = static_cast<uint32_t>(par(P_TEST_PAUSE) * 0.001f * c.f_ctl + 0.5f);
    c.cog_vel   = COG_HZ / cog_per_rev * spr;
    c.cog_acc   = c.cog_vel / COG_RAMP_S;
    c.cog_dist  = static_cast<int32_t>((COG_PERIODS + 2.0f * COG_SKIP) / cog_per_rev * spr) + 1;
}

void Ctl::sync_command()
{
    cmdf.set_position(obs.rev, obs.th.turns());
    step_in_.reset();
    test_sub_ = 0;
}

bool Ctl::apply_cfg(const Cfg &c)
{
    const Cfg *old  = cfg_;
    const bool path = !old || old->steps_rev != c.steps_rev || old->smooth_n1 != c.smooth_n1 ||
                      old->smooth_n2 != c.smooth_n2 || old->f_ctl != c.f_ctl;
    if (!path) {
        cfg_ = &c;
        return true;
    }
    // Тракт задания перестраивается только при отключённом моторе: меняется масштаб
    // накопленного положения. Параметры тракта помечены PF_OFF, сюда с включённым
    // мотором попасть нельзя — проверка на случай ошибки в вызывающем коде.
    hal::IrqLock lock;
    if (drive_on())
        return false;
    cfg_ = &c;
    cmdf.config(c.steps_rev, c.smooth_n1, c.smooth_n2, c.f_ctl);
    sync_command();
    return true;
}

Position Ctl::position() const
{
    const Cfg &c = cfg();
    uint32_t   th;
    int32_t    rev, cs;
    State      st;
    {
        hal::IrqLock lock;
        th  = obs.th.q;
        rev = obs.rev;
        st  = state;
        cs  = cmdf.position_steps(c.steps_rev);
    }
    const auto a = static_cast<int32_t>(static_cast<uint32_t>(rev) * c.steps_rev +
                                        static_cast<uint32_t>((static_cast<uint64_t>(th) * c.steps_rev) >> 32));
    const int32_t actual = a * c.dir_sign;
    return { actual, (st == State::run || st == State::open) ? cs * c.dir_sign : actual };
}

// ---------------------------------------------------------------------- выходы

PwmDuty Ctl::brake()
{
    mod.reset();
    return { 0, 0, 0, 0 };
}

PwmDuty Ctl::output(const Cfg &c, Vec2 v)
{
    // Вольты → доля питания → единицы модулятора, одним множителем.
    const float k = c.pwm_scale / std::max(vbus, 6.0f);
    return mod.compute({ v.a * k, v.b * k }, c.pwm_mid, c.pwm_top);
}

void Ctl::fault_enter(uint32_t bits)
{
    if (ident == Ident::running)
        ident = Ident::failed;
    faults = faults | bits;
    cog_.active = false;
    if (state == State::cal)
        g_calrun.abort(cal::Error::abort);
    state  = State::fault;
    in_pos = false;
    id_ref = iq_ref = 0.0f;
    test.off();
    foc.reset();
}

void Ctl::drive_stop()
{
    if (ident == Ident::running)
        ident = Ident::failed;
    state  = State::off;
    in_pos = false;
    cog_.active = false;
    id_ref = iq_ref = w_ref = 0.0f;
    test.off();
    foc.reset();
}

void Ctl::drive_start(State s)
{
    foc.reset();
    pi_w_.reset();
    want_f_     = 0.0f;
    iq_limited_ = 0;
    sync_command();
    if (xrbus::bus_mode()) { // задание шины продолжается от фактического положения
        xrbus::g_xrbus.restart(pos_bus());
        bus_rem_ = 0;
    }
    open_i_  = 0.0f;
    resync_  = false;
    err_cnt_ = uv_cnt_ = mag_cnt_ = par_cnt_ = 0;
    test.off();
    req_test = TestReq::none;
    state    = s;
}

// ---------------------------------------------------------- тестовый генератор

namespace {

// Наибольший тормозящий ток q на скорости w (об/с) при напряжении питания v: те же
// ограничения, что в run_step, — баланс мощности с наибольшим достижимым током рассеивания
// и круг достижимых токов. Для расчёта тормозного пути фоном.
float brake_iq_max(const Cfg &c, float w, float v, float p_bus)
{
    const float we  = w * c.w_e_scale;
    const float r   = c.foc.r;
    const float x   = we * c.foc.l;
    const float iz2 = 1.0f / (r * r + x * x);
    const float k   = c.foc.i_char * x * iz2;
    const float id0 = -k * x;
    const float rho = c.foc.u_max * v * std::sqrt(iz2);
    const float id  = std::min(std::max(-c.foc.burn_i_max, id0 - BURN_MARGIN * rho), 0.0f);
    const float e0  = we * c.foc.psi;

    float       q    = c.i_max;
    const float disc = e0 * e0 - 4.0f * r * (r * id * id + p_bus);
    if (disc > 0.0f)
        q = std::min(q, (e0 - std::sqrt(disc)) * 0.5f * c.foc.inv_r);
    const float rl = IQ_V_MARGIN * rho;
    const float dd = id - id0;
    return std::min(q, std::sqrt(std::max(rl * rl - dd * dd, 0.0f)) + k * r);
}

} // namespace

void Ctl::plan_test_dec(const Cfg &c)
{
    if (!(c.foc.psi > 0.0f) || c.mode_open) {
        test_heat = 0.0f; // потока не знаем (Tune не делали) или мотор без обратной связи
        test_dec_slow = c.test_acc;
        test_dec      = c.test_acc;
        return;
    }
    // Тормозной путь со скорости хода: сумма w·dw/a(w) по участкам скорости. Трение и потери
    // в стали помогают тормозить и в расчёт не входят — это запас. Считается дважды: со
    // всплеском в диод D2 и без него; для первого — ещё и энергия, которую он получит.
    constexpr unsigned N = 16;
    const float spr = static_cast<float>(c.steps_rev);
    const float top = c.test_vel / spr, acc = c.test_acc / spr; // об/с, об/с²
    const float v   = std::max(vbus, c.uv_limit);
    const float p_fast = c.foc.regen_w + D2_PEAK_W;
    float       fast = 0.0f, slow = 0.0f, heat = 0.0f;
    for (unsigned n = 0; n < N; n++) {
        const float w  = top * (static_cast<float>(n) + 0.5f) * (1.0f / N);
        const float k  = TEST_DEC_SHARE * c.accel_a;
        const float af = std::max(std::min(acc, k * brake_iq_max(c, w, v, p_fast)), 1.0f);
        const float as = std::max(std::min(acc, k * brake_iq_max(c, w, v, c.foc.regen_w)), 1.0f);
        fast += w / af;
        slow += w / as;
        const float q = af / c.accel_a; // ток торможения; ток d, если он есть, нагрев только убавит
        const float p = (w * c.w_e_scale * c.foc.psi - c.foc.r * q) * q - BOARD_W;
        heat += std::clamp(p, 0.0f, p_fast) / af;
    }
    // Равнозамедленный ход той же длины: путь = sum·top/N, замедление = top²/(2·путь).
    const float k = 0.5f * top * static_cast<float>(N) * spr;
    test_heat     = heat * top * (1.0f / N);
    test_dec_slow = std::min(c.test_acc, k / slow);
    test_dec      = std::min(c.test_acc, k / fast);
}

void Ctl::request_test(TestReq rq)
{
    plan_test_dec(cfg());
    req_test = rq;
}

int32_t TestGen::tick(const Cfg &c, TestReq rq, int limited, float w_act, float dec)
{
    Test m = mode; // режим меняет только быстрый контур: читаем один раз
    if (rq == TestReq::stop) {
        stop = true;
    } else if (rq != TestReq::none && m == Test::off) {
        m = rq == TestReq::move ? Test::move : Test::jog;
        start(m, rq == TestReq::jog_neg ? -1 : 1, c.test_vel, c.test_acc, dec, c.test_dist, 0, c.test_pause);
    }
    if (m == Test::off || m == Test::ident)
        return 0;
    if (m == Test::move || m == Test::jog) { // ход по параметрам: правки — сразу
        vel_lim   = c.test_vel;
        acc_lim   = c.test_acc;
        dec_lim   = dec > 0.0f && dec < acc_lim ? dec : acc_lim;
        dist      = c.test_dist;
        pause_len = c.test_pause;
    }
    // Остаток хода — от положения: туда — до dist, обратно — до начала. Так длину можно менять
    // на ходу, а перебег в конце не копится (обратный ход идёт к прежнему началу).
    if (m != Test::jog)
        remain = dir == dir0 ? dist - pos : pos;

    // Мотор не успевает за заданием: ток q в пределе. Тогда генератор не уходит от мотора:
    // если мотор не может разгоняться быстрее — задание идёт не быстрее мотора, если не может
    // быстрее тормозить (иначе вернул бы в шину больше, чем она примет) — не медленнее.
    // Иначе растёт ошибка слежения и ход кончается аварией. Выход из предела — дальше по
    // обычным кривым, без скачка скорости. Ход, не успевший остановиться в цели, проходит её
    // и останавливается дальше, а обратный ход возвращается к прежнему концу.
    // Обычный предел по току считается, только пока вал вращается: зажатый или
    // перегруженный вал должен давать ошибку слежения, а не ждать вечно.
    const float dv    = acc_lim * c.dt;
    const float w_dir = std::max(w_act * static_cast<float>(dir), 0.0f);
    int         push  = limited * dir; // > 0 — мотору не хватает момента по ходу, < 0 — против хода
    if ((limited == 2 || limited == -2) && w_dir < static_cast<float>(c.steps_rev))
        push = 0;
    const auto follow = [&](float vn) {
        return push > 0 ? std::min(vn, w_dir) : push < 0 ? std::max(vn, std::min(w_dir, vel_lim)) : vn;
    };
    if (m == Test::jog || stop) {
        const float target = stop ? 0.0f : vel_lim;
        v = follow(v < target ? std::min(v + dv, target) : std::max(v - dv, target));
        if (stop && v <= 0.0f) {
            mode = Test::off;
            v    = 0.0f;
            return 0;
        }
    } else {
        if (pause) {
            if (--pause == 0 && remain <= 0) // пауза после хода: разворот
                dir = static_cast<int8_t>(-dir);
            return 0;
        }
        // Торможение по кривой v = sqrt(2·a·s): приходим в цель с нулевой скоростью. Кривая —
        // по замедлению dec_lim, которое мотор осилит (Ctl::plan_test_dec). Скорость падает не
        // быстрее заданного ускорения, даже если оказалась над кривой или Test vel уменьшили
        // на ходу.
        const float v_stop = remain > 0 ? std::sqrt(2.0f * dec_lim * static_cast<float>(remain)) : 0.0f;
        v = follow(std::max(v - dv, std::min({ v + dv, vel_lim, v_stop })));
    }
    frac += v * c.dt;
    auto n = static_cast<int32_t>(frac);
    frac -= static_cast<float>(n);

    if (m != Test::jog && !stop) {
        bool done = false;
        // В цель приходим на малой скорости (на кривой торможения она здесь не больше 2·dv);
        // с большой — не встаём рывком, а проходим цель и останавливаемся дальше.
        if (remain > 0 && n >= remain && v <= 3.0f * dv) {
            n    = remain;
            done = true;
        }
        remain -= n;
        pos += dir == dir0 ? n : -n;
        if (remain <= 0 && v <= 0.0f)
            done = true; // остановились за целью
        if (done) {
            v     = 0.0f;
            frac  = 0.0f;
            pause = std::max<uint32_t>(pause_len, 1); // разворот — по концу паузы
            if (passes && --passes == 0)
                mode = Test::off; // последний ход сделан
        }
    }
    return n * dir;
}

// ------------------------------------------------------------ рабочие режимы

// Задание: шаги со входа плюс тестовый генератор, затем сглаживание.
void Ctl::fast_command()
{
    const State st = state;
    // XRbus: задание шины идёт каждый период — часы и отрезки живут и при выключенном моторе.
    const int32_t bus_d = xrbus::bus_mode() ? xrbus::g_xrbus.advance(bus_now) : 0;
    if (st != State::run && st != State::open)
        return;
    if (xrbus::bus_mode() && st == State::run) {
        if (xrbus::g_xrbus.lost(bus_now)) {
            fault_enter(flt::BUS_LOST);
            return;
        }
        if (xrbus::g_xrbus.line_alarm()) {
            fault_enter(flt::LINE);
            return;
        }
    }
    const Cfg &c = cfg();

    TestReq rq = req_test.get() != TestReq::none ? req_test.take() : TestReq::none;
    if (rq == TestReq::ident || rq == TestReq::cog || rq == TestReq::ret) {
        if (st != State::run || test.mode != Test::off || cmdf.moving()) {
            ident = Ident::failed;
        } else if (rq == TestReq::ret) {
            // Возврат вала после Tune: один ход на ret_steps, спокойно.
            const int32_t d = ret_steps;
            if (d == 0) {
                ident = Ident::done;
            } else {
                const float spr = static_cast<float>(c.steps_rev);
                ident    = Ident::running;
                ret_run_ = true;
                test.start(Test::ret, d > 0 ? 1 : -1, RET_VEL * spr, RET_ACC * spr, RET_ACC * spr, d > 0 ? d : -d, 1, 0);
            }
        } else if (rq == TestReq::ident) {
            test.mode = Test::ident;
            test.stop = false;
            ident     = Ident::running;
            id_       = {};
            id_.w0    = obs.w;
            ident_stuck = false;
        } else {
            // Генератор ведёт вал медленно туда и обратно, cog_step() копит гармонику.
            ident        = Ident::running;
            cog_         = {};
            cog_.phi     = obs.th * c.pole_pairs * COG_HARM;
            cog_.active  = true;
            cog_.collect = true;
            const auto pause = static_cast<uint32_t>(COG_PAUSE_S * c.f_ctl);
            test.start(Test::cog, 1, c.cog_vel, c.cog_acc, c.cog_acc, c.cog_dist, COG_PASSES, pause, pause);
        }
        rq = TestReq::none;
    }
    // Замедление хода выбирается, пока он стоит (и заново, если поменяли параметры): сколько
    // энергии диод D2 ещё примет до начала ограничения, такую долю торможения и считаем
    // быстрой, остальное — медленным. Доли складываются по пути, то есть по 1/замедление.
    if (test.mode != Test::off && (test.v <= 0.0f || test_dec != leg_src_)) {
        leg_src_ = test_dec;
        const float room  = (0.5f * D2_AVG_W - regen_avg) * D2_TAU_S;
        const float heat  = test_heat;
        const float share = room >= heat ? 1.0f : std::max(room, 0.0f) / heat;
        leg_dec_ = share < 1.0f ? 1.0f / (share / leg_src_ + (1.0f - share) / test_dec_slow) : leg_src_;
    }
    // Задание в долях шага: шаги со входа — достроенные по времени, тестовый генератор — с
    // дробной частью своего положения (иначе на ходу тот же гул от целых шагов за период).
    const int32_t sub = cmdf.sub;
    const int32_t tn  = test.tick(c, rq, iq_limited_, obs.w * static_cast<float>(c.steps_rev), leg_dec_);
    const Test    tm  = test.mode;
    if (ret_run_ && tm == Test::off) [[unlikely]] { // ход возврата кончился (или остановлен командой)
        ret_run_ = false;
        ident    = Ident::done;
    }
    // Задание шины: 1/256 шага → 1/sub шага (sub — степень двойки), остаток копится.
    int32_t bus_in = 0;
    if (bus_d != 0 || bus_rem_ != 0) {
        const int     shift = 8 - std::countr_zero(static_cast<uint32_t>(sub));
        const int32_t v     = bus_d + bus_rem_;
        bus_in   = v >> shift;
        bus_rem_ = v - bus_in * (1 << shift);
    }
    if (step_delta == 0 && step_in_.off == 0 && tn == 0 && test_sub_ == 0 && tm == Test::off && bus_in == 0) {
        step_in_.idle(); // стоянка: ни шагов, ни хода — задание не меняется
        cmdf.update(0);
        return;
    }
    const float   tf  = tm == Test::move || tm == Test::jog || tm == Test::cog || tm == Test::ret ? static_cast<float>(test.dir) * test.frac : 0.0f;
    const auto    ts  = static_cast<int32_t>(tf * static_cast<float>(sub));
    cmdf.update(step_in_.update(step_delta * c.dir_sign, step_age_, sub) + tn * sub + ts - test_sub_ + bus_in * c.dir_sign);
    test_sub_ = ts;
}

int32_t Ctl::pos_bus() const
{
    const Cfg     &c     = cfg();
    const uint64_t scale = static_cast<uint64_t>(c.steps_rev) * 256u;
    const uint64_t turns = static_cast<uint64_t>(static_cast<int64_t>(obs.rev)) * scale +
                           ((static_cast<uint64_t>(obs.th.q) * scale) >> 32);
    return static_cast<int32_t>(static_cast<uint32_t>(turns) * static_cast<uint32_t>(c.dir_sign));
}

PwmDuty Ctl::run_step(const Cfg &c, bool servo)
{
    const float cmd_frac = cmdf.frac_turn();

    // Ошибка положения: разность целых оборотов (мала) плюс разность долей.
    const float err = static_cast<float>(cmdf.rev - obs.rev) + (cmd_frac - obs.th.turns());
    pos_err = err;

    const float i_lim = i2t_limit ? c.i_cont : c.i_max;
    float       w;
    Angle       th_e;

    if (servo) {
        const Test tmode = test.mode;
        w     = obs.w;
        th_e  = obs.th * c.pole_pairs;
        w_ref = c.pos_kp * err + c.vel_ff * cmdf.vel;

        // Упреждения по току: на ускорение задания и против фиксирующего момента мотора.
        float ff = c.acc_ff * cmdf.acc_smooth;
        const float fade = 1.0f - std::fabs(w) * c.cog_fade;
        if (fade > 0.0f) {
            const Angle phi = th_e * COG_HARM + Angle::from_turns(w * c.cog_lead);
            // Измерение: вторая пара ходов идёт с первой оценкой; итог действует, пока фон
            // не перенёс его в параметры (иначе на это время компенсация пропадала бы).
            if (cog_.have_est && (tmode == Test::cog || ident == Ident::done)) {
                const SinCos sc = sincos(phi);
                ff += fade * (cog_.est.a * sc.s + cog_.est.b * sc.c);
            } else if (c.cog_amp > 0.0f) {
                ff += fade * c.cog_amp * sin(phi + c.cog_phase);
            }
        }

        const float v_over = std::max(vbus - c.ov_soft, 0.0f);
        // Сколько можно вернуть в шину: Regen max, всплеск в диод D2 (пока он не нагрет) и
        // снижение, когда напряжение всё-таки растёт.
        const float d2      = D2_PEAK_W * std::clamp(2.0f - regen_avg * (2.0f / D2_AVG_W), 0.0f, 1.0f);
        const float p_allow = c.foc.regen_w + d2 - REGEN_W_PER_V * v_over;
        id_ref = foc.id_ref(c.foc, w * c.w_e_scale, vbus, p_allow);
        // Ток d (ослабление поля, рассеивание энергии торможения) идёт поверх рабочего тока q:
        // по модулю он не больше Imax, так что кратковременно полный ток может дойти до
        // 1,41·Imax. От перегрева защищает I²t.
        //
        // Если рассеивание не справляется и напряжение шины растёт — ослабляем торможение:
        // лучше отстать от задания, чем получить аварию по перенапряжению.
        const float brk = i_lim * std::clamp((c.ov_limit - 1.0f - vbus) * c.regen_v_inv, 0.0f, 1.0f);
        float       lo  = w > 0.0f ? -brk : -i_lim;
        float       hi  = w < 0.0f ? brk : i_lim;

        // Что достижимо по напряжению и по мощности — по модели мотора (нужен поток, его
        // измеряет Tune). Установившиеся напряжения при токах id, iq:
        //   vd = R·id − X·iq,   vq = R·iq + X·(id + ψ/L),   X = ωэ·L.
        // Условие |v| ≤ V на плоскости (id, iq) — круг радиуса V/Z, Z² = R² + X², с центром
        //   id0 = −(ψ/L)·X²/Z²,  iq0 = −(ψ/L)·R·X/Z².
        // На большой скорости он мал: у 42-го мотора на 24 В и 3000 об/мин (ЭДС 43 В) —
        // 0,45 А вокруг id = −ψ/L. Задание вне круга контур тока не получит, а развязка осей
        // по заданию при этом насыщает ось d, ослабление поля пропадает, и мост выпрямляет ЭДС
        // в шину: торможение без управления и авария по перенапряжению. Поэтому:
        //  • ослабление поля получает упреждение — правый край круга для желаемого тока q
        //    (обратная связь по напряжению остаётся, она поправляет ошибки модели);
        //  • ток рассеивания не выходит за левую часть круга;
        //  • тормозящий ток не больше того, что даёт баланс мощности: в шину идёт
        //    |ωэ|·ψ·|iq| − R·(id² + iq²), и это не должно превышать допустимую рекуперацию
        //    (на шине 110 мкФ за диодом — запаса на миллисекунды);
        //  • задание тока q остаётся внутри круга при выбранном id.
        // Корни считаются, только когда без них не обойтись: при удержании и на малой скорости
        // круг накрывает все допустимые токи, и весь расчёт — одно деление.
        if (c.foc.psi > 0.0f && tmode != Test::ident) {
            const float we   = w * c.w_e_scale;
            const float r    = c.foc.r;
            const float x    = we * c.foc.l;
            const float iz2  = 1.0f / (r * r + x * x);
            const float k    = c.foc.i_char * x * iz2;
            const float id0  = -k * x, iq0 = -k * r;
            const float vm   = c.foc.u_max * vbus;
            const float rho2 = vm * vm * iz2;                            // квадрат радиуса круга
            // Запрос регулятора скорости прошлого периода, сглаженный: с большой инерцией (после
            // Tune с нагрузкой) коэффициент регулятора в амперах велик, и шум оценки скорости
            // даёт всплески запроса до предела. По сырому запросу упреждение то и дело задавало
            // ток d до −0,8 А на скорости, где ослабление поля не нужно (плата, 14.12.2026).
            want_f_ += (std::clamp(pi_w_.raw, -i_lim, i_lim) - want_f_) * (c.dt * (1.0f / WANT_TAU_S));
            const float want = want_f_;

            // Упреждение ослабления поля: если точка (id_fw, want) правее круга — на его край.
            const float dq = want - iq0, df = foc.id_fw - id0;
            const float f2 = FW_FF_MARGIN * FW_FF_MARGIN * rho2 - dq * dq;
            // Только пока поток не погашен (напряжение q того же знака, что скорость): круг
            // по параметрам может стоять левее настоящего, и упреждение увело бы ток d туда,
            // где он напряжение уже не снижает, а поднимает (см. CurrentLoop::id_ref).
            if (df > 0.0f && df * df > f2 && foc.vq * we > 0.0f)
                foc.id_fw = std::max(id0 + (f2 > 0.0f ? std::sqrt(f2) : 0.0f), -c.foc.fw_i_max);

            const float e0      = std::fabs(we) * c.foc.psi;
            float       burn    = foc.id_burn; // по измеренной мощности
            if (want * w < 0.0f) {
                const float q    = std::fabs(want);
                const float need = (e0 - r * q) * q - p_allow;
                if (need > 0.0f)
                    burn = std::max(burn, std::sqrt(need * c.foc.inv_r));
            }
            burn   = std::min(burn, c.foc.burn_i_max);
            id_ref = foc.id_fw;
            if (burn > -id_ref) // рассеивание просит больше, чем ослабление поля
                id_ref = std::min(id_ref, std::max({ -burn, id0 - BURN_MARGIN * std::sqrt(rho2), foc.id_lim }));

            // Меньший корень R·q² − e0·q + (R·id² + P) = 0; корней нет — потери в меди
            // покрывают любое торможение (малая скорость).
            const float bal  = r * id_ref * id_ref + p_allow;
            const float disc = e0 * e0 - 4.0f * r * bal;
            if (disc > 0.0f) {
                const float q1 = std::max((e0 - std::sqrt(disc)) * 0.5f * c.foc.inv_r, 0.0f);
                if (w > 0.0f)
                    lo = std::max(lo, -q1);
                else
                    hi = std::min(hi, q1);
            }

            // Круг при выбранном id: полуширина по оси q. Если она накрывает весь предел по
            // току — ограничивать нечего.
            const float dd    = id_ref - id0;
            const float s2    = IQ_V_MARGIN * IQ_V_MARGIN * rho2 - dd * dd;
            const float reach = i_lim + std::fabs(iq0);
            if (s2 < reach * reach) {
                const float s = s2 > 0.0f ? std::sqrt(s2) : 0.0f;
                // Пересечение с пределами по току и торможению; если оно пусто, берём
                // ближайшую к кругу точку из разрешённых.
                const float lo2 = std::max(lo, iq0 - s), hi2 = std::min(hi, iq0 + s);
                if (lo2 <= hi2) {
                    lo = lo2;
                    hi = hi2;
                } else {
                    lo = hi = std::clamp(iq0, lo, hi);
                }
            }
        }
        iq_ref = pi_w_.step(w_ref - w, c.vel_kp, c.vel_ki_dt, ff, lo, hi, i_lim);
        // Задание в пределе: ±1 — предел уже, чем по току (напряжение питания, торможение),
        // ±2 — обычный предел по току; знак — в какую сторону не хватает момента. Тестовый
        // генератор на это время не уходит от мотора (TestGen::tick).
        // Сторону берём по запросу регулятора: пределы могут сойтись в точку.
        iq_limited_ = static_cast<int8_t>(pi_w_.raw > iq_ref ? (iq_ref < i_lim ? 1 : 2)
                                          : pi_w_.raw < iq_ref ? (iq_ref > -i_lim ? -1 : -2) : 0);

        if (tmode == Test::ident) {
            iq_ref   = ident_step(c);
            err_cnt_ = 0; // контур положения разомкнут: ошибка слежения не считается
        } else if (c.err_limit > 0.0f && std::fabs(err) > c.err_limit) {
            if (++err_cnt_ >= c.err_ticks) {
                fault_enter(flt::FOLLOW);
                return brake();
            }
        } else {
            err_cnt_ = 0;
        }
        in_pos = !cmdf.moving() && std::fabs(err) < c.inpos_win;
    } else {
        // Разомкнутый микрошаг: вектор тока стоит в заданном положении.
        iq_limited_ = 0;
        w = std::clamp(cmdf.vel, -c.w_max, c.w_max);
        const float i_tgt = std::min(c.i_open, i_lim);
        open_i_ = std::min(open_i_ + c.i_open * c.dt * (1.0f / OPEN_RAMP_S), i_tgt);
        id_ref  = open_i_;
        iq_ref  = 0.0f;
        w_ref   = cmdf.vel;

        // cmd_frac < 1, но после округления float может дать ровно 1 — не выходим за uint32.
        th_e   = Angle{ static_cast<uint32_t>(std::min(cmd_frac, 0.99999994f) * Angle::PER_TURN) } * c.pole_pairs;
        in_pos = !cmdf.moving();
    }

    // Контур тока. Прямое преобразование — под углом на момент замера,
    // обратное — под углом середины будущего импульса ШИМ.
    // Оси d/q — по потоку, а он на ходу отстаёт от положения ротора: перемагничивание стали
    // даёт постоянный угол по ходу вращения, вихревые токи — растущий со скоростью. У мотора
    // платы — около 6° и ещё 5° на каждую 1000 об/мин (14.12.2026). Без поправки ток d на
    // скорости частично оказывается моментным: ток рассеивания −1 А тормозил мотор как −0,4 А
    // по оси q и гнал энергию в шину. Параметры Flux lag и Flux delay; нули — поправки нет.
    Angle th_f = th_e;
    if (servo)
        th_f = th_e - Angle::from_turns(std::clamp(w * c.lag_k, -c.lag_max, c.lag_max) + w * c.lag_dly);
    const Angle th_o = th_f + Angle::from_turns(w * c.delay_turns);
    const Vec2  v    = foc.step(c.foc, i, sincos(th_f), sincos(th_o), id_ref, iq_ref, w * c.w_e_scale, vbus);
    if (cog_.active)
        cog_step(c, th_e);
    return output(c, v);
}

// Измерение инерции: толчок током +I до заданной скорости, выбег, толчок −I, выбег.
// Для каждого толчка с выбегом: приращение скорости = K·∫iq·dt − (трение)·T. Из двух
// уравнений находятся K (ускорение на ампер) и трение. Ток берётся измеренный, а не заданный:
// на быстром разгоне лёгкого ротора контур тока заметно отстаёт от задания.
// На первом выбеге ток нулевой, и напряжение по оси q равно ЭДС — отсюда потокосцепление.
float Ctl::ident_step(const Cfg &c)
{
    // Ускорение на ампер — по двум участкам: толчок током i и выбег без тока (при повторе Tune
    // с большим током — участок на половине тока, см. IDENT_I_FRAC в ctl.hpp). На каждом
    // ускорение постоянно, и его даёт наклон прямой по оценке скорости: наблюдатель при
    // постоянном ускорении отстаёт на постоянную величину (≈ a·2/ωн), на наклон это не влияет.
    // Постоянный момент нагрузки (трение, преднатяг, вес оси) одинаков на обоих участках и
    // вычитается: K = (a_толчок − a_выбег) / (i_толчок − i_выбег). Прежняя оценка по разности
    // скоростей на собранной оси ошибалась вдвое: под трением наблюдатель отстаёт и на выбеге,
    // а вал успевал встать (15.12.2026). Торможение после выбега только останавливает вал.
    const float    i_id   = ident_frac * c.i_max;
    const float    wn     = c.obs_kp / (2.0f * c.dt);
    const uint32_t settle = static_cast<uint32_t>(IDENT_SETTLE / wn * c.f_ctl) + 1u;
    const float    t      = static_cast<float>(id_.t) * c.dt;
    const float    i_coast = ident_frac > IDENT_I_FRAC ? 0.5f * i_id : 0.0f;
    float          iq     = 0.0f;

    // Задание после измерения ставится в текущее положение — возврата рывком не будет.
    // Сброс тракта задания длинный, поэтому он идёт следующим периодом, отдельно от расчёта
    // режима (fast_end).
    const auto finish = [&](bool ok) {
        ident     = ok ? Ident::done : Ident::failed;
        test.mode = Test::off;
        resync_   = true;
    };

    if (test.stop) { // команда «стоп»
        finish(false);
        return 0.0f;
    }
    id_.t++;
    id_.W += (obs.w - id_.w0) * c.dt;
    switch (id_.phase) {
    case 0: // толчок
        iq = i_id;
        if (id_.t > settle) {
            id_.a.add(t, obs.w, foc.iq, id_.W);
            // Потокосцепление — наклон напряжения q по скорости: vq = R·iq + ωэ·(L·id + ψ), ток
            // постоянный. Падение на сопротивлении, мёртвое время моста и отставание оценки
            // скорости (при постоянном ускорении оно постоянно) уходят в смещение прямой.
            id_.e.add(obs.w - id_.w0, foc.vq - c.foc.l * obs.w * c.w_e_scale * foc.id, 0.0f);
        }
        if ((obs.w - id_.w0 >= IDENT_W && id_.a.f.n >= IDENT_MIN_N) || obs.w - id_.w0 >= 3.0f * IDENT_W ||
            id_.t >= static_cast<uint32_t>(IDENT_MAX_S * c.f_ctl)) {
            id_.push  = id_.t;
            id_.wp    = obs.w;
            id_.t     = 0;
            id_.phase = 1;
            // Вал не разогнался (зажат, нагрузка слишком велика) либо разгоняется еле-еле: ток
            // лишь немного больше трения оси — замер был бы грубым. Есть запас по току — ещё раз
            // с большим (app.cpp).
            if (id_.wp - id_.w0 < 0.5f || (id_.wp - id_.w0 < IDENT_W && ident_frac < IDENT_I_FRAC_MAX)) {
                ident_stuck = true;
                finish(false);
            }
        }
        break;
    case 1: // выбег без тока; при повторе с большим током — участок на половине тока толчка
        iq = i_coast;
        if (id_.t > settle) {
            id_.b.add(t, obs.w, foc.iq, id_.W);
            id_.f.add(obs.w - id_.w0, foc.vq - c.foc.l * obs.w * c.w_e_scale * foc.id, 0.0f);
        }
        // До половины набранной скорости (дальше трение может остановить вал) или до предела.
        if (id_.b.f.n >= IDENT_MIN_N &&
            (obs.w - id_.w0 <= 0.5f * (id_.wp - id_.w0) ||
             id_.t >= std::max(static_cast<uint32_t>(IDENT_COAST_S * c.f_ctl), id_.push))) {
            id_.t     = 0;
            id_.phase = 2;
        }
        break;
    default: // торможение тем же током до малой скорости, затем итог
        iq = -i_id;
        // Итог считается здесь, по куску за период: расчёт целиком в одном периоде быстрого
        // контура — лишние десятки микросекунд (у сборки «шина» запаса на них нет).
        if (id_.t == 1) {
            id_.ra = id_.a.reduce();
        } else if (id_.t == 2) {
            id_.rb = id_.b.reduce();
        } else if (id_.t == 3) {
            // Ускорение на участке — α − b·w: постоянная часть (ток минус трение покоя) и рост
            // трения со скоростью (густая смазка винта), общий для обоих участков. Прямая w(t)
            // на каждом участке давала ускорение на его средней скорости, а они разные (толчок
            // — с нуля, второй участок — у набранной скорости): рост трения приписывался
            // инерции, у оси с трением 0,35 А на месте и 0,5 А на 10 об/с — до +55 %
            // (22.12.2026). b — по кривизне обоих участков, не меньше нуля.
            const float den = id_.ra.rWW + id_.rb.rWW;
            const float b   = den > 0.0f ? std::clamp(-(id_.ra.rWw + id_.rb.rWw) / den, 0.0f, IDENT_B_MAX) : 0.0f;
            const float di  = id_.a.f.mean_i() - id_.b.f.mean_i();
            ident_accel_per_amp =
                id_.a.f.n >= IDENT_MIN_N && di > 0.0f && id_.ra.stt > 0.0f && id_.rb.stt > 0.0f
                    ? ((id_.ra.stw + b * id_.ra.stW) / id_.ra.stt - (id_.rb.stw + b * id_.rb.stW) / id_.rb.stt) / di
                    : 0.0f;
        } else if (id_.t == 4) {
            // Поток — общий наклон двух участков (у каждого своё смещение: свой ток и своё
            // отставание оценки скорости). Прежняя оценка — vq / ωэ на выбеге без тока — годилась
            // только свободному валу: под трением собранной оси вал тормозит за миллисекунды,
            // оценка скорости отстаёт и завышена, поток выходил заниженным на 15–40 %
            // (22.12.2026, оси с преднатягом гаек).
            const float sxx = id_.e.sxx() + id_.f.sxx();
            ident_flux = id_.wp - id_.w0 >= IDENT_W_FLUX && sxx > 0.0f
                             ? std::max((id_.e.sxy() + id_.f.sxy()) / (sxx * c.w_e_scale), 0.0f)
                             : 0.0f;
        } else if (obs.w - id_.w0 <= 0.1f * (id_.wp - id_.w0) || id_.t >= 2u * id_.push) {
            finish(ident_accel_per_amp > 1.0f);
        }
        break;
    }
    return iq;
}

// Измерение фиксирующего (зубцового) момента. Баланс моментов в единицах тока:
// a/K = iq + i_фикс(θ) − i_трения, откуда ток компенсации x = iq − a/K (трение — постоянная
// составляющая, в гармонику не попадает). Равенство не зависит от поведения контура и от
// того, включена ли уже компенсация. Гармоника выделяется интегралом по углу (вес отсчёта —
// пройденный угол со знаком), поэтому неравномерность хода её не искажает. Ходы туда и
// обратно усредняются: запаздывание оценки скорости сдвигает фазу в разные стороны.
// Первая пара ходов идёт рывками (лёгкий ротор проскакивает неустойчивые точки);
// вторая — уже с компенсацией по первой оценке, плавно, и потому точнее.
void Ctl::cog_step(const Cfg &c, Angle th_e)
{
    const Angle phi  = th_e * COG_HARM;
    const float dphi = (phi - cog_.phi).signed_turns() * static_cast<float>(test.dir);
    cog_.phi = phi;

    if (test.mode != Test::cog) { // генератор отработал все ходы либо остановлен
        const bool ok = cog_.pass == COG_PASSES;
        cog_.active   = false;
        ident_cog = ok ? cog_.est : Vec2{};
        ident     = ok ? Ident::done : Ident::failed;
        return;
    }
    if (test.pause) { // пауза перед ходом
        cog_.collect = cog_.pass < COG_PASSES;
        cog_.travel  = 0.0f;
        return;
    }
    if (!cog_.collect)
        return;
    cog_.travel += dphi;
    if (cog_.travel < COG_SKIP)
        return;

    // Слагаемое с ускорением берётся по частям: ∫a·sin(φ)dφ = −π·N·∫w²·cos(φ)dφ, N — периодов
    // на оборот. Напрямую (a·dφ) нельзя: шумы ускорения и приращения угла идут из одного
    // наблюдателя, их произведение даёт ложную гармонику больше самой величины.
    const float  w2 = c.cog_kw * obs.w * obs.w;
    const SinCos sc = sincos(phi);
    cog_.s += (foc.iq * sc.s + w2 * sc.c) * dphi;
    cog_.c += (foc.iq * sc.c - w2 * sc.s) * dphi;
    cog_.tot += dphi;
    if (cog_.tot >= COG_PERIODS) {
        const float k   = 2.0f / cog_.tot;
        const Vec2  res = { cog_.s * k, cog_.c * k };
        if (cog_.pass & 1u) { // пара готова
            cog_.est      = { 0.5f * (cog_.res.a + res.a), 0.5f * (cog_.res.b + res.b) };
            cog_.have_est = true;
        }
        cog_.res = res;
        cog_.pass++;
        cog_.s = cog_.c = cog_.tot = 0.0f;
        cog_.collect = false;
    }
}

// Мотор отключён, режим «свободен»: контур держит нулевой ток, вал вращается от руки.
// Отключить ключи совсем нельзя (см. doc/research/design-notes.md, раздел 9).
PwmDuty Ctl::off_free(const Cfg &c)
{
    const Angle th_e = obs.th * c.pole_pairs;
    const Angle th_o = th_e + Angle::from_turns(obs.w * c.delay_turns);
    return output(c, foc.step(c.foc, i, sincos(th_e), sincos(th_o), 0.0f, 0.0f, obs.w * c.w_e_scale, vbus));
}

PwmDuty Ctl::cal_step(const Cfg &c, bool enc_ok)
{
    const cal::Out out = g_calrun.step({ i.a, i.b, vbus, enc_raw, enc_ok });

    const cal::Status st = g_calrun.status;
    if (st == cal::Status::done || st == cal::Status::failed) {
        drive_stop();
        return brake();
    }
    if (out.brake) {
        foc.reset();
        return brake();
    }
    const SinCos sc = sincos(out.theta);
    if (out.current_mode) {
        id_ref = out.id_ref;
        return output(c, foc.step(c.foc, i, sc, sc, out.id_ref, 0.0f, 0.0f, vbus));
    }
    foc.reset();
    return output(c, { out.vd * sc.c, out.vd * sc.s });
}

// ------------------------------------------------------------- быстрый контур

void Ctl::fast_begin(uint16_t adc_ia, uint16_t adc_ib, uint16_t adc_vbus, int32_t step_delta_, float step_age)
{
    const Cfg  &c  = cfg();
    const State st = state; // состояние меняет только быстрый контур: читаем один раз
    const uint32_t n = ticks + 1;

    ticks      = n;
    step_delta = step_delta_;
    step_age_  = step_age;
    // Напряжение питания измеряется за RC-цепью (≈ 1 мс), а при торможении растёт на вольты
    // за миллисекунду. Восстанавливаем быстрое значение: отсчёт + наклон × постоянная времени.
    const float v_raw = static_cast<float>(adc_vbus) * hw::VBUS_PER_LSB;
    if (n == 1)
        vbus_raw_ = vbus = v_raw;
    vbus_slope_ += 0.2f * ((v_raw - vbus_raw_) - vbus_slope_);
    vbus_raw_ = v_raw;
    vbus += 0.5f * (v_raw + c.vbus_lead * vbus_slope_ - vbus);

    if (st == State::init) {
        // Мост в тормозе, тока нет: копим смещения усилителей.
        if (init_cnt_ >= c.init_settle) {
            init_sa_ += static_cast<float>(adc_ia);
            init_sb_ += static_cast<float>(adc_ib);
        }
        return;
    }

    i.a = hw::IA_SIGN * hw::AMP_PER_LSB * (static_cast<float>(adc_ia) - off_a);
    i.b = hw::IB_SIGN * hw::AMP_PER_LSB * (static_cast<float>(adc_ib) - off_b);

    // Защиты.
    uint32_t f = req_fault.get() ? req_fault.take() : 0;
    if (std::fabs(i.a) > c.oc_trip || std::fabs(i.b) > c.oc_trip) {
        if (++oc_cnt_ >= 2) // два отсчёта подряд: одиночная помеха не роняет привод
            f |= flt::OVERCURRENT;
    } else {
        oc_cnt_ = 0;
    }
    if (vbus > c.ov_limit)
        f |= flt::OVERVOLT;
    if ((st == State::run || st == State::open || st == State::cal) && vbus < c.uv_limit) {
        if (++uv_cnt_ >= c.uv_ticks)
            f |= flt::UNDERVOLT;
    } else {
        uv_cnt_ = 0;
    }
    if (f)
        fault_enter(f);
}

PwmDuty Ctl::fast_end(uint16_t enc_raw_, bool parity_ok, bool no_mag)
{
    const Cfg  &c      = cfg();
    const State st     = state; // после fast_begin(): защиты могли увести в аварию
    const bool  enc_ok = parity_ok && !no_mag;

    // Наблюдатель.
    Angle meas{};
    if (enc_ok) {
        enc_raw  = enc_raw_;
        meas     = g_enc_lut.apply(enc_raw_);
        mag_cnt_ = par_cnt_ = 0;
    } else {
        enc_errors++;
        ++(parity_ok ? mag_cnt_ : par_cnt_);
    }
    obs.update(c, enc_ok, meas, st == State::run ? cmdf.acc * c.dt : 0.0f);

    // Сброс аварий по запросу фона.
    if (req_clear.get())
        faults = faults & ~req_clear.take();

    PwmDuty duty;
    switch (st) {
    case State::init:
        duty = brake();
        if (enc_ok)
            obs.snap(meas); // наблюдатель сразу встаёт на измеренный угол
        if (++init_cnt_ >= c.init_settle + INIT_SAMPLES) {
            off_a = init_sa_ * (1.0f / INIT_SAMPLES);
            off_b = init_sb_ * (1.0f / INIT_SAMPLES);
            state = State::off;
            if (std::fabs(off_a - ADC_MID) > OFFSET_TOL || std::fabs(off_b - ADC_MID) > OFFSET_TOL)
                fault_enter(flt::ADC_OFFSET);
        }
        break;

    case State::fault:
        duty    = brake();
        req_cal = false;
        if (!faults)
            drive_stop();
        break;

    case State::off:
        req_test = TestReq::none;
        if (req_cal) {
            req_cal = false;
            if (g_calrun.status == cal::Status::running) {
                foc.reset();
                uv_cnt_ = 0;
                state   = State::cal;
                duty    = brake();
                break;
            }
        }
        if (req_enable && !req_brake && vbus >= c.uv_limit && (c.mode_open || calibrated)) {
            // Подготовка и первый шаг режима — в разные периоды: вместе они на четверть
            // длиннее обычного периода (замер на плате: 2146 тактов против 1563). На этом
            // периоде контур ещё держит нулевой ток, как и до включения.
            drive_start(c.mode_open ? State::open : State::run);
            duty = calibrated ? off_free(c) : brake();
        } else if (c.off_brake || req_brake || !calibrated) {
            // Без калибровки ток не регулируем: знаки датчиков тока проверяет только она,
            // а при неверном знаке контур тока уходит вразнос.
            foc.reset();
            duty = brake();
        } else {
            duty = off_free(c);
        }
        break;

    case State::run:
    case State::open:
        if (st == State::run && (mag_cnt_ >= ENC_BAD_LIMIT || par_cnt_ >= ENC_BAD_LIMIT)) {
            fault_enter(mag_cnt_ >= ENC_BAD_LIMIT ? flt::ENC_MAGNET : flt::ENC_COMM);
            duty = brake();
        } else if (!req_enable) {
            drive_stop();
            duty = brake();
        } else if (resync_) {
            // Период после измерения инерции: задание — в текущее положение, ток нулевой.
            resync_ = false;
            sync_command();
            pi_w_.reset();
            want_f_ = 0.0f;
            id_ref = iq_ref = 0.0f;
            duty   = off_free(c);
        } else {
            duty = run_step(c, st == State::run);
        }
        break;

    case State::cal:
        duty = cal_step(c, enc_ok);
        break;

    default:
        duty = brake();
        break;
    }

    // Тепловая модель обмоток: отфильтрованный квадрат тока.
    i2t += c.i2t_alpha * (i.a * i.a + i.b * i.b - i2t);
    const float lim = c.i_cont * c.i_cont;
    if (i2t >= lim)
        i2t_limit = true;
    else if (i2t < 0.9f * lim)
        i2t_limit = false;

    // Нагрев D2: средняя мощность, уходящая из моста в шину, без потребления платы (всё, кроме работы под
    // управлением, — без возврата: мост закорочен или ведёт нулевой ток).
    p_bus = state == State::run ? -(foc.vd * foc.id + foc.vq * foc.iq) : 0.0f;
    regen_avg += c.d2_alpha * (std::max(p_bus - BOARD_W, 0.0f) - regen_avg);

    // XRbus: состояние и положение для ответа мастеру.
    if (xrbus::bus_mode()) {
        const State now = state;
        const auto  bits = static_cast<uint8_t>((now == State::run ? xrbus::st::OP : 0u) |
                                                (now == State::fault ? xrbus::st::FAULT : 0u) |
                                                (in_pos ? xrbus::st::IN_POS : 0u));
        const int32_t p = pos_bus();
        xrbus::g_xrbus.snapshot(bits, p);
        xrbus::g_xrbus.line_track(bus_now, p);
    }

    if (g_scope.active())
        g_scope.tick();
    return duty;
}
