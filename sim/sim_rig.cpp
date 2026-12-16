#include "sim_rig.hpp"
#include "core/app.hpp"
#include "core/enc_lut.hpp"
#include "core/hw_const.hpp"
#include "core/params.hpp"
#include "core/xrbus.hpp"
#include "hal_host.hpp"
#include <cmath>

void Rig::common(unsigned ar)
{
    m         = Motor{};
    pwm_ar    = ar;
    period    = 2.0 * ar / hw::PWM_TIM_HZ;
    vbus_meas = m.vbus;
    duty_next = {};
    ms_acc    = 0.0;
    parity_error = false;
}

void Rig::init_bare()
{
    unsigned ar = hw::pwm_ar_for_khz(g_par[P_PWM_KHZ]);
    common(ar);
    use_app = false;
    g_ctl.init(static_cast<uint16_t>(ar));
    g_ctl.build_cfg(cfg_);
    g_ctl.apply_cfg(cfg_);
}

void Rig::init_app()
{
    unsigned ar = app::init();
    common(ar);
    use_app = true;
}

void Rig::ideal_lut()
{
    for (unsigned i = 0; i < enc::LUT_SIZE; i++)
        g_enc_lut.t[i] = static_cast<uint16_t>(std::lround(m.true_turns_for_raw(i / 256.0) * 65536.0));
}

void Rig::tick(int32_t step_delta, float step_age)
{
    // Вершина счётчика: замеры.
    uint16_t a = m.adc_ia(), b = m.adc_ib();
    vbus_meas += (m.vbus - vbus_meas) * (period / 1e-3);
    uint16_t v   = m.adc_vbus(vbus_meas);
    uint16_t enc = m.encoder();

    // Регистры сравнения, рассчитанные на прошлом периоде, вступают в силу.
    std::array<double, 4> duty;
    for (int k = 0; k < 4; k++)
        duty[k] = static_cast<double>(duty_next[k]) / pwm_ar;

    g_ctl.bus_now = bus_time();
    bus_ticks += period * xrbus::TICK_HZ * clock_ratio();
    g_ctl.fast_begin(a, b, v, step_delta, step_age);
    g_ctl.fast_command();
    duty_next = g_ctl.fast_end(enc, !parity_error, m.enc_no_magnet);

    m.pwm_period(duty, period, substeps);

    if (use_app) {
        ms_acc += period * 1e3;
        while (ms_acc >= 1.0) {
            ms_acc -= 1.0;
            host::millis++;
            app::poll();
        }
    }
}

uint32_t Rig::bus_time(double dt) const
{
    return static_cast<uint32_t>(static_cast<uint64_t>(bus_ticks + dt * xrbus::TICK_HZ * clock_ratio()));
}

void Rig::run(double seconds)
{
    for (long n = std::lround(seconds / period); n > 0; n--)
        tick();
}

void StepGen::move(double steps, double v_max_, double acc_)
{
    target = pos + steps;
    v_max  = v_max_;
    acc    = acc_;
}

bool StepGen::done() const
{
    return std::fabs(target - pos) < 0.5 && std::fabs(vel) < 1e-9;
}

int32_t StepGen::tick(double dt)
{
    double dist = target - pos;
    double dir  = dist >= 0.0 ? 1.0 : -1.0;
    double v    = std::min({ std::fabs(vel) + acc * dt, v_max, std::sqrt(2.0 * acc * std::fabs(dist)) });
    double step = v * dt;
    if (step >= std::fabs(dist)) {
        pos = target;
        vel = 0.0;
    } else {
        pos += dir * step;
        vel = dir * v;
    }
    long want = std::lround(pos);
    auto d    = static_cast<int32_t>(want - emitted);
    emitted   = want;
    // Последний шаг — проход через want ∓ 0,5; сколько с тех пор прошло, по скорости.
    if (d != 0 && v > 0.0) {
        const double past = std::fabs(pos - (static_cast<double>(want) - (d > 0 ? 0.5 : -0.5)));
        age = static_cast<float>(std::clamp(past / (v * dt), 0.0, 1.0));
    }
    return d;
}
