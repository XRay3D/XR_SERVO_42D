#include "motor_model.hpp"
#include "core/hw_const.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

using std::numbers::pi;

double Motor::noise()
{
    // xorshift64* + преобразование Бокса — Мюллера
    auto uniform = [this] {
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        return static_cast<double>((rng * 0x2545F4914F6CDD1Dull) >> 11) / 9007199254740992.0;
    };
    double u1 = std::max(uniform(), 1e-300), u2 = uniform();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * pi * u2);
}

// Доля интервала [t0, t1] (в долях периода), когда плечо со скважностью d в высоком уровне.
static double high_fraction(double d, double t0, double t1)
{
    double a = 0.5 - 0.5 * d, b = 0.5 + 0.5 * d;
    double lo = std::max(t0, a), hi = std::min(t1, b);
    return hi > lo ? (hi - lo) / (t1 - t0) : 0.0;
}

void Motor::pwm_period(const std::array<double, 4> &duty, double period, unsigned substeps)
{
    const double h = period / substeps;
    // Мёртвое время: на каждом периоде обмотка теряет 2·t_dead·Vbus/T в сторону против тока
    // (если плечи переключаются).
    const double dead_a = (duty[0] > 0.0 || duty[1] > 0.0) ? 2.0 * t_dead / period : 0.0;
    const double dead_b = (duty[2] > 0.0 || duty[3] > 0.0) ? 2.0 * t_dead / period : 0.0;
    const double rb     = r * r_b_scale;

    for (unsigned k = 0; k < substeps; k++) {
        double t0 = static_cast<double>(k) / substeps, t1 = static_cast<double>(k + 1) / substeps;
        double fa = high_fraction(duty[0], t0, t1) - high_fraction(duty[1], t0, t1);
        double fb = high_fraction(duty[2], t0, t1) - high_fraction(duty[3], t0, t1);

        double va = (fa - dead_a * std::tanh(ia / 0.02)) * vbus;
        double vb = (fb - dead_b * std::tanh(ib / 0.02)) * vbus;

        double we = w * pp;
        double te = th * pp - flux_lag * std::tanh(w / 1.0) - flux_delay * we;
        double sn = std::sin(te), cs = std::cos(te);
        double dia = (va - r * ia + psi * we * sn) / l;
        double dib = (vb - rb * ib - psi * we * cs) / l;

        // Ток, потребляемый мостом из шины; диод не пускает ток обратно в источник.
        double i_bridge = fa * ia + fb * ib;
        double i_src    = std::max((v_supply - v_diode - vbus) / r_supply, 0.0);
        double i_tvs    = v_tvs > 0.0 ? std::max((vbus - v_tvs) / r_tvs, 0.0) : 0.0;
        double i_d2     = v_d2 > 0.0 ? std::max((vbus - v_d2) / r_d2, 0.0) : 0.0;
        double dv       = (i_src - i_bridge - i_logic - i_tvs - i_d2) / c_bus;
        e_tvs += vbus * i_tvs * h;
        p_tvs = std::max(p_tvs, vbus * i_tvs);
        e_d2 += vbus * i_d2 * h;
        p_d2 = std::max(p_d2, vbus * i_d2);

        double torque = pp * psi * (-ia * sn + ib * cs) - m_detent * std::sin(4.0 * te) - b_visc * w - m_load;
        // Сухое трение с залипанием.
        if (std::fabs(w) < 1e-3 && std::fabs(torque) <= m_coulomb) {
            torque = 0.0;
            w      = 0.0;
        } else {
            double s = std::fabs(w) < 1e-3 ? (torque > 0.0 ? 1.0 : -1.0) : (w > 0.0 ? 1.0 : -1.0);
            torque -= m_coulomb * s;
        }

        e_copper += (r * ia * ia + rb * ib * ib) * h;
        ia = open_circuit ? 0.0 : ia + dia * h;
        ib = open_circuit ? 0.0 : ib + dib * h;
        vbus += dv * h;
        w = locked ? 0.0 : w + torque / j * h;
        th += w * h;
        t += h;
    }
}

static uint16_t adc_clip(double x)
{
    return static_cast<uint16_t>(std::clamp(x, 0.0, 4095.0) + 0.5);
}

uint16_t Motor::adc_ia()
{
    return adc_clip(2048.0 + adc_off_a + hw::IA_SIGN * ia * adc_gain_a / hw::AMP_PER_LSB + adc_noise * noise());
}

uint16_t Motor::adc_ib()
{
    return adc_clip(2048.0 + adc_off_b + hw::IB_SIGN * ib * adc_gain_b / hw::AMP_PER_LSB + adc_noise * noise());
}

uint16_t Motor::adc_vbus(double v_filtered)
{
    return adc_clip(v_filtered / hw::VBUS_PER_LSB + 0.5 * noise());
}

double Motor::turns() const
{
    return th / (2.0 * pi);
}

uint16_t Motor::encoder()
{
    double a = enc_dir * turns() + enc_offset;
    double x = 2.0 * pi * a;
    a += enc_h1 * std::sin(x + enc_h1_ph) + enc_h2 * std::sin(2.0 * x + enc_h2_ph) + enc_h4 * std::sin(4.0 * x + enc_h4_ph);
    auto n = static_cast<long long>(std::floor(a * 16384.0 + enc_noise * noise() + 0.5));
    return static_cast<uint16_t>(((n % 16384) + 16384) % 16384);
}

double Motor::true_turns_for_raw(double raw_turn) const
{
    // Обращаем нелинейность итерацией: raw = a + h(a).
    double a = raw_turn;
    for (int it = 0; it < 40; it++) {
        double x = 2.0 * pi * a;
        a = raw_turn - (enc_h1 * std::sin(x + enc_h1_ph) + enc_h2 * std::sin(2.0 * x + enc_h2_ph) +
                        enc_h4 * std::sin(4.0 * x + enc_h4_ph));
    }
    double turns_ = (a - enc_offset) * enc_dir;
    return turns_ - std::floor(turns_);
}
