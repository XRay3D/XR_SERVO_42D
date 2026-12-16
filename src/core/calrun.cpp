#include "calrun.hpp"

RAM2 cal::Run g_calrun;

namespace cal {
namespace {

constexpr int32_t  QUARTER     = 16384;  // 90° электрических в единицах pos
constexpr unsigned L_REPS      = 16;     // повторов импульса при замере индуктивности
constexpr unsigned SAMPLES     = 32;     // отсчётов энкодера на точку
constexpr float    MOVE_TIME_S = 0.030f; // время перехода на 90°
constexpr float    SETTLE_S    = 0.040f;

} // namespace

void Run::start(float i_cal, float f_ctl)
{
    status = Status::idle; // быстрый контур перестаёт трогать объект
    s_     = {};
    s_.i_cal = i_cal;
    s_.f_ctl = f_ctl;
    s_.dt    = 1.0f / f_ctl;
    s_.nl    = static_cast<unsigned>(std::clamp(static_cast<int>(0.25e-3f * f_ctl + 0.5f), 4, 16));
    s_.slew  = static_cast<int32_t>(static_cast<float>(QUARTER) / (MOVE_TIME_S * f_ctl)) + 1;
    s_.ki    = 20.0f;
    s_.phase = Phase::r_ramp1;
    r = l = {};
    n_points = 0;
    error    = Error::none;
    progress = 0;
    status   = Status::running;
}

void Run::rl_ack()
{
    if (status == Status::wait_rl) {
        s_.phase = Phase::align;
        s_.t     = 0;
        status   = Status::running;
    }
}

void Run::abort(Error e)
{
    if (status == Status::running || status == Status::wait_rl)
        fail(e);
}

void Run::fail(Error e)
{
    error  = e;
    status = Status::failed;
}

void Run::next(Phase p)
{
    s_.phase = p;
    s_.t     = 0;
    s_.acc_v = s_.acc_i = 0.0f;
    s_.n_acc = 0;
}

// Интегральный регулятор тока через напряжение: устойчив при неизвестных R и L.
void Run::i_ctrl(float target, float i, float vbus)
{
    if (s_.t > ticks(0.15f) && i > 0.2f * target && s_.vd > 0.0f)
        s_.ki = std::clamp((s_.vd / i) / 0.03f, 20.0f, 2000.0f);
    s_.vd = std::clamp(s_.vd + s_.ki * s_.dt * (target - i), 0.0f, 0.5f * vbus);
}

// Приблизиться к цели с ограниченной скоростью; true — дошли.
bool Run::slew_to()
{
    s_.pos += std::clamp(s_.target - s_.pos, -s_.slew, s_.slew);
    return s_.pos == s_.target;
}

// Накопление усреднённого отсчёта энкодера. true — точка готова, результат в out16.
bool Run::sample_enc(uint16_t raw, uint16_t &out16)
{
    if (s_.nsamp == 0) {
        s_.first_raw = raw;
        s_.sum_raw   = 0;
    }
    // Разность по модулю 2^14 со знаком: переход через ноль не мешает усреднению.
    int32_t d = (raw - s_.first_raw) & enc::RAW_MASK;
    if (d >= (1 << (enc::RAW_BITS - 1)))
        d -= 1 << enc::RAW_BITS;
    s_.sum_raw += d;
    if (++s_.nsamp < SAMPLES)
        return false;
    s_.nsamp = 0;
    // 14 бит → 16 бит: первый отсчёт × 4 плюс средняя добавка × 4.
    out16 = static_cast<uint16_t>(s_.first_raw * 4 + s_.sum_raw * 4 / static_cast<int32_t>(SAMPLES));
    return true;
}

Out Run::step(const In &in)
{
    State &c = s_;
    Out    out;
    constexpr Out BRAKE{ .brake = true };

    if (status != Status::running)
        return BRAKE;

    // Энкодер должен отвечать всё время.
    if (!in.enc_ok) {
        if (++c.enc_bad > ticks(0.05f)) {
            fail(Error::encoder);
            return BRAKE;
        }
    } else {
        c.enc_bad = 0;
    }

    // Ток вдоль оси возбуждения и поперёк неё для фаз с подачей напряжения.
    const float    i_ax    = c.axis == 0 ? in.ia : in.ib;
    const float    i_cross = c.axis == 0 ? in.ib : in.ia;
    const Angle    th_ax{ c.axis == 0 ? 0u : 0x40000000u };
    const Error    coil_err = c.axis == 0 ? Error::coil_a : Error::coil_b;
    const float    i_lo = 0.5f * c.i_cal, i_hi = c.i_cal;

    c.t++;
    switch (c.phase) {
    // ------------------------------------------------ сопротивление по двум точкам
    case Phase::r_ramp1:
        i_ctrl(i_lo, i_ax, in.vbus);
        if (i_ax < -0.1f || std::fabs(i_cross) > 0.3f * c.i_cal + 0.1f)
            fail(coil_err);
        if (c.t >= ticks(0.5f)) {
            if (i_ax < 0.5f * i_lo)
                fail(coil_err); // обрыв или слишком большое сопротивление
            else
                next(Phase::r_meas1);
        }
        break;
    case Phase::r_meas1:
    case Phase::r_meas2:
        i_ctrl(c.phase == Phase::r_meas1 ? i_lo : i_hi, i_ax, in.vbus);
        c.acc_v += c.vd;
        c.acc_i += i_ax;
        if (++c.n_acc >= ticks(0.1f)) {
            float v = c.acc_v / static_cast<float>(c.n_acc), i = c.acc_i / static_cast<float>(c.n_acc);
            if (c.phase == Phase::r_meas1) {
                c.v1 = v;
                c.i1 = i;
                next(Phase::r_ramp2);
            } else {
                c.v2 = v;
                c.i2 = i;
                // Две точки убирают постоянную ошибку напряжения (мёртвое время, ключи).
                float di = c.i2 - c.i1;
                if (di < 0.1f * c.i_cal) {
                    fail(coil_err);
                } else {
                    r[c.axis] = (c.v2 - c.v1) / di;
                    next(Phase::r_back);
                }
            }
        }
        break;
    case Phase::r_ramp2:
        i_ctrl(i_hi, i_ax, in.vbus);
        if (c.t >= ticks(0.4f))
            next(Phase::r_meas2);
        break;
    case Phase::r_back:
        i_ctrl(i_lo, i_ax, in.vbus);
        if (c.t >= ticks(0.4f)) {
            c.rep = 0;
            c.li.fill(0.0f);
            next(Phase::l_hold);
        }
        break;
    // ------------------------------------------- индуктивность по скорости нарастания
    case Phase::l_hold: // напряжение заморожено, ток устанавливается
        if (c.t >= ticks(0.02f))
            next(Phase::l_pulse);
        break;
    case Phase::l_pulse: {
        // t = 1: импульс только выдан; отсчёт с номером t-1 копится в li[t-1].
        unsigned idx = c.t - 1;
        if (idx <= c.nl)
            c.li[idx] += i_ax;
        float dv = r[c.axis] * i_lo; // добавка напряжения
        if (idx >= c.nl) {
            if (++c.rep >= L_REPS) {
                // Наклон по методу наименьших квадратов для отсчётов 1..nl.
                float n = static_cast<float>(c.nl), sx = 0, sy = 0, sxx = 0, sxy = 0;
                for (unsigned j = 1; j <= c.nl; j++) {
                    float y = c.li[j] / static_cast<float>(L_REPS);
                    sx += static_cast<float>(j);
                    sy += y;
                    sxx += static_cast<float>(j) * static_cast<float>(j);
                    sxy += static_cast<float>(j) * y;
                }
                float slope = (n * sxy - sx * sy) / (n * sxx - sx * sx); // А за период
                if (slope < 1e-4f) {
                    fail(coil_err);
                } else {
                    /* L = dV*dt/наклон; поправка первого порядка на падение на R
                     * к середине окна измерения. */
                    float l1    = dv * c.dt / slope;
                    float t_mid = 0.5f * n * c.dt;
                    l[c.axis] = std::clamp(l1 - t_mid * r[c.axis], 0.1f * l1, l1);
                    next(Phase::r_down);
                }
            } else {
                next(Phase::l_hold);
            }
            out.vd = c.vd;
        } else {
            out.vd = c.vd + dv;
        }
        out.theta = th_ax;
        return out;
    }
    case Phase::r_down:
        c.vd -= c.vd * 0.002f + 0.0005f;
        if (c.vd <= 0.0f) {
            c.vd = 0.0f;
            if (c.axis == 0) {
                c.axis = 1;
                c.ki   = 20.0f;
                next(Phase::r_ramp1);
            } else {
                float ra = r[0], rb = r[1];
                if (std::fabs(ra - rb) > 0.3f * 0.5f * (ra + rb)) {
                    fail(Error::mismatch);
                } else {
                    next(Phase::wait_rl);
                    status = Status::wait_rl;
                }
            }
        }
        break;
    case Phase::wait_rl:
        return BRAKE;

    // ------------------------------------------------------------ проход по точкам
    case Phase::align:
        c.id_ref = c.i_cal * std::clamp(static_cast<float>(c.t) / (0.2f * c.f_ctl), 0.0f, 1.0f);
        if (c.t >= ticks(0.5f)) {
            c.target = -4 * QUARTER; // откат на электрический оборот: подход к точкам всегда с одной стороны
            next(Phase::pre_back);
        }
        break;
    case Phase::pre_back:
        if (slew_to()) {
            c.k      = 0;
            c.target = 0;
            next(Phase::fwd_move);
        }
        break;
    case Phase::fwd_move:
    case Phase::back_move:
        if (slew_to()) {
            c.settle = ticks(SETTLE_S);
            next(c.phase == Phase::fwd_move ? Phase::fwd_settle : Phase::back_settle);
        }
        break;
    case Phase::fwd_settle:
    case Phase::back_settle:
        if (c.t >= c.settle) {
            c.nsamp = 0;
            next(c.phase == Phase::fwd_settle ? Phase::fwd_sample : Phase::back_sample);
        }
        break;
    case Phase::fwd_sample: {
        uint16_t v;
        if (!in.enc_ok || !sample_enc(in.enc_raw, v))
            break;
        if (c.k > 0)
            c.travel += static_cast<int16_t>(static_cast<uint16_t>(v - c.last16));
        c.last16 = v;

        int32_t tr = c.travel < 0 ? -c.travel : c.travel;
        if (c.k == 8 && tr < 600) { // за два электрических оборота вал почти не сдвинулся
            fail(Error::no_motion);
            break;
        }
        // Точка k совпала с точкой 0 следующего оборота — оборот пройден.
        if (c.k >= 16 && (c.k & 3) == 0 && tr >= 65536 - tr / (2 * c.k)) {
            n_points = static_cast<uint16_t>(c.k);
            c.target   = (c.k + 4) * QUARTER;
            next(Phase::overshoot);
            break;
        }
        if (c.k >= static_cast<int32_t>(MAX_POINTS)) {
            fail(Error::points);
            break;
        }
        fwd[c.k] = v;
        c.k++;
        c.target   = c.k * QUARTER;
        progress = static_cast<uint8_t>(std::clamp<int32_t>(c.k / 4, 0, 49));
        next(Phase::fwd_move);
        break;
    }
    case Phase::overshoot:
        if (slew_to()) {
            c.k      = n_points - 1;
            c.target = c.k * QUARTER;
            next(Phase::back_move);
        }
        break;
    case Phase::back_sample: {
        uint16_t v;
        if (!in.enc_ok || !sample_enc(in.enc_raw, v))
            break;
        back[c.k] = v;
        progress   = static_cast<uint8_t>(50 + 49 * (n_points - c.k) / n_points);
        if (c.k == 0) {
            next(Phase::end);
        } else {
            c.k--;
            c.target = c.k * QUARTER;
            next(Phase::back_move);
        }
        break;
    }
    case Phase::end:
        c.id_ref = c.i_cal * std::clamp(1.0f - static_cast<float>(c.t) / (0.2f * c.f_ctl), 0.0f, 1.0f);
        if (c.t >= ticks(0.25f)) {
            progress = 100;
            status   = Status::done;
        }
        break;
    }

    if (status != Status::running)
        return BRAKE;
    if (c.phase >= Phase::align) {
        out.current_mode = true;
        out.theta        = Angle{ static_cast<uint32_t>(c.pos) << 16 };
        out.id_ref       = c.id_ref;
    } else {
        out.theta = th_ax;
        out.vd    = c.vd;
    }
    return out;
}

} // namespace cal
