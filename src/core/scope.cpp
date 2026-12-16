#include "scope.hpp"
#include "ctl.hpp"

Scope g_scope;
RAM2 std::array<int16_t, scope::BUF_SAMPLES> g_scope_buf;

using namespace scope;

namespace {

// Сигнал float: где лежит и на что умножить. Для целых сигналов src — nullptr.
struct Source {
    const float *src;
    float        scale;
};

Source source(uint8_t sig)
{
    const Ctl &x = g_ctl;
    switch (sig) {
    case iq:      return { &x.foc.iq, 1000.0f };
    case id:      return { &x.foc.id, 1000.0f };
    case iq_ref:  return { &x.iq_ref, 1000.0f };
    case id_ref:  return { &x.id_ref, 1000.0f };
    case pos_err: return { &x.pos_err, 360000.0f };
    case vel:     return { &x.obs.w, 600.0f };
    case cmd_vel: return { &x.cmdf.vel, 600.0f };
    case w_ref:   return { &x.w_ref, 600.0f };
    case vq:      return { &x.foc.vq, 1000.0f };
    case vd:      return { &x.foc.vd, 1000.0f };
    case vbus:    return { &x.vbus, 100.0f };
    case ia:      return { &x.i.a, 1000.0f };
    case ib:      return { &x.i.b, 1000.0f };
    case p_bus:   return { &x.p_bus, 100.0f };
    default:      return { nullptr, 0.0f };
    }
}

int16_t sample_int(uint8_t sig)
{
    const Ctl &x = g_ctl;
    switch (sig) {
    case enc_raw: return static_cast<int16_t>(x.enc_raw);
    case angle:   return static_cast<int16_t>(static_cast<uint16_t>(x.obs.th.q >> 16));
    case step:    return std::saturating_cast<int16_t>(x.step_delta);
    default:      return 0;
    }
}

// float → int16 с насыщением, без переходов: два выбора и преобразование. NaN даёт нижний
// предел (сравнение с NaN ложно) — для осциллографа это заметнее нуля.
inline int16_t sat16(float v)
{
    v = !(v >= -32768.0f) ? -32768.0f : v;
    v = v > 32767.0f ? 32767.0f : v;
    return static_cast<int16_t>(static_cast<int32_t>(v));
}

} // namespace

bool Scope::start(std::span<const uint8_t, MAX_CHANNELS> channels, unsigned decimation, unsigned trigger)
{
    state = State::idle; // быстрый контур перестаёт трогать объект

    unsigned n = 0;
    for (uint8_t c : channels)
        if (c != none && c < signal_count) {
            const Source src = source(c);
            taps_[n] = { src.src, src.scale };
            ch[n++]  = c;
        }
    if (n == 0)
        return false;
    n_ch  = static_cast<uint8_t>(n);
    decim = static_cast<uint16_t>(std::clamp(decimation, 1u, 10000u));
    cnt_  = 0;
    pos   = 0;
    len   = static_cast<uint16_t>(BUF_SAMPLES / n * n);
    trig  = static_cast<uint8_t>(trigger < trigger_count ? trigger : 0u);
    prev_test_ = g_ctl.test.mode != ctl::Test::off;
    state = State::armed;
    return true;
}

void Scope::stop()
{
    if (active())
        state = pos ? State::done : State::idle;
}

void Scope::tick()
{
    if (state == State::armed) {
        const bool testing = g_ctl.test.mode != ctl::Test::off;
        bool       go;
        switch (trig) {
        case test:      go = testing && !prev_test_; break;
        case step_edge: go = g_ctl.step_delta != 0; break;
        default:        go = true; break;
        }
        prev_test_ = testing;
        if (!go)
            return;
        state = State::run;
        cnt_  = 0;
    }

    if (cnt_) {
        cnt_--;
        return;
    }
    cnt_ = static_cast<uint16_t>(decim - 1);

    unsigned p = pos;
    for (unsigned k = 0; k < n_ch; k++) {
        const Tap &t = taps_[k];
        g_scope_buf[p + k] = t.src ? sat16(*t.src * t.scale) : sample_int(ch[k]);
    }
    p += n_ch;
    pos = static_cast<uint16_t>(p);
    if (p >= len)
        state = State::done;
}
