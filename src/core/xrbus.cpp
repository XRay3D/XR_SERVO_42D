#include "xrbus.hpp"
#include "hal/hal.hpp"
#include "regs.hpp"
#include <algorithm>
#include <cmath>

namespace xrbus {

Slave g_xrbus;

void Slave::config(uint8_t node, uint32_t byte_ticks)
{
    hal::IrqLock lock;
    node_       = node;
    byte_ticks_ = byte_ticks;
    ena_     = false;
    active_  = false;
    req_new_ = false;
    have_    = false;
    last_seq_ = 0xFF;
    period_ = inv_period_ = 0.0f;
    nominal_ns_ = 0;
    ref_ok_     = false;
    clock_err_  = 0.0f;
    slot_scale_ = 1.0f;
    pending_    = 0;
    gain_       = 0.0f;
    trim_dead_  = false;
    build_reply();
}

bool Slave::reply_slot(uint8_t hdr, uint32_t t0, uint32_t &at) const
{
    const unsigned n    = hdr & 0x0Fu;
    const uint8_t  last = last_seq_.get();
    if (n < 1 || n > MAX_AXES || node_ < 1 || node_ > n || last > 0x0F || (hdr >> 4) != ((last + 1u) & 0x0Fu))
        return false;
    at = t0 + static_cast<uint32_t>(static_cast<float>(reply_offset_bytes(n, node_) * byte_ticks_) * slot_scale_ + 0.5f);
    return true;
}

std::span<const uint8_t, REPLY_LEN> Slave::build_reply()
{
    const auto status = static_cast<uint8_t>(drive_bits_ | app_bits_ | (mbx_flag_ ? st::MBX : 0u) |
                                             (mbx_err_ ? st::MBX_ERR : 0u) |
                                             (tp_count_.get() != tp_ack_ ? st::TP : 0u));
    const auto back = static_cast<uint8_t>(front_.get() ^ 1u);
    encode_reply(node_, { status, pos_, mbx_val_ }, rbuf_[back]);
    front_ = back;
    return rbuf_[back];
}

bool Slave::on_frame(std::span<const uint8_t> frame, uint32_t t0)
{
    Cycle c;
    if (!decode_cycle(frame, c)) {
        bad_frames++;
        return false;
    }
    frames++;
    active_     = true;
    last_rx_t0_ = t0;
    last_seq_   = c.seq;
    if (node_ < 1 || node_ > c.n) { // узла в кадре нет
        ena_ = false;
        return true;
    }
    const unsigned k = node_ - 1u;
    target_ = c.target[k];
    ena_    = (c.ena >> k) & 1u;
    staged_ = { t0, target_, c.vel[k] };
    seq_.fetch_add(1);

    if (c.mbx.node == 0) // ящик свободен: в его полях — период цикла мастера, нс
        nominal_ns_ = static_cast<uint32_t>(c.mbx.addr) | static_cast<uint32_t>(c.mbx.val) << 16;
    if (c.mbx.node == node_ && c.mbx.flag != mbx_flag_) {
        req_     = c.mbx;
        req_new_ = true;
    }
    return true;
}

float Slave::phase(uint32_t t) const
{
    return std::clamp(static_cast<float>(static_cast<int32_t>(t - seg_t0_)) * inv_period_, 0.0f, 1.0f + EXTRAP_MAX);
}

int32_t Slave::at(uint32_t t) const
{
    if (inv_period_ <= 0.0f)
        return cur_; // цикл ещё не измерен (мотор в это время по шине не включён)
    const float f = phase(t);
    const float d = f <= 1.0f ? f * (c1_ + f * (c2_ + f * c3_)) : dlt_ + (f - 1.0f) * m1_;
    return static_cast<int32_t>(static_cast<uint32_t>(prev_) +
                                static_cast<uint32_t>(static_cast<int32_t>(d + (d >= 0.0f ? 0.5f : -0.5f))));
}

Slave::Point Slave::eval(uint32_t t) const
{
    if (inv_period_ <= 0.0f)
        return { cur_, 0.0f };
    const float f = phase(t);
    float       d, m;
    if (f <= 1.0f) {
        d = f * (c1_ + f * (c2_ + f * c3_));
        m = c1_ + f * (2.0f * c2_ + 3.0f * f * c3_);
    } else {
        d = dlt_ + (f - 1.0f) * m1_;
        m = f >= 1.0f + EXTRAP_MAX ? 0.0f : m1_; // за пределом достройки задание встало
    }
    return { static_cast<int32_t>(static_cast<uint32_t>(prev_) +
                                  static_cast<uint32_t>(static_cast<int32_t>(d + (d >= 0.0f ? 0.5f : -0.5f)))),
             m };
}

int32_t Slave::advance(uint32_t now)
{
    uint32_t s = seq_.get();
    if (s != seen_) {
        // Прерывание приёма приоритетнее быстрого контура: если оно пришло посреди копирования,
        // копируем ещё раз.
        Staged st = staged_;
        if (seq_.get() != s) {
            s  = seq_.get();
            st = staged_;
        }
        seen_ = s;
        float m0 = 0.0f;
        if (have_) {
            // Часы шины: период мастера по разности засечек; пропущенные кадры (2…LOST_CYCLES
            // периода) делятся, выбросы сбрасывают оценку. Деления здесь дороги (период с
            // кадром — самый длинный в контуре): обратный период уточняется шагом Ньютона —
            // оценка за кадр сдвигается меньше чем на 1 %, ошибка шага — её квадрат.
            const auto dt = static_cast<float>(st.t0 - last_t0_);
            if (period_ <= 0.0f) {
                if (dt >= static_cast<float>(PERIOD_MIN) && dt <= static_cast<float>(PERIOD_MAX)) {
                    period_     = dt;
                    inv_period_ = 1.0f / dt;
                }
            } else {
                const float r = dt * inv_period_;
                const auto  m = static_cast<int32_t>(r + 0.5f);
                if (m >= 1 && m <= static_cast<int32_t>(LOST_CYCLES) && std::fabs(r - static_cast<float>(m)) < 0.1f) {
                    const float one = m == 1 ? dt : dt / static_cast<float>(m);
                    period_ += (one - period_) * (1.0f / 16.0f);
                    inv_period_ *= 2.0f - period_ * inv_period_;
                    missed += static_cast<uint32_t>(m - 1);
                } else {
                    period_ = inv_period_ = 0.0f;
                }
            }
            // Отрезок продолжается от того места и с тем наклоном, где задание сейчас.
            const Point p = eval(st.t0);
            prev_         = p.pos;
            m0            = p.slope;
        } else {
            prev_ = fed_ = st.target;
        }
        m1_      = static_cast<float>(st.vel * VEL_SCALE);
        cur_     = st.target;
        dlt_     = static_cast<float>(static_cast<int32_t>(static_cast<uint32_t>(cur_) - static_cast<uint32_t>(prev_)));
        // Эрмит: (3f²−2f³)·Δ + (f³−2f²+f)·m0 + (f³−f²)·m1 по степеням f.
        c1_      = m0;
        c2_      = 3.0f * dlt_ - 2.0f * m0 - m1_;
        c3_      = m0 + m1_ - 2.0f * dlt_;
        seg_t0_  = st.t0;
        last_t0_ = st.t0;
        have_    = true;
    }
    if (!have_)
        return 0;
    const int32_t p = at(now);
    const int32_t d = static_cast<int32_t>(static_cast<uint32_t>(p) - static_cast<uint32_t>(fed_));
    fed_ = p;
    return d;
}

void Slave::restart(int32_t pos) { fed_ = pos; }

void Slave::line_fall(uint32_t t)
{
    // Время от начала последнего кадра на линии (засечка старт-бита, кадр ещё может идти), 0,1 мкс
    // (по часам узла; их подстройка держит их у кварца мастера).
    constexpr uint32_t TPU = TICK_HZ / 1'000'000, LIM = 0xFFFFu * TPU / 10u;
    if (fall_any_ && t - fall_t_ < FALL_DEAD)
        return; // помеха на подъёме после импульса
    fall_any_ = true;
    const uint32_t     d   = std::min(t - edge_t_, LIM);
    fall_t_   = t;
    fall_rel_ = static_cast<uint16_t>((d * 10u + TPU / 2) / TPU);
    fall_seq_.fetch_add(1);
}

void Slave::line_latch(uint32_t now, int32_t pos)
{
    // Защёлка: положение в момент спада — по прямой между двумя отсчётами энкодера (40 мкс).
    const uint32_t s   = fall_seq_.get();
    const uint32_t tf  = fall_t_;
    const uint16_t rel = fall_rel_;
    const auto span = static_cast<int32_t>(now - trk_t_), into = static_cast<int32_t>(tf - trk_t_);
    // Прерывание вклинилось посреди чтения или спад позже этого отсчёта — в следующем периоде.
    if (fall_seq_.get() != s || (trk_ok_ && span > 0 && into >= span))
        return;
    fall_seen_ = s;
    // Только запись: прямую между отсчётами считает фон при чтении (latch()) — контуру дешевле.
    if (trk_ok_ && span > 0 && into >= 0) {
        tp_into_ = static_cast<uint32_t>(into);
        tp_span_ = static_cast<uint32_t>(span);
        tp_p0_   = trk_pos_;
    } else {
        tp_into_ = tp_span_ = 0;
    }
    tp_p1_   = pos;
    tp_time_ = rel;
    tp_count_.set(static_cast<uint16_t>(tp_count_.get() + 1u));
}

void Slave::line_poll(uint32_t now, bool low)
{
    // Авария: «0» без перерыва дольше LINE_ALARM. Начало «0» — время последнего спада (засечка
    // прерывания), если он был с прошлого опроса; иначе — время опроса (линия была в «0» ещё до
    // включения прерывания). Новый спад — значит, «0» прерывался: отсчёт заново.
    const uint32_t s = fall_seq_.get();
    if (!low) {
        low_ = line_alarm_ = false;
    } else if (!low_ || s != poll_seq_) {
        low_       = true;
        low_since_ = s != poll_seq_ ? fall_t_ : now;
    } else if (static_cast<int32_t>(now - low_since_) >= static_cast<int32_t>(LINE_ALARM)) {
        line_alarm_ = true;
    }
    poll_seq_ = s;
}

Slave::Latch Slave::latch() const
{
    // Быстрый контур выше фона: если защёлка сменилась посреди чтения — прочесть ещё раз.
    for (;;) {
        const uint16_t c    = tp_count_.get();
        const uint32_t into = tp_into_, span = tp_span_;
        const int32_t  p0 = tp_p0_, p1 = tp_p1_;
        const uint16_t time = tp_time_;
        if (tp_count_.get() != c)
            continue;
        int32_t p = p1;
        if (span != 0) {
            const auto    d = static_cast<int64_t>(static_cast<int32_t>(static_cast<uint32_t>(p1) - static_cast<uint32_t>(p0)));
            const int64_t x = d * into;
            const int64_t q = (x >= 0 ? x + span / 2 : x - span / 2) / static_cast<int64_t>(span);
            p = static_cast<int32_t>(static_cast<uint32_t>(p0) + static_cast<uint32_t>(q));
        }
        return { c, p, time };
    }
}

bool Slave::lost(uint32_t now) const
{
    if (!have_ || period_ <= 0.0f)
        return false;
    return static_cast<float>(now - last_t0_) > (static_cast<float>(LOST_CYCLES) + 0.5f) * period_;
}

void Slave::tick_ms(uint32_t now)
{
    if (!active_)
        return;
    const float lim = std::max((static_cast<float>(LOST_CYCLES) + 0.5f) * period_, static_cast<float>(TICK_HZ / 100));
    if (static_cast<float>(now - last_rx_t0_) > lim) {
        active_ = false;
        ena_    = false;
    }
}

int Slave::clock_tick()
{
    const float p   = period_;
    const float nom = static_cast<float>(nominal_ns_) * (static_cast<float>(TICK_HZ) * 1e-9f); // тики узла при точных часах
    if (!active_ || p <= 0.0f || nom <= 0.0f || std::fabs(p / nom - 1.0f) > CLOCK_ERR_MAX) {
        ref_ok_     = false;
        slot_scale_ = 1.0f;
        return 0;
    }
    slot_scale_ = p / nom;
    const uint32_t t = last_rx_t0_;
    if (!ref_ok_) {
        ref_t0_ = t;
        ref_ok_ = true;
        return 0;
    }
    const uint32_t dt = t - ref_t0_;
    if (dt < CLOCK_WINDOW)
        return 0;
    // Циклов в окне — по оценке периода (она точна до долей процента, окно — сотни циклов).
    const float cycles = static_cast<float>(dt) / p;
    const float m      = std::round(cycles);
    ref_t0_            = t;
    if (m < 1.0f || std::fabs(cycles - m) > 0.2f)
        return 0;
    // Засечки на концах окна точны до долей мкс: уход часов — до миллионных долей.
    clock_err_ = static_cast<float>(dt) / (m * nom) - 1.0f;
    if (std::fabs(clock_err_) > CLOCK_ERR_MAX)
        return 0;
    if (pending_ != 0) { // окно целиком после шага: отклик на шаг
        const float g = (clock_err_ - err_before_) / static_cast<float>(pending_);
        pending_      = 0;
        if (std::fabs(g) < HSI_GAIN_MIN)
            trim_dead_ = true;
        else if (std::fabs(g) <= HSI_GAIN_MAX)
            gain_ = g;
    }
    if (trim_dead_)
        return 0;
    // Шаги — с зоной нечувствительности в 0,6 шага, чтобы не качаться между соседними.
    if (gain_ == 0.0f) { // шаг не известен: один пробный, знак наугад
        if (std::fabs(clock_err_) < CLOCK_DEADBAND)
            return 0;
        err_before_ = clock_err_;
        return clock_err_ > 0.0f ? -1 : 1;
    }
    const float steps = -clock_err_ / gain_;
    if (std::fabs(steps) < 0.6f)
        return 0;
    err_before_ = clock_err_;
    return std::clamp(static_cast<int>(std::lround(steps)), -HSI_STEPS_MAX, HSI_STEPS_MAX);
}

void Slave::clock_applied(int steps)
{
    pending_ = steps;
    ref_ok_  = false; // окно — заново, целиком на новых часах
}

void Slave::poll()
{
    Mailbox m;
    {
        hal::IrqLock lock;
        if (!req_new_)
            return;
        m        = req_;
        req_new_ = false;
    }
    uint16_t   v = m.val;
    regs::Err  e = regs::Err::function;
    switch (m.op) {
    case mbx_read_holding:  e = regs::read_holding(m.addr, v); break;
    case mbx_write_holding: e = regs::write_holding(m.addr, m.val); break;
    case mbx_read_input:    e = regs::read_input(m.addr, v); break;
    default:                break;
    }
    hal::IrqLock lock;
    mbx_err_  = e != regs::Err::ok;
    mbx_val_  = mbx_err_ ? static_cast<uint16_t>(e) : v;
    mbx_flag_ = m.flag;
}

} // namespace xrbus
