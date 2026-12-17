#include "sigline.hpp"
#include "board.hpp"

namespace sig {

namespace {

inline constexpr uint32_t GATE    = BIT(2);  // PB2: затвор транзистора, «1» — линия в «0»
inline constexpr uint32_t SENSE   = BIT(12); // PB12: уровень линии
inline constexpr uint32_t PROBE   = BIT(1);  // PB1: щуп
inline constexpr uint32_t TICK_US = 10;      // TIMER4: 0,1 мкс
inline constexpr uint32_t PROBE_GAP_MS = 2;
// После отпускания линия поднимается через подтяжки приводов (10 кОм на каждом) и ёмкость
// кабеля — столько её «0» ещё считать своим.
inline constexpr uint32_t SETTLE_CYC = 50 * (board::CPU_HZ / 1'000'000);

volatile bool     s_holding  = false;
volatile uint32_t s_hold_end = 0;   // millis; 0 — до off()
volatile uint32_t s_release  = 0;   // DWT в момент отпускания
volatile uint32_t s_at_tick  = 0;   // 0 — повтора нет
volatile uint32_t s_every    = 0;
volatile uint32_t s_count    = 0;   // циклов до следующего импульса
volatile uint32_t s_pulses = 0, s_probe_n = 0;
volatile uint32_t s_probe_ms = 0;
volatile bool     s_probe_on = false;

inline bool busy() { return (TIMER_CTL0(TIMER4) & TIMER_CTL0_CEN) || s_holding; }

// Импульс через delay тиков TIMER4 от этого момента (delay ≥ 1).
inline void start(uint32_t delay)
{
    TIMER_CNT(TIMER4)  = 0;
    TIMER_CH0CV(TIMER4) = delay;
    TIMER_CAR(TIMER4)  = delay + PULSE_US * TICK_US;
    TIMER_INTF(TIMER4) = 0;
    TIMER_CTL0(TIMER4) = TIMER_CTL0_SPM | TIMER_CTL0_UPS | TIMER_CTL0_CEN;
}

} // namespace

void init()
{
    GPIO_BC(GPIOB) = GATE;
    gpio_init(GPIOB, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_2);
    gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_12);
    gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_1);

    rcu_periph_clock_enable(RCU_TIMER4);
    TIMER_CTL0(TIMER4)     = TIMER_CTL0_SPM | TIMER_CTL0_UPS;
    TIMER_PSC(TIMER4)      = board::TIMER5_HZ / 10'000'000 - 1; // 0,1 мкс
    TIMER_CHCTL0(TIMER4)   = 0;                                  // канал 0 — сравнение без вывода
    TIMER_SWEVG(TIMER4)    = TIMER_SWEVG_UPG;
    TIMER_INTF(TIMER4)     = 0;
    TIMER_DMAINTEN(TIMER4) = TIMER_DMAINTEN_UPIE | TIMER_DMAINTEN_CH0IE;
    NVIC_SetPriority(TIMER4_IRQn, board::PRIO_CYCLE);
    NVIC_EnableIRQ(TIMER4_IRQn);

    // Щуп: EXTI1 ← PB1, оба фронта; включается командой.
    AFIO_EXTISS0 = (AFIO_EXTISS0 & ~(0xFu << 4)) | (1u << 4);
    EXTI_RTEN |= BIT(1);
    EXTI_FTEN |= BIT(1);
    NVIC_SetPriority(EXTI1_IRQn, board::PRIO_CYCLE);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

bool pulse()
{
    __disable_irq();
    const bool ok = !busy();
    if (ok)
        start(1);
    __enable_irq();
    return ok;
}

bool pulse_at(uint32_t at_us, uint32_t every)
{
    if (at_us > AT_MAX_US)
        return false;
    __disable_irq();
    s_every   = every;
    s_count   = 0;
    s_at_tick = at_us * TICK_US + 1;
    __enable_irq();
    return true;
}

void hold(uint32_t ms)
{
    __disable_irq();
    s_at_tick  = 0;
    TIMER_CTL0(TIMER4) &= ~TIMER_CTL0_CEN;
    s_holding  = true;
    s_hold_end = ms ? board::millis() + ms : 0;
    GPIO_BOP(GPIOB) = GATE;
    __enable_irq();
}

void off()
{
    __disable_irq();
    s_at_tick = 0;
    if (s_holding) {
        GPIO_BC(GPIOB) = GATE;
        s_release = DWT->CYCCNT;
        s_holding = false;
    }
    __enable_irq();
}

void probe(bool on)
{
    EXTI_PD = BIT(1);
    s_probe_on = on;
    if (on)
        EXTI_INTEN |= BIT(1);
    else
        EXTI_INTEN &= ~BIT(1);
}

void on_cycle()
{
    const uint32_t at = s_at_tick;
    if (at == 0)
        return;
    if (s_count != 0) {
        s_count = s_count - 1;
        return;
    }
    if (!busy())
        start(at);
    if (s_every == 0)
        s_at_tick = 0;
    else
        s_count = s_every - 1;
}

void poll()
{
    if (s_holding && s_hold_end != 0 && static_cast<int32_t>(board::millis() - s_hold_end) >= 0)
        off();
}

bool holding() { return s_holding; }

bool line_low() { return !(GPIO_ISTAT(GPIOB) & SENSE); }

bool own()
{
    return (GPIO_OCTL(GPIOB) & GATE) || (TIMER_CTL0(TIMER4) & TIMER_CTL0_CEN) ||
           DWT->CYCCNT - s_release < SETTLE_CYC;
}

Stat stat()
{
    Stat s;
    s.pulses   = s_pulses;
    s.probe    = s_probe_n;
    s.holding  = s_holding;
    s.probe_on = s_probe_on;
    s.at_us    = s_at_tick ? (s_at_tick - 1) / TICK_US : 0;
    s.every    = s_at_tick ? s_every : 0;
    return s;
}

} // namespace sig

using namespace sig;

extern "C" void TIMER4_IRQHandler()
{
    const uint32_t f = TIMER_INTF(TIMER4);
    TIMER_INTF(TIMER4) = ~f;
    if (f & TIMER_INTF_CH0IF) {
        GPIO_BOP(GPIOB) = GATE;
        s_pulses = s_pulses + 1;
    }
    if (f & TIMER_INTF_UPIF) {
        GPIO_BC(GPIOB) = GATE;
        s_release = DWT->CYCCNT;
    }
}

extern "C" void EXTI1_IRQHandler()
{
    EXTI_PD = BIT(1);
    const uint32_t ms = board::millis();
    if (ms - s_probe_ms < PROBE_GAP_MS || busy())
        return;
    s_probe_ms = ms;
    s_probe_n  = s_probe_n + 1;
    start(1);
}
