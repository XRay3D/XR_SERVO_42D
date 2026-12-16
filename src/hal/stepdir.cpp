// Вход STEP — внешняя тактовая TIM2 (канал 1, PA0); вход DIR (PA8) — прерывание по обоим
// фронтам, которое переключает направление счёта. Приоритет прерывания — высший: направление
// должно смениться до следующего импульса STEP.
#include "board.hpp"
#include "fast_io.hpp"
#include "hal.hpp"

namespace board {

namespace {

bool     s_ready;
bool     s_rising;
unsigned s_filter = 2;

// Вывод DIR в единице (оптрон выключен) — счёт вверх. Инверсия — параметром Dir invert.
inline void update_dir()
{
    if (pin_read(GPIOA, PA_DIR))
        TIM2->CTRL1 &= ~static_cast<uint32_t>(TIM_CTRL1_DIR);
    else
        TIM2->CTRL1 |= TIM_CTRL1_DIR;
}

void apply_input()
{
    TIM2->SMCTRL = 0; // на время перенастройки счёт от входа выключен
    TIM2->CCEN   = 0;
    // Канал 1 — вход с TI1, цифровой фильтр; полярность: CC1P = 1 — спадающий фронт.
    TIM2->CCMOD1 = static_cast<uint16_t>(0x0001u | ((s_filter & 0xFu) << 4));
    TIM2->CCEN   = s_rising ? 0 : TIM_CCEN_CC1P;
    // Внешняя тактовая 1 от TI1FP1.
    TIM2->SMCTRL = 0x0050 | 0x0007;
}

} // namespace

void stepdir_init()
{
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_TIM2EN;
    // TIM2_CH1 = AF2. Режим вывода — «вход» с выбранной функцией, как в примере захвата из SDK.
    pin_mode(GPIOA, PA_STEP, Pin::input, 2);

    TIM2->CTRL1 = 0;
    TIM2->PSC   = 0;
    TIM2->AR    = 0xFFFF;
    TIM2->CNT   = 0;
    apply_input();
    update_dir();
    TIM2->CTRL1 |= TIM_CTRL1_CNTEN;
    g_fast.step_last = 0;
    s_ready     = true;

    // EXTI8 ← PA8, оба фронта.
    AFIO->EXTI_CFG[2] &= ~0xFu;
    EXTI->RT_CFG |= 1u << PA_DIR;
    EXTI->FT_CFG |= 1u << PA_DIR;
    EXTI->PEND = 1u << PA_DIR;
    EXTI->IMASK |= 1u << PA_DIR;
    NVIC_SetPriority(EXTI9_5_IRQn, PRIO_DIR);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    update_dir();
}

} // namespace board

extern "C" void EXTI9_5_IRQHandler()
{
    EXTI->PEND = 1u << board::PA_DIR;
    board::update_dir();
}

namespace hal {

void stepdir_config(bool rising_edge, unsigned filter)
{
    using namespace board;
    if (s_ready && rising_edge == s_rising && filter == s_filter)
        return;
    s_rising = rising_edge;
    s_filter = filter;
    if (s_ready) { // до stepdir_init() таймер ещё не тактируется — настройка применится в нём
        IrqLock lock;
        apply_input();
    }
}

} // namespace hal
