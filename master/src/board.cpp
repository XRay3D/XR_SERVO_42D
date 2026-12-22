#include "board.hpp"

namespace board {

namespace {
volatile uint32_t s_ms = 0;
}

bool clock_init()
{
    // Выдержка: ≈ 10 мс на IRC8M, ≈ 1 мс на 50 МГц (≈ 4 такта на проход).
    const auto settle = [] {
        for (volatile uint32_t k = 0; k < 20000; k = k + 1) {
        }
    };
    RCU_CTL |= RCU_CTL_HXTALEN;
    for (uint32_t k = 0; !(RCU_CTL & RCU_CTL_HXTALSTB); k++)
        if (k > 0x100000)
            return false;

    FMC_WS = (FMC_WS & ~FMC_WS_WSCNT) | WS_WSCNT(2); // ожидания flash — до повышения частоты
    RCU_APB1EN |= RCU_APB1EN_PMUEN;
    PMU_CTL |= PMU_CTL_LDOVS;
    settle();
    // PLL = HXTAL (без деления) · 4. Шина AHB сперва через делитель 2 — переход ступенькой.
    RCU_CFG0 = RCU_AHB_CKSYS_DIV2 | RCU_APB2_CKAHB_DIV1 | RCU_APB1_CKAHB_DIV2 | RCU_PLLSRC_HXTAL_IRC48M |
               RCU_PLL_MUL4;
    static_assert(HXTAL_HZ * 4 == CPU_HZ);
    RCU_CTL |= RCU_CTL_PLLEN;
    while (!(RCU_CTL & RCU_CTL_PLLSTB)) {
    }
    RCU_CFG0 = (RCU_CFG0 & ~RCU_CFG0_SCS) | RCU_CKSYSSRC_PLL;
    while ((RCU_CFG0 & RCU_CFG0_SCSS) != RCU_SCSS_PLL) {
    }
    settle();
    RCU_CFG0 = (RCU_CFG0 & ~RCU_CFG0_AHBPSC) | RCU_AHB_CKSYS_DIV1;
    settle();

    // USB: 48 МГц от IRC48M; CTC подстраивает его по SOF (1 кГц): 48 000 тактов на кадр.
    RCU_ADDCTL |= RCU_ADDCTL_IRC48MEN;
    while (!(RCU_ADDCTL & RCU_ADDCTL_IRC48MSTB)) {
    }
    RCU_ADDCTL |= RCU_ADDCTL_CK48MSEL;
    RCU_ADDAPB1EN |= RCU_ADDAPB1EN_CTCEN;
    CTC_CTL1 = CTC_REFSOURCE_USB_SOF | CTC_REFSOURCE_PSC_OFF | (0x1Du << 16) | (48'000u - 1u);
    CTC_CTL0 |= CTC_CTL0_AUTOTRIM | CTC_CTL0_CNTEN;
    return true;
}

void init()
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_AF);

    // JTAG выключить, SWD оставить: освобождаются PA15 (DE), PB3, PB4.
    gpio_pin_remap_config(GPIO_SWJ_SWDPENABLE_REMAP, ENABLE);

    // DE: передатчик выключен, пока мост не шлёт кадр.
    GPIO_BC(GPIOA) = DE_BIT;
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_15);
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9);
    gpio_init(GPIOA, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_10);

    // Светодиод PC13 — к +3,3 В, горит при нуле.
    GPIO_BOP(GPIOC) = GPIO_PIN_13;
    gpio_init(GPIOC, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, GPIO_PIN_13);

    // Счётчик тактов ядра — засечки времени.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    SysTick_Config(CPU_HZ / 1000);
    NVIC_SetPriority(SysTick_IRQn, PRIO_SYSTICK);
    NVIC_SetPriority(PendSV_IRQn, PRIO_WORK);
}

uint32_t millis() { return s_ms; }

void led(bool on)
{
    if (on)
        GPIO_BC(GPIOC) = GPIO_PIN_13;
    else
        GPIO_BOP(GPIOC) = GPIO_PIN_13;
}

} // namespace board

// Хук миллисекундного тика (сборка xr_grbl: отложенные вызовы grblHAL).
extern "C" [[gnu::weak]] void board_tick_hook() {}

extern "C" void SysTick_Handler()
{
    board::s_ms = board::s_ms + 1;
    board_tick_hook();
}
