// Системное время, сторожевой таймер, перезагрузка, критические секции.
#include "board.hpp"
#include "core/boot_proto.hpp"
#include "hal.hpp"
#include <cstring>

namespace board {

namespace {
volatile uint32_t s_millis;
bool              s_wdt_reset;
} // namespace

void misc_init()
{
    // Причина сброса, затем флаги — в ноль.
    s_wdt_reset = (RCC->CTRLSTS & RCC_CTRLSTS_IWDGRSTF) != 0;
    RCC->CTRLSTS |= RCC_CTRLSTS_RMRSTF;
    RCC->CTRLSTS &= ~RCC_CTRLSTS_RMRSTF;

    // Системный таймер: 1 мс.
    SysTick->LOAD = SYSCLK_HZ / 1000 - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
    NVIC_SetPriority(SysTick_IRQn, PRIO_TICK);

    // Сторожевой таймер: LSI ≈ 40 кГц / 16, период ≈ 250 мс. Фон сбрасывает его раз в
    // миллисекунду; самая долгая остановка ядра — стирание страницы flash, до 20 мс.
    IWDG->KEY = 0x5555;
    for (uint32_t n = 100000; (IWDG->STS & (IWDG_STS_PVU | IWDG_STS_CRVU)) && n; n--) {
    }
    IWDG->PREDIV = 2;
    IWDG->RELV   = 625;
    IWDG->KEY    = 0xAAAA;
    IWDG->KEY    = 0xCCCC;
#ifdef KEEP_SWD
    DBG->CTRL |= DBG_CTRL_IWDG_STOP; // при остановке отладчиком сторожевой таймер стоит
#endif
}

} // namespace board

extern "C" void SysTick_Handler()
{
    board::s_millis = board::s_millis + 1;
}

namespace hal {

uint32_t millis() { return board::s_millis; }

bool reset_by_watchdog() { return board::s_wdt_reset; }
void watchdog_kick() { IWDG->KEY = 0xAAAA; }

bool enter_boot(bool stay, uint8_t addr)
{
    using namespace board;
    const auto    *v  = reinterpret_cast<const uint32_t *>(boot::BOOT_BASE);
    const uint32_t sp = v[0], pc = v[1];
    if (sp < 0x20000400 || sp > 0x20008000 || !(pc & 1u) || pc <= boot::BOOT_BASE || pc >= boot::APP_BASE)
        return false; // загрузчика нет (прошито без него)

    __disable_irq();
    // Мост — обычными выходами с нулём (тормоз): таймер ШИМ сейчас будет сброшен.
    GPIOA->PBC = (1u << PA_A_POS) | (1u << PA_A_NEG);
    GPIOB->PBC = (1u << PB_B_POS) | (1u << PB_B_NEG);
    pin_mode(GPIOA, PA_A_POS, Pin::output);
    pin_mode(GPIOA, PA_A_NEG, Pin::output);
    pin_mode(GPIOB, PB_B_POS, Pin::output);
    pin_mode(GPIOB, PB_B_NEG, Pin::output);
    pin_clr(GPIOD, PD_RS485_DE);
    pin_set(GPIOA, PA_ALARM); // «не готов»

    // Прерывания и системный таймер — стоп, ожидающие запросы — снять.
    for (unsigned i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    SysTick->CTRL = 0;
    SCB->ICSR     = SCB_ICSR_PENDSTCLR_Msk;

    // Сторожевой таймер (остановить его нельзя) — на самый долгий период, ≈ 26 с: загрузчики,
    // уже записанные на платы, не сбрасывают его в проверке CRC образа (≈ 0,2 с при периоде
    // 0,25 с), и на платах с работающим таймером запись по RS485 кончалась сбросом и аварией
    // watchdog (17.12.2026). Прошивка при запуске возвращает 0,25 с (misc_init).
    IWDG->KEY = 0xAAAA;
    IWDG->KEY = 0x5555;
    for (uint32_t n = 100000; (IWDG->STS & (IWDG_STS_PVU | IWDG_STS_CRVU)) && n; n--) {
    }
    IWDG->PREDIV = 6;
    IWDG->RELV   = 0xFFF;
    for (uint32_t n = 100000; (IWDG->STS & (IWDG_STS_PVU | IWDG_STS_CRVU)) && n; n--) {
    }
    IWDG->KEY = 0xAAAA;
    EXTI->IMASK   = 0;
    EXTI->PEND    = 0xFFFFFFFFu;

    // Тактирование — как после сброса, затем периферия — в исходное состояние. Порты, AFIO и
    // блок питания не сбрасываются: выводы держат мост в тормозе, напряжение ядра остаётся.
    clock_deinit();
    constexpr uint32_t APB2_KEEP = RCC_APB2PRST_AFIORST | RCC_APB2PRST_IOPARST | RCC_APB2PRST_IOPBRST |
                                   RCC_APB2PRST_IOPCRST | RCC_APB2PRST_IOPDRST;
    RCC->APB1PRST = ~static_cast<uint32_t>(RCC_APB1PRST_PWRRST);
    RCC->APB2PRST = ~APB2_KEEP;
    RCC->AHBPRST  = RCC_AHBRST_ADCRST;
    RCC->APB1PRST = 0;
    RCC->APB2PRST = 0;
    RCC->AHBPRST  = 0;

    boot::Handoff h{ boot::HANDOFF_MAGIC, uart_baud(), addr, static_cast<uint8_t>(uart_parity()),
                     stay ? boot::MODE_STAY : boot::MODE_RUN, 0, 0 };
    h.check = boot::handoff_check(h);
    std::memcpy(reinterpret_cast<void *>(boot::HANDOFF_ADDR), &h, sizeof h);

    SCB->VTOR = boot::BOOT_BASE;
    __set_CONTROL(0);
    __DSB();
    __ISB();
    __enable_irq(); // как после сброса; загрузчик прерываний не включает
    asm volatile("msr msp, %0\n\tbx %1" : : "r"(sp), "r"(pc) : "memory");
    __builtin_unreachable();
}

uint32_t irq_save()
{
    const uint32_t s = __get_PRIMASK();
    __disable_irq();
    return s;
}

void irq_restore(uint32_t state)
{
    if (!state)
        __enable_irq();
}

} // namespace hal
