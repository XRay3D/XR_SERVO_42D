// Запуск после сброса и таблица векторов GD32F303 (семейство XD, 60 внешних прерываний).
#include "board.hpp"
#include <array>
#include <cstdint>

extern "C" {

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

int main();

// Необработанное прерывание или отказ ядра. Передатчик RS485 — отпустить линию (DE = 0),
// иначе мост держал бы шину занятой для всех приводов.
void Default_Handler()
{
    __disable_irq();
    GPIO_BC(GPIOA) = BIT(15);
    for (;;) {
    }
}

[[noreturn]] void abort()
{
    Default_Handler();
    for (;;) {
    }
}

[[noreturn]] void Reset_Handler()
{
    SCB->CPACR |= (3u << 20) | (3u << 22); // сопроцессор плавающей точки
    __DSB();
    __ISB();

    const uint32_t *src = &_sidata;
    for (uint32_t *p = &_sdata; p < &_edata; p++)
        *p = *src++;
    for (uint32_t *p = &_sbss; p < &_ebss; p++)
        *p = 0;

    // Такты: 100 МГц от кварца 25 МГц, USB — IRC48M с CTC (board.cpp). SystemInit из
    // system_gd32f30x.c не зовётся: он рассчитан на кварц 8 МГц.
    if (!board::clock_init())
        Default_Handler();

    for (auto f = __init_array_start; f < __init_array_end; f++)
        (*f)();

    main();
    Default_Handler();
    for (;;) {
    }
}

#define WEAK_HANDLER(name) [[gnu::weak, gnu::alias("Default_Handler")]] void name()

WEAK_HANDLER(NMI_Handler);
WEAK_HANDLER(HardFault_Handler);
WEAK_HANDLER(MemManage_Handler);
WEAK_HANDLER(BusFault_Handler);
WEAK_HANDLER(UsageFault_Handler);
WEAK_HANDLER(SVC_Handler);
WEAK_HANDLER(DebugMon_Handler);
WEAK_HANDLER(PendSV_Handler);
WEAK_HANDLER(SysTick_Handler);
WEAK_HANDLER(USBD_LP_CAN0_RX0_IRQHandler);
WEAK_HANDLER(USART0_IRQHandler);
WEAK_HANDLER(TIMER5_IRQHandler);
WEAK_HANDLER(TIMER6_IRQHandler);
WEAK_HANDLER(TIMER4_IRQHandler);
WEAK_HANDLER(EXTI1_IRQHandler);
WEAK_HANDLER(TIMER1_IRQHandler); // таймер шагов grblHAL (сборка xr_grbl)

using Handler = void (*)();

union Vector {
    Handler         fn;
    const uint32_t *sp;
    constexpr Vector() : fn(Default_Handler) {}
    constexpr Vector(Handler f) : fn(f) {}
    constexpr Vector(const uint32_t *p) : sp(p) {}
};

inline constexpr unsigned IRQ_COUNT = 60;

[[gnu::section(".isr_vector"), gnu::used]] constinit const std::array<Vector, 16 + IRQ_COUNT> g_vectors = [] {
    std::array<Vector, 16 + IRQ_COUNT> v{};
    v[0]  = &_estack;
    v[1]  = Reset_Handler;
    v[2]  = NMI_Handler;
    v[3]  = HardFault_Handler;
    v[4]  = MemManage_Handler;
    v[5]  = BusFault_Handler;
    v[6]  = UsageFault_Handler;
    v[7] = v[8] = v[9] = v[10] = v[13] = Handler{ nullptr }; // зарезервированы
    v[11] = SVC_Handler;
    v[12] = DebugMon_Handler;
    v[14] = PendSV_Handler;
    v[15] = SysTick_Handler;
    v[16 + USBD_LP_CAN0_RX0_IRQn] = USBD_LP_CAN0_RX0_IRQHandler;
    v[16 + USART0_IRQn]           = USART0_IRQHandler;
    v[16 + TIMER5_IRQn]           = TIMER5_IRQHandler;
    v[16 + TIMER6_IRQn]           = TIMER6_IRQHandler;
    v[16 + TIMER4_IRQn]           = TIMER4_IRQHandler;
    v[16 + EXTI1_IRQn]            = EXTI1_IRQHandler;
    v[16 + TIMER1_IRQn]           = TIMER1_IRQHandler;
    return v;
}();

} // extern "C"
