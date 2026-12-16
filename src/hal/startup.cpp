// Запуск после сброса и таблица векторов N32L403.
#include "board.hpp"
#include "core/boot_proto.hpp"
#include <array>

static_assert(APP_LOAD_ADDR == boot::APP_BASE, "адрес компоновки (CMake) и протокол загрузчика расходятся");

extern "C" {

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss, _sram2, _eram2, _snoinit, _enoinit;
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

int main();

// Необработанное прерывание или отказ ядра: продолжать нельзя. Таймер ШИМ сам не
// остановится и будет держать последние напряжения на обмотках, поэтому плечи моста
// переводятся в обычные выходы с нулём (тормоз). Дальше — сброс от сторожевого таймера;
// после него прошивка покажет аварию Watchdog.
void Default_Handler()
{
    __disable_irq();
    GPIOA->PBC = (1u << board::PA_A_POS) | (1u << board::PA_A_NEG);
    GPIOB->PBC = (1u << board::PB_B_POS) | (1u << board::PB_B_NEG);
    board::pin_mode(GPIOA, board::PA_A_POS, board::Pin::output);
    board::pin_mode(GPIOA, board::PA_A_NEG, board::Pin::output);
    board::pin_mode(GPIOB, board::PB_B_POS, board::Pin::output);
    board::pin_mode(GPIOB, board::PB_B_NEG, board::Pin::output);
    for (;;) {
    }
}

// Библиотека зовёт abort() при нарушении своих внутренних проверок — то же, что отказ ядра.
// Своё определение не даёт подтянуть из newlib сигналы и кучу.
[[noreturn]] void abort()
{
    Default_Handler();
    for (;;) {
    }
}

[[noreturn]] void Reset_Handler()
{
    // Раньше всего остального: входы драйверов моста после сброса висят в воздухе.
    board::early_init();

    // Прошивка запускается загрузчиком: таблица векторов — своя, за ним.
    SCB->VTOR = boot::APP_BASE;
    SCB->CPACR |= (3u << 20) | (3u << 22); // сопроцессор плавающей точки
    __DSB();
    __ISB();

    // ОЗУ с контролем чётности: слово, в которое ещё не писали, читать нельзя. Поэтому вся
    // память заполняется нулями: первый кусок — до текущей вершины стека (выше неё — уже
    // записанный кадр этой функции), второй — целиком. Раздел .noinit сохраняется только
    // после программного сброса, когда его содержимое записано прошлым запуском.
    const uint32_t cause = RCC->CTRLSTS;
    const bool     warm  = (cause & RCC_CTRLSTS_SFTRSTF) && !(cause & RCC_CTRLSTS_PORRSTF);
    uint32_t *const top  = reinterpret_cast<uint32_t *>(__get_MSP() - 32);
    for (uint32_t *p = reinterpret_cast<uint32_t *>(0x20000000u); p < top; p++)
        if (!warm || p < &_snoinit || p >= &_enoinit)
            *p = 0;
    for (uint32_t *p = reinterpret_cast<uint32_t *>(0x20006000u); p < reinterpret_cast<uint32_t *>(0x20008000u); p++)
        *p = 0;
    RCC->SRAM_CTRLSTS |= RCC_SRAM_CTRLSTS_ERR1STS | RCC_SRAM_CTRLSTS_ERR2STS; // флаги ошибок чётности — сбросить

    const uint32_t *src = &_sidata;
    for (uint32_t *p = &_sdata; p < &_edata; p++)
        *p = *src++;
    for (uint32_t *p = &_sbss; p < &_ebss; p++)
        *p = 0;

    board::g_warm_reset = warm;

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
WEAK_HANDLER(ADC_IRQHandler);
WEAK_HANDLER(EXTI9_5_IRQHandler);
WEAK_HANDLER(I2C1_EV_IRQHandler);
WEAK_HANDLER(I2C1_ER_IRQHandler);
WEAK_HANDLER(USART1_IRQHandler);
WEAK_HANDLER(EXTI15_10_IRQHandler); // сборка «шина»: начало кадра (bus485.cpp)
WEAK_HANDLER(TIM5_IRQHandler);      // сборка «шина»: расписание кадра

using Handler = void (*)();

// Элемент таблицы векторов: адрес обработчика либо (первый) начальное значение стека.
union Vector {
    Handler         fn;
    const uint32_t *sp;
    constexpr Vector() : fn(Default_Handler) {}
    constexpr Vector(Handler f) : fn(f) {}
    constexpr Vector(const uint32_t *p) : sp(p) {}
};

// Номера внешних прерываний — перечисление IRQn_Type в n32l40x.h (0…65). Всё, чем прошивка
// не пользуется, ведёт в Default_Handler.
[[gnu::section(".isr_vector"), gnu::used]] constinit const std::array<Vector, 16 + 66> g_vectors = [] {
    std::array<Vector, 16 + 66> v{};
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
    v[16 + ADC_IRQn]     = ADC_IRQHandler;
    v[16 + EXTI9_5_IRQn] = EXTI9_5_IRQHandler;
    v[16 + I2C1_EV_IRQn] = I2C1_EV_IRQHandler;
    v[16 + I2C1_ER_IRQn] = I2C1_ER_IRQHandler;
    v[16 + USART1_IRQn]  = USART1_IRQHandler;
    v[16 + EXTI15_10_IRQn] = EXTI15_10_IRQHandler;
    v[16 + TIM5_IRQn]      = TIM5_IRQHandler;
    return v;
}();

} // extern "C"
