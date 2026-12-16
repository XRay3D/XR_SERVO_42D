// Тактирование: HSI 16 МГц / 2 × 8 = 64 МГц. Порядок действий повторяет SystemInit и
// SetSysClock из SDK производителя (system_n32l40x.c) — это проверенная им конфигурация.
#include "board.hpp"
#include "hal.hpp"
#include <algorithm>

namespace board {

namespace {

// Ожидание условия с ограничением по числу проходов: зависать при запуске нельзя,
// мост уже в тормозе, а сторожевой таймер ещё не включён.
template <typename F>
bool wait_for(F cond, uint32_t loops)
{
    while (!cond())
        if (--loops == 0)
            return false;
    return true;
}

// Бит «напряжение питания памяти» в блоке подстройки аналоговой части (в заголовке не описан).
void sram_voltage_bit()
{
    AFEC->TRIMR8 &= ~(1u << 25);
    AFEC->TRIMR8 |= 1u << 25;
}

// Основной стабилизатор ядра на 1,0 В: так SDK работает на 64 МГц.
void core_voltage_1v0()
{
    __disable_irq();
    wait_for([] { return (PWR->STS2 & PWR_STS2_MRF) != 0; }, 2000);
    sram_voltage_bit();
    PWR->CTRL1 = (PWR->CTRL1 & ~static_cast<uint32_t>(PWR_CTRL1_MRSEL)) | PWR_CTRL1_MRSEL2;
    wait_for([] { return (PWR->STS2 & PWR_STS2_MRF) == 0; }, 2000);
    wait_for([] { return (PWR->STS2 & PWR_STS2_MRF) != 0; }, 2000);
    __enable_irq();
}

} // namespace

void clock_init()
{
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_PWREN;
    if ((PWR->CTRL1 & PWR_CTRL1_MRSEL2) == PWR_CTRL1_MRSEL2)
        sram_voltage_bit();

    // Предвыборка включена, кэш инструкций выключен — наоборот, чем в SystemInit из SDK.
    // Замер на плате (тело быстрого контура, мотор отключён, 64 МГц): кэш без предвыборки —
    // 1431 такт, ни того ни другого — 1240, предвыборка — 1150, оба — 1129. Кэш почти ничего
    // не добавляет, зато после перепрошивки без настоящего сброса хранит старый код вплоть
    // до вектора сброса (doc/bringup.md), поэтому он выключен. Руководство (раздел о flash)
    // советует включать предвыборку при ненулевом ожидании.
    FLASH->AC &= ~static_cast<uint32_t>(FLASH_AC_ICAHEN);
    FLASH->AC |= FLASH_AC_PRFTBFEN;
    if (FLASH->AC & FLASH_AC_LVMF)
        FLASH->AC &= ~static_cast<uint32_t>(FLASH_AC_LVMEN);

    RCC->CTRL |= RCC_CTRL_HSIEN;
    if (!wait_for([] { return (RCC->CTRL & RCC_CTRL_HSIRDF) != 0; }, 100000))
        return; // HSI не запустился: остаёмся на MSI 4 МГц (связь и экран работать не будут)

    core_voltage_1v0();

    // Одно ожидание flash на 32…64 МГц; шины: AHB 64, APB2 32, APB1 16 МГц.
    FLASH->AC = (FLASH->AC & ~static_cast<uint32_t>(FLASH_AC_LATENCY)) | FLASH_AC_LATENCY_1;
    RCC->CFG  = (RCC->CFG & ~(RCC_CFG_AHBPRES | RCC_CFG_APB1PRES | RCC_CFG_APB2PRES)) | RCC_CFG_AHBPRES_DIV1 |
                RCC_CFG_APB2PRES_DIV2 | RCC_CFG_APB1PRES_DIV4;

    // PLL: вход HSI/2 = 8 МГц (множитель не бывает меньше 8), ×8.
    RCC->CFG &= ~(RCC_CFG_PLLSRC | RCC_CFG_PLLHSEPRES | RCC_CFG_PLLMULFCT);
    RCC->PLLHSIPRE = (RCC->PLLHSIPRE & ~(RCC_PLLHSIPRE_PLLHSIPRE | RCC_PLLHSIPRE_PLLSRCDIV)) |
                     RCC_PLLHSIPRE_PLLHSIPRE_HSI_DIV2;
    RCC->CFG |= RCC_CFG_PLLSRC_HSI | RCC_CFG_PLLMULFCT8;
    RCC->CTRL |= RCC_CTRL_PLLEN;
    if (!wait_for([] { return (RCC->CTRL & RCC_CTRL_PLLRDF) != 0; }, 100000))
        return;

    RCC->CFG = (RCC->CFG & ~RCC_CFG_SCLKSW) | RCC_CFG_SCLKSW_PLL;
    wait_for([] { return (RCC->CFG & RCC_CFG_SCLKSTS) == RCC_CFG_SCLKSTS_PLL; }, 100000);
}

// Обратно на HSI 16 МГц с выключенной ФАПЧ — состояние, которого ждёт clock_init(). Перед
// переходом между загрузчиком и прошивкой: сброса между ними нет (doc/bringup.md).
void clock_deinit()
{
    RCC->CTRL |= RCC_CTRL_HSIEN;
    wait_for([] { return (RCC->CTRL & RCC_CTRL_HSIRDF) != 0; }, 100000);
    RCC->CFG = (RCC->CFG & ~RCC_CFG_SCLKSW) | RCC_CFG_SCLKSW_HSI;
    wait_for([] { return (RCC->CFG & RCC_CFG_SCLKSTS) == RCC_CFG_SCLKSTS_HSI; }, 100000);
    RCC->CTRL &= ~static_cast<uint32_t>(RCC_CTRL_PLLEN);
    wait_for([] { return (RCC->CTRL & RCC_CTRL_PLLRDF) == 0; }, 100000);
}

} // namespace board

namespace hal {

// RCC_CTRL.HSITRIM на плате давал около −1 % на шаг (16.12.2026) — грубо; тонкая подстройка —
// AFEC TRIMR1 (N32L40x HSI Frequency Adjustment AppNote: hsi_trim[20:16], hsi_opt[24:21]).
unsigned hsi_trim(int delta)
{
    constexpr uint32_t SHIFT = 16, MASK = 0x1Fu << SHIFT;
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_AFECEN;
    const uint32_t r   = AFEC->TRIMR1;
    const int      cur = static_cast<int>((r & MASK) >> SHIFT);
    const int      v   = std::clamp(cur + delta, 0, 31);
    if (v != cur)
        AFEC->TRIMR1 = (r & ~MASK) | static_cast<uint32_t>(v) << SHIFT;
    return static_cast<unsigned>(v);
}

} // namespace hal
