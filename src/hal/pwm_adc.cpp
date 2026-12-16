// Таймеры ШИМ и АЦП.
//
// TIM3 — четыре плеча моста, счёт вверх-вниз, регистры сравнения без предзагрузки: быстрый
// контур пишет их сразу после вершины счётчика, когда все выходы в нуле (нижние ключи открыты).
// TIM4 идёт синхронно с TIM3 и своим четвёртым каналом запускает инжектированную группу АЦП
// чуть раньше вершины: два тока, друг за другом. Конец группы — прерывание быстрого контура
// (fast_isr.cpp). Напряжение питания и температура — регулярная группа, её запускает само
// прерывание: к следующему запуску от таймера она заведомо закончена.
#include "board.hpp"
#include "fast_io.hpp"

namespace board {

namespace {

// Биты, которых нет в заголовке производителя (в нём они закомментированы или без имён).
constexpr uint32_t ADC_CTRL3_CKMOD = 1u << 4; // 1 — тактирование от ФАПЧ, 0 — от шины
constexpr uint32_t ADC_CTRL3_RDY   = 1u << 5;
constexpr uint32_t ADC_SAMPSEL     = 1u << 3; // второй набор времён выборки

// Время выборки при SAMPSEL = 1: 3 — 7,5 такта, 7 — 601,5 такта (датчик температуры: 18,8 мкс).
constexpr uint32_t SAMP_FAST = 3, SAMP_TEMP = 7;

bool wait_clear(const volatile uint32_t &reg, uint32_t mask)
{
    for (uint32_t n = 200'000; n; n--) // ≈ 20 мс: меньше периода сторожевого таймера
        if (!(reg & mask))
            return true;
    return false;
}

bool wait_set(const volatile uint32_t &reg, uint32_t mask)
{
    for (uint32_t n = 200'000; n; n--) // ≈ 20 мс: меньше периода сторожевого таймера
        if (reg & mask)
            return true;
    return false;
}

void set_duty(uint16_t v)
{
    TIM3->CCDAT1 = v;
    TIM3->CCDAT2 = v;
    TIM3->CCDAT3 = v;
    TIM3->CCDAT4 = v;
}

void adc_init()
{
    RCC->AHBPCLKEN |= RCC_AHBPCLKEN_ADCEN;
    // Тактовая АЦП — HCLK / 2 = 32 МГц, синхронно с таймерами: момент выборки не «плавает»
    // относительно ШИМ. Служебная тактовая 1 МГц — HSI / 16.
    RCC->CFG2 = (RCC->CFG2 & ~(RCC_CFG2_ADCHPRES | RCC_CFG2_ADCPLLPRES | RCC_CFG2_ADC1MPRES | RCC_CFG2_ADC1MSEL)) |
                RCC_CFG2_ADCHPRES_DIV2 | RCC_CFG2_ADC1MPRES_DIV16;

    // Питание аналоговой части АЦП: недокументированный регистр, как в библиотеке производителя.
    *reinterpret_cast<volatile uint32_t *>(ADC_BASE + 0x60) |= 0x28;

    ADC->CTRL3 &= ~ADC_CTRL3_CKMOD;
    ADC->SAMPT3 |= ADC_SAMPSEL;
    ADC->SAMPT2 = (SAMP_FAST << (3 * ADC_CH_CUR_B)) | (SAMP_FAST << (3 * ADC_CH_CUR_A)) |
                  (SAMP_FAST << (3 * ADC_CH_VBUS));
    ADC->SAMPT1 = SAMP_TEMP << (3 * (ADC_CH_TEMP - 10));

    // Инжектированная группа из двух преобразований занимает последние места
    // последовательности: сначала ток A (→ JDAT1), затем ток B (→ JDAT2).
    ADC->JSEQ  = (1u << 20) | (ADC_CH_CUR_A << 10) | (ADC_CH_CUR_B << 15);
    ADC->RSEQ1 = 0; // регулярная группа — одно преобразование
    ADC->RSEQ3 = ADC_CH_VBUS;
    ADC->CTRL1 = ADC_CTRL1_SCANMD;
    // Инжектированная группа — по TIM4_TRGO, регулярная — программно; датчик температуры включён.
    ADC->CTRL2 = ADC_CTRL2_RUN & ~ADC_CTRL2_ON;
    // Опорные источники датчика температуры (как ADC_EnableTempSensorVrefint в библиотеке).
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_AFECEN;
    AFEC->TESTR0 |= (1u << 13) | (1u << 20);

    ADC->CTRL2 |= ADC_CTRL2_ON;
    wait_set(ADC->CTRL3, ADC_CTRL3_RDY);
    ADC->CTRL2 |= ADC_CTRL2_ENCAL;
    wait_clear(ADC->CTRL2, ADC_CTRL2_ENCAL);

    // Первое значение напряжения питания — до запуска контура.
    ADC->STS = 0;
    ADC->CTRL2 |= ADC_CTRL2_SWSTRRCH;
    wait_set(ADC->STS, ADC_STS_ENDC);
    g_fast.adc_vbus = static_cast<uint16_t>(ADC->DAT);
    ADC->STS   = 0;
}

} // namespace

void pwm_adc_init(uint16_t ar)
{
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_TIM3EN | RCC_APB1PCLKEN_TIM4EN;
    g_fast.pwm_ar = ar;
    g_fast.step_k = 0.5f / static_cast<float>(ar); // период ШИМ — 2·AR отсчётов 32 МГц, как у TIM5

    adc_init();

    // ---- TIM3: ШИМ моста ----
    TIM3->CTRL1  = TIM_CTRL1_CAMSEL_0; // счёт вверх-вниз
    TIM3->PSC    = 0;
    TIM3->AR     = ar;
    // Режим ШИМ 1 (выход в единице, пока счётчик меньше регистра сравнения), без предзагрузки.
    TIM3->CCMOD1 = 0x6060;
    TIM3->CCMOD2 = 0x6060;
    // Ошибка кристалла: переход в режим ШИМ при скважности ровно 0 % может не состояться.
    // Из состояния после сброса она не проявляется, но единица здесь ничего не стоит.
    set_duty(1);
    TIM3->CCEN   = TIM_CCEN_CC1EN | TIM_CCEN_CC2EN | TIM_CCEN_CC3EN | TIM_CCEN_CC4EN;
    TIM3->CTRL2  = 0x0010; // TRGO = разрешение счёта: по нему стартует TIM4
    TIM3->EVTGEN = TIM_EVTGEN_UDGN;
    set_duty(0); // тормоз: все нижние ключи

    // ---- TIM4: момент запуска АЦП ----
    TIM4->CTRL1  = TIM_CTRL1_CAMSEL_0;
    TIM4->PSC    = 0;
    TIM4->AR     = ar;
    TIM4->CCMOD2 = 0x7000; // канал 4 — режим ШИМ 2: фронт OC4REF при счёте вверх
    TIM4->CCDAT4 = static_cast<uint16_t>(ar - ADC_LEAD_TICKS);
    TIM4->CTRL2  = 0x0070; // TRGO = OC4REF
    TIM4->EVTGEN = TIM_EVTGEN_UDGN;
    TIM4->SMCTRL = 0x0020 | 0x0006; // запуск счёта по ITR2 (TRGO таймера TIM3)

    // Выходы таймера в нуле — выводы моста можно отдать таймеру.
    pin_mode(GPIOA, PA_A_POS, Pin::alt, 2);
    pin_mode(GPIOA, PA_A_NEG, Pin::alt, 2);
    pin_mode(GPIOB, PB_B_POS, Pin::alt, 2);
    pin_mode(GPIOB, PB_B_NEG, Pin::alt, 2);

    ADC->STS = 0;
    ADC->CTRL1 |= ADC_CTRL1_JENDCIEN;
    NVIC_SetPriority(ADC_IRQn, PRIO_FAST);
    NVIC_EnableIRQ(ADC_IRQn);

    TIM3->CTRL1 |= TIM_CTRL1_CNTEN; // оба таймера пошли
}

} // namespace board
