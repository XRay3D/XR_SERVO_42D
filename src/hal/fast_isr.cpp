// Быстрый контур: прерывание конца инжектированной группы АЦП, раз в период ШИМ.
//
// Порядок внутри периода:
//   вершина счётчика TIM3 − 0,5 мкс  запуск АЦП от TIM4: ток A, затем ток B;
//   + 0,8 мкс                         конец группы, вход в прерывание;
//   первые команды обработчика        скважности, рассчитанные на прошлом периоде, — в
//                                     регистры сравнения (все выходы сейчас в нуле);
//   дальше                            обмен с энкодером вперемежку с расчётом, итог —
//                                     скважности на следующий период.
//
// Обращения к периферии здесь на счету: регистр на шине APB1 (таймеры, 16 МГц) стоит
// около десяти тактов ядра, на APB2 (SPI, порты) — около пяти. Поэтому время берётся с
// системного таймера ядра, а флаги, значение которых известно заранее, не читаются.
#include "board.hpp"
#include "core/ctl.hpp"
#include "core/hw_const.hpp"
#include "fast_io.hpp"
#include "hal.hpp"

namespace board {

Fast g_fast;

namespace {

// Тактов ядра на отсчёт таймера ШИМ и на оборот системного таймера (1 мс).
constexpr uint32_t CYC_PER_TICK = SYSCLK_HZ / hw::PWM_TIM_HZ;
constexpr uint32_t SYSTICK_SPAN = SYSCLK_HZ / 1000;

// Заводская калибровка датчика температуры: код АЦП при 30 °C.
inline uint32_t temp_cal() { return *reinterpret_cast<const volatile uint32_t *>(0x1FFFF7D0) & 0xFFFFu; }

// Регулярная группа: забрать итог преобразования, запущенного на прошлом периоде, и
// запустить следующее. Питание — каждый период, температура — раз в 2048 периодов.
// Флаг готовности не проверяется: преобразование питания длится 0,6 мкс, температуры —
// 19 мкс, а с запуска прошёл период; до первого вызова регистр данных заполняет adc_init().
inline void regular_group(Fast &f)
{
    const auto v = static_cast<uint16_t>(ADC->DAT);
    if (f.temp_conv) {
        f.temp_raw   = v;
        f.temp_valid = true;
    } else {
        f.adc_vbus = v;
    }
    const bool temp = (++f.reg_div & 2047u) == 0;
    if (temp != f.temp_conv) { // канал меняется дважды за 2048 периодов
        ADC->RSEQ3  = temp ? ADC_CH_TEMP : ADC_CH_VBUS;
        f.temp_conv = temp;
    }
    // Флаги сбрасываются записью нуля; заодно — флаг конца инжектированной группы.
    ADC->STS   = 0;
    ADC->CTRL2 = ADC_CTRL2_RUN | ADC_CTRL2_SWSTRRCH;
}

// flatten: весь расчёт встраивается сюда (LTO). Без него Ctl::fast_end после достройки шагов
// по времени перестал встраиваться сам — вызов и сохранение регистров, +3 % периода (16.12.2026).
[[gnu::noinline, gnu::flatten]] void fast_body()
{
    Fast          &f  = g_fast;
    const uint32_t t0 = SysTick->VAL;
    enc_begin();

    // Вход — сразу за вершиной: счётчик идёт вниз, направление читать незачем.
    const uint32_t entry = f.pwm_ar - TIM3->CNT;
    const auto     ia    = static_cast<uint16_t>(ADC->JDAT1);
    const auto     ib    = static_cast<uint16_t>(ADC->JDAT2);
    regular_group(f);
#ifdef XR_BUS
    g_ctl.bus_now = bus_time_update(); // задание — по шине (bus485.cpp), STEP/DIR нет
    const StepSample steps{ 0, 0.0f };
#else
    const StepSample steps = step_sample(f);
#endif

    // Три куска расчёта — три байта обмена с энкодером.
    bool ok = enc_next();
    g_ctl.fast_begin(ia, ib, f.adc_vbus, steps.n, steps.age);
    const uint32_t hi = enc_high(ok);
    g_ctl.fast_command();
    const EncSample e = enc_finish(ok, hi);
    f.duty = g_ctl.fast_end(e.raw, e.parity_ok, e.no_mag);

    // Длительность — по системному таймеру (счёт вниз, оборот — миллисекунда). Счётчик тактов
    // ядра (DWT) на этом чипе идёт только при подключённом отладчике — проверено 12.12.2026.
    uint32_t cyc = t0 - SysTick->VAL;
    if (static_cast<int32_t>(cyc) < 0)
        cyc += SYSTICK_SPAN;
    // Загрузка: конец расчёта от вершины счётчика, пик со спадом за ≈ 1000 периодов.
    const uint32_t end = entry * CYC_PER_TICK + cyc;
    if (end > f.end_max)
        f.end_max = end;
    if (cyc > f.body_max)
        f.body_max = cyc;
    const uint32_t t = end << 8;
    f.load  = t >= f.load ? t : f.load - ((f.load - t) >> 10);
    f.entry = static_cast<uint16_t>(entry);
    if (cyc > f.cyc_max)
        f.cyc_max = cyc;
    if (g_ctl.state != ctl::State::run)
        f.run_n = 0;
    else if (f.run_n < f.cyc_run.size())
        f.cyc_run[f.run_n++] = cyc;

    // Следующая группа уже готова — расчёт не уложился в период. При записи во flash ядро
    // стоит, и пропуски периодов — не авария (мост в это время в тормозе).
    if ((ADC->STS & ADC_STS_JENDC) && !g_flash_busy)
        g_ctl.req_fault.fetch_or(ctl::flt::OVERRUN);

    f.count = f.count + 1;
}

} // namespace
} // namespace board

// Первым делом — регистры сравнения: чем раньше после вершины, тем шире допустимая
// скважность. Обработчик без пролога: запись и переход в тело.
extern "C" void ADC_IRQHandler()
{
    using namespace board;
    TIM3->CCDAT1 = g_fast.duty[0];
    TIM3->CCDAT2 = g_fast.duty[1];
    TIM3->CCDAT3 = g_fast.duty[2];
    TIM3->CCDAT4 = g_fast.duty[3];
    fast_body();
}

namespace hal {

float mcu_temp_c()
{
    using namespace board;
    const uint32_t v30 = temp_cal();
    if (!g_fast.temp_valid || v30 < 500 || v30 > 3500)
        return 25.0f; // замера ещё нет или калибровка не записана
    // Датчик: −4 мВ/°C, поправка −1,5 °C — из примера производителя.
    const float dv = (static_cast<float>(v30) - static_cast<float>(g_fast.temp_raw)) * (3.3f / 4095.0f);
    return dv / 0.004f + 28.5f;
}

uint32_t cpu_end_max()
{
    using namespace board;
    const uint32_t v = g_fast.end_max;
    g_fast.end_max   = 0;
    return v;
}

uint32_t cpu_body_max()
{
    using namespace board;
    const uint32_t v = g_fast.body_max;
    g_fast.body_max  = 0;
    return v;
}

unsigned cpu_load_permille()
{
    using namespace board;
    const uint32_t period = 2u * g_fast.pwm_ar * CYC_PER_TICK; // такты ядра
    const uint32_t v      = g_fast.load / 256u * 1000u / period;
    return v < 9999u ? v : 9999u;
}

} // namespace hal
