// Выводы платы: начальная настройка, кнопки, вход EN, светодиод, выход аварии.
#include "board.hpp"
#include "hal.hpp"

namespace board {

bool g_warm_reset;

namespace {
bool s_service;

// Окно SWD после включения: первые 3 с MENU и NEXT (PA13/PA14) ещё за отладчиком. Если к концу
// окна отладчик подключён (DHCSR.C_DEBUGEN), плата остаётся в сервисном режиме до выключения —
// путь к SWD без провода nRST и без кнопки ENTER (tools/swd_catch.py,
// POWER_CYCLE=catch tools/flash.sh). Одно подключение pyOCD — несколько десятых секунды, и первые
// попытки после подачи питания пропадают, поэтому окно с запасом.
constexpr uint32_t SWD_WINDOW_MS = 3000;
bool s_swd_window;

void end_swd_window()
{
    s_swd_window = false;
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        s_service = true;
        return;
    }
    pin_mode(GPIOA, PA_KEY_NEXT, Pin::input, AF_NONE, Pull::up);
    pin_mode(GPIOA, PA_KEY_MENU, Pin::input, AF_NONE, Pull::up);
}
} // namespace

// Вызывается первой командой после сброса, до инициализации памяти: глобальные переменные
// здесь недоступны. Работает на тактовой по умолчанию (MSI 4 МГц).
void early_init()
{
    RCC->APB2PCLKEN |= RCC_APB2PCLKEN_AFIOEN | RCC_APB2PCLKEN_IOPAEN | RCC_APB2PCLKEN_IOPBEN | RCC_APB2PCLKEN_IOPDEN;

    // Мост: все четыре плеча в ноль — обмотки закорочены нижними ключами (тормоз),
    // бутстрепные конденсаторы заряжаются.
    GPIOA->PBC = (1u << PA_A_POS) | (1u << PA_A_NEG);
    GPIOB->PBC = (1u << PB_B_POS) | (1u << PB_B_NEG);
    pin_mode(GPIOA, PA_A_POS, Pin::output);
    pin_mode(GPIOA, PA_A_NEG, Pin::output);
    pin_mode(GPIOB, PB_B_POS, Pin::output);
    pin_mode(GPIOB, PB_B_NEG, Pin::output);

    // RS485 — на приём (у вывода DE/RE нет внешней подтяжки).
    pin_clr(GPIOD, PD_RS485_DE);
    pin_mode(GPIOD, PD_RS485_DE, Pin::output);

    // Выход аварии: высокий уровень, как и во время сброса (внешний транзистор открыт) —
    // пока прошивка не запустилась, привод «не готов». В сборке «шина» PA12 — общая линия J3.3
    // всех приводов и моста: открытый сток, отпущена (её держит в «1» подтяжка R14).
    pin_set(GPIOA, PA_ALARM);
#ifdef XR_BUS
    pin_mode(GPIOA, PA_ALARM, Pin::output, AF_NONE, Pull::none, true);
#else
    pin_mode(GPIOA, PA_ALARM, Pin::output);
#endif

    // Энкодер не выбран, экран в сбросе, светодиод погашен.
    pin_set(GPIOB, PB_ENC_CS);
    pin_mode(GPIOB, PB_ENC_CS, Pin::output);
    pin_clr(GPIOA, PA_OLED_RST);
    pin_mode(GPIOA, PA_OLED_RST, Pin::output);
    pin_clr(GPIOD, PD_LED);
    pin_mode(GPIOD, PD_LED, Pin::output);
}

void gpio_init()
{
    pin_mode(GPIOA, PA_KEY_ENTER, Pin::input, AF_NONE, Pull::up); // после сброса — JTDI

    // Сервисный режим: SWD остаётся на PA13/PA14, кнопки NEXT и MENU не работают. Входы в него:
    // сборка с KEEP_SWD, ENTER, удержанная при включении, отладчик, подключённый в окне SWD,
    // и команда Service (hal::swd_on).
#ifdef KEEP_SWD
    s_service = true;
#else
    for (volatile unsigned n = 2000; n; n = n - 1) { // подтяжка должна успеть поднять вывод
    }
    s_service = !pin_read(GPIOA, PA_KEY_ENTER);
#endif

    s_swd_window = !s_service; // выводы кнопок отдаются по окончании окна SWD, в hal::keys()

    pin_mode(GPIOB, PB_EN, Pin::input);  // внешняя подтяжка 10 кОм
    pin_mode(GPIOA, PA_DIR, Pin::input); // то же
    // Токи и напряжение питания — аналоговые входы (состояние после сброса).
    pin_mode(GPIOA, PA_CUR_A, Pin::analog);
    pin_mode(GPIOA, PA_CUR_B, Pin::analog);
    pin_mode(GPIOA, PA_VBUS, Pin::analog);
    // Быстрые фронты на плечах моста и SPI.
    pin_fast(GPIOA, PA_A_POS);
    pin_fast(GPIOA, PA_A_NEG);
    pin_fast(GPIOB, PB_B_POS);
    pin_fast(GPIOB, PB_B_NEG);
    pin_fast(GPIOB, PB_SCK);
    pin_fast(GPIOB, PB_MOSI);
    pin_fast(GPIOB, PB_ENC_CS);
}

} // namespace board

namespace hal {

using namespace board;

unsigned keys()
{
    if (s_swd_window && millis() >= SWD_WINDOW_MS)
        end_swd_window();
    const uint32_t in = ~GPIOA->PID; // кнопки замыкают на землю
    unsigned       k  = 0;
    if (in & (1u << PA_KEY_ENTER))
        k |= KEY_ENTER;
    if (!s_service && !s_swd_window) {
        if (in & (1u << PA_KEY_NEXT))
            k |= KEY_NEXT;
        if (in & (1u << PA_KEY_MENU))
            k |= KEY_MENU;
    }
    return k;
}

bool en_pin() { return pin_read(GPIOB, PB_EN); }
void led(bool on) { pin_write(GPIOD, PD_LED, on); }
void alarm_pin(bool high) { pin_write(GPIOA, PA_ALARM, high); }
bool line_low() { return !pin_read(GPIOA, PA_ALARM); }
void oled_reset(bool asserted) { pin_write(GPIOA, PA_OLED_RST, !asserted); }
bool service_mode() { return s_service; }

void swd_on()
{
    s_service    = true;
    s_swd_window = false;
    pin_mode(GPIOA, PA_KEY_NEXT, Pin::alt, 0, Pull::up);   // SWDIO
    pin_mode(GPIOA, PA_KEY_MENU, Pin::alt, 0, Pull::down); // SWCLK
}

} // namespace hal
