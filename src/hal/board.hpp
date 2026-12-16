// Внутренний интерфейс драйверов платы MKS SERVO42D_485. Ядро (src/core) его не видит —
// для ядра есть только hal.hpp.
#pragma once
#include "n32l40x.h"
#include <array>
#include <cstdint>

namespace board {

// Тактирование: HSI 16 МГц / 2 × 8 = 64 МГц; APB2 = 32 МГц, APB1 = 16 МГц,
// таймеры на APB1 (TIM2, TIM3, TIM4) — 32 МГц.
inline constexpr uint32_t SYSCLK_HZ = 64'000'000;
inline constexpr uint32_t PCLK1_HZ  = 16'000'000;
inline constexpr uint32_t PCLK2_HZ  = 32'000'000;
inline constexpr uint32_t ADC_CLK_HZ = 32'000'000;

// ---- выводы (см. doc/research/hardware.md) ----
// Порт A
inline constexpr unsigned PA_STEP = 0, PA_CUR_B = 1, PA_CUR_A = 2, PA_VBUS = 3, PA_SCL = 4, PA_SDA = 5;
inline constexpr unsigned PA_A_POS = 6, PA_A_NEG = 7, PA_DIR = 8, PA_TX = 9, PA_RX = 10, PA_OLED_RST = 11;
inline constexpr unsigned PA_ALARM = 12, PA_KEY_NEXT = 13, PA_KEY_MENU = 14, PA_KEY_ENTER = 15;
// Порт B
inline constexpr unsigned PB_B_POS = 0, PB_B_NEG = 1, PB_SCK = 3, PB_MISO = 4, PB_MOSI = 5, PB_ENC_CS = 6, PB_EN = 7;
// Порт D
inline constexpr unsigned PD_LED = 0, PD_RS485_DE = 15;

// Каналы АЦП.
inline constexpr unsigned ADC_CH_CUR_B = 2, ADC_CH_CUR_A = 3, ADC_CH_VBUS = 4, ADC_CH_TEMP = 17;

// Запуск АЦП опережает вершину счётчика ШИМ на столько отсчётов таймера (32 МГц): середина
// между выборками двух токов приходится на вершину. Расчёт: выборка 7,5 такта + преобразование
// 12,5 такта АЦП (32 МГц) на канал — середины выборок через 0,12 и 0,74 мкс после запуска,
// плюс ≈ 0,1 мкс на синхронизацию. Уточняется осциллографом.
inline constexpr unsigned ADC_LEAD_TICKS = 17;

// Приоритеты прерываний (меньше — важнее). Вход DIR выше быстрого контура: направление
// должно смениться до следующего импульса STEP.
inline constexpr unsigned PRIO_DIR = 0, PRIO_FAST = 1, PRIO_UART = 2, PRIO_I2C = 3, PRIO_TICK = 3;

// ---- режимы выводов ----
enum class Pin : uint8_t { input, output, alt, analog };
enum class Pull : uint8_t { none, up, down };

// af — номер альтернативной функции; AF_NONE — вывод не связан с периферией. Входу таймера
// номер функции нужен и в режиме «вход» (так в примерах производителя).
inline constexpr unsigned AF_NONE = 0xF;

inline void pin_mode(GPIO_Module *port, unsigned pin, Pin mode, unsigned af = AF_NONE, Pull pull = Pull::none,
                     bool open_drain = false)
{
    const unsigned sh = pin * 2;
    if (mode == Pin::alt || mode == Pin::input) {
        __IO uint32_t &afr = pin < 8 ? port->AFL : port->AFH;
        const unsigned a   = (pin & 7u) * 4;
        afr = (afr & ~(0xFu << a)) | (af << a);
    }
    port->POTYPE = (port->POTYPE & ~(1u << pin)) | (static_cast<uint32_t>(open_drain) << pin);
    port->PUPD   = (port->PUPD & ~(3u << sh)) | (static_cast<uint32_t>(pull) << sh);
    port->PMODE  = (port->PMODE & ~(3u << sh)) | (static_cast<uint32_t>(mode) << sh);
}
inline void pin_fast(GPIO_Module *port, unsigned pin) { port->SR &= ~(1u << pin); } // крутые фронты
inline void pin_set(GPIO_Module *port, unsigned pin) { port->PBSC = 1u << pin; }
inline void pin_clr(GPIO_Module *port, unsigned pin) { port->PBC = 1u << pin; }
inline void pin_write(GPIO_Module *port, unsigned pin, bool high) { high ? pin_set(port, pin) : pin_clr(port, pin); }
inline bool pin_read(GPIO_Module *port, unsigned pin) { return (port->PID >> pin) & 1u; }

// ---- запуск, по порядку вызова ----
void early_init();                 // сразу после сброса: мост в тормоз, RS485 на приём, выход аварии
void clock_init();                 // 64 МГц
void clock_deinit();               // назад на HSI 16 МГц, ФАПЧ выключена
void gpio_init();                  // остальные выводы, кнопки, SWD
void misc_init();                  // системный таймер, сторожевой таймер, причина сброса
void i2c_init();
void uart_init(uint32_t baud, unsigned parity); // parity: 0 нет, 1 чёт, 2 нечёт
uint32_t uart_baud();                            // с чем вызван uart_init
unsigned uart_parity();
void enc_init();
void stepdir_init();
uint32_t bus_time_update(); // сборка «шина»: время узла XRbus, 32 бита (вызывает быстрый контур)
void pwm_adc_init(uint16_t ar);    // таймеры и АЦП настроены, прерывание быстрого контура идёт

// Идёт запись во flash: ядро стоит, быстрый контур пропускает периоды — это не авария.
extern volatile bool g_flash_busy;

// Рабочий режим АЦП: инжектированная группа — по TIM4_TRGO, регулярная — программно, датчик
// температуры включён. Быстрый контур запускает регулярное преобразование записью этого
// значения с битом запуска — без чтения регистра.
inline constexpr uint32_t ADC_CTRL2_RUN = ADC_CTRL2_EXTJSEL_2 | ADC_CTRL2_EXTJSEL_0 | ADC_CTRL2_EXTJTRIG |
                                          ADC_CTRL2_EXTRSEL | ADC_CTRL2_EXTRTRIG | ADC_CTRL2_TEMPEN | ADC_CTRL2_ON;

// Всё, что быстрое прерывание хранит между периодами и чем обменивается с остальными
// драйверами, — одной структурой: обработчик держит один базовый адрес, а не константу
// с адресом на каждую переменную (fast_isr.cpp).
struct Fast {
    std::array<uint16_t, 4> duty{};  // скважности на следующий период; нули — тормоз
    volatile uint32_t count = 0;     // счётчик вызовов
    uint16_t pwm_ar    = 640;        // период таймера ШИМ (регистр AR)
    uint16_t adc_vbus  = 0;          // последний замер напряжения питания
    uint16_t step_last = 0;          // счётчик шагов на прошлом периоде
    float    step_k    = 1.0f / 1280.0f; // отсчёт TIM5 → доля периода ШИМ: 1 / (2·AR)
    uint16_t temp_raw  = 0;
    bool     temp_valid = false;
    bool     temp_conv  = false;     // идущее регулярное преобразование — температура
    uint8_t  run_n      = 0;         // сколько периодов рабочего режима записано в cyc_run
    uint32_t reg_div    = 2047;      // первый же период запускает замер температуры
    uint32_t load       = 0;         // конец расчёта от вершины счётчика, такты ядра × 256 (пик со спадом)

    // Замеры для отладки (tools/swd_peek.py), такты ядра.
    uint16_t entry   = 0;            // вход в обработчик, отсчёты таймера от вершины
    uint32_t cyc_max = 0;            // наибольшая длительность тела обработчика; сброс — записью нуля
    uint32_t body_max = 0;           // наибольшая длительность тела, такты; сброс — чтением (hal::cpu_body_max)
    uint32_t end_max = 0;            // наибольший конец расчёта от вершины счётчика, такты; сброс — чтением (hal::cpu_end_max)
    std::array<uint32_t, 8> cyc_run{}; // длительности первых периодов после входа в рабочий режим
};
extern Fast g_fast;
// Последний сброс — программный: содержимое ОЗУ (раздел .noinit) осталось от прошлого запуска.
extern bool g_warm_reset;

} // namespace board
