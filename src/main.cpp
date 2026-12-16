// Запуск прошивки: настройка платы, затем фон. Быстрый контур живёт в прерывании
// (src/hal/fast_isr.cpp), фон — app::poll() раз в миллисекунду.
#include "core/app.hpp"
#include "core/params.hpp"
#include "core/regs.hpp"
#include "hal/board.hpp"
#include "hal/hal.hpp"

#ifdef KEEP_SWD
// Почтовый ящик отладчика: запись регистра хранения Modbus без RS485 (tools/swd_peek.py,
// ключи --set и --cmd). Запрос: бит 31, адрес в битах 30…16, значение в младших 16; фон
// исполняет его тем же путём, что и Modbus, и кладёт итог (код ошибки Modbus + 1) в
// g_swd_result. Нужен при запуске платы: в этой сборке кнопки MENU и NEXT отданы SWD.
volatile uint32_t g_swd_req;
volatile uint8_t  g_swd_result;
#endif

int main()
{
    // Мост уже в тормозе: board::early_init() вызван из обработчика сброса.
    board::clock_init();
    board::gpio_init();
    board::misc_init();
    board::i2c_init();

    // Параметры и калибровка из flash, конфигурация контура.
    const uint16_t pwm_ar = app::init();

    board::uart_init(params::baud(), g_par[P_MB_PARITY]);
    board::enc_init();
    board::stepdir_init();
    board::pwm_adc_init(pwm_ar);

    uint32_t last = hal::millis();
    for (;;) {
        const uint32_t now = hal::millis();
        if (now == last) {
            __WFI(); // до ближайшего прерывания (быстрый контур — каждые 40 мкс)
            continue;
        }
        last = now;
        app::poll();
#ifdef KEEP_SWD
        if (const uint32_t req = g_swd_req; req & 0x80000000u) {
            const auto err = regs::write_holding(static_cast<uint16_t>((req >> 16) & 0x7FFFu), static_cast<uint16_t>(req));
            g_swd_result   = static_cast<uint8_t>(static_cast<unsigned>(err) + 1);
            g_swd_req      = 0;
        }
#endif
    }
}
