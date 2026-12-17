// Граница между переносимым ядром и железом.
// Реализации: src/hal/ — для МК, sim/hal_host.cpp — для ПК (тесты и модель).
#pragma once
#include <cstdint>
#include <span>

namespace hal {

// ------------------------------------------------------------------ время
uint32_t millis();

// --------------------------------------------------------- хранение во flash
// Область данных — четыре страницы в конце flash.
inline constexpr unsigned FLASH_PAGE_SIZE = 2048;
inline constexpr unsigned FLASH_PAGES     = 4;

std::span<const uint8_t> flash_page(unsigned page);
// Стирание и запись останавливают ядро на время операции (до 20 мс):
// вызывать только при мосте в состоянии «тормоз».
bool flash_erase(unsigned page);
bool flash_write(unsigned page, unsigned offset, std::span<const uint32_t> words);

// ------------------------------------------------------------ входы и выходы
inline constexpr unsigned KEY_NEXT  = 0x01;
inline constexpr unsigned KEY_ENTER = 0x02;
inline constexpr unsigned KEY_MENU  = 0x04;

unsigned keys();               // маска нажатых кнопок
bool     en_pin();             // уровень на выводе МК nEN: true = высокий (оптрон выключен)
void     led(bool on);
void     alarm_pin(bool high); // PA12: высокий уровень открывает внешний транзистор; в сборке «шина» —
                               // открытый сток на общую линию J3.3: false держит её в «0»
bool     line_low();           // сборка «шина»: общая линия J3.3 (PA12) сейчас в «0»
float    mcu_temp_c();         // температура кристалла
bool     service_mode();       // SWD оставлен включённым, кнопки MENU и NEXT недоступны
void     swd_on();             // включить SWD сейчас: MENU и NEXT не работают до выключения питания
// Перейти в загрузчик без сброса (внутренние сбросы на этой плате не действуют). stay —
// остаться в нём и ждать обновления по RS485; иначе он сразу запускает прошивку заново.
// addr — адрес Modbus, на котором прошивка отвечает сейчас. Мост должен быть в тормозе.
// Возвращает false, если загрузчика нет; иначе не возвращается.
bool     enter_boot(bool stay, uint8_t addr);
bool     reset_by_watchdog();  // последний сброс вызван сторожевым таймером
void     watchdog_kick();
unsigned cpu_load_permille();  // доля периода ШИМ, занятая быстрым контуром
uint32_t cpu_end_max();        // наибольший конец расчёта от вершины счётчика с прошлого чтения, такты ядра
uint32_t cpu_body_max();       // наибольшая длительность самого расчёта с прошлого чтения, такты ядра
// Сборка «шина»: самый долгий обработчик прерывания шины с прошлого чтения, такты ядра, и
// какой (1 — EXTI, 2 — TIM5, 3 — USART1); в сборке STEP/DIR — 0.
uint32_t bus_isr_max(unsigned &kind);
// Тонкая подстройка HSI (AFEC TRIMR1 hsi_trim[20:16], 0…31; по указанию производителя шаг
// ≈ 40 кГц, знак не описан): сдвинуть на delta, вернуть новое значение. Вместе с HSI сдвигаются
// все такты чипа.
unsigned hsi_trim(int delta);

// ---------------------------------------------------------------- экран (I2C)
void oled_reset(bool asserted);
bool oled_busy();
// Начать передачу; буфер должен жить до её конца. is_data: данные или команды.
void oled_send(bool is_data, std::span<const uint8_t> buf);

// ------------------------------------------------------------------- RS485
// Принятый кадр (конец — по паузе на линии). Возвращает длину, 0 — кадра нет.
unsigned uart_rx_frame(std::span<uint8_t> buf);
// Передать кадр; буфер должен жить до конца передачи. Перед ответом выдерживается пауза 3,5 символа.
void     uart_tx(std::span<const uint8_t> buf);
bool     uart_tx_busy(); // опрашивается фоном: в нём же отсчитывается пауза перед передачей

// --------------------------------------------------------------- вход STEP
void stepdir_config(bool rising_edge, unsigned filter);

// --------------------------------------------------------- критические секции
uint32_t irq_save();
void     irq_restore(uint32_t state);

// Запрет прерываний на время жизни объекта. Держать не дольше нескольких команд:
// от этого зависит задержка реакции на вход DIR.
class IrqLock {
public:
    IrqLock() : state_(irq_save()) {}
    ~IrqLock() { irq_restore(state_); }
    IrqLock(const IrqLock &)            = delete;
    IrqLock &operator=(const IrqLock &) = delete;

private:
    uint32_t state_;
};

} // namespace hal
