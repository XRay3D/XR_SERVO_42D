// Управление поддельным железом из тестов и модели.
#pragma once
#include "hal/hal.hpp"
#include <array>
#include <vector>

namespace host {

extern uint32_t millis;
extern unsigned keys;
extern bool     en_pin;      // уровень вывода nEN
extern bool     led, alarm;
extern bool     line_ext;    // общая линия J3.3 в «0» снаружи (другой привод или мост)
extern float    temp_c;
extern bool     service;
extern bool     wdt_reset;
extern int      hsi_trim;    // подстройка HSI модели (16 — заводская точка)
extern double   hsi_step;    // отклик часов на шаг подстройки, доля (знак — тоже модели)
extern int      reboot;      // переход в загрузчик: 0 нет, 1 перезапуск прошивки, 2 ждать обновления
extern uint8_t  boot_addr;   // адрес Modbus, переданный загрузчику
extern bool     step_rising;
extern unsigned step_filter;
extern unsigned flash_fail;  // > 0: столько следующих операций с flash завершатся ошибкой
extern std::array<std::array<uint8_t, hal::FLASH_PAGE_SIZE>, hal::FLASH_PAGES> flash;

// Экран: модель памяти SSD1306 (128×64, как у контроллера), заполняется из hal::oled_send.
extern std::array<std::array<uint8_t, 128>, 8> oled_ram;
extern bool    oled_on;
extern uint8_t oled_contrast;
extern unsigned oled_bytes;

void reset(); // всё в исходное, flash стёрт

void                 uart_inject(std::span<const uint8_t> frame);
std::vector<uint8_t> uart_take_tx();

} // namespace host
