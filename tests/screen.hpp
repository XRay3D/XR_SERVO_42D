// Чтение экрана из модели памяти SSD1306: проверяется вся цепочка «меню → буфер →
// команды контроллера», а не только буфер кадра.
#pragma once
#include "core/font5x7.hpp"
#include "core/ssd1306.hpp"
#include "hal_host.hpp"
#include <string>

inline std::string screen_row(unsigned row)
{
    std::string s;
    for (unsigned col = 0; col < ssd1306::COLS; col++) {
        const uint8_t *p = &host::oled_ram[row][ssd1306::COL_OFFSET + col * 6];
        char found = '?';
        for (unsigned c = 0; c < 95 && found == '?'; c++) {
            bool same = true, inv = true;
            for (unsigned k = 0; k < 5; k++) {
                same &= p[k] == FONT5X7[c * 5 + k];
                inv &= p[k] == static_cast<uint8_t>(~FONT5X7[c * 5 + k]);
            }
            if (same || inv)
                found = static_cast<char>(0x20 + c);
        }
        s += found;
    }
    while (!s.empty() && s.back() == ' ')
        s.pop_back();
    return s;
}

inline bool screen_row_inverted(unsigned row)
{
    return host::oled_ram[row][ssd1306::COL_OFFSET + 5] == 0xFF; // промежуток между знаками залит
}

inline std::string screen_text()
{
    std::string s;
    for (unsigned r = 0; r < ssd1306::ROWS; r++)
        s += screen_row(r) + "\n";
    return s;
}
