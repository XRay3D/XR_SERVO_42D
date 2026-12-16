// Экран 0,42" 72×40 на контроллере SSD1306 (I2C, адрес 0x3C): буфер кадра, текст,
// неблокирующая передача. Строка текста — 12 знаков, строк — 5.
#pragma once
#include "util.hpp"
#include <array>
#include <string_view>

namespace ssd1306 {

inline constexpr unsigned WIDTH = 72, HEIGHT = 40;
inline constexpr unsigned PAGES = HEIGHT / 8;
inline constexpr unsigned COLS = WIDTH / 6, ROWS = PAGES;
// Видимая область лежит посередине памяти контроллера (128 столбцов).
// НЕ ПРОВЕРЕНО НА ПЛАТЕ: у части экранов сдвиг 30 — тогда картинка смещена на 2 точки.
inline constexpr unsigned COL_OFFSET = 28;

extern std::array<uint8_t, WIDTH * PAGES> fb; // fb[page·72 + x], младший бит — верхняя точка

void init();  // начать включение экрана
void poll();  // фон: продвигает передачу
bool idle();  // экран включён и передача не идёт

void clear();
// Текст в знакоместо (row 0…4, col 0…11); лишнее обрезается.
void text(unsigned row, unsigned col, std::string_view s, bool invert = false);
void invert_row(unsigned row);
void commit(); // отправить буфер на экран

void set_power(bool on);
// Яркость: десять ступеней (параметр Bright, 10…100 %), команды экрану для ступени 0…9.
//
// Ток точки в SSD1306B: Iseg = контраст / 256 × Iref × 8, поэтому ручка — контраст (0x81).
// Глаз оценивает отношения яркостей, и ступени идут в геометрической прогрессии: каждая
// примерно в полтора раза ярче предыдущей (контраст 2…90).
//
// Замер камерой на плате 12.12.2026 (doc/bringup.md, «Яркость экрана»):
// - выше контраста около 90 экран не светлеет — ток точки упирается в напряжение накачки;
//   прежняя шкала до 255 поэтому почти вся выглядела одинаково;
// - длинный предзаряд (0xD9, фаза 2) яркости не прибавляет, а на большом контрасте убавляет:
//   он отнимает время у фазы тока. Предзаряд постоянный: фаза 1 — 1 такт, фаза 2 — 2 такта;
// - источник опорного тока (0xAD) только внутренний, 30 мкА: 0x00 и 0x20 включают внешний,
//   которого у панели 72×40 нет, и экран почти гаснет (так было в первой шкале, ниже 34 %);
// - VCOMH (0xDB) — низший, 0,65 Vcc: на малом контрасте экран с ним темнее, на большом
//   разницы почти нет.
inline constexpr unsigned BRIGHTNESS_LEVELS = 10;
inline constexpr std::array<uint8_t, BRIGHTNESS_LEVELS> BRIGHTNESS_CONTRAST = { 2, 3, 5, 7, 11, 17, 26, 39, 60, 90 };

constexpr std::array<uint8_t, 8> brightness_cmd(unsigned level)
{
    const uint8_t c = BRIGHTNESS_CONTRAST[level < BRIGHTNESS_LEVELS ? level : BRIGHTNESS_LEVELS - 1];
    return { 0x81, c, 0xAD, 0x30, 0xD9, 0x21, 0xDB, 0x00 };
}
void set_brightness(unsigned level); // ступень 0…9
void set_rotation(bool rotate180);
bool power();

} // namespace ssd1306
