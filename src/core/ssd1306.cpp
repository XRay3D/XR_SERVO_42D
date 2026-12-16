#include "ssd1306.hpp"
#include "font5x7.hpp"
#include "hal/hal.hpp"

namespace ssd1306 {

std::array<uint8_t, WIDTH * PAGES> fb;

namespace {

// Последовательность включения. 0xAD 0x30 — внутренний источник опорного тока:
// без него экраны 72×40 почти не светятся. Контраст, предзаряд и VCOMH здесь — как у
// средней ступени яркости; настоящая задаётся следом, первой же командой после включения.
constexpr std::array<uint8_t, 26> INIT_SEQ = {
    0xAE,       // выключить
    0xD5, 0x80, // частота развёртки
    0xA8, 0x27, // строк: 40
    0xD3, 0x00, // сдвиг строк
    0x40,       // начальная строка 0
    0x8D, 0x14, // накачка включена
    0x20, 0x02, // адресация по страницам
    0xA1, 0xC8, // ориентация (переопределяется set_rotation)
    0xDA, 0x12, // выводы COM
    0x81, brightness_cmd(4)[1], // контраст
    0xD9, brightness_cmd(4)[5], // предзаряд
    0xDB, brightness_cmd(4)[7], // уровень VCOMH
    0xAD, 0x30, // внутренний опорный ток
    0xA4, 0xA6, // показывать память; без инверсии
};

enum class Phase : uint8_t { off, reset_low, reset_wait, init, idle, page_cmd, page_data };

Phase    s_phase = Phase::off;
uint32_t s_t0;
unsigned s_page;
bool     s_dirty;
bool     s_on, s_want_on;
bool     s_rot, s_want_rot;
constexpr uint8_t BRIGHT_UNKNOWN = 0xFF;  // экран о яркости ещё не знает
uint8_t  s_bright = BRIGHT_UNKNOWN, s_want_bright = 4;
std::array<uint8_t, 8> s_cmd;

void send_cmd(unsigned n)
{
    hal::oled_send(false, std::span<const uint8_t>(s_cmd).first(n));
}

} // namespace

void init()
{
    fb.fill(0);
    s_phase = Phase::reset_low;
    s_t0    = hal::millis();
    s_dirty = false;
    s_on    = false;
    s_want_on = true;
    s_rot   = false;
    s_bright = BRIGHT_UNKNOWN;
    hal::oled_reset(true);
}

bool idle()
{
    return s_phase == Phase::idle && !hal::oled_busy();
}

bool power()
{
    return s_want_on;
}

void set_power(bool on) { s_want_on = on; }
void set_brightness(unsigned level) { s_want_bright = static_cast<uint8_t>(level < BRIGHTNESS_LEVELS ? level : BRIGHTNESS_LEVELS - 1); }
void set_rotation(bool rotate180) { s_want_rot = rotate180; }
void commit() { s_dirty = true; }

void poll()
{
    if (hal::oled_busy())
        return;
    const uint32_t now = hal::millis();
    switch (s_phase) {
    case Phase::off:
        break;
    case Phase::reset_low:
        if (now - s_t0 >= 10) {
            hal::oled_reset(false);
            s_t0    = now;
            s_phase = Phase::reset_wait;
        }
        break;
    case Phase::reset_wait:
        if (now - s_t0 >= 20) {
            hal::oled_send(false, INIT_SEQ);
            s_phase = Phase::init;
        }
        break;
    case Phase::init:
        s_phase = Phase::idle;
        break;
    case Phase::idle:
        // Сначала — изменения режима, потом — картинка.
        if (s_rot != s_want_rot) {
            s_rot    = s_want_rot;
            s_cmd[0] = s_rot ? 0xA0 : 0xA1;
            s_cmd[1] = s_rot ? 0xC0 : 0xC8;
            send_cmd(2);
            s_dirty = true;
        } else if (s_bright != s_want_bright) {
            s_bright = s_want_bright;
            s_cmd    = brightness_cmd(s_bright);
            send_cmd(8);
        } else if (s_on != s_want_on) {
            s_on     = s_want_on;
            s_cmd[0] = s_on ? 0xAF : 0xAE;
            send_cmd(1);
        } else if (s_dirty && s_on) {
            s_dirty = false;
            s_page  = 0;
            s_phase = Phase::page_cmd;
        }
        break;
    case Phase::page_cmd:
        s_cmd[0] = static_cast<uint8_t>(0xB0 | s_page);
        s_cmd[1] = static_cast<uint8_t>(0x00 | (COL_OFFSET & 0x0F));
        s_cmd[2] = static_cast<uint8_t>(0x10 | (COL_OFFSET >> 4));
        send_cmd(3);
        s_phase = Phase::page_data;
        break;
    case Phase::page_data:
        hal::oled_send(true, std::span<const uint8_t>(fb).subspan(s_page * WIDTH, WIDTH));
        s_phase = ++s_page < PAGES ? Phase::page_cmd : Phase::idle;
        break;
    }
}

void clear()
{
    fb.fill(0);
}

void text(unsigned row, unsigned col, std::string_view s, bool invert)
{
    if (row >= ROWS)
        return;
    for (char ch : s) {
        if (col >= COLS)
            break;
        unsigned c = static_cast<unsigned char>(ch);
        if (c < 0x20 || c > 0x7E)
            c = '?';
        uint8_t *p = &fb[row * WIDTH + col * 6];
        for (unsigned k = 0; k < 5; k++)
            p[k] = FONT5X7[(c - 0x20) * 5 + k];
        p[5] = 0;
        if (invert)
            for (unsigned k = 0; k < 6; k++)
                p[k] = static_cast<uint8_t>(~p[k]);
        col++;
    }
}

void invert_row(unsigned row)
{
    if (row >= ROWS)
        return;
    for (unsigned x = 0; x < WIDTH; x++)
        fb[row * WIDTH + x] = static_cast<uint8_t>(~fb[row * WIDTH + x]);
}

} // namespace ssd1306
