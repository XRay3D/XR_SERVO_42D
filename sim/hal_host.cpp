// Реализация hal.hpp для ПК: память вместо flash, переменные вместо выводов.
#include "hal_host.hpp"
#include <algorithm>
#include <cstring>
#include <utility>

namespace host {

uint32_t millis;
unsigned keys;
bool     en_pin;
bool     led, alarm;
bool     line_ext;
float    temp_c = 30.0f;
bool     service;
bool     wdt_reset;
int      hsi_trim = 16;
double   hsi_step = 0.0025;
int      reboot;
uint8_t  boot_addr;
bool     step_rising;
unsigned step_filter;
unsigned flash_fail;
std::array<std::array<uint8_t, hal::FLASH_PAGE_SIZE>, hal::FLASH_PAGES> flash;

std::array<std::array<uint8_t, 128>, 8> oled_ram;
bool     oled_on;
uint8_t  oled_contrast;
unsigned oled_bytes;

namespace {
std::vector<uint8_t> s_rx, s_tx;
// Состояние разбора команд SSD1306.
unsigned s_page, s_col, s_col_start, s_col_end = 127;
int      s_args;       // сколько байт аргументов ждёт текущая команда
uint8_t  s_cmd;
} // namespace

void reset()
{
    for (auto &p : flash)
        p.fill(0xFF);
    for (auto &p : oled_ram)
        p.fill(0);
    millis = 0;
    keys   = 0;
    en_pin = false;
    led = alarm = false;
    line_ext = false;
    temp_c    = 30.0f;
    service   = false;
    wdt_reset = false;
    hsi_trim  = 16;
    hsi_step  = 0.0025;
    reboot    = 0;
    flash_fail = 0;
    oled_on    = false;
    oled_contrast = 0;
    oled_bytes = 0;
    s_rx.clear();
    s_tx.clear();
    s_page = s_col = s_col_start = 0;
    s_col_end = 127;
    s_args = 0;
}

void uart_inject(std::span<const uint8_t> frame)
{
    s_rx.assign(frame.begin(), frame.end());
}

std::vector<uint8_t> uart_take_tx()
{
    return std::exchange(s_tx, {});
}

} // namespace host

namespace hal {

uint32_t millis() { return host::millis; }

std::span<const uint8_t> flash_page(unsigned page) { return host::flash[page % FLASH_PAGES]; }

bool flash_erase(unsigned page)
{
    if (page >= FLASH_PAGES)
        return false;
    if (host::flash_fail) {
        host::flash_fail--;
        return false;
    }
    host::flash[page].fill(0xFF);
    return true;
}

bool flash_write(unsigned page, unsigned offset, std::span<const uint32_t> words)
{
    if (page >= FLASH_PAGES || (offset & 3u) || offset + words.size_bytes() > FLASH_PAGE_SIZE)
        return false;
    if (host::flash_fail) {
        host::flash_fail--;
        return false;
    }
    // Как настоящий flash: запись только обнуляет биты.
    auto src = std::as_bytes(words);
    for (size_t i = 0; i < src.size(); i++)
        host::flash[page][offset + i] &= static_cast<uint8_t>(src[i]);
    return true;
}

unsigned keys() { return host::keys; }
bool     en_pin() { return host::en_pin; }
void     led(bool on) { host::led = on; }
void     alarm_pin(bool high) { host::alarm = high; }
// Общая линия: держит другой узел (line_ext) или сам привод (выход в «0»).
bool     line_low() { return host::line_ext || !host::alarm; }
float    mcu_temp_c() { return host::temp_c; }
bool     service_mode() { return host::service; }
void     swd_on() { host::service = true; }
bool     enter_boot(bool stay, uint8_t addr)
{
    host::reboot    = stay ? 2 : 1;
    host::boot_addr = addr;
    return true;
}
bool     reset_by_watchdog() { return host::wdt_reset; }
void     watchdog_kick() {}
unsigned cpu_load_permille() { return 0; }
uint32_t cpu_end_max() { return 0; }
uint32_t cpu_body_max() { return 0; }
unsigned hsi_trim(int delta)
{
    host::hsi_trim = std::clamp(host::hsi_trim + delta, 0, 31);
    return static_cast<unsigned>(host::hsi_trim);
}

uint32_t bus_isr_max(unsigned &kind)
{
    kind = 0;
    return 0;
}

void oled_reset(bool) {}
bool oled_busy() { return false; }

// Разбор потока SSD1306 ровно в том объёме, которым пользуется драйвер экрана.
void oled_send(bool is_data, std::span<const uint8_t> buf)
{
    using namespace host;
    oled_bytes += static_cast<unsigned>(buf.size());
    for (uint8_t b : buf) {
        if (is_data) {
            oled_ram[s_page & 7][s_col & 127] = b;
            if (++s_col > s_col_end)
                s_col = s_col_start;
            continue;
        }
        if (s_args > 0) {
            s_args--;
            if (s_cmd == 0x81)
                oled_contrast = b;
            continue;
        }
        s_cmd = b;
        if (b == 0xAE)
            oled_on = false;
        else if (b == 0xAF)
            oled_on = true;
        else if ((b & 0xF8) == 0xB0)
            s_page = b & 7;
        else if ((b & 0xF0) == 0x00)
            s_col = s_col_start = (s_col & 0xF0) | (b & 0x0F);
        else if ((b & 0xF0) == 0x10)
            s_col = s_col_start = (s_col & 0x0F) | ((b & 0x0F) << 4);
        else if (b == 0x81 || b == 0xA8 || b == 0xD3 || b == 0xD5 || b == 0xD9 || b == 0xDA ||
                 b == 0xDB || b == 0x8D || b == 0xAD || b == 0x20)
            s_args = 1;
    }
}

unsigned uart_rx_frame(std::span<uint8_t> buf)
{
    using host::s_rx;
    size_t n = std::min(s_rx.size(), buf.size());
    std::copy_n(s_rx.begin(), n, buf.begin());
    s_rx.clear();
    return static_cast<unsigned>(n);
}

void uart_tx(std::span<const uint8_t> buf)
{
    host::s_tx.assign(buf.begin(), buf.end());
}

bool uart_tx_busy() { return false; }

void stepdir_config(bool rising_edge, unsigned filter)
{
    host::step_rising = rising_edge;
    host::step_filter = filter;
}

uint32_t irq_save() { return 0; }
void     irq_restore(uint32_t) {}

} // namespace hal
