// Связь драйвера grblHAL с модулями моста: см. xr_port.h.
#include "xr_port.h"
#include "board.hpp"
#include "bus.hpp"
#include "cdc.hpp"
#include "pass.hpp"
#include "sigline.hpp"
#include "gd32f30x_fmc.h"
#include <cstring>

namespace {

constexpr uint32_t PERIOD_US = 500;        // цикл шины 2 кГц
constexpr uint32_t BAUD      = 2'000'000;
constexpr uint32_t ALIVE_CYCLES = 20;      // узел «на связи»: годный ответ не старше этого

// Настройки GRBL: две страницы по 2 КБ в конце первого банка flash (образ туда не доходит).
constexpr uint32_t NVS_ADDR = 0x0807'F000;
constexpr uint32_t NVS_SIZE = 0x1000, PAGE = 0x800;

const xr_source_t *s_src = nullptr;
unsigned s_axes = 0;
uint8_t  s_want = 0; // какие оси просит включить GRBL

void src_get(unsigned axis, double &pos, double &vel) { s_src->get(axis, &pos, &vel); }
void src_sync(unsigned axis, double node_pos) { s_src->sync(axis, node_pos); }
constexpr bus::Source SOURCE{ src_get, src_sync };

void flash_wait()
{
    while (FMC_STAT0 & FMC_STAT0_BUSY) {
    }
}

} // namespace

extern "C" {

void xr_init(unsigned axes)
{
    s_axes = axes;
    board::init();
    bus::init();
    sig::init();
    cdc::init();
}

bool xr_bus_run(bool on)
{
    if (on == bus::running())
        return true;
    if (!on) {
        bus::stop();
        return true;
    }
    return bus::config(s_axes, PERIOD_US, BAUD) && bus::start();
}

bool xr_bus_running(void) { return bus::running(); }

bool xr_node(unsigned k, uint8_t *status, double *pos)
{
    const bus::Node nd = bus::node(k);
    *status = nd.status;
    *pos    = static_cast<double>(nd.pos) / xrbus::UNITS_PER_REV;
    return bus::running() && nd.seen && bus::cycle() - nd.last_ok < ALIVE_CYCLES;
}

void xr_poll(void)
{
    cdc::poll();
    pass::poll(); // второй порт USB — адаптер RS485, пока цикл стоит
    sig::poll();
    const uint32_t ms = board::millis();
    board::led(bus::ena() != 0 ? true : bus::running() ? (ms & 128u) != 0 : (ms & 512u) != 0);
}

uint32_t xr_millis(void) { return board::millis(); }
uint32_t xr_cycles(void) { return board::cycles(); }

int      xr_usb_getc(void) { return cdc::getc(cdc::CMD); }
unsigned xr_usb_tx_free(void) { return static_cast<unsigned>(cdc::tx_free(cdc::CMD)); }
void     xr_usb_write(const char *s, unsigned n) { cdc::write({ s, n }, cdc::CMD); }
bool     xr_usb_open(void) { return cdc::is_open(cdc::CMD); }

void xr_axes_enable(uint8_t mask)
{
    s_want = mask;
    if (bus::running())
        bus::set_ena(mask & xr_axes_present());
}

uint8_t xr_axes_present(void)
{
    uint8_t m = 0, st;
    double  p;
    for (unsigned k = 1; k <= s_axes; k++)
        if (xr_node(k, &st, &p))
            m |= static_cast<uint8_t>(1u << (k - 1));
    return m;
}

uint8_t xr_axes_fault(void)
{
    static uint8_t dropped = 0;
    dropped |= bus::take_dropped();
    dropped &= s_want; // выключили — авария узла больше не держит GRBL
    uint8_t m = dropped;
    uint8_t st;
    double  p;
    for (unsigned k = 1; k <= s_axes; k++)
        if (xr_node(k, &st, &p) && (st & xrbus::st::FAULT))
            m |= static_cast<uint8_t>(1u << (k - 1));
    return m;
}

void xr_set_source(const xr_source_t *src)
{
    s_src = src;
    bus::set_source(src != nullptr ? &SOURCE : nullptr);
}

bool xr_nvs_read(uint8_t *dst, unsigned n)
{
    if (n > NVS_SIZE)
        return false;
    std::memcpy(dst, reinterpret_cast<const void *>(NVS_ADDR), n);
    return true;
}

bool xr_nvs_write(const uint8_t *src, unsigned n)
{
    if (n > NVS_SIZE)
        return false;
    if (std::memcmp(src, reinterpret_cast<const void *>(NVS_ADDR), n) == 0)
        return true;
    const bool    run  = bus::running();
    const uint8_t want = s_want;
    if (run)
        bus::stop(); // сначала выключает узлы кадрами
    FMC_KEY0 = 0x45670123u;
    FMC_KEY0 = 0xCDEF89ABu;
    for (uint32_t a = NVS_ADDR; a < NVS_ADDR + NVS_SIZE; a += PAGE) {
        flash_wait();
        FMC_CTL0 |= FMC_CTL0_PER;
        FMC_ADDR0 = a;
        FMC_CTL0 |= FMC_CTL0_START;
        flash_wait();
        FMC_CTL0 &= ~FMC_CTL0_PER;
    }
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t w = 0xFFFF'FFFFu;
        std::memcpy(&w, src + i, n - i < 4 ? n - i : 4);
        FMC_CTL0 |= FMC_CTL0_PG;
        *reinterpret_cast<volatile uint32_t *>(NVS_ADDR + i) = w;
        flash_wait();
        FMC_CTL0 &= ~FMC_CTL0_PG;
    }
    FMC_CTL0 |= FMC_CTL0_LK;
    const bool ok = std::memcmp(src, reinterpret_cast<const void *>(NVS_ADDR), n) == 0;
    if (run) {
        bus::start();
        const uint32_t t0 = board::millis();
        while (board::millis() - t0 < 20) { // узлы снова отвечают — тогда включать
        }
        xr_axes_enable(want);
    }
    return ok;
}

void xr_reboot(void) { NVIC_SystemReset(); }

} // extern "C"
