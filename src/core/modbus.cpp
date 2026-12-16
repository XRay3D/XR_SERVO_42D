#include "modbus.hpp"
#include "app.hpp"
#include "crc.hpp"
#include "hal/hal.hpp"
#include "params.hpp"
#include "regs.hpp"

namespace modbus {
namespace {

constexpr uint16_t be16(std::span<const uint8_t> p, unsigned off)
{
    return static_cast<uint16_t>(p[off] << 8 | p[off + 1]);
}

constexpr void put16(std::span<uint8_t> p, unsigned off, uint16_t v)
{
    p[off]     = static_cast<uint8_t>(v >> 8);
    p[off + 1] = static_cast<uint8_t>(v);
}

std::array<uint8_t, MAX_FRAME> s_rx, s_tx;
uint8_t s_addr = 0; // адрес фиксируется при старте (параметр действует после перезагрузки)

// Что можно записать широковещательно (адрес 0, без ответа — на все приводы шины сразу).
// Нельзя адрес: одна запись дала бы всем приводам один адрес. Из команд — только безопасные
// для всех сразу: стоп, сброс аварии, сохранение; калибровка, ходы, Tune, загрузчик,
// перезапуск и сброс параметров по одному приводу. Отвергнутое пропускается молча, как и
// любая широковещательная запись.
constexpr bool broadcast_ok(uint16_t reg, uint16_t v)
{
    if (reg == regs::H_PARAMS + P_MB_ADDR)
        return false;
    if (reg == regs::H_CMD)
        return v == app::cmd_stop || v == app::cmd_clear_fault || v == app::cmd_save;
    return true;
}

} // namespace

unsigned handle(std::span<const uint8_t> req, std::span<uint8_t, MAX_FRAME> resp, uint8_t own_addr)
{
    if (req.size() < 4 || req.size() > MAX_FRAME)
        return 0;
    const unsigned body = static_cast<unsigned>(req.size()) - 2;
    if (crc16_modbus(req.first(body)) != (req[body] | req[body + 1] << 8))
        return 0;
    const bool broadcast = req[0] == 0;
    if (!broadcast && req[0] != own_addr)
        return 0;

    const uint8_t fn  = req[1];
    regs::Err     err = regs::Err::ok;
    unsigned      len = 0; // длина ответа без CRC
    resp[0] = own_addr;
    resp[1] = fn;

    switch (fn) {
    case 0x03:
    case 0x04: {
        if (body != 6) {
            err = regs::Err::value;
            break;
        }
        const uint16_t addr = be16(req, 2), n = be16(req, 4);
        if (n < 1 || n > 125) {
            err = regs::Err::value;
            break;
        }
        for (unsigned k = 0; k < n && err == regs::Err::ok; k++) {
            uint16_t v = 0;
            const auto a = static_cast<uint16_t>(addr + k);
            err = fn == 0x03 ? regs::read_holding(a, v) : regs::read_input(a, v);
            put16(resp, 3 + 2 * k, v);
        }
        resp[2] = static_cast<uint8_t>(2 * n);
        len     = 3 + 2u * n;
        break;
    }
    case 0x06:
        if (body != 6) {
            err = regs::Err::value;
            break;
        }
        if (!broadcast || broadcast_ok(be16(req, 2), be16(req, 4)))
            err = regs::write_holding(be16(req, 2), be16(req, 4));
        std::copy_n(req.begin() + 2, 4, resp.begin() + 2); // ответ повторяет запрос
        len = 6;
        break;
    case 0x10: {
        if (body < 9) {
            err = regs::Err::value;
            break;
        }
        const uint16_t addr = be16(req, 2), n = be16(req, 4);
        if (n < 1 || n > 123 || req[6] != 2 * n || body != 7u + 2u * n) {
            err = regs::Err::value;
            break;
        }
        for (unsigned k = 0; k < n && err == regs::Err::ok; k++) {
            const auto     a = static_cast<uint16_t>(addr + k);
            const uint16_t v = be16(req, 7 + 2 * k);
            if (!broadcast || broadcast_ok(a, v))
                err = regs::write_holding(a, v);
        }
        std::copy_n(req.begin() + 2, 4, resp.begin() + 2);
        len = 6;
        break;
    }
    default:
        err = regs::Err::function;
        break;
    }

    if (broadcast)
        return 0;
    if (err != regs::Err::ok) {
        resp[1] = fn | 0x80;
        resp[2] = static_cast<uint8_t>(err);
        len     = 3;
    }
    const uint16_t crc = crc16_modbus(std::span<const uint8_t>(resp).first(len));
    resp[len]     = static_cast<uint8_t>(crc);
    resp[len + 1] = static_cast<uint8_t>(crc >> 8);
    return len + 2;
}

uint8_t address()
{
    if (s_addr == 0)
        s_addr = static_cast<uint8_t>(g_par[P_MB_ADDR]);
    return s_addr;
}

void poll()
{
    address();
    if (hal::uart_tx_busy())
        return;
    const unsigned n = hal::uart_rx_frame(s_rx);
    if (n == 0)
        return;
    const unsigned m = handle(std::span<const uint8_t>(s_rx).first(n), s_tx, s_addr);
    if (m)
        hal::uart_tx(std::span<const uint8_t>(s_tx).first(m));
}

} // namespace modbus
