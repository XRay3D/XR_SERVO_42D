#include "pass.hpp"
#include "board.hpp"
#include "bus.hpp"
#include "cdc.hpp"
#include <array>
#include <string_view>

namespace pass {

namespace {

using cdc::LINE;

// Запрос с ПК копится и уходит в линию одним куском: в паузе между пакетами USB (до миллисекунды)
// узел Modbus на 2 Мбит/с счёл бы кадр законченным. Конец запроса — короткий пакет USB, а у
// запроса длиной кратной 64 (нулевого пакета Linux не шлёт) — тишина TX_IDLE_US.
inline constexpr uint32_t TX_IDLE_US = 1000;
inline constexpr uint32_t CYC_PER_US = board::CPU_HZ / 1'000'000;

uint32_t s_lc_baud = 0;  // применённая настройка порта
uint8_t  s_lc_par  = 0;
std::array<uint8_t, 512> s_tx{};
unsigned s_tx_len = 0;
uint32_t s_tx_t   = 0;   // такты: последний байт с ПК
Stat     s_stat{};

// Скорость линии — из настройки порта; вне пределов (9600 … 2 Мбит/с) — скорость цикла.
void apply(uint32_t baud, uint8_t parity)
{
    s_lc_baud = baud;
    s_lc_par  = parity;
    if (!bus::raw_begin(baud, parity))
        bus::raw_begin(bus::baud(), 0);
    s_tx_len = 0;
}

} // namespace

Stat stat() { return s_stat; }

void poll()
{
    if (bus::running()) {
        // Линия занята циклом: запросы с порта — мимо (программа на ПК увидит «нет ответа»).
        for (int c; (c = cdc::getc(LINE)) >= 0;)
            s_stat.dropped++;
        (void)cdc::take_eot(LINE);
        s_tx_len = 0;
        return;
    }
    const uint32_t lb = cdc::line_baud(LINE);
    const uint8_t  lp = cdc::line_parity(LINE);
    if (!bus::raw_active() || lb != s_lc_baud || lp != s_lc_par)
        apply(lb, lp);

    // ПК → линия.
    for (int c; (c = cdc::getc(LINE)) >= 0;) {
        if (s_tx_len < s_tx.size())
            s_tx[s_tx_len++] = static_cast<uint8_t>(c);
        s_tx_t = board::cycles();
    }
    const bool eot = cdc::take_eot(LINE);
    if (s_tx_len != 0 && (eot || board::cycles() - s_tx_t > TX_IDLE_US * CYC_PER_US || s_tx_len == s_tx.size()) &&
        bus::raw_send(s_tx.data(), s_tx_len)) {
        s_stat.frames++;
        s_tx_len = 0;
    } else if (eot && s_tx_len != 0) {
        s_tx_t = board::cycles() - TX_IDLE_US * CYC_PER_US - 1; // передача ещё идёт — отправить сразу после неё
    }

    // Линия → ПК.
    std::array<char, 64> buf;
    size_t n = 0;
    const size_t room = cdc::tx_free(LINE);
    for (int c; n < buf.size() && n < room && (c = bus::raw_getc()) >= 0;)
        buf[n++] = static_cast<char>(c);
    if (n != 0) {
        s_stat.rx += n;
        cdc::write({ buf.data(), n }, LINE);
    }
}

} // namespace pass
