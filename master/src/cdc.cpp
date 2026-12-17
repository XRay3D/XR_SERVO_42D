#include "cdc.hpp"
#include "board.hpp"
#include <array>
#include <cstdarg>

extern "C" {
#include "usb_cdc2.h"
#include "usbd_lld_int.h"
}

namespace cdc {

namespace {

usb_dev s_udev;

// Поля портов меняет прерывание USB — читать только так.
template <class T> T vol(const T &x) { return *static_cast<const volatile T *>(&x); }

struct PortState {
    std::array<uint8_t, 512>  rx{};
    volatile unsigned rx_head = 0, rx_tail = 0;
    std::array<uint8_t, 4096> tx{};
    unsigned tx_head = 0, tx_tail = 0; // только фон
    std::array<uint8_t, CDC_ACM_DATA_PACKET_SIZE> pkt{};
    bool rx_armed = false;
    bool eot      = false;
};
std::array<PortState, PORTS> s_port;

static_assert(PORTS == CDC2_PORTS);

void poll_port(unsigned k)
{
    PortState       &ps = s_port[k];
    usb_cdc_handler &h  = cdc2_port[k];
    if (!ps.rx_armed) {
        h.receive_length = 0;
        cdc2_receive(&s_udev, k);
        ps.rx_armed = true;
    } else if (vol(h.packet_receive)) {
        const uint32_t n = vol(h.receive_length);
        if (n < CDC_ACM_DATA_PACKET_SIZE)
            ps.eot = true;
        // Кольцо полно — пакет ждёт (ПК подождёт с подтверждением): не терять байты.
        const unsigned used = (ps.rx_head + ps.rx.size() - ps.rx_tail) % ps.rx.size();
        if (ps.rx.size() - 1 - used >= n) {
            for (uint32_t i = 0; i < n && i < USB_CDC_RX_LEN; i++) {
                ps.rx[ps.rx_head] = h.data[i];
                ps.rx_head        = (ps.rx_head + 1) % ps.rx.size();
            }
            h.receive_length = 0;
            cdc2_receive(&s_udev, k);
        }
    }
    if (vol(h.packet_sent) && ps.tx_head != ps.tx_tail) {
        unsigned n = 0;
        while (n < ps.pkt.size() && ps.tx_tail != ps.tx_head) {
            ps.pkt[n++] = ps.tx[ps.tx_tail];
            ps.tx_tail  = (ps.tx_tail + 1) % ps.tx.size();
        }
        cdc2_send(&s_udev, k, ps.pkt.data(), static_cast<uint16_t>(n));
    }
}

} // namespace

void init()
{
    // Подтяжка D+ на плате постоянная: после перезапуска моста (перепрошивка, сброс) ПК не видит
    // отключения и продолжает считать устройство настроенным. D+ (PA12) на 20 мс в ноль — для ПК
    // это отключение; затем опознание заново. Ток через подтяжку 1,5 кОм — 2,2 мА.
    GPIO_BC(GPIOA) = GPIO_PIN_12;
    gpio_init(GPIOA, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, GPIO_PIN_12);
    for (const uint32_t t0 = board::millis(); board::millis() - t0 < 20;) {
    }
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_2MHZ, GPIO_PIN_12);

    rcu_periph_clock_enable(RCU_USBD);
    usbd_init(&s_udev, &cdc2_desc, &cdc2_class);
    // Уход в сон по приостановке USB не нужен: мост ведёт шину и без ПК.
    s_udev.pm.suspend_enabled = 0;
    NVIC_SetPriority(USBD_LP_CAN0_RX0_IRQn, board::PRIO_USB);
    NVIC_EnableIRQ(USBD_LP_CAN0_RX0_IRQn);
    usbd_connect(&s_udev);
}

bool connected() { return vol(s_udev.cur_status) == USBD_CONFIGURED; }

void poll()
{
    if (!connected()) {
        for (auto &ps : s_port)
            ps.rx_armed = false;
        return;
    }
    for (unsigned k = 0; k < PORTS; k++)
        poll_port(k);
}

bool is_open(Port p) { return connected() && vol(cdc2_dtr[p]) != 0; }

uint32_t line_baud(Port p) { return connected() ? vol(cdc2_port[p].line_coding.dwDTERate) : 0; }

uint8_t line_parity(Port p) { return connected() ? vol(cdc2_port[p].line_coding.bParityType) : 0; }

bool take_eot(Port p)
{
    const bool e = s_port[p].eot;
    s_port[p].eot = false;
    return e;
}

int getc(Port p)
{
    PortState &ps = s_port[p];
    if (ps.rx_tail == ps.rx_head)
        return -1;
    const int c = ps.rx[ps.rx_tail];
    ps.rx_tail  = (ps.rx_tail + 1) % ps.rx.size();
    return c;
}

size_t tx_free(Port p)
{
    const PortState &ps = s_port[p];
    return (ps.tx_tail + ps.tx.size() - ps.tx_head - 1) % ps.tx.size();
}

void write(std::string_view s, Port p)
{
    PortState &ps = s_port[p];
    if (s.size() > tx_free(p))
        return; // строку целиком или никак: обрывки строк хуже потерянной строки
    for (char c : s) {
        ps.tx[ps.tx_head] = static_cast<uint8_t>(c);
        ps.tx_head        = (ps.tx_head + 1) % ps.tx.size();
    }
}

namespace {

int vformat(char *buf, size_t size, const char *fmt, va_list ap)
{
    size_t n = 0;
    const auto put = [&](char c) {
        if (n + 1 < size)
            buf[n] = c;
        n++;
    };
    for (; *fmt != '\0'; fmt++) {
        if (*fmt != '%') {
            put(*fmt);
            continue;
        }
        fmt++;
        const char pad = *fmt == '0' ? '0' : ' ';
        unsigned   width = 0;
        while (*fmt >= '0' && *fmt <= '9')
            width = width * 10 + static_cast<unsigned>(*fmt++ - '0');
        const bool is_long = *fmt == 'l';
        if (is_long)
            fmt++;
        char        tmp[12];
        unsigned    len = 0;
        const char *str = tmp;
        bool        neg = false;
        switch (*fmt) {
        case 'd':
        case 'u':
        case 'x':
        case 'X': {
            unsigned long v;
            if (*fmt == 'd') {
                const long sv = is_long ? va_arg(ap, long) : va_arg(ap, int);
                neg           = sv < 0;
                v             = neg ? 0ul - static_cast<unsigned long>(sv) : static_cast<unsigned long>(sv);
            } else {
                v = is_long ? va_arg(ap, unsigned long) : va_arg(ap, unsigned);
            }
            const unsigned base   = (*fmt == 'x' || *fmt == 'X') ? 16 : 10;
            const char    *digits = *fmt == 'x' ? "0123456789abcdef" : "0123456789ABCDEF";
            char           rev[12];
            unsigned       k = 0;
            do {
                rev[k++] = digits[v % base];
                v /= base;
            } while (v != 0);
            if (neg)
                tmp[len++] = '-';
            while (k > 0)
                tmp[len++] = rev[--k];
            break;
        }
        case 's':
            str = va_arg(ap, const char *);
            while (str[len] != '\0')
                len++;
            break;
        case 'c':
            tmp[len++] = static_cast<char>(va_arg(ap, int));
            break;
        case '%':
            tmp[len++] = '%';
            break;
        default:
            return -1;
        }
        // Нули — после знака.
        unsigned from = 0;
        if (pad == '0' && neg) {
            put('-');
            from = 1;
        }
        for (unsigned w = len; w < width; w++)
            put(pad);
        for (unsigned k = from; k < len; k++)
            put(str[k]);
    }
    if (size > 0)
        buf[n < size ? n : size - 1] = '\0';
    return static_cast<int>(n);
}

} // namespace

int format(char *buf, size_t size, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int n = vformat(buf, size, fmt, ap);
    va_end(ap);
    return n;
}

void printf(const char *fmt, ...)
{
    char    buf[256];
    va_list ap;
    va_start(ap, fmt);
    const int n = vformat(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0)
        write({ buf, static_cast<size_t>(n < static_cast<int>(sizeof buf) ? n : static_cast<int>(sizeof buf) - 1) });
}

} // namespace cdc

extern "C" void USBD_LP_CAN0_RX0_IRQHandler() { usbd_isr(); }
