#include "cdc.hpp"
#include "board.hpp"
#include <array>
#include <cstdarg>

extern "C" {
#include "cdc_acm_core.h"
#include "usbd_lld_int.h"
}

namespace cdc {

namespace {

usb_dev s_udev;

// Поля обработчика класса меняет прерывание USB — читать только так.
template <class T> T vol(const T &x) { return *static_cast<const volatile T *>(&x); }

std::array<uint8_t, 256>  s_rx{};
volatile unsigned s_rx_head = 0, s_rx_tail = 0;
std::array<uint8_t, 4096> s_tx{};
unsigned s_tx_head = 0, s_tx_tail = 0; // только фон
std::array<uint8_t, CDC_ACM_DATA_PACKET_SIZE> s_pkt{};
bool s_rx_armed = false;

usb_cdc_handler *handler() { return static_cast<usb_cdc_handler *>(s_udev.class_data[CDC_COM_INTERFACE]); }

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
    usbd_init(&s_udev, &cdc_desc, &cdc_class);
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
        s_rx_armed = false;
        return;
    }
    usb_cdc_handler *const h = handler();
    if (h == nullptr)
        return;
    if (!s_rx_armed) {
        h->receive_length = 0;
        cdc_acm_data_receive(&s_udev);
        s_rx_armed = true;
    } else if (vol(h->packet_receive)) {
        // Флажок ставит и запрос SET_LINE_CODING (без данных): длина тогда нулевая.
        const uint32_t n = vol(h->receive_length);
        for (uint32_t k = 0; k < n && k < USB_CDC_RX_LEN; k++) {
            const unsigned next = (s_rx_head + 1) % s_rx.size();
            if (next == s_rx_tail)
                break;
            s_rx[s_rx_head] = h->data[k];
            s_rx_head       = next;
        }
        h->receive_length = 0;
        cdc_acm_data_receive(&s_udev);
    }
    if (vol(h->packet_sent) && s_tx_head != s_tx_tail) {
        unsigned n = 0;
        while (n < s_pkt.size() && s_tx_tail != s_tx_head) {
            s_pkt[n++] = s_tx[s_tx_tail];
            s_tx_tail  = (s_tx_tail + 1) % s_tx.size();
        }
        h->packet_sent = 0;
        usbd_ep_send(&s_udev, CDC_IN_EP, s_pkt.data(), static_cast<uint16_t>(n));
    }
}

int getc()
{
    if (s_rx_tail == s_rx_head)
        return -1;
    const int c = s_rx[s_rx_tail];
    s_rx_tail   = (s_rx_tail + 1) % s_rx.size();
    return c;
}

size_t tx_free() { return (s_tx_tail + s_tx.size() - s_tx_head - 1) % s_tx.size(); }

void write(std::string_view s)
{
    if (s.size() > tx_free())
        return; // строку целиком или никак: обрывки строк хуже потерянной строки
    for (char c : s) {
        s_tx[s_tx_head] = static_cast<uint8_t>(c);
        s_tx_head       = (s_tx_head + 1) % s_tx.size();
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
