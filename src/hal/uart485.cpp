// RS485: USART1 (PA9, PA10), направление — PD15 (DE и /RE микросхемы соединены).
// Приём — прерывание на байт, конец кадра — по паузе на линии. Передача — из прерывания,
// линия отпускается по окончании последнего стоп-бита.
#include "board.hpp"
#include "hal.hpp"
#include <algorithm>
#include <array>
#include <cstring>

namespace board {

namespace {

constexpr uint16_t RX_ERRORS = USART_STS_PEF | USART_STS_FEF | USART_STS_NEF | USART_STS_OREF;
constexpr unsigned MIN_FRAME = 4; // адрес, функция, CRC16

std::array<uint8_t, 256> s_rx;
volatile uint16_t        s_rx_len;   // принято байт текущего кадра
volatile uint16_t        s_rx_ready; // длина законченного кадра, 0 — кадра нет
volatile bool            s_rx_bad;   // в кадре была ошибка приёма или он не поместился
volatile uint32_t        s_rx_ms;    // время последнего принятого байта

const uint8_t    *s_tx_ptr;
volatile uint16_t s_tx_left;
volatile bool     s_tx_active;  // от uart_tx() до освобождения линии
bool              s_tx_pending; // ждём паузу перед ответом
uint32_t          s_gap_ms = 2;
uint32_t          s_baud;
unsigned          s_parity;

void tx_start()
{
    NVIC_DisableIRQ(USART1_IRQn);
    s_rx_len   = 0;
    s_rx_ready = 0;
    s_rx_bad = false;
    pin_set(GPIOD, PD_RS485_DE);
    USART1->STS = static_cast<uint16_t>(~USART_STS_TXC);
    USART1->CTRL1 |= USART_CTRL1_TXDEIEN;
    NVIC_EnableIRQ(USART1_IRQn);
}

} // namespace

void uart_init(uint32_t baud, unsigned parity)
{
    s_baud   = baud;
    s_parity = parity;
    RCC->APB2PCLKEN |= RCC_APB2PCLKEN_USART1EN;
    pin_mode(GPIOA, PA_TX, Pin::alt, 4);
    pin_mode(GPIOA, PA_RX, Pin::alt, 4, Pull::up); // при передаче приёмник микросхемы выключен

    // Пауза 3,5 символа по 11 бит перед ответом; + 1 мс на дискретность счёта времени.
    s_gap_ms = (38500u + baud - 1) / baud + 1;

    USART1->CTRL1 = 0;
    USART1->CTRL2 = 0; // один стоп-бит
    USART1->CTRL3 = 0;
    USART1->BRCF  = static_cast<uint16_t>((PCLK2_HZ + baud / 2) / baud);
    uint16_t cr   = USART_CTRL1_RXEN | USART_CTRL1_TXEN | USART_CTRL1_RXDNEIEN | USART_CTRL1_IDLEIEN;
    if (parity) // бит чётности — девятый бит слова
        cr |= USART_CTRL1_WL | USART_CTRL1_PCEN | (parity == 2 ? USART_CTRL1_PSEL : 0);
    USART1->CTRL1 = cr;
    USART1->CTRL1 = cr | USART_CTRL1_UEN;

    NVIC_SetPriority(USART1_IRQn, PRIO_UART);
    NVIC_EnableIRQ(USART1_IRQn);
}

uint32_t uart_baud() { return s_baud; }
unsigned uart_parity() { return s_parity; }

} // namespace board

extern "C" void USART1_IRQHandler()
{
    using namespace board;
    const uint32_t sts = USART1->STS;
    const uint32_t cr  = USART1->CTRL1;

    if (sts & (USART_STS_RXDNE | USART_STS_IDLEF | RX_ERRORS)) {
        // Чтение данных после чтения состояния сбрасывает флаги приёма, ошибок и паузы.
        const auto d = static_cast<uint8_t>(USART1->DAT);
        if ((sts & (USART_STS_RXDNE | RX_ERRORS)) && !s_tx_active) {
            // Кадр, который фон ещё не забрал (он опрашивает раз в 1 мс), байт после него не
            // портит: мастер, отпуская передатчик, роняет линию в «0» на несколько микросекунд
            // (мост XRbus — через 12 бит после запроса), и этот провал читается как байт. Без
            // этого через мост проходил один запрос из десяти. Короткий мусор (меньше самого
            // короткого кадра Modbus) новый кадр вытесняет.
            if (s_rx_ready < MIN_FRAME) {
                if (s_rx_ready) {
                    s_rx_ready = 0;
                    s_rx_len   = 0;
                    s_rx_bad   = false;
                }
                const unsigned n = s_rx_len;
                if ((sts & RX_ERRORS) || n >= s_rx.size()) {
                    s_rx_bad = true;
                } else {
                    s_rx[n]  = d;
                    s_rx_len = static_cast<uint16_t>(n + 1);
                }
            }
            s_rx_ms = hal::millis();
        }
        if (sts & USART_STS_IDLEF) {
            if (s_rx_bad) {
                s_rx_len = 0;
                s_rx_bad = false;
            } else {
                s_rx_ready = s_rx_len;
            }
        }
    }

    if ((cr & USART_CTRL1_TXDEIEN) && (sts & USART_STS_TXDE)) {
        if (s_tx_left) {
            USART1->DAT = *s_tx_ptr++;
            s_tx_left   = s_tx_left - 1;
        }
        if (!s_tx_left) // последний байт в сдвиговом регистре: ждём его конца
            USART1->CTRL1 = static_cast<uint16_t>((cr & ~USART_CTRL1_TXDEIEN) | USART_CTRL1_TXCIEN);
    } else if ((cr & USART_CTRL1_TXCIEN) && (sts & USART_STS_TXC)) {
        pin_clr(GPIOD, PD_RS485_DE);
        USART1->CTRL1 = static_cast<uint16_t>(cr & ~USART_CTRL1_TXCIEN);
        s_tx_active   = false;
    }
}

namespace hal {

uint32_t bus_isr_max(unsigned &kind)
{
    kind = 0;
    return 0;
}

unsigned uart_rx_frame(std::span<uint8_t> buf)
{
    using namespace board;
    if (!s_rx_ready)
        return 0;
    NVIC_DisableIRQ(USART1_IRQn);
    const unsigned n = std::min<unsigned>(s_rx_ready, static_cast<unsigned>(buf.size()));
    std::memcpy(buf.data(), s_rx.data(), n);
    s_rx_ready = 0;
    s_rx_len   = 0;
    NVIC_EnableIRQ(USART1_IRQn);
    return n;
}

void uart_tx(std::span<const uint8_t> buf)
{
    using namespace board;
    if (buf.empty() || s_tx_active)
        return;
    s_tx_ptr     = buf.data();
    s_tx_left    = static_cast<uint16_t>(buf.size());
    s_tx_active  = true;
    s_tx_pending = true;
    // Передатчик — сразу, за всю паузу до ответа (не меньше 2 мс): отпущенная линия с
    // терминатором держится смещением на грани порога приёмников (120 Ом против 680 Ом — около
    // 0,3 В), и мастер, не увидев перед старт-битом твёрдой «1», терял начало ответа (2 % ответов
    // через мост XRbus, 22.12.2026). Мастер к этому времени запрос закончил: кадр закрыт паузой.
    pin_set(GPIOD, PD_RS485_DE);
}

bool uart_tx_busy()
{
    using namespace board;
    if (s_tx_pending && millis() - s_rx_ms >= s_gap_ms) {
        s_tx_pending = false;
        tx_start();
    }
    return s_tx_active;
}

} // namespace hal
