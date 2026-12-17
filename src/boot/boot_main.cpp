// Загрузчик XR_SERVO_42D: первые 8 КБ flash. Обновляет прошивку по RS485 (протокол —
// src/core/boot_proto.hpp) и запускает её. Без прерываний: приём и передача опросом.
//
// Когда остаётся в себе, а не запускает прошивку:
//   • прошивка недействительна (не записана, обновление прервано);
//   • прошивка передала управление с MODE_STAY (команда Bootloader);
//   • после включения за HOLD_WINDOW_MS пришла команда загрузчику (HOLD) с нашим адресом —
//     путь восстановления, когда прошивка не отвечает: настройщик шлёт HOLD, пользователь
//     включает питание. Другие кадры в этом окне остаются без ответа.
// Пока загрузчик работает, мост в тормозе, выход аварии в «не готов», SWD включён.
#include "boot/loader.hpp"
#include "core/param_slot.hpp"
#include "core/params.hpp"
#include "hal/board.hpp"
#include <cstring>

namespace {

using namespace board;

// ------------------------------------------------------------------ flash

constexpr uint32_t ERR_FLAGS = FLASH_STS_PGERR | FLASH_STS_PVERR | FLASH_STS_WRPERR | FLASH_STS_EVERR;

bool flash_wait()
{
    __NOP(); __NOP(); __NOP(); __NOP(); // флаг занятости появляется не сразу
    for (uint32_t n = 4'000'000; (FLASH->STS & FLASH_STS_BUSY) && n; n--) {
    }
    const uint32_t s = FLASH->STS;
    FLASH->STS = s | ERR_FLAGS | FLASH_STS_EOP;
    return !(s & (FLASH_STS_BUSY | ERR_FLAGS));
}

// Писать можно только в область прошивки: себя и страницы данных загрузчик не трогает.
bool in_app(uint32_t addr) { return addr >= boot::APP_BASE && addr < boot::APP_END; }

void flash_unlock()
{
    if (FLASH->CTRL & FLASH_CTRL_LOCK) {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
    FLASH->STS |= ERR_FLAGS | FLASH_STS_EOP;
}

bool flash_erase(uint32_t addr)
{
    if (!in_app(addr) || (addr & (boot::PAGE - 1)))
        return false;
    flash_unlock();
    FLASH->CTRL |= FLASH_CTRL_PER;
    FLASH->ADD = addr;
    FLASH->CTRL |= FLASH_CTRL_START;
    bool ok = flash_wait();
    FLASH->CTRL &= ~static_cast<uint32_t>(FLASH_CTRL_PER);
    FLASH->CTRL |= FLASH_CTRL_LOCK;
    IWDG->KEY = 0xAAAA;
    const auto *p = reinterpret_cast<const uint32_t *>(addr);
    for (unsigned i = 0; ok && i < boot::PAGE / 4; i++)
        ok = p[i] == 0xFFFFFFFFu;
    return ok;
}

bool flash_program(uint32_t addr, uint32_t word)
{
    if (!in_app(addr) || (addr & 3u))
        return false;
    flash_unlock();
    FLASH->CTRL |= FLASH_CTRL_PG;
    *reinterpret_cast<volatile uint32_t *>(addr) = word;
    const bool ok = flash_wait();
    FLASH->CTRL &= ~static_cast<uint32_t>(FLASH_CTRL_PG);
    FLASH->CTRL |= FLASH_CTRL_LOCK;
    return ok;
}

uint32_t flash_read(uint32_t addr) { return *reinterpret_cast<const volatile uint32_t *>(addr); }

void wdt_kick() { IWDG->KEY = 0xAAAA; } // если прошивка его запустила

constexpr boot::Flash FLASH_OPS{ flash_erase, flash_program, flash_read, wdt_kick };

// ------------------------------------------------------------------ время

// Системный таймер без прерывания: миллисекунды считаются по флагу перехода через ноль.
// Во время стирания страницы (до 20 мс) теряется не больше нескольких: точность здесь не нужна.
uint32_t g_ms;
uint32_t millis()
{
    if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)
        g_ms++;
    return g_ms;
}

// ------------------------------------------------------------------ RS485

constexpr uint16_t RX_ERRORS = USART_STS_PEF | USART_STS_FEF | USART_STS_NEF | USART_STS_OREF;

std::array<uint8_t, 256> g_rx;
std::array<uint8_t, 260> g_tx;
unsigned g_rx_len;
bool     g_rx_bad;
uint32_t g_rx_ms;  // время последнего байта
uint32_t g_gap_ms; // пауза перед ответом

void rs485_init(uint32_t baud, unsigned parity)
{
    RCC->APB2PCLKEN |= RCC_APB2PCLKEN_USART1EN;
    pin_mode(GPIOA, PA_TX, Pin::alt, 4);
    pin_mode(GPIOA, PA_RX, Pin::alt, 4, Pull::up);
    g_gap_ms = (38500u + baud - 1) / baud + 1;
    USART1->CTRL1 = 0;
    USART1->CTRL2 = 0;
    USART1->CTRL3 = 0;
    USART1->BRCF  = static_cast<uint16_t>((PCLK2_HZ + baud / 2) / baud);
    uint16_t cr   = USART_CTRL1_RXEN | USART_CTRL1_TXEN;
    if (parity)
        cr |= USART_CTRL1_WL | USART_CTRL1_PCEN | (parity == 2 ? USART_CTRL1_PSEL : 0);
    USART1->CTRL1 = cr;
    USART1->CTRL1 = cr | USART_CTRL1_UEN;
}

// Длина законченного кадра (конец — по паузе на линии), 0 — кадра ещё нет.
unsigned uart_poll()
{
    const uint32_t sts = USART1->STS;
    if (!(sts & (USART_STS_RXDNE | USART_STS_IDLEF | RX_ERRORS)))
        return 0;
    const auto d = static_cast<uint8_t>(USART1->DAT); // сбрасывает флаги приёма и паузы
    if (sts & (USART_STS_RXDNE | RX_ERRORS)) {
        if ((sts & RX_ERRORS) || g_rx_len >= g_rx.size())
            g_rx_bad = true;
        else
            g_rx[g_rx_len++] = d;
        g_rx_ms = millis();
    }
    if (!(sts & USART_STS_IDLEF))
        return 0;
    const unsigned n = g_rx_bad ? 0 : g_rx_len;
    g_rx_len         = 0;
    g_rx_bad         = false;
    return n;
}

void uart_send(unsigned n)
{
    while (millis() - g_rx_ms < g_gap_ms) {
    }
    pin_set(GPIOD, PD_RS485_DE);
    USART1->STS = static_cast<uint16_t>(~USART_STS_TXC);
    for (unsigned i = 0; i < n; i++) {
        while (!(USART1->STS & USART_STS_TXDE)) {
        }
        USART1->DAT = g_tx[i];
    }
    while (!(USART1->STS & USART_STS_TXC)) {
    }
    pin_clr(GPIOD, PD_RS485_DE);
    (void)USART1->STS; // эхо собственной передачи приёмник не слышал (DE выключает его), но флаги — сбросить
    (void)USART1->DAT;
}

// ------------------------------------------------------------------ запуск прошивки

[[noreturn]] void start_app()
{
    RCC->APB2PRST |= RCC_APB2PRST_USART1RST;
    RCC->APB2PRST &= ~static_cast<uint32_t>(RCC_APB2PRST_USART1RST);
    RCC->APB2PCLKEN &= ~static_cast<uint32_t>(RCC_APB2PCLKEN_USART1EN);
    SysTick->CTRL = 0;
    SCB->ICSR     = SCB_ICSR_PENDSTCLR_Msk;
    clock_deinit();
    pin_clr(GPIOD, PD_LED);

    const uint32_t sp = flash_read(boot::APP_BASE), pc = flash_read(boot::APP_BASE + 4);
    SCB->VTOR = boot::APP_BASE;
    __DSB();
    __ISB();
    asm volatile("msr msp, %0\n\tbx %1" : : "r"(sp), "r"(pc) : "memory");
    __builtin_unreachable();
}

// Адрес и скорость: от прошивки (переход из неё) либо из сохранённых параметров.
struct Link {
    uint8_t  addr   = static_cast<uint8_t>(G_PARAM_DESC[P_MB_ADDR].def);
    uint8_t  parity = static_cast<uint8_t>(G_PARAM_DESC[P_MB_PARITY].def);
    uint32_t baud   = params::BAUD_TABLE[G_PARAM_DESC[P_MB_BAUD].def];
};

Link saved_link()
{
    constexpr uint32_t DATA = boot::APP_END;
    auto page = [](unsigned n) {
        return std::span<const uint8_t>(reinterpret_cast<const uint8_t *>(DATA + n * boot::PAGE), boot::PAGE);
    };
    // Номера страниц — storage::PAGE_PARAM_A и PAGE_PARAM_B (2 и 3).
    // Умолчания — постоянными: таблица параметров целиком в загрузчик не нужна.
    auto get = [&](unsigned id, uint16_t def) { return storage::saved_param(page(2), page(3), id, def); };
    constexpr uint16_t DEF_ADDR = G_PARAM_DESC[P_MB_ADDR].def, DEF_BAUD = G_PARAM_DESC[P_MB_BAUD].def,
                       DEF_PARITY = G_PARAM_DESC[P_MB_PARITY].def;
    Link l;
    const uint16_t a = get(P_MB_ADDR, DEF_ADDR), b = get(P_MB_BAUD, DEF_BAUD), p = get(P_MB_PARITY, DEF_PARITY);
    if (a >= 1 && a <= 247)
        l.addr = static_cast<uint8_t>(a);
    if (b < params::BAUD_TABLE.size())
        l.baud = params::BAUD_TABLE[b];
    if (p <= 2)
        l.parity = static_cast<uint8_t>(p);
    return l;
}

bool baud_ok(uint32_t b)
{
    for (uint32_t v : params::BAUD_TABLE)
        if (v == b)
            return true;
    return false;
}

} // namespace

int main()
{
    // Признаки сброса не трогаются — их читает и сбрасывает прошивка. Нет ни одного — значит,
    // сюда перешли из прошивки, и в ОЗУ лежит Handoff (прошивка при запуске заполняет всё ОЗУ,
    // так что слова записаны и читать их можно).
    constexpr uint32_t RESET_FLAGS = 0xFE800000u; // RCC_CTRLSTS: биты 23, 25…31
    const bool     from_app = (RCC->CTRLSTS & RESET_FLAGS) == 0;
    boot::Handoff  h{};
    if (from_app)
        std::memcpy(&h, reinterpret_cast<const void *>(boot::HANDOFF_ADDR), sizeof h);
    const bool handoff = from_app && h.magic == boot::HANDOFF_MAGIC && h.check == boot::handoff_check(h) &&
                         h.addr >= 1 && h.addr <= 247 && h.parity <= 2 && baud_ok(h.baud);
    std::memset(reinterpret_cast<void *>(boot::HANDOFF_ADDR), 0, sizeof h);

    static boot::Loader ld(FLASH_OPS);
    if (handoff && h.mode == boot::MODE_RUN && ld.app_valid())
        start_app(); // перезапуск прошивки без сброса

    clock_init();
    SysTick->LOAD = SYSCLK_HZ / 1000 - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    Link link = saved_link();
    if (handoff) {
        link.addr   = h.addr;
        link.baud   = h.baud;
        link.parity = h.parity;
    }
    rs485_init(link.baud, link.parity);

    bool stay = (handoff && h.mode == boot::MODE_STAY) || !ld.app_valid();
    ld.set_quiet(!stay);
    for (;;) {
        IWDG->KEY       = 0xAAAA; // если прошивка его запустила
        const uint32_t t = millis();
        pin_write(GPIOD, PD_LED, stay ? (t & 0x100) : (t & 0x40)); // мигание: часто — окно, редко — ждём обновления
        if (!stay && t >= boot::HOLD_WINDOW_MS)
            start_app();
        const unsigned n = uart_poll();
        if (!n)
            continue;
        const unsigned m = ld.handle(std::span<const uint8_t>(g_rx).first(n), g_tx, link.addr);
        if (ld.held() && !stay) {
            stay = true;
            ld.set_quiet(false);
        }
        if (m)
            uart_send(m);
        if (ld.run_requested())
            start_app();
    }
}

// ------------------------------------------------------------------ запуск после сброса

extern "C" {

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

// Отказ ядра: мост в тормоз и стоять.
void Default_Handler()
{
    __disable_irq();
    GPIOA->PBC = (1u << PA_A_POS) | (1u << PA_A_NEG);
    GPIOB->PBC = (1u << PB_B_POS) | (1u << PB_B_NEG);
    for (;;) {
    }
}

[[noreturn]] void Reset_Handler()
{
    // Выводы — как в прошивке (board::early_init): мост в тормоз, RS485 на приём, авария,
    // энкодер не выбран, экран в сбросе.
    RCC->APB2PCLKEN |= RCC_APB2PCLKEN_AFIOEN | RCC_APB2PCLKEN_IOPAEN | RCC_APB2PCLKEN_IOPBEN | RCC_APB2PCLKEN_IOPDEN;
    GPIOA->PBC = (1u << PA_A_POS) | (1u << PA_A_NEG);
    GPIOB->PBC = (1u << PB_B_POS) | (1u << PB_B_NEG);
    pin_mode(GPIOA, PA_A_POS, Pin::output);
    pin_mode(GPIOA, PA_A_NEG, Pin::output);
    pin_mode(GPIOB, PB_B_POS, Pin::output);
    pin_mode(GPIOB, PB_B_NEG, Pin::output);
    pin_clr(GPIOD, PD_RS485_DE);
    pin_mode(GPIOD, PD_RS485_DE, Pin::output);
    // Выход аварии отпущен (открытый сток, «1» даёт подтяжка R14): в сборке «шина» это общая
    // линия J3.3 — двухтактная «1» спорила бы с приводом, который держит её в «0».
    pin_set(GPIOA, PA_ALARM);
    pin_mode(GPIOA, PA_ALARM, Pin::output, AF_NONE, Pull::none, true);
    pin_set(GPIOB, PB_ENC_CS);
    pin_mode(GPIOB, PB_ENC_CS, Pin::output);
    pin_clr(GPIOA, PA_OLED_RST);
    pin_mode(GPIOA, PA_OLED_RST, Pin::output);
    pin_clr(GPIOD, PD_LED);
    pin_mode(GPIOD, PD_LED, Pin::output);

    const uint32_t *src = &_sidata;
    for (uint32_t *p = &_sdata; p < &_edata; p++)
        *p = *src++;
    for (uint32_t *p = &_sbss; p < &_ebss; p++)
        *p = 0;
    main();
    Default_Handler();
    for (;;) {
    }
}

using Handler = void (*)();
union Vector {
    Handler         fn;
    const uint32_t *sp;
};

// Прерывания загрузчик не включает: таблица — только исключения ядра.
[[gnu::section(".isr_vector"), gnu::used]] constinit const Vector g_vectors[16] = {
    { .sp = &_estack },        { .fn = Reset_Handler },   { .fn = Default_Handler }, { .fn = Default_Handler },
    { .fn = Default_Handler }, { .fn = Default_Handler }, { .fn = Default_Handler }, { .fn = nullptr },
    { .fn = nullptr },         { .fn = nullptr },         { .fn = nullptr },         { .fn = Default_Handler },
    { .fn = Default_Handler }, { .fn = nullptr },         { .fn = Default_Handler }, { .fn = Default_Handler },
};

} // extern "C"
