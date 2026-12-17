// Сборка «шина» (XR_BUS): RS485 — кадры XRbus (doc/xrbus.md) и Modbus RTU на одной линии, на
// скорости MB baud (рабочая для XRbus — 2 Мбит/с; ниже — для длинных линий и проверки адаптеров). Заменяет uart485.cpp (приём по байту не успевает на 2 Мбит/с под быстрым контуром) и
// stepdir.cpp (STEP/DIR в этой сборке нет).
//
// Приём — DMA по кругу, прерываний на байт нет. Начало каждого кадра засекает EXTI10 на выводе
// RX (PA10): спад старт-бита первого байта, время — TIM5 (32 МГц, 16 бит, до 32 бит его
// расширяет быстрый контур). Это единственный обработчик выше быстрого контура (около 1 мкс):
// остальное ведёт сравнение TIM5 канала 1 с прерыванием ниже контура (опоздать ему можно на
// период контура — моменты, где нужна точность, отрабатывает аппаратура):
//   +2 байта         — заголовок: SYNC → кадр XRbus, иначе — Modbus (его конец ловит IDLE).
//                      Для кадра XRbus с окном этого узла взводится ответ: каналы 2–4 TIM5
//                      по сравнению запускают DMA — поднять DE (PD15), разрешить USART1 запрос
//                      передачи (готовый ответ уже стоит в канале DMA передачи), снять DE;
//   конец кадра      — разбор (CRC, задание, ящик) и сборка ответа к следующему кадру;
//   конец ответа     — сравнение снова выключено;
//   конец цикла      — EXTI снова взводится (ответы других узлов его не должны будить).
// Повторы обработчиков выше контура доводили его до аварии overrun (16.12.2026): разбор с CRC —
// до 16 мкс, а ответ из прерывания — с точностью до микросекунды только на высшем приоритете.
#include "board.hpp"
#include "core/ctl.hpp"
#include "core/xrbus.hpp"
#include "hal.hpp"
#include <algorithm>
#include <array>
#include <cstring>

namespace board {

namespace {

constexpr uint32_t TICK_US    = xrbus::TICK_HZ / 1'000'000;
// DE поднимается раньше старта передачи не меньше чем на 2 бита: неуправляемая линия у мастера
// без fail-safe (ADM485) читается как «0», и короткий покой перед стартовым битом он не видит —
// сбивался на первом байте ответа (17.12.2026, 115200: DE за 1 мкс давал 1,3 % потерь).
constexpr uint32_t DE_LEAD_MIN = 1 * TICK_US;
// Проверки — с запасом в полбайта после расчётного конца байта: DMA считает байт только после
// стоп-бита. Если байты всё же запаздывают — повтор через полбайта, не больше RETRY_MAX раз.
// (Повторы через 1 мкс по 20 раз шли почти всегда и пачкой прерываний над быстрым контуром
// доводили его до аварии overrun — 16.12.2026.)
constexpr unsigned RETRY_MAX  = 4;
// Последнее сравнение ответа — не дальше этого от момента взвода: TIM5 16-битный (65536 тиков,
// 2 мс), дальше совпадение сработало бы на обороте раньше.
constexpr uint32_t ARM_MAX = 60000;
// Взвод не позже этого до подъёма DE.
constexpr uint32_t ARM_MIN = 2 * TICK_US;
// Ожидание длиннее — по частям (сравнение 16-битное).
constexpr uint32_t WAIT_MAX = 50000;
constexpr uint32_t PRIO_EXTI = 0; // засечка начала кадра
constexpr uint32_t PRIO_BUS  = 2; // расписание, разбор, Modbus — ниже быстрого контура

constexpr uint32_t DMA_TX_CFG = DMA_CHCFG1_DIR | DMA_CHCFG1_MINC | DMA_CHCFG1_PRIOLVL_0;
// Каналы DMA по сравнению TIM5: одно слово из памяти в регистр, по кругу.
constexpr uint32_t DMA_TRIG_CFG = DMA_CHCFG1_DIR | DMA_CHCFG1_CIRC | DMA_CHCFG1_PRIOLVL_1 |
                                  DMA_CHCFG1_MSIZE_1 | DMA_CHCFG1_PSIZE_1;
constexpr uint32_t DMA_TRIG16_CFG = DMA_CHCFG1_DIR | DMA_CHCFG1_CIRC | DMA_CHCFG1_PRIOLVL_1 |
                                    DMA_CHCFG1_MSIZE_0 | DMA_CHCFG1_PSIZE_0;
constexpr uint16_t CTRL3_RX = USART_CTRL3_DMARXEN;
constexpr uint16_t CTRL3_TX = USART_CTRL3_DMARXEN | USART_CTRL3_DMATXEN;
constexpr uint16_t TRIG_DEN = TIM_DINTEN_CC2DEN | TIM_DINTEN_CC3DEN | TIM_DINTEN_CC4DEN;
// Источники для каналов DMA по сравнению.
constinit uint32_t       s_de_bit   = 1u << PD_RS485_DE;
constinit uint16_t       s_ctrl3_tx = CTRL3_TX;

uint32_t s_baud    = xrbus::BAUD;
uint32_t s_de_lead = DE_LEAD_MIN; // подъём DE до старта ответа, тики TIM5 (uart_init)
uint32_t s_tick_byte = 160; // тиков TIM5 на байт линии (10 бит)

constexpr unsigned RX_SIZE = 256; // кольцо DMA; кадр Modbus не длиннее
std::array<uint8_t, RX_SIZE> s_rx;
std::array<uint8_t, xrbus::MAX_FRAME> s_frame; // кадр XRbus подряд

// Кадр Modbus для фона.
std::array<uint8_t, RX_SIZE> s_mb;
volatile uint16_t            s_mb_len;

enum class Phase : uint8_t { idle, start, header, body, arm, reply_done, cycle_end, modbus, tx_modbus };
volatile Phase s_phase = Phase::idle;
uint16_t       s_start;   // индекс начала кадра в кольце
uint32_t       s_t0;      // время начала кадра
uint16_t       s_t0_cnt;  // TIM5 в начале кадра (засечка EXTI)
uint32_t       s_wake;    // время, назначенное сравнению канала 1
unsigned       s_len, s_n, s_retry;
bool           s_reply_ok; // окно ответа есть
bool           s_armed;    // ответ взведён
uint32_t       s_reply_at;
const uint8_t *s_reply_ptr;
volatile uint32_t s_ext;  // время узла, 32 бита; младшие 16 — TIM5 на момент записи

// Передача Modbus.
const uint8_t *s_tx_ptr;
uint16_t       s_tx_len;
volatile bool  s_tx_pending, s_tx_active;
volatile uint32_t s_rx_ms;
volatile uint32_t s_frame_ms;   // начало кадра, мс (для тайм-аута фазы)
volatile bool     s_idle_early; // тишина на линии пришла раньше разбора заголовка

// Замер обработчиков: самый долгий с прошлого чтения (такты ядра по SysTick) и какой.
volatile uint32_t s_isr_max;
volatile uint8_t  s_isr_kind;
struct IsrTimer {
    uint32_t t0 = SysTick->VAL;
    uint8_t  kind;
    explicit IsrTimer(uint8_t k) : kind(k) {}
    ~IsrTimer()
    {
        int32_t c = static_cast<int32_t>(t0 - SysTick->VAL);
        if (c < 0)
            c += static_cast<int32_t>(SYSCLK_HZ / 1000);
        if (static_cast<uint32_t>(c) > s_isr_max) {
            s_isr_max  = static_cast<uint32_t>(c);
            s_isr_kind = kind;
        }
    }
};

inline uint16_t widx() { return static_cast<uint16_t>((RX_SIZE - DMA_CH1->TXNUM) % RX_SIZE); }
inline unsigned avail() { return static_cast<uint16_t>(widx() - s_start) % RX_SIZE; }
inline uint8_t  at(unsigned k) { return s_rx[(s_start + k) % RX_SIZE]; }

inline uint32_t now32()
{
    const uint32_t e = s_ext;
    return e + static_cast<uint16_t>(static_cast<uint16_t>(TIM5->CNT) - static_cast<uint16_t>(e));
}

void arm_exti();

// Кадр Modbus — фону.
void modbus_frame()
{
    // Короче 4 байт (адрес, функция, CRC) — не Modbus: провал линии, когда соседний узел отпускает
    // передатчик. Такой обрывок, ожидая фона, отбрасывал бы следующий настоящий запрос.
    const unsigned n = avail();
    if (!s_mb_len && n >= 4) {
        for (unsigned k = 0; k < n; k++)
            s_mb[k] = at(k);
        s_mb_len = static_cast<uint16_t>(n);
    }
    s_rx_ms = hal::millis();
    arm_exti();
}

void arm_exti()
{
    EXTI->PEND = 1u << PA_RX;
    s_start    = widx();
    s_phase    = Phase::idle;
    EXTI->IMASK |= 1u << PA_RX;
}

void schedule(uint32_t t)
{
    s_wake           = t;
    const uint32_t d = t - now32();
    TIM5->CCDAT1 = static_cast<uint16_t>(static_cast<int32_t>(d) > static_cast<int32_t>(WAIT_MAX) ? now32() + WAIT_MAX : t);
    TIM5->STS    = ~TIM_STS_CC1ITF;
    TIM5->DINTEN |= TIM_DINTEN_CC1IEN;
    if (static_cast<int32_t>(t - now32()) < 4) // уже прошло или вот-вот: не ждать оборота счётчика
        NVIC_SetPendingIRQ(TIM5_IRQn);
}

uint32_t reply_end() { return s_reply_at + xrbus::REPLY_LEN * s_tick_byte + s_tick_byte / 10 + TICK_US / 4; }

void disarm_reply();

// Взвести ответ: в своё окно его отправит DMA по сравнению TIM5. false — рано (последнее
// сравнение дальше оборота таймера); если уже поздно, s_reply_ok сбрасывается.
// Без запрета прерываний (он задерживал бы вход в быстрый контур): если контур вклинился и
// подъём DE прошёл до взвода — ответ в этом цикле пропускается.
bool arm_reply()
{
    const uint32_t now = now32();
    if (static_cast<int32_t>(s_reply_at - s_de_lead - now) < static_cast<int32_t>(ARM_MIN)) {
        s_reply_ok = false;
        return false;
    }
    if (reply_end() - now > ARM_MAX)
        return false;
    DMA_CH2->CHCFG = DMA_TX_CFG;
    DMA_CH2->MADDR = reinterpret_cast<uint32_t>(s_reply_ptr);
    DMA_CH2->TXNUM = xrbus::REPLY_LEN;
    DMA_CH2->CHCFG = DMA_TX_CFG | DMA_CHCFG1_CHEN; // запроса ещё нет: DMATXEN выключен
    TIM5->CCDAT2 = static_cast<uint16_t>(s_reply_at - s_de_lead);
    TIM5->CCDAT3 = static_cast<uint16_t>(s_reply_at);
    TIM5->CCDAT4 = static_cast<uint16_t>(reply_end());
    TIM5->STS    = ~(TIM_STS_CC2ITF | TIM_STS_CC3ITF | TIM_STS_CC4ITF);
    TIM5->DINTEN |= TRIG_DEN;
    if (static_cast<int32_t>(s_reply_at - s_de_lead - now32()) <= 0 && !(GPIOD->POD & s_de_bit)) {
        disarm_reply(); // подъём DE прошёл до взвода
        s_reply_ok = false;
        return false;
    }
    return true;
}

void disarm_reply()
{
    TIM5->DINTEN &= static_cast<uint16_t>(~TRIG_DEN);
    USART1->CTRL3  = CTRL3_RX;
    DMA_CH2->CHCFG = DMA_TX_CFG;
    pin_clr(GPIOD, PD_RS485_DE);
    s_armed = false;
}

void tx_start(const uint8_t *p, unsigned n)
{
    pin_set(GPIOD, PD_RS485_DE);
    DMA_CH2->CHCFG = DMA_TX_CFG;
    DMA_CH2->MADDR = reinterpret_cast<uint32_t>(p);
    DMA_CH2->TXNUM = n;
    USART1->STS    = static_cast<uint16_t>(~USART_STS_TXC);
    DMA_CH2->CHCFG = DMA_TX_CFG | DMA_CHCFG1_CHEN;
    USART1->CTRL3  = CTRL3_TX;
    s_tx_active    = true;
    USART1->CTRL1 |= USART_CTRL1_TXCIEN;
}

void trig_init(DMA_ChannelType *ch, unsigned sel, uint32_t cfg, const void *src, volatile void *dst)
{
    ch->CHCFG = 0;
    ch->PADDR = reinterpret_cast<uint32_t>(dst);
    ch->MADDR = reinterpret_cast<uint32_t>(src);
    ch->TXNUM = 1;
    ch->CHSEL = sel;
    ch->CHCFG = cfg | DMA_CHCFG1_CHEN;
}

} // namespace

// Быстрый контур: время узла, 32 бита.
uint32_t bus_time_update()
{
    const uint32_t e = s_ext;
    const uint32_t t = e + static_cast<uint16_t>(static_cast<uint16_t>(TIM5->CNT) - static_cast<uint16_t>(e));
    s_ext            = t;
    return t;
}

void uart_init(uint32_t baud, unsigned)
{
    s_baud    = baud;
    s_tick_byte = xrbus::TICK_HZ / (baud / 10);
    s_de_lead   = std::max(DE_LEAD_MIN, s_tick_byte / 5); // 2 бита
    RCC->AHBPCLKEN |= RCC_AHBPCLKEN_DMAEN;
    RCC->APB2PCLKEN |= RCC_APB2PCLKEN_USART1EN;
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_TIM5EN;
    pin_mode(GPIOA, PA_TX, Pin::alt, 4);
    pin_mode(GPIOA, PA_RX, Pin::alt, 4, Pull::up);

    // TIM5: свободный счёт 32 МГц.
    TIM5->CTRL1 = 0;
    TIM5->PSC   = 0;
    TIM5->AR    = 0xFFFF;
    TIM5->CCMOD1 = 0;
    TIM5->DINTEN = 0;
    TIM5->CTRL1 = TIM_CTRL1_CNTEN;

    USART1->CTRL1 = 0;
    USART1->CTRL2 = 0;
    USART1->BRCF  = static_cast<uint16_t>((PCLK2_HZ + baud / 2) / baud); // 2 Мбит/с — ровно 16
    USART1->CTRL3 = CTRL3_RX;

    // DMA: канал 1 — приём по кругу (запрос 2), канал 2 — передача (запрос 1); 3–5 — по сравнению
    // TIM5 каналов 2–4 (запросы 44–46): DE вверх, запрос передачи USART1, DE вниз.
    DMA_CH1->CHCFG = 0;
    DMA_CH1->PADDR = reinterpret_cast<uint32_t>(&USART1->DAT);
    DMA_CH1->MADDR = reinterpret_cast<uint32_t>(s_rx.data());
    DMA_CH1->TXNUM = RX_SIZE;
    DMA_CH1->CHSEL = 2;
    DMA_CH1->CHCFG = DMA_CHCFG1_CIRC | DMA_CHCFG1_MINC | DMA_CHCFG1_PRIOLVL_1 | DMA_CHCFG1_CHEN;
    DMA_CH2->CHCFG = 0;
    DMA_CH2->PADDR = reinterpret_cast<uint32_t>(&USART1->DAT);
    DMA_CH2->CHSEL = 1;
    DMA_CH2->CHCFG = DMA_TX_CFG;
    trig_init(DMA_CH3, 44, DMA_TRIG_CFG, &s_de_bit, &GPIOD->PBSC);
    trig_init(DMA_CH4, 45, DMA_TRIG16_CFG, &s_ctrl3_tx, &USART1->CTRL3);
    trig_init(DMA_CH5, 46, DMA_TRIG_CFG, &s_de_bit, &GPIOD->PBC);

    const uint16_t cr = USART_CTRL1_RXEN | USART_CTRL1_TXEN | USART_CTRL1_IDLEIEN;
    USART1->CTRL1 = cr;
    USART1->CTRL1 = cr | USART_CTRL1_UEN;

    // EXTI10 ← PA10, спад (старт-бит).
    AFIO->EXTI_CFG[2] &= ~(0xFu << 8);
    EXTI->FT_CFG |= 1u << PA_RX;
    EXTI->RT_CFG &= ~(1u << PA_RX);
    // EXTI12 ← PA12, спад общей линии J3.3 (событие щупа или концевика) — включён всегда.
    AFIO->EXTI_CFG[3] &= ~(0xFu << 0);
    EXTI->FT_CFG |= 1u << PA_ALARM;
    EXTI->RT_CFG &= ~(1u << PA_ALARM);
    EXTI->PEND = 1u << PA_ALARM;
    EXTI->IMASK |= 1u << PA_ALARM;

    NVIC_SetPriority(USART1_IRQn, PRIO_BUS);
    NVIC_SetPriority(EXTI15_10_IRQn, PRIO_EXTI);
    NVIC_SetPriority(TIM5_IRQn, PRIO_BUS);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);
    arm_exti();
}

uint32_t uart_baud() { return s_baud; }
unsigned uart_parity() { return 0; }

void stepdir_init() {}

} // namespace board

// Начало кадра: спад старт-бита первого байта после тишины; спад общей линии J3.3. Единственный
// обработчик выше быстрого контура — только засечки, остальное в TIM5 и в быстром контуре.
extern "C" void EXTI15_10_IRQHandler()
{
    using namespace board;
    const auto     cnt  = static_cast<uint16_t>(TIM5->CNT);
    const uint32_t pend = EXTI->PEND & EXTI->IMASK;
    const uint32_t e    = s_ext;
    const uint32_t t    = e + static_cast<uint32_t>(static_cast<int16_t>(static_cast<uint16_t>(cnt - static_cast<uint16_t>(e))));
    if (pend & (1u << PA_RX))
        xrbus::g_xrbus.frame_edge(t); // начало кадра — точка отсчёта времени защёлки
    if (pend & (1u << PA_ALARM)) {
        EXTI->PEND = 1u << PA_ALARM;
        // Спад от своего выхода (своя авария держит линию) — не событие.
        if (GPIOA->POD & (1u << PA_ALARM))
            xrbus::g_xrbus.line_fall(t);
    }
    if (!(pend & (1u << PA_RX)))
        return;
    s_t0_cnt    = cnt;
    s_start     = widx();
    EXTI->IMASK = EXTI->IMASK & ~(1u << PA_RX);
    EXTI->PEND  = 1u << PA_RX;
    s_idle_early = false;
    s_phase     = Phase::start;
    NVIC->ISPR[TIM5_IRQn >> 5] = 1u << (TIM5_IRQn & 31);
}

// Расписание кадра XRbus — ниже быстрого контура.
extern "C" void TIM5_IRQHandler()
{
    using namespace board;
    const IsrTimer tm(2);
    TIM5->STS = ~TIM_STS_CC1ITF;
    TIM5->DINTEN &= ~TIM_DINTEN_CC1IEN;
    if (s_phase == Phase::start) {
        // Засечка — 16 бит; время узла s_ext быстрый контур обновляет каждые 40 мкс.
        const uint32_t e = s_ext;
        s_t0    = e + static_cast<uint32_t>(static_cast<int16_t>(static_cast<uint16_t>(s_t0_cnt - static_cast<uint16_t>(e))));
        s_retry    = 0;
        s_frame_ms = hal::millis();
        s_phase    = Phase::header;
        schedule(s_t0 + 2 * s_tick_byte + s_tick_byte / 2);
        return;
    }
    if (static_cast<int32_t>(s_wake - now32()) > static_cast<int32_t>(TICK_US)) { // долгое ожидание по частям
        schedule(s_wake);
        return;
    }
    const auto cycle_end = [] {
        s_phase = Phase::cycle_end;
        schedule(s_t0 + xrbus::cycle_bytes(s_n) * s_tick_byte + 2 * TICK_US);
    };
    const auto after_arm = [] {
        s_phase = Phase::reply_done;
        schedule(reply_end() + s_tick_byte / 2);
    };

    switch (s_phase) {
    case Phase::header:
        if (avail() < 2) {
            if (++s_retry < RETRY_MAX)
                schedule(now32() + s_tick_byte / 2);
            else
                arm_exti(); // помеха, а не кадр
            return;
        }
        {
            const std::array<uint8_t, 2> h{ at(0), at(1) };
            s_len = xrbus::expected_len(h);
        }
        if (s_len == 0) { // Modbus: конец кадра поймает IDLE
            // Короткий запрос на 2 Мбит/с (8 байт — 40 мкс) может кончиться раньше, чем сюда
            // дошла очередь: тогда IDLE уже был.
            if (s_idle_early)
                modbus_frame();
            else
                s_phase = Phase::modbus;
            return;
        }
        s_n        = at(1) & 0x0Fu;
        s_reply_ok = xrbus::g_xrbus.reply_slot(at(1), s_t0, s_reply_at);
        s_armed    = false;
        if (s_reply_ok) {
            s_reply_ptr = xrbus::g_xrbus.reply().data(); // собран после прошлого кадра
            s_armed     = arm_reply();
        }
        s_retry = 0;
        s_phase = Phase::body;
        schedule(s_t0 + s_len * s_tick_byte + s_tick_byte / 2);
        return;

    case Phase::body:
        if (avail() < s_len) {
            if (++s_retry < RETRY_MAX) {
                schedule(now32() + s_tick_byte / 2);
                return;
            }
            if (s_armed) // кадр не дошёл — не отвечать (если ответ уже пошёл, он оборвётся)
                disarm_reply();
            cycle_end();
            return;
        }
        {
            const unsigned n = s_len;
            for (unsigned k = 0; k < n; k++)
                s_frame[k] = at(k);
            xrbus::g_xrbus.on_frame(std::span<const uint8_t>(s_frame).first(n), s_t0);
            xrbus::g_xrbus.build_reply(); // к следующему окну, в другой буфер
        }
        if (s_armed)
            after_arm();
        else if (s_reply_ok) { // окно далеко (медленная линия): взвести ближе к нему
            s_phase = Phase::arm;
            schedule(reply_end() - ARM_MAX * 3 / 4);
        } else
            cycle_end();
        return;

    case Phase::arm:
        if ((s_armed = arm_reply()))
            after_arm();
        else if (s_reply_ok)
            schedule(now32() + TICK_US * 20);
        else
            cycle_end();
        return;

    case Phase::reply_done:
        disarm_reply();
        cycle_end();
        return;

    case Phase::cycle_end:
        arm_exti();
        return;

    default:
        return;
    }
}

extern "C" void USART1_IRQHandler()
{
    using namespace board;
    const IsrTimer tm(3);
    const uint32_t sts = USART1->STS;

    if (sts & USART_STS_IDLEF) {
        (void)USART1->DAT; // чтение STS, затем DAT сбрасывает флаг
        // Кадр без засечки начала (EXTI не сработал) — тоже Modbus: время ему не нужно.
        if (s_phase == Phase::modbus || s_phase == Phase::idle)
            modbus_frame();
        else if (s_phase == Phase::start || s_phase == Phase::header)
            s_idle_early = true;
    }
    if ((USART1->CTRL1 & USART_CTRL1_TXCIEN) && (sts & USART_STS_TXC)) {
        pin_clr(GPIOD, PD_RS485_DE);
        USART1->CTRL3 = CTRL3_RX;
        USART1->CTRL1 &= static_cast<uint16_t>(~USART_CTRL1_TXCIEN);
        s_tx_active = false;
        if (s_phase == Phase::tx_modbus)
            arm_exti();
    }
}

namespace hal {

uint32_t bus_isr_max(unsigned &kind)
{
    using namespace board;
    IrqLock        lock;
    const uint32_t m = s_isr_max;
    kind       = s_isr_kind;
    s_isr_max  = 0;
    s_isr_kind = 0;
    return m;
}

unsigned uart_rx_frame(std::span<uint8_t> buf)
{
    using namespace board;
    // Страховка (start — засечка ещё не разобрана, s_frame_ms старый): фаза кадра не кончилась за время самого длинного кадра — приём заново, иначе
    // EXTI так и останется выключенным и узел замолчит до перезапуска.
    if (s_phase != Phase::idle && s_phase != Phase::start && s_phase != Phase::tx_modbus &&
        millis() - s_frame_ms > RX_SIZE * 10'000u / s_baud + 20u) {
        IrqLock lock;
        if (s_phase != Phase::idle && s_phase != Phase::start && s_phase != Phase::tx_modbus && millis() - s_frame_ms > RX_SIZE * 10'000u / s_baud + 20u) {
            TIM5->DINTEN &= static_cast<uint16_t>(~TIM_DINTEN_CC1IEN);
            if (s_armed)
                disarm_reply();
            arm_exti();
        }
    }
    if (!s_mb_len)
        return 0;
    IrqLock lock;
    const unsigned n = std::min<unsigned>(s_mb_len, static_cast<unsigned>(buf.size()));
    std::memcpy(buf.data(), s_mb.data(), n);
    s_mb_len = 0;
    return n;
}

void uart_tx(std::span<const uint8_t> buf)
{
    using namespace board;
    if (buf.empty() || s_tx_pending || s_tx_active)
        return;
    s_tx_ptr     = buf.data();
    s_tx_len     = static_cast<uint16_t>(buf.size());
    s_tx_pending = true;
}

bool uart_tx_busy()
{
    using namespace board;
    // Ответ Modbus — после паузы, пока цикл шины не идёт (линия свободна, EXTI взведён).
    if (s_tx_pending && millis() - s_rx_ms >= 1) {
        IrqLock lock;
        if (s_phase == Phase::idle) {
            EXTI->IMASK &= ~(1u << PA_RX);
            s_phase      = Phase::tx_modbus;
            s_tx_pending = false;
            tx_start(s_tx_ptr, s_tx_len);
        }
    }
    return s_tx_pending || s_tx_active;
}

void stepdir_config(bool, unsigned) {}

} // namespace hal
