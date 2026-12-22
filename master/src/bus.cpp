#include "bus.hpp"
#include "board.hpp"
#include "sigline.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace bus {

namespace {

using namespace xrbus;

inline constexpr unsigned RX_MAX    = 256;
inline constexpr uint8_t  NONE      = 0xFF;
inline constexpr uint32_t DROP_MS   = 300;   // столько ждать OP после включения
inline constexpr uint32_t MBX_MS    = 2000;  // ответ почтового ящика
inline constexpr unsigned SAMPLES   = 32;
inline constexpr uint32_t BAUD_MIN  = 9600;
// Запас цикла на разброс и разбор ответов (PendSV) сверх занятости линии.
inline constexpr uint32_t MARGIN_US = 60;

// Приём за цикл: байт и время его прихода (счётчик тактов ядра в прерывании RBNE).
struct RxBuf {
    uint32_t                  cnt = 0;
    std::array<uint8_t, RX_MAX>  b{};
    std::array<uint32_t, RX_MAX> t{};
};
RxBuf s_rx[2];
volatile uint8_t s_rx_cur = 0;

// Кадры: пока один уходит по DMA, следующий собирается в другом буфере.
struct Frame {
    std::array<uint8_t, MAX_FRAME> b{};
    uint8_t  len = 0, n = 0;
    uint32_t t_tx = 0;  // засечка отправки
    uint32_t num  = 0;  // номер отправленного кадра (счёт мастера)
    bool     skip = false; // не посылать (проверка прохода узлов по касательной)
};
Frame s_frame[2];
volatile uint8_t s_build = 0;
volatile bool    s_ready = false;
volatile bool    s_cur_skip = false; // кадр этого цикла не послан намеренно
unsigned         s_skip = 0;         // столько следующих кадров не посылать
volatile uint8_t s_cur_tx = NONE, s_prev_tx = NONE; // буферы кадров этого и прошлого цикла
volatile uint32_t s_cycle = 0;   // номер цикла
volatile uint32_t s_t_cycle = 0, s_t_cycle_prev = 0;
volatile uint32_t s_sent = 0;    // отправлено кадров
volatile uint32_t s_overrun = 0, s_ferr = 0; // накопленные ошибки приёма (прерывание USART)
volatile uint32_t s_brk = 0; // «00» с ошибкой кадра — перепад при смене передатчика на линии
volatile bool    s_running = false;
volatile bool    s_hold = true;
uint32_t         s_hold_us = 0; // от конца кадра до конца последнего окна ответа и байт запаса

// Настройка.
unsigned s_n = 1;
uint32_t s_period_us = 1000;
uint32_t s_baud = BAUD;

// Состояние (PendSV; фон — под Lock).
uint8_t  s_ena = 0;       // запрошено фоном
uint8_t  s_ena_on = 0;    // действует в кадрах
uint8_t  s_dropped = 0;
// Общая линия J3.3 (PendSV).
bool     s_line_low = false, s_line_alarm = false;
uint32_t s_line_t = 0;      // DWT: начало «0»
uint8_t  s_line_event = 0;  // для фона: 1 — авария привода, 2 — удержание мостом
inline constexpr uint32_t LINE_ALARM_CYC = board::CPU_HZ / 1000; // 1 мс
std::array<uint32_t, MAX_N> s_ena_ms{};  // время включения или последнего OP
std::array<Node, MAX_N> s_node{};
std::array<motion::Axis, MAX_N> s_axis{};
motion::Path s_path;
const Source *volatile s_source = nullptr;
// Задания последних кадров по номеру кадра (для ошибки слежения).
std::array<std::array<int32_t, MAX_N>, 4> s_hist{};
std::array<uint32_t, 4> s_hist_num{};
uint8_t  s_seq = 0;
uint32_t s_num = 0;       // номер собираемого кадра
Stat     s_stat{};
uint32_t s_overrun_seen = 0, s_ferr_seen = 0, s_brk_seen = 0;
enum class DumpState : uint8_t { off, armed, ready };
DumpState s_dump_state = DumpState::off;
bool      s_dump_miss  = false; // снимать только пропуски ответа
Dump     s_dump{};

struct Mbx {
    MbxState state = MbxState::idle;
    uint8_t  node = 0, op = 0;
    uint16_t addr = 0, val = 0;
    bool     flag = false;
    uint32_t t_ms = 0;
    uint16_t result = 0;
};
Mbx s_mbx;

// Сырой обмен (прозрачный режим): кольцо приёма пишет прерывание USART, читает фон.
volatile bool s_raw = false;
std::array<uint8_t, 1024> s_raw_rx{};
volatile unsigned s_raw_head = 0, s_raw_tail = 0;
volatile uint32_t s_raw_drop = 0;
uint32_t s_raw_baud = BAUD;
volatile bool s_raw_tailing = false; // кадр ушёл, линия ещё в «единице»
uint32_t s_raw_tail_us = 1;
std::array<uint8_t, 512> s_raw_tx{};

uint32_t s_mon_div = 0;
std::array<Sample, SAMPLES> s_samples{};
volatile unsigned s_smp_head = 0, s_smp_tail = 0;

uint32_t period_ns() { return s_period_us * 1000u; }
uint32_t byte_ns() { return static_cast<uint32_t>(10'000'000'000ull / s_baud); }

int32_t cyc_to_ns(int32_t c) { return static_cast<int32_t>(static_cast<int64_t>(c) * 1000 / (board::CPU_HZ / 1'000'000)); }

uint32_t hold_us()
{
    return static_cast<uint32_t>(static_cast<uint64_t>(cycle_bytes(s_n) - frame_len(s_n) + 1) * 10'000'000ull / s_baud) + 2;
}

void uart_apply()
{
    USART_CTL0(USART0) = 0;
    USART_BAUD(USART0) = (board::APB2_HZ + s_baud / 2) / s_baud;
    USART_CTL2(USART0) = USART_CTL2_DENT;
    USART_CTL0(USART0) = USART_CTL0_UEN | USART_CTL0_TEN | USART_CTL0_REN | USART_CTL0_RBNEIE;
}

// ---------------------------------------------------------------- разбор ответов прошлого цикла

void parse(const RxBuf &rx, const Frame &f)
{
    const unsigned n      = f.n;
    const float    bcyc   = static_cast<float>(board::CPU_HZ) * 10.0f / static_cast<float>(s_baud); // тактов на байт
    const int64_t  bns    = byte_ns();
    std::array<bool, MAX_N> got{};
    unsigned p = 0, junk = 0;
    while (p < rx.cnt) {
        if (p + REPLY_LEN > rx.cnt) {
            junk += rx.cnt - p;
            break;
        }
        // Узел — по времени прихода первого байта: окна узлов идут через SLOT_BYTES.
        const float bytes = static_cast<float>(rx.t[p] - f.t_tx) / bcyc - 0.95f;
        const int   guess = static_cast<int>(std::lround((bytes - static_cast<float>(frame_len(n) + GAP_BYTES)) /
                                                         static_cast<float>(SLOT_BYTES))) + 1;
        Reply r;
        int   node = 0;
        for (int d : { 0, -1, 1 }) {
            const int k = guess + d;
            if (k >= 1 && k <= static_cast<int>(n) && !got[k - 1] &&
                decode_reply(static_cast<uint8_t>(k), std::span<const uint8_t>(rx.b).subspan(p, REPLY_LEN), r)) {
                node = k;
                break;
            }
        }
        if (node == 0) {
            junk++;
            p++;
            continue;
        }
        const unsigned i = static_cast<unsigned>(node - 1);
        got[i] = true;
        // Начало ответа против расчётного окна: RBNE первого байта — середина стоп-бита.
        const int64_t meas = cyc_to_ns(static_cast<int32_t>(rx.t[p] - f.t_tx));
        const int64_t want = static_cast<int64_t>(reply_offset_bytes(n, static_cast<unsigned>(node))) * bns + bns * 95 / 100;
        const auto    off  = static_cast<int32_t>(meas - want);
        NodeStat &ns = s_stat.node[i];
        if (ns.ok == 0) {
            ns.off_min = ns.off_max = off;
        } else {
            ns.off_min = std::min(ns.off_min, off);
            ns.off_max = std::max(ns.off_max, off);
        }
        ns.off_sum += off;
        ns.ok++;

        Node &nd = s_node[i];
        nd.status  = r.status;
        nd.pos     = r.pos;
        nd.seen    = true;
        nd.last_ok = s_cycle;

        // Ошибка слежения. Ответ на кадр f собран узлом сразу после приёма кадра f − 1, а
        // задание кадра f − 2 достигается к началу кадра f − 1, дальше — к заданию кадра f − 1.
        const uint32_t f1 = f.num - 1, f2 = f.num - 2;
        if (s_hist_num[f1 & 3] == f1 && s_hist_num[f2 & 3] == f2 && f.num >= 2) {
            const float a   = static_cast<float>(frame_len(n)) * static_cast<float>(bns) / static_cast<float>(period_ns());
            const int32_t t2 = s_hist[f2 & 3][i], t1 = s_hist[f1 & 3][i];
            const auto ref  = static_cast<int32_t>(static_cast<float>(t2) + a * static_cast<float>(t1 - t2));
            ns.ferr_max     = std::max(ns.ferr_max, std::abs(r.pos - ref));
            nd.ferr         = ref - r.pos;
        } else {
            nd.ferr = 0;
        }

        if (s_mbx.state == MbxState::busy && s_mbx.node == node && ((r.status & st::MBX) != 0) == s_mbx.flag) {
            s_mbx.result = r.mbx_val;
            s_mbx.state  = (r.status & st::MBX_ERR) ? MbxState::error : MbxState::done;
        }
        p += REPLY_LEN;
    }
    bool miss = false;
    for (unsigned i = 0; i < n; i++)
        if (!got[i]) {
            s_stat.node[i].missed++;
            miss = true;
        }
    s_stat.junk += junk;
    if (s_dump_state == DumpState::armed && (miss || (junk != 0 && !s_dump_miss))) {
        s_dump.cycle = s_cycle - 1;
        s_dump.cnt   = static_cast<uint16_t>(std::min<uint32_t>(rx.cnt, s_dump.b.size()));
        for (unsigned k = 0; k < s_dump.cnt; k++) {
            s_dump.b[k]    = rx.b[k];
            s_dump.t_ns[k] = cyc_to_ns(static_cast<int32_t>(rx.t[k] - f.t_tx));
        }
        s_dump_state = DumpState::ready;
    }
}

// ---------------------------------------------------------------- следующий кадр

void build()
{
    const uint32_t now_ms = board::millis();
    const unsigned n      = s_n;
    const double   dt     = static_cast<double>(s_period_us) * 1e-6;

    // Общая линия: «0» дольше 1 мс — авария привода (свой импульс — не в счёт) или удержание
    // мостом: всё выключить. Приводы сами уходят в аварию LINE; ENA снят — после аварии их
    // включает только новый подъём ENA.
    const bool held = sig::holding();
    if (sig::line_low() && (held || !sig::own())) {
        if (!s_line_low) {
            s_line_low = true;
            s_line_t   = s_t_cycle;
        } else if (!s_line_alarm && s_t_cycle - s_line_t >= LINE_ALARM_CYC) {
            s_line_alarm = true;
            s_stat.line_alarm++;
            s_line_event = held ? 2 : 1;
            s_ena        = 0;
            for (auto &ax : s_axis)
                ax.halt();
            s_path.cancel();
        }
    } else {
        s_line_low = s_line_alarm = false;
    }

    // Включение: задание включаемого узла уже стоит на его положении (ниже, пока узел выключен).
    const uint8_t rise = static_cast<uint8_t>(s_ena & ~s_ena_on);
    for (unsigned i = 0; i < n; i++)
        if (rise & (1u << i))
            s_ena_ms[i] = now_ms;
    s_ena_on = s_ena;
    if (s_path.active()) {
        const unsigned ix = s_path.ix(), iy = s_path.iy();
        if (ix >= n || iy >= n || !(s_ena_on & (1u << ix)) || !(s_ena_on & (1u << iy))) {
            s_path.cancel();
        } else if (s_path.step(dt)) {
            s_axis[ix].follow(s_path.x(), s_path.vx());
            s_axis[iy].follow(s_path.y(), s_path.vy());
        }
    }
    for (unsigned i = 0; i < n; i++) {
        if (!(s_ena_on & (1u << i)))
            continue;
        const Node &nd = s_node[i];
        if ((nd.status & st::OP) && s_cycle - nd.last_ok < 3)
            s_ena_ms[i] = now_ms;
        else if (now_ms - s_ena_ms[i] > DROP_MS) {
            s_ena_on &= static_cast<uint8_t>(~(1u << i));
            s_ena &= static_cast<uint8_t>(~(1u << i));
            s_dropped |= static_cast<uint8_t>(1u << i);
        }
    }

    Cycle c;
    c.n   = static_cast<uint8_t>(n);
    c.seq = s_seq;
    c.ena = s_ena_on;
    for (unsigned i = 0; i < n; i++) {
        motion::Axis &ax = s_axis[i];
        Node         &nd = s_node[i];
        const Source *src = s_source;
        if (!(s_ena_on & (1u << i))) {
            if (nd.seen) {
                ax.reset(static_cast<double>(nd.pos) / UNITS_PER_REV);
                if (src != nullptr)
                    src->sync(i, ax.pos());
            }
        } else if (src != nullptr) {
            double p = ax.pos(), v = 0.0;
            src->get(i, p, v, static_cast<double>(nd.pos) / UNITS_PER_REV, static_cast<double>(nd.ferr) / UNITS_PER_REV);
            ax.follow(p, v);
        } else {
            ax.step(dt);
        }
        // Обороты → 1/2²⁰ оборота по модулю 2³² (узлу важна разность соседних заданий).
        nd.target   = static_cast<int32_t>(static_cast<uint32_t>(std::llround(ax.pos() * UNITS_PER_REV)));
        c.target[i] = nd.target;
        // Наклон на конце цикла: VEL_SCALE единиц положения за цикл.
        const long long v =
            (s_ena_on & (1u << i)) ? std::llround(ax.vel() * dt * (UNITS_PER_REV / VEL_SCALE)) : 0;
        c.vel[i] = static_cast<int16_t>(std::clamp<long long>(v, INT16_MIN, INT16_MAX));
    }
    s_hist[s_num & 3]     = c.target;
    s_hist_num[s_num & 3] = s_num;

    if (s_mbx.state == MbxState::busy) {
        if (now_ms - s_mbx.t_ms > MBX_MS)
            s_mbx.state = MbxState::timeout;
        else
            c.mbx = { s_mbx.node, s_mbx.op, s_mbx.flag, s_mbx.addr, s_mbx.val };
    }
    if (c.mbx.node == 0) { // без запроса — период цикла, нс
        c.mbx.addr = static_cast<uint16_t>(period_ns());
        c.mbx.val  = static_cast<uint16_t>(period_ns() >> 16);
    }

    Frame &f = s_frame[s_build];
    f.len    = static_cast<uint8_t>(encode_cycle(c, std::span<uint8_t, MAX_FRAME>(f.b)));
    f.n      = static_cast<uint8_t>(n);
    f.num    = s_num++;
    f.skip   = s_skip > 0;
    if (f.skip)
        s_skip--;
    s_seq    = static_cast<uint8_t>((s_seq + 1) & 0x0F);
    s_ready  = true;

    if (s_mon_div != 0 && s_cycle % s_mon_div == 0) {
        const unsigned next = (s_smp_head + 1) % SAMPLES;
        if (next != s_smp_tail) {
            Sample &sm = s_samples[s_smp_head];
            sm.cycle   = s_cycle;
            sm.n       = static_cast<uint8_t>(n);
            for (unsigned i = 0; i < n; i++) {
                sm.target[i] = s_node[i].target;
                sm.pos[i]    = s_node[i].pos;
                sm.status[i] = s_node[i].status;
            }
            s_smp_head = next;
        }
    }
}

} // namespace

// ---------------------------------------------------------------- прерывания

extern "C" void TIMER5_IRQHandler()
{
    const uint32_t now = DWT->CYCCNT;
    TIMER_INTF(TIMER5) = ~TIMER_INTF_UPIF;
    sig::on_cycle(); // импульс на общей линии в заданный момент цикла
    uint8_t tx   = NONE;
    bool    skip = false;
    if (s_ready && s_frame[s_build].skip) { // номер кадра пропадает, как при потере на линии
        skip    = true;
        s_build = s_build ^ 1u;
        s_ready = false;
    } else if (s_ready) {
        tx       = s_build;
        Frame &f = s_frame[tx];
        GPIO_BOP(GPIOA) = board::DE_BIT;
        DMA_CHCTL(DMA0, DMA_CH3) &= ~DMA_CHXCTL_CHEN;
        DMA_INTC(DMA0)             = 0xFu << (4 * 3);
        DMA_CHMADDR(DMA0, DMA_CH3) = reinterpret_cast<uint32_t>(f.b.data());
        DMA_CHCNT(DMA0, DMA_CH3)   = f.len;
        USART_STAT0(USART0)        = ~USART_STAT0_TC;
        DMA_CHCTL(DMA0, DMA_CH3) |= DMA_CHXCTL_CHEN;
        USART_CTL0(USART0) |= USART_CTL0_TCIE;
        f.t_tx  = now;
        s_build = tx ^ 1u;
        s_ready = false;
        s_sent  = s_sent + 1;
    }
    s_prev_tx  = s_cur_tx;
    s_cur_tx   = tx;
    s_cur_skip = skip;
    // Ответы прошлого цикла приняты целиком — приём в другой буфер.
    const uint8_t r = s_rx_cur ^ 1u;
    s_rx[r].cnt     = 0;
    s_rx_cur        = r;
    s_t_cycle_prev  = s_t_cycle;
    s_t_cycle       = now;
    s_cycle         = s_cycle + 1;
    SCB->ICSR       = SCB_ICSR_PENDSVSET_Msk;
}

extern "C" void USART0_IRQHandler()
{
    const uint32_t now = DWT->CYCCNT;
    const uint32_t st  = USART_STAT0(USART0);
    if (st & (USART_STAT0_RBNE | USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR)) {
        const auto b = static_cast<uint8_t>(USART_DATA(USART0)); // чтение снимает и флаги ошибок
        if (st & USART_STAT0_ORERR)
            s_overrun = s_overrun + 1;
        const bool brk = (st & USART_STAT0_FERR) && b == 0; // линия в «0» дольше кадра: не данные
        if (brk)
            s_brk = s_brk + 1;
        else if (st & USART_STAT0_FERR)
            s_ferr = s_ferr + 1;
        if (s_raw) {
            // Своё эхо (приёмник модуля и так выключен DE) и перепады при смене передатчика — мимо.
            if (!brk && !(USART_CTL0(USART0) & USART_CTL0_TCIE)) {
                const unsigned next = (s_raw_head + 1) % s_raw_rx.size();
                if (next != s_raw_tail) {
                    s_raw_rx[s_raw_head] = b;
                    s_raw_head           = next;
                } else {
                    s_raw_drop = s_raw_drop + 1;
                }
            }
            return;
        }
        RxBuf &rx = s_rx[s_rx_cur];
        if (!brk && rx.cnt < RX_MAX) {
            rx.b[rx.cnt] = b;
            rx.t[rx.cnt] = now;
            rx.cnt++;
        }
    }
    if ((USART_CTL0(USART0) & USART_CTL0_TCIE) && (st & USART_STAT0_TC)) {
        USART_CTL0(USART0) &= ~USART_CTL0_TCIE;
        if (s_raw) {
            // Прозрачный режим: ещё 12 бит (не меньше 100 мкс) «единицы», потом отпустить (TIMER6). Отпущенная линия
            // на ≈ 3 мкс проваливается в «0»; сразу за стоп-битом узел на 2 Мбит/с принял бы
            // провал за лишний байт запроса (Modbus кончается паузой — CRC не сошёлся бы), а так
            // пауза в байт уже закрыла кадр.
            s_raw_tailing      = true;
            TIMER_CAR(TIMER6)  = s_raw_tail_us;
            TIMER_CNT(TIMER6)  = 0;
            TIMER_CTL0(TIMER6) = TIMER_CTL0_SPM | TIMER_CTL0_UPS | TIMER_CTL0_CEN;
            return;
        }
        GPIO_BC(GPIOA) = board::DE_BIT; // кадр ушёл — линия узлам
        if (s_hold && s_running) {      // после окон ответов — снова держать линию
            TIMER_CAR(TIMER6)  = s_hold_us;
            TIMER_CNT(TIMER6)  = 0;
            TIMER_CTL0(TIMER6) = TIMER_CTL0_SPM | TIMER_CTL0_UPS | TIMER_CTL0_CEN;
        }
    }
}

extern "C" void TIMER6_IRQHandler()
{
    TIMER_INTF(TIMER6) = ~TIMER_INTF_UPIF;
    if (s_raw_tailing) {
        GPIO_BC(GPIOA) = board::DE_BIT;
        s_raw_tailing  = false;
        return;
    }
    if (s_hold && s_running && !(USART_CTL0(USART0) & USART_CTL0_TCIE))
        GPIO_BOP(GPIOA) = board::DE_BIT; // передатчик в «единице»: TX стоит в покое
}

extern "C" void PendSV_Handler()
{
    const uint32_t t0 = DWT->CYCCNT;
    if (s_prev_tx != NONE)
        parse(s_rx[s_rx_cur ^ 1u], s_frame[s_prev_tx]);
    s_stat.cycles++;
    if (s_cur_skip)
        s_stat.skipped++;
    else if (s_cur_tx == NONE)
        s_stat.late++;
    if (s_stat.cycles > 1) {
        const int32_t d = cyc_to_ns(static_cast<int32_t>(s_t_cycle - s_t_cycle_prev - s_period_us * (board::CPU_HZ / 1'000'000)));
        s_stat.start_min = std::min(s_stat.start_min, d);
        s_stat.start_max = std::max(s_stat.start_max, d);
    }
    const uint32_t ov = s_overrun, fe = s_ferr, bk = s_brk;
    s_stat.overrun += ov - s_overrun_seen;
    s_stat.ferr += fe - s_ferr_seen;
    s_stat.brk += bk - s_brk_seen;
    s_overrun_seen = ov;
    s_ferr_seen    = fe;
    s_brk_seen     = bk;
    if (s_running)
        build();
    s_stat.work_max = std::max(s_stat.work_max, DWT->CYCCNT - t0);
}

// ---------------------------------------------------------------- фон

Lock::Lock() { __set_BASEPRI(board::PRIO_WORK << (8 - __NVIC_PRIO_BITS)); }
Lock::~Lock() { __set_BASEPRI(0); }

void init()
{
    rcu_periph_clock_enable(RCU_USART0);
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_periph_clock_enable(RCU_TIMER5);

    uart_apply();
    s_hold_us = hold_us();
    // USART0 TX — канал 3 DMA0: память → периферия, по байту, высокий приоритет.
    DMA_CHCTL(DMA0, DMA_CH3)   = 0;
    DMA_CHPADDR(DMA0, DMA_CH3) = reinterpret_cast<uint32_t>(&USART_DATA(USART0));
    DMA_CHCTL(DMA0, DMA_CH3)   = DMA_CHXCTL_MNAGA | DMA_CHXCTL_DIR | DMA_PRIORITY_HIGH;
    NVIC_SetPriority(USART0_IRQn, board::PRIO_UART);
    NVIC_EnableIRQ(USART0_IRQn);

    // TIMER6 — разовый отсчёт до конца окон ответов (линию снова держит мост).
    rcu_periph_clock_enable(RCU_TIMER6);
    TIMER_CTL0(TIMER6)     = TIMER_CTL0_SPM | TIMER_CTL0_UPS;
    TIMER_PSC(TIMER6)      = board::TIMER5_HZ / 1'000'000 - 1; // 1 мкс
    TIMER_SWEVG(TIMER6)    = TIMER_SWEVG_UPG;
    TIMER_INTF(TIMER6)     = 0;
    TIMER_DMAINTEN(TIMER6) = TIMER_DMAINTEN_UPIE;
    NVIC_SetPriority(TIMER6_IRQn, board::PRIO_UART);
    NVIC_EnableIRQ(TIMER6_IRQn);

    TIMER_CTL0(TIMER5)     = TIMER_CTL0_ARSE | TIMER_CTL0_UPS;
    TIMER_PSC(TIMER5)      = board::TIMER5_HZ / 1'000'000 - 1; // 1 мкс
    TIMER_CAR(TIMER5)      = s_period_us - 1;
    TIMER_SWEVG(TIMER5)    = TIMER_SWEVG_UPG; // загрузить делитель
    TIMER_INTF(TIMER5)     = 0;
    TIMER_DMAINTEN(TIMER5) = TIMER_DMAINTEN_UPIE;
    NVIC_SetPriority(TIMER5_IRQn, board::PRIO_CYCLE);
    NVIC_EnableIRQ(TIMER5_IRQn);
}

uint32_t min_period_us(unsigned n, uint32_t baud)
{
    const uint64_t line_ns = static_cast<uint64_t>(cycle_bytes(n)) * 10'000'000'000ull / baud;
    return static_cast<uint32_t>(line_ns / 1000) + MARGIN_US;
}

bool config(unsigned n, uint32_t period_us, uint32_t baud)
{
    if (s_running || n < 1 || n > MAX_N || baud < BAUD_MIN || baud > BAUD)
        return false;
    // Пределы узла: PERIOD_MIN … PERIOD_MAX (xrbus.hpp) — 100 мкс … 10 мс.
    if (period_us < std::max<uint32_t>(100, min_period_us(n, baud)) || period_us > 10'000)
        return false;
    s_n         = n;
    s_period_us = period_us;
    s_baud      = baud;
    s_hold_us   = hold_us();
    if (!s_raw) // в прозрачном режиме скорость цикла вступит при его пуске (raw_end)
        uart_apply();
    TIMER_CAR(TIMER5) = period_us - 1;
    return true;
}

unsigned n() { return s_n; }
uint32_t period_us() { return s_period_us; }
uint32_t baud() { return s_baud; }
bool     running() { return s_running; }

bool start()
{
    if (s_running)
        return true;
    raw_end(); // прозрачный порт уступает линию циклу
    {
        Lock l;
        s_ena = s_ena_on = 0;
        for (auto &nd : s_node)
            nd = {};
        s_stat = {};
        s_overrun_seen = s_overrun; // ошибки приёма, пока цикл стоял, — не в счёт
        s_ferr_seen    = s_ferr;
        s_brk_seen     = s_brk;
        s_ready = false;
        s_skip  = 0;
        s_cur_skip = false;
        s_cur_tx  = NONE;
        s_prev_tx = NONE;
        s_line_low = s_line_alarm = false;
        s_running = true;
        build(); // первый кадр
    }
    if (s_hold)
        GPIO_BOP(GPIOA) = board::DE_BIT;
    TIMER_CNT(TIMER5) = 0;
    TIMER_CTL0(TIMER5) |= TIMER_CTL0_CEN;
    return true;
}

void stop()
{
    if (!s_running)
        return;
    // Включённые узлы выключить кадрами: иначе потеря кадров — авария «bus timeout».
    if (s_ena != 0) {
        set_ena(0);
        const uint32_t c0 = s_cycle, t0 = board::millis();
        while (s_cycle - c0 < 4 && board::millis() - t0 < 100) {
        }
    }
    TIMER_CTL0(TIMER5) &= ~TIMER_CTL0_CEN;
    const uint32_t t0 = board::millis();
    while ((USART_CTL0(USART0) & USART_CTL0_TCIE) && board::millis() - t0 < 50) {
    }
    s_running = false;
    TIMER_CTL0(TIMER6) &= ~TIMER_CTL0_CEN;
    GPIO_BC(GPIOA) = board::DE_BIT; // цикл стоит — линия свободна (Modbus с ПК)
}

void skip(unsigned k)
{
    Lock l;
    s_skip = k;
}

void set_hold(bool on)
{
    s_hold = on;
    if (!on)
        GPIO_BC(GPIOA) = board::DE_BIT;
}

bool hold() { return s_hold; }

void set_ena(uint8_t mask)
{
    Lock l;
    s_ena = static_cast<uint8_t>(mask & ((1u << s_n) - 1u));
}

uint8_t ena()
{
    Lock l;
    return s_ena_on;
}

motion::Axis *axis(unsigned node) { return node >= 1 && node <= MAX_N ? &s_axis[node - 1] : nullptr; }
motion::Path &path() { return s_path; }
void set_source(const Source *src) { s_source = src; }
uint32_t cycle() { return s_cycle; }

bool mbx_request(uint8_t node, uint8_t op, uint16_t addr, uint16_t val)
{
    Lock l;
    if (!s_running || s_mbx.state == MbxState::busy || node < 1 || node > s_n)
        return false;
    s_mbx.node  = node;
    s_mbx.op    = op;
    s_mbx.addr  = addr;
    s_mbx.val   = val;
    s_mbx.flag  = !(s_node[node - 1].status & st::MBX);
    s_mbx.t_ms  = board::millis();
    s_mbx.state = MbxState::busy;
    return true;
}

MbxState mbx_state()
{
    Lock l;
    return s_mbx.state;
}

uint16_t mbx_result()
{
    Lock l;
    return s_mbx.result;
}

void mbx_ack()
{
    Lock l;
    if (s_mbx.state != MbxState::busy)
        s_mbx.state = MbxState::idle;
}

Stat stat(bool take)
{
    Lock l;
    Stat s = s_stat;
    if (take)
        s_stat = {};
    return s;
}

Node node(unsigned k)
{
    Lock l;
    return k >= 1 && k <= MAX_N ? s_node[k - 1] : Node{};
}

void set_monitor(uint32_t div)
{
    Lock l;
    s_mon_div  = div;
    s_smp_tail = s_smp_head;
}

bool pop_sample(Sample &s)
{
    if (s_smp_tail == s_smp_head)
        return false;
    s          = s_samples[s_smp_tail];
    s_smp_tail = (s_smp_tail + 1) % SAMPLES;
    return true;
}

void dump_arm(bool miss_only)
{
    Lock l;
    s_dump_miss  = miss_only;
    s_dump_state = DumpState::armed;
}

bool dump_take(Dump &d)
{
    Lock l;
    if (s_dump_state != DumpState::ready)
        return false;
    d            = s_dump;
    s_dump_state = DumpState::off;
    return true;
}

bool raw_begin(uint32_t baud, uint8_t parity)
{
    if (s_running || baud < BAUD_MIN || baud > BAUD || parity > 2)
        return false;
    while (raw_busy()) {
    }
    s_raw = false;
    USART_CTL0(USART0) = 0;
    USART_BAUD(USART0) = (board::APB2_HZ + baud / 2) / baud;
    USART_CTL2(USART0) = USART_CTL2_DENT;
    // С чётностью — 9 бит в кадре (8 данных и бит чётности), как у Modbus RTU 8E1/8O1.
    const uint32_t par = parity == 0 ? 0u : (USART_CTL0_WL | USART_CTL0_PCEN | (parity == 1 ? USART_CTL0_PM : 0u));
    (void)USART_STAT0(USART0);
    (void)USART_DATA(USART0);
    s_raw_head = 0;
    s_raw_tail = 0;
    s_raw_baud = baud;
    // Не меньше 100 мкс: заголовок кадра привод разбирает ниже быстрого контура (до десятков
    // мкс позже), и спад от провала, пришедший раньше, сбрасывает принятый запрос. Ответ привода
    // Modbus — не раньше ≈ 1 мс после паузы (по тику фона), столкновения нет.
    s_raw_tail_us = std::max<uint32_t>(100, 12'000'000u / baud);
    s_raw      = true;
    USART_CTL0(USART0) = par | USART_CTL0_UEN | USART_CTL0_TEN | USART_CTL0_REN | USART_CTL0_RBNEIE;
    GPIO_BC(GPIOA) = board::DE_BIT;
    return true;
}

void raw_end()
{
    if (!s_raw)
        return;
    const uint32_t t0 = board::millis();
    while (raw_busy() && board::millis() - t0 < 50) {
    }
    s_raw = false;
    GPIO_BC(GPIOA) = board::DE_BIT;
    uart_apply();
}

bool raw_active() { return s_raw; }

bool raw_busy() { return (USART_CTL0(USART0) & USART_CTL0_TCIE) != 0 || s_raw_tailing; }

bool raw_send(const uint8_t *p, unsigned n)
{
    if (!s_raw || raw_busy() || n == 0 || n > s_raw_tx.size())
        return false;
    std::copy(p, p + n, s_raw_tx.begin());
    // Передатчик — за 2 мс до старт-бита (не меньше 20 бит). Отпуская линию после ответа, узел
    // роняет её на ≈ 3 мкс в «0»; приводы принимают провал за кадр Modbus из одного байта и держат
    // его до опроса фона (раз в 1 мс), а запрос, пришедший раньше, отбрасывают — терялся каждый
    // второй запрос (17.12.2026). Пауза «единицы» закрывает обрывок, фон успевает его забрать.
    GPIO_BOP(GPIOA) = board::DE_BIT;
    const uint32_t lead = std::max<uint32_t>(static_cast<uint32_t>(20ull * board::CPU_HZ / s_raw_baud), board::CPU_HZ / 500);
    for (const uint32_t t0 = DWT->CYCCNT; DWT->CYCCNT - t0 < lead;) {
    }
    DMA_CHCTL(DMA0, DMA_CH3) &= ~DMA_CHXCTL_CHEN;
    DMA_INTC(DMA0)             = 0xFu << (4 * 3);
    DMA_CHMADDR(DMA0, DMA_CH3) = reinterpret_cast<uint32_t>(s_raw_tx.data());
    DMA_CHCNT(DMA0, DMA_CH3)   = n;
    USART_STAT0(USART0)        = ~USART_STAT0_TC;
    DMA_CHCTL(DMA0, DMA_CH3) |= DMA_CHXCTL_CHEN;
    USART_CTL0(USART0) |= USART_CTL0_TCIE; // конец передачи снимет DE (USART0_IRQHandler)
    return true;
}

int raw_getc()
{
    if (s_raw_tail == s_raw_head)
        return -1;
    const int c = s_raw_rx[s_raw_tail];
    s_raw_tail  = (s_raw_tail + 1) % s_raw_rx.size();
    return c;
}

uint32_t raw_dropped() { return s_raw_drop; }


uint8_t take_line_alarm()
{
    Lock l;
    const uint8_t e = s_line_event;
    s_line_event    = 0;
    return e;
}

uint8_t take_dropped()
{
    Lock l;
    const uint8_t d = s_dropped;
    s_dropped       = 0;
    return d;
}

} // namespace bus
