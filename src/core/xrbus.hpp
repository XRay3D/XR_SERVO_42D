// XRbus — узел шины на приводе (doc/xrbus.md): часы шины, достройка задания между кадрами,
// почтовый ящик, состояние для ответа.
//
// Кто что вызывает:
//   reply_slot()  — прерывание по первым двум байтам кадра: есть ли окно ответа и когда;
//   reply()       — по заголовку кадра: готовый ответ (собран после прошлого кадра), его в своё
//                   окно отправит аппаратура (сравнение таймера → DMA);
//   build_reply() — сразу после on_frame(): ответ к следующему окну, в запасной буфер;
//   on_frame()  — низкоприоритетное прерывание (кадр целиком, время его начала): CRC, задание,
//                 почтовый ящик. Быстрый контур его прерывает: разбор с CRC — до 16 мкс;
//   advance()   — быстрый контур, каждый период: приращение задания, 1/2²⁰ оборота;
//   restart()   — быстрый контур при включении мотора по шине;
//   snapshot()  — быстрый контур: состояние привода и положение для ответа;
//   poll()      — фон: запросы почтового ящика (регистры — те же, что у Modbus).
// Время — тики таймера узла (TICK_HZ), счёт по модулю 2³².
#pragma once
#include "xrbus_proto.hpp"
#include "util.hpp"

namespace xrbus {

inline constexpr uint32_t TICK_HZ     = 32'000'000;
// Тракт задания в сборке «шина» считает «шагами» по 1/4096 оборота с долями 1/256 (CmdFilter):
// доля = единица шины, 1/2²⁰ оборота. Параметр Steps/rev в этой сборке не действует.
inline constexpr uint32_t BUS_STEPS_REV = 4096;
static_assert(BUS_STEPS_REV * 256 == UNITS_PER_REV);
inline constexpr int32_t  ALIGN_TOL   = UNITS_PER_REV / 800; // включение — при |задание − положение| ≤ 0,45°
// Общая линия J3.3 (вход и выход PA12, монтажное ИЛИ всех приводов и моста, активный «0»):
// короткий импульс — событие (щуп, концевик): каждый привод защёлкивает положение по спаду;
// «0» дольше LINE_ALARM — авария для всех (её держит привод со своей аварией или мост).
inline constexpr uint32_t LINE_ALARM = TICK_HZ / 1000; // 1 мс
// Спад ближе FALL_DEAD к принятому — не событие: подъём отпущенной линии медленный (подтяжки
// 10 кОм на ёмкость провода), и передача по RS485 в том же кабеле наводит на нём второй спад
// (на плате — через ≈ 15 мкс после спада импульса моста, только в окнах ответов узлов).
inline constexpr uint32_t FALL_DEAD = TICK_HZ / 25'000; // 40 мкс
inline constexpr unsigned LOST_CYCLES = 3;       // столько циклов без кадра — авария
inline constexpr uint32_t PERIOD_MIN  = TICK_HZ / 10'000; // 100 мкс
inline constexpr uint32_t PERIOD_MAX  = TICK_HZ / 100;    // 10 мс
// Между кадрами задание идёт по кубической кривой Эрмита: от положения и наклона в момент
// прихода кадра к положению и наклону из кадра (TARGET, VEL) на конце цикла. За концом отрезка —
// по прямой с наклоном из кадра: следующий кадр принимается целиком только к своему концу (до
// 0,3 цикла при 8 осях и 1 кГц), а один пропавший кадр так проходится без рывка. Дальше —
// стоит (кадров нет; через LOST_CYCLES — авария).
inline constexpr float    EXTRAP_MAX  = 1.35f;
// Подстройка HSI по периоду мастера (он сообщает его в кадрах без запроса ящика).
inline constexpr uint32_t CLOCK_WINDOW  = TICK_HZ;  // уход часов — по засечкам кадров через ~1 с
inline constexpr float    CLOCK_ERR_MAX = 0.05f;    // больше — не верим (период мастера не тот)
// Шаг подстройки и его знак узнаются по отклику: по документам им верить нельзя (RCC HSITRIM на
// плате — около −1 % на шаг вместо обещанных 0,18 %, 16.12.2026). Первый шаг — пробный, одиночный.
inline constexpr float    HSI_GAIN_MIN  = 0.0003f;  // отклик на шаг меньше — подстройка не действует
inline constexpr float    HSI_GAIN_MAX  = 0.03f;
inline constexpr float    CLOCK_DEADBAND = 0.0015f; // пока шаг не известен
inline constexpr int      HSI_STEPS_MAX = 4;        // шагов за одно окно

// Сборка с заданием по шине. На ПК — переключатель для тестов.
#if defined(HOST_BUILD)
inline bool g_host_bus_mode = false;
inline bool bus_mode() { return g_host_bus_mode; }
#elif defined(XR_BUS)
constexpr bool bus_mode() { return true; }
#else
constexpr bool bus_mode() { return false; }
#endif

// Время начала окна ответа узла от начала кадра, тики.
constexpr uint32_t reply_delay(unsigned n, unsigned node)
{
    return static_cast<uint32_t>(static_cast<uint64_t>(reply_offset_bytes(n, node)) * BYTE_NS * TICK_HZ / 1'000'000'000u);
}

class Slave {
public:
    // byte_ticks — длительность байта линии в тиках (10 бит при скорости обмена).
    void config(uint8_t node, uint32_t byte_ticks = TICK_HZ / (BAUD / 10));
    uint8_t node() const { return node_; }

    // По второму байту кадра (HDR) — отвечать ли и когда. Отвечает, только если номер кадра
    // идёт следом за последним разобранным: испорченный заголовок не должен сдвинуть окно на
    // чужое. CRC самого кадра к этому моменту ещё не проверена — ответ из прошлого состояния.
    bool reply_slot(uint8_t hdr, uint32_t t0, uint32_t &at) const;
    // Ответ из текущего состояния — в запасной буфер, затем буферы меняются местами: передача,
    // начатая из прежнего, его дочитает. Возвращает новый ответ.
    std::span<const uint8_t, REPLY_LEN> build_reply();
    std::span<const uint8_t, REPLY_LEN> reply() const { return rbuf_[front_.get()]; }
    // Кадр от SYNC до CRC, t0 — время спада старт-бита SYNC. false — CRC не сошлась.
    bool on_frame(std::span<const uint8_t> frame, uint32_t t0);

    // Быстрый контур: приращение задания к моменту now, 1/2²⁰ оборота.
    int32_t advance(uint32_t now);
    // Включение мотора по шине: задание продолжается от фактического положения pos.
    void restart(int32_t pos);
    // Кадров нет дольше LOST_CYCLES циклов.
    bool lost(uint32_t now) const;
    // Состояние привода для ответа (биты OP, FAULT, IN_POS, CAL) и положение, 1/2²⁰ оборота.
    void snapshot(uint8_t drive_bits, int32_t pos)
    {
        drive_bits_ = drive_bits;
        pos_        = pos;
    }
    // Биты, которые ставит фон (EN, ALIGN).
    void set_app_bits(uint8_t bits) { app_bits_ = bits; }

    // Линия J3.3. Защёлка: положение в момент спада (1/2²⁰ оборота, как POS), время спада от
    // начала последнего принятого кадра (0,1 мкс), номер (растёт на 1 за спад).
    struct Latch {
        uint16_t count = 0;
        int32_t  pos   = 0;
        uint16_t time  = 0;
    };
    // Прерывание засечки начала кадра (спад старт-бита SYNC): время узла. От него — время защёлки.
    void frame_edge(uint32_t t) { edge_t_ = t; }
    // Прерывание спада линии: t — время узла (тики TICK_HZ).
    void line_fall(uint32_t t);
    // Быстрый контур, каждый период после расчёта положения: now — время отсчёта энкодера,
    // pos — положение на этот момент. Без нового спада — только запись отсчёта.
    void line_track(uint32_t now, int32_t pos)
    {
        if (fall_seq_.get() != fall_seen_) [[unlikely]]
            line_latch(now, pos);
        trk_ok_  = true;
        trk_t_   = now;
        trk_pos_ = pos;
    }
    // Фон: now — время узла, low — линия сейчас в «0». Начало «0» — по засечке спада.
    void line_poll(uint32_t now, bool low);
    bool line_alarm() const { return line_alarm_; } // «0» дольше LINE_ALARM
    // Фон: защёлка целиком; ack — мастер её прочёл, бит TP гаснет.
    Latch latch() const;
    void  latch_ack(uint16_t count) { tp_ack_ = count; }

    // Фон.
    void    poll();
    bool    ena() const { return ena_; }     // мастер просит включить узел (и кадры идут)
    bool    active() const { return active_; } // кадры идут
    int32_t target() const { return target_; } // последнее задание из кадра
    int32_t position() const { return pos_; }  // фактическое положение (из snapshot)
    // Фон раз в миллисекунду: кадров нет дольше LOST_CYCLES циклов — узел в INIT.
    void    tick_ms(uint32_t now);
    float   period() const { return period_; } // оценка цикла мастера, тики; 0 — не знаем
    // Фон: часы узла против кварца мастера. Раз в CLOCK_WINDOW — сколько шагов подстройки HSI
    // сделать, 0 — не нужно или не по чему. Сделанные (с учётом пределов) — в clock_applied().
    int     clock_tick();
    void    clock_applied(int steps);
    float   hsi_gain() const { return gain_; } // отклик часов на шаг подстройки, доля; 0 — не известен
    uint32_t nominal_ns() const { return nominal_ns_; } // период мастера по его слову, нс; 0 — не сообщён
    float   clock_err() const { return clock_err_; }   // уход часов узла: + — спешат, доля

    // Счётчики для отладки.
    uint32_t frames = 0, bad_frames = 0, missed = 0;

private:
    struct Staged { // кадр, переданный быстрому контуру
        uint32_t t0;
        int32_t  target;
        int16_t  vel;
    };

    uint8_t  node_ = 1;
    uint32_t byte_ticks_ = TICK_HZ / (BAUD / 10);
    // Приём (пишет прерывание приёма).
    Shared<uint32_t> seq_;      // счётчик принятых кадров узла
    Staged   staged_{};
    bool     ena_ = false, active_ = false;
    int32_t  target_ = 0;
    uint32_t last_rx_t0_ = 0;
    uint32_t edge_t_ = 0;        // засечка начала последнего кадра (прерывание, ещё до разбора)
    uint32_t nominal_ns_ = 0;    // период мастера из кадров без запроса ящика
    std::array<std::array<uint8_t, REPLY_LEN>, 2> rbuf_{};
    Shared<uint8_t> front_{ 0 };
    Shared<uint8_t> last_seq_{ 0xFF }; // номер последнего разобранного кадра; 0xFF — не было
    // Почтовый ящик: запрос (пишет прерывание) и итог (пишет фон).
    Mailbox  req_{};
    bool     req_new_ = false;
    bool     mbx_flag_ = false, mbx_err_ = false;
    uint16_t mbx_val_ = 0;
    // Состояние привода (пишет быстрый контур и фон).
    uint8_t  drive_bits_ = 0, app_bits_ = 0;
    void     line_latch(uint32_t now, int32_t pos);
    int32_t  pos_ = 0;
    // Линия J3.3: спад (пишет прерывание), отслеживание и защёлка (быстрый контур), подтверждение (фон).
    Shared<uint32_t> fall_seq_;
    uint32_t fall_t_ = 0;
    bool     fall_any_ = false;
    uint16_t fall_rel_ = 0;
    uint32_t fall_seen_ = 0;
    bool     trk_ok_ = false;    // есть прошлый отсчёт
    uint32_t trk_t_ = 0;
    int32_t  trk_pos_ = 0;
    bool     low_ = false, line_alarm_ = false; // фон
    uint32_t low_since_ = 0, poll_seq_ = 0;
    Shared<uint16_t> tp_count_;
    uint32_t tp_into_ = 0, tp_span_ = 0; // спад через into тиков после отсчёта p0, следующий — через span (0 — без прямой)
    int32_t  tp_p0_ = 0, tp_p1_ = 0;
    uint16_t tp_time_ = 0;
    uint16_t tp_ack_ = 0;
    // Быстрый контур: отрезок задания и часы.
    uint32_t seen_ = 0;          // последний обработанный seq_
    bool     have_ = false;      // задание есть
    uint32_t seg_t0_ = 0, last_t0_ = 0;
    int32_t  prev_ = 0, cur_ = 0, fed_ = 0;
    // Отрезок от prev_: d(f) = f·(c1 + f·(c2 + f·c3)) — кривая Эрмита с наклонами m0 = c1 и m1_
    // на концах (1/2²⁰ оборота за цикл), коэффициенты считаются при приёме кадра; dlt_ = cur_ − prev_.
    float    c1_ = 0.0f, c2_ = 0.0f, c3_ = 0.0f, m1_ = 0.0f, dlt_ = 0.0f;
    float    period_ = 0.0f;     // тики
    float    inv_period_ = 0.0f;
    // Часы (фон): окно оценки ухода и поправка окон ответа.
    bool     ref_ok_ = false;
    uint32_t ref_t0_ = 0;
    float    clock_err_ = 0.0f;
    float    slot_scale_ = 1.0f; // тиков узла на тик мастера (окна ответа — по часам мастера)
    float    gain_ = 0.0f;       // отклик на шаг подстройки
    float    err_before_ = 0.0f; // уход до последнего шага
    int      pending_ = 0;       // последний шаг, отклик на который ещё не измерен
    bool     trim_dead_ = false; // подстройка не действует

    struct Point {
        int32_t pos;   // задание
        float   slope; // наклон, 1/2²⁰ оборота за цикл
    };
    float   phase(uint32_t t) const; // доля цикла от начала отрезка, с пределом достройки
    int32_t at(uint32_t t) const;    // задание в момент t
    Point   eval(uint32_t t) const;  // задание и наклон в момент t
};

extern Slave g_xrbus;

} // namespace xrbus
