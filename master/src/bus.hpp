// Мастер XRbus (doc/xrbus.md): цикл, кадры, разбор ответов, почтовый ящик, замеры.
//
// Время работы:
//   TIMER5 (высший приоритет) — начало цикла: поднять DE и запустить DMA с готовым кадром;
//   USART0 — каждый байт ответа с засечкой счётчика тактов ядра; конец передачи — снять DE;
//   PendSV — разбор ответов прошлого цикла, траектории, следующий кадр (успевает за цикл);
//   фон — команды с ПК и вывод.
#pragma once
#include "core/xrbus_proto.hpp"
#include "motion.hpp"
#include <array>
#include <cstdint>

namespace bus {

inline constexpr unsigned MAX_N = xrbus::MAX_AXES;

struct NodeStat {
    uint32_t ok = 0, missed = 0;
    int32_t  off_min = 0, off_max = 0; // начало ответа против расчётного, нс
    int64_t  off_sum = 0;
    int32_t  ferr_max = 0;             // |положение − прошлое задание|, 1/2²⁰ оборота
};

struct Stat {
    uint32_t cycles = 0, late = 0;     // late — кадр не готов к началу цикла
    uint32_t skipped = 0;              // кадры, не посланные по команде skip
    uint32_t junk = 0;                 // байты, не вошедшие ни в один годный ответ
    uint32_t overrun = 0, ferr = 0;    // ошибки приёма USART
    uint32_t brk = 0;                  // «00» с ошибкой кадра (перепады при смене передатчика), в разбор не идут
    uint32_t work_max = 0;             // длительность PendSV, такты
    uint32_t line_alarm = 0;           // аварий по общей линии J3.3 («0» дольше 1 мс)
    int32_t  start_min = 0, start_max = 0; // начало цикла против расчётного, нс
    std::array<NodeStat, MAX_N> node{};
};

struct Node {
    uint8_t  status = 0;
    bool     seen   = false; // был годный ответ
    int32_t  pos    = 0;     // 1/2²⁰ оборота
    int32_t  target = 0;     // последнее отправленное задание
    uint32_t last_ok = 0;    // номер цикла последнего годного ответа
    int32_t  ferr   = 0;     // задание минус положение на момент ответа (с поправкой на задержку), 1/2²⁰ оборота
};

// Отсчёт для слежения с ПК.
struct Sample {
    uint32_t cycle;
    uint8_t  n;
    std::array<int32_t, MAX_N> target, pos;
    std::array<uint8_t, MAX_N> status;
};

void init();

// Настройка (только при остановленном цикле). false — не подходит.
bool config(unsigned n, uint32_t period_us, uint32_t baud);
unsigned n();
uint32_t period_us();
uint32_t baud();
bool start();
void stop();
bool running();

// Мост держит линию (передатчик включён, «единица») всё время, кроме окон ответов: в паузах
// линия не стоит у порога приёмников. По умолчанию — да.
void set_hold(bool on);
bool hold();
// Не посылать k следующих кадров (их номера пропадают, как при потере на линии): проверка
// прохода узлов по касательной.
void skip(unsigned k);

// Включение узлов (бит k — узел k + 1). Задание включаемого узла уже стоит на его положении.
void set_ena(uint8_t mask);
uint8_t ena();

// Траектории (узел 1…n).
motion::Axis *axis(unsigned node);
// Контур на двух узлах (один на мост); пока идёт — оси узлов ведёт он.
motion::Path &path();
// Внешний источник задания вместо тестовых ходов (grblHAL на мосту). Зовётся из цикла шины
// (PendSV) раз в цикл на каждую ось: get — задание включённого узла (обороты, об/с);
// sync — узел выключен: его положение (источник запоминает сдвиг, чтобы включение было без скачка).
// get получает ещё положение узла из последнего ответа и его ошибку слежения (задание минус
// положение), обороты: по ним grblHAL ищет упор при хоминге без концевиков.
struct Source {
    void (*get)(unsigned axis, double &pos, double &vel, double node_pos, double err);
    void (*sync)(unsigned axis, double node_pos);
};
void set_source(const Source *src);
// Номер текущего цикла (с ним сравнивают Node::last_ok).
uint32_t cycle();
// Изменения траекторий из фона — под этим замком (PendSV не прерывает).
struct Lock {
    Lock();
    ~Lock();
};

// Почтовый ящик: один запрос за раз.
enum class MbxState : uint8_t { idle, busy, done, error, timeout };
bool     mbx_request(uint8_t node, uint8_t op, uint16_t addr, uint16_t val);
MbxState mbx_state();
uint16_t mbx_result();
void     mbx_ack(); // результат прочитан

// Статистика за окно; take — забрать и начать новое.
Stat stat(bool take);
Node node(unsigned node);
// Отсчёты для слежения: каждые div циклов (0 — выкл.).
void set_monitor(uint32_t div);
bool pop_sample(Sample &s);
// Узел выключен мастером: он не вошёл в OP за отведённое время или вышел из него.
uint8_t take_dropped();
// Авария по общей линии J3.3 с прошлого вызова: 0 — нет, 1 — линию держит не мост (авария
// привода), 2 — держит сам мост (sig hold). Все узлы выключены (ENA снят), траектории стоят.
uint8_t take_line_alarm();

// Сырой приём одного цикла: байты и время от начала кадра (нс). Снимается первый цикл с
// пропуском ответа или мусором (miss_only — только с пропуском) после dump_arm().
struct Dump {
    uint32_t cycle = 0;
    uint16_t cnt = 0;
    std::array<uint8_t, 64>  b{};
    std::array<int32_t, 64> t_ns{};
};
void dump_arm(bool miss_only = false);
bool dump_take(Dump &d);

// Сырой обмен для прозрачного режима моста (pass.hpp), только при остановленном цикле: приём —
// в кольцо (кроме перепадов «brk» и эха своей передачи), передача — DMA с DE на время кадра.
// parity: 0 — нет, 1 — нечёт, 2 — чёт (как bParityType в CDC). false — цикл идёт или скорость
// вне пределов.
bool raw_begin(uint32_t baud, uint8_t parity);
void raw_end(); // назад к настройке цикла
bool raw_active();
bool raw_send(const uint8_t *p, unsigned n); // false — прошлая передача ещё идёт
bool raw_busy();
int  raw_getc(); // -1 — нет
uint32_t raw_dropped(); // байты, не влезшие в кольцо

} // namespace bus
