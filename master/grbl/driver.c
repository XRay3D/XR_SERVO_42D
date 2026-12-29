/*
  driver.c — драйвер grblHAL для моста XRbus (GD32F303CGT6).

  Приводы — узлы шины XRbus, а не шаговые драйверы: шагов наружу нет. Ядро grblHAL считает
  «виртуальные» шаги по своему таймеру, драйвер достраивает их по времени и раз в цикл шины
  отдаёт положение и скорость каждой оси в кадр (обороты вала). Поток GRBL — первый порт USB
  моста, второй остаётся прозрачным портом RS485.

  Часть проекта XR_SERVO_42D. Связывается с ядром grblHAL и потому распространяется на условиях
  GNU General Public License версии 3 или (по вашему выбору) более поздней:
  https://www.gnu.org/licenses/gpl-3.0.html. Программа поставляется БЕЗ КАКИХ-ЛИБО ГАРАНТИЙ.
*/
#include "hal.h"
#include "nvs_buffer.h"
#include "gcode.h"
#include "machine_limits.h"
#include "planner.h"
#include "protocol.h"
#include "state_machine.h"
#include "stepper.h"
#include "system.h"

#include "gd32f30x.h"
#include "gd32f30x_rcu.h"
#include "gd32f30x_timer.h"

#include "xr_port.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// Виртуальных шагов на оборот вала. Между шагами положение достраивается по времени, так что
// число задаёт не плавность, а наибольшую частоту шагов: 3200 на 1000 об/мин — 53 кГц.
// В настройках GRBL шаги на мм = XR_STEPS_PER_REV / (мм на оборот винта).
#define XR_STEPS_PER_REV 3200

// Таймер шагов — TIMER1 (16 бит, 100 МГц): делитель 5 → 20 МГц, для редких шагов — ещё ×4 и ×16.
#define STEP_TIMER       TIMER1
#define STEP_TIMER_DIV   5u
#define STEP_TIMER_HZ    (XR_CPU_HZ / STEP_TIMER_DIV)
#define PRIO_STEP        3u // ниже прерываний цикла шины (0, 1), выше сборки кадра (PendSV, 4)

// ---------------------------------------------------------------- время

static volatile uint32_t delay_ms_left;
static void (*volatile delay_callback)(void);

// Миллисекундный тик платы (SysTick, board.cpp).
void board_tick_hook (void)
{
    if(delay_ms_left && --delay_ms_left == 0 && delay_callback) {
        void (*cb)(void) = delay_callback;
        delay_callback = NULL;
        cb();
    }
}

static void driver_delay_ms (uint32_t ms, delay_callback_ptr callback)
{
    if(ms) {
        delay_callback = callback;
        delay_ms_left = ms;
        if(!callback)
            while(delay_ms_left)
                grbl.on_execute_delay(state_get());
    } else if(callback)
        callback();
}

static uint32_t get_elapsed_ticks (void)
{
    return xr_millis();
}

// ---------------------------------------------------------------- поток: первый порт USB

#define RX_SIZE 1024u // степень двойки

static struct {
    volatile uint16_t head, tail;
    bool overflow, backup;
    uint8_t data[RX_SIZE];
} rx;

static enqueue_realtime_command_ptr enqueue_realtime_command = protocol_enqueue_realtime_command;

// Авария шины для ядра: узел в аварии, узел пропал, общая линия в «0». Событие запоминается до
// сброса GRBL (Ctrl-X): он перевзводит узлы (ENA аварийным — снять и подать снова) и снимает
// событие; если причина осталась, авария повторится — после FAULT_HOLDOFF_MS.
#define FAULT_HOLDOFF_MS 50u
static volatile bool fault_latch;
static uint32_t fault_holdoff; // до этого момента (мс) новые аварии не запоминаются

static void overload_clear (void);

static bool usb_rt_filter (uint8_t c)
{
    if(c == CMD_RESET && fault_latch) {
        xr_axes_rearm();
        fault_holdoff = xr_millis() + FAULT_HOLDOFF_MS;
        fault_latch = false;
        overload_clear();
    }

    return enqueue_realtime_command(c);
}

// Байты с USB — в буфер GRBL; команды реального времени (?, !, ~, Ctrl-X…) исполняются сразу.
//
// Пока держится авария (мотора, шины, перегрузка) или критическая тревога ядра (пределы), строки
// G-кода отбрасываются и остаются БЕЗ ОТВЕТА — как у классического GRBL, который при такой
// тревоге до сброса не отвечает вовсе. Ядро grblHAL на каждую строку отвечает error:9, и
// отправитель, которому велено ошибки пропускать (Candle: «Игнорировать ошибки при отправке
// файла»), прогоняет программу до конца (23.12.2026). Без ответа он встаёт: буфер «занят».
// Строки, начинающиеся с «$» ($X, $XR, $XRLOG…), проходят как обычно.
static void usb_pump (void)
{
    static bool line_start = true, line_cmd, line_drop;
    int c;

    xr_poll();
    while(((rx.head + 1u) & (RX_SIZE - 1u)) != rx.tail && (c = xr_usb_getc()) >= 0) {
        if(usb_rt_filter((uint8_t)c))
            continue;

        const bool eol = c == ASCII_LF || c == ASCII_CR;
        if(!eol) {
            if(line_start && c != ' ') {
                line_start = false;
                line_cmd = c == '$';
            }
            // Строка могла начаться до аварии — её остаток тоже не нужен.
            if(!line_start && !line_cmd && (fault_latch || sys.blocking_event))
                line_drop = true;
        }
        if(!line_drop) {
            rx.data[rx.head] = (uint8_t)c;
            rx.head = (uint16_t)((rx.head + 1u) & (RX_SIZE - 1u));
        }
        if(eol) {
            line_start = true;
            line_cmd = line_drop = false;
        }
    }
}

static int32_t usb_getc (void)
{
    usb_pump();
    if(rx.tail == rx.head)
        return SERIAL_NO_DATA;

    uint8_t c = rx.data[rx.tail];
    rx.tail = (uint16_t)((rx.tail + 1u) & (RX_SIZE - 1u));

    return (int32_t)c;
}

static uint16_t usb_rx_free (void)
{
    return (uint16_t)((RX_SIZE - 1u) - ((rx.head - rx.tail) & (RX_SIZE - 1u)));
}

static void usb_rx_flush (void)
{
    rx.tail = rx.head;
}

static void usb_rx_cancel (void)
{
    rx.data[rx.head] = ASCII_CAN;
    rx.tail = rx.head;
    rx.head = (uint16_t)((rx.head + 1u) & (RX_SIZE - 1u));
}

static void usb_write_n (const uint8_t *s, uint16_t length)
{
    while(length) {
        unsigned n = xr_usb_tx_free();
        if(n == 0) {
            if(!xr_usb_open()) // никто не читает — не висеть
                return;
            xr_poll();
            if(!hal.stream_blocking_callback())
                return;
            continue;
        }
        if(n > length)
            n = length;
        xr_usb_write((const char *)s, n);
        s += n;
        length = (uint16_t)(length - n);
    }
    xr_poll();
}

static void usb_write_s (const char *s)
{
    usb_write_n((const uint8_t *)s, (uint16_t)strlen(s));
}

static bool usb_putc (const uint8_t c)
{
    usb_write_n(&c, 1);
    return true;
}

static bool usb_suspend (bool suspend)
{
    (void)suspend;
    return false;
}

static bool usb_enqueue_rt (uint8_t c)
{
    return enqueue_realtime_command(c);
}

static enqueue_realtime_command_ptr usb_set_rt_handler (enqueue_realtime_command_ptr handler)
{
    enqueue_realtime_command_ptr prev = enqueue_realtime_command;

    if(handler)
        enqueue_realtime_command = handler;

    return prev;
}

static bool usb_connected (void)
{
    return xr_usb_open();
}

static const io_stream_t *usb_stream (void)
{
    static const io_stream_t stream = {
        .type = StreamType_Serial,
        .state.is_usb = On,
        .is_connected = usb_connected,
        .read = usb_getc,
        .write = usb_write_s,
        .write_char = usb_putc,
        .write_n = usb_write_n,
        .enqueue_rt_command = usb_enqueue_rt,
        .get_rx_buffer_free = usb_rx_free,
        .reset_read_buffer = usb_rx_flush,
        .cancel_read_buffer = usb_rx_cancel,
        .suspend_read = usb_suspend,
        .set_enqueue_rt_handler = usb_set_rt_handler
    };

    return &stream;
}

// ---------------------------------------------------------------- настройки моста (значения)

// $450 — пускать цикл шины при включении; $451…$453 — шаг винта осей X, Y, Z, мм на оборот вала;
// $454 — оси, у которых хоминг идёт по мотору (в упор), а не по концевику; $455 — порог ошибки
// слежения для него, градусы вала; $456 — сколько миллисекунд вал должен простоять с такой ошибкой;
// $457 — оси, у которых точка хоминга — верх машинных координат (длина хода), а ноль — у
// противоположного края; $458 — оси с защитой от перегрузки в движении, $459 — на сколько
// миллиметров отходить назад по траектории при её срабатывании.
typedef struct {
    float mm_per_rev[N_AXIS];
    uint8_t autostart;
    uint8_t home_by_motor;
    float stall_deg;
    float stall_ms;
    uint8_t home_at_max;
    uint8_t overload_axes;
    float retract_mm;
} xr_settings_t;

// Размер прежнего набора настроек (до $458, $459): сохранённые им данные читаются как есть,
// новые поля получают значения по умолчанию.
#define XR_SETTINGS_V1_SIZE 28u
_Static_assert(offsetof(xr_settings_t, retract_mm) == XR_SETTINGS_V1_SIZE, "xr_settings_t layout");

static xr_settings_t xr_settings;

// ---------------------------------------------------------------- оси: виртуальные шаги → шина

typedef struct {
    volatile int32_t count;     // шаги со знаком
    volatile uint32_t t_step;   // такты ядра: момент последнего шага
    volatile uint32_t interval; // такты ядра между шагами оси в текущем отрезке; 0 — стоит
    volatile int32_t dir;       // +1, −1
    double offset;              // положение узла минус положение GRBL, обороты
} vaxis_t;

static vaxis_t vaxis[N_AXIS];
static volatile uint32_t vseq;      // нечётное — шаги сейчас меняются (таймер шагов выше PendSV)
static uint32_t tick_cycles;        // период таймера шагов, такты ядра

// Положение оси по GRBL, обороты, и скорость, об/с. Между шагами — прямая по времени: шаг
// «делается» за расчётный интервал до следующего, то есть положение идёт к только что
// сосчитанному шагу и на остановке совпадает с координатой GRBL точно (отставание — один шаг
// по времени: на 50 кГц — 20 мкс).
static void vaxis_now (unsigned axis, double *pos, double *vel)
{
    const vaxis_t *a = &vaxis[axis];
    uint32_t s, t, iv;
    int32_t c, d;

    do {
        s = vseq;
        c = a->count;
        t = a->t_step;
        iv = a->interval;
        d = a->dir;
    } while(s != vseq || (s & 1u));

    double frac = 0.0, v = 0.0;
    if(iv) {
        const uint32_t el = xr_cycles() - t;
        if(el < iv) {
            frac = (double)el / (double)iv - 1.0;
            v = (double)XR_CPU_HZ / (double)iv;
        } else if(el < 2u * iv)
            v = (double)XR_CPU_HZ / (double)iv; // шаг запаздывает: отрезок кончается, ось тормозит
    }

    *pos = ((double)c + (double)d * frac) / (double)XR_STEPS_PER_REV;
    *vel = (double)d * v / (double)XR_STEPS_PER_REV;
}

// Хоминг по мотору (без концевика): ось идёт в упор, вал встаёт, задание уходит вперёд — ошибка
// слежения растёт. Больше порога — «концевик сработал»: задание оси тут же подтягивается к валу
// (мотор перестаёт давить, нулём становится точка касания). «Концевик отпущен» — когда вал
// отошёл от точки касания на STALL_RELEASE. Порог должен быть ниже защиты самого привода
// (Err limit, по умолчанию 3,6° за 100 мс), иначе привод уйдёт в аварию раньше.
//
// Одной ошибки мало: у оси с тугим ходом она и в движении бывает в несколько градусов
// (22.12.2026, ось Y: до 3° при 0,02° у X — ложное срабатывание посреди хода). Упор — когда
// ошибка держится выше порога $456 миллисекунд подряд, а вал за это время прошёл малую долю
// того, что прошло задание. Время нужно больше, чем ось с залипанием трогается с места (у оси Y
// 4 мс не хватило: ошибка переходит порог, пока вал ещё стоит на старте), — в упоре вал стоит
// сколько угодно. Плата за время — мотор успевает надавить на упор сильнее.
#define STALL_RELEASE    0.02   // обороты
#define STALL_CYCLE_MS   0.5f   // цикл шины, мс (xr_port.cpp)
#define STALL_MOVE_SHARE 0.3    // вал прошёл не больше этой доли хода задания…
#define STALL_MOVE_EPS   0.0003 // …плюс шум положения, обороты
#define STALL_ASKED_MIN  0.012  // …а задание за это время ушло не меньше чем на столько, обороты

typedef struct {
    uint32_t n;            // циклов подряд с ошибкой выше порога
    int sign;              // знак ошибки на этом отрезке (защита от перегрузки следит в обе стороны)
    double node0, target0; // положение вала и задание в начале этого отрезка, обороты
} stall_t;

static volatile uint8_t stall_armed; // оси, у которых сейчас ищется упор (идёт цикл хоминга)
static volatile uint8_t stalled;     // «концевик» оси сработал
static double stall_pos[N_AXIS];     // положение вала в момент срабатывания, обороты
static double stall_threshold;       // порог ошибки слежения, обороты
static volatile uint8_t stall_neg;   // оси, у которых подход к упору идёт в минус по валу
static uint32_t stall_cycles = 40;   // столько циклов подряд ошибка должна быть выше порога
static stall_t stall[N_AXIS];

// Журнал поиска упора (команда $XRLOG): последние события — срабатывание (T), отказ «вал ещё
// идёт» (M) и отпускание (R) при хоминге, перегрузка в движении (O) и отказ «ось отстала, но
// идёт» (N) — с положением вала, ошибкой и ходом вала и задания за время наблюдения, обороты.
typedef struct {
    uint32_t ms;
    char what;
    uint8_t axis;
    float node, err, moved, asked;
} stall_log_t;

#define STALL_LOG_N 24u
static stall_log_t stall_log[STALL_LOG_N];
static volatile uint32_t stall_log_n;

static void stall_note (char what, unsigned axis, double node, double err, double moved, double asked)
{
    stall_log_t *e = &stall_log[stall_log_n % STALL_LOG_N];

    e->ms = xr_millis();
    e->what = what;
    e->axis = (uint8_t)axis;
    e->node = (float)node;
    e->err = (float)err;
    e->moved = (float)moved;
    e->asked = (float)asked;
    stall_log_n++;
}

// ---- Перегрузка в движении ($458, $459). Тот же признак, что у упора при хоминге (ошибка
// слежения держится, вал стоит, задание уходит), но в обычном движении и в обе стороны: ось во
// что-то упёрлась. Тогда: задание упёршейся оси сразу подтягивается к валу (мотор перестаёт
// давить), движение обрывается тревогой («авария мотора»), и все оси отходят назад по
// пройденной траектории на $459 мм. Координаты GRBL после этого верны — хоминг не нужен.
//
// Траектория — «крошки»: положения осей в виртуальных шагах через каждые HIST_STEP_MM пути.
#define HIST_N        64u
#define HIST_STEP_MM  0.02f
#define OVL_RATE_MM_S 5.0f   // скорость отхода по траектории
// Признак строже, чем при хоминге: там ось идёт в упор ровно и медленно, а в работе ось с тугим
// ходом на разворотах мелких дуг отстаёт и догоняет. 23.12.2026 ось Y остановила программу, пройдя
// за 20 мс треть хода задания (0,0043 из 0,0133 оборота, ошибка 4,4°); настоящий упор — вал стоит
// (X в упор: 0,0001 из 0,0243; Z в стол: 0,0003 из 0,0814).
#define OVL_MOVE_SHARE 0.1   // вал прошёл не больше этой доли хода задания…
#define OVL_ASKED_MIN  0.02  // …а задание ушло не меньше чем на столько, обороты

typedef enum { OVL_IDLE = 0, OVL_HIT, OVL_RETRACT, OVL_DONE } ovl_state_t;

static int32_t hist[HIST_N][N_AXIS];
static volatile uint32_t hist_n;      // записано крошек всего (кольцо — последние HIST_N)
static int32_t hist_last[N_AXIS];
static uint32_t hist_t;               // такты ядра: когда смотрели в прошлый раз
static float mm_per_count[N_AXIS];    // миллиметров на виртуальный шаг

static volatile ovl_state_t ovl_state;
static volatile uint8_t ovl_axis;     // на какой оси сработало (бит)
static double ovl_shift[N_AXIS];      // на сколько задание подтянуто к валу, обороты

// Раз в цикл шины: если путь от прошлой крошки набрался — новая.
static void hist_record (void)
{
    int32_t c[N_AXIS];
    float d2 = 0.0f;

    for(unsigned i = 0; i < N_AXIS; i++) {
        c[i] = vaxis[i].count;
        const float d = (float)(c[i] - hist_last[i]) * mm_per_count[i];
        d2 += d * d;
    }
    if(d2 >= HIST_STEP_MM * HIST_STEP_MM) {
        int32_t *h = hist[hist_n % HIST_N];
        for(unsigned i = 0; i < N_AXIS; i++)
            h[i] = hist_last[i] = c[i];
        hist_n++;
    }
}

// ---- Привязка машинных координат к энкодерам. После хоминга для каждой оси запоминается, где
// по счёту узла (положение вала, обороты; узел считает обороты, пока включено его питание) лежит
// машинный ноль. Дальше координата оси — это положение вала относительно этой точки, а не счёт
// выданных шагов: после аварии, обрыва движения, выключения моторов и отвода оси рукой координаты
// GRBL берутся из энкодеров, хоминг заново не нужен. Привязка живёт до выключения питания
// привода или моста: узел, пропавший с шины дольше REF_GONE_MS (перезапуск привода — не меньше
// 400 мс окна загрузчика), или останов цикла шины её снимают, и ось снова требует хоминга.
#define REF_GONE_MS 150u
#define REF_POLL_MS 20u

static volatile uint8_t ref_valid;  // оси с привязкой
static volatile uint8_t ref_lost;   // привязка только что снята — сообщить
static double ref_zero[N_AXIS];     // положение вала в машинном нуле, обороты
static int8_t ref_sign[N_AXIS];     // знак «шаг GRBL → вал» ($3) на момент привязки
static uint32_t ref_seen[N_AXIS];   // мс: когда узел последний раз был на связи

static inline int32_t axis_sign (unsigned axis)
{
    return (settings.steppers.dir_invert.mask >> axis) & 1u ? -1 : 1;
}

static void source_get (unsigned axis, double *pos, double *vel, double node_pos, double err)
{
    if(axis < N_AXIS) {
        const uint8_t bit = (uint8_t)(1u << axis);
        vaxis_t *a = &vaxis[axis];

        vaxis_now(axis, pos, vel);
        *pos += a->offset;

        if(stall_armed & bit) {
            if(stalled & bit) {
                if(node_pos - stall_pos[axis] > STALL_RELEASE || stall_pos[axis] - node_pos > STALL_RELEASE) {
                    stalled &= (uint8_t)~bit;
                    stall_note('R', axis, node_pos, err, 0.0, 0.0);
                }
            } else if(stall_neg & bit ? err < -stall_threshold : err > stall_threshold) {
                // Только в сторону подхода: на отходе от упора ось тоже может залипнуть, и
                // «упор» там сдвинул бы привязку оси (22.12.2026: координата разошлась с валом
                // на длину отхода).
                stall_t *st = &stall[axis];
                if(st->n == 0) {
                    st->node0 = node_pos;
                    st->target0 = *pos;
                }
                const double asked = *pos > st->target0 ? *pos - st->target0 : st->target0 - *pos;
                // Решать — когда прошло время и задание ушло достаточно далеко: на медленном
                // подходе ось с рывками замирает на десятки миллисекунд и срывается дальше.
                if(++st->n >= stall_cycles && asked >= STALL_ASKED_MIN) {
                    const double moved = node_pos > st->node0 ? node_pos - st->node0 : st->node0 - node_pos;
                    st->n = 0;
                    if(moved <= STALL_MOVE_SHARE * asked + STALL_MOVE_EPS) {
                        a->offset -= err;
                        *pos -= err;
                        stall_pos[axis] = node_pos;
                        stalled |= bit;
                        stall_note('T', axis, node_pos, err, moved, asked);
                    } else
                        stall_note('M', axis, node_pos, err, moved, asked);
                }
            } else
                stall[axis].n = 0;
        } else if(stall_armed == 0 && ovl_state == OVL_IDLE) {
            // Крошки пути — раз в цикл шины (первый вызов цикла), пока идёт обычная работа.
            const uint32_t now = xr_cycles();
            if(now - hist_t > XR_CPU_HZ / 4000u) {
                hist_t = now;
                hist_record();
            }
            if((xr_settings.overload_axes & bit) && (err > stall_threshold || err < -stall_threshold)) {
                stall_t *st = &stall[axis];
                const int sign = err > 0.0 ? 1 : -1;
                if(st->n == 0 || st->sign != sign) {
                    st->n = 0;
                    st->sign = sign;
                    st->node0 = node_pos;
                    st->target0 = *pos;
                }
                const double asked = *pos > st->target0 ? *pos - st->target0 : st->target0 - *pos;
                if(++st->n >= stall_cycles && asked >= OVL_ASKED_MIN) {
                    const double moved = node_pos > st->node0 ? node_pos - st->node0 : st->node0 - node_pos;
                    st->n = 0;
                    if(moved <= OVL_MOVE_SHARE * asked + STALL_MOVE_EPS) {
                        a->offset -= err;
                        *pos -= err;
                        ovl_shift[axis] -= err;
                        ovl_axis = bit;
                        ovl_state = OVL_HIT;
                        stall_note('O', axis, node_pos, err, moved, asked);
                    } else
                        stall_note('N', axis, node_pos, err, moved, asked);
                }
            } else
                stall[axis].n = 0;
        }
    }
}

static void source_sync (unsigned axis, double node_pos)
{
    if(axis < N_AXIS) {
        double p, v;
        vaxis_now(axis, &p, &v);
        vaxis[axis].offset = node_pos - p;
    }
}

static const xr_source_t source = { source_get, source_sync };

// Пока идёт отход после перегрузки, узлы остаются включёнными: ядро при тревоге снимает питание
// с моторов (сразу или через $1 миллисекунд) — его просьба запоминается и исполняется после отхода.
static volatile bool ena_deferred;
static volatile uint8_t ena_wanted;

static void stepperEnable (axes_signals_t enable, bool hold)
{
    (void)hold;
    // Биты — «включить ось»; инверсия $4 относится к уровню на выводе, которого здесь нет.
    if(ovl_state == OVL_HIT || ovl_state == OVL_RETRACT) {
        ena_wanted = (uint8_t)enable.mask;
        ena_deferred = true;
    } else
        xr_axes_enable((uint8_t)enable.mask);
}

static void stepperCyclesPerTick (uint32_t cycles_per_tick)
{
    // Шаг не чаще 100 кГц: цикл шины и разбор ответов должны успевать.
    if(cycles_per_tick < STEP_TIMER_HZ / 100000u)
        cycles_per_tick = STEP_TIMER_HZ / 100000u;

    if(cycles_per_tick < (1u << 16)) {
        TIMER_PSC(STEP_TIMER) = STEP_TIMER_DIV - 1u;
        tick_cycles = cycles_per_tick * STEP_TIMER_DIV;
    } else if(cycles_per_tick < (1u << 18)) {
        TIMER_PSC(STEP_TIMER) = (STEP_TIMER_DIV << 2) - 1u;
        cycles_per_tick >>= 2;
        tick_cycles = cycles_per_tick * (STEP_TIMER_DIV << 2);
    } else {
        if(cycles_per_tick >= (1u << 20))
            cycles_per_tick = (1u << 20) - 1u;
        TIMER_PSC(STEP_TIMER) = (STEP_TIMER_DIV << 4) - 1u;
        cycles_per_tick >>= 4;
        tick_cycles = cycles_per_tick * (STEP_TIMER_DIV << 4);
    }
    TIMER_CAR(STEP_TIMER) = cycles_per_tick - 1u;
}

static void stepperWakeUp (void)
{
    hal.stepper.enable((axes_signals_t){AXES_BITMASK}, false);
    stepperCyclesPerTick(STEP_TIMER_HZ / 500u); // первый шаг — через ~2 мс
    TIMER_SWEVG(STEP_TIMER) = TIMER_SWEVG_UPG;
    TIMER_INTF(STEP_TIMER) = 0;
    TIMER_DMAINTEN(STEP_TIMER) = TIMER_DMAINTEN_UPIE;
    TIMER_CTL0(STEP_TIMER) |= TIMER_CTL0_CEN;
}

// Направления осей по битам ядра (бит — ход в минус) с учётом инверсии $3: выводов DIR нет,
// инверсия меняет знак счёта виртуальных шагов, то есть сторону вращения вала.
static void vaxis_set_dir (axes_signals_t dir_out)
{
    const uint8_t bits = (uint8_t)(dir_out.bits ^ settings.steppers.dir_invert.mask);

    for(unsigned i = 0; i < N_AXIS; i++)
        vaxis[i].dir = (bits >> i) & 1u ? -1 : 1;
}

static void stepperGoIdle (bool clear_signals)
{
    TIMER_DMAINTEN(STEP_TIMER) = 0;
    TIMER_CTL0(STEP_TIMER) &= ~TIMER_CTL0_CEN;

    // «Сбросить выходы шага и направления»: ядро перед пуском движения обнуляет у себя
    // направления (st_wake_up) и о смене потом сообщает только относительно нуля. Без сброса
    // здесь ход в плюс после хода в минус считался в минус (22.12.2026: ось ушла на 4 оборота).
    if(clear_signals)
        vaxis_set_dir((axes_signals_t){0});
}

// Зовётся ядром из прерывания таймера шагов на каждый тик: какие оси шагают и куда.
static void stepperPulseStart (stepper_t *stepper)
{
    if(stepper->dir_changed.bits) {
        stepper->dir_changed.bits = 0;
        vaxis_set_dir(stepper->dir_out);
    }

    if(stepper->step_out.bits) {
        const uint32_t now = xr_cycles();
        vseq++;
        for(unsigned i = 0; i < N_AXIS; i++) {
            if((stepper->step_out.bits >> i) & 1u) {
                vaxis_t *a = &vaxis[i];
                const uint32_t n = stepper->steps.value[i];
                a->count += a->dir;
                a->t_step = now;
                // Ось делает n шагов из step_event_count тиков отрезка.
                a->interval = n ? (uint32_t)(((uint64_t)tick_cycles * stepper->step_event_count) / n) : 0u;
            }
        }
        vseq++;
    }
}

void TIMER1_IRQHandler (void)
{
    TIMER_INTF(STEP_TIMER) = ~TIMER_INTF_UPIF;
    hal.stepper.interrupt_callback();
}

// ---------------------------------------------------------------- входы и выходы (пока нет)

// Ядро зовёт это в начале цикла хоминга (homing_cycle — его оси) и в конце (ноль).
static bool limits_hard; // жёсткие пределы включены ($21) и хоминг не идёт

static void limitsEnable (bool on, axes_signals_t homing_cycle)
{
    limits_hard = on && homing_cycle.mask == 0;
    ref_valid &= (uint8_t)~homing_cycle.mask; // эти оси привязываются заново

    const uint8_t arm = (uint8_t)(homing_cycle.mask & xr_settings.home_by_motor);
    if(arm == 0)
        stalled = 0;
    for(unsigned i = 0; i < N_AXIS; i++)
        stall[i].n = 0;
    // Сторона подхода по валу: хоминг идёт в плюс GRBL, если бит оси в $23 не стоит; $3 меняет
    // сторону вращения вала.
    stall_neg = (uint8_t)(settings.homing.dir_mask.mask ^ settings.steppers.dir_invert.mask);
    stall_threshold = (double)xr_settings.stall_deg / 360.0;
    stall_cycles = (uint32_t)(xr_settings.stall_ms / STALL_CYCLE_MS);
    if(stall_cycles < 2)
        stall_cycles = 2;
    stall_armed = arm;
}

// Оси с хомингом по мотору: «концевик» — упор, найденный по ошибке слежения (только пока идёт
// хоминг). Остальные оси — выводы моста: замкнут на землю = сработал, $5 — инверсия.
static limit_signals_t limitsGetState (void)
{
    limit_signals_t signals = {0};
    const uint8_t motor = xr_settings.home_by_motor;

    signals.min.mask = (uint8_t)((((xr_limit_pins() ^ settings.limits.invert.mask) & ~motor) | (stalled & motor)) & AXES_BITMASK);

    return signals;
}

// Авария шины — для GRBL «авария мотора» (блокирует всё, пока не снята сбросом).
static control_signals_t systemGetState (void)
{
    control_signals_t signals = {0};

    signals.motor_fault = fault_latch;

    return signals;
}

static void coolantSetState (coolant_state_t mode)
{
    (void)mode;
}

static coolant_state_t coolantGetState (void)
{
    return (coolant_state_t){0};
}

// ---------------------------------------------------------------- прочее

static void bitsSetAtomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    __disable_irq();
    *ptr |= bits;
    __enable_irq();
}

static uint_fast16_t bitsClearAtomic (volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
    __disable_irq();
    uint_fast16_t prev = *ptr;
    *ptr &= ~bits;
    __enable_irq();

    return prev;
}

static uint_fast16_t valueSetAtomic (volatile uint_fast16_t *ptr, uint_fast16_t value)
{
    __disable_irq();
    uint_fast16_t prev = *ptr;
    *ptr = value;
    __enable_irq();

    return prev;
}

static void irq_enable (void)
{
    __enable_irq();
}

static void irq_disable (void)
{
    __disable_irq();
}

static bool nvs_read (uint8_t *dest)
{
    return xr_nvs_read(dest, hal.nvs.size);
}

static bool nvs_write (uint8_t *source)
{
    const bool ok = xr_nvs_write(source, hal.nvs.size);

    // На время записи цикл шины стоял — для привязки осей это не пропажа узлов.
    for(unsigned i = 0; i < N_AXIS; i++)
        ref_seen[i] = xr_millis();

    return ok;
}

// Фон GRBL: USB (в том числе команды реального времени, пока ядро занято), прозрачный порт,
// аварии узлов.
static on_execute_realtime_ptr on_execute_realtime;

// ---- Отход по траектории после перегрузки: главный цикл, когда движение уже оборвано.

static struct {
    uint32_t t0;                 // мс: начало отхода
    unsigned n;                  // точек пути: pts[0] — где встали, дальше — крошки назад
    float total;                 // длина отхода, мм
    float dist[HIST_N + 1];      // путь от pts[0] до точки, мм
    int32_t pts[HIST_N + 1][N_AXIS];
} retr;

static void vaxis_put (const int32_t *c)
{
    __disable_irq();
    for(unsigned i = 0; i < N_AXIS; i++) {
        vaxis[i].count = c[i];
        vaxis[i].interval = 0;
    }
    __enable_irq();
}

// Путь назад: от текущей точки по крошкам, пока не наберётся $459 мм (последний кусок обрезается).
static void overload_begin (void)
{
    const float want = xr_settings.retract_mm;
    const uint32_t have = hist_n < HIST_N ? hist_n : HIST_N;
    float cum = 0.0f;

    for(unsigned i = 0; i < N_AXIS; i++)
        retr.pts[0][i] = vaxis[i].count;
    retr.dist[0] = 0.0f;
    retr.n = 1;

    for(uint32_t k = 0; k < have && cum < want; k++) {
        const int32_t *h = hist[(hist_n - 1u - k) % HIST_N], *prev = retr.pts[retr.n - 1];
        float d2 = 0.0f;
        for(unsigned i = 0; i < N_AXIS; i++) {
            const float d = (float)(h[i] - prev[i]) * mm_per_count[i];
            d2 += d * d;
        }
        const float d = sqrtf(d2);
        if(d <= 0.0f)
            continue;
        const float f = cum + d > want ? (want - cum) / d : 1.0f;
        for(unsigned i = 0; i < N_AXIS; i++)
            retr.pts[retr.n][i] = prev[i] + (int32_t)lroundf(f * (float)(h[i] - prev[i]));
        cum += f * d;
        retr.dist[retr.n++] = cum;
    }
    retr.total = cum;
    retr.t0 = xr_millis();
}

// Конец отхода: координаты GRBL — к тому, где оси стоят на самом деле (отход и подтяжка задания
// к валу), чтобы после разблокировки не нужен был хоминг.
static void overload_finish (const int32_t *end)
{
    for(unsigned i = 0; i < N_AXIS; i++) {
        const int32_t grbl = (settings.steppers.dir_invert.mask >> i) & 1u ? -1 : 1;
        const int32_t n = (int32_t)lround(ovl_shift[i] * (double)XR_STEPS_PER_REV);

        // Подтяжка лежала в сдвиге оси — перенести её в счёт шагов: задание при этом не меняется.
        const double d = (double)n / (double)XR_STEPS_PER_REV;
        __disable_irq();
        vaxis[i].count = end[i] + n;
        vaxis[i].offset -= d;
        vaxis[i].interval = 0;
        __enable_irq();
        ovl_shift[i] = 0.0;

        sys.position[i] += (end[i] + n - retr.pts[0][i]) * grbl;
        hist_last[i] = end[i] + n;
    }
    hist_n = 0;
    sync_position();
    ovl_state = OVL_DONE;

    if(ena_deferred) {
        ena_deferred = false;
        xr_axes_enable(ena_wanted);
    }
}

static void overload_poll (void)
{
    if(ovl_state == OVL_HIT) {
        if(!fault_latch) {
            fault_latch = true;
            hal.control.interrupt_callback(systemGetState()); // обрывает движение, тревога
            report_message("XRbus: axis overload, backing off", Message_Warning);
        }
        // Отходить — когда ядро уже остановило шаги.
        if(state_get() & (STATE_ALARM|STATE_ESTOP)) {
            overload_begin();
            ovl_state = OVL_RETRACT;
        }
    } else if(ovl_state == OVL_RETRACT) {
        const float s = OVL_RATE_MM_S * (float)(xr_millis() - retr.t0) * 1e-3f;
        if(s >= retr.total || retr.n < 2)
            overload_finish(retr.pts[retr.n - 1]);
        else {
            unsigned j = 0;
            while(j + 2 < retr.n && retr.dist[j + 1] <= s)
                j++;
            const float f = (s - retr.dist[j]) / (retr.dist[j + 1] - retr.dist[j]);
            int32_t c[N_AXIS];
            for(unsigned i = 0; i < N_AXIS; i++)
                c[i] = retr.pts[j][i] + (int32_t)lroundf(f * (float)(retr.pts[j + 1][i] - retr.pts[j][i]));
            vaxis_put(c);
        }
    }
}

// Сброс GRBL: событие снято; недоделанный отход закрывается там, где оси сейчас.
static void overload_clear (void)
{
    if(ovl_state == OVL_HIT || ovl_state == OVL_RETRACT) {
        int32_t c[N_AXIS];
        for(unsigned i = 0; i < N_AXIS; i++) {
            c[i] = vaxis[i].count;
            if(ovl_state == OVL_HIT) // отход ещё не начинался: точка отсчёта — текущая
                retr.pts[0][i] = c[i];
        }
        overload_finish(c);
    }
    if(ovl_state == OVL_DONE)
        ovl_state = OVL_IDLE;
}

// ---- Привязка к энкодерам: главный цикл.

static void ref_drop (unsigned axis)
{
    const uint8_t bit = (uint8_t)(1u << axis);

    ref_valid &= (uint8_t)~bit;
    if(sys.homed.mask & bit) {
        sys.homed.mask &= (uint8_t)~bit;
        ref_lost |= bit;
    }
}

// Запомнить привязку оси: где сейчас задание оси по счёту узла и какая у неё координата GRBL.
static void ref_take (unsigned axis)
{
    const int32_t g = axis_sign(axis);

    __disable_irq();
    const int32_t c = vaxis[axis].count;
    const double off = vaxis[axis].offset;
    __enable_irq();
    const double target = (double)c / (double)XR_STEPS_PER_REV + off;

    ref_zero[axis] = target - (double)(g * sys.position[axis]) / (double)XR_STEPS_PER_REV;
    ref_sign[axis] = (int8_t)g;
    ref_seen[axis] = xr_millis();
    ref_valid |= (uint8_t)(1u << axis);
}

static void ref_poll (sys_state_t state)
{
    static uint32_t t_poll;
    const uint32_t now = xr_millis();

    if(now - t_poll < REF_POLL_MS)
        return;
    t_poll = now;

    // Узел пропал надолго (перезапуск привода, останов цикла) либо сменили $3 — привязки нет.
    const uint8_t here = xr_axes_present();
    for(unsigned i = 0; i < N_AXIS; i++) {
        if(!((ref_valid >> i) & 1u))
            continue;
        if((here >> i) & 1u)
            ref_seen[i] = now;
        else if(now - ref_seen[i] > REF_GONE_MS)
            ref_drop(i);
        if(ref_sign[i] != axis_sign(i))
            ref_drop(i);
    }
    if(ref_lost && (state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP)))) {
        ref_lost = 0;
        report_message("XRbus: axis position reference lost, home again", Message_Warning);
        if(state == STATE_IDLE && limits_homing_required()) {
            system_raise_alarm(Alarm_HomingRequired);
            grbl.report.feedback_message(Message_HomingCycleRequired);
        }
    }

    // Координаты из энкодеров — когда ядро не двигает оси и в очереди ничего нет. У включённой
    // оси задание стоит, и пересчёт ничего не меняет (кроме подтяжки задания к валу после
    // перегрузки); у выключенной задание идёт за валом — координата идёт за ним.
    // В тревоге очередь планировщика не смотрим: при аварии мотора ядро чистит её только при
    // сбросе, а до него ось как раз и отводят рукой.
    const bool alarm = (state & (STATE_ALARM|STATE_ESTOP)) != 0;
    if(!(alarm || state == STATE_IDLE) || stall_armed || ovl_state == OVL_HIT || ovl_state == OVL_RETRACT ||
        st_is_stepping() || (!alarm && plan_get_current_block() != NULL))
        return;

    bool changed = false;
    for(unsigned i = 0; i < N_AXIS; i++) {
        if(!((ref_valid >> i) & 1u))
            continue;
        const int32_t g = ref_sign[i];

        // Прерывания запрещены только на копирование: расчёт в double (программный) под
        // запретом занимал десятки микросекунд и сбивал приём ответа первого узла (23.12.2026:
        // пропуск раз в REF_POLL_MS).
        __disable_irq();
        const int32_t c = vaxis[i].count;
        const double off = vaxis[i].offset;
        __enable_irq();

        const double target = (double)c / (double)XR_STEPS_PER_REV + off;
        const int32_t p = (int32_t)lround((double)g * (target - ref_zero[i]) * (double)XR_STEPS_PER_REV);
        const int32_t n = p - sys.position[i];
        if(n != 0) {
            // Задание оси не меняется: сдвиг уходит из поправки в счёт шагов. Поправка могла
            // смениться после копирования (выключенную ось ведёт цикл шины) — правка относительная.
            const double d = (double)(g * n) / (double)XR_STEPS_PER_REV;
            __disable_irq();
            vaxis[i].count += g * n;
            vaxis[i].offset -= d;
            vaxis[i].interval = 0;
            if(n > 2 || n < -2)
                hist_n = 0; // ось переставлена — прежний путь для отхода не годится
            hist_last[i] = vaxis[i].count;
            __enable_irq();
            sys.position[i] = p;
            changed = true;
        }
    }
    if(changed)
        sync_position();
}

// Сброс ядра посреди движения: оно считает положение потерянным и снимает признак хоминга. С
// привязкой к энкодерам положение не теряется — признак остаётся.
static on_reset_ptr on_reset;

static void xr_reset (void)
{
    if(sys.position_lost && sys.homed.mask && (sys.homed.mask & (uint8_t)~ref_valid) == 0)
        sys.position_lost = false;

    if(on_reset)
        on_reset();
}

static void xr_realtime (sys_state_t state)
{
    usb_pump();
    overload_poll();
    ref_poll(state);

    // Концевики на выводах прерываний не дают — опрос: сработал при включённых жёстких пределах
    // — сообщить ядру.
    static uint8_t limit_prev;
    const uint8_t limit_now = limitsGetState().min.mask;
    if(limit_now != limit_prev) {
        limit_prev = limit_now;
        if(limit_now && limits_hard)
            hal.limits.interrupt_callback(limitsGetState());
    }

    // Оба опроса — всегда: они же забирают события у шины.
    const bool node = xr_axes_fault() != 0, line = xr_line_alarm();
    if((node || line) && !fault_latch && (int32_t)(xr_millis() - fault_holdoff) >= 0) {
        fault_latch = true;
        hal.control.interrupt_callback(systemGetState());
    }

    on_execute_realtime(state);
}

// ---------------------------------------------------------------- настройки моста: $450…$453

// Шаги на мм ($100…) считаются из шага винта: XR_STEPS_PER_REV / шаг; править их руками не
// нужно — при включении и при смене шага винта они выставляются заново.
#define XR_MM_PER_REV_DEFAULT 4.0f
#define XR_STALL_DEG_DEFAULT  1.5f
#define XR_STALL_MS_DEFAULT   20.0f
#define XR_RETRACT_MM_DEFAULT 0.5f

static nvs_address_t xr_nvs_address;

static void xr_apply_steps (void)
{
    for(unsigned i = 0; i < N_AXIS; i++)
        if(xr_settings.mm_per_rev[i] > 0.0f) {
            settings.axis[i].steps_per_mm = (float)XR_STEPS_PER_REV / xr_settings.mm_per_rev[i];
            mm_per_count[i] = xr_settings.mm_per_rev[i] / (float)XR_STEPS_PER_REV;
        }
    // Порог и время упора нужны и защите от перегрузки, не только хомингу.
    stall_threshold = (double)xr_settings.stall_deg / 360.0;
    stall_cycles = (uint32_t)(xr_settings.stall_ms / STALL_CYCLE_MS);
    if(stall_cycles < 2)
        stall_cycles = 2;
}

static const setting_detail_t xr_setting_list[] = {
    { Setting_UserDefined_0, Group_General, "XRbus cycle autostart", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCore, &xr_settings.autostart },
    { Setting_UserDefined_1, Group_General, "X-axis screw lead", "mm/rev", Format_Decimal, "###0.0###", "0.01", "1000", Setting_NonCore, &xr_settings.mm_per_rev[0] },
    { Setting_UserDefined_2, Group_General, "Y-axis screw lead", "mm/rev", Format_Decimal, "###0.0###", "0.01", "1000", Setting_NonCore, &xr_settings.mm_per_rev[1] },
    { Setting_UserDefined_3, Group_General, "Z-axis screw lead", "mm/rev", Format_Decimal, "###0.0###", "0.01", "1000", Setting_NonCore, &xr_settings.mm_per_rev[2] },
    { Setting_UserDefined_4, Group_Homing, "Home by motor stall", NULL, Format_AxisMask, NULL, NULL, NULL, Setting_NonCore, &xr_settings.home_by_motor },
    { Setting_UserDefined_5, Group_Homing, "Motor stall threshold", "deg", Format_Decimal, "#0.0#", "0.2", "20.0", Setting_NonCore, &xr_settings.stall_deg },
    { Setting_UserDefined_6, Group_Homing, "Motor stall time", "ms", Format_Decimal, "##0.0", "1", "200", Setting_NonCore, &xr_settings.stall_ms },
    { Setting_UserDefined_7, Group_Homing, "Home position at max travel", NULL, Format_AxisMask, NULL, NULL, NULL, Setting_NonCore, &xr_settings.home_at_max },
    { Setting_UserDefined_8, Group_General, "Overload protection", NULL, Format_AxisMask, NULL, NULL, NULL, Setting_NonCore, &xr_settings.overload_axes },
    { Setting_UserDefined_9, Group_General, "Overload retract", "mm", Format_Decimal, "#0.0#", "0", "1.2", Setting_NonCore, &xr_settings.retract_mm }
};

static const setting_descr_t xr_setting_descr[] = {
    { Setting_UserDefined_0, "Start the XRbus cycle at power-up. Off: start with $XRRUN (second USB port is a plain RS485 adapter until then)." },
    { Setting_UserDefined_1, "Travel per motor revolution. Steps/mm ($100) is derived from it: 3200 / lead." },
    { Setting_UserDefined_2, "Travel per motor revolution. Steps/mm ($101) is derived from it: 3200 / lead." },
    { Setting_UserDefined_3, "Travel per motor revolution. Steps/mm ($102) is derived from it: 3200 / lead." },
    { Setting_UserDefined_4, "Axes homed without a switch: the axis runs into its hard stop and the stop is found by the drive following error. Other axes use the limit switch inputs (X - B13, Y - B14, Z - B0, closing to ground)." },
    { Setting_UserDefined_5, "Following error of the motor shaft that counts as the hard stop. Must be above the error in normal motion and below the drive's own Err limit (3.6 deg by default)." },
    { Setting_UserDefined_6, "How long the shaft must stand still with the error above the threshold to count as the hard stop. Longer than the axis takes to break away from standstill (stiction); the motor pushes on the stop for this time." },
    { Setting_UserDefined_7, "Axes whose home position gets the machine coordinate of max travel ($13x), zero being at the opposite end: e.g. Z homed at the top reads 97, the table side is 0. Only for axes homed in the positive direction." },
    { Setting_UserDefined_8, "Axes watched for overload in motion: the shaft stops while the target moves on (same threshold and time as the motor stall, $455 and $456). The motor stops pushing at once, motion is aborted with a motor fault alarm, and all axes back off along the path." },
    { Setting_UserDefined_9, "How far the axes back off along the travelled path after an overload. Coordinates stay valid: no homing needed after unlocking." }
};

static void xr_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(xr_nvs_address, (uint8_t *)&xr_settings, sizeof(xr_settings_t), true);
    xr_apply_steps();
}

static void xr_settings_restore (void)
{
    for(unsigned i = 0; i < N_AXIS; i++)
        xr_settings.mm_per_rev[i] = XR_MM_PER_REV_DEFAULT;
    xr_settings.autostart = 0;
    xr_settings.home_by_motor = AXES_BITMASK;
    xr_settings.stall_deg = XR_STALL_DEG_DEFAULT;
    xr_settings.stall_ms = XR_STALL_MS_DEFAULT;
    xr_settings.home_at_max = 0;
    xr_settings.overload_axes = AXES_BITMASK;
    xr_settings.retract_mm = XR_RETRACT_MM_DEFAULT;

    hal.nvs.memcpy_to_nvs(xr_nvs_address, (uint8_t *)&xr_settings, sizeof(xr_settings_t), true);
}

static void xr_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&xr_settings, xr_nvs_address, sizeof(xr_settings_t), true) != NVS_TransferResult_OK) {
        // Данные прежнего набора (короче на новые поля) — сохранить, новое — по умолчанию.
        if(hal.nvs.memcpy_from_nvs((uint8_t *)&xr_settings, xr_nvs_address, XR_SETTINGS_V1_SIZE, true) == NVS_TransferResult_OK) {
            xr_settings.overload_axes = AXES_BITMASK;
            xr_settings.retract_mm = XR_RETRACT_MM_DEFAULT;
            hal.nvs.memcpy_to_nvs(xr_nvs_address, (uint8_t *)&xr_settings, sizeof(xr_settings_t), true);
        } else
            xr_settings_restore();
    }
    xr_apply_steps();
}

static void xr_settings_changed (settings_t *s, settings_changed_flags_t changed)
{
    (void)s;
    (void)changed;
    xr_apply_steps();
}

static void xr_settings_init (void)
{
    static setting_details_t details = {
        .settings = xr_setting_list,
        .n_settings = sizeof(xr_setting_list) / sizeof(setting_detail_t),
        .descriptions = xr_setting_descr,
        .n_descriptions = sizeof(xr_setting_descr) / sizeof(setting_descr_t),
        .save = xr_settings_save,
        .load = xr_settings_load,
        .restore = xr_settings_restore,
        .on_changed = xr_settings_changed
    };

    if((xr_nvs_address = nvs_alloc(sizeof(xr_settings_t))))
        settings_register(&details);
}

// ---------------------------------------------------------------- ноль у дальнего края ($457)

// Ядро после хоминга ставит точке хоминга ноль (или отрицательную координату), рабочая зона оси,
// хомящейся в плюс, — отрицательная. Для осей из $457 наоборот: точка хоминга — длина хода
// ($13x), ноль — у противоположного края, зона — от 0 до длины хода (Z: верх — 97, стол — 0).
// Положение валов при этом не меняется: счёт виртуальных шагов у драйвера свой.
static on_homing_completed_ptr on_homing_completed;

static void xr_homing_completed (axes_signals_t cycle, bool success)
{
    if(success) {
        const uint8_t mask = (uint8_t)(xr_settings.home_at_max & ~settings.homing.dir_mask.mask & AXES_BITMASK);
        bool moved = false;

        for(unsigned i = 0; i < N_AXIS; i++) {
            if(!((mask & sys.homed.mask) >> i & 1u))
                continue;
            const float top = -settings.axis[i].max_travel; // длина хода хранится отрицательной
            // Какие оси только что отхомлены, по cycle не узнать: при $H в нём маска последнего
            // прохода. Признак — ядро заново записало оси свою точку хоминга.
            if(sys.home_position[i] != top) {
                sys.home_position[i] = top;
                sys.position[i] = lroundf(top * settings.axis[i].steps_per_mm);
                ref_valid &= (uint8_t)~(1u << i);
                moved = true;
            }
            // Ядро только что пересчитало зону всех осей — для этих ставим свою.
            sys.work_envelope.min.values[i] = 0.0f;
            sys.work_envelope.max.values[i] = top;
        }
        if(moved)
            sync_position();
    }

    // Привязка к энкодерам — для осей, отхомленных сейчас (у остальных она уже есть), если узел
    // на связи. Путь для отхода после перегрузки начинается заново.
    const uint8_t here = xr_axes_present();
    for(unsigned i = 0; i < N_AXIS; i++)
        if(((sys.homed.mask & here & (uint8_t)~ref_valid) >> i) & 1u)
            ref_take(i);
    __disable_irq();
    hist_n = 0;
    for(unsigned i = 0; i < N_AXIS; i++)
        hist_last[i] = vaxis[i].count;
    __enable_irq();

    if(on_homing_completed)
        on_homing_completed(cycle, success);
}

// ---------------------------------------------------------------- команды $XR…

static status_code_t xr_cmd_run (sys_state_t state, char *args)
{
    (void)state;
    (void)args;

    return xr_bus_run(true) ? Status_OK : Status_InvalidStatement;
}

// Останов цикла — только когда станок стоит: узлы выключаются.
static status_code_t xr_cmd_stop (sys_state_t state, char *args)
{
    (void)args;

    if(!(state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP))))
        return Status_IdleError;

    xr_bus_run(false);

    return Status_OK;
}

// [XR:run=1|line=1|cyc=12345,late=0|ref=7|N1=OP,12.34567,ferr=0.00012,miss=0|N2=--|N3=FLT,0.00000,…]
// Цикл, общая линия (1 — отпущена), циклов и опозданий кадра с прошлого запроса, оси с привязкой
// координат к энкодерам (маска); по узлам —
// состояние, положение вала (обороты), наибольшая ошибка слежения (обороты) и пропуски ответов
// с прошлого запроса.
static status_code_t xr_cmd_info (sys_state_t state, char *args)
{
    uint32_t cycles, late;

    (void)state;
    (void)args;

    xr_bus_stat(&cycles, &late);
    hal.stream.write("[XR:run=");
    hal.stream.write(uitoa(xr_bus_running()));
    hal.stream.write("|line=");
    hal.stream.write(uitoa(!xr_line_low()));
    hal.stream.write("|cyc=");
    hal.stream.write(uitoa(cycles));
    hal.stream.write(",late=");
    hal.stream.write(uitoa(late));
    hal.stream.write("|ref=");
    hal.stream.write(uitoa(ref_valid));
    for(unsigned k = 1; k <= N_AXIS; k++) {
        uint8_t st;
        uint32_t missed;
        double pos, ferr;
        const bool alive = xr_node(k, &st, &pos);
        xr_node_stat(k, &missed, &ferr);
        hal.stream.write("|N");
        hal.stream.write(uitoa(k));
        hal.stream.write("=");
        if(!alive)
            hal.stream.write("--");
        else {
            hal.stream.write(st & 0x02 ? "FLT" : st & 0x01 ? "OP" : "OFF"); // биты STATUS: doc/xrbus.md
            hal.stream.write(",");
            hal.stream.write(ftoa((float)pos, 5));
            hal.stream.write(",ferr=");
            hal.stream.write(ftoa((float)ferr, 5));
            hal.stream.write(",miss=");
            hal.stream.write(uitoa(missed));
        }
    }
    hal.stream.write("]" ASCII_EOL);

    return Status_OK;
}

// Проверка аварии: мост сам роняет общую линию на 5 мс — все узлы уходят в аварию LINE.
static status_code_t xr_cmd_hold (sys_state_t state, char *args)
{
    (void)state;
    (void)args;

    xr_line_hold(5);

    return Status_OK;
}

// Журнал поиска упора: [XRLOG:мс,событие,ось,вал,ошибка°,ход вала,ход задания].
static status_code_t xr_cmd_log (sys_state_t state, char *args)
{
    (void)state;
    (void)args;

    const uint32_t n = stall_log_n, first = n > STALL_LOG_N ? n - STALL_LOG_N : 0;
    for(uint32_t k = first; k < n; k++) {
        const stall_log_t *e = &stall_log[k % STALL_LOG_N];
        const char what[2] = { e->what, 0 };
        hal.stream.write("[XRLOG:");
        hal.stream.write(uitoa(e->ms));
        hal.stream.write(",");
        hal.stream.write(what);
        hal.stream.write(",");
        hal.stream.write(uitoa(e->axis));
        hal.stream.write(",");
        hal.stream.write(ftoa(e->node, 4));
        hal.stream.write(",");
        hal.stream.write(ftoa(e->err * 360.0f, 2));
        hal.stream.write(",");
        hal.stream.write(ftoa(e->moved, 4));
        hal.stream.write(",");
        hal.stream.write(ftoa(e->asked, 4));
        hal.stream.write("]" ASCII_EOL);
    }
    stall_log_n = 0;

    return Status_OK;
}

static void xr_commands_init (void)
{
    static const sys_command_t command_list[] = {
        {"XRRUN", xr_cmd_run, { .noargs = On }, { .str = "start the XRbus cycle (drives must run the bus firmware)" } },
        {"XRSTOP", xr_cmd_stop, { .noargs = On }, { .str = "stop the XRbus cycle: second USB port becomes a plain RS485 adapter" } },
        {"XR", xr_cmd_info, { .noargs = On, .allow_blocking = On }, { .str = "XRbus cycle and nodes" } },
        {"XRLOG", xr_cmd_log, { .noargs = On, .allow_blocking = On }, { .str = "motor homing log: stall events with shaft position and following error" } },
        {"XRHOLD", xr_cmd_hold, { .noargs = On, .allow_blocking = On }, { .str = "test: pull the shared line low for 5 ms (alarm on all nodes)" } }
    };
    static sys_commands_t commands = {
        .n_commands = sizeof(command_list) / sizeof(sys_command_t),
        .commands = command_list
    };

    system_register_commands(&commands);
}

// В отчёт состояния («?») — положения валов узлов, обороты, и маска осей со сработавшим
// «концевиком» по мотору: |XR:-27.63047,19.44415,2.07559,0. Нужно для наблюдения за хомингом —
// координаты GRBL во время него в отчёте не меняются.
static on_realtime_report_ptr on_realtime_report;

static void xr_realtime_report (stream_write_ptr stream_write, report_tracking_flags_t report)
{
    stream_write("|XR:");
    for(unsigned k = 1; k <= N_AXIS; k++) {
        uint8_t st;
        double pos;
        xr_node(k, &st, &pos);
        stream_write(ftoa((float)pos, 4));
        stream_write(",");
    }
    stream_write(uitoa(stalled));

    if(on_realtime_report)
        on_realtime_report(stream_write, report);
}

static bool driver_setup (settings_t *settings)
{
    (void)settings;

    rcu_periph_clock_enable(RCU_TIMER1);
    TIMER_CTL0(STEP_TIMER) = 0;
    TIMER_PSC(STEP_TIMER) = STEP_TIMER_DIV - 1u;
    TIMER_CAR(STEP_TIMER) = 0xFFFFu;
    TIMER_SWEVG(STEP_TIMER) = TIMER_SWEVG_UPG;
    TIMER_INTF(STEP_TIMER) = 0;
    NVIC_SetPriority(TIMER1_IRQn, PRIO_STEP);
    NVIC_EnableIRQ(TIMER1_IRQn);

    for(unsigned i = 0; i < N_AXIS; i++)
        vaxis[i].dir = 1;
    xr_set_source(&source);

    on_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = xr_realtime;

    on_realtime_report = grbl.on_realtime_report;
    grbl.on_realtime_report = xr_realtime_report;

    on_homing_completed = grbl.on_homing_completed;
    grbl.on_homing_completed = xr_homing_completed;

    on_reset = grbl.on_reset;
    grbl.on_reset = xr_reset;

    xr_commands_init();

    if(xr_settings.autostart)
        xr_bus_run(true);

    hal.stepper.go_idle(true);
    hal.coolant.set_state((coolant_state_t){0});

    return true;
}

bool driver_init (void)
{
    xr_init(N_AXIS);

    hal.info = "GD32F303";
    hal.driver_version = "261223";
    hal.driver_url = "XR_SERVO_42D";
    hal.board = "XRbus bridge";
    hal.driver_setup = driver_setup;
    hal.f_mcu = XR_CPU_HZ / 1000000u;
    hal.f_step_timer = STEP_TIMER_HZ;
    hal.rx_buffer_size = RX_SIZE;
    hal.delay_ms = driver_delay_ms;
    hal.get_elapsed_ticks = get_elapsed_ticks;
    hal.reboot = xr_reboot;

    hal.stepper.wake_up = stepperWakeUp;
    hal.stepper.go_idle = stepperGoIdle;
    hal.stepper.enable = stepperEnable;
    hal.stepper.cycles_per_tick = stepperCyclesPerTick;
    hal.stepper.pulse_start = stepperPulseStart;

    hal.limits.enable = limitsEnable;
    hal.limits.get_state = limitsGetState;
    hal.limits_cap.min.mask = AXES_BITMASK;

    hal.coolant.set_state = coolantSetState;
    hal.coolant.get_state = coolantGetState;

    hal.control.get_state = systemGetState;

    hal.irq_enable = irq_enable;
    hal.irq_disable = irq_disable;
    hal.set_bits_atomic = bitsSetAtomic;
    hal.clear_bits_atomic = bitsClearAtomic;
    hal.set_value_atomic = valueSetAtomic;

    stream_connect(usb_stream());

    xr_settings_init();

    hal.nvs.type = NVS_Flash;
    hal.nvs.memcpy_from_flash = nvs_read;
    hal.nvs.memcpy_to_flash = nvs_write;

    hal.signals_cap.motor_fault = On;
    // Импульсов шага наружу нет — задержка между DIR и STEP «поддержана» тем, что не нужна
    // (без этого признака ядро не считает драйвер готовым).
    hal.driver_cap.step_pulse_delay = On;

    // Версия интерфейса ядра должна совпасть с той, под которую написан драйвер.
    return hal.version == 10;
}
