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
#include "protocol.h"
#include "state_machine.h"
#include "system.h"

#include "gd32f30x.h"
#include "gd32f30x_rcu.h"
#include "gd32f30x_timer.h"

#include "xr_port.h"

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

static bool usb_rt_filter (uint8_t c)
{
    if(c == CMD_RESET && fault_latch) {
        xr_axes_rearm();
        fault_holdoff = xr_millis() + FAULT_HOLDOFF_MS;
        fault_latch = false;
    }

    return enqueue_realtime_command(c);
}

// Байты с USB — в буфер GRBL; команды реального времени (?, !, ~, Ctrl-X…) исполняются сразу.
static void usb_pump (void)
{
    int c;

    xr_poll();
    while(((rx.head + 1u) & (RX_SIZE - 1u)) != rx.tail && (c = xr_usb_getc()) >= 0) {
        if(!usb_rt_filter((uint8_t)c)) {
            rx.data[rx.head] = (uint8_t)c;
            rx.head = (uint16_t)((rx.head + 1u) & (RX_SIZE - 1u));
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
// слежения для него, градусы вала; $456 — сколько миллисекунд вал должен простоять с такой ошибкой.
typedef struct {
    float mm_per_rev[N_AXIS];
    uint8_t autostart;
    uint8_t home_by_motor;
    float stall_deg;
    float stall_ms;
} xr_settings_t;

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
// идёт» (M) и отпускание (R) — с положением вала, ошибкой и ходом вала и задания за время
// наблюдения, обороты.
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

static void stepperEnable (axes_signals_t enable, bool hold)
{
    (void)hold;
    // Биты — «включить ось»; инверсия $4 относится к уровню на выводе, которого здесь нет.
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
    return xr_nvs_write(source, hal.nvs.size);
}

// Фон GRBL: USB (в том числе команды реального времени, пока ядро занято), прозрачный порт,
// аварии узлов.
static on_execute_realtime_ptr on_execute_realtime;

static void xr_realtime (sys_state_t state)
{
    usb_pump();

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

static nvs_address_t xr_nvs_address;

static void xr_apply_steps (void)
{
    for(unsigned i = 0; i < N_AXIS; i++)
        if(xr_settings.mm_per_rev[i] > 0.0f)
            settings.axis[i].steps_per_mm = (float)XR_STEPS_PER_REV / xr_settings.mm_per_rev[i];
}

static const setting_detail_t xr_setting_list[] = {
    { Setting_UserDefined_0, Group_General, "XRbus cycle autostart", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCore, &xr_settings.autostart },
    { Setting_UserDefined_1, Group_General, "X-axis screw lead", "mm/rev", Format_Decimal, "###0.0###", "0.01", "1000", Setting_NonCore, &xr_settings.mm_per_rev[0] },
    { Setting_UserDefined_2, Group_General, "Y-axis screw lead", "mm/rev", Format_Decimal, "###0.0###", "0.01", "1000", Setting_NonCore, &xr_settings.mm_per_rev[1] },
    { Setting_UserDefined_3, Group_General, "Z-axis screw lead", "mm/rev", Format_Decimal, "###0.0###", "0.01", "1000", Setting_NonCore, &xr_settings.mm_per_rev[2] },
    { Setting_UserDefined_4, Group_Homing, "Home by motor stall", NULL, Format_AxisMask, NULL, NULL, NULL, Setting_NonCore, &xr_settings.home_by_motor },
    { Setting_UserDefined_5, Group_Homing, "Motor stall threshold", "deg", Format_Decimal, "#0.0#", "0.2", "20.0", Setting_NonCore, &xr_settings.stall_deg },
    { Setting_UserDefined_6, Group_Homing, "Motor stall time", "ms", Format_Decimal, "##0.0", "1", "200", Setting_NonCore, &xr_settings.stall_ms }
};

static const setting_descr_t xr_setting_descr[] = {
    { Setting_UserDefined_0, "Start the XRbus cycle at power-up. Off: start with $XRRUN (second USB port is a plain RS485 adapter until then)." },
    { Setting_UserDefined_1, "Travel per motor revolution. Steps/mm ($100) is derived from it: 3200 / lead." },
    { Setting_UserDefined_2, "Travel per motor revolution. Steps/mm ($101) is derived from it: 3200 / lead." },
    { Setting_UserDefined_3, "Travel per motor revolution. Steps/mm ($102) is derived from it: 3200 / lead." },
    { Setting_UserDefined_4, "Axes homed without a switch: the axis runs into its hard stop and the stop is found by the drive following error. Other axes use the limit switch inputs (X - B13, Y - B14, Z - B0, closing to ground)." },
    { Setting_UserDefined_5, "Following error of the motor shaft that counts as the hard stop. Must be above the error in normal motion and below the drive's own Err limit (3.6 deg by default)." },
    { Setting_UserDefined_6, "How long the shaft must stand still with the error above the threshold to count as the hard stop. Longer than the axis takes to break away from standstill (stiction); the motor pushes on the stop for this time." }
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

    hal.nvs.memcpy_to_nvs(xr_nvs_address, (uint8_t *)&xr_settings, sizeof(xr_settings_t), true);
}

static void xr_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&xr_settings, xr_nvs_address, sizeof(xr_settings_t), true) != NVS_TransferResult_OK)
        xr_settings_restore();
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

// [XR:run=1|line=1|cyc=12345,late=0|N1=OP,12.34567,ferr=0.00012,miss=0|N2=--|N3=FLT,0.00000,…]
// Цикл, общая линия (1 — отпущена), циклов и опозданий кадра с прошлого запроса; по узлам —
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
    hal.driver_version = "261222";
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
