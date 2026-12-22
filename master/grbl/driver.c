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

// Байты с USB — в буфер GRBL; команды реального времени (?, !, ~, Ctrl-X…) исполняются сразу.
static void usb_pump (void)
{
    int c;

    xr_poll();
    while(((rx.head + 1u) & (RX_SIZE - 1u)) != rx.tail && (c = xr_usb_getc()) >= 0) {
        if(!enqueue_realtime_command((uint8_t)c)) {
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

static void source_get (unsigned axis, double *pos, double *vel)
{
    if(axis < N_AXIS) {
        vaxis_now(axis, pos, vel);
        *pos += vaxis[axis].offset;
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

static void stepperGoIdle (bool clear_signals)
{
    TIMER_DMAINTEN(STEP_TIMER) = 0;
    TIMER_CTL0(STEP_TIMER) &= ~TIMER_CTL0_CEN;

    // «Сбросить выходы шага и направления»: ядро перед пуском движения обнуляет у себя
    // направления (st_wake_up) и о смене потом сообщает только относительно нуля. Без сброса
    // здесь ход в плюс после хода в минус считался в минус (22.12.2026: ось ушла на 4 оборота).
    if(clear_signals)
        for(unsigned i = 0; i < N_AXIS; i++)
            vaxis[i].dir = 1;
}

// Зовётся ядром из прерывания таймера шагов на каждый тик: какие оси шагают и куда.
static void stepperPulseStart (stepper_t *stepper)
{
    if(stepper->dir_changed.bits) {
        stepper->dir_changed.bits = 0;
        for(unsigned i = 0; i < N_AXIS; i++)
            vaxis[i].dir = (stepper->dir_out.bits >> i) & 1u ? -1 : 1;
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

static void limitsEnable (bool on, axes_signals_t homing_cycle)
{
    (void)on;
    (void)homing_cycle;
}

static limit_signals_t limitsGetState (void)
{
    return (limit_signals_t){0};
}

// Авария узла шины (или узел пропал, будучи включённым) — для GRBL «авария мотора».
static control_signals_t systemGetState (void)
{
    control_signals_t signals = {0};

    signals.motor_fault = xr_axes_fault() != 0;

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
    static bool fault;

    usb_pump();

    const bool f = xr_axes_fault() != 0;
    if(f != fault) {
        fault = f;
        hal.control.interrupt_callback(systemGetState());
    }

    on_execute_realtime(state);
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

// [XR:run=1|N1=OP,12.34567|N2=--|N3=FLT,0.00000] — цикл и узлы: состояние и положение, обороты.
static status_code_t xr_cmd_info (sys_state_t state, char *args)
{
    (void)state;
    (void)args;

    hal.stream.write("[XR:run=");
    hal.stream.write(uitoa(xr_bus_running()));
    for(unsigned k = 1; k <= N_AXIS; k++) {
        uint8_t st;
        double pos;
        const bool alive = xr_node(k, &st, &pos);
        hal.stream.write("|N");
        hal.stream.write(uitoa(k));
        hal.stream.write("=");
        if(!alive)
            hal.stream.write("--");
        else {
            hal.stream.write(st & 0x02 ? "FLT" : st & 0x01 ? "OP" : "OFF"); // биты STATUS: doc/xrbus.md
            hal.stream.write(",");
            hal.stream.write(ftoa((float)pos, 5));
        }
    }
    hal.stream.write("]" ASCII_EOL);

    return Status_OK;
}

static void xr_commands_init (void)
{
    static const sys_command_t command_list[] = {
        {"XRRUN", xr_cmd_run, { .noargs = On }, { .str = "start the XRbus cycle (drives must run the bus firmware)" } },
        {"XRSTOP", xr_cmd_stop, { .noargs = On }, { .str = "stop the XRbus cycle: second USB port becomes a plain RS485 adapter" } },
        {"XR", xr_cmd_info, { .noargs = On, .allow_blocking = On }, { .str = "XRbus cycle and nodes" } }
    };
    static sys_commands_t commands = {
        .n_commands = sizeof(command_list) / sizeof(sys_command_t),
        .commands = command_list
    };

    system_register_commands(&commands);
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

    xr_commands_init();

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

    hal.coolant.set_state = coolantSetState;
    hal.coolant.get_state = coolantGetState;

    hal.control.get_state = systemGetState;

    hal.irq_enable = irq_enable;
    hal.irq_disable = irq_disable;
    hal.set_bits_atomic = bitsSetAtomic;
    hal.clear_bits_atomic = bitsClearAtomic;
    hal.set_value_atomic = valueSetAtomic;

    stream_connect(usb_stream());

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
