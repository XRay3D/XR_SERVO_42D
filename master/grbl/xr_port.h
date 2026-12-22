// Связь драйвера grblHAL (driver.c, Си) с модулями моста (C++): плата, USB, цикл XRbus.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define XR_CPU_HZ 100000000u

// Плата, USB, шина на axes узлов (адреса 1…axes). Цикл стоит, пока его не запустят.
void     xr_init(unsigned axes);
// Цикл шины: пуск и останов (останов сначала выключает узлы кадрами). Пока цикл стоит, второй
// порт USB — прозрачный RS485 (настройка и запись приводов).
bool     xr_bus_run(bool on);
bool     xr_bus_running(void);
// Узел k (1…axes): отвечает ли сейчас, байт состояния из ответа, положение в оборотах.
bool     xr_node(unsigned k, uint8_t *status, double *pos);
// Фон: USB, прозрачный порт RS485 (второй порт USB), общая линия, светодиод.
void     xr_poll(void);
uint32_t xr_millis(void);
uint32_t xr_cycles(void); // такты ядра (DWT)

// Поток GRBL — первый порт USB («XRbus master»).
int      xr_usb_getc(void);                        // −1 — пусто
unsigned xr_usb_tx_free(void);
void     xr_usb_write(const char *s, unsigned n);  // не больше xr_usb_tx_free()
bool     xr_usb_open(void);

// Оси: бит i — ось i (узел i + 1).
void     xr_axes_enable(uint8_t mask);
uint8_t  xr_axes_present(void); // узел отвечает на кадры
uint8_t  xr_axes_fault(void);   // узел в аварии либо пропал, будучи включённым
// Общая линия J3.3: в «0» дольше 1 мс (авария привода или удержание мостом) — узлы выключены.
// Возвращает true, если авария была с прошлого вызова или линия в «0» сейчас.
bool     xr_line_alarm(void);
bool     xr_line_low(void);
void     xr_line_hold(uint32_t ms); // проверка: мост сам держит линию в «0»
// После аварии: у аварийных и пропавших узлов снять ENA на несколько циклов и подать снова
// (подъём ENA сбрасывает аварию узла), остальные не трогать. Занимает около 2 мс.
void     xr_axes_rearm(void);
// Счётчики цикла с прошлого вызова и по узлу k: пропуски ответов, наибольшая ошибка слежения, обороты.
void     xr_bus_stat(uint32_t *cycles, uint32_t *late);
void     xr_node_stat(unsigned k, uint32_t *missed, double *ferr);

// Источник задания для цикла шины (зовётся из PendSV раз в цикл на ось): get — задание
// включённой оси (обороты, об/с), ему же даются положение узла из последнего ответа и ошибка
// слежения (задание минус положение), обороты; sync — ось выключена, её положение в оборотах.
typedef struct {
    void (*get)(unsigned axis, double *pos, double *vel, double node_pos, double err);
    void (*sync)(unsigned axis, double node_pos);
} xr_source_t;
void     xr_set_source(const xr_source_t *src);

// Настройки GRBL во flash моста (страницы в конце первого банка). На время записи цикл шины
// останавливается (стирание страницы останавливает ядро на десятки миллисекунд), оси
// выключаются и после записи включаются снова.
bool     xr_nvs_read(uint8_t *dst, unsigned n);
bool     xr_nvs_write(const uint8_t *src, unsigned n);

// Концевики на выводах моста (замыкают на землю, подтяжка внутренняя): бит i — ось i замкнута.
// X — B13, Y — B14, Z — B0.
uint8_t  xr_limit_pins(void);

void     xr_reboot(void);

#ifdef __cplusplus
}
#endif
