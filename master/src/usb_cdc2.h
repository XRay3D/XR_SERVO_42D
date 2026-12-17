/* Класс USB моста: два виртуальных COM-порта (CDC ACM) в одном устройстве (IAD).
 * Порт 0 — команды моста («XRbus master»), порт 1 — прозрачный RS485 («XRbus RS485»). */
#ifndef USB_CDC2_H
#define USB_CDC2_H

#include "cdc_acm_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CDC2_PORTS 2U

extern usb_desc  cdc2_desc;
extern usb_class cdc2_class;

/* Состояние портов: флаги и принятый пакет меняет прерывание USB. */
extern usb_cdc_handler cdc2_port[CDC2_PORTS];
/* Линия DTR от ПК (порт открыт программой). */
extern volatile uint8_t cdc2_dtr[CDC2_PORTS];

/* Ждать следующий пакет с ПК. */
void cdc2_receive(usb_dev *udev, unsigned port);
/* Отправить пакет к ПК (не длиннее 64 байт; буфер должен жить до packet_sent). */
void cdc2_send(usb_dev *udev, unsigned port, uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif
