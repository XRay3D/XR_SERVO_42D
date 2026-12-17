/* Настройка библиотеки USB-устройства GigaDevice (vendor/gd32f30x/usbd) под мост: составное
 * устройство из двух виртуальных COM-портов (CDC ACM), класс — src/usb_cdc2.c. */
#ifndef USBD_CONF_H
#define USBD_CONF_H

#include "gd32f30x.h"

#define USBD_CFG_MAX_NUM          1U
#define USBD_ITF_MAX_NUM          4U   /* по два интерфейса (управление, данные) на порт */
#define USB_STR_DESC_MAX_SIZE     64U
#define USB_STRING_COUNT          6U

/* Конечные точки: 0 — управление; порт 0 (команды моста): 1 IN — данные к ПК, 2 IN — уведомления,
 * 3 OUT — данные с ПК; порт 1 (RS485): 4 IN, 5 IN, 6 OUT. */
#define EP_COUNT                  7U

#define CDC_ACM_CMD_PACKET_SIZE   8U
#define CDC_ACM_DATA_PACKET_SIZE  64U

/* Память пакетов USBD (512 байт): таблица буферов (8 байт на точку), затем буферы точек. */
#define BTABLE_OFFSET             0x0000U
#define EP0_RX_ADDR               0x0040U
#define EP0_TX_ADDR               0x0080U
#define CDC0_RX_ADDR              0x00C0U
#define CDC0_TX_ADDR              0x0100U
#define CDC0_INT_ADDR             0x0140U
#define CDC1_RX_ADDR              0x0148U
#define CDC1_TX_ADDR              0x0188U
#define CDC1_INT_ADDR             0x01C8U  /* до 0x01D0 */

/* Подтяжка D+ на плате постоянная (резистор к 3,3 В), выводом не управляется. Библиотека всё
 * равно пишет в выход: PC14 — вывод кварца 32,768 кГц, в режиме входа без подтяжки запись в
 * его регистр выхода ни на что не влияет. */
#define USB_PULLUP                GPIOC
#define USB_PULLUP_PIN            GPIO_PIN_14

#endif
