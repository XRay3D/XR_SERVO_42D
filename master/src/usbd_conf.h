/* Настройка библиотеки USB-устройства GigaDevice (vendor/gd32f30x/usbd) под виртуальный
 * COM-порт моста: одно устройство CDC ACM. */
#ifndef USBD_CONF_H
#define USBD_CONF_H

#include "gd32f30x.h"

#define USBD_CFG_MAX_NUM          1U
#define USBD_ITF_MAX_NUM          1U
#define USB_STR_DESC_MAX_SIZE     64U
#define USB_STRING_COUNT          4U

#define CDC_COM_INTERFACE         0U

/* Конечные точки: 0 — управление, 1 IN — данные к ПК, 2 IN — уведомления, 3 OUT — данные с ПК. */
#define EP_COUNT                  4U
#define CDC_IN_EP                 EP_IN(1U)
#define CDC_CMD_EP                EP_IN(2U)
#define CDC_OUT_EP                EP_OUT(3U)

#define CDC_ACM_CMD_PACKET_SIZE   8U
#define CDC_ACM_DATA_PACKET_SIZE  64U

/* Память пакетов USBD (512 байт): таблица буферов, затем буферы точек. */
#define BTABLE_OFFSET             0x0000U
#define EP0_RX_ADDR               0x0040U
#define EP0_TX_ADDR               0x0080U
#define BULK_RX_ADDR              0x00C0U
#define BULK_TX_ADDR              0x0100U
#define INT_TX_ADDR               0x0140U

/* Подтяжка D+ на плате постоянная (резистор к 3,3 В), выводом не управляется. Библиотека всё
 * равно пишет в выход: PC14 — вывод кварца 32,768 кГц, в режиме входа без подтяжки запись в
 * его регистр выхода ни на что не влияет. */
#define USB_PULLUP                GPIOC
#define USB_PULLUP_PIN            GPIO_PIN_14

#endif
