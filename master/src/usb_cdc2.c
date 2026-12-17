/* Класс USB моста: два виртуальных COM-порта (CDC ACM) в одном устройстве.
 *
 * По образцу cdc_acm_core.c из библиотеки USB GigaDevice (vendor/gd32f30x/usbd, лицензия
 * BSD-3-Clause), переписан на два порта. Каждый порт — функция из двух интерфейсов (управление и
 * данные), их связывает описатель IAD: Linux видит два /dev/ttyACM*, Windows — два COM-порта.
 * Порт 0 — интерфейсы 0 и 1, конечные точки 1 IN, 2 IN (уведомления), 3 OUT; порт 1 — интерфейсы
 * 2 и 3, точки 4 IN, 5 IN, 6 OUT. Имена портов — в строках интерфейсов (видны в sysfs и в
 * pyserial как interface). Протокол интерфейса — «нет», не AT: иначе ModemManager открывает порты
 * при подключении и шлёт в них AT-команды (в прозрачный порт — прямо в линию RS485). */
#include "usb_cdc2.h"
#include "usbd_transc.h"

#define USBD_VID 0x28E9U
#define USBD_PID 0x018AU

#define STR_IDX_PORT0 STR_IDX_CONFIG /* строки 4 и 5 — имена портов */
#define STR_IDX_PORT1 STR_IDX_ITF

#pragma pack(1)
typedef struct {
    usb_desc_header header;
    uint8_t         bFirstInterface;
    uint8_t         bInterfaceCount;
    uint8_t         bFunctionClass;
    uint8_t         bFunctionSubClass;
    uint8_t         bFunctionProtocol;
    uint8_t         iFunction;
} usb_desc_iad;

typedef struct {
    usb_desc_iad                 iad;
    usb_desc_itf                 cmd_itf;
    usb_desc_header_func         header;
    usb_desc_call_managment_func call;
    usb_desc_acm_func            acm;
    usb_desc_union_func          uni;
    usb_desc_ep                  cmd_ep;
    usb_desc_itf                 data_itf;
    usb_desc_ep                  out_ep;
    usb_desc_ep                  in_ep;
} cdc2_func;

typedef struct {
    usb_desc_config config;
    cdc2_func       port[CDC2_PORTS];
} cdc2_config_set;
#pragma pack()

static const usb_desc_dev dev_desc = {
    .header                = { .bLength = USB_DEV_DESC_LEN, .bDescriptorType = USB_DESCTYPE_DEV },
    .bcdUSB                = 0x0200U,
    .bDeviceClass          = 0xEFU, /* разное, общий класс, IAD */
    .bDeviceSubClass       = 0x02U,
    .bDeviceProtocol       = 0x01U,
    .bMaxPacketSize0       = USBD_EP0_MAX_SIZE,
    .idVendor              = USBD_VID,
    .idProduct             = USBD_PID,
    .bcdDevice             = 0x0200U,
    .iManufacturer         = STR_IDX_MFC,
    .iProduct              = STR_IDX_PRODUCT,
    .iSerialNumber         = STR_IDX_SERIAL,
    .bNumberConfigurations = USBD_CFG_MAX_NUM,
};

#define ITF(num, n_ep, cls, sub, proto, str)                                                            \
    { .header = { .bLength = sizeof(usb_desc_itf), .bDescriptorType = USB_DESCTYPE_ITF },               \
      .bInterfaceNumber = (num), .bAlternateSetting = 0U, .bNumEndpoints = (n_ep),                      \
      .bInterfaceClass = (cls), .bInterfaceSubClass = (sub), .bInterfaceProtocol = (proto),             \
      .iInterface = (str) }
#define EP(addr, attr, size, interval)                                                                  \
    { .header = { .bLength = sizeof(usb_desc_ep), .bDescriptorType = USB_DESCTYPE_EP },                 \
      .bEndpointAddress = (addr), .bmAttributes = (attr), .wMaxPacketSize = (size), .bInterval = (interval) }

#define FUNC(itf0, ep_in, ep_cmd, ep_out, str)                                                          \
    {                                                                                                   \
        .iad = { .header = { .bLength = sizeof(usb_desc_iad), .bDescriptorType = 0x0BU },               \
                 .bFirstInterface = (itf0), .bInterfaceCount = 2U, .bFunctionClass = USB_CLASS_CDC,     \
                 .bFunctionSubClass = USB_CDC_SUBCLASS_ACM, .bFunctionProtocol = USB_CDC_PROTOCOL_NONE, \
                 .iFunction = (str) },                                                                  \
        .cmd_itf = ITF((itf0), 1U, USB_CLASS_CDC, USB_CDC_SUBCLASS_ACM, USB_CDC_PROTOCOL_NONE, (str)),  \
        .header  = { .header = { .bLength = sizeof(usb_desc_header_func),                               \
                                 .bDescriptorType = USB_DESCTYPE_CS_INTERFACE },                        \
                     .bDescriptorSubtype = 0x00U, .bcdCDC = 0x0110U },                                  \
        .call    = { .header = { .bLength = sizeof(usb_desc_call_managment_func),                       \
                                 .bDescriptorType = USB_DESCTYPE_CS_INTERFACE },                        \
                     .bDescriptorSubtype = 0x01U, .bmCapabilities = 0x00U, .bDataInterface = (itf0) + 1U }, \
        .acm     = { .header = { .bLength = sizeof(usb_desc_acm_func),                                  \
                                 .bDescriptorType = USB_DESCTYPE_CS_INTERFACE },                        \
                     .bDescriptorSubtype = 0x02U, .bmCapabilities = 0x02U },                            \
        .uni     = { .header = { .bLength = sizeof(usb_desc_union_func),                                \
                                 .bDescriptorType = USB_DESCTYPE_CS_INTERFACE },                        \
                     .bDescriptorSubtype = 0x06U, .bMasterInterface = (itf0),                           \
                     .bSlaveInterface0 = (itf0) + 1U },                                                 \
        .cmd_ep   = EP((ep_cmd), USB_EP_ATTR_INT, CDC_ACM_CMD_PACKET_SIZE, 0x0AU),                      \
        .data_itf = ITF((itf0) + 1U, 2U, USB_CLASS_DATA, 0x00U, USB_CDC_PROTOCOL_NONE, 0U),             \
        .out_ep   = EP((ep_out), USB_EP_ATTR_BULK, CDC_ACM_DATA_PACKET_SIZE, 0x00U),                    \
        .in_ep    = EP((ep_in), USB_EP_ATTR_BULK, CDC_ACM_DATA_PACKET_SIZE, 0x00U),                     \
    }

static const cdc2_config_set config_desc = {
    .config = { .header = { .bLength = sizeof(usb_desc_config), .bDescriptorType = USB_DESCTYPE_CONFIG },
                .wTotalLength        = sizeof(cdc2_config_set),
                .bNumInterfaces      = 2U * CDC2_PORTS,
                .bConfigurationValue = 0x01U,
                .iConfiguration      = 0x00U,
                .bmAttributes        = 0x80U,
                .bMaxPower           = 0x32U },
    .port   = { FUNC(0U, EP_IN(1U), EP_IN(2U), EP_OUT(3U), STR_IDX_PORT0),
                FUNC(2U, EP_IN(4U), EP_IN(5U), EP_OUT(6U), STR_IDX_PORT1) },
};
/* Библиотека берёт длину конфигурации из одного байта (config_desc[2]). */
_Static_assert(sizeof(cdc2_config_set) < 256U, "описатель конфигурации длиннее 255 байт");

static const usb_desc_LANGID langid_desc = {
    .header = { .bLength = sizeof(usb_desc_LANGID), .bDescriptorType = USB_DESCTYPE_STR },
    .wLANGID = ENG_LANGID,
};

#define STR(n, ...) { .header = { .bLength = USB_STRING_LEN(n), .bDescriptorType = USB_DESCTYPE_STR }, \
                      .unicode_string = { __VA_ARGS__ } }
static const usb_desc_str mfc_str   = STR(12U, 'X', 'R', '_', 'S', 'E', 'R', 'V', 'O', '_', '4', '2', 'D');
static const usb_desc_str prod_str  = STR(12U, 'X', 'R', 'b', 'u', 's', ' ', 'b', 'r', 'i', 'd', 'g', 'e');
static const usb_desc_str port0_str = STR(12U, 'X', 'R', 'b', 'u', 's', ' ', 'm', 'a', 's', 't', 'e', 'r');
static const usb_desc_str port1_str = STR(11U, 'X', 'R', 'b', 'u', 's', ' ', 'R', 'S', '4', '8', '5');
/* Серийный номер библиотека заполняет из номера чипа (serial_string_get). */
static usb_desc_str serial_str = { .header = { .bLength = USB_STRING_LEN(12U), .bDescriptorType = USB_DESCTYPE_STR } };

static uint8_t *strings[STR_IDX_MAX] = {
    [STR_IDX_LANGID]  = (uint8_t *)&langid_desc,
    [STR_IDX_MFC]     = (uint8_t *)&mfc_str,
    [STR_IDX_PRODUCT] = (uint8_t *)&prod_str,
    [STR_IDX_SERIAL]  = (uint8_t *)&serial_str,
    [STR_IDX_PORT0]   = (uint8_t *)&port0_str,
    [STR_IDX_PORT1]   = (uint8_t *)&port1_str,
};

usb_desc cdc2_desc = {
    .dev_desc    = (uint8_t *)&dev_desc,
    .config_desc = (uint8_t *)&config_desc,
    .strings     = strings,
};

usb_cdc_handler  cdc2_port[CDC2_PORTS];
volatile uint8_t cdc2_dtr[CDC2_PORTS];

static const uint32_t RX_ADDR[CDC2_PORTS]  = { CDC0_RX_ADDR, CDC1_RX_ADDR };
static const uint32_t TX_ADDR[CDC2_PORTS]  = { CDC0_TX_ADDR, CDC1_TX_ADDR };
static const uint32_t INT_ADDR[CDC2_PORTS] = { CDC0_INT_ADDR, CDC1_INT_ADDR };

static unsigned port_of_ep(uint8_t ep_num) { return ep_num >= 4U ? 1U : 0U; }

void cdc2_receive(usb_dev *udev, unsigned port)
{
    usb_cdc_handler *h = &cdc2_port[port];
    h->packet_receive  = 0U;
    usbd_ep_recev(udev, config_desc.port[port].out_ep.bEndpointAddress, h->data, USB_CDC_RX_LEN);
}

void cdc2_send(usb_dev *udev, unsigned port, uint8_t *buf, uint16_t len)
{
    cdc2_port[port].packet_sent = 0U;
    usbd_ep_send(udev, config_desc.port[port].in_ep.bEndpointAddress, buf, len);
}

static void data_in(usb_dev *udev, uint8_t ep_num);
static void data_out(usb_dev *udev, uint8_t ep_num);

static uint8_t cdc2_init(usb_dev *udev, uint8_t config_index)
{
    (void)config_index;
    for (unsigned p = 0U; p < CDC2_PORTS; p++) {
        const cdc2_func *f = &config_desc.port[p];
        usbd_ep_init(udev, EP_BUF_SNG, TX_ADDR[p], &f->in_ep);
        usbd_ep_init(udev, EP_BUF_SNG, RX_ADDR[p], &f->out_ep);
        usbd_ep_init(udev, EP_BUF_SNG, INT_ADDR[p], &f->cmd_ep);
        udev->ep_transc[EP_ID(f->in_ep.bEndpointAddress)][TRANSC_IN]   = data_in;
        udev->ep_transc[EP_ID(f->out_ep.bEndpointAddress)][TRANSC_OUT] = data_out;

        usb_cdc_handler *h = &cdc2_port[p];
        h->packet_receive  = 0U;
        h->packet_sent     = 1U;
        h->pre_packet_send = 1U;
        h->receive_length  = 0U;
        h->line_coding     = (acm_line){ .dwDTERate = 115200U, .bCharFormat = 0U, .bParityType = 0U, .bDataBits = 8U };
        cdc2_dtr[p]        = 0U;
        udev->class_data[2U * p] = h;
    }
    return USBD_OK;
}

static uint8_t cdc2_deinit(usb_dev *udev, uint8_t config_index)
{
    (void)config_index;
    for (unsigned p = 0U; p < CDC2_PORTS; p++) {
        const cdc2_func *f = &config_desc.port[p];
        usbd_ep_deinit(udev, f->in_ep.bEndpointAddress);
        usbd_ep_deinit(udev, f->out_ep.bEndpointAddress);
        usbd_ep_deinit(udev, f->cmd_ep.bEndpointAddress);
    }
    return USBD_OK;
}

static uint8_t cdc2_req(usb_dev *udev, usb_req *req)
{
    const unsigned itf = BYTE_LOW(req->wIndex);
    if (itf >= 2U * CDC2_PORTS)
        return REQ_NOTSUPP;
    const unsigned   port = itf / 2U;
    usb_cdc_handler *h    = &cdc2_port[port];
    switch (req->bRequest) {
    case SET_LINE_CODING:
        udev->class_core->req_cmd = req->bRequest;
        usb_transc_config(&udev->transc_out[0U], (uint8_t *)&h->line_coding, req->wLength, 0U);
        return REQ_SUPP;
    case GET_LINE_CODING:
        usb_transc_config(&udev->transc_in[0U], (uint8_t *)&h->line_coding, 7U, 0U);
        return REQ_SUPP;
    case SET_CONTROL_LINE_STATE:
        cdc2_dtr[port] = (uint8_t)(req->wValue & 1U);
        return REQ_SUPP;
    case SEND_ENCAPSULATED_COMMAND:
    case GET_ENCAPSULATED_RESPONSE:
    case SET_COMM_FEATURE:
    case GET_COMM_FEATURE:
    case CLEAR_COMM_FEATURE:
    case SEND_BREAK:
        return REQ_SUPP;
    default:
        return REQ_NOTSUPP;
    }
}

/* Данные запроса по точке 0 приняты (настройка порта уже в line_coding). */
static uint8_t cdc2_ctlx_out(usb_dev *udev)
{
    udev->class_core->req_cmd = NO_CMD;
    return USBD_OK;
}

static void data_in(usb_dev *udev, uint8_t ep_num)
{
    usb_transc *transc = &udev->transc_in[ep_num];
    if (transc->xfer_count == transc->max_len) {
        usbd_ep_send(udev, EP_ID(ep_num), NULL, 0U); /* пакет ровно 64 байта — закрыть нулевым */
    } else {
        cdc2_port[port_of_ep(ep_num)].packet_sent = 1U;
    }
}

static void data_out(usb_dev *udev, uint8_t ep_num)
{
    usb_cdc_handler *h = &cdc2_port[port_of_ep(ep_num)];
    h->receive_length  = udev->transc_out[ep_num].xfer_count;
    h->packet_receive  = 1U;
}

usb_class cdc2_class = {
    .req_cmd     = NO_CMD,
    .init        = cdc2_init,
    .deinit      = cdc2_deinit,
    .req_process = cdc2_req,
    .ctlx_out    = cdc2_ctlx_out,
    .data_in     = data_in,
    .data_out    = data_out,
};
