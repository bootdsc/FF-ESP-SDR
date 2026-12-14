/* Descriptors: one vendor interface, one bulk IN endpoint. The BOS and MS OS 2.0
 * set make Windows bind WinUSB with no driver install. */
#include <string.h>
#include "tusb.h"
#include "proto.h"
#include "usb_desc.h"

static const tusb_desc_device_t s_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0210,                   /* 2.1: host asks for the BOS */
    .bDeviceClass = 0,
    .bDeviceSubClass = 0,
    .bDeviceProtocol = 0,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = C5VU_VID,
    .idProduct = C5VU_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + 9 + 7)

#define VENDOR_ITF_EP(_eplen) \
    9, TUSB_DESC_INTERFACE, 0, 0, 1, TUSB_CLASS_VENDOR_SPECIFIC, 0, 0, 4, \
    7, TUSB_DESC_ENDPOINT, USB_EP_STREAM, TUSB_XFER_BULK, U16_TO_U8S_LE(_eplen), 0

static const uint8_t s_config_hs[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, CONFIG_TOTAL_LEN, 0x80, 100),
    VENDOR_ITF_EP(512),
};

static const uint8_t s_config_fs[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, CONFIG_TOTAL_LEN, 0x80, 100),
    VENDOR_ITF_EP(64),
};

static uint8_t s_other_speed[CONFIG_TOTAL_LEN];

static const tusb_desc_device_qualifier_t s_qualifier = {
    .bLength = sizeof(tusb_desc_device_qualifier_t),
    .bDescriptorType = TUSB_DESC_DEVICE_QUALIFIER,
    .bcdUSB = 0x0210,
    .bDeviceClass = 0,
    .bDeviceSubClass = 0,
    .bDeviceProtocol = 0,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .bNumConfigurations = 1,
    .bReserved = 0,
};

#define BOS_TOTAL_LEN (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)
#define MS_OS_20_LEN  0xA2

static const uint8_t s_bos[] = {
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 1),
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_LEN, C5VU_REQ_MS_OS_20),
};

/* Interface GUID {6E0B1F52-9C3A-4D5E-8B71-2A4F9C0D3E17}; pc/usb_link.py opens by it. */
const uint8_t usb_ms_os_20[MS_OS_20_LEN] = {
    U16_TO_U8S_LE(0x000A), U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR),
    U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(MS_OS_20_LEN),

    U16_TO_U8S_LE(0x0014), U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID),
    'W', 'I', 'N', 'U', 'S', 'B', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,

    U16_TO_U8S_LE(MS_OS_20_LEN - 0x0A - 0x14), U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY),
    U16_TO_U8S_LE(0x0007), U16_TO_U8S_LE(0x002A),
    'D', 0, 'e', 0, 'v', 0, 'i', 0, 'c', 0, 'e', 0, 'I', 0, 'n', 0, 't', 0, 'e', 0,
    'r', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0, 'G', 0, 'U', 0, 'I', 0, 'D', 0, 's', 0, 0, 0,
    U16_TO_U8S_LE(0x0050),
    '{', 0, '6', 0, 'E', 0, '0', 0, 'B', 0, '1', 0, 'F', 0, '5', 0, '2', 0, '-', 0,
    '9', 0, 'C', 0, '3', 0, 'A', 0, '-', 0, '4', 0, 'D', 0, '5', 0, 'E', 0, '-', 0,
    '8', 0, 'B', 0, '7', 0, '1', 0, '-', 0, '2', 0, 'A', 0, '4', 0, 'F', 0, '9', 0,
    'C', 0, '0', 0, 'D', 0, '3', 0, 'E', 0, '1', 0, '7', 0, '}', 0, 0, 0, 0, 0,
};

_Static_assert(sizeof(usb_ms_os_20) == MS_OS_20_LEN, "MS OS 2.0 set length");

/* No owner name, no chip serial: nothing here identifies a person or a board. */
static const char *s_strings[] = {
    NULL,
    "open hardware",
    "C5 FPV USB bridge",
    "0001",
    "video bus stream",
};

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&s_device;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return tud_speed_get() == TUSB_SPEED_HIGH ? s_config_hs : s_config_fs;
}

uint8_t const *tud_descriptor_device_qualifier_cb(void)
{
    return (uint8_t const *)&s_qualifier;
}

uint8_t const *tud_descriptor_other_speed_configuration_cb(uint8_t index)
{
    (void)index;
    memcpy(s_other_speed, tud_speed_get() == TUSB_SPEED_HIGH ? s_config_fs : s_config_hs, CONFIG_TOTAL_LEN);
    s_other_speed[1] = TUSB_DESC_OTHER_SPEED_CONFIG;
    return s_other_speed;
}

uint8_t const *tud_descriptor_bos_cb(void)
{
    return s_bos;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    static uint16_t buf[32];
    size_t n;
    if (index == 0) {
        buf[1] = 0x0409;
        n = 1;
    } else {
        if (index >= sizeof(s_strings) / sizeof(s_strings[0])) return NULL;
        const char *s = s_strings[index];
        n = strlen(s);
        if (n > 31) n = 31;
        for (size_t i = 0; i < n; i++) buf[1 + i] = (uint8_t)s[i];
    }
    buf[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return buf;
}
