/*
 * usb_descriptors.c — USB Audio Class 2.0 (UAC 2.0) descriptors
 *
 * Board : Reflex 2.0 (Chip & Dip), STM32F723ZET6
 * PHY   : USB High-Speed, internal PHY (PB14/PB15)
 * Stack : TinyUSB (device)
 *
 * Topology (AudioControl interface, interface #0):
 *
 *   Clock Source (ID 0x0A, internal fixed clock)
 *     -> Input Terminal (ID 1, "USB Streaming", stereo)
 *         -> Feature Unit  (ID 2, Volume + Mute on Master + Ch1 + Ch2)
 *             -> Output Terminal (ID 3, "Speaker")
 *
 * AudioStreaming interface (interface #1):
 *   alt 0     — zero bandwidth
 *   alt 1..N  — PCM 16/24/32 bit @ 44.1/48/96/192 kHz, stereo
 *   Endpoints — EP1 OUT (asynchronous audio data), EP1 IN (explicit feedback)
 *
 * The Feature Unit with Volume + Mute on Master Channel 0 is what
 * unlocks the iPadOS system volume slider (plus the physical
 * volume buttons). Actual volume SET/GET handling is done in
 * tud_audio_set_req_entity_cb() / tud_audio_get_req_entity_cb()
 * (next step, usb_audio.c).
 */

#include <string.h>
#include "tusb.h"

/* ------------------------------ config ------------------------------ */

#define USB_VID  0x1209   /* TODO: replace with your vendor ID            */
#define USB_PID  0x0001   /* TODO: replace with your product ID           */

/* Descriptor type codes (USB 2.0 / UAC 2.0) */
enum {
    DESC_TYPE_DEVICE        = 0x01,
    DESC_TYPE_CONFIGURATION = 0x02,
    DESC_TYPE_STRING        = 0x03,
    DESC_TYPE_INTERFACE     = 0x04,
    DESC_TYPE_ENDPOINT      = 0x05,
    DESC_TYPE_CS_INTERFACE  = 0x24,   /* class-specific: interface */
    DESC_TYPE_CS_ENDPOINT   = 0x25,   /* class-specific: endpoint  */
};

/* UAC 2.0 class-specific descriptor subtypes */
enum {
    CS_AC_HEADER          = 0x01,
    CS_AC_INPUT_TERMINAL  = 0x02,
    CS_AC_OUTPUT_TERMINAL = 0x03,
    CS_AC_FEATURE_UNIT    = 0x06,
    CS_AC_CLOCK_SOURCE    = 0x0A,
    CS_AS_GENERAL         = 0x01,
    CS_AS_FORMAT_TYPE     = 0x02,
};

/* Unit / terminal / clock IDs (unique inside the audio function) */
#define UAC2_CLOCK_ID   0x0A
#define UAC2_IT_ID      1      /* Input Terminal  (USB Streaming) */
#define UAC2_FU_ID      2      /* Feature Unit                    */
#define UAC2_OT_ID      3      /* Output Terminal (Speaker)       */

/* Endpoints */
#define UAC2_EP_OUT     0x01   /* ISO OUT: audio data  (host -> device) */
#define UAC2_EP_IN      0x81   /* ISO IN : explicit feedback (device -> host) */

/* Max ISO OUT payload per microframe:
 * 192 kHz * 2 ch * 4 B = 1536 B/frame = 192 B/microframe (HS: 8 uframes/frame) */
#define UAC2_EP_OUT_PKT 192

/* Feature Unit control bitmask (32-bit little-endian, per channel):
 * D0 = Mute, D1 = Volume  ->  0x00000003 */
#define UAC2_FU_CONTROL 0x00000003u

/* ------------------------ audio format table ------------------------ */

typedef struct {
    uint32_t rate;      /* sample rate, Hz       */
    uint8_t  subslot;   /* bytes per sample: 2/3/4 */
    uint8_t  bits;      /* bit resolution: 16/24/32 */
} audio_format_t;

/* One AudioStreaming alt setting per entry. Remove entries you don't need. */
static const audio_format_t audio_formats[] = {
    {  44100, 2, 16 },
    {  44100, 3, 24 },
    {  44100, 4, 32 },
    {  48000, 2, 16 },
    {  48000, 3, 24 },
    {  48000, 4, 32 },
    {  96000, 2, 16 },
    {  96000, 3, 24 },
    {  96000, 4, 32 },
    { 192000, 2, 16 },
    { 192000, 3, 24 },
    { 192000, 4, 32 },
};

#define UAC2_FORMAT_COUNT ((int)(sizeof(audio_formats) / sizeof(audio_formats[0])))

/* Descriptor section lengths, bytes */
#define UAC2_AC_CS_LEN  (9 + 8 + 17 + 18 + 12)          /* 64: AC header wTotalLength */
#define UAC2_AC_LEN     (9 + UAC2_AC_CS_LEN)            /* 73: std iface + CS        */
#define UAC2_ALT0_LEN   9                               /* AS alt 0                 */
#define UAC2_ALT_LEN    (9 + 16 + 6 + 7 + 8 + 9)        /* 55: one AS alt setting   */

#define UAC2_CFG_LEN (9 + UAC2_AC_LEN + UAC2_ALT0_LEN + UAC2_ALT_LEN * UAC2_FORMAT_COUNT)

/* ------------------------- device descriptor ------------------------- */

static const tusb_desc_device_t desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = DESC_TYPE_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = 0x00,     /* defined at interface level */
    .bDeviceSubClass    = 0x00,
    .bDeviceProtocol    = 0x00,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,
    .iManufacturer      = 1,
    .iProduct           = 2,
    .iSerialNumber      = 3,
    .bNumConfigurations = 1,
};

/* --------------------- configuration descriptor ---------------------- */

static uint8_t _cfg_desc[UAC2_CFG_LEN];

#define ADD_U8(p, v)  do { (p)[0] = (uint8_t)(v); (p) += 1; } while (0)
#define ADD_U16(p, v) do { uint16_t _v = (uint16_t)(v); (p)[0] = (uint8_t)(_v); (p)[1] = (uint8_t)(_v >> 8); (p) += 2; } while (0)
#define ADD_U32(p, v) do { uint32_t _v = (uint32_t)(v); (p)[0] = (uint8_t)(_v); (p)[1] = (uint8_t)(_v >> 8); (p)[2] = (uint8_t)(_v >> 16); (p)[3] = (uint8_t)(_v >> 24); (p) += 4; } while (0)

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    if (index != 0) return NULL;

    uint8_t *p = _cfg_desc;

    /* --- Configuration descriptor (9 bytes) --- */
    ADD_U8(p, 9);
    ADD_U8(p, DESC_TYPE_CONFIGURATION);
    uint8_t *p_total = p;           /* remember where wTotalLength goes */
    ADD_U16(p, 0);                  /* patched at the end */
    ADD_U8(p, 2);                   /* bNumInterfaces: AC + AS */
    ADD_U8(p, 1);                   /* bConfigurationValue */
    ADD_U8(p, 0);                   /* iConfiguration */
    ADD_U8(p, 0x80);                /* bmAttributes: bus-powered (0xC0 = self-powered) */
    ADD_U8(p, 100);                 /* bMaxPower: 200 mA (2 mA units) */

    /* --- AudioControl interface (9 bytes) --- */
    ADD_U8(p, 9);
    ADD_U8(p, DESC_TYPE_INTERFACE);
    ADD_U8(p, 0);                   /* bInterfaceNumber = 0 */
    ADD_U8(p, 0);                   /* bAlternateSetting */
    ADD_U8(p, 0);                   /* bNumEndpoints */
    ADD_U8(p, 0x01);                /* bInterfaceClass: Audio */
    ADD_U8(p, 0x01);                /* bInterfaceSubClass: AudioControl */
    ADD_U8(p, 0x20);                /* bInterfaceProtocol: UAC 2.0 */
    ADD_U8(p, 0);                   /* iInterface */

    /* --- Class-specific AC header (9 bytes) --- */
    ADD_U8(p, 9);
    ADD_U8(p, DESC_TYPE_CS_INTERFACE);
    ADD_U8(p, CS_AC_HEADER);
    ADD_U16(p, 0x0200);             /* bcdADC: 2.00 */
    ADD_U8(p, 0x00);                /* bCategory: Undefined (0x01 = desktop speaker) */
    ADD_U16(p, UAC2_AC_CS_LEN);     /* wTotalLength of AC CS descriptors */
    ADD_U8(p, 0x00);                /* bmControls */

    /* --- Clock source (8 bytes) --- */
    ADD_U8(p, 8);
    ADD_U8(p, DESC_TYPE_CS_INTERFACE);
    ADD_U8(p, CS_AC_CLOCK_SOURCE);
    ADD_U8(p, UAC2_CLOCK_ID);       /* bClockID */
    ADD_U8(p, 0x01);                /* bmAttributes: internal fixed clock */
    ADD_U8(p, 0x00);                /* bmControls */
    ADD_U8(p, 0x00);                /* bAssocTerminal */
    ADD_U8(p, 0x00);                /* iClockSource */

    /* --- Input terminal (17 bytes): USB streaming --- */
    ADD_U8(p, 17);
    ADD_U8(p, DESC_TYPE_CS_INTERFACE);
    ADD_U8(p, CS_AC_INPUT_TERMINAL);
    ADD_U8(p, UAC2_IT_ID);          /* bTerminalID */
    ADD_U16(p, 0x0101);             /* wTerminalType: USB Streaming */
    ADD_U8(p, 0x00);                /* bAssocTerminal */
    ADD_U8(p, UAC2_CLOCK_ID);       /* bCSourceID */
    ADD_U8(p, 2);                   /* bNrChannels: stereo */
    ADD_U32(p, 0x00000003);         /* bmChannelConfig: Left Front + Right Front */
    ADD_U8(p, 0x00);                /* iChannelNames */
    ADD_U16(p, 0x0000);             /* bmControls */
    ADD_U8(p, 0x00);                /* iTerminal */

    /* --- Feature unit (18 bytes): Volume + Mute --- */
    ADD_U8(p, 18);
    ADD_U8(p, DESC_TYPE_CS_INTERFACE);
    ADD_U8(p, CS_AC_FEATURE_UNIT);
    ADD_U8(p, UAC2_FU_ID);          /* bUnitID */
    ADD_U8(p, UAC2_IT_ID);          /* bSourceID = Input Terminal */
    ADD_U32(p, UAC2_FU_CONTROL);    /* bmaControls[0]: Master channel */
    ADD_U32(p, UAC2_FU_CONTROL);    /* bmaControls[1]: channel 1 (left) */
    ADD_U32(p, UAC2_FU_CONTROL);    /* bmaControls[2]: channel 2 (right) */
    ADD_U8(p, 0x00);                /* iFeature */

    /* --- Output terminal (12 bytes): speaker --- */
    ADD_U8(p, 12);
    ADD_U8(p, DESC_TYPE_CS_INTERFACE);
    ADD_U8(p, CS_AC_OUTPUT_TERMINAL);
    ADD_U8(p, UAC2_OT_ID);          /* bTerminalID */
    ADD_U16(p, 0x0301);             /* wTerminalType: Speaker */
    ADD_U8(p, 0x00);                /* bAssocTerminal */
    ADD_U8(p, UAC2_FU_ID);          /* bSourceID = Feature Unit */
    ADD_U8(p, UAC2_CLOCK_ID);       /* bCSourceID */
    ADD_U16(p, 0x0000);             /* bmControls */
    ADD_U8(p, 0x00);                /* iTerminal */

    /* --- AudioStreaming interface, alt 0 (zero bandwidth) --- */
    ADD_U8(p, 9);
    ADD_U8(p, DESC_TYPE_INTERFACE);
    ADD_U8(p, 1);                   /* bInterfaceNumber = 1 */
    ADD_U8(p, 0);                   /* bAlternateSetting = 0 */
    ADD_U8(p, 0);                   /* bNumEndpoints = 0 */
    ADD_U8(p, 0x01);                /* class Audio */
    ADD_U8(p, 0x02);                /* subclass AudioStreaming */
    ADD_U8(p, 0x20);                /* protocol UAC 2.0 */
    ADD_U8(p, 0);                   /* iInterface */

    /* --- AudioStreaming alt settings 1..N --- */
    for (int i = 0; i < UAC2_FORMAT_COUNT; i++)
    {
        /* Standard interface descriptor (9 bytes) */
        ADD_U8(p, 9);
        ADD_U8(p, DESC_TYPE_INTERFACE);
        ADD_U8(p, 1);               /* bInterfaceNumber = 1 */
        ADD_U8(p, (uint8_t)(i + 1));/* bAlternateSetting */
        ADD_U8(p, 2);               /* bNumEndpoints: data OUT + feedback IN */
        ADD_U8(p, 0x01);
        ADD_U8(p, 0x02);
        ADD_U8(p, 0x20);
        ADD_U8(p, 0);

        /* Class-specific AS general (16 bytes) */
        ADD_U8(p, 16);
        ADD_U8(p, DESC_TYPE_CS_INTERFACE);
        ADD_U8(p, CS_AS_GENERAL);
        ADD_U8(p, UAC2_IT_ID);      /* bTerminalLink = Input Terminal */
        ADD_U8(p, 0x00);            /* bmControls */
        ADD_U8(p, 0x01);            /* bFormatType: FORMAT_TYPE_I */
        ADD_U32(p, 0x00000001);     /* bmFormats: PCM */
        ADD_U8(p, 2);               /* bNrChPins */
        ADD_U32(p, 0x00000003);     /* bmChannelConfig: L + R */
        ADD_U8(p, 0x00);            /* iChannelNames */

        /* Class-specific AS format type I (6 bytes) */
        ADD_U8(p, 6);
        ADD_U8(p, DESC_TYPE_CS_INTERFACE);
        ADD_U8(p, CS_AS_FORMAT_TYPE);
        ADD_U8(p, 0x01);            /* bFormatType: PCM */
        ADD_U8(p, audio_formats[i].subslot);
        ADD_U8(p, audio_formats[i].bits);

        /* ISO OUT data endpoint (7 bytes) — asynchronous */
        ADD_U8(p, 7);
        ADD_U8(p, DESC_TYPE_ENDPOINT);
        ADD_U8(p, UAC2_EP_OUT);
        ADD_U8(p, 0x05);            /* bmAttributes: ISO + async + data */
        ADD_U16(p, UAC2_EP_OUT_PKT);
        ADD_U8(p, 4);               /* bInterval: 2^(4-1) = 8 uframes = 1 ms */

        /* Class-specific AS ISO data endpoint (8 bytes) */
        ADD_U8(p, 8);
        ADD_U8(p, DESC_TYPE_CS_ENDPOINT);
        ADD_U8(p, CS_AS_GENERAL);
        ADD_U8(p, 0x00);            /* bmAttributes */
        ADD_U8(p, 0x00);            /* bmControls */
        ADD_U8(p, 0x00);            /* bLockDelayUnits */
        ADD_U16(p, 0x0000);         /* wLockDelay */

        /* ISO IN feedback endpoint (9 bytes) */
        ADD_U8(p, 9);
        ADD_U8(p, DESC_TYPE_ENDPOINT);
        ADD_U8(p, UAC2_EP_IN);
        ADD_U8(p, 0x11);            /* bmAttributes: ISO + no sync + feedback */
        ADD_U16(p, 4);              /* wMaxPacketSize: 4-byte feedback value */
        ADD_U8(p, 4);               /* bInterval: 1 ms */
        ADD_U8(p, 0);               /* bRefresh */
        ADD_U8(p, 0);               /* bSynchAddress */
    }

    /* patch wTotalLength */
    uint16_t total = (uint16_t)(p - _cfg_desc);
    p_total[0] = (uint8_t)(total);
    p_total[1] = (uint8_t)(total >> 8);

    return _cfg_desc;
}

/* ------------------------- TinyUSB callbacks ------------------------- */

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&desc_device;
}

/* NOTE: UAC 2.0 does not require a BOS descriptor. Add tud_descriptor_bos_cb()
 * here later only if you need LPM / WebUSB / Microsoft OS descriptors. */

static uint16_t _desc_str[32];

static char const *string_desc_arr[] = {
    (char const[]){ 0x09, 0x04 },     /* 0: English (US), langid 0x0409 */
    "Reflex Audio",                   /* 1: manufacturer */
    "Reflex 2.0 USB Audio",           /* 2: product */
    "000001",                         /* 3: serial */
};

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    uint8_t chr_count = 0;

    if (index == 0) {
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else if (index < TU_ARRAY_SIZE(string_desc_arr)) {
        char const *str = string_desc_arr[index];
        chr_count = (uint8_t)strlen(str);
        if (chr_count >= TU_ARRAY_SIZE(_desc_str)) return NULL;
        for (uint8_t i = 0; i < chr_count; i++) {
            _desc_str[1 + i] = (uint16_t)str[i];
        }
    } else {
        return NULL;
    }

    _desc_str[0] = (uint16_t)((DESC_TYPE_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}
