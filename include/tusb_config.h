/*
 * tusb_config.h — конфигурация TinyUSB для Reflex 2.0 (STM32F723ZET6)
 *
 * Профиль: USB Audio Class 2.0 (UAC 2.0), High-Speed (внутренний PHY),
 * стерео-воспроизведение (host -> устройство), асинхронная обратная связь.
 *
 * Этот файл должен лежать в include/tusb_config.h (TinyUSB ищет его там,
 * путь include/ добавлен фреймворком в список инклудов).
 *
 * ВАЖНО по тактовым сигналам (частая ловушка на F723):
 *   - Внутренний High-Speed PHY OTG_HS требует 60 МГц. На STM32F723 этот
 *     клок берётся от HSE 24 МГц (кварц платы Reflex 2.0) через PLL.
 *   - Эта настройка делается НЕ здесь, а в HAL (SystemClock_Config в main.c,
 *     шаг позже). Если её не сделать — устройство не заэнумерируется на HS.
 *   - Клок 48 МГц (PLLQ) относится к OTG_FS; для HS он не используется.
 */

#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

/*-----------------------------------------------------------------------*/
/* ОБЩАЯ КОНФИГУРАЦИЯ                                                     */
/*-----------------------------------------------------------------------*/

/* MCU и ОС. Эти же макросы продублированы в platformio.ini (build_flags),
 * поэтому оборачиваем в #ifndef, чтобы не было конфликта переопределений. */
#ifndef CFG_TUSB_MCU
#define CFG_TUSB_MCU  OPT_MCU_STM32F7
#endif

#ifndef CFG_TUSB_OS
#define CFG_TUSB_OS    OPT_OS_NONE
#endif

#ifndef CFG_TUSB_DEBUG
#define CFG_TUSB_DEBUG 0
#endif

/* Размещение буферов USB. По умолчанию — обычная SRAM (0x2000_0000).
 * НЕ кладите буферы USB в DTCM (0x2000_0000 на M7 — это обычная SRAM, а
 * DTCM/ITCM недоступны для DMA). Если захотите перенести буферы — только
 * в регион, доступный DMA1/DMA2. */
#ifndef CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_SECTION
#endif

#ifndef CFG_TUSB_MEM_ALIGN
#define CFG_TUSB_MEM_ALIGN  TU_ATTR_ALIGNED(4)
#endif

/* Номер root hub port (на STM32 используется RHPORT0). */
#ifndef BOARD_TUD_RHPORT
#define BOARD_TUD_RHPORT 0
#endif

/* Режим: Device + High-Speed (внутренний PHY OTG_HS, PB14=DM / PB15=DP).
 * OPT_MODE_DEVICE = 0, OPT_MODE_HIGH_SPEED = 2 => 0x02. */
#ifndef CFG_TUSB_RHPORT0_MODE
#define CFG_TUSB_RHPORT0_MODE  (OPT_MODE_DEVICE | OPT_MODE_HIGH_SPEED)
#endif

/*-----------------------------------------------------------------------*/
/* КОНФИГУРАЦИЯ DEVICE-СТЕКА                                              */
/*-----------------------------------------------------------------------*/

/* Размер EP0 (control). 64 байта — стандарт для USB 2.0 HS/FS. */
#ifndef CFG_TUD_ENDPOINT0_SIZE
#define CFG_TUD_ENDPOINT0_SIZE 64
#endif

/*--------------------- USB Audio Class 2.0 -----------------------------*/

/* Включаем драйвер UAC2. */
#define CFG_TUD_AUDIO  1

/*
 * Направление потоков в терминах TinyUSB:
 *   "TX" = device -> host (EP IN)  — микрофонный тракт (у нас НЕ используется)
 *   "RX" = host -> device (EP OUT) — тракт воспроизведения (наш случай)
 *
 * Наш дескриптор из usb_descriptors.c описывает только EP OUT (данные от
 * хоста к устройству) и EP IN (explicit feedback). Поэтому включаем только
 * RX-путь и feedback.
 */

/* --- Тракт воспроизведения (RX / EP OUT) --- */
#define CFG_TUD_AUDIO_ENABLE_EP_OUT                1
#define CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_RX         2      /* стерео        */
#define CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_RX 2      /* 16 бит в FIFO */
#define CFG_TUD_AUDIO_FUNC_1_N_RX_SUPP_SW_FIFO     2      /* глубина FIFO  */

/* Максимальный размер ISO OUT пакета за микрофрейм (High-Speed = 8 мкфр/мс):
 *   192 кГц * 2 кан. * 4 байта = 1536 Б/кадр / 8 = 192 Б/микрофрейм.
 * Совпадает с UAC2_EP_OUT_PKT в usb_descriptors.c. */
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX         192

/* Программный буфер FIFO (байт). Должен быть кратен размеру элемента FIFO
 * (N_BYTES_PER_SAMPLE_RX * N_CHANNELS_RX = 4 байта). 2048 Б = 512 стерео-
 * кадров по 16 бит ≈ 2.7 мс звука на 192 кГц. Можно увеличить при
 * необходимости (оставаясь степенью двойки для быстрого пути tu_fifo). */
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ      2048

/* --- Микрофонный тракт (TX / EP IN) отключаем --- */
#define CFG_TUD_AUDIO_ENABLE_EP_IN                 0

/* --- Explicit Feedback (EP IN) --- */
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP           1
/* Формат feedback-значения по UAC2: 4 байта (10.14 fixed-point) = 1 микрофрейм
 * на частоте 8 кГц. Совпадает с wMaxPacketSize=4 в usb_descriptors.c. */
#define CFG_TUD_AUDIO_FUNC_1_FEEDBACK_EP_IN_SZ_MAX 4

/*
 * ПРИМЕЧАНИЕ по 16/24/32 битам:
 * FIFO TinyUSB имеет фиксированную разрядность (N_BYTES_PER_SAMPLE_RX = 2,
 * т.е. 16 бит), а дескриптор рекламирует и 24/32-битные alt-настройки.
 * Поэтому в usb_audio.c (шаг 4) мы НЕ будем полагаться на tud_audio_n_read()
 * для 24/32 бит: в коллбэке tud_audio_n_rx_done_pre_read_cb() будем читать
 * сырые байты из буфера эндпоинта и конвертировать в 32 бита перед
 * масштабированием громкости и DMA в I2S. 16-битный FIFO здесь выбран как
 * самый компактный и достаточный для старта.
 */

#ifdef __cplusplus
}
#endif

#endif /* _TUSB_CONFIG_H_ */
