/*
 * usb_audio.c — USB Audio Class 2.0: обработка громкости/mute, приём потока,
 *              масштабирование сэмплов и Explicit Feedback.
 *
 * Board : Reflex 2.0 (STM32F723ZET6), TinyUSB device stack, High-Speed UAC2.
 * Пары:  usb_descriptors.c (топология FU ID=2, EP OUT=0x01, EP IN=0x81),
 *        tusb_config.h (RX FIFO 16 бит, EP OUT до 192 Б/микрофрейм).
 *
 * Что реализовано здесь:
 *   1. tud_audio_set_req_entity_cb / tud_audio_get_req_entity_cb — приём
 *      Volume (1/256 дБ) и Mute по Master Channel 0 и каналам 1/2.
 *   2. Перевод дБ -> линейный коэффициент усиления (Q31), плавная линейная
 *      интерполяция коэффициента (без щелчков).
 *   3. Масштабирование 16/24/32-битных сэмплов (64-битное умножение) перед
 *      отправкой в кольцевой буфер DMA (через audio_output_push из main.c).
 *   4. Приём сырого аудиопотока из FIFO TinyUSB.
 *   5. Расчёт и отправка Explicit Feedback (16.16, сэмплов на 1 мс).
 */

#include <string.h>

#include "tusb.h"
#include "device/usbd.h"   /* usbd_edpt_xfer(), usbd_edpt_busy() */

/* ------------------------------------------------------------------ */
/*  Локальные константы (должны совпадать с usb_descriptors.c)         */
/* ------------------------------------------------------------------ */
#define UAC2_FU_ID        2     /* Feature Unit                        */
#define UAC2_EP_IN        0x81  /* ISO IN: explicit feedback           */
#define UAC2_EP_OUT       0x01  /* ISO OUT: аудио-данные host->device  */
#define UAC2_EP_OUT_MAX   192   /* макс. байт за микрофрейм (HS)       */

/* Коды class-specific запросов (Audio 2.0, п. A.17) */
enum {
    CS_REQ_SET_CUR = 0x01,
    CS_REQ_GET_CUR = 0x81,
    CS_REQ_GET_MIN = 0x82,
    CS_REQ_GET_MAX = 0x83,
    CS_REQ_GET_RES = 0x84,
};

/* Control-селекторы Feature Unit */
enum {
    CS_CTRL_MUTE   = 0x01,
    CS_CTRL_VOLUME = 0x02,
};

/* Параметры Volume (в 1/256 дБ) */
#define VOL_MIN_DB256  ((int16_t)0x8001)  /* -127.996 дБ               */
#define VOL_MAX_DB256  ((int16_t)0x0000)  /* 0 дБ (без усиления)       */
#define VOL_RES_DB256  ((int16_t)0x0001)  /* шаг 1/256 дБ              */

/* ------------------------------------------------------------------ */
/*  Состояние громкости и mute                                          */
/* ------------------------------------------------------------------ */

/* Каналы Feature Unit: [0]=Master, [1]=left, [2]=right */
static int16_t _vol_db256[3] = { 0, 0, 0 };   /* текущее значение, 1/256 дБ */
static bool    _mute[3]      = { false, false, false };

/*
 * Усиление в Q31 (1.0 == 0x7FFFFFFF). Отдельно для левого и правого,
 * потому что Master умножается на канальный уровень.
 */
static int32_t _gain_target_l = 0x7FFFFFFF;
static int32_t _gain_target_r = 0x7FFFFFFF;
static int32_t _gain_cur_l    = 0x7FFFFFFF;
static int32_t _gain_cur_r    = 0x7FFFFFFF;
static int32_t _gain_step_l   = 0;
static int32_t _gain_step_r   = 0;
static uint32_t _gain_ramp_left = 0;   /* сколько сэмплов осталось в рампе */

/* Длина рампы: ~2.7 мс на 192 кГц, ~11.6 мс на 44.1 кГц — без щелчков */
#define VOL_RAMP_SAMPLES 512

/* Буферы для control-передачи (должны жить дольше, чем стадия данных) */
static uint8_t _set_buf[4];   /* приём данных SET_CUR (OUT)           */
static uint8_t _get_buf[4];   /* отправка данных GET_*  (IN)          */

/* Двухфазное применение пришедшего значения громкости.
 * Данные SET_CUR приходят в буфер АСИНХРОННО (в USB-прерывании EP0),
 * поэтому применяем их на СЛЕДУЮЩЕМ проходе audio_task().            */
static volatile uint8_t _set_pending = 0;  /* 0 idle, 1 armed, 2 ready */
static uint8_t _set_cs, _set_cn, _set_len;

/* ------------------------------------------------------------------ */
/*  Формат (зеркало таблицы в usb_descriptors.c — держать в синхроне!) */
/* ------------------------------------------------------------------ */
typedef struct {
    uint32_t rate;      /* Гц                       */
    uint8_t  subslot;   /* байт на сэмпл: 2/3/4     */
    uint8_t  bits;      /* значимых бит: 16/24/32   */
} audio_fmt_t;

static const audio_fmt_t _fmts[] = {
    {  44100, 2, 16 }, {  44100, 3, 24 }, {  44100, 4, 32 },
    {  48000, 2, 16 }, {  48000, 3, 24 }, {  48000, 4, 32 },
    {  96000, 2, 16 }, {  96000, 3, 24 }, {  96000, 4, 32 },
    { 192000, 2, 16 }, { 192000, 3, 24 }, { 192000, 4, 32 },
};
#define FORMAT_COUNT ((int)(sizeof(_fmts) / sizeof(_fmts[0])))

static const audio_fmt_t *_cur_fmt = &_fmts[0];
static volatile bool _streaming = false;

/* ------------------------------------------------------------------ */
/*  дБ (1/256) -> линейное усиление Q31, БЕЗ libm                       */
/* ------------------------------------------------------------------ */

/* 2^x для x <= 0 (разложение в ряд e^(x*ln2)), масштаб степенью двойки */
static float scale2f(float x, int n)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    int e = (int)((bits >> 23) & 0xFFu) + n;
    if (e >= 255) return 3.4028235e38f;  /* переполнение (у нас не бывает) */
    if (e <= 0)   return 0.0f;           /* недостижимо в нашем диапазоне */
    bits = (bits & 0x807FFFFFu) | ((uint32_t)e << 23);
    memcpy(&x, &bits, sizeof(x));
    return x;
}

static float exp2f_approx(float x)
{
    int i = (int)x;                 /* отбрасывание к нулю */
    float f = x - (float)i;         /* дробная часть       */
    if (f < 0.0f) { f += 1.0f; i -= 1; }   /* теперь f in [0,1) */

    /* 2^f = e^(f*ln2), ряд до x^6 (ошибка < 0.002 дБ) */
    float y = f * 0.6931471805599453f;
    float p = 1.0f + y * (1.0f + y * (0.5f + y * (0.16666666666666666f
               + y * (0.041666666666666664f + y * (0.008333333333333333f
               + y * 0.001388888888888889f)))));
    return scale2f(p, i);
}

/* db256: -127.996..0 дБ -> Q31 [0..1.0] */
static int32_t volume_db256_to_gain_q31(int16_t db256)
{
    if (db256 > 0) db256 = 0;                      /* не усиливаем выше 0 дБ */
    if (db256 < VOL_MIN_DB256) db256 = VOL_MIN_DB256;

    /* gain = 10^(db/20) = 2^(db * log2(10)/20), db = db256/256
     * константа = log2(10)/20/256 = 0.00064881408... */
    float x = (float)db256 * 0.000648814081032687f;
    float g = exp2f_approx(x);

    if (g >= 1.0f) return 0x7FFFFFFF;
    if (g <= 0.0f) return 0;
    return (int32_t)(g * 2147483647.0f);
}

/* ------------------------------------------------------------------ */
/*  Пересчёт целевого усиления и запуск рампы                           */
/* ------------------------------------------------------------------ */

static void audio_update_gain_targets(void)
{
    /* Левый: master * ch1; Правый: master * ch2; mute гасит канал */
    float gl = (_mute[0] || _mute[1]) ? 0.0f
             : (float)volume_db256_to_gain_q31(_vol_db256[0]) / 2147483647.0f
             * (float)volume_db256_to_gain_q31(_vol_db256[1]) / 2147483647.0f;
    float gr = (_mute[0] || _mute[2]) ? 0.0f
             : (float)volume_db256_to_gain_q31(_vol_db256[0]) / 2147483647.0f
             * (float)volume_db256_to_gain_q31(_vol_db256[2]) / 2147483647.0f;

    int32_t tl = (gl >= 1.0f) ? 0x7FFFFFFF : (gl <= 0.0f) ? 0 : (int32_t)(gl * 2147483647.0f);
    int32_t tr = (gr >= 1.0f) ? 0x7FFFFFFF : (gr <= 0.0f) ? 0 : (int32_t)(gr * 2147483647.0f);

    _gain_target_l = tl;
    _gain_target_r = tr;
    _gain_step_l   = (tl - _gain_cur_l) / (int32_t)VOL_RAMP_SAMPLES;
    _gain_step_r   = (tr - _gain_cur_r) / (int32_t)VOL_RAMP_SAMPLES;
    _gain_ramp_left = VOL_RAMP_SAMPLES;

    /* заготовка дублирования уровня на внешний ЦАП/DSP по I2C (main.c) */
    audio_volume_sync_i2c();
}

/* ------------------------------------------------------------------ */
/*  Масштабирование сэмпла (64-битная арифметика)                       */
/* ------------------------------------------------------------------ */

static inline int32_t apply_gain_q31(int32_t s, int32_t gain)
{
    return (int32_t)(((int64_t)s * (int64_t)gain) >> 31);
}

/* Один шаг рампы + применение к стереопаре */
static inline void audio_apply_gain_stereo(int32_t *l, int32_t *r)
{
    if (_gain_ramp_left > 0) {
        _gain_cur_l += _gain_step_l;
        _gain_cur_r += _gain_step_r;
        if (--_gain_ramp_left == 0) {   /* доводка точно в цель */
            _gain_cur_l = _gain_target_l;
            _gain_cur_r = _gain_target_r;
        }
    }
    *l = apply_gain_q31(*l, _gain_cur_l);
    *r = apply_gain_q31(*r, _gain_cur_r);
}

/* ------------------------------------------------------------------ */
/*  Разбор сэмпла из байт (16/24/32 бит) и нормализация в 32 бита       */
/* ------------------------------------------------------------------ */

static inline int32_t read_sample(const uint8_t *p, uint8_t subslot)
{
    switch (subslot) {
        case 4: /* 32 бита, little-endian */
            return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8)
                   | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
        case 3: { /* 24 бита, знаковое расширение из 24 бит */
            int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8)
                       | ((uint32_t)p[2] << 16));
            return (v << 8) >> 8;
        }
        case 2:
        default: { /* 16 бит */
            int16_t s16 = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
            return (int32_t)s16;
        }
    }
}

/* Нормализация к полной 32-битной шкале (I2S задаётся на 32-битный слот) */
static inline int32_t normalize32(int32_t v, uint8_t bits)
{
    return v << (32 - bits);
}

/* ------------------------------------------------------------------ */
/*  Обработка принятых байт -> 32-бит стерео -> gain -> DMA             */
/* ------------------------------------------------------------------ */

#define MAX_OUT_FRAMES (UAC2_EP_OUT_MAX / 4)  /* 16-бит стерео: 48 кадров */
static int32_t _out_buf[MAX_OUT_FRAMES * 2];

static void audio_process_bytes(const uint8_t *data, uint16_t len, uint8_t alt)
{
    if (alt == 0 || alt > FORMAT_COUNT) return;
    const audio_fmt_t *f = &_fmts[alt - 1];
    uint8_t subslot = f->subslot;
    uint8_t bits    = f->bits;
    uint16_t stride = (uint16_t)(subslot * 2);   /* байт на стереокадр */
    uint16_t frames = len / stride;
    if (frames > MAX_OUT_FRAMES) frames = MAX_OUT_FRAMES;

    for (uint16_t i = 0; i < frames; i++) {
        const uint8_t *p = data + i * stride;
        int32_t l = normalize32(read_sample(p, subslot), bits);
        int32_t r = normalize32(read_sample(p + subslot, subslot), bits);
        audio_apply_gain_stereo(&l, &r);
        _out_buf[2 * i]     = l;
        _out_buf[2 * i + 1] = r;
    }

    audio_output_push(_out_buf, frames);
}

/* ------------------------------------------------------------------ */
/*  Приём аудиопотока из FIFO TinyUSB                                   */
/* ------------------------------------------------------------------ */

bool tud_audio_n_rx_done_pre_read_cb(uint8_t rhport, uint16_t n_bytes_received,
                                     uint8_t func_id, uint8_t ep_out,
                                     uint8_t cur_alt_setting)
{
    (void) rhport;
    (void) ep_out;

    if (cur_alt_setting == 0 || n_bytes_received == 0) return true;

    /* FIFO сконфигурирован 16-бит (2 байта/элемент), поэтому читаем
     * n_bytes_received/2 элементов = точный исходный байтовый поток.
     * Затем сами конвертируем 16/24/32 бита в 32 бита. */
    static uint8_t raw[UAC2_EP_OUT_MAX];
    uint16_t const n_elem = n_bytes_received / 2;
    if (n_bytes_received > sizeof(raw)) n_bytes_received = sizeof(raw);

    uint16_t n_read  = tud_audio_n_read(func_id, raw, n_elem);
    uint16_t n_bytes = (uint16_t)(n_read * 2);

    audio_process_bytes(raw, n_bytes, cur_alt_setting);
    return true;
}

/* ------------------------------------------------------------------ */
/*  Коллбэки Feature Unit (громкость / mute)                            */
/* ------------------------------------------------------------------ */

static void audio_apply_set_value(void)
{
    if (_set_cn > 2) return;

    if (_set_cs == CS_CTRL_VOLUME && _set_len == 2) {
        int16_t v = (int16_t)((uint16_t)_set_buf[0] | ((uint16_t)_set_buf[1] << 8));
        _vol_db256[_set_cn] = v;
        audio_update_gain_targets();
    } else if (_set_cs == CS_CTRL_MUTE && _set_len == 1) {
        _mute[_set_cn] = (_set_buf[0] != 0);
        audio_update_gain_targets();
    }
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    uint8_t entity = tu_u16_low(p_request->wIndex);
    if (entity != UAC2_FU_ID) return false;

    uint8_t cs = tu_u16_high(p_request->wValue);  /* control selector */
    uint8_t cn = tu_u16_low(p_request->wValue);   /* channel number   */
    if (cn > 2) return false;

    if (p_request->bRequest != CS_REQ_SET_CUR) return false;

    uint16_t len = p_request->wLength;
    if ((cs == CS_CTRL_VOLUME && len != 2) ||
        (cs == CS_CTRL_MUTE   && len != 1)) {
        return false;
    }
    if (len > sizeof(_set_buf)) return false;

    /* Принять данные (data OUT stage) в статический буфер; применим
     * отложенно в audio_task(), когда данные гарантированно доставлены. */
    if (!tud_control_xfer(rhport, p_request, _set_buf, len)) return false;

    _set_cs = cs;
    _set_cn = cn;
    _set_len = (uint8_t)len;
    _set_pending = 1;
    return true;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    uint8_t entity = tu_u16_low(p_request->wIndex);
    if (entity != UAC2_FU_ID) return false;

    uint8_t cs = tu_u16_high(p_request->wValue);
    uint8_t cn = tu_u16_low(p_request->wValue);
    if (cn > 2) return false;

    switch (p_request->bRequest) {
        case CS_REQ_GET_CUR:
            if (cs == CS_CTRL_VOLUME) {
                int16_t v = _vol_db256[cn];
                _get_buf[0] = (uint8_t)(v & 0xFF);
                _get_buf[1] = (uint8_t)((v >> 8) & 0xFF);
                return tud_control_xfer(rhport, p_request, _get_buf, 2);
            } else if (cs == CS_CTRL_MUTE) {
                _get_buf[0] = _mute[cn] ? 1 : 0;
                return tud_control_xfer(rhport, p_request, _get_buf, 1);
            }
            break;

        case CS_REQ_GET_MIN:
            if (cs == CS_CTRL_VOLUME) {
                int16_t v = VOL_MIN_DB256;
                _get_buf[0] = (uint8_t)(v & 0xFF);
                _get_buf[1] = (uint8_t)((v >> 8) & 0xFF);
                return tud_control_xfer(rhport, p_request, _get_buf, 2);
            } else if (cs == CS_CTRL_MUTE) {
                _get_buf[0] = 0;
                return tud_control_xfer(rhport, p_request, _get_buf, 1);
            }
            break;

        case CS_REQ_GET_MAX:
            if (cs == CS_CTRL_VOLUME) {
                int16_t v = VOL_MAX_DB256;
                _get_buf[0] = (uint8_t)(v & 0xFF);
                _get_buf[1] = (uint8_t)((v >> 8) & 0xFF);
                return tud_control_xfer(rhport, p_request, _get_buf, 2);
            } else if (cs == CS_CTRL_MUTE) {
                _get_buf[0] = 1;
                return tud_control_xfer(rhport, p_request, _get_buf, 1);
            }
            break;

        case CS_REQ_GET_RES:
            if (cs == CS_CTRL_VOLUME) {
                int16_t v = VOL_RES_DB256;
                _get_buf[0] = (uint8_t)(v & 0xFF);
                _get_buf[1] = (uint8_t)((v >> 8) & 0xFF);
                return tud_control_xfer(rhport, p_request, _get_buf, 2);
            } else if (cs == CS_CTRL_MUTE) {
                _get_buf[0] = 1;
                return tud_control_xfer(rhport, p_request, _get_buf, 1);
            }
            break;

        default:
            return false;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/*  Смена alt-настройки (начало/остановка потока)                       */
/* ------------------------------------------------------------------ */

static void audio_set_streaming(uint8_t alt)
{
    if (alt == 0) {
        if (_streaming) {
            _streaming = false;
            audio_on_stream_stop();
        }
        return;
    }
    if (alt > FORMAT_COUNT) return;

    _cur_fmt = &_fmts[alt - 1];
    /* Номинальный feedback: сэмплов на 1 мс в 16.16 = rate*65536/1000 */
    _feedback_nominal = (uint32_t)(((uint64_t)_cur_fmt->rate << 16) / 1000u);
    _streaming = true;
    audio_on_stream_start(_cur_fmt->rate);
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void) rhport;
    uint8_t itf = tu_u16_low(p_request->wIndex);
    uint8_t alt = tu_u16_low(p_request->wValue);
    if (itf == 1) {          /* наша AudioStreaming-интерфейс */
        audio_set_streaming(alt);
        return true;
    }
    return false;
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void) rhport;
    (void) p_request;
    audio_set_streaming(0);
    return true;
}

/* ------------------------------------------------------------------ */
/*  Explicit Feedback                                                   */
/* ------------------------------------------------------------------ */

static uint32_t _feedback_nominal = 0;   /* 16.16, сэмплов на 1 мс */
static uint8_t  _fb_buf[4];

static void audio_feedback_send(void)
{
    if (!_streaming) return;
    if (usbd_edpt_busy(TUD_OPT_RHPORT, UAC2_EP_IN)) return; /* предыдущий не завершён */

    /* номинал + коррекция по заполнению буфера (слабая функция из main.c) */
    uint32_t fbk = _feedback_nominal + (uint32_t)audio_feedback_correction();

    _fb_buf[0] = (uint8_t)(fbk & 0xFFu);
    _fb_buf[1] = (uint8_t)((fbk >> 8)  & 0xFFu);
    _fb_buf[2] = (uint8_t)((fbk >> 16) & 0xFFu);
    _fb_buf[3] = (uint8_t)((fbk >> 24) & 0xFFu);

    usbd_edpt_xfer(TUD_OPT_RHPORT, UAC2_EP_IN, _fb_buf, 4);
}

/* ------------------------------------------------------------------ */
/*  Периодическая задача (вызывать из главного цикла)                    */
/* ------------------------------------------------------------------ */

void audio_task(void)
{
    /* 1. Применить отложенное значение громкости/mute */
    if (_set_pending == 2) {
        audio_apply_set_value();
        _set_pending = 0;
    } else if (_set_pending == 1) {
        _set_pending = 2;   /* данные уже доставлены в _set_buf */
    }

    /* 2. Explicit feedback раз в 1 мс */
    static uint32_t last_ms = 0;
    uint32_t now = board_millis();
    if (_streaming && (now - last_ms) >= 1u) {
        last_ms = now;
        audio_feedback_send();
    }
}

void audio_init(void)
{
    _vol_db256[0] = _vol_db256[1] = _vol_db256[2] = 0;   /* 0 дБ */
    _mute[0] = _mute[1] = _mute[2] = false;
    _gain_cur_l = _gain_cur_r = 0x7FFFFFFF;
    _gain_target_l = _gain_target_r = 0x7FFFFFFF;
    _gain_ramp_left = 0;
    _set_pending = 0;
    _streaming = false;
}

/* ------------------------------------------------------------------ */
/*  Публичный API для main.c                                            */
/* ------------------------------------------------------------------ */

uint32_t audio_get_rate(void)    { return _cur_fmt->rate; }
uint8_t  audio_get_subslot(void) { return _cur_fmt->subslot; }
uint8_t  audio_get_bits(void)    { return _cur_fmt->bits; }
bool     audio_is_streaming(void){ return _streaming; }

/* ------------------------------------------------------------------ */
/*  Слабые хуки (main.c переопределяет сильными реализациями)           */
/* ------------------------------------------------------------------ */

/* Отправка готовых 32-бит стереокадров в кольцевой буфер DMA I2S.
 * Реализуется в main.c. Возвращает false, если буфер переполнен. */
__attribute__((weak)) bool audio_output_push(const int32_t *stereo, uint16_t num_frames)
{
    (void) stereo;
    (void) num_frames;
    return false;
}

/* Вызывается при старте/остановке потока (переключение кварца 44.1/48,
 * старт/стоп DMA I2S). Реализуется в main.c. */
__attribute__((weak)) void audio_on_stream_start(uint32_t rate) { (void) rate; }
__attribute__((weak)) void audio_on_stream_stop(void) {}

/* Коррекция feedback (в 1/65536 сэмпла) по заполнению кольцевого буфера.
 * Реализуется в main.c для компенсации дрейфа. */
__attribute__((weak)) int32_t audio_feedback_correction(void) { return 0; }

/* Дублирование уровня громкости на внешний ЦАП/DSP по I2C. */
__attribute__((weak)) void audio_volume_sync_i2c(void) {}
