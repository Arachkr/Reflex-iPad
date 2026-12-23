/*
 * main.c — Reflex 2.0 (STM32F723ZET6): USB UAC2 -> I2S/SAI1 -> DMA ring
 *
 *  - RCC: HSE 24 МГц -> 216 МГц (ядро), PLLQ 48 МГц (ядро USB), SAI1 = EXT
 *  - SAI1 (Audio Port 1/2), Master TX, 32-бит стерео, циклический DMA
 *  - Кольцевой буфер 16МБ/… (см. RING_FRAMES), Explicit Feedback коррекция
 *  - Сильные реализации слабых хуков из usb_audio.c
 */

#include "main.h"
#include "tusb.h"
#include "board_pins.h"

/* Полный прототип функций usb_audio.c (extern объявлены в usb_audio.c) */
void audio_init(void);
void audio_task(void);
void audio_set_streaming(uint8_t alt); /* не используется извне напрямую */

/* ===================================================================== *
 *  Кольцевой буфер + DMA SAI1
 * ===================================================================== */

/* RING_WORDS должно быть степенью двойки (маска & (RING_WORDS-1)) */
#define RING_FRAMES  2048u
#define RING_WORDS   (RING_FRAMES * 2u)   /* по слову (int32) на канал-сэмпл */

static int32_t ring_buf[RING_WORDS] __attribute__((aligned(4)));

/* head — индекс записи (в словах, всегда чётный, т.к. пишем парами L/R) */
static uint32_t head;

/* ------------------------------------------------------------------ */

SAI_HandleTypeDef hsai1A;
DMA_HandleTypeDef  hdma_sai1_tx;
I2C_HandleTypeDef  hi2c2;

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* --- SAI1: MCLK=PE2, FS=PE4, SCK=PE5, SD=PE6 --- */
    __HAL_RCC_GPIOE_CLK_ENABLE();
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = I2S_MCLK_AF;
    gpio.Pin = I2S_MCLK_PIN; HAL_GPIO_Init(I2S_MCLK_PORT, &gpio);
    gpio.Alternate = I2S_LRCLK_AF;
    gpio.Pin = I2S_LRCLK_PIN; HAL_GPIO_Init(I2S_LRCLK_PORT, &gpio);
    gpio.Alternate = I2S_BCLK_AF;
    gpio.Pin = I2S_BCLK_PIN; HAL_GPIO_Init(I2S_BCLK_PORT, &gpio);
    gpio.Alternate = I2S_DATA_AF;
    gpio.Pin = I2S_DATA_PIN; HAL_GPIO_Init(I2S_DATA_PORT, &gpio);

    /* --- SAI1 внешний клок EXT (MCLKIN = PC9) --- */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF10_SAI1;
    gpio.Pin = I2S_EXTCLK_PIN; HAL_GPIO_Init(I2S_EXTCLK_PORT, &gpio);

    /* --- GEN_SELECT (PG2) — переключение сетки генераторов --- */
    __HAL_RCC_GPIOG_CLK_ENABLE();
    GPIO_InitTypeDef g2 = {0};
    g2.Mode = GPIO_MODE_OUTPUT_PP;
    g2.Pull = GPIO_NOPULL;
    g2.Speed = GPIO_SPEED_FREQ_LOW;
    g2.Pin = GEN_SEL_PIN; HAL_GPIO_Init(GEN_SEL_PORT, &g2);
    HAL_GPIO_WritePin(GEN_SEL_PORT, GEN_SEL_PIN, GEN_SEL_48K_LEVEL);

    /* --- LED SK6805 (PB5) --- */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef led = {0};
    led.Mode = GPIO_MODE_OUTPUT_PP;
    led.Pull = GPIO_NOPULL;
    led.Speed = GPIO_SPEED_FREQ_HIGH;
    led.Pin = LED_PIN; HAL_GPIO_Init(LED_PORT, &led);
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    /* --- HS_DETECT (PB13) — вход детектора VBUS --- */
    GPIO_InitTypeDef det = {0};
    det.Mode = GPIO_MODE_INPUT;
    det.Pull = GPIO_PULLDOWN;
    det.Pin = HS_DETECT_PIN; HAL_GPIO_Init(HS_DETECT_PORT, &det);
}

/* ===================================================================== *
 *  SAI1 + DMA (32-бит I2S, Master TX, циклический)
 * ===================================================================== */

static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA2_CLK_ENABLE();

    hdma_sai1_tx.Instance = DMA2_Stream4;
    hdma_sai1_tx.Init.Request = DMA_REQUEST_SAI1_A;
    hdma_sai1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_sai1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_sai1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_sai1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_sai1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_sai1_tx.Init.Mode = DMA_CIRCULAR;
    hdma_sai1_tx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_sai1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_sai1_tx) != HAL_OK) Error_Handler();
    __HAL_LINKDMA(&hsai1A, hdmatx, hdma_sai1_tx);
}

static void MX_SAI1_Init(void)
{
    __HAL_RCC_SAI1_CLK_ENABLE();

    hsai1A.Instance = SAI1_Block_A;
    hsai1A.Init.AudioMode = SAI_MODEMASTER_TX;
    hsai1A.Init.Synchro = SAI_ASYNCHRONOUS;
    hsai1A.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
    hsai1A.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
    hsai1A.Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;  /* используется MCKDIV */
    hsai1A.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_1QF;
    hsai1A.Init.AudioFrequency = 48000;   /* информационно, реально от EXT */
    hsai1A.Init.Mckdiv = 4;               /* 256*Fs / (64*Fs) *2 => 4 (48/44.1к) */
    hsai1A.Init.MonoStereoMode = SAI_STEREOMODE;
    hsai1A.Init.CompandingMode = SAI_NOCOMPANDING;
    hsai1A.Init.TriState = SAI_OUTPUT_NOTRELEASED;
    hsai1A.Init.Protocol = SAI_FREE_PROTOCOL;
    hsai1A.Init.DataSize = SAI_DATASIZE_32;
    hsai1A.Init.FirstBit = SAI_FIRSTBIT_MSB;
    hsai1A.Init.ClockStrobing = SAI_CLOCKSTROBING_FALLINGEDGE;

    /* Кадр I2S: 64 бита (2 слота по 32), активная длина 32 */
    hsai1A.FrameInit.FrameLength = SAI_64B;
    hsai1A.FrameInit.ActiveFrameLength = 32u;
    hsai1A.FrameInit.FSDefinition = SAI_FS_CHANNEL_IDENTIFICATION;
    hsai1A.FrameInit.FSPolarity = SAI_FS_ACTIVE_LOW;
    hsai1A.FrameInit.FSOffset = SAI_FS_BEFOREFIRSTBIT;

    hsai1A.SlotInit.FirstBitOffset = SAI_FIRSTBIT_OFFSET;
    hsai1A.SlotInit.SlotSize = SAI_SLOTSIZE_32B;
    hsai1A.SlotInit.SlotNumber = 2;
    hsai1A.SlotInit.SlotActive = SAI_SLOTACTIVE_ALL;

    if (HAL_SAI_Init(&hsai1A) != HAL_OK) Error_Handler();
}

/* Делитель SAI: SCK = EXT / (MCKDIV*2). EXT = 512*base, SCK = 64*Fs.
 *   Fs = base      -> 4
 *   Fs = 2*base    -> 2
 *   Fs = 4*base    -> 1 */
static uint8_t sai_mckdiv_for_rate(uint32_t rate)
{
    if (rate >= 176400u) return 1;
    if (rate >= 88200u)  return 2;
    return 4;
}

static void sai_start_dma(void)
{
    /* предзаполнить последние кадры тишиной, чтобы не было клика */
    if (HAL_SAI_Transmit_DMA(&hsai1A, (uint8_t*)ring_buf, RING_WORDS) != HAL_OK)
        Error_Handler();
}

/* ===================================================================== *
 *  Сильные реализации хуков usb_audio.c
 * ===================================================================== */

bool audio_output_push(const int32_t *stereo, uint16_t num_frames)
{
    if (num_frames == 0) return true;

    uint32_t h = head;
    uint32_t tail = RING_WORDS - __HAL_DMA_GET_COUNTER(&hdma_sai1_tx);
    uint32_t nw = (uint32_t)num_frames * 2u;

    uint32_t used = (h + RING_WORDS - tail) & (RING_WORDS - 1u);
    uint32_t free = RING_WORDS - used - 2u;   /* запас 2 слова */
    if (nw > free) return false;              /* переполнение — дроп */

    for (uint32_t i = 0; i < nw; i++) {
        ring_buf[h] = stereo[i];              /* L,R,L,R... */
        h = (h + 1u) & (RING_WORDS - 1u);
    }
    head = h;
    return true;
}

/* Смена сэмплрейта: переключить сетку генераторов + делитель SAI */
void audio_on_stream_start(uint32_t rate)
{
    bool fam44 = ((rate % 11025u) == 0);
    HAL_GPIO_WritePin(GEN_SEL_PORT, GEN_SEL_PIN,
                      fam44 ? GEN_SEL_44K1_LEVEL : GEN_SEL_48K_LEVEL);
    HAL_Delay(1);                              /* оседание генератора */
    SAI1_Block_A->MCDR = sai_mckdiv_for_rate(rate);
}

void audio_on_stream_stop(void)
{
    /* Затереть буфер тишиной, чтобы не повторялся хвост аудио */
    for (uint32_t i = 0; i < RING_WORDS; i++) ring_buf[i] = 0;
}

/* Коррекция Explicit Feedback: насколько буфер отличается от цели.
 * Положительный возврат => хост замедлится (меньше сэмплов на кадр). */
int32_t audio_feedback_correction(void)
{
    uint32_t h = head;
    uint32_t tail = RING_WORDS - __HAL_DMA_GET_COUNTER(&hdma_sai1_tx);
    int32_t used_frames = (int32_t)(((h + RING_WORDS - tail) & (RING_WORDS - 1u)) / 2u);
    int32_t target = (int32_t)(RING_FRAMES / 2u);
    return (target - used_frames) * 4;         /* коэффициент подбирается */
}

/* Заготовка дублирования громкости на внешний ЦАП/DSP по I2C2 */
void audio_volume_sync_i2c(void)
{
    static uint8_t inited = 0;
    if (!inited) { inited = 1; return; }       /* I2C2 инициализируется в main */

    /* TODO: сформировать payload (адрес ЦАП + регистр громкости) и
     * отправить HAL_I2C_Master_Transmit. Значения громкости/mute доступны
     * через публичные состояния в usb_audio.c (позже вынесем getter). */
}

/* ------------------------------------------------------------------ */

uint32_t board_millis(void)
{
    return HAL_GetTick();
}

bool board_vbus_present(void)
{
    return (HAL_GPIO_ReadPin(HS_DETECT_PORT, HS_DETECT_PIN) ==
            HS_DETECT_ACTIVE_LEVEL);
}

/* ===================================================================== *
 *  LED SK6805 (адресуемый, порядок GRB), бит-бэнг на DWT
 * ===================================================================== */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline void dwt_delay(uint32_t cycles)
{
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles) { __NOP(); }
}

/* T0H=0.4us(86), T1H=0.8us(173), период 1.25us(270) @216МГц */
static void sk6805_byte(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        if (b & (1u << i)) {
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET); dwt_delay(173);
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET); dwt_delay(97);
        } else {
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET); dwt_delay(86);
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET); dwt_delay(184);
        }
    }
}

void led_set(uint8_t g, uint8_t r, uint8_t b)
{
    __disable_irq();
    sk6805_byte(g); sk6805_byte(r); sk6805_byte(b);
    __enable_irq();
}

/* ===================================================================== *
 *  Тактирование RCC: HSE 24МГц -> 216МГц, USB (PLLQ 48МГц), SAI=EXT
 * ===================================================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    HAL_PWREx_EnableOverDrive();

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 6;              /* 24/6 = 4 МГц на вход VCO */
    osc.PLL.PLLN = 108;            /* VCO = 4*108 = 432 МГц */
    osc.PLL.PLLP = RCC_PLLP_DIV2;  /* SYSCLK = 216 МГц */
    osc.PLL.PLLQ = 9;              /* 432/9 = 48 МГц (ядро USB OTG) */
    osc.PLL.PLLR = RCC_PLLR_DIV2;  /* 216 МГц (резерв для SAI/PLLSAI) */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                  | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;   /* HCLK = 216 МГц */
    clk.APB1CLKDivider = RCC_HCLK_DIV4;    /* PCLK1 = 54 МГц */
    clk.APB2CLKDivider = RCC_HCLK_DIV2;    /* PCLK2 = 108 МГц */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_7) != HAL_OK) Error_Handler();

    pclk.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_SAI1;
    pclk.UsbClockSelection = RCC_USBCLKSOURCE_PLL;   /* 48 МГц для ядра USB */
    pclk.Sai1ClockSelection = RCC_SAI1CLKSOURCE_EXT; /* внешний генератор 22.5792/24.576 */
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) Error_Handler();
}

/* ===================================================================== *
 *  I2C2 (для внешнего ЦАП/DSP)
 * ===================================================================== */

static void MX_I2C2_Init(void)
{
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = I2C_SCL_AF;
    gpio.Pin = I2C_SCL_PIN; HAL_GPIO_Init(I2C_SCL_PORT, &gpio);
    gpio.Alternate = I2C_SDA_AF;
    gpio.Pin = I2C_SDA_PIN; HAL_GPIO_Init(I2C_SDA_PORT, &gpio);

    hi2c2.Instance = I2C2;
    hi2c2.Init.Timing = 0x00303D5B;      /* 100 кГц @ PCLK1=54МГц (подобрать) */
    hi2c2.Init.OwnAddress1 = 0;
    hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2 = 0;
    hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) Error_Handler();
}

/* ===================================================================== */

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    dwt_init();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_SAI1_Init();
    MX_I2C2_Init();

    /* предзаполнить тишиной и сразу запустить SAI (циклично, бесшовно) */
    for (uint32_t i = 0; i < RING_WORDS; i++) ring_buf[i] = 0;
    head = 0;
    sai_start_dma();
    __HAL_SAI_ENABLE(&hsai1A);

    audio_init();

    /* Индикация: USB ещё не подключен — выключить LED */
    led_set(0, 0, 0);

    tusb_init();

    while (1)
    {
        tud_task();
        audio_task();

        /* простая индикация: VBUS есть — синий, иначе выключен */
        if (board_vbus_present()) led_set(0, 0, 8);
        else                      led_set(0, 0, 0);
    }
}