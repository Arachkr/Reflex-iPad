/*
 * board_pins.h — реальная принципиальная схема Reflex 2.0 (STM32F723ZET6)
 *
 * ЕДИНСТВЕННОЕ место назначения ножек МК. Все драйверы читают пины только
 * отсюда. Файл можно инклюдить в любом месте после stm32f7xx_hal.h
 * (имена GPIOA..GPIOG, GPIO_PIN_x, GPIO_AFx_XXX).
 *
 * Ревизия платы:
 *   Звук        : SAI1 (Audio Port 1/2), Master, TX
 *   Внешний клок: SAI1_EXTCLK (MCLKIN) — PC9
 *   Сетка 44/48 : GEN_SELECT — PG2
 *   Управление  : I2C2 (PB10/PB11)
 *   LED (SK6805): PB5 (адресуемый, WS2812-совместимый)
 *   VBUS HS     : HS_DETECT — PB13
 */

#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/* ===================================================================== *
 *  0. USB High-Speed — ФИКСИРОВАНО, НЕ МЕНЯТЬ
 * ===================================================================== *
 *  Внутренний PHY OTG_HS жёстко привязан к ножкам:
 *    PB14 = USB_HS_DM
 *    PB15 = USB_HS_DP
 *  Эти выводы НЕЛЬЗЯ занимать ни под что другое.
 */

#define USB_HS_DM_PORT  GPIOB
#define USB_HS_DM_PIN   GPIO_PIN_14
#define USB_HS_DP_PORT  GPIOB
#define USB_HS_DP_PIN   GPIO_PIN_15

/* ===================================================================== *
 *  1. SAI1 — вывод звука (Master, TX, Audio Port 1/2)
 * ===================================================================== *
 *  MCLK = PE2 (SAI1_MCLK_A)  — мастер-клок к ЦАП
 *  FS   = PE4 (SAI1_FS_A)    — LRCLK / word select
 *  SCK  = PE5 (SAI1_SCK_A)   — BCLK (битовый клок)
 *  SD   = PE6 (SAI1_SD_A)    — DATA (данные)
 */

#define I2S_MCLK_PORT   GPIOE
#define I2S_MCLK_PIN    GPIO_PIN_2
#define I2S_MCLK_AF     GPIO_AF6_SAI1

#define I2S_LRCLK_PORT  GPIOE
#define I2S_LRCLK_PIN   GPIO_PIN_4
#define I2S_LRCLK_AF    GPIO_AF6_SAI1

#define I2S_BCLK_PORT   GPIOE
#define I2S_BCLK_PIN    GPIO_PIN_5
#define I2S_BCLK_AF     GPIO_AF6_SAI1

#define I2S_DATA_PORT   GPIOE
#define I2S_DATA_PIN    GPIO_PIN_6
#define I2S_DATA_AF     GPIO_AF6_SAI1

/* ===================================================================== *
 *  2. Внешний клок SAI1 (MCLKIN) от генераторов
 * ===================================================================== *
 *  PC9 = SAI1_EXTCLK. Подключается к выходу мультиплексора генераторов
 *  (22.5792 / 24.576 МГц). RCC: SAI1 kernel clock = RCC_SAI1CLKSOURCE_EXT.
 *  Ножка работает как ВХОД — никакого AF-выхода не требуется.
 */

#define I2S_EXTCLK_PORT  GPIOC
#define I2S_EXTCLK_PIN   GPIO_PIN_9

/* ===================================================================== *
 *  3. Переключение сетки генераторов 44.1 / 48 кГц (GEN_SELECT)
 * ===================================================================== *
 *  PG2 управляет мультиплексором двух генераторов. Полярность зависит от
 *  схемы включения — она вынесена в макросы ниже. ПОДПРАВЬТЕ под свою
 *  ревизию, если уровни инвертированы:
 *    GEN_SEL_44K1_LEVEL — уровень, включающий 22.5792 МГц (44.1/88.2/176.4)
 *    GEN_SEL_48K_LEVEL  — уровень, включающий 24.576  МГц (48/96/192)
 *  Переключать ТОЛЬКО при остановленном потоке (alt=0).
 */

#define GEN_SEL_PORT          GPIOG
#define GEN_SEL_PIN           GPIO_PIN_2

#define GEN_SEL_44K1_LEVEL    GPIO_PIN_RESET   /* 0 -> 22.5792 МГц */
#define GEN_SEL_48K_LEVEL     GPIO_PIN_SET     /* 1 -> 24.576  МГц */

/* ===================================================================== *
 *  4. I2C2 — управление внешним ЦАП/DSP (дублирование громкости)
 * ===================================================================== *
 *  SCL = PB10 (I2C2_SCL, AF4)
 *  SDA = PB11 (I2C2_SDA, AF4)
 */

#define I2C_SCL_PORT   GPIOB
#define I2C_SCL_PIN    GPIO_PIN_10
#define I2C_SCL_AF     GPIO_AF4_I2C2

#define I2C_SDA_PORT   GPIOB
#define I2C_SDA_PIN    GPIO_PIN_11
#define I2C_SDA_AF     GPIO_AF4_I2C2

/* ===================================================================== *
 *  5. Адресный светодиод SK6805 (WS2812-совместимый)
 * ===================================================================== *
 *  PB5 — вывод данных светодиода. SK6805 требует тайминг 800 кГц
 *  (T0H/T1H). Управляется таймером (PWM + DMA) или SPI — реализация в
 *  main.c. Здесь только назначение ножки.
 */

#define LED_PORT     GPIOB
#define LED_PIN      GPIO_PIN_5

/* ===================================================================== *
 *  6. Детектор VBUS USB HS (HS_DETECT)
 * ===================================================================== *
 *  PB13 — вход детектора VBUS (обычно 1 = питание от хоста присутствует).
 *  Полярность вынесена в макрос HS_DETECT_ACTIVE_LEVEL.
 */

#define HS_DETECT_PORT         GPIOB
#define HS_DETECT_PIN          GPIO_PIN_13
#define HS_DETECT_ACTIVE_LEVEL GPIO_PIN_SET   /* 1 = VBUS есть */

#endif /* BOARD_PINS_H */
