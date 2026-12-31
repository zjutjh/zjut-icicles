#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"
#include "stm32f4xx_it.h"
#include "LCD.h"
#include <stdint.h>
#include <stdio.h>

/*
 * 数字化语音存储与回放系统单片机程序。
 *
 * 资料中的核心方案：
 *   1. PA0/ADC1_CH0 输入语音模拟信号，TIM2 每 0.125 ms 触发一次 ADC，采样率 8 kHz。
 *   2. STM32F407 的 ADC 为 12 位，存储时只取高 8 位，降低 Flash 占用。
 *   3. M25P16 通过 SPI3 连接，容量 0x200000 字节，可按 8 kB/s 保存约 256 s 语音。
 *   4. PA4/DAC1 输出回放信号，TIM1 每 0.125 ms 中断一次，从 Flash 读 1 字节送 DAC。
 *   5. TIM3 每 10 ms 中断一次，用于显示擦除、录音、放音时间。
 *   6. 键盘和 TFT 与最小系统测试程序一致，经 FSMC/FPGA 接口访问。
 */

#define KEY_RAM              (*((volatile uint16_t *)0x6006000C))

#define FLASH_SIZE_BYTES     0x200000UL
#define SAMPLE_RATE_HZ       8000UL
#define TIMER_8K_PERIOD      124U
#define TIMER_8K_PRESCALER   83U
#define TIMER3_10MS_PERIOD   99U
#define TIMER3_10MS_PSC      8399U
#define RECORD_PAGE_SIZE     256U
#define RECORD_BUFFER_COUNT  2U
#define RECORD_NO_BUFFER     0xFFU
#define MIC_GAIN             8L
#define DC_FILTER_SHIFT      10


#define WAVE_X               10U
#define WAVE_Y               214U
#define WAVE_WIDTH           460U
#define WAVE_HEIGHT          88U
#define WAVE_SAMPLE_DIV      32U

/* PC4 -> FPGA PIN_65 -> KEYCLK，为 FPGA 键盘消抖电路提供约 1 kHz 时钟。 */
#define KEYCLK_PORT          GPIOC
#define KEYCLK_PIN           GPIO_Pin_4
#define KEYCLK_TOGGLE()      GPIO_ToggleBits(KEYCLK_PORT, KEYCLK_PIN)

/* M25P16 指令，和课件/书中表格保持一致。 */
#define M25P16_WREN          0x06U
#define M25P16_WRDI          0x04U
#define M25P16_RDID          0x9FU
#define M25P16_RDSR          0x05U
#define M25P16_WRSR          0x01U
#define M25P16_READ          0x03U
#define M25P16_PP            0x02U
#define M25P16_SE            0xD8U
#define M25P16_BE            0xC7U
#define M25P16_DUMMY         0xFFU
#define M25P16_WIP_FLAG      0x01U

#define SPI_FLASH_CS_LOW()   GPIO_ResetBits(GPIOC, GPIO_Pin_9)
#define SPI_FLASH_CS_HIGH()  GPIO_SetBits(GPIOC, GPIO_Pin_9)

typedef enum
{
    MODE_IDLE = 0,
    MODE_ERASE,
    MODE_RECORD,
    MODE_PLAY
} VoiceMode;

static volatile VoiceMode g_mode = MODE_IDLE;
static volatile uint32_t g_ms_ticks = 0;
static volatile uint32_t g_flash_addr = 0;
static volatile uint32_t g_record_length = 0;
static volatile uint32_t g_seconds = 0;
static volatile uint8_t g_10ms_count = 0;
static volatile uint8_t g_time_update = 0;
static volatile uint8_t g_key_event = 0;
static volatile uint8_t g_key_code = 0xFF;
static volatile uint8_t g_stop_request = 0;
static volatile uint8_t g_flash_erased = 0;
static volatile uint8_t g_systick_half_ms = 0;
static volatile uint8_t g_record_buffer[RECORD_BUFFER_COUNT][RECORD_PAGE_SIZE];
static volatile uint8_t g_record_active_buf = 0;
static volatile uint16_t g_record_active_count = 0;
static volatile uint8_t g_record_ready = 0;
static volatile uint8_t g_record_ready_buf = RECORD_NO_BUFFER;
static volatile uint16_t g_record_ready_count = 0;
static volatile uint32_t g_record_ready_addr = 0;
static volatile uint8_t g_record_full = 0;
static volatile uint8_t g_record_overrun = 0;
static volatile int32_t g_dc_q8 = (2048L << 8);
static volatile uint8_t g_wave_active = 0;
static volatile uint8_t g_wave_pending = 0;
static volatile uint16_t g_wave_value = 2048U;
static volatile uint16_t g_wave_sample_count = 0;
static uint16_t g_wave_color = GREEN;
static uint16_t g_wave_x = 0U;
static uint16_t g_wave_prev_y = WAVE_Y + (WAVE_HEIGHT / 2U);
static uint8_t g_wave_has_prev = 0U;

static void FSMC_init(void);
static void GPIO_Configuration(void);
static void EXTI_init(void);
static void SysTick_Init(void);
static void delay_ms(uint32_t time_ms);
static void ADC1_Init(void);
static void DAC1_Init(void);
static void TIM1_Play_Init(void);
static void TIM2_ADC_Trigger_Init(void);
static void TIM3_Time_Init(void);
static void SPI3_Init(void);
static uint8_t SPI_FLASH_SendByte(uint8_t byte);
static void M25P16_WriteEnable(void);
static uint8_t M25P16_ReadStatus(void);
static void M25P16_WaitForWriteEnd(void);
static void M25P16_WaitForEraseEnd(void);
static void M25P16_Init(void);
static void M25P16_EraseAll(void);
static void M25P16_WritePage(uint32_t addr, const volatile uint8_t *data, uint16_t length);
static uint8_t M25P16_ReadByte(uint32_t addr);
static void RecordResetBuffer(void);
static uint8_t RecordEncodeSample(uint16_t adc_value);
static void RecordQueueSample(uint8_t sample8);
static void RecordWriteReadyPage(void);
static void RecordFlushPartial(void);
static void RecordFlushTask(void);
static void WaveformStart(uint16_t color);
static void WaveformStop(void);
static void WaveformPushSample(uint16_t value);
static void WaveformTask(void);
static uint16_t WaveformMapY(uint16_t value);
static void WaveformDrawFrame(void);
static void WaveformClearColumn(uint16_t x);
static void WaveformDrawColumn(uint16_t x, uint16_t y, uint16_t color);
static void StopSamplingTimers(void);
static void StopToIdle(void);
static void StartErase(void);
static void StartRecord(void);
static void StartPlay(void);
static void HandleKey(void);
static void DisplayHome(void);
static void DisplayTitle(uint16_t x, uint16_t y, uint16_t color);
static void DisplayMode(char *mode_text, uint16_t color);
static void DisplayTime(void);
static void DisplayMessage(char *message, uint16_t color);

int main(void)
{
    FSMC_init();
    LCD_Init9488A();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    GPIO_Configuration();
    EXTI_init();
    SysTick_Init();
    SPI3_Init();
    M25P16_Init();
    ADC1_Init();
    DAC1_Init();
    TIM1_Play_Init();
    TIM2_ADC_Trigger_Init();
    TIM3_Time_Init();

    StopSamplingTimers();
    TFTLED = 0x01;
    DisplayHome();

    while (1)
    {
        RecordFlushTask();
        WaveformTask();
        HandleKey();

        if (g_time_update != 0U)
        {
            g_time_update = 0U;
            DisplayTime();
        }

        if (g_stop_request != 0U)
        {
            g_stop_request = 0U;
            DisplayHome();
        }
    }
}

/* 清屏并显示初始界面。 */
static void DisplayHome(void)
{
    LCD_Clear1(BLACK);
    LCD_ShowStringBig(28, 24,  "Digital Voice", CYAN);
    DisplayTitle(28, 60, CYAN);
    LCD_ShowStringBig(28, 118, "K0 Erase", YELLOW);
    LCD_ShowStringBig(28, 154, "K1 Record", YELLOW);
    LCD_ShowStringBig(28, 190, "K2 Play", YELLOW);
    LCD_ShowStringBig(28, 226, "K3 Stop", YELLOW);
    LCD_ShowStringBig(28, 282, "8kHz 8bit M25P16", GREEN);
    DisplayTime();
}

static void DisplayTitle(uint16_t x, uint16_t y, uint16_t color)
{
    LCD_ShowStringBig(x, y, "ZJUT", color);

}

/* 显示当前工作状态。 */
static void DisplayMode(char *mode_text, uint16_t color)
{
    LCD_Clear1(BLACK);
    LCD_ShowStringBig(28, 24,  "Digital Voice", CYAN);
    DisplayTitle(28, 60, CYAN);
    LCD_ShowStringBig(28, 96,  mode_text, color);
    LCD_ShowStringBig(28, 170, "Time:", YELLOW);
    DisplayTime();
}

/* 显示操作提示。 */
static void DisplayMessage(char *message, uint16_t color)
{
    LCD_Clear_Rect(28, 246, 420, 38, BLACK);
    LCD_ShowStringBig(28, 250, message, color);
}

/* 只刷新时间区域，避免整屏闪烁。 */
static void DisplayTime(void)
{
    char text[24];
    uint32_t min;
    uint32_t sec;

    min = g_seconds / 60UL;
    sec = g_seconds % 60UL;
    sprintf(text, "%02lu:%02lu", (unsigned long)min, (unsigned long)sec);

    LCD_Clear_Rect(132, 166, 170, 38, BLACK);
    LCD_ShowStringBig(132, 170, text, WHITE);
}

/* 在主循环中处理按键，外部中断里只保存键值。 */
static void HandleKey(void)
{
    uint8_t code;

    if (g_key_event == 0U)
    {
        return;
    }

    code = (uint8_t)(g_key_code & 0x03U);
    g_key_event = 0U;
    delay_ms(20);

    switch (code)
    {
        case 0x00U:
            StartErase();
            break;

        case 0x01U:
            StartRecord();
            break;

        case 0x02U:
            StartPlay();
            break;

        case 0x03U:
            StopToIdle();
            DisplayHome();
            break;

        default:
            break;
    }
}

static void WaveformStart(uint16_t color)
{
    g_wave_color = color;
    g_wave_x = 0U;
    g_wave_prev_y = WAVE_Y + (WAVE_HEIGHT / 2U);
    g_wave_has_prev = 0U;
    g_wave_value = 2048U;
    g_wave_sample_count = 0U;
    g_wave_pending = 0U;
    g_wave_active = 1U;
    WaveformDrawFrame();
}

static void WaveformStop(void)
{
    g_wave_active = 0U;
    g_wave_pending = 0U;
    g_wave_sample_count = 0U;
}

static void WaveformPushSample(uint16_t value)
{
    uint16_t count;

    if (g_wave_active == 0U)
    {
        return;
    }

    count = g_wave_sample_count + 1U;
    if (count >= WAVE_SAMPLE_DIV)
    {
        g_wave_sample_count = 0U;
        g_wave_value = value;
        g_wave_pending = 1U;
    }
    else
    {
        g_wave_sample_count = count;
    }
}

static void WaveformTask(void)
{
    uint16_t value;
    uint16_t y;
    uint16_t x;

    if ((g_wave_active == 0U) || (g_wave_pending == 0U))
    {
        return;
    }

    __disable_irq();
    value = g_wave_value;
    g_wave_pending = 0U;
    __enable_irq();

    y = WaveformMapY(value);
    x = WAVE_X + 1U + g_wave_x;
    WaveformClearColumn(x);

    if ((g_wave_has_prev != 0U) && (g_wave_x != 0U))
    {
        WaveformDrawColumn(x, y, g_wave_color);
    }
    else
    {
        _LCD_Set_Pixel(x, y, g_wave_color);
        g_wave_has_prev = 1U;
    }

    g_wave_prev_y = y;
    g_wave_x++;
    if (g_wave_x >= (WAVE_WIDTH - 2U))
    {
        g_wave_x = 0U;
        g_wave_has_prev = 0U;
    }
}

static uint16_t WaveformMapY(uint16_t value)
{
    uint32_t y_range;
    uint32_t y_offset;

    if (value > 4095U)
    {
        value = 4095U;
    }

    y_range = WAVE_HEIGHT - 4U;
    y_offset = ((uint32_t)(4095U - value) * y_range) / 4095UL;
    return (uint16_t)(WAVE_Y + 2U + y_offset);
}

static void WaveformDrawFrame(void)
{
    uint16_t x;
    uint16_t center_y;

    LCD_Clear_Rect(WAVE_X, WAVE_Y, WAVE_WIDTH + 2U, WAVE_HEIGHT + 2U, BLACK);
    LCD_Show_Rect(WAVE_X, WAVE_Y, WAVE_WIDTH, WAVE_HEIGHT, WHITE);

    center_y = WAVE_Y + (WAVE_HEIGHT / 2U);
    for (x = WAVE_X + 1U; x < (WAVE_X + WAVE_WIDTH); x++)
    {
        _LCD_Set_Pixel(x, center_y, GRAY);
    }
}

static void WaveformClearColumn(uint16_t x)
{
    uint16_t y;
    uint16_t center_y;

    center_y = WAVE_Y + (WAVE_HEIGHT / 2U);
    for (y = WAVE_Y + 1U; y < (WAVE_Y + WAVE_HEIGHT); y++)
    {
        _LCD_Set_Pixel(x, y, BLACK);
    }
    _LCD_Set_Pixel(x, center_y, GRAY);
}

static void WaveformDrawColumn(uint16_t x, uint16_t y, uint16_t color)
{
    uint16_t y1;
    uint16_t y2;
    uint16_t pos;

    if (g_wave_prev_y < y)
    {
        y1 = g_wave_prev_y;
        y2 = y;
    }
    else
    {
        y1 = y;
        y2 = g_wave_prev_y;
    }

    for (pos = y1; pos <= y2; pos++)
    {
        _LCD_Set_Pixel(x, pos, color);
    }
}

/* 停止 ADC、录音触发定时器、回放定时器和计时器。 */
static void StopSamplingTimers(void)
{
    TIM_Cmd(TIM1, DISABLE);
    TIM_Cmd(TIM2, DISABLE);
    TIM_Cmd(TIM3, DISABLE);
    ADC_Cmd(ADC1, DISABLE);
    DAC_SetChannel1Data(DAC_Align_12b_R, 0x0800U);
    WaveformStop();
}

/* 手动停止或流程结束时回到空闲状态。 */
static void StopToIdle(void)
{
    if (g_mode == MODE_RECORD)
    {
        TIM_Cmd(TIM2, DISABLE);
        ADC_Cmd(ADC1, DISABLE);
        ADC_ClearITPendingBit(ADC1, ADC_IT_EOC);
        RecordWriteReadyPage();
        RecordFlushPartial();
        g_record_length = g_flash_addr;
        g_flash_erased = 0U;
    }

    StopSamplingTimers();
    g_mode = MODE_IDLE;
}

/* 整片擦除 M25P16，擦除时间正常应为数秒到十几秒。 */
static void StartErase(void)
{
    StopSamplingTimers();
    g_mode = MODE_ERASE;
    g_seconds = 0U;
    g_10ms_count = 0U;
    g_time_update = 1U;
    DisplayMode("Erasing Flash", RED);

    TIM_SetCounter(TIM3, 0U);
    TIM_Cmd(TIM3, ENABLE);
    M25P16_EraseAll();
    TIM_Cmd(TIM3, DISABLE);

    g_flash_erased = 1U;
    g_record_length = 0U;
    g_mode = MODE_IDLE;
    DisplayHome();
    DisplayMessage("Erase done", GREEN);
}

/* 开始录音：TIM2 触发 ADC，ADC 中断只缓存样本，主循环按页写 Flash。 */
static void StartRecord(void)
{
    if (g_flash_erased == 0U)
    {
        DisplayHome();
        DisplayMessage("Press K0 erase first", RED);
        return;
    }

    StopSamplingTimers();
    RecordResetBuffer();
    g_mode = MODE_RECORD;
    g_flash_addr = 0U;
    g_record_length = 0U;
    g_seconds = 0U;
    g_10ms_count = 0U;
    g_time_update = 1U;
    DisplayMode("Recording", RED);
    WaveformStart(RED);

    ADC_ClearITPendingBit(ADC1, ADC_IT_EOC);
    ADC_Cmd(ADC1, ENABLE);
    TIM_SetCounter(TIM2, 0U);
    TIM_SetCounter(TIM3, 0U);
    TIM_Cmd(TIM3, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}

/* 开始放音：TIM1 中断按 8 kHz 从 Flash 读样本并送 DAC。 */
static void StartPlay(void)
{
    if (g_record_length == 0U)
    {
        DisplayHome();
        DisplayMessage("No recorded data", RED);
        return;
    }

    StopSamplingTimers();
    g_mode = MODE_PLAY;
    g_flash_addr = 0U;
    g_seconds = 0U;
    g_10ms_count = 0U;
    g_time_update = 1U;
    DisplayMode("Playing", GREEN);
    WaveformStart(GREEN);

    TIM_SetCounter(TIM1, 0U);
    TIM_SetCounter(TIM3, 0U);
    TIM_Cmd(TIM3, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

/*
 * FSMC 配置沿用最小系统测试程序：16 位地址/数据复用总线，
 * TFT、键盘、FPGA 接口都挂在 Bank1 的存储器映射空间。
 */
static void FSMC_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    FSMC_NORSRAMInitTypeDef FSMC_NORSRAMInitStructure;
    FSMC_NORSRAMTimingInitTypeDef FSMC_NORSRAMTimingInitStructure;

    RCC_AHB3PeriphClockCmd(RCC_AHB3Periph_FSMC, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOD | RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_25MHz;

    GPIO_PinAFConfig(GPIOD, GPIO_PinSource0, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource1, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource4, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource5, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource8, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource9, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource10, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource11, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource12, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource14, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource15, GPIO_AF_FSMC);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 |
                                  GPIO_Pin_5 | GPIO_Pin_8 | GPIO_Pin_9 |
                                  GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 |
                                  GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOE, GPIO_PinSource7, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource8, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource9, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource10, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource12, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource13, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource14, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource15, GPIO_AF_FSMC);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 |
                                  GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 |
                                  GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_FSMC);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    FSMC_NORSRAMTimingInitStructure.FSMC_AddressSetupTime = 7;
    FSMC_NORSRAMTimingInitStructure.FSMC_AddressHoldTime = 4;
    FSMC_NORSRAMTimingInitStructure.FSMC_DataSetupTime = 10;
    FSMC_NORSRAMTimingInitStructure.FSMC_BusTurnAroundDuration = 0;
    FSMC_NORSRAMTimingInitStructure.FSMC_DataLatency = 0;
    FSMC_NORSRAMTimingInitStructure.FSMC_AccessMode = FSMC_AccessMode_B;

    FSMC_NORSRAMInitStructure.FSMC_Bank = FSMC_Bank1_NORSRAM1;
    FSMC_NORSRAMInitStructure.FSMC_DataAddressMux = FSMC_DataAddressMux_Enable;
    FSMC_NORSRAMInitStructure.FSMC_MemoryType = FSMC_MemoryType_NOR;
    FSMC_NORSRAMInitStructure.FSMC_MemoryDataWidth = FSMC_MemoryDataWidth_16b;
    FSMC_NORSRAMInitStructure.FSMC_BurstAccessMode = FSMC_BurstAccessMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignalPolarity = FSMC_WaitSignalPolarity_Low;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignalActive = FSMC_WaitSignalActive_BeforeWaitState;
    FSMC_NORSRAMInitStructure.FSMC_WaitSignal = FSMC_WaitSignal_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WrapMode = FSMC_WrapMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WriteOperation = FSMC_WriteOperation_Enable;
    FSMC_NORSRAMInitStructure.FSMC_AsynchronousWait = FSMC_AsynchronousWait_Disable;
    FSMC_NORSRAMInitStructure.FSMC_ExtendedMode = FSMC_ExtendedMode_Disable;
    FSMC_NORSRAMInitStructure.FSMC_WriteBurst = FSMC_WriteBurst_Disable;
    FSMC_NORSRAMInitStructure.FSMC_ReadWriteTimingStruct = &FSMC_NORSRAMTimingInitStructure;

    FSMC_NORSRAMInit(&FSMC_NORSRAMInitStructure);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/*
 * GPIOE0 预留为中断测试引脚。
 * PC4 输出 KEYCLK 到 FPGA PIN_65，为按键消抖模块提供约 1 kHz 时钟。
 * ADC、DAC、SPI 在各自初始化函数中配置。
 */
static void GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOE, ENABLE);
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOE, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOE, GPIO_Pin_0);

    GPIO_InitStructure.GPIO_Pin = KEYCLK_PIN;
    GPIO_Init(KEYCLK_PORT, &GPIO_InitStructure);
    GPIO_ResetBits(KEYCLK_PORT, KEYCLK_PIN);
}

/* PB0 接 FPGA/TFT 键盘中断，键值从 KEY_RAM 读取。 */
static void EXTI_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOB, EXTI_PinSource0);
    EXTI_InitStructure.EXTI_Line = EXTI_Line0;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);
    EXTI_ClearFlag(EXTI_Line0);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x02;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x02;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* SysTick 以 0.5 ms 进入一次中断，翻转 PC4 产生约 1 kHz KEYCLK。 */
static void SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / 2000UL);
}

static void delay_ms(uint32_t time_ms)
{
    uint32_t start;

    start = g_ms_ticks;
    while ((g_ms_ticks - start) < time_ms)
    {
    }
}

/* PA0 配置为 ADC1 通道 0，由 TIM2_TRGO 精确定时触发。 */
static void ADC1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_CommonInitTypeDef ADC_CommonInitStructure;
    ADC_InitTypeDef ADC_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;
    ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;
    ADC_CommonInit(&ADC_CommonInitStructure);

    ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_Rising;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_T2_TRGO;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfConversion = 1;
    ADC_Init(ADC1, &ADC_InitStructure);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_56Cycles);
    ADC_ITConfig(ADC1, ADC_IT_EOC, ENABLE);
    ADC_Cmd(ADC1, DISABLE);

    NVIC_InitStructure.NVIC_IRQChannel = ADC_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* PA4 配置为 DAC1 输出，TIM1 中断中用软件写入新采样值。 */
static void DAC1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    DAC_InitTypeDef DAC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_DAC, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    DAC_InitStructure.DAC_Trigger = DAC_Trigger_None;
    DAC_InitStructure.DAC_WaveGeneration = DAC_WaveGeneration_None;
    DAC_InitStructure.DAC_LFSRUnmask_TriangleAmplitude = DAC_LFSRUnmask_Bit0;
    DAC_InitStructure.DAC_OutputBuffer = DAC_OutputBuffer_Enable;
    DAC_Init(DAC_Channel_1, &DAC_InitStructure);
    DAC_Cmd(DAC_Channel_1, ENABLE);
    DAC_SetChannel1Data(DAC_Align_12b_R, 0x0800U);
}

/* TIM1 用于回放，APB2 定时器时钟 168 MHz，168 分频后 1 MHz。 */
static void TIM1_Play_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = TIMER_8K_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = 167U;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0U;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_TIM10_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    TIM_Cmd(TIM1, DISABLE);
}

/* TIM2 只产生 TRGO 更新事件，用于触发 ADC，不需要中断。 */
static void TIM2_ADC_Trigger_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = TIMER_8K_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = TIMER_8K_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0U;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);
    TIM_Cmd(TIM2, DISABLE);
}

/* TIM3 每 10 ms 中断一次，100 次为 1 s。 */
static void TIM3_Time_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = TIMER3_10MS_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = TIMER3_10MS_PSC;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0U;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x03;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    TIM_Cmd(TIM3, DISABLE);
}

/* SPI3 与 M25P16 的连接：PC9=NSS，PC10=SCK，PC11=MISO，PC12=MOSI。 */
static void SPI3_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    SPI_InitTypeDef SPI_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI3, ENABLE);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_SPI3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_SPI3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_SPI3);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    SPI_FLASH_CS_HIGH();

    SPI_Cmd(SPI3, DISABLE);
    SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_High;
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_32;
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_InitStructure.SPI_CRCPolynomial = 7U;
    SPI_Init(SPI3, &SPI_InitStructure);
    SPI_Cmd(SPI3, ENABLE);
}

static uint8_t SPI_FLASH_SendByte(uint8_t byte)
{
    while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_TXE) == RESET)
    {
    }
    SPI_I2S_SendData(SPI3, byte);

    while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
    {
    }
    return (uint8_t)SPI_I2S_ReceiveData(SPI3);
}

static void M25P16_WriteEnable(void)
{
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(M25P16_WREN);
    SPI_FLASH_CS_HIGH();
}

static uint8_t M25P16_ReadStatus(void)
{
    uint8_t status;

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(M25P16_RDSR);
    status = SPI_FLASH_SendByte(M25P16_DUMMY);
    SPI_FLASH_CS_HIGH();
    return status;
}

static void M25P16_WaitForWriteEnd(void)
{
    while ((M25P16_ReadStatus() & M25P16_WIP_FLAG) != 0U)
    {
    }
}

/* 擦除等待时间较长，轮询期间顺手刷新秒计时显示。 */
static void M25P16_WaitForEraseEnd(void)
{
    while ((M25P16_ReadStatus() & M25P16_WIP_FLAG) != 0U)
    {
        if (g_time_update != 0U)
        {
            g_time_update = 0U;
            DisplayTime();
        }
    }
}

/* 清除 BP 位，解除 M25P16 块保护。 */
static void M25P16_Init(void)
{
    M25P16_WriteEnable();
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(M25P16_WRSR);
    SPI_FLASH_SendByte(0x00U);
    SPI_FLASH_CS_HIGH();
    M25P16_WaitForWriteEnd();
}

static void M25P16_EraseAll(void)
{
    M25P16_WriteEnable();
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(M25P16_BE);
    SPI_FLASH_CS_HIGH();
    M25P16_WaitForEraseEnd();
}

static void M25P16_WritePage(uint32_t addr, const volatile uint8_t *data, uint16_t length)
{
    uint16_t i;

    if (length == 0U)
    {
        return;
    }

    M25P16_WriteEnable();
    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(M25P16_PP);
    SPI_FLASH_SendByte((uint8_t)((addr & 0xFF0000UL) >> 16));
    SPI_FLASH_SendByte((uint8_t)((addr & 0x00FF00UL) >> 8));
    SPI_FLASH_SendByte((uint8_t)(addr & 0x0000FFUL));

    for (i = 0U; i < length; i++)
    {
        SPI_FLASH_SendByte(data[i]);
    }

    SPI_FLASH_CS_HIGH();
    M25P16_WaitForWriteEnd();
}

static uint8_t M25P16_ReadByte(uint32_t addr)
{
    uint8_t data_byte;

    SPI_FLASH_CS_LOW();
    SPI_FLASH_SendByte(M25P16_READ);
    SPI_FLASH_SendByte((uint8_t)((addr & 0xFF0000UL) >> 16));
    SPI_FLASH_SendByte((uint8_t)((addr & 0x00FF00UL) >> 8));
    SPI_FLASH_SendByte((uint8_t)(addr & 0x0000FFUL));
    data_byte = SPI_FLASH_SendByte(M25P16_DUMMY);
    SPI_FLASH_CS_HIGH();
    return data_byte;
}

static void RecordResetBuffer(void)
{
    g_record_active_buf = 0U;
    g_record_active_count = 0U;
    g_record_ready = 0U;
    g_record_ready_buf = RECORD_NO_BUFFER;
    g_record_ready_count = 0U;
    g_record_ready_addr = 0U;
    g_record_full = 0U;
    g_record_overrun = 0U;
    g_dc_q8 = (2048L << 8);
}

static uint8_t RecordEncodeSample(uint16_t adc_value)
{
    int32_t adc_q8;
    int32_t dc_value;
    int32_t ac_value;
    int32_t output;

    adc_q8 = ((int32_t)adc_value << 8);
    dc_value = g_dc_q8;
    dc_value += (adc_q8 - dc_value) >> DC_FILTER_SHIFT;
    g_dc_q8 = dc_value;
    dc_value = dc_value >> 8;
    ac_value = (int32_t)adc_value - dc_value;
    output = 2048L + ac_value * MIC_GAIN;

    if (output < 0L)
    {
        output = 0L;
    }
    else if (output > 4095L)
    {
        output = 4095L;
    }

    return (uint8_t)((uint16_t)output >> 4);
}

static void RecordQueueSample(uint8_t sample8)
{
    uint8_t active_buf;
    uint16_t active_count;
    uint32_t flash_addr;
    uint8_t next_buf;

    if ((g_record_full != 0U) || (g_record_overrun != 0U))
    {
        return;
    }

    if (g_flash_addr >= FLASH_SIZE_BYTES)
    {
        g_record_full = 1U;
        return;
    }

    active_buf = g_record_active_buf;
    active_count = g_record_active_count;
    flash_addr = g_flash_addr;

    g_record_buffer[active_buf][active_count] = sample8;
    active_count++;
    flash_addr++;
    g_record_active_count = active_count;
    g_flash_addr = flash_addr;

    if ((active_count >= RECORD_PAGE_SIZE) || (flash_addr >= FLASH_SIZE_BYTES))
    {
        if (g_record_ready != 0U)
        {
            g_record_overrun = 1U;
            return;
        }

        g_record_ready_buf = active_buf;
        g_record_ready_count = active_count;
        g_record_ready_addr = flash_addr - (uint32_t)active_count;
        g_record_ready = 1U;

        next_buf = (active_buf == 0U) ? 1U : 0U;
        g_record_active_buf = next_buf;
        g_record_active_count = 0U;

        if (flash_addr >= FLASH_SIZE_BYTES)
        {
            g_record_full = 1U;
        }
    }
}

static void RecordWriteReadyPage(void)
{
    uint8_t buf;
    uint16_t count;
    uint32_t addr;

    if (g_record_ready == 0U)
    {
        return;
    }

    __disable_irq();
    buf = g_record_ready_buf;
    count = g_record_ready_count;
    addr = g_record_ready_addr;
    __enable_irq();

    if ((buf != RECORD_NO_BUFFER) && (count != 0U))
    {
        M25P16_WritePage(addr, g_record_buffer[buf], count);
    }

    __disable_irq();
    g_record_ready = 0U;
    g_record_ready_buf = RECORD_NO_BUFFER;
    g_record_ready_count = 0U;
    g_record_ready_addr = 0U;
    __enable_irq();
}

static void RecordFlushPartial(void)
{
    uint8_t buf;
    uint16_t count;
    uint32_t addr;

    __disable_irq();
    buf = g_record_active_buf;
    count = g_record_active_count;
    addr = g_flash_addr - (uint32_t)count;
    g_record_active_count = 0U;
    __enable_irq();

    if (count != 0U)
    {
        M25P16_WritePage(addr, g_record_buffer[buf], count);
    }
}

static void RecordFlushTask(void)
{
    uint8_t overrun;
    uint8_t full;

    if (g_mode != MODE_RECORD)
    {
        return;
    }

    RecordWriteReadyPage();
    overrun = g_record_overrun;
    full = g_record_full;

    if ((overrun != 0U) || (full != 0U))
    {
        StopToIdle();
        DisplayHome();

        if (overrun != 0U)
        {
            DisplayMessage("Record buffer full", RED);
        }
        else
        {
            DisplayMessage("Flash full", RED);
        }
    }
}

/* ADC 转换完成中断：录音时编码样本并放入页缓冲，不在中断里等待 Flash 写完成。 */
void ADC_IRQHandler(void)
{
    uint16_t adc_value;
    uint8_t sample8;

    if (ADC_GetITStatus(ADC1, ADC_IT_EOC) != RESET)
    {
        ADC_ClearITPendingBit(ADC1, ADC_IT_EOC);

        if (g_mode == MODE_RECORD)
        {
            adc_value = ADC_GetConversionValue(ADC1);
            sample8 = RecordEncodeSample(adc_value);
            WaveformPushSample((uint16_t)sample8 << 4);
            RecordQueueSample(sample8);
        }
    }
}

/* TIM1 回放中断：按 8 kHz 从 Flash 读 1 字节，扩展成 12 位 DAC 数据。 */
void TIM1_UP_TIM10_IRQHandler(void)
{
    uint32_t addr;
    uint32_t length;
    uint8_t sample8;
    uint16_t dac_value;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

        if (g_mode == MODE_PLAY)
        {
            addr = g_flash_addr;
            length = g_record_length;

            if (addr < length)
            {
                sample8 = M25P16_ReadByte(addr);
                dac_value = (uint16_t)sample8 << 4;
                DAC_SetChannel1Data(DAC_Align_12b_R, dac_value);
                WaveformPushSample(dac_value);
                g_flash_addr = addr + 1U;
            }
            else
            {
                StopSamplingTimers();
                g_mode = MODE_IDLE;
                g_stop_request = 1U;
            }
        }
    }
}

/* TIM3 只做计时标志，具体 LCD 刷新放到主循环或擦除等待循环里。 */
void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        g_10ms_count++;

        if (g_10ms_count >= 100U)
        {
            g_10ms_count = 0U;
            g_seconds++;
            g_time_update = 1U;
        }
    }
}

void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        g_key_code = (uint8_t)(KEY_RAM & 0x03U);
        g_key_event = 1U;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

void SysTick_Handler(void)
{
    KEYCLK_TOGGLE();

    g_systick_half_ms++;
    if (g_systick_half_ms >= 2U)
    {
        g_systick_half_ms = 0U;
        g_ms_ticks++;
    }
}



