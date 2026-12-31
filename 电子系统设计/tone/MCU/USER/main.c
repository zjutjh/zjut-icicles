#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"
#include "stm32f4xx_it.h"
#include "LCD.h"
#include "WAVEDAT.h"
#include <stdint.h>
#include <stdio.h>

/*
 * 双音频信号发生器
 *
 * 依据“第2-3次课--STM32单片机基本原理.pdf”中的例题实现：
 *   1. PA4/DAC1 输出正弦信号。
 *   2. 正弦波每周期采用 256 点波表。
 *   3. 输出两种频率：1000 Hz 和 800 Hz。
 *   4. 每种频率持续 2 s，到时自动切换。
 *   5. K0 开启输出，K1 关闭输出。
 *   6. 键盘经 FPGA/FSMC 接口读入，KAV 接 PB0 外部中断。
 */

#define KEY_RAM               (*((volatile uint16_t *)0x6006000C))

#define TONE_1000HZ_PERIOD    655U   /* 168 MHz / (1000 * 256) - 1，约 656 个计数 */
#define TONE_800HZ_PERIOD     819U   /* 168 MHz / (800  * 256) - 1，约 820 个计数 */
#define TONE_TIM_PRESCALER    0U
#define SWITCH_2S_TICKS       200U   /* TIM7 每 10 ms 中断一次，200 次为 2 s */

#define TONE_1000HZ           0U
#define TONE_800HZ            1U

static volatile uint32_t g_ms_ticks = 0;
static volatile uint8_t g_key_event = 0;
static volatile uint8_t g_key_code = 0xFF;
static volatile uint8_t g_tone_running = 0;
static volatile uint8_t g_wave_index = 0;
static volatile uint8_t g_tone_select = TONE_1000HZ;
static volatile uint16_t g_10ms_count = 0;
static volatile uint8_t g_display_update = 0;

static void FSMC_init(void);
static void EXTI_init(void);
static void SysTick_Init(void);
static void delay_ms(uint32_t time_ms);
static void DAC1_Init(void);
static void TIM1_Init(void);
static void TIM7_Init(void);
static void SetToneFrequency(uint8_t tone);
static void StartTone(void);
static void StopTone(void);
static void HandleKey(void);
static void DisplayHome(void);
static void DisplayStatus(void);

int main(void)
{
    FSMC_init();
    LCD_Init9488();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    EXTI_init();
    SysTick_Init();
    DAC1_Init();
    TIM1_Init();
    TIM7_Init();

    TFTLED = 0x01;
    DisplayHome();

    while (1)
    {
        HandleKey();

        if (g_display_update != 0U)
        {
            g_display_update = 0U;
            DisplayStatus();
        }
    }
}

/* 初始界面。 */
static void DisplayHome(void)
{
    LCD_Clear1(BLACK);
    LCD_ShowStringBig(40, 32,  "Dual Tone", CYAN);
    LCD_ShowStringBig(40, 68,  "Signal Generator", CYAN);
    LCD_ShowStringBig(40, 130, "K0: Start", YELLOW);
    LCD_ShowStringBig(40, 170, "K1: Stop", YELLOW);
    LCD_ShowStringBig(40, 230, "PA4 / DAC1 output", GREEN);
    DisplayStatus();
}

/* 显示运行状态和当前频率。 */
static void DisplayStatus(void)
{
    LCD_Clear_Rect(40, 270, 390, 42, BLACK);

    if (g_tone_running == 0U)
    {
        LCD_ShowStringBig(40, 274, "State: OFF", WHITE);
    }
    else if (g_tone_select == TONE_1000HZ)
    {
        LCD_ShowStringBig(40, 274, "State: 1000Hz", WHITE);
    }
    else
    {
        LCD_ShowStringBig(40, 274, "State: 800Hz", WHITE);
    }
}

/* 主循环中的按键处理。 */
static void HandleKey(void)
{
    uint8_t code;

    if (g_key_event == 0U)
    {
        return;
    }

    code = (uint8_t)(g_key_code & 0x0FU);
    g_key_event = 0U;
    delay_ms(20);

    switch (code)
    {
        case 0x00U:       /* K0：开启 */
            StartTone();
            break;

        case 0x01U:       /* K1：关闭 */
            StopTone();
            break;

        default:
            break;
    }
}

/* 开启双音频输出，从 1000 Hz 开始。 */
static void StartTone(void)
{
    g_tone_running = 1U;
    g_wave_index = 0U;
    g_10ms_count = 0U;
    g_tone_select = TONE_1000HZ;

    SetToneFrequency(g_tone_select);
    TIM_SetCounter(TIM1, 0U);
    TIM_SetCounter(TIM7, 0U);
    TIM_Cmd(TIM1, ENABLE);
    TIM_Cmd(TIM7, ENABLE);

    g_display_update = 1U;
}

/* 关闭输出，并把 DAC 停在中点，避免出现直流跳变到 0V。 */
static void StopTone(void)
{
    g_tone_running = 0U;
    TIM_Cmd(TIM1, DISABLE);
    TIM_Cmd(TIM7, DISABLE);
    DAC_SetChannel1Data(DAC_Align_12b_R, 0x0800U);
    g_display_update = 1U;
}

/* 根据当前频率修改 TIM1 周期。 */
static void SetToneFrequency(uint8_t tone)
{
    uint16_t period;

    if (tone == TONE_1000HZ)
    {
        period = TONE_1000HZ_PERIOD;
    }
    else
    {
        period = TONE_800HZ_PERIOD;
    }

    TIM_Cmd(TIM1, DISABLE);
    TIM_SetAutoreload(TIM1, period);
    TIM_SetCounter(TIM1, 0U);

    if (g_tone_running != 0U)
    {
        TIM_Cmd(TIM1, ENABLE);
    }
}

/*
 * FSMC 配置沿用最小系统测试程序。
 * 键盘编码电路通过 FSMC 映射到 KEY_RAM 地址。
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

/* PB0 接键盘编码电路 DAV/KAV，下降沿表示键值有效。 */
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

static void SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000UL);
}

static void delay_ms(uint32_t time_ms)
{
    uint32_t start;

    start = g_ms_ticks;
    while ((g_ms_ticks - start) < time_ms)
    {
    }
}

/* PA4 配置为 DAC1 输出。 */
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

/* TIM1 负责波表采样节拍，优先级最高。 */
static void TIM1_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = TONE_1000HZ_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = TONE_TIM_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0U;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_TIM10_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    TIM_Cmd(TIM1, DISABLE);
}

/* TIM7 每 10 ms 中断一次，用于累计 2 s 切换频率。 */
static void TIM7_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = 99U;
    TIM_TimeBaseStructure.TIM_Prescaler = 8399U;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM7, &TIM_TimeBaseStructure);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM7_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    TIM_Cmd(TIM7, DISABLE);
}

/* 键盘外部中断：只读键值、置标志，耗时处理放主循环。 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        g_key_code = (uint8_t)(KEY_RAM & 0x0FU);
        g_key_event = 1U;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

/* TIM1 中断：从 256 点正弦表取样并送到 DAC1。 */
void TIM1_UP_TIM10_IRQHandler(void)
{
    uint16_t dac_value;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

        if (g_tone_running != 0U)
        {
            dac_value = (uint16_t)sindata[g_wave_index] << 4;
            DAC_SetChannel1Data(DAC_Align_12b_R, dac_value);
            g_wave_index++;
        }
    }
}

/* TIM7 中断：每 2s 切换一次 1000Hz/800Hz。 */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);

        if (g_tone_running != 0U)
        {
            g_10ms_count++;
            if (g_10ms_count >= SWITCH_2S_TICKS)
            {
                g_10ms_count = 0U;
                g_tone_select = (g_tone_select == TONE_1000HZ) ? TONE_800HZ : TONE_1000HZ;
                g_wave_index = 0U;
                SetToneFrequency(g_tone_select);
                g_display_update = 1U;
            }
        }
    }
}

void SysTick_Handler(void)
{
    g_ms_ticks++;
}
