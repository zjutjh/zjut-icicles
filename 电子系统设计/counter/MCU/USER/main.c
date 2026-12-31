#include "stm32f4xx.h"
#include "stm32f4xx_conf.h"
#include "stm32f4xx_it.h"
#include "LCD.h"
#include <stdint.h>
#include <stdio.h>

/*
 * 等精度频率计的单片机侧程序。
 *
 * 修改内容：
 *   1. 取消 KEY0 手动切换量程；
 *   2. 始终采用 2000 ms 闸门测量，保证 1 Hz 低频信号也能正常测量；
 *   3. 同时读取 Nh，显示被测方波占空比；
 *   4. 根据测量结果自动切换显示单位：
 *        小于 1000 Hz：显示 Hz，量程显示 1Hz-1kHz
 *        大于等于 1000 Hz：显示 kHz，量程显示 1kHz-1MHz
 */

#define CNT_N0_HIGH    (*((volatile uint16_t *)0x60040000))
#define CNT_N0_LOW     (*((volatile uint16_t *)0x60040002))
#define CNT_NX_HIGH    (*((volatile uint16_t *)0x60040004))
#define CNT_NX_LOW     (*((volatile uint16_t *)0x60040006))
#define CNT_NH_HIGH    (*((volatile uint16_t *)0x60040008))
#define CNT_NH_LOW     (*((volatile uint16_t *)0x6004000A))

/*
 * PC4/PC5 是单片机到 FPGA 的控制线：
 *   PC4 -> FPGA clr
 *   PC5 -> FPGA gate
 */
#define CLR_PORT       GPIOC
#define CLR_PIN        GPIO_Pin_4
#define GATE_PORT      GPIOC
#define GATE_PIN       GPIO_Pin_5

#define COUNTER_CLR_HIGH()   GPIO_SetBits(CLR_PORT, CLR_PIN)
#define COUNTER_CLR_LOW()    GPIO_ResetBits(CLR_PORT, CLR_PIN)
#define GATE_OPEN()          GPIO_SetBits(GATE_PORT, GATE_PIN)
#define GATE_CLOSE()         GPIO_ResetBits(GATE_PORT, GATE_PIN)

/* FPGA 内部标准时钟频率，必须与 FPGA 实际时钟一致。 */
#define STD_CLK_HZ           1000000UL

/*
 * 固定采用 2000 ms 闸门。
 * 你原来的低量程已经能够测量 1 Hz 到 1 MHz，因此不需要再手动切换。
 */
#define MEASURE_GATE_MS      2000UL

/*
 * 自动显示切换阈值。
 * 测量结果保存形式为 Hz * 100：
 *   1000 Hz -> 100000
 */
#define AUTO_KHZ_THRESHOLD_X100   100000UL

#define TEAM_LABEL_X        312U
#define TEAM_LABEL_Y        288U

typedef struct
{
    uint32_t n0;
    uint32_t nx;
    uint32_t nh;
    uint32_t freq_hz_x100;
    uint32_t duty_x100;
    uint8_t valid;
} FreqResult;

static volatile uint32_t g_ms_ticks = 0;

static void FSMC_init(void);
static void GPIO_Configuration(void);
static void TIM7_init(void);
static void TIM7INT_init(void);
static void delay_ms(uint32_t time_ms);
static void CounterReset(void);
static uint32_t ReadCounterN0(void);
static uint32_t ReadCounterNx(void);
static uint32_t ReadCounterNh(void);
static FreqResult MeasureFrequency(uint32_t gate_ms);
static void DisplayStatic(void);
static void DisplayTeamLabel(void);
static void DisplayRange(FreqResult result);
static void DisplayResult(FreqResult result);
static void FormatFixed2(char *buf, uint32_t value_x100, const char *unit);

int main(void)
{
    FreqResult result;

    FSMC_init();
    LCD_Init9488();

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    GPIO_Configuration();
    TIM7_init();
    TIM7INT_init();

    TFTLED = 0x01;

    DisplayStatic();

    result.n0 = 0;
    result.nx = 0;
    result.nh = 0;
    result.freq_hz_x100 = 0;
    result.duty_x100 = 0;
    result.valid = 0;

    DisplayRange(result);

    while (1)
    {
        result = MeasureFrequency(MEASURE_GATE_MS);

        DisplayRange(result);
        DisplayResult(result);
    }
}

/* 每次测量前清零 FPGA 内部两个计数器。 */
static void CounterReset(void)
{
    GATE_CLOSE();

    COUNTER_CLR_HIGH();
    delay_ms(2);

    COUNTER_CLR_LOW();
    delay_ms(2);
}

/* 读取标准时钟计数值 N0。 */
static uint32_t ReadCounterN0(void)
{
    uint32_t high;
    uint32_t low;

    high = CNT_N0_HIGH;
    low = CNT_N0_LOW;

    return (high << 16) | low;
}

/* 读取被测信号计数值 Nx。 */
static uint32_t ReadCounterNx(void)
{
    uint32_t high;
    uint32_t low;

    high = CNT_NX_HIGH;
    low = CNT_NX_LOW;

    return (high << 16) | low;
}

/* 读取被测方波高电平时间计数值 Nh。 */
static uint32_t ReadCounterNh(void)
{
    uint32_t high;
    uint32_t low;

    high = CNT_NH_HIGH;
    low = CNT_NH_LOW;

    return (high << 16) | low;
}

/*
 * 等精度测量流程：
 *   1. 清零 FPGA 计数器；
 *   2. 打开预置闸门；
 *   3. 延时固定闸门时间；
 *   4. 关闭预置闸门；
 *   5. 再等待一个闸门时间，保证低频信号能够产生关闭实际闸门的边沿；
 *   6. 读取 N0、Nx 并计算频率。
 */
static FreqResult MeasureFrequency(uint32_t gate_ms)
{
    FreqResult result;
    uint64_t scaled;

    result.n0 = 0;
    result.nx = 0;
    result.nh = 0;
    result.freq_hz_x100 = 0;
    result.duty_x100 = 0;
    result.valid = 0;

    CounterReset();

    GATE_OPEN();
    delay_ms(gate_ms);

    GATE_CLOSE();
    delay_ms(gate_ms);

    result.n0 = ReadCounterN0();
    result.nx = ReadCounterNx();
    result.nh = ReadCounterNh();

    if ((result.n0 != 0U) && (result.nx != 0U))
    {
        /*
         * fx = f0 * Nx / N0
         * 结果放大 100 倍保存，用于显示两位小数。
         */
        scaled = (uint64_t)result.nx *
                 (uint64_t)STD_CLK_HZ *
                 100ULL;

        scaled += (uint64_t)result.n0 / 2ULL;

        result.freq_hz_x100 =
            (uint32_t)(scaled / (uint64_t)result.n0);

        /*
         * duty = Nh / N0 * 100%
         * 结果放大 100 倍保存，用于显示两位小数。
         */
        scaled = (uint64_t)result.nh * 10000ULL;
        scaled += (uint64_t)result.n0 / 2ULL;
        result.duty_x100 =
            (uint32_t)(scaled / (uint64_t)result.n0);
        if (result.duty_x100 > 10000U)
        {
            result.duty_x100 = 10000U;
        }

        result.valid = 1U;
    }

    return result;
}

/* 绘制不变化的静态标签。 */
static void DisplayStatic(void)
{
    LCD_Clear1(BLACK);

    LCD_ShowStringBig(32, 28,  "Equal Precision", CYAN);
    LCD_ShowStringBig(32, 64,  "Freq Duty Meter", CYAN);

    LCD_ShowStringBig(32, 120, "Freq:", YELLOW);
    LCD_ShowStringBig(32, 172, "Duty:", YELLOW);
    LCD_ShowStringBig(32, 224, "Range:", YELLOW);

    LCD_ShowStringBig(32, 268, "f=f0*Nx/N0 D=Nh/N0", GREEN);

    DisplayTeamLabel();
}

/* 显示队伍标签。 */
static void DisplayTeamLabel(void)
{
    LCD_ShowStringBig(TEAM_LABEL_X, TEAM_LABEL_Y, "ZJUT", CYAN);

}

/*
 * 根据实际测得频率自动更新量程显示：
 *   < 1000 Hz  ：1Hz-1kHz
 *   >= 1000 Hz ：1kHz-1MHz
 */
static void DisplayRange(FreqResult result)
{
    LCD_Clear_Rect(144, 220, 300, 36, BLACK);

    if (result.valid == 0U)
    {
        LCD_ShowStringBig(144, 224, "AUTO", WHITE);
    }
    else if (result.freq_hz_x100 < AUTO_KHZ_THRESHOLD_X100)
    {
        LCD_ShowStringBig(144, 224, "1Hz-1kHz", WHITE);
    }
    else
    {
        LCD_ShowStringBig(144, 224, "1kHz-1MHz", WHITE);
    }
}

/*
 * 根据实际测得频率自动选择显示单位：
 *   < 1000 Hz  ：显示为 Hz
 *   >= 1000 Hz ：显示为 kHz
 */
static void DisplayResult(FreqResult result)
{
    char line[32];
    uint32_t display_x100;

    LCD_Clear_Rect(128, 116, 330, 42, BLACK);
    LCD_Clear_Rect(128, 168, 330, 42, BLACK);

    if (result.valid == 0U)
    {
        LCD_ShowStringBig(128, 120, "No signal", RED);
        LCD_ShowStringBig(128, 172, "--.-- %", RED);
        return;
    }

    if (result.freq_hz_x100 >= AUTO_KHZ_THRESHOLD_X100)
    {
        /*
         * result.freq_hz_x100 的单位为 Hz * 100。
         * 除以 1000 后得到 kHz * 100。
         *
         * 加 500 是为了四舍五入：
         *   123456 Hz*100 -> 1.23 kHz
         */
        display_x100 = (result.freq_hz_x100 + 500U) / 1000U;
        FormatFixed2(line, display_x100, "kHz");
    }
    else
    {
        FormatFixed2(line, result.freq_hz_x100, "Hz");
    }

    LCD_ShowStringBig(128, 120, line, WHITE);

    FormatFixed2(line, result.duty_x100, "%");
    LCD_ShowStringBig(128, 172, line, WHITE);
}

/* 将 unit*100 形式的整数格式化为两位小数字符串。 */
static void FormatFixed2(char *buf, uint32_t value_x100, const char *unit)
{
    uint32_t whole;
    uint32_t frac;

    whole = value_x100 / 100U;
    frac = value_x100 % 100U;

    sprintf(buf, "%lu.%02lu %s",
            (unsigned long)whole,
            (unsigned long)frac,
            unit);
}

/* 基于 TIM7 的毫秒延时。 */
static void delay_ms(uint32_t time_ms)
{
    uint32_t start;

    start = g_ms_ticks;

    while ((g_ms_ticks - start) < time_ms)
    {
    }
}

/*
 * FSMC Bank1 配置为 16 位地址/数据复用总线。
 */
static void FSMC_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    FSMC_NORSRAMInitTypeDef FSMC_NORSRAMInitStructure;
    FSMC_NORSRAMTimingInitTypeDef FSMC_NORSRAMTimingInitStructure;

    RCC_AHB3PeriphClockCmd(RCC_AHB3Periph_FSMC, ENABLE);

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOD |
                           RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_25MHz;

    /*
     * GPIOD：
     * AD[0..3]、AD[13..15]、NOE、NWE、A16、A17。
     */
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

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 |
                                  GPIO_Pin_1 |
                                  GPIO_Pin_4 |
                                  GPIO_Pin_5 |
                                  GPIO_Pin_8 |
                                  GPIO_Pin_9 |
                                  GPIO_Pin_10 |
                                  GPIO_Pin_11 |
                                  GPIO_Pin_12 |
                                  GPIO_Pin_14 |
                                  GPIO_Pin_15;

    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /*
     * GPIOE：
     * AD[4..12]。
     */
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource7, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource8, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource9, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource10, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource12, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource13, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource14, GPIO_AF_FSMC);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource15, GPIO_AF_FSMC);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7 |
                                  GPIO_Pin_8 |
                                  GPIO_Pin_9 |
                                  GPIO_Pin_10 |
                                  GPIO_Pin_11 |
                                  GPIO_Pin_12 |
                                  GPIO_Pin_13 |
                                  GPIO_Pin_14 |
                                  GPIO_Pin_15;

    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /*
     * PB7：
     * FSMC_NADV，用于复用地址锁存。
     */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_FSMC);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /*
     * FSMC 时序配置。
     */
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
    FSMC_NORSRAMInitStructure.FSMC_ReadWriteTimingStruct =
        &FSMC_NORSRAMTimingInitStructure;

    FSMC_NORSRAMInit(&FSMC_NORSRAMInitStructure);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/*
 * 配置 PC4/PC5：
 *   PC4 为清零信号；
 *   PC5 为闸门控制信号。
 */
static void GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = CLR_PIN | GATE_PIN;

    GPIO_Init(GPIOC, &GPIO_InitStructure);

    COUNTER_CLR_LOW();
    GATE_CLOSE();
}

/*
 * APB1 定时器时钟为 84 MHz 时：
 *   84 MHz / (83 + 1) / (999 + 1) = 1000 Hz
 * 即每 1 ms 产生一次中断。
 */
static void TIM7_init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);

    TIM_TimeBaseStructure.TIM_Period = 999;
    TIM_TimeBaseStructure.TIM_Prescaler = 83;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;

    TIM_TimeBaseInit(TIM7, &TIM_TimeBaseStructure);
    TIM_Cmd(TIM7, ENABLE);
}

/* 配置 TIM7 中断。 */
static void TIM7INT_init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM7_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x01;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;

    NVIC_Init(&NVIC_InitStructure);
}

/* TIM7 每 1 ms 进入一次中断。 */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
        g_ms_ticks++;
    }
}
