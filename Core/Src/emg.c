/**
  ******************************************************************************
  * @file    emg.c
  * @brief   肌电采集模块 —— ADC 双缓冲采集 + 滤波流水线 + USART 帧上传实现
  ******************************************************************************
  * @attention
  *  1) 缓冲区必须放在 DMA 可访问的 SRAM（AXI SRAM / SRAM1~4）。
  *     DTCM(0x20000000) 只有 CPU 能访问，DMA1/DMA2 完全到不了，
  *     放错位置的现象是数据恒为 0 或进入 HardFault。
  *  2) 若日后在 CubeMX 里打开 D-Cache，每次读缓冲前必须做
  *     SCB_InvalidateDCache_by_Addr()，否则读到的是缓存里的旧值。
  *     当前工程未开启 D-Cache，无需处理。
  ******************************************************************************
  */

#include "emg.h"
#include "emg_filter.h"
#include "adc.h"
#include "usart.h"
#include "tim.h"
#include <string.h>

/* ============================== 缓冲区与内存映射 ============================ */
/*
 * 缓冲区必须放在 DMA 可访问的 SRAM（AXI SRAM 0x24000000~0x2407FFFF）。
 * DTCM(0x20000000) 只有 CPU 能访问，DMA1/DMA2 到不了，放错位置数据恒为 0。
 *
 * 为避免 ARMCC 链接器将 __attribute__((at(...))) 与分散加载域 RW_IRAM2 冲突
 * (L6971E)，以及避免启动代码 __main 在 D2SRAM1 时钟未开前清零 ZI 段导致 HardFault，
 * 这里直接指向 AXI SRAM 末尾预留区 (0x24070000 / 0x24070800)，在 EMG_Init() 中清零。
 */
#define EMG_ADC_BUF_ADDR   (0x24070000UL)   /* ADC 循环双缓冲区基地址（预留 2 KB） */
#define EMG_TX_BUF_ADDR    (0x24070800UL)   /* USART DMA 发送缓冲区基地址（紧邻其后） */

static uint16_t * const s_adc_buf = (uint16_t *)EMG_ADC_BUF_ADDR; /* ADC 16-bit 双缓冲指针 */
static uint8_t  * const s_tx_buf  = (uint8_t  *)EMG_TX_BUF_ADDR;  /* 串口 JustFloat 发送缓冲指针 */

/* 编译期保护：s_adc_buf 不得越过 2 KB 预留区，否则会撞上 s_tx_buf */
#if (EMG_ADC_BUF_LEN * 2) > 0x800
#error "s_adc_buf 超出预留的 2KB，请同步调整 s_tx_buf 的起始地址"
#endif

/* ============================== 模块内部状态变量 ============================ */

static volatile uint8_t s_pending = 0U; /* 半缓冲就绪标志：0=无数据, 1=前半满, 2=后半满 */
static volatile uint8_t s_tx_busy = 0U; /* 串口发送忙锁：1=DMA 发送中，0=空闲 */
static volatile uint8_t s_running = 0U; /* 采集运行标志：1=正在采集，0=已停止 */
static EMG_Stats_t      s_stats;        /* 帧计数、丢帧与串口错误统计结构体 */

/* ============================== 内部辅助函数 ================================ */

/**
 * @brief  对半缓冲区采样点执行滤波流水线，按 VOFA+ JustFloat 协议打包并发送
 * @param  src  指向 EMG_FRAME_POINTS 个 16-bit ADC 采样点的源缓冲区
 */
static void EMG_SendFrame(const uint16_t *src)
{
    static const uint8_t justfloat_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU}; /* IEEE 754 +Inf 帧尾 */
    uint32_t i;          /* 采样点循环索引 */
    uint32_t offset = 0; /* 发送缓冲区当前写入字节偏移量 */

    for (i = 0; i < EMG_FRAME_POINTS; i++)
    {
        EMG_FilterOutput_t filt;                         /* 单点滤波各阶段输出 */
        float              ch_vals[EMG_JUSTFLOAT_CHANNELS]; /* 待打包的 4 路浮点通道数组 */

        EMG_Filter_ProcessSample(src[i], &filt);
        ch_vals[0] = filt.voltage_raw;
        ch_vals[1] = filt.voltage_clean;
        ch_vals[2] = filt.envelope;
        ch_vals[3] = filt.activation;

        /* Cortex-M7 为小端，直接拷贝 IEEE 754 float 数组与 JustFloat 帧尾 */
        memcpy(&s_tx_buf[offset], ch_vals, sizeof(ch_vals));
        memcpy(&s_tx_buf[offset + sizeof(ch_vals)], justfloat_tail, sizeof(justfloat_tail));
        offset += EMG_JUSTFLOAT_POINT_BYTES;
    }

    s_tx_busy = 1U;

#if EMG_USE_DMA_TX
    if (HAL_UART_Transmit_DMA(&huart1, s_tx_buf, EMG_FRAME_BYTES) != HAL_OK)
    {
        s_tx_busy = 0U;
        s_stats.uart_error_count++;
    }
#else
    /* 阻塞发送：2560 字节 @460800 约 55.6 ms，小于 128 ms 缓冲间隔 */
    if (HAL_UART_Transmit(&huart1, s_tx_buf, EMG_FRAME_BYTES, 100U) != HAL_OK)
    {
        s_stats.uart_error_count++;
    }
    s_tx_busy = 0U;
#endif

    s_stats.frame_count++;
}

/* ============================== 对外接口实现 ================================ */

/**
 * @brief  初始化肌电采集模块（清空缓冲区、状态标志、统计计数并复位滤波器）
 */
void EMG_Init(void)
{
    memset(s_adc_buf, 0, EMG_ADC_BUF_LEN * sizeof(uint16_t));
    memset(s_tx_buf, 0, EMG_FRAME_BYTES);

    s_pending = 0U;
    s_tx_busy = 0U;
    s_running = 0U;

    s_stats.frame_count      = 0U;
    s_stats.drop_count       = 0U;
    s_stats.uart_error_count = 0U;

    Init_Filter();
}

/**
 * @brief  启动肌电采集（ADC 偏置校准 -> 挂载 DMA 循环接收 -> 启动 TIM2 触发）
 * @retval HAL_OK 成功，HAL_ERROR 校准或外设启动失败
 */
HAL_StatusTypeDef EMG_Start(void)
{
    if (s_running)
    {
        return HAL_OK;
    }

    /* H7 的 ADC 必须先校准，否则带几十个 LSB 的固定偏置 */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return HAL_ERROR;
    }

    Init_Filter();
    s_pending = 0U;
    s_tx_busy = 0U;
    s_running = 1U;

    /* 先挂 DMA，再开定时器；顺序反了会丢开头若干个点 */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, EMG_ADC_BUF_LEN) != HAL_OK)
    {
        s_running = 0U;
        return HAL_ERROR;
    }

    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        (void)HAL_ADC_Stop_DMA(&hadc1);
        s_running = 0U;
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * @brief  停止肌电采集并清零运行/待处理标志
 */
void EMG_Stop(void)
{
    if (!s_running)
    {
        return;
    }

    (void)HAL_TIM_Base_Stop(&htim2);
    (void)HAL_ADC_Stop_DMA(&hadc1);

    s_running = 0U;
    s_pending = 0U;
}

/**
 * @brief  主循环轮询：若串口空闲且存在已就绪的半缓冲，则滤波打包发送
 */
void EMG_Process(void)
{
    uint8_t  pending; /* 临界区取出的当前待发送半区编号 */
    uint32_t primask; /* 保存进入临界区前的中断屏蔽状态 */

    if (!s_running || s_tx_busy)
    {
        return;
    }

    /* 取走标志并清零，用临界区避免与 ADC 中断争用 */
    primask = __get_PRIMASK();
    __disable_irq();
    pending   = s_pending;
    s_pending = 0U;
    __set_PRIMASK(primask);

    if (pending == 1U)
    {
        EMG_SendFrame(&s_adc_buf[0]);
    }
    else if (pending == 2U)
    {
        EMG_SendFrame(&s_adc_buf[EMG_FRAME_POINTS]);
    }
}

/**
 * @brief  查询当前是否正在采集肌电信号
 * @retval 1 正在采集，0 已停止
 */
uint8_t EMG_IsRunning(void)
{
    return s_running;
}

/**
 * @brief  获取当前采集与上传运行统计信息
 * @retval EMG_Stats_t 统计结构体副本
 */
EMG_Stats_t EMG_GetStats(void)
{
    return s_stats;
}

/* ============================== HAL 中断回调 ================================ */

/**
 * @brief  ADC DMA 半满回调：前 EMG_FRAME_POINTS 个采样点已写入 s_adc_buf 前半区
 * @param  hadc  触发回调的 ADC 句柄指针
 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1)
    {
        return;
    }
    if (s_pending != 0U)
    {
        s_stats.drop_count++;   /* 上一帧还没被取走 */
    }
    s_pending = 1U;
}

/**
 * @brief  ADC DMA 全满回调：后 EMG_FRAME_POINTS 个采样点已写入 s_adc_buf 后半区
 * @param  hadc  触发回调的 ADC 句柄指针
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1)
    {
        return;
    }
    if (s_pending != 0U)
    {
        s_stats.drop_count++;
    }
    s_pending = 2U;
}

/**
 * @brief  USART 发送完成回调（仅 DMA 模式有效，释放发送忙锁）
 * @param  huart  触发回调的 UART 句柄指针
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_busy = 0U;
    }
}

/**
 * @brief  USART 错误回调（发生帧/噪声/溢出错误时释放发送锁，避免主循环死等）
 * @param  huart  触发回调的 UART 句柄指针
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_busy = 0U;
    }
}
