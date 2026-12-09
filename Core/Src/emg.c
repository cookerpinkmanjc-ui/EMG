/**
  ******************************************************************************
  * @file    emg.c
  * @brief   肌电采集模块 —— ADC 双缓冲采集 + USART 帧上传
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

/* ---------------------------- 缓冲区（AXI SRAM） --------------------------- */
/*
 * 缓冲区必须放在 DMA 可访问的 SRAM（AXI SRAM 0x24000000~0x2407FFFF）。
 * DTCM(0x20000000) 只有 CPU 能访问，DMA1/DMA2 到不了，放错位置数据恒为 0。
 *
 * 为避免 ARMCC 链接器将 __attribute__((at(...))) 与分散加载域 RW_IRAM2 冲突
 * (L6971E)，以及避免启动代码 __main 在 D2SRAM1 时钟未开前清零 ZI 段导致 HardFault，
 * 这里直接指向 AXI SRAM 末尾预留区 (0x24070000 / 0x24070800)，在 EMG_Init() 中清零。
 */
#define EMG_ADC_BUF_ADDR   (0x24070000UL)
#define EMG_TX_BUF_ADDR    (0x24070800UL)

static uint16_t * const s_adc_buf = (uint16_t *)EMG_ADC_BUF_ADDR;
static uint8_t  * const s_tx_buf  = (uint8_t  *)EMG_TX_BUF_ADDR;

/* 编译期保护：s_adc_buf 不得越过 2 KB 预留区，否则会撞上 s_tx_buf */
#if (EMG_ADC_BUF_LEN * 2) > 0x800
#error "s_adc_buf 超出预留的 2KB，请同步调整 s_tx_buf 的起始地址"
#endif

/* ------------------------------- 内部状态 -------------------------------- */
static volatile uint8_t  s_pending   = 0;   /* 0=无 1=前半满 2=后半满 */
static volatile uint8_t  s_tx_busy   = 0;   /* 1=上一批尚未发完 */
static volatile uint8_t  s_running   = 0;   /* 1=正在采集 */
static EMG_Stats_t       s_stats;

/* ============================== 内部函数 ================================ */

/**
 * @brief  按 VOFA+ JustFloat 协议打包并发送一批采样点
 * @param  src 指向 EMG_FRAME_POINTS 个 ADC 采样点的缓冲区
 */
static void EMG_SendFrame(const uint16_t *src)
{
    static const uint8_t justfloat_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
    uint32_t i;
    uint32_t offset = 0;

    for (i = 0; i < EMG_FRAME_POINTS; i++)
    {
        EMG_FilterOutput_t filt;
        float ch_vals[EMG_JUSTFLOAT_CHANNELS];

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

    s_tx_busy = 1;

#if EMG_USE_DMA_TX
    if (HAL_UART_Transmit_DMA(&huart1, s_tx_buf, EMG_FRAME_BYTES) != HAL_OK)
    {
        s_tx_busy = 0;
        s_stats.uart_error_count++;
    }
#else
    /* 阻塞发送：2560 字节 @460800 约 55.6 ms，小于 128 ms 缓冲间隔 */
    if (HAL_UART_Transmit(&huart1, s_tx_buf, EMG_FRAME_BYTES, 100U) != HAL_OK)
    {
        s_stats.uart_error_count++;
    }
    s_tx_busy = 0;
#endif

    s_stats.frame_count++;
}

/* ============================== 对外接口 ================================ */

void EMG_Init(void)
{
    memset(s_adc_buf, 0, EMG_ADC_BUF_LEN * sizeof(uint16_t));
    memset(s_tx_buf, 0, EMG_FRAME_BYTES);

    s_pending = 0;
    s_tx_busy = 0;
    s_running = 0;

    s_stats.frame_count      = 0;
    s_stats.drop_count       = 0;
    s_stats.uart_error_count = 0;

    Init_Filter();
}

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
    s_pending = 0;
    s_tx_busy = 0;
    s_running = 1;

    /* 先挂 DMA，再开定时器；顺序反了会丢开头若干个点 */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, EMG_ADC_BUF_LEN) != HAL_OK)
    {
        s_running = 0;
        return HAL_ERROR;
    }

    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        (void)HAL_ADC_Stop_DMA(&hadc1);
        s_running = 0;
        return HAL_ERROR;
    }

    return HAL_OK;
}

void EMG_Stop(void)
{
    if (!s_running)
    {
        return;
    }

    (void)HAL_TIM_Base_Stop(&htim2);
    (void)HAL_ADC_Stop_DMA(&hadc1);

    s_running = 0;
    s_pending = 0;
}

void EMG_Process(void)
{
    uint8_t  pending;
    uint32_t primask;

    if (!s_running || s_tx_busy)
    {
        return;
    }

    /* 取走标志并清零，用临界区避免与 ADC 中断争用 */
    primask = __get_PRIMASK();
    __disable_irq();
    pending   = s_pending;
    s_pending = 0;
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

uint8_t EMG_IsRunning(void)
{
    return s_running;
}

EMG_Stats_t EMG_GetStats(void)
{
    return s_stats;
}

/* ============================= HAL 回调 ================================= */

/**
 * @brief  ADC DMA 半满：前 EMG_FRAME_POINTS 个点已就绪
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
    s_pending = 1;
}

/**
 * @brief  ADC DMA 全满：后 EMG_FRAME_POINTS 个点已就绪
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
    s_pending = 2;
}

/**
 * @brief  USART 发送完成（仅 DMA 模式有意义）
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_busy = 0;
    }
}

/**
 * @brief  串口错误：释放发送锁，避免死等
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_busy = 0;
    }
}
