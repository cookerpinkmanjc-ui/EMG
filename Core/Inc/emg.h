/**
  ******************************************************************************
  * @file    emg.h
  * @brief   肌电采集模块 —— ADC 双缓冲采集 + VOFA+ JustFloat 串口上传
  *
  * 依赖 CubeMX 生成的外设：
  *   ADC1  : PA4(ADC1_INP18)，16bit，TIM2_TRGO 上升沿触发，DMA1_Stream0 循环
  *   TIM2  : PSC/ARR 决定采样率（当前 239/999 -> 1 kHz）
  *   USART1: PA9(TX)，460800 8N1，DMA1_Stream1 发送
  *
  * ---------------------------------------------------------------------------
  * VOFA+ JustFloat 协议（小端，单通道）
  *   每个采样点占 8 字节：
  *     [0..3] float  ch0   转换后的电压值 (0.0 ~ 3.3 V)
  *     [4..7] uint8  tail  固定帧尾 {0x00, 0x00, 0x80, 0x7F}
  *
  *   每次半缓冲就绪（128 点）连续打包 128 个 JustFloat 点（共 1024 字节）发送。
  *   1 kHz 采样时，460800 波特率占用约 17.4% 带宽（发送耗时约 22.2 ms < 128 ms）。
  * ---------------------------------------------------------------------------
  ******************************************************************************
*/

#ifndef __EMG_H__
#define __EMG_H__

#ifdef __cplusplus
extern "C" {      
#endif

#include "main.h"

/* 每帧采样点数。1 kHz 下 128 点 = 128 ms/帧；2 kHz 下 = 64 ms/帧 */
#define EMG_FRAME_POINTS      128U

/* ADC 双缓冲总长度（前半 + 后半） */
#define EMG_ADC_BUF_LEN       (EMG_FRAME_POINTS * 2U)

/* ADC 参考电压 (V)，用于将 16-bit 采样值换算为电压 */
#define EMG_VREF_VOLTS              3.3f

/* JustFloat 通道数：voltage_raw, voltage_clean, envelope, activation */
#define EMG_JUSTFLOAT_CHANNELS      4U

/* JustFloat 每点字节数：4 路 float (16 字节) + 4 字节帧尾 */
#define EMG_JUSTFLOAT_POINT_BYTES   (EMG_JUSTFLOAT_CHANNELS * 4U + 4U)

/* 每次发送的总字节数：EMG_FRAME_POINTS 个 JustFloat 点 (128 * 20 = 2560 字节) */
#define EMG_FRAME_BYTES             (EMG_FRAME_POINTS * EMG_JUSTFLOAT_POINT_BYTES)

/**
 * @brief 发送方式选择
 *   0 = 阻塞发送（HAL_UART_Transmit），会阻塞主循环约 55.6 ms（@460800）
 *   1 = DMA 发送（HAL_UART_Transmit_DMA），不阻塞主循环 CAN 轮询
 *
 * 注意：使用 1 时需在 CubeMX 开启 USART1 global interrupt（当前已使能）。
 */
#define EMG_USE_DMA_TX        1

/** 运行统计 */
typedef struct
{
    uint32_t frame_count;       /* 已发送帧数 */
    uint32_t drop_count;        /* 因发送繁忙而丢弃的帧数 */
    uint32_t uart_error_count;  /* 串口发送返回错误次数 */
} EMG_Stats_t;

/**
 * @brief  初始化模块（清状态，不启动采集）
 */
void EMG_Init(void);

/**
 * @brief  启动采集：ADC 校准 -> 启动 ADC+DMA -> 启动 TIM2 触发
 * @retval HAL_OK 成功，其它为失败
 */
HAL_StatusTypeDef EMG_Start(void);

/**
 * @brief  停止采集
 */
void EMG_Stop(void);

/**
 * @brief  主循环轮询，把就绪的半缓冲通过串口送出
 * @note   必须放在 while(1) 里反复调用
 */
void EMG_Process(void);

/**
 * @brief  查询是否正在采集
 */
uint8_t EMG_IsRunning(void);

/**
 * @brief  读取统计信息
 */
EMG_Stats_t EMG_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* __EMG_H__ */
