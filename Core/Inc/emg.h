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
  * VOFA+ JustFloat 协议（小端，4 通道）
  *   每个采样点占 20 字节：
  *     [0..3]   float  ch0   原始 ADC 电压 (0.0 ~ 3.3 V)
  *     [4..7]   float  ch1   带通+陷波净化后电压 (V)
  *     [8..11]  float  ch2   线性包络电压 (V)
  *     [12..15] float  ch3   归一化肌肉激活度 (0.0 ~ 1.0)
  *     [16..19] uint8  tail  固定帧尾 {0x00, 0x00, 0x80, 0x7F}
  *
  *   每次半缓冲就绪（128 点）连续打包 128 个 JustFloat 点（共 2560 字节）发送。
  *   1 kHz 采样时，460800 波特率发送耗时约 55.6 ms（占约 43.4% 带宽 < 128 ms）。
  * ---------------------------------------------------------------------------
  ******************************************************************************
  */

#ifndef __EMG_H__
#define __EMG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ============================== 采样与帧格式宏 ============================== */

#define EMG_FRAME_POINTS            128U    /* 每帧采样点数：1 kHz 下 128 点 = 128 ms/帧 */
#define EMG_ADC_BUF_LEN             (EMG_FRAME_POINTS * 2U) /* ADC 双缓冲总长度（前半 + 后半） */
#define EMG_VREF_VOLTS              3.3f    /* ADC 参考电压 (V)，用于 16-bit 原始值转电压 */
#define EMG_JUSTFLOAT_CHANNELS      4U      /* JustFloat 通道数：raw, clean, envelope, activation */
#define EMG_JUSTFLOAT_POINT_BYTES   (EMG_JUSTFLOAT_CHANNELS * 4U + 4U) /* 单点字节数：4 路 float + 4 字节帧尾 */
#define EMG_FRAME_BYTES             (EMG_FRAME_POINTS * EMG_JUSTFLOAT_POINT_BYTES) /* 单帧总字节数 (2560 字节) */

/**
 * @brief 发送方式选择
 *   0 = 阻塞发送（HAL_UART_Transmit），会阻塞主循环约 55.6 ms（@460800）
 *   1 = DMA 发送（HAL_UART_Transmit_DMA），不阻塞主循环 CAN 轮询
 *
 * 注意：使用 1 时需在 CubeMX 开启 USART1 global interrupt（当前已使能）。
 */
#define EMG_USE_DMA_TX              1

/* ============================== 数据结构定义 ================================ */

/**
 * @brief  肌电采集与串口上传运行统计结构体
 */
typedef struct
{
    uint32_t frame_count;       /* 已成功触发发送的数据帧总数 */
    uint32_t drop_count;        /* 因上一半缓冲未取走而覆盖丢弃的帧数 */
    uint32_t uart_error_count;  /* 串口发送调用返回错误的累计次数 */
} EMG_Stats_t;

/* ============================== 对外接口声明 ================================ */

/**
 * @brief  初始化肌电采集模块（清空缓冲区与内部状态，重置滤波器，不启动采集）
 */
void EMG_Init(void);

/**
 * @brief  启动肌电采集（ADC 校准 -> 启动 ADC DMA 双缓冲 -> 启动 TIM2 触发）
 * @retval HAL_OK 启动成功，HAL_ERROR 校准或外设启动失败
 */
HAL_StatusTypeDef EMG_Start(void);

/**
 * @brief  停止肌电采集（先停 TIM2 触发，再停 ADC DMA）
 */
void EMG_Stop(void);

/**
 * @brief  主循环轮询处理：检测就绪的半缓冲并滤波打包后通过串口发送
 * @note   必须放在 main() 的 while(1) 中高频调用
 */
void EMG_Process(void);

/**
 * @brief  查询当前是否处于肌电采集运行状态
 * @retval 1 正在采集，0 已停止
 */
uint8_t EMG_IsRunning(void);

/**
 * @brief  获取肌电采集与发送统计信息快照
 * @retval EMG_Stats_t 统计结构体副本
 */
EMG_Stats_t EMG_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* __EMG_H__ */
