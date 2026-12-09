/**
  ******************************************************************************
  * @file    emg_filter.h
  * @brief   肌电信号数字滤波与特征提取流水线（适配 Fs = 1000 Hz）
  ******************************************************************************
  */

#ifndef __EMG_FILTER_H__
#define __EMG_FILTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define EMG_FILTER_FS_HZ     1000.0f  /* 采样率 1000 Hz（与 TIM2 一致） */
#define V_REF                3.3f     /* 硬件基准电压 3.3V */
#define ADC_MAX              65535.0f /* 16-bit ADC 满量程 */
#define V_OFFSET             1.65f    /* 硬件偏置电压 1.65V（仅作参考） */

#define K_ASSIST             15.0f    /* 外骨骼最大辅助力矩设定为 15 N·m */

/** 单点滤波流水线中间及最终结果 */
typedef struct
{
    float voltage_raw;    /* 原始 ADC 电压 (0 ~ 3.3V) */
    float voltage_hp;     /* Step1: 20Hz 高通去直流/运动伪迹后 (V) */
    float voltage_clean;  /* Step2: 50Hz 陷波 + 450Hz 低通净化后 (V) */
    float envelope;       /* Step3: 全波整流 + 5Hz 低通包络 (V) */
    float activation;     /* Step4: 归一化肌肉激活度 (0.0 ~ 1.0) */
} EMG_FilterOutput_t;

/** EtherCAT/CAN 报文发送结构体 */
typedef struct
{
    uint8_t motor_id;
    float   target_torque;
} MotorCmd_t;

void Init_Filter(void);
float Step1_ADC2Voltage(uint16_t adc_raw);
float Step1_PreProcess(uint16_t adc_raw);
float Step2_Purify(float voltage_hp);
float Step3_ExtractEnvelope(float voltage_clean);
float Step4_Normalize(float envelope);
MotorCmd_t Step5_GenerateCommand(float activation, uint8_t motor_id);

/**
 * @brief  对单个 ADC 采样点执行完整滤波流水线
 * @param  adc_raw 16-bit ADC 原始值
 * @param  out     输出各阶段结果（可为 NULL）
 */
void EMG_Filter_ProcessSample(uint16_t adc_raw, EMG_FilterOutput_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __EMG_FILTER_H__ */
