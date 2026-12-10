/**
  ******************************************************************************
  * @file    emg_filter.h
  * @brief   肌电信号数字滤波与特征提取流水线（适配 Fs = 1000 Hz）
  *
  * 流水线处理阶段：
  *   1. Step1_ADC2Voltage / Step1_PreProcess : ADC 转电压 + 20 Hz 高通去直流/伪迹
  *   2. Step2_Purify                         : 50 Hz 陷波 + 450 Hz 低通净化
  *   3. Step3_ExtractEnvelope                : 全波整流 + 5 Hz 低通提取包络
  *   4. Step4_Normalize                      : 休息底噪/MVC 归一化与死区限幅
  *   5. Step5_GenerateCommand                : 比例前馈映射为目标辅助力矩指令
  ******************************************************************************
  */

#ifndef __EMG_FILTER_H__
#define __EMG_FILTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============================== 硬件与标定参数宏 ============================ */

#define EMG_FILTER_FS_HZ     1000.0f    /* 采样率 1000 Hz（与 TIM2 触发频率一致） */
#define V_REF                3.3f       /* 硬件基准电压 3.3 V */
#define ADC_MAX              65535.0f   /* 16-bit ADC 满量程码值 */
#define V_OFFSET             1.65f      /* 模拟前端直流偏置电压 1.65 V */

#define K_ASSIST             15.0f      /* 外骨骼最大辅助力矩设定值 (N·m) */

/* ============================== 数据结构定义 ================================ */

/**
 * @brief  单点滤波流水线各阶段中间及最终输出结果结构体
 */
typedef struct
{
    float voltage_raw;    /* 原始 ADC 换算电压 (0.0 ~ 3.3 V) */
    float voltage_hp;     /* Step1：去偏置并经 20 Hz 高通去直流/运动伪迹后电压 (V) */
    float voltage_clean;  /* Step2：经 50 Hz 陷波 + 450 Hz 低通净化后电压 (V) */
    float envelope;       /* Step3：全波整流 + 5 Hz 低通提取的线性包络 (V) */
    float activation;     /* Step4：归一化肌肉激活度 (0.0 ~ 1.0) */
} EMG_FilterOutput_t;

/**
 * @brief  电机力矩控制指令结构体（用于向下层总线模块传递目标力矩）
 */
typedef struct
{
    uint8_t motor_id;       /* 目标电机节点 ID */
    float   target_torque;  /* 计算得到的目标辅助力矩 (N·m) */
} MotorCmd_t;

/* ============================== 标定全局变量声明 ============================ */

extern float EMG_REST;  /* 肌肉完全放松时的底噪包络参考值 (V) */
extern float EMG_MAX;   /* 最大自主收缩 (MVC) 时的包络峰值参考值 (V) */

/* ============================== 对外接口声明 ================================ */

/**
 * @brief  复位所有 IIR 二阶滤波器的历史延时状态（清零 x1/x2/y1/y2）
 */
void Init_Filter(void);

/**
 * @brief  将 16-bit ADC 原始采样码值换算为模拟输入电压
 * @param  adc_raw  16-bit ADC 原始采样值（0..65535）
 * @retval 对应电压值 (0.0 ~ V_REF V)
 */
float Step1_ADC2Voltage(uint16_t adc_raw);

/**
 * @brief  Step1 预处理：减去直流偏置 V_OFFSET 后通过 20 Hz 高通滤波器
 * @param  adc_raw  16-bit ADC 原始采样值
 * @retval 去直流与低频运动伪迹后的交流肌电电压 (V)
 */
float Step1_PreProcess(uint16_t adc_raw);

/**
 * @brief  Step2 信号净化：级联 50 Hz 工频陷波与 450 Hz 低通滤波器
 * @param  voltage_hp  Step1 输出的高通滤波电压 (V)
 * @retval 抑制工频与高频噪声后的净肌电信号 (V)
 */
float Step2_Purify(float voltage_hp);

/**
 * @brief  Step3 包络提取：对净化信号全波整流并通过 5 Hz 低通滤波器
 * @param  voltage_clean  Step2 输出的净化肌电电压 (V)
 * @retval 平滑后的肌电线性包络电压 (V)
 */
float Step3_ExtractEnvelope(float voltage_clean);

/**
 * @brief  Step4 激活度归一化：按 [EMG_REST, EMG_MAX] 映射到 [0.0, 1.0] 并做 5% 死区抑制
 * @param  envelope  Step3 输出的包络电压 (V)
 * @retval 归一化肌肉激活度 (0.0 ~ 1.0)
 */
float Step4_Normalize(float envelope);

/**
 * @brief  Step5 力矩指令生成：按比例增益 K_ASSIST 计算目标辅助力矩
 * @param  activation  归一化肌肉激活度 (0.0 ~ 1.0)
 * @param  motor_id    目标电机 CAN ID
 * @retval MotorCmd_t 包含电机 ID 与目标力矩的指令结构体
 */
MotorCmd_t Step5_GenerateCommand(float activation, uint8_t motor_id);

/**
 * @brief  对单个 ADC 采样点执行完整滤波流水线并输出各阶段结果
 * @param  adc_raw  16-bit ADC 原始值
 * @param  out      输出各阶段结果结构体指针（传 NULL 时仅推进内部滤波器状态）
 */
void EMG_Filter_ProcessSample(uint16_t adc_raw, EMG_FilterOutput_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __EMG_FILTER_H__ */
