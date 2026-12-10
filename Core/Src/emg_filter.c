/**
  ******************************************************************************
  * @file    emg_filter.c
  * @brief   肌电信号数字滤波与特征提取流水线实现（适配 Fs = 1000 Hz）
  ******************************************************************************
  */

#include "emg_filter.h"
#include <math.h>
#include <stddef.h>

/* ============================== 数据结构与滤波器实例 ======================== */

/**
 * @brief  通用二阶 IIR 滤波器结构体（直接 I 型，系数已按 a0 = 1 归一化）
 */
typedef struct
{
    float b0; /* 分子前馈系数 b0 (对应 x[n]) */
    float b1; /* 分子前馈系数 b1 (对应 x[n-1]) */
    float b2; /* 分子前馈系数 b2 (对应 x[n-2]) */
    float a1; /* 分母反馈系数 a1 (对应 y[n-1]) */
    float a2; /* 分母反馈系数 a2 (对应 y[n-2]) */
    float x1; /* 上一拍输入延时状态 x[n-1] */
    float x2; /* 上两拍输入延时状态 x[n-2] */
    float y1; /* 上一拍输出延时状态 y[n-1] */
    float y2; /* 上两拍输出延时状态 y[n-2] */
} Biquad_t;

/* 20 Hz 二阶 Butterworth 高通滤波器（Fs = 1000 Hz，滤除直流偏置与运动伪迹） */
static Biquad_t s_hpf_20Hz =
{
    .b0 =  0.914969144f,
    .b1 = -1.82993829f,
    .b2 =  0.914969144f,
    .a1 = -1.82269493f,
    .a2 =  0.837181651f,
    .x1 = 0.0f, .x2 = 0.0f, .y1 = 0.0f, .y2 = 0.0f
};

/* 50 Hz 二阶 IIR 陷波滤波器（Fs = 1000 Hz, Q = 35，抑制工频干扰） */
static Biquad_t s_notch_50Hz =
{
    .b0 =  0.995604874f,
    .b1 = -1.89375301f,
    .b2 =  0.995604874f,
    .a1 = -1.89375301f,
    .a2 =  0.991209748f,
    .x1 = 0.0f, .x2 = 0.0f, .y1 = 0.0f, .y2 = 0.0f
};

/* 450 Hz 二阶 Butterworth 低通滤波器（Fs = 1000 Hz，抑制高频噪声） */
static Biquad_t s_lpf_450Hz =
{
    .b0 = 0.800592403f,
    .b1 = 1.60118481f,
    .b2 = 0.800592403f,
    .a1 = 1.56101808f,
    .a2 = 0.641351538f,
    .x1 = 0.0f, .x2 = 0.0f, .y1 = 0.0f, .y2 = 0.0f
};

/* 5 Hz 二阶 Butterworth 低通滤波器（Fs = 1000 Hz，提取线性包络） */
static Biquad_t s_lpf_5Hz =
{
    .b0 =  0.000241359049f,
    .b1 =  0.000482718098f,
    .b2 =  0.000241359049f,
    .a1 = -1.95557824f,
    .a2 =  0.956543677f,
    .x1 = 0.0f, .x2 = 0.0f, .y1 = 0.0f, .y2 = 0.0f
};

/* ============================== 全局标定参数 ================================ */

float EMG_REST = 0.02f; /* 肌肉放松时的底噪包络参考值 (V)，可在调试阶段在线标定修改 */
float EMG_MAX  = 1.20f; /* 最大自主收缩 (MVC) 时的包络峰值 (V)，可在调试阶段在线标定修改 */

/* ============================== 内部辅助函数 ================================ */

/**
 * @brief  清零单个二阶 IIR 滤波器的历史输入/输出延时状态
 * @param  filter  目标滤波器实例指针
 */
static void Biquad_Reset(Biquad_t *filter)
{
    filter->x1 = 0.0f;
    filter->x2 = 0.0f;
    filter->y1 = 0.0f;
    filter->y2 = 0.0f;
}

/**
 * @brief  单步迭代计算二阶 IIR 滤波器输出（直接 I 型差分方程）
 * @param  filter  目标滤波器实例指针
 * @param  x_in    当前采样输入值 x[n]
 * @retval 当前滤波输出值 y[n]
 */
static float Biquad_Process(Biquad_t *filter, float x_in)
{
    float y_out = filter->b0 * x_in
                + filter->b1 * filter->x1
                + filter->b2 * filter->x2
                - filter->a1 * filter->y1
                - filter->a2 * filter->y2; /* 当前差分输出 y[n] */

    filter->x2 = filter->x1;
    filter->x1 = x_in;
    filter->y2 = filter->y1;
    filter->y1 = y_out;

    return y_out;
}

/* ============================== 对外接口实现 ================================ */

/**
 * @brief  复位整条肌电滤波流水线的所有滤波器延时状态
 */
void Init_Filter(void)
{
    Biquad_Reset(&s_hpf_20Hz);
    Biquad_Reset(&s_notch_50Hz);
    Biquad_Reset(&s_lpf_450Hz);
    Biquad_Reset(&s_lpf_5Hz);
}

/**
 * @brief  将 16-bit ADC 原始码值线性换算为电压 (V)
 * @param  adc_raw  16-bit ADC 采样值（0..65535）
 * @retval 模拟电压值 (0.0 ~ V_REF V)
 */
float Step1_ADC2Voltage(uint16_t adc_raw)
{
    return ((float)adc_raw / ADC_MAX) * V_REF;
}

/**
 * @brief  Step1 预处理：去除硬件偏置 V_OFFSET 后执行 20 Hz 高通滤波
 * @param  adc_raw  16-bit ADC 采样值
 * @retval 去除直流漂移与运动伪迹后的信号电压 (V)
 */
float Step1_PreProcess(uint16_t adc_raw)
{
    /* 转换为以 V_OFFSET 为中心的带符号电压，再经 20Hz 高通去直流 */
    float voltage_centered = Step1_ADC2Voltage(adc_raw) - V_OFFSET; /* 归零偏置后的输入电压 */
    return Biquad_Process(&s_hpf_20Hz, voltage_centered);
}

/**
 * @brief  Step2 净化：依次通过 50 Hz 陷波器与 450 Hz 低通滤波器
 * @param  voltage_hp  Step1 输出的高通信号 (V)
 * @retval 净化后的肌电有效频带信号 (V)
 */
float Step2_Purify(float voltage_hp)
{
    float voltage_notch = Biquad_Process(&s_notch_50Hz, voltage_hp); /* 50 Hz 陷波中间输出 */
    return Biquad_Process(&s_lpf_450Hz, voltage_notch);
}

/**
 * @brief  Step3 提取包络：绝对值全波整流后经 5 Hz 低通平滑
 * @param  voltage_clean  Step2 输出的净化信号 (V)
 * @retval 肌电信号线性包络 (V)
 */
float Step3_ExtractEnvelope(float voltage_clean)
{
    float voltage_rectified = fabsf(voltage_clean); /* 全波整流后的非负幅值 */
    return Biquad_Process(&s_lpf_5Hz, voltage_rectified);
}

/**
 * @brief  Step4 归一化：将包络幅值映射为 0.0~1.0 激活度并施加 5% 死区和饱和限幅
 * @param  envelope  Step3 输出的包络电压 (V)
 * @retval 归一化肌肉激活度 (0.0 ~ 1.0)
 */
float Step4_Normalize(float envelope)
{
    float denom = EMG_MAX - EMG_REST; /* 有效包络动态范围分母 */
    float activation;                 /* 归一化激活度结果 */

    if (denom <= 1e-6f)
    {
        return 0.0f;
    }

    activation = (envelope - EMG_REST) / denom;

    /* 死区与限幅保护：低于 5% 归零防止静态抖动 */
    if (activation < 0.05f)
    {
        activation = 0.0f;
    }
    else if (activation > 1.0f)
    {
        activation = 1.0f;
    }

    return activation;
}

/**
 * @brief  Step5 指令生成：根据激活度与比例增益 K_ASSIST 生成目标力矩指令
 * @param  activation  归一化肌肉激活度 (0.0 ~ 1.0)
 * @param  motor_id    目标电机 CAN ID
 * @retval MotorCmd_t 电机控制指令结构体
 */
MotorCmd_t Step5_GenerateCommand(float activation, uint8_t motor_id)
{
    MotorCmd_t cmd; /* 待返回的目标力矩指令 */
    cmd.motor_id      = motor_id;
    cmd.target_torque = activation * K_ASSIST;
    return cmd;
}

/**
 * @brief  单采样点完整滤波流水线（依次执行 Step1~Step4 并按需填充输出结构体）
 * @param  adc_raw  16-bit ADC 原始值
 * @param  out      输出结果指针（允许为 NULL）
 */
void EMG_Filter_ProcessSample(uint16_t adc_raw, EMG_FilterOutput_t *out)
{
    float voltage_raw   = Step1_ADC2Voltage(adc_raw);                        /* 原始换算电压 (V) */
    float voltage_hp    = Biquad_Process(&s_hpf_20Hz, voltage_raw - V_OFFSET); /* 20 Hz 高通输出 (V) */
    float voltage_clean = Step2_Purify(voltage_hp);                          /* 净化后信号 (V) */
    float envelope      = Step3_ExtractEnvelope(voltage_clean);              /* 5 Hz 包络输出 (V) */
    float activation    = Step4_Normalize(envelope);                         /* 归一化激活度 (0~1) */

    if (out != NULL)
    {
        out->voltage_raw   = voltage_raw;
        out->voltage_hp    = voltage_hp;
        out->voltage_clean = voltage_clean;
        out->envelope      = envelope;
        out->activation    = activation;
    }
}
