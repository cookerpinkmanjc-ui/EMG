/**
  ******************************************************************************
  * @file    emg_filter.c
  * @brief   肌电信号数字滤波与特征提取流水线（适配 Fs = 1000 Hz）
  ******************************************************************************
  */

#include "emg_filter.h"
#include <math.h>
#include <stddef.h>

/* 通用二阶 IIR 滤波器结构体（直接 I 型） */
typedef struct
{
    float b0, b1, b2; /* 分子系数（前馈） */
    float a1, a2;     /* 分母系数（反馈，已按 a0 = 1 归一化） */
    float x1, x2;     /* 输入延时状态 x[n-1], x[n-2] */
    float y1, y2;     /* 输出延时状态 y[n-1], y[n-2] */
} Biquad_t;

/* 20 Hz 二阶 Butterworth 高通滤波器（Fs = 1000 Hz，去直流与运动伪迹） */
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

/* 归一化标定参数（可根据实际传感器底噪与 MVC 标定值调整） */
float EMG_REST = 0.02f; /* 放松时底噪包络值 (V) */
float EMG_MAX  = 1.20f; /* 最大自主收缩包络值 (V) */

static void Biquad_Reset(Biquad_t *filter)
{
    filter->x1 = 0.0f;
    filter->x2 = 0.0f;
    filter->y1 = 0.0f;
    filter->y2 = 0.0f;
}

static float Biquad_Process(Biquad_t *filter, float x_in)
{
    float y_out = filter->b0 * x_in
                + filter->b1 * filter->x1
                + filter->b2 * filter->x2
                - filter->a1 * filter->y1
                - filter->a2 * filter->y2;

    filter->x2 = filter->x1;
    filter->x1 = x_in;
    filter->y2 = filter->y1;
    filter->y1 = y_out;

    return y_out;
}

void Init_Filter(void)
{
    Biquad_Reset(&s_hpf_20Hz);
    Biquad_Reset(&s_notch_50Hz);
    Biquad_Reset(&s_lpf_450Hz);
    Biquad_Reset(&s_lpf_5Hz);
}

float Step1_ADC2Voltage(uint16_t adc_raw)
{
    return ((float)adc_raw / ADC_MAX) * V_REF;
}

float Step1_PreProcess(uint16_t adc_raw)
{
    /* 转换为以 V_OFFSET 为中心的带符号电压，再经 20Hz 高通去直流 */
    float voltage_centered = Step1_ADC2Voltage(adc_raw) - V_OFFSET;
    return Biquad_Process(&s_hpf_20Hz, voltage_centered);
}

float Step2_Purify(float voltage_hp)
{
    float voltage_notch = Biquad_Process(&s_notch_50Hz, voltage_hp);
    return Biquad_Process(&s_lpf_450Hz, voltage_notch);
}

float Step3_ExtractEnvelope(float voltage_clean)
{
    float voltage_rectified = fabsf(voltage_clean);
    return Biquad_Process(&s_lpf_5Hz, voltage_rectified);
}

float Step4_Normalize(float envelope)
{
    float denom = EMG_MAX - EMG_REST;
    float activation;

    if (denom <= 1e-6f)
    {
        return 0.0f;
    }

    activation = (envelope - EMG_REST) / denom;

    /* 死区与限幅保护 */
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

MotorCmd_t Step5_GenerateCommand(float activation, uint8_t motor_id)
{
    MotorCmd_t cmd;
    cmd.motor_id = motor_id;
    cmd.target_torque = activation * K_ASSIST;
    return cmd;
}

void EMG_Filter_ProcessSample(uint16_t adc_raw, EMG_FilterOutput_t *out)
{
    float voltage_raw   = Step1_ADC2Voltage(adc_raw);
    float voltage_hp    = Biquad_Process(&s_hpf_20Hz, voltage_raw - V_OFFSET);
    float voltage_clean = Step2_Purify(voltage_hp);
    float envelope      = Step3_ExtractEnvelope(voltage_clean);
    float activation    = Step4_Normalize(envelope);

    if (out != NULL)
    {
        out->voltage_raw   = voltage_raw;
        out->voltage_hp    = voltage_hp;
        out->voltage_clean = voltage_clean;
        out->envelope      = envelope;
        out->activation    = activation;
    }
}
