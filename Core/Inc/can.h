#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "fdcan.h"
#include <stdint.h>

#define RMD_JOINT_COUNT         2u
#define RMD_SHOULDER_ID         1u      /* 肩部电机 ID -> TX: 0x141, RX: 0x241 */
#define RMD_ELBOW_ID            2u      /* 肘部电机 ID -> TX: 0x142, RX: 0x242 */

#define RMD_CMD_BRAKE_RELEASE   0x77u   /* 系统抱闸释放指令 */
#define RMD_CMD_BRAKE_LOCK      0x78u   /* 系统抱闸锁死指令 */
#define RMD_CMD_MOTOR_SHUTDOWN  0x80u   /* 电机关闭指令（清除运行状态） */
#define RMD_CMD_MOTOR_STOP      0x81u   /* 电机停止指令（保持闭环并停转） */
#define RMD_CMD_READ_MULTI_ANG  0x92u   /* 读多圈角度指令 */
#define RMD_CMD_READ_STATUS2    0x9Cu   /* 读状态 2 指令 */
#define RMD_CMD_TORQUE_CLOSED   0xA1u   /* 转矩闭环控制指令 */
#define RMD_CMD_SPEED_CLOSED    0xA2u   /* 速度闭环控制指令 */
#define RMD_CMD_ABS_POS_CLOSED  0xA4u   /* 绝对位置闭环控制指令 */

typedef struct
{
    uint8_t  motor_id;
    uint8_t  last_cmd;
    uint8_t  raw_data[8];
    int8_t   temp_c;            /* 温度 (℃, 1℃/LSB) */
    int16_t  current_raw;       /* 转矩电流原始值 (0.01 A/LSB) */
    int16_t  speed_dps_raw;     /* 输出轴转速原始值 (1 dps/LSB) */
    int16_t  status2_angle_raw; /* 状态2/控制回复输出轴角度原始值 (1 deg/LSB) */
    int32_t  angle_raw;         /* 多圈角度原始值 (0x92 回复 DATA[4..7], 0.01 deg/LSB) */
    float    current_a;         /* 转矩电流 (A) */
    float    speed_dps;         /* 输出轴转速 (deg/s) */
    float    speed_rad_s;       /* 输出轴角速度 (rad/s) */
    float    angle_deg;         /* 多圈绝对角度 (deg) */
    float    angle_rad;         /* 多圈绝对角度 (rad) */
    float    status2_angle_deg; /* 状态2/控制回复输出轴角度 (deg) */
    uint32_t rx_count;          /* 累计收到回复帧计数 */
    uint32_t last_rx_tick;      /* 最近一次收帧时间戳 (ms) */
} rmd_joint_demo_t;

typedef struct
{
    uint32_t tx_ok_count;       /* 成功入队发送计数 */
    uint32_t tx_busy_count;     /* Tx FIFO 满返回忙碌次数 */
    uint32_t tx_err_count;      /* 发送调用返回错误次数 */
    uint32_t rx_fifo_lost_count;/* Rx FIFO0 溢出丢帧次数 */
    uint32_t bus_off_count;     /* 触发 Bus-Off 次数 */
    uint32_t bus_recover_count; /* Bus-Off 自动恢复尝试次数 */
} rmd_can_stats_t;

extern rmd_joint_demo_t g_rmd_joints[RMD_JOINT_COUNT];
extern rmd_can_stats_t  g_rmd_can_stats;

HAL_StatusTypeDef RMD_Demo_Init(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef RMD_Demo_SendFrame(uint8_t motor_id, const uint8_t data[8]);
HAL_StatusTypeDef RMD_Demo_SendReadCmd(uint8_t motor_id, uint8_t cmd);
HAL_StatusTypeDef RMD_Demo_SendTorqueCurrent(uint8_t motor_id, float current_a);
HAL_StatusTypeDef RMD_Demo_SendSpeedClosed(uint8_t motor_id, float speed_dps, uint8_t max_torque_pct);
HAL_StatusTypeDef RMD_Demo_SendAbsPosition(uint8_t motor_id, float angle_deg, uint16_t max_speed_dps);
HAL_StatusTypeDef RMD_Demo_SendMotorShutdown(uint8_t motor_id);
HAL_StatusTypeDef RMD_Demo_SendMotorStop(uint8_t motor_id);
HAL_StatusTypeDef RMD_Demo_SendBrakeRelease(uint8_t motor_id);
HAL_StatusTypeDef RMD_Demo_SendBrakeLock(uint8_t motor_id);
void RMD_Demo_Poll_10ms(uint32_t now_ms);
HAL_StatusTypeDef RMD_Demo_GetJointSnapshot(uint8_t index, rmd_joint_demo_t *out);
uint8_t RMD_Demo_IsJointOnline(uint8_t index, uint32_t now_ms, uint32_t timeout_ms);
void RMD_Demo_GetStats(rmd_can_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */
