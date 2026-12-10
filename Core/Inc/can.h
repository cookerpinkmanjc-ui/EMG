/**
  ******************************************************************************
  * @file    can.h
  * @brief   脉塔智能 RMD-X 系列伺服电机 FDCAN 通信与协议编解码接口（V4.4）
  *
  * 总线参数与报文约定：
  *   - 协议类型：经典 CAN 2.0，标准帧（11-bit ID），数据帧，DLC = 8 字节
  *   - 波特率  ：1 Mbps（由 fdcan.c 按 80 MHz 时钟配置）
  *   - 发送 ID ：0x140 + motor_id（motor_id = 1..32）
  *   - 回复 ID ：0x240 + motor_id（当前滤波器仅放行 0x241 与 0x242）
  ******************************************************************************
  */

#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "fdcan.h"
#include <stdint.h>

/* ============================== 关节与指令宏定义 ============================ */

#define RMD_JOINT_COUNT         2u      /* 受控关节总数（肩部 + 肘部） */
#define RMD_SHOULDER_ID         1u      /* 肩部电机 CAN ID -> TX: 0x141, RX: 0x241 */
#define RMD_ELBOW_ID            2u      /* 肘部电机 CAN ID -> TX: 0x142, RX: 0x242 */

#define RMD_CMD_BRAKE_RELEASE   0x77u   /* 系统抱闸释放指令（松开机械抱闸） */
#define RMD_CMD_BRAKE_LOCK      0x78u   /* 系统抱闸锁死指令（闭合机械抱闸） */
#define RMD_CMD_MOTOR_SHUTDOWN  0x80u   /* 电机关闭指令（关闭输出并清除闭环状态） */
#define RMD_CMD_MOTOR_STOP      0x81u   /* 电机停止指令（保持当前闭环并停止运动） */
#define RMD_CMD_READ_MULTI_ANG  0x92u   /* 读取多圈绝对角度指令 */
#define RMD_CMD_READ_STATUS2    0x9Cu   /* 读取电机状态 2（温度/电流/转速/角度） */
#define RMD_CMD_TORQUE_CLOSED   0xA1u   /* 转矩电流闭环控制指令 */
#define RMD_CMD_SPEED_CLOSED    0xA2u   /* 速度闭环控制指令 */
#define RMD_CMD_ABS_POS_CLOSED  0xA4u   /* 绝对位置闭环控制指令 */

/* ============================== 数据结构定义 ================================ */

/**
 * @brief  单个 RMD 关节电机状态与解码结果结构体
 */
typedef struct
{
    uint8_t  motor_id;          /* 电机 CAN ID（1..32） */
    uint8_t  last_cmd;          /* 最近一次收到的回复帧命令字节 DATA[0] */
    uint8_t  raw_data[8];       /* 最近一次收到的完整 8 字节 CAN 原始载荷 */
    int8_t   temp_c;            /* 电机温度原始值 (℃, 1℃/LSB) */
    int16_t  current_raw;       /* 转矩电流原始值 (0.01 A/LSB) */
    int16_t  speed_dps_raw;     /* 输出轴转速原始值 (1 dps/LSB) */
    int16_t  status2_angle_raw; /* 状态 2 / 控制回复输出轴角度原始值 (1 deg/LSB) */
    int32_t  angle_raw;         /* 多圈角度原始值 (0x92 回复 DATA[4..7], 0.01 deg/LSB) */
    float    current_a;         /* 解码后的转矩电流 (A) */
    float    speed_dps;         /* 解码后的输出轴转速 (deg/s) */
    float    speed_rad_s;       /* 解码后的输出轴角速度 (rad/s) */
    float    angle_deg;         /* 解码后的多圈绝对角度 (deg) */
    float    angle_rad;         /* 解码后的多圈绝对角度 (rad) */
    float    status2_angle_deg; /* 解码后的状态 2 / 控制回复输出轴角度 (deg) */
    uint32_t rx_count;          /* 该关节累计收到的有效回复帧计数 */
    uint32_t last_rx_tick;      /* 最近一次收到回复帧的系统时间戳 (ms) */
} rmd_joint_demo_t;

/**
 * @brief  CAN 总线收发与异常统计结构体
 */
typedef struct
{
    uint32_t tx_ok_count;        /* 成功写入 Tx FIFO 的发送帧计数 */
    uint32_t tx_busy_count;      /* Tx FIFO 满导致返回 HAL_BUSY 的次数 */
    uint32_t tx_err_count;       /* 发送参数非法或 HAL 发送失败次数 */
    uint32_t rx_fifo_lost_count; /* Rx FIFO0 硬件溢出丢帧次数 */
    uint32_t bus_off_count;      /* 触发 CAN Bus-Off 中断次数 */
    uint32_t bus_recover_count;  /* 主循环执行 Bus-Off 恢复重启次数 */
} rmd_can_stats_t;

/* ============================== 全局变量声明 ================================ */

extern rmd_joint_demo_t g_rmd_joints[RMD_JOINT_COUNT]; /* 双关节电机状态数组（[0]=肩部, [1]=肘部） */
extern rmd_can_stats_t  g_rmd_can_stats;               /* CAN 收发与总线状态统计信息 */

/* ============================== 对外接口声明 ================================ */

/**
 * @brief  初始化 RMD CAN 通信模块（配置滤波器、使能中断并启动 FDCAN）
 * @param  hfdcan  指向已完成基础初始化的 FDCAN 句柄（如 &hfdcan1）
 * @retval HAL_OK 成功，HAL_ERROR 参数或 HAL 配置失败
 */
HAL_StatusTypeDef RMD_Demo_Init(FDCAN_HandleTypeDef *hfdcan);

/**
 * @brief  向指定电机发送一帧标准 8 字节 CAN 数据帧
 * @param  motor_id  目标电机 ID（1..32）
 * @param  data      待发送的 8 字节数据缓冲区
 * @retval HAL_OK 入队成功，HAL_BUSY 发送 FIFO 满，HAL_ERROR 参数错误或外设异常
 */
HAL_StatusTypeDef RMD_Demo_SendFrame(uint8_t motor_id, const uint8_t data[8]);

/**
 * @brief  向指定电机发送单字节无载荷指令（其余 7 字节填 0）
 * @param  motor_id  目标电机 ID（1..32）
 * @param  cmd       协议命令字（如 RMD_CMD_READ_MULTI_ANG）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendReadCmd(uint8_t motor_id, uint8_t cmd);

/**
 * @brief  发送转矩电流闭环控制指令（0xA1）
 * @param  motor_id   目标电机 ID（1..32）
 * @param  current_a  目标转矩电流 (A)，内部按 0.01 A/LSB 编码并限幅
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendTorqueCurrent(uint8_t motor_id, float current_a);

/**
 * @brief  发送速度闭环控制指令（0xA2）
 * @param  motor_id        目标电机 ID（1..32）
 * @param  speed_dps       目标输出轴转速 (deg/s)，内部按 0.01 dps/LSB 编码
 * @param  max_torque_pct  最大转矩限制（1% 额定电流/LSB，0 表示不开启限力）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendSpeedClosed(uint8_t motor_id, float speed_dps, uint8_t max_torque_pct);

/**
 * @brief  发送绝对位置闭环控制指令（0xA4）
 * @param  motor_id       目标电机 ID（1..32）
 * @param  angle_deg      目标多圈绝对角度 (deg)，内部按 0.01 deg/LSB 编码
 * @param  max_speed_dps  最大输出轴转速限制 (deg/s, 1 dps/LSB)
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendAbsPosition(uint8_t motor_id, float angle_deg, uint16_t max_speed_dps);

/**
 * @brief  发送电机关闭指令（0x80，清除运行状态与输出）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendMotorShutdown(uint8_t motor_id);

/**
 * @brief  发送电机停止指令（0x81，停转并保持当前闭环模式）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendMotorStop(uint8_t motor_id);

/**
 * @brief  发送系统抱闸释放指令（0x77，运行转矩模式前需先释放抱闸）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendBrakeRelease(uint8_t motor_id);

/**
 * @brief  发送系统抱闸锁死指令（0x78）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendBrakeLock(uint8_t motor_id);

/**
 * @brief  主循环 10 ms 周期轮询（检查 Bus-Off 恢复并轮流读取双关节角度与状态 2）
 * @param  now_ms  当前系统毫秒时间戳（通常传入 HAL_GetTick()）
 */
void RMD_Demo_Poll_10ms(uint32_t now_ms);

/**
 * @brief  线程/中断安全地获取指定关节状态快照（短暂关中断防 64/32 位读撕裂）
 * @param  index  关节索引（0 = 肩部, 1 = 肘部）
 * @param  out    输出关节状态拷贝结构体指针
 * @retval HAL_OK 成功，HAL_ERROR 索引越界或指针为空
 */
HAL_StatusTypeDef RMD_Demo_GetJointSnapshot(uint8_t index, rmd_joint_demo_t *out);

/**
 * @brief  判断指定关节在规定超时时间内是否在线
 * @param  index       关节索引（0..RMD_JOINT_COUNT-1）
 * @param  now_ms      当前系统时间戳 (ms)
 * @param  timeout_ms  允许的最大未通信超时阈值 (ms)
 * @retval 1 在线，0 未收到帧或已超时离线
 */
uint8_t RMD_Demo_IsJointOnline(uint8_t index, uint32_t now_ms, uint32_t timeout_ms);

/**
 * @brief  线程/中断安全地读取 CAN 收发统计信息快照
 * @param  out  输出统计结构体指针
 */
void RMD_Demo_GetStats(rmd_can_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */
