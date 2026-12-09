/**
  ******************************************************************************
  * @file    read_parm.h        （原 reda_parm.h，拼写已修正；旧名保留兼容壳）
  * @brief   脉塔智能 RMD-X 系列伺服驱动器 —— CAN 状态读取层（协议 V4.4 / 驱动 V3）
  *
  * 总线约定（V4.4 §1.1.2 原文核对）：
  *   - 经典 CAN 2.0，1 Mbps，标准帧(11bit)，数据帧，DLC = 8
  *   - 主机 -> 单电机：0x140 + ID  (ID = 1..32)
  *   - 电机 -> 主机：0x240 + ID
  *
  * 回帧字节定义（逐字节对照 V4.4，勿凭记忆修改）：
  *
  *   0x92 多圈角度（§2.11.3）
  *     [0]=0x92  [1..3]=0  [4..7]=int32 小端，单位 0.01°/LSB，输出轴多圈绝对角
  *
  *   0x9C 状态2（§2.14.3）
  *     [0]=0x9C  [1]=int8 温度 1℃  [2..3]=int16 iq 0.01A
  *     [4..5]=int16 转速 1dps/LSB（注意：不是 0.01dps）  [6..7]=int16 角度 1°/LSB
  *
  *   0x9A 状态1（§2.13.3）
  *     [0]=0x9A  [1]=int8 温度  [2]=MOS 温度  [3]=抱闸(1=释放)
  *     [4..5]=uint16 电压 0.1V  [6..7]=uint16 errorState
  *
  * 分层原则：
  *   ISR 域：FIFO0 中断里只做 ID/DLC 校验 + 字节拼装（纯整数），写入 rmd_raw_t；
  *   控制域：rmd_can_update() 在控制环上下文转工程单位（浮点只在这里出现），
  *           并做超时 / 错误 / 0x92-0x9C 角度互校。
  ******************************************************************************
  */

#ifndef READ_PARM_H
#define READ_PARM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* ==========================================================================
 * 1. 协议常量（已对照 V4.4 手册逐项核对）
 * ========================================================================== */

#define RMD_CAN_TX_ID_BASE      0x140u   /* 发送基址 */
#define RMD_CAN_RX_ID_BASE      0x240u   /* 回复基址 */
#define RMD_CAN_ID_MAX          32u      /* 协议允许的 ID 上限 */

/* 硬件滤波器掩码：只比较 bit10..bit4，放行 0x240..0x24F（即 ID 0..15）。
 * 若电机 ID > 15，把掩码改为 0x780u（放行 0x240..0x27F）并同步改下面的上限。 */
#define RMD_CAN_FILTER_MASK     0x7F0u
#define RMD_CAN_ID_FILTER_MAX   15u      /* 与上面掩码严格对应，越界 ID 收不到回帧 */

/* 常用命令字 */
#define RMD_CMD_READ_PID        0x30u
#define RMD_CMD_READ_ACCEL      0x42u
#define RMD_CMD_READ_ANGLE      0x92u   /* 读多圈角度          */
#define RMD_CMD_READ_STATUS1    0x9Au   /* 温度/电压/错误/抱闸 */
#define RMD_CMD_READ_STATUS2    0x9Cu   /* 温度/电流/转速/角度 */
#define RMD_CMD_READ_STATUS3    0x9Du   /* 三相电流            */

/* 兼容本工程原有写法（原文件仅有这一行定义，保留不删） */
#define READ_PID                0x30u

/* ==========================================================================
 * 2. 单位换算（V4.4 §2.11.3 / §2.13.3 / §2.14.3）
 * ========================================================================== */
#define RMD_ANGLE_LSB_DEG       0.01f
#define RMD_SPEED_LSB_DPS       1.0f
#define RMD_CURRENT_LSB_A       0.01f
#define RMD_VOLTAGE_LSB_V       0.1f
#define RMD_TEMP_LSB_C          1.0f
#define RMD_DEG2RAD             0.01745329252f

/* ==========================================================================
 * 3. errorState 位定义（V4.4 §2.13.3 表 1）
 *    手册未定义：0x0001 / 0x0020 / 0x0200 / 0x0400 / 0x8000
 *    —— 属保留位，禁止臆造含义；本层只整体上报 MOTOR_ERROR，不解释具体位。
 * ========================================================================== */
#define RMD_ERR_STALL           0x0002u  /* 堵转（不可自恢复）       */
#define RMD_ERR_UNDER_VOLTAGE   0x0004u  /* 母线欠压（可自恢复）     */
#define RMD_ERR_OVER_VOLTAGE    0x0008u  /* 母线过压（可自恢复）     */
#define RMD_ERR_OVER_CURRENT    0x0010u  /* 相电流过流（不可自恢复） */
#define RMD_ERR_POWER_LIMIT     0x0040u  /* 功率超限                 */
#define RMD_ERR_CALIB_WRITE     0x0080u  /* 标定参数写入错误         */
#define RMD_ERR_OVER_SPEED      0x0100u  /* 超速（可自恢复）         */
#define RMD_ERR_COMP_OVERTEMP   0x0800u  /* 元器件(MOS)过温          */
#define RMD_ERR_MOTOR_OVERTEMP  0x1000u  /* 电机定子过温             */
#define RMD_ERR_ENCODER_CALIB   0x2000u  /* 编码器校准错误           */
#define RMD_ERR_ENCODER_DATA    0x4000u  /* 编码器数据错误           */

/* 不可自恢复：出现后必须停机、断使能、人工排查 */
#define RMD_ERR_FATAL_MASK      (RMD_ERR_STALL | RMD_ERR_OVER_CURRENT | \
                                 RMD_ERR_ENCODER_CALIB | RMD_ERR_ENCODER_DATA)

/* ==========================================================================
 * 4. 关节索引
 * ========================================================================== */
typedef enum {
    RMD_JOINT_SHOULDER = 0,   /* RMD-X8-P20-120，CAN ID = 1 */
    RMD_JOINT_ELBOW    = 1,   /* RMD-X6-P20-60 ，CAN ID = 2 */
    RMD_JOINT_COUNT    = 2
} rmd_joint_t;

/* ==========================================================================
 * 5. 关节配置（方向 / 零点 / 超时 / 保护阈值 / 速度滤波）
 * ========================================================================== */
typedef struct {
    uint8_t  can_id;             /* 驱动器 CAN ID：1..15（受硬件滤波器限制）*/
    uint8_t  enabled;            /* 0 = 不轮询该关节（但回帧仍会解析）     */
    float    dir;                /* 关节正方向系数：+1.0f / -1.0f          */
    float    zero_offset_deg;    /* 零点偏置（电机原始坐标系，单位 °）      */
    float    kt_nm_per_a;        /* 转矩常数 N·m/A；未知填 0 → 转矩输出 0   */
    uint16_t timeout_ms;         /* 链路超时：超过即 online = 0            */
    uint16_t speed_lpf_tau_ms;   /* 速度一阶低通时间常数；0 = 直通          */
    float    temp_warn_c;        /* 温度预警阈值                           */
    float    temp_fault_c;       /* 温度停机阈值                           */
} rmd_joint_cfg_t;

/* ==========================================================================
 * 6. 故障汇总位（本层产生，供控制环决定"降助力/断使能"）
 * ========================================================================== */
#define RMD_FAULT_OFFLINE        0x0001u  /* 从未收到过回帧            */
#define RMD_FAULT_STALE          0x0002u  /* 曾在线，现超过 timeout_ms */
#define RMD_FAULT_MOTOR_ERROR    0x0004u  /* errorState != 0           */
#define RMD_FAULT_TEMP_WARN      0x0008u  /* 温度预警                  */
#define RMD_FAULT_TEMP_FAULT     0x0010u  /* 温度超限                  */
#define RMD_FAULT_ANGLE_MISMATCH 0x0020u  /* 0x92 与 0x9C 角度互校失败 */

/* 新鲜度标志：在各自的"新鲜窗口"内收到过该类回帧
 *   窗口 = 4 × 该类查询周期（见 read_parm.c 顶部），可容忍连续丢 3 帧 */
#define RMD_FRESH_ANGLE          0x01u
#define RMD_FRESH_SPEED          0x02u
#define RMD_FRESH_HEALTH         0x04u    /* 专指 0x9A（温度/电压/errorState）*/

/* ==========================================================================
 * 7. 统一状态结构（控制环 / 屏幕 / 存储 都读这一份）
 * ========================================================================== */
typedef struct {
    /* --- 身份与在线 --- */
    uint8_t  can_id;
    uint8_t  online;             /* 1 = timeout_ms 内收到过任意有效回帧 */
    uint8_t  fresh_mask;         /* RMD_FRESH_xxx 组合                  */
    uint8_t  brake_released;     /* 0x9A DATA[3]：1 = 抱闸释放          */

    /* --- 原始量（保留，便于标定与排故） --- */
    int32_t  angle_raw;          /* 0.01 °，未加方向/零点               */

    /* --- 工程单位 --- */
    float    angle_deg;          /* 已含 dir 与 zero_offset             */
    float    angle_raw_deg;      /* 未含 dir / zero_offset              */
    float    speed_dps;          /* 已含 dir，原始值                     */
    float    speed_dps_filt;     /* 一阶低通后的转速（tau=0 时等于原值） */
    float    speed_rad_s;        /* 原始角速度，rad/s                    */
    float    speed_rad_s_filt;   /* 滤波后角速度，rad/s（导纳阻尼项用它）*/
    float    current_a;          /* 转矩电流 iq，A                       */
    float    torque_nm;          /* = current_a * kt_nm_per_a            */
    float    temp_c;             /* ℃                                   */
    float    voltage_v;          /* 母线电压，V                          */

    /* --- 故障 --- */
    uint16_t error_state;        /* 驱动器原始 errorState                */
    uint16_t fault_flags;        /* RMD_FAULT_xxx 组合                   */

    /* --- 诊断 --- */
    uint32_t age_ms;             /* 距最后一次有效回帧；从未收到 = 0xFFFFFFFF */
    uint32_t rx_frames;          /* 该关节累计有效回帧数                 */
} rmd_joint_state_t;

/* 收发统计（联调/屏幕自检页；tx_* 由主循环写，rx_* 由中断写） */
typedef struct {
    uint32_t tx_frames;
    uint32_t tx_fail;
    uint32_t tx_busy;
    uint32_t rx_frames;
    uint32_t rx_bad_id;
    uint32_t rx_bad_dlc;
    uint32_t rx_bad_type;
    uint32_t rx_unknown_cmd;
    uint32_t busoff_count;
    uint32_t snapshot_retry;
    uint32_t last_check_ms;
} rmd_diag_t;

/* ==========================================================================
 * 8. 对外 API
 * ========================================================================== */

/* 初始化：配滤波器 → Start → 使能 FIFO0 中断 → 装载调度表。
 * 要求 hfdcan 已在 CubeMX/HAL 中按"经典帧 + 1 Mbps + 标准帧"完成 Init。 */
HAL_StatusTypeDef rmd_can_init(FDCAN_HandleTypeDef *hfdcan);

/* 修改单个关节配置（运行期可改 dir / zero / 阈值 / 滤波；can_id 改动需重新 init） */
uint8_t rmd_can_set_config(rmd_joint_t joint, const rmd_joint_cfg_t *cfg);

/* 1 kHz 调用：每次最多发 1 帧，保证帧间 ≥1 ms，绝不塞满 Tx FIFO。 */
void rmd_can_poll(void);

/* 控制环调用（建议 1 kHz）：原始量 → 工程单位 + 速度滤波 + 故障汇总 */
void rmd_can_update(void);

/* 取状态（只读指针；单写者模型：写者为 rmd_can_update 的调用者） */
const rmd_joint_state_t *rmd_can_get(rmd_joint_t joint);

/* 是否允许投入助力：在线 && 角度新鲜 && 状态帧(0x9A)新鲜 && 无错误 && 未过温 */
uint8_t rmd_can_is_usable(rmd_joint_t joint);

/* 把当前角度记为零点（标定时调用，机械臂须处于已知姿态） */
uint8_t rmd_can_capture_zero(rmd_joint_t joint);

/* 统计信息：拷贝一份，避免调用者直接持有跨上下文的计数器 */
void rmd_can_diag(rmd_diag_t *out);

/* 把 errorState 翻成可读字符串（放 OLED/串口用，非实时路径） */
uint32_t rmd_can_error_string(uint16_t err, char *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* READ_PARM_H */
