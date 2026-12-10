/**
  ******************************************************************************
  * @file    can.c
  * @brief   脉塔智能 RMD-X 系列伺服电机 FDCAN 收发、协议编解码与故障恢复实现
  ******************************************************************************
  */

#include "can.h"
#include <string.h>

/* ============================== 私有宏与变量 ================================ */

#define RMD_DEG_TO_RAD          0.0174532925f   /* 角度转弧度系数 (pi / 180) */

static FDCAN_HandleTypeDef     *s_hfdcan = NULL;          /* 绑定的 FDCAN 外设句柄指针 */
rmd_joint_demo_t                g_rmd_joints[RMD_JOINT_COUNT]; /* 双关节状态与解码数据 */
rmd_can_stats_t                 g_rmd_can_stats;          /* 收发及错误统计计数器 */
static volatile uint8_t         s_bus_off_pending = 0u;   /* Bus-Off 待恢复标志（由中断置位） */

/* ============================== 内部辅助函数 ================================ */

/**
 * @brief  根据接收帧 CAN ID 查找对应的关节数组下标
 * @param  rx_id  标准帧接收 ID（应为 0x240 + motor_id）
 * @retval 0 = 肩部，1 = 肘部，-1 = 非受控电机 ID
 */
static int8_t find_joint_index_by_rx_id(uint32_t rx_id)
{
    if (rx_id == (0x240u + RMD_SHOULDER_ID))
    {
        return 0;
    }
    if (rx_id == (0x240u + RMD_ELBOW_ID))
    {
        return 1;
    }
    return -1;
}

/**
 * @brief  将 16 位无符号整数按小端序写入 2 字节缓冲区
 * @param  dst  目标字节缓冲区（至少 2 字节）
 * @param  val  待写入的 16 位整数
 */
static void pack_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFu);
    dst[1] = (uint8_t)((val >> 8) & 0xFFu);
}

/**
 * @brief  将 32 位无符号整数按小端序写入 4 字节缓冲区
 * @param  dst  目标字节缓冲区（至少 4 字节）
 * @param  val  待写入的 32 位整数
 */
static void pack_u32_le(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFu);
    dst[1] = (uint8_t)((val >> 8) & 0xFFu);
    dst[2] = (uint8_t)((val >> 16) & 0xFFu);
    dst[3] = (uint8_t)((val >> 24) & 0xFFu);
}

/**
 * @brief  从 2 字节小端缓冲区解包为有符号 16 位整数
 * @param  src  源字节缓冲区（至少 2 字节）
 * @retval 解包后的 int16_t 数值
 */
static int16_t unpack_i16_le(const uint8_t *src)
{
    uint16_t u = (uint16_t)src[0] | ((uint16_t)src[1] << 8);
    return (int16_t)u;
}

/**
 * @brief  从 4 字节小端缓冲区解包为有符号 32 位整数
 * @param  src  源字节缓冲区（至少 4 字节）
 * @retval 解包后的 int32_t 数值
 */
static int32_t unpack_i32_le(const uint8_t *src)
{
    uint32_t u = (uint32_t)src[0]
               | ((uint32_t)src[1] << 8)
               | ((uint32_t)src[2] << 16)
               | ((uint32_t)src[3] << 24);
    return (int32_t)u;
}

/**
 * @brief  将浮点数四舍五入并饱和限幅到 int16_t 范围
 * @param  value  待转换浮点值
 * @retval 限幅后的 int16_t 整数
 */
static int16_t clamp_round_to_i16(float value)
{
    float rounded = (value >= 0.0f) ? (value + 0.5f) : (value - 0.5f);

    if (rounded >= 32767.0f)
    {
        return INT16_MAX;
    }
    if (rounded <= -32768.0f)
    {
        return INT16_MIN;
    }
    return (int16_t)rounded;
}

/**
 * @brief  将浮点数四舍五入并饱和限幅到 int32_t 范围（使用 double 避免边界精度溢出）
 * @param  value  待转换浮点值
 * @retval 限幅后的 int32_t 整数
 */
static int32_t clamp_round_to_i32(float value)
{
    double rounded = ((double)value >= 0.0) ? ((double)value + 0.5) : ((double)value - 0.5);

    if (rounded >= (double)INT32_MAX)
    {
        return INT32_MAX;
    }
    if (rounded <= (double)INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)rounded;
}

/**
 * @brief  检查是否处于 Bus-Off 状态，若触发则以最小 100 ms 间隔重启 FDCAN 恢复通信
 * @param  now_ms  当前系统时间戳 (ms)
 */
static void try_recover_bus_off(uint32_t now_ms)
{
    static uint32_t last_recover_ms = 0u; /* 上一次执行恢复的时间戳，防止高频反复重启 */
    FDCAN_ProtocolStatusTypeDef psr = {0};

    if (s_hfdcan == NULL)
    {
        return;
    }

    if (HAL_FDCAN_GetProtocolStatus(s_hfdcan, &psr) != HAL_OK)
    {
        return;
    }

    if ((s_bus_off_pending != 0u) || (psr.BusOff != 0u))
    {
        if ((now_ms - last_recover_ms) < 100u)
        {
            return;
        }
        last_recover_ms = now_ms;
        s_bus_off_pending = 0u;
        g_rmd_can_stats.bus_recover_count++;

        (void)HAL_FDCAN_Stop(s_hfdcan);
        (void)HAL_FDCAN_Start(s_hfdcan);
    }
}

/**
 * @brief  按 V4.4 协议解析单帧电机回复报文并更新对应关节数据结构
 * @param  rx_header  HAL 接收帧头（用于校验 DLC 与 CAN ID）
 * @param  data       接收到的 8 字节数据载荷
 */
static void parse_reply_frame(const FDCAN_RxHeaderTypeDef *rx_header, const uint8_t data[8])
{
    int8_t idx;
    rmd_joint_demo_t *j;

    if (rx_header->DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    idx = find_joint_index_by_rx_id(rx_header->Identifier);
    if (idx < 0)
    {
        return;
    }

    j = &g_rmd_joints[idx];
    memcpy(j->raw_data, data, 8u);
    j->last_cmd = data[0];
    j->rx_count++;
    j->last_rx_tick = HAL_GetTick();

    if (data[0] == RMD_CMD_READ_MULTI_ANG)
    {
        /* 协议 V4.4：DATA[4..7] 为 4 字节小端 int32_t，单位 0.01°/LSB */
        j->angle_raw = unpack_i32_le(&data[4]);
        j->angle_deg = (float)j->angle_raw * 0.01f;
        j->angle_rad = j->angle_deg * RMD_DEG_TO_RAD;
    }
    else if ((data[0] == RMD_CMD_READ_STATUS2) ||
             (data[0] == RMD_CMD_TORQUE_CLOSED) ||
             (data[0] == RMD_CMD_SPEED_CLOSED) ||
             (data[0] == RMD_CMD_ABS_POS_CLOSED))
    {
        /* 协议 V4.4 状态回复帧：temp(1℃/LSB), iq(0.01A/LSB), speed(1dps/LSB), degree(1°/LSB) */
        j->temp_c            = (int8_t)data[1];
        j->current_raw       = unpack_i16_le(&data[2]);
        j->speed_dps_raw     = unpack_i16_le(&data[4]);
        j->status2_angle_raw = unpack_i16_le(&data[6]);

        j->current_a         = (float)j->current_raw * 0.01f;
        j->speed_dps         = (float)j->speed_dps_raw;
        j->speed_rad_s       = j->speed_dps * RMD_DEG_TO_RAD;
        j->status2_angle_deg = (float)j->status2_angle_raw;
    }
}

/* ============================== 对外接口实现 ================================ */

/**
 * @brief  初始化 RMD CAN 通信模块（配置滤波器、使能中断并启动 FDCAN）
 * @param  hfdcan  指向已完成基础初始化的 FDCAN 句柄（如 &hfdcan1）
 * @retval HAL_OK 成功，HAL_ERROR 参数或 HAL 配置失败
 */
HAL_StatusTypeDef RMD_Demo_Init(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_FilterTypeDef sFilterConfig = {0};

    if (hfdcan == NULL)
    {
        return HAL_ERROR;
    }
    s_hfdcan = hfdcan;

    memset(g_rmd_joints, 0, sizeof(g_rmd_joints));
    memset(&g_rmd_can_stats, 0, sizeof(g_rmd_can_stats));
    s_bus_off_pending = 0u;

    g_rmd_joints[0].motor_id = RMD_SHOULDER_ID;
    g_rmd_joints[1].motor_id = RMD_ELBOW_ID;

    /* 1. 配置标准帧双 ID 滤波器：仅放行肩部(0x241)与肘部(0x242)回复帧到 FIFO0 */
    sFilterConfig.IdType       = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex  = 0u;
    sFilterConfig.FilterType   = FDCAN_FILTER_DUAL;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1    = 0x240u + RMD_SHOULDER_ID;
    sFilterConfig.FilterID2    = 0x240u + RMD_ELBOW_ID;
    if (HAL_FDCAN_ConfigFilter(s_hfdcan, &sFilterConfig) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 2. 全局过滤：拒绝未匹配的标准帧与扩展帧，拒绝远程帧 */
    if (HAL_FDCAN_ConfigGlobalFilter(s_hfdcan,
                                       FDCAN_REJECT,
                                       FDCAN_REJECT,
                                       FDCAN_FILTER_REMOTE,
                                       FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 3. 开启 FIFO0 新报文、FIFO0 溢出及 Bus-Off 中断通知 */
    if (HAL_FDCAN_ActivateNotification(s_hfdcan,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                       FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                       FDCAN_IT_BUS_OFF,
                                       0u) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 4. 启动 FDCAN 外设 */
    if (HAL_FDCAN_Start(s_hfdcan) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * @brief  向指定电机发送一帧标准 8 字节 CAN 数据帧
 * @param  motor_id  目标电机 ID（1..32）
 * @param  data      待发送的 8 字节数据缓冲区
 * @retval HAL_OK 入队成功，HAL_BUSY 发送 FIFO 满，HAL_ERROR 参数错误或外设异常
 */
HAL_StatusTypeDef RMD_Demo_SendFrame(uint8_t motor_id, const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef tx_header = {0};
    HAL_StatusTypeDef status;

    if ((s_hfdcan == NULL) || (data == NULL) || (motor_id == 0u) || (motor_id > 32u))
    {
        g_rmd_can_stats.tx_err_count++;
        return HAL_ERROR;
    }

    /* 若发送 FIFO 已满，直接返回 HAL_BUSY 避免阻塞主循环 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(s_hfdcan) == 0u)
    {
        g_rmd_can_stats.tx_busy_count++;
        return HAL_BUSY;
    }

    tx_header.Identifier          = 0x140u + (uint32_t)motor_id;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0u;

    status = HAL_FDCAN_AddMessageToTxFifoQ(s_hfdcan, &tx_header, data);
    if (status == HAL_OK)
    {
        g_rmd_can_stats.tx_ok_count++;
    }
    else
    {
        g_rmd_can_stats.tx_err_count++;
    }
    return status;
}

/**
 * @brief  向指定电机发送单字节无载荷指令（其余 7 字节填 0）
 * @param  motor_id  目标电机 ID（1..32）
 * @param  cmd       协议命令字
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendReadCmd(uint8_t motor_id, uint8_t cmd)
{
    uint8_t tx_data[8] = {0};
    tx_data[0] = cmd;
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

/**
 * @brief  发送转矩电流闭环控制指令（0xA1）
 * @param  motor_id   目标电机 ID（1..32）
 * @param  current_a  目标转矩电流 (A)，内部按 0.01 A/LSB 编码至 DATA[4..5]
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendTorqueCurrent(uint8_t motor_id, float current_a)
{
    uint8_t tx_data[8] = {0};
    int16_t iq_ctrl = clamp_round_to_i16(current_a * 100.0f); /* 编码后的转矩电流值 (0.01 A/LSB) */

    tx_data[0] = RMD_CMD_TORQUE_CLOSED;
    pack_u16_le(&tx_data[4], (uint16_t)iq_ctrl);
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

/**
 * @brief  发送速度闭环控制指令（0xA2）
 * @param  motor_id        目标电机 ID（1..32）
 * @param  speed_dps       目标输出轴转速 (deg/s)，按 0.01 dps/LSB 编码至 DATA[4..7]
 * @param  max_torque_pct  最大转矩限制（1% 额定电流/LSB，0 表示不限）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendSpeedClosed(uint8_t motor_id, float speed_dps, uint8_t max_torque_pct)
{
    uint8_t tx_data[8] = {0};
    int32_t spd_ctrl = clamp_round_to_i32(speed_dps * 100.0f); /* 编码后的目标速度值 (0.01 dps/LSB) */

    tx_data[0] = RMD_CMD_SPEED_CLOSED;
    tx_data[1] = max_torque_pct;
    pack_u32_le(&tx_data[4], (uint32_t)spd_ctrl);
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

/**
 * @brief  发送绝对位置闭环控制指令（0xA4）
 * @param  motor_id       目标电机 ID（1..32）
 * @param  angle_deg      目标多圈绝对角度 (deg)，按 0.01 deg/LSB 编码至 DATA[4..7]
 * @param  max_speed_dps  最大转速限制 (deg/s, 1 dps/LSB)，写入 DATA[2..3]
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendAbsPosition(uint8_t motor_id, float angle_deg, uint16_t max_speed_dps)
{
    uint8_t tx_data[8] = {0};
    int32_t ang_ctrl = clamp_round_to_i32(angle_deg * 100.0f); /* 编码后的目标角度值 (0.01 deg/LSB) */

    tx_data[0] = RMD_CMD_ABS_POS_CLOSED;
    pack_u16_le(&tx_data[2], max_speed_dps);
    pack_u32_le(&tx_data[4], (uint32_t)ang_ctrl);
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

/**
 * @brief  发送电机关闭指令（0x80）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendMotorShutdown(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_MOTOR_SHUTDOWN);
}

/**
 * @brief  发送电机停止指令（0x81）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendMotorStop(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_MOTOR_STOP);
}

/**
 * @brief  发送系统抱闸释放指令（0x77）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendBrakeRelease(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_BRAKE_RELEASE);
}

/**
 * @brief  发送系统抱闸锁死指令（0x78）
 * @param  motor_id  目标电机 ID（1..32）
 * @retval HAL_StatusTypeDef 发送入队状态
 */
HAL_StatusTypeDef RMD_Demo_SendBrakeLock(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_BRAKE_LOCK);
}

/**
 * @brief  主循环 10 ms 周期轮询（检查 Bus-Off 恢复并轮流读取双关节角度与状态 2）
 * @param  now_ms  当前系统毫秒时间戳
 */
void RMD_Demo_Poll_10ms(uint32_t now_ms)
{
    static uint32_t last_poll_ms = 0u; /* 上一次发送轮询指令的时间戳 (ms) */
    static uint8_t  step = 0u;         /* 轮询状态机步序（0..3 循环） */

    try_recover_bus_off(now_ms);

    if ((now_ms - last_poll_ms) < 10u)
    {
        return;
    }
    last_poll_ms = now_ms;

    /* 轮流向双关节发送读取指令，避免同一拍连续塞多帧 */
    switch (step)
    {
        case 0u:
            (void)RMD_Demo_SendReadCmd(RMD_SHOULDER_ID, RMD_CMD_READ_MULTI_ANG);
            break;
        case 1u:
            (void)RMD_Demo_SendReadCmd(RMD_ELBOW_ID, RMD_CMD_READ_MULTI_ANG);
            break;
        case 2u:
            (void)RMD_Demo_SendReadCmd(RMD_SHOULDER_ID, RMD_CMD_READ_STATUS2);
            break;
        case 3u:
        default:
            (void)RMD_Demo_SendReadCmd(RMD_ELBOW_ID, RMD_CMD_READ_STATUS2);
            step = 0u;
            return;
    }
    step++;
}

/**
 * @brief  线程/中断安全地获取指定关节状态快照
 * @param  index  关节索引（0 = 肩部, 1 = 肘部）
 * @param  out    输出关节状态拷贝指针
 * @retval HAL_OK 成功，HAL_ERROR 参数非法
 */
HAL_StatusTypeDef RMD_Demo_GetJointSnapshot(uint8_t index, rmd_joint_demo_t *out)
{
    uint32_t primask; /* 保存进入临界区前的中断屏蔽状态 */

    if ((index >= RMD_JOINT_COUNT) || (out == NULL))
    {
        return HAL_ERROR;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *out = g_rmd_joints[index];
    __set_PRIMASK(primask);

    return HAL_OK;
}

/**
 * @brief  判断指定关节在超时窗口内是否在线
 * @param  index       关节索引（0..RMD_JOINT_COUNT-1）
 * @param  now_ms      当前系统时间戳 (ms)
 * @param  timeout_ms  最大允许通信间隔 (ms)
 * @retval 1 在线，0 未通信或已超时
 */
uint8_t RMD_Demo_IsJointOnline(uint8_t index, uint32_t now_ms, uint32_t timeout_ms)
{
    rmd_joint_demo_t snap;

    if (RMD_Demo_GetJointSnapshot(index, &snap) != HAL_OK)
    {
        return 0u;
    }

    if (snap.rx_count == 0u)
    {
        return 0u;
    }

    return ((now_ms - snap.last_rx_tick) <= timeout_ms) ? 1u : 0u;
}

/**
 * @brief  线程/中断安全地获取 CAN 收发与异常统计快照
 * @param  out  输出统计结构体指针
 */
void RMD_Demo_GetStats(rmd_can_stats_t *out)
{
    uint32_t primask; /* 保存进入临界区前的中断屏蔽状态 */

    if (out == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *out = g_rmd_can_stats;
    __set_PRIMASK(primask);
}

/* ============================== HAL 中断回调 ================================ */

/**
 * @brief  FDCAN Rx FIFO0 中断回调：处理 FIFO 溢出计数并循环读空接收报文
 * @param  hfdcan     触发回调的 FDCAN 句柄
 * @param  RxFifo0ITs 本次触发的 FIFO0 中断标志位掩码
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header = {0}; /* HAL 接收帧头缓冲 */
    uint8_t rx_data[8] = {0};              /* 8 字节接收载荷缓冲 */

    if (hfdcan != s_hfdcan)
    {
        return;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u)
    {
        g_rmd_can_stats.rx_fifo_lost_count++;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u)
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            if (rx_header.IdType == FDCAN_STANDARD_ID)
            {
                parse_reply_frame(&rx_header, rx_data);
            }
        }
    }
}

/**
 * @brief  FDCAN 错误状态中断回调：监测 Bus-Off 事件并请求主循环恢复
 * @param  hfdcan         触发回调的 FDCAN 句柄
 * @param  ErrorStatusITs 本次触发的错误状态中断标志位掩码
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if (hfdcan != s_hfdcan)
    {
        return;
    }

    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0u)
    {
        g_rmd_can_stats.bus_off_count++;
        s_bus_off_pending = 1u;
    }
}
