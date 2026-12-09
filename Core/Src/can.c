#include "can.h"
#include <string.h>

#define RMD_DEG_TO_RAD 0.0174532925f

static FDCAN_HandleTypeDef *s_hfdcan = NULL;
rmd_joint_demo_t g_rmd_joints[RMD_JOINT_COUNT];
rmd_can_stats_t  g_rmd_can_stats;
static volatile uint8_t s_bus_off_pending = 0u;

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

static void pack_u16_le(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)(val & 0xFFu);
    dst[1] = (uint8_t)((val >> 8) & 0xFFu);
}

static void pack_u32_le(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)(val & 0xFFu);
    dst[1] = (uint8_t)((val >> 8) & 0xFFu);
    dst[2] = (uint8_t)((val >> 16) & 0xFFu);
    dst[3] = (uint8_t)((val >> 24) & 0xFFu);
}

static int16_t unpack_i16_le(const uint8_t *src)
{
    uint16_t u = (uint16_t)src[0] | ((uint16_t)src[1] << 8);
    return (int16_t)u;
}

static int32_t unpack_i32_le(const uint8_t *src)
{
    uint32_t u = (uint32_t)src[0]
               | ((uint32_t)src[1] << 8)
               | ((uint32_t)src[2] << 16)
               | ((uint32_t)src[3] << 24);
    return (int32_t)u;
}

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

static void try_recover_bus_off(uint32_t now_ms)
{
    static uint32_t last_recover_ms = 0u;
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

HAL_StatusTypeDef RMD_Demo_SendFrame(uint8_t motor_id, const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef tx_header = {0};
    HAL_StatusTypeDef status;

    if ((s_hfdcan == NULL) || (data == NULL) || (motor_id == 0u) || (motor_id > 32u))
    {
        g_rmd_can_stats.tx_err_count++;
        return HAL_ERROR;
    }

    /* 若发送 FIFO 已满，直接返回 HAL_BUSY 避免阻塞 */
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

HAL_StatusTypeDef RMD_Demo_SendReadCmd(uint8_t motor_id, uint8_t cmd)
{
    uint8_t tx_data[8] = {0};
    tx_data[0] = cmd;
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

HAL_StatusTypeDef RMD_Demo_SendTorqueCurrent(uint8_t motor_id, float current_a)
{
    uint8_t tx_data[8] = {0};
    int16_t iq_ctrl = clamp_round_to_i16(current_a * 100.0f);

    tx_data[0] = RMD_CMD_TORQUE_CLOSED;
    pack_u16_le(&tx_data[4], (uint16_t)iq_ctrl);
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

HAL_StatusTypeDef RMD_Demo_SendSpeedClosed(uint8_t motor_id, float speed_dps, uint8_t max_torque_pct)
{
    uint8_t tx_data[8] = {0};
    int32_t spd_ctrl = clamp_round_to_i32(speed_dps * 100.0f);

    tx_data[0] = RMD_CMD_SPEED_CLOSED;
    tx_data[1] = max_torque_pct;
    pack_u32_le(&tx_data[4], (uint32_t)spd_ctrl);
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

HAL_StatusTypeDef RMD_Demo_SendAbsPosition(uint8_t motor_id, float angle_deg, uint16_t max_speed_dps)
{
    uint8_t tx_data[8] = {0};
    int32_t ang_ctrl = clamp_round_to_i32(angle_deg * 100.0f);

    tx_data[0] = RMD_CMD_ABS_POS_CLOSED;
    pack_u16_le(&tx_data[2], max_speed_dps);
    pack_u32_le(&tx_data[4], (uint32_t)ang_ctrl);
    return RMD_Demo_SendFrame(motor_id, tx_data);
}

HAL_StatusTypeDef RMD_Demo_SendMotorShutdown(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_MOTOR_SHUTDOWN);
}

HAL_StatusTypeDef RMD_Demo_SendMotorStop(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_MOTOR_STOP);
}

HAL_StatusTypeDef RMD_Demo_SendBrakeRelease(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_BRAKE_RELEASE);
}

HAL_StatusTypeDef RMD_Demo_SendBrakeLock(uint8_t motor_id)
{
    return RMD_Demo_SendReadCmd(motor_id, RMD_CMD_BRAKE_LOCK);
}

void RMD_Demo_Poll_10ms(uint32_t now_ms)
{
    static uint32_t last_poll_ms = 0u;
    static uint8_t step = 0u;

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

HAL_StatusTypeDef RMD_Demo_GetJointSnapshot(uint8_t index, rmd_joint_demo_t *out)
{
    uint32_t primask;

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

void RMD_Demo_GetStats(rmd_can_stats_t *out)
{
    uint32_t primask;

    if (out == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *out = g_rmd_can_stats;
    __set_PRIMASK(primask);
}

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

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[8] = {0};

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
