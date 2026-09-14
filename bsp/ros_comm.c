#include "ros_comm.h"
#include "string.h"
#include "usart.h"  // 包含 HAL_UART_Transmit

/* ==================== 变量定义 ==================== */
float ros_linear_x = 0.0f;
float ros_angular_z = 0.0f;

float odom_vx = 0.0f;
float odom_vy = 0.0f;
float odom_vth = 0.0f;
float odom_x = 0.0f;
float odom_y = 0.0f;
float odom_th = 0.0f;

float imu_roll = 0.0f;
float imu_pitch = 0.0f;
float imu_yaw = 0.0f;

#define ROS_CMD_FRAME_HEAD_1    0xBBU
#define ROS_CMD_FRAME_HEAD_2    0x66U
#define ROS_CMD_TIMEOUT_MS      2000U
#define ROS_RX_DMA_BUFFER_SIZE  32U

#define ROS_FRAME_HEAD_1        0xAAU
#define ROS_FRAME_HEAD_2        0x55U
#define ROS_FRAME_TYPE_ODOM_IMU 0x01U
#define ROS_FRAME_TAIL          0x0DU
#define ROS_ODOM_IMU_FLOATS     9U
#define ROS_ODOM_IMU_LEN        (ROS_ODOM_IMU_FLOATS * sizeof(float))
#define ROS_ODOM_IMU_FRAME_LEN  (2U + 1U + 1U + ROS_ODOM_IMU_LEN + 1U + 1U)

/* ==================== 接收状态机内部变量 ==================== */
static uint8_t ros_rx_dma_buffer[ROS_RX_DMA_BUFFER_SIZE];
static uint8_t rx_buffer[32];
static uint8_t rx_state = 0;
static uint8_t rx_index = 0;
static uint32_t ros_last_valid_cmd_tick = 0U;

/**
 * @brief  计算累加校验和
 * @param  data: 数据指针
 * @param  len:  数据长度
 * @return 校验和（低8位）
 */
static uint8_t CalcChecksum(uint8_t *data, uint16_t len)
{
    uint8_t sum = 0;
    for(uint16_t i = 0; i < len; i++)
    {
        sum += data[i];
    }
    return sum;
}

static void ROS_StartUart7DmaReceive(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, ros_rx_dma_buffer, sizeof(ros_rx_dma_buffer)) != HAL_OK)
    {
        Error_Handler();
    }

    if (huart7.hdmarx != 0)
    {
        __HAL_DMA_DISABLE_IT(huart7.hdmarx, DMA_IT_HT);
    }
}

void ROS_Comm_Init(void)
{
    rx_state = 0;
    rx_index = 0;
    ros_linear_x = 0.0f;
    ros_angular_z = 0.0f;
    ros_last_valid_cmd_tick = HAL_GetTick();
    memset(rx_buffer, 0, sizeof(rx_buffer));
    memset(ros_rx_dma_buffer, 0, sizeof(ros_rx_dma_buffer));

    ROS_StartUart7DmaReceive();
}

/**
 * @brief  解析ROS下发的速度指令（在串口中断中调用）
 * @param  data: 接收到的单字节数据
 * @note   协议格式: [0xBB][0x66][linear_x:4][angular_z:4][checksum:1][0x0D]
 */
void ROS_Receive_Data(uint8_t data)
{
    switch(rx_state)
    {
        case 0: // 等待帧头1
            if(data == ROS_CMD_FRAME_HEAD_1)
            {
                rx_buffer[rx_index++] = data;
                rx_state = 1;
            }
            break;

        case 1: // 等待帧头2
            if(data == ROS_CMD_FRAME_HEAD_2)
            {
                rx_buffer[rx_index++] = data;
                rx_state = 2;
            }
            else
            {
                rx_index = 0;
                rx_state = 0;
            }
            break;

        case 2: // 接收数据区（8字节：两个float）
            rx_buffer[rx_index++] = data;
            if(rx_index >= 10)  // 帧头2字节 + 数据8字节
            {
                rx_state = 3;
            }
            break;

        case 3: // 接收校验和
            rx_buffer[rx_index++] = data;
            rx_state = 4;
            break;

        case 4: // 等待帧尾
            if(data == 0x0D)
            {
                // 校验：计算帧头+数据区（前10字节）的累加和
                uint8_t calc_sum = CalcChecksum(rx_buffer, 10);
                if(calc_sum == rx_buffer[10])
                {
                    // 校验通过，解析两个float（小端模式）
                    memcpy(&ros_linear_x, &rx_buffer[2], 4);
                    memcpy(&ros_angular_z, &rx_buffer[6], 4);
                    ros_last_valid_cmd_tick = HAL_GetTick();
                }
            }
            // 无论成功与否，重置状态机
            rx_index = 0;
            rx_state = 0;
            memset(rx_buffer, 0, sizeof(rx_buffer));
            break;

        default:
            rx_index = 0;
            rx_state = 0;
            break;
    }
}

void ROS_Uart7_RxEventCallback(uint16_t size)
{
    uint16_t i;

    if (size > sizeof(ros_rx_dma_buffer))
    {
        size = sizeof(ros_rx_dma_buffer);
    }

    for (i = 0; i < size; i++)
    {
        ROS_Receive_Data(ros_rx_dma_buffer[i]);
    }

    ROS_StartUart7DmaReceive();
}

void ROS_Command_TimeoutCheck5ms(void)
{
    if ((HAL_GetTick() - ros_last_valid_cmd_tick) >= ROS_CMD_TIMEOUT_MS)
    {
        ros_linear_x = 0.0f;
        ros_angular_z = 0.0f;
    }
}

/**
 * @brief  发送里程计和陀螺仪数据到ROS端
 * @note   协议格式:
 *         [0xAA][0x55][长度:1][类型:1]
 *         [odom_vx:4][odom_vy:4][odom_vth:4][odom_x:4][odom_y:4][odom_th:4]
 *         [imu_roll:4][imu_pitch:4][imu_yaw:4]
 *         [校验和:1][0x0D]
 */
void ROS_Send_Odom_Imu(void)
{
    uint8_t tx_buffer[ROS_ODOM_IMU_FRAME_LEN];
    uint8_t idx = 0;

    /* ---------- 帧头 ---------- */
    tx_buffer[idx++] = ROS_FRAME_HEAD_1;
    tx_buffer[idx++] = ROS_FRAME_HEAD_2;

    /* ---------- 数据长度（当前 payload 为 9 个 float，共 36 字节） ---------- */
    tx_buffer[idx++] = ROS_ODOM_IMU_LEN;

    /* ---------- 数据类型（0x01表示里程计+IMU） ---------- */
    tx_buffer[idx++] = ROS_FRAME_TYPE_ODOM_IMU;

    /* ---------- 拷贝 9 个 float 到发送缓冲区（小端模式） ---------- */
    memcpy(&tx_buffer[idx], &odom_vx, 4);     idx += 4;
    memcpy(&tx_buffer[idx], &odom_vy, 4);     idx += 4;
    memcpy(&tx_buffer[idx], &odom_vth, 4);    idx += 4;
    memcpy(&tx_buffer[idx], &odom_x, 4);      idx += 4;
    memcpy(&tx_buffer[idx], &odom_y, 4);      idx += 4;
    memcpy(&tx_buffer[idx], &odom_th, 4);     idx += 4;
    memcpy(&tx_buffer[idx], &imu_roll, 4);    idx += 4;
    memcpy(&tx_buffer[idx], &imu_pitch, 4);   idx += 4;
    memcpy(&tx_buffer[idx], &imu_yaw, 4);     idx += 4;

    /* ---------- 校验和（帧头到数据区结束） ---------- */
    uint8_t checksum = CalcChecksum(tx_buffer, idx);
    tx_buffer[idx++] = checksum;

    /* ---------- 帧尾 ---------- */
    tx_buffer[idx++] = ROS_FRAME_TAIL;

    /* ---------- 通过USART7发送（假设ROS接的是USART7） ---------- */
    if (HAL_UART_Transmit(&huart7, tx_buffer, idx, 100) != HAL_OK) {
        return;
    }
}
