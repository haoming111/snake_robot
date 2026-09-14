#include "ros_odom.h"

#include "imu.h"
#include "move.h"
#include "ros_comm.h"

#include <math.h>

#define ROS_ODOM_DT_SEC      0.005f      /* 里程计更新周期：5ms（秒） */
#define ROS_ODOM_SPEED_SCALE 0.05f        /* 速度缩放系数，用于将原始速度映射到实际速度 */
#define ROS_ODOM_DEG_TO_RAD  0.01745329252f  /* 角度转弧度系数：π / 180 */
#define ROS_ODOM_PI          3.14159265359f  /* 圆周率 π */

/**
 * @brief 将弧度角归一化到 [-π, π] 区间
 * @param angle_rad 输入的弧度角
 * @return 归一化后的弧度角
 */
static float ROS_Odom_NormalizeRad(float angle_rad)
{
    while (angle_rad > ROS_ODOM_PI) {           /* 若角度大于 π，减去 2π */
        angle_rad -= 2.0f * ROS_ODOM_PI;
    }
    while (angle_rad < -ROS_ODOM_PI) {          /* 若角度小于 -π，加上 2π */
        angle_rad += 2.0f * ROS_ODOM_PI;
    }
    return angle_rad;
}

/**
 * @brief 重置里程计及 IMU 相关状态变量
 */
void ROS_Odom_Reset(void)
{
    odom_vx = 0.0f;     /* 里程计 x 方向线速度 */
    odom_vy = 0.0f;     /* 里程计 y 方向线速度 */
    odom_vth = 0.0f;    /* 里程计角速度（绕 z 轴） */
    odom_x = 0.0f;      /* 里程计 x 坐标 */
    odom_y = 0.0f;      /* 里程计 y 坐标 */
    odom_th = 0.0f;     /* 里程计航向角（弧度） */

    imu_roll = 0.0f;    /* IMU 横滚角 */
    imu_pitch = 0.0f;   /* IMU 俯仰角 */
    imu_yaw = 0.0f;     /* IMU 偏航角 */
}

/**
 * @brief 里程计更新函数( 5ms 周期)
 * @note  根据当前速度和 IMU 航向信息，积分计算机器人位姿
 */
void ROS_Odom_Update(void)
{
    const IMU_Data_t *imu = IMU_GetData();      /* 获取 IMU 传感器数据指针 */
    float heading_rad = odom_th;                /* 默认使用里程计累积航向角 */

    /* 计算机器人本体坐标系下的线速度（仅 x 方向有速度，y 方向为 0） */
    odom_vx = ROS_ODOM_SPEED_SCALE * speed_1;
    odom_vy = 0.0f;

    /* 若 IMU 在线且数据有效，使用 IMU 提供的航向和角速度 */
    if ((imu != 0) && imu->online) {
        imu_roll = imu->angle_deg[0];           /* 更新 IMU 横滚角（度） */
        imu_pitch = imu->angle_deg[1];          /* 更新 IMU 俯仰角（度） */
        imu_yaw = imu->angle_deg[2];            /* 更新 IMU 偏航角（度） */

        heading_rad = imu->heading_deg * ROS_ODOM_DEG_TO_RAD;   /* 将 IMU 航向角从度转为弧度 */
        odom_th = ROS_Odom_NormalizeRad(heading_rad);           /* 归一化并更新里程计航向角 */
        odom_vth = imu->gyro_dps[2] * ROS_ODOM_DEG_TO_RAD;      /* 将 z 轴陀螺仪角速度从 °/s 转为 rad/s */
    } else {
        /* IMU 离线或无效，角速度置零 */
        odom_vth = 0.0f;
    }

    /* 根据当前线速度和航向角，对 x、y 位移进行欧拉积分（5ms 周期） */
    odom_x += odom_vx * cosf(heading_rad) * ROS_ODOM_DT_SEC;
    odom_y += odom_vx * sinf(heading_rad) * ROS_ODOM_DT_SEC;
}