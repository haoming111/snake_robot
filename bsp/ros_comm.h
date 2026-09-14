#ifndef __ROS_COMM_H
#define __ROS_COMM_H

#include "stdint.h"

/* ==================== ROS 下发的速度指令 ==================== */
extern float ros_linear_x;   // 线速度 (m/s)
extern float ros_angular_z;  // 角速度 (rad/s)

/* ==================== STM32 上传的里程计数据 ==================== */
extern float odom_vx;   // X方向速度
extern float odom_vy;   // Y方向速度
extern float odom_vth;  // 角速度
extern float odom_x;    // X位置
extern float odom_y;    // Y位置
extern float odom_th;   // 朝向角

/* ==================== STM32 上传的陀螺仪数据（三轴角度） ==================== */
extern float imu_roll;   // 横滚角
extern float imu_pitch;  // 俯仰角
extern float imu_yaw;    // 偏航角

/* ==================== 函数声明 ==================== */
void ROS_Comm_Init(void);
void ROS_Receive_Data(uint8_t data);
void ROS_Uart7_RxEventCallback(uint16_t size);
void ROS_Command_TimeoutCheck5ms(void);
void ROS_Send_Odom_Imu(void);

#endif
