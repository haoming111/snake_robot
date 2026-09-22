#include "mpc.h"
#include <math.h>

float mpc_roll = 0.0f;
void MPC_control(void)
{
    const IMU_Data_t *mpc_imu = IMU_GetData();     /* 获取 IMU 传感器数据指针 */
    
    if ((mpc_imu != 0) && mpc_imu->online) 
    {
        /* 若 IMU 在线且数据有效，使用 IMU 提供的航向和角速度 */
       mpc_roll = mpc_imu->angle_deg[0];                       /* 获取横滚角 （度）*/
    }
    else  /* IMU 离线或无效，角速度置零 */
    {
       mpc_roll = 0.0f;
    }

    float front_angle =mpc_roll*3 +40 ; //mpc控制角度 
    float back_angle =mpc_roll*3 -40 ;
    if(front_angle>80)
    {
      front_angle=80;
    }
    else if(front_angle<-20)
    {
      front_angle=-20;
    }
    if(back_angle>20)
    {
      back_angle=20;
    }
    else if(back_angle<-80)
    {
      back_angle=-80;
    }
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,front_angle,80,200,250,10000);//+下   
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,back_angle,80,200,250,10000);//-下
}   