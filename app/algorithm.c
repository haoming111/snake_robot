#include "algorithm.h"
#include <math.h>

static float range_protect_f(float duty, float min, float max)//限幅保护函数
{
    if (duty >= max) return max;
    if (duty <= min) return min;
    return duty;
}


float mpc_roll = 0.0f;
void car_MPC_control(void)
{
  const IMU_Data_t *mpc_imu = IMU_GetData();     /* 获取 IMU 传感器数据指针 */
  
  if ((mpc_imu != 0) && mpc_imu->online) 
  {
      mpc_roll = mpc_imu->angle_deg[0];                       /* 获取俯仰角 （度）*/
  }
  else  /* IMU 离线或无效，角度置零 */
  {
    mpc_roll = 0.0f;
  }

  float front_angle =mpc_roll*3 +40 ; //mpc控制角度 
  float back_angle =mpc_roll*3 -40 ;
  front_angle=range_protect_f(front_angle, -30.0f, 88.0f);
  back_angle=range_protect_f(back_angle, -88.0f, 30.0f);
 
  FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,front_angle,80,200,250,10000);//+下   
  FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,back_angle,80,200,250,10000);//-下
}   

float Target_g=0.0f, Actual_g=0.0f, out_g=0.0f;
float Kp_g = 0.3f, Ki_g = 0, Kd_g = 0;
float Error0_g=0.0f, Error1_g=0.0f;
float Integral_g = 0;
float Measure_angle = 0.0f;
void car_PID_angle_control(void)
{
  const IMU_Data_t *pid_imu = IMU_GetData();     /* 获取 IMU 传感器数据指针 */
  if ((pid_imu != 0) && pid_imu->online) 
  {
    Measure_angle = pid_imu->angle_deg[1];                       /* 获取偏航角速度 rad/s */
  }
  else  /* IMU 离线或无效，角速度置零 */
  {
    Measure_angle = 0.0f;
  }
  Actual_g = Measure_angle;
  Error0_g = Target_g - Actual_g;
  Integral_g += Error0_g;

  out_g = Kp_g * Error0_g + Ki_g * Integral_g + Kd_g * (Error0_g - Error1_g);
  Error1_g = Error0_g;
  out_g=range_protect_f(out_g, -20.0f, 20.0f);

}

float Target_x=0.0f, Actual_x=0.0f, out_x=0.0f;
float Kp_x = 0.000f, Ki_x = 0, Kd_x = 0;
float Error0_x=0.0f, Error1_x=0.0f;
float Integral_x = 0;
float Measure_position = 0.0f;
void car_PID_position_control(void)
{
  Measure_position =Measure_position+out_g;    /* 获取 速度积分得到位置 */
  if(Measure_position>50000)
  {
    Measure_position = 50000;
  }
  else if(Measure_position<-50000)
  {
    Measure_position = -50000;
  }
  Actual_x = Measure_position;
  Error0_x = Target_x - Actual_x;
  Integral_x += Error0_x;

  out_x = Kp_x * Error0_x + Ki_x * Integral_x + Kd_x * (Error0_x - Error1_x);
  Error1_x = Error0_x;
  out_x=range_protect_f(out_x, -10.0f, 10.0f);
  Target_g=out_x;
}