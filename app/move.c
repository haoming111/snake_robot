#include "move.h"
#include <stdbool.h>

float speed_1=0,speed_2=0,speed_3=0,speed_4=0;
uint8_t rb_state = 0;
bool transition_flag = false;
bool MPC_flag = false;
void car_to_snake(void)
{
    speed_1 = -7;
    speed_2 = -2;
    speed_3 = 2;
    speed_4 = 7;
}
void snake_to_car(void)
{
    speed_1 = 7;
    speed_2 = 2;
    speed_3 = -2;
    speed_4 = -7;
}
/*
    Vx -> 机器人前后移动速度，前进为正，后退为负，单位：m/s
    Vy -> 机器人左右移动速度，左移为正，右移为负，单位：m/s
    Vz -> 机器人绕车体中心点旋转的角速度，左转为正，右转为负，单位：rad/s
*/
void car_move(float vx, float vy, float wz)
{
    const float turn_scale = (CAR_H * 0.5f) + (CAR_W * 0.5f);
    speed_1 = vx + vy - (wz * turn_scale);
    speed_2 = vx - vy + (wz * turn_scale);
    speed_3 = vx + vy + (wz * turn_scale);
    speed_4 = vx - vy - (wz * turn_scale);
}

void move_control(void)
{
    int x, z;
    if(Lora_Data.adc[0]>30)
    {
      x=5;
    }
    else if(Lora_Data.adc[0]<-30)
    {
      x=-5;
    }
    else
    {
      x=0;
    }

    if(Lora_Data.adc[1]>30)
    {
      z=5;
    }
    else if(Lora_Data.adc[1]<-30)
    {
      z=-5;
    }
    else
    {
      z=0;
    }
    car_move(x, 0, z);
}

float car_down_angle=40;
bool car_down_flag=true;
void Remote_control(void)
{
  if(Lora_Data.key[1]==1&&MPC_flag==false)//红左
  {
    if(time_flag==0)
    {
      my_delay(500); // 状态延迟500*5ms=2.5秒
      transition_flag=true;
    }
  }
  else if(Lora_Data.key[0]==1&&MPC_flag==false)//红右
  {
    if(time_flag==0)
    {
      if(car_down_flag==true)
      {
          car_down_angle+=20;
          if(car_down_angle>79)
          {
            car_down_flag=false;
          }
      }
      else
      {
          car_down_angle-=20;
          if(car_down_angle<-19)
          {
            car_down_flag=true;
          }
      }
      my_delay(300); // 消抖300*5ms=1.5秒
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,-car_down_angle,80,200,250,10000);//-下
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,car_down_angle,80,200,250,10000);//+下
    }
  }
  else if(Lora_Data.key[4]==1)//蓝右
  {
    if(time_flag==0)
    {
      if(rb_state==0)
      {
        MPC_flag=!MPC_flag;
        if(MPC_flag==false)
        {
          FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,40,80,200,250,10000);//+下   
          FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,-40,80,200,250,10000);//-下
        }
        my_delay(300);// 消抖300*5ms=1.5秒
      }
    }
  }
}

void action()
{
  if(transition_flag==true) 
  {
    if(rb_state==0)
    {
      car_to_snake();
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,10000);

      FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,0,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,0,80,200,250,10000);
    }
    else
    {
      snake_to_car();
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,10000);

      FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,90,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,90,80,200,250,10000);
    }
    if(time_flag==0)
    {
      transition_flag=false;
      rb_state=!rb_state;
    }
  }
  else if(MPC_flag==true)
  {
    MPC_control();
  }

}