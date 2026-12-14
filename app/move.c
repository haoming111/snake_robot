#include "move.h"
#include <stdbool.h>

float speed_1=0,speed_2=0,speed_3=0,speed_4=0;
uint8_t rb_state = 0;
uint8_t snake_state = 0;
uint8_t car_state = 0;
bool transition_flag = false;
bool MPC_flag = false;
bool PID_flag = false;
bool tail_flag = false;
bool snake_tail=false;
int speed=5;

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

void snake_move(float vx, float vy, float wz)
{
    const float turn_scale = (SNAKE_H * 0.5f) + (SNAKE_W * 0.5f);
    speed_1 = vx - vy - (wz * turn_scale);
    speed_2 = -vx - vy - (wz * turn_scale);
    speed_3 = -vx + vy - (wz * turn_scale);
    speed_4 = vx + vy - (wz * turn_scale);
}

void move_control(void)
{
    int x, y,z;
    if(Lora_Data.adc[0]>30)
    {
      x=speed;
    }
    else if(Lora_Data.adc[0]<-30)
    {
      x=-speed;
    }
    else
    {
      x=0;
    }

    if(Lora_Data.adc[1]>30)
    {
      z=speed;
    }
    else if(Lora_Data.adc[1]<-30)
    {
      z=-speed;
    }
    else
    {
      z=0;
    }

    if(Lora_Data.adc[3]>30)
    {
      y=speed;
    }
    else if(Lora_Data.adc[3]<-30)
    {
      y=-speed;
    }
    else
    {
      y=0;
    }

    if(rb_state)
      snake_move(x, y, z);
    else
      car_move(x, y, z);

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
    if(rb_state==0)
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
        FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,-car_down_angle,100.0f,200,250,0);//-下
        FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,car_down_angle,100.0f,200,250,0);//+下
      }
    }
    else if(rb_state==1)
    {
      if(time_flag==0)
      {
        snake_state++;
        if(snake_state>2)
        {
          snake_state=0;
        }
        
        switch (snake_state) 
        {
          case 0:
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,10000);

            FSUS_SetServoAngleByVelocity(&FSUS_usart3,5,-40,80,200,250,0);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,40,80,200,250,0);

            FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,30,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,-30,80,200,250,10000);
          break;

          case 1:
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,0);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,0);

            FSUS_SetServoAngleByVelocity(&FSUS_usart3,5,0,80,200,250,0);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,0,80,200,250,0);

            FSUS_SetServoAngleByVelocity(&FSUS_usart3,1, 0,80,200,250,0);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,0,80,200,250,0);
          break;
          case 2:
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,10000);

            FSUS_SetServoAngleByVelocity(&FSUS_usart3,5,-40,80,200,250,0);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,-40,80,200,250,0);

            FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,30,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,30,80,200,250,10000);
          break;
        }
        my_delay(300); // 消抖300*5ms=1.5秒
      }
    }
  }
  else if(Lora_Data.key[2]==1)//左白左
  {
    if(time_flag==0)
    {
      speed+=5;
      if(speed>20)
      {
        speed=20;
      }
      my_delay(300);// 消抖300*5ms=1.5秒
    }
  }
  else if(Lora_Data.key[3]==1)//左白右
  {
    if(time_flag==0)
    {
      speed-=5;
      if(speed<5)
      {
        speed=5;
      }
      my_delay(300);// 消抖300*5ms=1.5秒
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
  else if(Lora_Data.key[5]==1)//蓝左
  {
    if(time_flag==0)
    {
      if(rb_state==1)
      {
        PID_flag=!PID_flag;
        my_delay(300);// 消抖300*5ms=1.5秒
      }
    }
  }
  else if(Lora_Data.key[6]==1)//右白左
	{
    if(time_flag==0&&rb_state==0)
      {
        car_state++;
        if(car_state>2)
        {
          car_state=0;
        }
        
        switch (car_state) 
        {
          case 0:
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,4,0,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,8,0,80,200,250,10000);
          break;

          case 1:
           FSUS_SetServoAngleByVelocity(&FSUS_usart3,4,-40,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,8,-40,80,200,250,10000);
          break;
          case 2:
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,4,-80,80,200,250,10000);
            FSUS_SetServoAngleByVelocity(&FSUS_usart3,8,-80,80,200,250,10000);
          break;
        }
        my_delay(300); // 消抖300*5ms=1.5秒
      }
    else if(time_flag==0&&rb_state==1)
      {  
        tail_flag=1;
        my_delay(300); // 消抖300*5ms=1.5秒
      }
  }
  else if(Lora_Data.key[7]==1)//右白左
	{
    tail_flag=0;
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

      FSUS_SetServoAngleByVelocity(&FSUS_usart3,5,-40,80,200,250,0);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,40,80,200,250,0);

      FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,30,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,-30,80,200,250,10000);
    }
    else
    {
      snake_to_car();
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,10000);

      FSUS_SetServoAngleByVelocity(&FSUS_usart3,5,0,80,200,250,0);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,0,80,200,250,0);

      FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,85,80,200,250,10000);
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,90,80,200,250,10000);
    }
    if(time_flag==0)
    {
      transition_flag=false;
      rb_state=!rb_state;
    }
  }
  if(rb_state==0)
  {
    if(MPC_flag==true)
    {
      car_MPC_control();
    }
  }
    if(rb_state==1)
  {
    if(PID_flag==true)
    {
      car_PID_angle_control();
    }
  }
  if(tail_flag==true)
  {
    if(time_flag==0)
    {
      snake_tail=!snake_tail;
      my_delay(300); // 消抖300*5ms=1.5秒
    }
    if(snake_tail==true)
    {
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,40,200,200,250,10000);
    }
    else
    {
      FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,-40,200,200,250,10000);
    }
  }
}