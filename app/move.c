#include "move.h"

#define CAR_H 1.0f  // 轴距，前后两轴车轮中心之间的距离，单位：m
#define CAR_W 1.0f  // 轮距，左右两侧车轮中心之间的距离，单位：m/

float speed_1=0,speed_2=0,speed_3=0,speed_4=0;

//头 1432 尾
void stop()
{
    speed_1  =0;
    speed_2  =0;
    speed_3  =0;
    speed_4  =0;
}

void snake_straight()
{
    speed_1 = -7;
    speed_2 = -7;
    speed_3 = 7;
    speed_4 = 7;
}
void snake_back()
{
    speed_1 = 7;
    speed_2 = -7;
    speed_3 = 7;
    speed_4 = -7;
}

void snake_turn_left()
{
    speed_1 = 5;
    speed_2 = 5;
    speed_3 = 5;
    speed_4 = 5;
}

void snake_turn_right()
{
   speed_1  =-5;
    speed_2 = -5;
    speed_3 = -5;
    speed_4 = -5;
}

void snake_move_left()
{
    speed_1 = 7;
    speed_2 = -7;
    speed_3 = -2;
    speed_4 = 2;
}

void snake_move_right()
{
    speed_1 = -7;
    speed_2 = 7;
    speed_3 = 2;
    speed_4 = -2;
}

/*
    Vx -> 机器人前后移动速度，前进为正，后退为负，单位：m/s
    Vy -> 机器人左右移动速度，左移为正，右移为负，单位：m/s
    Vz -> 机器人绕车体中心点旋转的角速度，左转为正，右转为负，单位：rad/s
*/
void car_move(float vx, float vy, float wz)
{
    const float turn_scale = (CAR_H * 0.5f) + (CAR_W * 0.5f);
    speed_1 = vx + vy + (wz * turn_scale);
    speed_2 = vx - vy + (wz * turn_scale);
    speed_3 = vx + vy - (wz * turn_scale);
    speed_4 = vx - vy - (wz * turn_scale);
}

// void snake_to_car()
// {
//     speed_1 = -7;
//     speed_2 = 7;
//     speed_3 = 2;
//     speed_4 = -2;
// }

// void car_to_snake()
// {
//     speed_1 = 7;
//     speed_2 = -7;
//     speed_3 = -2;
//     speed_4 = 2;
// }
