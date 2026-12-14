#ifndef __MOVE_H
#define __MOVE_H

#include "main.h"
#include "lora.h"
#include "dm_motor_ctrl.h"
#include "fashion_star_uart_servo.h"
#include "interrupt.h"
#include "algorithm.h"

#define CAR_H 1.0f  // 轴距，前后两轴车轮中心之间的距离，单位：m
#define CAR_W 1.0f  // 轮距，左右两侧车轮中心之间的距离，单位：m/
#define SNAKE_H 1.0f  // 蛇形的高度，单位：m
#define SNAKE_W 1.0f  // 蛇形的宽度，单位：m

void car_move(float vx, float vy, float wz);
void snake_move(float vx, float vy, float wz);
void Remote_control(void);
void move_control(void);
void action(void);

extern float speed_1,speed_2,speed_3,speed_4;
extern uint8_t rb_state;
#endif
