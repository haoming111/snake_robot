#ifndef __MOVE_H
#define __MOVE_H

#include "main.h"
#include "lora.h"
#include "dm_motor_ctrl.h"

void stop();
void snake_straight();
void snake_back();
void snake_turn_left();
void snake_turn_right();
void snake_move_left();
void snake_move_right();
void car_move(float vx, float vy, float wz);
// void snake_to_car();
// void car_to_snake();

extern float speed_1,speed_2,speed_3,speed_4;

#endif
