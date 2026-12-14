#ifndef __ALGORITHM_H
#define __ALGORITHM_H

#include "main.h"
#include "IMU.h"
#include "fashion_star_uart_servo.h"

void car_MPC_control(void);
void car_PID_angle_control(void);
void car_PID_position_control(void);

extern float out_g, Target_g;

#endif
