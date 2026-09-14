#ifndef _INTERRUPT_H_
#define _INTERRUPT_H_

#include "main.h"
#include "stdbool.h"
struct keys
{
	bool key_sta;
	bool sin_flag;
	bool long_flag;
	unsigned char key_jude;
	unsigned int key_time;
};
typedef struct
{
		float Angle[3];		/* 三轴角度 */
		float Accel[3];		/* 三轴加速度 */
		float Gyro[3];		/* 三轴角速度 */
		
}JY62_GetData;

extern JY62_GetData IMU;

#endif
