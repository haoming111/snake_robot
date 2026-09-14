#ifndef __IMU_H__
#define __IMU_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t mag_raw[3];
    float accel_g[3];
    float gyro_dps[3];
    float mag_uT[3];
    float angle_deg[3];
    float heading_deg;
    float temp_c;
    uint8_t chip_id;
    uint8_t mag_chip_id;
    bool online;
    bool mag_online;
} IMU_Data_t;

bool IMU_Init(void);
void IMU_TimerCallback(void);
void IMU_OLED_ShowAngles(void);
const IMU_Data_t *IMU_GetData(void);

#define IMU_CS_Pin GPIO_PIN_6
#define IMU_CS_GPIO_Port GPIOF
#define IMU_SCK_Pin GPIO_PIN_7
#define IMU_SCK_GPIO_Port GPIOF
#define IMU_MISO_Pin GPIO_PIN_8
#define IMU_MISO_GPIO_Port GPIOF
#define IMU_MOSI_Pin GPIO_PIN_9
#define IMU_MOSI_GPIO_Port GPIOF
#define IMU_INT_Pin GPIO_PIN_8
#define IMU_INT_GPIO_Port GPIOB
#define MAG_RST_Pin GPIO_PIN_2
#define MAG_RST_GPIO_Port GPIOE
#define MAG_INT_Pin GPIO_PIN_3
#define MAG_INT_GPIO_Port GPIOE

#endif
