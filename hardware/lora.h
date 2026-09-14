#ifndef __LORA_H
#define __LORA_H

#include "main.h"
#include <stdint.h>

/* 数据长度 */
#define LORA_DATA_LEN   18

/* 数据结构体 */
typedef struct
{
    int8_t adc[4];        
    int8_t key[14];         
} Lora_Data_t;

/* 对外数据 */
extern Lora_Data_t Lora_Data;
extern uint8_t Lora_NewDataFlag;

/* 接收函数（中断里调用） */
void Lora_Receive_Byte(uint8_t byte);

#endif
