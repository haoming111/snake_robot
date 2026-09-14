#include "lora.h"

/* 状态机定义 */
typedef enum
{
    LORA_WAIT_HEAD = 0,
    LORA_RECEIVING,
    LORA_WAIT_TAIL
} Lora_State_e;

static Lora_State_e lora_state = LORA_WAIT_HEAD;

/* 接收缓存 */
static uint8_t lora_buf[LORA_DATA_LEN];
static uint8_t lora_index = 0;

/* 对外数据 */
Lora_Data_t Lora_Data;
uint8_t Lora_NewDataFlag = 0;

/**
 * @brief  单字节接收解析（状态机）
 */
void Lora_Receive_Byte(uint8_t byte)
{
    switch(lora_state)
    {
        case LORA_WAIT_HEAD:
        {
            if(byte == 0x30)   // 包头
            {
                lora_index = 0;
                lora_state = LORA_RECEIVING;
            }
        }
        break;

        case LORA_RECEIVING:
        {
            lora_buf[lora_index++] = byte;

            if(lora_index >= LORA_DATA_LEN)
            {
                lora_state = LORA_WAIT_TAIL;
            }
        }
        break;

        case LORA_WAIT_TAIL:
        {
            if(byte == 0x40)   // 包尾
            {
                /* 数据解析 */
                for(uint8_t i = 0; i < 4; i++)
                {
                    Lora_Data.adc[i] = (int8_t)lora_buf[i];
                }

                for(uint8_t i = 0; i < 14; i++)
                {
                    Lora_Data.key[i] = (int8_t)lora_buf[i + 4];
                }

                Lora_NewDataFlag = 1;   // 标志位
            }

            /* 无论对错都复位（防止错位卡死） */
            lora_state = LORA_WAIT_HEAD;
        }
        break;

        default:
            lora_state = LORA_WAIT_HEAD;
        break;
    }
}
