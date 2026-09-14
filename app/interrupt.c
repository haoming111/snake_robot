#include "interrupt.h"
#include "can.h"
#include "dm_motor_ctrl.h"
#include "OLED.h"
#include <stdlib.h>
#include "lora.h"
#include "user_uart.h"
// #include "ros_comm.h"
#include "imu.h"

extern uint8_t rc1;//舵机通信
JY62_GetData IMU;

uint8_t jy_rx_data;	

// extern uint32_t measure_Buf[];   
// extern uint8_t  measure_Cnt;   
// extern float Targer_X;

// extern UART_HandleTypeDef huart3;
// extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart8;

// extern TIM_HandleTypeDef htim1;
// extern TIM_HandleTypeDef htim2;
// extern TIM_HandleTypeDef htim3;
// extern TIM_HandleTypeDef htim5;

//LORA接收相关变量
extern uint8_t uart4_rx_byte;        // 单字节接收
extern char uart4_rx_buf[20];        // 接收缓存
extern uint8_t uart4_rx_cnt;     // 接收计数

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)// 5ms
{
  /* USER CODE BEGIN Callback 0 */
  if (htim->Instance == TIM3) 
  {
    //陀螺仪数据更新
    IMU_TimerCallback();
    //陀螺仪数据更新

    //电机数据发送
    static uint8_t motor_index = 0;
    dm_motor_ctrl_send(&hcan1, &motor[motor_index]);
    motor_index++;
    if(motor_index >= 4) 
    {
        motor_index = 0;
    }
    //电机数据发送

    // 发送给ROS端
    // ROS_Odom_Update5ms();
    // ROS_Command_TimeoutCheck5ms();
    // static uint8_t ros_tx_divider = 0;
    // ros_tx_divider++;
    // if(ros_tx_divider >= 20) 
    // {
    //     ros_tx_divider = 0;
    //     ros_tx_pending = 1;
    // }
    // 发送给ROS端
  }
}


// uint16_t uart3_rxbuff;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
		uint8_t ucTemp;
	if (huart->Instance == FSUS_usart3.huartX->Instance)//舵机通信
	{
		ucTemp = rc1;
		RingBuffer_Push(FSUS_usart3.recvBuf, ucTemp);// 接收到数据放入缓冲区，不在中断具体处理数据
		HAL_UART_Receive_IT(FSUS_usart3.huartX, (uint8_t *)&rc1, 1);
	}
		if (huart->Instance == UART8)
	{
		/* ======= LoRa 接收（替换原蓝牙逻辑）======= */

		Lora_Receive_Byte(uart4_rx_byte);

		/* 如果收到一帧完整数据 */
		if(Lora_NewDataFlag)
		{
			Lora_NewDataFlag = 0;

			/* 兼容你原来的变量 bt_value（可选） */
			/* 这里随便给一个，比如第一个摇杆 */
			//  bt_value = Lora_Data.adc[0];
		}

		/* 继续接收 */
		HAL_UART_Receive_DMA(&huart8, &uart4_rx_byte, 1);
	}
		                                     
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == UART7)
    {
        // ROS_Uart7_RxEventCallback(Size);
    }
}
