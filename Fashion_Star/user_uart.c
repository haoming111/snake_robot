#include "user_uart.h"

uint8_t usart1SendBuf[USART_SEND_BUF_SIZE + 1];
uint8_t usart1RecvBuf[USART_RECV_BUF_SIZE + 1];
RingBufferTypeDef usart1SendRingBuf;
RingBufferTypeDef usart1RecvRingBuf;
Usart_DataTypeDef FSUS_usart3;
uint8_t rc1;

void User_Uart_Init(UART_HandleTypeDef *huartx)
{
	// 创建缓冲组
	RingBuffer_Init(&usart1SendRingBuf, USART_SEND_BUF_SIZE, usart1SendBuf);
	RingBuffer_Init(&usart1RecvRingBuf, USART_RECV_BUF_SIZE, usart1RecvBuf);
	// 初始化自定义用户串口结构体
	FSUS_usart3.recvBuf = &usart1RecvRingBuf;
	FSUS_usart3.sendBuf = &usart1SendRingBuf;
	FSUS_usart3.huartX = huartx;
	// 开启接收中断
	HAL_UART_Receive_IT(FSUS_usart3.huartX, (uint8_t *)&rc1, 1);
}
// 发送数据
void Usart_SendAll(Usart_DataTypeDef *usart)
{
	uint8_t value;
	while (RingBuffer_GetByteUsed(usart->sendBuf))
	{
		value = RingBuffer_Pop(usart->sendBuf);
		HAL_UART_Transmit(usart->huartX, &value, 1, 1);
	}
}
