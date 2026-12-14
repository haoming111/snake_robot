/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "music.h"
#include "bsp_can.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"

#include "user_uart.h"
#include "ring_buffer.h"
#include "fashion_star_uart_servo.h"

#include "ros_comm.h"

#include "OLED.h"
#include "lora.h"
#include "imu.h"

#include "move.h"

uint8_t uart4_rx_byte;        // 单字节接收
char uart4_rx_buf[20];        // 接收缓存 Lora 9600
uint8_t uart4_rx_cnt = 0;     // 接收计数

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void DM_enbal(void);
void FS_Init(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM3_Init();
  MX_TIM12_Init();
  MX_UART8_Init();
  MX_UART7_Init();
  MX_CAN1_Init();
  MX_USART6_UART_Init();
  MX_SPI5_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  Music_Play(1);

  bsp_can_init();
  dm_motor_init();
  DM_enbal();

  User_Uart_Init(&huart6);//初始化串口6,用于总线舵机通信
  HAL_UART_Receive_DMA(&huart8, &uart4_rx_byte, 1);//lora接收DMA
  // ROS_Comm_Init();//ROS串口7 DMA接收初始化

  FS_Init();
  IMU_Init();
  HAL_TIM_Base_Start_IT(&htim3);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // ROS_Send_Odom_Imu();
    // IMU_OLED_ShowAngles();
    move_control();
    Remote_control();
    action();
    // /* 左大按键 */
		// OLED_ShowNum(1,1,Lora_Data.key[0],1);
		// OLED_ShowNum(1,5,Lora_Data.key[1],1);    
		// OLED_ShowNum(1,9,Lora_Data.key[2],1);
		// OLED_ShowNum(1,14,Lora_Data.key[3],1);

		// /* 右大按键 */
		// OLED_ShowNum(2,1,Lora_Data.key[4],1);
		// OLED_ShowNum(2,5,Lora_Data.key[5],1);    
		// OLED_ShowNum(2,9,Lora_Data.key[6],1);
		// OLED_ShowNum(2,14,Lora_Data.key[7],1);

		// /* 左上按键 */
		// OLED_ShowNum(3,1,Lora_Data.key[8],1);
		// OLED_ShowNum(3,5,Lora_Data.key[9],1);

		// /* 右上按键 */
		// OLED_ShowNum(3,9,Lora_Data.key[10],1);
		// OLED_ShowNum(3,14,Lora_Data.key[11],1);

		// /* 摇杆按键 */
		// OLED_ShowNum(4,1,Lora_Data.key[12],1);
		// OLED_ShowNum(4,5,Lora_Data.key[13],1);
				
		// /* 四路摇杆数据显示 */       
		// OLED_ShowNum(4,9,(int16_t)Lora_Data.adc[0],3);	
		// OLED_ShowNum(4,14,(int16_t)Lora_Data.adc[2],3);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void DM_enbal(void)
{
  for (int i = Motor1; i <= Motor4; ++i)
  {
    write_motor_data(motor[i].id, 10, spd_mode, 0, 0, 0);
    HAL_Delay(100);
    save_motor_data(motor[i].id, 10);
    HAL_Delay(100);
    dm_motor_enable(&hcan1, &motor[i]);
    HAL_Delay(100);
  }
}

void FS_Init(void)
{
  rb_state=0;

  OLED_ShowString(3,1,"O");
  HAL_Delay(1000);
  FSUS_StopOnControlMode(&FSUS_usart3,1,0,0);//初始化，先停止舵机，再重置圈数
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,2,0,0);
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,3,0,0);
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,4,0,0);
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,5,0,0);
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,6,0,0);
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,7,0,0);
  HAL_Delay(10);
  FSUS_StopOnControlMode(&FSUS_usart3,8,0,0);
  HAL_Delay(10);

  FSUS_ServoAngleReset(&FSUS_usart3,1);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,2);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,3);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,4);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,5);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,5);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,6);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,7);
  HAL_Delay(10);
  FSUS_ServoAngleReset(&FSUS_usart3,8);
  HAL_Delay(1000);

  
  FSUS_SetServoAngleByVelocity(&FSUS_usart3,4,0,80,20,20,0);
  FSUS_SetServoAngleByVelocity(&FSUS_usart3,5,0,80,20,20,0);
  FSUS_SetServoAngleByVelocity(&FSUS_usart3,7,0,80,20,20,0);
  FSUS_SetServoAngleByVelocity(&FSUS_usart3,8,0,80,20,20,0);
  if(rb_state==0)
  {
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,40,80,200,250,0);
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,-40,80,200,250,0);
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,90,80,200,250,0);
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,85,80,200,250,0); 
  }
  else
  {
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,6,0,80,200,250,0);
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,2,0,80,200,250,0);
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,3,0,80,200,250,0);
    FSUS_SetServoAngleByVelocity(&FSUS_usart3,1,0,80,200,250,0);  
  }
  OLED_ShowString(3,2,"K");
  OLED_Clear();
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
