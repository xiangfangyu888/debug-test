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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include <string.h>
#include <stdio.h>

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
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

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
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();

  /* I2C鑷锛氬湴鍧€/鎺ョ嚎鏈夐棶棰樻椂鐢≒C13闂伅鎻愮ず锛屽苟閫氳繃涓插彛杈撳嚭鍘熷洜
   * 涓插彛绾胯鎺ュ湪 PB6(TX)/PB7(RX) 涓婃墠鐪嬪緱鍒拌緭鍑?
   * 鎱㈤棯3娆?= I2C鍦板潃涓嶅锛屽揩闂?0娆?= 灞忔病鏈夊簲绛旓紙鏌ユ帴绾?涓婃媺/渚涚數锛?
   */
  OLED_Diagnose();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  int cursor = 0;
  int x = 0;
  int32_t a = 0;
  GPIO_PinState last_key1 = GPIO_PIN_SET;
  GPIO_PinState last_key2 = GPIO_PIN_SET;
  back:
      last_key1 = GPIO_PIN_SET;
      last_key2 = GPIO_PIN_SET;
      a = 0;

	  while (1)
		{
		  GPIO_PinState key1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);

		  if(key1 == GPIO_PIN_RESET && last_key1 == GPIO_PIN_SET)
		  {
			  HAL_Delay(40);
			  if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
			  {
				  cursor++;
				  if(cursor > 3)
				  {
					  cursor = 0;
				  }
				  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
			  }
			  last_key1 = GPIO_PIN_RESET;
		  }
		  else if(key1 == GPIO_PIN_SET)
		  {
			  last_key1 = GPIO_PIN_SET;
		  }
		  GPIO_PinState key2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);

		  if(key2 == GPIO_PIN_RESET && last_key2 == GPIO_PIN_SET)
		  {
			  HAL_Delay(40);
			  if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
			  {
				  cursor--;
				  if(cursor < 0)
				  {
					  cursor = 3;
				  }
				  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
			  }
					last_key2 = GPIO_PIN_RESET;
		  }
		  else if(key2 == GPIO_PIN_SET)
		  {
			  last_key2 = GPIO_PIN_SET;
		  }

		  OLED_Clear();
		  OLED_ShowString(10,1,"LED Control");
		  OLED_ShowString(10,3,"Information");
		  OLED_ShowString(10,5,"Line Follow");
		  OLED_ShowString(10,7,"Extension");

		  if(cursor == 0)
		  {
			  OLED_ShowString(0, 1, ">");
		  }
		  else if(cursor == 1)
		  {
			  OLED_ShowString(0, 3, ">");
		  }
		  else if(cursor == 2)
		  {
			  OLED_ShowString(0, 5, ">");
		  }
		  else if(cursor == 3)
		  {
			  OLED_ShowString(0, 7, ">");
		  }
		  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET)
		  {
			  if (cursor == 0)
			  {
				  while(1)
				  {
					  if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }

					  }
					  OLED_Clear();
					  OLED_ShowString(1,1,"mode1");
					  OLED_ShowString(1,3,"mode2");
					  OLED_ShowString(1,5,"LED1:off");
					  OLED_ShowString(1,7,"LED2:off");

									  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
									  {
										  HAL_Delay(40);
										  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
										  {
											  while (1)
											  {
												  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
												  {
													  HAL_Delay(40);
													  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
														  {
														  	  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
														  	  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_4);
														  	  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET)
														  	  {
														  		  	OLED_Clear();
														  			OLED_ShowString(1,1,"mode1");
														  			OLED_ShowString(1,3,"mode2");
														  			OLED_ShowString(1,5,"LED1:on");
														  			OLED_ShowString(1,7,"LED2:on");
														  			OLED_Update();
														  	  }
														  	  else
														  	  {
														  		  OLED_Clear();
														  		  OLED_ShowString(1,1,"mode1");
														  		  OLED_ShowString(1,3,"mode2");
														  		  OLED_ShowString(1,5,"LED1:off");
														  		  OLED_ShowString(1,7,"LED2:off");
														  		  OLED_Update();

														  	  }
														  }
												  }
												  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
												  {
													  HAL_Delay(40);
													  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
													  {
														  x = 1;
														  break;
													  }

											      }
										      }
										  }
									  }

									  if (x == 1 )
									  {

											HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3,GPIO_PIN_RESET);
											HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4,GPIO_PIN_RESET);
											int blink_last = HAL_GetTick();
											int blinking = 0;
											while(1)
											{
												if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
												{
													HAL_Delay(20);
													if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
													{
														HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3,GPIO_PIN_RESET);
														HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4,GPIO_PIN_RESET);
														goto back;
													}
												}
												if (HAL_GetTick()-blink_last >= 1000)
												{
													blink_last = HAL_GetTick();
													blinking = !blinking;
													if (blinking)
													{
														HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
														HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
														OLED_Clear();
														OLED_ShowString(1,1,"mode1");
														OLED_ShowString(1,3,"mode2");
														OLED_ShowString(1,5,"LED1:on");
														OLED_ShowString(1,7,"LED2:off");
														OLED_Update();
													}
													else
													{
														HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
														HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
														OLED_Clear();
														OLED_ShowString(1,1,"mode1");
														OLED_ShowString(1,3,"mode2");
														OLED_ShowString(1,5,"LED1:off");
														OLED_ShowString(1,7,"LED2:on");
														OLED_Update();
													}
												}
											}
									  }
					  OLED_Update();

				  }



			  }
			  else if (cursor == 1)
			  {
				  while (1)
				  {

					  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }
					  }

					  OLED_Clear();
					  OLED_ShowString(1,1,"xiangfangyu");
					  OLED_ShowString(1,3,"32602377");
					  OLED_ShowString(1,5,"a = ");
					  OLED_Number(25,5,a);
					  OLED_Update();
					  uint8_t  data;
					  int fu = 0;
					  int sum = 0;
					  char order[20] = {0};
					  int i = 0;
					  int T = 0;
					  while(HAL_UART_Receive(&huart1,&data,1,200)==HAL_OK)
					  {

							  if (data>='0' && data<='9' )
							  {
								  sum = sum*10 + (data - '0');
								  if (fu == 1 && T == 0 )
								  {
									  a = -sum;
									  sum = -sum;
									  T = 1;
								  }
								  else
								  {
									  a = sum;
								  }
							  }
							  else if (data == '-')
							  {
								  fu = 1;
							  }
							  else
							  {
								  order[i] = data;
								  i++;
							  }
					  }
					  while (1)
					  {
						  order[5] = '\0';

						  if (strcmp((char *)order,"GET A") == 0)
						  {
							  sprintf(order,"%ld\r\n",(long)a);
							  HAL_UART_Transmit(&huart1,(uint8_t *)order,strlen(order),HAL_MAX_DELAY);
							  break;
						  }
						  if (order[0] == 0)
						  {
							  break;
						  }
					  }








			  }

		   }
			  else if (cursor == 2)
			  {
				  while (1)
				  {
					  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }
					  }
					  OLED_Clear();
					  OLED_ShowString(1,1,"Line Follow");
					  OLED_ShowString(1,3,"S1:");
					  OLED_ShowString(1,5,"S2:");
					  OLED_ShowString(1,7,"S3:");
					  OLED_Update();
				  }
			  }
			  else if (cursor == 3)
			  {
				  while (1)
				  {
					  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
						  {
							  goto back;
						  }
					  }
					  OLED_Clear();
					  OLED_ShowString(1,1,"Extension");
					  OLED_ShowString(1,3,"Setting");
					  OLED_ShowString(1,5,"Remote");
					  OLED_ShowString(1,7,"About");
					  OLED_Update();
				  }
			  }
		  }
		   OLED_Update();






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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
