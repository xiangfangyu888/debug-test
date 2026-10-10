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
typedef enum  /*状态机*/
{
    LOST_LINE,
    LINE_FOLLOW,
    TURN,
    FINISH
} State;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  OLED_Diagnose();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

  int cursor = 0;  /*主菜单光标*/
  int x = 0;
  int32_t a = 0;
  int cursor1 = 0; /*循迹菜单光标*/

  int gpio_pin[5] = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_3, GPIO_PIN_4};
  int sensor[5] = {0};/*传感器数据*/
  float error = 0;
  int Kp = 100;
  int steer = 0;
  int MOTOR_BIAS = 20;/*电机差速补偿*/
  int left = 0, right = 0;
  int BASE_SPEED = 500;
  int low_speed = 200;
  int TIMEOUT = 2000;
  State state = LINE_FOLLOW;
  int is_lost = 0;
  int lost_start_time = 0;
  int started = 0;
  int start_time = 0,end_time = 0,gap_time = 0;
  GPIO_PinState last_key1 = GPIO_PIN_SET;
  GPIO_PinState last_key2 = GPIO_PIN_SET;

  void Stop()  /*停止*/
  {
    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,0);
    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,0);
  }
  void LeftMotor_Forward()  /*左轮前进*/
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  void RightMotor_Forward()   /*右轮前进*/
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
  }
  /*读取传感器数据*/
  void Read_Sensor(int sensor[5])
  {
    for (int i = 0; i < 5 ; i++)
    {
      sensor[i] = HAL_GPIO_ReadPin(GPIOA,gpio_pin[i]);
    }
  }
  /*计算偏差*/
  float Calculate_Error()
  {
    int weight[5] = {-2,-1,0,1,2};
    int sum = 0;
    int num = 0;
    for (int i = 0;i < 5;i++)
    {
      if (sensor[i] == 0)
      {
        sum += weight[i];
        num++;
      }
    }
    if (num == 0)
    {
      return 300;
    }
    error = sum*100/num;
    return error;
  }
  back:
      last_key1 = GPIO_PIN_SET;
      last_key2 = GPIO_PIN_SET;
      a = 0;
      cursor = 0;      /*重置光标*/
      cursor1 = 0;
	  while (1)
		{
		  GPIO_PinState key1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);

		  if(key1 == GPIO_PIN_RESET && last_key1 == GPIO_PIN_SET)
		  {
			  HAL_Delay(40);
			  if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
			  {
				  cursor++;          /*按下按键1光标下移*/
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
				  cursor--;        /*按下按键2光标上移*/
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
		  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)    /*按下按键3进入子菜单*/
		  {
			  if (cursor == 0)   /*子菜单1：led*/
			  {
				  while(1)
				  {
					  if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)    /*按下按键4返回主菜单*/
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
										  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);    /*按下按键1两灯状态反转*/
										  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_4);
										  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET)
										  {
											  OLED_Clear();
											  OLED_ShowString(1,1,"mode1");
											  OLED_ShowString(1,3,"mode2");
											  OLED_ShowString(1,5,"LED1:off");
											  OLED_ShowString(1,7,"LED2:off");
											  OLED_Update();
											  }
										  else
										  {
											  OLED_Clear();
											  OLED_ShowString(1,1,"mode1");
											  OLED_ShowString(1,3,"mode2");
											  OLED_ShowString(1,5,"LED1:on");
											  OLED_ShowString(1,7,"LED2:on");
											  OLED_Update();

											  }
									  }
								  }
								  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)     /*按下按键2，退出循环，进入两灯交替闪烁*/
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
							  if (HAL_GetTick()-blink_last >= 1000)     /*通过gettick（）实现交替闪烁*/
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
			  else if (cursor == 1)      /*子菜单2：uart数据通信*/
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
					  int fu = 0;    /*正负号判断*/
					  int sum = 0;
					  char order[20] = {0};    /*存储get a命令*/
					  int i = 0;
					  int T = 0;
					  while(HAL_UART_Receive(&huart1,&data,1,200)==HAL_OK)   /*200ms内没接收到数据则判断为发送结束*/
					  {

							  if (data>='0' && data<='9' )    /*输入的是数字*/
							  {
								  sum = sum*10 + (data - '0');     /*字符转换为整形*/
								  if (fu == 1 && T == 0 )    /*为负数*/
								  {
									  a = -sum;
									  sum = -sum;
									  T = 1;
								  }
								  else       /*为正数*/
								  {
									  a = sum;
								  }
							  }
							  else if (data == '-')
							  {
								  fu = 1;
							  }
							  else     /*输入的是命令*/
							  {
								  order[i] = data;
								  i++;
							  }
					  }
					  while (1)
					  {
						  order[5] = '\0';

						  if (strcmp((char *)order,"GET A") == 0)  /*若命令为get a*/
						  {
							  sprintf(order,"%ld\r\n",a);   /*把a转换为字符串放入数组order中*/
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
			  else if (cursor == 2)   /*子菜单3：循迹*/
			  {
				  GPIO_PinState last_lf_key1 = GPIO_PIN_SET;
				  GPIO_PinState last_lf_key2 = GPIO_PIN_SET;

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

					  GPIO_PinState lf_key1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9);

					  if (lf_key1 == GPIO_PIN_RESET && last_lf_key1 == GPIO_PIN_SET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET)
						  {
							  cursor1++;
							  if (cursor1 > 2)
							  {
								  cursor1 = 0;
							  }
							  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
						  }
						  last_lf_key1 = GPIO_PIN_RESET;
					  }
					  else if (lf_key1 == GPIO_PIN_SET)
					  {
						  last_lf_key1 = GPIO_PIN_SET;
					  }

					  GPIO_PinState lf_key2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8);

					  if (lf_key2 == GPIO_PIN_RESET && last_lf_key2 == GPIO_PIN_SET)
					  {
						  HAL_Delay(40);
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET)
						  {
							  cursor1--;
							  if (cursor1 < 0)
							  {
								  cursor1 = 2;
							  }
							  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
						  }
						  last_lf_key2 = GPIO_PIN_RESET;
					  }
					  else if (lf_key2 == GPIO_PIN_SET)
					  {
						  last_lf_key2 = GPIO_PIN_SET;
					  }
back2:
					  OLED_Clear();
					  OLED_ShowString(1, 1, "Line Follow");
					  OLED_ShowString(10, 3, "Mode1");
					  OLED_ShowString(10, 5, "Mode2");
					  OLED_ShowString(10, 7, "Mode3");

					  if (cursor1 == 0)
					  {
						  OLED_ShowString(0, 3, ">");
					  }
					  else if (cursor1 == 1)
					  {
						  OLED_ShowString(0, 5, ">");
					  }
					  else if (cursor1 == 2)
					  {
						  OLED_ShowString(0, 7, ">");
					  }

					  OLED_Update();
					  while (1)
					  {
						  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
						  {
							  HAL_Delay(100);
							  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET)
							  {
								  if (cursor1 == 0)   /*选择mode1*/
								  {
									  while (1)
									  {
										  Read_Sensor(sensor);

										  OLED_Clear();
										  OLED_ShowString(0, 0, "out1:");
										  OLED_ShowString(0, 2, "out2:");
										  OLED_ShowString(0, 4, "out3:");
										  OLED_ShowString(0, 6, "out4:");
										  OLED_ShowString(50, 0, "out5:");

										  OLED_Number(40, 0, sensor[0]);
										  OLED_Number(40, 2, sensor[1]);
										  OLED_Number(40, 4, sensor[2]);
										  OLED_Number(40, 6, sensor[3]);
										  OLED_Number(90, 0, sensor[4]);
										  OLED_Update();

										  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
										  {
											  HAL_Delay(40);
											  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET)
											  {
												  goto back2;
											  }
										  }
									  }

								  }
								  if (cursor1 == 1 )    /*选择mode2*/
								  {
									  while(1)
									  {
										  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);   /*蜂鸣器响一声*/
										  HAL_Delay(500);
										  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_RESET);

										  Read_Sensor(sensor);

										  error = Calculate_Error()/100;

										  if (sensor[0] == 0 && sensor[1] == 0 && sensor[2] == 0 && sensor[3] == 0 && sensor[4] == 0 && started == 1)
										  {
											  state = FINISH;
											  started = 0;
											  end_time=HAL_GetTick();
											  gap_time =end_time-start_time;
											  OLED_ShowString(30,5,"Time:");
											  OLED_Number(70,5,gap_time);
											  break;
										  }
										  else if (error >= 3)
										  {
										  state = LOST_LINE;
										  }
										  else if (error >= 2 || error <= -2)
										  {
										  state = TURN;
										  }
										  else
										  {
										  if (started == 0)
										  {
										  start_time = HAL_GetTick();
										  }
										  started = 1;
										  state = LINE_FOLLOW;
										  }
										  switch (state)
										  {
										  case LINE_FOLLOW:
										  is_lost = 0;

										  LeftMotor_Forward();
										  RightMotor_Forward();

										  steer = (int)(Kp * error);

										  left = BASE_SPEED - MOTOR_BIAS + steer;
										  right = BASE_SPEED + MOTOR_BIAS - steer;

										  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,left);
										  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,right);
										  break;
										  case LOST_LINE:                    /*丢线处理*/
										  LeftMotor_Forward();
										  RightMotor_Forward();

										  if (is_lost == 0)
										  {
										  is_lost = 1;
										  lost_start_time = HAL_GetTick();
										  }
										  if (HAL_GetTick()-lost_start_time > TIMEOUT)    /*脱线*/
										  {
										  Stop();
										  }
										  else     /*断路低速行驶*/
										  {
										  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,low_speed);
										  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,low_speed);
										  }
										  break;
										  case TURN:    /*折线处理*/
										  is_lost = 0;
										  LeftMotor_Forward();
										  RightMotor_Forward();

										  steer = Kp * error;

										  left = low_speed - MOTOR_BIAS + steer;
										  right = low_speed + MOTOR_BIAS - steer;

										  if (left < 0)
										  {
										  left = 0;
										  }                             /*限速*/
										  if (right < 0)
										  {
										  right = 0;
										  }

										  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,left);
										  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,right);
										  break;
										  case FINISH:
										  Stop();

									  }
								  }
								  }
								  if (cursor1 == 2)    /*选择mode3*/
								  {
									  while(1)
									  {
										  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);   /*蜂鸣器响一声*/
										  HAL_Delay(500);
										  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_RESET);

										  Read_Sensor(sensor);

										  error = Calculate_Error()/100;

										  if (sensor[0] == 0 && sensor[1] == 0 && sensor[2] == 0 && sensor[3] == 0 && sensor[4] == 0 && started == 2)
										  {
											  state = FINISH;
											  started = 0;
											  break;
										  }
										  else if (sensor[0] == 0 && sensor[1] == 0 && sensor[2] == 0 && sensor[3] == 0 && sensor[4] == 0 && started == 1)
										  {
											  started = 2;
											  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);   /*蜂鸣器响一声*/
											  HAL_Delay(100);
											  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_RESET);

										  }
										  else if (error >= 3)
										  {
											  state = LOST_LINE;
										  }
										  else if (error >= 2 || error <= -2)
										  {
											  state = TURN;
										  }
										  else
										  {
											  if(started == 0)
											  {
												  started = 1;
											  }
											  state = LINE_FOLLOW;
										  }
										  switch (state)
										  {
											  case LINE_FOLLOW:
											  is_lost = 0;

											  LeftMotor_Forward();
											  RightMotor_Forward();

											  steer = (int)(Kp * error);

											  left = BASE_SPEED - MOTOR_BIAS + steer;
											  right = BASE_SPEED + MOTOR_BIAS - steer;

											  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,left);
											  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,right);
											  break;
											  case LOST_LINE:                    /*丢线处理*/
											  LeftMotor_Forward();
											  RightMotor_Forward();

											  if (is_lost == 0)
											  {
												  is_lost = 1;
												  lost_start_time = HAL_GetTick();
											  }
											  if (HAL_GetTick()-lost_start_time > TIMEOUT)    /*脱线*/
											  {
												  Stop();
											  }
											  else     /*断路低速行驶*/
											  {
												  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,low_speed);
												  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,low_speed);
											  }
											  break;
											  case TURN:    /*折线处理*/
											  is_lost = 0;
											  LeftMotor_Forward();
											  RightMotor_Forward();

											  steer = Kp * error;

											  left = low_speed - MOTOR_BIAS + steer;
											  right = low_speed + MOTOR_BIAS - steer;

											  if (left < 0)
											  {
												  left = 0;
											  }                             /*限速*/
											  if (right < 0)
											  {
												  right = 0;
											  }

											  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,left);
											  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,right);
											  break;
											  case FINISH:
											  Stop();
										  }



									  }

								  }
							  }
						  }


					  }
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA2 PA3
                           PA4 PA8 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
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
