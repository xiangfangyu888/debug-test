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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 循迹状态机 */
typedef enum
{
    LOST_LINE,      /*丢线*/
    LINE_FOLLOW,    /*正常沿线行驶*/
    TURN,           /*折线/缓弯*/
    Right_Turn,     /*直角弯*/          /*十字*/
	FINISH          /*终点停车*/
} State;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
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
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  int gpio_pin[5] = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_3, GPIO_PIN_4};
  int sensor[5] = {0};
  float error = 0;
  float last_error = 0;
  int Kp = 25, Kd = 1800;
  float D_FILTER = 0.7f;         /* 微分低通系数：0.7=强滤波(推荐)；0=不滤波(会在传感器边界抖动) */
  int steer = 0;
  int MOTOR_BIAS = 20;
  int DEAD_PWM = 200;            /* 电机死区补偿：实测"轮子刚开始转"的 PWM 值 */
  int TURN_BOOST = 150;          /* 大偏差时最多额外加多少差速*/
  int TURN_BOOST_K = 240;
  int left = 0, right = 0;
  int BASE_SPEED = 300;
  int low_speed = 150;
  State state = LINE_FOLLOW;
  int started = 0;
  float derivative = 0;
  int last_dir = 0;             /* 最后一次看到线时偏向哪边：-1 左, +1 右, 0 居中 */
  int in_black = 0;              /*当前是否正处于全黑区*/
  int black_episodes = 0;        /* 已经过了几个十字*/
  int white_cnt = 0;             /* 连续"五路全白"的帧数 */
  int WHITE_HOLD = 20;           /* 连续全白超过 20 帧(200ms)才算真脱线 */
  /* ---- 直角弯参数（按实车标定）---- */
  int TURN_TIME = 600;               /*最长转弯时长*/
  int TURN_MIN  = 80;                /*最短转弯时长*/
  int TURN_FAST = 500;               /*转弯时外侧轮速度*/
  int TURN_SLOW = 0;                 /*转弯时内侧轮速度*/
  int turning = 0;                   /* 正在过直角弯 */
  int turn_dir = 0;                  /* -1 = 向左转, +1 = 向右转 */
  uint32_t turn_start_time = 0;      /* 进入直角弯的时刻 */

  void Stop()
  {
	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,0);
  }
  /* 输出电机：非零指令先加一个死区(否则小修正推不动轮子)，再限幅；0 保持 0(真正停下) */
  void Set_Motor(int l, int r)
  {
	  if (l > 0) l += DEAD_PWM;
	  if (r > 0) r += DEAD_PWM;
	  if (l < 0) l = 0;
	  if (l > 999) l = 999;
	  if (r < 0) r = 0;
	  if (r > 999) r = 999;
	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,l);
	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,r);
  }
  void LeftMotor_Forward()
  {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  void RightMotor_Forward()
  {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
  }
  void LeftMotor_Back()
  {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
  }
  void RightMotor_Back()
  {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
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
	  int wmin = 99, wmax = -99;         /* 压线探头里最左/最右的权重 */

	  for (int i = 0;i < 5;i++)
	  {
		  if (sensor[i] == 0)
		  {
			  sum += weight[i];
			  num++;
			  if (weight[i] < wmin) wmin = weight[i];
			  if (weight[i] > wmax) wmax = weight[i];
		  }
	  }

	  if (num == 0)
	  {
		  /* 线正好夹在两个探头之间时会短暂全白：这段时间先沿用上一次的偏差继续走，
		     连续全白超过 WHITE_HOLD 帧才当成真的脱线 */
		  if (white_cnt < WHITE_HOLD)
		  {
			  return (int)(last_error * 100);
		  }
		  return 300;                    /* 真脱线：丢线哨兵(×100) */
	  }
	  if (num == 5)
	  {
		  return 0;                      /* 五路全黑：十字/停止线，视为正中 */
	  }
	  /* 3 个以上压线且全部偏向同一侧(直角弯/大折角)：
	     取最外侧那个探头的权重。用平均值会被黑区重心拉回中间，
	     例如 00011 平均只有 -1.0，这里给满 -2.0 */
	  if (num >= 3 && (wmin >= 0 || wmax <= 0))
	  {
		  error = ((wmin < 0) ? wmin : wmax) * 100;
		  return error;
	  }

	  error = sum*100/num;               /* 其余情况保持加权平均(与原来一致) */
	  return error;
  }
  HAL_Delay(1000);



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  Read_Sensor(sensor);

	  int all_white = (sensor[0] == 1 && sensor[1] == 1 && sensor[2] == 1 && sensor[3] == 1 && sensor[4] == 1);
	  /* 压线探头个数。宽黑区(>=4 路)才算十字/停止线：
	     车头有偏航角时 5 路不可能同时压线，用"五路全黑"会永远测不到路口 */
	  int black_num = (sensor[0] == 0) + (sensor[1] == 0) + (sensor[2] == 0) + (sensor[3] == 0) + (sensor[4] == 0);
	  int wide_black = (black_num >= 4);
	  int hexagon = (sensor[0] == 0 && sensor[1] == 1 && sensor[2] == 1 && sensor[3] == 1 && sensor[4] == 0);

	  /* 连续全白计数：用来区分"线夹在两探头之间漏检"和"真的脱线" */
	  if (all_white)
	  {
		  if (white_cnt < 1000) white_cnt++;
	  }
	  else
	  {
		  white_cnt = 0;
	  }
	  int lost_line = (white_cnt >= WHITE_HOLD);

	  error = Calculate_Error()/100;

	  /* 微分项：先低通再交给 Kd。误差是量化跳变的(0/±0.5/±1)，
	     直接微分会被放大成大抖动，所以必须滤波，否则 Kd 一大车就抽 */
	  derivative = (error < 3.0f) ? (D_FILTER * derivative + (1.0f - D_FILTER) * (error - last_error)) : 0.0f;

	  /*直角弯：同一侧两个相邻探头一起压线 → 锁存方向，之后强制转一段时间。*/
	  if (turning == 0 && started == 1 && !wide_black)            /*直角弯判断*/
	  {
		  int left_two  = (sensor[0] == 0 && sensor[1] == 0);
		  int right_two = (sensor[3] == 0 && sensor[4] == 0);

		  if (left_two || right_two)
		  {
			  turning = 1;     /*开始转弯*/
			  turn_start_time = HAL_GetTick();    /*记录开始时间*/

			  if (left_two && !right_two)
			  {
				  turn_dir = -1;   /* 只有左边压线 → 向左转 */
			  }
			  else if (right_two && !left_two)
			  {
				  turn_dir = +1;   /* 只有右边压线 → 向右转 */
			  }
		  }
	  }

	  if (turning == 0 && started == 1 && hexagon)    /*六边形交叉判断*/
	  {
		  turning = 1;
		  turn_dir = -1;
		  turn_start_time = HAL_GetTick();
	  }


	  /* 全黑按"次"计数：一次连续全黑 = 一个路口，离开全黑才复位，
	     否则同一个黑区会被数成很多次，车会在第一个路口就停下 */
	  if (wide_black && !in_black)
	  {
		  in_black = 1;
		  black_episodes++;
	  }
	  else if (!wide_black)
	  {
		  in_black = 0;
	  }

	  if (wide_black && black_episodes >= 5)          /* 过完四个十字后再遇全黑 = 终点 */
	  {
		  state = FINISH;
	  }
	  else if (turning)
	  {
		  state = Right_Turn;
	  }
	  else if (lost_line)                            /* 连续全白够久才算脱线 */
	  {
		  state = LOST_LINE;
	  }
	  else if (wide_black)                            /* 十字路口：直行通过 */
	  {
		  state = LINE_FOLLOW;
	  }
	  else if (error >= 1.5 || error <= -1.5)
	  {
		  state = TURN;
	  }
	  else
	  {
		  started = 1;
		  state = LINE_FOLLOW;
	  }

      last_error = (error < 3.0f) ? error : last_error;

      if (error < 3.0f)                      /*丢线记忆*/
      {
          if (error <= -1.5f)     last_dir = -1;
          else if (error >= 1.5f) last_dir = +1;
          else                    last_dir = 0;
      }




	  switch (state)
	  {
	  case LINE_FOLLOW:      /*直线*/
		  LeftMotor_Forward();
		  RightMotor_Forward();

		  steer = (int)(Kp * error) + (int)(Kd * derivative) ;

		  left = BASE_SPEED - MOTOR_BIAS + steer;
		  right = BASE_SPEED + MOTOR_BIAS - steer;

		  Set_Motor(left, right);        /* 死区补偿 + 限幅 */
		  break;
	  case LOST_LINE:                    /*丢线处理*/
		  LeftMotor_Forward();
		  RightMotor_Forward();

		  if (last_dir < 0)              /* 线刚才在左边 */
		  {
			  left  = TURN_SLOW;
			  right = TURN_FAST;
		  }
		  else if (last_dir > 0)         /* 线刚才在右边 */
		  {
			  left  = TURN_FAST;
			  right = TURN_SLOW;
		  }
		  else                           /* 断线 */
		  {
			  left  = BASE_SPEED - MOTOR_BIAS;
			  right = BASE_SPEED + MOTOR_BIAS;
		  }
		  Set_Motor(left, right);
		  break;
	  case TURN:    /*折线/曲线处理*/
	  {
		  float mag = (error > 0) ? error : -error;
		  int extra = 0;

		  if (mag > 1.5f)                                    /* 120°/135° 折线时只有最外侧探头压线，
		                                                        光靠 Kp 转得太慢，这里补一个额外差速 */
		  {
			  extra = (int)((mag - 1.5f) * TURN_BOOST_K);
			  if (extra > TURN_BOOST) extra = TURN_BOOST;
			  if (error < 0) extra = -extra;
		  }

		  steer = (int)(Kp * error) + (int)(Kd * derivative) + extra;

		  left = low_speed - MOTOR_BIAS + steer;
		  right = low_speed + MOTOR_BIAS - steer;

		  Set_Motor(left, right);        /* 死区补偿 + 限幅 */
          break;
	  }
	  case Right_Turn:                   /* 直角弯处理 */
	  {
		  int elapsed  = (int)(HAL_GetTick() - turn_start_time);
		  int centered = (sensor[2] == 0);                      /* 中间探头重新压到线 */
		  int left_ok  = !(sensor[0] == 0 && sensor[1] == 0);   /* 触发侧的两个探头已离开线 */
		  int right_ok = !(sensor[3] == 0 && sensor[4] == 0);
		  int line_back = centered && left_ok && right_ok && !wide_black;

		  LeftMotor_Forward();
		  RightMotor_Forward();

		  /* 转过最短时间且线已回到中间 → 立刻结束；否则最多转到 TURN_TIME */
		  if ((elapsed >= TURN_MIN && line_back) || elapsed >= TURN_TIME)
		  {
			  last_error = 0;
			  derivative = 0.0f;
			  turning = 0;               /* 结束转弯 */
		  }
		  else
		  {
			  if (turn_dir > 0)          /* 向右转 */
			  {
				  left  = TURN_FAST;
				  right = TURN_SLOW;
			  }
			  else                       /* 向左转 */
			  {
				  left  = TURN_SLOW;
				  right = TURN_FAST;
			  }
			  Set_Motor(left, right);    /* 死区补偿 + 限幅 */
		  }
		  break;
	  }
	  case FINISH:                       /* 终点：停车 */
		  turning = 0;
		  Stop();
		  break;

	  }
















	  HAL_Delay(10);                     /* 控制周期 10ms(100Hz) */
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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA1 PA2 PA3
                           PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB10 PB11 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11;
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
