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
#include "hexagon.h"      /* 六边形元素进入判断（新增功能文件） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 循迹状态机 */
typedef enum
{
    LOST_LINE,      /*丢线*/
    LINE_FOLLOW,    /*正常沿线行驶*/
    TURN,           /*折线/缓弯*/
    Right_Turn,     /*直角弯*/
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
  float error = 0, last_error = 0;
  float derivative = 0;
  int Kp = 25, Kd = 1800;
  float D_FILTER = 0.5f;         /* 微分级低通 */
  float D_CLAMP  = 0.05f;        /* 微分限幅(Kd*D 最大 ±90) */
  int steer = 0;
  int MOTOR_BIAS = 20;           /* 右电机补偿(速度 300 时) */
  int DEAD_PWM = 200;            /* 电机死区 */
  int TURN_BOOST = 150;          /* 大偏差额外差速上限 */
  int TURN_BOOST_K = 240;
  int BASE_SPEED = 300;
  int low_speed = 150;
  State state = LINE_FOLLOW;
  int started = 0;
  int last_dir = 0;              /* -1 左 / +1 右 / 0 居中 */
  int in_black = 0;
  int black_episodes = 0;        /* 十字/宽黑次数 */
  int white_cnt = 0;             /* 连续全白帧数 */
  int WHITE_HOLD = 20;           /* 20 帧(200ms)判脱线 */
  /* ---- 直角弯 ---- */
  int TURN_TIME = 600, TURN_MIN = 80, TURN_FAST = 500, TURN_SLOW = 0;
  int turning = 0, turn_dir = 0;
  uint32_t turn_start_time = 0;
  int TURN_COOL = 250;           /* 转弯后冷却，防自激 */
  uint32_t corner_cool_until = 0;
  int corner_ok_cnt = 0;         /* 稳定线帧数 */
  int corner_junc_cnt = 0;       /* 两相邻压线连续帧数 */
  int corner_bad = 0;            /* 连续非中心线帧数 */
  int CORNER_OK_TOL = 8;         /* 容忍 8 帧(80ms)死区/偏线 */
  int turn_min_cur = TURN_MIN, turn_fast_cur = TURN_FAST, turn_slow_cur = TURN_SLOW;
  int far_age = 0;               /* 连续无远探头(s0/s4)压线帧数 */
  int junc_far = 0;              /* 进路口前记录的 far_age */
  int CORNER_FAR_OK = 5;         /* 进路口前至少 5 帧无远探头压线才允许拐 */
  /* ---- 六边形(hexagon.h) ---- */
  HexState_t hex_state;
  Hex_Init(&hex_state);
  int FINISH_WHITE = 15;         /* 武装后全白 15 帧(150ms)停车 */
  int hex_entries = 0;
  int finish_armed = 0;

  void Stop()
  {
	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,0);
  }
  /* 电机输出：非零先加死区，再限幅；0 保持 0 */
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
  /* 读 5 路循迹 */
  void Read_Sensor(int s[5])
  {
	  for (int i = 0; i < 5; i++)
	  {
		  s[i] = HAL_GPIO_ReadPin(GPIOA,gpio_pin[i]);
	  }
  }
  /* 偏差(×100)：负左正右；全白沿用上次，5 黑/同侧 3 黑单独处理 */
  float Calculate_Error()
  {
	  static const int weight[5] = {-2,-1,0,1,2};
	  int sum = 0, num = 0;
	  int wmin = 99, wmax = -99;

	  for (int i = 0; i < 5; i++)
	  {
		  if (sensor[i] == 0)
		  {
			  sum += weight[i];
			  num++;
			  if (weight[i] < wmin) wmin = weight[i];
			  if (weight[i] > wmax) wmax = weight[i];
		  }
	  }
	  if (num == 0) return (white_cnt < WHITE_HOLD) ? (int)(last_error * 100) : 300;
	  if (num == 5) return 0;
	  if (num >= 3 && (wmin >= 0 || wmax <= 0))
		  return (float)(((wmin < 0) ? wmin : wmax) * 100);
	  return (float)(sum * 100 / num);
  }
  HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  Read_Sensor(sensor);

	  int black_num = (sensor[0] == 0) + (sensor[1] == 0) + (sensor[2] == 0) + (sensor[3] == 0) + (sensor[4] == 0);
	  int all_white = (black_num == 0);
	  int wide_black = (black_num >= 4);
	  uint32_t now = HAL_GetTick();


	  /* -------六边形判断算法--------- */
	  HexEvent_t hex_evt = HEX_EVT_NONE;
	  if (started)
	  {
		  uint8_t hx[5] = {(uint8_t)sensor[0], (uint8_t)sensor[1], (uint8_t)sensor[2],
		                   (uint8_t)sensor[3], (uint8_t)sensor[4]};
		  hex_evt = Hex_Update(&hex_state, hx, now);
	  }
	  if (hex_evt == HEX_EVT_ENTER)
	  {
		  turning = 1;
		  turn_dir = +1;                 /* 东行：六边形在右侧 */
		  turn_start_time = now;
		  hex_entries++;
		  if (hex_entries >= 2) finish_armed = 1;
		  turn_min_cur = 160;            /* 入环至少转 160ms */
		  turn_fast_cur = 420;
		  turn_slow_cur = 140;
	  }
	  else if (hex_evt == HEX_EVT_EXIT)
	  {
		  last_error = 0;
		  derivative = 0.0f;
	  }



	  /* 全白计数：区分“线在探头之间”和真脱线 */
	  if (all_white)
	  {
		  if (white_cnt < 1000) white_cnt++;
	  }
	  else
	  {
		  white_cnt = 0;
	  }
	  int lost_line = (white_cnt >= WHITE_HOLD);

	  error = Calculate_Error() / 100;

	  /* 微分：低通 + 限幅 */
	  derivative = (error < 3.0f) ? (D_FILTER * derivative + (1.0f - D_FILTER) * (error - last_error)) : 0.0f;
	  if (derivative >  D_CLAMP) derivative =  D_CLAMP;
	  if (derivative < -D_CLAMP) derivative = -D_CLAMP;



	  /*----------直角弯判断算法---------*/

	  /* 远探头门：连续多少帧 s0/s4 都没压线。十字前会有 s4 黑(0x12/0x14)，
	     使计数归零，从而不把十字误判成直角弯 */
	  int far_age_prev = far_age;
	  if (sensor[0] == 0 || sensor[4] == 0) far_age = 0;
	  else if (far_age < 100) far_age++;

	  /* 两相邻压线连续帧数；进路口第一帧记录远探头状态 */
	  if ((sensor[0] == 0 && sensor[1] == 0) || (sensor[3] == 0 && sensor[4] == 0))
	  {
		  if (corner_junc_cnt == 0) junc_far = far_age_prev;
		  if (corner_junc_cnt < 100) corner_junc_cnt++;
	  }
	  else
	  {
		  corner_junc_cnt = 0;
	  }

	  /* 直角弯触发：冷却结束 + 稳定线 2 帧 + 两相邻压线 2 帧 + 远探头门 */
	  if (turning == 0 && started == 1 && !wide_black &&
	      (int32_t)(now - corner_cool_until) >= 0 &&
	      corner_ok_cnt >= 2 && corner_junc_cnt >= 2 && junc_far >= CORNER_FAR_OK)
	  {
		  int left_two  = (sensor[0] == 0 && sensor[1] == 0);
		  int right_two = (sensor[3] == 0 && sensor[4] == 0);

		  turning = 1;
		  turn_start_time = now;
		  corner_ok_cnt = 0;
		  corner_junc_cnt = 0;
		  corner_bad = 0;
		  turn_dir = (left_two && !right_two) ? -1 : +1;
		  turn_min_cur = TURN_MIN;
		  turn_fast_cur = TURN_FAST;
		  turn_slow_cur = TURN_SLOW;
		  if (hex_state.phase == HEX_LOOP) turn_dir = +1;   /* 六边形内顶点全部右转 */
	  }

	  /* 稳定线计数：中心压线且不在路口时 +1；坏帧容忍 8 帧后再清零 */
	  if (sensor[2] == 0 && !(sensor[0] == 0 && sensor[1] == 0) &&
	      !(sensor[3] == 0 && sensor[4] == 0) && !wide_black)
	  {
		  corner_bad = 0;
		  if (corner_ok_cnt < 100) corner_ok_cnt++;
	  }
	  else if (++corner_bad >= CORNER_OK_TOL)
	  {
		  corner_ok_cnt = 0;
	  }





	  /* 终点判断 */
	  if (wide_black && !in_black)
	  {
		  in_black = 1;
		  if (sensor[0] == 0 && sensor[4] == 0)
		  {
			  black_episodes++;
			  if (black_episodes >= 3) finish_armed = 1;
		  }
	  }
	  else if (!wide_black)
	  {
		  in_black = 0;
	  }

	  /* 状态选择：终点锁存；第 2 个六边形后/3 个对称宽黑后，全白 150ms 即终点缺口 */
	  if (state == FINISH || (finish_armed && white_cnt >= FINISH_WHITE) || white_cnt >= 300)
	  {
		  state = FINISH;
	  }
	  else if (turning)
	  {
		  state = Right_Turn;
	  }
	  else if (lost_line)
	  {
		  state = LOST_LINE;
	  }
	  else if (wide_black)
	  {
		  state = LINE_FOLLOW;
	  }
	  else if (error >= 1.5f || error <= -1.5f)
	  {
		  state = TURN;
	  }
	  else
	  {
		  started = 1;
		  state = LINE_FOLLOW;
	  }

	  /* 丢线记忆 */
	  if (error < 3.0f)
	  {
		  last_error = error;
		  last_dir = (error <= -1.5f) ? -1 : ((error >= 1.5f) ? +1 : 0);
	  }

	  LeftMotor_Forward();
	  RightMotor_Forward();

	  switch (state)
	  {
	  case LINE_FOLLOW:                  /* 直线 */
		  steer = (int)(Kp * error) + (int)(Kd * derivative);
		  Set_Motor(BASE_SPEED - MOTOR_BIAS + steer, BASE_SPEED + MOTOR_BIAS - steer);
		  break;
	  case LOST_LINE:                    /* 丢线：朝最后偏差方向转 */
		  if (last_dir < 0)          Set_Motor(TURN_SLOW, TURN_FAST);
		  else if (last_dir > 0)     Set_Motor(TURN_FAST, TURN_SLOW);
		  else                       Set_Motor(BASE_SPEED - MOTOR_BIAS, BASE_SPEED + MOTOR_BIAS);
		  break;
	  case TURN:                         /* 折线/曲线：降速 + 大偏差补差速 */
	  {
		  float mag = (error > 0) ? error : -error;
		  int extra = 0;
		  if (mag > 1.5f)
		  {
			  extra = (int)((mag - 1.5f) * TURN_BOOST_K);
			  if (extra > TURN_BOOST) extra = TURN_BOOST;
			  if (error < 0) extra = -extra;
		  }
		  steer = (int)(Kp * error) + (int)(Kd * derivative) + extra;
		  Set_Motor(low_speed - MOTOR_BIAS + steer, low_speed + MOTOR_BIAS - steer);
		  break;
	  }
	  case Right_Turn:                   /* 直角弯 */
	  {
		  int elapsed  = (int)(now - turn_start_time);
		  int line_back = (sensor[2] == 0) &&
		                  !(sensor[0] == 0 && sensor[1] == 0) &&
		                  !(sensor[3] == 0 && sensor[4] == 0) && !wide_black;

		  if ((elapsed >= turn_min_cur && line_back) || elapsed >= TURN_TIME)
		  {
			  last_error = 0;
			  derivative = 0.0f;
			  turning = 0;
			  corner_cool_until = now + TURN_COOL;
			  corner_ok_cnt = 0;
			  corner_junc_cnt = 0;
			  corner_bad = 0;
		  }
		  else
		  {
			  int fast = (turn_dir > 0) ? turn_fast_cur : turn_slow_cur;
			  int slow = (turn_dir > 0) ? turn_slow_cur : turn_fast_cur;
			  Set_Motor(fast, slow);
		  }
		  break;
	  }
	  case FINISH:
		  turning = 0;
		  Stop();
		  break;
	  }

	  HAL_Delay(10);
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
