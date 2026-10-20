/**
  ******************************************************************************
  * @file    motor.c
  * @brief   L298N 双直流电机驱动实现
  *
  * 引脚分配（STM32F103C8T6）：
  *   左电机：PB0 = IN1, PB1 = IN2, PA6 = ENA (TIM3_CH1)
  *   右电机：PB10 = IN3, PB11 = IN4, PA7 = ENB (TIM3_CH2)
  *
  * 说明：
  *   - 原 car 工程用 PA8/PA9(TIM1_CH1/CH2) 输出 PWM，但 PA9 在 remote car
  *     工程里是 USART1_TX，会冲突，因此这里改用 TIM3_CH1/CH2(PA6/PA7)。
  *   - 若 L298N 的 ENA/ENB 已经用跳线帽接到 5V，则 PA6/PA7 可以不接，
  *     电机将以全速运行，方向控制仍然有效。
  *   - 这里直接配置 TIM3 寄存器（PWM 模式），不依赖 HAL 的 TIM 驱动文件，
  *     所以本工程不需要额外添加 stm32f1xx_hal_tim.c，CubeMX 重新生成代码后
  *     电机驱动仍然可用。
  ******************************************************************************
  */

#include "main.h"
#include "motor.h"

/* ======================= 引脚 / PWM 参数（按实际接线修改） ======================= */
#define MOTOR_PWM_TIM            TIM3
#define MOTOR_PWM_PRESCALER      7U      /* 8MHz / (7+1) = 1MHz 计数频率 */
#define MOTOR_PWM_PERIOD         999U    /* 1MHz / 1000 = 1kHz PWM 频率 */
#define MOTOR_SPEED_MAX          1000

#define MOTOR_DIR_PORT           GPIOB
#define MOTOR_DIR_PINS           (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_10 | GPIO_PIN_11)

#define MOTOR_LEFT_IN1_PORT      GPIOB
#define MOTOR_LEFT_IN1_PIN       GPIO_PIN_0
#define MOTOR_LEFT_IN2_PORT      GPIOB
#define MOTOR_LEFT_IN2_PIN       GPIO_PIN_1
#define MOTOR_LEFT_CCR           MOTOR_PWM_TIM->CCR1

#define MOTOR_RIGHT_IN1_PORT     GPIOB
#define MOTOR_RIGHT_IN1_PIN      GPIO_PIN_10
#define MOTOR_RIGHT_IN2_PORT     GPIOB
#define MOTOR_RIGHT_IN2_PIN      GPIO_PIN_11
#define MOTOR_RIGHT_CCR          MOTOR_PWM_TIM->CCR2

#define MOTOR_PWM_PORT           GPIOA
#define MOTOR_PWM_PINS           (GPIO_PIN_6 | GPIO_PIN_7)

/* ================================ 内部函数 ================================ */
static uint16_t Motor_SpeedToPulse(int16_t speed)
{
  uint32_t pulse = ((uint32_t)speed * MOTOR_PWM_PERIOD) / (uint32_t)MOTOR_SPEED_MAX;

  if (pulse > MOTOR_PWM_PERIOD)
  {
    pulse = MOTOR_PWM_PERIOD;
  }
  return (uint16_t)pulse;
}

/**
  * @brief  初始化两个方向 GPIO 和 TIM3 的 CH1/CH2 PWM 输出
  */
static void Motor_GpioInit(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* 上电先把四个方向脚拉低，避免初始化过程中电机乱转 */
  HAL_GPIO_WritePin(MOTOR_DIR_PORT, MOTOR_DIR_PINS, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin   = MOTOR_DIR_PINS;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MOTOR_DIR_PORT, &GPIO_InitStruct);

  /* PA6/PA7 复用推挽输出，交给 TIM3_CH1/CH2 */
  GPIO_InitStruct.Pin   = MOTOR_PWM_PINS;
  GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(MOTOR_PWM_PORT, &GPIO_InitStruct);
}

/**
  * @brief  配置 TIM3 为 1kHz、双通道 PWM1 模式
  */
static void Motor_PwmInit(void)
{
  __HAL_RCC_TIM3_CLK_ENABLE();

  MOTOR_PWM_TIM->PSC  = MOTOR_PWM_PRESCALER;
  MOTOR_PWM_TIM->ARR  = MOTOR_PWM_PERIOD;
  MOTOR_PWM_TIM->CCR1 = 0U;
  MOTOR_PWM_TIM->CCR2 = 0U;

  /* OC1M = OC2M = 110：PWM 模式 1；同时使能 CCR 预装载 */
  MOTOR_PWM_TIM->CCMR1 = (uint16_t)((6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                                    (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE);

  /* 通道 1/2 输出使能，高电平有效 */
  MOTOR_PWM_TIM->CCER = (uint16_t)(TIM_CCER_CC1E | TIM_CCER_CC2E);

  MOTOR_PWM_TIM->CR1 = TIM_CR1_ARPE;    /* 自动重装预装载 */
  MOTOR_PWM_TIM->EGR = TIM_EGR_UG;      /* 立即把 PSC/ARR 写入影子寄存器 */
  MOTOR_PWM_TIM->CR1 |= TIM_CR1_CEN;    /* 启动定时器 */
}

/**
  * @brief  设置单侧电机
  * @param  speed              速度，-1000 ~ +1000
  * @param  in1_port/in1_pin   方向引脚 1
  * @param  in2_port/in2_pin   方向引脚 2
  * @param  forward_in1_high   正转时 IN1 是否为高电平
  * @param  ccr                该侧 PWM 比较寄存器地址
  */
static void Motor_SetOne(int16_t speed,
                         GPIO_TypeDef *in1_port, uint16_t in1_pin,
                         GPIO_TypeDef *in2_port, uint16_t in2_pin,
                         uint8_t forward_in1_high,
                         volatile uint32_t *ccr)
{
  GPIO_PinState in1 = GPIO_PIN_RESET;
  GPIO_PinState in2 = GPIO_PIN_RESET;
  uint16_t pulse = 0U;

  if (speed > MOTOR_SPEED_MAX)
  {
    speed = MOTOR_SPEED_MAX;
  }
  else if (speed < -MOTOR_SPEED_MAX)
  {
    speed = -MOTOR_SPEED_MAX;
  }

  if (speed > 0)
  {
    pulse = Motor_SpeedToPulse(speed);
    if (forward_in1_high != 0U)
    {
      in1 = GPIO_PIN_SET;
      in2 = GPIO_PIN_RESET;
    }
    else
    {
      in1 = GPIO_PIN_RESET;
      in2 = GPIO_PIN_SET;
    }
  }
  else if (speed < 0)
  {
    pulse = Motor_SpeedToPulse((int16_t)(-speed));
    if (forward_in1_high != 0U)
    {
      in1 = GPIO_PIN_RESET;
      in2 = GPIO_PIN_SET;
    }
    else
    {
      in1 = GPIO_PIN_SET;
      in2 = GPIO_PIN_RESET;
    }
  }
  else
  {
    /* speed == 0：两输入全低，电机滑行停止 */
    in1 = GPIO_PIN_RESET;
    in2 = GPIO_PIN_RESET;
    pulse = 0U;
  }

  HAL_GPIO_WritePin(in1_port, in1_pin, in1);
  HAL_GPIO_WritePin(in2_port, in2_pin, in2);
  *ccr = pulse;
}

/* ================================ 对外接口 ================================ */
void Motor_Init(void)
{
  Motor_GpioInit();
  Motor_PwmInit();
  Motor_Stop();
}

void Motor_Set(int16_t left_speed, int16_t right_speed)
{
  /* 左电机：PB0 高、PB1 低为正转 */
  Motor_SetOne(left_speed,
               MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN,
               MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN,
               1U,
               &MOTOR_LEFT_CCR);

  /* 右电机：PB10 低、PB11 高为正转（与 car 工程接线保持一致） */
  Motor_SetOne(right_speed,
               MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN,
               MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN,
               0U,
               &MOTOR_RIGHT_CCR);
}

void Motor_Stop(void)
{
  Motor_Set(0, 0);
}
