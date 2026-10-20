/**
  * @file    mock_motor.c
  * @brief   状态机主机端测试用的电机驱动桩函数
  */
#include "motor.h"

int mock_motor_init_calls = 0;
int mock_motor_stop_calls = 0;
int mock_motor_set_calls = 0;
int16_t mock_motor_last_left = 0;
int16_t mock_motor_last_right = 0;

void Motor_Init(void)
{
  mock_motor_init_calls++;
}

void Motor_Set(int16_t left_speed, int16_t right_speed)
{
  mock_motor_set_calls++;
  mock_motor_last_left = left_speed;
  mock_motor_last_right = right_speed;
}

void Motor_Stop(void)
{
  mock_motor_stop_calls++;
  mock_motor_last_left = 0;
  mock_motor_last_right = 0;
}
