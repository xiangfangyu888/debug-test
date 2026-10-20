/**
  ******************************************************************************
  * @file    motor.h
  * @brief   L298N 双直流电机驱动接口（左右两个轮子）
  *
  * 速度约定：
  *   +1000 ~ +1  : 正转（前进）
  *   0           : 停止（H 桥两输入全低，电机滑行）
  *   -1 ~ -1000  : 反转（后退）
  * 电机方向与 PWM 引脚在 motor.c 顶部集中配置，换引脚只改那里即可。
  ******************************************************************************
  */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化电机驱动：方向 GPIO + TIM3 双路 PWM，初始化后自动停车 */
void Motor_Init(void);

/* 同时设置左右轮速度，范围 -1000 ~ +1000 */
void Motor_Set(int16_t left_speed, int16_t right_speed);

/* 停止（滑行，不刹车） */
void Motor_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
