/**
  ******************************************************************************
  * @file    car_fsm.c
  * @brief   遥控小车状态机实现
  *
  * 结构：
  *   事件（串口命令） ──► CarFSM_Dispatch() ──► 查表得到下一状态
  *                                            └─► 进入状态，输出对应电机动作
  *
  * 状态与电机输出的对应关系集中在 s_state_output 表中，新增状态或调整
  * 转向方式时只需要修改这张表。
  ******************************************************************************
  */

#include "car_fsm.h"
#include "motor.h"

/* 一个状态对应的左右轮速度 */
typedef struct
{
  int16_t left;
  int16_t right;
} CarMotorOutput;

/* 每个状态的电机输出：左右轮同速为直行，左右反向为原地转向 */
static const CarMotorOutput s_state_output[CAR_STATE_COUNT] =
{
  [CAR_STATE_STOP]       = { 0, 0 },
  [CAR_STATE_FORWARD]    = { CAR_SPEED_FORWARD,  CAR_SPEED_FORWARD  },
  [CAR_STATE_BACKWARD]   = { -CAR_SPEED_BACKWARD, -CAR_SPEED_BACKWARD },
  [CAR_STATE_TURN_LEFT]  = { -CAR_SPEED_TURN,     CAR_SPEED_TURN     },
  [CAR_STATE_TURN_RIGHT] = { CAR_SPEED_TURN,     -CAR_SPEED_TURN     },
};

/* 状态名称 */
static const char *const s_state_name[CAR_STATE_COUNT] =
{
  [CAR_STATE_STOP]       = "STOP",
  [CAR_STATE_FORWARD]    = "FORWARD",
  [CAR_STATE_BACKWARD]   = "BACKWARD",
  [CAR_STATE_TURN_LEFT]  = "TURN_LEFT",
  [CAR_STATE_TURN_RIGHT] = "TURN_RIGHT",
};

/* 当前状态，上电默认停止 */
static CarState s_state = CAR_STATE_STOP;

/**
  * @brief  根据当前状态和事件计算下一个状态
  */
static CarState CarFSM_NextState(CarState current, CarEvent event)
{
  switch (event)
  {
    case CAR_EVT_CMD_FORWARD:
      return CAR_STATE_FORWARD;

    case CAR_EVT_CMD_BACKWARD:
      return CAR_STATE_BACKWARD;

    case CAR_EVT_CMD_LEFT:
      return CAR_STATE_TURN_LEFT;

    case CAR_EVT_CMD_RIGHT:
      return CAR_STATE_TURN_RIGHT;

    case CAR_EVT_CMD_STOP:
    case CAR_EVT_LINK_LOST:
      return CAR_STATE_STOP;

    case CAR_EVT_NONE:
    default:
      return current;
  }
}

/**
  * @brief  进入某个状态：把该状态对应的输出写到电机
  */
static void CarFSM_EnterState(CarState state)
{
  const CarMotorOutput *output = &s_state_output[state];

  if ((output->left == 0) && (output->right == 0))
  {
    Motor_Stop();
  }
  else
  {
    Motor_Set(output->left, output->right);
  }
}

void CarFSM_Init(void)
{
  s_state = CAR_STATE_STOP;
  CarFSM_EnterState(s_state);
}

void CarFSM_Dispatch(CarEvent event)
{
  CarState next_state;
  int event_index = (int)event;

  /* 过滤非法事件 */
  if ((event_index <= (int)CAR_EVT_NONE) || (event_index >= (int)CAR_EVT_COUNT))
  {
    return;
  }

  next_state = CarFSM_NextState(s_state, event);

  /* 状态没有变化（例如连续收到同一个命令）时不重复操作电机 */
  if (next_state == s_state)
  {
    return;
  }

  s_state = next_state;
  CarFSM_EnterState(s_state);
}

CarState CarFSM_GetState(void)
{
  return s_state;
}

CarEvent CarFSM_EventFromChar(uint8_t ch)
{
  switch (ch)
  {
    case 'F':
    case 'f':
      return CAR_EVT_CMD_FORWARD;

    case 'B':
    case 'b':
      return CAR_EVT_CMD_BACKWARD;

    case 'L':
    case 'l':
      return CAR_EVT_CMD_LEFT;

    case 'R':
    case 'r':
      return CAR_EVT_CMD_RIGHT;

    case 'S':
    case 's':
      return CAR_EVT_CMD_STOP;

    default:
      return CAR_EVT_NONE;
  }
}

const char *CarFSM_StateName(CarState state)
{
  int state_index = (int)state;

  if ((state_index < 0) || (state_index >= (int)CAR_STATE_COUNT))
  {
    return "UNKNOWN";
  }
  return s_state_name[state_index];
}
