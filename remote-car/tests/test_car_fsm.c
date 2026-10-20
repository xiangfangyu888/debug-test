/**
  * @file    test_car_fsm.c
  * @brief   状态机主机端单元测试（gcc 直接编译运行，不需要 STM32 硬件）
  *
  * 编译/运行：
  *   powershell -ExecutionPolicy Bypass -File tests/run_tests.ps1
  */
#include <stdio.h>

#include "car_fsm.h"
#include "motor.h"

extern int mock_motor_init_calls;
extern int mock_motor_stop_calls;
extern int mock_motor_set_calls;
extern int16_t mock_motor_last_left;
extern int16_t mock_motor_last_right;

static int s_failures = 0;

#define CHECK(expr)                                                        \
  do                                                                       \
  {                                                                        \
    if (!(expr))                                                           \
    {                                                                      \
      printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #expr);              \
      s_failures++;                                                        \
    }                                                                      \
  } while (0)

static void ResetMock(void)
{
  mock_motor_init_calls = 0;
  mock_motor_stop_calls = 0;
  mock_motor_set_calls = 0;
  mock_motor_last_left = 123;
  mock_motor_last_right = 456;
}

static void ExpectMotion(CarState state, int16_t left, int16_t right)
{
  CHECK(CarFSM_GetState() == state);
  CHECK(mock_motor_set_calls == 1);
  CHECK(mock_motor_last_left == left);
  CHECK(mock_motor_last_right == right);
}

static void TestInit(void)
{
  ResetMock();
  CarFSM_Init();
  CHECK(CarFSM_GetState() == CAR_STATE_STOP);
  CHECK(mock_motor_stop_calls == 1);
  CHECK(mock_motor_set_calls == 0);
  CHECK(mock_motor_last_left == 0);
  CHECK(mock_motor_last_right == 0);
}

static void TestCommandsFromStop(void)
{
  ResetMock();
  CarFSM_Init();

  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);
  ExpectMotion(CAR_STATE_FORWARD, CAR_SPEED_FORWARD, CAR_SPEED_FORWARD);

  ResetMock();
  CarFSM_Init();
  CarFSM_Dispatch(CAR_EVT_CMD_BACKWARD);
  ExpectMotion(CAR_STATE_BACKWARD, -CAR_SPEED_BACKWARD, -CAR_SPEED_BACKWARD);

  ResetMock();
  CarFSM_Init();
  CarFSM_Dispatch(CAR_EVT_CMD_LEFT);
  ExpectMotion(CAR_STATE_TURN_LEFT, -CAR_SPEED_TURN, CAR_SPEED_TURN);

  ResetMock();
  CarFSM_Init();
  CarFSM_Dispatch(CAR_EVT_CMD_RIGHT);
  ExpectMotion(CAR_STATE_TURN_RIGHT, CAR_SPEED_TURN, -CAR_SPEED_TURN);

  ResetMock();
  CarFSM_Init();
  CarFSM_Dispatch(CAR_EVT_CMD_STOP);
  CHECK(CarFSM_GetState() == CAR_STATE_STOP);
  CHECK(mock_motor_set_calls == 0);
}

static void TestDirectSwitchBetweenMotionStates(void)
{
  ResetMock();
  CarFSM_Init();

  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);
  CarFSM_Dispatch(CAR_EVT_CMD_LEFT);
  CHECK(CarFSM_GetState() == CAR_STATE_TURN_LEFT);
  CHECK(mock_motor_last_left == -CAR_SPEED_TURN);
  CHECK(mock_motor_last_right == CAR_SPEED_TURN);

  CarFSM_Dispatch(CAR_EVT_CMD_RIGHT);
  CHECK(CarFSM_GetState() == CAR_STATE_TURN_RIGHT);
  CHECK(mock_motor_last_left == CAR_SPEED_TURN);
  CHECK(mock_motor_last_right == -CAR_SPEED_TURN);

  CarFSM_Dispatch(CAR_EVT_CMD_BACKWARD);
  CHECK(CarFSM_GetState() == CAR_STATE_BACKWARD);
  CHECK(mock_motor_last_left == -CAR_SPEED_BACKWARD);
  CHECK(mock_motor_last_right == -CAR_SPEED_BACKWARD);
}

static void TestRepeatedCommandIsIdempotent(void)
{
  ResetMock();
  CarFSM_Init();

  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);
  CHECK(mock_motor_set_calls == 1);

  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);
  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);
  CHECK(CarFSM_GetState() == CAR_STATE_FORWARD);
  CHECK(mock_motor_set_calls == 1);   /* 不应重复刷新电机 */
}

static void TestStopAndLinkLost(void)
{
  ResetMock();
  CarFSM_Init();

  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);
  CarFSM_Dispatch(CAR_EVT_CMD_STOP);
  CHECK(CarFSM_GetState() == CAR_STATE_STOP);
  CHECK(mock_motor_stop_calls == 2);   /* Init 一次 + 停车一次 */
  CHECK(mock_motor_last_left == 0);
  CHECK(mock_motor_last_right == 0);

  CarFSM_Dispatch(CAR_EVT_CMD_RIGHT);
  CarFSM_Dispatch(CAR_EVT_LINK_LOST);
  CHECK(CarFSM_GetState() == CAR_STATE_STOP);
}

static void TestInvalidEventsAreIgnored(void)
{
  ResetMock();
  CarFSM_Init();
  CarFSM_Dispatch(CAR_EVT_CMD_FORWARD);

  CarFSM_Dispatch(CAR_EVT_NONE);
  CHECK(CarFSM_GetState() == CAR_STATE_FORWARD);

  CarFSM_Dispatch((CarEvent)99);
  CHECK(CarFSM_GetState() == CAR_STATE_FORWARD);
}

static void TestCharParsing(void)
{
  CHECK(CarFSM_EventFromChar('F') == CAR_EVT_CMD_FORWARD);
  CHECK(CarFSM_EventFromChar('f') == CAR_EVT_CMD_FORWARD);
  CHECK(CarFSM_EventFromChar('B') == CAR_EVT_CMD_BACKWARD);
  CHECK(CarFSM_EventFromChar('b') == CAR_EVT_CMD_BACKWARD);
  CHECK(CarFSM_EventFromChar('L') == CAR_EVT_CMD_LEFT);
  CHECK(CarFSM_EventFromChar('l') == CAR_EVT_CMD_LEFT);
  CHECK(CarFSM_EventFromChar('R') == CAR_EVT_CMD_RIGHT);
  CHECK(CarFSM_EventFromChar('r') == CAR_EVT_CMD_RIGHT);
  CHECK(CarFSM_EventFromChar('S') == CAR_EVT_CMD_STOP);
  CHECK(CarFSM_EventFromChar('s') == CAR_EVT_CMD_STOP);

  /* 换行、空格、未知字符都应当被忽略 */
  CHECK(CarFSM_EventFromChar('\r') == CAR_EVT_NONE);
  CHECK(CarFSM_EventFromChar('\n') == CAR_EVT_NONE);
  CHECK(CarFSM_EventFromChar(' ') == CAR_EVT_NONE);
  CHECK(CarFSM_EventFromChar('X') == CAR_EVT_NONE);
  CHECK(CarFSM_EventFromChar('0') == CAR_EVT_NONE);
}

static void TestStateNames(void)
{
  CHECK(CarFSM_StateName(CAR_STATE_STOP) != NULL);
  CHECK(CarFSM_StateName(CAR_STATE_FORWARD) != NULL);
  CHECK(CarFSM_StateName(CAR_STATE_BACKWARD) != NULL);
  CHECK(CarFSM_StateName(CAR_STATE_TURN_LEFT) != NULL);
  CHECK(CarFSM_StateName(CAR_STATE_TURN_RIGHT) != NULL);
  CHECK(CarFSM_StateName((CarState)99) != NULL);
  printf("state names: STOP=%s FORWARD=%s BACKWARD=%s LEFT=%s RIGHT=%s\n",
         CarFSM_StateName(CAR_STATE_STOP),
         CarFSM_StateName(CAR_STATE_FORWARD),
         CarFSM_StateName(CAR_STATE_BACKWARD),
         CarFSM_StateName(CAR_STATE_TURN_LEFT),
         CarFSM_StateName(CAR_STATE_TURN_RIGHT));
}

int main(void)
{
  TestInit();
  TestCommandsFromStop();
  TestDirectSwitchBetweenMotionStates();
  TestRepeatedCommandIsIdempotent();
  TestStopAndLinkLost();
  TestInvalidEventsAreIgnored();
  TestCharParsing();
  TestStateNames();

  if (s_failures == 0)
  {
    printf("ALL TESTS PASSED\n");
    return 0;
  }

  printf("%d TEST(S) FAILED\n", s_failures);
  return 1;
}
