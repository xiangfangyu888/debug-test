/**
  ******************************************************************************
  * @file    car_fsm.h
  * @brief   遥控小车状态机：接口、状态/事件定义与可调参数
  *
  * 状态迁移关系（事件由串口命令字符产生）：
  *
  *            F / B / L / R（任意运动命令）
  *   STOP ─────────────────────────────────► FORWARD / BACKWARD / TURN_LEFT / TURN_RIGHT
  *     ▲                                              │
  *     │                                              │ 四个运动状态之间可直接互相切换
  *     └──────────────── S / LINK_LOST ───────────────┘
  *
  *   - 每个状态唯一对应一种电机输出，见 car_fsm.c 中的 s_state_output 表；
  *   - 收到与当前状态相同的命令时保持原状态，不重复刷新电机输出；
  *   - LINK_LOST 是可选的失联保护事件，由 main.c 按 CAR_LINK_TIMEOUT_MS 触发。
  ******************************************************************************
  */
#ifndef CAR_FSM_H
#define CAR_FSM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== 可调参数 ============================== */
/* 电机速度，范围 0 ~ 1000（1000 对应 100% 占空比） */
#ifndef CAR_SPEED_FORWARD
#define CAR_SPEED_FORWARD   600
#endif

#ifndef CAR_SPEED_BACKWARD
#define CAR_SPEED_BACKWARD  500
#endif

#ifndef CAR_SPEED_TURN
#define CAR_SPEED_TURN      500
#endif

/*
 * 失联保护：连续 CAR_LINK_TIMEOUT_MS 毫秒没有收到有效命令就自动停车。
 * 0 表示关闭（默认）。如果手机 APP 按住按键时会持续发送字符，可以改成
 * 1000 左右，这样蓝牙断开后小车会自动停下。
 */
#ifndef CAR_LINK_TIMEOUT_MS
#define CAR_LINK_TIMEOUT_MS 0U
#endif

/*
 * 状态变化时通过 USART1 回传 "[CAR] <STATE>\r\n"，方便用手机或串口助手
 * 观察当前状态。不需要回传时改成 0。
 */
#ifndef CAR_UART_FEEDBACK
#define CAR_UART_FEEDBACK   1
#endif

/* ============================== 类型定义 ============================== */
typedef enum
{
    CAR_STATE_STOP = 0,       /* 停止 */
    CAR_STATE_FORWARD,        /* 前进 */
    CAR_STATE_BACKWARD,       /* 后退 */
    CAR_STATE_TURN_LEFT,      /* 左转（原地差速） */
    CAR_STATE_TURN_RIGHT,     /* 右转（原地差速） */
    CAR_STATE_COUNT
} CarState;

typedef enum
{
    CAR_EVT_NONE = 0,         /* 无事件 / 未知命令 */
    CAR_EVT_CMD_FORWARD,      /* 收到前进命令 */
    CAR_EVT_CMD_BACKWARD,     /* 收到后退命令 */
    CAR_EVT_CMD_LEFT,         /* 收到左转命令 */
    CAR_EVT_CMD_RIGHT,        /* 收到右转命令 */
    CAR_EVT_CMD_STOP,         /* 收到停止命令 */
    CAR_EVT_LINK_LOST,        /* 遥控失联（由超时触发） */
    CAR_EVT_COUNT
} CarEvent;

/* ============================== 对外接口 ============================== */
/* 初始化状态机（先调用 Motor_Init()，再调用本函数） */
void CarFSM_Init(void);

/* 投递一个事件，状态机根据事件切换状态并更新电机输出 */
void CarFSM_Dispatch(CarEvent event);

/* 获取当前状态 */
CarState CarFSM_GetState(void);

/* 把串口收到的单个字符解析成事件；无法识别时返回 CAR_EVT_NONE */
CarEvent CarFSM_EventFromChar(uint8_t ch);

/* 状态名称，用于串口调试输出 */
const char *CarFSM_StateName(CarState state);

#ifdef __cplusplus
}
#endif

#endif /* CAR_FSM_H */
