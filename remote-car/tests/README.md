# 状态机主机端测试

本目录的测试可以在 PC 上直接运行，不需要 STM32 开发板和电机驱动。

- `test_car_fsm.c`：状态迁移、命令解析、重复命令、停车/失联、非法事件等用例；
- `mock_motor.c`：用桩函数代替 `Motor_Set()` / `Motor_Stop()`，记录状态机下发到电机的速度。

运行方式（需要 PATH 中有 `gcc`，例如 MinGW）：

```powershell
powershell -ExecutionPolicy Bypass -File tests/run_tests.ps1
```

输出 `ALL TESTS PASSED` 表示全部通过。
