# 在 PC 上编译并运行状态机单元测试（需要 gcc，无需 STM32 硬件）
$ErrorActionPreference = 'Stop'

$projectRoot = Split-Path -Parent $PSScriptRoot
$exe = Join-Path $env:TEMP 'remote_car_fsm_test.exe'

$sources = @(
    (Join-Path $PSScriptRoot 'test_car_fsm.c'),
    (Join-Path $PSScriptRoot 'mock_motor.c'),
    (Join-Path $projectRoot 'Core\Src\car_fsm.c')
)

Write-Host 'Compiling state machine tests...'
& gcc -std=c11 -Wall -Wextra -Werror ("-I" + (Join-Path $projectRoot 'Core\Inc')) @sources -o $exe
if ($LASTEXITCODE -ne 0)
{
    Write-Host 'BUILD FAILED'
    exit 1
}

Write-Host 'Running state machine tests...'
& $exe
exit $LASTEXITCODE
