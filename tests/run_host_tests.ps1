param(
    [string]$Compiler = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path

# 优先采用显式参数或 PATH 中的 GCC，再探测本机常用的 CLion MinGW 安装。
if ([string]::IsNullOrWhiteSpace($Compiler)) {
    $availableGcc = Get-Command gcc -CommandType Application -ErrorAction SilentlyContinue
    if ($null -ne $availableGcc) {
        $Compiler = $availableGcc.Source
    } else {
        $candidates = @(
            'D:\Software\JetBrains\CLion *\bin\mingw\bin\gcc.exe',
            'C:\Program Files\JetBrains\CLion *\bin\mingw\bin\gcc.exe',
            'C:\msys64\ucrt64\bin\gcc.exe',
            'C:\msys64\mingw64\bin\gcc.exe'
        )
        foreach ($pattern in $candidates) {
            $found = Get-Item -Path $pattern -ErrorAction SilentlyContinue |
                Sort-Object FullName -Descending | Select-Object -First 1
            if ($null -ne $found) {
                $Compiler = $found.FullName
                break
            }
        }
    }
}
if ([string]::IsNullOrWhiteSpace($Compiler)) {
    throw '未找到本机 GCC。请通过 -Compiler 指定 MinGW 或其他本机 GCC 的完整路径。'
}
$compilerCommand = Get-Command $Compiler -CommandType Application -ErrorAction Stop
$compilerPath = $compilerCommand.Source
$savedPath = $env:PATH
$env:PATH = (Split-Path $compilerPath -Parent) + [IO.Path]::PathSeparator + $savedPath

Push-Location $projectRoot
try {
    $target = (& $compilerPath -dumpmachine | Out-String).Trim()
    if ($LASTEXITCODE -ne 0 -or $target -match '^(arm|thumb|aarch64-none)') {
        throw "需要可在本机执行测试的 GCC，当前目标为：$target"
    }
    $outputDirectory = Join-Path $projectRoot 'build/host-tests'
    New-Item -ItemType Directory -Path $outputDirectory -Force | Out-Null
    $includeDirectories = @(
        'Public/Common/Inc', 'Public/Config/Inc', 'Tasks/Inc', 'Tasks/Src',
        'Modules/Algorithm/Inc', 'Modules/Protocol/Inc',
        'Device/CurrentSense/Inc', 'Device/MT6701QT/Inc', 'Device/RemoteHost/Inc', 'Device/MotorPower/Inc',
        'BSP/ADC/Inc', 'BSP/CORDIC/Inc', 'BSP/CRC/Inc', 'BSP/FMAC/Inc',
        'BSP/FDCAN/Inc', 'BSP/I2C/Inc', 'BSP/System/Inc', 'BSP/PWM/Inc',
        'Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2'
    )
    $commonArguments = @('-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-pedantic', '-DJM_NATIVE_TEST')
    foreach ($include in $includeDirectories) { $commonArguments += "-I$include" }
    $tests = @(
        @{
            Name = 'algorithm_test'
            Sources = @(
                'tests/algorithm_test.c', 'Modules/Algorithm/Src/pid.c',
                'Modules/Algorithm/Src/motor_math.c', 'Modules/Algorithm/Src/motor_control.c',
                'Device/CurrentSense/Src/current_sense.c', 'BSP/CORDIC/Src/bsp_cordic.c',
                'BSP/CRC/Src/bsp_crc.c', 'BSP/FMAC/Src/bsp_fmac.c'
            )
        },
        @{
            Name = 'exchange_test'
            Sources = @('tests/exchange_test.c', 'Tasks/Src/control_exchange.c')
        },
        @{
            Name = 'supervisor_test'
            Sources = @('tests/supervisor_test.c', 'Tasks/Src/control_exchange.c')
        },
        @{
            Name = 'protocol_test'
            Sources = @('tests/protocol_test.c', 'Modules/Protocol/Src/host_protocol.c',
                        'Device/RemoteHost/Src/remote_host.c')
        },
        @{
            Name = 'mt6701_test'
            Sources = @('tests/mt6701_test.c', 'Device/MT6701QT/Src/mt6701qt.c')
        },
        @{
            Name = 'comm_task_test'
            Sources = @('tests/comm_task_test.c', 'Modules/Protocol/Src/host_protocol.c',
                        'Device/RemoteHost/Src/remote_host.c')
        }
        @{
            Name = 'fdcan_test'
            Sources = @('tests/fdcan_test.c', 'BSP/FDCAN/Src/bsp_fdcan.c')
            Defines = @('-Itests/fdcan_stub')
        }
    )
    $fastSources = @(
        'tests/control_fast_test.c', 'Tasks/Src/control_fast.c', 'Tasks/Src/control_exchange.c',
        'Modules/Algorithm/Src/pid.c', 'Modules/Algorithm/Src/motor_math.c',
        'Modules/Algorithm/Src/motor_control.c', 'Device/CurrentSense/Src/current_sense.c',
        'Device/MotorPower/Src/motor_power.c', 'BSP/CORDIC/Src/bsp_cordic.c'
    )
    $tests += @{ Name = 'control_fast_default_test'; Sources = $fastSources; Defines = @('-DTEST_ZERO_VALID=0') }
    $tests += @{ Name = 'control_fast_commissioned_test'; Sources = $fastSources; Defines = @('-DTEST_ZERO_VALID=1') }
    foreach ($test in $tests) {
        foreach ($source in $test.Sources) {
            if (-not (Test-Path -LiteralPath $source -PathType Leaf)) {
                throw "缺少测试源文件：$source"
            }
        }
        $executable = Join-Path $outputDirectory ($test.Name + '.exe')
        Write-Host "编译并运行 $($test.Name)"
        $sourceArguments = $test.Sources
        $definitions = @()
        if ($test.ContainsKey('Defines')) { $definitions = $test.Defines }
        & $compilerPath @commonArguments @definitions @sourceArguments -o $executable -lm
        if ($LASTEXITCODE -ne 0) { throw "$($test.Name) 编译失败，退出码 $LASTEXITCODE" }
        & $executable
        if ($LASTEXITCODE -ne 0) { throw "$($test.Name) 运行失败，退出码 $LASTEXITCODE" }
    }
    Write-Host '全部本机测试通过。这些测试不替代目标板时序、功率级和传感器验证。'
} finally {
    Pop-Location
    $env:PATH = $savedPath
}
