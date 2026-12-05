@echo off
setlocal
cd /d "%~dp0.."
set CHIP=STM32F407VE
set ELF=.\build\Debug\F407.elf

echo ============================================================
echo  1) 调试器
echo ============================================================
probe-rs list
echo.

echo ============================================================
echo  2) 目标板是否上电（看 STM32 CDC 有没有枚举）
echo ============================================================
powershell -NoProfile -Command "$p = Get-CimInstance Win32_SerialPort -ErrorAction SilentlyContinue | Where-Object { $_.PNPDeviceID -match 'VID_0483&PID_5740' }; if ($p) { '[OK] 目标板 CDC 在线 -> ' + $p.DeviceID } else { '[!] 没看到 STM32 CDC：板子没插 USB 或没上电，先解决供电' }"
echo.

if not exist "%ELF%" (
  echo [X] 找不到 %ELF% ，先 Build
  pause
  exit /b 2
)

echo ============================================================
echo  3) 烧录  chip=%CHIP%  swd 100kHz
echo      EIDE 默认是 1.8MHz，裸焊盘/杜邦线下会 JtagGetIdcodeError
echo ============================================================
cargo-flash --chip %CHIP% --protocol swd --speed 100 --work-dir "%CD%" --path "%ELF%" --verify
set RC=%ERRORLEVEL%
echo.
echo [exit=%RC%]
if not "%RC%"=="0" (
  echo [X] 失败，按顺序查：
  echo     1. 板子电源灯亮不亮（USB 插好没、CDC 有没有回到设备管理器）
  echo     2. SWD 三根线：SWDIO-^>调试口 DIO、SWCLK-^>调试口 CLK、GND-^>左侧排针 GND
  echo     3. 把 3.3V 和 RST 都拔掉，只留上面三根，板子用 USB 自供电
  echo     4. 裸焊盘要先补焊排针，母头顶不住会时通时断
  echo     5. 杜邦线缩到 15cm 以内，并且不要和电机 PWM 线捆在一起
) else (
  echo [OK] 烧录成功
)
pause
