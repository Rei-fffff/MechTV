@echo off
setlocal
cd /d "%~dp0.."
set OCD=E:\coding\STM32\openocd\bin\openocd.exe
set OCS=E:\coding\STM32\openocd\openocd\scripts

echo ==================== 1. 调试器是否枚举 ====================
probe-rs list
echo.

echo ==================== 2. SWD 100kHz ====================
probe-rs info --protocol swd --speed 100
echo.

echo ==================== 3. SWD 5kHz ====================
probe-rs info --protocol swd --speed 5
echo.

echo ==================== 4. ST-Link 固件 + VAPP ====================
if exist "%OCD%" (
  "%OCD%" -s "%OCS%" -f interface/stlink.cfg -f target/stm32f4x.cfg -c "adapter speed 100" -c "init" -c "shutdown"
) else (
  echo [!] 没找到 openocd: %OCD%
)
echo.

echo ============================================
echo  判定口径：
echo   - 1 有 STLink V2 但 2/3/4 全 fail  = USB正常、SWD 无响应
echo   - 4 里 Target voltage 3.2~3.3V     = ST-Link 侧看到 3.3V
echo     （注意：克隆板 T_VCC 常与自产 3.3V 短接，此值可能为假）
echo   - 把 ST-Link 那根 3.3V 线拔掉再跑 4：
echo       电压变 0V   -^> 之前那 3.3V 来自目标板，板子有电
echo       仍 3.28V    -^> 假读数，不代表目标板已上电
echo ============================================
pause
