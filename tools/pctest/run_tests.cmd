@echo off
rem ---------------------------------------------------------------
rem  PC-side bench tests. Pure C, no board needed, no HAL.
rem    core.c  : rpm/period/ARR, index glitch+lose, keys, motor table
rem    scan.c  : patterns, brightness LUT, motor closed loop (fake plant)
rem    audio.c : sample ring buffer + audio packet rx (AA56, CRC16)
rem    wire.c  : one byte stream -> image / audio / text demux
rem ---------------------------------------------------------------
setlocal
cd /d "%~dp0"
set SRC=..\..\cubemx_source
set INC=%SRC%\Core\Inc

echo.
echo [1/4] core.c
gcc -std=c99 -Wall -Wextra -O2 -I"%INC%" "%SRC%\Core\Src\core.c" core_test.c -o coretest.exe
if errorlevel 1 goto buildfail
coretest.exe
if errorlevel 1 goto testfail

echo.
echo [2/4] scan.c (motor closed loop, fake plant)
gcc -std=c99 -Wall -Wextra -O2 -I"%INC%" "%SRC%\Core\Src\scan.c" scan_test.c -o scan_test.exe
if errorlevel 1 goto buildfail
scan_test.exe
if errorlevel 1 goto testfail

echo.
echo [3/4] audio.c (ring buffer + audio packet)
gcc -std=c99 -Wall -Wextra -O2 -I"%INC%" "%SRC%\Core\Src\proto.c" "%SRC%\Core\Src\audio.c" audio_test.c -o audio_test.exe
if errorlevel 1 goto buildfail
audio_test.exe
if errorlevel 1 goto testfail

echo.
echo [4/4] wire.c (image/audio/text demux, mixed stream)
gcc -std=c99 -Wall -Wextra -O2 -I"%INC%" "%SRC%\Core\Src\proto.c" "%SRC%\Core\Src\audio.c" "%SRC%\Core\Src\wire.c" wire_test.c -o wire_test.exe
if errorlevel 1 goto buildfail
wire_test.exe
if errorlevel 1 goto testfail

echo.
echo ===== all pctest passed =====
exit /b 0

:buildfail
echo BUILD FAILED
exit /b 1

:testfail
echo TEST FAILED
exit /b 1
