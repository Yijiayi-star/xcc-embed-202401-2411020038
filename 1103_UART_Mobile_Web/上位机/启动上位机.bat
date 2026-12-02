@echo off
chcp 936 >nul
cd /d "%~dp0"
set PORT=%~1
if "%PORT%"=="" set PORT=COM9
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
echo 实验四上位机启动中... 串口 %PORT% / 网页 8765
echo 关闭本窗口即停止服务
echo.
"%PS%" -NoProfile -ExecutionPolicy Bypass -File "%~dp0上位机.ps1" -Port %PORT% -Web 8765
echo.
echo 服务已停止，按任意键关闭
pause >nul
