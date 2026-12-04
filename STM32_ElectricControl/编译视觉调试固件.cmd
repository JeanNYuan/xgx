@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0.vscode\build-keil.ps1" -Target ROBOT_VISION_DEBUG
if errorlevel 1 (
  echo BUILD FAILED. Please send the error output.
) else (
  echo Firmware: MDK-ARM\vision_debug\xiaogongxun_vision_debug.elf
)
pause
