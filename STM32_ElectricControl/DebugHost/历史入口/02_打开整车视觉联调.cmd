@echo off
powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -File "%~dp0..\..\.vscode\open-debug-host.ps1" -Mode Mission
