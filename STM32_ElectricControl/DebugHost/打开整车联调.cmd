@echo off
set "XGX_MISSION_PAGE=%~dp0mission.html"
if exist "%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" (
  start "" "%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" "%XGX_MISSION_PAGE%"
  exit /b
)
start "" "%XGX_MISSION_PAGE%"
