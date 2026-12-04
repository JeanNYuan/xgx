@echo off
set "XGX_DEBUG_PAGE=%~dp0index.html#vision-align"
if exist "%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" (
  start "" "%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" "%XGX_DEBUG_PAGE%"
  exit /b
)
if exist "%ProgramFiles%\Google\Chrome\Application\chrome.exe" (
  start "" "%ProgramFiles%\Google\Chrome\Application\chrome.exe" "%XGX_DEBUG_PAGE%"
  exit /b
)
start "" "%XGX_DEBUG_PAGE%"
