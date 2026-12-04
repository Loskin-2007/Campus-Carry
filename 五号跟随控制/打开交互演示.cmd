@echo off
chcp 65001 >nul
setlocal
set "demoPage=%~dp0软件详细设计演示.html"
if not exist "%demoPage%" (
  echo 请把启动文件和“软件详细设计演示.html”放在同一个文件夹。
  pause
  exit /b 1
)
set "browserPath=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"
if not exist "%browserPath%" set "browserPath=%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"
if exist "%browserPath%" (
  start "" "%browserPath%" "%demoPage%"
) else (
  start "" "%demoPage%"
)
