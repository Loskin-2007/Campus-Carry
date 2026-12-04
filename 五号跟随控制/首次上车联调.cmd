@echo off
setlocal
if exist "%~dp0.venv\Scripts\python.exe" (
  "%~dp0.venv\Scripts\python.exe" "%~dp0bringup.py"
) else (
  python "%~dp0bringup.py"
)
pause
