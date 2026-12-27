@echo off
rem Windows: double-click. Sets up .venv on the first run and starts the local server (tools\start.py --help).
setlocal
cd /d "%~dp0"
where py >nul 2>nul
if not errorlevel 1 (
  py -3 tools\start.py %*
) else (
  python tools\start.py %*
)
if errorlevel 1 (
  echo.
  echo The server did not start. If Python is missing, install 3.11 or later from https://www.python.org/downloads/
  pause
  exit /b 1
)
