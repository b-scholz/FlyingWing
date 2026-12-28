@echo off
rem FlyingWing local server for Windows: downloads the repository on the first call, then starts the server.
rem   double-click                       start (first call: download into %USERPROFILE%\FlyingWing and set up)
rem   flyingwing_server.bat --update     fetch the newest version first (your own designs stay)
rem Needs Python 3.11 or later from https://www.python.org/downloads/ ; Node.js is fetched when it is missing.
setlocal
if not defined FLYINGWING_DIR set "FLYINGWING_DIR=%USERPROFILE%\FlyingWing"
set "URL=https://github.com/b-scholz/FlyingWing/archive/refs/heads/main.zip"
set "FWTMP=%TEMP%\flyingwing_%RANDOM%%RANDOM%"
if /i "%~1"=="--update" goto download
if exist "%FLYINGWING_DIR%\tools\start.py" goto start
if exist "%FLYINGWING_DIR%\" (
  echo %FLYINGWING_DIR% exists and is not FlyingWing: rename it, or set FLYINGWING_DIR to another folder.
  goto failed
)
:download
if exist "%FLYINGWING_DIR%\.git" (
  echo %FLYINGWING_DIR% is a git checkout: update it with git pull.
  goto failed
)
echo Downloading FlyingWing into %FLYINGWING_DIR% ...
powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='Stop'; $ProgressPreference='SilentlyContinue'; [Net.ServicePointManager]::SecurityProtocol='Tls12'; New-Item -ItemType Directory -Force $env:FWTMP | Out-Null; Invoke-WebRequest -UseBasicParsing $env:URL -OutFile (Join-Path $env:FWTMP 'fw.zip'); Expand-Archive (Join-Path $env:FWTMP 'fw.zip') $env:FWTMP; New-Item -ItemType Directory -Force $env:FLYINGWING_DIR | Out-Null; Copy-Item (Join-Path $env:FWTMP 'FlyingWing-main\*') $env:FLYINGWING_DIR -Recurse -Force; Remove-Item $env:FWTMP -Recurse -Force"
if errorlevel 1 goto failed
:start
cd /d "%FLYINGWING_DIR%"
call start_server.bat
exit /b %errorlevel%
:failed
echo.
echo FlyingWing was not started.
pause
exit /b 1
