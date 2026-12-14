@echo off
rem Flash the C5 receiver fork over the XIAO's USB-C. Usage: flash.cmd COMn
setlocal
if not defined IDF_PATH (
    echo ERROR set IDF_PATH to your ESP-IDF 6.0.2 folder first
    exit /b 1
)
if "%~1"=="" (
    echo usage: flash.cmd COMn
    exit /b 2
)
set MSYSTEM=
set IDF_COMPONENT_MANAGER=0
set PYTHONIOENCODING=utf-8
set PYTHONDONTWRITEBYTECODE=1
call "%IDF_PATH%\export.bat" >nul 2>&1
if errorlevel 1 (
    echo ERROR could not set up ESP-IDF at %IDF_PATH%
    exit /b 1
)
cd /d "%~dp0"
idf.py -p %1 flash
echo FLASH EXIT %ERRORLEVEL%
endlocal
