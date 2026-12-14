@echo off
rem Build the C5 receiver (C5VRX fork). Nothing is written to the board.
rem ESP-IDF 6.0.2 only: C5VRX pins that exact libphy by hash.
setlocal
if not defined IDF_PATH (
    echo ERROR set IDF_PATH to your ESP-IDF 6.0.2 folder first
    exit /b 1
)
set MSYSTEM=
set IDF_CCACHE_ENABLE=0
set IDF_COMPONENT_MANAGER=0
set PYTHONIOENCODING=utf-8
set PYTHONDONTWRITEBYTECODE=1
call "%IDF_PATH%\export.bat" >nul 2>&1
if errorlevel 1 (
    echo ERROR could not set up ESP-IDF at %IDF_PATH%
    exit /b 1
)
cd /d "%~dp0"
if not exist build\CMakeCache.txt (
    idf.py set-target esp32c5
    if errorlevel 1 exit /b 1
)
idf.py build
echo BUILD EXIT %ERRORLEVEL%
endlocal
