@echo off
REM No args: silent window, no console left behind.
REM With args: stay in this console so CLI output is readable.
REM -B keeps Python from leaving __pycache__ behind.
cd /d "%~dp0"
if "%~1"=="" (
  start "" pythonw -B -m fpvview
) else (
  python -B -m fpvview %*
)
