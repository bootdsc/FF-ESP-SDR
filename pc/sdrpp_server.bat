@echo off
REM SDR++ server on the bridge in its own console, 127.0.0.1:5259.
REM A server already listening on 5259 is left alone.
cd /d "%~dp0"
netstat -an | findstr /r /c:"127.0.0.1:5259 .*LISTENING" >nul || start "FPV View SDR++ server" python -B -m fpvview --sdrpp-server
