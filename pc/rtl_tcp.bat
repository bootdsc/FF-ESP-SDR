@echo off
REM rtl_tcp server on the bridge in its own console, 127.0.0.1:1234.
REM A server already listening on 1234 is left alone.
cd /d "%~dp0"
netstat -an | findstr /r /c:"127.0.0.1:1234 .*LISTENING" >nul || start "FPV View rtl_tcp" python -B -m fpvview --rtl-tcp
