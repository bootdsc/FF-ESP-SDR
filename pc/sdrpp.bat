@echo off
REM SDR++ on the bridge, silent: no console for SDR++ or the server. The server
REM starts with SDR++ and stops when SDR++ closes (the C5 goes off with it).
REM Config kept under ..\..\.tools\sdrpp\config (SDRPP_DIR): source "SDR++ Server",
REM 127.0.0.1:5259, autostart.
REM Rate (40 raw, 20, 10, 5, 2.5, 1.252 MS/s), gain, lane, width, DC hold and
REM "DC spike off screen" are in the source menu. Look: theme GLM, colormap GLM Green.
REM Any frequency in range, 5 GHz included: source offset None.
REM sdrpp_server.bat runs the server alone in a console, for debugging.
REM rtl_tcp (rtl_tcp.bat, port 1234) stays for GNU Radio and Gqrx.
cd /d "%~dp0"
start "" pythonw -B -m fpvview --sdrpp-session
