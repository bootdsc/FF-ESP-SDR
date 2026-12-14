@echo off
rem Update the P4 over its high speed cable (second app slot, then reboot).
cd /d "%~dp0..\pc"
python -B -m fpvview --p4-update "%~dp0build\c5-fpv-usb-p4.bin"
