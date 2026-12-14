@echo off
rem Flash the C5 through the P4 over the high speed cable: no C5 cable, no buttons.
cd /d "%~dp0..\pc"
python -B -m fpvview --c5-flash "%~dp0build"
