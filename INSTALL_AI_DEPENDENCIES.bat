@echo off
rem Install into the same Python environment used to run the hub.
cd /d "%~dp0"
python -m pip install ultralytics
pause
