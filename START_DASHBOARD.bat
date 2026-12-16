@echo off
rem Resolve the hub directory relative to this launcher.
cd /d "%~dp0hub"
python server.py --open
pause
