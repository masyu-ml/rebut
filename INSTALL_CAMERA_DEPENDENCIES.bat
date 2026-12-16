@echo off
rem Use the contrib OpenCV package for ArUco support.
cd /d "%~dp0"
python -m pip install -r requirements.txt
if errorlevel 1 echo Installation failed. Check Python installation and internet connection.
pause
