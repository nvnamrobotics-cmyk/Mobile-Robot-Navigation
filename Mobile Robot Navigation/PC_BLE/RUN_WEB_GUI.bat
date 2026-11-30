@echo off
cd /d "%~dp0"
py web_gui.py --mac 96:03:A3:0E:B0:C1 --uuid FFE1
if errorlevel 1 pause
