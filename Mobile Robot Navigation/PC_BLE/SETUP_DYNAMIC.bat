@echo off
cd /d "%~dp0"
set /p LOG=Nhap duong dan thu muc log co W2 PASS (bo trong neu nhap raw W2 thu cong): 
if "%LOG%"=="" (
  py calibrate_r163.py
) else (
  py calibrate_r163.py --log "%LOG%"
)
pause
