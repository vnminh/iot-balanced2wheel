@echo off
rem ==========================================================================
rem  Nap firmware AO (testfirmware.md muc 3): bam dup file nay la chay.
rem  Mo 3 cua so: ESP32 #1 gia (xe), ESP8266 gia (khoi dieu khien, cong USB), robotd; roi mo trinh duyet.
rem  Tat het: dong 3 cua so do (hoac Ctrl+C trong tung cua so).
rem ==========================================================================
cd /d "%~dp0.."
set PY=..\.venv\Scripts\python.exe
if not exist %PY% (
  echo Chua co .venv. Chay truoc o thu muc repo:
  echo    python -m venv .venv
  echo    .venv\Scripts\pip install -r pi\requirements.txt platformio
  pause
  exit /b 1
)

netstat -ano | findstr ":8080 " | findstr LISTENING >nul
if not errorlevel 1 (
  echo.
  echo !! Cong web 8080 dang bi chuong trinh khac giu ^(thuong la robotd bat tu truoc^).
  echo    Tat no ^(Ctrl+C o cua so do^) hoac: taskkill /PID ^<so PID^> /F
  netstat -ano | findstr ":8080 " | findstr LISTENING
  echo    ^(cot cuoi la PID^)
  pause
  exit /b 1
)

echo Tao file .bin gia trong pi\tools\fake_bins\ ...
%PY% tools\make_fake_bin.py

start "1. ESP32 #1 GIA (xe) - go b / r + Enter o day" cmd /k %PY% tools\fake_esp32.py --mode uart --port 7000
start "2. ESP8266 GIA (board A / B, cong USB + WiFi OTA)" cmd /k %PY% tools\fake_esp32.py --mode usb --port 7001 --fw iotck-esp8266-1.1 --ota 7081
timeout /t 2 /nobreak >nul
start "3. robotd (nap ao)" cmd /k "set IOTCK_ESPTOOL=tools\mock_esptool.py&& set IOTCK_OTA_HOST=127.0.0.1:7081&& %PY% -m robot.main --port socket://127.0.0.1:7000 --no-camera --no-slam --no-voice"
echo Cho robotd khoi dong...
timeout /t 5 /nobreak >nul
start "" "http://localhost:8080/#firmware"
echo.
echo Da mo 3 cua so va trinh duyet. Lam tiep theo testfirmware.md (muc 3, Bai thu chinh).
timeout /t 5 >nul
