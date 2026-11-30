@echo off
setlocal
cd /d "%~dp0"

if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" -c "import cv2, numpy" >nul 2>nul
  if not errorlevel 1 (
    ".venv\Scripts\python.exe" backend\server.py %*
    goto :check_err
  )
)

if exist ".python\python.exe" (
  ".python\python.exe" -c "import cv2, numpy" >nul 2>nul
  if not errorlevel 1 (
    ".python\python.exe" backend\server.py %*
    goto :check_err
  )
)

echo [RVC] Checking/installing Python 3, OpenCV, and NumPy...
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\bootstrap_win.ps1" %*

:check_err
if errorlevel 1 (
  echo.
  echo [ERROR] RVC Calibration Studio failed to start.
  echo Please check the error message above.
  pause
)
