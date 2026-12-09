@echo off
rem One-click demo: env check + sample image detection
rem Keep this file ASCII-only; the Python output is UTF-8, so switch codepage to 65001.
chcp 65001 >nul
cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
    echo [ERROR] .venv not found. Rebuild it first, see README.md section 2.
    pause
    exit /b 1
)

echo ============ 1. Environment check ============
".venv\Scripts\python.exe" yolo_debt.py --check
if errorlevel 1 goto fail

echo.
echo ============ 2. Run sample image ============
".venv\Scripts\python.exe" yolo_debt.py --source samples\bus.jpg --save-crops
if errorlevel 1 goto fail

echo.
echo Done. Results are in outputs\ (bus_pred.jpg / bus_result.json / detections.csv)
pause
exit /b 0

:fail
echo.
echo [FAILED] See the error above.
pause
exit /b 1
