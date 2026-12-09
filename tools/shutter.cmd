@echo off
rem ============================================================================
rem  shutter.cmd -- launcher for tools\shutter.py  (double-click, or call from
rem                 any working directory)
rem
rem  Why it exists:
rem    1) "python tools\shutter.py" only works when the current directory is
rem       D:\robot_vision; from anywhere else python says
rem       "can't open file 'C:\tools\shutter.py': [Errno 2] No such file..."
rem       %~dp0 below expands to this file's own folder, so it always resolves.
rem    2) It must use the project venv (pyserial / opencv / Pillow live there);
rem       the system python raises "No module named 'serial'".
rem
rem  Usage:
rem    tools\shutter.cmd                  GUI
rem    tools\shutter.cmd --cli --count 2  no window, shoot twice (automation)
rem    tools\shutter.cmd --port COM4      other serial port
rem
rem  NOTE: keep this file ASCII-only. cmd.exe reads .cmd in the OEM codepage
rem        (936/GBK here), so UTF-8 Chinese comments can be mis-decoded into
rem        stray commands.
rem ============================================================================
setlocal
set "PY=D:\robot_vision\.venv\Scripts\python.exe"
if not exist "%PY%" (
  echo [shutter] venv python not found: %PY%
  echo [shutter] edit PY in this file to point at a python that has pyserial/opencv/Pillow
  pause
  exit /b 2
)
"%PY%" "%~dp0shutter.py" %*
set "RC=%ERRORLEVEL%"
rem Double-click (no args): keep the window open on failure so the error is readable.
if "%~1"=="" if not "%RC%"=="0" pause
exit /b %RC%
