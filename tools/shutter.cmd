@echo off
rem ============================================================================
rem  shutter.cmd -- launcher for shutter.py (double-click, or call from anywhere)
rem
rem  Why it exists:
rem    1) The project root is NOT the current directory when you double-click,
rem       so "python tools\shutter.py" fails.  %~dp0 expands to this file's own
rem       folder, which always resolves.
rem    2) It must use the project venv (pyserial / opencv / Pillow live there);
rem       the system python raises "No module named 'serial'".
rem
rem  Where the script lives:
rem    shutter.py now sits in a SUB-folder of this directory (currently the
rem    Chinese-named folder).  Rather than hard-code that name here -- this file
rem    must stay pure ASCII, because cmd.exe reads .cmd in the OEM codepage and
rem    would mis-decode UTF-8 Chinese into stray commands -- we let `dir /s`
rem    find it.  Moving the folder again needs no edit to this file.
rem
rem  Usage:
rem    tools\shutter.cmd                  GUI
rem    tools\shutter.cmd --cli --count 2  no window, shoot twice (automation)
rem    tools\shutter.cmd --port COM4      other serial port
rem
rem  NOTE: keep this file ASCII-only.
rem ============================================================================
setlocal
set "PY=D:\robot_vision\.venv\Scripts\python.exe"
if not exist "%PY%" (
  echo [shutter] venv python not found: %PY%
  echo [shutter] edit PY in this file to point at a python that has pyserial/opencv/Pillow
  pause
  exit /b 2
)

set "SCRIPT="
for /f "delims=" %%f in ('dir /b /s "%~dp0shutter.py" 2^>nul') do set "SCRIPT=%%f"

if not defined SCRIPT (
  echo [shutter] shutter.py not found anywhere under:
  echo           %~dp0
  echo [shutter] expected something like:  %~dp0^<subfolder^>\shutter.py
  pause
  exit /b 3
)

"%PY%" "%SCRIPT%" %*
set "RC=%ERRORLEVEL%"

rem Double-click (no args): keep the window open on failure so the error is readable.
if "%~1"=="" if not "%RC%"=="0" pause
exit /b %RC%
