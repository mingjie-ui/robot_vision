@echo off
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
cl /nologo /utf-8 /D_CRT_SECURE_NO_WARNINGS /EHsc /O2 /std:c++17 /W3 /Fe:"%~dp0host.exe" /Fo:"%~dp0host.obj" "%~dp0host.cpp"
