@echo off
rem Builds vASW\win_x64\vASW.xpl. Needs Visual Studio with "Desktop development with C++".
setlocal
cd /d "%~dp0"
set "FINDER=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`"%FINDER%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
if not defined VS (
    echo Visual Studio with the C++ tools was not found.
    exit /b 1
)
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
if not exist build mkdir build
if not exist vASW\win_x64 mkdir vASW\win_x64
lib /nologo /def:XPLM_64.def /machine:x64 /out:build\XPLM_64.lib || exit /b 1
rc /nologo /fo build\vASW.res vASW.rc || exit /b 1
cl /nologo /LD /MT /O2 /W4 /WX /EHsc /std:c++17 /utf-8 /guard:cf /Fobuild\ vASW.cpp build\vASW.res ^
    /link /out:vASW\win_x64\vASW.xpl /implib:build\vASW.lib build\XPLM_64.lib ws2_32.lib || exit /b 1
echo Built vASW\win_x64\vASW.xpl
