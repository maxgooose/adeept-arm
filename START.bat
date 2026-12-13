@echo off
setlocal
title Adeept arm
pushd "%~dp0"

if not exist "arm.py" goto notunzipped

set "PYEXE="
set "PYARGS="

py -3 -c "import sys" >nul 2>nul
if "%errorlevel%"=="0" set "PYEXE=py"
if defined PYEXE set "PYARGS=-3"
if defined PYEXE goto run

python -c "import sys" >nul 2>nul
if "%errorlevel%"=="0" set "PYEXE=python"
if defined PYEXE goto run

if exist "%LOCALAPPDATA%\Programs\Python\Launcher\py.exe" set "PYEXE=%LOCALAPPDATA%\Programs\Python\Launcher\py.exe"
if defined PYEXE set "PYARGS=-3"
if defined PYEXE goto run

goto nopython

:run
"%PYEXE%" %PYARGS% arm.py start %*
echo.
pause
exit /b

:notunzipped
echo.
echo  START has to stay in its folder, next to arm.py.
echo  If you opened it from inside the zip: right-click the zip, choose
echo  Extract All, then double-click START in the folder that makes.
echo.
pause
exit /b 1

:nopython
echo.
echo  Python is not installed on this PC, and the arm scripts need it.
echo.
where winget >nul 2>nul
if not "%errorlevel%"=="0" goto openpage
choice /c YN /n /m " Install Python now? It takes about a minute. Press Y or N: "
if errorlevel 2 goto manual
echo.
winget install -e --id Python.Python.3.13 --source winget --accept-source-agreements --accept-package-agreements
if not "%errorlevel%"=="0" goto openpage
echo.
echo  Python is installed. Close this window, then double-click START again.
echo.
pause
exit /b 0

:openpage
start "" "https://www.python.org/downloads/"

:manual
echo.
echo  Get Python from https://www.python.org/downloads/ and run its installer
echo  with the default options. Then double-click START again.
echo.
pause
exit /b 1
