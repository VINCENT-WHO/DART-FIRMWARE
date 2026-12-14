@echo off
setlocal
chcp 65001 >nul
set PYTHONUTF8=1
title CombaDART Param Tuner (Windows)
cd /d "%~dp0"
set "PY=D:\tools\Python 37\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" "%~dp0tools\param_tuner_win.py" %*
if errorlevel 1 (
    echo.
    echo [DART] Param tuner exited with an error. Check the output above.
    pause
)
