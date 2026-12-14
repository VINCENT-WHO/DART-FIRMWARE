@echo off
setlocal
title DART PWM
set "pwm_script=%~dp0tools\pwm_debug_ui.py"
python -c "import sys; sys.exit(sys.version_info.major != 3)" >nul 2>&1
if errorlevel 1 goto try_launcher
python "%pwm_script%" %*
goto done

:try_launcher
py -3 "%pwm_script%" %*

:done
set "pwm_exit=%errorlevel%"
if not "%pwm_exit%"=="0" pause
exit /b %pwm_exit%
