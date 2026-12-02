@echo off
setlocal
cd /d "%~dp0"
if "%~1"=="" (
 python maze_trial.py 0 1 2 3
) else (
 python maze_trial.py %*
)
pause
