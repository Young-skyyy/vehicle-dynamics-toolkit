@echo off
setlocal
set "PYTHONPATH=%~dp0src"
python "%~dp0examples\compare_steering.py" %*
if errorlevel 1 pause
