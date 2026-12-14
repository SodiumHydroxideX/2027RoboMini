@echo off
setlocal
python -B "%~dp0ota.py" interactive
set "result=%errorlevel%"
pause
exit /b %result%
