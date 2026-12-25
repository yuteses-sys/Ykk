@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    py -3 -m venv .venv || goto failed
)
".venv\Scripts\python.exe" -c "import flask, pymodbus, serial, waitress" >nul 2>&1
if errorlevel 1 (
    ".venv\Scripts\python.exe" -m pip install -r requirements.txt || goto failed
)
echo Open http://127.0.0.1:8080 in your browser.
".venv\Scripts\python.exe" app.py --demo
if errorlevel 1 goto failed
exit /b 0

:failed
pause
exit /b 1
