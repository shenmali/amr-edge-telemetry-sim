@echo off
setlocal

set "SCRIPT_DIR=%~dp0"

py -3 -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)"
if errorlevel 1 (
    echo Python 3.10 or newer is required and must be available through py -3.
    exit /b 1
)

if not exist "%SCRIPT_DIR%.venv\Scripts\python.exe" (
    py -3 -m venv "%SCRIPT_DIR%.venv"
    if errorlevel 1 exit /b 1
)

call "%SCRIPT_DIR%.venv\Scripts\activate.bat"
python -m pip install --disable-pip-version-check --quiet -r "%SCRIPT_DIR%requirements.txt"
if errorlevel 1 exit /b 1

set PYTHONUTF8=1
python "%SCRIPT_DIR%main.py" %*
exit /b %errorlevel%
