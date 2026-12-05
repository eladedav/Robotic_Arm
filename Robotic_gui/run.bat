@echo off
cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
    echo Virtual environment not found. Creating it now...
    python -m venv .venv
    .venv\Scripts\python -m pip install -r requirements.txt
)

.venv\Scripts\python main.py
if errorlevel 1 pause
