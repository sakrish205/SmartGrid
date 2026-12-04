@echo off
setlocal
cd /d "%~dp0"
set "SMARTGRID_MESH_FLOW_UI=1"
set "PYTHONNOUSERSITE=1"
set "PYTHONPATH="
if not exist ".venv\smartgrid\Scripts\pythonw.exe" (
    echo SmartGrid is not set up. Run setup.bat first.
    pause
    exit /b 1
)
start "" ".venv\smartgrid\Scripts\pythonw.exe" "main.py"
exit /b %errorlevel%
