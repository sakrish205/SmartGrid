@echo off
setlocal
cd /d "%~dp0"
set "PYTHONNOUSERSITE=1"
set "PYTHONPATH="
set "ENV_PY=.venv\smartgrid\Scripts\python.exe"
if not exist "main.py" goto missing
if not exist "requirements.txt" goto missing
if exist "%ENV_PY%" goto install
where py.exe >nul 2>&1
if errorlevel 1 goto fallback
py -3.12 -c "import sys,struct; assert sys.version_info[:2] == (3,12) and struct.calcsize('P') == 8"
if errorlevel 1 goto fallback
py -3.12 -m venv ".venv\smartgrid"
if errorlevel 1 goto failed
goto install
:fallback
python -c "import sys,struct; assert sys.version_info[:2] == (3,12) and struct.calcsize('P') == 8"
if errorlevel 1 goto no_python
python -m venv ".venv\smartgrid"
if errorlevel 1 goto failed
:install
"%ENV_PY%" -c "import sys,struct; assert sys.version_info[:2] == (3,12) and struct.calcsize('P') == 8 and sys.prefix != sys.base_prefix"
if errorlevel 1 goto failed
"%ENV_PY%" -m pip --isolated install --require-virtualenv --disable-pip-version-check -r requirements.txt
if errorlevel 1 goto failed
"%ENV_PY%" -m pip --isolated check
if errorlevel 1 goto failed
"%ENV_PY%" -W error -c "import numpy as n, vtk, pyvista, trimesh, scipy, rtree, fast_simplification, PySide6, pyvistaqt; from vtkmodules.util.numpy_support import numpy_to_vtk,vtk_to_numpy; a=n.arange(12,dtype=float).reshape(4,3); n.testing.assert_array_equal(vtk_to_numpy(numpy_to_vtk(a,deep=True)),a)"
if errorlevel 1 goto failed
echo.
echo Setup completed. Double-click run.bat to start SmartGrid.
pause
exit /b 0
:missing
echo Extract the complete SmartGrid source before running setup.bat.
goto failed
:no_python
echo Install 64-bit Python 3.12 from python.org and run setup.bat again.
:failed
echo Setup failed. Review the error above. No global packages were installed by this script.
pause
exit /b 1
