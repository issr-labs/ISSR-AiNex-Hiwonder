@echo off
cd /d "%~dp0"
set PY=python
if exist ..\ainex-venv\Scripts\python.exe set PY=..\ainex-venv\Scripts\python.exe
%PY% tools\demos.py
pause
