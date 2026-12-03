@echo off
rem SONIC Teleop Console - one-click launcher for Windows.
rem First run: installs uv (a small single-file tool) and lets it download Python,
rem PySide6 and paramiko into its own cache (needs internet, a few minutes, about 200 MB).
rem Later runs start right away. No system Python or virtual environment is needed.
setlocal
cd /d "%~dp0"

where uv >nul 2>nul
if not errorlevel 1 goto run
if exist "%USERPROFILE%\.local\bin\uv.exe" goto addpath
echo Installing uv (one time only) ...
powershell -NoProfile -ExecutionPolicy Bypass -Command "irm https://astral.sh/uv/install.ps1 | iex"
:addpath
set "PATH=%USERPROFILE%\.local\bin;%PATH%"

:run
echo Starting SONIC Teleop Console (the first start downloads Python and Qt, please wait) ...
uv run --python 3.12 teleop_console.py
if errorlevel 1 (
    echo.
    echo The console stopped with an error. See the messages above.
    pause
)
