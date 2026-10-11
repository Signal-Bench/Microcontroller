@echo off
rem SignalBench battery + CAN BLE visualizer. Double-click for live mode.
rem Extra args pass through, e.g.  run.bat --capture raw.jsonl
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Creating .venv ...
  py -3 -m venv .venv || python -m venv .venv || goto :fail
  ".venv\Scripts\python.exe" -m pip install -r requirements.txt || goto :fail
)
".venv\Scripts\python.exe" app.py %*
echo.
pause
exit /b 0
:fail
echo Setup failed.
pause
exit /b 1
