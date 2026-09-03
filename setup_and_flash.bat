@echo off
setlocal EnableExtensions EnableDelayedExpansion

REM Usage:
REM   setup_and_flash.bat [COM_PORT] [IDF_VERSION]
REM Example:
REM   setup_and_flash.bat COM9 v5.5.2

set "COM_PORT=%~1"
if "%COM_PORT%"=="" set "COM_PORT=COM9"

set "IDF_VERSION=%~2"
if "%IDF_VERSION%"=="" set "IDF_VERSION=v5.5.2"

set "PROJECT_DIR=%~dp0"
set "PROJECT_DIR=%PROJECT_DIR:~0,-1%"
set "ESP_ROOT=%USERPROFILE%\esp"
set "ESP_IDF_DIR=%ESP_ROOT%\%IDF_VERSION%\esp-idf"

echo.
echo [1/6] Checking required tools...
where git >nul 2>nul
if errorlevel 1 (
  echo ERROR: git not found. Install Git for Windows first.
  exit /b 1
)

where py >nul 2>nul
if errorlevel 1 (
  echo ERROR: Python launcher 'py' not found. Install Python 3 first.
  exit /b 1
)

echo.
echo [2/6] Ensuring ESP-IDF repo exists: %ESP_IDF_DIR%
if not exist "%ESP_IDF_DIR%\export.bat" (
  if not exist "%ESP_ROOT%\%IDF_VERSION%" mkdir "%ESP_ROOT%\%IDF_VERSION%"
  echo Cloning ESP-IDF %IDF_VERSION%...
  git clone --recursive --branch "%IDF_VERSION%" https://github.com/espressif/esp-idf.git "%ESP_IDF_DIR%"
  if errorlevel 1 (
    echo ERROR: Failed to clone ESP-IDF.
    exit /b 1
  )
) else (
  echo ESP-IDF already present.
)

echo.
echo [3/6] Installing ESP-IDF tools for esp32h2...
call "%ESP_IDF_DIR%\install.bat" esp32h2
if errorlevel 1 (
  echo ERROR: ESP-IDF tools installation failed.
  exit /b 1
)

echo.
echo [4/6] Exporting ESP-IDF environment...
call "%ESP_IDF_DIR%\export.bat"
if errorlevel 1 (
  echo ERROR: Failed to export ESP-IDF environment.
  exit /b 1
)

echo.
echo [5/6] Building project...
cd /d "%PROJECT_DIR%"
idf.py set-target esp32h2
if errorlevel 1 (
  echo ERROR: Failed to set target esp32h2.
  exit /b 1
)

idf.py build
if errorlevel 1 (
  echo ERROR: Build failed.
  exit /b 1
)

echo.
echo [6/6] Flashing to %COM_PORT%...
idf.py -p %COM_PORT% flash
if errorlevel 1 (
  echo ERROR: Flash failed on %COM_PORT%.
  exit /b 1
)

echo.
echo SUCCESS: Build + flash complete on %COM_PORT%.
echo Optional monitor command:
echo   idf.py -p %COM_PORT% monitor
exit /b 0

