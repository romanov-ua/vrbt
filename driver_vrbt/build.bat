@echo off
REM ═══════════════════════════════════════════════════════════════
REM  VRBT Driver — сборка под Windows x64
REM ═══════════════════════════════════════════════════════════════
REM  Требования:
REM    - Visual Studio 2019/2022 (с компонентом "Desktop C++")
REM      ИЛИ MinGW-w64 (https://www.mingw-w64.org/)
REM    - CMake 3.16+ (https://cmake.org/download/)
REM    - OpenVR SDK в папке ..\openvr
REM      (https://github.com/ValveSoftware/openvr/releases)
REM ═══════════════════════════════════════════════════════════════

setlocal

set BUILD_DIR=build_win64
set SOURCE_DIR=%~dp0

echo [1/3] Создание директории сборки...
if not exist "%SOURCE_DIR%\%BUILD_DIR%" mkdir "%SOURCE_DIR%\%BUILD_DIR%"
cd /d "%SOURCE_DIR%\%BUILD_DIR%"

echo [2/3] Конфигурация CMake...
cmake .. -G "Visual Studio 17 2022" -A x64 ^
  -DOPENVR_SDK_PATH="%SOURCE_DIR%\..\openvr"
if errorlevel 1 (
    echo ОШИБКА: CMake конфигурация провалилась.
    echo Проверь что OpenVR SDK лежит в папке ..\openvr
    pause
    exit /b 1
)

echo [3/3] Сборка Release...
cmake --build . --config Release
if errorlevel 1 (
    echo ОШИБКА: Сборка провалилась.
    pause
    exit /b 1
)

echo.
echo ✓ Сборка завершена!
echo   DLL: %SOURCE_DIR%\bin\win64\driver_vrbt.dll
echo.
echo Следующий шаг: запусти install_driver.bat
pause
