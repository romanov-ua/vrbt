@echo off
title VRBT Driver Installer
echo ================================================
echo  VRBT OpenVR Driver Installer
echo ================================================
echo.

set DRIVER_DIR=%~dp0
if "%DRIVER_DIR:~-1%"=="\" set DRIVER_DIR=%DRIVER_DIR:~0,-1%

echo Папка драйвера:
echo   %DRIVER_DIR%
echo.

if not exist "%DRIVER_DIR%\bin\win64\driver_vrbt.dll" (
    echo ОШИБКА: Файл не найден:
    echo   %DRIVER_DIR%\bin\win64\driver_vrbt.dll
    echo.
    echo Сначала запусти build.bat для сборки DLL.
    echo.
    pause
    exit /b 1
)
echo OK: driver_vrbt.dll найден.
echo.

set VRPATHREG=

REM Метод 1: реестр (HKLM)
for /f "tokens=2*" %%A in ('reg query "HKLM\SOFTWARE\WOW6432Node\Valve\Steam" /v InstallPath 2^>nul') do set STEAM_REG=%%B
if defined STEAM_REG (
    if exist "%STEAM_REG%\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" (
        set VRPATHREG=%STEAM_REG%\steamapps\common\SteamVR\bin\win64\vrpathreg.exe
        echo OK: SteamVR найден через реестр.
    )
)

REM Метод 2: реестр (HKCU)
if not defined VRPATHREG (
    for /f "tokens=2*" %%A in ('reg query "HKCU\SOFTWARE\Valve\Steam" /v SteamPath 2^>nul') do set STEAM_REG2=%%B
    if defined STEAM_REG2 (
        set STEAM_REG2=%STEAM_REG2:/=\%
        if exist "%STEAM_REG2%\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" (
            set VRPATHREG=%STEAM_REG2%\steamapps\common\SteamVR\bin\win64\vrpathreg.exe
            echo OK: SteamVR найден через реестр пользователя.
        )
    )
)

REM Метод 3: стандартные папки
if not defined VRPATHREG (
    for %%P in ("C:\Program Files (x86)\Steam" "C:\Program Files\Steam" "D:\Steam" "D:\Program Files (x86)\Steam" "E:\Steam") do (
        if exist "%%~P\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" (
            set VRPATHREG=%%~P\steamapps\common\SteamVR\bin\win64\vrpathreg.exe
            echo OK: SteamVR найден в %%~P
        )
    )
)

REM Метод 4: ручной ввод
if not defined VRPATHREG (
    echo Не удалось найти vrpathreg.exe автоматически.
    echo.
    echo Найди его вручную, обычно путь такой:
    echo   C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe
    echo.
    echo Введи полный путь к vrpathreg.exe
    echo (нажми Enter чтобы перейти к ручной установке через openvrpaths.vrpath):
    set /p VRPATHREG="Путь: "
)

if not defined VRPATHREG goto :manual_install
if "%VRPATHREG%"=="" goto :manual_install
if not exist "%VRPATHREG%" (
    echo Файл не найден: %VRPATHREG%
    goto :manual_install
)

echo.
echo Регистрация: "%VRPATHREG%" adddriver "%DRIVER_DIR%"
echo.
"%VRPATHREG%" adddriver "%DRIVER_DIR%"

if errorlevel 1 (
    echo vrpathreg вернул ошибку. Пробуем ручную установку...
    goto :manual_install
)

echo.
echo ================================================
echo  Готово! Перезапусти SteamVR.
echo ================================================
pause
exit /b 0

:manual_install
echo.
echo ================================================
echo  РУЧНАЯ УСТАНОВКА
echo ================================================
echo.
set VRPATH_FILE=%LOCALAPPDATA%\openvr\openvrpaths.vrpath

if not exist "%VRPATH_FILE%" (
    echo ОШИБКА: Файл не найден: %VRPATH_FILE%
    echo Запусти SteamVR хотя бы один раз и повтори.
    pause
    exit /b 1
)

echo Текущее содержимое openvrpaths.vrpath:
echo ----------------------------------------
type "%VRPATH_FILE%"
echo.
echo ----------------------------------------
echo.
echo Нужно добавить в секцию "external_drivers" путь:
echo   %DRIVER_DIR%
echo.
echo Инструкция:
echo  1. В открывшемся Блокноте найди строку:  "external_drivers" : [
echo  2. Если пустой список  []  — замени на:
echo     "external_drivers" : [ "%DRIVER_DIR:\=\\%" ],
echo  3. Если уже есть записи — добавь через запятую перед ]
echo  4. Сохрани файл (Ctrl+S) и перезапусти SteamVR.
echo.
notepad "%VRPATH_FILE%"
pause
exit /b 0
