@echo off
setlocal
cd /d "%~dp0"

where py >nul 2>nul
if not errorlevel 1 goto use_launcher

python "%~dp0tools\engine.py" build
goto check_result

:use_launcher
py -3 "%~dp0tools\engine.py" build

:check_result
if errorlevel 1 goto build_failed

echo.
echo Build complete. Run bin\demo.exe to start the playground.
pause
exit /b 0

:build_failed
echo.
echo Build failed. Check that Python, CMake, MinGW, and SFML are installed.
pause
exit /b 1
