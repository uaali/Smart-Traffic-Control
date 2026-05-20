@echo off
setlocal

set SFML=C:\SFML-3.1.0
set TARGET=SmartTrafficControl.exe
set SRCS=src\main.cpp src\Vehicle.cpp src\Intersection.cpp src\Simulation.cpp
set FLAGS=-std=c++17 -O2 -Wall -Iinclude -static-libgcc -static-libstdc++ -I%SFML%\include
set LIBS=-L%SFML%\lib -lsfml-graphics -lsfml-window -lsfml-system

echo ============================================
echo   Smart Traffic Control -- SFML 3 Build
echo ============================================

:: Add CodeBlocks MinGW to PATH if present
if exist "C:\Program Files\CodeBlocks\MinGW\bin\g++.exe" (
    set "PATH=C:\Program Files\CodeBlocks\MinGW\bin;%PATH%"
)
if exist "C:\Program Files (x86)\CodeBlocks\MinGW\bin\g++.exe" (
    set "PATH=C:\Program Files (x86)\CodeBlocks\MinGW\bin;%PATH%"
)

where g++ >nul 2>&1
if %ERRORLEVEL%==0 (
    echo [INFO] Compiler: g++
    g++ %FLAGS% %SRCS% -o %TARGET% %LIBS%
    if %ERRORLEVEL%==0 (
        echo [OK]   Build succeeded: %TARGET%
        echo [NOTE] Ensure SFML DLLs from %SFML%\bin are in this folder.
    ) else (
        echo [ERR]  Build failed.
        echo [HINT] Is SFML 3.1.0 installed at %SFML%?
    )
    goto :end
)

echo [ERR] g++ not found.

:end
endlocal
pause
