@echo off
setlocal
title Building Godot Voxel Engine (x86_64)

echo ========================================================
echo Building Godot Editor and Release Template with Voxel Tools
echo ========================================================

cd /d "%~dp0godot"

echo Current directory: %CD%
echo Running SCons with %NUMBER_OF_PROCESSORS% parallel jobs...
echo.

echo [1/2] Building editor (target=editor)...
scons platform=windows target=editor accesskit=no d3d12=no angle=no -j%NUMBER_OF_PROCESSORS%
if %ERRORLEVEL% NEQ 0 goto :build_failed

echo.
echo [2/2] Building release template (target=template_release)...
scons platform=windows target=template_release accesskit=no d3d12=no angle=no -j%NUMBER_OF_PROCESSORS%
if %ERRORLEVEL% NEQ 0 goto :build_failed

echo.
echo ========================================================
echo BUILD SUCCESSFUL!
echo Editor: godot\bin\godot.windows.editor.x86_64.exe
echo Template Release: godot\bin\godot.windows.template_release.x86_64.exe
echo ========================================================
goto :done

:build_failed
echo.
echo ========================================================
echo BUILD FAILED!
echo Ensure Visual Studio 2022 (MSVC C++) and SCons are installed.
echo ========================================================

:done
echo.
pause
