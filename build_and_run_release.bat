@echo off
setlocal
cd /d "%~dp0"

if not exist "build\release\build.ninja" (
    echo [1/3] Configuring project ^(clang-release^)...
    cmake --preset clang-release
    if errorlevel 1 goto :error
)

echo [2/3] Building project ^(clang-release^)...
cmake --build --preset clang-release
if errorlevel 1 goto :error

echo [3/3] Running voxel_game.exe ^(Release^)...
"build\release\voxel_game.exe" %*
if errorlevel 1 goto :error

exit /b 0

:error
echo.
echo [ERROR] Build or run failed.
pause
exit /b 1
