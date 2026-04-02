@echo off
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvarsall.bat" x64
if errorlevel 1 (
    echo ERROR: Failed to set up VS environment
    exit /b 1
)
echo VS environment set up successfully

cd /d "C:\Users\fb_11\Desktop\claude\iridescence"

rem Add pixi env tools to PATH (cmake, ninja, colcon, python) on top of VS env
set "PIXI_ENV=C:\Users\fb_11\Desktop\claude\iridescence\.pixi\envs\default"
set "PATH=%PIXI_ENV%\Scripts;%PIXI_ENV%\Library\bin;%PIXI_ENV%;%PATH%"

echo Running colcon build...
colcon build --paths . --cmake-args -DCMAKE_TOOLCHAIN_FILE=C:/dev/vcpkg/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows -DVCPKG_APPLOCAL_DEPS=OFF -DBUILD_EXAMPLES=ON -G Ninja
echo Build exit code: %ERRORLEVEL%
exit /b %ERRORLEVEL%
