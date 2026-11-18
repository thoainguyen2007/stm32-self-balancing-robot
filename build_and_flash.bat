@echo off
setlocal enabledelayedexpansion

echo ===============================================
echo STM32 Build and Flash
echo ===============================================

REM Chuyển về thư mục chứa file batch này
cd /d "%~dp0"

@REM  REM 1. Clean & Tạo folder build
@REM  if exist build rmdir /s /q build
@REM  mkdir build

REM 1. Tạo folder build nếu chưa có
if not exist build mkdir build

REM 2. Configure CMake
echo.
echo [1/3] Configuring...
cmake -B build -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
if %ERRORLEVEL% neq 0 goto :FAIL

REM 3. Build
echo.
echo [2/3] Building...
cmake --build build
if %ERRORLEVEL% neq 0 goto :FAIL

REM 4. Flash
echo.
echo [3/3] Flashing...
echo ===============================================

for %%f in (build\*.elf) do (
    echo Target: %%~nxf
    REM Thêm mode=UR để luôn nạp thành công kể cả khi chip đang bị khóa SWD
    STM32_Programmer_CLI -c port=SWD mode=UR -w "%%f" 0x08000000 -v -rst
    if !ERRORLEVEL! equ 0 goto :SUCCESS
)

echo [ERROR] No .elf file found or flashing failed!
:FAIL
echo.
echo Process Failed!
pause
exit /b 1

:SUCCESS
echo.
echo Done!
echo.
pause
endlocal