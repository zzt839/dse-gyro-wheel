@echo off
chcp 65001 >nul
title 打包 DSE 方向盘
cd /d "%~dp0"

echo ============================================
echo   打包 DSE-Wheel.exe
echo ============================================
echo.

python -c "import PyInstaller" 2>nul
if errorlevel 1 (
    echo [1/3] 安装 PyInstaller...
    python -m pip install --quiet pyinstaller || goto :fail
) else (
    echo [1/3] PyInstaller 已安装
)

echo [2/3] 清理旧产物...
if exist build rmdir /s /q build
if exist DSE-Wheel.spec del /q DSE-Wheel.spec

echo [3/3] 打包中（约 30 秒）...
python -m PyInstaller --noconfirm --clean --onefile --windowed ^
    --name "DSE-Wheel" ^
    --exclude-module numpy --exclude-module mss ^
    app.py
if errorlevel 1 goto :fail

echo.
echo 打包完成: dist\DSE-Wheel.exe
echo.
pause
exit /b 0

:fail
echo.
echo [失败] 请检查上面的错误信息。
pause
exit /b 1
