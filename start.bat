@echo off
chcp 65001 >nul
title DSE 陀螺仪方向盘
cd /d "%~dp0"

echo ============================================
echo   DualSense 陀螺仪 -^> vJoy 方向盘
echo   竖持手柄像方向盘一样转动即可转向
echo ============================================
echo.

python app.py %*

if errorlevel 1 (
    echo.
    echo [出错] 请检查上面的提示。
    pause
)
