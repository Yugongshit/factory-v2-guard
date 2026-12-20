@echo off
setlocal
chcp 65001 >nul
title Factory Warehouse V2
pushd "%~dp0.." || exit /b 2
if not exist "runtime\python.exe" (
    echo Missing runtime. Extract the entire Windows Release zip first.
    pause
    exit /b 2
)
"runtime\python.exe" -X utf8 -u -B "main.py" --self-test
set "RC=%ERRORLEVEL%"
popd
if not defined WAREHOUSE_TEST pause
exit /b %RC%
