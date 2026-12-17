@echo off
setlocal
pushd "%~dp0" || (pause & exit /b 1)
for %%P in (".venv\Scripts\python.exe" "py -3" "python" "py -3.8") do (
    %%~P -B -c "import LoadCodeUI" >nul 2>&1
    if not errorlevel 1 (
        %%~P LoadCodeUI.py
        goto done
    )
)
echo Khong the nap LoadCodeUI. Hay kiem tra Python va PySide6.
choice /c YN /m "Cai PySide6 vao .venv cua du an va chay lai (Y/N)?"
if not "%errorlevel%"=="1" goto failed
if exist ".venv\Scripts\python.exe" goto install
if exist "D:\Program Storage\PYTHON_3_10_0__\python.exe" (
    "D:\Program Storage\PYTHON_3_10_0__\python.exe" -m venv .venv
) else (
    py -3 -m venv .venv || python -m venv .venv
)
if errorlevel 1 goto failed
:install
".venv\Scripts\python.exe" -m pip install PySide6 || goto failed
".venv\Scripts\python.exe" LoadCodeUI.py
goto done

:failed
popd
pause
exit /b 1

:done
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%

