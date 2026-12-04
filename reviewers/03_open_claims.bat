@echo off
setlocal
call "%~dp0_common.bat" || exit /b 1
start "" "%REPO_ROOT%\docs\CLAIMS.md"
echo Opened docs\CLAIMS.md
pause
