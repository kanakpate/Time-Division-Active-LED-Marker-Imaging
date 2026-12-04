@echo off
setlocal
cd /d "%~dp0"
where python >nul 2>&1
if errorlevel 1 (
  where py >nul 2>&1
  if errorlevel 1 (
    echo Python was not found. Install Python 3 and retry.
    pause
    exit /b 1
  )
  py -3 "%~dp000_reviewer_menu.py"
) else (
  python "%~dp000_reviewer_menu.py"
)
pause
