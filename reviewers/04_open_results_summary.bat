@echo off
setlocal
call "%~dp0_common.bat" || exit /b 1
if not exist "%REPO_ROOT%\analysis\regenerated\manuscript_metrics_summary.json" (
  echo Regenerated summary not found. Running regenerator first...
  %PY% analysis\regenerate_manuscript_outputs.py
)
start "" "%REPO_ROOT%\analysis\regenerated\manuscript_metrics_summary.json"
start "" "%REPO_ROOT%\analysis\regenerated\table5_panel_b.md"
start "" "%REPO_ROOT%\analysis\regenerated\README_regenerated.md"
echo Opened regenerated summary files.
pause
