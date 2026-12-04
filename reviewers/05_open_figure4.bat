@echo off
setlocal
call "%~dp0_common.bat" || exit /b 1
if not exist "%REPO_ROOT%\analysis\regenerated\figure4_trial_abs_errors.svg" (
  echo Fig. 4 not found. Running regenerator first...
  %PY% analysis\regenerate_manuscript_outputs.py
)
start "" "%REPO_ROOT%\analysis\regenerated\figure4_trial_abs_errors.svg"
if exist "%REPO_ROOT%\figures\Fig4_matched_absolute_errors_regenerated.svg" (
  start "" "%REPO_ROOT%\figures\Fig4_matched_absolute_errors_regenerated.svg"
)
echo Opened Fig. 4 SVG.
pause
