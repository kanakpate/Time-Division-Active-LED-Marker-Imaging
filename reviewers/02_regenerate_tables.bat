@echo off
setlocal
call "%~dp0_common.bat" || exit /b 1
echo.
echo === Reviewer check: regenerate Tables 2-5 / Fig. 4 from immutable logs ===
echo Repo: %REPO_ROOT%
echo.
%PY% analysis\regenerate_manuscript_outputs.py
set ERR=%ERRORLEVEL%
echo.
if %ERR%==0 (
  echo PASS: outputs written under analysis\regenerated\
  echo Open: analysis\regenerated\manuscript_metrics_summary.json
) else (
  echo FAIL: regenerator exited with code %ERR%.
)
pause
exit /b %ERR%
