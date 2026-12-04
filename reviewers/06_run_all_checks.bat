@echo off
setlocal
call "%~dp0_common.bat" || exit /b 1
echo.
echo === Reviewer suite: tests + regenerate ===
echo Repo: %REPO_ROOT%
echo.
%PY% -m unittest discover -s tests -v
set TERR=%ERRORLEVEL%
echo.
%PY% analysis\regenerate_manuscript_outputs.py
set RERR=%ERRORLEVEL%
echo.
echo ---------- SUMMARY ----------
if %TERR%==0 (echo Tests: PASS) else (echo Tests: FAIL)
if %RERR%==0 (echo Regenerate: PASS) else (echo Regenerate: FAIL)
echo Checklist: reviewers\REVIEWER_CHECKLIST.md
echo Claims map: docs\CLAIMS.md
if not %TERR%==0 exit /b %TERR%
if not %RERR%==0 exit /b %RERR%
pause
exit /b 0
