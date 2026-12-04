@echo off
setlocal
call "%~dp0_common.bat" || exit /b 1
echo.
echo === Reviewer check: unit tests (no hardware) ===
echo Repo: %REPO_ROOT%
echo.
%PY% -m unittest discover -s tests -v
set ERR=%ERRORLEVEL%
echo.
if %ERR%==0 (echo PASS: all tests OK.) else (echo FAIL: tests reported errors.)
pause
exit /b %ERR%
