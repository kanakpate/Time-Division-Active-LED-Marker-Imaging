@echo off
rem Resolve repository root (parent of reviewers/)
set "REPO_ROOT=%~dp0.."
pushd "%REPO_ROOT%" >nul
set "REPO_ROOT=%CD%"
popd >nul
cd /d "%REPO_ROOT%"

where python >nul 2>&1
if not errorlevel 1 (
  set "PY=python"
  goto :eof
)
where py >nul 2>&1
if not errorlevel 1 (
  set "PY=py -3"
  goto :eof
)
echo Python was not found on PATH. Install Python 3.9+ and retry.
pause
exit /b 1
