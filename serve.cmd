@echo off
REM Start the DL24M control server (UDP 5599 + dashboard 5600) and open the
REM dashboard. Double-click this file, or run it from a terminal.
REM
REM Extra arguments are passed through, e.g.:
REM   serve.cmd --deadman 300
REM   serve.cmd --max-w 120 --trip-w 140
REM
REM Close the window (or Ctrl+C) to stop: the server switches the load off
REM before it exits.
setlocal
cd /d "%~dp0"
title DL24M control server
python -m atorch_dl24 serve --open %*
if errorlevel 1 (
  echo.
  echo Server exited with an error. Press any key to close.
  pause >nul
)
endlocal
