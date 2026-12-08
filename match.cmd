@echo off
rem Pull the match logs from the Control Hub, then build the review pages.
rem Double-click this file, or type:  .\match      (add --keep to leave the files on the hub)
py "%~dp0match.py" %*
echo.
pause
