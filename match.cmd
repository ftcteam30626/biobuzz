@echo off
rem Pull the match logs from the Control Hub, then build the review pages.
rem Double-click this file, or type:  .\match      (add -KeepOnHub to leave the files on the hub)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\match_review\pull_and_build.ps1" %*
echo.
pause
