@echo off
rem Bam dup de chay ung dung do goc lech. Huong dan: README.md
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start.ps1" %*
if errorlevel 1 pause
