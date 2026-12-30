@echo off
title LinkHub Pilot HIL - Ctrl+C to stop
cd /d "%~dp0"
if exist "resources\linkhub-service\linkhub-service.exe" (
  "resources\linkhub-service\linkhub-service.exe" --offline --host 127.0.0.1 --no-broadcast --open-pilot
) else (
  cd /d "%~dp0.."
  py -3.12 -m linkhub.server --offline --host 127.0.0.1 --no-broadcast --open-pilot
)
if errorlevel 1 pause
