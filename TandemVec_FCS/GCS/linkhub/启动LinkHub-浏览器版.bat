@echo off
rem UniGNC LinkHub browser-edition launcher.
rem This console window IS the service manager: close it to stop service and release serial port.
title UniGNC LinkHub Service Manager - close to stop
cd /d "%~dp0.."
echo Browser edition: UI opens in your default browser; this console manages the service.
py -3.12 -m linkhub.server --host 0.0.0.0 --open-browser
echo.
echo Service stopped. If serial start failed, see messages above (port may be occupied).
pause