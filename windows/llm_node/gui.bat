@echo off
cd /d "%~dp0..\..\pixi_ws"
pixi run .\ros2env.bat python ..\windows\llm_node\gui.py
if errorlevel 1 pause
