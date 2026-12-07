@echo off
setlocal
cd /d "%~dp0"
echo Starting 7-DOF Space Inchworm 3D Digital Twin & Teach Pendant on http://localhost:8080 ...
start "" "http://localhost:8080"
where python >nul 2>nul
if %errorlevel%==0 (
    python -m http.server 8080
) else (
    py -3 -m http.server 8080
)
endlocal
