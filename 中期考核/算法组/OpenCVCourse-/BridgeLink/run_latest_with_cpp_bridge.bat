@echo off
setlocal
cd /d "%~dp0"
rem If the Visual Studio debugger or a standalone preview is still running,
rem it owns COM3 through send.h. Refuse before touching the hardware.
tasklist /FI "IMAGENAME eq OpenCVCourse-.exe" /NH | find /I "OpenCVCourse-.exe" >nul
if not errorlevel 1 (
  echo OpenCVCourse-.exe is already running and may own COM3.
  echo Stop Visual Studio debugging or close the preview window, then retry.
  pause
  exit /b 1
)
rem C++ bridge automatically launches ..\x64\Release\OpenCVCourse-.exe
rem with YAW_AIM_STREAM=1 and owns COM3 itself. No Python is involved.
"%~dp0YawBridge.exe" --port COM3
echo.
echo C++ bridge finished. Normal exit sends G 90 90 to recenter.
pause
