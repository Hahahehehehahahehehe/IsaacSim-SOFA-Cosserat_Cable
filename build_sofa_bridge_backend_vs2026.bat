@echo off
setlocal

set "ROOT=D:\Labworks\Project_Issac"
set "BACKEND_DIR=%ROOT%\sofa_bridge_backend"
set "BUILD_DIR=%BACKEND_DIR%\build"
set "SOFA_PREFIX=%ROOT%\sofa-master\.pixi\envs\minimal"

call "D:\Work apps\Microsoft Visual Studio\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 exit /b %errorlevel%

set "PATH=%SOFA_PREFIX%\bin;%SOFA_PREFIX%\Library\bin;%PATH%"

"%SOFA_PREFIX%\Library\bin\cmake.exe" ^
  -G Ninja ^
  -S "%BACKEND_DIR%" ^
  -B "%BUILD_DIR%" ^
  -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_PREFIX_PATH="%SOFA_PREFIX%"
if errorlevel 1 exit /b %errorlevel%

"%SOFA_PREFIX%\Library\bin\cmake.exe" --build "%BUILD_DIR%" --config Release
if errorlevel 1 exit /b %errorlevel%

echo sofa_bridge_backend build completed.
