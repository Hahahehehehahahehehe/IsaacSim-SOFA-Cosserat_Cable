@echo off
setlocal

set "ROOT=D:\Labworks\Project_Issac"
set "COSSERAT_DIR=%ROOT%\external\Cosserat"
if exist "%COSSERAT_DIR%\Cosserat-master\CMakeLists.txt" (
  set "COSSERAT_DIR=%COSSERAT_DIR%\Cosserat-master"
)
set "BUILD_DIR=%ROOT%\external\Cosserat\build-vs2026-headless"
set "SOFA_PREFIX=%ROOT%\sofa-master\.pixi\envs\minimal"
set "BUILD_TYPE=Release"

if not exist "%COSSERAT_DIR%\CMakeLists.txt" (
  echo Cosserat CMakeLists.txt not found: %COSSERAT_DIR%
  exit /b 1
)

call "D:\Work apps\Microsoft Visual Studio\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 exit /b %errorlevel%

set "PATH=%SOFA_PREFIX%\bin;%SOFA_PREFIX%\Library\bin;%SOFA_PREFIX%\Scripts;%PATH%"

"%SOFA_PREFIX%\Library\bin\cmake.exe" ^
  -G Ninja ^
  -S "%COSSERAT_DIR%" ^
  -B "%BUILD_DIR%" ^
  -DCMAKE_MAKE_PROGRAM="%SOFA_PREFIX%\Library\bin\ninja.exe" ^
  -DCMAKE_BUILD_TYPE="%BUILD_TYPE%" ^
  -DCMAKE_PREFIX_PATH="%SOFA_PREFIX%" ^
  -DCMAKE_INSTALL_PREFIX="%SOFA_PREFIX%" ^
  -DCOSSERAT_HEADLESS=ON
if errorlevel 1 exit /b %errorlevel%

"%SOFA_PREFIX%\Library\bin\cmake.exe" --build "%BUILD_DIR%" --config "%BUILD_TYPE%" --target install
if errorlevel 1 exit /b %errorlevel%

echo cosserat_plugin_build_status=ok
