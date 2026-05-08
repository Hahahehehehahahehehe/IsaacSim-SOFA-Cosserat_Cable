@echo off
setlocal

set "ROOT=D:\Labworks\Project_Issac\sofa-master"
set "PIXI_ENV=%ROOT%\.pixi\envs\minimal"
set "SOFA_BUILD_DIR=%PIXI_ENV%\sofa-build"
set "SOFA_BUILD_TYPE=Release"
set "CONDA_PREFIX=%PIXI_ENV%"

call "D:\Work apps\Microsoft Visual Studio\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 exit /b %errorlevel%

set "PATH=%PIXI_ENV%;%PIXI_ENV%\Library\bin;%PIXI_ENV%\Scripts;%PIXI_ENV%\bin;%PATH%"
set "INCLUDE=%PIXI_ENV%\Library\include;%INCLUDE%"
set "LIB=%PIXI_ENV%\Library\lib;%LIB%"

cd /d "%ROOT%"

"%PIXI_ENV%\Library\bin\cmake.exe" ^
  -G Ninja ^
  -B "%SOFA_BUILD_DIR%" ^
  -S . ^
  -DCMAKE_INSTALL_PREFIX="%PIXI_ENV%" ^
  -DCMAKE_BUILD_TYPE="%SOFA_BUILD_TYPE%" ^
  -DCMAKE_C_FLAGS="/DWIN32 /D_WINDOWS /utf-8 /wd4819" ^
  -DCMAKE_CXX_FLAGS="/DWIN32 /D_WINDOWS /EHsc /utf-8 /wd4819" ^
  --preset minimal
if errorlevel 1 exit /b %errorlevel%

"%PIXI_ENV%\Library\bin\cmake.exe" --build "%SOFA_BUILD_DIR%" --target all
if errorlevel 1 exit /b %errorlevel%

"%PIXI_ENV%\Library\bin\cmake.exe" --build "%SOFA_BUILD_DIR%" --target install
if errorlevel 1 exit /b %errorlevel%

echo SOFA minimal build and install completed.
