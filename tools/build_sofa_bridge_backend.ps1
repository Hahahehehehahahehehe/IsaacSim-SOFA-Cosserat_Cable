# Build sofa_bridge_backend.dll with MSVC + CMake (Windows).
# Use when plain PowerShell fails with: fatal error C1083 cannot open include file 'cstddef'
#
# Usage (from repo root):
#   powershell -ExecutionPolicy Bypass -File tools/build_sofa_bridge_backend.ps1
# Optional: -Configuration Debug

param(
    [ValidateSet("Release", "Debug")]
    [string] $Configuration = "Release"
)

$ErrorActionPreference = "Stop"
if (-not $PSScriptRoot) {
    throw "PSScriptRoot is empty; run with: powershell -File tools/build_sofa_bridge_backend.ps1"
}
$Root = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $Root "sofa_bridge_backend\build"

$Pf86 = [Environment]::GetEnvironmentVariable("ProgramFiles(x86)")
$VcvarsCandidates = @(
    (Join-Path $env:ProgramFiles "Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"),
    (Join-Path $env:ProgramFiles "Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat")
)
if ($Pf86) {
    $VcvarsCandidates += (Join-Path $Pf86 "Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat")
}
# Fallback: flat VS install under "Work apps" (8.3 path avoids spaces in cmd /c)
$VcvarsCandidates += "D:\WORKAP~1\MICROS~2\VC\Auxiliary\Build\vcvars64.bat"

$Vcvars = $VcvarsCandidates | Where-Object { $_ -and (Test-Path $_) } | Select-Object -First 1

if (-not $Vcvars) {
    throw "vcvars64.bat not found. Install VS 2022 C++ workload or edit this script with your vcvars path."
}

$Cmake = $null
$cmdObj = Get-Command cmake.exe -ErrorAction SilentlyContinue
if ($cmdObj) {
    $Cmake = $cmdObj.Source
}
if (-not $Cmake) {
    $CmakeFallback = "C:\Program Files\CMake\bin\cmake.exe"
    if (Test-Path $CmakeFallback) { $Cmake = $CmakeFallback }
}
if (-not $Cmake) {
    throw "cmake.exe not found. Add CMake to PATH or install Kitware CMake."
}

$arg = "call `"$Vcvars`" && `"$Cmake`" --build `"$BuildDir`" --config $Configuration"
& cmd.exe /c $arg
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
Write-Host "sofa_bridge_backend build ok ($Configuration): $(Join-Path $BuildDir 'sofa_bridge_backend.dll')"
