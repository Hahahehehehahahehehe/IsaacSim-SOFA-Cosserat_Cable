# Build the SofaDefrost/Cosserat SOFA plugin with MSVC + CMake (Windows).
#
# Usage from repo root after placing the source at external/Cosserat:
#   powershell -ExecutionPolicy Bypass -File tools/build_cosserat_plugin_vs2026.ps1
#
# The script intentionally uses a separate build directory under the Cosserat
# source tree and installs into the selected SOFA prefix. It does not rebuild SOFA.

param(
    [ValidateSet("Release", "Debug")]
    [string] $Configuration = "Release",

    [string] $Generator = "Visual Studio 18 2026",
    [string] $Architecture = "x64",
    [string] $VSInstance = "",

    [string] $SourceDir = "",
    [string] $BuildDir = "",
    [string] $SofaPrefix = "",
    [string] $InstallPrefix = "",

    [switch] $SkipInstall,

    [string[]] $CMakeArgs = @()
)

$ErrorActionPreference = "Stop"

function Resolve-RepoPath([string] $PathValue, [string] $Fallback) {
    if ([string]::IsNullOrWhiteSpace($PathValue)) {
        $PathValue = $Fallback
    }
    if ([System.IO.Path]::IsPathRooted($PathValue)) {
        return [System.IO.Path]::GetFullPath($PathValue)
    }
    return [System.IO.Path]::GetFullPath((Join-Path $Root $PathValue))
}

function Quote-Cmd([string] $Value) {
    return '"' + ($Value -replace '"', '\"') + '"'
}

if (-not $PSScriptRoot) {
    throw "PSScriptRoot is empty; run with: powershell -File tools/build_cosserat_plugin_vs2026.ps1"
}

$Root = Split-Path -Parent $PSScriptRoot
$SourceDir = Resolve-RepoPath $SourceDir "external\Cosserat"
$BuildDir = Resolve-RepoPath $BuildDir "external\Cosserat\build-vs2026"
$SofaPrefix = Resolve-RepoPath $SofaPrefix "sofa-master\.pixi\envs\minimal"
if ([string]::IsNullOrWhiteSpace($InstallPrefix)) {
    $InstallPrefix = $SofaPrefix
}
$InstallPrefix = Resolve-RepoPath $InstallPrefix $InstallPrefix
if ([string]::IsNullOrWhiteSpace($VSInstance)) {
    $DefaultVSInstance = "D:\Work apps\Microsoft Visual Studio"
    if (Test-Path $DefaultVSInstance) {
        $VSInstance = $DefaultVSInstance
    }
}

if (-not (Test-Path $SourceDir)) {
    throw "Cosserat source directory not found: $SourceDir. Clone or copy SofaDefrost/Cosserat there first."
}
if (-not (Test-Path (Join-Path $SourceDir "CMakeLists.txt"))) {
    $NestedSourceDir = Join-Path $SourceDir "Cosserat-master"
    if (Test-Path (Join-Path $NestedSourceDir "CMakeLists.txt")) {
        $SourceDir = [System.IO.Path]::GetFullPath($NestedSourceDir)
        if ([string]::IsNullOrWhiteSpace($BuildDir)) {
            $BuildDir = Join-Path $SourceDir "build-vs2026"
        }
    }
}
if (-not (Test-Path (Join-Path $SourceDir "CMakeLists.txt"))) {
    throw "CMakeLists.txt not found in Cosserat source directory: $SourceDir"
}
if (-not (Test-Path $SofaPrefix)) {
    throw "SOFA prefix not found: $SofaPrefix. Build SOFA first, or pass -SofaPrefix."
}

$Cmake = Join-Path $SofaPrefix "Library\bin\cmake.exe"
if (-not (Test-Path $Cmake)) {
    $cmdObj = Get-Command cmake.exe -ErrorAction SilentlyContinue
    if ($cmdObj) {
        $Cmake = $cmdObj.Source
    }
}
if (-not $Cmake -or -not (Test-Path $Cmake)) {
    throw "cmake.exe not found. Expected it in SOFA prefix or PATH."
}
New-Item -ItemType Directory -Force -Path $BuildDir | Out-Null

$configureArgs = @(
    "-G", $Generator,
    "-S", $SourceDir,
    "-B", $BuildDir,
    "-DCMAKE_BUILD_TYPE=$Configuration",
    "-DCMAKE_PREFIX_PATH=$SofaPrefix",
    "-DCMAKE_INSTALL_PREFIX=$InstallPrefix"
) + $CMakeArgs
if ($Generator -like "Visual Studio*") {
    $configureArgs = @("-G", $Generator, "-A", $Architecture) + $configureArgs[2..($configureArgs.Count - 1)]
    if (-not [string]::IsNullOrWhiteSpace($VSInstance)) {
        $configureArgs += "-DCMAKE_GENERATOR_INSTANCE=$VSInstance"
    }
}

$configure = (Quote-Cmd $Cmake) + " " + (($configureArgs | ForEach-Object { Quote-Cmd $_ }) -join " ")
$build = (Quote-Cmd $Cmake) + " --build " + (Quote-Cmd $BuildDir) + " --config " + $Configuration
if (-not $SkipInstall) {
    $build += " --target install"
}

Write-Host "cosserat_source=$SourceDir"
Write-Host "cosserat_build=$BuildDir"
Write-Host "cosserat_sofa_prefix=$SofaPrefix"
Write-Host "cosserat_install_prefix=$InstallPrefix"

Write-Host "cosserat_configure_start=1"
& $Cmake @configureArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

Write-Host "cosserat_build_start=1"
$buildArgs = @("--build", $BuildDir, "--config", $Configuration)
if (-not $SkipInstall) {
    $buildArgs += @("--target", "install")
}
& $Cmake @buildArgs
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

if (-not (Test-Path (Join-Path $BuildDir "CMakeCache.txt"))) {
    throw "Cosserat configure did not produce CMakeCache.txt: $BuildDir"
}

Write-Host "cosserat_build_status=ok"
