[CmdletBinding()]
param(
    [string]$BuildDir,
    [string]$SdkRoot = "",
    [ValidateSet("Debug","Release")]
    [string]$Configuration = "Release",
    [switch]$WithSimOne
)
$ErrorActionPreference = "Stop"
$project = Split-Path -Parent $PSScriptRoot
if (-not $BuildDir) {
    $dirName = if ($WithSimOne) {"build-simone"} else {"build"}
    $BuildDir = Join-Path $project $dirName
}

# Use VS's bundled CMake when the developer shell has no cmake on PATH.
$cmake = Get-Command cmake.exe -ErrorAction SilentlyContinue
if ($cmake) {
    $cmake = $cmake.Source
} else {
    $locator = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio/Installer/vswhere.exe"
    if (-not (Test-Path -LiteralPath $locator)) {throw "Install CMake 3.21+ and Visual Studio 2022 C++."}
    $vs = & $locator -latest -products '*' -version '[17.0,18.0)' -property installationPath
    if (-not $vs) {throw "Visual Studio 2022 was not found."}
    $cmake = Join-Path $vs 'Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe'
}
$ctest = Join-Path (Split-Path -Parent $cmake) "ctest.exe"
$opts = @("-S", $project, "-B", $BuildDir, "-G", "Visual Studio 17 2022", "-A", "x64", "-DBUILD_TESTING=ON")
if ($WithSimOne) {
    if (-not $SdkRoot) { $SdkRoot = $env:SIMONE_SDK_ROOT }
    if (-not $SdkRoot) { throw "Supply -SdkRoot or set SIMONE_SDK_ROOT." }
    $opts += @("-DADAS_WITH_SIMONE=ON", "-DSIMONE_SDK_ROOT=$SdkRoot")
} else {
    $opts += "-DADAS_WITH_SIMONE=OFF"
}
& $cmake @opts
if ($LASTEXITCODE) {throw "CMake configuration failed ($LASTEXITCODE)"}
& $cmake --build $BuildDir --config $Configuration --parallel 4 -- /nodeReuse:false
if ($LASTEXITCODE) {throw "Build failed ($LASTEXITCODE)"}
& $ctest --test-dir $BuildDir -C $Configuration --timeout 120 -j 4 --output-on-failure --output-junit results.xml
if ($LASTEXITCODE) {throw "CTest failed ($LASTEXITCODE)"}
