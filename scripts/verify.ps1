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

# Match an installed C++ workload with a generator that this CMake can use.
# A Windows runner can change Visual Studio major versions without a label change.
$locator = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio/Installer/vswhere.exe"
if (-not (Test-Path -LiteralPath $locator)) {throw "Install Visual Studio 2022 or 2026 with Desktop development with C++."}
$instances = & $locator -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -version '[17.0,19.0)' -format json -utf8
if ($LASTEXITCODE -ne 0) { throw "Visual Studio discovery failed ($LASTEXITCODE)." }
$installed = @($instances | ConvertFrom-Json | ForEach-Object { $_ })
$onPath = Get-Command cmake.exe -ErrorAction SilentlyContinue
$cmake = $null
foreach ($instance in $installed) {
    $major = ([version]$instance.installationVersion).Major
    $generator = if ($major -eq 18) { "Visual Studio 18 2026" } else { "Visual Studio 17 2022" }
    $bundled = Join-Path $instance.installationPath 'Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe'
    foreach ($candidate in @($onPath.Source, $bundled)) {
        if (-not $candidate -or -not (Test-Path -LiteralPath $candidate)) { continue }
        $info = & $candidate -E capabilities | ConvertFrom-Json
        if ($LASTEXITCODE -ne 0) { throw "Cannot read CMake capabilities from $candidate." }
        $version = [version]"$($info.version.major).$($info.version.minor)"
        if ($version -ge [version]"3.21" -and $generator -in $info.generators.name) {
            $cmake = $candidate
            break
        }
    }
    if ($cmake) { break }
}
if (-not $cmake) {
    throw "No compatible C++ toolchain. Use Visual Studio 2022 with CMake 3.21+ or Visual Studio 2026 with CMake 4.2+."
}
Write-Host "Building with $generator and CMake $version"
$ctest = Join-Path (Split-Path -Parent $cmake) "ctest.exe"
$opts = @("-S", $project, "-B", $BuildDir, "-G", $generator, "-A", "x64", "-DBUILD_TESTING=ON")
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
