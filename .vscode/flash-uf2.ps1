param([Parameter(Mandatory)][ValidateSet('distance_check', 'imu_check')][string]$Target)

$ErrorActionPreference = 'Stop'
$buildDir = Join-Path (Split-Path $PSScriptRoot -Parent) 'build'
$cache = Join-Path $buildDir 'CMakeCache.txt'
if (!(Test-Path -LiteralPath $cache)) { throw 'Configure the project with the README build command first.' }
$cmakeLine = Select-String -LiteralPath $cache -Pattern '^CMAKE_COMMAND:INTERNAL=(.+)$'
$cmakeExe = $cmakeLine.Matches[0].Groups[1].Value
& $cmakeExe --build $buildDir --target $Target
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$tool = Get-Command picotool.exe -ErrorAction SilentlyContinue
$picotoolExe = if ($tool) { $tool.Source } else {
    Join-Path $env:USERPROFILE '.pico-sdk/picotool/2.3.1/picotool/picotool.exe'
}
& $picotoolExe load (Join-Path $buildDir "$Target.uf2") -fx
exit $LASTEXITCODE
