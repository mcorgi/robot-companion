# Builds one firmware image into build/ and flashes it to the Pico W connected
# over USB. robot and the checks go on the robot's Pico W; glove goes on the
# glove's Pico W; bridge goes on the Pico W that stays on the laptop. Connect only the board you are flashing. -BuildOnly skips flashing.
param(
    [Parameter(Mandatory)]
    [ValidateSet('robot', 'glove', 'bridge', 'imu_check', 'distance_check', 'oled_check', 'motor_check', 'motor_sweep', 'motor_position', 'system_check_1', 'system_check_2', 'system_check_3', 'eyes_demo')]
    [string]$Target,
    [switch]$BuildOnly
)

$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$sdk = Join-Path $env:USERPROFILE '.pico-sdk'

function Find-Tool([string]$name, [string]$fallback) {
    $tool = Get-Command $name -ErrorAction SilentlyContinue
    if ($tool) { return $tool.Source }
    if (Test-Path -LiteralPath $fallback) { return $fallback }
    throw "Could not find $name. Install the Raspberry Pi Pico VS Code extension."
}

$cmakeExe = Find-Tool 'cmake.exe' (Join-Path $sdk 'cmake/v4.3.4/bin/cmake.exe')
$ninjaExe = Find-Tool 'ninja.exe' (Join-Path $sdk 'ninja/v1.13.2/ninja.exe')
$picotoolExe = Find-Tool 'picotool.exe' (Join-Path $sdk 'picotool/2.3.1/picotool/picotool.exe')

# CMake and picotool print progress on stderr. Rely on exit codes, not stderr,
# so Windows PowerShell 5.1 does not treat that text as a failure.
$ErrorActionPreference = 'Continue'

$buildDir = Join-Path $root 'build'
$board = switch ($Target) { 'glove' { 'GLOVE Pico W' } 'bridge' { 'BRIDGE Pico W (laptop)' } default { 'ROBOT Pico W' } }

# Configure build/ the first time. A build/ made for another board (the robot
# used to target the Pico 2 W) holds generated files only, so it is recreated.
$cache = Join-Path $buildDir 'CMakeCache.txt'
if ((Test-Path -LiteralPath $cache) -and
    !(Select-String -LiteralPath $cache -Pattern '^PICO_BOARD:STRING=pico_w$' -Quiet)) {
    Write-Host 'build/ was configured for a different board. Recreating it for the Pico W...'
    Remove-Item -LiteralPath $buildDir -Recurse -Force
}
if (!(Test-Path -LiteralPath $cache)) {
    Write-Host 'Configuring build/ for the Pico W...'
    & $cmakeExe -S $root -B $buildDir -G Ninja "-DCMAKE_MAKE_PROGRAM=$ninjaExe"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

& $cmakeExe --build $buildDir --target $Target
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$uf2 = Join-Path $buildDir "$Target.uf2"
Write-Host "Built $uf2"
if ($BuildOnly) { exit 0 }

Write-Host "Flashing the $board. Only that board should be plugged in over USB."
# -f reboots a running board into BOOTSEL, -x starts the new program afterwards.
& $picotoolExe load $uf2 -fx
if ($LASTEXITCODE -ne 0) {
    Write-Host 'Flash failed. Hold BOOTSEL while plugging the board in, then run the task again.'
}
exit $LASTEXITCODE
