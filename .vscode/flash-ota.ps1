# Builds the robot firmware and installs it over Wi-Fi through the glove
# (plugged into this laptop over USB, where it doubles as the console bridge).
# The robot must be powered and disarmed. Close any serial monitor on the
# glove's port first.
param([string]$Port)

$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent

& (Join-Path $PSScriptRoot 'flash-uf2.ps1') -Target robot -BuildOnly
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$image = [IO.File]::ReadAllBytes((Join-Path $root 'build/robot.bin'))

Add-Type -TypeDefinition @'
public static class Crc32 {
    public static uint Compute(byte[] data) {
        uint crc = 0xFFFFFFFF;
        foreach (byte b in data) {
            crc ^= b;
            for (int i = 0; i < 8; i++) crc = (crc >> 1) ^ (0xEDB88320u & (uint)-(int)(crc & 1));
        }
        return ~crc;
    }
}
'@
$crc = [Crc32]::Compute($image)

function Open-Port([string]$name) {
    $p = New-Object System.IO.Ports.SerialPort $name, 115200
    $p.DtrEnable = $true   # The Pico only sends once the port is "connected".
    $p.NewLine = "`n"
    $p.ReadTimeout = 3000
    $p.Open()
    return $p
}

# Reads lines until one starts with $prefix, skipping robot console output.
function Read-Reply($p, [string]$prefix, [int]$timeoutMs) {
    $deadline = [DateTime]::Now.AddMilliseconds($timeoutMs)
    while ([DateTime]::Now -lt $deadline) {
        try { $line = $p.ReadLine().Trim() } catch [TimeoutException] { continue }
        if ($line.StartsWith($prefix)) { return $line }
    }
    return $null
}

# Find the glove: the Pico (USB vendor 2E8A) that answers !id with !bridge.
$candidates = if ($Port) { @($Port) } else {
    Get-CimInstance Win32_PnPEntity |
        Where-Object { $_.DeviceID -match 'VID_2E8A' -and $_.Name -match '\((COM\d+)\)' } |
        ForEach-Object { [regex]::Match($_.Name, '\((COM\d+)\)').Groups[1].Value }
}
$bridge = $null
foreach ($name in $candidates) {
    try {
        $p = Open-Port $name
        Start-Sleep -Milliseconds 300
        $p.DiscardInBuffer()
        $p.WriteLine('!id')
        if (Read-Reply $p '!bridge' 1500) { $bridge = $p; break }
        $p.Close()
    } catch { Write-Host "$name busy or not the glove (close any serial monitor on it)." }
}
if (!$bridge) { throw 'Glove not found. Plug it in over USB and close the serial monitor.' }
Write-Host "Glove on $($bridge.PortName). Sending $($image.Length) bytes, CRC $('{0:x8}' -f $crc)."

$names = 'ok', 'robot is armed: send stop first', 'image too big', 'not started',
         'bad offset', 'CRC mismatch', 'flash write failed'

# Sends one !ota line and returns @(status, value), retrying lost packets.
function Send-Ota([string]$line) {
    for ($try = 0; $try -lt 6; $try++) {
        $bridge.WriteLine($line)
        $reply = Read-Reply $bridge '!ota' 4000
        if ($reply -match '^!ota (\d+) (\d+)') { return @([int]$Matches[1], [uint32]$Matches[2]) }
        Write-Host "  no reply ($reply), retrying..."
    }
    throw 'The robot stopped answering. Is it powered and in range? The glove LED should be solid.'
}

$r = Send-Ota "!ota begin $($image.Length) $('{0:x8}' -f $crc)"
if ($r[0] -ne 0) { throw "Robot refused the update: $($names[$r[0]])." }

$chunk = 1024
$offset = 0
$lastPercent = -10
while ($offset -lt $image.Length) {
    $count = [Math]::Min($chunk, $image.Length - $offset)
    $hex = [BitConverter]::ToString($image, $offset, $count).Replace('-', '')
    $r = Send-Ota "!ota data $offset $hex"
    if ($r[0] -eq 0) { $offset = [int]$r[1] }
    elseif ($r[0] -eq 4) { $offset = [int]$r[1] }  # Resume where the robot is.
    else { throw "Update failed at byte ${offset}: $($names[$r[0]])." }
    $percent = [int](100 * $offset / $image.Length)
    if ($percent -ge $lastPercent + 10) { Write-Host "  $percent%"; $lastPercent = $percent }
}

$r = Send-Ota '!ota end'
$bridge.Close()
if ($r[0] -ne 0) { throw "Update not installed: $($names[$r[0]]). The old firmware keeps running." }
Write-Host 'Verified. The robot is installing it and rebooting (a few seconds).'
