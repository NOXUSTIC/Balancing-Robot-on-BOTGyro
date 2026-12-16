# OtaUpload.ps1 - upload a sketch to the robot over Wi-Fi (OTA), no USB cable.
#
#   & .\OtaUpload.ps1 -Address 192.168.1.50                   # uploads 2_Balancing\SelfBalancingESP32
#   & .\OtaUpload.ps1 -Address balancebot.local -Sketch <folder>
#
# Reads the OTA password from the sketch's secrets.h (never printed).
# The motors switch OFF when the upload starts - hold the robot.
param(
  [Parameter(Mandatory)] [string] $Address,
  [string] $Sketch = (Join-Path (Split-Path $PSScriptRoot) "2_Balancing\SelfBalancingESP32")
)
$ErrorActionPreference = "Stop"
$cli = "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"

$ip = $null
if (-not [System.Net.IPAddress]::TryParse($Address, [ref]$ip)) {
  $ip = [System.Net.Dns]::GetHostAddresses($Address) | Where-Object { $_.AddressFamily -eq 'InterNetwork' } | Select-Object -First 1
  if (-not $ip) { throw "Can't find '$Address' on the network" }
}

$pass = ""
$secrets = Join-Path $Sketch "secrets.h"
if (Test-Path $secrets) {
  $m = Select-String -Path $secrets -Pattern '^\s*#define\s+OTA_PASS\s+"([^"]*)"' | Select-Object -First 1
  if ($m) { $pass = $m.Matches[0].Groups[1].Value }
}

$cliArgs = @("upload", "--fqbn", "esp32:esp32:esp32", "-p", "$ip", "-l", "network")
if ($pass) { $cliArgs += @("--upload-field", "password=$pass") }
$cliArgs += $Sketch

& $cli compile --fqbn esp32:esp32:esp32 $Sketch 2>&1 | Select-String -Pattern "error|Sketch uses"
# Run through cmd so the uploader's progress on stderr isn't treated as a PowerShell error.
$quoted = ($cliArgs | ForEach-Object { if ($_ -match '\s') { "`"$_`"" } else { $_ } }) -join ' '
$lines = cmd /c "`"$cli`" $quoted 2>&1"
$code = $LASTEXITCODE
$lines | Where-Object { $_ -notmatch '^Uploading: \[' } | ForEach-Object { if ($pass) { $_ -replace [regex]::Escape($pass), "****" } else { $_ } }
"upload exit code: $code"
