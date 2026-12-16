# AutoTune.ps1 - try several values of one gain on the LIVE robot (no upload,
# no restart), measure each, keep the best.
#
# Needs SelfBalancingESP32 (2_Balancing) running - it accepts lines like "KX 0.05"
# and prints telemetry with buzz/fallen fields.
#
# Example:
#   & .\AutoTune.ps1 -Gain KX -Values @(0,0.02,0.04,0.06)                     # USB
#   & .\AutoTune.ps1 -Gain KX -Values @(0,0.02,0.04) -Address balancebot.local # Wi-Fi
#
param(
  [Parameter(Mandatory)] [string]   $Gain,          # KP KI KD KS KX KT SP
  [Parameter(Mandatory)] [double[]] $Values,
  [string] $Port = "",
  [string] $Address = "",                          # robot IP or name -> use Wi-Fi
  [int]    $SettleSec  = 3,
  [int]    $MeasureSec = 15
)

$ErrorActionPreference = "Stop"
. "$PSScriptRoot\RobotLink.ps1"
$p = New-RobotLink -Port $Port -Address $Address
$Port = $p.Target
Start-Sleep -Milliseconds 300
$p.DiscardInBuffer()

function Read-For([double]$sec) {
  $end = (Get-Date).AddSeconds($sec); $buf = ""
  while ((Get-Date) -lt $end) { $buf += $p.ReadExisting(); Start-Sleep -Milliseconds 50 }
  return $buf
}

function Parse([string]$text) {
  foreach ($l in ($text -split "`n")) {
    if ($l -match "^angle:([-\d.]+),target:[-\d.]+,speed:([-\d.]+),pos:([-\d.,]+),posL:([-\d.,]+),posR:([-\d.,]+),out:([-\d.]+),buzz:([-\d.]+),fallen:(\d)") {
      [pscustomobject]@{
        a = [double]$matches[1]; v = [double]$matches[2]
        x = [double]($matches[3] -replace ',', '')
        h = [double]($matches[4] -replace ',', '') - [double]($matches[5] -replace ',', '')
        out = [double]$matches[6]; buzz = [double]$matches[7]; fallen = [int]$matches[8]
      }
    }
  }
}

function Rms($xs) { if (-not $xs) { return 0 }; [math]::Sqrt(($xs | ForEach-Object { $_ * $_ } | Measure-Object -Average).Average) }
function Std($xs) { if (-not $xs) { return 0 }; $m = ($xs | Measure-Object -Average).Average; Rms ($xs | ForEach-Object { $_ - $m }) }

function Measure-Gain([double]$value) {
  $p.WriteLine("$Gain $value")
  $ack = Read-For 0.4
  if ($ack -match "#error[^\n]*") { Write-Output "  robot said: $($matches[0])"; return $null }
  $null = Read-For $SettleSec                     # let it settle on the new value
  $rows = @(Parse (Read-For $MeasureSec))
  if ($rows.Count -lt 10) { Write-Output "  not enough telemetry ($($rows.Count) lines) - is the right sketch running?"; return $null }
  $fell = ($rows | Where-Object { $_.fallen -eq 1 }).Count -gt 0
  $r = [pscustomobject]@{
    value    = $value
    angleStd = [math]::Round((Std $rows.a), 2)
    speedRms = [math]::Round((Rms $rows.v), 1)
    posRms   = [math]::Round((Rms $rows.x), 1)
    buzz     = [math]::Round(($rows.buzz | Measure-Object -Average).Average, 2)
    heading  = [math]::Round((Std $rows.h), 2)
    fell     = $fell
  }
  # A robot that is really balancing always makes small corrections. A frozen
  # angle and motor command means it was held, propped up or had no motor
  # power - that measurement is meaningless, so it can never win.
  $notBalancing = ($r.buzz -lt 1.0) -or ($r.angleStd -lt 0.05)
  $r | Add-Member valid (-not $notBalancing)
  # Lower is better. Wobble counts most, then buzz, drift and speed.
  $r | Add-Member cost ([math]::Round($r.angleStd + 0.15 * $r.buzz + 0.05 * $r.posRms + 0.1 * $r.speedRms + ($(if ($fell) { 100 } else { 0 })) + ($(if ($notBalancing) { 1000 } else { 0 })), 3))
  return $r
}

# Current value first, so there is a baseline
$p.WriteLine("?"); $g = Read-For 0.5
if ($g -match "$Gain=([-\d.]+)") { $start = [double]$matches[1] } else { Write-Output "Could not read current gains - is SelfBalancingESP32 running? Got: $g"; $p.Close(); exit 1 }
Write-Output "Tuning $Gain on $Port. Current value $start. $SettleSec s settle + $MeasureSec s measure per value."

$results = @()
foreach ($v in @($start) + $Values) {
  Write-Output ("trying {0} = {1} ..." -f $Gain, $v)
  $r = Measure-Gain $v
  if (-not $r) { continue }
  $results += $r
  Write-Output ("  wobble {0}  buzz {1}  drift {2} cm  speed {3} cm/s  heading {4}  fell {5}  -> cost {6}" -f $r.angleStd, $r.buzz, $r.posRms, $r.speedRms, $r.heading, $r.fell, $r.cost)
  if (-not $r.valid) { Write-Output "  NOT BALANCING (frozen - held, propped or motors off?) - this value is ignored." }
  if ($r.fell) { Write-Output "  FELL - stopping the sweep here."; break }
}

$best = $results | Where-Object { -not $_.fell -and $_.valid } | Sort-Object cost | Select-Object -First 1
if ($best) {
  $p.WriteLine("$Gain $($best.value)"); $null = Read-For 0.4
  Write-Output ("BEST {0} = {1} (cost {2}) - now set on the robot." -f $Gain, $best.value, $best.cost)
} else {
  $p.WriteLine("$Gain $start"); $null = Read-For 0.4
  Write-Output "No safe value found - restored $Gain = $start."
}
$results | Format-Table -AutoSize | Out-String | Write-Output
$p.Close()
