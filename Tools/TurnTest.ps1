# TurnTest.ps1 - turn 90 deg right/left (x2) and report accuracy and drift.
#   & .\TurnTest.ps1                         # test as-is
#   & .\TurnTest.ps1 -Name YX -Values "-0.03","-0.04"   # sweep a live setting
# Needs space around the robot. Close the Map Controller first.
param([string]$Name = "", [string[]]$Values = @(""), [string]$Address = "balancebot.local")
. "$PSScriptRoot\RobotLink.ps1"
$r = New-RobotLink -Address $Address; Start-Sleep 1
function Get-Tel {
  $buf = ""; $t = Get-Date
  while (((Get-Date) - $t).TotalSeconds -lt 1.5) { $buf += $r.ReadExisting(); Start-Sleep -Milliseconds 30 }
  $l = ($buf -split "`n" | Where-Object { $_ -like "angle:*" } | Select-Object -Last 1); $h = @{}
  foreach ($kv in $l.Split(',')) { $p = $kv.Split(':'); if ($p.Count -eq 2) { $h[$p[0]] = [double]$p[1] } }
  $h
}
function Test-Turn([int]$deg) {
  $a = Get-Tel; if ($a.fallen -eq 1) { return $null }
  $r.WriteLine("TR $deg"); $buf = ""; $t = Get-Date; $done = $false
  while (((Get-Date) - $t).TotalSeconds -lt 10 -and -not $done) {
    $buf += $r.ReadExisting(); if ($buf -match "#turn done") { $done = $true }
    if ($buf -match "fallen:1") { return $null }; Start-Sleep -Milliseconds 30
  }
  $b = Get-Tel
  [pscustomobject]@{ deg = $deg; L = $b.posL - $a.posL; R = $b.posR - $a.posR; hdg = $b.oth - $a.oth }
}
foreach ($v in $Values) {
  if ($Name) { $r.WriteLine("$Name $v"); Start-Sleep 2 }
  $res = @()
  foreach ($d in 90, -90, 90, -90) { $x = Test-Turn $d; if (-not $x) { "FALLEN"; $r.Close(); return }; $res += $x }
  $drift  = ($res | ForEach-Object { -[math]::Sign($_.deg) * ($_.L + $_.R) / 2 } | Measure-Object -Average).Average
  $lshare = ($res | ForEach-Object { [math]::Abs($_.L) / ([math]::Abs($_.L) + [math]::Abs($_.R)) } | Measure-Object -Average).Average
  $herr   = ($res | ForEach-Object { [math]::Abs($_.hdg) - 90 } | Measure-Object -Average).Average
  "{0} {1,6}  left share {2:P0}  centre drift {3,5:N1} cm/turn  heading err {4:+0.0;-0.0} deg  L/R: {5}" -f $Name, $v, $lshare, $drift, $herr, (($res | ForEach-Object { "{0:N1}/{1:N1}" -f $_.L, $_.R }) -join "  ")
}
$r.Close()
