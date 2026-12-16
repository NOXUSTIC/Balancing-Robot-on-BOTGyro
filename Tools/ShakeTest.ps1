# ShakeTest.ps1 - record standing-still telemetry and summarise shaking.
#   & .\ShakeTest.ps1 -Seconds 30                 # measure as-is
#   & .\ShakeTest.ps1 -Seconds 20 -Cmds "KD 0.35"  # change a setting, settle 3 s, then measure
# Close the Map Controller first (it would take the telemetry).
param([int]$Seconds = 30, [string[]]$Cmds = @(), [string]$Address = "balancebot.local", [string]$Csv = "")
. "$PSScriptRoot\RobotLink.ps1"
$r = New-RobotLink -Address $Address
Start-Sleep -Milliseconds 300
foreach ($c in $Cmds) { $r.WriteLine($c); Start-Sleep -Milliseconds 150 }
if ($Cmds.Count) { Start-Sleep -Seconds 3 }
$r.DiscardInBuffer()
$rows = New-Object System.Collections.ArrayList
$buf = ""; $t0 = Get-Date; $lastPing = Get-Date
while (((Get-Date) - $t0).TotalSeconds -lt $Seconds) {
  if (((Get-Date) - $lastPing).TotalSeconds -gt 2) { $r.WriteLine("?"); $lastPing = Get-Date }
  $buf += $r.ReadExisting()
  while ($buf.Contains("`n")) {
    $i = $buf.IndexOf("`n"); $line = $buf.Substring(0, $i).Trim(); $buf = $buf.Substring($i + 1)
    if ($line.StartsWith("angle:")) {
      $h = @{}; foreach ($kv in $line.Split(',')) { $p = $kv.Split(':'); if ($p.Count -eq 2) { $h[$p[0]] = [double]$p[1] } }
      [void]$rows.Add([pscustomobject]$h)
    }
  }
  Start-Sleep -Milliseconds 20
}
$r.Close()
$up = @($rows | Where-Object { $_.fallen -eq 0 })
if ($up.Count -lt 20) { "Not enough upright data ($($up.Count) of $($rows.Count) samples)"; return }
function Get-Stat([double[]]$v) {
  $m = ($v | Measure-Object -Average).Average
  $sd = [math]::Sqrt((($v | ForEach-Object { ($_ - $m) * ($_ - $m) }) | Measure-Object -Average).Average)
  "mean {0,7:N2}  sd {1,6:N2}  min {2,7:N2}  max {3,7:N2}" -f $m, $sd, ($v | Measure-Object -Minimum).Minimum, ($v | Measure-Object -Maximum).Maximum
}
"samples {0} (upright {1})" -f $rows.Count, $up.Count
"tilt error (deg) " + (Get-Stat ($up | ForEach-Object { $_.angle - $_.target }))
"speed (cm/s)     " + (Get-Stat ($up | ForEach-Object { $_.speed }))
"position (cm)    " + (Get-Stat ($up | ForEach-Object { $_.pos }))
"buzz             " + (Get-Stat ($up | ForEach-Object { $_.buzz }))
"motor |PWM|      " + (Get-Stat ($up | ForEach-Object { $_.out }))
$sp = $up | ForEach-Object { $_.speed }; $m = ($sp | Measure-Object -Average).Average; $zc = 0
for ($k = 1; $k -lt $sp.Count; $k++) { if ((($sp[$k-1] - $m) * ($sp[$k] - $m)) -lt 0) { $zc++ } }
"sway ~ {0:N2} Hz" -f ($zc / 2 / ($sp.Count / 10.0))
if ($Csv) { $rows | Export-Csv -NoTypeInformation $Csv }
