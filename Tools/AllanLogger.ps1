# AllanLogger.ps1 - record the robot's raw gyro stream for an Allan-variance test.
#   & .\AllanLogger.ps1 -Hours 3
# Before: robot lying completely still on a solid surface, motors off.
# Close the Map Controller first. Keeps the PC awake while recording.
# Output: Logs\allan-<date>.txt (raw packets), analyse with Tools\allan.py.
param([double]$Hours = 3, [string]$Address = "10.232.191.246")
. "$PSScriptRoot\RobotLink.ps1"

Add-Type -Namespace Win32 -Name Power -MemberDefinition '[DllImport("kernel32.dll")] public static extern uint SetThreadExecutionState(uint esFlags);'
[void][Win32.Power]::SetThreadExecutionState([uint32]2147483649)   # ES_CONTINUOUS | ES_SYSTEM_REQUIRED: no sleep

$logDir = Join-Path (Split-Path $PSScriptRoot) "Logs"
New-Item -ItemType Directory -Force $logDir | Out-Null
$file = Join-Path $logDir ("allan-{0}.txt" -f (Get-Date -Format "yyyy-MM-dd_HHmm"))
$w = New-Object IO.StreamWriter($file, $false, [Text.Encoding]::ASCII)
$w.WriteLine("# start $(Get-Date -Format o)  hours $Hours")

$r = New-RobotLink -Address $Address
Start-Sleep -Milliseconds 300
$r.WriteLine("M 0"); Start-Sleep -Milliseconds 300
$r.WriteLine("AV 1")
$t0 = Get-Date; $lastPing = Get-Date; $lastFlush = Get-Date; $lastReport = Get-Date
$packets = 0; $buf = ""
try {
  while (((Get-Date) - $t0).TotalHours -lt $Hours) {
    $buf += $r.ReadExisting()
    while ($buf.Contains("`n")) {
      $i = $buf.IndexOf("`n"); $line = $buf.Substring(0, $i).Trim(); $buf = $buf.Substring($i + 1)
      if ($line.StartsWith("AV ")) { $w.WriteLine($line); $packets++ }
      elseif ($line.StartsWith("#")) { $w.WriteLine("# " + (Get-Date -Format "HH:mm:ss") + " " + $line) }
    }
    if (((Get-Date) - $lastPing).TotalSeconds -ge 30) { $r.WriteLine("?"); $lastPing = Get-Date }   # stay the robot's peer
    if (((Get-Date) - $lastFlush).TotalSeconds -ge 10) { $w.Flush(); $lastFlush = Get-Date }
    if (((Get-Date) - $lastReport).TotalMinutes -ge 10) {
      "{0:HH:mm}  {1:N0} min recorded, {2:N0} packets" -f (Get-Date), ((Get-Date) - $t0).TotalMinutes, $packets
      $lastReport = Get-Date
    }
    Start-Sleep -Milliseconds 20
  }
} finally {
  $r.WriteLine("AV 0"); Start-Sleep -Milliseconds 300
  $r.Close()
  $w.WriteLine("# end $(Get-Date -Format o)  packets $packets")
  $w.Close()
  [void][Win32.Power]::SetThreadExecutionState([uint32]2147483648)   # allow sleep again
  "done: $packets packets -> $file"
}
