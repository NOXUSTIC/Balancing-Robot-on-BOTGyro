# AllanLogger.ps1 - record the robot's raw gyro stream for an Allan-variance test.
#   & .\AllanLogger.ps1 -Hours 3
# Before: robot lying completely still on a solid surface, motors off.
# Close the Map Controller first. Keeps the PC awake while recording.
# Output: Logs\allan-<date>.txt (raw packets), analyse with Tools\allan.py.
# If the robot stops sending (power or Wi-Fi lost) it warns in red and keeps
# asking the robot to resume; a short network glitch does not end the test.
# Records over the USB cable when the robot is plugged in (no data lost),
# otherwise over Wi-Fi. -Wifi forces Wi-Fi, -Port COM12 picks the USB port.
param([double]$Hours = 3, [string]$Address = "balancebot.local", [string]$Port = "", [switch]$Wifi)
. "$PSScriptRoot\RobotLink.ps1"

if (-not $Wifi -and -not $Port) {
  $Port = [IO.Ports.SerialPort]::GetPortNames() | Where-Object { $_ -ne "COM3" } | Select-Object -First 1
}
$useUsb = [bool]$Port
$avStart = if ($useUsb) { "AV 2" } else { "AV 1" }
function Open-Robot { if ($useUsb) { New-RobotLink -Port $Port } else { New-RobotLink -Address $Address } }

Add-Type -Namespace Win32 -Name Power -MemberDefinition '[DllImport("kernel32.dll")] public static extern uint SetThreadExecutionState(uint esFlags);'
[void][Win32.Power]::SetThreadExecutionState([uint32]2147483649)   # ES_CONTINUOUS | ES_SYSTEM_REQUIRED: no sleep

$logDir = Join-Path (Split-Path $PSScriptRoot) "Logs"
New-Item -ItemType Directory -Force $logDir | Out-Null
$file = Join-Path $logDir ("allan-{0}.txt" -f (Get-Date -Format "yyyy-MM-dd_HHmm"))
$w = New-Object IO.StreamWriter($file, $false, [Text.Encoding]::ASCII)
$w.WriteLine("# start $(Get-Date -Format o)  hours $Hours")

$script:r = Open-Robot
Write-Host ("Recording over {0}" -f $(if ($useUsb) { "USB ($Port)" } else { "Wi-Fi ($Address)" }))
function Send-Robot([string]$text) {
  # a failed send (Wi-Fi reconnect, address change) re-opens the link instead of ending the test
  try { $script:r.WriteLine($text) }
  catch {
    try { $script:r.Close() } catch {}
    try { $script:r = Open-Robot; $script:r.WriteLine($text) } catch {}
  }
}
function Read-Robot { try { $script:r.ReadExisting() } catch { "" } }

Start-Sleep -Milliseconds 300
Send-Robot "M 0"; Start-Sleep -Milliseconds 300
Send-Robot $avStart
$t0 = Get-Date; $lastPing = Get-Date; $lastFlush = Get-Date; $lastReport = Get-Date; $lastData = Get-Date
$packets = 0; $buf = ""; $gaps = 0
try {
  while (((Get-Date) - $t0).TotalHours -lt $Hours) {
    $buf += Read-Robot
    while ($buf.Contains("`n")) {
      $i = $buf.IndexOf("`n"); $line = $buf.Substring(0, $i).Trim(); $buf = $buf.Substring($i + 1)
      if ($line.StartsWith("AV ")) {
        if (((Get-Date) - $lastData).TotalSeconds -ge 60) {
          Write-Host ("{0:HH:mm}  data is coming again" -f (Get-Date)) -ForegroundColor Green
          $w.WriteLine("# " + (Get-Date -Format "HH:mm:ss") + " data resumed")
        }
        $w.WriteLine($line); $packets++; $lastData = Get-Date
      }
      elseif ($line.StartsWith("#")) { $w.WriteLine("# " + (Get-Date -Format "HH:mm:ss") + " " + $line) }
    }
    if ($buf.Length -gt 100000) { $buf = "" }   # never let a broken line grow forever
    $quiet = ((Get-Date) - $lastData).TotalSeconds
    if (((Get-Date) - $lastPing).TotalSeconds -ge 30) {
      if ($quiet -ge 60) { Send-Robot $avStart } else { Send-Robot "?" }   # stay the robot's peer / ask it to resume
      $lastPing = Get-Date
    }
    if ($quiet -ge 60 -and [int][math]::Floor($quiet / 60) -gt $gaps) {
      $gaps = [int][math]::Floor($quiet / 60)
      if ($gaps -eq 1 -or $gaps % 5 -eq 0) {
        Write-Host ("{0:HH:mm}  NO DATA from the robot for {1} min - check its power and Wi-Fi (still trying)" -f (Get-Date), $gaps) -ForegroundColor Red
        $w.WriteLine("# " + (Get-Date -Format "HH:mm:ss") + " no data for $gaps min")
      }
    } elseif ($quiet -lt 60) { $gaps = 0 }
    if (((Get-Date) - $lastFlush).TotalSeconds -ge 10) { $w.Flush(); $lastFlush = Get-Date }
    if (((Get-Date) - $lastReport).TotalMinutes -ge 10) {
      "{0:HH:mm}  {1:N0} min recorded, {2} packets" -f (Get-Date), ((Get-Date) - $t0).TotalMinutes, $packets
      $lastReport = Get-Date
    }
    Start-Sleep -Milliseconds 20
  }
} finally {
  Send-Robot "AV 0"; Start-Sleep -Milliseconds 300
  try { $script:r.Close() } catch {}
  $w.WriteLine("# end $(Get-Date -Format o)  packets $packets")
  $w.Close()
  [void][Win32.Power]::SetThreadExecutionState([uint32]2147483648)   # allow sleep again
  "done: $packets packets -> $file"
}
