# Drive.ps1 - drive the balancing robot with the keyboard over Wi-Fi.
#
#   W / S (hold)  forward / backward        A / D (hold)  turn left / right
#   W+A, W+D, S+A, S+D (hold)  drive in a curve
#   release       stop and hold position    Space         stop
#   1 .. 5        speed level (1 slow 10 cm/s ... 5 fast 30 cm/s; starts at 2 = 15 cm/s)
#   M             motors off / on (emergency stop)
#   U             stand up (kick-up) - only when it's lying on its back/front
#   Q or Esc      quit (stops the robot first)
#
# Run:  powershell -ExecutionPolicy Bypass -File Drive.ps1 -Address balancebot.local
# Keys are only read while THIS window is in front.
param(
  [string] $Address = "balancebot.local",
  [string] $Port = ""
)
$ErrorActionPreference = "Stop"
. "$PSScriptRoot\RobotLink.ps1"

Add-Type -Namespace Win -Name Keys -MemberDefinition @'
[DllImport("user32.dll")] public static extern short GetAsyncKeyState(int vKey);
[DllImport("user32.dll")] public static extern System.IntPtr GetForegroundWindow();
[DllImport("user32.dll", CharSet = CharSet.Unicode)] public static extern int GetWindowText(System.IntPtr hWnd, System.Text.StringBuilder s, int n);
'@
function Test-Key([int]$vk) { ([Win.Keys]::GetAsyncKeyState($vk) -band 0x8000) -ne 0 }
$VK = @{ W = 0x57; A = 0x41; S = 0x53; D = 0x44; M = 0x4D; U = 0x55; Q = 0x51; Space = 0x20; Esc = 0x1B }
# Speed levels: key 1..5 (top row or numpad) -> drive cm/s, turn deg/s
$Levels = @{ 1 = @(10, 15); 2 = @(15, 21); 3 = @(20, 30); 4 = @(25, 40); 5 = @(30, 50) }
function Set-Level([int]$n) {
  $script:level = $n
  $link.WriteLine("VS " + $Levels[$n][0]); Start-Sleep -Milliseconds 20
  $link.WriteLine("VT " + $Levels[$n][1])
}
# Works in both the classic console and Windows Terminal: check the front window's title.
function Test-Focused { $sb = New-Object System.Text.StringBuilder 256; [void][Win.Keys]::GetWindowText([Win.Keys]::GetForegroundWindow(), $sb, 256); $sb.ToString() -like "Robot driver*" }

$link = if ($Port) { New-RobotLink -Port $Port } else { New-RobotLink -Address $Address }
$host.UI.RawUI.WindowTitle = "Robot driver - $($link.Target)"
Clear-Host
Write-Host "Robot driver  ($($link.Kind): $($link.Target))" -ForegroundColor Cyan
Write-Host "W/S forward/back   A/D turn   W+A W+D S+A S+D curves   release = stop   Space stop   M motors off/on   U stand up   Q quit"
Write-Host "Speed: keys 1-5   (1 = 10 cm/s ... 5 = 30 cm/s)"
Write-Host "Stand the robot upright first - it starts balancing by itself.`n"

$current = "x"; $lastSend = [DateTime]::MinValue; $lastClaim = [DateTime]::MinValue
$motorsOn = $true; $mWasDown = $false; $uWasDown = $false
$level = 2; $levelWasDown = @{}
Set-Level 2
$status = "waiting for telemetry..."; $buf = ""

try {
  while ($true) {
    $focused = Test-Focused

    if ($focused -and ((Test-Key $VK.Q) -or (Test-Key $VK.Esc))) { break }

    # One-shot keys (act on press, not while held)
    $mDown = $focused -and (Test-Key $VK.M)
    if ($mDown -and -not $mWasDown) { $motorsOn = -not $motorsOn; $link.WriteLine("M " + [int]$motorsOn) }
    $mWasDown = $mDown
    $uDown = $focused -and (Test-Key $VK.U)
    if ($uDown -and -not $uWasDown) { $link.WriteLine("UP 255") }
    $uWasDown = $uDown
    foreach ($n in 1..5) {
      $down = $focused -and ((Test-Key (0x30 + $n)) -or (Test-Key (0x60 + $n)))   # top row or numpad
      if ($down -and -not $levelWasDown[$n]) { Set-Level $n }
      $levelWasDown[$n] = $down
    }

    # Held keys -> drive command
    $want = "x"
    if ($focused) {
      $w = Test-Key $VK.W; $s = Test-Key $VK.S; $a = Test-Key $VK.A; $d = Test-Key $VK.D
      if ($w -and $s) { $w = $false; $s = $false }          # opposite keys cancel
      if ($a -and $d) { $a = $false; $d = $false }
      if     ($w -and $a) { $want = "q" }                   # curves
      elseif ($w -and $d) { $want = "e" }
      elseif ($s -and $a) { $want = "z" }
      elseif ($s -and $d) { $want = "c" }
      elseif ($w) { $want = "w" }
      elseif ($s) { $want = "s" }
      elseif ($a) { $want = "a" }
      elseif ($d) { $want = "d" }
      if (Test-Key $VK.Space) { $want = "x" }
    }
    # Send on change; repeat every 0.3 s while moving (Wi-Fi can drop a packet)
    $now = Get-Date
    if ($want -ne $current -or ($want -ne "x" -and ($now - $lastSend).TotalMilliseconds -gt 300)) {
      $link.Write($want)
      if ($want -eq "x" -and $current -ne "x") { Start-Sleep -Milliseconds 30; $link.Write("x") }   # stop: send twice
      $current = $want; $lastSend = $now
    }

    # Re-claim the telemetry every 2 s (the robot streams to whoever spoke to it last)
    if (($now - $lastClaim).TotalSeconds -gt 2) { $link.WriteLine("?"); $lastClaim = $now }

    # Telemetry -> one status line
    $buf += $link.ReadExisting()
    $lines = $buf -split "`n"; $buf = $lines[-1]
    foreach ($l in $lines[0..($lines.Count - 2)]) {
      if ($l -match "^angle:([-\d.]+),.*speed:([-\d.]+),pos:([-\d.,]+),.*fallen:(\d).*hdg:([-\d.]+)") {
        $state = if ($matches[4] -eq "1") { "LYING / motors off" } else { "balancing" }
        $status = "angle {0,6} deg   speed {1,6} cm/s   pos {2,7} cm   heading {3,6} deg   {4}" -f $matches[1], $matches[2], $matches[3], $matches[5], $state
      } elseif ($l -match "^#(up|motors|stuck|move|turn|speed|error)") {
        Write-Host ("`r" + (" " * 110) + "`r" + $l.Trim()) -ForegroundColor Yellow
      }
    }
    $label = @{ w = "FORWARD"; s = "BACKWARD"; a = "TURN LEFT"; d = "TURN RIGHT"; q = "FWD+LEFT"; e = "FWD+RIGHT"; z = "BACK+LEFT"; c = "BACK+RIGHT"; x = "stop" }[$current]
    $focusNote = if ($focused) { "" } else { "  (click this window to drive)" }
    Write-Host ("`r{0,-10} speed {1} | {2}{3}    " -f $label, $level, $status, $focusNote) -NoNewline
    Start-Sleep -Milliseconds 50
  }
}
finally {
  $link.Write("x"); Start-Sleep -Milliseconds 50; $link.Write("x")
  $link.Close()
  Write-Host "`nStopped. Bye."
}
