# RouteController.ps1 - drive the robot, see its path on a 2D map, record routes
# and replay them automatically.  (Needs the firmware with odometry: telemetry ox/oy/oth.)
#
#   W/S/A/D (hold), W+A W+D S+A S+D curves, release = stop, 1-5 speed, Space stop,
#   M motors off/on, R record on/off, P replay the loaded route, Esc stop replay.
#
# Map: start = (0,0), robot facing UP. Grid squares are 10 cm.
param([string] $Address = "balancebot.local")
$ErrorActionPreference = "Stop"
. "$PSScriptRoot\RobotLink.ps1"
Add-Type -AssemblyName System.Windows.Forms, System.Drawing
Add-Type -ReferencedAssemblies System.Windows.Forms, System.Drawing -TypeDefinition @"
using System.Collections.Generic;
using System.Drawing;
public class MapPanel : System.Windows.Forms.Panel {
  public MapPanel() {
    this.DoubleBuffered = true;
    this.SetStyle(System.Windows.Forms.ControlStyles.AllPaintingInWmPaint |
                  System.Windows.Forms.ControlStyles.UserPaint |
                  System.Windows.Forms.ControlStyles.OptimizedDoubleBuffer, true);
  }
  // Fast helpers (PowerShell loops are too slow for thousands of points).
  public static float[] PathBounds(List<PointF> a, List<PointF> b, float x0, float y0) {
    float minX = System.Math.Min(0f, x0), maxX = System.Math.Max(0f, x0), minY = System.Math.Min(0f, y0), maxY = System.Math.Max(0f, y0);
    foreach (var lst in new[] { a, b }) foreach (var p in lst) {
      if (p.X < minX) minX = p.X; if (p.X > maxX) maxX = p.X;
      if (p.Y < minY) minY = p.Y; if (p.Y > maxY) maxY = p.Y;
    }
    return new float[] { minX, maxX, minY, maxY };
  }
  public static PointF[] ToScreen(List<PointF> pts, float cx, float cy, float scale, float hw, float hh) {
    var r = new PointF[pts.Count];
    for (int i = 0; i < pts.Count; i++) r[i] = new PointF(hw + (pts[i].X - cx) * scale, hh - (pts[i].Y - cy) * scale);
    return r;
  }
}
"@

# Keys are read straight from the keyboard (like Drive.ps1) - window key events proved unreliable.
Add-Type -Namespace RcKeys -Name K -MemberDefinition @'
[DllImport("user32.dll")] public static extern short GetAsyncKeyState(int vKey);
[DllImport("user32.dll")] public static extern System.IntPtr GetForegroundWindow();
'@
function Test-KeyDown([int]$vk) { ([RcKeys.K]::GetAsyncKeyState($vk) -band 0x8000) -ne 0 }
$OneShot = [ordered]@{ M = 0x4D; R = 0x52; P = 0x50; Escape = 0x1B; Space = 0x20; L1 = 0x31; L2 = 0x32; L3 = 0x33; L4 = 0x34; L5 = 0x35; N1 = 0x61; N2 = 0x62; N3 = 0x63; N4 = 0x64; N5 = 0x65 }

$RoutesDir = Join-Path (Split-Path $PSScriptRoot) "Routes"
if (-not (Test-Path $RoutesDir)) { New-Item -ItemType Directory -Path $RoutesDir | Out-Null }
$Levels = @{ 1 = @(10, 15); 2 = @(15, 21); 3 = @(20, 30); 4 = @(25, 40); 5 = @(30, 50) }   # cm/s, deg/s

# All shared state lives in one hashtable (safe to change from event handlers).
$S = @{
  link = $null; buf = ""
  x = 0.0; y = 0.0; th = 0.0; angle = 0.0; speed = 0.0; fallen = 1; lastTel = [DateTime]::MinValue
  trail  = New-Object 'System.Collections.Generic.List[System.Drawing.PointF]'
  rec = $false
  recPts = New-Object 'System.Collections.Generic.List[System.Drawing.PointF]'
  route  = New-Object 'System.Collections.Generic.List[System.Drawing.PointF]'
  routeName = ""
  held = New-Object 'System.Collections.Generic.HashSet[string]'
  current = "x"; lastSend = [DateTime]::MinValue; lastClaim = [DateTime]::MinValue
  level = 2; motorsOn = $true
  rpState = "idle"; rpIdx = 0; rpDeadline = [DateTime]::MinValue; rpSettle = [DateTime]::MinValue
  rpTries = 0; rpRev = $false; rpWantTh = 0.0; rpTurnTries = 0; rpStart = [DateTime]::MinValue
  rpStillSince = $null; zeroing = $false; zeroSent = [DateTime]::MinValue
  log = New-Object 'System.Collections.Generic.List[string]'   # replay log (saved to Routes\logs)
  recTh    = New-Object 'System.Collections.Generic.List[double]'   # heading at each recorded point
  routeRev = New-Object 'System.Collections.Generic.List[bool]'     # per waypoint: reached by reversing?
  routeEndTh = $null                                                 # heading at the end of the recording (deg)
  rpFinalTries = 0
  evTurn = $false; evMove = $false
  msg = "Stand the robot upright - it starts balancing by itself."
  frame = 0
  prevKeys = @{}
  keysText = ""
}

function Send([string]$text)     { if ($S.link) { $S.link.Write($text) } }
function SendLine([string]$text) { if ($S.link) { $S.link.WriteLine($text) } }
function Set-Msg([string]$m)  { $S.msg = $m }
function Set-Level([int]$n) {
  $S.level = $n; SendLine ("VS " + $Levels[$n][0]); Start-Sleep -Milliseconds 15; SendLine ("VT " + $Levels[$n][1])
}
function Zero-Odometry {
  # Ask the robot to zero its position, and IGNORE position updates until it confirms:
  # one from before the reset can still be on its way over Wi-Fi.
  SendLine "OZ 0"; $S.x = 0.0; $S.y = 0.0; $S.th = 0.0; $S.trail.Clear()
  $S.zeroing = $true; $S.zeroSent = Get-Date
}
$TurnScale = 1.0    # turn scale now lives in the robot (TK 0.95, saved in flash, 2026-12-04); the heading check fixes the rest
$MaxStep   = 60     # cm per MV, so the robot never lags far behind on long straights

# Ramer-Douglas-Peucker: keep only the corners of the driven path (tolerance in cm).
function Simplify($pts, [double]$eps) {
  $out = New-Object 'System.Collections.Generic.List[System.Drawing.PointF]'
  if ($pts.Count -lt 3) { foreach ($p in $pts) { $out.Add($p) }; return ,$out }
  $keep = New-Object bool[] $pts.Count; $keep[0] = $true; $keep[$pts.Count - 1] = $true
  $stack = New-Object System.Collections.Stack; $stack.Push(@(0, ($pts.Count - 1)))
  while ($stack.Count -gt 0) {
    $seg = $stack.Pop(); $a = $seg[0]; $b = $seg[1]
    $ax = $pts[$a].X; $ay = $pts[$a].Y; $dx = $pts[$b].X - $ax; $dy = $pts[$b].Y - $ay
    $len = [math]::Sqrt($dx * $dx + $dy * $dy); $maxD = 0; $maxI = -1
    for ($i = $a + 1; $i -lt $b; $i++) {
      $px = $pts[$i].X; $py = $pts[$i].Y
      if ($len -lt 1e-6) { $d = [math]::Sqrt(($px - $ax) * ($px - $ax) + ($py - $ay) * ($py - $ay)) }
      else { $d = [math]::Abs($dx * ($ay - $py) - ($ax - $px) * $dy) / $len }
      if ($d -gt $maxD) { $maxD = $d; $maxI = $i }
    }
    if ($maxD -gt $eps -and $maxI -ge 0) { $keep[$maxI] = $true; $stack.Push(@($a, $maxI)); $stack.Push(@($maxI, $b)) }
  }
  for ($i = 0; $i -lt $pts.Count; $i++) { if ($keep[$i]) { $out.Add($pts[$i]) } }
  return ,$out
}

# ---------------------------------------------------------------- recording
function Start-Recording {
  if ($S.rpState -ne "idle") { return }
  Zero-Odometry
  $S.recPts.Clear(); $S.recPts.Add((New-Object System.Drawing.PointF 0, 0))
  $S.recTh.Clear(); $S.recTh.Add(0.0)
  $S.rec = $true
  Set-Msg "RECORDING - this spot is the START (robot facing up). Drive the route, then press R or Stop."
}
function Stop-Recording {
  if (-not $S.rec) { return }
  $S.rec = $false
  $S.recPts.Add((New-Object System.Drawing.PointF ([float]$S.x), ([float]$S.y))); $S.recTh.Add($S.th)
  $wp = Simplify $S.recPts 6.0          # ignore wiggles smaller than 6 cm
  $S.route.Clear()
  for ($i = 0; $i -lt $wp.Count; $i++) {  # and drop waypoints closer than 8 cm to the previous one
    $isLast = ($i -eq $wp.Count - 1)
    if ($S.route.Count -gt 0 -and -not $isLast) {
      $pr = $S.route[$S.route.Count - 1]
      if ([math]::Sqrt([math]::Pow($wp[$i].X - $pr.X, 2) + [math]::Pow($wp[$i].Y - $pr.Y, 2)) -lt 8) { continue }
    }
    $S.route.Add($wp[$i])
  }
  # Was each segment driven forwards or in reverse? Compare the segment's direction
  # with the robot's heading at the recorded point nearest the segment's middle.
  $S.routeRev.Clear(); $S.routeRev.Add($false)
  for ($k = 1; $k -lt $S.route.Count; $k++) {
    $a = $S.route[$k - 1]; $b = $S.route[$k]
    $mx = ($a.X + $b.X) / 2; $my = ($a.Y + $b.Y) / 2; $best = 0; $bestD = [double]::MaxValue
    for ($i = 0; $i -lt $S.recPts.Count; $i++) { $d = [math]::Pow($S.recPts[$i].X - $mx, 2) + [math]::Pow($S.recPts[$i].Y - $my, 2); if ($d -lt $bestD) { $bestD = $d; $best = $i } }
    $bearing = [math]::Atan2($b.X - $a.X, $b.Y - $a.Y) * 180 / [math]::PI
    $diff = $bearing - $S.recTh[$best]; while ($diff -gt 180) { $diff -= 360 }; while ($diff -le -180) { $diff += 360 }
    $S.routeRev.Add([math]::Abs($diff) -gt 90)
  }
  $S.routeEndTh = $S.th            # which way it was facing at the end - replay turns to this too
  $S.routeName = "(unsaved)"
  $len = 0.0; for ($i = 1; $i -lt $S.route.Count; $i++) { $len += [math]::Sqrt([math]::Pow($S.route[$i].X - $S.route[$i-1].X, 2) + [math]::Pow($S.route[$i].Y - $S.route[$i-1].Y, 2)) }
  Set-Msg ("Recorded: {0} waypoints, {1:N0} cm. Save it, or put the robot back at the start and press Replay." -f $S.route.Count, $len)
}

# ---------------------------------------------------------------- save / load
function Save-Route {
  if ($S.route.Count -lt 2) { Set-Msg "Nothing to save - record a route first."; return }
  $dlg = New-Object System.Windows.Forms.SaveFileDialog
  $dlg.InitialDirectory = $RoutesDir; $dlg.Filter = "Robot route (*.json)|*.json"; $dlg.FileName = "route-" + (Get-Date -Format "yyyyMMdd-HHmm") + ".json"
  if ($dlg.ShowDialog() -ne "OK") { return }
  $obj = [ordered]@{
    name = [IO.Path]::GetFileNameWithoutExtension($dlg.FileName); created = (Get-Date).ToString("s")
    note = "x/y in cm from the start; start heading = +y (up)"
    waypoints = @($S.route | ForEach-Object { ,@([math]::Round($_.X, 1), [math]::Round($_.Y, 1)) })
    path      = @($S.recPts | ForEach-Object { ,@([math]::Round($_.X, 1), [math]::Round($_.Y, 1)) })
    reverse   = @($S.routeRev | ForEach-Object { [bool]$_ })   # per waypoint: reached by reversing
    endHeading = $(if ($S.routeEndTh -ne $null) { [math]::Round($S.routeEndTh, 1) } else { $null })   # deg, clockwise from start
  }
  $obj | ConvertTo-Json -Depth 5 | Set-Content -Path $dlg.FileName -Encoding UTF8
  $S.routeName = $obj.name
  Set-Msg "Saved route '$($obj.name)'."
}
function Load-Route {
  $dlg = New-Object System.Windows.Forms.OpenFileDialog
  $dlg.InitialDirectory = $RoutesDir; $dlg.Filter = "Robot route (*.json)|*.json"
  if ($dlg.ShowDialog() -ne "OK") { return }
  $obj = Get-Content $dlg.FileName -Raw | ConvertFrom-Json
  $S.route.Clear()
  foreach ($w in $obj.waypoints) { $S.route.Add((New-Object System.Drawing.PointF ([float]$w[0]), ([float]$w[1]))) }
  $S.routeRev.Clear()
  if ($obj.reverse -and @($obj.reverse).Count -eq $S.route.Count) { foreach ($v in $obj.reverse) { $S.routeRev.Add([bool]$v) } }
  # (older routes have no "reverse" list - the replay then guesses from the turn angle)
  $S.routeEndTh = if ($obj.PSObject.Properties['endHeading'] -and $obj.endHeading -ne $null) { [double]$obj.endHeading } else { $null }
  $S.routeName = $obj.name
  Set-Msg ("Loaded '{0}' ({1} waypoints). Put the robot at the START facing up, then press Replay." -f $obj.name, $S.route.Count)
}

# ---------------------------------------------------------------- replay
function Start-Replay {
  if ($S.route.Count -lt 2) { Set-Msg "No route loaded - record or load one first."; return }
  if ($S.fallen -eq 1) { Set-Msg "Stand the robot up first (it must be balancing)."; return }
  if ($S.rec) { Stop-Recording }
  if (-not $S.motorsOn) { Set-Msg "Motors are OFF - press M first."; return }
  Send "x"; Zero-Odometry
  $S.rpIdx = 1; $S.rpTries = 0; $S.rpState = "waitZero"; $S.evTurn = $false; $S.evMove = $false
  $S.rpStart = Get-Date
  $S.log.Clear(); $S.log.Add("t_s,x_cm,y_cm,heading_deg,tilt_deg,state,waypoint,event")
  for ($i = 0; $i -lt $S.route.Count; $i++) { $S.log.Add(("0,{0:F1},{1:F1},,,route,{2},waypoint{3}" -f $S.route[$i].X, $S.route[$i].Y, $i, $(if ($S.routeRev.Count -eq $S.route.Count -and $S.routeRev[$i]) { " (reverse)" } else { "" }))) }
  Set-Msg "REPLAYING '$($S.routeName)' - Space or Esc to stop."
}
function Add-Log([string]$note) {
  if ($S.rpState -eq "idle" -and -not $note) { return }
  $S.log.Add(("{0:F2},{1:F1},{2:F1},{3:F1},{4:F2},{5},{6},{7}" -f ((Get-Date) - $S.rpStart).TotalSeconds, $S.x, $S.y, $S.th, $S.angle, $S.rpState, $S.rpIdx, $note))
}
function Stop-Replay([string]$why) {
  if ($S.rpState -eq "idle") { return }
  Add-Log ("STOP: " + $why)
  $S.rpState = "idle"; Send "x"; Start-Sleep -Milliseconds 20; Send "x"
  # Save the replay log so it can be compared with the route afterwards.
  try {
    $logDir = Join-Path $RoutesDir "logs"; if (-not (Test-Path $logDir)) { New-Item -ItemType Directory -Path $logDir | Out-Null }
    $file = Join-Path $logDir ("replay-" + (Get-Date -Format "yyyyMMdd-HHmmss") + ".csv")
    $S.log | Set-Content -Path $file -Encoding UTF8
    $why = $why + "  (log: Routes\logs\" + (Split-Path $file -Leaf) + ")"
  } catch { }
  Set-Msg $why
}
function Step-Replay {
  $now = Get-Date
  if ($S.fallen -eq 1) { Stop-Replay "Replay stopped: the robot fell."; return }
  switch ($S.rpState) {
    "finalTurn" {
      $err = $S.routeEndTh - $S.th; while ($err -gt 180) { $err -= 360 }; while ($err -le -180) { $err += 360 }
      $endErr = [math]::Sqrt([math]::Pow($S.x - $S.route[$S.route.Count-1].X, 2) + [math]::Pow($S.y - $S.route[$S.route.Count-1].Y, 2))
      if ([math]::Abs($err) -le 3 -or $S.rpFinalTries -ge 3) {
        Stop-Replay ("Replay finished. End error: {0:N1} cm, heading off by {1:N1} deg." -f $endErr, $err); return
      }
      $S.rpFinalTries++
      $S.evTurn = $false; SendLine ("TR " + [math]::Round($err * $TurnScale, 1)); Add-Log ("final heading TR {0:F1} (want {1:F1})" -f ($err * $TurnScale), $err)
      Set-Msg ("REPLAY: last waypoint reached - turning {0:N0} deg to the recorded end direction" -f $err)
      $S.rpDeadline = $now.AddSeconds([math]::Abs($err) / $Levels[$S.level][1] + 3); $S.rpState = "finalTurning"
    }
    "finalTurning" { if ($S.evTurn -or $now -gt $S.rpDeadline) { $S.rpSettle = $now.AddMilliseconds(800); $S.rpState = "finalSettle" } }
    "finalSettle"  { if ($now -gt $S.rpSettle) { $S.rpState = "finalTurn" } }
    "waitZero" {
      # Wait for the robot to confirm the position reset (resend if it got lost).
      if (-not $S.zeroing) { Add-Log "position zeroed"; $S.rpState = "next" }
      elseif (($now - $S.zeroSent).TotalSeconds -gt 1.5) { SendLine "OZ 0"; $S.zeroSent = $now; Add-Log "resent OZ" }
    }
    "next" {
      if ($S.rpIdx -ge $S.route.Count) {
        # Last waypoint reached - now face the way the recording ended.
        if ($S.routeEndTh -ne $null) { $S.rpFinalTries = 0; $S.rpState = "finalTurn"; return }
        Stop-Replay ("Replay finished. End error: {0:N1} cm from the last waypoint." -f ([math]::Sqrt([math]::Pow($S.x - $S.route[$S.route.Count-1].X, 2) + [math]::Pow($S.y - $S.route[$S.route.Count-1].Y, 2)))); return
      }
      $t = $S.route[$S.rpIdx]; $dx = $t.X - $S.x; $dy = $t.Y - $S.y
      $dist = [math]::Sqrt($dx * $dx + $dy * $dy)
      if ($dist -lt 4) { $S.rpIdx++; $S.rpTries = 0; return }
      $bearing = [math]::Atan2($dx, $dy) * 180 / [math]::PI
      $dth = $bearing - $S.th
      while ($dth -gt 180) { $dth -= 360 }; while ($dth -le -180) { $dth += 360 }
      # Drive this segment in reverse? Use what was recorded; for older routes guess:
      # a target almost behind the robot was reached by reversing, not by a U-turn.
      $rev = if ($S.routeRev.Count -eq $S.route.Count) { $S.routeRev[$S.rpIdx] } else { [math]::Abs($dth) -gt 110 }
      if ($rev) { $dth = $dth + 180; while ($dth -gt 180) { $dth -= 360 }; while ($dth -le -180) { $dth += 360 } }
      $S.rpRev = $rev
      $want = $S.th + $dth; while ($want -gt 180) { $want -= 360 }; while ($want -le -180) { $want += 360 }
      $S.rpWantTh = $want; $S.rpTurnTries = 0          # heading the robot must face before driving
      if ([math]::Abs($dth) -gt 6) {
        $S.evTurn = $false; SendLine ("TR " + [math]::Round($dth * $TurnScale, 1)); Add-Log ("TR {0:F1} (want {1:F1})" -f ($dth * $TurnScale), $dth)
        $S.rpDeadline = $now.AddSeconds([math]::Abs($dth) / $Levels[$S.level][1] + 4); $S.rpState = "turning"
      } else { $S.rpState = "drive" }
      Set-Msg ("REPLAY waypoint {0}/{1}: turn {2:N0} deg, {3} {4:N0} cm{5}   (Space/Esc stops)" -f $S.rpIdx, ($S.route.Count - 1), $dth, $(if ($rev) { "reverse" } else { "drive" }), $dist, $(if ($S.rpTries) { "  (correction $($S.rpTries))" } else { "" }))
    }
    "turning" { if ($S.evTurn -or $now -gt $S.rpDeadline) { Add-Log $(if ($S.evTurn) { "turn done" } else { "turn TIMEOUT" }); $S.rpSettle = $now.AddMilliseconds(400); $S.rpState = "afterTurn" } }
    "afterTurn" {
      # Don't drive off until the robot really faces the right way (the turn loop lags a bit).
      if ($now -gt $S.rpSettle) {
        $err = $S.rpWantTh - $S.th; while ($err -gt 180) { $err -= 360 }; while ($err -le -180) { $err += 360 }
        if ([math]::Abs($err) -le 4) { $S.rpState = "drive" }
        elseif (($now - $S.rpSettle).TotalSeconds -gt 2) {
          if ([math]::Abs($err) -gt 8 -and $S.rpTurnTries -lt 2) {
            $S.rpTurnTries++; $S.evTurn = $false; SendLine ("TR " + [math]::Round($err * $TurnScale, 1)); Add-Log ("TR correction {0:F1} (want {1:F1})" -f ($err * $TurnScale), $err)
            $S.rpDeadline = $now.AddSeconds([math]::Abs($err) / $Levels[$S.level][1] + 3); $S.rpState = "turning"
          } else { Add-Log ("heading off by {0:F1} - driving anyway" -f $err); $S.rpState = "drive" }
        }
      }
    }
    "drive" {
      $t = $S.route[$S.rpIdx]; $dist = [math]::Sqrt([math]::Pow($t.X - $S.x, 2) + [math]::Pow($t.Y - $S.y, 2))
      $step = [math]::Round([math]::Min($dist, $MaxStep), 1)     # long straights in pieces
      if ($S.rpRev) { $step = -$step }
      $S.evMove = $false; SendLine ("MV " + $step); Add-Log ("MV {0}" -f $step)
      $S.rpDeadline = $now.AddSeconds([math]::Abs($step) / $Levels[$S.level][0] + 4); $S.rpState = "moving"
    }
    "moving" { if ($S.evMove -or $now -gt $S.rpDeadline) { Add-Log $(if ($S.evMove) { "move done" } else { "move TIMEOUT" }); $S.rpSettle = $now; $S.rpStillSince = $null; $S.rpState = "afterMove" } }
    "afterMove" {
      # "move done" only means the TARGET got there - the robot can still be rolling to it.
      # Wait until it has really stopped (|speed| < 3 cm/s for 0.5 s, at most 4 s).
      if ([math]::Abs($S.speed) -lt 3) { if (-not $S.rpStillSince) { $S.rpStillSince = $now } } else { $S.rpStillSince = $null }
      $stopped = $S.rpStillSince -and ($now - $S.rpStillSince).TotalMilliseconds -ge 500
      if ($stopped -or ($now - $S.rpSettle).TotalSeconds -gt 4) {
        # Arrived? If not (long segment, or drifted off), aim again and drive the rest.
        $t = $S.route[$S.rpIdx]; $left = [math]::Sqrt([math]::Pow($t.X - $S.x, 2) + [math]::Pow($t.Y - $S.y, 2))
        Add-Log ("arrived check: {0:F1} cm from waypoint" -f $left)
        if ($left -gt 6 -and $S.rpTries -lt 3) { $S.rpTries++ } else { $S.rpIdx++; $S.rpTries = 0 }
        $S.rpState = "next"
      }
    }
  }
}

# ---------------------------------------------------------------- window
$form = New-Object System.Windows.Forms.Form
$form.Text = "Robot controller - map & routes"; $form.Width = 1150; $form.Height = 760
$form.KeyPreview = $true; $form.BackColor = [System.Drawing.Color]::White
$map = New-Object MapPanel; $map.Dock = "Fill"; $map.BackColor = [System.Drawing.Color]::White
$side = New-Object System.Windows.Forms.Panel; $side.Dock = "Right"; $side.Width = 300; $side.BackColor = [System.Drawing.Color]::FromArgb(245, 246, 248)
$form.Controls.Add($map); $form.Controls.Add($side)

$font = New-Object System.Drawing.Font "Segoe UI", 10
$status = New-Object System.Windows.Forms.Label; $status.Left = 12; $status.Top = 10; $status.Width = 276; $status.Height = 170; $status.Font = New-Object System.Drawing.Font "Consolas", 10
$side.Controls.Add($status)
$msgLbl = New-Object System.Windows.Forms.Label; $msgLbl.Left = 12; $msgLbl.Top = 185; $msgLbl.Width = 276; $msgLbl.Height = 70; $msgLbl.Font = $font; $msgLbl.ForeColor = [System.Drawing.Color]::FromArgb(160, 80, 0)
$side.Controls.Add($msgLbl)

$y0 = 262
function Add-Button([string]$text, [scriptblock]$onClick) {
  $b = New-Object System.Windows.Forms.Button; $b.Text = $text; $b.Left = 12; $b.Top = $script:y0; $b.Width = 276; $b.Height = 34
  $b.Font = $font; $b.TabStop = $false; $b.FlatStyle = "System"
  $b.Add_Click($onClick); $b.Add_Click({ $map.Focus() | Out-Null })
  $side.Controls.Add($b); $script:y0 += 40; return $b
}
$btnRec    = Add-Button "● Record route   (R)"       { if ($S.rec) { Stop-Recording } else { Start-Recording } }
$null      = Add-Button "▶ Replay route   (P)"       { Start-Replay }
$null      = Add-Button "■ Stop            (Space)"  { Stop-Replay "Stopped."; if ($S.rec) { Stop-Recording }; Send "x" }
$null      = Add-Button "Save route…"                { Save-Route }
$null      = Add-Button "Load route…"                { Load-Route }
$null      = Add-Button "Set start here (zero position)" { if ($S.rpState -eq "idle" -and -not $S.rec) { Zero-Odometry; Set-Msg "Position zeroed - this spot is (0,0), facing up." } }
$null      = Add-Button "Clear map trail"            { $S.trail.Clear() }
$help = New-Object System.Windows.Forms.Label; $help.Left = 12; $help.Top = $y0 + 6; $help.Width = 276; $help.Height = 150; $help.Font = New-Object System.Drawing.Font "Segoe UI", 9
$help.Text = "Keys (click the map first):`nW/S forward/back, A/D turn`nW+A W+D S+A S+D curves`nrelease = stop, Space = stop`n1-5 speed   M motors off/on`nR record   P replay   Esc stop replay`n`nGrid = 10 cm. Blue = driven path,`norange = route, green = start."
$side.Controls.Add($help)

# ---------------------------------------------------------------- drawing
$map.Add_Paint({
  param($src, $ev)
  $g = $ev.Graphics; $g.SmoothingMode = "AntiAlias"
  $W = $map.ClientSize.Width; $H = $map.ClientSize.Height
  # View: fit everything (path, route, robot, start) with a margin, at least 1 m across.
  $bb = [MapPanel]::PathBounds($S.trail, $S.route, [float]$S.x, [float]$S.y)
  $minX = $bb[0] - 20; $maxX = $bb[1] + 20; $minY = $bb[2] - 20; $maxY = $bb[3] + 20
  $spanX = [math]::Max(100, $maxX - $minX); $spanY = [math]::Max(100, $maxY - $minY)
  $scale = [math]::Min(($W - 40) / $spanX, ($H - 40) / $spanY)
  $cx = ($minX + $maxX) / 2; $cy = ($minY + $maxY) / 2
  $toS = { param($x, $y) New-Object System.Drawing.PointF ([float]($W / 2 + ($x - $cx) * $scale)), ([float]($H / 2 - ($y - $cy) * $scale)) }

  # Grid: 10 cm light, 50 cm darker with labels
  $pen10 = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(235, 235, 235)), 1
  $pen50 = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(200, 200, 200)), 1
  $lblFont = New-Object System.Drawing.Font "Segoe UI", 8
  $gx0 = [math]::Floor(($cx - $W / 2 / $scale) / 10) * 10; $gx1 = $cx + $W / 2 / $scale
  $gy0 = [math]::Floor(($cy - $H / 2 / $scale) / 10) * 10; $gy1 = $cy + $H / 2 / $scale
  for ($gx = $gx0; $gx -le $gx1; $gx += 10) {
    $a = & $toS $gx 0; $is50 = ([math]::Round($gx) % 50 -eq 0)
    $g.DrawLine($(if ($is50) { $pen50 } else { $pen10 }), $a.X, 0, $a.X, $H)
    if ($is50) { $g.DrawString(("{0}" -f [math]::Round($gx)), $lblFont, [System.Drawing.Brushes]::Gray, $a.X + 2, $H - 16) }
  }
  for ($gy = $gy0; $gy -le $gy1; $gy += 10) {
    $a = & $toS 0 $gy; $is50 = ([math]::Round($gy) % 50 -eq 0)
    $g.DrawLine($(if ($is50) { $pen50 } else { $pen10 }), 0, $a.Y, $W, $a.Y)
    if ($is50) { $g.DrawString(("{0}" -f [math]::Round($gy)), $lblFont, [System.Drawing.Brushes]::Gray, 2, $a.Y - 14) }
  }
  $g.DrawString("cm", $lblFont, [System.Drawing.Brushes]::Gray, $W - 24, $H - 16)

  # Route (orange) with numbered waypoints
  if ($S.route.Count -ge 2) {
    $pts = [MapPanel]::ToScreen($S.route, [float]$cx, [float]$cy, [float]$scale, [float]($W / 2), [float]($H / 2))
    $rp = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(240, 140, 0)), 4
    $rp.DashStyle = "Dash"; $g.DrawLines($rp, $pts)
    for ($i = 0; $i -lt $pts.Length; $i++) {
      $c = if ($S.rpState -ne "idle" -and $i -eq $S.rpIdx) { [System.Drawing.Brushes]::Red } else { [System.Drawing.Brushes]::DarkOrange }
      $g.FillEllipse($c, $pts[$i].X - 5, $pts[$i].Y - 5, 10, 10)
      if ($i -gt 0) { $g.DrawString("$i", $lblFont, [System.Drawing.Brushes]::SaddleBrown, $pts[$i].X + 6, $pts[$i].Y - 6) }
    }
  }
  # Driven path (blue)
  if ($S.trail.Count -ge 2) {
    $tp = [MapPanel]::ToScreen($S.trail, [float]$cx, [float]$cy, [float]$scale, [float]($W / 2), [float]($H / 2))
    $g.DrawLines((New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(30, 110, 220)), 2.5), $tp)
  }
  # Start marker (green)
  $s0 = & $toS 0 0
  $g.FillEllipse([System.Drawing.Brushes]::SeaGreen, $s0.X - 7, $s0.Y - 7, 14, 14)
  $g.DrawString("START", $lblFont, [System.Drawing.Brushes]::SeaGreen, $s0.X + 9, $s0.Y + 4)
  # Robot (arrow pointing along its heading)
  $rpnt = & $toS $S.x $S.y; $th = $S.th * [math]::PI / 180
  $fx = [math]::Sin($th); $fy = -[math]::Cos($th); $sx = -$fy; $sy = $fx
  $tri = [System.Drawing.PointF[]]@(
    (New-Object System.Drawing.PointF ([float]($rpnt.X + $fx * 16)), ([float]($rpnt.Y + $fy * 16))),
    (New-Object System.Drawing.PointF ([float]($rpnt.X - $fx * 9 + $sx * 9)), ([float]($rpnt.Y - $fy * 9 + $sy * 9))),
    (New-Object System.Drawing.PointF ([float]($rpnt.X - $fx * 9 - $sx * 9)), ([float]($rpnt.Y - $fy * 9 - $sy * 9))))
  $rc = if ($S.fallen -eq 1) { [System.Drawing.Brushes]::Gray } elseif ($S.rec) { [System.Drawing.Brushes]::Crimson } else { [System.Drawing.Brushes]::Black }
  $g.FillPolygon($rc, $tri)
})

# ---------------------------------------------------------------- keyboard
$handled = @("W","A","S","D","Space","Escape","M","R","P","D1","D2","D3","D4","D5","NumPad1","NumPad2","NumPad3","NumPad4","NumPad5")
# Keys are read in the main loop straight from the keyboard. This handler only stops
# Windows from also acting on them (e.g. Space "clicking" a focused button).
$form.Add_KeyDown({
  param($src, $ev)
  if ($handled -contains $ev.KeyCode.ToString()) { $ev.SuppressKeyPress = $true; $ev.Handled = $true }
})

# ---------------------------------------------------------------- main loop (20 Hz)
$timer = New-Object System.Windows.Forms.Timer; $timer.Interval = 50
$timer.Add_Tick({
  try {
    $now = Get-Date
    # 1) telemetry
    $S.buf += $S.link.ReadExisting()
    $lines = $S.buf -split "`n"; $S.buf = $lines[-1]
    foreach ($l in $lines[0..($lines.Count - 2)]) {
      if ($l -match "^angle:([-\d.]+),.*speed:([-\d.]+),.*fallen:(\d).*ox:([-\d.]+),oy:([-\d.]+),oth:([-\d.]+)") {
        $S.angle = [double]$matches[1]; $S.speed = [double]$matches[2]; $S.fallen = [int]$matches[3]; $S.lastTel = $now
        if ($S.zeroing) { continue }   # position from before the reset - ignore until "#odo zeroed"
        $S.x = [double]$matches[4]; $S.y = [double]$matches[5]; $S.th = [double]$matches[6]
        if ($S.rpState -ne "idle") { Add-Log "" }          # replay log: every position sample
        $last = if ($S.trail.Count) { $S.trail[$S.trail.Count - 1] } else { $null }
        if (-not $last -or [math]::Abs($last.X - $S.x) + [math]::Abs($last.Y - $S.y) -gt 1) {
          $S.trail.Add((New-Object System.Drawing.PointF ([float]$S.x), ([float]$S.y)))
          if ($S.trail.Count -gt 6000) { $S.trail.RemoveAt(0) }
        }
        if ($S.rec -and $S.fallen -eq 0) {
          $lr = $S.recPts[$S.recPts.Count - 1]
          if ([math]::Sqrt([math]::Pow($lr.X - $S.x, 2) + [math]::Pow($lr.Y - $S.y, 2)) -gt 2) { $S.recPts.Add((New-Object System.Drawing.PointF ([float]$S.x), ([float]$S.y))); $S.recTh.Add($S.th) }
        }
      }
      elseif ($l -match "^#motors (ON|OFF)") { $S.motorsOn = ($matches[1] -eq "ON") }
      elseif ($l -match "^#odo zeroed") { $S.zeroing = $false; $S.x = 0.0; $S.y = 0.0; $S.th = 0.0 }
      elseif ($l -match "^#turn done") { $S.evTurn = $true }
      elseif ($l -match "^#move done") { $S.evMove = $true }
    }
    # 1b) keyboard - only while THIS window is in front
    $fg = ([RcKeys.K]::GetForegroundWindow() -eq $form.Handle)
    foreach ($name in $OneShot.Keys) {                       # one action per press
      $isDown = $fg -and (Test-KeyDown $OneShot[$name])
      $was = [bool]$S.prevKeys[$name]; $S.prevKeys[$name] = $isDown
      if (-not $isDown -or $was) { continue }
      switch -regex ($name) {
        '^M$'      { $S.motorsOn = -not $S.motorsOn; Stop-Replay "Stopped."; SendLine ("M " + [int]$S.motorsOn) }
        '^R$'      { if ($S.rec) { Stop-Recording } else { Start-Recording } }
        '^P$'      { Start-Replay }
        '^Escape$' { Stop-Replay "Replay stopped." }
        '^Space$'  { Stop-Replay "Stopped."; Send "x" }
        '^[LN]([1-5])$' { Set-Level ([int]$matches[1]) }
      }
    }
    # NB: PowerShell names ignore case - never call a variable $s here, it would replace $S.
    $kW = $fg -and (Test-KeyDown 0x57); $kA = $fg -and (Test-KeyDown 0x41)
    $kS = $fg -and (Test-KeyDown 0x53); $kD = $fg -and (Test-KeyDown 0x44); $kSpace = $fg -and (Test-KeyDown 0x20)
    $S.keysText = (@(if ($kW) { "W" }; if ($kA) { "A" }; if ($kS) { "S" }; if ($kD) { "D" }) -join "+")
    if ($S.rpState -ne "idle" -and ($kW -or $kA -or $kS -or $kD)) { Stop-Replay "Replay stopped (you took over)." }

    # 2) driving: replay or keyboard
    if ($S.rpState -ne "idle") { Step-Replay }
    else {
      if ($kW -and $kS) { $kW = $false; $kS = $false }; if ($kA -and $kD) { $kA = $false; $kD = $false }
      $want = "x"
      if ($kW -and $kA) { $want = "q" } elseif ($kW -and $kD) { $want = "e" } elseif ($kS -and $kA) { $want = "z" } elseif ($kS -and $kD) { $want = "c" }
      elseif ($kW) { $want = "w" } elseif ($kS) { $want = "s" } elseif ($kA) { $want = "a" } elseif ($kD) { $want = "d" }
      if ($kSpace) { $want = "x" }
      if ($want -ne $S.current -or ($want -ne "x" -and ($now - $S.lastSend).TotalMilliseconds -gt 300)) {
        Send $want; if ($want -eq "x" -and $S.current -ne "x") { Start-Sleep -Milliseconds 20; Send "x" }
        $S.current = $want; $S.lastSend = $now
      }
    }
    # 3) keep the telemetry coming to this window
    if (($now - $S.lastClaim).TotalSeconds -gt 2) { SendLine "?"; $S.lastClaim = $now }
    # 4) UI
    $age = ($now - $S.lastTel).TotalSeconds
    $conn = if ($age -lt 1.5) { "connected" } else { "NO DATA ({0:N0} s)" -f [math]::Min($age, 999) }
    $state = if ($S.fallen -eq 0) { "balancing" } elseif ($S.motorsOn) { "waiting - stand it upright" } else { "motors OFF - press M" }
    $mode = if ($S.rpState -ne "idle") { "REPLAY {0}/{1}" -f $S.rpIdx, ($S.route.Count - 1) } elseif ($S.rec) { "RECORDING ({0} pts)" -f $S.recPts.Count } else { "manual" }
    $status.Text = ("Robot   {0}`nMotors  {10}`nState   {1}`nMode    {2}`nSpeed   level {3} ({4} cm/s)`n`nX       {5,7:N1} cm`nY       {6,7:N1} cm`nHeading {7,7:N1} deg`nTilt    {8,7:N2} deg`nRoute   {9}" -f $conn, $state, $mode, $S.level, $Levels[$S.level][0], $S.x, $S.y, $S.th, $S.angle, $(if ($S.route.Count) { "$($S.routeName) ($($S.route.Count) wp)" } else { "-" }), $(if ($S.motorsOn) { "ON" } else { "OFF  (press M)" }))
    $keyInfo = if (-not $fg) { "Keys: click this window to drive" } elseif ($S.keysText) { "Keys: " + $S.keysText } else { "Keys: ready" }
    $msgLbl.Text = $S.msg + "`n" + $keyInfo
    $btnRec.Text = if ($S.rec) { "■ Stop recording   (R)" } else { "● Record route   (R)" }
    $S.frame = 1 - [int]$S.frame; if ($S.frame -eq 0) { $map.Invalidate() }   # redraw at 10 Hz
  } catch { $S.msg = "Error: " + $_.Exception.Message }
})

# ---------------------------------------------------------------- start
try { $S.link = New-RobotLink -Address $Address } catch {
  [System.Windows.Forms.MessageBox]::Show("Can't reach the robot at $Address`n$($_.Exception.Message)", "Robot controller") | Out-Null; exit 1
}
Set-Level 2
SendLine "M 1"   # start with the motors ON (it still waits until stood upright)
# The launcher starts PowerShell hidden, and Windows applies that to the first window
# shown - so show this window explicitly once it exists.
Add-Type -Namespace RcWin -Name W -MemberDefinition '[DllImport("user32.dll")] public static extern bool ShowWindow(System.IntPtr h, int c); [DllImport("user32.dll")] public static extern bool SetForegroundWindow(System.IntPtr h);'
$form.Add_Shown({
  [void][RcWin.W]::ShowWindow($form.Handle, 1); [void][RcWin.W]::SetForegroundWindow($form.Handle); $form.Activate()
  $map.Focus() | Out-Null; $timer.Start()
})
$form.Add_FormClosing({ $timer.Stop(); try { Send "x"; Start-Sleep -Milliseconds 30; Send "x"; $S.link.Close() } catch {} })
[System.Windows.Forms.Application]::Run($form)
