# RunAllanTest.ps1 - whole Allan-variance test in one go: record, analyse, show the plot.
#   & .\RunAllanTest.ps1            (asks for the length, default 3 h)
#   & .\RunAllanTest.ps1 -Hours 3
# Press Ctrl+C to stop early; whatever was recorded is still analysed.
param([double]$Hours = 0)

$logDir = Join-Path (Split-Path $PSScriptRoot) "Logs"

Write-Host ""
Write-Host "=== Robot Allan variance test ===" -ForegroundColor Cyan
Write-Host "Before you start:"
Write-Host "  1. Robot lying flat and completely still on a solid table (not on the bed or sofa)."
Write-Host "  2. Robot on USB or a full battery, PC plugged in."
Write-Host "  3. Map Controller and Robot Driver closed."
Write-Host "  4. Nobody touches or bumps the table until it finishes."
Write-Host ""
if ($Hours -le 0) {
  $ans = Read-Host "How many hours to record? (Enter = 3, minimum 1)"
  $Hours = if ($ans -match '^\s*[\d.]+\s*$') { [double]$ans } else { 3 }
}
if ($Hours -lt 0.05) { $Hours = 0.05 }
Write-Host ("Recording {0} h, finishes around {1:HH:mm}. Leave this window open." -f $Hours, (Get-Date).AddHours($Hours))
Write-Host ""

$start = Get-Date
try {
  & "$PSScriptRoot\AllanLogger.ps1" -Hours $Hours
} catch {
  Write-Host "Recording failed: $($_.Exception.Message)" -ForegroundColor Red
} finally {
  $log = Get-ChildItem $logDir -Filter "allan-*.txt" -ErrorAction SilentlyContinue |
         Where-Object { $_.LastWriteTime -ge $start } | Sort-Object LastWriteTime | Select-Object -Last 1
  if (-not $log) {
    Write-Host "No log file was written - is the robot on and on Wi-Fi?" -ForegroundColor Red
  } else {
    Write-Host ""
    Write-Host "Analysing $($log.Name) ..." -ForegroundColor Cyan
    python "$PSScriptRoot\allan.py" $log.FullName
    $png = [IO.Path]::ChangeExtension($log.FullName, ".png")
    if (Test-Path $png) { Start-Process $png }
    Write-Host ""
    Write-Host "Log:  $($log.FullName)"
    Write-Host "Plot: $png"
    Write-Host "Remember: the robot's motors are off now - send M 1 or restart it to balance again."
  }
  Write-Host ""
  Read-Host "Press Enter to close"
}
