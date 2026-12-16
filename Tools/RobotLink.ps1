# RobotLink.ps1 - talk to the robot over USB (COM port) or Wi-Fi (UDP), the same way.
#
#   . "$PSScriptRoot\RobotLink.ps1"
#   $r = New-RobotLink -Address 192.168.1.50     # Wi-Fi  (or -Address balancebot.local)
#   $r = New-RobotLink -Port COM6                # USB
#   $r.WriteLine("KD 0.45"); $r.Write("x"); $text = $r.ReadExisting(); $r.Close()
#
# Wi-Fi uses UDP port 4210. The robot sends its telemetry to whichever PC sent
# it the last command, so New-RobotLink sends "?" first to register.

function New-RobotLink {
  param([string]$Port = "", [string]$Address = "", [int]$UdpPort = 4210)

  if ($Address) {
    $ip = $null
    if (-not [System.Net.IPAddress]::TryParse($Address, [ref]$ip)) {
      $ip = [System.Net.Dns]::GetHostAddresses($Address) | Where-Object { $_.AddressFamily -eq 'InterNetwork' } | Select-Object -First 1
      if (-not $ip) { throw "Can't find '$Address' on the network" }
    }
    $u = New-Object System.Net.Sockets.UdpClient(0)
    $u.Connect($ip, $UdpPort)
    $link = [pscustomobject]@{ Kind = 'wifi'; Target = "$ip`:$UdpPort"; Udp = $u }
    $link | Add-Member ScriptMethod Write { param([string]$text) $b = [Text.Encoding]::ASCII.GetBytes($text); [void]$this.Udp.Send($b, $b.Length) }
    $link | Add-Member ScriptMethod WriteLine { param([string]$text) $this.Write("$text`n") }
    $link | Add-Member ScriptMethod ReadExisting {
      $sb = New-Object Text.StringBuilder
      while ($this.Udp.Available -gt 0) {
        $ep = New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Any, 0)
        $bytes = $this.Udp.Receive([ref]$ep)
        [void]$sb.Append([Text.Encoding]::ASCII.GetString($bytes))
      }
      $sb.ToString()
    }
    $link | Add-Member ScriptMethod DiscardInBuffer { [void]$this.ReadExisting() }
    $link | Add-Member ScriptMethod Close { $this.Udp.Close() }
    $link.WriteLine("?")          # register this PC as the telemetry receiver
    return $link
  }

  if (-not $Port) { $Port = [IO.Ports.SerialPort]::GetPortNames() | Where-Object { $_ -ne "COM3" } | Select-Object -First 1 }
  if (-not $Port) { throw "No robot COM port found and no -Address given" }
  $p = New-Object IO.Ports.SerialPort $Port, 115200
  $p.DtrEnable = $false; $p.RtsEnable = $false   # do NOT reset the robot
  $p.NewLine = "`n"
  $p.Open()
  $link = [pscustomobject]@{ Kind = 'usb'; Target = $Port; Serial = $p }
  $link | Add-Member ScriptMethod Write { param([string]$text) $this.Serial.Write($text) }
  $link | Add-Member ScriptMethod WriteLine { param([string]$text) $this.Serial.WriteLine($text) }
  $link | Add-Member ScriptMethod ReadExisting { $this.Serial.ReadExisting() }
  $link | Add-Member ScriptMethod DiscardInBuffer { $this.Serial.DiscardInBuffer() }
  $link | Add-Member ScriptMethod Close { $this.Serial.Close() }
  return $link
}
