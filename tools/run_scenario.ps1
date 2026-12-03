<#
 run_scenario.ps1 - LR3 test scenarios (methodology sec. 6) over the Wokwi serial port.

 Wokwi for VS Code exposes the MCU UART as an RFC2217 TCP server (wokwi.toml:
 rfc2217ServerPort = 4000). This script connects, sends commands with the exact
 timing of the scenario and writes every received line to docs/metrics/run_<Name>.log.
 All time measurements come from the MCU (STAT/JIT/EVT lines), never from the
 arrival time of a line on the host (USB/TCP buffering adds unpredictable delay).

 Usage (VS Code: Terminal -> Run Task -> "LR3: ..."):
   powershell -ExecutionPolicy Bypass -File tools\run_scenario.ps1 -Name S1
 Form A (real board): replace the TCP client with System.IO.Ports.SerialPort (COMx).
#>
param([Parameter(Mandatory = $true)][string]$Name, [int]$Port = 4000, [string]$HostName = '127.0.0.1',
      [string]$Out = 'docs\metrics')   # LR4: docs\metrics\lab4 | docs\metrics\superloop | docs\metrics\lab3tag

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$logDir = Join-Path $root $Out
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$logPath = Join-Path $logDir ("run_{0}.log" -f $Name)
$log = New-Object System.IO.StreamWriter($logPath, $false, (New-Object System.Text.UTF8Encoding($false)))
$log.NewLine = "`n"
$sw = [System.Diagnostics.Stopwatch]::StartNew()

function Note([string]$t) { $line = "# host_ms={0} {1}" -f $sw.ElapsedMilliseconds, $t; $log.WriteLine($line); $log.Flush(); Write-Host $line -ForegroundColor Cyan }

Note ("scenario={0} started={1} port={2}" -f $Name, (Get-Date -Format s), $Port)
$client = $null
for ($i = 0; $i -lt 30 -and -not $client; $i++) {
  try { $client = New-Object System.Net.Sockets.TcpClient($HostName, $Port) } catch { Start-Sleep -Milliseconds 500 }
}
if (-not $client) { Note 'ERROR: cannot connect - is the Wokwi simulator running?'; $log.Close(); exit 1 }
$client.NoDelay = $true
$stream = $client.GetStream()
$buf = New-Object byte[] 8192
$script:line = New-Object System.Text.StringBuilder
$script:iac = 0          # telnet/RFC2217 parser state
$script:lines = 0

$stopFile = Join-Path $logDir 'STOP'
function Pump([int]$ms) {
  $until = $sw.ElapsedMilliseconds + $ms
  do {
    if (Test-Path $stopFile) { Note 'STOP file found - aborting'; $log.Close(); exit 2 }
    while ($stream.DataAvailable) {
      $n = $stream.Read($buf, 0, $buf.Length)
      for ($k = 0; $k -lt $n; $k++) {
        $b = $buf[$k]
        switch ($script:iac) {
          0 { if ($b -eq 255) { $script:iac = 1 } elseif ($b -eq 10) { $s = $script:line.ToString().TrimEnd("`r"); $log.WriteLine($s); $script:lines++; if ($s -match '^(STAT|JIT|LOAD|CNT|REC|DUMP|ALARM|MODE|ST;SUMMARY|BUILD|STACK|HEAP|CFG)') { Write-Host $s }; [void]$script:line.Clear() } else { [void]$script:line.Append([char]$b) } }
          1 { if ($b -eq 255) { [void]$script:line.Append([char]255); $script:iac = 0 } elseif ($b -ge 251) { $script:iac = 2 } elseif ($b -eq 250) { $script:iac = 3 } else { $script:iac = 0 } }
          2 { $script:iac = 0 }
          3 { if ($b -eq 255) { $script:iac = 4 } }
          4 { if ($b -eq 240) { $script:iac = 0 } else { $script:iac = 3 } }
        }
      }
    }
    $log.Flush()
    Start-Sleep -Milliseconds 2
  } while ($sw.ElapsedMilliseconds -lt $until)
}

function Send([string]$cmd) {
  $bytes = [System.Text.Encoding]::ASCII.GetBytes($cmd + "`r`n")
  $stream.Write($bytes, 0, $bytes.Length)
}
function Cmd([string]$cmd, [int]$waitMs = 300) { Note ("cmd: {0}" -f $cmd); Send $cmd; Pump $waitMs }
function Wait([int]$ms) { Note ("wait {0} ms" -f $ms); Pump $ms }
# Send a command periodically for a duration (e.g. 'ping' every 2 s)
function Every([string]$cmd, [int]$periodMs, [int]$durMs) {
  Note ("every {0} ms '{1}' for {2} ms" -f $periodMs, $cmd, $durMs)
  $end = $sw.ElapsedMilliseconds + $durMs
  while ($sw.ElapsedMilliseconds -lt $end) { Send $cmd; Pump $periodMs }
}
# Back-to-back commands, no pause (wire-saturating flood, ~11.5 kB/s at 115200)
function Flood([string]$cmd, [int]$durMs) {
  Note ("flood '{0}' for {1} ms" -f $cmd, $durMs)
  $end = $sw.ElapsedMilliseconds + $durMs; $sent = 0
  $chunk = [System.Text.Encoding]::ASCII.GetBytes((($cmd + "`r`n") * 10))
  while ($sw.ElapsedMilliseconds -lt $end) { $stream.Write($chunk, 0, $chunk.Length); $sent += 10; Pump 5 }
  Note ("flood sent={0}" -f $sent)
}
function Base([string]$mode) {        # same starting conditions for every scenario
  Cmd 'evlog on'; Cmd 'stim off'; Cmd 'fault off'; Cmd 'uart irq'; Cmd 'btn test'; Cmd 'rate 50'
  Cmd 'tel on'; Cmd 'telp 1000'; Cmd ("mode {0}" -f $mode) 800
  Pump 1500
  Cmd 'stats reset'; Cmd 'tasks reset' 100      # LR4: tasks - FreeRTOS only (LR3 answers ERR, harmless)
}
function Final() { Cmd 'stats' 1500; Cmd 'tasks' 1500; Cmd 'rec check' 500 }

Pump 500
Cmd 'stats' 1500          # CFG line = firmware git hash of this run

switch ($Name) {
  'S1' {                   # idle: periodic tasks only; sparse probe presses (btn test = reaction without mode change)
    Base 'manual'; Cmd 'stim on'; Wait 60000; Cmd 'stim off'; Final }
  'S2' {                   # nominal PRD mode: MIRROR, telemetry, rare commands, rare presses
    Base 'mirror'; Cmd 'stim on'; Every 'ping' 2000 60000; Cmd 'stim off'; Final }
  'S3' {                   # worst case: RECORD (erase+page program) + blocking erase + dump + UART flood + presses
    Base 'mirror'; Cmd 'stim on'; Cmd 'mode record' 300
    for ($r = 0; $r -lt 6; $r++) { Flood 'ping' 3000; Cmd 'erase 4' 400 }
    Wait 13000                                     # recording reaches 30 s
    for ($r = 0; $r -lt 4; $r++) { Cmd 'dump' 100; Flood 'ping' 2500; Cmd 'erase 4' 400 }
    Cmd 'stim off'; Final }
  'E1' {                   # 6.2 #1+#2: long blocking operations vs periodic ctrl, presses during them
    Base 'mirror'; Cmd 'mode record' 300; Wait 31000; Cmd 'mode mirror'; Cmd 'stats reset'; Cmd 'stim on'
    for ($r = 0; $r -lt 5; $r++) { Cmd 'erase 16' 1500; Cmd 'dump' 3500 }
    Cmd 'stim off'; Final }
  'E1SM' {                 # the same, long operations as state machines (workaround without OS)
    Base 'mirror'; Cmd 'mode record' 300; Wait 31000; Cmd 'mode mirror'; Cmd 'stats reset'; Cmd 'stim on'
    for ($r = 0; $r -lt 5; $r++) { Cmd 'erase 16 sm' 1500; Cmd 'dump sm' 5000 }
    Cmd 'stim off'; Final }
  'E3' {                   # 6.2 #3: UART flood during a long operation, IRQ ring buffer vs polling
    Base 'mirror'; Cmd 'mode record' 300; Wait 31000; Cmd 'mode mirror'
    Cmd 'stats reset'; for ($r = 0; $r -lt 3; $r++) { Cmd 'dump' 50; Flood 'ping' 3000 }; Final
    Cmd 'uart poll' 500; Cmd 'stats reset'; for ($r = 0; $r -lt 3; $r++) { Cmd 'dump' 50; Flood 'ping' 3000 }
    Pump 1000; Cmd 'stats' 1500; Cmd 'stats' 1500; Cmd 'uart irq' 500; Cmd 'uart irq' 500; Cmd 'stats' 1500 }
  'E4' {                   # 6.2 #4: device failure - SDA held low by the fixture, then released
    Base 'mirror'; Wait 5000; Cmd 'fault on'; Wait 3000; Cmd 'fault off'; Wait 5000
    Cmd 'fault on'; Wait 1000; Cmd 'fault off'; Wait 3000; Final }
  'E5' {                   # 6.2 #5: breaking point - raise ctrl rate until FR-04 (period +-1 ms) breaks
    Base 'mirror'
    foreach ($hz in 50, 100, 125, 200, 250, 500, 1000) { Cmd ("rate {0}" -f $hz); Cmd 'stats reset'; Wait 10000; Cmd 'stats' 1500 }
    Cmd 'rate 50'; Final }
  'E6' {                   # 6.2 #6: long run in S2 mode (>= 1 h), stats every 5 min
    Base 'mirror'; Cmd 'stim on'
    for ($m = 0; $m -lt 13; $m++) { Every 'ping' 2000 300000; Cmd 'stats' 1500 }
    Cmd 'stim off'; Cmd 'mode record' 300; Wait 31000; Cmd 'rec check' 500; Final }
  'E7' {                   # 6.2 #7: start-up time; IMU "not ready" at init (SDA held during boot)
    Cmd 'mode mirror' 500; Cmd 'reset' 6000; Cmd 'stats' 1500
    Cmd 'mode mirror' 300; Cmd 'fault on' 100; Cmd 'reset' 3000; Cmd 'mode mirror' 300; Cmd 'fault on' 100
    Wait 1500; Cmd 'fault off'; Wait 3000; Cmd 'stats' 1500 }
  'E7B' {                  # 6.2 #7b: start the task FIRST, then start the simulator with bench-fixture bootHoldMs=1500
    Pump 20000; Cmd 'mode mirror' 300; Wait 4000; Cmd 'stats' 1500 }
  'E8' {                   # 6.2 #8: MCU reset in the middle of a flash recording, then integrity check
    Base 'mirror'; Cmd 'mode record' 300; Wait 7300; Cmd 'reset' 6000; Cmd 'rec check' 500
    Cmd 'mode mirror' 300; Cmd 'mode record' 300; Wait 31000; Cmd 'rec check' 500 }
  'P' {                    # FR-11 playback + SPI profile of the LA (docs/captures/lab3/diagram-profile-SPI.json)
    Base 'mirror'; Cmd 'mode record' 300; Wait 31000; Cmd 'rec check' 500; Cmd 'mode play' 300; Wait 33000
    Cmd 'stats' 1500; Cmd 'mode mirror' 300; Final }
  'LA' {                   # short run for the logic-analyzer capture (stop the simulator afterwards)
    Base 'mirror'; Cmd 'mode record' 300; Wait 31000; Cmd 'mode mirror'; Cmd 'stats reset'; Cmd 'stim on'
    Cmd 'erase 8' 1000; Cmd 'dump' 2500; Cmd 'erase 8 sm' 1000; Wait 2000; Cmd 'fault on'; Wait 1000; Cmd 'fault off'; Wait 2000
    Cmd 'stim off'; Final }
  # ---- LR4 section 7.2: OS-specific scenarios (FreeRTOS firmware only)
  'OS' {                   # context switch cost, tick cost, task chronology during S3-like load, stacks, heap
    Base 'mirror'; Cmd 'ctxsw' 2500; Cmd 'ctxsw' 2500; Cmd 'stim on'
    Cmd 'trace on' 20; Cmd 'erase 4' 300; Cmd 'trace off' 2500
    Wait 5000; Cmd 'stim off'; Cmd 'st' 2500; Final }
  'INV' {                  # 7.2.1 priority inversion: long(1) holds the lock 30 ms, store(3) waits, hog(2) spins 100 ms
    Base 'mirror'; for ($r = 0; $r -lt 5; $r++) { Cmd 'inv mutex' 800; Cmd 'inv sem' 800 }; Final }
  'STARVE' {               # 7.2.3 starvation: hog(2) never blocks for 5 s
    Base 'mirror'; Cmd 'stim on'; Wait 2000; Cmd 'tasks reset' 100; Cmd 'starve on'; Wait 5000; Cmd 'tasks' 1500
    Cmd 'starve off'; Cmd 'tasks reset' 100; Wait 5000; Cmd 'stim off'; Final }
  'QFLOOD' {               # 7.2.4 queue exhaustion: 200 events at once into qEv (32), consumer log(2) ~4 ms each
    Base 'mirror'; Cmd 'evflood 20' 1500; Cmd 'evflood 200' 3000; Cmd 'evlog off'; Cmd 'evflood 200' 1500; Cmd 'evlog on'; Final }
  'BOOT' {                 # 7.2.2 / 7.2.5: special builds (stack overflow, OS heap too small) - just record the boot
    Pump 8000; Cmd 'stats' 1500; Cmd 'tasks' 1500; Wait 3000 }
  'BTNDBG' {               # debug: does a task-level notify revive btn after it stops reacting?
    Base 'manual'; Cmd 'stim on'; Wait 45000; Cmd 'stats' 1500; Cmd 'tasks' 1500; Cmd 'ctxsw' 2500; Wait 5000; Cmd 'stats' 1500; Cmd 'tasks' 1500 }
  default { Note "unknown scenario $Name" }
}
Note ("done lines={0}" -f $script:lines)
$client.Close(); $log.Close()
Write-Host ("Log: {0}" -f $logPath) -ForegroundColor Green
