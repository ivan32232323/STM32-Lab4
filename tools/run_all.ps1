<#
 run_all.ps1 - all LR3 scenarios on one firmware build, one after another (one Wokwi session).
 Each scenario starts from the same conditions (Base in run_scenario.ps1) and writes its own log.
#>
param([string[]]$Names = @('S1','S2','S3','E1','E1SM','E3','E4','E5','E7','E8'), [string]$Out = 'docs\metrics')
$Names = @($Names | ForEach-Object { $_ -split ',' } | Where-Object { $_ })   # -File passes 'A,B' as one string
$stop = Join-Path (Split-Path -Parent $PSScriptRoot) 'docs\metrics\STOP'
foreach ($n in $Names) {
  if (Test-Path $stop) { Write-Host 'STOP file - abort'; break }
  Write-Host ("===== {0} =====" -f $n) -ForegroundColor Yellow
  & powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $PSScriptRoot 'run_scenario.ps1') -Name $n -Out $Out
}
Write-Host 'ALL DONE' -ForegroundColor Green
