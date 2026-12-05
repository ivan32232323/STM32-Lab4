<#
 screenshot.ps1 - LR3-LR4 screenshots WITHOUT the Windows taskbar.

 Default: capture the main window of a process (VS Code, PulseView, GitHub Desktop) with
 PrintWindow(PW_RENDERFULLCONTENT): only that window's own pixels are taken, so neither the
 taskbar nor windows lying on top of it get into the picture. -Mode screen captures
 Screen.WorkingArea (the whole screen minus the taskbar) instead.
 Saves docs/lab_4/img/<Name>.png (default shot_<yyyyMMdd_HHmmss>.png).

   powershell -ExecutionPolicy Bypass -File tools\screenshot.ps1 -Delay 4 -Process Code -Title STM32-Lab3
#>
param([int]$Delay = 3, [string]$Name = '', [string]$Process = 'Code', [string]$Title = '', [ValidateSet('window', 'screen')][string]$Mode = 'window')

Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class W {
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool PrintWindow(IntPtr h, IntPtr hdc, uint flags);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool IsZoomed(IntPtr h);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int Left, Top, Right, Bottom; }
}
'@
[void][W]::SetProcessDPIAware()          # real pixels, not DPI-scaled
Add-Type -AssemblyName System.Windows.Forms, System.Drawing
Start-Sleep -Seconds $Delay

$dir = Join-Path (Split-Path -Parent $PSScriptRoot) 'docs\lab_4\img'
New-Item -ItemType Directory -Force -Path $dir | Out-Null
if (-not $Name) { $Name = 'shot_' + (Get-Date -Format 'yyyyMMdd_HHmmss') }
$out = Join-Path $dir ($Name + '.png')

if ($Mode -eq 'window') {
  $p = Get-Process -Name $Process -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne 0 -and $_.MainWindowTitle -like "*$Title*" } | Select-Object -First 1
  if (-not $p) { Write-Host "window of '$Process' with title '*$Title*' not found"; exit 1 }
  $h = $p.MainWindowHandle
  $r = New-Object W+RECT
  [void][W]::GetWindowRect($h, [ref]$r)
  $w = $r.Right - $r.Left; $hh = $r.Bottom - $r.Top
  $bmp = New-Object System.Drawing.Bitmap $w, $hh
  $g = [System.Drawing.Graphics]::FromImage($bmp)
  $hdc = $g.GetHdc()
  [void][W]::PrintWindow($h, $hdc, 2)     # 2 = PW_RENDERFULLCONTENT (Chromium/Electron windows)
  $g.ReleaseHdc($hdc); $g.Dispose()
  # a maximized window extends ~8 px beyond the screen on each side - trim to the visible work area
  if ([W]::IsZoomed($h)) {
    $wa = [System.Windows.Forms.Screen]::FromHandle($h).WorkingArea
    $cx = [Math]::Max(0, $wa.Left - $r.Left); $cy = [Math]::Max(0, $wa.Top - $r.Top)
    $crop = New-Object System.Drawing.Rectangle $cx, $cy, ([Math]::Min($wa.Width, $w - $cx)), ([Math]::Min($wa.Height, $hh - $cy))
    $bmp2 = $bmp.Clone($crop, $bmp.PixelFormat); $bmp.Dispose(); $bmp = $bmp2
  }
  $bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
  Write-Host ("saved {0} ({1}x{2}, window '{3}')" -f $out, $bmp.Width, $bmp.Height, $p.MainWindowTitle)
  $bmp.Dispose()
} else {
  $wa = [System.Windows.Forms.Screen]::PrimaryScreen.WorkingArea
  $bmp = New-Object System.Drawing.Bitmap $wa.Width, $wa.Height
  $g = [System.Drawing.Graphics]::FromImage($bmp)
  $g.CopyFromScreen($wa.Location, [System.Drawing.Point]::Empty, $wa.Size)
  $bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
  $g.Dispose(); $bmp.Dispose()
  Write-Host ("saved {0} ({1}x{2}, taskbar excluded)" -f $out, $wa.Width, $wa.Height)
}
