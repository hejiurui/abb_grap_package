param(
    [string]$OutDir = "C:\Users\lian\Desktop\gazebo毕业设计\captures_front",
    [int]$Count = 1,
    [int]$IntervalMs = 1000,
    [int]$CropX = 34,
    [int]$CropY = 98,
    [int]$CropW = 586,
    [int]$CropH = 810
)

Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class Win32Capture {
    [DllImport("user32.dll")]
    public static extern bool PrintWindow(IntPtr hwnd, IntPtr hdcBlt, uint nFlags);
    [DllImport("user32.dll")]
    public static extern bool GetWindowRect(IntPtr hWnd, out RECT lpRect);
    [DllImport("user32.dll")]
    public static extern bool IsIconic(IntPtr hWnd);
    [DllImport("user32.dll")]
    public static extern bool ShowWindow(IntPtr hWnd, int nCmdShow);
    public struct RECT { public int Left; public int Top; public int Right; public int Bottom; }
}
"@

$proc = Get-Process msrdc -ErrorAction Stop |
    Where-Object { $_.MainWindowTitle -like "*Gazebo*" } |
    Select-Object -First 1
if (-not $proc) { throw "Gazebo window not found" }

$hwnd = $proc.MainWindowHandle
if ([Win32Capture]::IsIconic($hwnd)) {
    [Win32Capture]::ShowWindow($hwnd, 9) | Out-Null
    Start-Sleep -Milliseconds 800
}
$rect = New-Object Win32Capture+RECT
[Win32Capture]::GetWindowRect($hwnd, [ref]$rect) | Out-Null
$width = $rect.Right - $rect.Left
$height = $rect.Bottom - $rect.Top
Write-Host "window ${width}x${height} hwnd=$hwnd"

New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
$cropRect = New-Object System.Drawing.Rectangle($CropX, $CropY, $CropW, $CropH)

for ($i = 0; $i -lt $Count; $i++) {
    $bitmap = New-Object System.Drawing.Bitmap($width, $height)
    $graphics = [System.Drawing.Graphics]::FromImage($bitmap)
    $hdc = $graphics.GetHdc()
    [Win32Capture]::PrintWindow($hwnd, $hdc, 2) | Out-Null
    $graphics.ReleaseHdc($hdc)
    $graphics.Dispose()

    $name = "cap_{0:D3}.png" -f $i
    if ($CropW -gt 0 -and $CropH -gt 0) {
        $crop = $bitmap.Clone($cropRect, $bitmap.PixelFormat)
        $crop.Save((Join-Path $OutDir $name), [System.Drawing.Imaging.ImageFormat]::Png)
        $crop.Dispose()
    } else {
        $bitmap.Save((Join-Path $OutDir $name), [System.Drawing.Imaging.ImageFormat]::Png)
    }
    $bitmap.Dispose()

    if ($i -lt ($Count - 1)) { Start-Sleep -Milliseconds $IntervalMs }
}
Write-Host "captured $Count frame(s) to $OutDir"
