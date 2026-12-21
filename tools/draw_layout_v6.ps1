Add-Type -AssemblyName System.Drawing

$W = 1320
$H = 1180
$bmp = New-Object System.Drawing.Bitmap($W, $H)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::AntiAliasGridFit
$g.Clear([System.Drawing.Color]::White)

$xmin = -3.75
$xmax = 1.10
$ymin = -0.85
$ymax = 3.35
$scale = 215.0
$left = 100.0
$top = 100.0

function PX([double]$x) { return $left + ($x - $xmin) * $scale }
function PY([double]$y) { return $top + ($ymax - $y) * $scale }

function FillRect([double]$x1, [double]$y1, [double]$x2, [double]$y2, [System.Drawing.Color]$color) {
    $rect = New-Object System.Drawing.RectangleF((PX $x1), (PY $y2), (($x2 - $x1) * $scale), (($y2 - $y1) * $scale))
    $brush = New-Object System.Drawing.SolidBrush($color)
    $g.FillRectangle($brush, $rect)
    $brush.Dispose()
    return $rect
}

function StrokeRect([double]$x1, [double]$y1, [double]$x2, [double]$y2, [System.Drawing.Color]$color, [float]$width = 1.5) {
    $rect = New-Object System.Drawing.RectangleF((PX $x1), (PY $y2), (($x2 - $x1) * $scale), (($y2 - $y1) * $scale))
    $pen = New-Object System.Drawing.Pen($color, $width)
    $g.DrawRectangle($pen, $rect.X, $rect.Y, $rect.Width, $rect.Height)
    $pen.Dispose()
}

function DrawText([string]$text, [double]$x, [double]$y, [float]$size, [System.Drawing.Color]$color, [string]$align = "Center", [bool]$bold = $false) {
    $style = if ($bold) { [System.Drawing.FontStyle]::Bold } else { [System.Drawing.FontStyle]::Regular }
    $font = New-Object System.Drawing.Font("Microsoft YaHei", $size, $style, [System.Drawing.GraphicsUnit]::Point)
    $brush = New-Object System.Drawing.SolidBrush($color)
    $sf = New-Object System.Drawing.StringFormat
    switch ($align) {
        "Center" { $sf.Alignment = [System.Drawing.StringAlignment]::Center; $sf.LineAlignment = [System.Drawing.StringAlignment]::Center }
        "Left"   { $sf.Alignment = [System.Drawing.StringAlignment]::Near;   $sf.LineAlignment = [System.Drawing.StringAlignment]::Center }
        "Right"  { $sf.Alignment = [System.Drawing.StringAlignment]::Far;    $sf.LineAlignment = [System.Drawing.StringAlignment]::Center }
    }
    $g.DrawString($text, $font, $brush, [float](PX $x), [float](PY $y), $sf)
    $sf.Dispose(); $brush.Dispose(); $font.Dispose()
}

function DrawArrow([double]$x1, [double]$y1, [double]$x2, [double]$y2, [System.Drawing.Color]$color, [float]$width = 2.2) {
    $pen = New-Object System.Drawing.Pen($color, $width)
    $pen.EndCap = [System.Drawing.Drawing2D.LineCap]::ArrowAnchor
    $g.DrawLine($pen, [float](PX $x1), [float](PY $y1), [float](PX $x2), [float](PY $y2))
    $pen.Dispose()
}

$dark = [System.Drawing.Color]::FromArgb(45, 48, 53)
$mid = [System.Drawing.Color]::FromArgb(78, 84, 92)
$belt = [System.Drawing.Color]::FromArgb(86, 92, 100)
$scaleColor = [System.Drawing.Color]::FromArgb(208, 212, 216)
$heavy = [System.Drawing.Color]::FromArgb(42, 45, 49)
$light = [System.Drawing.Color]::FromArgb(205, 208, 212)
$sdColor = [System.Drawing.Color]::FromArgb(150, 52, 52)
$hbColor = [System.Drawing.Color]::FromArgb(48, 112, 62)
$hnColor = [System.Drawing.Color]::FromArgb(48, 78, 145)
$noteColor = [System.Drawing.Color]::FromArgb(105, 110, 116)

DrawText "ABB 快递包裹分拣工作站 — 俯视布局 v6" -3.70 3.25 19 $dark "Left" $true
DrawText "IRB 1200-7/0.70 + 六包裹（1 kg×3 / 5 kg×3）+ 3 kg 分界 + 主带称重 + 地区重/轻双皮带 + 6 个独立出口" -3.70 3.12 10.5 $noteColor "Left"

# Key facts / legend in the empty upper-left area
DrawText "布局要点" -3.68 2.94 11.0 $dark "Left" $true
DrawText "机器人：IRB 1200-7/0.70，基座 (0.45, 0.33, 0.45)，底座 0.55×0.55×0.45 m" -3.68 2.80 8.2 $noteColor "Left"
DrawText "主传送带：3.60×0.55 m，带面 z=0.55 m，取件点 x=0.00" -3.68 2.67 8.2 $noteColor "Left"
DrawText "地区带：每组 0.34×1.80 m，入口 y=0.80，停稳 y=2.64" -3.68 2.54 8.2 $noteColor "Left"
FillRect -3.66 2.38 -3.50 2.46 $light | Out-Null
DrawText "浅色 = 轻物带（≤3 kg）" -3.42 2.42 8.2 $noteColor "Left"
FillRect -2.25 2.38 -2.09 2.46 $heavy | Out-Null
DrawText "深色 = 重物带（>3 kg）" -2.01 2.42 8.2 $noteColor "Left"

# Main conveyor
FillRect -3.50 0.205 0.10 0.755 $belt | Out-Null
StrokeRect -3.50 0.205 0.10 0.755 $dark 2.0
DrawText "主传送带 3.60 × 0.55 m（带面 z=0.55 m）" -3.45 0.95 10 $dark "Left"
DrawArrow -3.30 0.48 -2.55 0.48 ([System.Drawing.Color]::FromArgb(230, 232, 235)) 2.0

# Scale platform
FillRect -0.90 0.215 0.08 0.745 $scaleColor | Out-Null
StrokeRect -0.90 0.215 0.08 0.745 ([System.Drawing.Color]::FromArgb(125, 130, 136)) 1.2
DrawText "主带称重板 0.98 × 0.53 m" -1.00 0.08 8.2 $noteColor "Left"

# Parcels on main belt
$parcels = @(
    @{ x = -0.90; label = "SD-L"; color = [System.Drawing.Color]::FromArgb(232, 145, 138) },
    @{ x = -1.15; label = "SD-H"; color = [System.Drawing.Color]::FromArgb(178, 55, 50) },
    @{ x = -1.40; label = "HB-L"; color = [System.Drawing.Color]::FromArgb(150, 214, 150) },
    @{ x = -1.65; label = "HB-H"; color = [System.Drawing.Color]::FromArgb(42, 132, 62) },
    @{ x = -1.90; label = "HN-L"; color = [System.Drawing.Color]::FromArgb(148, 168, 232) },
    @{ x = -2.15; label = "HN-H"; color = [System.Drawing.Color]::FromArgb(52, 82, 170) }
)
foreach ($p in $parcels) {
    FillRect ($p.x - 0.07) 0.38 ($p.x + 0.07) 0.58 $p.color | Out-Null
    StrokeRect ($p.x - 0.07) 0.38 ($p.x + 0.07) 0.58 $dark 1.0
    DrawText $p.label $p.x 0.48 7.2 ([System.Drawing.Color]::White) "Center" $true
}
DrawText "六包裹上料队列（左→右，主带 0.45 m/s）" -2.30 0.84 8.5 $noteColor "Center"

# Pick point
$pickBrush = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(250, 210, 70))
$g.FillEllipse($pickBrush, [float]((PX 0.00) - 7), [float]((PY 0.48) - 7), 14, 14)
$pickBrush.Dispose()
DrawText "取件点 (0.00, 0.48)" -0.20 0.84 8.5 $dark "Right"

# Robot base
FillRect 0.175 0.055 0.725 0.605 ([System.Drawing.Color]::FromArgb(102, 108, 116)) | Out-Null
StrokeRect 0.175 0.055 0.725 0.605 $dark 2.0
DrawText "ABB IRB 1200-7/0.70" 0.45 0.38 7.4 ([System.Drawing.Color]::White) "Center" $true
DrawText "基座 (0.45, 0.33, 0.45)" 0.45 0.27 7.0 ([System.Drawing.Color]::White) "Center"
DrawText "底座 0.55 × 0.55 × 0.45 m" 0.45 0.16 6.8 ([System.Drawing.Color]::White) "Center"

# Regional conveyors
$regions = @(
    @{ name = "山东"; center = 0.11; lightX = 0.025; heavyX = 0.195; color = $sdColor },
    @{ name = "河北"; center = 0.45; lightX = 0.365; heavyX = 0.535; color = $hbColor },
    @{ name = "河南"; center = 0.79; lightX = 0.705; heavyX = 0.875; color = $hnColor }
)

foreach ($r in $regions) {
    $x1 = $r.center - 0.17
    $x2 = $r.center + 0.17
    FillRect $x1 0.76 $x2 2.56 $r.color | Out-Null
    StrokeRect $x1 0.76 $x2 2.56 $dark 1.8

    FillRect ($r.lightX - 0.075) 0.78 ($r.lightX + 0.075) 2.54 $light | Out-Null
    FillRect ($r.heavyX - 0.075) 0.78 ($r.heavyX + 0.075) 2.54 $heavy | Out-Null
    StrokeRect ($r.lightX - 0.075) 0.78 ($r.lightX + 0.075) 2.54 ([System.Drawing.Color]::FromArgb(140, 145, 150)) 1.0
    StrokeRect ($r.heavyX - 0.075) 0.78 ($r.heavyX + 0.075) 2.54 ([System.Drawing.Color]::FromArgb(20, 22, 24)) 1.0

    DrawText $r.name $r.center 2.34 10.5 ([System.Drawing.Color]::White) "Center" $true
    DrawArrow $r.lightX 0.92 $r.lightX 1.22 ([System.Drawing.Color]::FromArgb(240, 242, 244)) 1.6
    DrawArrow $r.heavyX 0.92 $r.heavyX 1.22 ([System.Drawing.Color]::FromArgb(240, 242, 244)) 1.6

    # Output platforms
    FillRect ($r.lightX - 0.075) 2.54 ($r.lightX + 0.075) 3.06 $light | Out-Null
    FillRect ($r.heavyX - 0.075) 2.54 ($r.heavyX + 0.075) 3.06 $heavy | Out-Null
    StrokeRect ($r.lightX - 0.075) 2.54 ($r.lightX + 0.075) 3.06 ([System.Drawing.Color]::FromArgb(140, 145, 150)) 1.1
    StrokeRect ($r.heavyX - 0.075) 2.54 ($r.heavyX + 0.075) 3.06 $dark 1.1
    DrawText "轻" $r.lightX 2.86 8.0 ([System.Drawing.Color]::FromArgb(55, 58, 62)) "Center" $true
    DrawText "重" $r.heavyX 2.86 8.0 ([System.Drawing.Color]::White) "Center" $true
}

DrawText "6 个独立输出通道（3 地区 × 轻/重）" 0.45 3.17 10.0 $dark "Center" $true
DrawText "地区带停稳 y=2.64" 1.02 2.64 7.8 $noteColor "Left"
DrawText "地区带入口 y=0.80" 1.02 0.80 7.8 $noteColor "Left"
DrawText "地区带：宽 0.34 m / 长 1.80 m" 1.02 1.95 7.8 $noteColor "Left"
DrawText "单条皮带净宽 0.15 m，中心距 0.17 m" 1.02 1.77 7.8 $noteColor "Left"
DrawText "车道 x = 0.025 / 0.195 / 0.365 / 0.535 / 0.705 / 0.875" -3.70 -0.32 8.0 $noteColor "Left"

# Axis
DrawArrow -3.60 -0.12 -3.60 0.38 $dark 1.8
DrawText "+Y" -3.60 0.46 8.5 $dark "Center" $true
DrawArrow -3.60 -0.12 -3.10 -0.12 $dark 1.8
DrawText "+X" -3.02 -0.12 8.5 $dark "Left" $true

# Bottom flow strip
$stripRect = FillRect -3.70 -0.62 1.05 -0.40 ([System.Drawing.Color]::FromArgb(242, 244, 247))
$pen = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(190, 195, 200), 1)
$g.DrawRectangle($pen, $stripRect.X, $stripRect.Y, $stripRect.Width, $stripRect.Height)
$pen.Dispose()
DrawText "流程：主带物理输送 → 3 kg 称重 → 机械臂按地区/重量投放 → 地区双皮带 → 6 个独立出口停稳" -1.325 -0.51 9.0 $dark "Center"
DrawText "注：俯视示意，单位 m；重物 >3 kg，轻物 ≤3 kg；机器人 IRB 1200-7/0.70。" -3.70 -0.78 7.8 $noteColor "Left"

$g.Dispose()
$out = "C:\Users\lian\Desktop\gazebo毕业设计\layout_preview_v6.png"
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$bmp.Dispose()
Write-Host "saved: $out"
