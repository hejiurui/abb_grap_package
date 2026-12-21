Add-Type -AssemblyName System.Drawing

$W = 1160
$H = 1560
$bmp = New-Object System.Drawing.Bitmap($W, $H)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::AntiAliasGridFit

$g.Clear([System.Drawing.Color]::White)

$xmin = -1.75
$xmax = 1.30
$ymin = -0.80
$ymax = 3.55
$scale = 320.0
$left = 80.0
$top = 120.0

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

function DrawArrow([double]$x1, [double]$y1, [double]$x2, [double]$y2, [System.Drawing.Color]$color, [float]$width = 2.5) {
    $pen = New-Object System.Drawing.Pen($color, $width)
    $pen.EndCap = [System.Drawing.Drawing2D.LineCap]::ArrowAnchor
    $g.DrawLine($pen, [float](PX $x1), [float](PY $y1), [float](PX $x2), [float](PY $y2))
    $pen.Dispose()
}

$dark = [System.Drawing.Color]::FromArgb(45, 48, 53)
$mid = [System.Drawing.Color]::FromArgb(72, 77, 84)
$belt = [System.Drawing.Color]::FromArgb(85, 91, 99)
$scaleColor = [System.Drawing.Color]::FromArgb(200, 205, 210)
$heavy = [System.Drawing.Color]::FromArgb(43, 45, 49)
$light = [System.Drawing.Color]::FromArgb(196, 200, 205)
$sdColor = [System.Drawing.Color]::FromArgb(150, 52, 52)
$hbColor = [System.Drawing.Color]::FromArgb(48, 112, 62)
$hnColor = [System.Drawing.Color]::FromArgb(48, 78, 145)

DrawText "ABB 快递包裹分拣工作站 — 俯视布局 v5" -1.70 3.45 18 $dark "Left" $true
DrawText "主传送带称重（5 kg 分界） + 每个地区重物/轻物双皮带 + 六个独立输出通道" -1.70 3.34 10.5 ([System.Drawing.Color]::FromArgb(90, 95, 102)) "Left"

# Main conveyor and scale platform
$mainRect = FillRect -1.50 0.205 1.10 0.755 $belt
StrokeRect -1.50 0.205 1.10 0.755 $dark 2.0
$scaleRect = FillRect -0.90 0.215 0.50 0.745 $scaleColor
StrokeRect -0.90 0.215 0.50 0.745 ([System.Drawing.Color]::FromArgb(120, 126, 132)) 1.3
DrawText "主传送带 2.60 × 0.55 m（带面 z=0.55 m）" -1.45 0.865 9.5 $dark "Left"
DrawText "主带称重板 1.40 × 0.53 m（顶面 z=0.56 m）" -1.45 0.10 8.5 ([System.Drawing.Color]::FromArgb(55, 60, 66)) "Left"

# Robot pedestal
$pedRect = FillRect -0.125 -0.225 0.425 0.325 ([System.Drawing.Color]::FromArgb(108, 114, 122))
StrokeRect -0.125 -0.225 0.425 0.325 $dark 2.0
DrawText "ABB IRB 1200-5/90" 0.15 -0.06 9.0 ([System.Drawing.Color]::White) "Center" $true
DrawText "基座 (0.15, 0.05, 0.45)" 0.15 -0.165 8.0 ([System.Drawing.Color]::White)

# Parcels on the weighing stations
$parcelInfo = @(
    @{ x = -0.40; label = "3.0 kg → 轻物"; color = $sdColor },
    @{ x =  0.00; label = "6.5 kg → 重物"; color = $hbColor },
    @{ x =  0.40; label = "8.0 kg → 重物"; color = $hnColor }
)
foreach ($p in $parcelInfo) {
    $cx = PX $p.x
    $cy = PY 0.48
    $brush = New-Object System.Drawing.SolidBrush($p.color)
    $g.FillEllipse($brush, [float]($cx - 13), [float]($cy - 13), 26, 26)
    $brush.Dispose()
    $pen = New-Object System.Drawing.Pen([System.Drawing.Color]::White, 2)
    $g.DrawEllipse($pen, [float]($cx - 13), [float]($cy - 13), 26, 26)
    $pen.Dispose()
    DrawText $p.label ($p.x + 0.08) 0.64 8.0 $dark "Left"
}

DrawText "称重工位 1" -0.40 0.34 8.0 ([System.Drawing.Color]::FromArgb(75, 80, 86))
DrawText "称重工位 2"  0.00 0.34 8.0 ([System.Drawing.Color]::FromArgb(75, 80, 86))
DrawText "称重工位 3"  0.40 0.34 8.0 ([System.Drawing.Color]::FromArgb(75, 80, 86))

# Regional dual-belt conveyors
$regions = @(
    @{ name = "山东"; lx = -0.20; color = $sdColor },
    @{ name = "河北"; lx =  0.15; color = $hbColor },
    @{ name = "河南"; lx =  0.50; color = $hnColor }
)

foreach ($r in $regions) {
    $lx = $r.lx
    $x1 = $lx - 0.17
    $x2 = $lx + 0.17
    FillRect $x1 0.72 $x2 2.52 $r.color | Out-Null
    StrokeRect $x1 0.72 $x2 2.52 $dark 1.8

    # Light belt (left, -x) and heavy belt (right, +x)
    FillRect ($lx - 0.16) 0.75 ($lx - 0.01) 2.49 $light | Out-Null
    FillRect ($lx + 0.01) 0.75 ($lx + 0.16) 2.49 $heavy | Out-Null
    StrokeRect ($lx - 0.16) 0.75 ($lx - 0.01) 2.49 ([System.Drawing.Color]::FromArgb(130, 135, 140)) 1.0
    StrokeRect ($lx + 0.01) 0.75 ($lx + 0.16) 2.49 ([System.Drawing.Color]::FromArgb(20, 22, 24)) 1.0

    DrawText $r.name $lx 2.37 10.5 ([System.Drawing.Color]::White) "Center" $true
    DrawText "轻物" ($lx - 0.085) 1.55 8.0 ([System.Drawing.Color]::FromArgb(55, 58, 62))
    DrawText "重物" ($lx + 0.085) 1.55 8.0 ([System.Drawing.Color]::White)

    # Output channels
    FillRect ($lx - 0.165) 2.55 ($lx - 0.005) 3.01 $light | Out-Null
    FillRect ($lx + 0.005) 2.55 ($lx + 0.165) 3.01 $heavy | Out-Null
    StrokeRect ($lx - 0.165) 2.55 ($lx - 0.005) 3.01 ([System.Drawing.Color]::FromArgb(130, 135, 140)) 1.2
    StrokeRect ($lx + 0.005) 2.55 ($lx + 0.165) 3.01 $dark 1.2
    DrawText "轻" ($lx - 0.085) 2.78 8.0 ([System.Drawing.Color]::FromArgb(55, 58, 62)) "Center" $true
    DrawText "重" ($lx + 0.085) 2.78 8.0 ([System.Drawing.Color]::White) "Center" $true
}

DrawText "六个独立输出通道（3 地区 × 重/轻）" 0.15 3.10 10.0 $dark "Center" $true

# Dimensions / annotations
DrawText "入口 y=0.76" 0.78 0.76 7.8 ([System.Drawing.Color]::FromArgb(80, 85, 90)) "Left"
DrawText "终端 y=2.60" 0.78 2.60 7.8 ([System.Drawing.Color]::FromArgb(80, 85, 90)) "Left"
DrawText "地区带：长 1.80 m，宽 0.34 m" 0.78 1.60 7.8 ([System.Drawing.Color]::FromArgb(80, 85, 90)) "Left"
DrawText "每条皮带：宽 0.15 m，中心距 0.17 m" 0.78 1.42 7.8 ([System.Drawing.Color]::FromArgb(80, 85, 90)) "Left"
DrawText "左带：轻物 ≤5 kg；右带：重物 >5 kg" 0.78 1.24 7.8 ([System.Drawing.Color]::FromArgb(80, 85, 90)) "Left"

# Axis arrows
DrawArrow -1.62 -0.28 -1.62 0.32 $dark 2.0
DrawText "+Y" -1.62 0.40 9.0 $dark "Center" $true
DrawArrow -1.62 -0.28 -1.12 -0.28 $dark 2.0
DrawText "+X" -1.04 -0.28 9.0 $dark "Left" $true

# Bottom flow strip
$stripY1 = -0.68
$stripY2 = -0.42
$stripRect = FillRect -1.70 $stripY1 1.25 $stripY2 ([System.Drawing.Color]::FromArgb(242, 244, 247))
$pen = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(190, 195, 200), 1)
$g.DrawRectangle($pen, $stripRect.X, $stripRect.Y, $stripRect.Width, $stripRect.Height)
$pen.Dispose()
DrawText "流程：主带称重（>5 kg 重物 / ≤5 kg 轻物） → 地区识别 → 机械臂抓取 → 地区重/轻双带 → 独立出口" -0.225 -0.55 9.2 $dark "Center"

$noteColor = [System.Drawing.Color]::FromArgb(110, 115, 120)
DrawText "注：图中为俯视示意，尺寸单位 m；机器人基座世界坐标 (0.15, 0.05, 0.45)。" -1.70 -0.75 7.5 $noteColor "Left"

$g.Dispose()
$out = "C:\Users\lian\Desktop\gazebo毕业设计\layout_preview_v5.png"
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$bmp.Dispose()
Write-Host "saved: $out"
