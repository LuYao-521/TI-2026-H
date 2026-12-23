param(
    [string]$ComPort = "",
    [int]$BaudRate = 115200,
    [string]$LogDirectory = ""
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($ComPort)) {
    $ports = @([System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object -Unique)
    if ($ports.Count -eq 0) { throw "No serial ports were detected." }
    Write-Host "Available serial ports:" -ForegroundColor Cyan
    for ($i = 0; $i -lt $ports.Count; $i++) {
        Write-Host ("  " + ($i + 1) + ": " + $ports[$i])
    }
    $selection = (Read-Host "Select a port number or enter COM name").Trim()
    $number = 0
    if ([int]::TryParse($selection, [ref]$number) -and $number -ge 1 -and $number -le $ports.Count) {
        $ComPort = $ports[$number - 1]
    }
    elseif ($ports -contains $selection.ToUpperInvariant()) {
        $ComPort = $selection.ToUpperInvariant()
    }
    else { throw "Invalid serial port selection: $selection" }
}

$names = @("Accel X g", "Accel Y g", "Accel Z g", "Gyro X dps", "Gyro Y dps", "Gyro Z dps", "Temp C", "Yaw deg")
$units = @("g", "g", "g", "deg/s", "deg/s", "deg/s", "C", "deg")
$values = [double[]](0,0,0,0,0,0,0,0)
$minimum = [double[]]([double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity,[double]::PositiveInfinity)
$maximum = [double[]]([double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity,[double]::NegativeInfinity)
$frameCount = 0L
$invalidCount = 0L
$resyncBytes = 0L
$lastFrame = [DateTime]::MinValue
$byteBuffer = New-Object 'System.Collections.Generic.List[byte]'
$readBuffer = New-Object 'byte[]' 4096
$frameSynchronized = $false
$rate = 0.0
$rateFrames = 0L
$rateTime = Get-Date

if ([string]::IsNullOrWhiteSpace($LogDirectory)) {
    $LogDirectory = Join-Path $PSScriptRoot "logs"
}
$LogDirectory = [System.IO.Path]::GetFullPath($LogDirectory)
[System.IO.Directory]::CreateDirectory($LogDirectory) | Out-Null
$logPath = Join-Path $LogDirectory ("imu_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv")
$log = New-Object System.IO.StreamWriter($logPath, $false, [System.Text.Encoding]::ASCII)
$log.AutoFlush = $true
$log.WriteLine("timestamp,sequence,accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,temp_c,yaw_deg")

$serial = New-Object System.IO.Ports.SerialPort($ComPort, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 20
$serial.DtrEnable = $false
$serial.RtsEnable = $false

function Reset-Statistics {
    for ($i = 0; $i -lt 8; $i++) {
        $script:minimum[$i] = [double]::PositiveInfinity
        $script:maximum[$i] = [double]::NegativeInfinity
    }
    $script:resyncBytes = 0L
    $script:invalidCount = 0L
}

function Write-DashboardLine {
    param([int]$Row, [string]$Text)
    $width = [Math]::Max(1, [Console]::WindowWidth - 1)
    if ($Text.Length -gt $width) { $Text = $Text.Substring(0, $width) }
    [Console]::SetCursorPosition(0, $Row)
    [Console]::Write($Text.PadRight($width))
}

function Find-JustFloatTail {
    param([System.Collections.Generic.List[byte]]$Buffer)
    for ($i = 0; $i -le ($Buffer.Count - 4); $i++) {
        if ($Buffer[$i] -eq 0x00 -and $Buffer[$i + 1] -eq 0x00 -and
            $Buffer[$i + 2] -eq 0x80 -and $Buffer[$i + 3] -eq 0x7F) {
            return $i
        }
    }
    return -1
}

function Test-JustFloatTail {
    param([System.Collections.Generic.List[byte]]$Buffer, [int]$Index)
    return $Index -ge 0 -and ($Index + 3) -lt $Buffer.Count -and
        $Buffer[$Index] -eq 0x00 -and $Buffer[$Index + 1] -eq 0x00 -and
        $Buffer[$Index + 2] -eq 0x80 -and $Buffer[$Index + 3] -eq 0x7F
}

function Process-JustFloatPayload {
    param([byte[]]$Payload)
    if ($Payload.Length -ne 32) { $script:invalidCount++; return }
    $decoded = New-Object 'double[]' 8
    for ($i = 0; $i -lt 8; $i++) {
        $value = [BitConverter]::ToSingle($Payload, $i * 4)
        if ([single]::IsNaN($value) -or [single]::IsInfinity($value)) {
            $script:invalidCount++
            return
        }
        $decoded[$i] = [double]$value
    }
    if ([Math]::Abs($decoded[0]) -gt 16.5 -or [Math]::Abs($decoded[1]) -gt 16.5 -or
        [Math]::Abs($decoded[2]) -gt 16.5 -or [Math]::Abs($decoded[3]) -gt 510.0 -or
        [Math]::Abs($decoded[4]) -gt 510.0 -or [Math]::Abs($decoded[5]) -gt 510.0 -or
        $decoded[6] -lt -40.0 -or $decoded[6] -gt 85.0 -or [Math]::Abs($decoded[7]) -gt 1000000.0) {
        $script:invalidCount++
        return
    }
    for ($i = 0; $i -lt 8; $i++) { $script:values[$i] = $decoded[$i] }
    for ($i = 0; $i -lt 8; $i++) {
        if ($script:values[$i] -lt $script:minimum[$i]) { $script:minimum[$i] = $script:values[$i] }
        if ($script:values[$i] -gt $script:maximum[$i]) { $script:maximum[$i] = $script:values[$i] }
    }
    $script:frameCount++
    $script:rateFrames++
    $script:lastFrame = Get-Date
    $csv = ($script:values | ForEach-Object { $_.ToString("0.000", [Globalization.CultureInfo]::InvariantCulture) }) -join ','
    $script:log.WriteLine($script:lastFrame.ToString("o") + "," + $script:frameCount + "," + $csv)
}

try {
    $serial.Open()
    $serial.DiscardInBuffer()
    try { $Host.UI.RawUI.WindowTitle = "CAR26 IMU Dashboard" } catch {}
    Clear-Host
    [Console]::CursorVisible = $false
    $lastDraw = [DateTime]::MinValue

    while ($true) {
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Q) { break }
            if ($key.Key -eq [ConsoleKey]::C) { Reset-Statistics }
        }

        if ($serial.BytesToRead -gt 0) {
            $wanted = [Math]::Min($serial.BytesToRead, $readBuffer.Length)
            $received = $serial.Read($readBuffer, 0, $wanted)
            for ($i = 0; $i -lt $received; $i++) { $byteBuffer.Add($readBuffer[$i]) }

            while ($byteBuffer.Count -ge 4) {
                if ($frameSynchronized) {
                    if ($byteBuffer.Count -lt 36) { break }
                    if (Test-JustFloatTail $byteBuffer 32) {
                        $payload = New-Object 'byte[]' 32
                        $byteBuffer.CopyTo(0, $payload, 0, 32)
                        Process-JustFloatPayload $payload
                        $byteBuffer.RemoveRange(0, 36)
                        continue
                    }
                    $frameSynchronized = $false
                    $byteBuffer.RemoveAt(0)
                    $resyncBytes++
                    $invalidCount++
                    continue
                }

                $tailIndex = Find-JustFloatTail $byteBuffer
                if ($tailIndex -lt 0) {
                    if ($byteBuffer.Count -gt 4096) {
                        $discard = $byteBuffer.Count - 3
                        $byteBuffer.RemoveRange(0, $discard)
                        $resyncBytes += $discard
                    }
                    break
                }
                $discard = $tailIndex + 4
                $byteBuffer.RemoveRange(0, $discard)
                $resyncBytes += $discard
                $frameSynchronized = $true
            }
        }

        $now = Get-Date
        $rateElapsed = ($now - $rateTime).TotalSeconds
        if ($rateElapsed -ge 1.0) {
            $rate = $rateFrames / $rateElapsed
            $rateFrames = 0L
            $rateTime = $now
        }
        if (($now - $lastDraw).TotalMilliseconds -ge 100) {
            $lastDraw = $now
            Write-DashboardLine 0 "CAR26 ICM42688P LIVE DASHBOARD"
            $rateText = $rate.ToString("F1", [Globalization.CultureInfo]::InvariantCulture)
            Write-DashboardLine 1 ("Serial: " + $ComPort + " @ " + $BaudRate + "  Expected: 100 Hz  Actual: " + $rateText + " Hz")
            Write-DashboardLine 2 ("Frames: " + $frameCount + "  Invalid: " + $invalidCount + "  Resync bytes: " + $resyncBytes + "  Log: " + $logPath)
            if ($lastFrame -eq [DateTime]::MinValue) { Write-DashboardLine 3 "Status: waiting for IMU frames; select IMU CAL on the car" }
            else {
                $ageText = ($now - $lastFrame).TotalMilliseconds.ToString("F0", [Globalization.CultureInfo]::InvariantCulture)
                Write-DashboardLine 3 ("Status: JustFloat streaming  Frame age: " + $ageText + " ms")
            }
            Write-DashboardLine 4 ""
            for ($i = 0; $i -lt 8; $i++) {
                $valueText = $values[$i].ToString("F3", [Globalization.CultureInfo]::InvariantCulture)
                $minText = if ([double]::IsPositiveInfinity($minimum[$i])) { "---" } else { $minimum[$i].ToString("F3", [Globalization.CultureInfo]::InvariantCulture) }
                $maxText = if ([double]::IsNegativeInfinity($maximum[$i])) { "---" } else { $maximum[$i].ToString("F3", [Globalization.CultureInfo]::InvariantCulture) }
                $sensorLine = $names[$i].PadRight(12) + " " + $valueText.PadLeft(11) + " " + $units[$i].PadRight(5) + "   min " + $minText.PadLeft(11) + "   max " + $maxText.PadLeft(11)
                Write-DashboardLine (5 + $i) $sensorLine
            }
            Write-DashboardLine 13 ""
            Write-DashboardLine 14 "Q = quit    C = reset min/max/error statistics"
        }
        Start-Sleep -Milliseconds 2
    }
}
catch {
    try { [Console]::CursorVisible = $true } catch {}
    Write-Host "IMU dashboard error: $($_.Exception.Message)" -ForegroundColor Red
    if (-not [string]::IsNullOrWhiteSpace($_.ScriptStackTrace)) {
        Write-Host $_.ScriptStackTrace -ForegroundColor DarkGray
    }
    if (-not [Console]::IsInputRedirected) { Read-Host "Press Enter to close" | Out-Null }
}
finally {
    if ($serial -ne $null -and $serial.IsOpen) { $serial.Close() }
    if ($log -ne $null) { $log.Close() }
    try { [Console]::CursorVisible = $true } catch {}
}
