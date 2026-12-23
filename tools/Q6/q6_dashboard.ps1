param(
    [string]$ComPort = "",
    [int]$BaudRate = 115200,
    [string]$LogDirectory = ""
)

$ErrorActionPreference = "Stop"
$culture = [Globalization.CultureInfo]::InvariantCulture
$channelCount = 27
$payloadLength = 108
$frameLength = 112

if ([string]::IsNullOrWhiteSpace($ComPort)) {
    $ports = @([System.IO.Ports.SerialPort]::GetPortNames() |
        Sort-Object -Unique)
    if ($ports.Count -eq 0) {
        throw "No serial ports were detected."
    }
    Write-Host "Available serial ports:" -ForegroundColor Cyan
    for ($i = 0; $i -lt $ports.Count; $i++) {
        Write-Host ("  " + ($i + 1) + ": " + $ports[$i])
    }
    $selection = (Read-Host "Select a port number or enter COM name").Trim()
    $number = 0
    if ([int]::TryParse($selection, [ref]$number) -and
        $number -ge 1 -and $number -le $ports.Count) {
        $ComPort = $ports[$number - 1]
    }
    elseif ($ports -contains $selection.ToUpperInvariant()) {
        $ComPort = $selection.ToUpperInvariant()
    }
    else {
        throw "Invalid serial port selection: $selection"
    }
}

$names = @(
    "Base stage", "Distance", "Planned speed", "Actual speed",
    "Planned accel", "IMU accel", "Ball X", "Ball velocity",
    "FF angle", "FB angle", "Pipe target", "Elapsed/pass",
    "Control max", "Control overruns", "IMU misses", "UART TX drop",
    "Line bits", "Line error", "Line correction", "Target yaw rate",
    "Actual yaw rate", "Left speed", "Right speed",
    "Q6 phase", "Target X", "Ball error", "Level bias"
)
$units = @(
    "code", "mm", "mm/s", "mm/s",
    "mm/s2", "g", "unit", "unit/s",
    "deg", "deg", "deg", "s",
    "us", "count", "count", "bytes",
    "bits", "unit", "mm/s", "deg/s", "deg/s", "mm/s", "mm/s",
    "code", "unit", "unit", "deg"
)
$displayIndices = @(
    23, 24, 6, 25, 7, 10, 2, 3, 4, 5,
    8, 9, 26, 11, 16, 17, 19, 20, 21, 22
)
$values = New-Object 'double[]' $channelCount
$minimum = New-Object 'double[]' $channelCount
$maximum = New-Object 'double[]' $channelCount
$byteBuffer = New-Object 'System.Collections.Generic.List[byte]'
$readBuffer = New-Object 'byte[]' 4096
$frameCount = 0L
$invalidCount = 0L
$resyncBytes = 0L
$rateFrames = 0L
$rate = 0.0
$rateTime = Get-Date
$lastFrame = [DateTime]::MinValue
$frameSynchronized = $false

function Reset-Statistics {
    for ($i = 0; $i -lt $script:channelCount; $i++) {
        $script:minimum[$i] = [double]::PositiveInfinity
        $script:maximum[$i] = [double]::NegativeInfinity
    }
    $script:invalidCount = 0L
    $script:resyncBytes = 0L
}

function Format-Number {
    param([double]$Value, [string]$Format = "0.000")
    return $Value.ToString($Format, $script:culture)
}

function Get-Q6PhaseName {
    param([double]$Code)
    switch ([int][Math]::Round($Code)) {
        0 { return "WAIT CAPTURE - PRESS OK" }
        1 { return "CAPTURING 0.5 S - KEEP STILL" }
        2 { return "BALANCING CAPTURED TARGET" }
        3 { return "READY - PRESS OK TO DRIVE" }
        4 { return "DRIVE ACCEL" }
        5 { return "DRIVE CRUISE" }
        6 { return "FINISHED - PASS A" }
        7 { return "FAULT STOP" }
        8 { return "FAULT" }
        default { return "UNKNOWN" }
    }
}

function Write-DashboardLine {
    param([int]$Row, [string]$Text)
    $width = [Math]::Max(1, [Console]::WindowWidth - 1)
    $height = [Console]::BufferHeight
    if ($Row -lt 0 -or $Row -ge $height) {
        return
    }
    if ($Text.Length -gt $width) {
        $Text = $Text.Substring(0, $width)
    }
    [Console]::SetCursorPosition(0, $Row)
    [Console]::Write($Text.PadRight($width))
}

function Find-JustFloatTail {
    param([System.Collections.Generic.List[byte]]$Buffer)
    for ($i = 0; $i -le ($Buffer.Count - 4); $i++) {
        if ($Buffer[$i] -eq 0x00 -and
            $Buffer[$i + 1] -eq 0x00 -and
            $Buffer[$i + 2] -eq 0x80 -and
            $Buffer[$i + 3] -eq 0x7F) {
            return $i
        }
    }
    return -1
}

function Test-JustFloatTail {
    param(
        [System.Collections.Generic.List[byte]]$Buffer,
        [int]$Index
    )
    return $Index -ge 0 -and ($Index + 3) -lt $Buffer.Count -and
        $Buffer[$Index] -eq 0x00 -and
        $Buffer[$Index + 1] -eq 0x00 -and
        $Buffer[$Index + 2] -eq 0x80 -and
        $Buffer[$Index + 3] -eq 0x7F
}

function Test-PayloadRange {
    param([double[]]$Decoded)
    $baseStage = [Math]::Round($Decoded[0])
    $q6Phase = [Math]::Round($Decoded[23])
    return [Math]::Abs($Decoded[0] - $baseStage) -le 0.01 -and
        $baseStage -ge 0.0 -and $baseStage -le 9.0 -and
        $Decoded[1] -ge 0.0 -and $Decoded[1] -le 10000.0 -and
        $Decoded[2] -ge -10.0 -and $Decoded[2] -le 600.0 -and
        [Math]::Abs($Decoded[3]) -le 1500.0 -and
        [Math]::Abs($Decoded[4]) -le 5000.0 -and
        [Math]::Abs($Decoded[5]) -le 4.0 -and
        [Math]::Abs($Decoded[6]) -le 2000.0 -and
        [Math]::Abs($Decoded[7]) -le 100000.0 -and
        [Math]::Abs($Decoded[8]) -le 2.1 -and
        [Math]::Abs($Decoded[9]) -le 5.1 -and
        [Math]::Abs($Decoded[10]) -le 5.1 -and
        $Decoded[11] -ge 0.0 -and $Decoded[11] -le 65.6 -and
        $Decoded[12] -ge 0.0 -and $Decoded[12] -le 1000000.0 -and
        $Decoded[13] -ge 0.0 -and $Decoded[13] -le 1000000000.0 -and
        $Decoded[14] -ge 0.0 -and $Decoded[14] -le 1000000000.0 -and
        $Decoded[15] -ge 0.0 -and $Decoded[15] -le 1000000000.0 -and
        $Decoded[16] -ge 0.0 -and $Decoded[16] -le 63.0 -and
        [Math]::Abs($Decoded[17]) -le 2.0 -and
        [Math]::Abs($Decoded[18]) -le 1500.0 -and
        [Math]::Abs($Decoded[19]) -le 1500.0 -and
        [Math]::Abs($Decoded[20]) -le 2000.0 -and
        [Math]::Abs($Decoded[21]) -le 1500.0 -and
        [Math]::Abs($Decoded[22]) -le 1500.0 -and
        [Math]::Abs($Decoded[23] - $q6Phase) -le 0.01 -and
        $q6Phase -ge 0.0 -and $q6Phase -le 8.0 -and
        [Math]::Abs($Decoded[24]) -le 2000.0 -and
        [Math]::Abs($Decoded[25]) -le 4000.0 -and
        [Math]::Abs($Decoded[26]) -le 2.01
}

function Process-JustFloatPayload {
    param([byte[]]$Payload)
    if ($Payload.Length -ne $script:payloadLength) {
        $script:invalidCount++
        return
    }
    $decoded = New-Object 'double[]' $script:channelCount
    for ($i = 0; $i -lt $script:channelCount; $i++) {
        $value = [BitConverter]::ToSingle($Payload, $i * 4)
        if ([single]::IsNaN($value) -or
            [single]::IsInfinity($value)) {
            $script:invalidCount++
            return
        }
        $decoded[$i] = [double]$value
    }
    if (-not (Test-PayloadRange $decoded)) {
        $script:invalidCount++
        return
    }
    for ($i = 0; $i -lt $script:channelCount; $i++) {
        $script:values[$i] = $decoded[$i]
        if ($decoded[$i] -lt $script:minimum[$i]) {
            $script:minimum[$i] = $decoded[$i]
        }
        if ($decoded[$i] -gt $script:maximum[$i]) {
            $script:maximum[$i] = $decoded[$i]
        }
    }
    $script:frameCount++
    $script:rateFrames++
    $script:lastFrame = Get-Date
    $csv = ($script:values | ForEach-Object {
        $_.ToString("0.000000", $script:culture)
    }) -join ","
    $script:log.WriteLine(
        $script:lastFrame.ToString("o") + "," +
        $script:frameCount + "," + $csv)
}

Reset-Statistics
if ([string]::IsNullOrWhiteSpace($LogDirectory)) {
    $LogDirectory = Join-Path $PSScriptRoot "logs"
}
$LogDirectory = [System.IO.Path]::GetFullPath($LogDirectory)
[System.IO.Directory]::CreateDirectory($LogDirectory) | Out-Null
$logPath = Join-Path $LogDirectory (
    "q6_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv")
$log = New-Object System.IO.StreamWriter(
    $logPath, $false, [System.Text.UTF8Encoding]::new($false))
$log.AutoFlush = $true
$log.WriteLine(
    "timestamp,sequence,stage_code,distance_mm,planned_speed_mm_s," +
    "actual_speed_mm_s,planned_accel_mm_s2,imu_accel_g,ball_x," +
    "ball_velocity_unit_s,feedforward_angle_deg,feedback_angle_deg," +
    "pipe_target_deg,elapsed_or_pass_s,control_exec_max_us," +
    "control_overrun_count,imu_miss_count,uart_tx_dropped_bytes," +
    "line_bits,line_error,line_correction_mm_s,target_yaw_rate_dps," +
    "actual_yaw_rate_dps,left_speed_mm_s,right_speed_mm_s," +
    "q6_phase_code,target_x,ball_error,level_bias_deg")

$serial = New-Object System.IO.Ports.SerialPort(
    $ComPort, $BaudRate, [System.IO.Ports.Parity]::None,
    8, [System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 20
$serial.DtrEnable = $false
$serial.RtsEnable = $false

try {
    $serial.Open()
    $serial.DiscardInBuffer()
    try {
        $Host.UI.RawUI.WindowTitle = "CAR26 Q6 Any-Position Dashboard"
    }
    catch {}
    Clear-Host
    [Console]::CursorVisible = $false
    $lastDraw = [DateTime]::MinValue

    while ($true) {
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Q) {
                break
            }
            if ($key.Key -eq [ConsoleKey]::C) {
                Reset-Statistics
            }
        }

        if ($serial.BytesToRead -gt 0) {
            $wanted = [Math]::Min(
                $serial.BytesToRead, $readBuffer.Length)
            $received = $serial.Read($readBuffer, 0, $wanted)
            for ($i = 0; $i -lt $received; $i++) {
                $byteBuffer.Add($readBuffer[$i])
            }

            while ($byteBuffer.Count -ge 4) {
                if ($frameSynchronized) {
                    if ($byteBuffer.Count -lt $frameLength) {
                        break
                    }
                    if (Test-JustFloatTail $byteBuffer $payloadLength) {
                        $payload = New-Object 'byte[]' $payloadLength
                        $byteBuffer.CopyTo(
                            0, $payload, 0, $payloadLength)
                        Process-JustFloatPayload $payload
                        $byteBuffer.RemoveRange(0, $frameLength)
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
            Write-DashboardLine 0 "CAR26 H-Q6 ANY-POSITION BALANCE DASHBOARD"
            Write-DashboardLine 1 (
                "Serial: " + $ComPort + " @ " + $BaudRate +
                "  Expected: 25 Hz  Actual: " +
                (Format-Number $rate "0.0") + " Hz")
            Write-DashboardLine 2 (
                "Frames: " + $frameCount +
                "  Invalid: " + $invalidCount +
                "  Resync bytes: " + $resyncBytes)
            Write-DashboardLine 3 ("Log: " + $logPath)
            if ($lastFrame -eq [DateTime]::MinValue) {
                Write-DashboardLine 4 (
                    "Status: waiting; select Q6 ANY BALL on the car")
            }
            else {
                $age = ($now - $lastFrame).TotalMilliseconds
                Write-DashboardLine 4 (
                    "Status: " + (Get-Q6PhaseName $values[23]) +
                    "  Frame age: " + (Format-Number $age "0") + " ms")
            }
            $row = 6
            foreach ($index in $displayIndices) {
                $minText = if (
                    [double]::IsPositiveInfinity($minimum[$index])) {
                    "---"
                }
                else {
                    Format-Number $minimum[$index]
                }
                $maxText = if (
                    [double]::IsNegativeInfinity($maximum[$index])) {
                    "---"
                }
                else {
                    Format-Number $maximum[$index]
                }
                $line = $names[$index].PadRight(15) +
                    (Format-Number $values[$index]).PadLeft(11) + " " +
                    $units[$index].PadRight(6) +
                    " min " + $minText.PadLeft(11) +
                    " max " + $maxText.PadLeft(11)
                Write-DashboardLine $row $line
                $row++
            }
            Write-DashboardLine ($row + 1) (
                "Start from car OLED. Q=quit  C=reset statistics")
        }
        Start-Sleep -Milliseconds 2
    }
}
catch {
    try {
        [Console]::CursorVisible = $true
    }
    catch {}
    Write-Host (
        "Q6 dashboard error: " + $_.Exception.Message
    ) -ForegroundColor Red
    if (-not [string]::IsNullOrWhiteSpace($_.ScriptStackTrace)) {
        Write-Host $_.ScriptStackTrace -ForegroundColor DarkGray
    }
    if (-not [Console]::IsInputRedirected) {
        Read-Host "Press Enter to close" | Out-Null
    }
}
finally {
    if ($serial -ne $null -and $serial.IsOpen) {
        $serial.Close()
    }
    if ($log -ne $null) {
        $log.Close()
    }
    try {
        [Console]::CursorVisible = $true
    }
    catch {}
}
