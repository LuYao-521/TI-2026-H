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
    if ([int]::TryParse($selection, [ref]$number) -and
        $number -ge 1 -and $number -le $ports.Count) {
        $ComPort = $ports[$number - 1]
    }
    elseif ($ports -contains $selection.ToUpperInvariant()) {
        $ComPort = $selection.ToUpperInvariant()
    }
    else { throw "Invalid serial port selection: $selection" }
}

$names = @(
    "Target speed", "Left speed", "Right speed", "Speed output",
    "Target yaw", "Actual yaw", "Target rate", "Yaw diff"
)
$units = @("mm/s", "mm/s", "mm/s", "permille", "deg", "deg", "deg/s", "mm/s")
$values = New-Object 'double[]' 8
$minimum = New-Object 'double[]' 8
$maximum = New-Object 'double[]' 8
$frameCount = 0L
$invalidCount = 0L
$resyncBytes = 0L
$lastFrame = [DateTime]::MinValue
$lastCommand = "none"
$lastResponse = "none"
$gains = New-Object 'double[]' 9
$lastGainFrame = [DateTime]::MinValue
$asciiLine = ""
$byteBuffer = New-Object 'System.Collections.Generic.List[byte]'
$readBuffer = New-Object 'byte[]' 4096
$frameSynchronized = $false
$rate = 0.0
$rateFrames = 0L
$rateTime = Get-Date

function Reset-Statistics {
    for ($i = 0; $i -lt 8; $i++) {
        $script:minimum[$i] = [double]::PositiveInfinity
        $script:maximum[$i] = [double]::NegativeInfinity
    }
    $script:invalidCount = 0L
    $script:resyncBytes = 0L
}

Reset-Statistics
for ($i = 0; $i -lt 9; $i++) { $gains[$i] = [double]::NaN }

if ([string]::IsNullOrWhiteSpace($LogDirectory)) {
    $LogDirectory = Join-Path $PSScriptRoot "logs"
}
$LogDirectory = [System.IO.Path]::GetFullPath($LogDirectory)
[System.IO.Directory]::CreateDirectory($LogDirectory) | Out-Null
$logPath = Join-Path $LogDirectory ("pid_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv")
$log = New-Object System.IO.StreamWriter($logPath, $false, [System.Text.Encoding]::ASCII)
$log.AutoFlush = $true
$log.WriteLine("timestamp,sequence,target_speed_mm_s,left_speed_mm_s,right_speed_mm_s,speed_output_permille,target_yaw_deg,actual_yaw_deg,target_yaw_rate_dps,yaw_diff_mm_s,speed_kp,speed_ki,speed_kd,angle_kp,angle_ki,angle_kd,rate_kp,rate_ki,rate_kd")

$serial = New-Object System.IO.Ports.SerialPort(
    $ComPort, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 20
$serial.WriteTimeout = 100
$serial.DtrEnable = $false
$serial.RtsEnable = $false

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
    if ([Math]::Abs($decoded[0]) -gt 600.0 -or
        [Math]::Abs($decoded[1]) -gt 5000.0 -or
        [Math]::Abs($decoded[2]) -gt 5000.0 -or
        [Math]::Abs($decoded[3]) -gt 1000.0 -or
        [Math]::Abs($decoded[4]) -gt 1000000.0 -or
        [Math]::Abs($decoded[5]) -gt 1000000.0 -or
        [Math]::Abs($decoded[6]) -gt 510.0 -or
        [Math]::Abs($decoded[7]) -gt 1000.0) {
        $script:invalidCount++
        return
    }
    for ($i = 0; $i -lt 8; $i++) {
        $script:values[$i] = $decoded[$i]
        if ($decoded[$i] -lt $script:minimum[$i]) { $script:minimum[$i] = $decoded[$i] }
        if ($decoded[$i] -gt $script:maximum[$i]) { $script:maximum[$i] = $decoded[$i] }
    }
    $script:frameCount++
    $script:rateFrames++
    $script:lastFrame = Get-Date
    $csv = ($script:values | ForEach-Object {
        $_.ToString("0.000", [Globalization.CultureInfo]::InvariantCulture)
    }) -join ','
    $gainCsv = ($script:gains | ForEach-Object {
        if ([double]::IsNaN($_)) { "" }
        else { $_.ToString("0.000", [Globalization.CultureInfo]::InvariantCulture) }
    }) -join ','
    $script:log.WriteLine($script:lastFrame.ToString("o") + "," + $script:frameCount + "," + $csv + "," + $gainCsv)
}

function Process-AsciiLine {
    param([string]$Line)
    if ($Line -match "^(OK|ERR) ") {
        $script:lastResponse = $Line
        return
    }
    if (-not $Line.StartsWith("P,")) { return }
    $parts = $Line.Split(',')
    if ($parts.Count -ne 10) { return }
    $decoded = New-Object 'double[]' 9
    for ($i = 0; $i -lt 9; $i++) {
        [int]$scaled = 0
        if (-not [int]::TryParse($parts[$i + 1], [ref]$scaled)) { return }
        $decoded[$i] = $scaled / 1000.0
    }
    for ($i = 0; $i -lt 9; $i++) { $script:gains[$i] = $decoded[$i] }
    $script:lastGainFrame = Get-Date
}

function Format-Gain {
    param([int]$Index)
    if ([double]::IsNaN($script:gains[$Index])) { return "---" }
    return $script:gains[$Index].ToString("0.###", [Globalization.CultureInfo]::InvariantCulture)
}

function Write-SlowCommand {
    param([string]$Text, [int]$RepeatCount)
    $bytes = [System.Text.Encoding]::ASCII.GetBytes($Text + [Environment]::NewLine)
    for ($repeat = 0; $repeat -lt $RepeatCount; $repeat++) {
        for ($i = 0; $i -lt $bytes.Length; $i++) {
            $script:serial.Write($bytes, $i, 1)
            Start-Sleep -Milliseconds 3
        }
        if ($repeat + 1 -lt $RepeatCount) { Start-Sleep -Milliseconds 60 }
    }
}

function Send-CarCommand {
    param([string]$Command)
    if ([string]::IsNullOrWhiteSpace($Command)) { return }
    $text = $Command.Trim()
    $upper = $text.ToUpperInvariant()
    $repeatCount = 3
    if ($upper -eq "STOP") { $repeatCount = 5 }
    if ($upper -eq "SAVE" -or $upper -eq "GYRO CAL" -or
        $upper -eq "DEFAULT") { $repeatCount = 1 }
    if ($upper.StartsWith("PID ") -or $upper.StartsWith("TARGET ")) {
        Write-SlowCommand "STOP" 5
        Start-Sleep -Milliseconds 300
    }
    Write-SlowCommand $text $repeatCount
    $script:lastCommand = $text
}

try {
    $serial.Open()
    $serial.DiscardInBuffer()
    try { $Host.UI.RawUI.WindowTitle = "CAR26 PID Dashboard" } catch {}
    Clear-Host
    [Console]::CursorVisible = $false
    $lastDraw = [DateTime]::MinValue

    while ($true) {
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Q) { break }
            if ($key.Key -eq [ConsoleKey]::C) { Reset-Statistics }
            if ($key.Key -eq [ConsoleKey]::Spacebar) { Send-CarCommand "START" }
            if ($key.Key -eq [ConsoleKey]::X) { Send-CarCommand "STOP" }
            if ($key.Key -eq [ConsoleKey]::W) { Send-CarCommand "SAVE" }
            if ($key.Key -eq [ConsoleKey]::E) {
                [Console]::CursorVisible = $true
                [Console]::SetCursorPosition(0, 19)
                $command = Read-Host "Command"
                Send-CarCommand $command
                [Console]::CursorVisible = $false
                Clear-Host
                $lastDraw = [DateTime]::MinValue
            }
        }

        if ($serial.BytesToRead -gt 0) {
            $wanted = [Math]::Min($serial.BytesToRead, $readBuffer.Length)
            $received = $serial.Read($readBuffer, 0, $wanted)
            for ($i = 0; $i -lt $received; $i++) {
                $byte = $readBuffer[$i]
                if ($byte -eq 10 -or $byte -eq 13) {
                    if ($asciiLine.Length -gt 0) { Process-AsciiLine $asciiLine }
                    $asciiLine = ""
                }
                elseif ($byte -ge 32 -and $byte -le 126) {
                    $asciiLine += [char]$byte
                    if ($asciiLine.Length -gt 80) {
                        $asciiLine = $asciiLine.Substring($asciiLine.Length - 80)
                    }
                }
                else { $asciiLine = "" }
                $byteBuffer.Add($byte)
            }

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
            Write-DashboardLine 0 "CAR26 PID LIVE DASHBOARD"
            $rateText = $rate.ToString("F1", [Globalization.CultureInfo]::InvariantCulture)
            Write-DashboardLine 1 ("Serial: " + $ComPort + " @ " + $BaudRate + "  Expected: 25 Hz  Actual: " + $rateText + " Hz")
            Write-DashboardLine 2 ("Frames: " + $frameCount + "  Invalid: " + $invalidCount + "  Resync bytes: " + $resyncBytes)
            Write-DashboardLine 3 ("Log: " + $logPath)
            if ($lastFrame -eq [DateTime]::MinValue) {
                Write-DashboardLine 4 "Status: waiting; enter PID TUNE and select a test"
            }
            else {
                $age = ($now - $lastFrame).TotalMilliseconds.ToString("F0", [Globalization.CultureInfo]::InvariantCulture)
                Write-DashboardLine 4 ("Status: JustFloat streaming  Frame age: " + $age + " ms")
            }
            for ($i = 0; $i -lt 8; $i++) {
                $valueText = $values[$i].ToString("F3", [Globalization.CultureInfo]::InvariantCulture)
                $minText = if ([double]::IsPositiveInfinity($minimum[$i])) { "---" } else {
                    $minimum[$i].ToString("F3", [Globalization.CultureInfo]::InvariantCulture)
                }
                $maxText = if ([double]::IsNegativeInfinity($maximum[$i])) { "---" } else {
                    $maximum[$i].ToString("F3", [Globalization.CultureInfo]::InvariantCulture)
                }
                $line = $names[$i].PadRight(13) + " " + $valueText.PadLeft(10) + " " +
                    $units[$i].PadRight(8) + " min " + $minText.PadLeft(10) + " max " + $maxText.PadLeft(10)
                Write-DashboardLine (5 + $i) $line
            }
            $gainAge = if ($lastGainFrame -eq [DateTime]::MinValue) { "---" } else {
                (($now - $lastGainFrame).TotalMilliseconds).ToString("F0", [Globalization.CultureInfo]::InvariantCulture) + "ms"
            }
            Write-DashboardLine 13 ("PID live: SPEED " + (Format-Gain 0) + " " + (Format-Gain 1) + " " + (Format-Gain 2) +
                " | ANGLE " + (Format-Gain 3) + " " + (Format-Gain 4) + " " + (Format-Gain 5))
            Write-DashboardLine 14 ("PID live: RATE  " + (Format-Gain 6) + " " + (Format-Gain 7) + " " + (Format-Gain 8) + "  age " + $gainAge)
            Write-DashboardLine 15 ("Last command sent: " + $lastCommand)
            Write-DashboardLine 16 ("Last firmware response: " + $lastResponse)
            Write-DashboardLine 17 "SPACE=start  X=stop  E=command  W=save  C=reset stats  Q=quit"
            Write-DashboardLine 18 "RUN SPEED | TARGET SPEED 100 | PID SPEED Kp Ki Kd | GYRO CAL"
        }
        Start-Sleep -Milliseconds 2
    }
}
catch {
    try { [Console]::CursorVisible = $true } catch {}
    Write-Host "PID dashboard error: $($_.Exception.Message)" -ForegroundColor Red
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
