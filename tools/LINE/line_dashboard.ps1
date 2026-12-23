param(
    [string]$ComPort = "",
    [int]$BaudRate = 115200,
    [string]$LogDirectory = ""
)

$ErrorActionPreference = "Stop"
$culture = [Globalization.CultureInfo]::InvariantCulture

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
    else {
        throw "Invalid serial port selection: $selection"
    }
}

$names = @(
    "Line bits", "Error", "Correction", "Left speed",
    "Right speed", "State", "Target yaw rate", "Actual yaw rate"
)
$units = @(
    "bitmap", "", "mm/s", "mm/s", "mm/s", "code", "deg/s", "deg/s"
)
$values = New-Object 'double[]' 8
$minimum = New-Object 'double[]' 8
$maximum = New-Object 'double[]' 8
$frameCount = 0L
$invalidCount = 0L
$resyncBytes = 0L
$lastFrame = [DateTime]::MinValue
$lastCommand = "none"
$lastResponse = "none"
$lineKp = [double]::NaN
$lineKd = [double]::NaN
$fastSpeed = [double]::NaN
$balanceSpeed = [double]::NaN
$lastParamFrame = [DateTime]::MinValue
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

function Format-Number {
    param([double]$Value, [string]$Format = "0.###")
    if ([double]::IsNaN($Value)) { return "---" }
    return $Value.ToString($Format, $script:culture)
}

function Get-StateName {
    param([double]$Code)
    $state = [int][Math]::Round($Code)
    switch ($state) {
        0 { return "TRACKING" }
        1 { return "LAP COMPLETE" }
        2 { return "LINE LOST STOP" }
        3 { return "MANUAL STOP" }
        4 { return "WAIT IMU" }
        5 { return "IMU HOLD" }
        default { return "UNKNOWN" }
    }
}

Reset-Statistics

if ([string]::IsNullOrWhiteSpace($LogDirectory)) {
    $LogDirectory = Join-Path $PSScriptRoot "logs"
}
$LogDirectory = [System.IO.Path]::GetFullPath($LogDirectory)
[System.IO.Directory]::CreateDirectory($LogDirectory) | Out-Null
$logPath = Join-Path $LogDirectory ("line_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv")
$log = New-Object System.IO.StreamWriter(
    $logPath, $false, [System.Text.UTF8Encoding]::new($false))
$log.AutoFlush = $true
$log.WriteLine(
    "timestamp,sequence,line_bits,error,correction_mm_s,left_speed_mm_s," +
    "right_speed_mm_s,state_code,target_yaw_rate_dps,actual_yaw_rate_dps," +
    "line_kp,line_kd,fast_mm_s,balance_mm_s")

$serial = New-Object System.IO.Ports.SerialPort(
    $ComPort, $BaudRate, [System.IO.Ports.Parity]::None,
    8, [System.IO.Ports.StopBits]::One)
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
    if ($Payload.Length -ne 32) {
        $script:invalidCount++
        return
    }
    $decoded = New-Object 'double[]' 8
    for ($i = 0; $i -lt 8; $i++) {
        $value = [BitConverter]::ToSingle($Payload, $i * 4)
        if ([single]::IsNaN($value) -or [single]::IsInfinity($value)) {
            $script:invalidCount++
            return
        }
        $decoded[$i] = [double]$value
    }
    if ($decoded[0] -lt 0.0 -or $decoded[0] -gt 255.0 -or
        [Math]::Abs($decoded[1]) -gt 2.0 -or
        [Math]::Abs($decoded[2]) -gt 1000.0 -or
        [Math]::Abs($decoded[3]) -gt 5000.0 -or
        [Math]::Abs($decoded[4]) -gt 5000.0 -or
        $decoded[5] -lt 0.0 -or $decoded[5] -gt 5.0 -or
        [Math]::Abs($decoded[6]) -gt 500.0 -or
        [Math]::Abs($decoded[7]) -gt 500.0) {
        $script:invalidCount++
        return
    }
    for ($i = 0; $i -lt 8; $i++) {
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
        $_.ToString("0.000", $script:culture)
    }) -join ","
    $script:log.WriteLine(
        $script:lastFrame.ToString("o") + "," + $script:frameCount + "," +
        $csv + "," + (Format-Number $script:lineKp) + "," +
        (Format-Number $script:lineKd) + "," +
        (Format-Number $script:fastSpeed) + "," +
        (Format-Number $script:balanceSpeed))
}

function Process-AsciiLine {
    param([string]$Line)
    if ($Line -match "^(OK|ERR) ") {
        $script:lastResponse = $Line
        return
    }
    if (-not $Line.StartsWith("L,")) { return }
    $parts = $Line.Split(",")
    if ($parts.Count -ne 5) { return }
    [int]$kpScaled = 0
    [int]$kdScaled = 0
    [int]$fast = 0
    [int]$balance = 0
    if (-not [int]::TryParse($parts[1], [ref]$kpScaled)) { return }
    if (-not [int]::TryParse($parts[2], [ref]$kdScaled)) { return }
    if (-not [int]::TryParse($parts[3], [ref]$fast)) { return }
    if (-not [int]::TryParse($parts[4], [ref]$balance)) { return }
    $script:lineKp = $kpScaled / 1000.0
    $script:lineKd = $kdScaled / 1000.0
    $script:fastSpeed = $fast
    $script:balanceSpeed = $balance
    $script:lastParamFrame = Get-Date
}

function Write-SlowCommand {
    param([string]$Text, [int]$RepeatCount)
    $bytes = [System.Text.Encoding]::ASCII.GetBytes(
        $Text + [Environment]::NewLine)
    for ($repeat = 0; $repeat -lt $RepeatCount; $repeat++) {
        for ($i = 0; $i -lt $bytes.Length; $i++) {
            $script:serial.Write($bytes, $i, 1)
            Start-Sleep -Milliseconds 3
        }
        if ($repeat + 1 -lt $RepeatCount) {
            Start-Sleep -Milliseconds 60
        }
    }
}

function Send-CarCommand {
    param([string]$Command)
    if ([string]::IsNullOrWhiteSpace($Command)) { return }
    $text = $Command.Trim()
    $upper = $text.ToUpperInvariant()
    $repeatCount = 3
    if ($upper -eq "LINE STOP" -or $upper -eq "STOP") {
        $repeatCount = 5
    }
    if ($upper -eq "SAVE" -or $upper -eq "DEFAULT") {
        $repeatCount = 1
    }
    if ($upper.StartsWith("LINE PID ") -or
        $upper.StartsWith("LINE SPEED ") -or
        $upper.StartsWith("LINE BAL SPEED ")) {
        Write-SlowCommand "LINE STOP" 5
        Start-Sleep -Milliseconds 250
    }
    Write-SlowCommand $text $repeatCount
    $script:lastCommand = $text
}

function Read-LinePidCommand {
    [Console]::CursorVisible = $true
    [Console]::SetCursorPosition(0, 22)
    $entry = (Read-Host "Enter line Kp Kd, example: 55 0.20").Trim()
    [Console]::CursorVisible = $false
    $parts = @($entry -split "\s+" | Where-Object { $_ -ne "" })
    [double]$kp = 0.0
    [double]$kd = 0.0
    if ($parts.Count -ne 2 -or
        -not [double]::TryParse($parts[0], [Globalization.NumberStyles]::Float,
            $script:culture, [ref]$kp) -or
        -not [double]::TryParse($parts[1], [Globalization.NumberStyles]::Float,
            $script:culture, [ref]$kd) -or
        $kp -lt 0.0 -or $kp -gt 300.0 -or
        $kd -lt 0.0 -or $kd -gt 10.0) {
        $script:lastResponse = "ERR local PID input"
        return
    }
    Send-CarCommand (
        "LINE PID " + $kp.ToString("0.###", $script:culture) + " " +
        $kd.ToString("0.###", $script:culture))
}

function Read-LineSpeedCommand {
    [Console]::CursorVisible = $true
    [Console]::SetCursorPosition(0, 22)
    $entry = (Read-Host "Enter FAST speed 100..600 mm/s").Trim()
    [Console]::CursorVisible = $false
    [int]$speed = 0
    if (-not [int]::TryParse($entry, [ref]$speed) -or
        $speed -lt 100 -or $speed -gt 600) {
        $script:lastResponse = "ERR local speed input"
        return
    }
    Send-CarCommand ("LINE SPEED " + $speed)
}

function Read-LineBalanceSpeedCommand {
    [Console]::CursorVisible = $true
    [Console]::SetCursorPosition(0, 22)
    $entry = (Read-Host "Enter BALANCE speed 100..500 mm/s").Trim()
    [Console]::CursorVisible = $false
    [int]$speed = 0
    if (-not [int]::TryParse($entry, [ref]$speed) -or
        $speed -lt 100 -or $speed -gt 500) {
        $script:lastResponse = "ERR local balance speed input"
        return
    }
    Send-CarCommand ("LINE BAL SPEED " + $speed)
}

try {
    $serial.Open()
    $serial.DiscardInBuffer()
    try { $Host.UI.RawUI.WindowTitle = "CAR26 LINE Dashboard" } catch {}
    Clear-Host
    [Console]::CursorVisible = $false
    $lastDraw = [DateTime]::MinValue
    Send-CarCommand "LINE GET"

    while ($true) {
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Q) { break }
            if ($key.Key -eq [ConsoleKey]::C) { Reset-Statistics }
            if ($key.Key -eq [ConsoleKey]::Spacebar) {
                Send-CarCommand "LINE FAST"
            }
            if ($key.Key -eq [ConsoleKey]::F) {
                Send-CarCommand "LINE FAST"
            }
            if ($key.Key -eq [ConsoleKey]::B) {
                Send-CarCommand "LINE BAL"
            }
            if ($key.Key -eq [ConsoleKey]::X) {
                Send-CarCommand "LINE STOP"
            }
            if ($key.Key -eq [ConsoleKey]::P) {
                Read-LinePidCommand
                Clear-Host
                $lastDraw = [DateTime]::MinValue
            }
            if ($key.Key -eq [ConsoleKey]::V) {
                Read-LineSpeedCommand
                Clear-Host
                $lastDraw = [DateTime]::MinValue
            }
            if ($key.Key -eq [ConsoleKey]::N) {
                Read-LineBalanceSpeedCommand
                Clear-Host
                $lastDraw = [DateTime]::MinValue
            }
            if ($key.Key -eq [ConsoleKey]::W) {
                Send-CarCommand "SAVE"
            }
            if ($key.Key -eq [ConsoleKey]::E) {
                [Console]::CursorVisible = $true
                [Console]::SetCursorPosition(0, 22)
                $command = Read-Host "Command"
                [Console]::CursorVisible = $false
                Send-CarCommand $command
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
                    if ($asciiLine.Length -gt 0) {
                        Process-AsciiLine $asciiLine
                    }
                    $asciiLine = ""
                }
                elseif ($byte -ge 32 -and $byte -le 126) {
                    $asciiLine += [char]$byte
                    if ($asciiLine.Length -gt 80) {
                        $asciiLine = $asciiLine.Substring(
                            $asciiLine.Length - 80)
                    }
                }
                else {
                    $asciiLine = ""
                }
                $byteBuffer.Add($byte)
            }

            while ($byteBuffer.Count -ge 4) {
                if ($frameSynchronized) {
                    if ($byteBuffer.Count -lt 44) { break }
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
            Write-DashboardLine 0 "CAR26 LINE + GYRO LIVE DASHBOARD"
            Write-DashboardLine 1 (
                "Serial: " + $ComPort + " @ " + $BaudRate +
                "  Expected: 25 Hz  Actual: " +
                $rate.ToString("F1", $culture) + " Hz")
            Write-DashboardLine 2 (
                "Frames: " + $frameCount + "  Invalid: " + $invalidCount +
                "  Resync bytes: " + $resyncBytes)
            Write-DashboardLine 3 ("Log: " + $logPath)
            if ($lastFrame -eq [DateTime]::MinValue) {
                Write-DashboardLine 4 (
                    "Status: waiting; press SPACE to enter and start LINE mode")
            }
            else {
                $age = ($now - $lastFrame).TotalMilliseconds.ToString(
                    "F0", $culture)
                Write-DashboardLine 4 (
                    "Status: " + (Get-StateName $values[5]) +
                    "  Frame age: " + $age + " ms")
            }
            for ($i = 0; $i -lt 8; $i++) {
                $valueText = $values[$i].ToString("F3", $culture)
                $minText = if ([double]::IsPositiveInfinity($minimum[$i])) {
                    "---"
                } else {
                    $minimum[$i].ToString("F3", $culture)
                }
                $maxText = if ([double]::IsNegativeInfinity($maximum[$i])) {
                    "---"
                } else {
                    $maximum[$i].ToString("F3", $culture)
                }
                $text = $names[$i].PadRight(13) + " " +
                    $valueText.PadLeft(10) + " " + $units[$i].PadRight(7) +
                    " min " + $minText.PadLeft(10) +
                    " max " + $maxText.PadLeft(10)
                Write-DashboardLine (5 + $i) $text
            }
            $paramAge = if ($lastParamFrame -eq [DateTime]::MinValue) {
                "---"
            } else {
                (($now - $lastParamFrame).TotalMilliseconds).ToString(
                    "F0", $culture) + "ms"
            }
            Write-DashboardLine 15 (
                "Line params: Kp=" + (Format-Number $lineKp) +
                "  Kd=" + (Format-Number $lineKd) +
                "  FAST=" + (Format-Number $fastSpeed "0") +
                "  BAL=" + (Format-Number $balanceSpeed "0") +
                " mm/s  age " + $paramAge)
            Write-DashboardLine 16 ("Last command sent: " + $lastCommand)
            Write-DashboardLine 17 (
                "Last firmware response: " + $lastResponse)
            Write-DashboardLine 18 (
                "SPACE/F=FAST  B=BALANCE  X=stop  P=Kp/Kd")
            Write-DashboardLine 19 (
                "V=FAST speed  N=BAL speed  W=save  E=command  C=reset  Q=quit")
            Write-DashboardLine 20 (
                "Commands: LINE FAST | LINE BAL | LINE STOP | LINE PID 55 0.2")
            Write-DashboardLine 21 (
                "          LINE SPEED 350 | LINE BAL SPEED 250 | LINE GET")
        }
        Start-Sleep -Milliseconds 2
    }
}
catch {
    try { [Console]::CursorVisible = $true } catch {}
    Write-Host (
        "LINE dashboard error: " + $_.Exception.Message) -ForegroundColor Red
    if (-not [string]::IsNullOrWhiteSpace($_.ScriptStackTrace)) {
        Write-Host $_.ScriptStackTrace -ForegroundColor DarkGray
    }
    if (-not [Console]::IsInputRedirected) {
        Read-Host "Press Enter to close" | Out-Null
    }
}
finally {
    if ($serial -ne $null -and $serial.IsOpen) { $serial.Close() }
    if ($log -ne $null) { $log.Close() }
    try { [Console]::CursorVisible = $true } catch {}
}
