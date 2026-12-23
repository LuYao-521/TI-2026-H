param(
    [string]$ComPort = "",
    [int]$BaudRate = 115200,
    [string]$LogDirectory = ""
)

$ErrorActionPreference = "Stop"
$culture = [Globalization.CultureInfo]::InvariantCulture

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
    "Stage", "Target X", "Actual X", "Error",
    "X velocity", "Pipe target", "Elapsed", "Result"
)
$units = @(
    "code", "unit", "unit", "unit",
    "unit/s", "deg", "s", "code"
)
$values = New-Object 'double[]' 8
$minimum = New-Object 'double[]' 8
$maximum = New-Object 'double[]' 8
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

function Reset-Statistics {
    for ($i = 0; $i -lt 8; $i++) {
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

function Get-StageName {
    param([double]$Code)
    switch ([int][Math]::Round($Code)) {
        0 { return "IDLE" }
        1 { return "TO +5CM" }
        2 { return "TO -5CM" }
        3 { return "SETTLING -5CM" }
        4 { return "COMPLETE" }
        5 { return "VISION FAULT" }
        default { return "UNKNOWN" }
    }
}

function Get-ResultName {
    param([double]$Code)
    switch ([int][Math]::Round($Code)) {
        0 { return "RUNNING" }
        1 { return "PASS <=5S" }
        2 { return "TIMEOUT" }
        3 { return "VISION FAULT" }
        default { return "UNKNOWN" }
    }
}

function Write-DashboardLine {
    param([int]$Row, [string]$Text)
    $width = [Math]::Max(1, [Console]::WindowWidth - 1)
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
    $stage = [Math]::Round($Decoded[0])
    $result = [Math]::Round($Decoded[7])
    return [Math]::Abs($Decoded[0] - $stage) -le 0.01 -and
        $stage -ge 0.0 -and $stage -le 5.0 -and
        [Math]::Abs($Decoded[1]) -le 1000.0 -and
        [Math]::Abs($Decoded[2]) -le 32768.0 -and
        [Math]::Abs($Decoded[3]) -le 33768.0 -and
        [Math]::Abs($Decoded[4]) -le 100000.0 -and
        [Math]::Abs($Decoded[5]) -le 5.1 -and
        $Decoded[6] -ge 0.0 -and $Decoded[6] -le 65.6 -and
        [Math]::Abs($Decoded[7] - $result) -le 0.01 -and
        $result -ge 0.0 -and $result -le 3.0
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
    "ball_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv")
$log = New-Object System.IO.StreamWriter(
    $logPath, $false, [System.Text.UTF8Encoding]::new($false))
$log.AutoFlush = $true
$log.WriteLine(
    "timestamp,sequence,stage_code,target_x,actual_x,error," +
    "velocity_unit_s,pipe_target_deg,elapsed_s,result_code")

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
        $Host.UI.RawUI.WindowTitle = "CAR26 Ball Q3 Dashboard"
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
            $received = $serial.Read(
                $readBuffer, 0, $wanted)
            for ($i = 0; $i -lt $received; $i++) {
                $byteBuffer.Add($readBuffer[$i])
            }

            while ($byteBuffer.Count -ge 4) {
                if ($frameSynchronized) {
                    if ($byteBuffer.Count -lt 36) {
                        break
                    }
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
            Write-DashboardLine 0 "CAR26 H-Q3 BALL CONTROL DASHBOARD"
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
                    "Status: waiting; select BALL Q3 on the car")
            }
            else {
                $age = ($now - $lastFrame).TotalMilliseconds
                Write-DashboardLine 4 (
                    "Status: " + (Get-StageName $values[0]) +
                    "  Result: " + (Get-ResultName $values[7]) +
                    "  Frame age: " + (Format-Number $age "0") + " ms")
            }

            for ($i = 0; $i -lt 8; $i++) {
                $valueText = Format-Number $values[$i]
                $minText = if (
                    [double]::IsPositiveInfinity($minimum[$i])) {
                    "---"
                }
                else {
                    Format-Number $minimum[$i]
                }
                $maxText = if (
                    [double]::IsNegativeInfinity($maximum[$i])) {
                    "---"
                }
                else {
                    Format-Number $maximum[$i]
                }
                $line = $names[$i].PadRight(14) +
                    $valueText.PadLeft(11) + " " +
                    $units[$i].PadRight(6) +
                    "  min " + $minText.PadLeft(11) +
                    "  max " + $maxText.PadLeft(11)
                Write-DashboardLine (6 + $i) $line
            }
            Write-DashboardLine 14 ""
            Write-DashboardLine 15 (
                "Start/stop from car OLED. Q=quit  C=reset statistics")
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
        "Ball dashboard error: " + $_.Exception.Message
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
