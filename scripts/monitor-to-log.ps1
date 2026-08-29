[CmdletBinding()]
param(
    [string]$Port = $env:ESPPORT,

    [ValidateRange(1200, 3000000)]
    [int]$Baud = 115200,

    # Zero means keep running until Ctrl+C. A positive value is useful for
    # smoke tests and automated evidence capture.
    [ValidateRange(0, 86400)]
    [int]$DurationSeconds = 0
)

$ErrorActionPreference = 'Stop'

$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$logDirectory = Join-Path $projectRoot 'logs'
New-Item -ItemType Directory -Path $logDirectory -Force | Out-Null

if ([string]::IsNullOrWhiteSpace($Port)) {
    $ports = @(Get-CimInstance Win32_SerialPort | Select-Object -ExpandProperty DeviceID)
    if ($ports.Count -ne 1) {
        $visiblePorts = if ($ports.Count -eq 0) { 'none' } else { $ports -join ', ' }
        throw "Expected exactly one serial port, found: $visiblePorts. Pass -Port explicitly."
    }
    $Port = $ports[0]
}

$timestamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$logPath = Join-Path $logDirectory "fridge-inside-board-$timestamp.log"
$utf8NoBom = New-Object System.Text.UTF8Encoding($false, $false)

function Protect-PersistentLogLine {
    param([AllowEmptyString()][string]$Line)

    $safe = $Line
    $safe = $safe.Replace($projectRoot, '[PROJECT]')
    $safe = $safe -replace '(?i)[A-Z]:\\Users\\[^\\\s]+', '[USER_PROFILE]'
    $safe = $safe -replace '(?i)USB\\VID_[0-9A-F]{4}&PID_[0-9A-F]{4}[^\s]*', '[USB_DEVICE_ID]'
    $safe = $safe -replace '(?i)\bCOM\d+\b', '[SERIAL_PORT]'
    $safe = $safe -replace '(?i)(?<![0-9A-F])(?:[0-9A-F]{2}[:-]){5}[0-9A-F]{2}(?![0-9A-F])', '[MAC_ADDRESS]'
    $safe = $safe -replace "\x1B\[[0-?]*[ -/]*[@-~]", ''
    return $safe
}

$writer = $null
$serial = $null
try {
    $writer = New-Object System.IO.StreamWriter($logPath, $false, $utf8NoBom)
    $writer.AutoFlush = $true
    $writer.WriteLine('# fridge-inside-board serial log')
    $writer.WriteLine("# started=$((Get-Date).ToString('o'))")
    $writer.WriteLine("# baud=$Baud")
    $writer.WriteLine('# port=[SERIAL_PORT]')

    $serial = New-Object System.IO.Ports.SerialPort(
        $Port,
        $Baud,
        [System.IO.Ports.Parity]::None,
        8,
        [System.IO.Ports.StopBits]::One
    )
    $serial.Encoding = $utf8NoBom
    $serial.NewLine = "`n"
    $serial.ReadTimeout = 500
    $serial.DtrEnable = $false
    $serial.RtsEnable = $false
    $serial.Open()

    Write-Host "Capturing $Port at $Baud baud. Press Ctrl+C to stop."
    Write-Host "Sanitized log: $logPath"

    $timer = [System.Diagnostics.Stopwatch]::StartNew()
    while ($DurationSeconds -eq 0 -or $timer.Elapsed.TotalSeconds -lt $DurationSeconds) {
        try {
            $line = $serial.ReadLine().TrimEnd("`r")
        }
        catch [System.TimeoutException] {
            continue
        }

        Write-Host $line
        $writer.WriteLine((Protect-PersistentLogLine -Line $line))
    }
}
finally {
    if ($serial -and $serial.IsOpen) {
        $serial.Close()
    }
    if ($serial) {
        $serial.Dispose()
    }
    if ($writer) {
        $writer.Dispose()
    }
}

Write-Host "Log saved: $logPath"
