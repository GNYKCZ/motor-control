# Receive only. Compatible with Windows PowerShell 5.1; no Python dependency.
[CmdletBinding()]
param(
    [ValidatePattern('^COM[0-9]+$')][string]$Port = 'COM9',
    [ValidateRange(1,86400)][int]$Seconds = 120,
    [ValidateSet(115200,230400)][int]$Baud = 115200,
    [switch]$UntilAction,
    [ValidateNotNullOrEmpty()][string]$OutputRoot
)

$ErrorActionPreference = 'Stop'
$serial = $null
$stream = $null
$runDir = $null
$total = 0L
$reason = 'error'
$started = [DateTimeOffset]::Now.ToString('o')
$repo = Split-Path -Parent $PSScriptRoot
if (!$PSBoundParameters.ContainsKey('OutputRoot')) {
    # Windows PowerShell 5.1 initializes PSScriptRoot for the script body.
    $OutputRoot = Join-Path (Split-Path -Parent $repo) '实验数据'
}
$head = (& git -C $repo rev-parse HEAD 2>$null | Out-String).Trim()
$dirty = (& git -C $repo status --porcelain 2>$null | Out-String).Trim()

function Test-ResultCrc([string]$Line) {
    $payload = [Text.Encoding]::ASCII.GetBytes($Line.Substring(0, $Line.Length - 4))
    $crc = 0xffff
    foreach ($byte in $payload) {
        $crc = $crc -bxor ([int]$byte -shl 8)
        for ($i = 0; $i -lt 8; $i++) {
            $highBit = $crc -band 0x8000
            $crc = ($crc -shl 1) -band 0xffff
            if ($highBit) { $crc = $crc -bxor 0x1021 }
        }
    }
    return $crc -eq [Convert]::ToUInt32($Line.Substring($Line.Length - 4), 16)
}

try {
    # Do not enable DTR/RTS, transmit commands, discard input, or reset the MCU.
    $serial = [System.IO.Ports.SerialPort]::new(
        $Port, $Baud, [System.IO.Ports.Parity]::None, 8,
        [System.IO.Ports.StopBits]::One)
    $serial.Handshake = [System.IO.Ports.Handshake]::None
    $serial.DtrEnable = $false
    $serial.RtsEnable = $false
    $serial.ReadTimeout = 100
    $serial.ReadBufferSize = 65536
    try { $serial.Open() }
    catch { throw "Cannot open $Port. Close $Port in VOFA/other serial tools first. $($_.Exception.Message)" }

    $root = [IO.Path]::GetFullPath($OutputRoot)
    [IO.Directory]::CreateDirectory($root) | Out-Null
    $name = (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '_' + $Port + '_' + [guid]::NewGuid().ToString('N').Substring(0,8)
    $runDir = [IO.Directory]::CreateDirectory((Join-Path $root $name)).FullName
    $log = Join-Path $runDir 'serial.log'
    # Binary writes preserve every received byte, including CRLF, CRC and partial lines.
    $stream = [IO.File]::Open($log, [IO.FileMode]::CreateNew, [IO.FileAccess]::Write, [IO.FileShare]::Read)
    @{
        started = $started; port = $Port; baud = $Baud; framing = '8N1'
        requested_seconds = $Seconds; receive_only = $true; until_action = [bool]$UntilAction
        repository_head = $head; workspace_changes = $dirty
        firmware_identity = 'See received FW1/config frames; repository HEAD does not prove flashed firmware.'
    } | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $runDir 'session.json') -Encoding UTF8

    Write-Host "CAPTURE READY: $Port, $Baud 8N1"
    Write-Host "LOG=$log"
    Write-Host "Now reset/start the experiment manually. Recording for $Seconds seconds."
    if ($UntilAction) { Write-Host 'A complete Q20 or Q60 reversal action closes capture automatically.' }
    Write-Host 'Press Q to finish recording early. Ending capture does NOT stop the motor.'
    $buffer = [byte[]]::new(4096)
    $pending = ''
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $currentTraceAllowed = $true
    $bootSeen = $false
    $actionEnded = $false
    $expectedPoints = $null
    $receivedPoints = 0
    $reason = 'interrupted'
    while ($watch.Elapsed.TotalSeconds -lt $Seconds) {
        if (![Console]::IsInputRedirected -and [Console]::KeyAvailable) {
            if ([Console]::ReadKey($true).Key -eq [ConsoleKey]::Q) {
                $reason = 'user_q'
                break
            }
        }
        try { $count = $serial.Read($buffer, 0, $buffer.Length) }
        catch [TimeoutException] { continue }
        $stream.Write($buffer, 0, $count)
        $stream.Flush()
        $total += $count
        # Show only firmware identity and operation hints; keep ALL bytes in serial.log.
        $pending += [Text.Encoding]::ASCII.GetString($buffer, 0, $count)
        while (($newline = $pending.IndexOf("`n")) -ge 0) {
            $line = $pending.Substring(0, $newline).TrimEnd([char]13)
            $pending = $pending.Substring($newline + 1)
            if ($line.StartsWith('FW1,') -or $line.StartsWith('P1F1,')) {
                Write-Host $line
            }
            if ($UntilAction) {
                if ($line -cmatch '^FW1,\d{2}-\d{2}-\d{2}(?:-\d+)?,([A-Z0-9_]+)$') {
                    $bootSeen = $true
                    $currentTraceAllowed = $Matches[1] -cmatch '^DQ_REF_(?:Q20(?:_KP1|_KI(?:250|300))?_10NF|Q60_REV(?:_KI500)?)_ADC250$'
                    $actionEnded = $false
                    $expectedPoints = $null
                    $receivedPoints = 0
                } elseif ($currentTraceAllowed) {
                    if ($line -cin @('P1F1,ACTION_DONE', 'P1F1,ACTION_FAILED')) {
                        $actionEnded = $true
                    } elseif ($line -cmatch '^P1D0,(?:(?:00040008|00040009|0004000B|0004000D),00000014|0004000[EF],0000003C),([0-9A-F]{8}),(?:[0-9A-F]{8},){10}0000000[456],[0-9A-F]{4}$') {
                        $countFromHeader = [Convert]::ToUInt32($Matches[1], 16)
                        $expectedPoints = $null
                        if ($countFromHeader -le 256 -and (Test-ResultCrc $line)) {
                            $expectedPoints = $countFromHeader
                        }
                        $receivedPoints = 0
                    } elseif ($line.StartsWith('P1D1,') -and $null -ne $expectedPoints) {
                        if ($line -cmatch '^P1D1,([0-9A-F]{8}),(?:[0-9A-F]{8},){21}[0-9A-F]{4}$' -and
                            [Convert]::ToUInt32($Matches[1], 16) -eq $receivedPoints) {
                            $receivedPoints++
                        } else {
                            $expectedPoints = $null
                        }
                    }
                }
            }
        }
        if ($actionEnded -and $null -ne $expectedPoints -and $receivedPoints -eq $expectedPoints) {
            if (!$bootSeen) { Write-Host 'Current action collected. FW1 banner was missing.' }
            $reason = 'action_captured'
            break
        }
        # Bound only the display buffer if a device sends a very long unterminated line.
        if ($pending.Length -gt 8192) { $pending = $pending.Substring($pending.Length - 8192) }
    }
    if ($reason -eq 'interrupted') { $reason = 'duration_elapsed' }
}
catch {
    $reason = 'error'
    throw
}
finally {
    # Ctrl+C also runs finally in PowerShell; files already written remain available.
    if ($null -ne $stream) { $stream.Dispose() }
    if ($null -ne $serial) { $serial.Dispose() }
    if ($null -ne $runDir) {
        @{
            ended = [DateTimeOffset]::Now.ToString('o'); bytes = $total
            capture_end = $reason
            experiment_result = 'Not evaluated. Check ACTION_DONE/FAILED, CRC and sample sequence.'
        } | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $runDir 'capture-status.json') -Encoding UTF8
        Write-Host "SAVED: $total bytes in $runDir"
    }
}
