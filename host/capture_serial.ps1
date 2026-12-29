<#
.SYNOPSIS
    Talk to the hess-ems benchmark firmware over the ST-LINK virtual COM port.

.DESCRIPTION
    -Command b|i|c   Send that command byte, read lines until "END", write them to -OutFile
                     (UTF-8, LF line endings, CR stripped). Exit code 1 on timeout.
    -Command clock   Measure the real core clock. Send 'c', note when the "cyccnt=" line
                     arrives, wait -Seconds by the PC clock, send 'c' again, and compute
                     MHz = delta cyccnt / delta t from the two arrival times. One result
                     line goes to -OutFile.

    DWT->CYCCNT is 32 bits wide and wraps every 25.3 s at 170 MHz, so -Seconds is limited
    to 24 (the default, 20, leaves margin). Nothing else may hold the port while this runs.

.EXAMPLE
    pwsh -File host/capture_serial.ps1 -Command b -OutFile results/phase3/bench_v1.txt
    pwsh -File host/capture_serial.ps1 -Command clock -Seconds 20 -OutFile results/phase3/clock.txt -Append
#>
param(
    [string]$Port = 'COM3',
    [int]$Baud = 921600,
    [Parameter(Mandatory = $true)][ValidateSet('b', 'i', 'c', 'clock')][string]$Command,
    [Parameter(Mandatory = $true)][string]$OutFile,
    [int]$TimeoutSec = 120,
    [ValidateRange(1, 24)][int]$Seconds = 20,
    [switch]$Append
)

$ErrorActionPreference = 'Stop'
$freq = [double][System.Diagnostics.Stopwatch]::Frequency
$utf8 = New-Object System.Text.UTF8Encoding($false)
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$OutFile = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutFile)

# Read bytes until a line "END" arrives or the deadline passes. Each line gets the
# Stopwatch timestamp taken when its terminating LF arrived.
function Read-Response([System.IO.Ports.SerialPort]$p, [double]$timeoutSec) {
    $lines = New-Object 'System.Collections.Generic.List[string]'
    $stamps = New-Object 'System.Collections.Generic.List[long]'
    $sb = New-Object System.Text.StringBuilder
    $deadline = [System.Diagnostics.Stopwatch]::GetTimestamp() + [long]($timeoutSec * $freq)
    while ([System.Diagnostics.Stopwatch]::GetTimestamp() -lt $deadline) {
        try {
            $b = $p.ReadByte()
        } catch {
            $ex = $_.Exception
            if ($ex -is [System.TimeoutException] -or $ex.InnerException -is [System.TimeoutException]) {
                continue
            }
            throw
        }
        if ($b -eq 10) {
            $stamp = [System.Diagnostics.Stopwatch]::GetTimestamp()
            $line = $sb.ToString().TrimEnd("`r")
            [void]$sb.Clear()
            $lines.Add($line)
            $stamps.Add($stamp)
            if ($line -eq 'END') {
                return [pscustomobject]@{ Ok = $true; Lines = $lines; Stamps = $stamps }
            }
        } else {
            [void]$sb.Append([char]$b)
        }
    }
    return [pscustomobject]@{ Ok = $false; Lines = $lines; Stamps = $stamps }
}

function Send-Command([System.IO.Ports.SerialPort]$p, [string]$c) {
    $p.DiscardInBuffer()
    $p.Write([byte[]]@([byte][char]$c), 0, 1)
}

function Write-Out([string]$text) {
    $dir = Split-Path -Parent $OutFile
    if ($dir -and -not (Test-Path -LiteralPath $dir)) {
        [void](New-Item -ItemType Directory -Force -Path $dir)
    }
    if ($Append) {
        [System.IO.File]::AppendAllText($OutFile, $text, $utf8)
    } else {
        [System.IO.File]::WriteAllText($OutFile, $text, $utf8)
    }
}

# One 'c' round trip: the counter value and the Stopwatch time its line arrived.
function Get-Cyccnt([System.IO.Ports.SerialPort]$p) {
    Send-Command $p 'c'
    $r = Read-Response $p 10
    if (-not $r.Ok) { throw 'no END after the c command' }
    for ($k = 0; $k -lt $r.Lines.Count; $k++) {
        if ($r.Lines[$k] -match '^cyccnt=(\d+)$') {
            return [pscustomobject]@{ Count = [int64]$Matches[1]; Stamp = $r.Stamps[$k] }
        }
    }
    throw 'no cyccnt= line in the response'
}

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, ([System.IO.Ports.Parity]::None), 8, ([System.IO.Ports.StopBits]::One)
$sp.ReadTimeout = 100
$sp.WriteTimeout = 2000
$exit = 0
try {
    $sp.Open()
    if ($Command -eq 'clock') {
        $a = Get-Cyccnt $sp
        while ((([System.Diagnostics.Stopwatch]::GetTimestamp() - $a.Stamp) / $freq) -lt $Seconds) {
            Start-Sleep -Milliseconds 20
        }
        $b = Get-Cyccnt $sp
        $dt = ($b.Stamp - $a.Stamp) / $freq
        $delta = (($b.Count - $a.Count) + 4294967296L) % 4294967296L
        $mhz = $delta / $dt / 1e6
        $line = 'utc={0} port={1} start={2} end={3} delta={4} dt_s={5} MHz={6}' -f `
            [DateTime]::UtcNow.ToString('yyyy-MM-ddTHH:mm:ssZ', $inv), $Port, $a.Count, $b.Count, $delta,
            $dt.ToString('F6', $inv), $mhz.ToString('F4', $inv)
        Write-Out ($line + "`n")
        Write-Host $line
    } else {
        Send-Command $sp $Command
        $r = Read-Response $sp $TimeoutSec
        if (-not $r.Ok) {
            [Console]::Error.WriteLine("capture_serial: no END within $TimeoutSec s; got $($r.Lines.Count) lines:")
            foreach ($l in $r.Lines) { [Console]::Error.WriteLine($l) }
            $exit = 1
        } else {
            Write-Out (($r.Lines -join "`n") + "`n")
            Write-Host "capture_serial: $($r.Lines.Count) lines -> $OutFile"
        }
    }
} catch {
    [Console]::Error.WriteLine("capture_serial: $($_.Exception.Message)")
    $exit = 1
} finally {
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
}
exit $exit
