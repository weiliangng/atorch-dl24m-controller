#requires -version 5
<#
.SYNOPSIS
    SCV2 cap-voltage monitored ATORCH DL24M load controller.

.DESCRIPTION
    Phase 'uart'   : COM8 only  - sends `telemetry on`, decodes cap voltage (T1/T2
                     field 11, vc_mV) continuously.
    Phase 'atorch' : DL24M only - launches dl24m_cli.py (BLE), waits for startup,
                     places the setpoint, then holds with periodic status polls.
    Phase 'both'   : uart + atorch + hysteresis guard:
                     load ON  when capV >= -OnV threshold (default 16 V)
                     load OFF when capV <= -OffV threshold (default 8 V)

    Fail-safes:
      - telemetry stale > -StaleSeconds   -> load OFF, abort
      - atorch process dies               -> abort (loud warning; state unknown)
      - on exit: verify conduction via `status` (I<0.25 A) before pressing OK,
        so the toggle is never applied blindly.

.NOTES
    - Do NOT run the dashboard at the same time (COM8 conflict + single BLE link).
    - `set` includes a ~3 s verification blip (load ON) before the guard is armed.
    - After `set`, the load is always OFF until capV crosses the ON threshold.

.EXAMPLE
    powershell -NoProfile -ExecutionPolicy Bypass -File .\cap_load_guard.ps1 -Phase uart -Duration 15
    powershell -NoProfile -ExecutionPolicy Bypass -File .\cap_load_guard.ps1 -Phase atorch -Duration 30
    powershell -NoProfile -ExecutionPolicy Bypass -File .\cap_load_guard.ps1 -Phase both -Duration 90
#>
param(
    [ValidateSet('uart','atorch','both')][string]$Phase = 'both',
    [string]$Com = 'COM8',
    [int]$Baud = 115200,
    [double]$OnV = 16.0,
    [double]$OffV = 8.0,
    [double]$SetW = 300.0,
    [string]$Python = 'python',
    [string]$AtorchDir = $PSScriptRoot,
    [int]$Duration = 0,                  # 0 = run until Ctrl+C
    [double]$StaleSeconds = 2.0,
    [double]$ConfirmSeconds = 6.0,       # max wait for on/off echo confirmation
    [int]$ConfirmSamples = 3,            # consecutive samples beyond threshold
    [double]$MinToggleSeconds = 1.0      # anti-chatter
)

$ErrorActionPreference = 'Stop'

function Log([string]$msg) { Write-Host ("[{0:HH:mm:ss.fff}] {1}" -f (Get-Date), $msg) }

# ---------------- atorch child process helpers ----------------

function New-AtorchReader($reader, $list) {
    $ps = [powershell]::Create()
    $ps.Runspace = [runspacefactory]::CreateRunspace()
    $ps.Runspace.Open()
    [void]$ps.AddScript({
        param($rdr, $lst)
        try { while ($null -ne ($line = $rdr.ReadLine())) { [void]$lst.Add($line) } } catch {}
    }).AddArgument($reader).AddArgument($list)
    return @($ps, $ps.BeginInvoke())
}

function Start-AtorchProcess {
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $Python
    $psi.Arguments = '-u dl24m_cli.py'
    $psi.WorkingDirectory = $AtorchDir
    $psi.UseShellExecute = $false
    $psi.CreateNoWindow = $true
    $psi.RedirectStandardInput = $true
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $proc = [System.Diagnostics.Process]::Start($psi)
    $proc.StandardInput.AutoFlush = $true
    $proc.StandardInput.NewLine = "`n"

    $out = [System.Collections.ArrayList]::Synchronized((New-Object System.Collections.ArrayList))
    $err = [System.Collections.ArrayList]::Synchronized((New-Object System.Collections.ArrayList))
    $j1 = New-AtorchReader $proc.StandardOutput $out
    $j2 = New-AtorchReader $proc.StandardError $err
    return @{ proc = $proc; out = $out; err = $err; jobs = @($j1, $j2) }
}

function Drain-AtorchLines($at, [bool]$echo) {
    $lines = New-Object System.Collections.Generic.List[string]
    while ($at.out.Count -gt 0) {
        $l = ([string]$at.out[0]) -replace '^dl24m> ?', ''
        $at.out.RemoveAt(0)
        if ($echo) { Log ("atorch| " + $l) }
        [void]$lines.Add($l)
    }
    while ($at.err.Count -gt 0) {
        $l = [string]$at.err[0]
        $at.err.RemoveAt(0)
        if ($echo) { Log ("atorch! " + $l) }
        [void]$lines.Add($l)
    }
    return $lines
}

function Send-AtorchCommand($at, [string]$cmd) {
    if ($at.proc.HasExited) { throw 'atorch process has exited' }
    $at.proc.StandardInput.WriteLine($cmd)
}

function Wait-AtorchLine($at, [string[]]$patterns, [double]$timeoutSec) {
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while ($sw.Elapsed.TotalSeconds -lt $timeoutSec) {
        if ($at.proc.HasExited) {
            $errTail = @()
            while ($at.err.Count -gt 0) { $errTail += [string]$at.err[0]; $at.err.RemoveAt(0) }
            throw ("atorch exited (code {0}) waiting for '{1}'; stderr: {2}" -f $at.proc.ExitCode, ($patterns -join '|'), ($errTail -join ' / '))
        }
        foreach ($line in (Drain-AtorchLines $at $true)) {
            foreach ($pat in $patterns) { if ($line -match $pat) { return $line } }
        }
        Start-Sleep -Milliseconds 100
    }
    throw ("timeout ({0}s) waiting for atorch line: {1}" -f $timeoutSec, ($patterns -join '|'))
}

function Get-AtorchStatus($at) {
    if ($at.proc.HasExited) { return $null }
    Drain-AtorchLines $at $false | Out-Null
    try { Send-AtorchCommand $at 'status' } catch { return $null }
    $deadline = (Get-Date).AddSeconds(6)
    while ((Get-Date) -lt $deadline -and -not $at.proc.HasExited) {
        foreach ($line in (Drain-AtorchLines $at $false)) {
            if ($line -match '^state=(\S+) setpoint=([\d.]+)W V=([\d.eE+-]+) I=([\d.eE+-]+) P=([\d.eE+-]+)W') {
                $ic = [System.Globalization.CultureInfo]::InvariantCulture
                return @{
                    state    = $Matches[1]
                    setpoint = [double]::Parse($Matches[2], $ic)
                    v        = [double]::Parse($Matches[3], $ic)
                    i        = [double]::Parse($Matches[4], $ic)
                    p        = [double]::Parse($Matches[5], $ic)
                }
            }
        }
        Start-Sleep -Milliseconds 100
    }
    return $null
}

function Force-AtorchOff($at) {
    # Ground truth: OK toggles actual conduction, so only press OK while
    # the status poll shows real current draw (I >= 0.25 A).
    for ($i = 1; $i -le 3; $i++) {
        $st = Get-AtorchStatus $at
        if (-not $st) { return $false }
        if ($st.i -lt 0.25) { Log ("stop: load OFF verified (I={0} A)" -f $st.i); return $true }
        Log ("stop: load conducting I={0} A -> sending off (attempt {1})" -f $st.i, $i)
        try { Send-AtorchCommand $at 'off' } catch { return $false }
        Start-Sleep -Seconds 2
    }
    $st = Get-AtorchStatus $at
    return ($st -and $st.i -lt 0.25)
}

function Stop-AtorchProcess($at) {
    Log 'atorch: shutting down'
    try {
        if (-not $at.proc.HasExited) {
            if (-not (Force-AtorchOff $at)) {
                Log 'WARNING: could not verify DL24M load OFF - CHECK THE DEVICE!'
            }
            try { Send-AtorchCommand $at 'quit' } catch {}
            if (-not $at.proc.WaitForExit(10000)) {
                Log 'atorch: kill'
                try { $at.proc.Kill() } catch {}
            }
        } else {
            Log ("atorch: process already exited (code {0}) - DL24M load state UNKNOWN, verify manually!" -f $at.proc.ExitCode)
        }
    } catch { Log ("atorch shutdown: " + $_.Exception.Message) }
    foreach ($job in $at.jobs) {
        try { $job[0].Stop() } catch {}
        try { $job[0].Dispose() } catch {}
    }
    try { $at.proc.Dispose() } catch {}
}

# ---------------- scv2 serial helpers ----------------

function Send-Cli($sp, [string]$cmd) { $sp.Write($cmd + "`r`n") }

function Handle-Teline([string]$line) {
    if ($line.Length -lt 12) { return }
    if ($line[0] -ne 'T') { return }
    $p = $line.Split(',')
    if ($p.Count -lt 12) { return }
    if ($p[0] -ne 'T1' -and $p[0] -ne 'T2') { return }
    $mv = 0.0
    if (-not [double]::TryParse($p[11], [System.Globalization.NumberStyles]::Float, [System.Globalization.CultureInfo]::InvariantCulture, [ref]$mv)) { return }
    $script:capV = $mv / 1000.0
    $script:gotT1 = $true
    $script:lastT1 = Get-Date
    $script:bucketCount++
    if ($script:minV -ne $script:minV -or $script:capV -lt $script:minV) { $script:minV = $script:capV }
    if ($script:maxV -ne $script:maxV -or $script:capV -gt $script:maxV) { $script:maxV = $script:capV }
    if ($Phase -eq 'both') {
        if ($script:capV -ge $OnV) { $script:above++; $script:below = 0 }
        elseif ($script:capV -le $OffV) { $script:below++; $script:above = 0 }
        else { $script:above = 0; $script:below = 0 }
    }
}

# ---------------- main ----------------

Log ("phase={0} com={1} baud={2} onV={3} offV={4} setW={5} duration={6}s" -f $Phase, $Com, $Baud, $OnV, $OffV, $SetW, $Duration)

$at = $null
$sp = $null
$confState = 'UNKNOWN'
$capV = [double]::NaN
$minV = [double]::NaN
$maxV = [double]::NaN
$gotT1 = $false
$lastT1 = [DateTime]::MinValue
$above = 0
$below = 0
$awaiting = $null
$awaitStart = [DateTime]::MinValue
$lastToggleSec = -999.0
$lastCmdAt = [DateTime]::MinValue
$mismatchCount = 0
$retries = 0
$statusAt = [DateTime]::MinValue
$toggles = 0
$rate = 0.0
$bucketStart = 0.0
$bucketCount = 0
$lastPrint = [DateTime]::MinValue
$warnAt = [DateTime]::MinValue

try {
    if ($Phase -ne 'uart') {
        Log "atorch: launching dl24m_cli.py (BLE) from $AtorchDir"
        $at = Start-AtorchProcess
        Log 'atorch: startup sweep/identify in progress (up to ~3 min)...'
        Wait-AtorchLine $at @('^commands:') 180 | Out-Null
        Log ("atorch: ready -> placing {0} W setpoint (brief verification blip: load ON ~3 s)" -f $SetW)
        Send-AtorchCommand $at ("set {0}" -f $SetW)
        Wait-AtorchLine $at @('^setpoint .+W, load OFF$') 150 | Out-Null
        $confState = 'OFF'
        $statusAt = Get-Date   # first poll 5 s out; the verify blip just ended
        Log 'atorch: setpoint placed, load OFF'
    }

    if ($Phase -ne 'atorch') {
        Log ("scv2: opening {0} @ {1} baud" -f $Com, $Baud)
        $sp = New-Object System.IO.Ports.SerialPort
        $sp.PortName = $Com
        $sp.BaudRate = $Baud
        $sp.Parity = [System.IO.Ports.Parity]::None
        $sp.DataBits = 8
        $sp.StopBits = [System.IO.Ports.StopBits]::One
        $sp.ReadTimeout = 50
        $sp.WriteTimeout = 1000
        $sp.DtrEnable = $true
        $sp.RtsEnable = $true
        $sp.Open()
        $sp.DiscardInBuffer()
        Send-Cli $sp 'telemetry off'
        Start-Sleep -Milliseconds 300
        $sp.DiscardInBuffer()
        Send-Cli $sp 'telemetry on'
        Log 'scv2: telemetry on - decoding cap voltage (vc_mV, field 11)'
    }

    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $buf = New-Object System.Text.StringBuilder

    while ($true) {
        if ($Duration -gt 0 -and $sw.Elapsed.TotalSeconds -ge $Duration) { Log 'duration reached - exiting'; break }
        if ($at -and $at.proc.HasExited) { throw "atorch process exited unexpectedly (code $($at.proc.ExitCode))" }

        # --- serial ingest ---
        if ($sp) {
            try { $chunk = $sp.ReadExisting() } catch { throw ("serial read failed: " + $_.Exception.Message) }
            if ($chunk -and $chunk.Length -gt 0) {
                [void]$buf.Append($chunk)
                $s = $buf.ToString()
                $nl = $s.LastIndexOf("`n")
                if ($nl -ge 0) {
                    $complete = $s.Substring(0, $nl)
                    [void]$buf.Remove(0, $nl + 1)
                    foreach ($line in ($complete -split "`n")) { Handle-Teline $line }
                }
            }
        }

        # --- atorch ingest + state sync ---
        if ($at) {
            foreach ($line in (Drain-AtorchLines $at $true)) {
                if ($line -match '^load ON$') { $confState = 'ON' }
                elseif ($line -match '^load OFF$') { $confState = 'OFF' }
                elseif ($line -match '^setpoint .+W, load OFF$') { $confState = 'OFF' }
                elseif ($line -match '^state=(\S+) setpoint=([\d.]+)W V=([\d.eE+-]+) I=([\d.eE+-]+) P=([\d.eE+-]+)W') {
                    $ic = [System.Globalization.CultureInfo]::InvariantCulture
                    $actualI = [double]::Parse($Matches[4], $ic)
                    $actual = if ($actualI -ge 0.25) { 'ON' } else { 'OFF' }
                    if ($actual -eq $confState) {
                        $mismatchCount = 0
                    } elseif (((Get-Date) - $lastCmdAt).TotalSeconds -lt 7) {
                        # stale BLE telemetry right after a command - ignore
                        Log ("info: I={0} A during command transient - not resyncing (believed {1})" -f $Matches[4], $confState)
                    } else {
                        $mismatchCount++
                        if ($mismatchCount -ge 2) {
                            Log ("WARNING: status disagrees twice (I={0} A) -> resyncing believed state to {1}" -f $Matches[4], $actual)
                            $confState = $actual
                            $mismatchCount = 0
                        } else {
                            Log ("WARNING: commanded {0} but DL24M draws I={1} A (confirming on next poll)" -f $confState, $Matches[4])
                        }
                    }
                }
            }
        }

        # --- pending command confirmation ---
        if ($awaiting) {
            if ($confState -eq $awaiting) { $awaiting = $null }
            elseif (((Get-Date) - $awaitStart).TotalSeconds -gt $ConfirmSeconds) {
                # echo missed: confirm against ground truth (actual draw) before retrying,
                # because OK is a toggle - a blind resend could invert the load state
                $s1 = Get-AtorchStatus $at
                if (-not $s1) { throw ("load command '{0}' unconfirmed and status unavailable" -f $awaiting) }
                Start-Sleep -Seconds 2
                $s2 = Get-AtorchStatus $at
                $a1 = if ($s1.i -ge 0.25) { 'ON' } else { 'OFF' }
                $a2 = if ($s2) { if ($s2.i -ge 0.25) { 'ON' } else { 'OFF' } } else { 'UNKNOWN' }
                if ($a1 -eq $awaiting -and $a2 -eq $awaiting) {
                    Log ("control: echo missed but status confirms load {0} (I={1} A) - continuing" -f $a2, $s2.i)
                    $confState = $a2
                    $awaiting = $null
                } elseif ($a1 -eq $a2 -and $retries -lt 2) {
                    $retries++
                    Log ("control: command '{0}' lost (actual {1}) - resending" -f $awaiting, $a1)
                    Send-AtorchCommand $at ($(if ($a1 -eq 'OFF') { 'on' } else { 'off' }))
                    $lastCmdAt = Get-Date
                    $awaitStart = Get-Date
                } else {
                    throw ("load command '{0}' not confirmed (actual={1}/{2})" -f $awaiting, $a1, $a2)
                }
            }
        }

        # --- hysteresis control ---
        if ($Phase -eq 'both' -and $gotT1 -and -not $awaiting -and $confState -ne 'UNKNOWN') {
            $el = $sw.Elapsed.TotalSeconds
            if ($confState -eq 'OFF' -and $above -ge $ConfirmSamples -and ($el - $lastToggleSec) -ge $MinToggleSeconds) {
                Log ("control: capV={0:F3} V >= {1} V -> load ON" -f $capV, $OnV)
                Send-AtorchCommand $at 'on'
                $awaiting = 'ON'; $awaitStart = Get-Date; $lastToggleSec = $el
                $above = 0; $below = 0; $toggles++
                $lastCmdAt = Get-Date; $retries = 0; $mismatchCount = 0
            } elseif ($confState -eq 'ON' -and $below -ge $ConfirmSamples -and ($el - $lastToggleSec) -ge $MinToggleSeconds) {
                Log ("control: capV={0:F3} V <= {1} V -> load OFF" -f $capV, $OffV)
                Send-AtorchCommand $at 'off'
                $awaiting = 'OFF'; $awaitStart = Get-Date; $lastToggleSec = $el
                $above = 0; $below = 0; $toggles++
                $lastCmdAt = Get-Date; $retries = 0; $mismatchCount = 0
            }
        }

        # --- telemetry watchdog ---
        if ($gotT1) {
            $age = ((Get-Date) - $lastT1).TotalSeconds
            if ($age -gt $StaleSeconds) { throw ("telemetry stale {0:F1}s (last capV={1:F3} V) - failing safe" -f $age, $capV) }
        } elseif ($sp -and $sw.Elapsed.TotalSeconds -gt 10 -and ((Get-Date) - $warnAt).TotalSeconds -gt 5) {
            Log 'WARNING: no T1/T2 records received yet (telemetry on was sent >10 s ago)'
            $warnAt = Get-Date
        }

        # --- periodic status poll ---
        if ($at -and $Phase -ne 'uart' -and ((Get-Date) - $statusAt).TotalSeconds -ge 5) {
            Send-AtorchCommand $at 'status'
            $statusAt = Get-Date
        }

        # --- rate bucket ---
        $el2 = $sw.Elapsed.TotalSeconds
        if ($el2 - $bucketStart -ge 1.0) {
            $rate = $bucketCount / ($el2 - $bucketStart)
            $bucketStart = $el2
            $bucketCount = 0
        }

        # --- status print ---
        $doPrint = $false
        if ($Phase -eq 'uart' -and $gotT1 -and ((Get-Date) - $lastPrint).TotalMilliseconds -ge 200) { $doPrint = $true }
        elseif ($Phase -eq 'both' -and ((Get-Date) - $lastPrint).TotalMilliseconds -ge 1000) { $doPrint = $true }
        if ($doPrint) {
            $lastPrint = Get-Date
            if ($Phase -eq 'uart') {
                Log ("capV={0:F3} V  rate={1:F0} Hz" -f $capV, $rate)
            } else {
                Log ("capV={0:F3} V  load={1}  rate={2:F0} Hz  setpoint={3} W" -f $capV, $confState, $rate, $SetW)
            }
        }

        Start-Sleep -Milliseconds 10
    }
} catch {
    Log ("ABORT: " + $_.Exception.Message)
} finally {
    Log 'cleanup...'
    if ($sp) {
        try { Send-Cli $sp 'telemetry off' } catch {}
        try { $sp.Close() } catch {}
        Log 'scv2: telemetry off, port closed'
    }
    if ($at) { Stop-AtorchProcess $at }
    if ($gotT1) { Log ("summary: capV min={0:F3} V max={1:F3} V toggles={2}" -f $minV, $maxV, $toggles) }
}
