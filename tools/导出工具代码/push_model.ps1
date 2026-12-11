# push_model.ps1 -- upload a .tflite model into the board's SD card at /zone2/model.tflite
#                   so the model sets (A vivid / B gray / site) can be swapped in the field
#                   WITHOUT recompiling or reflashing.
#
# Why ASCII only: PowerShell 5.1 reads .ps1 as ANSI unless the file has a UTF-8 BOM,
# so non-ASCII (e.g. Chinese) text breaks parsing after any re-save. Keep this file ASCII.
#
# Protocol v2 (firmware side, handleSdUpload -- see zone2_nav.ino section 8.1):
#   host sends  "w <nbytes>\n"
#   board sends "[w] READY <nbytes> block=<blk>"
#   then per block:
#       host sends <blk> raw bytes
#       board sends "[w] A <total_bytes_received>"   <- only then host sends the next block
#   when all bytes are in:
#       board sends "[w] OK size=<n> crc32=0x########"  (or "[w] FAIL <reason> got=x/n")
#   then send "reboot\n" to make it take effect
#
# Why ACK per block: the S3 native USB CDC receives into a FreeRTOS queue that is only 256
# entries by default and DROPS bytes when it is full. Streaming 2.9 MB blindly used to wedge
# the board (needed a power cycle). With one block in flight at a time it cannot overflow.
#
# This script verifies the size and echoes the board's crc32. For full crc32 reconciliation
# use the Python tool (zlib built in):
#     python tools\sd_bringup.py --step push:weights\zone2_A_vivid.tflite
#
# Usage:
#   powershell -ExecutionPolicy Bypass -File tools\push_model.ps1 -Path weights\zone2_A_vivid.tflite
#   powershell -ExecutionPolicy Bypass -File tools\push_model.ps1 -Path weights\zone2_A_vivid.tflite -Reboot
param(
    [Parameter(Mandatory = $true)][string]$Path,
    [string]$PortName = "COM4",
    [int]$Baud = 115200,
    [int]$Attempts = 2,
    [switch]$Reboot,
    [int]$BootWaitSecs = 40
)

$ErrorActionPreference = "Stop"
$bytes = [System.IO.File]::ReadAllBytes((Resolve-Path $Path))
if ($bytes.Length -lt 1024) { throw "file too small to be a tflite: $Path" }
if (($bytes[4] -ne 0x54) -or ($bytes[5] -ne 0x46) -or ($bytes[6] -ne 0x4C) -or ($bytes[7] -ne 0x33)) {
    throw "not a tflite (TFL3 magic missing at offset 4): $Path"
}
Write-Host "[push] file : $Path"
Write-Host "[push] size : $($bytes.Length) bytes"

$sp = New-Object System.IO.Ports.SerialPort $PortName, $Baud, None, 8, one
$sp.ReadTimeout = 500
$sp.WriteTimeout = 20000
$sp.Encoding = [System.Text.Encoding]::ASCII
$sp.DtrEnable = $false
$sp.Open()
Start-Sleep -Milliseconds 300
$sp.DiscardInBuffer()

# ---------------------------------------------------------------- wait for boot to finish
# Board is native USB CDC. Writing bytes while setup() is still running can wedge the RX,
# so: read only, and do not write a single byte until the firmware proves setup() is done.
$ready = $false
$sw = [Diagnostics.Stopwatch]::StartNew()
while ($sw.Elapsed.TotalSeconds -lt $BootWaitSecs) {
    try {
        $l = $sp.ReadLine()
        if ($null -ne $l -and $l -match 'yolo ready|\[idle\]|\[run\]') { $ready = $true; break }
    } catch { }
}
if (-not $ready) {
    $sp.Close()
    throw "board never reached yolo ready within $BootWaitSecs s (RX may be wedged; re-upload once)"
}
Write-Host "[push] board ready"

# ---------------------------------------------------------------- upload (protocol v2)
$ok = $false
for ($attempt = 1; $attempt -le $Attempts -and -not $ok; $attempt++) {
    if ($attempt -gt 1) {
        Write-Host "[push] retry $attempt/$Attempts ..."
        Start-Sleep -Milliseconds 800
        $sp.DiscardInBuffer()
    }
    try {
        $sp.Write("w $($bytes.Length)`n")

        # ---- wait READY, learn block size ----
        $blk = 4096
        $gotReady = $false
        $sw.Restart()
        while (-not $gotReady -and $sw.Elapsed.TotalSeconds -lt 25) {
            try { $l = $sp.ReadLine() } catch { $l = $null }
            if ($null -eq $l) { continue }
            $l = $l.Trim()
            if ($l -match '^\[w\] FAIL') { throw "board refused: $l" }
            if ($l -match '^\[w\] READY (\d+)(\s+block=(\d+))?') {
                if ([int]$matches[1] -ne $bytes.Length) {
                    throw "length mismatch: board $($matches[1]) vs file $($bytes.Length)"
                }
                if ($matches[3]) { $blk = [int]$matches[3] }
                $gotReady = $true
            }
        }
        if (-not $gotReady) { throw "no [w] READY (old firmware?)" }
        $nblk = [Math]::Ceiling($bytes.Length / $blk)
        Write-Host "[push] block=$blk blocks=$nblk"

        # ---- block by block, one ACK each ----
        $off = 0
        $lastPct = -1
        while ($off -lt $bytes.Length) {
            $n = [Math]::Min($blk, $bytes.Length - $off)
            $sp.Write($bytes, $off, $n)
            $off += $n
            $expect = $off
            $acked = $false
            $idle = 0
            while (-not $acked) {
                try { $l = $sp.ReadLine() } catch { $l = $null }
                if ($null -eq $l) {
                    $idle++
                    if ($idle -gt 60) { throw "no ACK for block ending at $expect (board stalled)" }
                    continue
                }
                $l = $l.Trim()
                if ($l -match '^\[w\] FAIL') { throw "board error: $l" }
                if ($l -match '^\[w\] A (\d+)$') {
                    if ([int]$matches[1] -ne $expect) {
                        throw "ACK mismatch: board $($matches[1]) expect $expect"
                    }
                    $acked = $true
                }
            }
            $pct = [int](100 * $expect / $bytes.Length)
            if ($pct -ge $lastPct + 10) { $lastPct = $pct; Write-Host "[push] $pct%" }
        }

        # ---- wait OK / FAIL ----
        $final = $null
        $sw.Restart()
        while ($null -eq $final -and $sw.Elapsed.TotalSeconds -lt 60) {
            try { $l = $sp.ReadLine() } catch { $l = $null }
            if ($null -eq $l) { continue }
            $l = $l.Trim()
            if ($l -match '^\[w\] FAIL') { throw "board error: $l" }
            if ($l -match '^\[w\] OK') { $final = $l }
        }
        if ($null -eq $final) { throw "no [w] OK after all bytes were sent" }
        Write-Host "[push] $final"
        if ($final -match 'size=(\d+)') {
            if ([int]$matches[1] -ne $bytes.Length) {
                throw "board wrote $($matches[1]) bytes, expected $($bytes.Length)"
            }
        }
        $ok = $true
    } catch {
        Write-Host "[push] attempt $attempt failed: $($_.Exception.Message)"
        if ($attempt -ge $Attempts) { $sp.Close(); throw }
    }
}

# ---------------------------------------------------------------- optional reboot
if ($Reboot) {
    Write-Host "[push] rebooting board ..."
    $sp.Write("reboot`n")
    Start-Sleep -Milliseconds 600
}
$sp.Close()
Write-Host "[push] done. Boot log should say: [model] source=SD ... crc32=0x..."
Write-Host "[push] full crc32 reconciliation: python tools\sd_bringup.py --step status"
