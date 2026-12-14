<#
Writes only the changed 1 MiB blocks (from prepare_image.sh diff) to the physical SD card.
Run in an ADMINISTRATOR PowerShell, with no backup/imaging program using the card.

  .\write_patch.ps1 -Check            # read-only: confirm the card still equals the backup at every patched block
  .\write_patch.ps1 -Apply            # Check, then write, then read back and verify every block

Safety: refuses to write if the disk is not ~59.5 GB SD, or if ANY target block on the card differs
from the backup (the card changed since the backup -> the patch would be wrong).
#>
param(
    [switch]$Check,
    [switch]$Apply,
    [int]$DiskNumber = 1,
    [string]$PatchDir = "$env:USERPROFILE\duckie_sd_patch",
    [int64]$ExpectedSize = 63864569856,
    [string]$TargetFile = ''   # testing only: patch this image file instead of the physical disk
)
$ErrorActionPreference = 'Stop'
if (-not ($Check -or $Apply)) { throw 'Give -Check or -Apply' }

Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
public static class RawDisk2 {
    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    public static extern SafeFileHandle CreateFile(string name, uint access, uint share,
        IntPtr sec, uint disposition, uint flags, IntPtr template);
}
'@

if ($TargetFile) {
    $target = (Resolve-Path $TargetFile).Path
    "TEST MODE: target file $target"
} else {
    $target = "\\.\PhysicalDrive$DiskNumber"
    $disk = Get-Disk -Number $DiskNumber
    "Disk $DiskNumber : $($disk.FriendlyName) bus=$($disk.BusType) size=$($disk.Size)"
    if ($disk.Size -ne $ExpectedSize) { throw "Disk size $($disk.Size) != expected $ExpectedSize. Wrong disk? Aborting." }
    if ($disk.BusType -notin @('SD', 'USB', 'MMC')) { throw "Disk $DiskNumber is $($disk.BusType), not a removable card. Aborting." }
}

$index = Import-Csv (Join-Path $PatchDir 'index.csv')
$blocks = [IO.File]::OpenRead((Join-Path $PatchDir 'blocks.bin'))
"Patch: $($index.Count) blocks, $([math]::Round($blocks.Length/1MB)) MiB"

$access = if ($Apply) { [uint32]3221225472 } else { [uint32]2147483648 }   # R|W or R
# share R|W, OPEN_EXISTING, FILE_FLAG_WRITE_THROUGH
$h = [RawDisk2]::CreateFile($target, $access, 3, [IntPtr]::Zero, 3, [uint32]2147483648, [IntPtr]::Zero)
if ($h.IsInvalid) { throw "Cannot open disk (admin needed?), Win32 error $([Runtime.InteropServices.Marshal]::GetLastWin32Error())" }
$fa = if ($Apply) { [IO.FileAccess]::ReadWrite } else { [IO.FileAccess]::Read }
$disk_s = New-Object IO.FileStream($h, $fa, 1MB)
$sha = [Security.Cryptography.SHA1]::Create()
$buf = New-Object byte[] (1MB)

function Read-Block([int64]$off, [int]$len) {
    $disk_s.Seek($off, 'Begin') | Out-Null
    $got = 0
    while ($got -lt $len) { $n = $disk_s.Read($buf, $got, $len - $got); if ($n -le 0) { throw "short read at $off" }; $got += $n }
    -join ($sha.ComputeHash($buf, 0, $len) | ForEach-Object { $_.ToString('x2') })
}

try {
    # 1. pre-state: card must equal the backup at every block we will touch
    $bad = 0
    foreach ($r in $index) {
        if ((Read-Block ([int64]$r.offset) ([int]$r.length)) -ne $r.orig_sha1) { $bad++; "  differs from backup at offset $($r.offset)" }
    }
    if ($bad) { throw "$bad block(s) on the card differ from the backup. NOT writing. (Was the card used after the backup?)" }
    "Check OK: card matches the backup at all $($index.Count) patched blocks."
    if (-not $Apply) { return }

    # 2. write
    $blocks.Seek(0, 'Begin') | Out-Null
    $i = 0
    foreach ($r in $index) {
        $len = [int]$r.length
        $got = 0
        while ($got -lt $len) { $got += $blocks.Read($buf, $got, $len - $got) }
        $disk_s.Seek([int64]$r.offset, 'Begin') | Out-Null
        $disk_s.Write($buf, 0, $len)
        $i++
        if ($i % 20 -eq 0) { "  wrote $i / $($index.Count)" }
    }
    $disk_s.Flush($true)
    "Write done. Verifying by read-back..."

    # 3. verify
    $bad = 0
    foreach ($r in $index) {
        if ((Read-Block ([int64]$r.offset) ([int]$r.length)) -ne $r.new_sha1) { $bad++; "  verify FAILED at offset $($r.offset)" }
    }
    if ($bad) { throw "$bad block(s) failed verification. Restore the card from the backup image before using it." }
    "DONE: all $($index.Count) blocks written and verified. Eject the card and put it in the Duckiebot."
}
finally {
    $disk_s.Dispose(); $blocks.Dispose()
}
