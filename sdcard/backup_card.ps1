<#
Full READ-ONLY backup of the Duckiebot SD card to a .img.gz, with the SHA-256 of the raw image.
Run in an ADMINISTRATOR PowerShell (raw disk access). Never writes to the card: it is opened read-only.

  .\backup_card.ps1                       # Disk 1 -> %USERPROFILE%\robo_yedek_<date>.img.gz
  .\backup_card.ps1 -Out D:\yedek.img.gz

Reads the whole disk (Get-Disk size, so the backup GPT header at the end is included, unlike the
2026-12-02 backup). Progress goes to the console and to <Out>.log. An existing file is never overwritten.
#>
param(
    [int]$DiskNumber = 1,
    [string]$Out = "$env:USERPROFILE\robo_yedek_$(Get-Date -Format 'yyyy-MM-dd').img.gz",
    [int64]$ExpectedSize = 63864569856
)
$ErrorActionPreference = 'Stop'
$log = "$Out.log"
function Say($m) { $line = "$(Get-Date -Format 'HH:mm:ss') $m"; Write-Host $line; Add-Content -Path $log -Value $line }

try {
    if (Test-Path $Out) { throw "$Out already exists: not overwriting. Give -Out with another name." }
    $disk = Get-Disk -Number $DiskNumber
    Say "Disk $DiskNumber : $($disk.FriendlyName) bus=$($disk.BusType) size=$($disk.Size)"
    if ($disk.Size -ne $ExpectedSize) { throw "Disk size $($disk.Size) != expected $ExpectedSize. Wrong disk? Aborting." }
    if ($disk.BusType -notin @('SD', 'USB', 'MMC')) { throw "Disk $DiskNumber is $($disk.BusType), not a removable card. Aborting." }
    $free = (Get-PSDrive -Name ($Out.Substring(0, 1))).Free
    if ($free -lt 25GB) { throw "Only $([math]::Round($free / 1GB)) GB free on the target drive; need about 25 GB." }

    Add-Type -TypeDefinition @'
using System;
using System.IO;
using System.IO.Compression;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using Microsoft.Win32.SafeHandles;
public static class CardBackup {
    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    static extern SafeFileHandle CreateFile(string name, uint access, uint share,
        IntPtr sec, uint disposition, uint flags, IntPtr template);
    public static string Run(string device, long size, string outPath, Action<string> say) {
        // GENERIC_READ only, share read|write, OPEN_EXISTING: the card cannot be written through this handle.
        SafeFileHandle h = CreateFile(device, 0x80000000, 3, IntPtr.Zero, 3, 0, IntPtr.Zero);
        if (h.IsInvalid) throw new Exception("Cannot open " + device + " (run as administrator), Win32 error " + Marshal.GetLastWin32Error());
        byte[] buf = new byte[4 * 1024 * 1024];
        using (FileStream disk = new FileStream(h, FileAccess.Read, buf.Length))
        using (FileStream file = new FileStream(outPath, FileMode.CreateNew, FileAccess.Write, FileShare.None, 1 << 20))
        using (GZipStream gz = new GZipStream(file, CompressionLevel.Fastest))
        using (SHA256 sha = SHA256.Create()) {
            long done = 0; DateTime t0 = DateTime.Now, last = t0;
            while (done < size) {
                int want = (int)Math.Min(buf.Length, size - done), got = 0;
                while (got < want) {
                    int n = disk.Read(buf, got, want - got);
                    if (n <= 0) throw new Exception("Short read at byte " + (done + got));
                    got += n;
                }
                sha.TransformBlock(buf, 0, got, null, 0);
                gz.Write(buf, 0, got);
                done += got;
                if ((DateTime.Now - last).TotalSeconds >= 15 || done == size) {
                    last = DateTime.Now;
                    double s = (last - t0).TotalSeconds, mbs = done / 1048576.0 / Math.Max(s, 1);
                    say(String.Format("{0:F1}% ({1:F1} / {2:F1} GB), {3:F0} MB/s, about {4:F0} min left",
                        100.0 * done / size, done / 1e9, size / 1e9, mbs, (size - done) / 1048576.0 / Math.Max(mbs, 1) / 60));
                }
            }
            sha.TransformFinalBlock(new byte[0], 0, 0);
            return BitConverter.ToString(sha.Hash).Replace("-", "").ToLowerInvariant();
        }
    }
}
'@
    Say "Reading the whole card read-only into $Out ..."
    $hash = [CardBackup]::Run("\\.\PhysicalDrive$DiskNumber", $disk.Size, $Out, [Action[string]] { param($m) Say $m })
    "$hash  $(Split-Path $Out -Leaf) (sha256 of the raw image, $($disk.Size) bytes)" | Set-Content -Path "$Out.sha256" -Encoding ascii
    Say "DONE. Raw image sha256 $hash, compressed $([math]::Round((Get-Item $Out).Length / 1GB, 2)) GB."
} catch {
    Say "FAILED: $($_.Exception.Message)"
    if ((Test-Path $Out) -and -not (Test-Path "$Out.sha256")) { Remove-Item $Out -Force; Say "Partial file removed." }
}
Write-Host "Press Enter to close."; [void][Console]::ReadLine()
