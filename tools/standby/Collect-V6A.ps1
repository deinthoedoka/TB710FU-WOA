#Requires -RunAsAdministrator
param(
    [switch]$Cleanup,
    [switch]$SnapshotOnly
)
$ErrorActionPreference = 'Stop'
if ($Cleanup -and $SnapshotOnly) { throw 'Choose one action.' }

$service = 'TB710V6AStats'
$display = 'TB710FU V6A RPMh Stats Diagnostic'
$owner = 'TB710FU-V6A-RPMh-Stats-Protocol1'
$marker = 'HKLM:\SOFTWARE\TB710FU-V6A-RPMh-Stats'
$svcKey = 'HKLM:\SYSTEM\CurrentControlSet\Services\' + $service
$sys = Join-Path $env:SystemRoot ('System32\drivers\' + $service + '.sys')
$sc = Join-Path $env:SystemRoot 'System32\sc.exe'
$base = Join-Path $env:SystemDrive 'TB710-V6A'
$expectedDsdt = '5CA85C6644F7626CD1CF8C19F4F6B7C544D3180202E1727401BF58681FC2442B'

if (-not ('Tb710.V6ANative' -as [type])) {
    Add-Type -Language CSharp -TypeDefinition @'
using System;
using System.ComponentModel;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using Microsoft.Win32.SafeHandles;
using System.Threading;

namespace Tb710 {
    public static class V6ANative {
        [StructLayout(LayoutKind.Sequential)]
        private struct CodeIntegrityInfo { public uint Length, Options; }
        [StructLayout(LayoutKind.Sequential)]
        private struct ServiceStatus {
            public uint Type, State, Controls, ExitCode, SpecificExitCode, Checkpoint, WaitHint;
        }

        [DllImport("kernel32.dll", SetLastError=true)]
        private static extern uint GetSystemFirmwareTable(uint provider, uint table, [Out] byte[] buffer, uint size);
        [DllImport("ntdll.dll", ExactSpelling=true)]
        private static extern int NtQuerySystemInformation(int infoClass, ref CodeIntegrityInfo info, uint length, out uint returned);
        [DllImport("kernel32.dll", CharSet=CharSet.Unicode, ExactSpelling=true, SetLastError=true)]
        private static extern SafeFileHandle CreateFileW(string file, uint access, uint share, IntPtr sa, uint creation, uint flags, IntPtr template);
        [DllImport("kernel32.dll", SetLastError=true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool DeviceIoControl(SafeFileHandle handle, uint code, IntPtr input, uint inputSize, [Out] byte[] output, uint outputSize, out uint returned, IntPtr overlapped);
        [DllImport("advapi32.dll", CharSet=CharSet.Unicode, ExactSpelling=true, SetLastError=true)]
        private static extern IntPtr OpenSCManagerW(string machine, string database, uint access);
        [DllImport("advapi32.dll", CharSet=CharSet.Unicode, ExactSpelling=true, SetLastError=true)]
        private static extern IntPtr OpenServiceW(IntPtr manager, string name, uint access);
        [DllImport("advapi32.dll", SetLastError=true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool QueryServiceStatus(IntPtr service, out ServiceStatus status);
        [DllImport("advapi32.dll", SetLastError=true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool CloseServiceHandle(IntPtr handle);

        public static string DsdtHash() {
            // ACPI provider and little-endian DSDT table ID.
            uint size = GetSystemFirmwareTable(0x41435049u, 0x54445344u, null, 0);
            if (size < 36 || size > 1048576) throw new InvalidOperationException("Unexpected DSDT size: " + size);
            byte[] data = new byte[size];
            uint returned = GetSystemFirmwareTable(0x41435049u, 0x54445344u, data, size);
            if (returned != size || BitConverter.ToUInt32(data,0) != 0x54445344u)
                throw new InvalidOperationException("DSDT firmware table read failed.");
            using (SHA256 sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(data)).Replace("-", "");
        }

        public static uint CodeIntegrity() {
            CodeIntegrityInfo info = new CodeIntegrityInfo();
            info.Length = (uint)Marshal.SizeOf(typeof(CodeIntegrityInfo));
            uint returned;
            int status = NtQuerySystemInformation(103, ref info, info.Length, out returned);
            if (status != 0 || info.Length != 8 || returned != 8)
                throw new InvalidOperationException(String.Format("SystemCodeIntegrityInformation returned NTSTATUS=0x{0:X8} length={1}", status, returned));
            return info.Options;
        }

        public static uint ServiceState(string name) {
            const uint SC_MANAGER_CONNECT = 1, SERVICE_QUERY_STATUS = 4;
            IntPtr manager = OpenSCManagerW(null, null, SC_MANAGER_CONNECT);
            if (manager == IntPtr.Zero) throw new Win32Exception(Marshal.GetLastWin32Error());
            try {
                IntPtr svc = OpenServiceW(manager, name, SERVICE_QUERY_STATUS);
                if (svc == IntPtr.Zero) {
                    int code = Marshal.GetLastWin32Error();
                    if (code == 1060) return 0; // Service does not exist.
                    if (code == 1072) return 0xFFFFFFFFu; // Marked for deletion, not yet gone.
                    throw new Win32Exception(code);
                }
                try {
                    ServiceStatus status;
                    if (!QueryServiceStatus(svc, out status)) throw new Win32Exception(Marshal.GetLastWin32Error());
                    return status.State;
                } finally { CloseServiceHandle(svc); }
            } finally { CloseServiceHandle(manager); }
        }

        public static byte[] Snapshot() {
            const uint GENERIC_READ = 0x80000000u, OPEN_EXISTING = 3, IOCTL_STATS = 0x00226418u;
            using (SafeFileHandle h = CreateFileW(@"\\.\TB710V6AStats", GENERIC_READ, 0, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero)) {
                if (h.IsInvalid) throw new Win32Exception(Marshal.GetLastWin32Error(), "Cannot open TB710V6AStats device.");
                // Retry only a transient inconsistent double-read (ERROR_RETRY).
                for (int i=0; i<3; i++) {
                    byte[] data = new byte[816];
                    uint returned;
                    if (DeviceIoControl(h, IOCTL_STATS, IntPtr.Zero, 0, data, (uint)data.Length, out returned, IntPtr.Zero)) {
                        if (returned != 816) throw new InvalidOperationException("Unexpected stats response size: " + returned);
                        return data;
                    }
                    int code = Marshal.GetLastWin32Error();
                    if (code != 1237 || i == 2) {
                        string explanation = new Win32Exception(code).Message;
                        throw new Win32Exception(code, "RPMh snapshot IOCTL failed: " + code + " (" + explanation + ")");
                    }
                    Thread.Sleep(100);
                }
                throw new InvalidOperationException("Snapshot retry exhausted.");
            }
        }
    }
}
'@
}

function Invoke-Sc {
    param([string[]]$ScArgs, [int[]]$Accept = @(0))
    & $sc @ScArgs | Out-Host
    $code = $LASTEXITCODE
    if ($code -notin $Accept) { throw ('sc.exe {0} failed (exit {1}).' -f ($ScArgs -join ' '), $code) }
}

function Wait-ServiceState {
    param([uint32]$State, [int]$Seconds = 15)
    $deadline = [DateTime]::UtcNow.AddSeconds($Seconds)
    do {
        $actual = [Tb710.V6ANative]::ServiceState($service)
        if ($actual -eq $State) { return }
        Start-Sleep -Milliseconds 200
    } while ([DateTime]::UtcNow -lt $deadline)
    throw ('Service state {0} did not reach {1} within {2}s.' -f $actual, $State, $Seconds)
}

function Read-Owner {
    if (!(Test-Path -LiteralPath $marker)) { throw 'No V6A ownership marker exists. Refusing to change any existing service or driver.' }
    $m = Get-ItemProperty -LiteralPath $marker
    if ($m.Owner -cne $owner -or $m.ImagePath -ine $sys -or $m.InputHash -notmatch '^[0-9A-Fa-f]{64}$') {
        throw 'Ownership marker does not match this V6A utility. No cleanup was performed.'
    }
    return $m
}

function Assert-OwnService {
    $null = Read-Owner
    $s = Get-ItemProperty -LiteralPath $svcKey
    $acceptedPaths = @($sys, ('\??\' + $sys), ('\SystemRoot\System32\drivers\' + $service + '.sys'), ('System32\drivers\' + $service + '.sys'))
    if ($s.Type -ne 1 -or $s.Start -ne 3 -or $s.DisplayName -cne $display -or $s.ImagePath -notin $acceptedPaths) {
        throw 'Service name exists but properties do not match this V6A utility. Refusing to modify it.'
    }
}

function Remove-OwnService {
    $state = [Tb710.V6ANative]::ServiceState($service)
    if ($state -eq 0) { return }
    if ($state -eq [uint32]::MaxValue) {
        Wait-ServiceState -State 0
        return
    }
    Assert-OwnService
    if ($state -ne 1) {
        Invoke-Sc -ScArgs @('stop', $service) -Accept @(0,1062)
        Wait-ServiceState -State 1
    }
    Invoke-Sc -ScArgs @('delete', $service) -Accept @(0,1072)
    Wait-ServiceState -State 0
}

function Remove-OwnedFiles {
    if (!(Test-Path -LiteralPath $marker)) {
        if (([Tb710.V6ANative]::ServiceState($service) -ne 0) -or (Test-Path -LiteralPath $sys)) {
            throw 'A service or file exists without a V6A ownership marker. No changes were made.'
        }
        Write-Host '[CLEAN] No V6A diagnostic service or driver installed.' -ForegroundColor Green
        return
    }

    $m = Read-Owner
    Remove-OwnService
    if (Test-Path -LiteralPath $sys) {
        $h = (Get-FileHash -LiteralPath $sys -Algorithm SHA256).Hash
        if ($h -ine $m.InputHash -and $h -ine $m.SignedHash) {
            throw "Driver hash changed unexpectedly. Leaving it and ownership marker untouched: $sys"
        }
        Remove-Item -LiteralPath $sys -Force
    }
    Remove-Item -LiteralPath $marker
    Write-Host '[CLEAN] V6A diagnostic service and driver removed.' -ForegroundColor Green
}

function Assert-Arm64Driver {
    param([string]$Path)
    $f = [IO.File]::OpenRead($Path)
    $r = [IO.BinaryReader]::new($f)
    try {
        if ($f.Length -lt 256 -or $r.ReadUInt16() -ne 0x5A4D) { throw 'Driver file is not a valid PE binary.' }
        $f.Position = 0x3c
        $p = $r.ReadUInt32()
        if ([uint64]$p + 24 + 70 -gt $f.Length) { throw 'Invalid PE header offset.' }
        $f.Position = $p
        if ($r.ReadUInt32() -ne 0x4550 -or $r.ReadUInt16() -ne 0xAA64) { throw 'Driver must be ARM64 (AA64).' }
        $f.Position = $p + 24
        if ($r.ReadUInt16() -ne 0x20B) { throw 'Driver must be PE32+.' }
        $f.Position = $p + 24 + 68
        if ($r.ReadUInt16() -ne 1) { throw 'Driver must have native subsystem.' }
    } finally { $r.Dispose(); $f.Dispose() }
}

function Install-OwnedBinary {
    if (([Tb710.V6ANative]::ServiceState($service) -ne 0) -or (Test-Path -LiteralPath $sys) -or (Test-Path -LiteralPath $marker)) {
        throw 'V6A service/file/marker already exists. Close other tests and run Collect-V6A.ps1 -Cleanup first. Nothing was modified.'
    }

    $payload = Join-Path $PSScriptRoot ($service + '.sys')
    $manifest = $payload + '.sha256'
    if (!(Test-Path -LiteralPath $payload -PathType Leaf) -or !(Test-Path -LiteralPath $manifest -PathType Leaf)) {
        throw "Missing driver or SHA256 manifest. Extract the built tablet package, not the source package: $payload"
    }
    $match = [regex]::Match((Get-Content -LiteralPath $manifest -Raw).Trim(), '^([0-9A-Fa-f]{64})\s+\*?TB710V6AStats\.sys$')
    if (!$match.Success) { throw 'Invalid driver SHA256 manifest.' }
    $expected = $match.Groups[1].Value.ToUpperInvariant()
    $actual = (Get-FileHash -LiteralPath $payload -Algorithm SHA256).Hash
    if ($actual -cne $expected) { throw 'Driver SHA256 does not match its manifest.' }
    Assert-Arm64Driver $payload

    $ci = [Tb710.V6ANative]::CodeIntegrity()
    Write-Host ('[CI] Options=0x{0:X8}' -f $ci)
    if (($ci -band 2) -eq 0) { throw 'Test signing is not active in this boot. No boot settings were changed. Stop here.' }

    $cert = Get-ChildItem Cert:\LocalMachine\My | Where-Object {
        $_.Subject -eq 'CN=TB710FU-WOA-TestSign' -and
        $_.HasPrivateKey -and $_.NotBefore -le (Get-Date) -and $_.NotAfter -gt (Get-Date) -and
        (Test-Path -LiteralPath ('Cert:\LocalMachine\Root\' + $_.Thumbprint)) -and
        (Test-Path -LiteralPath ('Cert:\LocalMachine\TrustedPublisher\' + $_.Thumbprint))
    } | Sort-Object NotAfter -Descending | Select-Object -First 1

    $signature = Get-AuthenticodeSignature -LiteralPath $payload
    $alreadySigned = $signature.Status -eq 'Valid' -and $signature.SignerCertificate.Subject -eq 'CN=TB710FU-WOA-TestSign' -and
        (Test-Path -LiteralPath ('Cert:\LocalMachine\Root\' + $signature.SignerCertificate.Thumbprint)) -and
        (Test-Path -LiteralPath ('Cert:\LocalMachine\TrustedPublisher\' + $signature.SignerCertificate.Thumbprint))
    if (!$alreadySigned -and !$cert) {
        throw 'The trusted local TB710FU-WOA-TestSign certificate with private key was not found. No certificate or boot configuration was changed.'
    }

    # Register an ownership marker in the administrator-only HKLM hive first.
    # The .sys is copied into the protected drivers directory without overwrite.
    New-Item -Path $marker | Out-Null
    $script:own = $true
    New-ItemProperty -LiteralPath $marker -Name Owner -Value $owner -PropertyType String | Out-Null
    New-ItemProperty -LiteralPath $marker -Name ImagePath -Value $sys -PropertyType String | Out-Null
    New-ItemProperty -LiteralPath $marker -Name InputHash -Value $expected -PropertyType String | Out-Null
    New-ItemProperty -LiteralPath $marker -Name SignedHash -Value '' -PropertyType String | Out-Null

    [IO.File]::Copy($payload, $sys, $false)
    if ((Get-FileHash -LiteralPath $sys).Hash -cne $expected) { throw 'Protected driver copy hash mismatch.' }
    if (!$alreadySigned) {
        try {
            $signed = Set-AuthenticodeSignature -LiteralPath $sys -Certificate $cert -HashAlgorithm SHA256
        } finally {
            # Even a sign failure may have modified this new, owned protected file.
            $signedHash = (Get-FileHash -LiteralPath $sys -Algorithm SHA256).Hash
            Set-ItemProperty -LiteralPath $marker -Name SignedHash -Value $signedHash
        }
        if ($signed.Status -ne 'Valid') { throw ('Embedded test signature failed: {0}. No security settings were changed.' -f $signed.Status) }
    }
    $verified = Get-AuthenticodeSignature -LiteralPath $sys
    if ($verified.Status -ne 'Valid' -or $verified.SignerCertificate.Subject -ne 'CN=TB710FU-WOA-TestSign') {
        throw ('Driver signature verification failed: {0}.' -f $verified.Status)
    }
    Set-ItemProperty -LiteralPath $marker -Name SignedHash -Value ((Get-FileHash -LiteralPath $sys -Algorithm SHA256).Hash)
    Write-Host ('[SIGN] Valid embedded signature, certificate {0}' -f $verified.SignerCertificate.Thumbprint)
}

function Get-StatsSnapshot {
    # Device mappings exist only within the fixed snapshot IOCTL.
    try {
        $m = Read-Owner
        if ([Tb710.V6ANative]::ServiceState($service) -ne 0) { throw 'Unexpected service already present.' }
        if ((Get-FileHash -LiteralPath $sys).Hash -ine $m.SignedHash) { throw 'Installed driver hash changed.' }
        Invoke-Sc -ScArgs @('create', $service, 'type=', 'kernel', 'start=', 'demand', 'error=', 'normal', 'binPath=', ('\SystemRoot\System32\drivers\' + $service + '.sys'), 'DisplayName=', $display)
        Assert-OwnService
        Invoke-Sc -ScArgs @('start', $service)
        Wait-ServiceState -State 4
        $bytes = [Tb710.V6ANative]::Snapshot()
        return ,$bytes
    } finally {
        Remove-OwnService
    }
}

function Get-PlatformInfo {
    param([byte[]]$Bytes,[string]$Label)
    $ap = [BitConverter]::ToUInt32($Bytes,160)
    $rs = [BitConverter]::ToUInt32($Bytes,168)
    $id = [BitConverter]::ToUInt32($Bytes,172)
    $solver = [BitConverter]::ToUInt32($Bytes,176)
    $cfg = [BitConverter]::ToUInt32($Bytes,180)
    $valid = [BitConverter]::ToUInt32($Bytes,184)
    $moving = [BitConverter]::ToUInt32($Bytes,188)
    $apNames = @('READ_OK','TOC_MAP_FAILED','INVALID_TOC','NO_GLOBAL_PARTITION','PART_MAP_FAILED','INVALID_PARTITION','BAD_DIRECTORY','ITEM_631_ABSENT','UNEXPECTED_ITEM_SIZE','UNSTABLE')
    $rsNames = @('READ_OK','MAP_FAILED','UNSUPPORTED_ID','UNSUPPORTED_CONFIG')
    if ($ap -ge $apNames.Count -or $rs -ge $rsNames.Count) { throw 'Invalid diagnostic status.' }
    $rscText = $null
    $solverText = $null
    $parentText = $null
    $hwSolver = $null
    $maxTcs = $null
    $slots = $null
    $validText = $null
    $changedText = $null
    if ($rs -ne 1) { $rscText = '0x{0:X8}' -f $id }
    if ($rs -eq 0 -or $rs -eq 3) {
        $solverText = '0x{0:X8}' -f $solver
        $parentText = '0x{0:X8}' -f $cfg
    }
    if ($rs -eq 0) {
        $hwSolver = ($solver -shr 24) -band 1
        $maxTcs = ($cfg -shr 12) -band 63
        $slots = ($cfg -shr 27) -band 31
        $validText = '0x{0:X2}' -f $valid
        $changedText = '0x{0:X2}' -f $moving
    }
    $meta = [pscustomobject][ordered]@{
        Snapshot = $Label
        APSS = $apNames[$ap]
        ItemBytes = [BitConverter]::ToUInt32($Bytes,164)
        RSC = $rsNames[$rs]
        RscID = $rscText
        SolverConfig = $solverText
        ParentConfig = $parentText
        HwSolver = $hwSolver
        MaxTcs = $maxTcs
        Slots = $slots
        ValidMask = $validText
        ChangedMask = $changedText
    }
    return $meta
}

function Save-Rsc {
    param([byte[]]$Bytes,[string]$Label,[string]$RunDir)
    $meta = Get-PlatformInfo -Bytes $Bytes -Label $Label
    $rs = [BitConverter]::ToUInt32($Bytes,168)
    $valid = [BitConverter]::ToUInt32($Bytes,184)
    $moving = [BitConverter]::ToUInt32($Bytes,188)
    $meta | Export-Csv -LiteralPath (Join-Path $RunDir "$Label-Platform.csv") -NoTypeInformation -Encoding UTF8
    $meta | Format-List | Out-Host
    if ($rs) { return }
    $cmds = @()
    $banks = foreach ($i in 0..6) {
        $o = 192 + 16*$i
        $role = 'Active'
        if ($i -ge 3) { $role = 'Sleep' }
        if ($i -ge 5) { $role = 'Wake' }
        $mask = [BitConverter]::ToUInt32($Bytes,$o+4)
        $ok = ($valid -band (1 -shl $i)) -ne 0
        [pscustomobject][ordered]@{
            Bank=$i
            Role=$role
            Valid=$ok
            Changed=(($moving -band (1 -shl $i)) -ne 0)
            Status1=('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,$o))
            Enable1=('0x{0:X8}' -f $mask)
            Status2=('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,$o+8))
            Enable2=('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,$o+12))
        }
        if ($ok -and $i -ge 3) {
            for ($j=0; $j -lt 16; $j++) {
                if (($mask -band (1 -shl $j)) -eq 0) { continue }
                $co = 304 + 128*($i-3) + 8*$j
                $cmds += [pscustomobject][ordered]@{
                    Bank=$i
                    Role=$role
                    Slot=$j
                    Address=('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,$co))
                    Data=('0x{0:X8}' -f [BitConverter]::ToUInt32($Bytes,$co+4))
                }
            }
        }
    }
    $banks | Export-Csv -LiteralPath (Join-Path $RunDir "$Label-TCS.csv") -NoTypeInformation -Encoding UTF8
    if ($cmds.Count) {
        $cmds | Export-Csv -LiteralPath (Join-Path $RunDir "$Label-Commands.csv") -NoTypeInformation -Encoding UTF8
    }
    Write-Host "[RSC] Stable enabled Sleep/Wake slots at sample time: $($cmds.Count)"
}

function Save-SleepEvents {
    param([string]$RunDir,[DateTime]$From)
    try {
        $events = @(Get-WinEvent -FilterHashtable @{LogName='System';ProviderName='Microsoft-Windows-Kernel-Power';Id=42,107,506,507;StartTime=$From;EndTime=(Get-Date)} -ErrorAction Stop |
            Sort-Object TimeCreated | Select-Object Id,@{n='Utc';e={$_.TimeCreated.ToUniversalTime().ToString('o')}})
        if ($events.Count) {
            $events | Export-Csv -LiteralPath (Join-Path $RunDir 'SleepEvents.csv') -Encoding UTF8 -NoTypeInformation
        }
        Write-Host "[EVENTS] Found $($events.Count) Kernel-Power events. Check for a matched sleep and wake pair."
    } catch {
        Write-Host '[EVENTS] No matching sleep event available. The measured interval includes awake time.' -ForegroundColor Yellow
    }
}

function Decode-Stats {
    param([byte[]]$Bytes, [string]$Label)
    if ($Bytes.Length -ne 816 -or [BitConverter]::ToUInt32($Bytes,0) -ne 0x41365052 -or
        [BitConverter]::ToUInt32($Bytes,4) -ne 1 -or [BitConverter]::ToUInt32($Bytes,8) -ne 816 -or
        [BitConverter]::ToUInt32($Bytes,12) -ne 3) { throw 'Unknown stats response format; preserve raw snapshot for investigation.' }
    $time = [BitConverter]::ToUInt64($Bytes,16)
    $interrupt = [BitConverter]::ToUInt64($Bytes,24)
    $utc = [DateTime]::FromFileTimeUtc([long]$time).ToString('o')
    $rows = @()
    for ($i = 0; $i -lt 4; $i++) {
        $o = 32 + (32 * $i)
        $tag = [BitConverter]::ToUInt32($Bytes,$o)
        $text = -join $(for ($j = 0; $j -lt 4; $j++) {
            $ch = $Bytes[$o+$j]
            if ($ch -ge 32 -and $ch -le 126) { [char]$ch } else { '.' }
        })
        $plausible = $true
        $padding = $false
        $nonSpace = 0
        for ($j = 0; $j -lt 4; $j++) {
            $ch = $Bytes[$o+$j]
            if ($ch -eq 0) { $padding = $true; continue }
            if ($ch -lt 32 -or $ch -gt 126 -or $padding) { $plausible = $false }
            if ($ch -gt 32 -and $ch -le 126) { $nonSpace++ }
        }
        $plausible = $plausible -and ($nonSpace -gt 0)
        $readable = ($i -lt 3) -or ([BitConverter]::ToUInt32($Bytes,160) -eq 0)
        $recordSource = 'RPMh'
        if ($i -eq 3) { $recordSource = 'APSS-631' }
        $tagHex = $null
        $counterValue = $null
        $enteredValue = $null
        $exitedValue = $null
        $accumValue = $null
        if ($readable) {
            $tagHex = '0x{0:X8}' -f $tag
            $counterValue = [BitConverter]::ToUInt32($Bytes,$o+4)
            $enteredValue = [BitConverter]::ToUInt64($Bytes,$o+8)
            $exitedValue = [BitConverter]::ToUInt64($Bytes,$o+16)
            $accumValue = [BitConverter]::ToUInt64($Bytes,$o+24)
        } else {
            $plausible = $false
            $text = 'UNAVAILABLE'
        }
        $rows += [pscustomobject][ordered]@{
            Snapshot = $Label
            SystemTimeUtc = $utc
            SystemTime100ns = $time
            InterruptTime100ns = $interrupt
            Record = $i
            Source = $recordSource
            TagHex = $tagHex
            TagASCII = $text
            TagPlausible = $plausible
            Count = $counterValue
            LastEnteredRaw = $enteredValue
            LastExitedRaw = $exitedValue
            AccumulatedRaw = $accumValue
        }
    }
    return $rows
}

function Save-Snapshot {
    param([string]$Label, [string]$RunDir)
    Write-Host "[READ] $Label"
    $bytes = Get-StatsSnapshot
    [IO.File]::WriteAllBytes((Join-Path $RunDir ($Label + '.bin')), $bytes)
    $rows = @(Decode-Stats -Bytes $bytes -Label $Label)
    Save-Rsc -Bytes $bytes -Label $Label -RunDir $RunDir
    $rows | Export-Csv -LiteralPath (Join-Path $RunDir ($Label + '.csv')) -NoTypeInformation -Encoding UTF8
    $rows | Select-Object Source,TagHex,TagASCII,Count,LastEnteredRaw,LastExitedRaw,AccumulatedRaw | Format-Table -AutoSize | Out-Host
    return $rows
}

function Save-PowerContext {
    param([string]$Label,[string]$RunDir)
    $pc = Join-Path $env:SystemRoot 'System32\powercfg.exe'
    foreach ($q in @(
        [pscustomobject]@{ Name='Scheme'; Args='/getactivescheme' },
        [pscustomobject]@{ Name='Processor'; Args='/qh SCHEME_CURRENT SUB_PROCESSOR' }
    )) {
        $stdout = Join-Path $RunDir ($Label + '-' + $q.Name + '.txt')
        $stderr = Join-Path $RunDir ($Label + '-' + $q.Name + '-error.txt')
        $p = Start-Process -FilePath $pc -ArgumentList $q.Args -NoNewWindow -Wait -PassThru -RedirectStandardOutput $stdout -RedirectStandardError $stderr
        Write-Host ('[POWERCFG] {0} exit={1}' -f $q.Name,$p.ExitCode)
        if ($p.ExitCode -eq 0) {
            if ($q.Name -eq 'Scheme') { Get-Content -LiteralPath $stdout | Out-Host }
            else { Get-Content -LiteralPath $stdout | Select-String 'PERFCHECK' -Context 1,6 | Out-Host }
        }
    }
}

# Synthetic in-memory check. Never issues a device request or exports test rows.
function Test-V6ADecoder {
    [byte[]]$probe = New-Object byte[] 816
    [BitConverter]::GetBytes([uint32]0x41365052).CopyTo($probe,0)
    $probe[4] = 1
    [BitConverter]::GetBytes([uint32]816).CopyTo($probe,8)
    $probe[12] = 3
    [Text.Encoding]::ASCII.GetBytes('apss').CopyTo($probe,128)
    $probe[132] = 17
    $probe[164] = 32
    $probe[174] = 4
    $probe[179] = 1
    $probe[181] = 112
    $probe[183] = 128
    $probe[184] = 127
    $checkRows = @(Decode-Stats -Bytes $probe -Label 'SelfTest')
    $checkPlatform = Get-PlatformInfo -Bytes $probe -Label 'SelfTest'
    if (($checkRows.Count -ne 4) -or ($checkRows[3].Count -ne 17) -or
        ($checkRows[3].TagHex -ne '0x73737061') -or ($checkPlatform.RscID -ne '0x00040000') -or
        ($checkPlatform.Slots -ne 16) -or ($checkPlatform.MaxTcs -ne 7) -or
        ($checkPlatform.HwSolver -ne 1)) { throw 'Decoder self-test failed on normal data.' }
    $probe[160] = 7
    $probe[168] = 1
    $checkRows = @(Decode-Stats -Bytes $probe -Label 'SelfTest')
    $checkPlatform = Get-PlatformInfo -Bytes $probe -Label 'SelfTest'
    if (($null -ne $checkRows[3].Count) -or ($checkRows[3].TagPlausible) -or
        ($null -ne $checkPlatform.RscID) -or ($checkPlatform.APSS -ne 'ITEM_631_ABSENT')) {
        throw 'Decoder self-test failed on unavailable data.'
    }
    Write-Host '[SELFTEST] V6A Fix1 decoder OK' -ForegroundColor Green
}

if ($Cleanup) {
    Remove-OwnedFiles
    exit 0
}

$null = New-Item -ItemType Directory -Path $base -Force
$runDir = Join-Path $base ('Run-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
$null = New-Item -ItemType Directory -Path $runDir
$saved = $false
$script:own = $false
$failed = $false
try {
    Start-Transcript -Path (Join-Path $runDir 'Run.log') | Out-Null
    $saved = $true
    Test-V6ADecoder
    Write-Host 'TB710FU V6A Fix1 read-only RPMh diagnostic, protocol 1' -ForegroundColor Cyan
    $dsdt = [Tb710.V6ANative]::DsdtHash()
    Write-Host "[FIRMWARE] DSDT SHA256 $dsdt"
    if ($dsdt -cne $expectedDsdt) {
        throw 'DSDT does not match the verified TB710FU V2 firmware. No hardware access was attempted.'
    }
    Save-PowerContext -Label 'Before' -RunDir $runDir
    Write-Host 'Save your work. First SMEM and RSC reads are experimental. Unplug the charger now.'
    Write-Host 'The driver does not turn off security, alter firmware or write hardware registers.'
    [void](Read-Host 'Press Enter to proceed, or Ctrl+C to cancel')
    Install-OwnedBinary

    $startWindow = Get-Date
    $before = @(Save-Snapshot -Label 'Before' -RunDir $runDir)
    if ($before.Count -ne 4) { throw 'Expected four records.' }
    $nonempty = @($before | Where-Object { $_.TagPlausible })
    $fresh = Import-Csv -LiteralPath (Join-Path $runDir 'Before-Platform.csv')
    if ($fresh.APSS -ne 'READ_OK' -and $fresh.RSC -ne 'READ_OK' -and !$SnapshotOnly) {
        throw 'Both new data sources are unavailable. Skip the sleep test and inspect the diagnostic ZIP locally.'
    }
    if ($nonempty.Count -eq 0) {
        throw 'No plausible printable record tag was found. No sleep test performed; raw data was saved for review.'
    }
    if ($nonempty.Count -lt 4) {
        Write-Host 'Unavailable or unrecognized records will not produce deltas. Other data is still useful.' -ForegroundColor Yellow
    }

    if (!$SnapshotOnly) {
        Write-Host ''
        Write-Host '[READY] Driver unloaded. Unplug charging cable and sleep for 10 minutes.' -ForegroundColor Green
        Write-Host 'Wake with the power button; press Enter only after returning to Windows.'
        [void](Read-Host 'After wake, press Enter')
        $after = @(Save-Snapshot -Label 'After' -RunDir $runDir)
        if ($after.Count -ne 4) { throw 'Expected four records.' }
        Save-SleepEvents -RunDir $runDir -From $startWindow
        $inOrder = $after[0].InterruptTime100ns -gt $before[0].InterruptTime100ns
        $metaAfter = Import-Csv -LiteralPath (Join-Path $runDir 'After-Platform.csv')
        $delta = @()
        for ($i=0; $i -lt 4; $i++) {
            $a=$before[$i]; $b=$after[$i]
            $ok = $inOrder -and ($a.TagHex -ceq $b.TagHex) -and $a.TagPlausible -and $b.TagPlausible
            if ($i -eq 3 -and $fresh.ItemBytes -ne $metaAfter.ItemBytes) { $ok = $false }
            $countDelta = $null
            $accDelta = $null
            $deltaStatus = 'INVALID_OR_UNAVAILABLE'
            if ($ok -and ($b.Count -ge $a.Count) -and ($b.AccumulatedRaw -ge $a.AccumulatedRaw)) {
                $countDelta = [decimal]$b.Count - [decimal]$a.Count
                $accDelta = [decimal]$b.AccumulatedRaw - [decimal]$a.AccumulatedRaw
                $deltaStatus = 'OK'
            }
            $delta += [pscustomobject][ordered]@{
                Record = $i
                Source = $a.Source
                BeforeTag = $a.TagHex
                AfterTag = $b.TagHex
                TagASCII = $a.TagASCII
                TagMatchValid = $ok
                CountBefore = $a.Count
                CountAfter = $b.Count
                CountDelta = $countDelta
                AccumulatedBeforeRaw = $a.AccumulatedRaw
                AccumulatedAfterRaw = $b.AccumulatedRaw
                AccumulatedDeltaRaw = $accDelta
                CountStatus = $deltaStatus
                AccumulatedStatus = $deltaStatus
            }
        }
        $delta | Export-Csv -LiteralPath (Join-Path $runDir 'Delta.csv') -NoTypeInformation -Encoding UTF8
        $delta | Format-Table Record,TagASCII,CountDelta,AccumulatedDeltaRaw,TagMatchValid -AutoSize | Out-Host
        @(
            'Hardware counter values are raw; no frequency or time-unit inference was made.'
            ('Windows wall-time elapsed 100ns: {0}' -f ([decimal]$after[0].SystemTime100ns-[decimal]$before[0].SystemTime100ns))
            ('Windows interrupt-time elapsed 100ns: {0}' -f ([decimal]$after[0].InterruptTime100ns-[decimal]$before[0].InterruptTime100ns))
        ) | Out-File -LiteralPath (Join-Path $runDir 'Timing.txt') -Encoding UTF8
        Save-PowerContext -Label 'After' -RunDir $runDir
    }
} catch {
    $failed = $true
    Write-Host ('[ERROR] ' + $_.Exception.Message) -ForegroundColor Red
    ($_ | Out-String) | Out-File -LiteralPath (Join-Path $runDir 'Failure.txt') -Encoding UTF8
} finally {
    if ($script:own) {
        try { Remove-OwnedFiles }
        catch {
            $failed = $true
            Write-Host ('[CLEANUP ERROR] ' + $_.Exception.Message) -ForegroundColor Red
            ($_ | Out-String) | Out-File -LiteralPath (Join-Path $runDir 'CleanupFailure.txt') -Encoding UTF8
            Write-Host 'Run Collect-V6A.ps1 -Cleanup as administrator before attempting another run.'
        }
    }
    if ($saved) { Stop-Transcript | Out-Null }
}

$zip = $runDir + '.zip'
Add-Type -AssemblyName System.IO.Compression.FileSystem
if (!(Test-Path -LiteralPath (Join-Path $runDir 'After.bin')) -and !$SnapshotOnly) { $failed = $true }
[IO.Compression.ZipFile]::CreateFromDirectory($runDir,$zip)
$check = [IO.Compression.ZipFile]::OpenRead($zip)
try {
    $useful = @($check.Entries | Where-Object { $_.Length -gt 0 })
    if (!$useful.Count) { throw "Empty ZIP. Check raw files at $runDir" }
    if (!$failed) {
        $needed = @('Before.bin','Before-Platform.csv','Before.csv')
        if (!$SnapshotOnly) { $needed += @('After.bin','After-Platform.csv','After.csv','Delta.csv') }
        foreach ($name in $needed) {
            $file = $check.GetEntry($name)
            if (!$file -or !$file.Length -or ($name.EndsWith('.bin') -and $file.Length -ne 816)) {
                throw "ZIP missing valid $name. Inspect $runDir"
            }
        }
    }
} finally { $check.Dispose() }
Write-Host "[RESULT] $zip"
if ($failed) {
    Write-Host 'The run did not fully complete; inspect Failure.txt in the output directory.' -ForegroundColor Yellow
} else {
    Write-Host 'Review output for private data before sharing. No V6A diagnostic service remains loaded.' -ForegroundColor Green
}
explorer.exe /select,$zip
if ($failed) { exit 1 }
exit 0
