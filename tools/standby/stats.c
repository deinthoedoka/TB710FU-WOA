/* TB710FU V6A fixed, read-only diagnostics. SPDX-License-Identifier: MIT
 * SMEM v12 global partition, RPMh statistics and APPS RSC DRV2.
 * Only on the verified V2 DSDT, no caller-specified addresses or writes.
 * See README.md for register/layout sources and interpretation limits. */
#include <ntddk.h>
#include <wdmsec.h>
#include <aux_klib.h>
#include "stats_protocol.h"

#if !defined(_ARM64_) && !defined(_M_ARM64)
#error This diagnostic targets ARM64 TB710FU only.
#endif

#define TB710_RPMH_BASE 0x0C3F0000ULL
#define TB710_RPMH_MAP_BYTES 0x400UL
#define TB710_RPMH_RECORD_OFFSET 0x48UL
#define TB710_RPMH_READ_ATTEMPTS 8UL
#define TB710_V2_DSDT_BYTES 6531UL
/* FNV-1a-64 of the known-good V2 DSDT (not a cryptographic signature).
 * SHA-256 checked by user-mode installation guard:
 * 5ca85c6644f7626cd1cf8c19f4f6b7c544d3180202e1727401bf58681fc2442b */
#define TB710_V2_DSDT_FNV64 0x6FE039B1AE10ABC9ULL
#define TB710_POOL_TAG 0x41364254UL

C_ASSERT(sizeof(TB710_SLEEP_RECORD) == TB710_STATS_RECORD_SIZE);
C_ASSERT(sizeof(TB710_STATS_SNAPSHOT) == TB710_STATS_SNAPSHOT_SIZE);
C_ASSERT(FIELD_OFFSET(TB710_STATS_SNAPSHOT, Records) == 32);
C_ASSERT(FIELD_OFFSET(TB710_SLEEP_RECORD, Count) == 4);
C_ASSERT(FIELD_OFFSET(TB710_SLEEP_RECORD, LastEnteredAt) == 8);
C_ASSERT(FIELD_OFFSET(TB710_SLEEP_RECORD, LastExitedAt) == 16);
C_ASSERT(FIELD_OFFSET(TB710_SLEEP_RECORD, Accumulated) == 24);
C_ASSERT(TB710_RPMH_RECORD_OFFSET +
    TB710_STATS_RECORD_COUNT * TB710_STATS_RECORD_SIZE <= TB710_RPMH_MAP_BYTES);
C_ASSERT(TB710_STATS_IOCTL ==
    CTL_CODE(FILE_DEVICE_UNKNOWN, 0x906, METHOD_BUFFERED, FILE_READ_ACCESS));

/* New, driver-specific class GUID, not borrowed from a pre-existing class. */
static const GUID StatsDeviceClass = {
    0x76c951d2, 0x3ad3, 0x46d1, {0x8e, 0x07, 0x5b, 0x77, 0x10, 0x54, 0xd7, 0xcf}
};

DRIVER_INITIALIZE DriverEntry;
static DRIVER_UNLOAD StatsUnload;
static DRIVER_DISPATCH StatsCreate;
static DRIVER_DISPATCH StatsCloseOrCleanup;
static DRIVER_DISPATCH StatsControl;
static DRIVER_DISPATCH StatsUnsupported;

static NTSTATUS
VerifyFirmware(VOID)
{
    NTSTATUS Status;
    PUCHAR Dsdt;
    ULONG Returned = 0;
    ULONG Index;
    ULONG Sum = 0;
    ULONGLONG Hash = 14695981039346656037ULL;

    Status = AuxKlibInitialize();
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    /* A fixed buffer avoids trusting an arbitrary firmware-reported length. */
    Dsdt = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                  TB710_V2_DSDT_BYTES, TB710_POOL_TAG);
    if (Dsdt == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Provider 'ACPI'; table identifier is little-endian 'TDSD'. */
    Status = AuxKlibGetSystemFirmwareTable(0x41435049UL, 0x54445344UL,
             Dsdt, TB710_V2_DSDT_BYTES, &Returned);
    if (!NT_SUCCESS(Status)) {
        goto Done;
    }

    if (Returned != TB710_V2_DSDT_BYTES ||
        RtlCompareMemory(Dsdt, "DSDT", 4) != 4 ||
        RtlCompareMemory(Dsdt + 10, "TB710FTB710FUP", 14) != 14) {
        Status = STATUS_NOT_SUPPORTED;
        goto Done;
    }

    for (Index = 0; Index < TB710_V2_DSDT_BYTES; ++Index) {
        Sum += Dsdt[Index];
        Hash ^= Dsdt[Index];
        Hash *= 1099511628211ULL;
    }
    if ((Sum & 0xffUL) != 0 || Hash != TB710_V2_DSDT_FNV64) {
        Status = STATUS_NOT_SUPPORTED;
    }

Done:
    ExFreePoolWithTag(Dsdt, TB710_POOL_TAG);
    return Status;
}

static ULONGLONG
ReadU64Split(_In_reads_(2) volatile ULONG *Ptr)
{
    ULONG Lo = READ_REGISTER_ULONG(Ptr);
    ULONG Hi = READ_REGISTER_ULONG(Ptr + 1);
    return ((ULONGLONG)Hi << 32) | (ULONGLONG)Lo;
}

static VOID
ReadRecord(_In_reads_(8) volatile ULONG *Words, _Out_ PTB710_SLEEP_RECORD Record)
{
    Record->TypeTag = READ_REGISTER_ULONG(Words);
    Record->Count = READ_REGISTER_ULONG(Words + 1);
    Record->LastEnteredAt = ReadU64Split(Words + 2);
    Record->LastExitedAt = ReadU64Split(Words + 4);
    Record->Accumulated = ReadU64Split(Words + 6);
}

static VOID
ReadRecords(_In_ PVOID Mapping,
            _Out_writes_(TB710_STATS_RECORD_COUNT) PTB710_SLEEP_RECORD Records)
{
    ULONG I;
    for (I = 0; I < TB710_STATS_RECORD_COUNT; ++I) {
        volatile ULONG *Words = (volatile ULONG *)((PUCHAR)Mapping +
            TB710_RPMH_RECORD_OFFSET + I * TB710_STATS_RECORD_SIZE);
        ReadRecord(Words, &Records[I]);
    }
}

// EXTENSIONS
C_ASSERT(FIELD_OFFSET(TB710_STATS_SNAPSHOT, Apss) == 128);
C_ASSERT(FIELD_OFFSET(TB710_STATS_SNAPSHOT, ApssStatus) == 160);
C_ASSERT(FIELD_OFFSET(TB710_STATS_SNAPSHOT, Banks) == 192);
C_ASSERT(FIELD_OFFSET(TB710_STATS_SNAPSHOT, Commands) == 304);
#define SM_BASE 0x81D00000ULL
#define SM_TOC 0x1FF000u
#define SM_GLOBAL_PAIR 0xfffefffeu
#define SM_APSS 631u
#define RS_BASE 0x17A20000ULL
#define RS_LENGTH 0x2000u
#define BANK_OFF(i) (0xD00u + 672u*(i))
C_ASSERT(BANK_OFF(6) + 0x3cu + 24u*15u + 4u <= RS_LENGTH);

static ULONG Rd(PUCHAR p, ULONG off)
{
    return READ_REGISTER_ULONG((volatile ULONG *)(p + off));
}

/* Only the global v12 partition is supported. All arithmetic below uses
 * remaining lengths, and the bounds are taken from local copies. */
static ULONG FindApss(PUCHAR part, ULONG bytes, ULONG line, ULONG *at, ULONG *len)
{
    ULONG lo, hi, pos, limit, cached, used = 0;
    if (Rd(part,0) != 0x54525024u || Rd(part,4) != SM_GLOBAL_PAIR ||
        Rd(part,8) != bytes) return 5;
    lo = Rd(part,12);
    hi = Rd(part,16);
    if (lo < 32u || lo > hi || hi > bytes || ((lo|hi)&3u)) return 5;
    for (cached=0; cached<2; ++cached) {
        pos = cached ? bytes : 32u;
        limit = cached ? hi : lo;
        if (cached && pos!=limit &&
            (line<16u || line>256u || (line & (line-1u)))) return 6;
        while (pos!=limit) {
            ULONG h, id, n, pad, extra, data;
            if (++used>2048u) return 6;
            if (cached) {
                if (pos-limit < line) return 6;
                h = pos-line;
            } else {
                if (limit-pos < 16u) return 6;
                h = pos;
            }
            id = Rd(part,h);
            n = Rd(part,h+4u);
            pad = Rd(part,h+8u);
            extra = pad>>16;
            pad &= 0xffffu;
            if ((id&0xffffu)!=0xa5a5u || !n || (n&3u) || pad>=n) return 6;
            if (cached) {
                if (n>h-limit) return 6;
                data = h-n;
                pos = data;
            } else {
                if ((extra&3u) || extra>limit-h-16u) return 6;
                data = h+16u+extra;
                if (n>limit-data) return 6;
                pos = data+n;
            }
            if ((id>>16)==SM_APSS) {
                *at=data;
                *len=n-pad;
                if (*len<32u || *len>128u) return 8;
                return 0;
            }
        }
    }
    return 7;
}

static ULONG CaptureApss(PTB710_STATS_SNAPSHOT s)
{
    PHYSICAL_ADDRESS pa;
    PUCHAR toc, part;
    ULONG count, i, off=0, bytes=0, line=0, at=0, len=0, rc=2;
    TB710_SLEEP_RECORD first, second;
    pa.QuadPart = SM_BASE+SM_TOC;
    toc=(PUCHAR)MmMapIoSpaceEx(pa,4096u,PAGE_READONLY|PAGE_NOCACHE);
    if (!toc) return 1;
    count=Rd(toc,8);
    if (Rd(toc,0)!=0x434f5424u || Rd(toc,4)!=1 || !count || count>84u) goto EndToc;
    rc=3;
    for (i=0;i<count;++i) {
        ULONG e=32u+48u*i;
        if (Rd(toc,e+12u)!=SM_GLOBAL_PAIR) continue;
        if (bytes) { rc=2; goto EndToc; }
        off=Rd(toc,e);
        bytes=Rd(toc,e+4u);
        line=Rd(toc,e+16u);
        if (!bytes || off>=SM_TOC || ((off|bytes)&4095u) ||
            bytes>SM_TOC-off) { rc=2; goto EndToc; }
        rc=0;
    }
    if (rc==0) {
        for (i=0;i<count;++i) {
            ULONG e=32u+48u*i, a=Rd(toc,e), n=Rd(toc,e+4);
            if (!n || Rd(toc,e+12u)==SM_GLOBAL_PAIR) continue;
            if (a<off+bytes && (a>=off || n>off-a)) { rc=2; break; }
        }
    }
EndToc:
    MmUnmapIoSpace(toc,4096u);
    if (rc) return rc;
    pa.QuadPart = SM_BASE+off;
    part=(PUCHAR)MmMapIoSpaceEx(pa,bytes,PAGE_READONLY|PAGE_NOCACHE);
    if (!part) return 4;
    rc=FindApss(part,bytes,line,&at,&len);
    s->ItemBytes=len;
    if (!rc) {
        ULONG check=0, size=0;
        rc=9;
        for (i=0;i<3u;++i) {
            ReadRecord((volatile ULONG *)(part+at),&first);
            ReadRecord((volatile ULONG *)(part+at),&second);
            if (RtlCompareMemory(&first,&second,sizeof(first))!=sizeof(first)) continue;
            if (FindApss(part,bytes,line,&check,&size) || at!=check || len!=size) break;
            RtlCopyMemory(&s->Apss,&second,sizeof(second));
            rc=0;
            break;
        }
    }
    MmUnmapIoSpace(part,bytes);
    return rc;
}

/* Only v3/v4 672-byte banks, DRV2, 3 active + 2 sleep + 2 wake.
 * No IRQ clear, response, trigger or command writes. An enable mask can
 * change in flight. Repeat read and discard unstable command samples. */
static ULONG CaptureRsc(PTB710_STATS_SNAPSHOT s)
{
    PHYSICAL_ADDRESS pa;
    PUCHAR r;
    ULONG i,j,major,nc,nt,rc=2;
    pa.QuadPart=RS_BASE;
    r=(PUCHAR)MmMapIoSpaceEx(pa,RS_LENGTH,PAGE_READONLY|PAGE_NOCACHE);
    if (!r) return 1;
    s->RscId=Rd(r,0);
    major=(s->RscId>>16)&255u;
    if (major!=3u && major!=4u) goto Done;
    s->SolverConfig=Rd(r,4);
    s->ParentConfig=Rd(r,12);
    nc=s->ParentConfig>>27;
    nt=(s->ParentConfig>>12)&63u;
    rc=3;
    if (nt<7u || nt>32u || nc==0 || nc>16u || s->SolverConfig==0xffffffffu) goto Done;
    rc=0;
    for (i=0;i<7u;++i) {
        ULONG *b=s->Banks[i], o=BANK_OFF(i), changed=0;
        b[0]=Rd(r,o+0x28u);
        b[1]=Rd(r,o+0x2cu);
        if (!(b[1]>>nc) && i>=3u) {
            for (j=0;j<nc;++j) {
                ULONG addr=o+0x38u+24u*j;
                ULONG *v=s->Commands[i-3][j];
                if (!(b[1]&(1u<<j))) continue;
                v[0]=Rd(r,addr);
                v[1]=Rd(r,addr+4);
                if (v[0]!=Rd(r,addr) || v[1]!=Rd(r,addr+4)) changed=1;
            }
        }
        b[2]=Rd(r,o+0x28u);
        b[3]=Rd(r,o+0x2cu);
        if (changed || b[0]!=b[2] || b[1]!=b[3]) s->ChangedMask|=1u<<i;
        else if (!(b[1]>>nc) && b[0]!=0xffffffffu) s->ValidMask|=1u<<i;
        if (i>=3u && !(s->ValidMask&(1u<<i)))
            RtlZeroMemory(s->Commands[i-3],sizeof(s->Commands[0]));
    }
Done:
    MmUnmapIoSpace(r,RS_LENGTH);
    return rc;
}
static NTSTATUS
TakeSnapshot(_Out_ PTB710_STATS_SNAPSHOT Snapshot)
{
    PHYSICAL_ADDRESS Physical;
    PVOID Mapping;
    ULONG Attempt;
    NTSTATUS Status = STATUS_RETRY;
    TB710_SLEEP_RECORD First[TB710_STATS_RECORD_COUNT];
    TB710_SLEEP_RECORD Second[TB710_STATS_RECORD_COUNT];
    LARGE_INTEGER SystemTime;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    Physical.QuadPart = TB710_RPMH_BASE;
    Mapping = MmMapIoSpaceEx(Physical, TB710_RPMH_MAP_BYTES,
                             PAGE_READONLY | PAGE_NOCACHE);
    if (Mapping == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /*
     * Two complete, identical reads limit the chance of returning a torn
     * update from firmware. This is a best-effort consistency check, not a
     * lock on the firmware statistics. Bound the number of retries so this
     * operation can never become background polling.
     */
    for (Attempt = 0; Attempt < TB710_RPMH_READ_ATTEMPTS; ++Attempt) {
        ReadRecords(Mapping, First);
        ReadRecords(Mapping, Second);
        if (RtlCompareMemory(First, Second, sizeof(First)) == sizeof(First)) {
            RtlZeroMemory(Snapshot, sizeof(*Snapshot));
            Snapshot->Magic = TB710_STATS_MAGIC;
            Snapshot->Version = TB710_STATS_VERSION;
            Snapshot->StructSize = TB710_STATS_SNAPSHOT_SIZE;
            Snapshot->RecordCount = TB710_STATS_RECORD_COUNT;
            KeQuerySystemTime(&SystemTime);
            Snapshot->SystemTime100ns = (ULONGLONG)SystemTime.QuadPart;
            Snapshot->InterruptTime100ns = KeQueryInterruptTime();
            RtlCopyMemory(Snapshot->Records, Second, sizeof(Second));
            Status = STATUS_SUCCESS;
            break;
        }
    }

    MmUnmapIoSpace(Mapping, TB710_RPMH_MAP_BYTES);
    if (NT_SUCCESS(Status)) {
        Snapshot->ApssStatus = CaptureApss(Snapshot);
        Snapshot->RscStatus = CaptureRsc(Snapshot);
    }
    return Status;
}

static NTSTATUS
Complete(_Inout_ PIRP Irp, _In_ NTSTATUS Status, _In_ ULONG_PTR Information)
{
    Irp->IoStatus.Status = Status;
    Irp->IoStatus.Information = Information;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return Status;
}

static NTSTATUS
StatsCreate(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    PIO_STACK_LOCATION Stack;
    UNREFERENCED_PARAMETER(DeviceObject);
    Stack = IoGetCurrentIrpStackLocation(Irp);

    if (Stack->FileObject == NULL || Stack->FileObject->FileName.Length != 0) {
        return Complete(Irp, STATUS_OBJECT_NAME_NOT_FOUND, 0);
    }
    return Complete(Irp, STATUS_SUCCESS, 0);
}

static NTSTATUS
StatsCloseOrCleanup(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(DeviceObject);
    return Complete(Irp, STATUS_SUCCESS, 0);
}

static NTSTATUS
StatsUnsupported(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(DeviceObject);
    return Complete(Irp, STATUS_INVALID_DEVICE_REQUEST, 0);
}

static NTSTATUS
StatsControl(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    PIO_STACK_LOCATION Stack;
    PTB710_STATS_SNAPSHOT Snapshot;
    NTSTATUS Status;
    UNREFERENCED_PARAMETER(DeviceObject);

    Stack = IoGetCurrentIrpStackLocation(Irp);
    if (Stack->Parameters.DeviceIoControl.IoControlCode != TB710_STATS_IOCTL) {
        return Complete(Irp, STATUS_INVALID_DEVICE_REQUEST, 0);
    }

    if (Stack->Parameters.DeviceIoControl.InputBufferLength != 0) {
        return Complete(Irp, STATUS_INVALID_PARAMETER, 0);
    }

    if (Stack->Parameters.DeviceIoControl.OutputBufferLength <
        sizeof(TB710_STATS_SNAPSHOT)) {
        return Complete(Irp, STATUS_BUFFER_TOO_SMALL, 0);
    }

    Snapshot = (PTB710_STATS_SNAPSHOT)Irp->AssociatedIrp.SystemBuffer;
    if (Snapshot == NULL) {
        return Complete(Irp, STATUS_INVALID_PARAMETER, 0);
    }

    Status = TakeSnapshot(Snapshot);
    return Complete(Irp, Status, NT_SUCCESS(Status) ? sizeof(*Snapshot) : 0);
}

static VOID
StatsUnload(_In_ PDRIVER_OBJECT DriverObject)
{
    UNICODE_STRING Link = RTL_CONSTANT_STRING(TB710_STATS_LINK_NAME);
    IoDeleteSymbolicLink(&Link);

    /* Only a single, non-PnP control device is ever created. No outstanding
     * asynchronous requests or persistent MMIO mappings exist. */
    if (DriverObject->DeviceObject != NULL) {
        IoDeleteDevice(DriverObject->DeviceObject);
    }
}

NTSTATUS
DriverEntry(_In_ PDRIVER_OBJECT DriverObject, _In_ PUNICODE_STRING RegistryPath)
{
    UNICODE_STRING Name = RTL_CONSTANT_STRING(TB710_STATS_DEVICE_NAME);
    UNICODE_STRING Link = RTL_CONSTANT_STRING(TB710_STATS_LINK_NAME);
    UNICODE_STRING Sd = RTL_CONSTANT_STRING(L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    PDEVICE_OBJECT DeviceObject = NULL;
    NTSTATUS Status;
    ULONG Index;
    UNREFERENCED_PARAMETER(RegistryPath);

    /* Refuse to load on an unexpected board/firmware before creating any
     * usable device object. This does NOT touch physical SRAM. */
    Status = VerifyFirmware();
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    for (Index = 0; Index <= IRP_MJ_MAXIMUM_FUNCTION; ++Index) {
        DriverObject->MajorFunction[Index] = StatsUnsupported;
    }
    DriverObject->MajorFunction[IRP_MJ_CREATE] = StatsCreate;
    DriverObject->MajorFunction[IRP_MJ_CLOSE] = StatsCloseOrCleanup;
    DriverObject->MajorFunction[IRP_MJ_CLEANUP] = StatsCloseOrCleanup;
    DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL] = StatsControl;
    DriverObject->DriverUnload = StatsUnload;

    /* Administrative/system access only, secure-open checks, one handle.
     * No PnP registration or replacement of another driver's device. */
    Status = IoCreateDeviceSecure(DriverObject, 0, &Name, FILE_DEVICE_UNKNOWN,
             FILE_DEVICE_SECURE_OPEN, TRUE, &Sd, &StatsDeviceClass, &DeviceObject);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    DeviceObject->Flags |= DO_BUFFERED_IO;
    Status = IoCreateSymbolicLink(&Link, &Name);
    if (!NT_SUCCESS(Status)) {
        IoDeleteDevice(DeviceObject);
        return Status;
    }
    DeviceObject->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}
