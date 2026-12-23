/*
 * TB710FU V6A RPMh sleep-statistics diagnostic wire format.
 * SPDX-License-Identifier: MIT
 *
 * All fields are unsigned, little-endian. No IOCTL input is accepted.
 * IOCTL is buffered and requires an opened device with FILE_READ_ACCESS.
 * Firmware tick values are intentionally returned without converting them
 * to seconds: the firmware counter domain/frequency must be verified on hardware.
 */
#ifndef TB710_STATS_PROTOCOL_H
#define TB710_STATS_PROTOCOL_H

#define TB710_STATS_DEVICE_NAME L"\\Device\\TB710V6AStats"
#define TB710_STATS_LINK_NAME L"\\DosDevices\\Global\\TB710V6AStats"
#define TB710_STATS_WIN32_NAME L"\\\\.\\TB710V6AStats"
#define TB710_STATS_IOCTL 0x00226418UL /* CTL_CODE(0x22, 0x906, METHOD_BUFFERED, FILE_READ_ACCESS) */
#define TB710_STATS_MAGIC 0x41365052UL  /* Little-endian bytes: RP6A */
#define TB710_STATS_VERSION 1UL
#define TB710_STATS_RECORD_COUNT 3UL
#define TB710_STATS_RECORD_SIZE 32UL
#define TB710_STATS_SNAPSHOT_SIZE 816UL

/* These types have the same width in WDK and user-mode Windows headers. */
typedef struct _TB710_SLEEP_RECORD {
    ULONG TypeTag;
    ULONG Count;
    ULONGLONG LastEnteredAt;
    ULONGLONG LastExitedAt;
    ULONGLONG Accumulated;
} TB710_SLEEP_RECORD, *PTB710_SLEEP_RECORD;

typedef struct _TB710_STATS_SNAPSHOT {
    ULONG Magic;
    ULONG Version;
    ULONG StructSize;
    ULONG RecordCount;
    ULONGLONG SystemTime100ns;       /* Windows FILETIME epoch */
    ULONGLONG InterruptTime100ns;    /* monotonic Windows time since boot */
    TB710_SLEEP_RECORD Records[TB710_STATS_RECORD_COUNT];
    TB710_SLEEP_RECORD Apss; /* SMEM 631 only. Consult ApssStatus before use. */
    ULONG ApssStatus, ItemBytes, RscStatus, RscId;
    ULONG SolverConfig, ParentConfig, ValidMask, ChangedMask;
    ULONG Banks[7][4]; /* status, enable, status again, enable again */
    ULONG Commands[4][16][2]; /* TCS 3..6 enabled slots only, address/data */
} TB710_STATS_SNAPSHOT, *PTB710_STATS_SNAPSHOT;

#endif /* TB710_STATS_PROTOCOL_H */
