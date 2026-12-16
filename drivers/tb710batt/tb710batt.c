/*
 * tb710batt.sys — Native Windows 11 ARM64 Battery Class Minidriver (battc.sys)
 * for Lenovo Xiaoxin Pad Pro GT (TB710FU / Qualcomm SM8650 Lanai)
 *
 * Adapted from upstream WOA SM8550/SM8650 designs:
 *   - Battery Class Minidriver structure: kevinshroff/oneplus-open-windows (OpenBattery, MIT)
 *   - Pure-C SMEM + IPCC GLINK SMEM transport: kevinshroff/oneplus-open-windows (glink_core, MIT)
 *   - SM8650 ADSP battmgr (owner 0x800A, opcodes 0x30/0x32): 0Re0-8192/rm9-windows-arm64 & Linux qcom_battmgr
 *
 * Hardware (verified from tb710fu stock DTB & Linux qcom_battmgr):
 *   - SMEM: 0x81D00000 (2 MB, TOC at 0x81EFF000), AP<->ADSP partition (host 0 <-> 2)
 *   - TCSR HW Spinlock #3 (SMEM lock): 0x01F43000 (APPS proc ID = 1)
 *   - IPCC mailbox@406000: doorbell at 0x0040600C, kick value 0x00030000 (client 3=ADSP, sig 0=GLINK)
 *   - ADSP channel: "PMIC_RTR_ADSP_APPS" (READ-ONLY GET queries ONLY; never touches PM8550B SPMI)
 *   - Battery pack: Single-cell 8860 mAh (~3.89 V nominal = 34465 mWh), inverted current polarity
 *     (raw ADSP current_now < 0 means charging; > 0 means discharging)
 *
 * Device ID: ROOT\TB710BATT (Class = Battery)
 * Diagnostics: C:\Windows\tb710batt.log
 */

#include "wdm_batt.h"
#include "tb710adsp_abi.h"
#include "tb710_ipcrtr_imu.h"

/* ---- SM8650 Physical Constants ---- */
#define SMEM_PHYS_BASE        0x81D00000ULL
#define SMEM_TOTAL_SIZE       0x00200000u
#define SMEM_TOC_OFFSET       0x001FF000u
#define SMEM_TOC_MAGIC        0x434F5424u  /* "$TOC" */
#define SMEM_PRT_MAGIC        0x54525024u  /* "$PRT" */
#define SMEM_CANARY           0xA5A5u

#define SMEM_ITEM_GLINK_DESC  478u
#define SMEM_ITEM_GLINK_TX    479u
#define SMEM_ITEM_GLINK_RX    480u
#define GLINK_FIFO_SIZE       16384u

#define TCSR_HWLOCK3_PHYS     0x01F43000ULL
#define TCSR_APPS_PROC_ID     1u

#define IPCC_PHYS_BASE        0x00406000ULL
#define IPCC_SEND_ID_OFF      0x000Cu
#define IPCC_ADSP_GLINK_KICK  0x00030000u  /* client 3 (ADSP), signal 0 */

#define SPMI_CORE_PHYS        0x0C400000ULL
#define SPMI_CORE_SIZE        0x4000u
#define SPMI_CNFG_PHYS        0x0C42D000ULL
#define SPMI_CNFG_SIZE        0x1000u
#define SPMI_OBS_PHYS         0x0C440000ULL
#define SPMI_OBS_SIZE         0x8000u
#define SPMI_CHNLS_PHYS       0x0C500000ULL
#define SPMI_CHNL_STRIDE      0x1000ULL
#define PM8550B_PPID_TYPEC    0x72Bu
#define PM8550B_PPID_RPTR     0x7FDu

/* ---- GLINK Native Protocol Commands ---- */
#define GLINK_CMD_VERSION          0u
#define GLINK_CMD_VERSION_ACK      1u
#define GLINK_CMD_OPEN             2u
#define GLINK_CMD_CLOSE            3u
#define GLINK_CMD_OPEN_ACK         4u
#define GLINK_CMD_INTENT           5u
#define GLINK_CMD_RX_DONE          6u
#define GLINK_CMD_RX_INTENT_REQ    7u
#define GLINK_CMD_RX_INTENT_ACK    8u
#define GLINK_CMD_TX_DATA          9u
#define GLINK_CMD_CLOSE_ACK        11u
#define GLINK_CMD_TX_DATA_CONT     12u
#define GLINK_CMD_READ_NOTIF       13u
#define GLINK_CMD_RX_DONE_W_REUSE  14u
#define GLINK_CMD_SIGNALS          15u

#define GLINK_LOCAL_CID            1u   /* kept for the battery (PMIC_RTR) channel */
#define GLINK_MAX_REMOTE_INTENTS   192u
#define GLINK_LOCAL_INTENTS        8u
#define GLINK_LOCAL_INTENT_SIZE    512u
#define GLINK_RX_ASM_MAX           2048u

/* ---- Four GLINK channels share one TX/RX FIFO pair ---- */
#define GLINK_CH_PMIC              0u   /* "PMIC_RTR_ADSP_APPS"    — battery, existing path */
#define GLINK_CH_ADSP              1u   /* "adsp_apps"             — GPR / AudioReach */
#define GLINK_CH_IPCRTR            2u   /* "IPCRTR"                — QRTR / SSC QSH IMU */
#define GLINK_CH_FASTRPC           3u   /* "fastrpcglink-apps-dsp" — FastRPC sensors_pd */
#define GLINK_CH_COUNT             4u

#define FRPC_RXQ_SLOTS             16u
#define FRPC_RXQ_MAX               64u

/* Diagnostics are hard capped so a chatty or desynced ADSP cannot flush the battery log. */
#define GLINK_RX_TRACE_MAX         200u  /* "GLINK: rx cmd=..." lines per boot */
#define GLINK_RX_REJECT_MAX        20u   /* malformed / rejected frame lines per boot */
#define GLINK_HS_RETRY_LOG_MAX     20u   /* battery handshake retry lines per boot */
#define GLINK_INTENT_LOG_MAX       12u   /* remote intent advertisement lines PER CHANNEL */
#define GLINK_SEND_FAIL_CANDS      8u    /* candidates listed in one send-failure dump */
#define GLINK_FRAG_MIN_CHUNK       64u   /* smallest intent worth fragmenting a TX across */
#define ADSP_OPEN_MAX_ATTEMPTS     30u   /* audio OPEN attempts per boot, then give up */
#define IPCRTR_OPEN_MAX_ATTEMPTS   30u   /* IPCRTR OPEN attempts per boot, then give up */
#define FASTRPC_OPEN_MAX_ATTEMPTS  30u   /* FastRPC OPEN attempts per boot, then give up */

/* ---- GPR (AudioReach) over adsp_apps ----
 * Wire header (gpr.h): word0 = ver:4 | hdr_size:4 | pkt_size:24, then dest_domain,
 * src_domain, src_port @8, dest_port @12, token @16, opcode @20.  The ADSP side is
 * dest_domain=ADSP(2), src_domain=APPS(3) per include/dt-bindings/soc/qcom,gpr.h.
 */
#define GPR_DOMAIN_ADSP            2u
#define GPR_DOMAIN_APPS            3u
#define GPR_HDR_LEN                24u
#define GPR_IBASIC_RSP_RESULT      0x02001005u
/* APM/PRM parameter ids live in their own id space (param_id = module<<16 | param);
 * a response payload word in this range is a parameter identifier, not a status. */
#define GPR_PARAM_ID_BASE          0x08000000u
#define APM_CMD_GET_SPF_STATE      0x01001021u
#define APM_CMD_RSP_GET_SPF_STATE  0x02001007u
#define GPR_APM_PORT               1u
#define GPR_APPS_SRC_PORT          0x2000u
#define GPR_TIMEOUT_MS             2000u
#define GPR_SELF_TEST_TOKEN        0x77u
#define GLINK_MAX_TX_FRAME         (16u + TB710_GPR_MAX_PAYLOAD)

/* Compile-time check of the tb710audio ABI layout (both sides must agree byte for byte). */
_Static_assert(sizeof(TB710_GPR_SEND_REQ) == 20 + TB710_GPR_MAX_PAYLOAD, "GPR_SEND_REQ ABI");
_Static_assert(sizeof(TB710_GPR_SEND_RSP) == 16 + TB710_GPR_MAX_PAYLOAD, "GPR_SEND_RSP ABI");
_Static_assert(sizeof(TB710_ADSP_STATE_RSP) == 20, "ADSP_STATE_RSP ABI");

/* ---- PMIC GLINK BATTMGR Protocol (Owner 0x800A, Read-Only GETs) ---- */
#define PMIC_GLINK_OWNER_BATTMGR   0x800Au
#define PMIC_GLINK_TYPE_REQ_RESP   1u
#define BATTMGR_BAT_PROPERTY_GET   0x30u
#define BATTMGR_USB_PROPERTY_GET   0x32u
#define BATTMGR_USB_PROPERTY_SET   0x33u

/* Battery properties (opcode 0x30) */
#define BATT_PROP_STATUS           0u   /* 1=charging, 2=discharging, 3=not charging, 4=full */
#define BATT_PROP_HEALTH           1u
#define BATT_PROP_PRESENT          2u
#define BATT_PROP_CAPACITY         4u   /* 0..10000 (0.01 %) */
#define BATT_PROP_VOLT_OCV         6u   /* uV */
#define BATT_PROP_VOLT_NOW         7u   /* uV */
#define BATT_PROP_VOLT_MAX         8u   /* uV */
#define BATT_PROP_CURR_NOW         9u   /* signed uA (TB710FU: negative = charging) */
#define BATT_PROP_TEMP             12u  /* 0.01 degC */
#define BATT_PROP_CHG_COUNTER      14u  /* uAh */
#define BATT_PROP_CYCLE_COUNT      15u
#define BATT_PROP_CHG_FULL_DESIGN  16u  /* uAh */
#define BATT_PROP_CHG_FULL         17u  /* uAh */
#define BATT_PROP_TTE_AVG          20u  /* seconds */

/* USB properties (opcode 0x32 GET / 0x33 SET) */
#define USB_PROP_ONLINE            0u
#define USB_PROP_VOLT_NOW          1u   /* uV */
#define USB_PROP_CURR_NOW          3u   /* uA */
#define USB_PROP_CURR_MAX          4u   /* uA */
#define USB_PROP_INPUT_CURR_LIMIT  5u   /* uA (writable via opcode 0x33) */
#define USB_PROP_ADAP_TYPE         6u   /* ADSP adapter type enum */

#define TB710_DEFAULT_USB_ICL_UA   2000000u  /* 2.0 A safe default when ADSP falls back to SDP */
#define TB710_MAX_USB_ICL_UA       3000000u  /* 3.0 A hard cap */

/* ---- TB710FU Battery Pack Defaults ---- */
#define TB710_BATT_TAG             1u
#define TB710_NOMINAL_MV           3890u  /* Single-cell Li-Ion nominal voltage (mV) */
#define TB710_DESIGN_MAH           8860u  /* Lenovo TB710FU 8860 mAh pack */
#define TB710_DESIGN_MWH           ((TB710_DESIGN_MAH * TB710_NOMINAL_MV) / 1000u) /* 34465 mWh */
#define TB710_POLL_INTERVAL_MS       3000u
#define TB710_SLEEP_POLL_INTERVAL_MS 30000u

static const GUID kBattGuidConsoleDisplayState = {
    0x6FE69556u, 0x704Au, 0x47A0u, { 0x8Fu, 0x24u, 0xC2u, 0x8Du, 0x93u, 0x6Fu, 0xDAu, 0x47u }
};

/* Freestanding memcpy/memset */
void *memcpy(void *dst, const void *src, size_t n) {
    UCHAR *d = (UCHAR *)dst;
    const UCHAR *s = (const UCHAR *)src;
    for (size_t i = 0; i < n; i++) d[i] = s[i];
    return dst;
}
void *memset(void *dst, int v, size_t n) {
    UCHAR *d = (UCHAR *)dst;
    for (size_t i = 0; i < n; i++) d[i] = (UCHAR)v;
    return dst;
}

/* ---- Minimal Kernel Log Buffer (flushed to C:\Windows\tb710batt.log) ---- */
#define LOG_BUF_CAP 16384u

typedef struct _REM_INTENT {
    ULONG  Id;
    ULONG  Size;
    USHORT Cid;   /* remote channel that advertised this intent */
    UCHAR  Free;
    UCHAR  Valid;
} REM_INTENT;

/* Per-channel GLINK state; both channels ride the same TX/RX FIFO pair. */
typedef struct _GLINK_CH {
    USHORT Lcid;
    USHORT Rcid;
    ULONG  OpenSent;
    ULONG  OpenAcked;
    ULONG  RemoteOpen;
    ULONG  Ready;
    ULONG  LocalIntentsOffered;
    ULONG  IntentReqSent;
    ULONG  IntentLogLines;   /* 'GLINK: intent ...' lines emitted, capped per channel */
} GLINK_CH;

typedef struct _TB_BATT_EXT {
    PDEVICE_OBJECT Fdo;
    PDEVICE_OBJECT Pdo;
    PDEVICE_OBJECT LowerDevice;
    PVOID          ClassHandle;

    KSPIN_LOCK     Lock;
    KEVENT         StopEvent;
    KEVENT         WakeEvent;
    PVOID          PowerCbReg;
    volatile LONG  DisplayOff;
    PVOID          WorkerThread;
    volatile LONG  Stopping;
    ULONG          FrpcIdlePolls;

    /* Mapped hardware regions */
    PUCHAR         SmemPart;
    ULONG          SmemPartOff;
    ULONG          SmemPartSize;
    volatile ULONG *HwLock3;
    volatile ULONG *IpccBase;
    volatile ULONG *SpmiCore;
    volatile ULONG *SpmiCnfg;
    volatile ULONG *SpmiObs;
    volatile ULONG *SpmiRptrCh;
    ULONG          RptrApid;
    ULONG          RptrState;        /* 0=unknown, 1=host, 2=released */
    KMUTEX         PmicMutex;

    volatile ULONG *GlinkDesc;   /* item 478: [0]=tx_tail [1]=tx_head [2]=rx_tail [3]=rx_head */
    volatile UCHAR *GlinkTx;     /* item 479 */
    volatile UCHAR *GlinkRx;     /* item 480 */
    ULONG          TxSize;
    ULONG          TxMask;
    ULONG          RxSize;
    ULONG          RxMask;

    /* GLINK protocol state (all of it guarded by Lock, which also serializes the TX FIFO) */
    GLINK_CH       Chan[GLINK_CH_COUNT];
    ULONG          OwnTx;
    ULONG          OwnRx;
    ULONG          VerSent;
    ULONG          VerAcked;
    ULONG          NextLocalIntentId;
    REM_INTENT     RemoteIntents[GLINK_MAX_REMOTE_INTENTS];

    UCHAR          RxAsm[GLINK_RX_ASM_MAX];
    ULONG          RxAsmLen;
    USHORT         RxAsmCid;
    UCHAR          LastMsg[GLINK_RX_ASM_MAX];
    ULONG          LastMsgLen;
    ULONG          LastMsgSeq;

    /* GPR: one outstanding request, one response slot (same shape as LastMsg) */
    KMUTEX         GprMutex;
    ULONG          GprRspValid;
    ULONG          GprRspOpcode;
    ULONG          GprRspStatus;
    ULONG          GprRspLen;
    UCHAR          GprRspPayload[TB710_GPR_MAX_PAYLOAD];
    ULONG          GprTxPackets;
    ULONG          GprRxPackets;
    ULONG          GprRxDropped;
    ULONG          SelfTestGpr;

    /* IPCRTR (QRTR + QMI SNS_CLIENT_SVC 400) IMU state */
    KMUTEX         IpcTxMutex;
    TB_IPCRTR_IMU  IpcImu;
    ULONG          EnableIpcrtr;      /* Parameters\EnableIpcrtr, default 1 */
    ULONG          IpcrtrOpenAttempts;
    ULONG          IpcrtrGaveUp;
    ULONG          IpcMilestoneMask;

    /* FastRPC (fastrpcglink-apps-dsp) transport for sensors_pd reverse tunnel */
    KMUTEX         FrpcTxMutex;
    ULONG          EnableFastRpc;     /* Parameters\EnableFastRpc, default 1 */
    ULONG          FastRpcOpenAttempts;
    ULONG          FastRpcGaveUp;
    ULONG          FrpcTxPackets;
    ULONG          FrpcRxPackets;
    ULONG          FrpcRxDropped;
    ULONG          FrpcRxHead;
    ULONG          FrpcRxTail;
    ULONG          FrpcRxLen[FRPC_RXQ_SLOTS];
    UCHAR          FrpcRxData[FRPC_RXQ_SLOTS][FRPC_RXQ_MAX];

    /* Bring-up gates, read once in TbBattAddDevice (registry, PASSIVE_LEVEL). */
    ULONG          EnableAdspApps;    /* Parameters\EnableAdspApps, default 0 = battery only */
    ULONG          RxTrace;           /* Parameters\RxTrace, default 1 = bounded frame trace */
    ULONG          TargetUsbIclUa;    /* Parameters\TargetUsbIclUa, default 2000000 uA (0=off) */
    ULONG          ManageUsbRptr;     /* Parameters\ManageUsbRptr, default 0 = keep UEFI Host mode */
    ULONG          RxTraceLines;
    ULONG          RxRejectLines;
    ULONG          AdspOpenAttempts;
    ULONG          AdspGaveUp;
    ULONG          HandshakeRetries;
    ULONG          IclSetCooldown;
    ULONG          IclSetFailStreak;
    ULONG          PrevUsbOnline;

    /* S4 Hibernate suspend/resume GLINK re-sync state */
    volatile LONG  Suspended;
    volatile LONG  WasSleeping;
    volatile LONG  NeedReinit;
    volatile LONG  ForceNotify;
    ULONG          ReinitCount;

    ULONG          PollCount;
    ULONG          OkSamples;
    ULONG          FailSamples;
    ULONG          KickCount;

    /* Cached battery telemetry (protected by Lock) */
    BOOLEAN        HasValidData;
    ULONG          DesignCapacityMwh;
    ULONG          FullChargedCapacityMwh;
    ULONG          RemainingCapacityMwh;
    ULONG          VoltageMv;
    LONG           RateMw;
    ULONG          TempDeciK;
    ULONG          CycleCount;
    ULONG          TteSec;
    ULONG          PowerState;
    ULONG          SocPct;
    ULONG          RawStatus;
    ULONG          UsbOnline;
    ULONG          UsbVoltMv;
    LONG           CurrentMa;

    BOOLEAN        NotifyEnabled;
    BATTERY_NOTIFY Notify;

    /* Log ring (written only from worker thread at PASSIVE_LEVEL) */
    CHAR           LogBuf[LOG_BUF_CAP];
    ULONG          LogLen;
} TB_BATT_EXT, *PTB_BATT_EXT;

/* ---- Tiny formatting helpers (no CRT) ---- */
static VOID LogAppendStr(PTB_BATT_EXT Ext, PCSTR s) {
    while (*s && Ext->LogLen + 1 < LOG_BUF_CAP) {
        Ext->LogBuf[Ext->LogLen++] = *s++;
    }
    Ext->LogBuf[Ext->LogLen] = '\0';
}

static VOID LogAppendU32(PTB_BATT_EXT Ext, ULONG v) {
    CHAR tmp[16];
    int i = 0;
    if (v == 0) { tmp[i++] = '0'; }
    else { while (v && i < 15) { tmp[i++] = (CHAR)('0' + (v % 10u)); v /= 10u; } }
    while (i > 0 && Ext->LogLen + 1 < LOG_BUF_CAP) {
        Ext->LogBuf[Ext->LogLen++] = tmp[--i];
    }
    Ext->LogBuf[Ext->LogLen] = '\0';
}

static VOID LogAppendS32(PTB_BATT_EXT Ext, LONG v) {
    if (v < 0) {
        LogAppendStr(Ext, "-");
        LogAppendU32(Ext, (ULONG)(-(LONGLONG)v));
    } else {
        LogAppendU32(Ext, (ULONG)v);
    }
}

static VOID LogAppendHex(PTB_BATT_EXT Ext, ULONG v) {
    static const CHAR hex[] = "0123456789ABCDEF";
    LogAppendStr(Ext, "0x");
    for (int sh = 28; sh >= 0; sh -= 4) {
        if (Ext->LogLen + 1 < LOG_BUF_CAP) {
            Ext->LogBuf[Ext->LogLen++] = hex[(v >> sh) & 0xFu];
        }
    }
    Ext->LogBuf[Ext->LogLen] = '\0';
}

static VOID LogFlushFile(PTB_BATT_EXT Ext) {
    UNICODE_STRING path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE h = NULL;
    RtlInitUnicodeString(&path, L"\\??\\C:\\Windows\\tb710batt.log");
    InitObjAttr(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE);
    memset(&iosb, 0, sizeof(iosb));
    NTSTATUS st = ZwCreateFile(
        &h, GENERIC_WRITE | SYNCHRONIZE, &oa, &iosb, NULL,
        FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OVERWRITE_IF,
        FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
    if (NT_SUCCESS(st) && h) {
        LARGE_INTEGER off;
        off.QuadPart = 0;
        ZwWriteFile(h, NULL, NULL, NULL, &iosb, Ext->LogBuf, Ext->LogLen, &off, NULL);
        ZwClose(h);
    }
}

static VOID SleepMs(ULONG ms) {
    LARGE_INTEGER iv;
    iv.QuadPart = -((LONGLONG)ms * 10000LL);
    KeDelayExecutionThread(KernelMode, FALSE, &iv);
}

static ULONG ElapsedMs(LARGE_INTEGER start, LARGE_INTEGER freq) {
    if (freq.QuadPart <= 0) return 0u;
    LARGE_INTEGER curFreq;
    LARGE_INTEGER now = KeQueryPerformanceCounter(&curFreq);
    LONGLONG diff = now.QuadPart - start.QuadPart;
    if (diff <= 0) return 0u;
    return (ULONG)(((ULONGLONG)diff * 1000ULL) / (ULONGLONG)freq.QuadPart);
}

static PVOID MapPhys(ULONGLONG phys, SIZE_T len, ULONG prot) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return MmMapIoSpaceEx(pa, len, prot);
}

static USHORT RdU16(const volatile UCHAR *p) {
    return (USHORT)((USHORT)p[0] | ((USHORT)p[1] << 8));
}
static ULONG RdU32(const volatile UCHAR *p) {
    return (ULONG)p[0] | ((ULONG)p[1] << 8) | ((ULONG)p[2] << 16) | ((ULONG)p[3] << 24);
}
static VOID WrU16(volatile UCHAR *p, USHORT v) {
    p[0] = (UCHAR)(v & 0xFFu);
    p[1] = (UCHAR)((v >> 8) & 0xFFu);
}
static VOID WrU32(volatile UCHAR *p, ULONG v) {
    p[0] = (UCHAR)(v & 0xFFu);
    p[1] = (UCHAR)((v >> 8) & 0xFFu);
    p[2] = (UCHAR)((v >> 16) & 0xFFu);
    p[3] = (UCHAR)((v >> 24) & 0xFFu);
}

/* ---- SMEM Partition & Item Discovery / Safe Allocation ---- */
static BOOLEAN HwLockAcquire(volatile ULONG *lockReg) {
    if (!lockReg) return FALSE;
    for (ULONG i = 0; i < 2000; i++) {
        *lockReg = TCSR_APPS_PROC_ID;
        KeMemoryBarrier();
        if (*lockReg == TCSR_APPS_PROC_ID) return TRUE;
        KeStallExecutionProcessor(50);
    }
    return FALSE;
}

static VOID HwLockRelease(volatile ULONG *lockReg) {
    if (!lockReg) return;
    KeMemoryBarrier();
    if (*lockReg == TCSR_APPS_PROC_ID) {
        *lockReg = 0u;
        KeMemoryBarrier();
    }
}

static BOOLEAN SmemFindItem(const volatile UCHAR *part, ULONG partSize, ULONG itemId, ULONG *outOff, ULONG *outLen) {
    if (!part || partSize < 0x1000u) return FALSE;
    KeMemoryBarrier();
    if (RdU32(part) != SMEM_PRT_MAGIC) return FALSE;
    ULONG freeU = RdU32(part + 12);
    if (freeU < 32u || freeU > partSize) return FALSE;

    ULONG at = 32u;
    for (ULONG guard = 0; guard < 512u && at + 16u <= freeU; guard++) {
        if (RdU16(part + at) != SMEM_CANARY) return FALSE;
        ULONG id = RdU16(part + at + 2);
        ULONG sz = RdU32(part + at + 4);
        ULONG padData = RdU16(part + at + 8);
        ULONG padHdr = RdU16(part + at + 10);
        if (sz == 0 || sz > partSize || padData >= sz || padHdr > 64u) return FALSE;
        if (at + 16u + padHdr + sz > freeU) return FALSE;
        ULONG dataOff = at + 16u + padHdr;
        if (id == itemId) {
            *outOff = dataOff;
            *outLen = sz - padData;
            return TRUE;
        }
        at = dataOff + sz;
    }
    return FALSE;
}

static BOOLEAN SmemAllocOrFindItem(PTB_BATT_EXT Ext, ULONG itemId, ULONG reqSize, ULONG *outOff, ULONG *outLen) {
    if (SmemFindItem(Ext->SmemPart, Ext->SmemPartSize, itemId, outOff, outLen)) {
        return TRUE;
    }
    if (!HwLockAcquire(Ext->HwLock3)) {
        LogAppendStr(Ext, "SMEM hwlock timeout\r\n");
        return FALSE;
    }
    BOOLEAN ok = FALSE;
    if (SmemFindItem(Ext->SmemPart, Ext->SmemPartSize, itemId, outOff, outLen)) {
        ok = TRUE;
        goto unlock;
    }
    volatile UCHAR *part = Ext->SmemPart;
    if (RdU32(part) != SMEM_PRT_MAGIC) goto unlock;
    ULONG freeU = RdU32(part + 12);
    ULONG freeC = RdU32(part + 16);
    ULONG alignedSz = (reqSize + 7u) & ~7u;
    ULONG totalAlloc = 16u + alignedSz;
    if (freeU < 32u || freeU > Ext->SmemPartSize || freeC > Ext->SmemPartSize) goto unlock;
    if (freeU + totalAlloc > freeC) goto unlock;

    /* Zero payload first, then write entry header, barrier, advance offset_free_uncached */
    ULONG dataOff = freeU + 16u;
    for (ULONG i = 0; i < alignedSz; i++) part[dataOff + i] = 0;
    WrU16(part + freeU + 0, SMEM_CANARY);
    WrU16(part + freeU + 2, (USHORT)itemId);
    WrU32(part + freeU + 4, alignedSz);
    WrU16(part + freeU + 8, (USHORT)(alignedSz - reqSize));
    WrU16(part + freeU + 10, 0u);
    WrU32(part + freeU + 12, 0u);
    KeMemoryBarrier();
    WrU32(part + 12, freeU + totalAlloc);
    KeMemoryBarrier();
    *outOff = dataOff;
    *outLen = reqSize;
    ok = TRUE;

unlock:
    HwLockRelease(Ext->HwLock3);
    return ok;
}

static BOOLEAN SmemInit(PTB_BATT_EXT Ext) {
    PUCHAR toc = (PUCHAR)MapPhys(SMEM_PHYS_BASE + SMEM_TOC_OFFSET, 0x1000u, PAGE_READONLY | PAGE_NOCACHE);
    if (!toc) {
        LogAppendStr(Ext, "SMEM: MapPhys TOC failed\r\n");
        return FALSE;
    }
    KeMemoryBarrier();
    ULONG magic = RdU32(toc);
    ULONG ver   = RdU32(toc + 4);
    ULONG num   = RdU32(toc + 8);
    LogAppendStr(Ext, "SMEM TOC: magic="); LogAppendHex(Ext, magic);
    LogAppendStr(Ext, " ver="); LogAppendU32(Ext, ver);
    LogAppendStr(Ext, " entries="); LogAppendU32(Ext, num);
    LogAppendStr(Ext, "\r\n");

    ULONG foundOff = 0, foundSize = 0;
    if (magic == SMEM_TOC_MAGIC && ver == 1u && num > 0 && num <= 64u) {
        for (ULONG i = 0; i < num; i++) {
            const UCHAR *e = toc + 32u + 48u * i;
            ULONG off = RdU32(e + 0);
            ULONG sz  = RdU32(e + 4);
            USHORT h0 = RdU16(e + 12);
            USHORT h1 = RdU16(e + 14);
            if (((h0 == 0u && h1 == 2u) || (h0 == 2u && h1 == 0u)) &&
                off >= 0x1000u && sz >= 0x10000u && off + sz <= SMEM_TOC_OFFSET) {
                foundOff = off;
                foundSize = sz;
                break;
            }
        }
    }
    MmUnmapIoSpace(toc, 0x1000u);

    if (!foundOff || !foundSize) {
        LogAppendStr(Ext, "SMEM: AP<->ADSP partition not found in TOC\r\n");
        return FALSE;
    }
    Ext->SmemPartOff = foundOff;
    Ext->SmemPartSize = foundSize;
    LogAppendStr(Ext, "SMEM AP<->ADSP part: off="); LogAppendHex(Ext, foundOff);
    LogAppendStr(Ext, " size="); LogAppendHex(Ext, foundSize);
    LogAppendStr(Ext, "\r\n");

    Ext->SmemPart = (PUCHAR)MapPhys(SMEM_PHYS_BASE + foundOff, foundSize, PAGE_READWRITE | PAGE_NOCACHE);
    Ext->HwLock3  = (volatile ULONG *)MapPhys(TCSR_HWLOCK3_PHYS, 0x1000u, PAGE_READWRITE | PAGE_NOCACHE);
    Ext->IpccBase = (volatile ULONG *)MapPhys(IPCC_PHYS_BASE, 0x1000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (!Ext->SmemPart || !Ext->HwLock3 || !Ext->IpccBase) {
        LogAppendStr(Ext, "SMEM: MapPhys part/hwlock/ipcc failed\r\n");
        return FALSE;
    }
    Ext->SpmiCore = (volatile ULONG *)MapPhys(SPMI_CORE_PHYS, SPMI_CORE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    Ext->SpmiCnfg = (volatile ULONG *)MapPhys(SPMI_CNFG_PHYS, SPMI_CNFG_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    Ext->SpmiObs  = (volatile ULONG *)MapPhys(SPMI_OBS_PHYS, SPMI_OBS_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    Ext->RptrApid = 0xFFFFFFFFu;
    if (Ext->SpmiCore && Ext->SpmiCnfg && ((Ext->SpmiCore[0] & 0xF0000000u) == 0x70000000u)) {
        for (ULONG apid = 0u; apid < 1024u; apid++) {
            ULONG raw   = Ext->SpmiCore[(0x2000u / 4u) + apid];
            ULONG owner = Ext->SpmiCnfg[apid] & 0x7u;
            if ((((raw >> 8) & 0xFFFu) == PM8550B_PPID_RPTR) &&
                ((raw & (1u << 24)) != 0u) && (owner == 0u)) {
                Ext->RptrApid = apid;
                Ext->SpmiRptrCh = (volatile ULONG *)MapPhys(
                    SPMI_CHNLS_PHYS + SPMI_CHNL_STRIDE * (ULONGLONG)apid,
                    0x1000u, PAGE_READWRITE | PAGE_NOCACHE);
                break;
            }
        }
    }
    LogAppendStr(Ext, "SPMI rptr(0x7FD): apid=");
    if (Ext->RptrApid != 0xFFFFFFFFu) LogAppendU32(Ext, Ext->RptrApid);
    else LogAppendStr(Ext, "none");
    LogAppendStr(Ext, " ch="); LogAppendU32(Ext, Ext->SpmiRptrCh ? 1u : 0u);
    LogAppendStr(Ext, "\r\n");

    ULONG dOff = 0, dLen = 0, txOff = 0, txLen = 0, rxOff = 0, rxLen = 0;
    if (!SmemAllocOrFindItem(Ext, SMEM_ITEM_GLINK_DESC, 32u, &dOff, &dLen) || dLen < 16u) {
        LogAppendStr(Ext, "SMEM: failed to locate/alloc item 478 (desc)\r\n");
        return FALSE;
    }
    if (!SmemAllocOrFindItem(Ext, SMEM_ITEM_GLINK_TX, GLINK_FIFO_SIZE, &txOff, &txLen) ||
        txLen < 1024u || (txLen & (txLen - 1u)) != 0u) {
        LogAppendStr(Ext, "SMEM: failed to locate/alloc item 479 (tx fifo)\r\n");
        return FALSE;
    }

    Ext->GlinkDesc = (volatile ULONG *)(Ext->SmemPart + dOff);
    Ext->GlinkTx   = (volatile UCHAR *)(Ext->SmemPart + txOff);
    Ext->TxSize    = txLen;
    Ext->TxMask    = txLen - 1u;

    if (SmemFindItem(Ext->SmemPart, Ext->SmemPartSize, SMEM_ITEM_GLINK_RX, &rxOff, &rxLen) &&
        rxLen >= 1024u && (rxLen & (rxLen - 1u)) == 0u) {
        Ext->GlinkRx = (volatile UCHAR *)(Ext->SmemPart + rxOff);
        Ext->RxSize  = rxLen;
        Ext->RxMask  = rxLen - 1u;
    }

    KeMemoryBarrier();
    ULONG d0 = Ext->GlinkDesc[0], d1 = Ext->GlinkDesc[1], d2 = Ext->GlinkDesc[2], d3 = Ext->GlinkDesc[3];
    Ext->OwnTx = d1 & Ext->TxMask;
    Ext->OwnRx = (Ext->GlinkRx) ? (d2 & Ext->RxMask) : 0u;
    Ext->NextLocalIntentId = 1u;
    Ext->Chan[GLINK_CH_PMIC].Lcid = GLINK_LOCAL_CID;
    Ext->Chan[GLINK_CH_ADSP].Lcid = GLINK_LOCAL_CID + 1u;
    Ext->Chan[GLINK_CH_IPCRTR].Lcid = GLINK_LOCAL_CID + 2u;
    Ext->Chan[GLINK_CH_FASTRPC].Lcid = GLINK_LOCAL_CID + 3u;

    LogAppendStr(Ext, "GLINK items: desc="); LogAppendHex(Ext, dOff);
    LogAppendStr(Ext, " tx="); LogAppendHex(Ext, txOff);
    LogAppendStr(Ext, "("); LogAppendU32(Ext, txLen);
    LogAppendStr(Ext, ") rx="); LogAppendHex(Ext, rxOff);
    LogAppendStr(Ext, "("); LogAppendU32(Ext, rxLen);
    LogAppendStr(Ext, ") D=["); LogAppendU32(Ext, d0);
    LogAppendStr(Ext, ","); LogAppendU32(Ext, d1);
    LogAppendStr(Ext, ","); LogAppendU32(Ext, d2);
    LogAppendStr(Ext, ","); LogAppendU32(Ext, d3);
    LogAppendStr(Ext, "]\r\n");
    return TRUE;
}

static VOID GlinkKick(PTB_BATT_EXT Ext) {
    if (!Ext->IpccBase) return;
    KeMemoryBarrier();
    Ext->IpccBase[IPCC_SEND_ID_OFF / 4u] = IPCC_ADSP_GLINK_KICK;
    KeMemoryBarrier();
    Ext->KickCount++;
}

/* Caller holds Ext->Lock: one TX FIFO is shared by both channels, so a TX_DATA
 * header and its payload must never interleave with the other channel's send. */
static BOOLEAN GlinkSendFrame(PTB_BATT_EXT Ext, const UCHAR *frame, ULONG len) {
    if (!Ext->GlinkDesc || !Ext->GlinkTx) return FALSE;
    ULONG aligned = (len + 7u) & ~7u;
    if (aligned > GLINK_MAX_TX_FRAME) return FALSE;

    KeMemoryBarrier();
    ULONG tail = Ext->GlinkDesc[0] & Ext->TxMask;
    ULONG head = Ext->OwnTx & Ext->TxMask;
    ULONG used = (head - tail) & Ext->TxMask;
    ULONG avail = Ext->TxSize - 1u - used;
    if (avail < aligned + 8u) return FALSE;

    for (ULONG i = 0; i < aligned; i++) {
        UCHAR b = (i < len) ? frame[i] : 0u;
        Ext->GlinkTx[(head + i) & Ext->TxMask] = b;
    }
    KeMemoryBarrier();
    head = (head + aligned) & Ext->TxMask;
    Ext->OwnTx = head;
    Ext->GlinkDesc[1] = head;
    KeMemoryBarrier();
    GlinkKick(Ext);
    return TRUE;
}

/* Caller holds Ext->Lock. */
static BOOLEAN GlinkSendCmd8(PTB_BATT_EXT Ext, USHORT cmd, USHORT p1, ULONG p2) {
    UCHAR f[8];
    WrU16(f + 0, cmd);
    WrU16(f + 2, p1);
    WrU32(f + 4, p2);
    return GlinkSendFrame(Ext, f, 8u);
}

/* Caller holds Ext->Lock. */
static BOOLEAN GlinkOfferLocalIntent(PTB_BATT_EXT Ext, ULONG chIdx, ULONG sz) {
    GLINK_CH *ch = &Ext->Chan[chIdx];
    UCHAR f[16];
    ULONG id = Ext->NextLocalIntentId++;
    if (id == 0u) id = Ext->NextLocalIntentId++;
    WrU16(f + 0, GLINK_CMD_INTENT);
    WrU16(f + 2, ch->Lcid);
    WrU32(f + 4, 1u);
    WrU32(f + 8, sz);
    WrU32(f + 12, id);
    if (GlinkSendFrame(Ext, f, 16u)) {
        ch->LocalIntentsOffered++;
        return TRUE;
    }
    return FALSE;
}

/* Advertise our full set of local RX intents for one channel (the baked-in cap).
 * Caller holds Ext->Lock. */
static VOID GlinkOfferIntents(PTB_BATT_EXT Ext, ULONG chIdx) {
    GLINK_CH *ch = &Ext->Chan[chIdx];
    ULONG sz = (chIdx == GLINK_CH_IPCRTR) ? GLINK_RX_ASM_MAX : GLINK_LOCAL_INTENT_SIZE;
    while (ch->LocalIntentsOffered < GLINK_LOCAL_INTENTS) {
        if (!GlinkOfferLocalIntent(Ext, chIdx, sz)) break;
    }
}

static const char *const GlinkChannelName[GLINK_CH_COUNT] = {
    "PMIC_RTR_ADSP_APPS",
    "adsp_apps",
    "IPCRTR",
    "fastrpcglink-apps-dsp",
};

/* GLINK OPEN carries the name with or without its trailing NUL. */
static ULONG GlinkChannelByName(const UCHAR *b, ULONG n) {
    for (ULONG c = 0; c < GLINK_CH_COUNT; c++) {
        const char *t = GlinkChannelName[c];
        ULONG tl = 0;
        while (t[tl]) tl++;
        if (n != tl && !(n == tl + 1u && b[tl] == 0)) continue;
        ULONG i = 0;
        while (i < tl && b[i] == (UCHAR)t[i]) i++;
        if (i == tl) return c;
    }
    return GLINK_CH_COUNT;
}

static ULONG GlinkChannelByRcid(PTB_BATT_EXT Ext, USHORT rcid) {
    for (ULONG c = 0; c < GLINK_CH_COUNT; c++) {
        if (Ext->Chan[c].RemoteOpen && rcid == Ext->Chan[c].Rcid) return c;
    }
    return GLINK_CH_COUNT;
}

/* Caller holds Ext->Lock. */
static VOID GlinkSendOpen(PTB_BATT_EXT Ext, ULONG chIdx) {
    GLINK_CH *ch = &Ext->Chan[chIdx];
    if (ch->OpenSent) return;
    const char *nm = GlinkChannelName[chIdx];
    ULONG nlen = 0;
    while (nm[nlen]) nlen++;
    nlen++;                                  /* include the trailing NUL */
    UCHAR f[32];
    memset(f, 0, sizeof(f));
    WrU16(f + 0, GLINK_CMD_OPEN);
    WrU16(f + 2, ch->Lcid);
    WrU32(f + 4, nlen);
    memcpy(f + 8, nm, nlen);
    if (GlinkSendFrame(Ext, f, 8u + ((nlen + 7u) & ~7u))) {
        ch->OpenSent = 1u;
        LogAppendStr(Ext, "GLINK: sent OPEN ");
        LogAppendStr(Ext, nm);
        LogAppendStr(Ext, " lcid=");
        LogAppendU32(Ext, ch->Lcid);
        LogAppendStr(Ext, "\r\n");
    }
}

static VOID GlinkEnsureRxFifo(PTB_BATT_EXT Ext) {
    if (!Ext->GlinkDesc || Ext->GlinkRx) return;
    ULONG rxOff = 0, rxLen = 0;
    if (SmemFindItem(Ext->SmemPart, Ext->SmemPartSize, SMEM_ITEM_GLINK_RX, &rxOff, &rxLen) &&
        rxLen >= 1024u && (rxLen & (rxLen - 1u)) == 0u) {
        Ext->GlinkRx = (volatile UCHAR *)(Ext->SmemPart + rxOff);
        Ext->RxSize  = rxLen;
        Ext->RxMask  = rxLen - 1u;
        KeMemoryBarrier();
        Ext->OwnRx   = Ext->GlinkDesc[2] & Ext->RxMask;
        LogAppendStr(Ext, "GLINK: late RX fifo 480 found off=");
        LogAppendHex(Ext, rxOff);
        LogAppendStr(Ext, "\r\n");
    }
}

static VOID GlinkReadRing(PTB_BATT_EXT Ext, ULONG pos, UCHAR *dst, ULONG len) {
    for (ULONG i = 0; i < len; i++) {
        dst[i] = Ext->GlinkRx[(pos + i) & Ext->RxMask];
    }
}

/* ---- Bounded RX diagnostics (temporary; Parameters\RxTrace=0 silences the frame trace) ----
 * One line per received frame, hard capped at GLINK_RX_TRACE_MAX for the whole boot, so a
 * lively ADSP cannot push the battery samples out of the 16 KB log ring. */
static VOID GlinkTraceRxFrame(PTB_BATT_EXT Ext, USHORT cmd, USHORT p1, ULONG p2,
                              ULONG avail, ULONG pos) {
    if (!Ext->RxTrace || Ext->RxTraceLines >= GLINK_RX_TRACE_MAX) return;

    /* Which channel the frame belongs to depends on the command: p1 is the *sender's* cid
     * (our rcid) for data/intent/done frames, our own cid (lcid) for OPEN_ACK/CLOSE_ACK, a
     * channel name for OPEN and a protocol version for VERSION/VERSION_ACK. */
    ULONG ch = GLINK_CH_COUNT;
    switch (cmd) {
    case GLINK_CMD_OPEN: {
        ULONG nameLen = p2 & 0xFFFFu;
        if (nameLen > 0u && nameLen <= 64u && avail >= 8u + ((nameLen + 7u) & ~7u)) {
            UCHAR nm[68];
            memset(nm, 0, sizeof(nm));
            GlinkReadRing(Ext, pos + 8u, nm, nameLen);
            ch = GlinkChannelByName(nm, nameLen);
        }
        break;
    }
    case GLINK_CMD_OPEN_ACK:
    case GLINK_CMD_CLOSE_ACK:
        for (ULONG c = 0; c < GLINK_CH_COUNT; c++) {
            if (Ext->Chan[c].Lcid == p1) ch = c;
        }
        break;
    case GLINK_CMD_VERSION:
    case GLINK_CMD_VERSION_ACK:
    case GLINK_CMD_SIGNALS:
    case GLINK_CMD_READ_NOTIF:
        break;                        /* not a channel carry */
    default:
        ch = GlinkChannelByRcid(Ext, p1);
        break;
    }

    Ext->RxTraceLines++;
    LogAppendStr(Ext, "GLINK: rx cmd=");
    LogAppendU32(Ext, cmd);
    LogAppendStr(Ext, " p1=");
    LogAppendU32(Ext, p1);
    LogAppendStr(Ext, " p2=");
    LogAppendU32(Ext, p2);
    LogAppendStr(Ext, " ch=");
    if (ch < GLINK_CH_COUNT) LogAppendU32(Ext, ch); else LogAppendStr(Ext, "x");
    LogAppendStr(Ext, "\r\n");
}

/* A frame we refuse to dispatch. `why`: 1 OPEN name length, 2 INTENT count, 3 TX_DATA
 * length, 4 RX assembly overflow, 5 unknown channel name, 6 channel disabled by registry,
 * 7 unknown rcid, 8 TX_DATA for an unknown channel. */
static VOID GlinkTraceReject(PTB_BATT_EXT Ext, BOOLEAN malformed, USHORT cmd, USHORT p1,
                             ULONG p2, ULONG why) {
    if (Ext->RxRejectLines >= GLINK_RX_REJECT_MAX) return;
    Ext->RxRejectLines++;
    LogAppendStr(Ext, malformed ? "GLINK: rx malformed cmd=" : "GLINK: rx reject cmd=");
    LogAppendU32(Ext, cmd);
    LogAppendStr(Ext, " p1=");
    LogAppendU32(Ext, p1);
    LogAppendStr(Ext, " p2=");
    LogAppendU32(Ext, p2);
    LogAppendStr(Ext, " why=");
    LogAppendU32(Ext, why);
    LogAppendStr(Ext, "\r\n");
}

/* GPR response arrives on adsp_apps; keep one response slot (one request outstanding). */
static VOID GprOnPacket(PTB_BATT_EXT Ext, const UCHAR *buf, ULONG len) {
    Ext->GprRxPackets++;
    if (len < GPR_HDR_LEN) {
        Ext->GprRxDropped++;
        return;
    }
    ULONG hdrWords = (RdU32(buf) >> 4) & 0xFu;
    ULONG hdrBytes = hdrWords * 4u;
    if (hdrBytes < GPR_HDR_LEN || hdrBytes > len) hdrBytes = GPR_HDR_LEN;

    const UCHAR *pay = buf + hdrBytes;
    ULONG plen = len - hdrBytes;
    Ext->GprRspOpcode = RdU32(buf + 20);
    Ext->GprRspStatus = 0u;
    if (plen >= 4u) {
        /* Three payload shapes come back on this firmware:
         *   IBASIC_RSP_RESULT     {acked opcode, status}   -> status at pay+4
         *   PRM_*_RSP (etc.)      {param_id, status}       -> pay[0] is a PARAM_ID
         *                                                     (>= 0x08000000), status at pay+4
         *   APM_CMD_GET_SPF_STATE {state}                  -> state at pay+0
         * Reporting pay[0] as the status for the PRM shape turned an echoed parameter
         * id into an error, so key off the parameter-id space, not the opcode. */
        if (Ext->GprRspOpcode == GPR_IBASIC_RSP_RESULT && plen >= 8u) {
            Ext->GprRspStatus = RdU32(pay + 4);
        } else if (plen >= 8u && RdU32(pay) >= GPR_PARAM_ID_BASE) {
            Ext->GprRspStatus = RdU32(pay + 4);
        } else {
            Ext->GprRspStatus = RdU32(pay);
        }
    }
    ULONG cp = (plen > TB710_GPR_MAX_PAYLOAD) ? TB710_GPR_MAX_PAYLOAD : plen;
    if (cp) memcpy(Ext->GprRspPayload, pay, cp);
    Ext->GprRspLen = cp;
    Ext->GprRspValid = 1u;
}

/* Route a reassembled GLINK message by the sender's channel id (TX_DATA p1 == our rcid). */
static VOID GlinkDispatchMsg(PTB_BATT_EXT Ext, ULONG chIdx, const UCHAR *msg, ULONG len) {
    if (chIdx == GLINK_CH_ADSP) {
        GprOnPacket(Ext, msg, len);
        return;
    }
    if (chIdx == GLINK_CH_IPCRTR) {
        TbIpcOnQrtrPacket(&Ext->IpcImu, msg, len);
        return;
    }
    if (chIdx == GLINK_CH_FASTRPC) {
        Ext->FrpcRxPackets++;
        ULONG next = (Ext->FrpcRxHead + 1u) % FRPC_RXQ_SLOTS;
        if (next == Ext->FrpcRxTail || len == 0u || len > FRPC_RXQ_MAX) {
            Ext->FrpcRxDropped++;
        } else {
            Ext->FrpcRxLen[Ext->FrpcRxHead] = len;
            memcpy(Ext->FrpcRxData[Ext->FrpcRxHead], msg, len);
            Ext->FrpcRxHead = next;
        }
        return;
    }
    memcpy(Ext->LastMsg, msg, len);
    Ext->LastMsgLen = len;
    Ext->LastMsgSeq++;
}

/* Caller holds Ext->Lock. */
static VOID GlinkPollRxLocked(PTB_BATT_EXT Ext) {
    if (!Ext->GlinkDesc) return;
    GlinkEnsureRxFifo(Ext);
    if (!Ext->GlinkRx) return;

    KeMemoryBarrier();
    ULONG head = Ext->GlinkDesc[3] & Ext->RxMask;
    ULONG pos  = Ext->OwnRx & Ext->RxMask;
    BOOLEAN moved = FALSE;
    BOOLEAN needKick = FALSE;

    for (ULONG iter = 0; iter < 128u && pos != head; iter++) {
        ULONG avail = (head - pos) & Ext->RxMask;
        if (avail < 8u) break;

        UCHAR hdr[8];
        GlinkReadRing(Ext, pos, hdr, 8u);
        USHORT cmd = RdU16(hdr + 0);
        USHORT p1  = RdU16(hdr + 2);
        ULONG  p2  = RdU32(hdr + 4);
        ULONG  adv = 8u;

        GlinkTraceRxFrame(Ext, cmd, p1, p2, avail, pos);

        if (cmd == GLINK_CMD_OPEN) {
            ULONG nameLen = p2 & 0xFFFFu;
            adv = 8u + ((nameLen + 7u) & ~7u);
            if (avail < adv) break;
            if (nameLen == 0u || nameLen > 64u) {
                GlinkTraceReject(Ext, TRUE, cmd, p1, p2, 1u);
            } else {
                UCHAR nm[68];
                memset(nm, 0, sizeof(nm));
                GlinkReadRing(Ext, pos + 8u, nm, nameLen);
                ULONG ch = GlinkChannelByName(nm, nameLen);
                if (ch >= GLINK_CH_COUNT) {
                    GlinkTraceReject(Ext, FALSE, cmd, p1, p2, 5u);   /* unknown name */
                } else if (ch == GLINK_CH_ADSP && !Ext->EnableAdspApps) {
                    /* Opt-in channel: with the gate off we behave exactly like the old
                     * single-channel build, which did not know this name at all. */
                    GlinkTraceReject(Ext, FALSE, cmd, p1, p2, 6u);
                } else if (ch == GLINK_CH_IPCRTR && !Ext->EnableIpcrtr) {
                    GlinkTraceReject(Ext, FALSE, cmd, p1, p2, 6u);
                } else if (ch == GLINK_CH_FASTRPC && !Ext->EnableFastRpc) {
                    GlinkTraceReject(Ext, FALSE, cmd, p1, p2, 6u);
                } else {
                    Ext->Chan[ch].Rcid = p1;
                    Ext->Chan[ch].RemoteOpen = 1u;
                    LogAppendStr(Ext, "GLINK: remote OPEN ");
                    LogAppendStr(Ext, GlinkChannelName[ch]);
                    LogAppendStr(Ext, " rcid=");
                    LogAppendU32(Ext, p1);
                    LogAppendStr(Ext, "\r\n");
                    GlinkSendCmd8(Ext, GLINK_CMD_OPEN_ACK, p1, 0u);
                    if (ch != GLINK_CH_FASTRPC || Ext->Chan[GLINK_CH_PMIC].Ready) {
                        GlinkSendOpen(Ext, ch);
                    }
                    /* Actively opened channels advertise local intents once both sides
                     * have exchanged OPEN / OPEN_ACK. */
                    if ((ch == GLINK_CH_ADSP || ch == GLINK_CH_IPCRTR || ch == GLINK_CH_FASTRPC) &&
                        Ext->Chan[ch].OpenAcked) {
                        GlinkOfferIntents(Ext, ch);
                    }
                }
            }
        } else if (cmd == GLINK_CMD_INTENT) {
            ULONG cnt = p2;
            if (cnt > 64u) {
                GlinkTraceReject(Ext, TRUE, cmd, p1, p2, 2u);
                pos = head; moved = TRUE; break;
            }
            adv = 8u + 8u * cnt;
            if (avail < adv) break;
            ULONG ich = GlinkChannelByRcid(Ext, p1);
            if (ich < GLINK_CH_COUNT) {
                ULONG maxSz = 0u;
                /* Every (ch,size,id) the ADSP advertises, capped per channel: the size the
                 * ADSP really offers is the one thing a failed TX cannot tell us. */
                for (ULONG k = 0; k < cnt; k++) {
                    UCHAR pair[8];
                    GlinkReadRing(Ext, pos + 8u + k * 8u, pair, 8u);
                    ULONG isz = RdU32(pair + 0);
                    ULONG iid = RdU32(pair + 4);
                    if (isz > maxSz) maxSz = isz;
                    if (Ext->Chan[ich].IntentLogLines < GLINK_INTENT_LOG_MAX) {
                        Ext->Chan[ich].IntentLogLines++;
                        LogAppendStr(Ext, "GLINK: intent ch=");
                        LogAppendU32(Ext, ich);
                        LogAppendStr(Ext, " size=");
                        LogAppendU32(Ext, isz);
                        LogAppendStr(Ext, " id=");
                        LogAppendU32(Ext, iid);
                        LogAppendStr(Ext, "\r\n");
                    }
                    ULONG slot = GLINK_MAX_REMOTE_INTENTS;
                    for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS; j++) {
                        /* intent ids are per remote channel: match the pair, not just the id */
                        if (Ext->RemoteIntents[j].Valid && Ext->RemoteIntents[j].Id == iid &&
                            Ext->RemoteIntents[j].Cid == p1) {
                            slot = j; break;
                        }
                    }
                    if (slot == GLINK_MAX_REMOTE_INTENTS) {
                        for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS; j++) {
                            if (!Ext->RemoteIntents[j].Valid) { slot = j; break; }
                        }
                    }
                    if (slot < GLINK_MAX_REMOTE_INTENTS) {
                        Ext->RemoteIntents[slot].Id = iid;
                        Ext->RemoteIntents[slot].Size = isz;
                        Ext->RemoteIntents[slot].Cid = p1;
                        Ext->RemoteIntents[slot].Valid = 1;
                        Ext->RemoteIntents[slot].Free = 1;
                    }
                }
                /* An advertisement answers our RX_INTENT_REQ: say so once, with the largest
                 * size granted, so a refused request is distinguishable from a lost one. */
                if (Ext->Chan[ich].IntentReqSent) {
                    LogAppendStr(Ext, "GLINK: intent granted ch=");
                    LogAppendU32(Ext, ich);
                    LogAppendStr(Ext, " size=");
                    LogAppendU32(Ext, maxSz);
                    LogAppendStr(Ext, "\r\n");
                }
                Ext->Chan[ich].IntentReqSent = 0u;
            } else {
                GlinkTraceReject(Ext, FALSE, cmd, p1, p2, 7u);       /* unknown rcid */
            }
        } else if (cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) {
            if (avail < 16u) break;
            UCHAR sub[8];
            GlinkReadRing(Ext, pos + 8u, sub, 8u);
            ULONG chunk = RdU32(sub + 0);
            ULONG left  = RdU32(sub + 4);
            ULONG padChunk = (chunk + 7u) & ~7u;
            adv = 16u + padChunk;
            if (adv > Ext->RxSize) {
                GlinkTraceReject(Ext, TRUE, cmd, p1, p2, 3u);
                pos = head; moved = TRUE; break;
            }
            if (avail < adv) break;

            ULONG tch = GlinkChannelByRcid(Ext, p1);
            if (tch >= GLINK_CH_COUNT) {
                GlinkTraceReject(Ext, FALSE, cmd, p1, p2, 8u);
            } else {
                if (cmd == GLINK_CMD_TX_DATA) {
                    Ext->RxAsmLen = 0u;
                    Ext->RxAsmCid = p1;
                }
                if (Ext->RxAsmCid == p1) {
                    ULONG copyLen = chunk;
                    if (Ext->RxAsmLen + copyLen > GLINK_RX_ASM_MAX) {
                        GlinkTraceReject(Ext, TRUE, cmd, p1, p2, 4u);
                        copyLen = (Ext->RxAsmLen < GLINK_RX_ASM_MAX) ? (GLINK_RX_ASM_MAX - Ext->RxAsmLen) : 0u;
                    }
                    if (copyLen > 0) {
                        GlinkReadRing(Ext, pos + 16u, Ext->RxAsm + Ext->RxAsmLen, copyLen);
                        Ext->RxAsmLen += copyLen;
                    }
                    if (left == 0u) {
                        GlinkDispatchMsg(Ext, tch, Ext->RxAsm, Ext->RxAsmLen);
                        Ext->RxAsmLen = 0u;
                        /* Return local intent immediately with reuse */
                        GlinkSendCmd8(Ext, GLINK_CMD_RX_DONE_W_REUSE, Ext->Chan[tch].Lcid, p2);
                    }
                }
            }
        } else {
            /* 8-byte control commands */
            switch (cmd) {
            case GLINK_CMD_VERSION:
                if (p1 == 0u) {
                    /* After S4 Hibernate resume, UEFI/ADSP cold-boots and zeroes SMEM RX ring;
                     * stop reading stale/zeroed frames and re-sync GLINK descriptors + handshake. */
                    __atomic_store_n(&Ext->NeedReinit, 1, __ATOMIC_SEQ_CST);
                    return;
                }
                LogAppendStr(Ext, "GLINK: rx VERSION v="); LogAppendU32(Ext, p1);
                LogAppendStr(Ext, " feat="); LogAppendHex(Ext, p2);
                LogAppendStr(Ext, "\r\n");
                GlinkSendCmd8(Ext, GLINK_CMD_VERSION_ACK, 1u, 0u);
                break;
            case GLINK_CMD_VERSION_ACK:
                Ext->VerAcked = 1u;
                LogAppendStr(Ext, "GLINK: rx VERSION_ACK v="); LogAppendU32(Ext, p1);
                LogAppendStr(Ext, "\r\n");
                break;
            case GLINK_CMD_OPEN_ACK: {
                ULONG ackCh = GLINK_CH_COUNT;
                for (ULONG c = 0; c < GLINK_CH_COUNT; c++) {
                    if (Ext->Chan[c].Lcid == p1) ackCh = c;
                }
                if (ackCh < GLINK_CH_COUNT) {
                    GLINK_CH *ch = &Ext->Chan[ackCh];
                    ch->OpenAcked = 1u;
                    LogAppendStr(Ext, "GLINK: rx OPEN_ACK lcid=");
                    LogAppendU32(Ext, ch->Lcid);
                    LogAppendStr(Ext, "\r\n");
                    /* PMIC_RTR keeps its original behaviour: advertise right after the ACK.
                     * adsp_apps waits for the ADSP's own OPEN as well (see remote OPEN). */
                    if (ackCh == GLINK_CH_PMIC || ch->RemoteOpen) {
                        GlinkOfferIntents(Ext, ackCh);
                    }
                }
                break;
            }
            case GLINK_CMD_RX_INTENT_REQ: {
                ULONG rch = GlinkChannelByRcid(Ext, p1);
                if (rch < GLINK_CH_COUNT) {
                    ULONG reqSz = (p2 > GLINK_LOCAL_INTENT_SIZE) ? p2 : GLINK_LOCAL_INTENT_SIZE;
                    if (reqSz > GLINK_RX_ASM_MAX) reqSz = GLINK_RX_ASM_MAX;
                    GlinkSendCmd8(Ext, GLINK_CMD_RX_INTENT_ACK, Ext->Chan[rch].Lcid, 1u);
                    GlinkOfferLocalIntent(Ext, rch, reqSz);
                }
                break;
            }
            case GLINK_CMD_RX_DONE:
                if (GlinkChannelByRcid(Ext, p1) < GLINK_CH_COUNT) {
                    for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS; j++) {
                        if (Ext->RemoteIntents[j].Valid && Ext->RemoteIntents[j].Id == p2 &&
                            Ext->RemoteIntents[j].Cid == p1) {
                            Ext->RemoteIntents[j].Valid = 0;
                            Ext->RemoteIntents[j].Free = 0;
                            break;
                        }
                    }
                }
                break;
            case GLINK_CMD_RX_DONE_W_REUSE:
                if (GlinkChannelByRcid(Ext, p1) < GLINK_CH_COUNT) {
                    for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS; j++) {
                        if (Ext->RemoteIntents[j].Valid && Ext->RemoteIntents[j].Id == p2 &&
                            Ext->RemoteIntents[j].Cid == p1) {
                            Ext->RemoteIntents[j].Free = 1;
                            break;
                        }
                    }
                }
                break;
            case GLINK_CMD_READ_NOTIF:
                needKick = TRUE;
                break;
            case GLINK_CMD_CLOSE: {
                GlinkSendCmd8(Ext, GLINK_CMD_CLOSE_ACK, p1, 0u);
                ULONG cch = GlinkChannelByRcid(Ext, p1);
                if (cch < GLINK_CH_COUNT) {
                    Ext->Chan[cch].RemoteOpen = 0u;
                    Ext->Chan[cch].Ready = 0u;
                }
                break;
            }
            default:
                break;
            }
        }

        pos = (pos + adv) & Ext->RxMask;
        moved = TRUE;
    }

    if (moved) {
        Ext->OwnRx = pos;
        KeMemoryBarrier();
        Ext->GlinkDesc[2] = pos;
        KeMemoryBarrier();
        if (needKick) {
            GlinkKick(Ext);
        }
    }

    for (ULONG c = 0; c < GLINK_CH_COUNT; c++) {
        GLINK_CH *ch = &Ext->Chan[c];
        if (ch->OpenAcked && ch->RemoteOpen) {
            if (!ch->Ready) {
                ch->Ready = 1u;
                LogAppendStr(Ext, "GLINK: ");
                LogAppendStr(Ext, GlinkChannelName[c]);
                LogAppendStr(Ext, " READY!\r\n");
            }
        } else {
            ch->Ready = 0u;
        }
    }
}

static VOID GlinkPollRx(PTB_BATT_EXT Ext) {
    KIRQL oldIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    GlinkPollRxLocked(Ext);
    KeReleaseSpinLock(&Ext->Lock, oldIrql);
}

static BOOLEAN GlinkHandshake(PTB_BATT_EXT Ext) {
    GLINK_CH *pmic = &Ext->Chan[GLINK_CH_PMIC];

    if (!Ext->VerSent) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        BOOLEAN sent = GlinkSendCmd8(Ext, GLINK_CMD_VERSION, 1u, 0u);
        KeReleaseSpinLock(&Ext->Lock, irql);
        if (sent) {
            Ext->VerSent = 1u;
            LogAppendStr(Ext, "GLINK: sent VERSION 1\r\n");
        }
    }

    for (ULONG t = 0; t < 400u; t++) {
        if (__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) return FALSE;
        GlinkPollRx(Ext);

        BOOLEAN hasRi = FALSE;
        if (Ext->VerAcked) {
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
            /* Battery channel only, and only after the 200 ms stagger: the ADSP announces its
             * passively opened channels (PMIC_RTR_ADSP_APPS first) right after the VERSION
             * handshake, and an OPEN that reaches it before that announcement has been
             * consumed makes it stop announcing (see NOTES.md). The audio channel is opened
             * separately, later, and only when Parameters\EnableAdspApps=1. */
            if (t >= 20u) GlinkSendOpen(Ext, GLINK_CH_PMIC);
            if (pmic->Ready) {
                /* Battery needs at least one remote intent on the PMIC_RTR channel. */
                for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS; j++) {
                    if (Ext->RemoteIntents[j].Valid && Ext->RemoteIntents[j].Free &&
                        Ext->RemoteIntents[j].Cid == pmic->Rcid) {
                        hasRi = TRUE; break;
                    }
                }
                if (!hasRi && !pmic->IntentReqSent) {
                    GlinkSendCmd8(Ext, GLINK_CMD_RX_INTENT_REQ, pmic->Lcid, 64u);
                    pmic->IntentReqSent = 1u;
                }
            }
            KeReleaseSpinLock(&Ext->Lock, irql);
            if (hasRi) return TRUE;
        }
        SleepMs(10);
    }
    return pmic->Ready ? TRUE : FALSE;
}

/* Bring the audio channel up — registry gated (Parameters\EnableAdspApps, default 0, in
 * which case this function is not even called and the driver emits exactly the frames of
 * the previous single-channel battery build).
 *
 * Ordering is the whole point: only after PMIC_RTR_ADSP_APPS is READY, and then one bounded
 * attempt per call, so an OPEN for a second channel can never be in flight while the ADSP
 * is still announcing its passive channels. */
static VOID GlinkAdspTick(PTB_BATT_EXT Ext) {
    GLINK_CH *adsp = &Ext->Chan[GLINK_CH_ADSP];
    if (adsp->Ready) return;
    if (!Ext->Chan[GLINK_CH_PMIC].Ready) return;   /* battery channel first, always */

    if (Ext->AdspOpenAttempts >= ADSP_OPEN_MAX_ATTEMPTS) {
        if (!Ext->AdspGaveUp) {
            Ext->AdspGaveUp = 1u;
            LogAppendStr(Ext, "[GPR] adsp_apps still closed after ");
            LogAppendU32(Ext, ADSP_OPEN_MAX_ATTEMPTS);
            LogAppendStr(Ext, " OPEN attempts (ack=");
            LogAppendU32(Ext, adsp->OpenAcked);
            LogAppendStr(Ext, " remote=");
            LogAppendU32(Ext, adsp->RemoteOpen);
            LogAppendStr(Ext, "), giving up; battery unaffected\r\n");
            LogFlushFile(Ext);
        }
        return;
    }

    BOOLEAN logged = FALSE;
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    if (!adsp->Ready) {
        /* Send, then poll: the attempt that fails is retried on the next tick, and because
         * the OPEN is already on the wire before the ring is drained, the OPEN handler below
         * never emits a second, duplicate OPEN for the same attempt. GlinkSendOpen() latches
         * OpenSent, hence the reset. */
        adsp->OpenSent = 0u;
        Ext->AdspOpenAttempts++;
        LogAppendStr(Ext, "GLINK: adsp_apps OPEN attempt #");
        LogAppendU32(Ext, Ext->AdspOpenAttempts);
        LogAppendStr(Ext, "\r\n");
        GlinkSendOpen(Ext, GLINK_CH_ADSP);
        logged = TRUE;
    }
    GlinkPollRxLocked(Ext);   /* consume the OPEN_ACK / remote OPEN that answers the attempt */
    if (adsp->OpenAcked && adsp->RemoteOpen && adsp->LocalIntentsOffered == 0u) {
        GlinkOfferIntents(Ext, GLINK_CH_ADSP);
        logged = TRUE;
    }
    KeReleaseSpinLock(&Ext->Lock, irql);

    if (logged) LogFlushFile(Ext);
}

/* Caller holds Ext->Lock and has already claimed the remote intent riid of channel chIdx,
 * whose advertised size bounds one frame.  `written` receives the bytes actually queued.
 *
 * GLINK Native fragments at the transport: the first frame is a TX_DATA whose `left` field
 * holds the number of payload bytes still to come, and every following frame is a
 * TX_DATA_CONT that drains `left` to 0.  Only the first frame is charged to the intent (the
 * remote frees it on the left == 0 frame), so a message larger than the remote's intent can
 * still be delivered.  The whole chain is written under the caller's lock hold, so no other
 * channel's TX_DATA can be interleaved between our header and its payload. */
static BOOLEAN GlinkTxFragLocked(PTB_BATT_EXT Ext, ULONG chIdx, ULONG riid, ULONG chunk,
                                 const UCHAR *data, ULONG len, ULONG *written) {
    UCHAR frame[GLINK_MAX_TX_FRAME];
    BOOLEAN frag = (chunk < len);
    if (chunk == 0u || chunk > len) chunk = len;

    *written = 0u;
    while (*written < len) {
        ULONG off  = *written;
        ULONG n    = len - off;
        if (n > chunk) n = chunk;                /* never more than the intent promised */
        ULONG left = len - off - n;              /* 0 only on the final frame */
        memset(frame, 0, 16u);
        WrU16(frame + 0, (off == 0u) ? GLINK_CMD_TX_DATA : GLINK_CMD_TX_DATA_CONT);
        WrU16(frame + 2, Ext->Chan[chIdx].Lcid);
        WrU32(frame + 4, riid);
        WrU32(frame + 8, n);
        WrU32(frame + 12, left);
        memcpy(frame + 16, data + off, n);
        if (!GlinkSendFrame(Ext, frame, 16u + n)) {
            if (frag) {
                LogAppendStr(Ext, "GLINK: tx frag fail ch=");
                LogAppendU32(Ext, chIdx);
                LogAppendStr(Ext, " sent=");
                LogAppendU32(Ext, off);
                LogAppendStr(Ext, "/");
                LogAppendU32(Ext, len);
                LogAppendStr(Ext, "\r\n");
            }
            return FALSE;
        }
        *written = off + n;
    }

    if (frag) {
        LogAppendStr(Ext, "GLINK: tx frag len=");
        LogAppendU32(Ext, len);
        LogAppendStr(Ext, " intent=");
        LogAppendU32(Ext, chunk);
        LogAppendStr(Ext, " chunks=");
        LogAppendU32(Ext, (len + chunk - 1u) / chunk);
        LogAppendStr(Ext, "\r\n");
    }
    return TRUE;
}

/* Send one GLINK message on channel chIdx, waiting (outside the lock) for a usable remote
 * intent of that channel.  A message that fits one intent goes out as a single TX_DATA
 * frame, exactly as before.  A message larger than any advertised intent — APM_CMD_GRAPH_OPEN
 * is ~544 bytes of payload against a ~512-byte remote intent — is fragmented across the
 * largest usable intent instead of failing before it reaches the wire. */
static BOOLEAN GlinkSendPayload(PTB_BATT_EXT Ext, ULONG chIdx, const VOID *payload, ULONG len) {
    GLINK_CH *ch = &Ext->Chan[chIdx];
    const UCHAR *src = (const UCHAR *)payload;
    if (len == 0u || 16u + len > GLINK_MAX_TX_FRAME) return FALSE;

    LARGE_INTEGER qFreq;
    LARGE_INTEGER qStart = KeQueryPerformanceCounter(&qFreq);
    for (ULONG wait = 0; ; wait++) {
        ULONG riSlot = GLINK_MAX_REMOTE_INTENTS;
        BOOLEAN sent = FALSE;

        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        GlinkPollRxLocked(Ext);
        /* Only use a remote intent that can hold the whole message (smallest fit first).
         * Never stuff a packet larger than the advertised intent size — request a larger
         * intent via GLINK_CMD_RX_INTENT_REQ instead. */
        ULONG bestSz = 0xFFFFFFFFu;
        for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS; j++) {
            REM_INTENT *ri = &Ext->RemoteIntents[j];
            if (!ri->Valid || !ri->Free || ri->Cid != ch->Rcid || ri->Size < len) continue;
            if (ri->Size < bestSz) {
                bestSz = ri->Size;
                riSlot = j;
            }
        }

        if (riSlot < GLINK_MAX_REMOTE_INTENTS) {
            ULONG riid = Ext->RemoteIntents[riSlot].Id;
            ULONG chunk = Ext->RemoteIntents[riSlot].Size;
            ULONG written = 0u;
            Ext->RemoteIntents[riSlot].Free = 0;
            sent = GlinkTxFragLocked(Ext, chIdx, riid, chunk, src, len, &written);
            if (!sent) {
                if (written == 0u) {
                    /* Nothing reached the wire: the intent is untouched, hand it back. */
                    Ext->RemoteIntents[riSlot].Free = 1;
                } else {
                    /* Half a message went out; the ADSP may still consider this intent in
                     * flight, so drop the slot rather than reuse an id it owns. */
                    Ext->RemoteIntents[riSlot].Valid = 0u;
                    Ext->RemoteIntents[riSlot].Free = 0u;
                }
            }
        } else if (!ch->IntentReqSent) {
            ULONG reqSz = (len < 64u) ? 64u : len;
            GlinkSendCmd8(Ext, GLINK_CMD_RX_INTENT_REQ, ch->Lcid, reqSz);
            ch->IntentReqSent = 1u;
            LogAppendStr(Ext, "GLINK: rx_intent_req ch=");
            LogAppendU32(Ext, chIdx);
            LogAppendStr(Ext, " size=");
            LogAppendU32(Ext, reqSz);
            LogAppendStr(Ext, "\r\n");
        }
        KeReleaseSpinLock(&Ext->Lock, irql);

        if (riSlot < GLINK_MAX_REMOTE_INTENTS) return sent;
        if (wait < 4u) {
            KeStallExecutionProcessor(50);
        } else {
            if (ElapsedMs(qStart, qFreq) >= 500u || wait >= 104u) break;
            SleepMs(5);
        }
    }

    /* Nothing usable after 100 polls: dump what the ADSP actually advertised, so a failed
     * send says whether the intents are missing, busy or just smaller than the message. */
    KIRQL failIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    LogAppendStr(Ext, "GLINK: send fail ch=");
    LogAppendU32(Ext, chIdx);
    LogAppendStr(Ext, " need=");
    LogAppendU32(Ext, len);
    LogAppendStr(Ext, " cand=[");
    ULONG shown = 0;
    for (ULONG j = 0; j < GLINK_MAX_REMOTE_INTENTS && shown < GLINK_SEND_FAIL_CANDS; j++) {
        REM_INTENT *ri = &Ext->RemoteIntents[j];
        if (!ri->Valid || ri->Cid != ch->Rcid) continue;
        if (shown) LogAppendStr(Ext, " ");
        LogAppendU32(Ext, ri->Size);
        LogAppendStr(Ext, "/");
        LogAppendU32(Ext, ri->Id);
        LogAppendStr(Ext, "/");
        LogAppendU32(Ext, ri->Free ? 1u : 0u);
        shown++;
    }
    LogAppendStr(Ext, "]\r\n");
    KeReleaseSpinLock(&Ext->Lock, failIrql);
    return FALSE;
}

/* Drain queued QRTR/QMI frames from Ext->IpcImu over GLINK IPCRTR. */
static VOID GlinkIpcrtrDrainTx(PTB_BATT_EXT Ext) {
    if (!Ext->Chan[GLINK_CH_IPCRTR].Ready) return;
    LARGE_INTEGER noWait;
    noWait.QuadPart = 0;
    if (KeWaitForSingleObject(&Ext->IpcTxMutex, Executive, KernelMode, FALSE, &noWait) != STATUS_SUCCESS) {
        return;
    }
    for (ULONG n = 0; n < 8u; n++) {
        UCHAR pkt[TB_IPC_TXQ_MAX];
        ULONG plen = 0u;
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        const uint8_t *ptr = NULL;
        uint32_t len = 0u;
        if (TbIpcPeekTx(&Ext->IpcImu, &ptr, &len) && len > 0u && len <= TB_IPC_TXQ_MAX) {
            memcpy(pkt, ptr, len);
            plen = len;
        }
        KeReleaseSpinLock(&Ext->Lock, irql);
        if (plen == 0u) break;
        if (!GlinkSendPayload(Ext, GLINK_CH_IPCRTR, pkt, plen)) break;
        irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        TbIpcPopTx(&Ext->IpcImu);
        KeReleaseSpinLock(&Ext->Lock, irql);
    }
    KeReleaseMutex(&Ext->IpcTxMutex, FALSE);
}

static VOID GlinkIpcrtrLogMilestones(PTB_BATT_EXT Ext) {
    ULONG mask = 0u;
    LONG ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    ULONG node = 0u, port = 0u, alsLux = 0u, alsAcc = 0u;
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    if (Ext->IpcImu.SnsFound)       mask |= 1u;
    if (Ext->IpcImu.AccelSuidFound) mask |= 2u;
    if (Ext->IpcImu.GyroSuidFound)  mask |= 4u;
    if (Ext->IpcImu.AccelValid)     mask |= 8u;
    if (Ext->IpcImu.GyroValid)      mask |= 16u;
    if (Ext->IpcImu.AlsSuidFound)   mask |= 32u;
    if (Ext->IpcImu.AlsValid)       mask |= 64u;
    node = Ext->IpcImu.SnsNode; port = Ext->IpcImu.SnsPort;
    ax = Ext->IpcImu.AxMilliG; ay = Ext->IpcImu.AyMilliG; az = Ext->IpcImu.AzMilliG;
    gx = Ext->IpcImu.GxMdegS;  gy = Ext->IpcImu.GyMdegS;  gz = Ext->IpcImu.GzMdegS;
    alsLux = Ext->IpcImu.AlsLux; alsAcc = Ext->IpcImu.AlsAccuracy;
    KeReleaseSpinLock(&Ext->Lock, irql);

    if (mask != Ext->IpcMilestoneMask) {
        Ext->IpcMilestoneMask = mask;
        if (Ext->LogLen > LOG_BUF_CAP - 512u) Ext->LogLen = 0u;
        LogAppendStr(Ext, "[IMU] mask="); LogAppendHex(Ext, mask);
        LogAppendStr(Ext, " sns="); LogAppendU32(Ext, node);
        LogAppendStr(Ext, ":"); LogAppendU32(Ext, port);
        LogAppendStr(Ext, " A=("); LogAppendS32(Ext, ax);
        LogAppendStr(Ext, ","); LogAppendS32(Ext, ay);
        LogAppendStr(Ext, ","); LogAppendS32(Ext, az);
        LogAppendStr(Ext, ")mG G=("); LogAppendS32(Ext, gx);
        LogAppendStr(Ext, ","); LogAppendS32(Ext, gy);
        LogAppendStr(Ext, ","); LogAppendS32(Ext, gz);
        LogAppendStr(Ext, ")mdps ALS="); LogAppendU32(Ext, alsLux);
        LogAppendStr(Ext, "lx(acc="); LogAppendU32(Ext, alsAcc);
        LogAppendStr(Ext, ")\r\n");
        LogFlushFile(Ext);
    }
}

/* Bring up GLINK IPCRTR after PMIC_RTR is READY and pump QRTR/QMI IMU state machine. */
static VOID GlinkIpcrtrTick(PTB_BATT_EXT Ext) {
    if (!Ext->EnableIpcrtr || !Ext->Chan[GLINK_CH_PMIC].Ready) return;
    GLINK_CH *ipc = &Ext->Chan[GLINK_CH_IPCRTR];

    if (!ipc->Ready) {
        if (Ext->IpcrtrOpenAttempts >= IPCRTR_OPEN_MAX_ATTEMPTS) {
            if (!Ext->IpcrtrGaveUp) {
                Ext->IpcrtrGaveUp = 1u;
                LogAppendStr(Ext, "[IMU] IPCRTR still closed after ");
                LogAppendU32(Ext, IPCRTR_OPEN_MAX_ATTEMPTS);
                LogAppendStr(Ext, " OPEN attempts (ack=");
                LogAppendU32(Ext, ipc->OpenAcked);
                LogAppendStr(Ext, " remote=");
                LogAppendU32(Ext, ipc->RemoteOpen);
                LogAppendStr(Ext, ")\r\n");
                LogFlushFile(Ext);
            }
            return;
        }
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        if (!ipc->Ready) {
            ipc->OpenSent = 0u;
            Ext->IpcrtrOpenAttempts++;
            LogAppendStr(Ext, "GLINK: IPCRTR OPEN attempt #");
            LogAppendU32(Ext, Ext->IpcrtrOpenAttempts);
            LogAppendStr(Ext, "\r\n");
            GlinkSendOpen(Ext, GLINK_CH_IPCRTR);
        }
        GlinkPollRxLocked(Ext);
        if (ipc->OpenAcked && ipc->RemoteOpen && ipc->LocalIntentsOffered == 0u) {
            GlinkOfferIntents(Ext, GLINK_CH_IPCRTR);
        }
        KeReleaseSpinLock(&Ext->Lock, irql);
        LogFlushFile(Ext);
    }

    if (ipc->Ready) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        if (!Ext->IpcImu.HelloSent) {
            TbIpcQueueHello(&Ext->IpcImu);
        }
        KeReleaseSpinLock(&Ext->Lock, irql);
        GlinkIpcrtrDrainTx(Ext);
        GlinkPollRx(Ext);
        GlinkIpcrtrDrainTx(Ext);
        GlinkIpcrtrLogMilestones(Ext);
    }
}

/* Bring up GLINK fastrpcglink-apps-dsp after PMIC_RTR is READY. */
static VOID GlinkFastRpcTick(PTB_BATT_EXT Ext) {
    if (!Ext->EnableFastRpc || !Ext->Chan[GLINK_CH_PMIC].Ready) return;
    GLINK_CH *fr = &Ext->Chan[GLINK_CH_FASTRPC];
    if (fr->Ready) return;
    if (Ext->FastRpcOpenAttempts >= FASTRPC_OPEN_MAX_ATTEMPTS) {
        if (!Ext->FastRpcGaveUp) {
            Ext->FastRpcGaveUp = 1u;
            LogAppendStr(Ext, "[FRPC] channel still closed after max attempts (ack=");
            LogAppendU32(Ext, fr->OpenAcked);
            LogAppendStr(Ext, " remote=");
            LogAppendU32(Ext, fr->RemoteOpen);
            LogAppendStr(Ext, ")\r\n");
            LogFlushFile(Ext);
        }
        return;
    }
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    if (!fr->Ready) {
        if (!fr->OpenAcked) {
            fr->OpenSent = 0u;
            Ext->FastRpcOpenAttempts++;
            LogAppendStr(Ext, "GLINK: FASTRPC OPEN attempt #");
            LogAppendU32(Ext, Ext->FastRpcOpenAttempts);
            LogAppendStr(Ext, "\r\n");
            GlinkSendOpen(Ext, GLINK_CH_FASTRPC);
        }
        GlinkPollRxLocked(Ext);
        if (fr->OpenAcked && fr->RemoteOpen && fr->LocalIntentsOffered == 0u) {
            GlinkOfferIntents(Ext, GLINK_CH_FASTRPC);
        }
    }
    KeReleaseSpinLock(&Ext->Lock, irql);
    LogFlushFile(Ext);
}

static BOOLEAN BattmgrPropExchange(PTB_BATT_EXT Ext, ULONG opcode, ULONG prop, ULONG val,
                                   ULONG *outVal, ULONG *outRes) {
    if (outVal) *outVal = 0u;
    if (outRes) *outRes = 0xFFFFFFFFu;
    if (!Ext->Chan[GLINK_CH_PMIC].Ready) return FALSE;

    KeWaitForSingleObject(&Ext->PmicMutex, Executive, KernelMode, FALSE, NULL);

    ULONG req[6];
    req[0] = PMIC_GLINK_OWNER_BATTMGR;
    req[1] = PMIC_GLINK_TYPE_REQ_RESP;
    req[2] = opcode;
    req[3] = 0u; /* battery_id */
    req[4] = prop;
    req[5] = val;

    BOOLEAN ok = FALSE;
    KIRQL seqIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    ULONG startSeq = Ext->LastMsgSeq;
    KeReleaseSpinLock(&Ext->Lock, seqIrql);
    if (GlinkSendPayload(Ext, GLINK_CH_PMIC, req, sizeof(req))) {
        /* LastMsg is now also filled by GlinkPollRx from the GPR/IOCTL thread: copy under Lock. */
        UCHAR msg[GLINK_RX_ASM_MAX];
        LARGE_INTEGER qFreq;
        LARGE_INTEGER qStart = KeQueryPerformanceCounter(&qFreq);
        for (ULONG wait = 0; ; wait++) {
            GlinkPollRx(Ext);
            BOOLEAN fresh = FALSE;
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
            if (Ext->LastMsgSeq != startSeq) {
                startSeq = Ext->LastMsgSeq;
                if (Ext->LastMsgLen >= 24u && Ext->LastMsgLen <= sizeof(msg)) {
                    memcpy(msg, Ext->LastMsg, Ext->LastMsgLen);
                    fresh = TRUE;
                }
            }
            KeReleaseSpinLock(&Ext->Lock, irql);

            if (fresh) {
                ULONG rOwner = RdU32(msg + 0);
                ULONG rOp    = RdU32(msg + 8);
                ULONG rProp  = RdU32(msg + 12);
                ULONG rVal   = RdU32(msg + 16);
                ULONG rRes   = RdU32(msg + 20);
                if (rOwner == PMIC_GLINK_OWNER_BATTMGR && rOp == opcode && rProp == prop) {
                    if (outVal) *outVal = rVal;
                    if (outRes) *outRes = rRes;
                    ok = (rRes == 0u) ? TRUE : FALSE;
                    break;
                }
            }
            if (wait < 10u) {
                KeStallExecutionProcessor(50);
            } else {
                if (ElapsedMs(qStart, qFreq) >= 600u || wait >= 130u) break;
                SleepMs(5);
            }
        }
    }

    KeReleaseMutex(&Ext->PmicMutex, FALSE);
    return ok;
}

static BOOLEAN BattmgrGetProp(PTB_BATT_EXT Ext, ULONG opcode, ULONG prop, ULONG *outVal) {
    return BattmgrPropExchange(Ext, opcode, prop, 0u, outVal, NULL);
}

static BOOLEAN BattmgrSetProp(PTB_BATT_EXT Ext, ULONG opcode, ULONG prop, ULONG val, ULONG *outRes) {
    return BattmgrPropExchange(Ext, opcode, prop, val, NULL, outRes);
}

/* Strictly read-only SPMI Arbiter v7 observer read (never writes any SPMI channel). */
static BOOLEAN SpmiObsReadBytes(PTB_BATT_EXT Ext, ULONG ppid, ULONG regOff, ULONG count,
                                ULONG *outApid, UCHAR *outData) {
    if (outApid) *outApid = 0xFFFFFFFFu;
    if (!Ext->SpmiCore || !Ext->SpmiObs || !outData || count == 0u || count > 64u || regOff + count > 256u) {
        return FALSE;
    }
    ULONG ver = Ext->SpmiCore[0];
    if ((ver & 0xF0000000u) != 0x70000000u) return FALSE;

    ULONG found = 0xFFFFFFFFu;
    for (ULONG apid = 0u; apid < 1024u; apid++) {
        ULONG v = Ext->SpmiCore[(0x2000u / 4u) + apid];
        if (v != 0u && (((v >> 8) & 0xFFFu) == (ppid & 0xFFFu))) {
            found = apid;
            break;
        }
    }
    if (found == 0xFFFFFFFFu) return FALSE;
    if (outApid) *outApid = found;

    volatile ULONG *obs = Ext->SpmiObs + ((0x20u * found) / 4u);
    for (ULONG idx = 0u; idx < count; idx++) {
        ULONG off = regOff + idx;
        obs[1] = 0u;
        KeMemoryBarrier();
        obs[0] = (1u << 27) | ((off & 0xFFu) << 4);
        KeMemoryBarrier();
        ULONG st = 0u;
        for (ULONG i = 0u; i < 4000u; i++) {
            st = obs[2];
            if ((st & 1u) != 0u) break;
        }
        if ((st & 1u) == 0u || (st & 0xEu) != 0u) return FALSE;
        outData[idx] = (UCHAR)(obs[6] & 0xFFu);
    }
    return TRUE;
}

/* Single-byte SPMI write strictly for EE0-owned PM8550B eUSB2 Repeater (0x7FD). */
static BOOLEAN SpmiRptrWriteByte(PTB_BATT_EXT Ext, UCHAR regOff, UCHAR val) {
    if (!Ext->SpmiRptrCh) return FALSE;
    volatile ULONG *ch = Ext->SpmiRptrCh;
    ch[1] = 0u;
    KeMemoryBarrier();
    ch[4] = (ULONG)val;
    KeMemoryBarrier();
    ch[0] = (0u << 27) | ((ULONG)regOff << 4);
    KeMemoryBarrier();
    ULONG st = 0u;
    for (ULONG i = 0u; i < 4000u; i++) {
        st = ch[2];
        if ((st & 1u) != 0u) break;
    }
    return ((st & 1u) != 0u && (st & 0xEu) == 0u);
}

/* Release PM8550B eUSB2 Repeater (0x7FD) when idle or on A-to-C legacy charger so
 * D+/D- is clean for BC1.2/HVDCP APSD; restore Host mode for OTG/Hub or C-to-C PD.
 * Opt-in via Parameters\ManageUsbRptr=1; default 0 keeps UEFI Host mode intact. */
static VOID UpdateUsbRptrForCharging(PTB_BATT_EXT Ext, ULONG usbOn) {
    if (!Ext->ManageUsbRptr || !Ext->SpmiRptrCh || !Ext->SpmiObs) return;
    UCHAR r2b08 = 0u, r2b0d = 0u;
    BOOLEAN ok08 = SpmiObsReadBytes(Ext, PM8550B_PPID_TYPEC, 0x08u, 1u, NULL, &r2b08);
    BOOLEAN ok0d = SpmiObsReadBytes(Ext, PM8550B_PPID_TYPEC, 0x0Du, 1u, NULL, &r2b0d);
    if (!ok08 && !ok0d) return;

    BOOLEAN isLegacyCable = (ok0d && ((r2b0d & 0x02u) != 0u));
    BOOLEAN isSrcAttached = (ok08 && (r2b08 != 0u));
    /* Host mode only when OTG sink attached (r2b08 != 0) or non-legacy C-to-C online */
    ULONG wantState = (isSrcAttached || (usbOn && !isLegacyCable)) ? 1u : 2u;
    if (Ext->RptrState == wantState) return;

    BOOLEAN w1, w2, w3;
    if (wantState == 2u) {
        w2 = SpmiRptrWriteByte(Ext, 0xE8u, 0x00u);
        w3 = SpmiRptrWriteByte(Ext, 0xEDu, 0x00u);
        w1 = SpmiRptrWriteByte(Ext, 0x46u, 0x00u);
    } else {
        w1 = SpmiRptrWriteByte(Ext, 0x46u, 0x80u);
        w2 = SpmiRptrWriteByte(Ext, 0xE8u, 0x40u);
        w3 = SpmiRptrWriteByte(Ext, 0xEDu, 0x40u);
    }
    UCHAR r46 = 0xFFu, re8 = 0xFFu, red = 0xFFu;
    (void)SpmiObsReadBytes(Ext, PM8550B_PPID_RPTR, 0x46u, 1u, NULL, &r46);
    (void)SpmiObsReadBytes(Ext, PM8550B_PPID_RPTR, 0xE8u, 1u, NULL, &re8);
    (void)SpmiObsReadBytes(Ext, PM8550B_PPID_RPTR, 0xEDu, 1u, NULL, &red);
    Ext->RptrState = wantState;

    if (Ext->LogLen > LOG_BUF_CAP - 512u) Ext->LogLen = 0u;
    LogAppendStr(Ext, "RPTR: mode=");
    LogAppendStr(Ext, (wantState == 2u) ? "RELEASE" : "HOST");
    LogAppendStr(Ext, " usb="); LogAppendU32(Ext, usbOn);
    LogAppendStr(Ext, " 2b08="); LogAppendHex(Ext, r2b08);
    LogAppendStr(Ext, " 2b0d="); LogAppendHex(Ext, r2b0d);
    LogAppendStr(Ext, " wr="); LogAppendU32(Ext, (w1 && w2 && w3) ? 1u : 0u);
    LogAppendStr(Ext, " rd="); LogAppendHex(Ext, ((ULONG)r46 << 16) | ((ULONG)re8 << 8) | (ULONG)red);
    LogAppendStr(Ext, "\r\n");
    LogFlushFile(Ext);
}

/* ---- GPR (AudioReach) transport on the adsp_apps channel ---- */

/* One outstanding request: the GprMutex is a try-lock, a second caller gets DEVICE_BUSY.
 * Fills rsp (may be NULL) from the single response slot; returns STATUS_IO_TIMEOUT when
 * no matching response arrives within GPR_TIMEOUT_MS. */
static NTSTATUS GprSendAndWait(PTB_BATT_EXT Ext, ULONG dstPort, ULONG srcPort, ULONG token,
                              ULONG opcode, const UCHAR *pay, ULONG plen, ULONG expectRspOp,
                              PTB710_GPR_SEND_RSP rsp) {
    if (plen > TB710_GPR_MAX_PAYLOAD) return STATUS_INVALID_PARAMETER;
    if (!Ext->Chan[GLINK_CH_ADSP].Ready) return STATUS_DEVICE_NOT_READY;

    LARGE_INTEGER noWait;
    noWait.QuadPart = 0;
    NTSTATUS st = KeWaitForSingleObject(&Ext->GprMutex, Executive, KernelMode, FALSE, &noWait);
    if (st != STATUS_SUCCESS) return STATUS_DEVICE_BUSY;

    UCHAR pkt[GPR_HDR_LEN + TB710_GPR_MAX_PAYLOAD];
    ULONG total = GPR_HDR_LEN + plen;
    WrU32(pkt + 0, (6u << 4) | ((total & 0xFFFFFFu) << 8));
    pkt[4] = (UCHAR)GPR_DOMAIN_ADSP;   /* dest_domain */
    pkt[5] = (UCHAR)GPR_DOMAIN_APPS;   /* src_domain  */
    pkt[6] = 0u;
    pkt[7] = 0u;
    WrU32(pkt + 8,  srcPort);
    WrU32(pkt + 12, dstPort);
    WrU32(pkt + 16, token);
    WrU32(pkt + 20, opcode);
    if (plen && pay) memcpy(pkt + GPR_HDR_LEN, pay, plen);

    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    Ext->GprRspValid = 0u;
    KeReleaseSpinLock(&Ext->Lock, irql);

    if (!GlinkSendPayload(Ext, GLINK_CH_ADSP, pkt, total)) {
        st = STATUS_UNSUCCESSFUL;   /* no usable remote intent: the packet never left */
    } else {
        st = STATUS_IO_TIMEOUT;
        irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        Ext->GprTxPackets++;
        KeReleaseSpinLock(&Ext->Lock, irql);

        LARGE_INTEGER qFreq;
        LARGE_INTEGER qStart = KeQueryPerformanceCounter(&qFreq);
        for (ULONG iter = 0; ; iter++) {
            GlinkPollRx(Ext);
            irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
            BOOLEAN got = Ext->GprRspValid &&
                          (expectRspOp == 0u || Ext->GprRspOpcode == expectRspOp ||
                           Ext->GprRspOpcode == GPR_IBASIC_RSP_RESULT);
            if (got) {
                st = STATUS_SUCCESS;
                if (rsp) {
                    rsp->Status      = STATUS_SUCCESS;
                    rsp->RspOpcode   = Ext->GprRspOpcode;
                    rsp->RspStatus   = Ext->GprRspStatus;
                    rsp->PayloadLen  = Ext->GprRspLen;
                    if (Ext->GprRspLen) memcpy(rsp->Payload, Ext->GprRspPayload, Ext->GprRspLen);
                }
            }
            KeReleaseSpinLock(&Ext->Lock, irql);
            if (got) break;
            if (iter < 10u) {
                KeStallExecutionProcessor(50);
            } else {
                if (ElapsedMs(qStart, qFreq) >= GPR_TIMEOUT_MS || iter >= 410u) break;
                SleepMs(5);
            }
        }
    }

    if (rsp && !NT_SUCCESS(st)) {
        rsp->Status = st;
        rsp->RspOpcode = 0u;
        rsp->RspStatus = 0u;
        rsp->PayloadLen = 0u;
    }
    if (!NT_SUCCESS(st)) {
        /* Only failures are logged: a chatty audio client must not flush the battery log. */
        irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        LogAppendStr(Ext, "[GPR] fail op=");
        LogAppendHex(Ext, opcode);
        LogAppendStr(Ext, " dst=");
        LogAppendU32(Ext, dstPort);
        LogAppendStr(Ext, " tok=");
        LogAppendU32(Ext, token);
        LogAppendStr(Ext, " st=");
        LogAppendHex(Ext, (ULONG)st);
        LogAppendStr(Ext, " rspOp=");
        LogAppendHex(Ext, Ext->GprRspOpcode);
        LogAppendStr(Ext, "\r\n");
        KeReleaseSpinLock(&Ext->Lock, irql);
    }
    KeReleaseMutex(&Ext->GprMutex, FALSE);
    return st;
}

/* Registry-gated one-shot: proves Windows -> AudioReach GPR before any audio driver exists. */
static VOID GprSelfTest(PTB_BATT_EXT Ext) {
    LogAppendStr(Ext, "[GPR] self-test enabled (Parameters\\SelfTestGpr=1)\r\n");
    if (!Ext->EnableAdspApps) {
        LogAppendStr(Ext, "[GPR] self-test skipped: set Parameters\\EnableAdspApps=1\r\n");
        LogFlushFile(Ext);
        return;
    }
    if (!Ext->Chan[GLINK_CH_PMIC].Ready) {
        /* adsp_apps is deliberately opened only after the battery channel is READY, so
         * there is nothing to wait for here. */
        LogAppendStr(Ext, "[GPR] self-test skipped: battery channel not ready\r\n");
        LogFlushFile(Ext);
        return;
    }
    for (ULONG waited = 0; waited < 20000u && !Ext->Chan[GLINK_CH_ADSP].Ready; waited += 5u) {
        /* One OPEN attempt per 2 s: the channel is opened here (battery channel already
         * READY) instead of during the handshake, so the two never race. */
        if ((waited % 2000u) == 0u) GlinkAdspTick(Ext);
        GlinkPollRx(Ext);
        SleepMs(5);
    }
    if (!Ext->Chan[GLINK_CH_ADSP].Ready) {
        LogAppendStr(Ext, "[GPR] self-test skipped: adsp_apps not open\r\n");
        LogFlushFile(Ext);
        return;
    }
    SleepMs(2000);   /* the ADSP APM needs a moment after the channel opens */

    TB710_GPR_SEND_RSP rsp;
    memset(&rsp, 0, sizeof(rsp));
    NTSTATUS st = GprSendAndWait(Ext, GPR_APM_PORT, GPR_APPS_SRC_PORT, GPR_SELF_TEST_TOKEN,
                                 APM_CMD_GET_SPF_STATE, NULL, 0u, APM_CMD_RSP_GET_SPF_STATE, &rsp);
    LogAppendStr(Ext, "[GPR] self-test APM_CMD_GET_SPF_STATE st=");
    LogAppendHex(Ext, (ULONG)st);
    LogAppendStr(Ext, " rspOp=");
    LogAppendHex(Ext, rsp.RspOpcode);
    LogAppendStr(Ext, " status=");
    LogAppendU32(Ext, rsp.RspStatus);
    LogAppendStr(Ext, "\r\n");
    LogFlushFile(Ext);
}

/* HKLM\SYSTEM\CurrentControlSet\Services\<svc>\Parameters\SelfTestGpr (REG_DWORD). */
static ULONG RegGetDword(PCWSTR subKey, PWSTR value, ULONG def) {
    ULONG v = def;
    RTL_QUERY_REGISTRY_TABLE tab[2];
    memset(tab, 0, sizeof(tab));
    tab[0].Name         = value;
    tab[0].Flags        = RTL_QUERY_REGISTRY_DIRECT;
    tab[0].EntryContext = &v;
    tab[0].DefaultType  = REG_DWORD;
    tab[0].DefaultData  = &def;
    tab[0].DefaultLength = sizeof(ULONG);
    RtlQueryRegistryValues(RTL_REGISTRY_SERVICES, subKey, tab, NULL, NULL);
    return v;
}

/* ---- Telemetry Poll & Windows Battery State Update ---- */
static VOID PollBatteryOnce(PTB_BATT_EXT Ext) {
    ULONG vStatus = 0, vPresent = 1, vCap = 0, vVolt = 0, vCurr = 0;
    ULONG vTemp = 0, vCycles = 0, vDesign = 0, vFull = 0, vTte = BATTERY_UNKNOWN_TIME;
    ULONG vUsbOn = 0, vUsbV = 0, vUsbI = 0, vUsbMax = 0, vUsbIcl = 0, vUsbType = 0;

    BOOLEAN okCap  = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_CAPACITY, &vCap);
    BOOLEAN okVolt = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_VOLT_NOW, &vVolt);
    if (!okCap && !okVolt) {
        Ext->FailSamples++;
        if (Ext->FailSamples == 1u || Ext->FailSamples == 5u) {
            LogFlushFile(Ext);
        }
        return;
    }

    BOOLEAN okStatus  = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_STATUS, &vStatus);
    (void)BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_PRESENT, &vPresent);
    BOOLEAN okCurr    = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_CURR_NOW, &vCurr);
    BOOLEAN okTemp    = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_TEMP, &vTemp);
    BOOLEAN okCyc     = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_CYCLE_COUNT, &vCycles);
    BOOLEAN okDes     = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_CHG_FULL_DESIGN, &vDesign);
    BOOLEAN okFull    = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_CHG_FULL, &vFull);
    BOOLEAN okTte     = BattmgrGetProp(Ext, BATTMGR_BAT_PROPERTY_GET, BATT_PROP_TTE_AVG, &vTte);
    BOOLEAN okUsb     = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET, USB_PROP_ONLINE, &vUsbOn);
    BOOLEAN okUsbV    = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET, USB_PROP_VOLT_NOW, &vUsbV);
    BOOLEAN okUsbI    = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET, USB_PROP_CURR_NOW, &vUsbI);
    BOOLEAN okUsbMax  = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET, USB_PROP_CURR_MAX, &vUsbMax);
    BOOLEAN okUsbIcl  = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET, USB_PROP_INPUT_CURR_LIMIT, &vUsbIcl);
    BOOLEAN okUsbType = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET, USB_PROP_ADAP_TYPE, &vUsbType);

    /* Convert capacities to mWh */
    ULONG designMah = (okDes && vDesign >= 1000000u && vDesign <= 30000000u) ? (vDesign / 1000u) : TB710_DESIGN_MAH;
    ULONG fullMah   = (okFull && vFull >= 1000000u && vFull <= 30000000u) ? (vFull / 1000u) : designMah;
    ULONG designMwh = (ULONG)(((ULONGLONG)designMah * TB710_NOMINAL_MV) / 1000ULL);
    ULONG fullMwh   = (ULONG)(((ULONGLONG)fullMah   * TB710_NOMINAL_MV) / 1000ULL);

    /* Capacity: ADSP reports 0..10000 (0.01 %) */
    ULONG capCenti = 5000u;
    if (okCap) {
        if (vCap <= 100u) capCenti = vCap * 100u;
        else if (vCap <= 10000u) capCenti = vCap;
        else capCenti = 10000u;
    }
    ULONG socPct = (capCenti + 50u) / 100u;
    if (socPct > 100u) socPct = 100u;
    ULONG remMwh = (ULONG)(((ULONGLONG)fullMwh * (ULONGLONG)capCenti) / 10000ULL);
    if (remMwh > fullMwh) remMwh = fullMwh;

    /* Voltage in mV */
    ULONG voltMv = BATTERY_UNKNOWN_VOLTAGE;
    if (okVolt && vVolt >= 2500000u && vVolt <= 5500000u) {
        voltMv = vVolt / 1000u;
    }

    /* Current: TB710FU ADSP reports negative uA when charging, positive uA when discharging */
    LONG currMa = 0;
    LONG rateMw = BATTERY_UNKNOWN_RATE;
    if (okCurr) {
        LONG rawUa = (LONG)vCurr;
        currMa = -(rawUa / 1000); /* invert: positive = charging, negative = discharging */
        ULONG useMv = (voltMv != BATTERY_UNKNOWN_VOLTAGE) ? voltMv : TB710_NOMINAL_MV;
        rateMw = (LONG)(((LONGLONG)currMa * (LONGLONG)useMv) / 1000LL);
    }

    /* Temperature in tenths of Kelvin */
    ULONG tempDk = 2981u;
    if (okTemp) {
        if (vTemp >= 1000u && vTemp <= 8000u) tempDk = 2731u + (vTemp / 10u);
        else if (vTemp >= 100u && vTemp <= 800u) tempDk = 2731u + vTemp;
    }

    ULONG usbOn = (okUsb && (vUsbOn & 1u)) ? 1u : 0u;
    ULONG usbMv = (okUsbV && vUsbV <= 25000000u) ? (vUsbV / 1000u) : 0u;

    UpdateUsbRptrForCharging(Ext, usbOn);

    /* Raise USB input current limit via BATTMGR_USB_PROPERTY_SET (prop 5) when ADSP
     * falls back to 5V SDP/low-ICL (e.g. non-PD charger without UCSI negotiation). */
    if (!usbOn || !Ext->PrevUsbOnline) {
        Ext->IclSetCooldown = 0u;
        Ext->IclSetFailStreak = 0u;
    }
    Ext->PrevUsbOnline = usbOn;

    if (usbOn && Ext->TargetUsbIclUa >= 500000u) {
        ULONG targetIcl = Ext->TargetUsbIclUa;
        if (targetIcl > TB710_MAX_USB_ICL_UA) targetIcl = TB710_MAX_USB_ICL_UA;
        BOOLEAN safeTemp = (tempDk >= 2781u && tempDk <= 3161u); /* 5..43 C */
        BOOLEAN safeVolt = (voltMv == BATTERY_UNKNOWN_VOLTAGE || voltMv < 4450u);
        BOOLEAN alreadyHighPower = (usbMv >= 7000u && okUsbIcl && vUsbIcl >= 1500000u);
        BOOLEAN needsBoost = (!okUsbIcl || vUsbIcl < targetIcl) && !alreadyHighPower;

        if (Ext->IclSetCooldown > 0u) {
            Ext->IclSetCooldown--;
        } else if (safeTemp && safeVolt && socPct < 99u && needsBoost) {
            ULONG setRes = 0xFFFFFFFFu;
            BOOLEAN setOk = BattmgrSetProp(Ext, BATTMGR_USB_PROPERTY_SET,
                                           USB_PROP_INPUT_CURR_LIMIT, targetIcl, &setRes);
            ULONG newIcl = vUsbIcl;
            BOOLEAN okReadback = BattmgrGetProp(Ext, BATTMGR_USB_PROPERTY_GET,
                                                USB_PROP_INPUT_CURR_LIMIT, &newIcl);
            if (okReadback) {
                vUsbIcl = newIcl;
                okUsbIcl = TRUE;
            }
            if (Ext->LogLen > LOG_BUF_CAP - 512u) Ext->LogLen = 0u;
            LogAppendStr(Ext, "ICL_SET: target="); LogAppendU32(Ext, targetIcl / 1000u);
            LogAppendStr(Ext, "mA ok="); LogAppendU32(Ext, setOk ? 1u : 0u);
            LogAppendStr(Ext, " res="); LogAppendHex(Ext, setRes);
            LogAppendStr(Ext, " rb="); LogAppendU32(Ext, okReadback ? (newIcl / 1000u) : 0u);
            LogAppendStr(Ext, "mA usbV="); LogAppendU32(Ext, usbMv);
            LogAppendStr(Ext, "mV uTyp="); LogAppendU32(Ext, okUsbType ? vUsbType : 0u);
            LogAppendStr(Ext, "\r\n");
            LogFlushFile(Ext);

            if (setOk) {
                Ext->IclSetFailStreak = 0u;
                Ext->IclSetCooldown = 10u; /* re-check in ~30s */
            } else {
                Ext->IclSetFailStreak++;
                Ext->IclSetCooldown = (Ext->IclSetFailStreak >= 3u) ? 200u : 20u;
            }
        }
    }

    /* Windows PowerState bitmask (never set CHARGING and DISCHARGING simultaneously) */
    ULONG ps = 0u;
    if (usbOn) ps |= BATTERY_POWER_ON_LINE;

    if (okStatus && vStatus == 4u) {
        /* Full: if on USB, keep POWER_ON_LINE only */
        if (!usbOn) ps |= BATTERY_DISCHARGING;
    } else if (okCurr && currMa < -50) {
        /* Net discharging even if VBUS is online and ADSP reports st=1 */
        ps |= BATTERY_DISCHARGING;
    } else if (okCurr && currMa > 20) {
        ps |= BATTERY_CHARGING;
    } else if (okStatus && vStatus == 1u) {
        ps |= BATTERY_CHARGING;
    } else if (okStatus && vStatus == 2u) {
        ps |= BATTERY_DISCHARGING;
    } else {
        if (!usbOn) ps |= BATTERY_DISCHARGING;
    }
    if ((ps & BATTERY_DISCHARGING) && socPct <= 5u) {
        ps |= BATTERY_CRITICAL;
    }

    /* Ensure rate sign matches PowerState without faking positive charge on net drain */
    if (rateMw != BATTERY_UNKNOWN_RATE) {
        if ((ps & BATTERY_CHARGING) && rateMw < 0) rateMw = 0;
        else if ((ps & BATTERY_DISCHARGING) && rateMw > 0) rateMw = -rateMw;
    }

    KIRQL oldIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    BOOLEAN first = !Ext->HasValidData;
    ULONG prevPs  = Ext->PowerState;
    ULONG prevSoc = Ext->SocPct;

    Ext->HasValidData           = TRUE;
    Ext->DesignCapacityMwh      = designMwh;
    Ext->FullChargedCapacityMwh = fullMwh;
    Ext->RemainingCapacityMwh   = remMwh;
    Ext->VoltageMv              = voltMv;
    Ext->RateMw                 = rateMw;
    Ext->TempDeciK              = tempDk;
    Ext->CycleCount             = okCyc ? vCycles : 0u;
    Ext->TteSec                 = (okTte && vTte > 0 && vTte < 864000u) ? vTte : BATTERY_UNKNOWN_TIME;
    Ext->PowerState             = ps;
    Ext->SocPct                 = socPct;
    Ext->RawStatus              = okStatus ? vStatus : 0u;
    Ext->UsbOnline              = usbOn;
    Ext->UsbVoltMv              = usbMv;
    Ext->CurrentMa              = currMa;

    BOOLEAN forceNtf = (__atomic_exchange_n(&Ext->ForceNotify, 0, __ATOMIC_SEQ_CST) != 0);
    BOOLEAN notify = FALSE;
    if (first || forceNtf || ps != prevPs || socPct != prevSoc) {
        notify = TRUE;
    } else if (Ext->NotifyEnabled) {
        if (ps != Ext->Notify.PowerState ||
            remMwh <= Ext->Notify.LowCapacity ||
            remMwh >= Ext->Notify.HighCapacity) {
            notify = TRUE;
        }
    }
    KeReleaseSpinLock(&Ext->Lock, oldIrql);

    Ext->OkSamples++;
    if (notify && Ext->ClassHandle) {
        BatteryClassStatusNotify(Ext->ClassHandle);
    }

    if (Ext->OkSamples <= 3u || forceNtf || ps != prevPs || socPct != prevSoc) {
        if (Ext->LogLen > LOG_BUF_CAP - 512u) Ext->LogLen = 0u;
        LogAppendStr(Ext, "SAMPLE #"); LogAppendU32(Ext, Ext->OkSamples);
        LogAppendStr(Ext, ": soc="); LogAppendU32(Ext, socPct);
        LogAppendStr(Ext, "% (raw="); LogAppendU32(Ext, vCap);
        LogAppendStr(Ext, ") V="); LogAppendU32(Ext, voltMv);
        LogAppendStr(Ext, "mV I="); LogAppendS32(Ext, currMa);
        LogAppendStr(Ext, "mA P="); LogAppendS32(Ext, rateMw);
        LogAppendStr(Ext, "mW st="); LogAppendU32(Ext, vStatus);
        LogAppendStr(Ext, " ps="); LogAppendHex(Ext, ps);
        LogAppendStr(Ext, " usb="); LogAppendU32(Ext, usbOn);
        LogAppendStr(Ext, "("); LogAppendU32(Ext, usbMv);
        LogAppendStr(Ext, "mV icl="); LogAppendU32(Ext, okUsbIcl ? (vUsbIcl / 1000u) : 0u);
        LogAppendStr(Ext, "mA uI="); LogAppendS32(Ext, okUsbI ? ((LONG)vUsbI / 1000) : 0);
        LogAppendStr(Ext, "mA uMax="); LogAppendU32(Ext, okUsbMax ? (vUsbMax / 1000u) : 0u);
        LogAppendStr(Ext, "mA uTyp="); LogAppendU32(Ext, okUsbType ? vUsbType : 0u);
        LogAppendStr(Ext, ") T="); LogAppendU32(Ext, tempDk);
        LogAppendStr(Ext, "dK cyc="); LogAppendU32(Ext, Ext->CycleCount);
        LogAppendStr(Ext, " full="); LogAppendU32(Ext, fullMah);
        LogAppendStr(Ext, "mAh\r\n");
        LogFlushFile(Ext);
    }
}

static NTSTATUS TbBattDisplayStateCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    (void)SettingGuid;
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Context;
    if (Ext && Value && ValueLength >= sizeof(ULONG)) {
        LONG off = (*(const ULONG *)Value == 0u) ? 1 : 0;
        if (__atomic_exchange_n(&Ext->DisplayOff, off, __ATOMIC_SEQ_CST) != off) {
            KeSetEvent(&Ext->WakeEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    return STATUS_SUCCESS;
}

static VOID SmemReinitGlink(PTB_BATT_EXT Ext) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    memset(Ext->Chan, 0, sizeof(Ext->Chan));
    Ext->Chan[GLINK_CH_PMIC].Lcid    = GLINK_LOCAL_CID;
    Ext->Chan[GLINK_CH_ADSP].Lcid    = GLINK_LOCAL_CID + 1u;
    Ext->Chan[GLINK_CH_IPCRTR].Lcid  = GLINK_LOCAL_CID + 2u;
    Ext->Chan[GLINK_CH_FASTRPC].Lcid = GLINK_LOCAL_CID + 3u;
    memset(Ext->RemoteIntents, 0, sizeof(Ext->RemoteIntents));
    Ext->VerSent             = 0u;
    Ext->VerAcked            = 0u;
    Ext->NextLocalIntentId   = 1u;
    Ext->OwnTx               = 0u;
    Ext->OwnRx               = 0u;
    Ext->RxAsmLen            = 0u;
    Ext->RxAsmCid            = 0u;
    Ext->LastMsgLen          = 0u;
    Ext->LastMsgSeq          = 0u;
    Ext->GprRspValid         = 0u;
    Ext->FrpcRxHead          = 0u;
    Ext->FrpcRxTail          = 0u;
    Ext->FrpcIdlePolls       = 0u;
    Ext->AdspOpenAttempts    = 0u;
    Ext->AdspGaveUp          = 0u;
    Ext->IpcrtrOpenAttempts  = 0u;
    Ext->IpcrtrGaveUp        = 0u;
    Ext->FastRpcOpenAttempts = 0u;
    Ext->FastRpcGaveUp       = 0u;
    Ext->HandshakeRetries    = 0u;
    Ext->IpcMilestoneMask    = 0u;
    Ext->RptrState           = 0u;
    Ext->RxTraceLines        = 0u;
    Ext->RxRejectLines       = 0u;
    TbIpcImuInit(&Ext->IpcImu);
    Ext->GlinkDesc = NULL;
    Ext->GlinkTx   = NULL;
    Ext->GlinkRx   = NULL;
    KeReleaseSpinLock(&Ext->Lock, irql);

    SleepMs(300u);

    ULONG dOff = 0u, dLen = 0u, txOff = 0u, txLen = 0u, rxOff = 0u, rxLen = 0u;
    BOOLEAN ok = FALSE;
    for (ULONG attempt = 0u; attempt < 10u; attempt++) {
        if (__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) return;
        dOff = dLen = txOff = txLen = rxOff = rxLen = 0u;
        if (SmemAllocOrFindItem(Ext, SMEM_ITEM_GLINK_DESC, 32u, &dOff, &dLen) && dLen >= 16u &&
            SmemAllocOrFindItem(Ext, SMEM_ITEM_GLINK_TX, GLINK_FIFO_SIZE, &txOff, &txLen) &&
            txLen >= 1024u && (txLen & (txLen - 1u)) == 0u) {
            (void)SmemFindItem(Ext->SmemPart, Ext->SmemPartSize, SMEM_ITEM_GLINK_RX, &rxOff, &rxLen);
            ok = TRUE;
            break;
        }
        SleepMs(200u);
    }

    Ext->ReinitCount++;
    if (Ext->LogLen > LOG_BUF_CAP - 1024u) Ext->LogLen = 0u;

    if (!ok) {
        LogAppendStr(Ext, "TB710BATT: S4 resume reinit #");
        LogAppendU32(Ext, Ext->ReinitCount);
        LogAppendStr(Ext, " SMEM find/alloc failed; will retry\r\n");
        LogFlushFile(Ext);
        __atomic_store_n(&Ext->NeedReinit, 1, __ATOMIC_SEQ_CST);
        return;
    }

    irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    Ext->GlinkDesc = (volatile ULONG *)(Ext->SmemPart + dOff);
    Ext->GlinkTx   = (volatile UCHAR *)(Ext->SmemPart + txOff);
    Ext->TxSize    = txLen;
    Ext->TxMask    = txLen - 1u;
    if (rxLen >= 1024u && (rxLen & (rxLen - 1u)) == 0u) {
        Ext->GlinkRx = (volatile UCHAR *)(Ext->SmemPart + rxOff);
        Ext->RxSize  = rxLen;
        Ext->RxMask  = rxLen - 1u;
    }
    KeMemoryBarrier();
    ULONG d0 = Ext->GlinkDesc[0], d1 = Ext->GlinkDesc[1], d2 = Ext->GlinkDesc[2], d3 = Ext->GlinkDesc[3];
    Ext->OwnTx = d1 & Ext->TxMask;
    Ext->OwnRx = (Ext->GlinkRx) ? (d2 & Ext->RxMask) : 0u;
    KeReleaseSpinLock(&Ext->Lock, irql);

    LogAppendStr(Ext, "TB710BATT: S4 resume reinit #");
    LogAppendU32(Ext, Ext->ReinitCount);
    LogAppendStr(Ext, " D=["); LogAppendU32(Ext, d0);
    LogAppendStr(Ext, ","); LogAppendU32(Ext, d1);
    LogAppendStr(Ext, ","); LogAppendU32(Ext, d2);
    LogAppendStr(Ext, ","); LogAppendU32(Ext, d3);
    LogAppendStr(Ext, "]\r\n");
    LogFlushFile(Ext);

    __atomic_store_n(&Ext->ForceNotify, 1, __ATOMIC_SEQ_CST);
    (void)GlinkHandshake(Ext);
    LogFlushFile(Ext);
}

static VOID WorkerThreadProc(PVOID Ctx) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Ctx;
    LogAppendStr(Ext, "TB710BATT v1.0.0.17 started\r\n");
    LogAppendStr(Ext, "TB710BATT v1.0.0.17 cfg: EnableAdspApps=");
    LogAppendU32(Ext, Ext->EnableAdspApps);
    LogAppendStr(Ext, " EnableIpcrtr=");
    LogAppendU32(Ext, Ext->EnableIpcrtr);
    LogAppendStr(Ext, " EnableFastRpc=");
    LogAppendU32(Ext, Ext->EnableFastRpc);
    LogAppendStr(Ext, " RxTrace=");
    LogAppendU32(Ext, Ext->RxTrace);
    LogAppendStr(Ext, " SelfTestGpr=");
    LogAppendU32(Ext, Ext->SelfTestGpr);
    LogAppendStr(Ext, " TargetUsbIclUa=");
    LogAppendU32(Ext, Ext->TargetUsbIclUa);
    LogAppendStr(Ext, "\r\n");
    LogFlushFile(Ext);

    if (!SmemInit(Ext)) {
        LogFlushFile(Ext);
        PsTerminateSystemThread(STATUS_SUCCESS);
        return;
    }
    LogFlushFile(Ext);

    if (!GlinkHandshake(Ext)) {
        LogAppendStr(Ext, "GLINK: initial handshake did not complete; will keep retrying\r\n");
        LogFlushFile(Ext);
    } else {
        LogAppendStr(Ext, "GLINK: PMIC_RTR_ADSP_APPS READY!\r\n");
        LogFlushFile(Ext);
    }

    if (Ext->SelfTestGpr) {
        GprSelfTest(Ext);   /* one-shot, registry gated: blocks until done */
    }

    LONG prevDispOff = 0;
    while (!__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) {
        if (__atomic_load_n(&Ext->Suspended, __ATOMIC_SEQ_CST)) {
            KeClearEvent(&Ext->WakeEvent);
            if (__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) break;
            if (__atomic_load_n(&Ext->Suspended, __ATOMIC_SEQ_CST)) {
                LARGE_INTEGER suspTo;
                suspTo.QuadPart = -(200LL * 10000LL);
                PVOID waitObjs[2] = { &Ext->StopEvent, &Ext->WakeEvent };
                NTSTATUS wt = KeWaitForMultipleObjects(2u, waitObjs, WaitAny, Executive, KernelMode, FALSE, &suspTo, NULL);
                if (wt == STATUS_SUCCESS) break;
            }
            continue;
        }
        if (__atomic_exchange_n(&Ext->NeedReinit, 0, __ATOMIC_SEQ_CST) != 0) {
            SmemReinitGlink(Ext);
            if (__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) break;
        }
        Ext->PollCount++;
        if (!Ext->Chan[GLINK_CH_PMIC].Ready) {
            GlinkHandshake(Ext);
            Ext->HandshakeRetries++;
            if (!Ext->Chan[GLINK_CH_PMIC].Ready &&
                Ext->HandshakeRetries <= GLINK_HS_RETRY_LOG_MAX) {
                /* The old build retried silently, so a stall looked like a dead driver. */
                LogAppendStr(Ext, "GLINK: pmic handshake retry #");
                LogAppendU32(Ext, Ext->HandshakeRetries);
                LogAppendStr(Ext, " ver=");
                LogAppendU32(Ext, Ext->VerAcked);
                LogAppendStr(Ext, " ack=");
                LogAppendU32(Ext, Ext->Chan[GLINK_CH_PMIC].OpenAcked);
                LogAppendStr(Ext, " remote=");
                LogAppendU32(Ext, Ext->Chan[GLINK_CH_PMIC].RemoteOpen);
                LogAppendStr(Ext, "\r\n");
            }
            LogFlushFile(Ext);
        }
        if (Ext->Chan[GLINK_CH_PMIC].Ready) {
            LONG curDispOff = __atomic_load_n(&Ext->DisplayOff, __ATOMIC_SEQ_CST);
            if (Ext->EnableIpcrtr && Ext->Chan[GLINK_CH_IPCRTR].Ready && curDispOff != prevDispOff) {
                if (curDispOff != 0) {
                    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
                    TbIpcSuspendClient(&Ext->IpcImu);
                    KeReleaseSpinLock(&Ext->Lock, irql);
                    GlinkIpcrtrDrainTx(Ext);
                } else {
                    GlinkPollRx(Ext);
                    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
                    TbIpcResumeClient(&Ext->IpcImu);
                    KeReleaseSpinLock(&Ext->Lock, irql);
                    GlinkIpcrtrDrainTx(Ext);
                }
                prevDispOff = curDispOff;
            }
            if (Ext->EnableAdspApps) GlinkAdspTick(Ext);    /* never races the battery */
            if (Ext->EnableIpcrtr)   GlinkIpcrtrTick(Ext);  /* QRTR / SSC QSH IMU */
            if (Ext->EnableFastRpc)  GlinkFastRpcTick(Ext); /* FastRPC sensors_pd */
            PollBatteryOnce(Ext);
            if (Ext->EnableIpcrtr && Ext->Chan[GLINK_CH_IPCRTR].Ready && curDispOff == 0) {
                GlinkIpcrtrDrainTx(Ext);
            }
        }

        KeClearEvent(&Ext->WakeEvent);
        if (__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) break;
        ULONG pollMs = (Ext->Chan[GLINK_CH_PMIC].Ready &&
                        __atomic_load_n(&Ext->DisplayOff, __ATOMIC_SEQ_CST) != 0)
                     ? TB710_SLEEP_POLL_INTERVAL_MS
                     : TB710_POLL_INTERVAL_MS;
        LARGE_INTEGER timeout;
        timeout.QuadPart = -((LONGLONG)pollMs * 10000LL);
        PVOID waitObjs[2] = { &Ext->StopEvent, &Ext->WakeEvent };
        NTSTATUS wt = KeWaitForMultipleObjects(2u, waitObjs, WaitAny, Executive, KernelMode, FALSE, &timeout, NULL);
        if (wt == STATUS_SUCCESS) break;
    }

    if (Ext->GlinkTx) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        for (ULONG c = 0; c < GLINK_CH_COUNT; c++) {
            if (Ext->Chan[c].OpenSent) GlinkSendCmd8(Ext, GLINK_CMD_CLOSE, Ext->Chan[c].Lcid, 0u);
        }
        KeReleaseSpinLock(&Ext->Lock, irql);
        SleepMs(20);
        GlinkPollRx(Ext);
    }
    LogAppendStr(Ext, "TB710BATT worker exiting\r\n");
    LogFlushFile(Ext);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ---- Battery Class Minidriver Callbacks ---- */
static NTSTATUS TbBattQueryTag(PVOID Context, PULONG BatteryTag) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Context;
    (void)Ext;
    if (!BatteryTag) return STATUS_INVALID_PARAMETER;
    *BatteryTag = TB710_BATT_TAG;
    return STATUS_SUCCESS;
}

static NTSTATUS TbBattQueryInformation(
    PVOID Context,
    ULONG BatteryTag,
    BATTERY_QUERY_INFORMATION_LEVEL Level,
    LONG AtRate,
    PVOID Buffer,
    ULONG BufferLength,
    PULONG ReturnedLength)
{
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Context;
    if (BatteryTag != TB710_BATT_TAG) return STATUS_NO_SUCH_DEVICE;
    if (!ReturnedLength) return STATUS_INVALID_PARAMETER;
    *ReturnedLength = 0;

    static const WCHAR kDevName[]  = L"Lenovo TB710FU Battery";
    static const WCHAR kMfgName[]  = L"Lenovo";
    static const WCHAR kUniqueId[] = L"TB710FU-SM8650-BATTMGR";

    KIRQL oldIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    BOOLEAN valid  = Ext->HasValidData;
    ULONG design   = valid ? Ext->DesignCapacityMwh : TB710_DESIGN_MWH;
    ULONG full     = valid ? Ext->FullChargedCapacityMwh : TB710_DESIGN_MWH;
    ULONG rem      = valid ? Ext->RemainingCapacityMwh : (TB710_DESIGN_MWH / 2u);
    ULONG tempDk   = valid ? Ext->TempDeciK : 2981u;
    ULONG cycles   = valid ? Ext->CycleCount : 0u;
    ULONG tteSec   = valid ? Ext->TteSec : BATTERY_UNKNOWN_TIME;
    ULONG ps       = valid ? Ext->PowerState : BATTERY_POWER_ON_LINE;
    LONG  rateMw   = valid ? Ext->RateMw : 0;
    KeReleaseSpinLock(&Ext->Lock, oldIrql);

    BATTERY_INFORMATION bi;
    BATTERY_REPORTING_SCALE scale;
    ULONG ulongVal = 0;
    const VOID *src = NULL;
    ULONG len = 0;

    switch (Level) {
    case BatteryInformation:
        memset(&bi, 0, sizeof(bi));
        bi.Capabilities = BATTERY_SYSTEM_BATTERY;
        bi.Technology = 1;
        bi.Chemistry[0] = 'L'; bi.Chemistry[1] = 'I'; bi.Chemistry[2] = 'O'; bi.Chemistry[3] = 'N';
        bi.DesignedCapacity = design;
        bi.FullChargedCapacity = full;
        bi.DefaultAlert1 = (full * 5u) / 100u;
        bi.DefaultAlert2 = (full * 10u) / 100u;
        bi.CriticalBias = 0;
        bi.CycleCount = cycles;
        src = &bi;
        len = sizeof(bi);
        break;

    case BatteryGranularityInformation:
        scale.Granularity = 10u;
        scale.Capacity = full;
        src = &scale;
        len = sizeof(scale);
        break;

    case BatteryTemperature:
        ulongVal = tempDk;
        src = &ulongVal;
        len = sizeof(ulongVal);
        break;

    case BatteryEstimatedTime: {
        LONG useRate = (AtRate != 0) ? AtRate : rateMw;
        if ((ps & BATTERY_DISCHARGING) && useRate < -50 && useRate != BATTERY_UNKNOWN_RATE) {
            ULONG absRate = (ULONG)(-(LONGLONG)useRate);
            ulongVal = (ULONG)(((ULONGLONG)rem * 3600ULL) / absRate);
        } else if ((ps & BATTERY_DISCHARGING) && tteSec != BATTERY_UNKNOWN_TIME) {
            ulongVal = tteSec;
        } else {
            ulongVal = BATTERY_UNKNOWN_TIME;
        }
        src = &ulongVal;
        len = sizeof(ulongVal);
        break;
    }

    case BatteryDeviceName:
        src = kDevName;
        len = sizeof(kDevName);
        break;

    case BatteryManufactureName:
        src = kMfgName;
        len = sizeof(kMfgName);
        break;

    case BatteryUniqueID:
        src = kUniqueId;
        len = sizeof(kUniqueId);
        break;

    default:
        return STATUS_INVALID_DEVICE_REQUEST;
    }

    *ReturnedLength = len;
    if (BufferLength < len) return STATUS_BUFFER_TOO_SMALL;
    if (src && Buffer && len > 0) {
        memcpy(Buffer, src, len);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS TbBattQueryStatus(PVOID Context, ULONG BatteryTag, PBATTERY_STATUS BatteryStatus) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Context;
    if (BatteryTag != TB710_BATT_TAG) return STATUS_NO_SUCH_DEVICE;
    if (!BatteryStatus) return STATUS_INVALID_PARAMETER;

    KIRQL oldIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    if (Ext->HasValidData) {
        BatteryStatus->PowerState = Ext->PowerState;
        BatteryStatus->Capacity   = Ext->RemainingCapacityMwh;
        BatteryStatus->Voltage    = Ext->VoltageMv;
        BatteryStatus->Rate       = Ext->RateMw;
    } else {
        BatteryStatus->PowerState = BATTERY_POWER_ON_LINE;
        BatteryStatus->Capacity   = BATTERY_UNKNOWN_CAPACITY;
        BatteryStatus->Voltage    = BATTERY_UNKNOWN_VOLTAGE;
        BatteryStatus->Rate       = BATTERY_UNKNOWN_RATE;
    }
    KeReleaseSpinLock(&Ext->Lock, oldIrql);
    return STATUS_SUCCESS;
}

static NTSTATUS TbBattSetStatusNotify(PVOID Context, ULONG BatteryTag, PBATTERY_NOTIFY BatteryNotify) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Context;
    if (BatteryTag != TB710_BATT_TAG) return STATUS_NO_SUCH_DEVICE;
    if (!BatteryNotify) return STATUS_INVALID_PARAMETER;

    KIRQL oldIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    Ext->Notify = *BatteryNotify;
    Ext->NotifyEnabled = TRUE;
    KeReleaseSpinLock(&Ext->Lock, oldIrql);
    return STATUS_SUCCESS;
}

static NTSTATUS TbBattDisableStatusNotify(PVOID Context) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Context;
    KIRQL oldIrql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
    Ext->NotifyEnabled = FALSE;
    KeReleaseSpinLock(&Ext->Lock, oldIrql);
    return STATUS_SUCCESS;
}

static NTSTATUS TbBattSetInformation(PVOID Context, ULONG BatteryTag, BATTERY_SET_INFORMATION_LEVEL Level, PVOID Buffer) {
    (void)Context; (void)BatteryTag; (void)Level; (void)Buffer;
    return STATUS_NOT_SUPPORTED;
}

/* ---- \Device\TB710ADSP control device (GPR ABI for tb710audio) ---- */
#define TB710_ADSP_DEVICE_NAME L"\\Device\\TB710ADSP"
#define TB710_ADSP_SYMLINK_NAME L"\\??\\TB710ADSP"
/* SYSTEM + Administrators full access; only kernel clients open it in practice. */
#define TB710_ADSP_SDDL L"D:P(A;;GA;;;SY)(A;;GA;;;BA)"

static PDEVICE_OBJECT g_AdspDevice;
static UNICODE_STRING g_AdspSymlinkName;  /* kept in static storage for IoDeleteSymbolicLink */
/* shortcut: g_AdspExt is cleared on REMOVE_DEVICE, so an IOCTL still in flight can race the
 * FDO teardown; upgrade to reference counting if the battery device becomes hot-removable. */
static PTB_BATT_EXT g_AdspExt;

static NTSTATUS TbAdspDeviceControl(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    PTB_BATT_EXT Ext = g_AdspExt;
    NTSTATUS st = STATUS_INVALID_DEVICE_REQUEST;
    ULONG info = 0;
    PVOID buf = Irp->SystemBuffer;
    ULONG inLen = sp->Parameters.DeviceIoControl.InputBufferLength;
    ULONG outLen = sp->Parameters.DeviceIoControl.OutputBufferLength;

    if (!Ext) {
        st = STATUS_DEVICE_NOT_READY;
        goto done;
    }

    switch (sp->Parameters.DeviceIoControl.IoControlCode) {
    case TB710_IOCTL_GPR_SEND: {
        TB710_GPR_SEND_REQ *req = (TB710_GPR_SEND_REQ *)buf;
        if (!req || inLen < 20u || outLen < sizeof(TB710_GPR_SEND_RSP)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (req->PayloadLen > TB710_GPR_MAX_PAYLOAD || req->PayloadLen > inLen - 20u) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        st = GprSendAndWait(Ext, req->DstPort, req->SrcPort, req->Token, req->Opcode,
                            req->Payload, req->PayloadLen, 0u, (PTB710_GPR_SEND_RSP)buf);
        info = sizeof(TB710_GPR_SEND_RSP);
        if (!NT_SUCCESS(st)) LogFlushFile(Ext);   /* PASSIVE_LEVEL, see [GPR] fail line */
        break;
    }
    case TB710_IOCTL_ADSP_STATE: {
        TB710_ADSP_STATE_RSP *state = (TB710_ADSP_STATE_RSP *)buf;
        if (!state || outLen < sizeof(TB710_ADSP_STATE_RSP)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        state->GlinkReady  = Ext->Chan[GLINK_CH_ADSP].Ready;
        state->PmicRtrReady = Ext->Chan[GLINK_CH_PMIC].Ready;
        state->RxPackets   = Ext->GprRxPackets;
        state->TxPackets   = Ext->GprTxPackets;
        state->RxDropped   = Ext->GprRxDropped;
        KeReleaseSpinLock(&Ext->Lock, irql);
        st = STATUS_SUCCESS;
        info = sizeof(TB710_ADSP_STATE_RSP);
        break;
    }
    case TB710_IOCTL_BATTMGR_PROP: {
        if (!buf || inLen < sizeof(TB710_BATTMGR_PROP_REQ) || outLen < sizeof(TB710_BATTMGR_PROP_RSP)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        TB710_BATTMGR_PROP_REQ req = *(TB710_BATTMGR_PROP_REQ *)buf;
        if (req.Opcode < 0x30u || req.Opcode > 0x35u) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        ULONG val = 0u, res = 0xFFFFFFFFu;
        BOOLEAN ok = BattmgrPropExchange(Ext, req.Opcode, req.Property, req.Value, &val, &res);
        TB710_BATTMGR_PROP_RSP *rsp = (TB710_BATTMGR_PROP_RSP *)buf;
        rsp->Ok       = ok ? 1u : 0u;
        rsp->Value    = val;
        rsp->Result   = res;
        rsp->Reserved = 0u;
        st = STATUS_SUCCESS;
        info = sizeof(TB710_BATTMGR_PROP_RSP);
        break;
    }
    case TB710_IOCTL_SPMI_OBS_READ: {
        if (!buf || inLen < sizeof(TB710_SPMI_OBS_REQ) || outLen < sizeof(TB710_SPMI_OBS_RSP)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        TB710_SPMI_OBS_REQ req = *(TB710_SPMI_OBS_REQ *)buf;
        if (req.Count == 0u || req.Count > 64u || req.RegOff + req.Count > 256u) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        TB710_SPMI_OBS_RSP *rsp = (TB710_SPMI_OBS_RSP *)buf;
        memset(rsp, 0, sizeof(*rsp));
        ULONG apid = 0xFFFFFFFFu;
        BOOLEAN ok = SpmiObsReadBytes(Ext, req.Ppid, req.RegOff, req.Count, &apid, rsp->Data);
        rsp->Ok    = ok ? 1u : 0u;
        rsp->Apid  = apid;
        rsp->Count = ok ? req.Count : 0u;
        st = STATUS_SUCCESS;
        info = sizeof(TB710_SPMI_OBS_RSP);
        break;
    }
    case TB710_IOCTL_IMU_SNAPSHOT: {
        if (!buf || outLen < TB710_IMU_SNAPSHOT_V1_SIZE) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (Ext->EnableIpcrtr && Ext->Chan[GLINK_CH_IPCRTR].Ready) {
            GlinkPollRx(Ext);
            GlinkIpcrtrDrainTx(Ext);
        }
        TB710_IMU_SNAPSHOT snap;
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        TbIpcFillSnapshot(&Ext->IpcImu, Ext->Chan[GLINK_CH_IPCRTR].Ready, &snap);
        KeReleaseSpinLock(&Ext->Lock, irql);
        ULONG copyLen = (outLen >= sizeof(TB710_IMU_SNAPSHOT))
                        ? (ULONG)sizeof(TB710_IMU_SNAPSHOT)
                        : TB710_IMU_SNAPSHOT_V1_SIZE;
        snap.Size = copyLen;
        memcpy(buf, &snap, copyLen);
        st = STATUS_SUCCESS;
        info = copyLen;
        break;
    }
    case TB710_IOCTL_IMU_REQUERY: {
        if (Ext->EnableIpcrtr && Ext->Chan[GLINK_CH_IPCRTR].Ready) {
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
            TbIpcRequerySuids(&Ext->IpcImu);
            KeReleaseSpinLock(&Ext->Lock, irql);
            GlinkIpcrtrDrainTx(Ext);
            GlinkPollRx(Ext);
            st = STATUS_SUCCESS;
        } else {
            st = STATUS_DEVICE_NOT_READY;
        }
        break;
    }
    case TB710_IOCTL_FRPC_STATE: {
        if (!buf || outLen < sizeof(TB710_FRPC_STATE_RSP)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (Ext->EnableFastRpc) GlinkPollRx(Ext);
        TB710_FRPC_STATE_RSP *rsp = (TB710_FRPC_STATE_RSP *)buf;
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
        rsp->Ready      = Ext->Chan[GLINK_CH_FASTRPC].Ready;
        rsp->OpenAcked  = Ext->Chan[GLINK_CH_FASTRPC].OpenAcked;
        rsp->RemoteOpen = Ext->Chan[GLINK_CH_FASTRPC].RemoteOpen;
        rsp->TxPackets  = Ext->FrpcTxPackets;
        rsp->RxPackets  = Ext->FrpcRxPackets;
        rsp->RxDropped  = Ext->FrpcRxDropped;
        rsp->RxPending  = (Ext->FrpcRxHead + FRPC_RXQ_SLOTS - Ext->FrpcRxTail) % FRPC_RXQ_SLOTS;
        rsp->Reserved   = 0u;
        KeReleaseSpinLock(&Ext->Lock, irql);
        st = STATUS_SUCCESS;
        info = sizeof(TB710_FRPC_STATE_RSP);
        break;
    }
    case TB710_IOCTL_FRPC_SEND: {
        if (!buf || inLen < sizeof(TB710_FRPC_SEND_REQ)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        TB710_FRPC_SEND_REQ req = *(TB710_FRPC_SEND_REQ *)buf;
        if (req.Len == 0u || req.Len > FRPC_RXQ_MAX) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        if (!Ext->EnableFastRpc || !Ext->Chan[GLINK_CH_FASTRPC].Ready) {
            st = STATUS_DEVICE_NOT_READY;
            break;
        }
        KeWaitForSingleObject(&Ext->FrpcTxMutex, Executive, KernelMode, FALSE, NULL);
        Ext->FrpcIdlePolls = 0u;
        BOOLEAN ok = GlinkSendPayload(Ext, GLINK_CH_FASTRPC, req.Data, req.Len);
        if (ok) Ext->FrpcTxPackets++;
        KeReleaseMutex(&Ext->FrpcTxMutex, FALSE);
        st = ok ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
        break;
    }
    case TB710_IOCTL_FRPC_RECV: {
        if (!buf || inLen < sizeof(TB710_FRPC_RECV_REQ) || outLen < sizeof(TB710_FRPC_RECV_RSP)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ULONG timeoutMs = ((TB710_FRPC_RECV_REQ *)buf)->TimeoutMs;
        if (timeoutMs > 2000u) timeoutMs = 2000u;
        TB710_FRPC_RECV_RSP *rsp = (TB710_FRPC_RECV_RSP *)buf;
        memset(rsp, 0, sizeof(*rsp));
        if (!Ext->EnableFastRpc || !Ext->Chan[GLINK_CH_FASTRPC].Ready) {
            st = STATUS_DEVICE_NOT_READY;
            break;
        }
        /* At 15.625ms tick, sleeping 2ms per RPC stretches ~3828 boot FastRPC calls past ADSP's
         * ~25s sensors_pd watchdog; micro-poll briefly only while an RPC burst is active. */
        LARGE_INTEGER qFreq;
        LARGE_INTEGER qStart = KeQueryPerformanceCounter(&qFreq);
        ULONG spinLeft = (Ext->FrpcIdlePolls == 0u && timeoutMs > 0u) ? 40u : 0u;
        for (;;) {
            GlinkPollRx(Ext);
            BOOLEAN got = FALSE;
            KIRQL irql = KeAcquireSpinLockRaiseToDpc(&Ext->Lock);
            if (Ext->FrpcRxHead != Ext->FrpcRxTail) {
                ULONG idx = Ext->FrpcRxTail;
                ULONG rlen = Ext->FrpcRxLen[idx];
                if (rlen > FRPC_RXQ_MAX) rlen = FRPC_RXQ_MAX;
                rsp->HasMsg = 1u;
                rsp->Len = rlen;
                memcpy(rsp->Data, Ext->FrpcRxData[idx], rlen);
                Ext->FrpcRxTail = (idx + 1u) % FRPC_RXQ_SLOTS;
                got = TRUE;
            }
            KeReleaseSpinLock(&Ext->Lock, irql);
            if (got) {
                Ext->FrpcIdlePolls = 0u;
                break;
            }
            if (__atomic_load_n(&Ext->Stopping, __ATOMIC_SEQ_CST)) {
                break;
            }
            ULONG elapsed = ElapsedMs(qStart, qFreq);
            if (elapsed >= timeoutMs) {
                break;
            }
            if (spinLeft > 0u) {
                spinLeft--;
                KeStallExecutionProcessor(50);
                continue;
            }
            if (Ext->FrpcIdlePolls < 100u) Ext->FrpcIdlePolls++;
            ULONG step = (Ext->FrpcIdlePolls < 8u) ? 16u : 250u;
            if (step > timeoutMs - elapsed) step = timeoutMs - elapsed;
            LARGE_INTEGER iv;
            iv.QuadPart = -((LONGLONG)step * 10000LL);
            if (KeWaitForSingleObject(&Ext->StopEvent, Executive, KernelMode, FALSE, &iv) == STATUS_SUCCESS) {
                break;
            }
        }
        st = STATUS_SUCCESS;
        info = sizeof(TB710_FRPC_RECV_RSP);
        break;
    }
    default:
        break;
    }

done:
    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IofCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static VOID TbAdspDeleteControlDevice(VOID) {
    if (g_AdspDevice) {
        IoDeleteSymbolicLink(&g_AdspSymlinkName);
        IoDeleteDevice(g_AdspDevice);
        g_AdspDevice = NULL;
    }
    g_AdspExt = NULL;
}

/* Battery-class-device independent: separate FDO-less device object, not in the PnP path. */
static NTSTATUS TbAdspCreateControlDevice(PDRIVER_OBJECT DriverObject) {
    UNICODE_STRING devName;
    UNICODE_STRING sddl;
    /* Invented class GUID: only lets an admin override the device ACL via the registry. */
    static const GUID tb710AdspClassGuid =
        { 0x9c3b0e11, 0x4a6d, 0x4e0b, { 0x8f, 0x2c, 0x71, 0x8d, 0x55, 0x1e, 0x2a, 0x01 } };

    RtlInitUnicodeString(&devName, TB710_ADSP_DEVICE_NAME);
    RtlInitUnicodeString(&sddl, TB710_ADSP_SDDL);

    PDEVICE_OBJECT dev = NULL;
    NTSTATUS st = IoCreateDeviceSecure(DriverObject, 0, &devName, FILE_DEVICE_UNKNOWN,
                                       FILE_DEVICE_SECURE_OPEN, FALSE, &sddl,
                                       &tb710AdspClassGuid, &dev);
    if (!NT_SUCCESS(st)) return st;

    dev->Flags |= DO_BUFFERED_IO;
    dev->Flags &= ~DO_DEVICE_INITIALIZING;

    RtlInitUnicodeString(&g_AdspSymlinkName, TB710_ADSP_SYMLINK_NAME);
    st = IoCreateSymbolicLink(&g_AdspSymlinkName, &devName);
    if (!NT_SUCCESS(st)) {
        IoDeleteDevice(dev);
        return st;
    }
    g_AdspDevice = dev;
    return STATUS_SUCCESS;
}

/* ---- WDM Dispatch ---- */
static NTSTATUS TbBattSyncComplete(PDEVICE_OBJECT Dev, PIRP Irp, PVOID Ctx) {
    (void)Dev; (void)Irp;
    KeSetEvent((PKEVENT)Ctx, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

static NTSTATUS TbBattForwardSync(PTB_BATT_EXT Ext, PIRP Irp) {
    KEVENT ev;
    KeInitializeEvent(&ev, NotificationEvent, FALSE);
    IoCopyCurrentIrpStackLocationToNext(Irp);
    IoSetCompletionRoutine(Irp, TbBattSyncComplete, &ev);
    NTSTATUS st = IofCallDriver(Ext->LowerDevice, Irp);
    if (st == STATUS_PENDING) {
        KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
        st = Irp->IoStatus.Status;
    }
    return st;
}

static VOID TbBattStopWorkerAndUnmap(PTB_BATT_EXT Ext) {
    if (Ext->PowerCbReg) {
        (VOID)PoUnregisterPowerSettingCallback(Ext->PowerCbReg);
        Ext->PowerCbReg = NULL;
    }
    __atomic_store_n(&Ext->Stopping, 1, __ATOMIC_SEQ_CST);
    KeSetEvent(&Ext->StopEvent, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&Ext->WakeEvent, IO_NO_INCREMENT, FALSE);
    if (Ext->WorkerThread) {
        KeWaitForSingleObject(Ext->WorkerThread, Executive, KernelMode, FALSE, NULL);
        ObfDereferenceObject(Ext->WorkerThread);
        Ext->WorkerThread = NULL;
    }
    if (Ext->SpmiRptrCh) { MmUnmapIoSpace((PVOID)Ext->SpmiRptrCh, 0x1000u); Ext->SpmiRptrCh = NULL; }
    if (Ext->SpmiObs)    { MmUnmapIoSpace((PVOID)Ext->SpmiObs, SPMI_OBS_SIZE); Ext->SpmiObs = NULL; }
    if (Ext->SpmiCnfg)   { MmUnmapIoSpace((PVOID)Ext->SpmiCnfg, SPMI_CNFG_SIZE); Ext->SpmiCnfg = NULL; }
    if (Ext->SpmiCore)   { MmUnmapIoSpace((PVOID)Ext->SpmiCore, SPMI_CORE_SIZE); Ext->SpmiCore = NULL; }
    if (Ext->IpccBase) { MmUnmapIoSpace((PVOID)Ext->IpccBase, 0x1000u); Ext->IpccBase = NULL; }
    if (Ext->HwLock3)  { MmUnmapIoSpace((PVOID)Ext->HwLock3, 0x1000u);  Ext->HwLock3 = NULL; }
    if (Ext->SmemPart) { MmUnmapIoSpace((PVOID)Ext->SmemPart, Ext->SmemPartSize); Ext->SmemPart = NULL; }
    Ext->GlinkDesc = NULL;
    Ext->GlinkTx = NULL;
    Ext->GlinkRx = NULL;
}

static NTSTATUS TbBattCreateClose(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IofCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static NTSTATUS TbBattDeviceControl(PDEVICE_OBJECT Dev, PIRP Irp) {
    if (Dev == g_AdspDevice) return TbAdspDeviceControl(Dev, Irp);
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Dev->DeviceExtension;
    NTSTATUS st = STATUS_NOT_SUPPORTED;
    if (Ext->ClassHandle) {
        st = BatteryClassIoctl(Ext->ClassHandle, Irp);
    }
    if (st == STATUS_NOT_SUPPORTED) {
        IoSkipCurrentIrpStackLocation(Irp);
        st = IofCallDriver(Ext->LowerDevice, Irp);
    }
    return st;
}

static NTSTATUS TbBattPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Dev->DeviceExtension;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st;

    switch (sp->MinorFunction) {
    case IRP_MN_START_DEVICE:
        st = TbBattForwardSync(Ext, Irp);
        if (NT_SUCCESS(st)) {
            BATTERY_MINIPORT_INFO info;
            memset(&info, 0, sizeof(info));
            info.MajorVersion        = BATTERY_CLASS_MAJOR_VERSION;
            info.MinorVersion        = BATTERY_CLASS_MINOR_VERSION;
            info.Context             = Ext;
            info.QueryTag            = TbBattQueryTag;
            info.QueryInformation    = TbBattQueryInformation;
            info.SetInformation      = TbBattSetInformation;
            info.QueryStatus         = TbBattQueryStatus;
            info.SetStatusNotify     = TbBattSetStatusNotify;
            info.DisableStatusNotify = TbBattDisableStatusNotify;
            info.Pdo                 = Ext->Pdo;
            info.DeviceName          = NULL;

            st = BatteryClassInitializeDevice(&info, &Ext->ClassHandle);
            if (NT_SUCCESS(st)) {
                __atomic_store_n(&Ext->Stopping, 0, __ATOMIC_SEQ_CST);
                KeInitializeEvent(&Ext->StopEvent, NotificationEvent, FALSE);
                KeInitializeEvent(&Ext->WakeEvent, NotificationEvent, FALSE);
                if (!Ext->PowerCbReg) {
                    (VOID)PoRegisterPowerSettingCallback(NULL, &kBattGuidConsoleDisplayState, TbBattDisplayStateCb, Ext, &Ext->PowerCbReg);
                }
                HANDLE hThread = NULL;
                OBJECT_ATTRIBUTES oa;
                InitObjAttr(&oa, NULL, OBJ_KERNEL_HANDLE);
                NTSTATUS tst = PsCreateSystemThread(
                    &hThread, THREAD_ALL_ACCESS, &oa, NULL, NULL, WorkerThreadProc, Ext);
                if (NT_SUCCESS(tst) && hThread) {
                    ObReferenceObjectByHandle(hThread, THREAD_ALL_ACCESS, NULL, KernelMode, &Ext->WorkerThread, NULL);
                    ZwClose(hThread);
                }
            }
        }
        Irp->IoStatus.Status = st;
        IofCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;

    case IRP_MN_QUERY_REMOVE_DEVICE:
    case IRP_MN_CANCEL_REMOVE_DEVICE:
    case IRP_MN_QUERY_STOP_DEVICE:
    case IRP_MN_CANCEL_STOP_DEVICE:
    case IRP_MN_STOP_DEVICE:
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        return IofCallDriver(Ext->LowerDevice, Irp);

    case IRP_MN_SURPRISE_REMOVAL:
        __atomic_store_n(&Ext->Stopping, 1, __ATOMIC_SEQ_CST);
        KeSetEvent(&Ext->StopEvent, IO_NO_INCREMENT, FALSE);
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        return IofCallDriver(Ext->LowerDevice, Irp);

    case IRP_MN_REMOVE_DEVICE:
        g_AdspExt = NULL;
        TbBattStopWorkerAndUnmap(Ext);
        if (Ext->ClassHandle) {
            BatteryClassUnload(Ext->ClassHandle);
            Ext->ClassHandle = NULL;
        }
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        st = IofCallDriver(Ext->LowerDevice, Irp);
        IoDetachDevice(Ext->LowerDevice);
        IoDeleteDevice(Dev);
        return st;

    case IRP_MN_QUERY_CAPABILITIES:
        st = TbBattForwardSync(Ext, Irp);
        if (NT_SUCCESS(st) && sp->Parameters.DeviceCapabilities.Capabilities) {
            sp->Parameters.DeviceCapabilities.Capabilities->Flags |= (1u << 7) | (1u << 8); /* SilentInstall | RawDeviceOK */
        }
        Irp->IoStatus.Status = st;
        IofCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;

    default:
        IoSkipCurrentIrpStackLocation(Irp);
        return IofCallDriver(Ext->LowerDevice, Irp);
    }
}

static NTSTATUS TbBattPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Dev->DeviceExtension;
    if (Dev == g_AdspDevice || !Ext) {
        PoStartNextPowerIrp(Irp);
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IofCompleteRequest(Irp, IO_NO_INCREMENT);
        return STATUS_SUCCESS;
    }
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    if (sp->MinorFunction == IRP_MN_SET_POWER && sp->Parameters.Power.Type == SystemPowerState) {
        ULONG sysState = sp->Parameters.Power.State;
        if (sysState >= PowerSystemSleeping1) {
            __atomic_store_n(&Ext->Suspended, 1, __ATOMIC_SEQ_CST);
            __atomic_store_n(&Ext->WasSleeping, 1, __ATOMIC_SEQ_CST);
        } else if (sysState == PowerSystemWorking) {
            if (__atomic_exchange_n(&Ext->WasSleeping, 0, __ATOMIC_SEQ_CST) != 0) {
                __atomic_store_n(&Ext->NeedReinit, 1, __ATOMIC_SEQ_CST);
            }
            __atomic_store_n(&Ext->Suspended, 0, __ATOMIC_SEQ_CST);
            KeSetEvent(&Ext->WakeEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(Ext->LowerDevice, Irp);
}

static NTSTATUS TbBattSystemControl(PDEVICE_OBJECT Dev, PIRP Irp) {
    PTB_BATT_EXT Ext = (PTB_BATT_EXT)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IofCallDriver(Ext->LowerDevice, Irp);
}

static NTSTATUS TbBattAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Pdo) {
    PDEVICE_OBJECT fdo = NULL;
    NTSTATUS st = IoCreateDevice(
        DriverObject, sizeof(TB_BATT_EXT), NULL, FILE_DEVICE_BATTERY,
        FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(st)) return st;

    PTB_BATT_EXT Ext = (PTB_BATT_EXT)fdo->DeviceExtension;
    memset(Ext, 0, sizeof(*Ext));
    Ext->Fdo = fdo;
    Ext->Pdo = Pdo;
    KeInitializeSpinLock(&Ext->Lock);
    KeInitializeEvent(&Ext->StopEvent, NotificationEvent, FALSE);
    KeInitializeMutex(&Ext->GprMutex, 0u);
    KeInitializeMutex(&Ext->PmicMutex, 0u);
    KeInitializeMutex(&Ext->IpcTxMutex, 0u);
    KeInitializeMutex(&Ext->FrpcTxMutex, 0u);
    TbIpcImuInit(&Ext->IpcImu);
    Ext->SelfTestGpr = (RegGetDword(L"tb710batt\\Parameters", L"SelfTestGpr", 0u) == 1u) ? 1u : 0u;
    /* The audio channel is opt-in: with the gate closed this build is the plain battery
     * driver and touches no other GLINK channel (see NOTES.md, v1.0.0.1 regression). */
    Ext->EnableAdspApps = (RegGetDword(L"tb710batt\\Parameters", L"EnableAdspApps", 0u) == 1u) ? 1u : 0u;
    Ext->EnableIpcrtr = (RegGetDword(L"tb710batt\\Parameters", L"EnableIpcrtr", 1u) != 0u) ? 1u : 0u;
    Ext->EnableFastRpc = (RegGetDword(L"tb710batt\\Parameters", L"EnableFastRpc", 1u) != 0u) ? 1u : 0u;
    Ext->RxTrace = (RegGetDword(L"tb710batt\\Parameters", L"RxTrace", 1u) != 0u) ? 1u : 0u;
    Ext->TargetUsbIclUa = RegGetDword(L"tb710batt\\Parameters", L"TargetUsbIclUa", TB710_DEFAULT_USB_ICL_UA);
    Ext->ManageUsbRptr = (RegGetDword(L"tb710batt\\Parameters", L"ManageUsbRptr", 0u) == 1u) ? 1u : 0u;

    Ext->LowerDevice = IoAttachDeviceToDeviceStack(fdo, Pdo);
    if (!Ext->LowerDevice) {
        IoDeleteDevice(fdo);
        return STATUS_NO_SUCH_DEVICE;
    }
    g_AdspExt = Ext;   /* the control device serves the single battery instance */

    fdo->Flags |= DO_BUFFERED_IO | DO_POWER_PAGABLE;
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID TbBattUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    TbAdspDeleteControlDevice();
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverExtension->AddDevice            = TbBattAddDevice;
    DriverObject->DriverUnload                          = TbBattUnload;
    DriverObject->MajorFunction[IRP_MJ_CREATE]          = TbBattCreateClose;
    DriverObject->MajorFunction[IRP_MJ_CLOSE]           = TbBattCreateClose;
    DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL]  = TbBattDeviceControl;
    DriverObject->MajorFunction[IRP_MJ_PNP]             = TbBattPnp;
    DriverObject->MajorFunction[IRP_MJ_POWER]           = TbBattPower;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL]  = TbBattSystemControl;

    /* Optional: a failure here must not affect the battery device. */
    NTSTATUS st = TbAdspCreateControlDevice(DriverObject);
    if (!NT_SUCCESS(st)) {
        DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL,
                   "tb710batt: \\Device\\TB710ADSP create failed 0x%08X\n", (ULONG)st);
    }
    return STATUS_SUCCESS;
}
