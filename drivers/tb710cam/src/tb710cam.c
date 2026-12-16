/*
 * tb710cam.c - Windows 11 ARM64 AVStream Triple-Camera Driver for Lenovo Pad Pro GT (TB710FU / SM8650)
 *   - Rear  Camera: OmniVision OV13B10 (13MP, CCI0 M1 @ 0x36, CSIPHY4 4-lane, CSID_LITE0, VFE_LITE0, GT9772B AF)
 *   - Front Camera: GalaxyCore GC13A2  (13MP, CCI0 M0 @ 0x39, CSIPHY1 4-lane, CSID_LITE1, VFE_LITE1)
 *   - Macro Camera: GalaxyCore GC02M1  (2MP,  CCI1 M0 @ 0x37, CSIPHY3 1-lane, CSID_LITE0, VFE_LITE0)
 *   - Software ISP: Black-level + Gray-World AWB + Vendor Chromatix CCM + Gamma 2.2 + Closed-loop AE/AF -> NV12
 */
#include <ntddk.h>
#include <ntstrsafe.h>
#include <windef.h>
#define INITGUID
#include <guiddef.h>
#include <ks.h>
#include <ksmedia.h>

#include "camss_hw_sm8650.h"
#include "camss_stream_sm8650.h"

#define CAM_POOL_TAG        'MACT'
#define CAM_COUNT           2U
#define CAM_W_1080P         1920U
#define CAM_H_1080P         1080U
#define CAM_NV12_1080P_SIZE (CAM_W_1080P * CAM_H_1080P * 3U / 2U)
#define CAM_WIDTH           1280U
#define CAM_HEIGHT          720U
#define CAM_NV12_SIZE       (CAM_WIDTH * CAM_HEIGHT * 3U / 2U)
#define CAM_W_43            1280U
#define CAM_H_43            960U
#define CAM_NV12_43_SIZE    (CAM_W_43 * CAM_H_43 * 3U / 2U)
#define CAM_W_VGA           640U
#define CAM_H_VGA           480U
#define CAM_NV12_VGA_SIZE   (CAM_W_VGA * CAM_H_VGA * 3U / 2U)
#define CAM_FPS             30U
#define CAM_FRAME_INTERVAL  (10000000ULL / CAM_FPS)
#define CAM_BITRATE_1080P   (CAM_NV12_1080P_SIZE * 8U * CAM_FPS)
#define CAM_BITRATE         (CAM_NV12_SIZE * 8U * CAM_FPS)
#define CAM_BITRATE_43      (CAM_NV12_43_SIZE * 8U * CAM_FPS)
#define CAM_BITRATE_VGA     (CAM_NV12_VGA_SIZE * 8U * CAM_FPS)

/* Front: {7A4B9010-8650-4C61-8100-474331334132} (first alphabetically & descriptor order) */
static const GUID CAM_FRONT_FILTER_GUID = { 0x7A4B9010, 0x8650, 0x4C61, { 0x81, 0x00, 0x47, 0x43, 0x31, 0x33, 0x41, 0x32 } };
/* Rear:  {7A4B9011-8650-4C61-8101-4F5631334231} */
static const GUID CAM_REAR_FILTER_GUID  = { 0x7A4B9011, 0x8650, 0x4C61, { 0x81, 0x01, 0x4F, 0x56, 0x31, 0x33, 0x42, 0x31 } };

typedef struct _CAM_PIN_CTX {
    PKSPIN         Pin;
    CAM_STREAM_HW *Hw;
    uint32_t       CamIdx;
    uint32_t       OutW;
    uint32_t       OutH;
    uint32_t       OutSize;
    BOOLEAN        Running;
    BOOLEAN        Powered;
    uint32_t       DeliveredFrames;
    uint32_t       LastHwFrames;
} CAM_PIN_CTX;

static CAM_SM8650_BRINGUP g_CamBringup;
static CAM_STREAM_HW      g_CamStream[CAM_COUNT];
static volatile uint8_t  *g_SharedCci0Va      = NULL;
static volatile uint8_t  *g_SharedCci1Va      = NULL;
static volatile uint8_t  *g_SharedCsidLite0Va = NULL;
static volatile uint8_t  *g_SharedVfeLite0Va  = NULL;
static uint8_t           *g_SharedDmaVa[4]    = { NULL, NULL, NULL, NULL };
static uint64_t           g_SharedDmaPa[4]    = { 0, 0, 0, 0 };
static uint32_t           g_SharedDmaAllocSz  = 0U;
static uint32_t           g_SharedDmaCnt      = 0U;
static NTSTATUS           g_CamIrqConnectSt[2] = { STATUS_NOT_FOUND, STATUS_NOT_FOUND };
static ULONG              g_CamIrqVec[2] = { 0, 0 };
static KEVENT             g_CamHwReadyEvt;
static KMUTEX             g_CamPowerLock;
static LONG               g_CamHwReadyInit = 0;
static BOOLEAN            g_CamHwPowered = FALSE;
static LONG               g_CamActiveStreams = 0;

static VOID CamWriteFileStr(PCWSTR Path, PCSTR Text, BOOLEAN Append)
{
    UNICODE_STRING path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE hFile = NULL;
    SIZE_T len = 0;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !Path || !Text) return;
    if (!NT_SUCCESS(RtlStringCbLengthA(Text, 4096, &len)) || len == 0) return;

    RtlInitUnicodeString(&path, Path);
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    ACCESS_MASK access = Append ? (FILE_APPEND_DATA | SYNCHRONIZE) : (FILE_WRITE_DATA | SYNCHRONIZE);
    ULONG disp = Append ? FILE_OPEN_IF : FILE_OVERWRITE_IF;
    if (NT_SUCCESS(ZwCreateFile(&hFile, access, &oa, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                disp, FILE_WRITE_THROUGH | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
        LARGE_INTEGER off; off.QuadPart = 0;
        (VOID)ZwWriteFile(hFile, NULL, NULL, NULL, &iosb, (PVOID)Text, (ULONG)len, Append ? NULL : &off, NULL);
        (VOID)ZwClose(hFile);
    }
}

static VOID CamLogStreamState(PCSTR Ev, CAM_STREAM_HW *hw)
{
    CHAR line[420];
    uint32_t b0 = 0, b1 = 0;
    uint32_t cnt = (hw && hw->buf_cnt >= 2U && hw->buf_cnt <= 4U) ? hw->buf_cnt : 2U;
    uint32_t ridx = hw ? (hw->ready_buf % cnt) : 0U;
    if (hw && hw->dma_va[ridx]) {
        const uint8_t *p = hw->dma_va[ridx];
        b0 = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        b1 = (uint32_t)p[1024] | ((uint32_t)p[1025] << 8) | ((uint32_t)p[1026] << 16) | ((uint32_t)p[1027] << 24);
    }
    if (NT_SUCCESS(RtlStringCbPrintfA(line, sizeof(line),
        "[%s] cam=%u phy=%u csid_ver=0x%08X wr_ok=%u wr_err=0x%08X isr=%u frames=%u rx=0x%08X rdi=0x%08X luma=%u roi=%u p90=%u awb=(%u,%u) b0=0x%08X b1=0x%08X vcm=(0x%02X,id=0x%02X,ie=0x%X,we=0x%X) af=(st=%u,dac=%u,best=%u,sc=%u,man=%u) ae=(%u,%u) dg=%u rk=%u bc=%u\r\n",
        Ev, hw ? hw->cam_idx : 9U, hw ? hw->csiphy_id : 0U, hw ? hw->csid_ver : 0U,
        hw ? hw->sensor_wr_ok : 0U, hw ? hw->sensor_wr_err : 0U,
        hw ? hw->isr_count : 0U, hw ? hw->hw_frames : 0U,
        hw ? hw->rx_irq_last : 0U, hw ? hw->rdi_irq_last : 0U,
        hw ? hw->isp.last_luma : 0U, hw ? hw->isp.last_roi_luma : 0U, hw ? hw->isp.last_p90_luma : 0U,
        hw ? hw->isp.awb_r : 0U, hw ? hw->isp.awb_b : 0U, b0, b1,
        hw ? hw->vcm_addr : 0U, hw ? hw->vcm_ic_id : 0U,
        hw ? hw->vcm_init_err : 0U, hw ? hw->vcm_wr_err : 0U,
        hw ? hw->af_state : 0U, hw ? hw->af_dac : 0U, hw ? hw->af_best_dac : 0U,
        hw ? hw->isp.last_focus_score : 0U, hw ? hw->af_manual : 0U,
        hw ? hw->ae_exp : 0U, hw ? hw->ae_gain : 0U, hw ? hw->isp.dig_gain : 0U,
        hw ? hw->rekick_count : 0U, hw ? hw->buf_cnt : 0U))) {
        CamWriteFileStr(L"\\??\\C:\\Users\\Public\\tb710_cam_stream.log", line, TRUE);
    }
}

static VOID CamPowerAcquire(VOID)
{
    KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
    g_CamActiveStreams++;
    if (!g_CamHwPowered) {
        if (g_CamBringup.rpmh_mask != 0U) {
            cam_sm8650_wake_sensors();
        } else {
            cam_sm8650_power_and_probe(&g_CamBringup);
        }
        g_CamHwPowered = TRUE;
    }
    KeReleaseMutex(&g_CamPowerLock, FALSE);
}

static VOID CamPowerRelease(VOID)
{
    KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
    if (g_CamActiveStreams > 0) g_CamActiveStreams--;
    if (g_CamActiveStreams == 0 && g_CamHwPowered) {
        cam_sm8650_power_down();
        g_CamHwPowered = FALSE;
    }
    KeReleaseMutex(&g_CamPowerLock, FALSE);
}

static VOID CamFrameDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2)
{
    CAM_STREAM_HW *hw = (CAM_STREAM_HW *)DeferredContext;
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);
    if (hw && hw->streaming && hw->active_pin) {
        KsPinAttemptProcessing((PKSPIN)hw->active_pin, TRUE);
    }
}

static VOID CamMapStreamingMmio(VOID)
{
    PHYSICAL_ADDRESS pa;
    if (!g_SharedCci0Va) {
        pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CCI0;
        g_SharedCci0Va = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CCI, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!g_SharedCci1Va) {
        pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CCI1;
        g_SharedCci1Va = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CCI, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!g_SharedCsidLite0Va) {
        pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CSID_LITE0;
        g_SharedCsidLite0Va = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x1000U, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!g_SharedVfeLite0Va) {
        pa.QuadPart = (LONGLONG)SM8650_CAM_PA_VFE_LITE0;
        g_SharedVfeLite0Va = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x2000U, PAGE_READWRITE | PAGE_NOCACHE);
    }

    /* Rear OV13B10: CCI0 M1 + CSIPHY4 (4-lane) + CSID_LITE0 + VFE_LITE0 */
    g_CamStream[0].cam_idx    = 0U;
    g_CamStream[0].csiphy_id  = 4U;
    g_CamStream[0].lane_cnt   = 4U;
    g_CamStream[0].settle_cnt = CSIPHY8650_SETTLE_OV13B10;
    g_CamStream[0].raw_w      = TB710_RAW_W;
    g_CamStream[0].raw_h      = TB710_RAW_H;
    g_CamStream[0].raw_stride = TB710_RAW_STRIDE;
    g_CamStream[0].raw_bytes  = TB710_RAW_BYTES;
    g_CamStream[0].cci_va     = g_SharedCci0Va;
    g_CamStream[0].csid_va    = g_SharedCsidLite0Va;
    g_CamStream[0].vfe_va     = g_SharedVfeLite0Va;
    if (!g_CamStream[0].csiphy_va) { pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CSIPHY4;    g_CamStream[0].csiphy_va = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x2000U, PAGE_READWRITE | PAGE_NOCACHE); }

    /* Front GC13A2: CCI0 M0 + CSIPHY1 (4-lane) + CSID_LITE1 + VFE_LITE1 */
    g_CamStream[1].cam_idx    = 1U;
    g_CamStream[1].csiphy_id  = 1U;
    g_CamStream[1].lane_cnt   = 4U;
    g_CamStream[1].settle_cnt = CSIPHY8650_SETTLE_GC13A2;
    g_CamStream[1].raw_w      = TB710_RAW_W;
    g_CamStream[1].raw_h      = TB710_RAW_H;
    g_CamStream[1].raw_stride = TB710_RAW_STRIDE;
    g_CamStream[1].raw_bytes  = TB710_RAW_BYTES;
    g_CamStream[1].cci_va     = g_SharedCci0Va;
    if (!g_CamStream[1].csiphy_va) { pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CSIPHY1;    g_CamStream[1].csiphy_va = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x2000U, PAGE_READWRITE | PAGE_NOCACHE); }
    if (!g_CamStream[1].csid_va)   { pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CSID_LITE1; g_CamStream[1].csid_va   = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x1000U, PAGE_READWRITE | PAGE_NOCACHE); }
    if (!g_CamStream[1].vfe_va)    { pa.QuadPart = (LONGLONG)SM8650_CAM_PA_VFE_LITE1;  g_CamStream[1].vfe_va    = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x2000U, PAGE_READWRITE | PAGE_NOCACHE); }
}

static BOOLEAN CamEnsureSharedDma(VOID)
{
    if (!g_SharedDmaVa[0] || !g_SharedDmaVa[1]) {
        uint32_t sz = (TB710_RAW_BYTES + 4095U) & ~4095U;
        PHYSICAL_ADDRESS lo, hi, bd;
        lo.QuadPart = 0;
        hi.QuadPart = 0x000000FFFFFFFFFFLL;
        bd.QuadPart = 0;
        uint32_t cnt = 0U;
        for (int b = 0; b < 4; b++) {
            if (!g_SharedDmaVa[b]) {
                PVOID va = MmAllocateContiguousMemorySpecifyCache(sz, lo, hi, bd, MmCached);
                if (!va) {
                    if (b == 1 && g_SharedDmaVa[0]) {
                        g_SharedDmaVa[1] = g_SharedDmaVa[0];
                        g_SharedDmaPa[1] = g_SharedDmaPa[0];
                        cnt = 2U;
                        break;
                    }
                    if (b >= 2 && cnt >= 2U) {
                        break;
                    }
                    return FALSE;
                }
                uint64_t pa = (uint64_t)MmGetPhysicalAddress(va).QuadPart;
                if (!pa || (pa & 0xFFULL) || pa + sz > 0x0000010000000000ULL) {
                    MmFreeContiguousMemorySpecifyCache(va, sz, MmCached);
                    if (b >= 2 && cnt >= 2U) {
                        break;
                    }
                    return FALSE;
                }
                RtlZeroMemory(va, sz);
                cam_dcache_clean_inv(va, sz);
                g_SharedDmaVa[b] = (uint8_t *)va;
                g_SharedDmaPa[b] = pa;
            }
            cnt++;
        }
        g_SharedDmaAllocSz = sz;
        g_SharedDmaCnt     = (cnt >= 2U) ? cnt : 2U;
    }
    for (uint32_t i = 0; i < CAM_COUNT; i++) {
        for (int b = 0; b < 4; b++) {
            g_CamStream[i].dma_va[b] = g_SharedDmaVa[b];
            g_CamStream[i].dma_pa[b] = g_SharedDmaPa[b];
        }
        g_CamStream[i].dma_alloc_sz = g_SharedDmaAllocSz;
        g_CamStream[i].buf_cnt      = g_SharedDmaCnt;
        InterlockedExchange(&g_CamStream[i].isp_busy_buf, -1);
    }
    return TRUE;
}

/* ---- Windows AVStream Capture Pin (1280x720 / 1920x1080 / 1280x960 / 640x480 NV12) ---- */
static VOID CamApplyPinFormat(CAM_PIN_CTX *ctx, PKSDATAFORMAT fmt)
{
    if (!ctx) return;
    uint32_t w = CAM_WIDTH, h = CAM_HEIGHT;
    if (fmt && fmt->FormatSize >= sizeof(KS_DATAFORMAT_VIDEOINFOHEADER)) {
        static const GUID kSpecVi2 = { 0xF72A76A0, 0xEB0A, 0x11D0, { 0xAC, 0xE4, 0x00, 0x00, 0xC0, 0xCC, 0x16, 0xBA } };
        LONG bw = 0, bh = 0;
        if (fmt->FormatSize >= sizeof(KS_DATAFORMAT_VIDEOINFOHEADER2) &&
            RtlCompareMemory(&fmt->Specifier, &kSpecVi2, sizeof(GUID)) == sizeof(GUID)) {
            const KS_DATAFORMAT_VIDEOINFOHEADER2 *vh2 = (const KS_DATAFORMAT_VIDEOINFOHEADER2 *)fmt;
            bw = vh2->VideoInfoHeader2.bmiHeader.biWidth;
            bh = vh2->VideoInfoHeader2.bmiHeader.biHeight;
        } else {
            const KS_DATAFORMAT_VIDEOINFOHEADER *vh = (const KS_DATAFORMAT_VIDEOINFOHEADER *)fmt;
            bw = vh->VideoInfoHeader.bmiHeader.biWidth;
            bh = vh->VideoInfoHeader.bmiHeader.biHeight;
        }
        if (bh < 0) bh = -bh;
        if ((bw == (LONG)CAM_W_1080P && bh == (LONG)CAM_H_1080P) ||
            (bw == (LONG)CAM_WIDTH   && bh == (LONG)CAM_HEIGHT)  ||
            (bw == (LONG)CAM_W_43    && bh == (LONG)CAM_H_43)    ||
            (bw == (LONG)CAM_W_VGA   && bh == (LONG)CAM_H_VGA)) {
            w = (uint32_t)bw;
            h = (uint32_t)bh;
        }
    }
    ctx->OutW    = w;
    ctx->OutH    = h;
    ctx->OutSize = w * h * 3U / 2U;
}

static NTSTATUS CamPinCreate(PKSPIN Pin, PIRP Irp)
{
    CAM_PIN_CTX *ctx;
    PKSFILTER filter = KsPinGetParentFilter(Pin);
    uint32_t camIdx = 0U;
    UNREFERENCED_PARAMETER(Irp);

    if (filter && filter->Descriptor && filter->Descriptor->ReferenceGuid) {
        if (RtlCompareMemory(filter->Descriptor->ReferenceGuid, &CAM_FRONT_FILTER_GUID, sizeof(GUID)) == sizeof(GUID)) {
            camIdx = 1U;
        }
    }
    ctx = (CAM_PIN_CTX *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*ctx), CAM_POOL_TAG);
    if (!ctx) return STATUS_INSUFFICIENT_RESOURCES;
    ctx->Pin             = Pin;
    ctx->Hw              = &g_CamStream[camIdx];
    ctx->CamIdx          = camIdx;
    ctx->Running         = FALSE;
    ctx->Powered         = FALSE;
    ctx->DeliveredFrames = 0;
    ctx->LastHwFrames    = 0;
    CamApplyPinFormat(ctx, Pin->ConnectionFormat);
    Pin->Context         = ctx;
    return STATUS_SUCCESS;
}

static NTSTATUS CamPinSetDataFormat(PKSPIN Pin, PKSDATAFORMAT OldFormat, PKSMULTIPLE_ITEM OldAttributeList,
                                    const KSDATARANGE *DataRange, const KSATTRIBUTE_LIST *AttributeRange)
{
    UNREFERENCED_PARAMETER(OldFormat);
    UNREFERENCED_PARAMETER(OldAttributeList);
    UNREFERENCED_PARAMETER(DataRange);
    UNREFERENCED_PARAMETER(AttributeRange);
    CamApplyPinFormat((CAM_PIN_CTX *)Pin->Context, Pin->ConnectionFormat);
    return STATUS_SUCCESS;
}

static NTSTATUS CamPinClose(PKSPIN Pin, PIRP Irp)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    UNREFERENCED_PARAMETER(Irp);
    if (ctx) {
        if (ctx->Running && ctx->Hw) {
            ctx->Running = FALSE;
            ctx->Hw->active_pin = NULL;
            cam_stream_hw_stop(ctx->Hw);
            KeFlushQueuedDpcs();
            CamLogStreamState("CLOSE", ctx->Hw);
        }
        if (ctx->Powered) {
            ctx->Powered = FALSE;
            CamPowerRelease();
        }
        ExFreePoolWithTag(ctx, CAM_POOL_TAG);
        Pin->Context = NULL;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CamPinSetDeviceState(PKSPIN Pin, KSSTATE ToState, KSSTATE FromState)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    UNREFERENCED_PARAMETER(FromState);
    if (!ctx || !ctx->Hw) return STATUS_SUCCESS;

    if (ToState == KSSTATE_RUN && !ctx->Running) {
        if (g_CamHwReadyInit) {
            LARGE_INTEGER to; to.QuadPart = -80000000LL;
            (VOID)KeWaitForSingleObject(&g_CamHwReadyEvt, Executive, KernelMode, FALSE, &to);
        }
        /* Wait briefly (up to 500 ms) if the other camera is mid-stop during switch */
        for (uint32_t w = 0U; w < 25U; w++) {
            BOOLEAN otherBusy = FALSE;
            for (uint32_t i = 0; i < CAM_COUNT; i++) {
                if (i != ctx->CamIdx && g_CamStream[i].streaming) {
                    otherBusy = TRUE;
                    break;
                }
            }
            if (!otherBusy) break;
            cam_sleep_ms(20U);
        }
        for (uint32_t i = 0; i < CAM_COUNT; i++) {
            if (i != ctx->CamIdx && g_CamStream[i].streaming) {
                return STATUS_DEVICE_BUSY;
            }
        }
        CamApplyPinFormat(ctx, Pin->ConnectionFormat);
        if (!ctx->Powered) {
            CamPowerAcquire();
            ctx->Powered = TRUE;
        }
        CamMapStreamingMmio();
        (VOID)CamEnsureSharedDma();
        ctx->Hw->active_pin  = Pin;
        ctx->DeliveredFrames = 0;
        ctx->LastHwFrames    = 0;
        BOOLEAN started = cam_stream_hw_start(ctx->Hw);
        ctx->Running = started;
        CamLogStreamState(started ? "RUN_OK" : "RUN_FAIL", ctx->Hw);
        if (!started) {
            ctx->Hw->active_pin = NULL;
            if (ctx->Powered) {
                ctx->Powered = FALSE;
                CamPowerRelease();
            }
            return STATUS_DEVICE_NOT_READY;
        }
    } else if (ToState < KSSTATE_RUN) {
        if (ctx->Running) {
            ctx->Running = FALSE;
            ctx->Hw->active_pin = NULL;
            cam_stream_hw_stop(ctx->Hw);
            KeFlushQueuedDpcs();
            CamLogStreamState("STOP", ctx->Hw);
        }
        if (ToState == KSSTATE_STOP && ctx->Powered) {
            ctx->Powered = FALSE;
            CamPowerRelease();
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CamPinProcess(PKSPIN Pin)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    PKSSTREAM_POINTER leading;

    if (!ctx || !ctx->Running || !ctx->Hw || !ctx->Hw->streaming) return STATUS_PENDING;
    CAM_STREAM_HW *hw = ctx->Hw;

    uint32_t cnt = (hw->buf_cnt >= 2U && hw->buf_cnt <= 4U) ? hw->buf_cnt : 2U;
    uint32_t minFrames = (cnt >= 3U) ? 5U : 1U;
    uint32_t curHw = hw->hw_frames;
    if (curHw < minFrames || curHw <= ctx->LastHwFrames) {
        return STATUS_PENDING;
    }
    uint32_t ridx = hw->ready_buf % cnt;
    if (!hw->dma_va[ridx]) return STATUS_PENDING;

    leading = KsPinGetLeadingEdgeStreamPointer(Pin, KSSTREAM_POINTER_STATE_LOCKED);
    if (!leading) return STATUS_PENDING;

    uint32_t outSize = ctx->OutSize ? ctx->OutSize : CAM_NV12_SIZE;
    uint32_t outW    = ctx->OutW    ? ctx->OutW    : CAM_WIDTH;
    uint32_t outH    = ctx->OutH    ? ctx->OutH    : CAM_HEIGHT;
    if (leading->OffsetOut.Remaining >= outSize && leading->OffsetOut.Data != NULL) {
        InterlockedExchange(&hw->isp_busy_buf, (LONG)ridx);
        cam_dcache_clean_inv(hw->dma_va[ridx], hw->raw_bytes);
        cam_raw10_isp_to_nv12(
            hw->dma_va[ridx], hw->raw_w, hw->raw_h, hw->raw_stride,
            &hw->isp, (uint8_t *)leading->OffsetOut.Data, outW, outH);
        InterlockedExchange(&hw->isp_busy_buf, -1);
        leading->StreamHeader->DataUsed = outSize;
        leading->StreamHeader->OptionsFlags = KSSTREAM_HEADER_OPTIONSF_SPLICEPOINT;
        if (leading->StreamHeader->Size >= sizeof(KSSTREAM_HEADER)) {
            leading->StreamHeader->PresentationTime.Time = (LONGLONG)ctx->DeliveredFrames * (LONGLONG)CAM_FRAME_INTERVAL;
            leading->StreamHeader->PresentationTime.Numerator = 1;
            leading->StreamHeader->PresentationTime.Denominator = 1;
            leading->StreamHeader->Duration = CAM_FRAME_INTERVAL;
        }
        ctx->DeliveredFrames++;
        ctx->LastHwFrames = curHw;
        if (hw->cam_idx == 0U && hw->af_state == 0U && !hw->af_manual && hw->af_lock_logged == 0U && hw->af_locked_score > 0U) {
            hw->af_lock_logged = 1U;
        }
        KsStreamPointerAdvanceOffsetsAndUnlock(leading, 0, outSize, TRUE);
        return STATUS_SUCCESS;
    } else {
        KsStreamPointerUnlock(leading, FALSE);
        return STATUS_PENDING;
    }
}

static NTSTATUS CamPinIntersect(PVOID Context, PIRP Irp, PKSP_PIN PinInstance,
                                PKSDATARANGE CallerDataRange, PKSDATARANGE DescriptorDataRange,
                                ULONG BufferSize, PVOID Data, PULONG DataSize)
{
    const KS_DATARANGE_VIDEO *caller = (const KS_DATARANGE_VIDEO *)CallerDataRange;
    const KS_DATARANGE_VIDEO *desc   = (const KS_DATARANGE_VIDEO *)DescriptorDataRange;
    const ULONG fmtSize = sizeof(KS_DATAFORMAT_VIDEOINFOHEADER);
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(PinInstance);

    if (caller->DataRange.FormatSize < sizeof(KSDATARANGE)) return STATUS_NO_MATCH;
    if (caller->DataRange.FormatSize >= sizeof(KS_DATARANGE_VIDEO)) {
        LONG cw = caller->VideoInfoHeader.bmiHeader.biWidth;
        LONG ch = caller->VideoInfoHeader.bmiHeader.biHeight;
        LONG dw = desc->VideoInfoHeader.bmiHeader.biWidth;
        LONG dh = desc->VideoInfoHeader.bmiHeader.biHeight;
        if (ch < 0) ch = -ch;
        if (dh < 0) dh = -dh;
        if (cw != 0 && ch != 0 && (cw != dw || ch != dh)) return STATUS_NO_MATCH;
    }
    *DataSize = fmtSize;
    if (BufferSize == 0) return STATUS_BUFFER_OVERFLOW;
    if (BufferSize < fmtSize) return STATUS_BUFFER_TOO_SMALL;

    KS_DATAFORMAT_VIDEOINFOHEADER *out = (KS_DATAFORMAT_VIDEOINFOHEADER *)Data;
    RtlZeroMemory(out, fmtSize);
    out->DataFormat = desc->DataRange;
    out->DataFormat.FormatSize = fmtSize;
    out->DataFormat.SampleSize = desc->DataRange.SampleSize;
    out->VideoInfoHeader = desc->VideoInfoHeader;
    return STATUS_SUCCESS;
}

#define DEFINE_NV12_RANGE(name, w, h, sz, br) \
static const KS_DATARANGE_VIDEO name = { \
    { \
        sizeof(KS_DATARANGE_VIDEO), 0, (sz), 0, \
        STATICGUIDOF(KSDATAFORMAT_TYPE_VIDEO), \
        { 0x3231564E, 0x0000, 0x0010, { 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71 } }, \
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_VIDEOINFO) \
    }, \
    TRUE, TRUE, KS_VIDEOSTREAM_CAPTURE, 0, \
    { \
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_VIDEOINFO), KS_AnalogVideo_None, \
        { (w), (h) }, { (w), (h) }, { (w), (h) }, 1, 1, 1, 1, \
        { (w), (h) }, { (w), (h) }, 1, 1, 0, 0, 0, 0, \
        CAM_FRAME_INTERVAL, CAM_FRAME_INTERVAL, (br), (br) \
    }, \
    { \
        { 0, 0, (w), (h) }, { 0, 0, (w), (h) }, (br), 0, CAM_FRAME_INTERVAL, \
        { sizeof(KS_BITMAPINFOHEADER), (w), (h), 1, 12, 0x3231564E, (sz), 0, 0, 0, 0 } \
    } \
}

DEFINE_NV12_RANGE(g_CamFormatNV12_1080P, CAM_W_1080P, CAM_H_1080P, CAM_NV12_1080P_SIZE, CAM_BITRATE_1080P);
DEFINE_NV12_RANGE(g_CamFormatNV12,       CAM_WIDTH,   CAM_HEIGHT,  CAM_NV12_SIZE,       CAM_BITRATE);
DEFINE_NV12_RANGE(g_CamFormatNV12_43,    CAM_W_43,    CAM_H_43,    CAM_NV12_43_SIZE,    CAM_BITRATE_43);
DEFINE_NV12_RANGE(g_CamFormatNV12_VGA,   CAM_W_VGA,   CAM_H_VGA,   CAM_NV12_VGA_SIZE,   CAM_BITRATE_VGA);

static const PKSDATARANGE g_CamPinFormats[] = {
    (PKSDATARANGE)&g_CamFormatNV12,
    (PKSDATARANGE)&g_CamFormatNV12_1080P,
    (PKSDATARANGE)&g_CamFormatNV12_43,
    (PKSDATARANGE)&g_CamFormatNV12_VGA
};

static const KSPIN_DISPATCH g_CamPinDispatch = {
    CamPinCreate, CamPinClose, CamPinProcess, NULL, CamPinSetDataFormat, CamPinSetDeviceState, NULL, NULL, NULL, NULL
};

static DECLARE_SIMPLE_FRAMING_EX(
    g_CamPinFraming,
    STATICGUIDOF(KSMEMORY_TYPE_KERNEL_NONPAGED),
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    4, 0, CAM_NV12_VGA_SIZE, CAM_NV12_1080P_SIZE
);

static const KSPIN_DESCRIPTOR_EX g_CamPinDescriptors[] = {
    {
        &g_CamPinDispatch, NULL,
        {
            0, NULL, 0, NULL,
            SIZEOF_ARRAY(g_CamPinFormats), g_CamPinFormats,
            KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_BOTH,
            &PINNAME_VIDEO_CAPTURE, &PINNAME_VIDEO_CAPTURE, 0
        },
        KSPIN_FLAG_PROCESS_IN_RUN_STATE_ONLY | KSPIN_FLAG_ASYNCHRONOUS_PROCESSING,
        1, 1, &g_CamPinFraming, CamPinIntersect
    }
};

static const GUID g_CamFilterCategories[] = {
    { 0xE5323777, 0xF976, 0x4F5B, { 0x9B, 0x55, 0xB9, 0x46, 0x99, 0xC4, 0x6E, 0x44 } },
    STATICGUIDOF(KSCATEGORY_VIDEO),
    STATICGUIDOF(KSCATEGORY_CAPTURE)
};

static NTSTATUS CamRearGetFocus(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(Property);
    PKSPROPERTY_CAMERACONTROL_S pS = (PKSPROPERTY_CAMERACONTROL_S)Data;
    CAM_STREAM_HW *hw = &g_CamStream[0];
    pS->Value        = (LONG)hw->af_dac;
    pS->Flags        = hw->af_manual ? KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL : KSPROPERTY_CAMERACONTROL_FLAGS_AUTO;
    pS->Capabilities = KSPROPERTY_CAMERACONTROL_FLAGS_AUTO | KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL;
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearSetFocus(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(Property);
    PKSPROPERTY_CAMERACONTROL_S pS = (PKSPROPERTY_CAMERACONTROL_S)Data;
    CAM_STREAM_HW *hw = &g_CamStream[0];

    if (pS->Flags & KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL) {
        LONG val = pS->Value;
        if (val < 0) val = 0;
        if (val > 1023) val = 1023;
        hw->af_manual = 1U;
        hw->af_state  = 0U;
        hw->af_dac    = (uint32_t)val;
        if (hw->streaming && hw->cci_va) {
            cam_vcm_set_dac(hw, (uint32_t)val);
        }
    } else if (pS->Flags & KSPROPERTY_CAMERACONTROL_FLAGS_AUTO) {
        hw->af_manual      = 0U;
        hw->af_state       = 1U;
        hw->af_best_score  = 0U;
        hw->af_retrig_cnt  = 0U;
        hw->af_lock_logged = 0U;
        hw->af_dac         = 64U;
        if (hw->streaming && hw->cci_va) {
            cam_vcm_set_dac(hw, 64U);
        }
    } else {
        return STATUS_INVALID_PARAMETER;
    }
    return STATUS_SUCCESS;
}

static const KSPROPERTY_STEPPING_LONG g_RearFocusRange = {
    1U, 0U, { { 0, 1023 } }
};

static const LONG g_RearFocusDefault = 256;

static const KSPROPERTY_MEMBERSLIST g_RearFocusMembers[] = {
    {
        { KSPROPERTY_MEMBER_STEPPEDRANGES, sizeof(g_RearFocusRange), 1U, 0U },
        &g_RearFocusRange
    },
    {
        { KSPROPERTY_MEMBER_VALUES, sizeof(g_RearFocusDefault), 1U, KSPROPERTY_MEMBER_FLAG_DEFAULT },
        &g_RearFocusDefault
    }
};

static const KSPROPERTY_VALUES g_RearFocusValues = {
    { { { { STATICGUIDOF(KSPROPTYPESETID_General) }, VT_I4, 0U } } },
    SIZEOF_ARRAY(g_RearFocusMembers),
    g_RearFocusMembers
};

static DEFINE_KSPROPERTY_TABLE(g_RearCamCtrlItems) {
    DEFINE_KSPROPERTY_ITEM(
        KSPROPERTY_CAMERACONTROL_FOCUS,
        CamRearGetFocus,
        sizeof(KSPROPERTY_CAMERACONTROL_S),
        sizeof(KSPROPERTY_CAMERACONTROL_S),
        CamRearSetFocus,
        &g_RearFocusValues,
        0, NULL, NULL, 0
    )
};

static const KSFILTER_DESCRIPTOR g_RearFilterDesc;

static FAST_MUTEX g_RearFilterMutex;
static PKSFILTER  g_RearActiveFilter = NULL;

static VOID CamRearSignalExtEvent(ULONG EventId)
{
    ExAcquireFastMutex(&g_RearFilterMutex);
    PKSFILTER flt = g_RearActiveFilter;
    if (flt != NULL) {
        KsFilterGenerateEvents(
            flt,
            &KSEVENTSETID_ExtendedCameraControl,
            EventId,
            0U, NULL, NULL, NULL
        );
    }
    ExReleaseFastMutex(&g_RearFilterMutex);
}

static VOID CamRearNotifyFocusDone(uint32_t cam_idx, uint32_t focus_state)
{
    UNREFERENCED_PARAMETER(focus_state);
    if (cam_idx == 0U) {
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE);
    }
}

static NTSTATUS CamRearFilterCreate(PKSFILTER Filter, PIRP Irp)
{
    UNREFERENCED_PARAMETER(Irp);
    ExAcquireFastMutex(&g_RearFilterMutex);
    g_RearActiveFilter = Filter;
    ExReleaseFastMutex(&g_RearFilterMutex);
    g_CamStream[0].af_done_cb = CamRearNotifyFocusDone;
    if (g_CamStream[0].af_ext_flags == 0ULL) {
        g_CamStream[0].af_ext_flags =
            KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO |
            KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS |
            KSCAMERA_EXTENDEDPROP_FOCUS_RANGE_FULLRANGE;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearFilterClose(PKSFILTER Filter, PIRP Irp)
{
    UNREFERENCED_PARAMETER(Irp);
    ExAcquireFastMutex(&g_RearFilterMutex);
    if (g_RearActiveFilter == Filter) {
        g_RearActiveFilter = NULL;
    }
    ExReleaseFastMutex(&g_RearFilterMutex);
    return STATUS_SUCCESS;
}

static uint32_t CamQ31ToPermille(LONG q31)
{
    if (q31 <= 0) return 0U;
    uint64_t v = ((uint64_t)(uint32_t)q31 * 1000ULL + 0x3FFFFFFFULL) / 0x7FFFFFFFULL;
    if (v > 1000ULL) v = 1000ULL;
    return (uint32_t)v;
}

static void CamTriggerAfSweep(CAM_STREAM_HW *hw, uint32_t startDac)
{
    if (!hw) return;
    hw->af_manual      = 0U;
    hw->af_state       = 1U;
    hw->af_local_try   = 0U;
    hw->af_best_score  = 0U;
    hw->af_best_dac    = startDac;
    hw->af_retrig_cnt  = 0U;
    hw->af_lock_logged = 0U;
    hw->af_dac         = startDac;
    hw->af_ext_state   = KSCAMERA_EXTENDEDPROP_FOCUSSTATE_SEARCHING;
    if (hw->streaming && hw->cci_va) {
        cam_vcm_set_dac(hw, startDac);
    }
}

static NTSTATUS CamRearGetFocusMode(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Property);
    const ULONG reqSize = (ULONG)(sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + sizeof(KSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING));
    PIO_STACK_LOCATION isp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = isp->Parameters.DeviceIoControl.OutputBufferLength;
    if (outLen == 0U || Data == NULL) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_OVERFLOW;
    }
    if (outLen < reqSize) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_TOO_SMALL;
    }
    CAM_STREAM_HW *hw = &g_CamStream[0];
    PUCHAR buf = (PUCHAR)Data;
    RtlZeroMemory(buf, reqSize);
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)buf;
    PKSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING vp = (PKSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING)(buf + sizeof(KSCAMERA_EXTENDEDPROP_HEADER));

    hdr->Version    = 1U;
    hdr->PinId      = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
    hdr->Size       = reqSize;
    hdr->Result     = 0U;
    hdr->Capability =
        KSCAMERA_EXTENDEDPROP_CAPS_ASYNCCONTROL |
        KSCAMERA_EXTENDEDPROP_CAPS_CANCELLABLE |
        KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO |
        KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL |
        KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK |
        KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS |
        KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUSLOCK |
        KSCAMERA_EXTENDEDPROP_FOCUS_UNLOCK |
        KSCAMERA_EXTENDEDPROP_FOCUS_REGIONBASED |
        KSCAMERA_EXTENDEDPROP_FOCUS_RANGE_FULLRANGE |
        KSCAMERA_EXTENDEDPROP_FOCUS_RANGE_NORMAL |
        KSCAMERA_EXTENDEDPROP_FOCUS_RANGE_MACRO;
    hdr->Flags = hw->af_ext_flags ? hw->af_ext_flags
        : (KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO | KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS | KSCAMERA_EXTENDEDPROP_FOCUS_RANGE_FULLRANGE);

    vp->Mode               = (ULONG)(hdr->Flags & (KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MASK | KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS));
    vp->Min                = 0;
    vp->Max                = 1023;
    vp->Step               = 1;
    vp->VideoProc.Value.ul = hw->af_dac;

    Irp->IoStatus.Information = reqSize;
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearSetFocusMode(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Property);
    const ULONG reqSize = (ULONG)(sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + sizeof(KSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING));
    PIO_STACK_LOCATION isp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = isp->Parameters.DeviceIoControl.OutputBufferLength;
    if (outLen < sizeof(KSCAMERA_EXTENDEDPROP_HEADER) || Data == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    CAM_STREAM_HW *hw = &g_CamStream[0];
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)Data;
    ULONGLONG flags = hdr->Flags;

    if (flags & KSCAMERA_EXTENDEDPROP_FLAG_CANCELOPERATION) {
        InterlockedExchange(&hw->af_event_pending, 0);
        hw->af_state = 0U;
        hw->af_ext_state = KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
        hdr->Result = 0U;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE);
        return STATUS_SUCCESS;
    }

    if (flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL) {
        LONG val = (LONG)hw->af_dac;
        if (outLen >= reqSize) {
            PKSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING vp = (PKSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING)((PUCHAR)Data + sizeof(KSCAMERA_EXTENDEDPROP_HEADER));
            val = (LONG)vp->VideoProc.Value.ul;
        }
        if (val < 0) val = 0;
        if (val > 1023) val = 1023;
        InterlockedExchange(&hw->af_event_pending, 0);
        hw->af_manual     = 1U;
        hw->af_tap_locked = 0U;
        hw->af_state      = 0U;
        hw->af_dac        = (uint32_t)val;
        hw->af_ext_flags  = flags;
        hw->af_ext_state  = KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
        if (hw->streaming && hw->cci_va) {
            cam_vcm_set_dac(hw, (uint32_t)val);
        }
        hdr->Result = 0U;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE);
        return STATUS_SUCCESS;
    }

    if (flags & KSCAMERA_EXTENDEDPROP_FOCUS_UNLOCK) {
        InterlockedExchange(&hw->af_event_pending, 0);
        hw->af_manual        = 0U;
        hw->af_tap_locked    = 0U;
        hw->roi_custom       = 0U;
        hw->isp.af_roi_custom = 0U;
        hw->af_ext_flags     = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO | KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS | KSCAMERA_EXTENDEDPROP_FOCUS_RANGE_FULLRANGE;
        hw->af_ext_state     = KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
        hdr->Result          = 0U;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE);
        return STATUS_SUCCESS;
    }

    if ((flags & KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS) && !(flags & KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUSLOCK)) {
        InterlockedExchange(&hw->af_event_pending, 0);
        hw->af_manual     = 0U;
        hw->af_tap_locked = 0U;
        hw->af_ext_flags  = flags;
        hw->af_ext_state  = KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
        hdr->Result       = 0U;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE);
        return STATUS_SUCCESS;
    }

    /* Single-shot AUTO / REGIONBASED / LOCK / CONTINUOUSLOCK */
    hw->af_tap_locked = (flags & (KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK | KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUSLOCK)) ? 1U : 0U;
    hw->af_ext_flags  = flags;
    if ((flags & KSCAMERA_EXTENDEDPROP_FOCUS_REGIONBASED) || hw->roi_custom != 0U) {
        hw->isp.af_roi_custom = hw->roi_custom;
        hw->isp.af_roi_x0     = hw->roi_x0;
        hw->isp.af_roi_y0     = hw->roi_y0;
        hw->isp.af_roi_x1     = hw->roi_x1;
        hw->isp.af_roi_y1     = hw->roi_y1;
    } else {
        hw->isp.af_roi_custom = 0U;
    }
    CamTriggerAfSweep(hw, 64U);
    hdr->Result = 0U;
    if (hw->streaming) {
        hw->af_event_start_frame = hw->hw_frames;
        InterlockedExchange(&hw->af_event_pending, 1);
    } else {
        InterlockedExchange(&hw->af_event_pending, 0);
        hw->af_ext_state = KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearGetFocusState(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Property);
    const ULONG reqSize = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_HEADER);
    PIO_STACK_LOCATION isp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = isp->Parameters.DeviceIoControl.OutputBufferLength;
    if (outLen == 0U || Data == NULL) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_OVERFLOW;
    }
    if (outLen < reqSize) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_TOO_SMALL;
    }
    CAM_STREAM_HW *hw = &g_CamStream[0];
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)Data;
    RtlZeroMemory(hdr, reqSize);
    ULONG st = hw->af_ext_state ? hw->af_ext_state : (ULONG)KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
    if (hw->streaming && !hw->af_manual && hw->af_state >= 1U && hw->af_state <= 3U) {
        st = (ULONG)KSCAMERA_EXTENDEDPROP_FOCUSSTATE_SEARCHING;
    }
    hdr->Version    = 1U;
    hdr->PinId      = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
    hdr->Size       = reqSize;
    hdr->Result     = 0U;
    hdr->Capability = 0ULL;
    hdr->Flags      = (ULONGLONG)st;
    Irp->IoStatus.Information = reqSize;
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearGetRoiConfigCaps(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Property);
    const ULONG cfgHdrSz = (ULONG)(sizeof(KSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPSHEADER) + sizeof(KSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPS));
    const ULONG reqSize  = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + cfgHdrSz;
    PIO_STACK_LOCATION isp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = isp->Parameters.DeviceIoControl.OutputBufferLength;
    if (outLen == 0U || Data == NULL) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_OVERFLOW;
    }
    if (outLen < reqSize) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_TOO_SMALL;
    }
    PUCHAR buf = (PUCHAR)Data;
    RtlZeroMemory(buf, reqSize);
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)buf;
    PKSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPSHEADER ch = (PKSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPSHEADER)(buf + sizeof(KSCAMERA_EXTENDEDPROP_HEADER));
    PKSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPS cc = (PKSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPS)(buf + sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + sizeof(KSCAMERA_EXTENDEDPROP_ROI_CONFIGCAPSHEADER));

    hdr->Version = 1U;
    hdr->PinId   = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
    hdr->Size    = reqSize;

    ch->Size           = cfgHdrSz;
    ch->ConfigCapCount = 1U;

    cc->ControlId       = KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE;
    cc->MaxNumberOfROIs = 1U;
    cc->Capability      = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO | KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK;

    Irp->IoStatus.Information = reqSize;
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearGetRoiIspControl(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Property);
    CAM_STREAM_HW *hw = &g_CamStream[0];
    BOOLEAN hasRoi = (hw->roi_custom != 0U) ? TRUE : FALSE;
    const ULONG ispHdrSz = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER) +
        (hasRoi ? (ULONG)(sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL) + sizeof(KSCAMERA_EXTENDEDPROP_ROI_FOCUS)) : 0U);
    const ULONG reqSize = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + ispHdrSz;
    PIO_STACK_LOCATION isp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = isp->Parameters.DeviceIoControl.OutputBufferLength;
    if (outLen == 0U || Data == NULL) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_OVERFLOW;
    }
    if (outLen < reqSize) {
        Irp->IoStatus.Information = reqSize;
        return STATUS_BUFFER_TOO_SMALL;
    }
    PUCHAR buf = (PUCHAR)Data;
    RtlZeroMemory(buf, reqSize);
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)buf;
    PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER ih = (PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER)(buf + sizeof(KSCAMERA_EXTENDEDPROP_HEADER));

    hdr->Version    = 1U;
    hdr->PinId      = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
    hdr->Size       = reqSize;
    hdr->Capability = KSCAMERA_EXTENDEDPROP_CAPS_ASYNCCONTROL | KSCAMERA_EXTENDEDPROP_CAPS_CANCELLABLE;

    ih->Size         = ispHdrSz;
    ih->ControlCount = hasRoi ? 1U : 0U;
    if (hasRoi) {
        PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL ic = (PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL)(buf + sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER));
        PKSCAMERA_EXTENDEDPROP_ROI_FOCUS rf = (PKSCAMERA_EXTENDEDPROP_ROI_FOCUS)((PUCHAR)ic + sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL));
        ic->ControlId                 = KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE;
        ic->ROICount                  = 1U;
        ic->Result                    = 0U;
        rf->ROIInfo.Region.left       = hw->roi_q31_l;
        rf->ROIInfo.Region.top        = hw->roi_q31_t;
        rf->ROIInfo.Region.right      = hw->roi_q31_r;
        rf->ROIInfo.Region.bottom     = hw->roi_q31_b;
        rf->ROIInfo.Flags             = hw->roi_flags;
        rf->ROIInfo.Weight            = hw->roi_weight;
        rf->ROIInfo.RegionOfInterestType = hw->roi_type;
    }
    Irp->IoStatus.Information = reqSize;
    return STATUS_SUCCESS;
}

static NTSTATUS CamRearSetRoiIspControl(PIRP Irp, PKSPROPERTY Property, PVOID Data)
{
    UNREFERENCED_PARAMETER(Property);
    const ULONG minSz = (ULONG)(sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER));
    PIO_STACK_LOCATION isp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = isp->Parameters.DeviceIoControl.OutputBufferLength;
    if (outLen < sizeof(KSCAMERA_EXTENDEDPROP_HEADER) || Data == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)Data;
    if (hdr->Flags & KSCAMERA_EXTENDEDPROP_FLAG_CANCELOPERATION) {
        hdr->Result = 0U;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_ROI_ISPCONTROL);
        return STATUS_SUCCESS;
    }
    if (outLen < minSz) {
        return STATUS_INVALID_PARAMETER;
    }

    CAM_STREAM_HW *hw = &g_CamStream[0];
    PUCHAR buf = (PUCHAR)Data;
    PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER ih = (PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROLHEADER)(buf + sizeof(KSCAMERA_EXTENDEDPROP_HEADER));

    if (ih->ControlCount == 0U) {
        hw->roi_custom        = 0U;
        hw->isp.af_roi_custom = 0U;
        hw->af_tap_locked     = 0U;
        CamWriteFileStr(L"\\??\\C:\\Users\\Public\\tb710_cam_stream.log", "[ROI_CLEAR]\r\n", TRUE);
        hdr->Result = 0U;
        CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_ROI_ISPCONTROL);
        return STATUS_SUCCESS;
    }

    ULONG off = minSz;
    for (ULONG c = 0U; c < ih->ControlCount; c++) {
        if (off + sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL) > outLen) break;
        PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL ic = (PKSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL)(buf + off);
        off += (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_ROI_ISPCONTROL);
        if (ic->ControlId == KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE) {
            ULONG itemSz = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_ROI_FOCUS);
            if (ic->ROICount == 0U) {
                hw->roi_custom        = 0U;
                hw->isp.af_roi_custom = 0U;
            } else if (off + itemSz <= outLen) {
                PKSCAMERA_EXTENDEDPROP_ROI_FOCUS rf = (PKSCAMERA_EXTENDEDPROP_ROI_FOCUS)(buf + off);
                uint32_t x0 = CamQ31ToPermille(rf->ROIInfo.Region.left);
                uint32_t y0 = CamQ31ToPermille(rf->ROIInfo.Region.top);
                uint32_t x1 = CamQ31ToPermille(rf->ROIInfo.Region.right);
                uint32_t y1 = CamQ31ToPermille(rf->ROIInfo.Region.bottom);
                if (x0 > x1) { uint32_t t = x0; x0 = x1; x1 = t; }
                if (y0 > y1) { uint32_t t = y0; y0 = y1; y1 = t; }
                if (x1 - x0 < 200U) {
                    uint32_t cx = (x0 + x1) >> 1;
                    x0 = (cx > 100U) ? (cx - 100U) : 20U;
                    x1 = x0 + 200U;
                    if (x1 > 980U) { x1 = 980U; x0 = x1 - 200U; }
                }
                if (y1 - y0 < 200U) {
                    uint32_t cy = (y0 + y1) >> 1;
                    y0 = (cy > 100U) ? (cy - 100U) : 20U;
                    y1 = y0 + 200U;
                    if (y1 > 980U) { y1 = 980U; y0 = y1 - 200U; }
                }
                if (x0 < 20U) x0 = 20U;
                if (y0 < 20U) y0 = 20U;
                if (x1 > 980U) x1 = 980U;
                if (y1 > 980U) y1 = 980U;
                hw->roi_x0            = x0;
                hw->roi_y0            = y0;
                hw->roi_x1            = x1;
                hw->roi_y1            = y1;
                hw->roi_q31_l         = rf->ROIInfo.Region.left;
                hw->roi_q31_t         = rf->ROIInfo.Region.top;
                hw->roi_q31_r         = rf->ROIInfo.Region.right;
                hw->roi_q31_b         = rf->ROIInfo.Region.bottom;
                hw->roi_flags         = rf->ROIInfo.Flags;
                hw->roi_weight        = rf->ROIInfo.Weight;
                hw->roi_type          = rf->ROIInfo.RegionOfInterestType;
                hw->roi_custom        = 1U;
                hw->isp.af_roi_x0     = x0;
                hw->isp.af_roi_y0     = y0;
                hw->isp.af_roi_x1     = x1;
                hw->isp.af_roi_y1     = y1;
                hw->isp.af_roi_custom = 1U;
                ic->Result            = 0U;
                CHAR msg[128];
                if (NT_SUCCESS(RtlStringCbPrintfA(msg, sizeof(msg), "[ROI_SET] rect=(%u,%u)-(%u,%u) flags=0x%llx\r\n", x0, y0, x1, y1, rf->ROIInfo.Flags))) {
                    CamWriteFileStr(L"\\??\\C:\\Users\\Public\\tb710_cam_stream.log", msg, TRUE);
                }
                if (hw->streaming) {
                    CamTriggerAfSweep(hw, 64U);
                }
            }
            if ((ULONGLONG)ic->ROICount * itemSz > outLen - off) break;
            off += ic->ROICount * itemSz;
        } else if (ic->ControlId == KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE) {
            ULONG itemSz = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_ROI_EXPOSURE);
            if ((ULONGLONG)ic->ROICount * itemSz > outLen - off) break;
            off += ic->ROICount * itemSz;
        } else if (ic->ControlId == KSPROPERTY_CAMERACONTROL_EXTENDED_WHITEBALANCEMODE) {
            ULONG itemSz = (ULONG)sizeof(KSCAMERA_EXTENDEDPROP_ROI_WHITEBALANCE);
            if ((ULONGLONG)ic->ROICount * itemSz > outLen - off) break;
            off += ic->ROICount * itemSz;
        } else {
            break;
        }
    }

    hdr->Result = 0U;
    CamRearSignalExtEvent(KSPROPERTY_CAMERACONTROL_EXTENDED_ROI_ISPCONTROL);
    return STATUS_SUCCESS;
}

static DEFINE_KSPROPERTY_TABLE(g_RearExtCamPropItems) {
    DEFINE_KSPROPERTY_ITEM(
        KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE,
        CamRearGetFocusMode,
        sizeof(KSPROPERTY),
        0,
        CamRearSetFocusMode,
        NULL, 0, NULL, NULL, 0
    ),
    DEFINE_KSPROPERTY_ITEM(
        KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSSTATE,
        CamRearGetFocusState,
        sizeof(KSPROPERTY),
        0,
        NULL,
        NULL, 0, NULL, NULL, 0
    ),
    DEFINE_KSPROPERTY_ITEM(
        KSPROPERTY_CAMERACONTROL_EXTENDED_ROI_CONFIGCAPS,
        CamRearGetRoiConfigCaps,
        sizeof(KSPROPERTY),
        0,
        NULL,
        NULL, 0, NULL, NULL, 0
    ),
    DEFINE_KSPROPERTY_ITEM(
        KSPROPERTY_CAMERACONTROL_EXTENDED_ROI_ISPCONTROL,
        CamRearGetRoiIspControl,
        sizeof(KSPROPERTY),
        0,
        CamRearSetRoiIspControl,
        NULL, 0, NULL, NULL, 0
    )
};

static DEFINE_KSPROPERTY_SET_TABLE(g_RearPropSets) {
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_CAMERACONTROL,
        SIZEOF_ARRAY(g_RearCamCtrlItems),
        g_RearCamCtrlItems,
        0, NULL
    ),
    DEFINE_KSPROPERTY_SET(
        &KSPROPERTYSETID_ExtendedCameraControl,
        SIZEOF_ARRAY(g_RearExtCamPropItems),
        g_RearExtCamPropItems,
        0, NULL
    )
};

static DEFINE_KSEVENT_TABLE(g_RearExtCamEvents) {
    DEFINE_KSEVENT_ITEM(
        KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE,
        sizeof(KSEVENTDATA),
        0,
        NULL, NULL, NULL
    ),
    DEFINE_KSEVENT_ITEM(
        KSPROPERTY_CAMERACONTROL_EXTENDED_ROI_ISPCONTROL,
        sizeof(KSEVENTDATA),
        0,
        NULL, NULL, NULL
    )
};

static DEFINE_KSEVENT_SET_TABLE(g_RearEventSets) {
    DEFINE_KSEVENT_SET(
        &KSEVENTSETID_ExtendedCameraControl,
        SIZEOF_ARRAY(g_RearExtCamEvents),
        g_RearExtCamEvents
    )
};

static DEFINE_KSAUTOMATION_TABLE(g_RearAutomationTable) {
    DEFINE_KSAUTOMATION_PROPERTIES(g_RearPropSets),
    DEFINE_KSAUTOMATION_METHODS_NULL,
    DEFINE_KSAUTOMATION_EVENTS(g_RearEventSets)
};

static const KSFILTER_DISPATCH g_RearFilterDispatch = {
    CamRearFilterCreate,
    CamRearFilterClose,
    NULL,
    NULL
};

static const KSFILTER_DESCRIPTOR g_RearFilterDesc = {
    &g_RearFilterDispatch, &g_RearAutomationTable, KSFILTER_DESCRIPTOR_VERSION,
    0,
    &CAM_REAR_FILTER_GUID,
    DEFINE_KSFILTER_PIN_DESCRIPTORS(g_CamPinDescriptors),
    DEFINE_KSFILTER_CATEGORIES(g_CamFilterCategories),
    0, sizeof(KSNODE_DESCRIPTOR), NULL,
    0, NULL, NULL
};

static const KSFILTER_DESCRIPTOR g_FrontFilterDesc = {
    NULL, NULL, KSFILTER_DESCRIPTOR_VERSION,
    0,
    &CAM_FRONT_FILTER_GUID,
    DEFINE_KSFILTER_PIN_DESCRIPTORS(g_CamPinDescriptors),
    DEFINE_KSFILTER_CATEGORIES(g_CamFilterCategories),
    0, sizeof(KSNODE_DESCRIPTOR), NULL,
    0, NULL, NULL
};

static const PKSFILTER_DESCRIPTOR g_CamFilterDescs[] = {
    &g_FrontFilterDesc, /* Front camera first so default webcam/FaceHello picks GC13A2 */
    &g_RearFilterDesc
};

static VOID CamConnectCsidIrqs(PCM_RESOURCE_LIST Translated)
{
    for (uint32_t i = 0; i < CAM_COUNT; i++) {
        KeInitializeSpinLock(&g_CamStream[i].lock);
        KeInitializeDpc(&g_CamStream[i].frame_dpc, CamFrameDpc, &g_CamStream[i]);
    }
    if (!Translated || Translated->Count == 0) return;
    PCM_PARTIAL_RESOURCE_LIST prl = &Translated->List[0].PartialResourceList;
    ULONG irqIdx = 0;
    for (ULONG i = 0; i < prl->Count && irqIdx < 2U; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR d = &prl->PartialDescriptors[i];
        if (d->Type != CmResourceTypeInterrupt) continue;
        CAM_STREAM_HW *hw = &g_CamStream[irqIdx];
        g_CamIrqVec[irqIdx] = d->u.Interrupt.Vector;
        KINTERRUPT_MODE mode = (d->Flags & CM_RESOURCE_INTERRUPT_LATCHED) ? Latched : LevelSensitive;
        g_CamIrqConnectSt[irqIdx] = IoConnectInterrupt(
            &hw->irq_obj, CamCsidLiteIsr, hw, &hw->lock,
            d->u.Interrupt.Vector, (KIRQL)d->u.Interrupt.Level, (KIRQL)d->u.Interrupt.Level,
            mode, (d->ShareDisposition == CmResourceShareShared) ? TRUE : FALSE,
            d->u.Interrupt.Affinity, FALSE);
        irqIdx++;
    }
}

static VOID CamDisconnectCsidIrqs(VOID)
{
    for (int i = 0; i < 2; i++) {
        if (g_CamStream[i].irq_obj) {
            IoDisconnectInterrupt(g_CamStream[i].irq_obj);
            g_CamStream[i].irq_obj = NULL;
        }
    }
}

static VOID CamDeviceStop(PKSDEVICE Device, PIRP Irp)
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(Irp);
    for (uint32_t i = 0; i < CAM_COUNT; i++) {
        cam_stream_hw_stop(&g_CamStream[i]);
    }
    CamDisconnectCsidIrqs();
    KeFlushQueuedDpcs();
    for (uint32_t i = 0; i < CAM_COUNT; i++) {
        if (g_CamStream[i].csiphy_va) { MmUnmapIoSpace((PVOID)g_CamStream[i].csiphy_va, 0x2000U); g_CamStream[i].csiphy_va = NULL; }
        g_CamStream[i].cci_va = NULL;
        if (i == 1U) {
            if (g_CamStream[i].csid_va) { MmUnmapIoSpace((PVOID)g_CamStream[i].csid_va, 0x1000U); }
            if (g_CamStream[i].vfe_va)  { MmUnmapIoSpace((PVOID)g_CamStream[i].vfe_va,  0x2000U); }
        }
        g_CamStream[i].csid_va = NULL;
        g_CamStream[i].vfe_va  = NULL;
        for (int b = 0; b < 4; b++) {
            if (g_CamStream[i].dma_va[b] && g_CamStream[i].dma_va[b] != g_SharedDmaVa[b]) {
                MmFreeContiguousMemorySpecifyCache(g_CamStream[i].dma_va[b], g_CamStream[i].dma_alloc_sz, MmCached);
            }
            g_CamStream[i].dma_va[b] = NULL;
            g_CamStream[i].dma_pa[b] = 0;
        }
    }
    for (int b = 3; b >= 0; b--) {
        if (g_SharedDmaVa[b]) {
            BOOLEAN dup = FALSE;
            for (int k = 0; k < b; k++) {
                if (g_SharedDmaVa[b] == g_SharedDmaVa[k]) { dup = TRUE; break; }
            }
            if (!dup) MmFreeContiguousMemorySpecifyCache(g_SharedDmaVa[b], g_SharedDmaAllocSz, MmCached);
        }
        g_SharedDmaVa[b] = NULL;
        g_SharedDmaPa[b] = 0;
    }
    g_SharedDmaAllocSz = 0U;
    g_SharedDmaCnt     = 0U;
    if (g_SharedCsidLite0Va) { MmUnmapIoSpace((PVOID)g_SharedCsidLite0Va, 0x1000U); g_SharedCsidLite0Va = NULL; }
    if (g_SharedVfeLite0Va)  { MmUnmapIoSpace((PVOID)g_SharedVfeLite0Va,  0x2000U); g_SharedVfeLite0Va  = NULL; }
    if (g_SharedCci0Va)      { MmUnmapIoSpace((PVOID)g_SharedCci0Va, SM8650_CAM_SZ_CCI); g_SharedCci0Va = NULL; }
    if (g_SharedCci1Va)      { MmUnmapIoSpace((PVOID)g_SharedCci1Va, SM8650_CAM_SZ_CCI); g_SharedCci1Va = NULL; }
    if (g_CamHwReadyInit) {
        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        if (g_CamHwPowered) {
            cam_sm8650_power_down();
            g_CamHwPowered = FALSE;
        }
        KeReleaseMutex(&g_CamPowerLock, FALSE);
    }
}

static VOID CamDeviceSetPower(PKSDEVICE Device, PIRP Irp, DEVICE_POWER_STATE To, DEVICE_POWER_STATE From)
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(From);
    if (To > PowerDeviceD0 && g_CamHwReadyInit) {
        for (uint32_t i = 0; i < CAM_COUNT; i++) {
            if (g_CamStream[i].streaming) cam_stream_hw_stop(&g_CamStream[i]);
        }
        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        if (g_CamHwPowered) {
            cam_sm8650_power_down();
            g_CamHwPowered = FALSE;
        }
        KeReleaseMutex(&g_CamPowerLock, FALSE);
    }
}

static NTSTATUS CamDeviceStart(PKSDEVICE Device, PIRP Irp,
                               PCM_RESOURCE_LIST TranslatedResourceList,
                               PCM_RESOURCE_LIST UntranslatedResourceList)
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(UntranslatedResourceList);

    if (InterlockedCompareExchange(&g_CamHwReadyInit, 1, 0) == 0) {
        KeInitializeEvent(&g_CamHwReadyEvt, NotificationEvent, FALSE);
        KeInitializeMutex(&g_CamPowerLock, 0U);
        KeInitializeMutex(&g_CciMutex, 0U);
        InterlockedExchange(&g_CciMutexInit, 1);
        RtlZeroMemory(g_CamStream, sizeof(g_CamStream));
    }
    /* The root-enumerated devnode is always present, so this runs on every boot:
       signal readiness without touching the hardware. Rails, MCLK and sensors come
       up lazily in CamPowerAcquire when an app opens the camera. */
    KeSetEvent(&g_CamHwReadyEvt, IO_NO_INCREMENT, FALSE);

    CamConnectCsidIrqs(TranslatedResourceList);
    return STATUS_SUCCESS;
}

static const KSDEVICE_DISPATCH g_CamDeviceDispatch = {
    NULL, CamDeviceStart, NULL, NULL, NULL, CamDeviceStop,
    NULL, NULL, CamDeviceStop, NULL, CamDeviceStop, NULL, CamDeviceSetPower
};

static const KSDEVICE_DESCRIPTOR g_CamDeviceDesc = {
    &g_CamDeviceDispatch,
    SIZEOF_ARRAY(g_CamFilterDescs),
    g_CamFilterDescs,
    KSDEVICE_DESCRIPTOR_VERSION,
    0
};

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    ExInitializeFastMutex(&g_RearFilterMutex);
    return KsInitializeDriver(DriverObject, RegistryPath, &g_CamDeviceDesc);
}
