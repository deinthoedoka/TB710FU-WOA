/*
 * disp.c - WDDM 2.7 Display & Multi-Refresh Dual-DSI Scanout Engine
 *          for Lenovo Xiaoxin Pad Pro GT (TB710FU / SM8650 / Adreno 750)
 *
 * Owns VidPN Source 0 / Target 0 (3200x2000 Novatek NT36532 Dual-DSI DSC Video Mode
 * via DPU 10.0 quad-VIG0..3 zero-copy direct scanout + dual Silergy SY7758 TLMM GPIO-I2C
 * backlight + seamless VFP refresh rate tiers 120/90/60/48/30 Hz).
 */
#include "adreno740.h"
#include "disp_flip_sync.h"
#include "disp_rotate.h"
#include "disp_qseed.h"

#include "../mdp_scanout.h"
#ifndef TB710_QSEED_ENABLE
#define TB710_QSEED_ENABLE 1
#endif

#define TB710_DIAG_CTL_LAYER0      0x000u
#define TB710_DIAG_CTL_LAYER1      0x004u
#define TB710_DIAG_CTL_EXT0        0x040u
#define TB710_DIAG_CTL_EXT1        0x044u
#define TB710_DIAG_CTL_EXT2_0      0x070u
#define TB710_DIAG_CTL_EXT2_1      0x074u
#define TB710_DIAG_CTL_EXT3_0      0x0A0u
#define TB710_DIAG_CTL_EXT3_1      0x0A4u
#define TB710_DIAG_CTL_EXT4_0      0x0B8u
#define TB710_DIAG_CTL_EXT4_1      0x0BCu
#define TB710_DIAG_LM0_OFF         0x44000u
#define TB710_DIAG_LM1_OFF         0x45000u
#define TB710_DIAG_LM_OP_MODE      0x000u
#define TB710_DIAG_LM_OUT_SIZE     0x004u

#define TB710_FB_PA_DEFAULT   0xD5100000ULL
#define TB710_FB_WIDTH        3200u
#define TB710_FB_HEIGHT       2000u
#define TB710_FB_PITCH        (TB710_FB_WIDTH * 4u)
#define TB710_VBP_START_LINE  234u /* vpw=2 + vbp=232 */

#define SHENG_PA_DISP_CC      0x0AF00000ULL
#define SHENG_SZ_DISP_CC      0x10000u
#define SHENG_CC_CORE_BCR     0x8000u
#define SHENG_CC_PCLK0_CBCR   0x8004u
#define SHENG_CC_PCLK1_CBCR   0x8008u
#define SHENG_CC_MDP_CBCR     0x800Cu
#define SHENG_CC_BYTE0_CBCR   0x8028u
#define SHENG_CC_BYTE1_CBCR   0x8030u
#define SHENG_CC_ESC0_CBCR    0x8038u
#define SHENG_CC_ESC1_CBCR    0x803Cu
#define SHENG_CC_AHB_CBCR     0x80A4u
#define SHENG_CC_CORE_GDSCR   0x9000u
#define SHENG_CC_CFG_GDSCR    0x9004u

/* SM8650 TLMM GPIO Open-Drain Bit-Bang I2C for Dual Silergy SY7758 Backlight (verified from tb710bl.sys) */
#define TLMM_GPIO40_PHYS      0x0F128000ULL /* I2C2 SDA (Follower SY7758) */
#define TLMM_GPIO41_PHYS      0x0F129000ULL /* I2C2 SCL (Follower SY7758) */
#define TLMM_GPIO56_PHYS      0x0F138000ULL /* I2C6 SDA (Master   SY7758) */
#define TLMM_GPIO57_PHYS      0x0F139000ULL /* I2C6 SCL (Master   SY7758) */
#define TLMM_GPIO133_PHYS     0x0F185000ULL /* NT36532 panel RESX (qcom,platform-reset-gpio 0x85) */
#define TLMM_CTL_OFF          0x00u
#define TLMM_IO_OFF           0x04u
#define TLMM_MUX_MASK         (0xFu << 2)
#define TLMM_OE_BIT           (1u << 9)
#define TLMM_IN_BIT           (1u << 0)
#define SY7758_I2C_HALF_US    5u            /* ~100 kHz Standard Mode I2C */
#define SY7758_I2C_ADDR       0x2Eu
#define SY7758_REG_DEV_CTL    0x01u
#define SY7758_REG_DEV_ID     0x03u
#define SY7758_REG_BRT_L      0x10u
#define SY7758_REG_BRT_H      0x11u
#define SY7758_REG_OTP_CFG0   0xA0u
#define SY7758_REG_OTP_CFG1   0xA1u
#define SY7758_REG_OTP_CFG2   0xA2u
#define SY7758_REG_OTP_CFG5   0xA5u
#define SY7758_REG_OTP_CFG9   0xA9u
#define SY7758_EXPECTED_ID    0x63u
#define SY7758_MIN_ACTIVE_HW  40u
#define SY7758_MAX_HW         4080u

typedef struct _TB710_REFRESH_MODE {
    UINT  Hz;
    ULONG Htotal;
    ULONG Vtotal;
    UCHAR DcsB2;
    UCHAR DcsB3;
} TB710_REFRESH_MODE;

/* Lenovo TB710FU Novatek NT36532 stock DFPS modes (constant 1.198026 GHz DSI bitclk, pclk=159.7368 MHz):
 *   120/60/30 Hz share htotal=589 and panel b2=0x91/b3=0x40 (VFP-only switching, no DCS needed);
 *   144 Hz (htotal=491, b2=0x80/b3=0x00) and 90 Hz (htotal=785, b2=0x80/b3=0x80) use HFP + LP DCS. */
static const TB710_REFRESH_MODE kTb710RefreshModes[] = {
    { 120u, 589u, 2260u, 0x91u, 0x40u },
    { 144u, 491u, 2260u, 0x80u, 0x00u },
    {  90u, 785u, 2260u, 0x80u, 0x80u },
    {  60u, 589u, 4520u, 0x91u, 0x40u },
    {  30u, 589u, 9040u, 0x91u, 0x40u },
};
#define TB710_REFRESH_MODE_COUNT ((ULONG)RTL_NUMBER_OF(kTb710RefreshModes))

static const TB710_REFRESH_MODE *Tb710LookupRefreshMode(UINT Hz)
{
    for (ULONG i = 0u; i < TB710_REFRESH_MODE_COUNT; i++) {
        if (kTb710RefreshModes[i].Hz == Hz) {
            return &kTb710RefreshModes[i];
        }
    }
    return NULL;
}

static ULONG Tb710LookupVtotal(UINT Hz)
{
    const TB710_REFRESH_MODE *m = Tb710LookupRefreshMode(Hz);
    return (m != NULL) ? m->Vtotal : 0u;
}

static DXGKRNL_INTERFACE        g_DispDxgk;
static DXGK_DISPLAY_INFORMATION g_PostInfo;
static PVOID                    g_FbVa = NULL;
static PUCHAR                   g_ShadowVa = NULL;
static BOOLEAN                  g_ShadowDirty = TRUE;
static SIZE_T                   g_FbBytes = 0;
static KMUTEX                   g_ScanLock;
static BOOLEAN                  g_ScanLockInit = FALSE;
static KMUTEX                   g_BacklightLock;
static BOOLEAN                  g_BacklightLockInit = FALSE;
static KSPIN_LOCK               g_VsyncLock;
static KSPIN_LOCK               g_DirectFlipLock;
static BOOLEAN                  g_DispStarted = FALSE;
static volatile LONG            g_VsyncEnabled = 0;
static volatile LONG            g_TargetHz = 120;
static volatile LONG            g_BrightnessPct = 50;
static BOOLEAN                  g_LutActive = FALSE;
static BOOLEAN                  g_LastScanRgba = FALSE;
static ULONG                    g_LutR[256];
static ULONG                    g_LutG[256];
static ULONG                    g_LutB[256];
static ULONG                    g_LutRowBuf[4096];
static ULONG                    g_ScaleRowBuf[TB710_QSEED_SRC_W];
static ULONG                    g_RotTile[32][32];
static volatile LONG            g_ActiveRotation = (LONG)D3DKMDT_VPPR_IDENTITY;
static UINT                     g_HwPanelHz = 0;
static ULONG                    g_ScanCount = 0;
static ULONG                    g_ScanWinCount = 0;
static ULONGLONG                g_ScanUsSum = 0;
static ULONG                    g_ScanUsMax = 0;
static ULONGLONG                g_ScanRowsSum = 0;
static volatile LONG            g_FlipCount = 0;
static volatile LONG            g_FlipGen = 0;
static volatile LONG            g_FlipGenDone = 0;
static volatile LONG            g_FlipFence = 0;
static volatile LONG            g_VsyncUnlatched = 0;
static volatile LONG            g_ScanWaitCount = 0;
static volatile LONG64          g_ScanWaitUsSum = 0;
static volatile LONG            g_ScanWaitUsMax = 0;
static volatile LONG            g_FlushLineMin = 9999;
static volatile LONG            g_FlushLineMax = 0;
static A740_ALLOCATION * volatile g_FlipAlloc = NULL;
static PHYSICAL_ADDRESS         g_FlipAddr = {0};
static PHYSICAL_ADDRESS         g_CommittedFlipAddr = {0};
static PHYSICAL_ADDRESS         g_LatchedFlipAddr = {0};
static volatile LONG            g_DirectFlipBusy = 0;
static PEX_TIMER                g_VsyncTimer = NULL;
static volatile LONGLONG        g_LastVsyncQpc = 0;
static KEVENT                   g_BrightKick;
static KEVENT                   g_BrightStop;
static PKTHREAD                 g_BrightThread = NULL;
static volatile LONG            g_TargetDbv = -1;
static volatile LONG            g_AppliedDbv = -1;
static KEVENT                   g_ScanKickEvent;
static KEVENT                   g_ScanStopEvent;
static PKTHREAD                 g_ScanThread = NULL;
static volatile LONG            g_ScanPending = 0;
static KDPC                     g_ScanDpc;
static volatile UCHAR          *g_MdpVa = NULL;
static volatile UCHAR          *g_DispCcVa = NULL;
static volatile UCHAR          *g_AppsSmmuVa = NULL;
static ULONG                    g_MdssSmmuCbOff = 0u;
static ULONG                    g_MdssSmmuSlotCnt = 0u;
static ULONG                    g_MdssSmmuSlots[8];
static ULONG                    g_MdssSmmuOrigS2cr[8];
static BOOLEAN                  g_MdssSmmuAllocatedSmr[8];
static BOOLEAN                  g_MdssSmmuAttempted = FALSE;
static BOOLEAN                  g_MdssSmmuActive = FALSE;
static ULONG                    g_DirectFlipCount = 0;
static volatile LONG            g_FastDirectFlips = 0;
static volatile LONG            g_SlowDirectFlips = 0;
static volatile LONG            g_FastSpinHits = 0;
static volatile LONG            g_FastMissFence = 0;
static volatile LONG            g_FastMissBusy = 0;
static volatile LONG            g_FastMissState = 0;
static volatile LONG            g_FastIrqlPass = 0;
static volatile LONG            g_FastIrqlDisp = 0;
static volatile LONG            g_FastIrqlDirql = 0;
static ULONGLONG                g_LastDirectPa = 0;
static BOOLEAN                  g_ZeroCopyHwVerified = FALSE;

#define PA_APPS_SMMU            0x15000000ULL
#define SZ_APPS_SMMU            0x00100000u
#define DPU_MAX_SCAN_PIPES      8u
static ULONG                    g_ScanPipeCount = 0u;
static ULONG                    g_ScanPipeOff[DPU_MAX_SCAN_PIPES];
static BOOLEAN                  g_ScanPipeRightSplit[DPU_MAX_SCAN_PIPES];
static ULONG                    g_OrigPipeUnpack[DPU_MAX_SCAN_PIPES];
static ULONG                    g_CurPipeUnpack[DPU_MAX_SCAN_PIPES];
static BOOLEAN                  g_OrigUnpackValid = FALSE;
static ULONG                    g_ActiveCtlOff = DPU_CTL0_OFFSET;
static ULONG                    g_ActiveFlushMask = DPU_FLUSH_QUAD_VIG;

typedef struct _TB710_PIPE_SAVED_CFG {
    ULONG SrcSize;
    ULONG SrcXY;
    ULONG OutSize;
    ULONG OutXY;
    ULONG SrcFormat;
    ULONG SrcOpMode;
    ULONG Src1Addr;
    ULONG Src2Addr;
    ULONG Src3Addr;
    ULONG YStride1;
    ULONG Decimation;
    ULONG Multirect;
    ULONG PeC0LR;
    ULONG PeC0TB;
    ULONG PeC0Req;
    ULONG PeC1C2LR;
    ULONG PeC1C2TB;
    ULONG PeC1C2Req;
    ULONG PeC3LR;
    ULONG PeC3TB;
    ULONG PeC3Req;
    ULONG QseedOpMode;
} TB710_PIPE_SAVED_CFG;

static TB710_PIPE_SAVED_CFG    g_PipeSavedCfg[DPU_MAX_SCAN_PIPES];
static BOOLEAN                 g_PipeSavedCfgValid = FALSE;
static volatile LONG           g_QseedScaledActive = 0;
/* Diagnostic: remembers whether the most recent committed source is the
 * 1600x1000 QSEED source, so the scanout path can log its decision points. */
static volatile LONG           g_FlipScaled = 0;
static volatile LONG           g_DispZcRejectCount = 0;
static volatile LONG           g_DiagKick = 0;
static volatile LONG           g_DiagEntry = 0;
static volatile LONG           g_DiagBlank = 0;
static volatile LONG           g_DiagLocked = 0;
static volatile LONG           g_DiagZcall = 0;
static volatile LONG           g_DiagZret = 0;
static volatile LONG           g_DiagQenter = 0;
static volatile LONG           g_DiagQok = 0;
static volatile LONG           g_DiagFallback = 0;
static volatile LONG           g_DiagSuperseded = 0;
static volatile LONG           g_DiagZrej = 0;
static volatile LONG           g_DiagQrej = 0;
static volatile LONG           g_DiagZreason = 0;
static volatile LONG           g_DiagQreason = 0;
static BOOLEAN                  g_IntfTimingValid = FALSE;
static ULONG                    g_IntfVtotal = 2260u;
static volatile LONG            g_DisplayBlank = 0;
static volatile LONG            g_MpoActive = 0;

/* Mainline Linux dpu_hw_intf.c + dpu_hw_ctl.c + stock SM8650 msm_drm.ko verified DPU 10.0 & DSI v2.8 offsets */
#define DPU_INTF_TIMING_EN          0x000u
#define DPU_INTF_CONFIG_REG         0x004u
#define DPU_INTF_HSYNC_CTL          0x008u
#define DPU_INTF_VSYNC_PERIOD_F0    0x00Cu
#define DPU_INTF_VSYNC_PW_F0        0x014u
#define DPU_INTF_DISP_V_START_F0    0x01Cu
#define DPU_INTF_DISP_V_END_F0      0x024u
#define DPU_INTF_ACT_V_START_F0     0x02Cu
#define DPU_INTF_ACT_V_END_F0       0x034u
#define DPU_INTF_DISP_HCTL          0x03Cu
#define DPU_INTF_CONFIG2_REG        0x060u
#define DPU_INTF_DISP_DATA_HCTL     0x064u
#define DPU_INTF_FRAME_LINE_CNT_EN  0x0A8u
#define DPU_INTF_FRAME_COUNT_REG    0x0ACu
#define DPU_INTF_LINE_COUNT_REG     0x0B0u
#define DPU_INTF_PROG_FETCH_START   0x170u
#define DPU_CTL_INTF_FLUSH_OFF      0x110u
#define DPU_CTL_FLUSH_INTF_CTL      ((1u << 31) | (1u << 17))
#define TB710_PA_DSI0               0x0AE94000ULL
#define TB710_PA_DSI1               0x0AE96000ULL
#define TB710_SZ_DSI                0x00001000u
#define DSI_REG_CTRL                0x0004u
#define DSI_REG_STATUS0             0x0008u
#define DSI_REG_FIFO_STATUS         0x000Cu
#define DSI_REG_VID_MODE_CTRL       0x0010u
#define DSI_REG_ACTIVE_H            0x0024u
#define DSI_REG_ACTIVE_V            0x0028u
#define DSI_REG_TOTAL               0x002Cu
#define DSI_REG_CMD_DMA_CTRL        0x003Cu
#define DSI_REG_DMA_BASE            0x0048u
#define DSI_REG_DMA_LEN             0x004Cu
#define DSI_REG_DMA_FIFO_CTRL       0x0050u
#define DSI_REG_TRIG_CTRL           0x0084u
#define DSI_REG_TRIG_DMA            0x0090u
#define DSI_REG_DMA_SCHED_CTRL      0x0100u
#define DSI_REG_DMA_SCHED_CTRL2     0x0104u
#define DSI_REG_INTR_CTRL           0x0110u
#define DSI_REG_CLK_CTRL            0x011Cu
#define DSI_REG_VBIF_CTRL           0x01CCu
#define DSI_REG_TIMING_FLUSH        0x01E4u
#define DSI_REG_TIMING_DB_MODE      0x01E8u
#define DSI_REG_CMD_DMA_CTRL1       0x0390u

#define DSI_CMD_DMA_BROADCAST_EN    0x80000000u
#define DSI_CMD_DMA_BROADCAST_MSTR  0x40000000u
#define DSI_CMD_DMA_FROM_FB         0x10000000u
#define DSI_CMD_DMA_LOW_POWER       0x04000000u
#define DSI_CMD_DMA_CFG_MASK        0xF5000000u
#define DSI_INTR_CMD_DMA_DONE       0x00000001u
#define DSI_INTR_BTA_DONE           0x00100000u
#define DSI_INTR_ENABLE_MASKS       0x02220202u
#define TB710_DSI_DMA_SCHED_LINE    (TB710_VBP_START_LINE + TB710_FB_HEIGHT + 1u) /* 2235: line 1 of VFP */
C_ASSERT(TB710_DSI_DMA_SCHED_LINE == 2235u);

static volatile UCHAR          *g_Dsi0Va = NULL;
static volatile UCHAR          *g_Dsi1Va = NULL;
static PUCHAR                   g_DsiCmdVa = NULL;
static ULONGLONG                g_DsiCmdPa = 0ULL;
static BOOLEAN                  g_DsiCmdStuck = FALSE;
static ULONG                    g_IntfFetchDelta[2] = { 0u, 0u };
static ULONG                    g_IntfFetchLines[2] = { 25u, 25u };
static ULONG                    g_IntfHpw[2] = { 8u, 8u };
static BOOLEAN                  g_IntfFetchEnabled[2] = { FALSE, FALSE };

static BOOLEAN DispSetupMdssSmmuBypass(VOID);

static volatile LONG            g_DfpsInProgress = 0;
static volatile LONGLONG        g_DfpsStartQpc = 0;
static volatile LONGLONG        g_ModeSwitchHoldUntilQpc = 0;
static volatile LONG            g_ModeSwitchSkippedFrames = 0;
static volatile BOOLEAN         g_DispHibernated = FALSE;

static BOOLEAN DispHwSetRefreshHz(UINT Hz);

static UINT DispGetTargetHz(VOID)
{
    LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    return (Tb710LookupRefreshMode((UINT)hz) != NULL) ? (UINT)hz : 120u;
}
static volatile LONG            g_MpoPlaneCount = 0;
static volatile ULONGLONG       g_MpoPresentIds[4] = { 0, 0, 0, 0 };
static volatile ULONG           g_MpoLayerIds[4] = { 0, 1, 2, 3 };
static volatile LONG64          g_MpoPendingPresentId = 0;
static volatile LONG64          g_MpoCommittedPresentId = 0;
static volatile LONG64          g_MpoLatchedPresentId = 0;
static volatile LONG            g_MpoSeqGen = 0;
static volatile LONG            g_MpoFlushPendingSeq = 0;
static volatile LONG            g_MpoPendingTicks = 0;
static volatile LONG            g_MpoFlushFrameCount = 0;
static volatile LONG            g_MpoFlushNeedsHwCheck = 0;

typedef struct _SY_GPIO_PIN {
    volatile UCHAR *Base;
    ULONG           OrigCtl;
    ULONG           BaseCfg;
} SY_GPIO_PIN;

typedef struct _SY_GPIO_I2C_BUS {
    SY_GPIO_PIN Sda;
    SY_GPIO_PIN Scl;
} SY_GPIO_I2C_BUS;

static SY_GPIO_I2C_BUS          g_SyBusMaster;
static SY_GPIO_I2C_BUS          g_SyBusFollower;
static BOOLEAN                  g_SyMasterOk = FALSE;
static BOOLEAN                  g_SyFollowerOk = FALSE;
static BOOLEAN                  g_SyHwReady = FALSE;
static BOOLEAN                  g_SyBoostOn = TRUE;

static volatile LONG            g_DispHwAsleep = 0;
static BOOLEAN                  g_MdpClkGated = FALSE;
static ULONG                    g_DispClkMask = 0u; /* bits 0..4: MDP, PCLK0, PCLK1, BYTE0, BYTE1 */
static BOOLEAN                  g_PanelInSleepMode = FALSE;
static ULONG                    g_SavedDsi0Ctrl = 0u;
static ULONG                    g_SavedDsi1Ctrl = 0u;
static ULONG                    g_SavedIntf1En = 0u;
static ULONG                    g_SavedIntf2En = 0u;

static VOID DispHwPanelSleep(VOID);
static VOID DispHwPanelWake(VOID);

/* Perceptual quadratic curve: 0..1000 (0.1% units) <-> 40..4080 (exact tb710bl.sys curve) */
static USHORT Sy7758UnitsToHw(ULONG Units)
{
    if (Units > 1000u) Units = 1000u;
    ULONG hw = SY7758_MIN_ACTIVE_HW +
        (ULONG)(((ULONGLONG)(SY7758_MAX_HW - SY7758_MIN_ACTIVE_HW) * (ULONGLONG)Units * (ULONGLONG)Units + 500000ULL) / 1000000ULL);
    if (hw > SY7758_MAX_HW) hw = SY7758_MAX_HW;
    return (USHORT)hw;
}

static ULONG Sy7758HwToUnits(ULONG Hw)
{
    if (Hw <= SY7758_MIN_ACTIVE_HW) return 0u;
    if (Hw >= SY7758_MAX_HW) return 1000u;
    ULONG lo = 0u, hi = 1000u;
    while (lo < hi) {
        ULONG mid = (lo + hi + 1u) >> 1;
        if ((ULONG)Sy7758UnitsToHw(mid) <= Hw) {
            lo = mid;
        } else {
            hi = mid - 1u;
        }
    }
    if (lo < 1000u) {
        ULONG h0 = Sy7758UnitsToHw(lo);
        ULONG h1 = Sy7758UnitsToHw(lo + 1u);
        if ((h1 - Hw) < (Hw - h0)) lo++;
    }
    return lo;
}

static USHORT Sy7758LevelToHw(ULONG Pct)
{
    if (Pct > 100u) Pct = 100u;
    return Sy7758UnitsToHw(Pct * 10u);
}

static UCHAR Sy7758HwToLevel(ULONG Hw)
{
    if (Hw <= SY7758_MIN_ACTIVE_HW) return 0u;
    if (Hw >= SY7758_MAX_HW) return 100u;
    UCHAR best = 50u;
    ULONG bestDiff = 0xFFFFFFFFu;
    for (UCHAR l = 0u; l <= 100u; l++) {
        ULONG h = Sy7758LevelToHw(l);
        ULONG d = (h >= Hw) ? (h - Hw) : (Hw - h);
        if (d < bestDiff) {
            bestDiff = d;
            best = l;
        }
    }
    return best;
}

static __inline ULONG MmioR32(volatile UCHAR *Base, ULONG Off)
{
    ULONG v;
    __dmb(_ARM64_BARRIER_SY);
    v = *(volatile ULONG *)(Base + Off);
    __dmb(_ARM64_BARRIER_SY);
    return v;
}

static __inline VOID MmioW32(volatile UCHAR *Base, ULONG Off, ULONG Val)
{
    __dmb(_ARM64_BARRIER_SY);
    *(volatile ULONG *)(Base + Off) = Val;
    __dmb(_ARM64_BARRIER_SY);
}

static BOOLEAN IsG116GateOpen(volatile UCHAR *Cc, BOOLEAN RequireEsc0)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    if ((coreBcr & 1u) != 0u ||
        (mdpCbcr & 0x80000001u) != 1u ||
        (ahbCbcr & 0x80000001u) != 1u ||
        (gdscr & 0x80000007u) != 0x80000000u ||
        (cfgGdscr & 0x00018000u) != 0x00010000u) {
        LogPrint("disp: G116Gate CLOSED (bcr=%08x mdp=%08x ahb=%08x gdsc=%08x cfg=%08x)\n",
                 coreBcr, mdpCbcr, ahbCbcr, gdscr, cfgGdscr);
        return FALSE;
    }
    if (RequireEsc0) {
        ULONG escCbcr = MmioR32(Cc, SHENG_CC_ESC0_CBCR);
        if ((escCbcr & 0x80000001u) != 1u) {
            LogPrint("disp: ESC0 gate CLOSED (esc0=%08x)\n", escCbcr);
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN IsG116GateOpenQuiet(volatile UCHAR *Cc)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    return ((coreBcr & 1u) == 0u &&
            (mdpCbcr & 0x80000001u) == 1u &&
            (ahbCbcr & 0x80000001u) == 1u &&
            (gdscr & 0x80000007u) == 0x80000000u &&
            (cfgGdscr & 0x00018000u) == 0x00010000u) ? TRUE : FALSE;
}

static VOID DispRevertToSplashFbEx(BOOLEAN WaitLatch, A740_ALLOCATION *ExpectedAlloc)
{
    BOOLEAN reverted = FALSE;
    if (g_MdpVa != NULL && g_LastDirectPa != 0ULL && g_ScanPipeCount > 0u &&
        g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        ULONG rightFbPa = fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u);
        while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
            KeStallExecutionProcessor(1u);
        }
        if (g_LastDirectPa != 0ULL &&
            (ExpectedAlloc == NULL ||
             InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL) == ExpectedAlloc)) {
            for (ULONG p = 0u; p < g_ScanPipeCount; p++) {
                ULONG off = g_ScanPipeOff[p];
                ULONG pipePa = g_ScanPipeRightSplit[p] ? rightFbPa : fbPa;
                if (g_OrigUnpackValid && g_CurPipeUnpack[p] != g_OrigPipeUnpack[p]) {
                    MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, g_OrigPipeUnpack[p]);
                    g_CurPipeUnpack[p] = g_OrigPipeUnpack[p];
                }
                MmioW32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR, pipePa);
                MmioW32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0, g_PostInfo.Pitch);
            }
            MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
            g_LastDirectPa = 0ULL;
            if (ExpectedAlloc == NULL) {
                g_ShadowDirty = TRUE;
            }
            reverted = TRUE;
        }
        InterlockedExchange(&g_DirectFlipBusy, 0);
        /* Wait >1 VSync so DPU10 latches splash FB before caller frees/unmaps old BO */
        if (WaitLatch && reverted && KeGetCurrentIrql() == PASSIVE_LEVEL) {
            LARGE_INTEGER latchDelay;
            latchDelay.QuadPart = -100000LL; /* 10 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &latchDelay);
        }
    }
}

static VOID DispRevertToSplashFb(VOID)
{
    DispRevertToSplashFbEx(TRUE, NULL);
}

static VOID DispRestoreMdssSmmu(VOID)
{
    DispRevertToSplashFb();
    if (g_AppsSmmuVa != NULL && g_MdssSmmuSlotCnt > 0u) {
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            ULONG slot = g_MdssSmmuSlots[i];
            if (g_MdssSmmuAllocatedSmr[i]) {
                MmioW32(g_AppsSmmuVa, 0x0800u + 4u * slot, 0u);
            }
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * slot, g_MdssSmmuOrigS2cr[i]);
        }
        if (g_MdssSmmuCbOff != 0u) {
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x000u, 0u);
        }
        MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
        for (ULONG n = 0u; n < 100000u; n++) {
            if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
        }
        g_MdssSmmuSlotCnt = 0u;
        g_MdssSmmuCbOff = 0u;
    }
    if (g_AppsSmmuVa != NULL) {
        MmUnmapIoSpace((PVOID)g_AppsSmmuVa, SZ_APPS_SMMU);
        g_AppsSmmuVa = NULL;
    }
    g_MdssSmmuActive = FALSE;
}

/* Mainline sm8550.dtsi: mdss@ae00000 { iommus = <&apps_smmu 0x1c00 0x2>; }
 * Atomically switch MDSS SIDs (0x1c00/0x1c02) from ABL's splash-only CB (0xB8000000 only)
 * to a dedicated M=0 coherent identity bypass CB (same proven G735 profile as PCIe0/ADSP/CAMSS)
 * so 0xB8000000 stays 1:1 glitch-free AND DPU9 can zero-copy direct-scanout any <4GB primary BO. */
static BOOLEAN DispSetupMdssSmmuBypass(VOID)
{
    PHYSICAL_ADDRESS smmuPa;
    ULONG idr0, idr1, numSmr, numCb, pgSize, numPage, cbBase;
    ULONG cbUsedMask[4] = { 0, 0, 0, 0 };
    ULONG freeSlot = 0xFFFFFFFFu;
    ULONG cbIdx = 0xFFFFFFFFu;

    g_MdssSmmuSlotCnt = 0u;
    g_MdssSmmuCbOff = 0u;

    smmuPa.QuadPart = (LONGLONG)PA_APPS_SMMU;
    g_AppsSmmuVa = (volatile UCHAR *)MmMapIoSpaceEx(smmuPa, SZ_APPS_SMMU, PAGE_READWRITE | PAGE_NOCACHE);
    if (g_AppsSmmuVa == NULL) {
        LogPrint("disp: MDSS SMMU map 0x15000000 failed\n");
        return FALSE;
    }

    idr0 = MmioR32(g_AppsSmmuVa, 0x020u);
    idr1 = MmioR32(g_AppsSmmuVa, 0x024u);
    if (idr0 == 0u || idr0 == 0xFFFFFFFFu || (idr0 & (1u << 30)) == 0u) {
        LogPrint("disp: MDSS SMMU bad idr0=0x%x idr1=0x%x\n", idr0, idr1);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    numSmr  = idr0 & 0xFFu;
    numCb   = idr1 & 0xFFu;
    pgSize  = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
    numPage = 1u << (((idr1 >> 28) & 7u) + 1u);
    cbBase  = numPage * pgSize;
    if (numSmr == 0u || numSmr > 128u || numCb < 4u || numCb > 128u || cbBase + pgSize > SZ_APPS_SMMU) {
        LogPrint("disp: MDSS SMMU geom unsupported smr=%u cb=%u pg=0x%x\n", numSmr, numCb, pgSize);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    for (ULONG i = 0u; i < numSmr; i++) {
        ULONG smr  = MmioR32(g_AppsSmmuVa, 0x0800u + 4u * i);
        ULONG s2cr = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * i);
        if ((smr & 0x80000000u) != 0u) {
            ULONG id   = smr & 0x7FFFu;
            ULONG mask = (smr >> 16) & 0x7FFFu;
            if (((s2cr >> 16) & 3u) == 0u) {
                ULONG cb = s2cr & 0xFFu;
                if (cb < 128u) cbUsedMask[cb >> 5] |= (1u << (cb & 31u));
            }
            /* Match mainline sm8550.dtsi MDSS SID 0x1c00 mask 0x2 (0x1c00 / 0x1c02) */
            if (((0x1c00u ^ id) & ~(mask | 0x0002u)) == 0u || ((0x1c02u ^ id) & ~mask) == 0u) {
                LogPrint("disp: MDSS SMMU found ABL SMR[%u]=0x%08x S2CR=0x%08x (id=0x%x mask=0x%x)\n",
                         i, smr, s2cr, id, mask);
                if (g_MdssSmmuSlotCnt < 8u) {
                    g_MdssSmmuSlots[g_MdssSmmuSlotCnt] = i;
                    g_MdssSmmuOrigS2cr[g_MdssSmmuSlotCnt] = s2cr;
                    g_MdssSmmuAllocatedSmr[g_MdssSmmuSlotCnt] = FALSE;
                    g_MdssSmmuSlotCnt++;
                }
            }
        } else if (freeSlot == 0xFFFFFFFFu && smr == 0u) {
            freeSlot = i;
        }
    }

    /* Pick a clean inactive Context Bank (prefer actlr==3 matching Qualcomm APPS_SMMU, else 0) */
    for (ULONG pass = 0u; pass < 2u && cbIdx == 0xFFFFFFFFu; pass++) {
        for (ULONG cb = 1u; cb < numCb; cb++) {
            if ((cbUsedMask[cb >> 5] & (1u << (cb & 31u))) != 0u) continue;
            if (cbBase + (cb + 1u) * pgSize > SZ_APPS_SMMU) break;
            ULONG off   = cbBase + cb * pgSize;
            ULONG sctlr = MmioR32(g_AppsSmmuVa, off + 0x00u);
            ULONG actlr = MmioR32(g_AppsSmmuVa, off + 0x04u);
            ULONG fsr   = MmioR32(g_AppsSmmuVa, off + 0x58u);
            ULONG cbar  = MmioR32(g_AppsSmmuVa, pgSize + 4u * cb);
            ULONG cba2r = MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cb);
            BOOLEAN actlrOk = (pass == 0u) ? (actlr == 3u) : (actlr == 0u || actlr == 3u);
            if ((sctlr & 0x61u) == 0u && actlrOk && (fsr & ~0x400u) == 0u && cbar == 0u && cba2r == 0u) {
                cbIdx = cb;
                break;
            }
        }
    }
    if (cbIdx == 0xFFFFFFFFu || (g_MdssSmmuSlotCnt == 0u && freeSlot == 0xFFFFFFFFu)) {
        LogPrint("disp: MDSS SMMU no free CB/slot (cb=%u slots=%u free=%u)\n", cbIdx, g_MdssSmmuSlotCnt, freeSlot);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    /* Log ABL's original MDSS CB state before switching so we have full telemetry */
    if (g_MdssSmmuSlotCnt > 0u) {
        ULONG ablCb = g_MdssSmmuOrigS2cr[0] & 0xFFu;
        ULONG ablOff = cbBase + ablCb * pgSize;
        if (ablOff + 0x60u <= SZ_APPS_SMMU) {
            LogPrint("disp: MDSS ABL CB%u cbar=0x%x cba2r=0x%x sctlr=0x%x actlr=0x%x fsr=0x%x\n",
                     ablCb,
                     MmioR32(g_AppsSmmuVa, pgSize + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x00u),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x04u),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x58u));
        }
    }

    /* Configure dedicated M=0 coherent identity bypass CB (unique VMID=cbIdx, matching ShengPlatformSecLib) */
    g_MdssSmmuCbOff = cbBase + cbIdx * pgSize;
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0u);               /* SCTLR = 0 */
    MmioW32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cbIdx, 1u);          /* CBA2R = AArch64 */
    MmioW32(g_AppsSmmuVa, pgSize + 4u * cbIdx, 0x0001F300u | (cbIdx & 0xFFu)); /* CBAR = S1+S2-bypass WB-RWA + unique VMID */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x10u, 0x00000060u);      /* TCR2 = TBI1|TBI0 */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x20u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x24u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x28u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x2Cu, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x30u, 0x80A000A0u);      /* TCR = 4K walks disabled */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x34u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x38u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x3Cu, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0x0A5F00E0u);      /* SCTLR = coherent M=0 identity */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);      /* clear stale CB_FSR before switching S2CR */
    KeMemoryBarrier();

    if (g_MdssSmmuSlotCnt > 0u) {
        /* Atomically switch existing ABL MDSS S2CRs to our M=0 identity CB (SMR stays VALID!) */
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * g_MdssSmmuSlots[i], cbIdx);
        }
    } else {
        g_MdssSmmuSlots[0] = freeSlot;
        g_MdssSmmuOrigS2cr[0] = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot);
        g_MdssSmmuAllocatedSmr[0] = TRUE;
        g_MdssSmmuSlotCnt = 1u;
        MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot, cbIdx);
        KeMemoryBarrier();
        MmioW32(g_AppsSmmuVa, 0x0800u + 4u * freeSlot, 0x80021C00u); /* VALID | mask 0x2 | SID 0x1c00 */
    }
    KeMemoryBarrier();

    /* Global TLB invalidate + sync */
    MmioW32(g_AppsSmmuVa, 0x007Cu, 0u); /* TLBIALLNSNH */
    MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
    for (ULONG n = 0u; n < 100000u; n++) {
        if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
    }

    {
        ULONG gfsr  = MmioR32(g_AppsSmmuVa, 0x048u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        LogPrint("disp: MDSS SMMU identity bypass ACTIVE cb=%u slots=%u gfsr=0x%x cbFsr=0x%x\n",
                 cbIdx, g_MdssSmmuSlotCnt, gfsr, cbFsr);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            return FALSE;
        }
    }
    g_MdssSmmuActive = TRUE;
    return TRUE;
}

/* ---- Lenovo TB710FU Dual Silergy SY7758 Open-Drain TLMM GPIO Bit-Bang I2C ---- */
static __inline VOID SyPinReleaseHigh(SY_GPIO_PIN *p)
{
    MmioW32(p->Base, TLMM_CTL_OFF, p->BaseCfg);
}

static __inline VOID SyPinDriveLow(SY_GPIO_PIN *p)
{
    MmioW32(p->Base, TLMM_IO_OFF, 0u);
    MmioW32(p->Base, TLMM_CTL_OFF, p->BaseCfg | TLMM_OE_BIT);
}

static __inline BOOLEAN SyPinReadIn(SY_GPIO_PIN *p)
{
    return (MmioR32(p->Base, TLMM_IO_OFF) & TLMM_IN_BIT) != 0u;
}

static BOOLEAN SySclReleaseWaitHigh(SY_GPIO_I2C_BUS *bus)
{
    SyPinReleaseHigh(&bus->Scl);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    for (ULONG t = 0u; t < 200u; t++) {
        if (SyPinReadIn(&bus->Scl)) return TRUE;
        KeStallExecutionProcessor(5u);
    }
    return FALSE;
}

static VOID SyI2cStart(SY_GPIO_I2C_BUS *bus)
{
    SyPinReleaseHigh(&bus->Sda);
    (void)SySclReleaseWaitHigh(bus);
    SyPinDriveLow(&bus->Sda);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    SyPinDriveLow(&bus->Scl);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
}

static VOID SyI2cStop(SY_GPIO_I2C_BUS *bus)
{
    SyPinDriveLow(&bus->Sda);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    (void)SySclReleaseWaitHigh(bus);
    SyPinReleaseHigh(&bus->Sda);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
}

static BOOLEAN SyI2cWriteByte(SY_GPIO_I2C_BUS *bus, UCHAR b)
{
    for (int bit = 7; bit >= 0; bit--) {
        if ((b >> bit) & 1u) {
            SyPinReleaseHigh(&bus->Sda);
        } else {
            SyPinDriveLow(&bus->Sda);
        }
        KeStallExecutionProcessor(SY7758_I2C_HALF_US);
        if (!SySclReleaseWaitHigh(bus)) return FALSE;
        SyPinDriveLow(&bus->Scl);
        KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    }
    SyPinReleaseHigh(&bus->Sda);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    if (!SySclReleaseWaitHigh(bus)) return FALSE;
    BOOLEAN ack = !SyPinReadIn(&bus->Sda);
    SyPinDriveLow(&bus->Scl);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    return ack;
}

static BOOLEAN SyI2cReadByte(SY_GPIO_I2C_BUS *bus, PUCHAR outVal, BOOLEAN sendAck)
{
    UCHAR v = 0u;
    SyPinReleaseHigh(&bus->Sda);
    for (int bit = 7; bit >= 0; bit--) {
        KeStallExecutionProcessor(SY7758_I2C_HALF_US);
        if (!SySclReleaseWaitHigh(bus)) return FALSE;
        if (SyPinReadIn(&bus->Sda)) v |= (UCHAR)(1u << bit);
        SyPinDriveLow(&bus->Scl);
        KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    }
    if (sendAck) {
        SyPinDriveLow(&bus->Sda);
    } else {
        SyPinReleaseHigh(&bus->Sda);
    }
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    if (!SySclReleaseWaitHigh(bus)) return FALSE;
    SyPinDriveLow(&bus->Scl);
    SyPinReleaseHigh(&bus->Sda);
    KeStallExecutionProcessor(SY7758_I2C_HALF_US);
    *outVal = v;
    return TRUE;
}

static VOID SyI2cRecoverBus(SY_GPIO_I2C_BUS *bus)
{
    SyPinReleaseHigh(&bus->Sda);
    SyPinReleaseHigh(&bus->Scl);
    KeStallExecutionProcessor(10u);
    if (SyPinReadIn(&bus->Sda) && SyPinReadIn(&bus->Scl)) return;
    for (ULONG i = 0u; i < 9u; i++) {
        SyPinDriveLow(&bus->Scl);
        KeStallExecutionProcessor(10u);
        SyPinReleaseHigh(&bus->Scl);
        KeStallExecutionProcessor(10u);
        if (SyPinReadIn(&bus->Sda)) break;
    }
    SyI2cStop(bus);
}

static BOOLEAN SyI2cWriteReg(SY_GPIO_I2C_BUS *bus, UCHAR addr7, UCHAR reg, UCHAR val)
{
    if (!bus || !bus->Sda.Base || !bus->Scl.Base) return FALSE;
    SyI2cStart(bus);
    BOOLEAN ok = SyI2cWriteByte(bus, (UCHAR)((addr7 << 1) | 0u)) &&
                 SyI2cWriteByte(bus, reg) &&
                 SyI2cWriteByte(bus, val);
    SyI2cStop(bus);
    if (!ok) SyI2cRecoverBus(bus);
    return ok;
}

static BOOLEAN SyI2cReadReg(SY_GPIO_I2C_BUS *bus, UCHAR addr7, UCHAR reg, PUCHAR outVal)
{
    if (!bus || !bus->Sda.Base || !bus->Scl.Base || !outVal) return FALSE;
    SyI2cStart(bus);
    BOOLEAN ok = SyI2cWriteByte(bus, (UCHAR)((addr7 << 1) | 0u)) &&
                 SyI2cWriteByte(bus, reg);
    if (ok) {
        SyI2cStart(bus);
        ok = SyI2cWriteByte(bus, (UCHAR)((addr7 << 1) | 1u)) &&
             SyI2cReadByte(bus, outVal, FALSE);
    }
    SyI2cStop(bus);
    if (!ok) SyI2cRecoverBus(bus);
    return ok;
}

static BOOLEAN SyInitPinOpenDrain(SY_GPIO_PIN *p, ULONGLONG phys)
{
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    p->Base = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x1000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (p->Base == NULL) return FALSE;
    p->OrigCtl = MmioR32(p->Base, TLMM_CTL_OFF);
    p->BaseCfg = (p->OrigCtl & ~(TLMM_MUX_MASK | TLMM_OE_BIT)) | 3u;
    MmioW32(p->Base, TLMM_IO_OFF, 0u);
    MmioW32(p->Base, TLMM_CTL_OFF, p->BaseCfg);
    KeStallExecutionProcessor(5u);
    return TRUE;
}

static VOID SyRestoreAndUnmapPin(SY_GPIO_PIN *p)
{
    if (p->Base != NULL) {
        MmioW32(p->Base, TLMM_CTL_OFF, p->OrigCtl);
        MmUnmapIoSpace((PVOID)p->Base, 0x1000u);
        p->Base = NULL;
    }
}

static BOOLEAN Sy7758ProbeOne(SY_GPIO_I2C_BUS *bus, PCSTR tag, PULONG outHwBrt)
{
    UCHAR devId = 0u, brtL = 0u, brtH = 0u;
    SyI2cRecoverBus(bus);
    if (!SyI2cReadReg(bus, SY7758_I2C_ADDR, SY7758_REG_DEV_ID, &devId)) {
        LogPrint("disp: SY7758 %s probe DEV_ID failed\n", tag);
        return FALSE;
    }
    (void)SyI2cReadReg(bus, SY7758_I2C_ADDR, SY7758_REG_BRT_L, &brtL);
    (void)SyI2cReadReg(bus, SY7758_I2C_ADDR, SY7758_REG_BRT_H, &brtH);
    ULONG hwBrt = (((ULONG)(brtH & 0x0Fu)) << 8) | (ULONG)brtL;
    if (outHwBrt) *outHwBrt = hwBrt;
    LogPrint("disp: SY7758 %s id=0x%02x brt=%u\n", tag, (ULONG)devId, hwBrt);
    if (devId != SY7758_EXPECTED_ID) {
        return FALSE;
    }
    /* Exact mainline Linux drivers/video/backlight/sy7758.c init sequence */
    (void)SyI2cWriteReg(bus, SY7758_I2C_ADDR, SY7758_REG_DEV_CTL,  0x85u);
    (void)SyI2cWriteReg(bus, SY7758_I2C_ADDR, SY7758_REG_OTP_CFG5, 0x04u);
    (void)SyI2cWriteReg(bus, SY7758_I2C_ADDR, SY7758_REG_OTP_CFG0, 0x55u);
    (void)SyI2cWriteReg(bus, SY7758_I2C_ADDR, SY7758_REG_OTP_CFG1, 0x9Au);
    (void)SyI2cWriteReg(bus, SY7758_I2C_ADDR, SY7758_REG_OTP_CFG9, 0x80u);
    (void)SyI2cWriteReg(bus, SY7758_I2C_ADDR, SY7758_REG_OTP_CFG2, 0x28u);
    return TRUE;
}

static VOID Sy7758InitHardware(VOID)
{
    ULONG brtM = 1024u, brtF = 1024u;
    if (!g_BacklightLockInit) return;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    if (!g_SyHwReady) {
        BOOLEAN mPins = SyInitPinOpenDrain(&g_SyBusMaster.Sda, TLMM_GPIO56_PHYS) &&
                        SyInitPinOpenDrain(&g_SyBusMaster.Scl, TLMM_GPIO57_PHYS);
        BOOLEAN fPins = SyInitPinOpenDrain(&g_SyBusFollower.Sda, TLMM_GPIO40_PHYS) &&
                        SyInitPinOpenDrain(&g_SyBusFollower.Scl, TLMM_GPIO41_PHYS);
        if (mPins) g_SyMasterOk   = Sy7758ProbeOne(&g_SyBusMaster,   "MASTER(GPIO56/57)", &brtM);
        if (fPins) g_SyFollowerOk = Sy7758ProbeOne(&g_SyBusFollower, "FOLLOWER(GPIO40/41)", &brtF);
        g_SyHwReady = (g_SyMasterOk || g_SyFollowerOk);
        if (g_SyHwReady) {
            ULONG initHw = g_SyMasterOk ? brtM : brtF;
            UCHAR initPct = Sy7758HwToLevel(initHw);
            InterlockedExchange(&g_BrightnessPct, (LONG)initPct);
            if (initHw > 0u && initHw <= SY7758_MAX_HW) {
                InterlockedExchange(&g_AppliedDbv, (LONG)initHw);
            }
            LogPrint("disp: dual-SY7758 ready master=%u follower=%u initHw=%u (%u%%)\n",
                     g_SyMasterOk ? 1u : 0u, g_SyFollowerOk ? 1u : 0u, initHw, (ULONG)initPct);
        }
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
}

static VOID SyUnmapPinNoRestore(SY_GPIO_PIN *p)
{
    if (p->Base != NULL) {
        MmUnmapIoSpace((PVOID)p->Base, 0x1000u);
        p->Base = NULL;
    }
}

static BOOLEAN Sy7758NeedsReinit(VOID)
{
    BOOLEAN need = FALSE;
    if (!g_BacklightLockInit || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    if (!g_SyHwReady || g_SyBusMaster.Sda.Base == NULL || g_SyBusMaster.Scl.Base == NULL) {
        need = TRUE;
    } else {
        ULONG ctlSda = MmioR32(g_SyBusMaster.Sda.Base, TLMM_CTL_OFF);
        ULONG ctlScl = MmioR32(g_SyBusMaster.Scl.Base, TLMM_CTL_OFF);
        if ((ctlSda & TLMM_MUX_MASK) != 0u || (ctlScl & TLMM_MUX_MASK) != 0u) {
            need = TRUE;
        }
        if (!need && g_SyBusFollower.Sda.Base != NULL && g_SyBusFollower.Scl.Base != NULL) {
            ULONG fSda = MmioR32(g_SyBusFollower.Sda.Base, TLMM_CTL_OFF);
            ULONG fScl = MmioR32(g_SyBusFollower.Scl.Base, TLMM_CTL_OFF);
            if ((fSda & TLMM_MUX_MASK) != 0u || (fScl & TLMM_MUX_MASK) != 0u) {
                need = TRUE;
            }
        }
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    return need;
}

static VOID Sy7758ReinitHardware(VOID)
{
    ULONG brtM = 1024u, brtF = 1024u;
    if (!g_BacklightLockInit || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    SyUnmapPinNoRestore(&g_SyBusMaster.Sda);
    SyUnmapPinNoRestore(&g_SyBusMaster.Scl);
    SyUnmapPinNoRestore(&g_SyBusFollower.Sda);
    SyUnmapPinNoRestore(&g_SyBusFollower.Scl);
    g_SyMasterOk = FALSE;
    g_SyFollowerOk = FALSE;
    g_SyHwReady = FALSE;
    {
        BOOLEAN mPins = SyInitPinOpenDrain(&g_SyBusMaster.Sda, TLMM_GPIO56_PHYS) &&
                        SyInitPinOpenDrain(&g_SyBusMaster.Scl, TLMM_GPIO57_PHYS);
        BOOLEAN fPins = SyInitPinOpenDrain(&g_SyBusFollower.Sda, TLMM_GPIO40_PHYS) &&
                        SyInitPinOpenDrain(&g_SyBusFollower.Scl, TLMM_GPIO41_PHYS);
        if (mPins) g_SyMasterOk   = Sy7758ProbeOne(&g_SyBusMaster,   "MASTER(GPIO56/57)", &brtM);
        if (fPins) g_SyFollowerOk = Sy7758ProbeOne(&g_SyBusFollower, "FOLLOWER(GPIO40/41)", &brtF);
        g_SyHwReady = (g_SyMasterOk || g_SyFollowerOk);
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    InterlockedExchange(&g_AppliedDbv, -1);
    LogPrint("disp: SY7758 reinit master=%u follower=%u ready=%u savedPct=%ld\n",
             g_SyMasterOk ? 1u : 0u, g_SyFollowerOk ? 1u : 0u,
             g_SyHwReady ? 1u : 0u, InterlockedCompareExchange(&g_BrightnessPct, 0, 0));
}

static VOID Sy7758UnmapHardware(VOID)
{
    if (!g_BacklightLockInit) return;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    SyRestoreAndUnmapPin(&g_SyBusMaster.Sda);
    SyRestoreAndUnmapPin(&g_SyBusMaster.Scl);
    SyRestoreAndUnmapPin(&g_SyBusFollower.Sda);
    SyRestoreAndUnmapPin(&g_SyBusFollower.Scl);
    g_SyMasterOk = FALSE;
    g_SyFollowerOk = FALSE;
    g_SyHwReady = FALSE;
    KeReleaseMutex(&g_BacklightLock, FALSE);
}

static BOOLEAN DispHwSetDbv(USHORT Dbv)
{
    ULONG hwBrt = (Dbv > SY7758_MAX_HW) ? SY7758_MAX_HW : (ULONG)Dbv;
    UCHAR lo = (UCHAR)(hwBrt & 0xFFu);
    UCHAR hi = (UCHAR)((hwBrt >> 8) & 0x0Fu);
    BOOLEAN ok = TRUE;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_BacklightLockInit) return FALSE;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    if (!g_SyHwReady || (Dbv != 0u && InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0)) {
        KeReleaseMutex(&g_BacklightLock, FALSE);
        return FALSE;
    }
    if (g_SyMasterOk) {
        if (Dbv > 0u && !g_SyBoostOn) {
            (void)SyI2cWriteReg(&g_SyBusMaster, SY7758_I2C_ADDR, SY7758_REG_DEV_CTL, 0x85u);
        }
        if (!SyI2cWriteReg(&g_SyBusMaster, SY7758_I2C_ADDR, SY7758_REG_BRT_L, lo) ||
            !SyI2cWriteReg(&g_SyBusMaster, SY7758_I2C_ADDR, SY7758_REG_BRT_H, hi)) {
            ok = FALSE;
        }
        if (Dbv == 0u && g_SyBoostOn) {
            (void)SyI2cWriteReg(&g_SyBusMaster, SY7758_I2C_ADDR, SY7758_REG_DEV_CTL, 0x84u);
        }
    }
    if (g_SyFollowerOk) {
        if (Dbv > 0u && !g_SyBoostOn) {
            (void)SyI2cWriteReg(&g_SyBusFollower, SY7758_I2C_ADDR, SY7758_REG_DEV_CTL, 0x85u);
        }
        if (!SyI2cWriteReg(&g_SyBusFollower, SY7758_I2C_ADDR, SY7758_REG_BRT_L, lo) ||
            !SyI2cWriteReg(&g_SyBusFollower, SY7758_I2C_ADDR, SY7758_REG_BRT_H, hi)) {
            ok = FALSE;
        }
        if (Dbv == 0u && g_SyBoostOn) {
            (void)SyI2cWriteReg(&g_SyBusFollower, SY7758_I2C_ADDR, SY7758_REG_DEV_CTL, 0x84u);
        }
    }
    if (ok) {
        g_SyBoostOn = (Dbv > 0u) ? TRUE : FALSE;
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    return ok;
}

/* Smooth 12-bit perceptual ramp (~100 Hz while moving, 0% CPU when idle). */
#define BRIGHT_RAMP_TICK_100NS  (-80000LL) /* 8 ms sleep + ~1.7 ms I2C ~= 10 ms/step */
#define BRIGHT_RAMP_DIV         16         /* tau ~= 160 ms perceptual ease-out */
#define BRIGHT_RAMP_MAX_STEP    14         /* max 1.4%/tick (~140%/s) for snappy slider response */

static KSTART_ROUTINE DispBrightThread;
static VOID DispBrightThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_BrightKick, &g_BrightStop };
    LONG curU = -1;
    LONG lastHw = -1;
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        for (;;) {
            LONG target = InterlockedCompareExchange(&g_TargetDbv, 0, 0);
            LONG applied = InterlockedCompareExchange(&g_AppliedDbv, 0, 0);
            if (!g_DispStarted || target < 0 || target == applied) {
                break;
            }
            if (target != 0 && InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
                break;
            }
            /* Blank / unblank / uninitialized: apply immediately without ramping. */
            if (target == 0 || applied <= 0) {
                if (DispHwSetDbv((USHORT)target)) {
                    InterlockedExchange(&g_AppliedDbv, target);
                    lastHw = target;
                    curU = (target > 0) ? (LONG)Sy7758HwToUnits((ULONG)target) : -1;
                } else {
                    break;
                }
                continue;
            }

            if (applied != lastHw || curU < 0) {
                curU = (LONG)Sy7758HwToUnits((ULONG)applied);
                lastHw = applied;
            }
            LONG targetU = (LONG)Sy7758HwToUnits((ULONG)target);
            LONG diff = targetU - curU;
            LONG nextHw;
            if (diff == 0) {
                nextHw = target;
            } else {
                LONG step = diff / BRIGHT_RAMP_DIV;
                if (step == 0) {
                    step = (diff > 0) ? 1 : -1;
                } else if (step > BRIGHT_RAMP_MAX_STEP) {
                    step = BRIGHT_RAMP_MAX_STEP;
                } else if (step < -BRIGHT_RAMP_MAX_STEP) {
                    step = -BRIGHT_RAMP_MAX_STEP;
                }
                curU += step;
                nextHw = (curU == targetU) ? target : (LONG)Sy7758UnitsToHw((ULONG)curU);
            }

            if (nextHw != applied) {
                if (DispHwSetDbv((USHORT)nextHw)) {
                    InterlockedExchange(&g_AppliedDbv, nextHw);
                    lastHw = nextHw;
                } else {
                    break;
                }
            }
            if (nextHw == InterlockedCompareExchange(&g_TargetDbv, 0, 0)) {
                break;
            }

            LARGE_INTEGER delay;
            delay.QuadPart = BRIGHT_RAMP_TICK_100NS;
            if (KeWaitForSingleObject(&g_BrightStop, Executive, KernelMode, FALSE, &delay) == STATUS_WAIT_0) {
                PsTerminateSystemThread(STATUS_SUCCESS);
            }
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DispKickScanout(VOID)
{
    static ULONG s_ScaledKickLog = 0u;
    if (InterlockedCompareExchange(&g_FlipScaled, 0, 0) != 0) {
        InterlockedIncrement(&g_DiagKick);
        if (s_ScaledKickLog < 32u) {
            s_ScaledKickLog++;
            LogPrint("disp: DIAG KICK scaled pending irql=%u thread=%p\n",
                     KeGetCurrentIrql(), KeGetCurrentThread());
        }
    }
    if (!g_DispStarted) {
        return;
    }
    InterlockedExchange(&g_ScanPending, 1);
    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanKickEvent, IO_VIDEO_INCREMENT, FALSE);
    } else {
        EngKickScanout();
    }
}

static KSTART_ROUTINE DispScanThread;
static VOID DispScanThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_ScanKickEvent, &g_ScanStopEvent };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        while (InterlockedExchange(&g_ScanPending, 0) != 0) {
            if (!g_DispStarted) {
                break;
            }
            DispScanoutWork();
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static KDEFERRED_ROUTINE ScanDpc;
static VOID ScanDpc(PKDPC Dpc, PVOID Ctx, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);

    if (g_DispStarted) {
        DispKickScanout();
    }
}

static VOID DispRecordCommittedFlip(PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId,
                                    BOOLEAN HwAddrChanged, ULONG FrameBeforeFlush,
                                    ULONG CtlFlushBefore, BOOLEAN HwCheck)
{
    /* Before recording a newer flip N+1, check if the previous pending flip N already
     * latched at hardware VBlank between the last software VSync tick and now.
     * Promoting N immediately prevents PresentId starvation during continuous 120 Hz
     * flips that arrive out-of-phase with the software VSync timer. */
    {
        LONG prevSeq = InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&g_MpoFlushFrameCount, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&g_MpoFlushNeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, g_ActiveFlushMask, FrameBeforeFlush, prevFrame, 0)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&g_MpoCommittedPresentId, 0, 0);
                PHYSICAL_ADDRESS prevCommAddr = g_CommittedFlipAddr;
                if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, prevSeq) == prevSeq) {
                    if (prevCommId != 0LL) {
                        InterlockedExchange64(&g_MpoLatchedPresentId, prevCommId);
                    }
                    g_LatchedFlipAddr = prevCommAddr;
                    InterlockedExchange(&g_MpoPendingTicks, 0);
                }
            }
        }
    }

    g_CommittedFlipAddr = PrimaryAddr;
    if (PresentId != 0ULL) {
        InterlockedExchange64(&g_MpoCommittedPresentId, (LONG64)PresentId);
    }
    if (HwAddrChanged) {
        LONG seq = InterlockedIncrement(&g_MpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_MpoSeqGen);
        }
        InterlockedExchange(&g_MpoFlushFrameCount, (LONG)FrameBeforeFlush);
        InterlockedExchange(&g_MpoFlushNeedsHwCheck, HwCheck ? 1 : 0);
        InterlockedExchange(&g_MpoPendingTicks, 0);
        KeMemoryBarrier();
        InterlockedExchange(&g_MpoFlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0) == 0) {
        g_LatchedFlipAddr = PrimaryAddr;
        if (PresentId != 0ULL) {
            InterlockedExchange64(&g_MpoLatchedPresentId, (LONG64)PresentId);
        }
    }
}

static BOOLEAN VsyncNotifyRoutine(PVOID Ctx)
{
    DXGKARGCB_NOTIFY_INTERRUPT_DATA d;
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 mpoInfo[4];
    LONG flushSeq;
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || g_DispDxgk.DeviceHandle == NULL) {
        return FALSE;
    }
    InterlockedExchange64(&g_LastVsyncQpc, KeQueryPerformanceCounter(NULL).QuadPart);

    /* Promote Committed -> Hardware-Latched ONLY after DPU9 VBlank actually latches
     * DPU_CTL_FLUSH (or INTF_1 frame counter advances), preventing DWM from overwriting
     * the active front buffer on an early software VSync timer tick or deferred fence wait. */
    flushSeq = InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0);
    if (flushSeq != 0) {
        BOOLEAN latched = TRUE;
        LONG ticks = InterlockedIncrement(&g_MpoPendingTicks);
        if (InterlockedCompareExchange(&g_MpoFlushNeedsHwCheck, 0, 0) != 0 &&
            g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
            InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
            IsG116GateOpenQuiet(g_DispCcVa)) {
            ULONG ctlFlush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
            ULONG curFrame = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
            ULONG flipFrame = (ULONG)InterlockedCompareExchange(&g_MpoFlushFrameCount, 0, 0);
            latched = a740_dpu_is_flip_latched(ctlFlush, g_ActiveFlushMask, curFrame, flipFrame, ticks) ? TRUE : FALSE;
        }
        if (latched) {
            LONG64 commId = InterlockedCompareExchange64(&g_MpoCommittedPresentId, 0, 0);
            PHYSICAL_ADDRESS commAddr = g_CommittedFlipAddr;
            if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, flushSeq) == flushSeq) {
                InterlockedExchange64(&g_MpoLatchedPresentId, commId);
                g_LatchedFlipAddr = commAddr;
                InterlockedExchange(&g_MpoPendingTicks, 0);
            }
        } else {
            InterlockedIncrement(&g_VsyncUnlatched);
        }
    }

    RtlZeroMemory(&d, sizeof(d));
    if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
        LONG cnt = InterlockedCompareExchange(&g_MpoPlaneCount, 0, 0);
        ULONGLONG latchedId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoLatchedPresentId, 0, 0);
        if (cnt < 1) cnt = 1;
        if (cnt > 4) cnt = 4;
        RtlZeroMemory(mpoInfo, sizeof(mpoInfo));
        for (LONG i = 0; i < cnt; i++) {
            mpoInfo[i].LayerIndex = (DWORD)g_MpoLayerIds[i];
            mpoInfo[i].PresentId = (i == 0) ? latchedId : g_MpoPresentIds[i];
            mpoInfo[i].Flags.Value = 0u;
        }
        d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        d.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 0;
        d.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        d.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = (UINT)cnt;
        d.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = mpoInfo;
        d.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency = 19200000ULL;
        d.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = HwReady() ? HwTimestamp() : (ULONGLONG)g_LastVsyncQpc;
    } else {
        d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
        d.CrtcVsync.VidPnTargetId = 0;
        d.CrtcVsync.PhysicalAddress = (g_LatchedFlipAddr.QuadPart != 0) ? g_LatchedFlipAddr
                                    : ((g_CommittedFlipAddr.QuadPart != 0) ? g_CommittedFlipAddr : g_FlipAddr);
    }
    g_DispDxgk.DxgkCbNotifyInterrupt(g_DispDxgk.DeviceHandle, &d);
    g_DispDxgk.DxgkCbQueueDpc(g_DispDxgk.DeviceHandle);
    return TRUE;
}

static LONGLONG DispComputeNextVsyncDelay100ns(LONG Hz, BOOLEAN InitialSnap)
{
    LONGLONG basePeriod = (Hz >= 24) ? ((10000000LL + (LONGLONG)Hz / 2LL) / (LONGLONG)Hz) : 83333LL;

    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG vtotal = g_IntfVtotal;
        ULONG vAct = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
        if (vtotal > vAct && vtotal <= 12000u) {
            ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (curLine < vtotal) {
                /* Lock software VSync to line 200 inside VBP (vpw=2 + vbp=232 -> active starts at 234). */
                const ULONG targetLine = 200u;
                if (InitialSnap) {
                    ULONG linesRem = (curLine < targetLine)
                                   ? (targetLine - curLine)
                                   : (vtotal - curLine + targetLine);
                    if (linesRem < (vtotal / 4u)) {
                        linesRem += vtotal;
                    }
                    return ((LONGLONG)linesRem * basePeriod) / (LONGLONG)vtotal;
                }
                LONG errLines = (LONG)curLine - (LONG)targetLine;
                LONG halfV = (LONG)(vtotal / 2u);
                if (errLines > halfV) errLines -= (LONG)vtotal;
                if (errLines < -halfV) errLines += (LONG)vtotal;
                LONGLONG err100ns = ((LONGLONG)errLines * basePeriod) / (LONGLONG)vtotal;
                LONGLONG corr = err100ns / 2LL; /* smooth K=0.5 proportional phase lock */
                LONGLONG maxCorr = basePeriod / 12LL; /* +/-8.3% max slew */
                if (corr > maxCorr) corr = maxCorr;
                if (corr < -maxCorr) corr = -maxCorr;
                return basePeriod - corr;
            }
        }
    }
    return basePeriod;
}

static EXT_CALLBACK VsyncTimerCb;
static VOID VsyncTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    BOOLEAN ret = FALSE;
    KIRQL irql;
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) == 0) {
        return;
    }
    if (g_DispDxgk.DxgkCbSynchronizeExecution != NULL) {
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(
            g_DispDxgk.DeviceHandle, VsyncNotifyRoutine, NULL, 0, &ret);
    }
    /* Re-arm one-shot high-res timer phase-locked to hardware DPU9 INTF_1 VBlank */
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_VsyncTimer != NULL && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
        EXT_SET_PARAMETERS params;
        LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
        LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz, FALSE);
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static volatile LONG g_DispLowPower = 0;
static PVOID g_DispPowerCbReg = NULL;
/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} */
static const GUID kDispGuidConsoleDisplayState = {
    0x6fe69556u, 0x704au, 0x47a0u,
    { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};
static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context);

static VOID DispProbeMdpPipesAndIntf(VOID)
{
    g_DirectFlipCount = 0;
    g_LastDirectPa = 0;
    g_ZeroCopyHwVerified = FALSE;
    g_OrigUnpackValid = FALSE;
    g_ScanPipeCount = 0u;
    g_IntfTimingValid = FALSE;
    /* Auto-discover ALL active DPU 10.0 SSPP pipes & CTL_n carrying ABL splash FB
     * (on TB710FU: 4 pipes VIG0..VIG3 all sharing fbPa=0xD5100000 with SRC_XY=0/800/1600/2400) */
    if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
        static const ULONG kPipeOff[8] = {
            DPU_SSPP_VIG0_OFFSET, DPU_SSPP_VIG1_OFFSET,
            DPU_SSPP_VIG2_OFFSET, DPU_SSPP_VIG3_OFFSET,
            DPU_SSPP_DMA0_OFFSET, DPU_SSPP_DMA0_OFFSET + DPU_SSPP_STRIDE,
            DPU_SSPP_DMA0_OFFSET + 2u * DPU_SSPP_STRIDE, DPU_SSPP_DMA0_OFFSET + 3u * DPU_SSPP_STRIDE
        };
        static const ULONG kPipeFlush[8] = {
            DPU_FLUSH_VIG0, DPU_FLUSH_VIG1, DPU_FLUSH_VIG2, DPU_FLUSH_VIG3,
            DPU_FLUSH_DMA0, DPU_FLUSH_DMA1, DPU_FLUSH_DMA2, DPU_FLUSH_DMA3
        };
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        ULONG rightFbPa = fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u);
        ULONG flushMask = 0u, ctlOff = 0u, fetchAct = 0u;
        for (ULONG c = 0u; c < DPU_CTL_COUNT; c++) {
            ULONG off = DPU_CTL0_OFFSET + c * DPU_CTL_STRIDE;
            if (MmioR32(g_MdpVa, off + DPU_CTL_INTF_ACTIVE) != 0u) {
                ctlOff = off;
                fetchAct = MmioR32(g_MdpVa, off + 0x0FCu); /* CTL_FETCH_PIPE_ACTIVE */
                break;
            }
        }
        for (ULONG p = 0u; p < 8u; p++) {
            ULONG a = MmioR32(g_MdpVa, kPipeOff[p] + DPU_SSPP_SRC0_ADDR);
            ULONG sz = MmioR32(g_MdpVa, kPipeOff[p] + 0x00u);   /* SSPP_SRC_SIZE */
            ULONG xy = MmioR32(g_MdpVa, kPipeOff[p] + 0x08u);   /* SSPP_SRC_XY */
            ULONG mr = MmioR32(g_MdpVa, kPipeOff[p] + 0x170u);  /* SSPP_MULTIRECT_OPMODE */
            if (a != 0u) {
                LogPrint("disp: DPU10 pipe[%u]@0x%x src0=0x%x sz=0x%x xy=0x%x mr=0x%x\n",
                         p, kPipeOff[p], a, sz, xy, mr);
            }
            if ((a == fbPa || a == rightFbPa) && g_ScanPipeCount < DPU_MAX_SCAN_PIPES) {
                ULONG idx = g_ScanPipeCount++;
                ULONG unp = MmioR32(g_MdpVa, kPipeOff[p] + DPU_SSPP_SRC_UNPACK_PATTERN);
                TB710_PIPE_SAVED_CFG *save = &g_PipeSavedCfg[idx];
                g_ScanPipeOff[idx] = kPipeOff[p];
                g_ScanPipeRightSplit[idx] = (a == rightFbPa && rightFbPa != fbPa) ? TRUE : FALSE;
                g_OrigPipeUnpack[idx] = unp;
                g_CurPipeUnpack[idx] = unp;
                save->SrcSize = sz;
                save->SrcXY = xy;
                save->OutSize = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_OUT_SIZE);
                save->OutXY = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_OUT_XY);
                save->SrcFormat = MmioR32(g_MdpVa, kPipeOff[p] + DPU_SSPP_SRC_FORMAT);
                save->SrcOpMode = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_SRC_OP_MODE);
                save->Src1Addr = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_SRC1_ADDR);
                save->Src2Addr = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_SRC2_ADDR);
                save->Src3Addr = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_SRC3_ADDR);
                save->YStride1 = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_SRC_YSTRIDE1);
                save->Decimation = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_DECIMATION);
                save->Multirect = mr;
                save->PeC0LR = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C0_LR);
                save->PeC0TB = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C0_TB);
                save->PeC0Req = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C0_REQ);
                save->PeC1C2LR = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C1C2_LR);
                save->PeC1C2TB = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C1C2_TB);
                save->PeC1C2Req = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C1C2_REQ);
                save->PeC3LR = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C3_LR);
                save->PeC3TB = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C3_TB);
                save->PeC3Req = MmioR32(g_MdpVa, kPipeOff[p] + TB710_SSPP_PE_C3_REQ);
                save->QseedOpMode = MmioR32(g_MdpVa, kPipeOff[p] + TB710_QSEED_BASE + TB710_QSEED_OP_MODE);
                {
                    ULONG qver = MmioR32(g_MdpVa, kPipeOff[p] + TB710_QSEED_BASE + TB710_QSEED_HW_VERSION);
                    LogPrint("disp: DIAG pipe[%u]@0x%x src0=0x%x src=0x%08x srcxy=0x%08x "
                             "out=0x%08x outxy=0x%08x fmt=0x%08x op=0x%08x unpack=0x%08x mr=0x%08x "
                             "qseed=0x%08x qop=0x%08x\n",
                             p, kPipeOff[p], a, save->SrcSize, save->SrcXY,
                             save->OutSize, save->OutXY, save->SrcFormat, save->SrcOpMode,
                             unp, save->Multirect, qver, save->QseedOpMode);
                }
                flushMask |= kPipeFlush[p];
            }
        }
        if (g_ScanPipeCount > 0u && ctlOff != 0u) {
            g_OrigUnpackValid = TRUE;
            g_PipeSavedCfgValid = TRUE;
            g_ActiveCtlOff = ctlOff;
            g_ActiveFlushMask = flushMask;
            g_ZeroCopyHwVerified = TRUE;
            g_MdssSmmuAttempted = FALSE;
            g_MdssSmmuActive = FALSE;
            LogPrint("disp: DPU10 %u pipes discovered flush=0x%08x ctl=0x%x fetch=0x%x unpack0=0x%08x zeroCopy=deferred\n",
                     g_ScanPipeCount, flushMask, ctlOff, fetchAct, g_OrigPipeUnpack[0]);
            {
                ULONG l0 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_LAYER0);
                ULONG l1 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_LAYER1);
                ULONG e0 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT0);
                ULONG e1 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT1);
                ULONG e20 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT2_0);
                ULONG e21 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT2_1);
                ULONG e30 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT3_0);
                ULONG e31 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT3_1);
                ULONG e40 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT4_0);
                ULONG e41 = MmioR32(g_MdpVa, ctlOff + TB710_DIAG_CTL_EXT4_1);
                LogPrint("disp: DIAG CTL@0x%x layer=0x%08x/0x%08x ext=0x%08x/0x%08x "
                         "ext2=0x%08x/0x%08x ext3=0x%08x/0x%08x ext4=0x%08x/0x%08x\n",
                         ctlOff, l0, l1, e0, e1, e20, e21, e30, e31, e40, e41);
            }
            {
                ULONG lm0op = MmioR32(g_MdpVa, TB710_DIAG_LM0_OFF + TB710_DIAG_LM_OP_MODE);
                ULONG lm0out = MmioR32(g_MdpVa, TB710_DIAG_LM0_OFF + TB710_DIAG_LM_OUT_SIZE);
                ULONG lm1op = MmioR32(g_MdpVa, TB710_DIAG_LM1_OFF + TB710_DIAG_LM_OP_MODE);
                ULONG lm1out = MmioR32(g_MdpVa, TB710_DIAG_LM1_OFF + TB710_DIAG_LM_OUT_SIZE);
                LogPrint("disp: DIAG LM0 op=0x%08x out=0x%08x LM1 op=0x%08x out=0x%08x\n",
                         lm0op, lm0out, lm1op, lm1out);
            }
        } else {
            LogPrint("disp: DPU10 probe fb=0x%x -> pipes=%u ctl=0x%x fetch=0x%x (using safe copy)\n",
                     fbPa, g_ScanPipeCount, ctlOff, fetchAct);
        }
        /* Probe live DPU10 INTF_1 (DSI0) timing engine for hardware VSync PLL + VFP refresh switching */
        {
            ULONG en = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN);
            ULONG hsync = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL);
            ULONG vper = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_VSYNC_PERIOD_F0);
            ULONG htotal = (hsync >> 16) & 0xFFFFu;
            ULONG vtotal = (htotal >= 300u && htotal <= 8000u) ? (vper / htotal) : 0u;
            if ((en & 1u) != 0u && vtotal > TB710_FB_HEIGHT && vtotal <= 12000u) {
                MmioW32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_LINE_CNT_EN, 1u);
                ULONG lcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
                ULONG fcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
                static const ULONG kIntf[2] = { DPU_INTF1_OFFSET, DPU_INTF2_OFFSET };
                for (ULONG ii = 0u; ii < 2u; ii++) {
                    ULONG cfg = MmioR32(g_MdpVa, kIntf[ii] + DPU_INTF_CONFIG_REG);
                    ULONG hs  = MmioR32(g_MdpVa, kIntf[ii] + DPU_INTF_HSYNC_CTL);
                    ULONG ht  = (hs >> 16) & 0xFFFFu;
                    ULONG vp  = MmioR32(g_MdpVa, kIntf[ii] + DPU_INTF_VSYNC_PERIOD_F0);
                    ULONG fs  = MmioR32(g_MdpVa, kIntf[ii] + DPU_INTF_PROG_FETCH_START);
                    g_IntfHpw[ii] = (hs & 0xFFFFu) ? (hs & 0xFFFFu) : 8u;
                    if ((cfg & 0x80000000u) != 0u && vp > fs && ht >= 300u) {
                        g_IntfFetchEnabled[ii] = TRUE;
                        g_IntfFetchDelta[ii]   = vp - fs;
                        g_IntfFetchLines[ii]   = (vp - fs + ht / 2u) / ht;
                    } else {
                        g_IntfFetchEnabled[ii] = FALSE;
                        g_IntfFetchDelta[ii]   = 0u;
                        g_IntfFetchLines[ii]   = 25u;
                    }
                }
                g_IntfVtotal = vtotal;
                g_IntfTimingValid = TRUE;
                g_HwPanelHz = 120u;
                LogPrint("disp: DPU10 INTF1 LIVE en=%u htotal=%u vtotal=%u line=%u frame=%u fetchDelta=%u/%u (PLL active)\n",
                         en, htotal, vtotal, lcnt, fcnt, g_IntfFetchDelta[0], g_IntfFetchDelta[1]);
                LogPrint("disp: INTF1 cfg=0x%x cfg2=0x%x hsync=0x%x vper=%u vpw=%u dv=%u..%u av=%u..%u dh=0x%x ddh=0x%x fetch=%u\n",
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_CONFIG_REG),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_CONFIG2_REG),
                         hsync, vper,
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_VSYNC_PW_F0),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_DISP_V_START_F0),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_DISP_V_END_F0),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_ACT_V_START_F0),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_ACT_V_END_F0),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_DISP_HCTL),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_DISP_DATA_HCTL),
                         MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_PROG_FETCH_START));
                LogPrint("disp: DISP_CC esc0=0x%x esc1=0x%x pclk0=0x%x pclk1=0x%x byte0=0x%x byte1=0x%x\n",
                         MmioR32(g_DispCcVa, SHENG_CC_ESC0_CBCR),
                         MmioR32(g_DispCcVa, SHENG_CC_ESC1_CBCR),
                         MmioR32(g_DispCcVa, SHENG_CC_PCLK0_CBCR),
                         MmioR32(g_DispCcVa, SHENG_CC_PCLK1_CBCR),
                         MmioR32(g_DispCcVa, SHENG_CC_BYTE0_CBCR),
                         MmioR32(g_DispCcVa, SHENG_CC_BYTE1_CBCR));
                if (g_Dsi0Va != NULL) {
                    LogPrint("disp: DSI0 LIVE ctrl=0x%x st=0x%x fifo=0x%x vid=0x%x actH=0x%x actV=0x%x tot=0x%x dma=0x%x trig=0x%x clk=0x%x sched=0x%x db=0x%x cmdPa=0x%llx\n",
                             MmioR32(g_Dsi0Va, DSI_REG_CTRL),
                             MmioR32(g_Dsi0Va, DSI_REG_STATUS0),
                             MmioR32(g_Dsi0Va, DSI_REG_FIFO_STATUS),
                             MmioR32(g_Dsi0Va, DSI_REG_VID_MODE_CTRL),
                             MmioR32(g_Dsi0Va, DSI_REG_ACTIVE_H),
                             MmioR32(g_Dsi0Va, DSI_REG_ACTIVE_V),
                             MmioR32(g_Dsi0Va, DSI_REG_TOTAL),
                             MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL),
                             MmioR32(g_Dsi0Va, DSI_REG_TRIG_CTRL),
                             MmioR32(g_Dsi0Va, DSI_REG_CLK_CTRL),
                             MmioR32(g_Dsi0Va, DSI_REG_DMA_SCHED_CTRL),
                             MmioR32(g_Dsi0Va, DSI_REG_TIMING_DB_MODE),
                             g_DsiCmdPa);
                }
                if (g_Dsi1Va != NULL) {
                    LogPrint("disp: DSI1 LIVE ctrl=0x%x st=0x%x fifo=0x%x vid=0x%x actH=0x%x actV=0x%x tot=0x%x dma=0x%x trig=0x%x clk=0x%x sched=0x%x db=0x%x\n",
                             MmioR32(g_Dsi1Va, DSI_REG_CTRL),
                             MmioR32(g_Dsi1Va, DSI_REG_STATUS0),
                             MmioR32(g_Dsi1Va, DSI_REG_FIFO_STATUS),
                             MmioR32(g_Dsi1Va, DSI_REG_VID_MODE_CTRL),
                             MmioR32(g_Dsi1Va, DSI_REG_ACTIVE_H),
                             MmioR32(g_Dsi1Va, DSI_REG_ACTIVE_V),
                             MmioR32(g_Dsi1Va, DSI_REG_TOTAL),
                             MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL),
                             MmioR32(g_Dsi1Va, DSI_REG_TRIG_CTRL),
                             MmioR32(g_Dsi1Va, DSI_REG_CLK_CTRL),
                             MmioR32(g_Dsi1Va, DSI_REG_DMA_SCHED_CTRL),
                             MmioR32(g_Dsi1Va, DSI_REG_TIMING_DB_MODE));
                }
            } else {
                g_IntfTimingValid = FALSE;
                LogPrint("disp: DPU10 INTF1 probe en=%u hsync=0x%x vper=0x%x htotal=%u vtotal=%u\n",
                         en, hsync, vper, htotal, vtotal);
            }
        }
    }
    LogPrint("disp: TB710FU zero-copy MDP direct scanout mapped mdp=%p cc=%p verified=%u pipes=%u\n",
             g_MdpVa, g_DispCcVa, g_ZeroCopyHwVerified ? 1u : 0u, g_ScanPipeCount);
}

NTSTATUS DispStart(PDXGKRNL_INTERFACE Dxgk)
{
    NTSTATUS st;

    if (Dxgk == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlCopyMemory(&g_DispDxgk, Dxgk, sizeof(g_DispDxgk));
    if (!g_ScanLockInit) {
        KeInitializeMutex(&g_ScanLock, 0);
        g_ScanLockInit = TRUE;
    }
    if (!g_BacklightLockInit) {
        KeInitializeMutex(&g_BacklightLock, 0);
        g_BacklightLockInit = TRUE;
    }
    KeInitializeSpinLock(&g_VsyncLock);
    KeInitializeSpinLock(&g_DirectFlipLock);
    g_LutActive = FALSE;
    RtlZeroMemory(&g_PostInfo, sizeof(g_PostInfo));

    if (g_DispDxgk.DxgkCbAcquirePostDisplayOwnership != NULL) {
        st = g_DispDxgk.DxgkCbAcquirePostDisplayOwnership(g_DispDxgk.DeviceHandle, &g_PostInfo);
        LogPrint("disp: AcquirePostDisplayOwnership -> %08x (%ux%u pitch=%u pa=0x%llx fmt=%u)\n",
                 st, g_PostInfo.Width, g_PostInfo.Height, g_PostInfo.Pitch,
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_PostInfo.ColorFormat);
    }
    if (g_PostInfo.Width == 0 || g_PostInfo.Height == 0) {
        g_PostInfo.Width = TB710_FB_WIDTH;
        g_PostInfo.Height = TB710_FB_HEIGHT;
    }
    if (g_PostInfo.Pitch < g_PostInfo.Width * 4u) {
        g_PostInfo.Pitch = g_PostInfo.Width * 4u;
    }
    if (g_PostInfo.ColorFormat == D3DDDIFMT_UNKNOWN) {
        g_PostInfo.ColorFormat = D3DDDIFMT_X8R8G8B8;
    }
    if (g_PostInfo.PhysicAddress.QuadPart == 0) {
        g_PostInfo.PhysicAddress.QuadPart = (LONGLONG)TB710_FB_PA_DEFAULT;
    }
    if (g_PostInfo.PhysicAddress.QuadPart != (LONGLONG)TB710_FB_PA_DEFAULT) {
        LogPrint("disp: WARNING post FB pa=0x%llx != expected 0x%llx\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)TB710_FB_PA_DEFAULT);
    }
    g_PostInfo.TargetId = 0;
    g_PostInfo.AcpiId = 0;

    g_FbBytes = (SIZE_T)g_PostInfo.Pitch * (SIZE_T)g_PostInfo.Height;
    g_FbVa = MmMapIoSpaceEx(g_PostInfo.PhysicAddress, g_FbBytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (g_FbVa == NULL) {
        LogPrint("disp: MmMapIoSpaceEx(0x%llx, %llu) failed!\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)g_FbBytes);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    g_ShadowVa = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, g_FbBytes, A740_POOL_TAG);
    g_ShadowDirty = TRUE;
    {
        PHYSICAL_ADDRESS mdpPa, ccPa, dsi0Pa, dsi1Pa;
        mdpPa.QuadPart  = (LONGLONG)MDP_BASE_PA;
        ccPa.QuadPart   = (LONGLONG)DISP_CC_BASE_PA;
        dsi0Pa.QuadPart = (LONGLONG)TB710_PA_DSI0;
        dsi1Pa.QuadPart = (LONGLONG)TB710_PA_DSI1;
        g_MdpVa    = (volatile UCHAR *)MmMapIoSpaceEx(mdpPa, MDP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_DispCcVa = (volatile UCHAR *)MmMapIoSpaceEx(ccPa, DISP_CC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_Dsi0Va   = (volatile UCHAR *)MmMapIoSpaceEx(dsi0Pa, TB710_SZ_DSI, PAGE_READWRITE | PAGE_NOCACHE);
        g_Dsi1Va   = (volatile UCHAR *)MmMapIoSpaceEx(dsi1Pa, TB710_SZ_DSI, PAGE_READWRITE | PAGE_NOCACHE);
        {
            PHYSICAL_ADDRESS lowA, highA, boundA;
            lowA.QuadPart = 0LL;
            highA.QuadPart = 0xFFFFFFFFLL;
            boundA.QuadPart = 0LL;
            g_DsiCmdVa = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(
                PAGE_SIZE, lowA, highA, boundA, MmNonCached);
            g_DsiCmdPa = (g_DsiCmdVa != NULL) ? (ULONGLONG)MmGetPhysicalAddress(g_DsiCmdVa).QuadPart : 0ULL;
        }
        InterlockedExchange(&g_DfpsInProgress, 0);
        InterlockedExchange64(&g_DfpsStartQpc, 0);
        InterlockedExchange64(&g_ModeSwitchHoldUntilQpc, 0);
        InterlockedExchange(&g_ModeSwitchSkippedFrames, 0);
        g_DispHibernated = FALSE;
        DispProbeMdpPipesAndIntf();
    }

    g_FlipAlloc = NULL;
    g_FlipAddr.QuadPart = 0;
    g_CommittedFlipAddr.QuadPart = 0;
    g_LatchedFlipAddr.QuadPart = 0;
    g_MpoActive = 0;
    g_MpoPlaneCount = 0;
    g_MpoPendingPresentId = 0;
    g_MpoCommittedPresentId = 0;
    g_MpoLatchedPresentId = 0;
    g_MpoFlushPendingSeq = 0;
    g_MpoPendingTicks = 0;
    g_MpoFlushFrameCount = 0;
    g_MpoFlushNeedsHwCheck = 0;
    g_VsyncEnabled = 0;
    g_TargetHz = 120;
    g_HwPanelHz = 0;
    g_ScanCount = 0;
    g_ScanWinCount = 0;
    g_ScanUsSum = 0;
    g_ScanUsMax = 0;
    g_ScanRowsSum = 0;
    g_FlipCount = 0;
    g_FlipGen = 0;
    g_FlipGenDone = 0;
    g_FlipFence = 0;
    g_VsyncUnlatched = 0;
    g_ScanWaitCount = 0;
    g_ScanWaitUsSum = 0;
    g_ScanWaitUsMax = 0;
    g_FlushLineMin = 9999;
    g_FlushLineMax = 0;
    g_FastDirectFlips = 0;
    g_SlowDirectFlips = 0;
    g_FastSpinHits = 0;
    g_FastMissFence = 0;
    g_FastMissBusy = 0;
    g_FastMissState = 0;
    g_FastIrqlPass = 0;
    g_FastIrqlDisp = 0;
    g_FastIrqlDirql = 0;
    g_LastVsyncQpc = 0;
    g_TargetDbv = -1;
    g_AppliedDbv = -1;
    g_ScanPending = 0;

    g_VsyncTimer = ExAllocateTimer(VsyncTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    if (g_VsyncTimer == NULL) {
        LogPrint("disp: ExAllocateTimer(EX_TIMER_HIGH_RESOLUTION) failed!\n");
        if (g_ShadowVa != NULL) {
            ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
            g_ShadowVa = NULL;
        }
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    KeInitializeDpc(&g_ScanDpc, ScanDpc, NULL);
    g_DispStarted = TRUE;

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_ScanKickEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_ScanStopEvent, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispScanThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_ScanThread, NULL))) {
                g_ScanThread = NULL;
                KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_BrightKick, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_BrightStop, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispBrightThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_BrightThread, NULL))) {
                g_BrightThread = NULL;
                KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    g_HwPanelHz = 120u;
    Sy7758InitHardware();

    InterlockedExchange(&g_DispLowPower, 0);
    if (g_DispPowerCbReg == NULL) {
        NTSTATUS pst = PoRegisterPowerSettingCallback(
            NULL, &kDispGuidConsoleDisplayState, DispConsoleDisplayCb, NULL, &g_DispPowerCbReg);
        LogPrint("disp: PoRegisterPowerSettingCallback(CONSOLE_DISPLAY_STATE) -> 0x%08x\n", pst);
    }

    LogPrint("disp: started %ux%u @ %uHz (fb=0x%llx->%p shadow=%p bytes=%llu hiResVsync=1 scanThread=%u brightAsync=1 sy7758=%u)\n",
             g_PostInfo.Width, g_PostInfo.Height,
             g_HwPanelHz ? g_HwPanelHz : 120u,
             (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_FbVa, g_ShadowVa, (ULONGLONG)g_FbBytes,
             (g_ScanThread != NULL) ? 1u : 0u, g_SyHwReady ? 1u : 0u);
    return STATUS_SUCCESS;
}

VOID DispDiagTdrState(CHAR *Buf, SIZE_T BufSize)
{
    if (Buf == NULL || BufSize == 0u) {
        return;
    }
    (void)RtlStringCbPrintfA(Buf, BufSize,
        "D qk=%ld en=%ld bl=%ld lk=%ld zc=%ld zr=%ld qe=%ld qo=%ld fb=%ld sp=%ld "
        "zj=%ld zR=%ld qj=%ld qR=%ld qs=%ld zcv=%u lut=%u blk=%ld gen=%ld/%ld",
        InterlockedCompareExchange(&g_DiagKick, 0, 0),
        InterlockedCompareExchange(&g_DiagEntry, 0, 0),
        InterlockedCompareExchange(&g_DiagBlank, 0, 0),
        InterlockedCompareExchange(&g_DiagLocked, 0, 0),
        InterlockedCompareExchange(&g_DiagZcall, 0, 0),
        InterlockedCompareExchange(&g_DiagZret, 0, 0),
        InterlockedCompareExchange(&g_DiagQenter, 0, 0),
        InterlockedCompareExchange(&g_DiagQok, 0, 0),
        InterlockedCompareExchange(&g_DiagFallback, 0, 0),
        InterlockedCompareExchange(&g_DiagSuperseded, 0, 0),
        InterlockedCompareExchange(&g_DiagZrej, 0, 0),
        InterlockedCompareExchange(&g_DiagZreason, 0, 0),
        InterlockedCompareExchange(&g_DiagQrej, 0, 0),
        InterlockedCompareExchange(&g_DiagQreason, 0, 0),
        InterlockedCompareExchange(&g_QseedScaledActive, 0, 0),
        (ULONG)g_ZeroCopyHwVerified, (ULONG)g_LutActive,
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0),
        InterlockedCompareExchange(&g_FlipGen, 0, 0),
        InterlockedCompareExchange(&g_FlipGenDone, 0, 0));
}

VOID DispStop(VOID)
{
    KIRQL irql;
    PEX_TIMER vt = NULL;

    if (!g_DispStarted) {
        return;
    }
    if (g_DispPowerCbReg != NULL) {
        (void)PoUnregisterPowerSettingCallback(g_DispPowerCbReg);
        g_DispPowerCbReg = NULL;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    g_DispStarted = FALSE;
    InterlockedExchange(&g_VsyncEnabled, 0);
    vt = g_VsyncTimer;
    g_VsyncTimer = NULL;
    if (vt != NULL) {
        (void)ExCancelTimer(vt, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);

    if (vt != NULL) {
        (void)ExDeleteTimer(vt, TRUE, TRUE, NULL);
    }

    KeFlushQueuedDpcs();

    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_ScanThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_ScanThread);
        g_ScanThread = NULL;
    }

    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_BrightThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_BrightThread);
        g_BrightThread = NULL;
    }

    /* Final DPC barrier after all display threads have exited so g_ScanDpc can never survive unload. */
    KeFlushQueuedDpcs();

    (void)HwSetPowerFState(0u);
    DispHwPanelWake();
    if (!g_SyBoostOn && g_SyHwReady) {
        if (g_SyMasterOk)   (void)SyI2cWriteReg(&g_SyBusMaster,   SY7758_I2C_ADDR, SY7758_REG_DEV_CTL, 0x85u);
        if (g_SyFollowerOk) (void)SyI2cWriteReg(&g_SyBusFollower, SY7758_I2C_ADDR, SY7758_REG_DEV_CTL, 0x85u);
        g_SyBoostOn = TRUE;
    }

    Sy7758UnmapHardware();

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    g_FlipAlloc = NULL;
    g_LutActive = FALSE;
    if (g_ShadowVa != NULL) {
        ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
        g_ShadowVa = NULL;
    }
    if (g_FbVa != NULL) {
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
    }
    DispRestoreMdssSmmu();
    if (g_DsiCmdVa != NULL) {
        if (!g_DsiCmdStuck) {
            MmFreeContiguousMemorySpecifyCache(g_DsiCmdVa, PAGE_SIZE, MmNonCached);
        }
        g_DsiCmdVa = NULL;
        g_DsiCmdPa = 0ULL;
    }
    if (g_Dsi0Va != NULL) {
        MmUnmapIoSpace((PVOID)g_Dsi0Va, TB710_SZ_DSI);
        g_Dsi0Va = NULL;
    }
    if (g_Dsi1Va != NULL) {
        MmUnmapIoSpace((PVOID)g_Dsi1Va, TB710_SZ_DSI);
        g_Dsi1Va = NULL;
    }
    if (g_MdpVa != NULL) {
        MmUnmapIoSpace((PVOID)g_MdpVa, MDP_SIZE);
        g_MdpVa = NULL;
    }
    if (g_DispCcVa != NULL) {
        MmUnmapIoSpace((PVOID)g_DispCcVa, DISP_CC_SIZE);
        g_DispCcVa = NULL;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    LogPrint("disp: stopped\n");
}

VOID DispGetPostInfo(DXGK_DISPLAY_INFORMATION *Info)
{
    if (Info != NULL) {
        *Info = g_PostInfo;
    }
}

VOID DispAllocDestroyed(A740_ALLOCATION *Al)
{
    if (!g_DispStarted || Al == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (g_FlipAlloc == Al) {
        DispRevertToSplashFb();
        {
            LONG gen = InterlockedIncrement(&g_FlipGen);
            InterlockedExchange(&g_FlipFence, 0);
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL);
            InterlockedExchange(&g_FlipGenDone, gen);
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

VOID DispScanoutLock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    }
}

VOID DispScanoutUnlock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }
}

UINT DispGetRefreshHz(VOID)
{
    LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    return (hz >= 24 && hz <= 240) ? (UINT)hz : 120u;
}

D3DDDI_ROTATION DispGetSourceRotation(UINT SrcId)
{
    ULONG norm;

    UNREFERENCED_PARAMETER(SrcId);
    norm = a740_rot_normalize((ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0));
    if (norm >= 1u && norm <= 4u) {
        return (D3DDDI_ROTATION)norm;
    }
    return D3DDDI_ROTATION_IDENTITY;
}

VOID DispVsyncEnable(BOOLEAN Enable)
{
    KIRQL irql;

    if (!g_DispStarted) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_VsyncTimer != NULL) {
        InterlockedExchange(&g_VsyncEnabled, Enable ? 1 : 0);
        if (Enable) {
            EXT_SET_PARAMETERS params;
            LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
            LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz, TRUE);
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
        } else {
            (void)ExCancelTimer(g_VsyncTimer, NULL);
        }
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static VOID CopyRowWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
    }
}

static VOID CopyRowRgbaToBgra(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
        Dst[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
        Dst[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
        Dst[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
    }
}

static VOID CopyRowRgbaWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
    }
}

VOID DispPresentRects(A740_ALLOCATION *Dst, const UCHAR *DstPixels, const RECT *Rects, ULONG Count)
{
    ULONG i;
    ULONG dstPitch;

    if (!g_DispStarted || g_FbVa == NULL || Dst == NULL || DstPixels == NULL || Rects == NULL || Count == 0) {
        return;
    }
    if (Dst != g_FlipAlloc && !(Dst->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY)) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (g_LastDirectPa != 0ULL) {
        /* Zero-copy MDP direct scanout is active; ABL WC g_FbVa is not scanned out, so
         * avoid stalling DispScanThread on unused WC copies while keeping shadow dirty flag. */
        g_FlipAlloc = Dst;
        g_ShadowDirty = TRUE;
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }
    if (g_FbVa != NULL) {
        g_FlipAlloc = Dst;
        dstPitch = Dst->Desc.pitch ? Dst->Desc.pitch : g_PostInfo.Pitch;
        if (dstPitch >= 4u) {
            LONG maxW = (LONG)g_PostInfo.Width;
            LONG maxH = (LONG)g_PostInfo.Height;
            LONG pitchW = (LONG)(dstPitch / 4u);
            LONG sizeH = (LONG)(Dst->Size / dstPitch);
            if (Dst->Desc.width != 0 && (LONG)Dst->Desc.width < maxW) maxW = (LONG)Dst->Desc.width;
            if (Dst->Desc.height != 0 && (LONG)Dst->Desc.height < maxH) maxH = (LONG)Dst->Desc.height;
            if (pitchW < maxW) maxW = pitchW;
            if (sizeH < maxH) maxH = sizeH;

            for (i = 0; i < Count; i++) {
                RECT r = Rects[i];
                LONGLONG w;

                if (r.left < 0) r.left = 0;
                if (r.top < 0) r.top = 0;
                if (r.right > maxW) r.right = maxW;
                if (r.bottom > maxH) r.bottom = maxH;
                /* 64-bit: e.g. left = 1, right = INT32_MIN overflowed to a huge positive width */
                w = (LONGLONG)r.right - (LONGLONG)r.left;
                if (w <= 0 || r.bottom <= r.top) {
                    continue;
                }
                {
                    LONG y;
                    SIZE_T rectBytes = (SIZE_T)w * 4u;
                    BOOLEAN isRgba = (Dst->Desc.format == 32u);
                    if (isRgba != g_LastScanRgba) {
                        g_ShadowDirty = TRUE;
                        g_LastScanRgba = isRgba;
                    }
                    if (g_ShadowVa != NULL) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory(g_ShadowVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    }
                    if (isRgba) {
                        if (!g_LutActive) {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaToBgra((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                  (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                  (ULONG)w);
                            }
                        } else {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                   (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                   (ULONG)w);
                            }
                        }
                    } else if (!g_LutActive) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    } else {
                        for (y = r.top; y < r.bottom; y++) {
                            CopyRowWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                           (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                           (ULONG)w);
                        }
                    }
                }
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

static BOOLEAN DispComputeDirectScanoutPa(ULONGLONG MdlBasePa, ULONGLONG BoSize, BOOLEAN HasBo,
                                          ULONG BoOffset, ULONG SrcPitch, ULONG CopyH,
                                          ULONGLONG *OutBasePa, ULONGLONG *OutEndOff)
{
    ULONGLONG boOff = (ULONGLONG)BoOffset;
    ULONGLONG copyBytes = (ULONGLONG)SrcPitch * (ULONGLONG)CopyH;
    ULONGLONG endOff = boOff + copyBytes;

    if (copyBytes == 0ULL || endOff < boOff) {
        return FALSE;
    }
    if (HasBo) {
        if (endOff > BoSize) {
            return FALSE;
        }
    } else if (boOff != 0ULL) {
        return FALSE;
    }
    if (MdlBasePa == 0ULL || MdlBasePa > 0xFFFFFFFFULL ||
        boOff > (0xFFFFFFFFULL - MdlBasePa)) {
        return FALSE;
    }
    if (copyBytes > (0xFFFFFFFFULL - (MdlBasePa + boOff))) {
        return FALSE;
    }
    *OutBasePa = MdlBasePa + boOff;
    if (OutEndOff != NULL) {
        *OutEndOff = endOff;
    }
    return TRUE;
}

/*
 * QSEED4 1600x1000 -> 3200x2000 hardware upscale.
 *
 * The four boot-established VIG pipes each produce one 800x2000 quarter of
 * the native panel.  They already have the correct LM/CTL routing and output
 * rectangles; this path only reprograms their SSPP source rectangles and
 * QSEED4 scalers, leaving the panel timing and mixers untouched.
 *
 * Caller holds g_DirectFlipBusy.  All validation is done before any register
 * is written, so a rejected configuration leaves the native scanout intact.
 */
static VOID DispQseedWriteLut(ULONG Qbase)
{
    for (ULONG i = 0u; i < TB710_QSEED_LUT_COUNT; i++) {
        MmioW32(g_MdpVa, Qbase + TB710_QSEED_Y_SEP_LUT + 4u * i,
                kTb710Qseed4RgbUpscaleLut[i]);
    }
    MmioW32(g_MdpVa, Qbase + TB710_QSEED_COEF_LUT_CTRL, 1u);
}

static VOID DispDiagZcReject(ULONG Code)
{
    InterlockedIncrement(&g_DiagZrej);
    InterlockedExchange(&g_DiagZreason, (LONG)Code);
}

static VOID DispDiagQseedReject(ULONG Code)
{
    InterlockedIncrement(&g_DiagQrej);
    InterlockedExchange(&g_DiagQreason, (LONG)Code);
}

static BOOLEAN DispQseedProgramScaledPipesLocked(
    A740_ALLOCATION *Al, ULONG SrcPitch, ULONG SrcW, ULONG SrcH, ULONG BasePa)
{
    static ULONG s_ProgLogCount = 0u;
    static ULONG s_RejectLogCount = 0u;
    static ULONG s_QseedEnterLog = 0u;
    static ULONG s_QseedRejectLog = 0u;
    TB710_QSEED_AXIS xa[TB710_QSEED_PIPE_COUNT];
    TB710_QSEED_AXIS ya[TB710_QSEED_PIPE_COUNT];
    ULONG srcX[TB710_QSEED_PIPE_COUNT], srcY[TB710_QSEED_PIPE_COUNT];
    ULONG srcW[TB710_QSEED_PIPE_COUNT], srcH[TB710_QSEED_PIPE_COUNT];
    ULONG outX[TB710_QSEED_PIPE_COUNT], outY[TB710_QSEED_PIPE_COUNT];
    ULONG outW[TB710_QSEED_PIPE_COUNT], outH[TB710_QSEED_PIPE_COUNT];
    ULONG panelW, panelH;
    ULONG stepX, stepY;
    BOOLEAN strongUp;

#if !TB710_QSEED_ENABLE
    UNREFERENCED_PARAMETER(Al);
    UNREFERENCED_PARAMETER(SrcPitch);
    UNREFERENCED_PARAMETER(SrcW);
    UNREFERENCED_PARAMETER(SrcH);
    UNREFERENCED_PARAMETER(BasePa);
    return FALSE;
#endif

    InterlockedIncrement(&g_DiagQenter);
    if (s_QseedEnterLog < 32u) {
        s_QseedEnterLog++;
        LogPrint("disp: DIAG QSEED enter al=%p src=%ux%u pitch=%u base=0x%x saved=%u pipes=%u panel=%ux%u rot=%ld\n",
                 Al, SrcW, SrcH, SrcPitch, BasePa, (ULONG)g_PipeSavedCfgValid,
                 g_ScanPipeCount, g_PostInfo.Width, g_PostInfo.Height,
                 InterlockedCompareExchange(&g_ActiveRotation, 0, 0));
    }
    if (!g_PipeSavedCfgValid || g_ScanPipeCount != TB710_QSEED_PIPE_COUNT ||
        Al == NULL || SrcPitch < SrcW * 4u ||
        SrcW != TB710_QSEED_SRC_W || SrcH != TB710_QSEED_SRC_H) {
        DispDiagQseedReject(1u);
        if (s_QseedRejectLog < 32u) {
            s_QseedRejectLog++;
            LogPrint("disp: DIAG QSEED reject initial saved=%u pipes=%u al=%p pitch=%u src=%ux%u\n",
                     (ULONG)g_PipeSavedCfgValid, g_ScanPipeCount, Al, SrcPitch, SrcW, SrcH);
        }
        return FALSE;
    }
    panelW = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
    panelH = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
    if (panelW != TB710_QSEED_PANEL_W || panelH != TB710_QSEED_PANEL_H) {
        DispDiagQseedReject(2u);
        if (s_QseedRejectLog < 32u) {
            s_QseedRejectLog++;
            LogPrint("disp: DIAG QSEED reject panel=%ux%u\n", panelW, panelH);
        }
        return FALSE;
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            SrcW, SrcH, panelW, panelH) != 0u) {
        DispDiagQseedReject(3u);
        if (s_QseedRejectLog < 32u) {
            s_QseedRejectLog++;
            LogPrint("disp: DIAG QSEED reject rotation rot=%ld\n",
                     InterlockedCompareExchange(&g_ActiveRotation, 0, 0));
        }
        return FALSE;
    }

    stepX = (ULONG)(((uint64_t)SrcW << 21) / (uint64_t)panelW);
    stepY = (ULONG)(((uint64_t)SrcH << 21) / (uint64_t)panelH);
    if (stepX == 0u || stepY == 0u ||
        stepX > (ULONG)TB710_QSEED_ONE || stepY > (ULONG)TB710_QSEED_ONE) {
        DispDiagQseedReject(4u);
        if (s_QseedRejectLog < 32u) {
            s_QseedRejectLog++;
            LogPrint("disp: DIAG QSEED reject step=%u/%u\n", stepX, stepY);
        }
        return FALSE;
    }

    for (ULONG i = 0u; i < TB710_QSEED_PIPE_COUNT; i++) {
        ULONG oW, oH;
        ULONG tX, tY, tW, tH;
        uint64_t num;

        oW = g_PipeSavedCfg[i].OutSize & 0xFFFFu;
        oH = g_PipeSavedCfg[i].OutSize >> 16;
        /*
         * OutXY is local to the LM that owns the pipe: on TB710FU VIG2/VIG3
         * have OutXY 0/800 even though their native source tiles start at
         * 1600/2400.  The 1:1 native source tile origin is the global panel
         * origin needed for QSEED phase/fetch coordination across both LMs.
         */
        tX = g_PipeSavedCfg[i].SrcXY & 0xFFFFu;
        tY = g_PipeSavedCfg[i].SrcXY >> 16;
        tW = g_PipeSavedCfg[i].SrcSize & 0xFFFFu;
        tH = g_PipeSavedCfg[i].SrcSize >> 16;
        if (oW < 2u || oH < 2u || tW < 2u || tH < 2u ||
            tX + tW > panelW || tY + tH > panelH ||
            tX + oW > panelW || tY + oH > panelH) {
            DispDiagQseedReject(5u);
            if (s_QseedRejectLog < 32u) {
                s_QseedRejectLog++;
                LogPrint("disp: DIAG QSEED reject tile[%u] out=%ux%u tile=(%u,%u %ux%u) panel=%ux%u\n",
                         i, oW, oH, tX, tY, tW, tH, panelW, panelH);
            }
            return FALSE;
        }
        /* The 1600x1000 source must map exactly onto the native source tiles. */
        num = (uint64_t)tX * (uint64_t)SrcW;
        if ((num % panelW) != 0u) {
            DispDiagQseedReject(6u);
            if (s_QseedRejectLog < 32u) {
                s_QseedRejectLog++;
                LogPrint("disp: DIAG QSEED reject tile-x[%u] tX=%u srcW=%u panelW=%u\n", i, tX, SrcW, panelW);
            }
            return FALSE;
        }
        srcX[i] = (ULONG)(num / panelW);
        num = (uint64_t)tW * (uint64_t)SrcW;
        if ((num % panelW) != 0u) {
            DispDiagQseedReject(7u);
            if (s_QseedRejectLog < 32u) {
                s_QseedRejectLog++;
                LogPrint("disp: DIAG QSEED reject tile-w[%u] tW=%u srcW=%u panelW=%u\n", i, tW, SrcW, panelW);
            }
            return FALSE;
        }
        srcW[i] = (ULONG)(num / panelW);
        num = (uint64_t)tY * (uint64_t)SrcH;
        if ((num % panelH) != 0u) {
            DispDiagQseedReject(8u);
            if (s_QseedRejectLog < 32u) {
                s_QseedRejectLog++;
                LogPrint("disp: DIAG QSEED reject tile-y[%u] tY=%u srcH=%u panelH=%u\n", i, tY, SrcH, panelH);
            }
            return FALSE;
        }
        srcY[i] = (ULONG)(num / panelH);
        num = (uint64_t)tH * (uint64_t)SrcH;
        if ((num % panelH) != 0u) {
            DispDiagQseedReject(9u);
            if (s_QseedRejectLog < 32u) {
                s_QseedRejectLog++;
                LogPrint("disp: DIAG QSEED reject tile-h[%u] tH=%u srcH=%u panelH=%u\n", i, tH, SrcH, panelH);
            }
            return FALSE;
        }
        srcH[i] = (ULONG)(num / panelH);
        outX[i] = tX;
        outY[i] = tY;
        outW[i] = oW;
        outH[i] = oH;

        if (srcW[i] < 2u || srcH[i] < 2u || srcX[i] + srcW[i] > SrcW ||
            srcY[i] + srcH[i] > SrcH) {
            DispDiagQseedReject(10u);
            if (s_QseedRejectLog < 32u) {
                s_QseedRejectLog++;
                LogPrint("disp: DIAG QSEED reject src-range[%u] src=(%u,%u %ux%u) total=%ux%u\n",
                         i, srcX[i], srcY[i], srcW[i], srcH[i], SrcW, SrcH);
            }
            return FALSE;
        }
        if (!Tb710QseedAxis(&xa[i], 1, stepX, srcX[i], outX[i],
                            srcW[i], outW[i], SrcW) ||
            !Tb710QseedAxis(&ya[i], 0, stepY, srcY[i], outY[i],
                            srcH[i], outH[i], SrcH)) {
            DispDiagQseedReject(11u);
            if (s_RejectLogCount < 8u) {
                s_RejectLogCount++;
                LogPrint("disp: DIAG QSEED axis reject pipe[%u] src=(%u,%u %ux%u) out=(%u,%u %ux%u) step=%u/%u\n",
                         i, srcX[i], srcY[i], srcW[i], srcH[i],
                         outX[i], outY[i], outW[i], outH[i], stepX, stepY);
            }
            return FALSE;
        }
    }

    strongUp = ((stepX < stepY ? stepX : stepY) <= 1165084u) ? TRUE : FALSE;

    for (ULONG i = 0u; i < TB710_QSEED_PIPE_COUNT; i++) {
        ULONG off = g_ScanPipeOff[i];
        ULONG qbase = off + TB710_QSEED_BASE;
        ULONG wantUnp = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigPipeUnpack[i]);
        ULONG req = (ya[i].request << 16) | (xa[i].request & 0xFFFFu);
        ULONG lr = (xa[i].fetch_after << 24) | (xa[i].fetch_before << 8);
        ULONG preload8 = (ya[i].preload << 8) | xa[i].preload;
        ULONG qseedPreload = preload8 | (preload8 << 16);
        ULONG qseedOpMode = (1u << 14) | (1u << 31) | (1u << 8) | (1u << 4) | 1u;

        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_SIZE,
                ((srcH[i] & 0xFFFFu) << 16) | (srcW[i] & 0xFFFFu));
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_XY,
                ((srcY[i] & 0xFFFFu) << 16) | (srcX[i] & 0xFFFFu));
        MmioW32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR, BasePa);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC1_ADDR, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC2_ADDR, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC3_ADDR, 0u);
        MmioW32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_YSTRIDE1, 0u);
        MmioW32(g_MdpVa, off + DPU_SSPP_SRC_FORMAT, TB710_SSPP_FMT_RGBX8888);
        MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, wantUnp);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_OP_MODE, (1u << 31));
        MmioW32(g_MdpVa, off + TB710_SSPP_DECIMATION, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_MULTIRECT, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C0_LR, lr);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C0_TB, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C0_REQ, req);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C1C2_LR, lr);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C1C2_TB, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C1C2_REQ, req);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C3_LR, lr);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C3_TB, 0u);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C3_REQ, req);

        MmioW32(g_MdpVa, qbase + TB710_QSEED_DIR_WEIGHT, 0xD9u);
        DispQseedWriteLut(qbase);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_SHARPEN,
                strongUp ? 0x00100010u : 0x000C000Cu);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_SHARPEN_CTL, 0x00F48600u);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_SHAPE_CTL, 0x03FF0000u);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_THRESHOLD,
                strongUp ? 0x02000020u : 0x02000028u);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_ADJUST_A, 0x3F800066u);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_ADJUST_B, 0x02004000u);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DE_ADJUST_C, 0x3FE00000u);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_INIT_YH, xa[i].init_phase);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_INIT_YV, ya[i].init_phase);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_INIT_UH, xa[i].init_phase);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_INIT_UV, ya[i].init_phase);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_STEP_YH, stepX);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_STEP_YV, stepY);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_STEP_UH, stepX);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PHASE_STEP_UV, stepY);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_PRELOAD, qseedPreload);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_SRC_Y_RGB, req);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_SRC_UV, req);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_DST_SIZE,
                ((outH[i] & 0xFFFFu) << 16) | (outW[i] & 0xFFFFu));
        MmioW32(g_MdpVa, qbase + TB710_QSEED_OP_MODE, qseedOpMode);

        if (s_ProgLogCount < 8u) {
            LogPrint("disp: DIAG QSEED pipe[%u] src=(%u,%u %ux%u) out=(%u,%u %ux%u) "
                     "init=0x%x/0x%x preload=%u/%u req=%u/%u fetch=%u/%u op=0x%x\n",
                     i, srcX[i], srcY[i], srcW[i], srcH[i],
                     outX[i], outY[i], outW[i], outH[i],
                     xa[i].init_phase, ya[i].init_phase,
                     xa[i].preload, ya[i].preload,
                     xa[i].request, ya[i].request,
                     xa[i].fetch_before, xa[i].fetch_after,
                     qseedOpMode);
        }

        g_CurPipeUnpack[i] = wantUnp;
    }

    InterlockedIncrement(&g_DiagQok);
    g_QseedScaledActive = 1;
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    if (++s_ProgLogCount <= 8u || (s_ProgLogCount % 120u) == 0u) {
        ULONG hwv = MmioR32(g_MdpVa, g_ScanPipeOff[0] + TB710_QSEED_BASE + TB710_QSEED_HW_VERSION);
        LogPrint("disp: QSEED4 1600x1000 mode programmed (%u pipes step=%u/%u hwver=0x%x)\n",
                 g_ScanPipeCount, stepX, stepY, hwv);
    }
    return TRUE;
}

static VOID DispQseedRestoreNativePipesLocked(VOID)
{
    if (!g_PipeSavedCfgValid || g_ScanPipeCount == 0u) {
        g_QseedScaledActive = 0;
        return;
    }
    for (ULONG i = 0u; i < g_ScanPipeCount; i++) {
        ULONG off = g_ScanPipeOff[i];
        TB710_PIPE_SAVED_CFG *s = &g_PipeSavedCfg[i];
        ULONG qbase = off + TB710_QSEED_BASE;

        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_SIZE, s->SrcSize);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_XY, s->SrcXY);
        MmioW32(g_MdpVa, off + DPU_SSPP_SRC_FORMAT, s->SrcFormat);
        MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, g_OrigPipeUnpack[i]);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_OP_MODE, s->SrcOpMode);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC1_ADDR, s->Src1Addr);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC2_ADDR, s->Src2Addr);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC3_ADDR, s->Src3Addr);
        MmioW32(g_MdpVa, off + TB710_SSPP_SRC_YSTRIDE1, s->YStride1);
        MmioW32(g_MdpVa, off + TB710_SSPP_DECIMATION, s->Decimation);
        MmioW32(g_MdpVa, off + TB710_SSPP_MULTIRECT, s->Multirect);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C0_LR, s->PeC0LR);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C0_TB, s->PeC0TB);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C0_REQ, s->PeC0Req);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C1C2_LR, s->PeC1C2LR);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C1C2_TB, s->PeC1C2TB);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C1C2_REQ, s->PeC1C2Req);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C3_LR, s->PeC3LR);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C3_TB, s->PeC3TB);
        MmioW32(g_MdpVa, off + TB710_SSPP_PE_C3_REQ, s->PeC3Req);
        MmioW32(g_MdpVa, qbase + TB710_QSEED_OP_MODE, s->QseedOpMode);
        g_CurPipeUnpack[i] = g_OrigPipeUnpack[i];
    }
    g_QseedScaledActive = 0;
    MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    LogPrint("disp: QSEED4 scaled mode off -> native 3200x2000 pipe config restored\n");
}

/* Fast address-only update for a frame that remains in the scaled mode. */
static BOOLEAN DispQseedUpdateScaledPipesLocked(
    A740_ALLOCATION *Al, ULONG SrcPitch, ULONG BasePa, BOOLEAN *OutChanged)
{
    BOOLEAN changed = FALSE;

    if (OutChanged != NULL) {
        *OutChanged = FALSE;
    }
    if (InterlockedCompareExchange(&g_QseedScaledActive, 0, 0) == 0 ||
        g_ScanPipeCount != TB710_QSEED_PIPE_COUNT || Al == NULL) {
        return FALSE;
    }
    for (ULONG i = 0u; i < TB710_QSEED_PIPE_COUNT; i++) {
        ULONG off = g_ScanPipeOff[i];
        ULONG wantUnp = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigPipeUnpack[i]);

        if (MmioR32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR) != BasePa) {
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR, BasePa);
            changed = TRUE;
        }
        if (MmioR32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0) != SrcPitch) {
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
            changed = TRUE;
        }
        if (wantUnp != g_CurPipeUnpack[i]) {
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, wantUnp);
            g_CurPipeUnpack[i] = wantUnp;
            changed = TRUE;
        }
    }
    if (changed) {
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    }
    if (OutChanged != NULL) {
        *OutChanged = changed;
    }
    return TRUE;
}

static BOOLEAN DispTryZeroCopyDirectScanout(A740_ALLOCATION *Al, ULONG SrcPitch, ULONG CopyW, ULONG CopyH,
                                            BOOLEAN *OutAddrChanged, ULONG *OutFrameBeforeFlush,
                                            ULONG *OutCtlFlushBefore)
{
    static volatile LONG s_ScaledZcEntry = 0;
    PMDL mdl;
    PPFN_NUMBER pfns;
    SIZE_T pageCount, i;
    ULONGLONG basePa, rightPa, endOff;
    BOOLEAN knownContig = FALSE;
    ULONG flipNum;
    BOOLEAN diagScaled = (CopyW == TB710_QSEED_SRC_W && CopyH == TB710_QSEED_SRC_H) ? TRUE : FALSE;

    if (diagScaled && InterlockedIncrement(&s_ScaledZcEntry) <= 32) {
        LogPrint("disp: DIAG ZC enter al=%p w=%u h=%u pitch=%u zero=%u lut=%u rot=%ld bo=%p bmdl=%p bcontig=%u apmdl=%p\n",
                 Al, CopyW, CopyH, SrcPitch, (ULONG)g_ZeroCopyHwVerified, (ULONG)g_LutActive,
                 InterlockedCompareExchange(&g_ActiveRotation, 0, 0), Al ? Al->Bo : NULL,
                 (Al && Al->Bo) ? Al->Bo->Mdl : NULL,
                 (Al && Al->Bo) ? (ULONG)Al->Bo->Contiguous : 0u,
                 Al ? Al->ApMdl : NULL);
    }
    if (!g_ZeroCopyHwVerified || g_ScanPipeCount == 0u || g_MdpVa == NULL || g_DispCcVa == NULL || g_LutActive || Al == NULL) {
        DispDiagZcReject(1u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject initial zero=%u pipes=%u mdp=%p cc=%p lut=%u al=%p\n",
                     (ULONG)g_ZeroCopyHwVerified, g_ScanPipeCount, g_MdpVa, g_DispCcVa,
                     (ULONG)g_LutActive, Al);
        }
        return FALSE;
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            Al->Desc.width ? Al->Desc.width : CopyW,
            Al->Desc.height ? Al->Desc.height : CopyH,
            g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH,
            g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT) != 0u) {
        DispDiagZcReject(2u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject rotation rot=%ld al=%p\n",
                     InterlockedCompareExchange(&g_ActiveRotation, 0, 0), Al);
        }
        return FALSE;
    }
    if (Al->Bo != NULL) {
        if (Al->Bo->Mdl == NULL) {
            DispDiagZcReject(3u);
            if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
                LogPrint("disp: DIAG ZC reject bo-mdl al=%p bo=%p\n", Al, Al->Bo);
            }
            return FALSE;
        }
        mdl = Al->Bo->Mdl;
        knownContig = Al->Bo->Contiguous;
    } else {
        if (Al->Desc.bo_offset != 0u) {
            DispDiagZcReject(4u);
            if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
                LogPrint("disp: DIAG ZC reject ap-offset al=%p off=%u\n", Al, Al->Desc.bo_offset);
            }
            return FALSE;
        }
        mdl = Al->ApMdl;
    }
    if (mdl == NULL || CopyW < 2u || CopyH == 0u) {
        DispDiagZcReject(5u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject mdl-size al=%p mdl=%p w=%u h=%u\n",
                     Al, mdl, CopyW, CopyH);
        }
        return FALSE;
    }
    pfns = MmGetMdlPfnArray(mdl);
    if (pfns == NULL) {
        DispDiagZcReject(6u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject pfns al=%p mdl=%p\n", Al, mdl);
        }
        return FALSE;
    }
    if (!DispComputeDirectScanoutPa(((ULONGLONG)pfns[0]) << PAGE_SHIFT,
                                    Al->Bo != NULL ? (ULONGLONG)Al->Bo->Size : 0ULL,
                                    (BOOLEAN)(Al->Bo != NULL),
                                    Al->Desc.bo_offset, SrcPitch, CopyH,
                                    &basePa, &endOff)) {
        DispDiagZcReject(7u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject compute-pa al=%p bo_size=%llu off=%u pitch=%u h=%u pa=0x%llx end=0x%llx\n",
                     Al, (unsigned long long)(Al->Bo ? Al->Bo->Size : 0ULL),
                     Al->Desc.bo_offset, SrcPitch, CopyH,
                     (unsigned long long)(((ULONGLONG)pfns[0]) << PAGE_SHIFT),
                     (unsigned long long)((ULONGLONG)Al->Desc.bo_offset + (ULONGLONG)SrcPitch * CopyH));
        }
        return FALSE;
    }
    if (endOff > (ULONGLONG)MmGetMdlByteCount(mdl)) {
        DispDiagZcReject(8u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject end-off al=%p end=%llu mdlbytes=%llu\n",
                     Al, (unsigned long long)endOff,
                     (unsigned long long)MmGetMdlByteCount(mdl));
        }
        return FALSE;
    }
    pageCount = ADDRESS_AND_SIZE_TO_SPAN_PAGES(MmGetMdlVirtualAddress(mdl), (SIZE_T)endOff);
    if (pageCount == 0u) {
        DispDiagZcReject(9u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject page-count al=%p\n", Al);
        }
        return FALSE;
    }
    if (!knownContig) {
        for (i = 1u; i < pageCount; i++) {
            if (pfns[i] != pfns[i - 1u] + 1u) {
                DispDiagZcReject(10u);
                if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
                    LogPrint("disp: DIAG ZC reject non-contiguous al=%p page=%llu of %llu pfn=%llu prev=%llu\n",
                             Al, (unsigned long long)i, (unsigned long long)pageCount,
                             (unsigned long long)pfns[i], (unsigned long long)pfns[i - 1u]);
                }
                return FALSE; /* non-contiguous pages: fall back safely to dirty-row copy */
            }
        }
    }
    if (!IsG116GateOpen(g_DispCcVa, FALSE)) {
        DispDiagZcReject(11u);
        if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
            LogPrint("disp: DIAG ZC reject gate al=%p\n", Al);
        }
        return FALSE;
    }
    if (!g_MdssSmmuActive) {
        if (g_MdssSmmuAttempted) {
            DispDiagZcReject(12u);
            if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
                LogPrint("disp: DIAG ZC reject smmu-attempted al=%p\n", Al);
            }
            return FALSE;
        }
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
            DispDiagZcReject(13u);
            if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
                LogPrint("disp: DIAG ZC reject smmu-setup al=%p\n", Al);
            }
            return FALSE;
        }
    }
    rightPa = basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(CopyW, 4u);
    while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        KeStallExecutionProcessor(1u);
    }
    {
        ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
        ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
        BOOLEAN isScaled = (CopyW == TB710_QSEED_SRC_W && CopyH == TB710_QSEED_SRC_H) ? TRUE : FALSE;
        BOOLEAN isNative = (CopyW == panelW && CopyH == panelH) ? TRUE : FALSE;
        BOOLEAN qseedActive = (InterlockedCompareExchange(&g_QseedScaledActive, 0, 0) != 0) ? TRUE : FALSE;

        if (isScaled) {
            BOOLEAN ok, changed = FALSE;
            ULONG frameBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                              ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                              : 0u;
            ULONG ctlFlushBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                                 ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                                 : 0u;

            if (qseedActive) {
                ok = DispQseedUpdateScaledPipesLocked(Al, SrcPitch, (ULONG)basePa, &changed);
            } else {
                ok = DispQseedProgramScaledPipesLocked(Al, SrcPitch, CopyW, CopyH, (ULONG)basePa);
                changed = TRUE;
            }
            if (!ok) {
                DispDiagZcReject(14u);
                LogPrint("disp: DIAG ZC reject qseed-fail al=%p w=%u h=%u pitch=%u qactive=%u\n",
                         Al, CopyW, CopyH, SrcPitch, (ULONG)qseedActive);
                InterlockedExchange(&g_DirectFlipBusy, 0);
                return FALSE;
            }
            g_DirectFlipCount++;
            flipNum = g_DirectFlipCount;
            InterlockedIncrement(&g_SlowDirectFlips);
            g_LastDirectPa = basePa;
            InterlockedExchange(&g_DirectFlipBusy, 0);
            if (OutAddrChanged != NULL) *OutAddrChanged = changed;
            if (OutFrameBeforeFlush != NULL) *OutFrameBeforeFlush = frameBefore;
            if (OutCtlFlushBefore != NULL) *OutCtlFlushBefore = ctlFlushBefore;
            return TRUE;
        }
        if (!isNative) {
            DispDiagZcReject(15u);
            if (diagScaled && InterlockedIncrement(&g_DispZcRejectCount) <= 32) {
                LogPrint("disp: DIAG ZC reject not-native al=%p copy=%ux%u panel=%ux%u\n",
                         Al, CopyW, CopyH, panelW, panelH);
            }
            InterlockedExchange(&g_DirectFlipBusy, 0);
            return FALSE;
        }
        if (qseedActive) {
            DispQseedRestoreNativePipesLocked();
            /* Force the upcoming native address flush to be recorded as changed. */
            g_LastDirectPa = 0ULL;
        }
    }
    BOOLEAN fmtChanged = FALSE;
    for (ULONG p = 0u; p < g_ScanPipeCount; p++) {
        ULONG wantUnp = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigPipeUnpack[p]);
        if (wantUnp != g_CurPipeUnpack[p]) {
            fmtChanged = TRUE;
            break;
        }
    }
    BOOLEAN addrChanged = (BOOLEAN)(basePa != g_LastDirectPa || fmtChanged);
    ULONG frameBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                      ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                      : 0u;
    ULONG ctlFlushBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                         : 0u;
    if (addrChanged) {
        if (g_IntfTimingValid && g_MdpVa != NULL) {
            LONG fl = (LONG)MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            LONG curMin = InterlockedCompareExchange(&g_FlushLineMin, 0, 0);
            while (fl < curMin) {
                LONG prev = InterlockedCompareExchange(&g_FlushLineMin, fl, curMin);
                if (prev == curMin) break;
                curMin = prev;
            }
            LONG curMax = InterlockedCompareExchange(&g_FlushLineMax, 0, 0);
            while (fl > curMax) {
                LONG prev = InterlockedCompareExchange(&g_FlushLineMax, fl, curMax);
                if (prev == curMax) break;
                curMax = prev;
            }
        }
        for (ULONG p = 0u; p < g_ScanPipeCount; p++) {
            ULONG off = g_ScanPipeOff[p];
            ULONG pipePa = (ULONG)(g_ScanPipeRightSplit[p] ? rightPa : basePa);
            if (fmtChanged) {
                ULONG wantUnp = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigPipeUnpack[p]);
                MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, wantUnp);
                g_CurPipeUnpack[p] = wantUnp;
            }
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR, pipePa);
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
        }
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    }
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    InterlockedIncrement(&g_SlowDirectFlips);
    g_LastDirectPa = basePa;
    InterlockedExchange(&g_DirectFlipBusy, 0);
    if (OutAddrChanged != NULL) *OutAddrChanged = addrChanged;
    if (OutFrameBeforeFlush != NULL) *OutFrameBeforeFlush = frameBefore;
    if (OutCtlFlushBefore != NULL) *OutCtlFlushBefore = ctlFlushBefore;

    if (flipNum == 1u && g_AppsSmmuVa != NULL && g_MdssSmmuCbOff != 0u) {
        KeStallExecutionProcessor(500u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: ZERO-COPY SMMU fault cbFsr=0x%x -> restored ABL CB & reverted to 0x%x WC scanout\n",
                     cbFsr, (ULONG)g_PostInfo.PhysicAddress.QuadPart);
            return FALSE;
        }
    }
    if (flipNum == 1u || (flipNum % 241u) == 0u) {
        ULONG xrW = 0u, xrS = 0u, xrAvg = 0u, xrMax = 0u, preCnt = 0u, preFlt = 0u;
        LONG wCnt = InterlockedExchange(&g_ScanWaitCount, 0);
        LONG64 wSum = InterlockedExchange64(&g_ScanWaitUsSum, 0);
        LONG wMax = InterlockedExchange(&g_ScanWaitUsMax, 0);
        LONG lnMin = InterlockedExchange(&g_FlushLineMin, 9999);
        LONG lnMax = InterlockedExchange(&g_FlushLineMax, 0);
        ULONG wAvg = (wCnt > 0 && wSum > 0LL) ? (ULONG)((ULONGLONG)wSum / (ULONGLONG)wCnt) : 0u;
        MsmGetCrossRingStats(&xrW, &xrS, &xrAvg, &xrMax);
        HwGetPreemptStats(&preCnt, &preFlt);
        LogPrint("disp: ZERO-COPY MDP direct flip #%u pipes=%u base=0x%llx (%ux%u pitch=%u fast=%ld(spin=%ld) slow=%ld miss=%ld/%ld/%ld irql=%ld/%ld/%ld unlat=%ld wait=%u/%ldus ln=%ld..%ld xring=%u(%u/%uus)/%u blt=%u pre=%u/%u)\n",
                 flipNum, g_ScanPipeCount, basePa, CopyW, CopyH, SrcPitch,
                 InterlockedCompareExchange(&g_FastDirectFlips, 0, 0),
                 InterlockedCompareExchange(&g_FastSpinHits, 0, 0),
                 InterlockedCompareExchange(&g_SlowDirectFlips, 0, 0),
                 InterlockedCompareExchange(&g_FastMissFence, 0, 0),
                 InterlockedCompareExchange(&g_FastMissBusy, 0, 0),
                 InterlockedCompareExchange(&g_FastMissState, 0, 0),
                 InterlockedCompareExchange(&g_FastIrqlPass, 0, 0),
                 InterlockedCompareExchange(&g_FastIrqlDisp, 0, 0),
                 InterlockedCompareExchange(&g_FastIrqlDirql, 0, 0),
                 InterlockedCompareExchange(&g_VsyncUnlatched, 0, 0),
                 wAvg, wMax, (lnMin <= lnMax) ? lnMin : 0, lnMax,
                 xrW, xrAvg, xrMax, xrS, EngGetBltCount(), preCnt, preFlt);
    }
    return TRUE;
}

static BOOLEAN DispBufferLooksBlack(const UCHAR *Src, ULONG CopyW, ULONG CopyH, ULONG SrcPitch)
{
    if (Src == NULL || CopyW < 16u || CopyH < 16u || SrcPitch < 4u) {
        return FALSE;
    }
    for (ULONG r = 1u; r <= 4u; r++) {
        ULONG y = (CopyH * r) / 5u;
        const ULONG *row = (const ULONG *)(Src + (SIZE_T)y * SrcPitch);
        for (ULONG c = 1u; c <= 4u; c++) {
            ULONG x = (CopyW * c) / 5u;
            if ((row[x] & 0x00FFFFFFu) != 0u) {
                return FALSE;
            }
        }
    }
    return TRUE;
}

/* Caller holds g_ScanLock at PASSIVE_LEVEL. Copies the currently visible desktop frame
 * into persistent splash FB (g_FbVa / 0xD5100000) and latches DPU10 to it so intermediate
 * all-black ModeChange allocations do not blink the panel during refresh-rate transitions. */
static BOOLEAN DispSnapshotCurrentToSplashLocked(VOID)
{
    A740_ALLOCATION *al = g_FlipAlloc;
    PHYSICAL_ADDRESS addr = g_FlipAddr;
    PUCHAR src;
    PMDL tmpMdl = NULL;
    ULONG fbW, fbH, srcPitch, pitchW, sizeH, copyW, copyH;
    ULONG activeRot;
    BOOLEAN isRgba;

    if (g_FbVa == NULL || al == NULL || g_LastDirectPa == 0ULL ||
        g_PostInfo.Width == 0u || g_PostInfo.Height == 0u || g_LutActive) {
        return FALSE;
    }
    if (al->Desc.width == TB710_QSEED_SRC_W &&
        al->Desc.height == TB710_QSEED_SRC_H) {
        /* The splash framebuffer is only 1:1; a 1600x1000 QSEED4 frame
         * cannot be snapshotted without a 2x software scale. */
        return FALSE;
    }
    fbW = g_PostInfo.Width;
    fbH = g_PostInfo.Height;
    activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
    if (a740_rot_needs_sw_transform(activeRot,
                                    al->Desc.width ? al->Desc.width : fbW,
                                    al->Desc.height ? al->Desc.height : fbH,
                                    fbW, fbH) != 0u) {
        return FALSE;
    }
    srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    src = AllocPixels(al);
    if (src == NULL && addr.QuadPart != 0) {
        src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
    }
    if (src == NULL) {
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(al->Size / srcPitch);
    copyW = fbW;
    copyH = fbH;
    if (al->Desc.width != 0 && al->Desc.width < copyW) copyW = al->Desc.width;
    if (al->Desc.height != 0 && al->Desc.height < copyH) copyH = al->Desc.height;
    if (pitchW < copyW) copyW = pitchW;
    if (sizeH < copyH) copyH = sizeH;

    if (copyW < 16u || copyH < 16u || DispBufferLooksBlack(src, copyW, copyH, srcPitch)) {
        if (tmpMdl != NULL) {
            GartUnmapVa(src, tmpMdl);
        }
        return FALSE;
    }

    isRgba = (al->Desc.format == 32u);
    {
        SIZE_T rowBytes = (SIZE_T)copyW * 4u;
        for (ULONG row = 0u; row < copyH; row++) {
            const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
            PUCHAR fbRow = (PUCHAR)g_FbVa + (SIZE_T)row * g_PostInfo.Pitch;
            if (isRgba) {
                CopyRowRgbaToBgra((PULONG)fbRow, (const ULONG *)srcRow, copyW);
            } else {
                RtlCopyMemory(fbRow, srcRow, rowBytes);
            }
        }
    }
    if (tmpMdl != NULL) {
        GartUnmapVa(src, tmpMdl);
    }
    g_ShadowDirty = TRUE;
    KeMemoryBarrier();
    DispRevertToSplashFbEx(TRUE, NULL);
    return TRUE;
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate zero-copy DPU10 quad-VIG flip fast-path */
static BOOLEAN DispTryImmediateDirectFlip(A740_ALLOCATION *Al, PHYSICAL_ADDRESS PrimaryAddr,
                                          ULONGLONG PresentId, ULONG FlipFence)
{
    ULONG srcPitch, pitchW, sizeH, copyW, copyH;
    PPFN_NUMBER pfns;
    ULONGLONG basePa, rightPa;
    ULONG flipNum;
    BOOLEAN addrChanged;
    BOOLEAN qseedScaled = FALSE;
    ULONG frameBefore;
    KIRQL irql = KeGetCurrentIrql();

    if (irql == PASSIVE_LEVEL) {
        InterlockedIncrement(&g_FastIrqlPass);
    } else if (irql == DISPATCH_LEVEL) {
        InterlockedIncrement(&g_FastIrqlDisp);
    } else {
        InterlockedIncrement(&g_FastIrqlDirql);
    }

    if (!g_DispStarted || !g_ZeroCopyHwVerified || g_ScanPipeCount == 0u || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) != 0 ||
        Al == NULL || Al->Bo == NULL || !Al->Bo->Contiguous || Al->Bo->Mdl == NULL) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_DfpsInProgress, 0, 0) != 0) {
        LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
        LONGLONG startQpc = InterlockedCompareExchange64(&g_DfpsStartQpc, 0, 0);
        if (freq.QuadPart <= 0 || startQpc <= 0 ||
            ((now.QuadPart - startQpc) * 1000LL) / freq.QuadPart < 200LL) {
            InterlockedIncrement(&g_FastMissState);
            return FALSE;
        }
        InterlockedExchange(&g_DfpsInProgress, 0);
    }
    {
        LONGLONG holdUntil = InterlockedCompareExchange64(&g_ModeSwitchHoldUntilQpc, 0, 0);
        if (holdUntil != 0) {
            if (KeQueryPerformanceCounter(NULL).QuadPart < holdUntil) {
                InterlockedIncrement(&g_FastMissState);
                return FALSE; /* route through DispScanoutWork at PASSIVE_LEVEL to filter blank ModeChange frames */
            }
            InterlockedExchange(&g_ModeSwitchSkippedFrames, 0);
            InterlockedExchange64(&g_ModeSwitchHoldUntilQpc, 0);
        }
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            Al->Desc.width, Al->Desc.height,
            g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH,
            g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT) != 0u) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    {
        ULONG fastFence = (FlipFence != 0u) ? FlipFence : MsmBoLastFenceFast(Al->Bo);
        if (fastFence != 0u && !HwIsFenceDonePublic(fastFence)) {
            BOOLEAN ready = FALSE;
            if (irql == PASSIVE_LEVEL) {
                ready = HwWaitFenceEx(fastFence, 2u, FALSE);
            } else {
                LARGE_INTEGER freq = { 0 }, t0 = KeQueryPerformanceCounter(&freq);
                ULONGLONG budgetUs = (irql == DISPATCH_LEVEL) ? 400ULL : 40ULL;
                if (freq.QuadPart > 0) {
                    ULONGLONG limit = ((ULONGLONG)freq.QuadPart * budgetUs) / 1000000ULL;
                    while ((ULONGLONG)(KeQueryPerformanceCounter(NULL).QuadPart - t0.QuadPart) < limit) {
                        YieldProcessor();
                        if (HwIsFenceDonePublic(fastFence)) {
                            ready = TRUE;
                            break;
                        }
                    }
                }
            }
            if (!ready) {
                InterlockedIncrement(&g_FastMissFence);
                return FALSE;
            }
            InterlockedIncrement(&g_FastSpinHits);
        }
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(Al->Size / srcPitch);
    copyW = g_PostInfo.Width;
    copyH = g_PostInfo.Height;
    if (Al->Desc.width != 0 && Al->Desc.width < copyW) copyW = Al->Desc.width;
    if (Al->Desc.height != 0 && Al->Desc.height < copyH) copyH = Al->Desc.height;
    if (pitchW < copyW) copyW = pitchW;
    if (sizeH < copyH) copyH = sizeH;
    if (copyW < 2u || copyH == 0u) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    {
        ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
        ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
        BOOLEAN isScaled = (copyW == TB710_QSEED_SRC_W && copyH == TB710_QSEED_SRC_H) ? TRUE : FALSE;
        BOOLEAN isNative = (copyW == panelW && copyH == panelH) ? TRUE : FALSE;

        qseedScaled = (InterlockedCompareExchange(&g_QseedScaledActive, 0, 0) != 0) ? TRUE : FALSE;
        if (isScaled) {
            if (!qseedScaled) {
                InterlockedIncrement(&g_FastMissState);
                return FALSE;
            }
        } else if (isNative) {
            if (qseedScaled) {
                InterlockedIncrement(&g_FastMissState);
                return FALSE;
            }
        } else {
            InterlockedIncrement(&g_FastMissState);
            return FALSE;
        }
    }
    pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
    if (pfns == NULL) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    if (!DispComputeDirectScanoutPa(((ULONGLONG)pfns[0]) << PAGE_SHIFT,
                                    (ULONGLONG)Al->Bo->Size,
                                    TRUE,
                                    Al->Desc.bo_offset, srcPitch, copyH,
                                    &basePa, NULL)) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    if (!IsG116GateOpenQuiet(g_DispCcVa)) {
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    /* Non-blocking atomic try-lock: safe at DIRQL (never spins against lower-IRQL holder!) */
    if (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        InterlockedIncrement(&g_FastMissBusy);
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) != 0) {
        InterlockedExchange(&g_DirectFlipBusy, 0);
        InterlockedIncrement(&g_FastMissState);
        return FALSE;
    }
    rightPa = basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(copyW, 4u);
    BOOLEAN fmtChanged = FALSE;
    for (ULONG p = 0u; p < g_ScanPipeCount; p++) {
        ULONG wantUnp = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigPipeUnpack[p]);
        if (wantUnp != g_CurPipeUnpack[p]) {
            fmtChanged = TRUE;
            break;
        }
    }
    addrChanged = (BOOLEAN)(basePa != g_LastDirectPa || fmtChanged);
    frameBefore = g_IntfTimingValid
                ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                : 0u;
    ULONG ctlFlushBefore = g_IntfTimingValid
                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                         : 0u;
    if (addrChanged) {
        if (g_IntfTimingValid && g_MdpVa != NULL) {
            LONG fl = (LONG)MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            LONG curMin = InterlockedCompareExchange(&g_FlushLineMin, 0, 0);
            while (fl < curMin) {
                LONG prev = InterlockedCompareExchange(&g_FlushLineMin, fl, curMin);
                if (prev == curMin) break;
                curMin = prev;
            }
            LONG curMax = InterlockedCompareExchange(&g_FlushLineMax, 0, 0);
            while (fl > curMax) {
                LONG prev = InterlockedCompareExchange(&g_FlushLineMax, fl, curMax);
                if (prev == curMax) break;
                curMax = prev;
            }
        }
        for (ULONG p = 0u; p < g_ScanPipeCount; p++) {
            ULONG off = g_ScanPipeOff[p];
            ULONG pipePa = (ULONG)(qseedScaled ? basePa
                                               : (g_ScanPipeRightSplit[p] ? rightPa : basePa));
            if (fmtChanged) {
                ULONG wantUnp = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigPipeUnpack[p]);
                MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, wantUnp);
                g_CurPipeUnpack[p] = wantUnp;
            }
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR, pipePa);
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0, srcPitch);
        }
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    }
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    InterlockedIncrement(&g_FastDirectFlips);
    g_LastDirectPa = basePa;
    DispRecordCommittedFlip(PrimaryAddr, PresentId, addrChanged, frameBefore, ctlFlushBefore, g_IntfTimingValid);
    g_ScanCount++;
    InterlockedExchange(&g_DirectFlipBusy, 0);

    if (irql == PASSIVE_LEVEL && (flipNum == 1u || (flipNum % 241u) == 0u)) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u pipes=%u base=0x%llx (%ux%u pitch=%u fast=%ld(spin=%ld) slow=%ld miss=%ld/%ld/%ld irql=%ld/%ld/%ld)\n",
                 flipNum, g_ScanPipeCount, basePa, copyW, copyH, srcPitch,
                 InterlockedCompareExchange(&g_FastDirectFlips, 0, 0),
                 InterlockedCompareExchange(&g_FastSpinHits, 0, 0),
                 InterlockedCompareExchange(&g_SlowDirectFlips, 0, 0),
                 InterlockedCompareExchange(&g_FastMissFence, 0, 0),
                 InterlockedCompareExchange(&g_FastMissBusy, 0, 0),
                 InterlockedCompareExchange(&g_FastMissState, 0, 0),
                 InterlockedCompareExchange(&g_FastIrqlPass, 0, 0),
                 InterlockedCompareExchange(&g_FastIrqlDisp, 0, 0),
                 InterlockedCompareExchange(&g_FastIrqlDirql, 0, 0));
    }
    return TRUE;
}

VOID DispScanoutWork(VOID)
{
    static ULONG s_ScaledEntryLog = 0u;
    static ULONG s_ScaledLockLog = 0u;
    static ULONG s_ScaledSupersededLog = 0u;
    static ULONG s_ScaledCallLog = 0u;
    static ULONG s_ScaledFallbackLog = 0u;
    A740_ALLOCATION *al;
    PHYSICAL_ADDRESS addr;
    ULONGLONG pendingId;
    PUCHAR src;
    PMDL tmpMdl = NULL;
    ULONG srcPitch, copyW, copyH;
    BOOLEAN pendingScaled = (InterlockedCompareExchange(&g_FlipScaled, 0, 0) != 0) ? TRUE : FALSE;

    if (pendingScaled) {
        InterlockedIncrement(&g_DiagEntry);
        if (s_ScaledEntryLog < 32u) {
            s_ScaledEntryLog++;
            LogPrint("disp: DIAG SCANOUT entry scaled=1 blank=%ld started=%u fb=%p sleep=%ld qseed=%ld gen=%ld/%ld irql=%u\n",
                     InterlockedCompareExchange(&g_DisplayBlank, 0, 0), (ULONG)g_DispStarted,
                     g_FbVa, InterlockedCompareExchange(&g_DispHwAsleep, 0, 0),
                     InterlockedCompareExchange(&g_QseedScaledActive, 0, 0),
                     InterlockedCompareExchange(&g_FlipGen, 0, 0),
                     InterlockedCompareExchange(&g_FlipGenDone, 0, 0), KeGetCurrentIrql());
        }
    }
    if (!g_DispStarted || g_FbVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) != 0) {
        if (pendingScaled && InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
            InterlockedIncrement(&g_DiagBlank);
        }
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) != 0) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }
    LONG snapGen = 0;
    ULONG flipFence = 0u;
    al = NULL;
    addr.QuadPart = 0;
    pendingId = 0ULL;
    for (ULONG tries = 0u; tries < 8u; tries++) {
        LONG gDone = InterlockedCompareExchange(&g_FlipGenDone, 0, 0);
        al = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL);
        addr = g_FlipAddr;
        flipFence = (ULONG)InterlockedCompareExchange(&g_FlipFence, 0, 0);
        pendingId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoPendingPresentId, 0, 0);
        LONG gStart = InterlockedCompareExchange(&g_FlipGen, 0, 0);
        snapGen = gDone;
        if (gStart == gDone) {
            break;
        }
    }
    if (al != NULL && g_FbVa != NULL) {
        if (al->Desc.width == TB710_QSEED_SRC_W && al->Desc.height == TB710_QSEED_SRC_H) {
            InterlockedIncrement(&g_DiagLocked);
            if (s_ScaledLockLog < 32u) {
                s_ScaledLockLog++;
                LogPrint("disp: DIAG SCANOUT locked al=%p desc=%ux%u pitch=%u size=%llu bo=%p bmdl=%p bcontig=%u apmdl=%p addr=0x%llx blank=%ld qseed=%ld\n",
                         al, al->Desc.width, al->Desc.height, al->Desc.pitch,
                         (unsigned long long)al->Size, al->Bo,
                         al->Bo ? al->Bo->Mdl : NULL,
                         al->Bo ? (ULONG)al->Bo->Contiguous : 0u,
                         al->ApMdl, (unsigned long long)addr.QuadPart,
                         InterlockedCompareExchange(&g_DisplayBlank, 0, 0),
                         InterlockedCompareExchange(&g_QseedScaledActive, 0, 0));
            }
        }
        if (al->Bo != NULL) {
            ULONG waitFence = (flipFence != 0u) ? flipFence : MsmBoMaxInFlightFence(al->Bo);
            if (waitFence != 0u) {
                LARGE_INTEGER wFreq = { 0 }, wT0 = KeQueryPerformanceCounter(&wFreq);
                (void)HwWaitFenceEx(waitFence, 200u, FALSE);
                InterlockedIncrement(&g_ScanWaitCount);
                if (wFreq.QuadPart > 0) {
                    LARGE_INTEGER wT1 = KeQueryPerformanceCounter(NULL);
                    LONG us = (LONG)(((ULONGLONG)(wT1.QuadPart - wT0.QuadPart) * 1000000ULL) / (ULONGLONG)wFreq.QuadPart);
                    InterlockedAdd64(&g_ScanWaitUsSum, (LONG64)us);
                    LONG curMax = InterlockedCompareExchange(&g_ScanWaitUsMax, 0, 0);
                    while (us > curMax) {
                        LONG prev = InterlockedCompareExchange(&g_ScanWaitUsMax, us, curMax);
                        if (prev == curMax) break;
                        curMax = prev;
                    }
                }
            }
        }
        /* If a newer flip superseded 'al' while waiting on its GPU fence, never scan out stale 'al'! */
        if (InterlockedCompareExchange(&g_FlipGen, 0, 0) != snapGen ||
            InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL) != al) {
            if (al->Desc.width == TB710_QSEED_SRC_W && al->Desc.height == TB710_QSEED_SRC_H) {
                InterlockedIncrement(&g_DiagSuperseded);
                if (s_ScaledSupersededLog < 32u) {
                    s_ScaledSupersededLog++;
                    LogPrint("disp: DIAG SCANOUT scaled superseded al=%p gen=%ld/%ld\n",
                             al, InterlockedCompareExchange(&g_FlipGen, 0, 0), snapGen);
                }
            }
            KeReleaseMutex(&g_ScanLock, FALSE);
            return;
        }
        /*
         * If Windows selected the native 3200x2000 source mode again after a
         * QSEED4 1600x1000 session, restore the boot SSPP configuration before
         * the CPU fallback can be reached.
         */
        if (al->Desc.width == (g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH) &&
            al->Desc.height == (g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT) &&
            InterlockedCompareExchange(&g_QseedScaledActive, 0, 0) != 0) {
            while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
                KeStallExecutionProcessor(1u);
            }
            DispQseedRestoreNativePipesLocked();
            InterlockedExchange(&g_DirectFlipBusy, 0);
            g_LastDirectPa = 0ULL;
            g_ShadowDirty = TRUE;
        }
        {
            LONGLONG holdUntil = InterlockedCompareExchange64(&g_ModeSwitchHoldUntilQpc, 0, 0);
            if (holdUntil != 0) {
                if (KeQueryPerformanceCounter(NULL).QuadPart >= holdUntil) {
                    LONG sk = InterlockedExchange(&g_ModeSwitchSkippedFrames, 0);
                    InterlockedExchange64(&g_ModeSwitchHoldUntilQpc, 0);
                    LogPrint("disp: mode-switch window ended (skipped=%ld)\n", sk);
                } else {
                    ULONG chkPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
                    PUCHAR chkSrc = AllocPixels(al);
                    PMDL chkMdl = NULL;
                    if (chkSrc == NULL && addr.QuadPart != 0) {
                        chkSrc = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &chkMdl);
                    }
                    BOOLEAN isBlack = FALSE;
                    if (chkSrc != NULL && chkPitch >= 4u) {
                        ULONG cw = g_PostInfo.Width, ch = g_PostInfo.Height;
                        ULONG pw = chkPitch / 4u, sh = (ULONG)(al->Size / chkPitch);
                        if (al->Desc.width != 0 && al->Desc.width < cw) cw = al->Desc.width;
                        if (al->Desc.height != 0 && al->Desc.height < ch) ch = al->Desc.height;
                        if (pw < cw) cw = pw;
                        if (sh < ch) ch = sh;
                        if (cw >= 16u && ch >= 16u) {
                            isBlack = DispBufferLooksBlack(chkSrc, cw, ch, chkPitch);
                        }
                    }
                    if (chkMdl != NULL) {
                        GartUnmapVa(chkSrc, chkMdl);
                    }
                    if (isBlack) {
                        InterlockedIncrement(&g_ModeSwitchSkippedFrames);
                        DispRecordCommittedFlip(addr, pendingId, FALSE, 0u, 0u, g_IntfTimingValid);
                        g_ScanCount++;
                        KeReleaseMutex(&g_ScanLock, FALSE);
                        return;
                    }
                }
            }
        }
        srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
        if (srcPitch >= 4u) {
            ULONG pitchW = srcPitch / 4u;
            ULONG sizeH = (ULONG)(al->Size / srcPitch);
            copyW = g_PostInfo.Width;
            copyH = g_PostInfo.Height;
            if (al->Desc.width != 0 && al->Desc.width < copyW) copyW = al->Desc.width;
            if (al->Desc.height != 0 && al->Desc.height < copyH) copyH = al->Desc.height;
            if (pitchW < copyW) copyW = pitchW;
            if (sizeH < copyH) copyH = sizeH;
            BOOLEAN addrChanged = FALSE;
            ULONG frameBefore = 0u;
            ULONG ctlFlushBefore = 0u;
            if (copyW == TB710_QSEED_SRC_W && copyH == TB710_QSEED_SRC_H) {
                InterlockedIncrement(&g_DiagZcall);
                if (s_ScaledCallLog < 32u) {
                    s_ScaledCallLog++;
                    LogPrint("disp: DIAG SCANOUT scaled zero-copy call al=%p copy=%ux%u pitch=%u\n",
                             al, copyW, copyH, srcPitch);
                }
            }
            if (copyW > 0u && copyH > 0u &&
                DispTryZeroCopyDirectScanout(al, srcPitch, copyW, copyH, &addrChanged, &frameBefore, &ctlFlushBefore)) {
                DispRecordCommittedFlip(addr, pendingId, addrChanged, frameBefore, ctlFlushBefore, g_IntfTimingValid);
                g_ScanCount++;
                KeReleaseMutex(&g_ScanLock, FALSE);
                return;
            }
            if (copyW == TB710_QSEED_SRC_W && copyH == TB710_QSEED_SRC_H) {
                InterlockedIncrement(&g_DiagZret);
                if (s_ScaledCallLog < 32u) {
                    s_ScaledCallLog++;
                    LogPrint("disp: DIAG SCANOUT scaled zero-copy returned false al=%p\n", al);
                }
            }
        }
        src = AllocPixels(al);
        if (src == NULL && addr.QuadPart != 0) {
            src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
        }
        if (src != NULL) {
            srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
            if (srcPitch >= 4u) {
                ULONG pitchW = srcPitch / 4u;
                ULONG sizeH = (ULONG)(al->Size / srcPitch);
                ULONG fbW = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
                ULONG fbH = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
                ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
                ULONG rawW = al->Desc.width ? al->Desc.width : (a740_rot_is_portrait(activeRot) ? fbH : fbW);
                ULONG rawH = al->Desc.height ? al->Desc.height : (a740_rot_is_portrait(activeRot) ? fbW : fbH);
                ULONG swRot = a740_rot_needs_sw_transform(activeRot, rawW, rawH, fbW, fbH);
                BOOLEAN isScaled2x = (al->Desc.width == TB710_QSEED_SRC_W &&
                                      al->Desc.height == TB710_QSEED_SRC_H);

                if (isScaled2x) {
                    /* WDDM Smooth Rotation: DWM has already rotated the desktop
                     * into this landscape 1600x1000 primary. The QSEED4 direct
                     * path needs a contiguous BO; after a rotation Windows may
                     * present a page-table-backed primary (PtMdl/PtVa only).
                     * Fall back to a CPU 2x upscale into the native framebuffer
                     * instead of leaving the panel without a new frame. */
                    swRot = 0u;
                    InterlockedIncrement(&g_DiagFallback);
                    if (s_ScaledFallbackLog < 32u) {
                        s_ScaledFallbackLog++;
                        LogPrint("disp: DIAG SCANOUT 1600 CPU 2x fallback al=%p rot=%ld src=%p\n",
                                 al, (LONG)activeRot, src);
                    }
                    if (InterlockedCompareExchange(&g_QseedScaledActive, 0, 0) != 0) {
                        while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
                            KeStallExecutionProcessor(1u);
                        }
                        DispQseedRestoreNativePipesLocked();
                        InterlockedExchange(&g_DirectFlipBusy, 0);
                    }
                }

                if (swRot != 0u) {
                    copyW = rawW;
                    copyH = rawH;
                    if (pitchW < copyW) copyW = pitchW;
                    if (sizeH < copyH) copyH = sizeH;
                } else {
                    copyW = fbW;
                    copyH = fbH;
                    if (al->Desc.width != 0 && al->Desc.width < copyW) copyW = al->Desc.width;
                    if (al->Desc.height != 0 && al->Desc.height < copyH) copyH = al->Desc.height;
                    if (pitchW < copyW) copyW = pitchW;
                    if (sizeH < copyH) copyH = sizeH;
                }

                if (copyW > 0u && copyH > 0u) {
                    LARGE_INTEGER freq = {0}, t0, t1;
                    ULONG us = 0, row, dirtyRows = 0;
                    BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                    BOOLEAN forceAll = g_ShadowDirty;
                    BOOLEAN isRgba = (al->Desc.format == 32u);
                    BOOLEAN scale2x = (BOOLEAN)(isScaled2x &&
                                                 fbW == TB710_QSEED_PANEL_W &&
                                                 fbH == TB710_QSEED_PANEL_H &&
                                                 copyW == TB710_QSEED_SRC_W &&
                                                 copyH == TB710_QSEED_SRC_H);
                    SIZE_T rowBytes = (SIZE_T)copyW * 4u;

                    if (isScaled2x && !scale2x) {
                        if (tmpMdl != NULL) {
                            GartUnmapVa(src, tmpMdl);
                        }
                        KeReleaseMutex(&g_ScanLock, FALSE);
                        return;
                    }

                    if (isRgba != g_LastScanRgba) {
                        forceAll = TRUE;
                        g_LastScanRgba = isRgba;
                    }
                    g_ShadowDirty = FALSE;
                    t0 = KeQueryPerformanceCounter(&freq);
                    if (swRot != 0u) {
                        dirtyRows = a740_rot_blit_32x32(
                            swRot, src, copyW, copyH, srcPitch,
                            (uint8_t *)g_FbVa, g_ShadowVa, fbW, fbH, g_PostInfo.Pitch,
                            forceAll ? 1 : 0, isRgba ? 1 : 0, g_LutActive ? 1 : 0,
                            (const uint32_t *)g_LutR, (const uint32_t *)g_LutG, (const uint32_t *)g_LutB,
                            (uint32_t (*)[32])g_RotTile);
                    } else if (scale2x) {
                        for (row = 0; row < copyH; row++) {
                            const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
                            PULONG dst0 = (PULONG)((PUCHAR)g_FbVa +
                                                   (SIZE_T)(row * 2u) * g_PostInfo.Pitch);
                            PULONG dst1 = (PULONG)((PUCHAR)g_FbVa +
                                                   (SIZE_T)(row * 2u + 1u) * g_PostInfo.Pitch);
                            ULONG x;

                            if (isRgba) {
                                if (g_LutActive) {
                                    CopyRowRgbaWithLut(g_ScaleRowBuf, (const ULONG *)srcRow, copyW);
                                } else {
                                    CopyRowRgbaToBgra(g_ScaleRowBuf, (const ULONG *)srcRow, copyW);
                                }
                            } else if (g_LutActive) {
                                CopyRowWithLut(g_ScaleRowBuf, (const ULONG *)srcRow, copyW);
                            } else {
                                RtlCopyMemory(g_ScaleRowBuf, srcRow, rowBytes);
                            }
                            for (x = 0; x < copyW; x++) {
                                ULONG p = g_ScaleRowBuf[x];
                                dst0[x * 2u] = p;
                                dst0[x * 2u + 1u] = p;
                                dst1[x * 2u] = p;
                                dst1[x * 2u + 1u] = p;
                            }
                            dirtyRows += 2u;
                        }
                        g_ShadowDirty = TRUE;
                    } else {
                        for (row = 0; row < copyH; row++) {
                            const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
                            PUCHAR fbRow = (PUCHAR)g_FbVa + (SIZE_T)row * g_PostInfo.Pitch;
                            if (g_ShadowVa != NULL) {
                                PUCHAR shRow = g_ShadowVa + (SIZE_T)row * g_PostInfo.Pitch;
                                if (!forceAll && RtlCompareMemory(shRow, srcRow, rowBytes) == rowBytes) {
                                    continue;
                                }
                                RtlCopyMemory(shRow, srcRow, rowBytes);
                            }
                            dirtyRows++;
                            if (isRgba) {
                                if (!g_LutActive) {
                                    CopyRowRgbaToBgra((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                } else {
                                    CopyRowRgbaWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                }
                            } else if (!g_LutActive) {
                                RtlCopyMemory(fbRow, srcRow, rowBytes);
                            } else {
                                CopyRowWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                            }
                        }
                    }
                    t1 = KeQueryPerformanceCounter(NULL);
                    /* Flip DPU9 back to splash FB ONLY AFTER the full new frame is written to WC
                     * memory (and only if no newer zero-copy DispTryImmediateDirectFlip superseded
                     * 'al'), avoiding a 10 ms flash of the stale splash FB + mid-copy tearing. */
                    ULONG revertFrame = (g_IntfTimingValid && g_MdpVa != NULL)
                                      ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                                      : 0u;
                    ULONG revertCtlFlush = (g_IntfTimingValid && g_MdpVa != NULL)
                                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                                         : 0u;
                    if (g_LastDirectPa != 0ULL) {
                        KeMemoryBarrier();
                        DispRevertToSplashFbEx(FALSE, al);
                    }
                    DispRecordCommittedFlip(addr, pendingId, needRevert, revertFrame, revertCtlFlush, g_IntfTimingValid);
                    g_ScanCount++;
                    g_ScanWinCount++;
                    g_ScanRowsSum += dirtyRows;
                    if (freq.QuadPart > 0) {
                        us = (ULONG)(((ULONGLONG)(t1.QuadPart - t0.QuadPart) * 1000000ULL) / (ULONGLONG)freq.QuadPart);
                        g_ScanUsSum += us;
                        if (us > g_ScanUsMax) {
                            g_ScanUsMax = us;
                        }
                    }
                    if (g_ScanCount == 1u || g_ScanCount == 10u ||
                        ((g_ScanCount % 120u) == 0u && g_ScanCount <= 3600u) ||
                        ((g_ScanCount % 600u) == 0u)) {
                        volatile ULONG *fb = (volatile ULONG *)g_FbVa;
                        SIZE_T stridePx = g_PostInfo.Pitch / 4u;
                        SIZE_T totalPx = g_FbBytes / 4u;
                        SIZE_T midIdx = (SIZE_T)(fbH / 2u) * stridePx + (SIZE_T)(fbW / 2u);
                        SIZE_T botIdx = (SIZE_T)(fbH > 8u ? (fbH - 8u) : 0u) * stridePx + (SIZE_T)(fbW / 2u);
                        ULONG p0 = (totalPx > 0u) ? fb[0] : 0u;
                        ULONG p1 = (midIdx < totalPx) ? fb[midIdx] : 0u;
                        ULONG p2 = (botIdx < totalPx) ? fb[botIdx] : 0u;
                        ULONG avg = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanUsSum / g_ScanWinCount) : us;
                        ULONG avgRows = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanRowsSum / g_ScanWinCount) : dirtyRows;
                        ULONG flips = (ULONG)InterlockedCompareExchange(&g_FlipCount, 0, 0);
                        LogPrint("disp: scanout #%u flips=%u last=%u us avg=%u us max=%u us rows=%u/%u (%ux%u rot=%u pitch=%u->%u bo=%u px=%08x/%08x/%08x)\n",
                                 g_ScanCount, flips, us, avg, g_ScanUsMax, avgRows, copyH, copyW, copyH, swRot,
                                 srcPitch, g_PostInfo.Pitch, (al->Bo != NULL) ? 1u : 0u, p0, p1, p2);
                        g_ScanWinCount = 0;
                        g_ScanUsSum = 0;
                        g_ScanUsMax = 0;
                        g_ScanRowsSum = 0;
                    }
                }
            }
            if (tmpMdl != NULL) {
                GartUnmapVa(src, tmpMdl);
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

VOID DispSystemDisplayEnable(VOID)
{
    /* Called at HIGH_LEVEL during Windows BugCheck (DxgkDdiSystemDisplayEnable) with other CPUs
     * halted: never block on any mutex/spinlock, and revert all active MDP VIG pipes back
     * to the GOP splash framebuffer (0xD5100000) so the BSOD screen is visible! */
    g_ZeroCopyHwVerified = FALSE;
    InterlockedExchange(&g_DisplayBlank, 0);
    if (g_MdpVa != NULL && g_ScanPipeCount > 0u && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        ULONG rightFbPa = fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u);
        for (ULONG p = 0u; p < g_ScanPipeCount; p++) {
            ULONG off = g_ScanPipeOff[p];
            ULONG pipePa = g_ScanPipeRightSplit[p] ? rightFbPa : fbPa;
            if (g_OrigUnpackValid && g_CurPipeUnpack[p] != g_OrigPipeUnpack[p]) {
                MmioW32(g_MdpVa, off + DPU_SSPP_SRC_UNPACK_PATTERN, g_OrigPipeUnpack[p]);
                g_CurPipeUnpack[p] = g_OrigPipeUnpack[p];
            }
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC0_ADDR, pipePa);
            MmioW32(g_MdpVa, off + DPU_SSPP_SRC_YSTRIDE0, g_PostInfo.Pitch);
        }
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
        g_LastDirectPa = 0ULL;
        g_ShadowDirty = TRUE;
        KeMemoryBarrier();
    }
}

VOID DispSystemWrite(PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y)
{
    UINT row, copyW, copyH;

    if (g_FbVa == NULL || Src == NULL || X >= g_PostInfo.Width || Y >= g_PostInfo.Height) {
        return;
    }
    if (g_LastDirectPa != 0ULL) {
        DispSystemDisplayEnable();
    }
    g_ShadowDirty = TRUE;
    copyW = (X + W > g_PostInfo.Width) ? (g_PostInfo.Width - X) : W;
    copyH = (Y + H > g_PostInfo.Height) ? (g_PostInfo.Height - Y) : H;
    for (row = 0; row < copyH; row++) {
        RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)(Y + row) * g_PostInfo.Pitch + (SIZE_T)X * 4u,
                      (const UCHAR *)Src + (SIZE_T)row * Stride,
                      (SIZE_T)copyW * 4u);
    }
    KeMemoryBarrier();
}

NTSTATUS DispSetSourceAddress(const DXGKARG_SETVIDPNSOURCEADDRESS *A)
{
    static ULONG flipLog = 0;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->VidPnSourceId != 0u) {
        return STATUS_SUCCESS;
    }
    InterlockedIncrement(&g_FlipCount);
    ULONG flipFence = (A->hAllocation != NULL && ((A740_ALLOCATION *)A->hAllocation)->Bo != NULL)
                    ? MsmBoLastFenceFast(((A740_ALLOCATION *)A->hAllocation)->Bo)
                    : 0u;
    {
        A740_ALLOCATION *al = (A740_ALLOCATION *)A->hAllocation;
        if (al != NULL) {
            InterlockedExchange(&g_FlipScaled,
                (al->Desc.width == TB710_QSEED_SRC_W &&
                 al->Desc.height == TB710_QSEED_SRC_H) ? 1 : 0);
        }
    }
    {
        LONG gen = InterlockedIncrement(&g_FlipGen);
        g_FlipAddr = A->PrimaryAddress;
        InterlockedExchange(&g_FlipFence, (LONG)flipFence);
        if (A->hAllocation != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, A->hAllocation);
        }
        InterlockedExchange(&g_FlipGenDone, gen);
    }
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && ++flipLog <= 16) {
        LogPrint("disp: SetVidPnSourceAddress alloc=%p addr=0x%llx flags=0x%x irql=%u\n",
                 A->hAllocation, (ULONGLONG)A->PrimaryAddress.QuadPart,
                 A->Flags.Value, KeGetCurrentIrql());
    }
    if (DispTryImmediateDirectFlip((A740_ALLOCATION *)A->hAllocation, A->PrimaryAddress, 0ULL, flipFence)) {
        return STATUS_SUCCESS;
    }
    if (!g_DispStarted) {
        return STATUS_SUCCESS;
    }
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
        DispKickScanout();
    } else {
        KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
    }
    return STATUS_SUCCESS;
}

static volatile LONG g_VsyncSuspended = 0;

static VOID DispEnterLowPower(VOID)
{
    KIRQL irql;
    if (InterlockedExchange(&g_DispLowPower, 1) != 0) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
        InterlockedExchange(&g_VsyncSuspended, 1);
        InterlockedExchange(&g_VsyncEnabled, 0);
    }
    if (g_VsyncTimer != NULL) {
        (VOID)ExCancelTimer(g_VsyncTimer, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
    DispHwPanelSleep();
    LogPrint("disp: S0ix low-power: VSync paused, GPU->F2\n");
    EngNotifyFState(2u);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        (void)HwSetPowerFState(2u);
    }
}

static VOID DispExitLowPower(VOID)
{
    BOOLEAN wasLow = (InterlockedExchange(&g_DispLowPower, 0) != 0) ? TRUE : FALSE;
    if (!wasLow && InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) == 0) {
        return;
    }
    if (wasLow) {
        EngNotifyFState(0u);
        /* Restore CX/MX/MXC/MMCX rails to NOMINAL synchronously before un-gating display clocks */
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            (void)HwSetPowerFState(0u);
        }
    }
    DispHwPanelWake();
    if (wasLow) {
        LogPrint("disp: S0ix resume: GPU->F0\n");
        if (InterlockedExchange(&g_VsyncSuspended, 0) != 0) {
            DispVsyncEnable(TRUE);
        }
    }
}

static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context)
{
    UNREFERENCED_PARAMETER(SettingGuid);
    UNREFERENCED_PARAMETER(Context);
    if (!g_DispStarted || Value == NULL || ValueLength < sizeof(ULONG)) {
        return STATUS_SUCCESS;
    }
    ULONG st = *(const ULONG *)Value;
    if (st == 0u) {
        LogPrint("disp: ConsoleDisplay OFF -> entering low power\n");
        DispEnterLowPower();
    } else {
        LogPrint("disp: ConsoleDisplay ON(%u) -> exiting low power\n", st);
        DispExitLowPower();
    }
    return STATUS_SUCCESS;
}

VOID DispPrepareHibernate(VOID)
{
    g_DispHibernated = TRUE;
    InterlockedExchange64(&g_ModeSwitchHoldUntilQpc, 0);
    LogPrint("disp: PrepareHibernate (targetHz=%u hwHz=%u pct=%ld)\n",
             DispGetTargetHz(), g_HwPanelHz, InterlockedCompareExchange(&g_BrightnessPct, 0, 0));
    InterlockedExchange(&g_DisplayBlank, 1);
    InterlockedExchange(&g_TargetDbv, 0);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        (VOID)DispHwSetDbv(0u);
        InterlockedExchange(&g_AppliedDbv, 0);
        if (g_ScanLockInit) {
            KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
            DispRestoreMdssSmmu();
            if (g_FbVa != NULL && g_FbBytes > 0u) {
                RtlZeroMemory(g_FbVa, g_FbBytes);
                g_ShadowDirty = TRUE;
            }
            KeReleaseMutex(&g_ScanLock, FALSE);
        }
    }
    DispEnterLowPower();
}

BOOLEAN DispNeedsColdReinit(VOID)
{
    if (g_DispHibernated) {
        return TRUE;
    }
    if (Sy7758NeedsReinit()) {
        return TRUE;
    }
    if (g_ScanPipeCount > 0u && g_ZeroCopyHwVerified && !g_MdssSmmuActive && g_MdssSmmuAttempted) {
        return TRUE;
    }
    if (g_MdpVa != NULL && g_DispCcVa != NULL && g_ScanPipeCount > 0u &&
        g_LastDirectPa != 0ULL && IsG116GateOpenQuiet(g_DispCcVa)) {
        ULONG pipeAddr = MmioR32(g_MdpVa, g_ScanPipeOff[0] + DPU_SSPP_SRC0_ADDR);
        if (pipeAddr == (ULONG)g_PostInfo.PhysicAddress.QuadPart) {
            return TRUE;
        }
    }
    return FALSE;
}

VOID DispResumeCold(VOID)
{
    UINT targetHz;

    LogPrint("disp: DispResumeCold starting (hibernated=%u targetHz=%u savedPct=%ld)\n",
             g_DispHibernated ? 1u : 0u, DispGetTargetHz(),
             InterlockedCompareExchange(&g_BrightnessPct, 0, 0));

    Sy7758ReinitHardware();

    if (g_ScanLockInit) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    }
    /* Do NOT touch newly-booted ABL SMMU when dropping stale VA mapping */
    if (g_AppsSmmuVa != NULL) {
        MmUnmapIoSpace((PVOID)g_AppsSmmuVa, SZ_APPS_SMMU);
        g_AppsSmmuVa = NULL;
    }
    g_MdssSmmuSlotCnt = 0u;
    g_MdssSmmuCbOff = 0u;
    g_MdssSmmuActive = FALSE;
    g_MdssSmmuAttempted = FALSE;
    g_LastDirectPa = 0ULL;

    /* UEFI/ABL cold-booted DPU/DSI/panel cleanly; clear stale sleep-gate flags before ExitLowPower */
    InterlockedExchange(&g_DispHwAsleep, 0);
    g_MdpClkGated = FALSE;
    g_DispClkMask = 0u;
    g_PanelInSleepMode = FALSE;

    DispProbeMdpPipesAndIntf();
    if (g_ZeroCopyHwVerified) {
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: DispResumeCold SMMU bypass setup FAILED -> WC scanout fallback\n");
        }
    }
    g_ShadowDirty = TRUE;
    if (g_ScanLockInit) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }

    targetHz = DispGetTargetHz();
    if (targetHz != g_HwPanelHz && Tb710LookupRefreshMode(targetHz) != NULL) {
        (void)DispHwSetRefreshHz(targetHz);
    }
    g_DispHibernated = FALSE;
    LogPrint("disp: DispResumeCold done (hwHz=%u targetHz=%u smmu=%u sy7758=%u)\n",
             g_HwPanelHz, targetHz, g_MdssSmmuActive ? 1u : 0u, g_SyHwReady ? 1u : 0u);
}

NTSTATUS DispSetPowerState(ULONG Uid, DEVICE_POWER_STATE Ps, POWER_ACTION Action)
{
    LogPrint("disp: SetPowerState uid=0x%x ps=D%u action=%u\n", Uid, (ULONG)Ps - 1u, (ULONG)Action);
    if (Uid == 0u || Uid == DISPLAY_ADAPTER_HW_ID) {
        if (Ps != PowerDeviceD0) {
            InterlockedExchange64(&g_ModeSwitchHoldUntilQpc, 0);
            if (Action == PowerActionHibernate) {
                g_DispHibernated = TRUE;
            }
            InterlockedExchange(&g_DisplayBlank, 1);
            InterlockedExchange(&g_TargetDbv, 0);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(0u);
                InterlockedExchange(&g_AppliedDbv, 0);
                if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                    RtlZeroMemory(g_FbVa, g_FbBytes);
                    g_ShadowDirty = TRUE;
                    KeReleaseMutex(&g_ScanLock, FALSE);
                }
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
            DispEnterLowPower();
        } else {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && DispNeedsColdReinit()) {
                DispResumeCold();
            }
            LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            USHORT dbv = Sy7758LevelToHw((ULONG)pct);
            DispExitLowPower();
            InterlockedExchange(&g_DisplayBlank, 0);
            InterlockedExchange(&g_TargetDbv, (LONG)dbv);
            g_ShadowDirty = TRUE;
            DispKickScanout();
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(dbv);
                InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispSetVisibility(const DXGKARG_SETVIDPNSOURCEVISIBILITY *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: SetVidPnSourceVisibility src=%u vis=%u\n", A->VidPnSourceId, A->Visible);
    if (A->VidPnSourceId != 0u) {
        return STATUS_SUCCESS;
    }
    if (!A->Visible) {
        /* WDDM SetVidPnSourceVisibility(FALSE) is invoked repeatedly during refresh-rate
         * switches and swapchain handoffs without powering down the display. Real blanking
         * enters DispSetPowerState(D3) / DispPrepareHibernate(), so keep backlight & splash steady. */
        InterlockedExchange(&g_DisplayBlank, 1);
    } else {
        InterlockedExchange(&g_DisplayBlank, 0);
        g_ShadowDirty = TRUE;
        DispKickScanout();
        if (InterlockedCompareExchange(&g_AppliedDbv, 0, 0) <= 0) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && Sy7758NeedsReinit()) {
                Sy7758ReinitHardware();
            }
            DispExitLowPower();
            LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            USHORT dbv = Sy7758LevelToHw((ULONG)pct);
            InterlockedExchange(&g_TargetDbv, (LONG)dbv);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(dbv);
                InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispApplyGammaRamp(const D3DKMDT_GAMMA_RAMP *Ramp, BOOLEAN Kick)
{
    static ULONG grLog = 0;
    NTSTATUS st = STATUS_SUCCESS;
    BOOLEAN prevActive = FALSE;
    BOOLEAN active = FALSE;
    ULONG r255 = 0xFFu, g255 = 0xFFu, b255 = 0xFFu;

    if (!g_ScanLockInit) {
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    prevActive = g_LutActive;
    if (Ramp == NULL || Ramp->Type == D3DDDI_GAMMARAMP_DEFAULT || Ramp->Type == D3DDDI_GAMMARAMP_UNINITIALIZED) {
        g_LutActive = FALSE;
        if (prevActive) {
            g_ShadowDirty = TRUE;
        }
    } else if (Ramp->Type == D3DDDI_GAMMARAMP_RGB256x3x16) {
        const D3DDDI_GAMMA_RAMP_RGB256x3x16 *tbl = Ramp->Data.pRgb256x3x16;
        if (tbl == NULL || Ramp->DataSize < sizeof(*tbl)) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG i;
            BOOLEAN isIdentity = TRUE;
            for (i = 0; i < 256u; i++) {
                ULONG r8 = (ULONG)(tbl->Red[i] >> 8);
                ULONG g8 = (ULONG)(tbl->Green[i] >> 8);
                ULONG b8 = (ULONG)(tbl->Blue[i] >> 8);
                g_LutR[i] = r8 << 16;
                g_LutG[i] = g8 << 8;
                g_LutB[i] = b8;
                if (r8 != i || g8 != i || b8 != i) {
                    isIdentity = FALSE;
                }
            }
            g_LutActive = !isIdentity;
            g_ShadowDirty = TRUE;
        }
    } else {
        st = STATUS_NOT_SUPPORTED;
    }
    active = g_LutActive;
    if (active) {
        r255 = g_LutR[255] >> 16;
        g255 = g_LutG[255] >> 8;
        b255 = g_LutB[255];
    }
    KeReleaseMutex(&g_ScanLock, FALSE);

    if (NT_SUCCESS(st) && ((active != prevActive) || grLog < 8u) && grLog < 64u) {
        grLog++;
        LogPrint("disp: GammaRamp type=%u active=%u r255=0x%02x g255=0x%02x b255=0x%02x\n",
                 Ramp ? (ULONG)Ramp->Type : 0u, active ? 1u : 0u,
                 r255, g255, b255);
    }
    if (NT_SUCCESS(st) && Kick && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

NTSTATUS DispUpdateActiveVidPnPresentPath(const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *A)
{
    NTSTATUS st = STATUS_SUCCESS;
    ULONG rawRot;
    BOOLEAN rotChanged = FALSE;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->VidPnPresentPathInfo.VidPnTargetId != 0u) {
        return STATUS_SUCCESS;
    }
    rawRot = (ULONG)A->VidPnPresentPathInfo.ContentTransformation.Rotation;
    if (a740_rot_is_pinned(rawRot)) {
        ULONG normRot = a740_rot_normalize(rawRot);
        LONG prev = InterlockedExchange(&g_ActiveRotation, (LONG)normRot);
        if ((ULONG)prev != normRot) {
            rotChanged = TRUE;
            LogPrint("disp: UpdateActiveVidPnPresentPath rotation %ld -> %u (raw=%u)\n",
                     prev, normRot, rawRot);
            if (g_ScanLockInit) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
        }
    }
    if (A->VidPnPresentPathInfo.GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
        st = DispApplyGammaRamp(&A->VidPnPresentPathInfo.GammaRamp, !rotChanged);
    }
    if (rotChanged && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

static VOID DispInspectVidPnTopology(PDXGKRNL_INTERFACE Dxgk, D3DKMDT_HVIDPN VidPn,
                                     BOOLEAN *HasTarget0, UINT *Target0Hz, UINT *Target0Rot)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;

    *HasTarget0 = FALSE;
    *Target0Hz = 120u;
    if (Target0Rot != NULL) {
        *Target0Rot = A740_ROT_UNINITIALIZED;
    }

    if (Dxgk == NULL || Dxgk->DxgkCbQueryVidPnInterface == NULL || VidPn == NULL) {
        return;
    }
    if (!NT_SUCCESS(Dxgk->DxgkCbQueryVidPnInterface(VidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf)) || vidpnIf == NULL) {
        return;
    }
    if (!NT_SUCCESS(vidpnIf->pfnGetTopology(VidPn, &topo, &topoIf)) || topoIf == NULL) {
        return;
    }
    if (!NT_SUCCESS(topoIf->pfnAcquireFirstPathInfo(topo, &path)) || path == NULL) {
        return;
    }

    while (path != NULL) {
        D3DKMDT_HVIDPNTARGETMODESET tset = NULL;
        const DXGK_VIDPNTARGETMODESET_INTERFACE *tsetIf = NULL;
        const D3DKMDT_VIDPN_TARGET_MODE *tmode = NULL;

        if (path->VidPnTargetId == 0u) {
            *HasTarget0 = TRUE;
            if (Target0Rot != NULL && a740_rot_is_pinned((ULONG)path->ContentTransformation.Rotation)) {
                *Target0Rot = a740_rot_normalize((ULONG)path->ContentTransformation.Rotation);
            }
            if (path->GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
                (VOID)DispApplyGammaRamp(&path->GammaRamp, FALSE);
            }
            if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(VidPn, 0u, &tset, &tsetIf)) && tsetIf != NULL) {
                if (NT_SUCCESS(tsetIf->pfnAcquirePinnedModeInfo(tset, &tmode)) && tmode != NULL) {
                    UINT num = tmode->VideoSignalInfo.VSyncFreq.Numerator;
                    UINT den = tmode->VideoSignalInfo.VSyncFreq.Denominator;
                    *Target0Hz = den ? ((num + den / 2u) / den) : 120u;
                    tsetIf->pfnReleaseModeInfo(tset, tmode);
                }
                vidpnIf->pfnReleaseTargetModeSet(VidPn, tset);
            }
        }

        nextPath = NULL;
        NTSTATUS st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET || !NT_SUCCESS(st)) {
            break;
        }
        path = nextPath;
    }
}

static VOID DispDsiStageBondedCmd(volatile UCHAR *Dsi, ULONG DmaPa, ULONG Len, ULONG SchedLine, BOOLEAN Master)
{
    ULONG v;

    v = MmioR32(Dsi, DSI_REG_TRIG_CTRL);
    v &= ~(0xFu | (1u << 12) | (1u << 16) | (0x7u << 17));
    v |= 4u; /* TRIGGER_SW */
    MmioW32(Dsi, DSI_REG_TRIG_CTRL, v);

    MmioW32(Dsi, DSI_REG_DMA_SCHED_CTRL2, 0u);
    MmioW32(Dsi, DSI_REG_DMA_SCHED_CTRL, 0u);
    if ((MmioR32(Dsi, DSI_REG_STATUS0) & 0x8u) != 0u) {
        MmioW32(Dsi, DSI_REG_DMA_SCHED_CTRL, 0x10000000u | (SchedLine & 0xFFFFu));
    }

    v = MmioR32(Dsi, DSI_REG_CMD_DMA_CTRL);
    v &= ~DSI_CMD_DMA_CFG_MASK;
    v |= DSI_CMD_DMA_BROADCAST_EN | DSI_CMD_DMA_FROM_FB | DSI_CMD_DMA_LOW_POWER;
    if (Master) {
        v |= DSI_CMD_DMA_BROADCAST_MSTR;
    }
    MmioW32(Dsi, DSI_REG_CMD_DMA_CTRL, v);

    v = MmioR32(Dsi, DSI_REG_CMD_DMA_CTRL1);
    v &= ~(1u << 1); /* clear MULTI_DMA_BURST_EN */
    MmioW32(Dsi, DSI_REG_CMD_DMA_CTRL1, v);

    v = MmioR32(Dsi, DSI_REG_DMA_FIFO_CTRL);
    v |= 0x00110000u; /* disable read/write watermarks */
    MmioW32(Dsi, DSI_REG_DMA_FIFO_CTRL, v);

    v = MmioR32(Dsi, DSI_REG_VBIF_CTRL);
    v |= 0x7u;
    MmioW32(Dsi, DSI_REG_VBIF_CTRL, v);

    MmioW32(Dsi, DSI_REG_DMA_BASE, DmaPa);
    MmioW32(Dsi, DSI_REG_DMA_LEN, Len & 0x00FFFFFFu);

    /* Clear stale CMD_DMA_DONE/BTA_DONE W1C status without modifying IRQ enable masks */
    v = MmioR32(Dsi, DSI_REG_INTR_CTRL);
    MmioW32(Dsi, DSI_REG_INTR_CTRL, (v & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
}

/*
 * Send stock NT36532 4-command batched LP DCS rate sequence (ff 10 / fb 01 / b2 xx / b3 yy)
 * over bonded dual-DSI DMA during video mode VFP (matches stock msm_drm.ko + dsi_manager.c):
 *   - Schedule at line 2235 (vbp+vpw+vactive+1 = line 1 of VFP for all 5 modes)
 *   - Stage DSI0 (master) + DSI1 (slave), trigger slave DSI1 FIRST then master DSI0
 */
static BOOLEAN DispDsiSendFpsDcs(UINT PrevHz, UCHAR B2, UCHAR B3)
{
    static const UCHAR kCmdRegs[4] = { 0xFFu, 0xFBu, 0xB2u, 0xB3u };
    UCHAR cmdVals[4] = { 0x10u, 0x01u, B2, B3 };
    const ULONG schedLine = TB710_DSI_DMA_SCHED_LINE;
    ULONG waitMs = 0u, intr0 = 0u, intr1 = 0u, st0 = 0u, st1 = 0u;
    ULONG origDma0, origDma1, origCtrl1_0, origCtrl1_1;
    BOOLEAN done0 = FALSE, done1 = FALSE;
    LARGE_INTEGER oneMs;
    oneMs.QuadPart = -10000LL;

    if (g_DsiCmdStuck || g_Dsi0Va == NULL || g_Dsi1Va == NULL || g_DsiCmdVa == NULL ||
        g_DsiCmdPa == 0ULL || g_DsiCmdPa > 0xFFFFFFFFULL || g_DispCcVa == NULL) {
        LogPrint("disp: DSI DCS skip (stuck=%u pa=0x%llx)\n", g_DsiCmdStuck ? 1u : 0u, g_DsiCmdPa);
        return FALSE;
    }
    if (!IsG116GateOpen(g_DispCcVa, TRUE) ||
        (MmioR32(g_DispCcVa, SHENG_CC_ESC1_CBCR) & 0x80000001u) != 1u) {
        LogPrint("disp: DSI DCS skip (ESC0/ESC1 clock closed)\n");
        return FALSE;
    }
    st0 = MmioR32(g_Dsi0Va, DSI_REG_STATUS0);
    st1 = MmioR32(g_Dsi1Va, DSI_REG_STATUS0);
    if ((st0 & 0x8u) == 0u || (st1 & 0x8u) == 0u || (st0 & 0x3u) != 0u || (st1 & 0x3u) != 0u) {
        LogPrint("disp: DSI DCS skip (bad pre-state st=0x%x/0x%x)\n", st0, st1);
        return FALSE;
    }
    if (!g_MdssSmmuActive) {
        if (!DispSetupMdssSmmuBypass()) {
            LogPrint("disp: DSI DCS skip (MDSS SMMU bypass unavailable)\n");
            return FALSE;
        }
    }

    /* Pack 4x 2-byte DCS Long Write (0x39) in MSM embedded DMA format (8B each = 32B total) */
    for (ULONG i = 0u; i < 4u; i++) {
        PUCHAR p = g_DsiCmdVa + i * 8u;
        p[0] = 0x02u;                            /* WC LSB = 2 */
        p[1] = 0x00u;                            /* WC MSB = 0 */
        p[2] = 0x39u;                            /* MIPI_DSI_DCS_LONG_WRITE, VC=0 */
        p[3] = (i == 3u) ? 0xC0u : 0x40u;        /* BIT(6)=LONG, BIT(7)=LAST on final cmd */
        p[4] = kCmdRegs[i];
        p[5] = cmdVals[i];
        p[6] = 0xFFu;
        p[7] = 0xFFu;
    }
    KeMemoryBarrier();
    __dsb(_ARM64_BARRIER_SY);

    /* Wait for active display window [250..1950) so schedLine=2235 is ahead in this frame.
     * Use short stalls rather than KeDelayExecutionThread so 15.6ms OS tick cannot overshoot a 5.6ms 144Hz window. */
    for (ULONG w = 0u; w < 150u; w++) {
        ULONG ln = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (ln >= 250u && ln < 1950u) {
            break;
        }
        KeStallExecutionProcessor(200u);
    }

    origDma0    = MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL);
    origDma1    = MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL);
    origCtrl1_0 = MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL1);
    origCtrl1_1 = MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL1);

    DispDsiStageBondedCmd(g_Dsi0Va, (ULONG)g_DsiCmdPa, 32u, schedLine, TRUE);
    DispDsiStageBondedCmd(g_Dsi1Va, (ULONG)g_DsiCmdPa, 32u, schedLine, FALSE);

    /* Stock bonded trigger order: arm slave DSI1 FIRST, then kickoff master DSI0 */
    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Dsi1Va, DSI_REG_TRIG_DMA, 1u);
    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Dsi0Va, DSI_REG_TRIG_DMA, 1u);

    for (waitMs = 0u; waitMs < 80u; waitMs++) {
        intr0 = MmioR32(g_Dsi0Va, DSI_REG_INTR_CTRL);
        intr1 = MmioR32(g_Dsi1Va, DSI_REG_INTR_CTRL);
        if ((intr0 & DSI_INTR_CMD_DMA_DONE) != 0u) done0 = TRUE;
        if ((intr1 & DSI_INTR_CMD_DMA_DONE) != 0u) done1 = TRUE;
        if (done0 && done1) {
            break;
        }
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            KeDelayExecutionThread(KernelMode, FALSE, &oneMs);
        } else {
            KeStallExecutionProcessor(1000u);
        }
    }

    MmioW32(g_Dsi0Va, DSI_REG_INTR_CTRL, (MmioR32(g_Dsi0Va, DSI_REG_INTR_CTRL) & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
    MmioW32(g_Dsi1Va, DSI_REG_INTR_CTRL, (MmioR32(g_Dsi1Va, DSI_REG_INTR_CTRL) & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
    st0 = MmioR32(g_Dsi0Va, DSI_REG_STATUS0);
    st1 = MmioR32(g_Dsi1Va, DSI_REG_STATUS0);
    if (done0 && done1) {
        MmioW32(g_Dsi0Va, DSI_REG_DMA_SCHED_CTRL, 0u);
        MmioW32(g_Dsi1Va, DSI_REG_DMA_SCHED_CTRL, 0u);
        MmioW32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL1, origCtrl1_0);
        MmioW32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL1, origCtrl1_1);
        MmioW32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL, origDma0);
        MmioW32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL, origDma1);
    } else if (((st0 | st1) & 0x3u) != 0u) {
        /* Never clear broadcast/free DMA buffer while a stuck engine still references g_DsiCmdPa */
        g_DsiCmdStuck = TRUE;
    }

    LogPrint("disp: DSI LP DCS b2=0x%02x b3=0x%02x (prev=%uHz sched=%u) -> done=%u/%u wait=%ums intr=0x%x/0x%x st=0x%x/0x%x fifo=0x%x/0x%x\n",
             (ULONG)B2, (ULONG)B3, PrevHz, schedLine,
             done0 ? 1u : 0u, done1 ? 1u : 0u, waitMs,
             intr0, intr1, st0, st1,
             MmioR32(g_Dsi0Va, DSI_REG_FIFO_STATUS),
             MmioR32(g_Dsi1Va, DSI_REG_FIFO_STATUS));
    return (done0 && done1) ? TRUE : FALSE;
}

static VOID DispSleepMs(ULONG Ms)
{
    LARGE_INTEGER li;
    if (Ms == 0u) return;
    li.QuadPart = -((LONGLONG)Ms * 10000LL);
    KeDelayExecutionThread(KernelMode, FALSE, &li);
}

/* Optional HKLM\...\Services\Adreno750\Parameters\DispSleepMode (REG_DWORD):
 *   0 = backlight-only (legacy fallback)
 *   1 = SY7758 boost off + DCS 0x28 + DPU INTF stop + Dual-DSI video stop + MDP_CBCR gate (default)
 *   2 = Mode 1 + DCS 0x10 SLEEP_IN / 0x11 SLEEP_OUT */
static ULONG DispQuerySleepMode(VOID)
{
    UNICODE_STRING keyPath, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    ULONG mode = 1u;
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + sizeof(ULONG)];
    ULONG resLen = 0u;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return 0u;
    }
    RtlInitUnicodeString(&keyPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno750\\Parameters");
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenKey(&hKey, KEY_QUERY_VALUE, &oa))) {
        RtlInitUnicodeString(&valName, L"DispSleepMode");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &resLen))) {
            PKEY_VALUE_PARTIAL_INFORMATION kv = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
            if (kv->Type == REG_DWORD && kv->DataLength >= sizeof(ULONG)) {
                ULONG v = *(const ULONG *)kv->Data;
                if (v <= 2u) {
                    mode = v;
                }
            }
        }
        ZwClose(hKey);
    }
    return mode;
}

static BOOLEAN DispDsiSendShortDcs(UCHAR Cmd, BOOLEAN VideoActive)
{
    const ULONG schedLine = TB710_DSI_DMA_SCHED_LINE;
    ULONG waitMs = 0u, intr0 = 0u, intr1 = 0u, st0 = 0u, st1 = 0u;
    ULONG origDma0, origDma1, origCtrl1_0, origCtrl1_1;
    BOOLEAN done0 = FALSE, done1 = FALSE;

    if (g_DsiCmdStuck || g_Dsi0Va == NULL || g_Dsi1Va == NULL || g_DsiCmdVa == NULL ||
        g_DsiCmdPa == 0ULL || g_DsiCmdPa > 0xFFFFFFFFULL || g_DispCcVa == NULL) {
        return FALSE;
    }
    if ((MmioR32(g_DispCcVa, SHENG_CC_ESC0_CBCR) & 0x80000001u) != 1u ||
        (MmioR32(g_DispCcVa, SHENG_CC_ESC1_CBCR) & 0x80000001u) != 1u) {
        LogPrint("disp: DSI short DCS 0x%02x skip (ESC clock closed)\n", (ULONG)Cmd);
        return FALSE;
    }
    st0 = MmioR32(g_Dsi0Va, DSI_REG_STATUS0);
    st1 = MmioR32(g_Dsi1Va, DSI_REG_STATUS0);
    if (((st0 | st1) & 0x3u) != 0u) {
        LogPrint("disp: DSI short DCS 0x%02x skip (CMD busy st=0x%x/0x%x)\n", (ULONG)Cmd, st0, st1);
        return FALSE;
    }
    if (VideoActive && ((st0 & 0x8u) == 0u || (st1 & 0x8u) == 0u)) {
        LogPrint("disp: DSI short DCS 0x%02x skip (video inactive st=0x%x/0x%x)\n", (ULONG)Cmd, st0, st1);
        return FALSE;
    }
    if (!g_MdssSmmuActive && !DispSetupMdssSmmuBypass()) {
        LogPrint("disp: DSI short DCS 0x%02x skip (SMMU bypass unavailable)\n", (ULONG)Cmd);
        return FALSE;
    }

    /* MSM DSI embedded DMA format for DCS Short Write (0 params, DT=0x05): 4 bytes */
    g_DsiCmdVa[0] = Cmd;
    g_DsiCmdVa[1] = 0x00u;
    g_DsiCmdVa[2] = 0x05u; /* MIPI_DSI_DCS_SHORT_WRITE */
    g_DsiCmdVa[3] = 0x80u; /* BIT(7)=LAST, BIT(6)=0 (SHORT) */
    KeMemoryBarrier();
    __dsb(_ARM64_BARRIER_SY);

    if (VideoActive && g_MdpVa != NULL) {
        for (ULONG w = 0u; w < 150u; w++) {
            ULONG ln = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (ln >= 250u && ln < 1950u) {
                break;
            }
            KeStallExecutionProcessor(200u);
        }
    }

    origDma0    = MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL);
    origDma1    = MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL);
    origCtrl1_0 = MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL1);
    origCtrl1_1 = MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL1);

    DispDsiStageBondedCmd(g_Dsi0Va, (ULONG)g_DsiCmdPa, 4u, schedLine, TRUE);
    DispDsiStageBondedCmd(g_Dsi1Va, (ULONG)g_DsiCmdPa, 4u, schedLine, FALSE);

    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Dsi1Va, DSI_REG_TRIG_DMA, 1u);
    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Dsi0Va, DSI_REG_TRIG_DMA, 1u);

    for (waitMs = 0u; waitMs < 80u; waitMs++) {
        intr0 = MmioR32(g_Dsi0Va, DSI_REG_INTR_CTRL);
        intr1 = MmioR32(g_Dsi1Va, DSI_REG_INTR_CTRL);
        if ((intr0 & DSI_INTR_CMD_DMA_DONE) != 0u) done0 = TRUE;
        if ((intr1 & DSI_INTR_CMD_DMA_DONE) != 0u) done1 = TRUE;
        if (done0 && done1) {
            break;
        }
        KeStallExecutionProcessor(500u);
    }

    MmioW32(g_Dsi0Va, DSI_REG_INTR_CTRL, (MmioR32(g_Dsi0Va, DSI_REG_INTR_CTRL) & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
    MmioW32(g_Dsi1Va, DSI_REG_INTR_CTRL, (MmioR32(g_Dsi1Va, DSI_REG_INTR_CTRL) & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
    st0 = MmioR32(g_Dsi0Va, DSI_REG_STATUS0);
    st1 = MmioR32(g_Dsi1Va, DSI_REG_STATUS0);
    if (done0 && done1) {
        MmioW32(g_Dsi0Va, DSI_REG_DMA_SCHED_CTRL, 0u);
        MmioW32(g_Dsi1Va, DSI_REG_DMA_SCHED_CTRL, 0u);
        MmioW32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL1, origCtrl1_0);
        MmioW32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL1, origCtrl1_1);
        MmioW32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL, origDma0);
        MmioW32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL, origDma1);
    } else if (((st0 | st1) & 0x3u) != 0u) {
        g_DsiCmdStuck = TRUE;
    }

    LogPrint("disp: DSI short DCS 0x%02x (vid=%u) -> done=%u/%u wait=%u intr=0x%x/0x%x st=0x%x/0x%x\n",
             (ULONG)Cmd, VideoActive ? 1u : 0u,
             done0 ? 1u : 0u, done1 ? 1u : 0u, waitMs, intr0, intr1, st0, st1);
    return (done0 && done1) ? TRUE : FALSE;
}

/* NT36532 stock reset sequence on TLMM GPIO 133 (0x0F185000): LOW 10ms -> HIGH 10ms -> LOW 10ms -> HIGH 10ms */
static BOOLEAN DispNt36532Reset(VOID)
{
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *va;
    ULONG origCtl, origIo;

    pa.QuadPart = (LONGLONG)TLMM_GPIO133_PHYS;
    va = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x1000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (va == NULL) {
        LogPrint("disp: NT36532 GPIO133 map failed\n");
        return FALSE;
    }
    origCtl = MmioR32(va, TLMM_CTL_OFF);
    origIo  = MmioR32(va, TLMM_IO_OFF);
    MmioW32(va, TLMM_CTL_OFF, (origCtl & ~TLMM_MUX_MASK) | TLMM_OE_BIT);
    MmioW32(va, TLMM_IO_OFF, 0u); DispSleepMs(10u);
    MmioW32(va, TLMM_IO_OFF, 2u); DispSleepMs(10u);
    MmioW32(va, TLMM_IO_OFF, 0u); DispSleepMs(10u);
    MmioW32(va, TLMM_IO_OFF, 2u); DispSleepMs(10u);
    MmUnmapIoSpace((PVOID)va, 0x1000u);
    LogPrint("disp: NT36532 GPIO133 reset origCtl=0x%x origIo=0x%x -> ok=1\n", origCtl, origIo);
    return TRUE;
}

static BOOLEAN DispDsiSendLpOne(UCHAR Dt, const UCHAR *Payload, ULONG Len, ULONG WaitMs)
{
    ULONG dmaLen = A740DsiPackEmbeddedDma(Dt, Payload, Len, g_DsiCmdVa, PAGE_SIZE);
    ULONG intr0 = 0u, intr1 = 0u;
    BOOLEAN done0 = FALSE, done1 = FALSE;

    if (dmaLen == 0u) return FALSE;
    KeMemoryBarrier();
    __dsb(_ARM64_BARRIER_SY);

    DispDsiStageBondedCmd(g_Dsi0Va, (ULONG)g_DsiCmdPa, dmaLen, TB710_DSI_DMA_SCHED_LINE, TRUE);
    DispDsiStageBondedCmd(g_Dsi1Va, (ULONG)g_DsiCmdPa, dmaLen, TB710_DSI_DMA_SCHED_LINE, FALSE);

    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Dsi1Va, DSI_REG_TRIG_DMA, 1u);
    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_Dsi0Va, DSI_REG_TRIG_DMA, 1u);

    for (ULONG w = 0u; w < 1600u; w++) {
        intr0 = MmioR32(g_Dsi0Va, DSI_REG_INTR_CTRL);
        intr1 = MmioR32(g_Dsi1Va, DSI_REG_INTR_CTRL);
        if ((intr0 & DSI_INTR_CMD_DMA_DONE) != 0u) done0 = TRUE;
        if ((intr1 & DSI_INTR_CMD_DMA_DONE) != 0u) done1 = TRUE;
        if (done0 && done1) break;
        KeStallExecutionProcessor(50u);
    }

    MmioW32(g_Dsi0Va, DSI_REG_INTR_CTRL, (MmioR32(g_Dsi0Va, DSI_REG_INTR_CTRL) & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
    MmioW32(g_Dsi1Va, DSI_REG_INTR_CTRL, (MmioR32(g_Dsi1Va, DSI_REG_INTR_CTRL) & DSI_INTR_ENABLE_MASKS) | DSI_INTR_CMD_DMA_DONE | DSI_INTR_BTA_DONE);
    if (!done0 || !done1) {
        ULONG st0 = MmioR32(g_Dsi0Va, DSI_REG_STATUS0);
        ULONG st1 = MmioR32(g_Dsi1Va, DSI_REG_STATUS0);
        if (((st0 | st1) & 0x3u) != 0u) g_DsiCmdStuck = TRUE;
        LogPrint("disp: NT36532 LP cmd dt=0x%02x reg=0x%02x len=%u FAIL intr=0x%x/0x%x st=0x%x/0x%x\n",
                 (ULONG)Dt, (ULONG)Payload[0], Len, intr0, intr1, st0, st1);
        return FALSE;
    }
    if (WaitMs > 0u) {
        DispSleepMs(WaitMs);
    }
    return TRUE;
}

/* Full stock Lenovo TB710FU NT36532 init + VESA DSC 1.2 PPS + SLEEP_OUT/DISPLAY_ON sequence
 * (verbatim from DTBO qcom,mdss_dsi_nt36532_wqhd_dual_dsi_dsc_vid + Linux panel-nt36532-wqhd-dual-dsi-dsc.c). */
static BOOLEAN DispNt36532SendInitSeq(VOID)
{
    static const UCHAR kPrePage10Stream[] = {
        0x15u, 0x02u, 0xFFu, 0x2Au, 0x15u, 0x02u, 0xFBu, 0x01u, 0x39u, 0x03u, 0xBCu, 0x66u, 0x06u, 0x15u, 0x02u, 0xFFu,
        0xF0u, 0x15u, 0x02u, 0xFBu, 0x01u, 0x15u, 0x02u, 0xFAu, 0x05u, 0x15u, 0x02u, 0x76u, 0x16u, 0x15u, 0x02u, 0xFFu,
        0x27u, 0x15u, 0x02u, 0xFBu, 0x01u, 0x15u, 0x02u, 0xD0u, 0x13u, 0x15u, 0x02u, 0xD1u, 0x54u, 0x15u, 0x02u, 0xD2u,
        0x38u, 0x15u, 0x02u, 0xDEu, 0x40u, 0x15u, 0x02u, 0xDFu, 0x02u, 0x15u, 0x02u, 0xFFu, 0x23u, 0x15u, 0x02u, 0xFBu,
        0x01u, 0x15u, 0x02u, 0x00u, 0x80u, 0x15u, 0x02u, 0x05u, 0x24u, 0x15u, 0x02u, 0x07u, 0x00u, 0x15u, 0x02u, 0x08u,
        0x01u, 0x15u, 0x02u, 0x09u, 0xC2u, 0x15u, 0x02u, 0x10u, 0x00u, 0x15u, 0x02u, 0x11u, 0x03u, 0x15u, 0x02u, 0x12u,
        0xEBu, 0x15u, 0x02u, 0x15u, 0x15u, 0x15u, 0x02u, 0x16u, 0x13u, 0x15u, 0x02u, 0x30u, 0xFFu, 0x15u, 0x02u, 0x31u,
        0xFFu, 0x15u, 0x02u, 0x32u, 0xFFu, 0x15u, 0x02u, 0x33u, 0xFCu, 0x15u, 0x02u, 0x34u, 0xF9u, 0x15u, 0x02u, 0x35u,
        0xF5u, 0x15u, 0x02u, 0x36u, 0xF2u, 0x15u, 0x02u, 0x37u, 0xF0u, 0x15u, 0x02u, 0x38u, 0xEDu, 0x15u, 0x02u, 0x39u,
        0xEBu, 0x15u, 0x02u, 0x3Au, 0xE8u, 0x15u, 0x02u, 0x3Bu, 0xE5u, 0x15u, 0x02u, 0x3Du, 0xE3u, 0x15u, 0x02u, 0x3Fu,
        0xE0u, 0x15u, 0x02u, 0x40u, 0xDEu, 0x15u, 0x02u, 0x41u, 0xDBu, 0x15u, 0x02u, 0x58u, 0xFFu, 0x15u, 0x02u, 0x59u,
        0xFFu, 0x15u, 0x02u, 0x5Au, 0xFAu, 0x15u, 0x02u, 0x5Bu, 0xF7u, 0x15u, 0x02u, 0x5Cu, 0xF2u, 0x15u, 0x02u, 0x5Du,
        0xEBu, 0x15u, 0x02u, 0x5Eu, 0xE3u, 0x15u, 0x02u, 0x5Fu, 0xD9u, 0x15u, 0x02u, 0x60u, 0xD1u, 0x15u, 0x02u, 0x61u,
        0xCCu, 0x15u, 0x02u, 0x62u, 0xC7u, 0x15u, 0x02u, 0x63u, 0xBFu, 0x15u, 0x02u, 0x64u, 0xBAu, 0x15u, 0x02u, 0x65u,
        0xB5u, 0x15u, 0x02u, 0x66u, 0xB0u, 0x15u, 0x02u, 0x67u, 0xABu, 0x15u, 0x02u, 0x19u, 0x00u, 0x15u, 0x02u, 0x1Au,
        0x02u, 0x15u, 0x02u, 0x1Bu, 0x04u, 0x15u, 0x02u, 0x1Cu, 0x08u, 0x15u, 0x02u, 0x1Du, 0x0Eu, 0x15u, 0x02u, 0x1Eu,
        0x14u, 0x15u, 0x02u, 0x1Fu, 0x18u, 0x15u, 0x02u, 0x20u, 0x1Eu, 0x15u, 0x02u, 0x21u, 0x22u, 0x15u, 0x02u, 0x22u,
        0x26u, 0x15u, 0x02u, 0x23u, 0x2Au, 0x15u, 0x02u, 0x24u, 0x30u, 0x15u, 0x02u, 0x25u, 0x34u, 0x15u, 0x02u, 0x26u,
        0x38u, 0x15u, 0x02u, 0x27u, 0x3Cu, 0x15u, 0x02u, 0x28u, 0x3Fu, 0x15u, 0x02u, 0x29u, 0x10u, 0x15u, 0x02u, 0x2Bu,
        0x28u, 0x15u, 0x02u, 0xFFu, 0x25u, 0x15u, 0x02u, 0xFBu, 0x01u, 0x39u, 0x02u, 0xC0u, 0x0Cu, 0x15u, 0x02u, 0xFFu,
        0x24u, 0x15u, 0x02u, 0xFBu, 0x01u, 0x39u, 0x02u, 0x98u, 0x80u,
    };
    static const UCHAR kHighRateF0Stream[] = {
        0x15u, 0x02u, 0xFFu, 0xF0u, 0x15u, 0x02u, 0xFBu, 0x01u, 0x15u, 0x02u, 0xFAu, 0x05u, 0x15u, 0x02u, 0x76u, 0x16u,
    };
    static const UCHAR kPage10PrePps[] = {
        0x15u, 0x02u, 0xFFu, 0x10u,
        0x15u, 0x02u, 0xFBu, 0x01u,
        0x39u, 0x03u, 0x51u, 0x0Fu, 0xFFu,
        0x15u, 0x02u, 0x53u, 0x24u,
        0x15u, 0x02u, 0x55u, 0x01u,
        0x39u, 0x07u, 0x3Bu, 0x03u, 0xEAu, 0x1Au, 0x04u, 0x04u, 0x00u,
        0x15u, 0x02u, 0x90u, 0x03u,
        0x39u, 0x11u, 0x91u, 0xABu, 0xA8u, 0x00u, 0x14u, 0xD2u, 0x00u, 0x00u, 0x00u, 0x02u, 0x2Bu, 0x00u, 0x0Bu, 0x05u, 0x7Au, 0x03u, 0x68u,
        0x39u, 0x03u, 0x92u, 0x10u, 0xE0u,
    };
    /* Exact 128-byte VESA DSC 1.2 PPS (3200x2000, slice 800x20, 10bpc/8bpp, first_line_bpg=13) */
    static const UCHAR kDscPps[128] = {
        0x12u, 0x00u, 0x00u, 0xABu, 0x30u, 0x80u, 0x07u, 0xD0u, 0x0Cu, 0x80u, 0x00u, 0x14u, 0x03u, 0x20u, 0x03u, 0x20u,
        0x02u, 0x00u, 0x02u, 0xB2u, 0x00u, 0x20u, 0x02u, 0x2Bu, 0x00u, 0x0Bu, 0x00u, 0x0Du, 0x05u, 0x7Au, 0x03u, 0x68u,
        0x18u, 0x00u, 0x10u, 0xE0u, 0x07u, 0x10u, 0x20u, 0x00u, 0x06u, 0x0Fu, 0x0Fu, 0x33u, 0x0Eu, 0x1Cu, 0x2Au, 0x38u,
        0x46u, 0x54u, 0x62u, 0x69u, 0x70u, 0x77u, 0x79u, 0x7Bu, 0x7Du, 0x7Eu, 0x02u, 0x02u, 0x22u, 0x00u, 0x2Au, 0x40u,
        0x2Au, 0xBEu, 0x3Au, 0xFCu, 0x3Au, 0xFAu, 0x3Au, 0xF8u, 0x3Bu, 0x38u, 0x3Bu, 0x78u, 0x3Bu, 0xB6u, 0x4Bu, 0xB6u,
        0x4Bu, 0xF4u, 0x4Bu, 0xF4u, 0x6Cu, 0x34u, 0x84u, 0x74u,
    };
    ULONG origDma0, origDma1, origCtrl1_0, origCtrl1_1;
    ULONG sent = 0u;
    BOOLEAN ok = TRUE;
    UINT hz = g_HwPanelHz ? g_HwPanelHz : 120u;
    const TB710_REFRESH_MODE *rm = Tb710LookupRefreshMode(hz);
    UCHAR b2 = (rm != NULL) ? rm->DcsB2 : 0x91u;
    UCHAR b3 = (rm != NULL) ? rm->DcsB3 : 0x40u;

    if (g_DsiCmdStuck || g_Dsi0Va == NULL || g_Dsi1Va == NULL || g_DsiCmdVa == NULL ||
        g_DsiCmdPa == 0ULL || g_DsiCmdPa > 0xFFFFFFFFULL || g_DispCcVa == NULL) {
        return FALSE;
    }
    if ((MmioR32(g_DispCcVa, SHENG_CC_ESC0_CBCR) & 0x80000001u) != 1u ||
        (MmioR32(g_DispCcVa, SHENG_CC_ESC1_CBCR) & 0x80000001u) != 1u) {
        LogPrint("disp: NT36532 init skip (ESC clock closed)\n");
        return FALSE;
    }
    if (((MmioR32(g_Dsi0Va, DSI_REG_STATUS0) | MmioR32(g_Dsi1Va, DSI_REG_STATUS0)) & 0x3u) != 0u) {
        LogPrint("disp: NT36532 init skip (CMD busy)\n");
        return FALSE;
    }
    if (!g_MdssSmmuActive && !DispSetupMdssSmmuBypass()) {
        LogPrint("disp: NT36532 init skip (SMMU bypass unavailable)\n");
        return FALSE;
    }

    origDma0    = MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL);
    origDma1    = MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL);
    origCtrl1_0 = MmioR32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL1);
    origCtrl1_1 = MmioR32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL1);

    for (ULONG off = 0u; ok && off + 2u <= sizeof(kPrePage10Stream); ) {
        UCHAR dt = kPrePage10Stream[off];
        ULONG ln = kPrePage10Stream[off + 1u];
        if (off + 2u + ln > sizeof(kPrePage10Stream)) break;
        ok = DispDsiSendLpOne(dt, &kPrePage10Stream[off + 2u], ln, 0u);
        if (ok) sent++;
        off += 2u + ln;
    }
    if (ok && b2 == 0x80u) {
        for (ULONG off = 0u; ok && off + 2u <= sizeof(kHighRateF0Stream); ) {
            UCHAR dt = kHighRateF0Stream[off];
            ULONG ln = kHighRateF0Stream[off + 1u];
            if (off + 2u + ln > sizeof(kHighRateF0Stream)) break;
            ok = DispDsiSendLpOne(dt, &kHighRateF0Stream[off + 2u], ln, 0u);
            if (ok) sent++;
            off += 2u + ln;
        }
    }
    for (ULONG off = 0u; ok && off + 2u <= sizeof(kPage10PrePps); ) {
        UCHAR dt = kPage10PrePps[off];
        ULONG ln = kPage10PrePps[off + 1u];
        if (off + 2u + ln > sizeof(kPage10PrePps)) break;
        ok = DispDsiSendLpOne(dt, &kPage10PrePps[off + 2u], ln, 0u);
        if (ok) sent++;
        off += 2u + ln;
    }
    if (ok) {
        ok = DispDsiSendLpOne(0x0Au, kDscPps, sizeof(kDscPps), 0u);
        if (ok) sent++;
    }
    if (ok) {
        const UCHAR cmd9d[2] = { 0x9Du, 0x01u };
        const UCHAR cmdB2[2] = { 0xB2u, b2 };
        const UCHAR cmdB3[2] = { 0xB3u, b3 };
        const UCHAR cmd11[2] = { 0x11u, 0x00u };
        const UCHAR cmd29[2] = { 0x29u, 0x00u };
        if (ok) { ok = DispDsiSendLpOne(0x15u, cmd9d, 2u, 0u);   if (ok) sent++; }
        if (ok) { ok = DispDsiSendLpOne(0x15u, cmdB2, 2u, 0u);   if (ok) sent++; }
        if (ok) { ok = DispDsiSendLpOne(0x15u, cmdB3, 2u, 0u);   if (ok) sent++; }
        if (ok) { ok = DispDsiSendLpOne(0x15u, cmd11, 2u, 120u); if (ok) sent++; }
        if (ok) { ok = DispDsiSendLpOne(0x15u, cmd29, 2u, 20u);  if (ok) sent++; }
    }

    if (ok) {
        MmioW32(g_Dsi0Va, DSI_REG_DMA_SCHED_CTRL, 0u);
        MmioW32(g_Dsi1Va, DSI_REG_DMA_SCHED_CTRL, 0u);
        MmioW32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL1, origCtrl1_0);
        MmioW32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL1, origCtrl1_1);
        MmioW32(g_Dsi0Va, DSI_REG_CMD_DMA_CTRL, origDma0);
        MmioW32(g_Dsi1Va, DSI_REG_CMD_DMA_CTRL, origDma1);
    }
    LogPrint("disp: NT36532 init seq hz=%u (b2=0x%02x b3=0x%02x) sent=%u ok=%u\n",
             hz, (ULONG)b2, (ULONG)b3, sent, ok ? 1u : 0u);
    return ok;
}

static VOID DispHwPanelSleep(VOID)
{
    ULONG mode;
    BOOLEAN dcs28Ok = FALSE, dcs10Ok = FALSE;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_ScanLockInit ||
        g_MdpVa == NULL || g_DispCcVa == NULL || g_Dsi0Va == NULL || g_Dsi1Va == NULL) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) != 0) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }
    mode = DispQuerySleepMode();
    if (mode == 0u || !IsG116GateOpen(g_DispCcVa, FALSE)) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }

    /* Ensure backlight & SY7758 boost are off before panel blank */
    InterlockedExchange(&g_DisplayBlank, 1);
    InterlockedExchange(&g_TargetDbv, 0);
    (VOID)DispHwSetDbv(0u);
    InterlockedExchange(&g_AppliedDbv, 0);

    /* Revert SSPP pipes to splash FB and wait for CTL_FLUSH to latch while INTF timing is still running */
    DispRevertToSplashFbEx(TRUE, NULL);

    /* Serialize against any in-flight DIRQL direct flip before stopping DPU/DSI clocks */
    while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        KeStallExecutionProcessor(1u);
    }
    InterlockedExchange(&g_DispHwAsleep, 1);
    InterlockedExchange(&g_DirectFlipBusy, 0);

    /* 1. Blank panel glass cleanly via DCS DISPLAY_OFF (0x28) while video mode streams in VFP */
    dcs28Ok = DispDsiSendShortDcs(0x28u, TRUE);
    if (dcs28Ok) {
        DispSleepMs((mode >= 2u) ? 50u : 30u);
    }

    /* 2. Stop DPU10 INTF_1 & INTF_2 timing generators -> halts 3.69 GB/s DDR scanout DMA */
    g_SavedIntf1En = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN);
    g_SavedIntf2En = MmioR32(g_MdpVa, DPU_INTF2_OFFSET + DPU_INTF_TIMING_EN);
    MmioW32(g_MdpVa, DPU_INTF2_OFFSET + DPU_INTF_TIMING_EN, 0u);
    MmioW32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN, 0u);
    {
        ULONG lastLn = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        ULONG sameCnt = 0u;
        for (ULONG i = 0u; i < 40u; i++) {
            KeStallExecutionProcessor(1000u);
            ULONG curLn = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (curLn == lastLn) {
                if (++sameCnt >= 3u) break;
            } else {
                lastLn = curLn;
                sameCnt = 0u;
            }
        }
    }

    /* 3. Stop Dual-DSI video mode engines (keep CMD_MODE_EN + DSI_EN + PHY PLL intact) */
    g_SavedDsi0Ctrl = MmioR32(g_Dsi0Va, DSI_REG_CTRL);
    g_SavedDsi1Ctrl = MmioR32(g_Dsi1Va, DSI_REG_CTRL);
    MmioW32(g_Dsi0Va, DSI_REG_CTRL, (g_SavedDsi0Ctrl & ~2u) | 4u);
    MmioW32(g_Dsi1Va, DSI_REG_CTRL, (g_SavedDsi1Ctrl & ~2u) | 4u);
    for (ULONG i = 0u; i < 40u; i++) {
        if (((MmioR32(g_Dsi0Va, DSI_REG_STATUS0) | MmioR32(g_Dsi1Va, DSI_REG_STATUS0)) & 0x8u) == 0u) {
            break;
        }
        KeStallExecutionProcessor(1000u);
    }

    /* 4. Optional Mode 2: send DCS SLEEP_IN (0x10) in LP command mode (keeps VDDIO/VCI/RESX intact for TDDI) */
    g_PanelInSleepMode = FALSE;
    if (mode >= 2u) {
        dcs10Ok = DispDsiSendShortDcs(0x10u, FALSE);
        if (dcs10Ok) {
            g_PanelInSleepMode = TRUE;
            DispSleepMs(120u);
        }
    }

    /* 5. Gate DISP_CC MDP + PCLK0/1 + BYTE0/1 branch clocks (keeps ESC0/1 + AHB + PHY PLL intact) */
    {
        static const ULONG kSleepClks[5] = {
            SHENG_CC_MDP_CBCR, SHENG_CC_PCLK0_CBCR, SHENG_CC_PCLK1_CBCR,
            SHENG_CC_BYTE0_CBCR, SHENG_CC_BYTE1_CBCR
        };
        g_DispClkMask = 0u;
        for (ULONG ci = 0u; ci < 5u; ci++) {
            ULONG cbcr = MmioR32(g_DispCcVa, kSleepClks[ci]);
            if ((cbcr & 1u) != 0u) {
                MmioW32(g_DispCcVa, kSleepClks[ci], cbcr & ~1u);
                g_DispClkMask |= (1u << ci);
            }
        }
        g_MdpClkGated = ((g_DispClkMask & 1u) != 0u);
    }

    LogPrint("disp: HW panel sleep (mode=%u) dcs28=%u dcs10=%u clkMask=0x%x intfEn=%u/%u dsiCtrl=0x%x/0x%x st=0x%x/0x%x mdpCbcr=0x%08x\n",
             mode, dcs28Ok ? 1u : 0u, dcs10Ok ? 1u : 0u, g_DispClkMask,
             g_SavedIntf1En, g_SavedIntf2En,
             g_SavedDsi0Ctrl, g_SavedDsi1Ctrl,
             MmioR32(g_Dsi0Va, DSI_REG_STATUS0), MmioR32(g_Dsi1Va, DSI_REG_STATUS0),
             MmioR32(g_DispCcVa, SHENG_CC_MDP_CBCR));
    KeReleaseMutex(&g_ScanLock, FALSE);
}

static VOID DispHwPanelWake(VOID)
{
    BOOLEAN dcs11Ok = FALSE, dcs29Ok = FALSE;
    ULONG fBefore = 0u, fAfter = 0u;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_ScanLockInit ||
        g_MdpVa == NULL || g_DispCcVa == NULL || g_Dsi0Va == NULL || g_Dsi1Va == NULL) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) == 0) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }

    /* 1. Un-gate DISP_CC MDP + PCLK0/1 + BYTE0/1 branch clocks and wait for CLK_OFF == 0 */
    if (g_DispClkMask != 0u || g_MdpClkGated) {
        static const ULONG kSleepClks[5] = {
            SHENG_CC_MDP_CBCR, SHENG_CC_PCLK0_CBCR, SHENG_CC_PCLK1_CBCR,
            SHENG_CC_BYTE0_CBCR, SHENG_CC_BYTE1_CBCR
        };
        ULONG mask = g_DispClkMask | (g_MdpClkGated ? 1u : 0u);
        for (ULONG ci = 0u; ci < 5u; ci++) {
            if ((mask & (1u << ci)) == 0u) continue;
            ULONG cbcr = MmioR32(g_DispCcVa, kSleepClks[ci]);
            MmioW32(g_DispCcVa, kSleepClks[ci], cbcr | 1u);
            for (ULONG i = 0u; i < 1000u; i++) {
                if ((MmioR32(g_DispCcVa, kSleepClks[ci]) & 0x80000000u) == 0u) {
                    break;
                }
                KeStallExecutionProcessor(10u);
            }
        }
        g_DispClkMask = 0u;
        g_MdpClkGated = FALSE;
    }

    /* 2. If panel entered SLEEP_IN (0x10), run NT36532 GPIO133 reset + full init/DSC PPS + 0x11/0x29;
     *    otherwise (Mode 1), lightweight DCS DISPLAY_ON (0x29) + 20ms suffices. */
    if (g_PanelInSleepMode) {
        g_PanelInSleepMode = FALSE;
        (VOID)DispNt36532Reset();
        dcs11Ok = DispNt36532SendInitSeq();
        dcs29Ok = dcs11Ok;
    } else {
        dcs29Ok = DispDsiSendShortDcs(0x29u, FALSE);
        DispSleepMs(20u);
    }

    /* 4. Restore Dual-DSI video mode engines (slave DSI1 first, then master DSI0) */
    if (g_SavedDsi1Ctrl != 0u) {
        MmioW32(g_Dsi1Va, DSI_REG_CTRL, g_SavedDsi1Ctrl);
    }
    if (g_SavedDsi0Ctrl != 0u) {
        MmioW32(g_Dsi0Va, DSI_REG_CTRL, g_SavedDsi0Ctrl);
    }

    /* 5. Re-enable DPU10 INTF_1 & INTF_2 timing generators and flush pipes */
    fBefore = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    if (g_SavedIntf2En != 0u) {
        MmioW32(g_MdpVa, DPU_INTF2_OFFSET + DPU_INTF_TIMING_EN, g_SavedIntf2En);
    }
    if (g_SavedIntf1En != 0u) {
        MmioW32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN, g_SavedIntf1En);
    }
    if (g_ActiveCtlOff != 0u && g_ActiveFlushMask != 0u) {
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    }
    for (ULONG i = 0u; i < 40u; i++) {
        fAfter = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
        if (fAfter != fBefore) break;
        KeStallExecutionProcessor(1000u);
    }

    g_ShadowDirty = TRUE;
    InterlockedExchange(&g_DispHwAsleep, 0);
    LogPrint("disp: HW panel wake dcs11=%u dcs29=%u frame=%u->%u st=0x%x/0x%x mdpCbcr=0x%08x\n",
             dcs11Ok ? 1u : 0u, dcs29Ok ? 1u : 0u, fBefore, fAfter,
             MmioR32(g_Dsi0Va, DSI_REG_STATUS0), MmioR32(g_Dsi1Va, DSI_REG_STATUS0),
             MmioR32(g_DispCcVa, SHENG_CC_MDP_CBCR));
    KeReleaseMutex(&g_ScanLock, FALSE);
}

static BOOLEAN Tb710IsVfpFamily(UINT Hz)
{
    return (Hz == 120u || Hz == 60u || Hz == 30u) ? TRUE : FALSE;
}

/*
 * Seamless hardware DFPS refresh switching for Lenovo Xiaoxin Pad Pro GT (TB710FU / NT36532).
 * Matches stock SM8650 msm_drm.ko (constant 1.198026 GHz bitclk across 144/120/90/60/30 Hz):
 *   1) If entering/leaving 144Hz or 90Hz, send 4-cmd LP DCS batch (ff 10/fb 01/b2 xx/b3 yy) via bonded DSI DMA
 *   2) Arm DSI0/1 TIMING_DB_MODE (0x1E8=1), write DSI_TOTAL (0x02C), arm DSI_TIMING_FLUSH (0x1E4=1)
 *   3) Update INTF_1/2 HSYNC_CTL, VSYNC_PERIOD/PW, DISP_V_START/END, PROG_FETCH_START + CTL_INTF_FLUSH + CTL_FLUSH
 *   4) Wait for next VSync frame boundary (+ fetch margin), then clear DSI_TIMING_DB_MODE (0x1E8=0)
 */
static BOOLEAN DispHwSetRefreshHz(UINT Hz)
{
    static const ULONG kIntfOff[2] = { DPU_INTF1_OFFSET, DPU_INTF2_OFFSET };
    const TB710_REFRESH_MODE *mode = Tb710LookupRefreshMode(Hz);
    UINT prevHz = g_HwPanelHz ? g_HwPanelHz : 120u;
    ULONG activeCnt = 0u;
    ULONG frameBefore = 0u, frameAfter = 0u, waitMs = 0u;
    ULONG curLineAtArm = 0u;
    ULONG preTot0 = 0u, preDb0 = 0u;
    BOOLEAN locked = FALSE;

    if (g_MdpVa == NULL || mode == NULL ||
        InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) != 0 ||
        g_DispCcVa == NULL || !IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }

    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        locked = TRUE;
    }
    if (!g_MdssSmmuActive && g_ZeroCopyHwVerified) {
        g_MdssSmmuAttempted = TRUE;
        (void)DispSetupMdssSmmuBypass();
    }
    InterlockedExchange64(&g_DfpsStartQpc, KeQueryPerformanceCounter(NULL).QuadPart);
    InterlockedExchange(&g_DfpsInProgress, 1);

    /* Wait for safe active-scanout window (lines 300..1500) so DCS, DSI0/1 double-buffered
     * TOTAL, and DPU INTF1/2 CTL_FLUSH all commit before VFP/VSync without single-frame tear. */
    if (g_IntfTimingValid) {
        for (ULONG w = 0u; w < 40u; w++) {
            ULONG ln = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (ln >= 300u && ln <= 1500u) {
                curLineAtArm = ln;
                break;
            }
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                DispSleepMs(1u);
            } else {
                KeStallExecutionProcessor(500u);
            }
        }
    }

    if (!(Tb710IsVfpFamily(prevHz) && Tb710IsVfpFamily(Hz))) {
        if (!DispDsiSendFpsDcs(prevHz, mode->DcsB2, mode->DcsB3)) {
            LogPrint("disp: HW DFPS switch -> %uHz ABORTED (DSI DCS TX failed; keeping %uHz timing)\n",
                     Hz, prevHz);
            InterlockedExchange(&g_DfpsInProgress, 0);
            if (locked) KeReleaseMutex(&g_ScanLock, FALSE);
            return FALSE;
        }
    }

    ULONG newHtotal = mode->Htotal;
    ULONG newVtotal = mode->Vtotal;
    ULONG newTotReg = (((newVtotal - 1u) & 0xFFFFu) << 16) | ((newHtotal - 1u) & 0xFFFFu);

    while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        KeStallExecutionProcessor(1u);
    }

    frameBefore = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
    if (g_Dsi0Va != NULL) {
        preTot0 = MmioR32(g_Dsi0Va, DSI_REG_TOTAL);
        preDb0  = MmioR32(g_Dsi0Va, DSI_REG_TIMING_DB_MODE);
        MmioW32(g_Dsi0Va, DSI_REG_TIMING_DB_MODE, 1u);
        MmioW32(g_Dsi0Va, DSI_REG_TOTAL, newTotReg);
        MmioW32(g_Dsi0Va, DSI_REG_TIMING_FLUSH, 1u);
    }
    if (g_Dsi1Va != NULL) {
        (void)MmioR32(g_Dsi1Va, DSI_REG_TOTAL);
        MmioW32(g_Dsi1Va, DSI_REG_TIMING_DB_MODE, 1u);
        MmioW32(g_Dsi1Va, DSI_REG_TOTAL, newTotReg);
        MmioW32(g_Dsi1Va, DSI_REG_TIMING_FLUSH, 1u);
    }
    for (ULONG i = 0u; i < 2u; i++) {
        ULONG base = kIntfOff[i];
        ULONG en = MmioR32(g_MdpVa, base + DPU_INTF_TIMING_EN);
        if ((en & 1u) == 0u) continue;
        ULONG hline = MmioR32(g_MdpVa, base + DPU_INTF_HSYNC_CTL);
        ULONG curHtotal = (hline >> 16) & 0xFFFFu;
        ULONG vper = MmioR32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0);
        if (curHtotal < 300u || curHtotal > 8000u) continue;
        ULONG curVtotal = vper / curHtotal;
        if (curVtotal >= 2100u && curVtotal <= 10000u) {
            ULONG hpw = g_IntfHpw[i] ? g_IntfHpw[i] : 8u;
            ULONG newVper = newVtotal * newHtotal;
            if (newHtotal != curHtotal) {
                MmioW32(g_MdpVa, base + DPU_INTF_HSYNC_CTL, (newHtotal << 16) | hpw);
                MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PW_F0, 2u * newHtotal);
                MmioW32(g_MdpVa, base + DPU_INTF_DISP_V_START_F0, TB710_VBP_START_LINE * newHtotal);
                MmioW32(g_MdpVa, base + DPU_INTF_DISP_V_END_F0, (TB710_VBP_START_LINE + TB710_FB_HEIGHT) * newHtotal - 1u);
            }
            MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0, newVper);
            if (g_IntfFetchEnabled[i] && newVtotal > g_IntfFetchLines[i]) {
                MmioW32(g_MdpVa, base + DPU_INTF_PROG_FETCH_START,
                        (newVtotal - g_IntfFetchLines[i]) * newHtotal + 1u);
            }
            activeCnt++;
        }
    }
    ULONG intfAct = 0u;
    if (activeCnt > 0u) {
        intfAct = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_ACTIVE);
        if (intfAct == 0u) intfAct = 0x6u;
        g_IntfVtotal = newVtotal;
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_FLUSH_OFF, intfAct);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, DPU_CTL_FLUSH_INTF_CTL);
    }

    InterlockedExchange(&g_DirectFlipBusy, 0);

    /* Wait for VSync to latch both DPU INTF and DSI shadow timing before clearing TIMING_DB_MODE */
    if (activeCnt > 0u) {
        LARGE_INTEGER oneMs;
        oneMs.QuadPart = -10000LL;
        for (waitMs = 0u; waitMs < 50u; waitMs++) {
            frameAfter = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
            ULONG ctlFl = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
            if (frameAfter != frameBefore && (ctlFl & (1u << 31)) == 0u) {
                break;
            }
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                KeDelayExecutionThread(KernelMode, FALSE, &oneMs);
            } else {
                KeStallExecutionProcessor(1000u);
            }
        }
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            KeDelayExecutionThread(KernelMode, FALSE, &oneMs);
        } else {
            KeStallExecutionProcessor(1000u);
        }
        if (g_Dsi0Va != NULL) {
            MmioW32(g_Dsi0Va, DSI_REG_TIMING_DB_MODE, 0u);
        }
        if (g_Dsi1Va != NULL) {
            MmioW32(g_Dsi1Va, DSI_REG_TIMING_DB_MODE, 0u);
        }
        g_HwPanelHz = Hz;
        LogPrint("disp: HW DFPS switch %u->%uHz (ht=%u vt=%u armLine=%u intfAct=0x%x frame=%u->%u wait=%ums preDsi=0x%x/%u postDsi=0x%x/%u ctlFl=0x%x)\n",
                 prevHz, Hz, newHtotal, newVtotal, curLineAtArm, intfAct, frameBefore, frameAfter, waitMs,
                 preTot0, preDb0,
                 g_Dsi0Va ? MmioR32(g_Dsi0Va, DSI_REG_TOTAL) : 0u,
                 g_Dsi0Va ? MmioR32(g_Dsi0Va, DSI_REG_TIMING_DB_MODE) : 0u,
                 MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH));
    }

    InterlockedExchange(&g_DfpsInProgress, 0);
    if (locked) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }
    return (activeCnt > 0u) ? TRUE : FALSE;
}

NTSTATUS DispCommitVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_COMMITVIDPN *A)
{
    BOOLEAN hasTgt0 = FALSE;
    UINT hz = 120u;
    UINT tgt0Rot = A740_ROT_UNINITIALIZED;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    DispInspectVidPnTopology(Dxgk, A->hFunctionalVidPn, &hasTgt0, &hz, &tgt0Rot);
    if (hasTgt0 && a740_rot_is_pinned(tgt0Rot)) {
        LONG prevRot = InterlockedExchange(&g_ActiveRotation, (LONG)tgt0Rot);
        if ((UINT)prevRot != tgt0Rot) {
            LogPrint("disp: CommitVidPn rotation %ld -> %u\n", prevRot, tgt0Rot);
        }
    }
    {
        A740_ALLOCATION *primAl = (A740_ALLOCATION *)A->hPrimaryAllocation;
        LogPrint("disp: CommitVidPn src=%u prim=%p(%ux%u p=%u) pwr=(%u,%u) tgt0=%u(hz=%u rot=%u)\n",
                 A->AffectedVidPnSourceId, A->hPrimaryAllocation,
                 primAl ? primAl->Desc.width : 0u,
                 primAl ? primAl->Desc.height : 0u,
                 primAl ? primAl->Desc.pitch : 0u,
                 A->Flags.PathPowerTransition, A->Flags.PathPoweredOff,
                 hasTgt0 ? 1u : 0u, hz, tgt0Rot);
        if (primAl != NULL) {
            InterlockedExchange(&g_FlipScaled,
                (primAl->Desc.width == TB710_QSEED_SRC_W &&
                 primAl->Desc.height == TB710_QSEED_SRC_H) ? 1 : 0);
        }
    }

    if (hasTgt0 && Tb710LookupVtotal(hz) != 0u) {
        LONG prev = InterlockedExchange(&g_TargetHz, (LONG)hz);
        if (prev != (LONG)hz || g_HwPanelHz != hz) {
            if (!A->Flags.PathPowerTransition && !A->Flags.PathPoweredOff && g_ScanLockInit) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                BOOLEAN snapOk = DispSnapshotCurrentToSplashLocked();
                if (snapOk) {
                    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
                    InterlockedExchange(&g_ModeSwitchSkippedFrames, 0);
                    if (freq.QuadPart > 0) {
                        InterlockedExchange64(&g_ModeSwitchHoldUntilQpc, now.QuadPart + (freq.QuadPart * 1200LL) / 1000LL);
                    }
                }
                KeReleaseMutex(&g_ScanLock, FALSE);
                LogPrint("disp: mode-switch snapshot ok=%u hz=%u->%u\n", snapOk ? 1u : 0u, g_HwPanelHz, hz);
            }
            if (!DispHwSetRefreshHz(hz) && g_HwPanelHz != 0u) {
                InterlockedExchange(&g_TargetHz, (LONG)g_HwPanelHz);
            }
            if (InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
                DispVsyncEnable(TRUE);
            }
        }
    }

    if (A->AffectedVidPnSourceId == 0u || (A->hPrimaryAllocation != NULL && hasTgt0)) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        {
            LONG gen = InterlockedIncrement(&g_FlipGen);
            InterlockedExchange(&g_FlipFence, 0);
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, A->hPrimaryAllocation);
            InterlockedExchange(&g_FlipGenDone, gen);
        }
        g_ShadowDirty = TRUE;
        KeReleaseMutex(&g_ScanLock, FALSE);
        if (A->hPrimaryAllocation != NULL) {
            DispKickScanout();
        }
    }

    return STATUS_SUCCESS;
}

static VOID FillVideoSignal(D3DKMDT_VIDEO_SIGNAL_INFO *V, UINT Hz)
{
    UINT w = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
    UINT h = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
    UINT hTotal = w + 120u;
    ULONG vTotal = Tb710LookupVtotal(Hz);
    if (vTotal == 0u) vTotal = h + 260u;

    RtlZeroMemory(V, sizeof(*V));
    V->VideoStandard = D3DKMDT_VSS_OTHER;
    V->TotalSize.cx = hTotal;
    V->TotalSize.cy = vTotal;
    V->ActiveSize.cx = w;
    V->ActiveSize.cy = h;
    V->VSyncFreq.Numerator = Hz;
    V->VSyncFreq.Denominator = 1;
    V->HSyncFreq.Numerator = vTotal * Hz;
    V->HSyncFreq.Denominator = 1;
    V->PixelRate = (SIZE_T)hTotal * (SIZE_T)vTotal * (SIZE_T)Hz;
    V->ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
}

static NTSTATUS AddSourceModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                               D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                               D3DKMDT_VIDPN_PRESENT_PATH_ROTATION PathRot)
{
    D3DKMDT_HVIDPNSOURCEMODESET hSet = NULL;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_SOURCE_MODE *pinned = NULL;
    NTSTATUS st;
    static const D3DDDIFORMAT kFmts[2] = { D3DDDIFMT_A8R8G8B8, D3DDDIFMT_X8R8G8B8 };
    UINT w, h, stride;
    ULONG orientMask, oi, i;

    UNREFERENCED_PARAMETER(TgtId);
    st = VidPnIf->pfnAcquireSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);

    w = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
    h = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
    stride = g_PostInfo.Pitch ? g_PostInfo.Pitch : TB710_FB_PITCH;
    orientMask = a740_rot_source_mode_mask((uint32_t)PathRot);

    st = VidPnIf->pfnCreateNewSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (oi = 0; oi < 2u; oi++) {
        UINT mw, mh, mstride;
        if (oi == 0u) {
            if ((orientMask & A740_SRC_MODE_LANDSCAPE) == 0u) continue;
            mw = w;
            mh = h;
            mstride = stride;
        } else {
            if ((orientMask & A740_SRC_MODE_PORTRAIT) == 0u) continue;
            mw = h;
            mh = w;
            mstride = h * 4u;
        }
        for (i = 0; i < 2; i++) {
            D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            m->Type = D3DKMDT_RMT_GRAPHICS;
            m->Format.Graphics.PrimSurfSize.cx = mw;
            m->Format.Graphics.PrimSurfSize.cy = mh;
            m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
            m->Format.Graphics.Stride = mstride;
            m->Format.Graphics.PixelFormat = kFmts[i];
            m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
            m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return st;
            }
        }
    }
#if TB710_QSEED_ENABLE
    /*
     * 1600x1000 render mode: same 16:10 aspect as the 3200x2000 panel,
     * upscaled 2x by QSEED4 in the four VIG pipes.  Keep the panel timing
     * native (the target mode list below is unchanged).
     */
    if ((orientMask & A740_SRC_MODE_LANDSCAPE) != 0u &&
        w == TB710_QSEED_PANEL_W && h == TB710_QSEED_PANEL_H &&
        g_ScanPipeCount == TB710_QSEED_PIPE_COUNT && g_PipeSavedCfgValid) {
        for (i = 0; i < 2; i++) {
            D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            m->Type = D3DKMDT_RMT_GRAPHICS;
            m->Format.Graphics.PrimSurfSize.cx = TB710_QSEED_SRC_W;
            m->Format.Graphics.PrimSurfSize.cy = TB710_QSEED_SRC_H;
            m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
            m->Format.Graphics.Stride = TB710_QSEED_SRC_W * 4u;
            m->Format.Graphics.PixelFormat = kFmts[i];
            m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
            m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return st;
            }
        }
    }
#endif
    st = VidPnIf->pfnAssignSourceModeSet(VidPn, SrcId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
    }
    return st;
}

static NTSTATUS AddTargetModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId)
{
    D3DKMDT_HVIDPNTARGETMODESET hSet = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_TARGET_MODE *pinned = NULL;
    NTSTATUS st;
    ULONG i;

    st = VidPnIf->pfnAcquireTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);

    st = VidPnIf->pfnCreateNewTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (i = 0u; i < TB710_REFRESH_MODE_COUNT; i++) {
        D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
        st = setIf->pfnCreateNewModeInfo(hSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        FillVideoSignal(&m->VideoSignalInfo, kTb710RefreshModes[i].Hz);
        m->Preference = (i == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        st = setIf->pfnAddMode(hSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            setIf->pfnReleaseModeInfo(hSet, m);
            VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
            return st;
        }
    }
    st = VidPnIf->pfnAssignTargetModeSet(VidPn, TgtId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
    }
    return st;
}

NTSTATUS DispEnumCofuncModality(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_ENUMVIDPNCOFUNCMODALITY *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    st = Dxgk->DxgkCbQueryVidPnInterface(A->hConstrainingVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hConstrainingVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }
    st = topoIf->pfnAcquireFirstPathInfo(topo, &path);
    if (st == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }

    while (path != NULL) {
        BOOLEAN hasPinnedSrc = FALSE;
        UINT pinnedSrcW = 0u, pinnedSrcH = 0u;
        {
            D3DKMDT_HVIDPNSOURCEMODESET sSet = NULL;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *sSetIf = NULL;
            const D3DKMDT_VIDPN_SOURCE_MODE *sPinned = NULL;
            if (NT_SUCCESS(vidpnIf->pfnAcquireSourceModeSet(A->hConstrainingVidPn, path->VidPnSourceId, &sSet, &sSetIf)) &&
                sSetIf != NULL) {
                if (NT_SUCCESS(sSetIf->pfnAcquirePinnedModeInfo(sSet, &sPinned)) && sPinned != NULL) {
                    if (sPinned->Type == D3DKMDT_RMT_GRAPHICS) {
                        hasPinnedSrc = TRUE;
                        pinnedSrcW = sPinned->Format.Graphics.PrimSurfSize.cx;
                        pinnedSrcH = sPinned->Format.Graphics.PrimSurfSize.cy;
                    }
                    sSetIf->pfnReleaseModeInfo(sSet, sPinned);
                }
                vidpnIf->pfnReleaseSourceModeSet(A->hConstrainingVidPn, sSet);
            }
        }
        if (A->EnumPivotType != D3DKMDT_EPT_VIDPNSOURCE || A->EnumPivot.VidPnSourceId != path->VidPnSourceId) {
            st = AddSourceModes(vidpnIf, A->hConstrainingVidPn, path->VidPnSourceId, path->VidPnTargetId,
                                path->ContentTransformation.Rotation);
            if (!NT_SUCCESS(st)) {
                topoIf->pfnReleasePathInfo(topo, path);
                return st;
            }
        }
        if (A->EnumPivotType != D3DKMDT_EPT_VIDPNTARGET || A->EnumPivot.VidPnTargetId != path->VidPnTargetId) {
            st = AddTargetModes(vidpnIf, A->hConstrainingVidPn, path->VidPnTargetId);
            if (!NT_SUCCESS(st)) {
                topoIf->pfnReleasePathInfo(topo, path);
                return st;
            }
        }
        {
            D3DKMDT_VIDPN_PRESENT_PATH p = *path;
            BOOLEAN changed = FALSE;
            if ((A->EnumPivotType != D3DKMDT_EPT_SCALING ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED) {
                RtlZeroMemory(&p.ContentTransformation.ScalingSupport, sizeof(p.ContentTransformation.ScalingSupport));
                p.ContentTransformation.ScalingSupport.Identity = 1;
#if TB710_QSEED_ENABLE
                p.ContentTransformation.ScalingSupport.AspectRatioCenteredMax = 1;
#endif
                changed = TRUE;
            }
            if ((A->EnumPivotType != D3DKMDT_EPT_ROTATION ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) {
                RtlZeroMemory(&p.ContentTransformation.RotationSupport, sizeof(p.ContentTransformation.RotationSupport));
                if (path->VidPnTargetId == 0u) {
                    UINT supMask = a740_rot_support_mask(hasPinnedSrc ? 1 : 0, pinnedSrcW, pinnedSrcH);
                    /* With WDDM smooth rotation DWM pre-rotates the desktop;
                     * the QSEED4 scaled path can still upscale the 1600x1000
                     * primary for all four orientations. */
                    p.ContentTransformation.RotationSupport.Identity  = (supMask & A740_ROT_SUP_IDENTITY) ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Rotate90  = (supMask & A740_ROT_SUP_90)       ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Rotate180 = (supMask & A740_ROT_SUP_180)      ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Rotate270 = (supMask & A740_ROT_SUP_270)      ? 1u : 0u;
                    p.ContentTransformation.RotationSupport.Offset0   = 1u;
                } else {
                    p.ContentTransformation.RotationSupport.Identity = 1u;
                    p.ContentTransformation.RotationSupport.Offset0  = 1u;
                }
                changed = TRUE;
            }
            if (changed) {
                st = topoIf->pfnUpdatePathSupportInfo(topo, &p);
                if (!NT_SUCCESS(st)) {
                    topoIf->pfnReleasePathInfo(topo, path);
                    return st;
                }
            }
        }

        nextPath = NULL;
        st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
            break;
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
        path = nextPath;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispRecommendMonitorModes(const DXGKARG_RECOMMENDMONITORMODES *A)
{
    const DXGK_MONITORSOURCEMODESET_INTERFACE *ifm;
    ULONG i;
    NTSTATUS st;

    if (A == NULL || A->pMonitorSourceModeSetInterface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    ifm = A->pMonitorSourceModeSetInterface;
    for (i = 0u; i < TB710_REFRESH_MODE_COUNT; i++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
        st = ifm->pfnCreateNewModeInfo(A->hMonitorSourceModeSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        FillVideoSignal(&m->VideoSignalInfo, kTb710RefreshModes[i].Hz);
        m->ColorBasis = D3DKMDT_CB_SRGB;
        m->ColorCoeffDynamicRanges.FirstChannel = 8;
        m->ColorCoeffDynamicRanges.SecondChannel = 8;
        m->ColorCoeffDynamicRanges.ThirdChannel = 8;
        m->ColorCoeffDynamicRanges.FourthChannel = 0;
        m->Origin = D3DKMDT_MCO_DRIVER;
        m->Preference = (i == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        st = ifm->pfnAddMode(A->hMonitorSourceModeSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            ifm->pfnReleaseModeInfo(A->hMonitorSourceModeSet, m);
            return st;
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildRelations(PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size)
{
    LogPrint("disp: QueryChildRelations rel=%p size=%u (need=%u)\n",
             Rel, Size, (ULONG)(2 * sizeof(DXGK_CHILD_DESCRIPTOR)));
    if (Rel == NULL || Size < 2 * sizeof(DXGK_CHILD_DESCRIPTOR)) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    RtlZeroMemory(Rel, Size);
    /* Child 0: Internal 11.1" Dual-DSI DSC Panel (NT36532, 3200x2000 @ 120/90/60/48/30 Hz) */
    Rel[0].ChildDeviceType = TypeVideoOutput;
    Rel[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    Rel[0].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[0].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    Rel[0].AcpiUid = 0;
    Rel[0].ChildUid = 0;
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildStatus(PDXGK_CHILD_STATUS St)
{
    if (St == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: QueryChildStatus uid=%u type=%u\n", St->ChildUid, St->Type);
    if (St->ChildUid != 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    switch (St->Type) {
    case StatusConnection:
        St->HotPlug.Connected = TRUE;
        return STATUS_SUCCESS;
    case StatusRotation:
        St->Rotation.Angle = 0;
        return STATUS_SUCCESS;
    case StatusMiracastConnection:
        St->Miracast.Connected = FALSE;
        return STATUS_SUCCESS;
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* Synthesize valid 128-byte EDID 1.3 for Lenovo Xiaoxin Pad Pro GT (TB710FU / NT36532, 3200x2000) */
NTSTATUS DispQueryDeviceDescriptor(ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc)
{
    UCHAR edid[128];
    UINT sum = 0, i;

    LogPrint("disp: QueryDeviceDescriptor uid=%u off=%u len=%u\n",
             Uid, Desc ? Desc->DescriptorOffset : 0, Desc ? Desc->DescriptorLength : 0);
    if (Uid != 0u || Desc == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Desc->DescriptorOffset != 0) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }
    if (Desc->DescriptorLength < sizeof(edid) || Desc->DescriptorBuffer == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    RtlZeroMemory(edid, sizeof(edid));
    /* Header */
    edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
    edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
    /* Mfg "LEN" (0x30AE), Product 0x0710 (TB710FU), Serial 1, Week 1, Year 2025 (35) */
    edid[8]  = 0x30; edid[9]  = 0xAE;
    edid[10] = 0x10; edid[11] = 0x07;
    edid[12] = 0x01; edid[16] = 0x01; edid[17] = 35;
    /* EDID 1.3, Digital 8-bit, 24x15 cm (239x150 mm 16:10), Gamma 2.20, RGB444 + Preferred DTD */
    edid[18] = 0x01; edid[19] = 0x03;
    edid[20] = 0x80; edid[21] = 24; edid[22] = 15; edid[23] = 0x78; edid[24] = 0x0A;
    /* Standard sRGB chromaticity */
    edid[25] = 0xEE; edid[26] = 0x91; edid[27] = 0xA3; edid[28] = 0x54;
    edid[29] = 0x4C; edid[30] = 0x99; edid[31] = 0x26; edid[32] = 0x0F;
    edid[33] = 0x50; edid[34] = 0x54;

    /* Detailed Timing Descriptor 1 (bytes 54..71): 3200x2000 @ 120.00 Hz (clamped 16-bit pclk 655.35 MHz max in EDID 1.3;
     * HActive=3200=0xC80, HBlank=120=0x078, VActive=2000=0x7D0, VBlank=260=0x104, 239x150 mm = 0x0EF x 0x096) */
    edid[54] = 0xFF; edid[55] = 0xFF;
    edid[56] = 0x80; edid[57] = 0x78; edid[58] = 0xC0;
    edid[59] = 0xD0; edid[60] = 0x04; edid[61] = 0x71;
    edid[62] = 40;   edid[63] = 40;   edid[64] = 0xA2; edid[65] = 0x04;
    edid[66] = 0xEF; edid[67] = 0x96; edid[68] = 0x00;
    edid[69] = 0;    edid[70] = 0;    edid[71] = 0x1E;

    /* Detailed Timing Descriptor 2 (bytes 72..89): 3200x2000 @ 60.00 Hz (pclk = 450.19 MHz -> 45019 = 0xAFDB) */
    RtlCopyMemory(&edid[72], &edid[54], 18);
    edid[72] = 0xDB; edid[73] = 0xAF;

    /* Monitor Name Descriptor (bytes 90..107): "TB710FU NT365" */
    edid[93] = 0xFC;
    RtlCopyMemory(&edid[95], "TB710FU NT365", 13);

    /* Unused descriptor 4 (bytes 108..125): dummy */
    edid[111] = 0x10;

    for (i = 0; i < 127; i++) {
        sum += edid[i];
    }
    edid[127] = (UCHAR)((256u - (sum & 0xFFu)) & 0xFFu);

    RtlCopyMemory(Desc->DescriptorBuffer, edid, sizeof(edid));
    return STATUS_SUCCESS;
}

NTSTATUS DispGetScanLine(DXGKARG_GETSCANLINE *A)
{
    LARGE_INTEGER freq = {0}, now;
    ULONGLONG tpf;
    LONG hz;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        InterlockedCompareExchange(&g_DispHwAsleep, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
        ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (curLine < g_IntfVtotal) {
            const ULONG vStart = TB710_VBP_START_LINE;
            BOOLEAN inVb = (curLine < vStart || curLine >= (vStart + vAct)) ? TRUE : FALSE;
            A->InVerticalBlank = inVb;
            A->ScanLine = inVb ? 0u : (curLine - vStart);
            return STATUS_SUCCESS;
        }
    }
    hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    if (hz < 24) {
        hz = 120;
    }
    now = KeQueryPerformanceCounter(&freq);
    tpf = (freq.QuadPart > 0) ? ((ULONGLONG)freq.QuadPart / (ULONGLONG)hz) : 0ULL;
    if (tpf > 0ULL) {
        LONGLONG lastV = InterlockedCompareExchange64(&g_LastVsyncQpc, 0, 0);
        ULONGLONG elapsed = (lastV > 0 && now.QuadPart >= lastV)
                          ? (ULONGLONG)(now.QuadPart - lastV)
                          : (ULONGLONG)now.QuadPart;
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
        ULONG vt = (g_IntfVtotal > vAct) ? g_IntfVtotal : (vAct + 260u);
        UINT line = (UINT)(((elapsed % tpf) * (ULONGLONG)vt) / tpf);
        A->InVerticalBlank = (line >= vAct) ? TRUE : FALSE;
        A->ScanLine = (line < vAct) ? line : 0u;
    } else {
        A->InVerticalBlank = FALSE;
        A->ScanLine = 0;
    }
    return STATUS_SUCCESS;
}

static const GUID A740_GUID_BRIGHTNESS =
    { 0xFDE5BBA4u, 0xB3F9u, 0x46FBu, { 0xBDu, 0xAAu, 0x07u, 0x28u, 0xCEu, 0x31u, 0x00u, 0xB4u } };
static const GUID A740_GUID_BRIGHTNESS_2 =
    { 0x148A3C98u, 0x0ECDu, 0x465Au, { 0xB6u, 0x34u, 0xB0u, 0x5Fu, 0x19u, 0x5Fu, 0x77u, 0x39u } };

static BOOLEAN GuidEq(const GUID *A, const GUID *B)
{
    return (A != NULL && B != NULL && RtlCompareMemory(A, B, sizeof(*A)) == sizeof(*A)) ? TRUE : FALSE;
}

static VOID DispBrightnessRef(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static VOID DispBrightnessDeref(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static NTSTATUS DispGetPossibleBrightness(PVOID Context, ULONG BufferSize, PUCHAR LevelCount,
                                          PUCHAR BrightnessLevels)
{
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (LevelCount == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *LevelCount = 101u;
    if (BufferSize < 101u || BrightnessLevels == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    for (i = 0; i < 101u; i++) {
        BrightnessLevels[i] = (UCHAR)i;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightness(PVOID Context, UCHAR Brightness)
{
    static ULONG sbLog = 0;
    USHORT dbv;

    UNREFERENCED_PARAMETER(Context);
    if (Brightness > 100u) {
        Brightness = 100u;
    }
    InterlockedExchange(&g_BrightnessPct, (LONG)Brightness);
    dbv = Sy7758LevelToHw((ULONG)Brightness);
    if (++sbLog <= 64u) {
        LogPrint("disp: SetBrightness pct=%u -> sy7758_hw=%u\n", (ULONG)Brightness, (ULONG)dbv);
    }
    /* Do not wake backlight while display is blanked / powered off */
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        return STATUS_SUCCESS;
    }
    InterlockedExchange(&g_TargetDbv, (LONG)dbv);
    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
    } else if (DispHwSetDbv(dbv)) {
        InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightness(PVOID Context, PUCHAR Brightness)
{
    UNREFERENCED_PARAMETER(Context);
    if (Brightness == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *Brightness = (UCHAR)InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightnessCaps(PVOID Context, DXGK_BRIGHTNESS_CAPS *BrightnessCaps)
{
    UNREFERENCED_PARAMETER(Context);
    if (BrightnessCaps == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    BrightnessCaps->Value = 0;
    BrightnessCaps->SmoothBrightness = 1;
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightnessState(PVOID Context, DXGK_BRIGHTNESS_STATE *BrightnessState)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(BrightnessState);
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBacklightOptimization(PVOID Context, DXGK_BACKLIGHT_OPTIMIZATION_LEVEL OptimizationLevel)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(OptimizationLevel);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBacklightReduction(PVOID Context, DXGK_BACKLIGHT_INFO *BacklightInfo)
{
    LONG pct;
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (BacklightInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    BacklightInfo->BacklightUsersetting = (USHORT)pct;
    BacklightInfo->BacklightEffective = (USHORT)pct;
    for (i = 0; i < 256u; i++) {
        USHORT v = (USHORT)((i * 65535u) / 255u);
        BacklightInfo->GammaRamp.Red[i] = v;
        BacklightInfo->GammaRamp.Green[i] = v;
        BacklightInfo->GammaRamp.Blue[i] = v;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryInterface(PVOID Ctx, PQUERY_INTERFACE Qi)
{
    if (Qi == NULL || Qi->InterfaceType == NULL || Qi->Interface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS_2)) {
        DXGK_BRIGHTNESS_INTERFACE_2 *b2 = (DXGK_BRIGHTNESS_INTERFACE_2 *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_2 || Qi->Size < sizeof(*b2)) {
            return STATUS_NOT_SUPPORTED;
        }
        b2->Size = sizeof(*b2);
        b2->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_2;
        b2->Context = Ctx;
        b2->InterfaceReference = DispBrightnessRef;
        b2->InterfaceDereference = DispBrightnessDeref;
        b2->GetPossibleBrightness = DispGetPossibleBrightness;
        b2->SetBrightness = DispSetBrightness;
        b2->GetBrightness = DispGetBrightness;
        b2->GetBrightnessCaps = DispGetBrightnessCaps;
        b2->SetBrightnessState = DispSetBrightnessState;
        b2->SetBacklightOptimization = DispSetBacklightOptimization;
        b2->GetBacklightReduction = DispGetBacklightReduction;
        LogPrint("disp: QueryInterface BRIGHTNESS_2 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS)) {
        DXGK_BRIGHTNESS_INTERFACE *b1 = (DXGK_BRIGHTNESS_INTERFACE *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_1 || Qi->Size < sizeof(*b1)) {
            return STATUS_NOT_SUPPORTED;
        }
        b1->Size = sizeof(*b1);
        b1->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_1;
        b1->Context = Ctx;
        b1->InterfaceReference = DispBrightnessRef;
        b1->InterfaceDereference = DispBrightnessDeref;
        b1->GetPossibleBrightness = DispGetPossibleBrightness;
        b1->SetBrightness = DispSetBrightness;
        b1->GetBrightness = DispGetBrightness;
        LogPrint("disp: QueryInterface BRIGHTNESS_1 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    LogPrint("disp: QueryInterface unsupported size=%u ver=%u uid=0x%x\n", Qi->Size, Qi->Version, Qi->DeviceUid);
    return STATUS_NOT_SUPPORTED;
}

/*
 * DPU 9.0 Multi-Plane Overlay (MPO3) Support (drm/msm/disp/dpu1 SM8550: 4 SSPP pairs,
 * 2 YUV VIG pairs + 2 RGB DMA pairs, QSEED4 8x upscale / 0.25x downscale).
 */
static volatile LONG g_MpoFlipCount = 0;

NTSTATUS DispGetMultiPlaneOverlayCaps(DXGKARG_GETMULTIPLANEOVERLAYCAPS *A)
{
    static ULONG mpoCapsLog = 0;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    /* Honest single-plane MPO3 capabilities matching DPU9 VIG0+VIG1 1:1 full-screen scanout.
     * Advertising MaxPlanes=4 without multi-SSPP hardware composition caused DWM to promote
     * overlay planes that single-layer scanout had to drop. */
    A->MaxPlanes = 1u;
    A->MaxRGBPlanes = 1u;
    A->MaxYUVPlanes = 0u;
    A->OverlayCaps.Value = 0u;
    A->OverlayCaps.Immediate = 1u;
    A->MaxStretchFactor = 1.0f;
    A->MaxShrinkFactor = 1.0f;
    if (++mpoCapsLog <= 8u) {
        LogPrint("disp: GetMultiPlaneOverlayCaps src=%u -> MaxPlanes=%u RGB=%u YUV=%u caps=0x%x\n",
                 A->VidPnSourceId, A->MaxPlanes, A->MaxRGBPlanes, A->MaxYUVPlanes, A->OverlayCaps.Value);
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispGetPostCompositionCaps(DXGKARG_GETPOSTCOMPOSITIONCAPS *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->MaxStretchFactor = 1.0f;
    A->MaxShrinkFactor = 1.0f;
    return STATUS_SUCCESS;
}

NTSTATUS DispCheckMultiPlaneOverlaySupport3(DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A)
{
    const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *p;
    UINT panelW, panelH;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->Supported = FALSE;
    A->ReturnInfo.Value = 0u;
    if (A->PlaneCount != 1u || A->ppPlanes == NULL || A->PostCompositionCount > 0u) {
        return STATUS_SUCCESS;
    }
    p = A->ppPlanes[0];
    if (p == NULL) {
        A->ReturnInfo.FailingPlane = 0u;
        return STATUS_SUCCESS;
    }
    panelW = g_PostInfo.Width ? g_PostInfo.Width : TB710_FB_WIDTH;
    panelH = g_PostInfo.Height ? g_PostInfo.Height : TB710_FB_HEIGHT;
    if (!a740_mpo3_validate_single_plane(
            A->PlaneCount, A->PostCompositionCount,
            p->PlaneAttributes.SrcRect.left, p->PlaneAttributes.SrcRect.top,
            p->PlaneAttributes.SrcRect.right, p->PlaneAttributes.SrcRect.bottom,
            p->PlaneAttributes.DstRect.left, p->PlaneAttributes.DstRect.top,
            p->PlaneAttributes.DstRect.right, p->PlaneAttributes.DstRect.bottom,
            (ULONG)p->PlaneAttributes.Rotation,
            (ULONG)p->PlaneAttributes.Blend.AlphaBlend,
            (ULONG)p->PlaneAttributes.Flags.Value,
            panelW, panelH)) {
        A->ReturnInfo.FailingPlane = 0u;
        return STATUS_SUCCESS;
    }
    A->Supported = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS DispSetVidPnSourceAddressWithMultiPlaneOverlay3(DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A)
{
    A740_ALLOCATION *primaryAlloc = NULL;
    PHYSICAL_ADDRESS primaryAddr = { 0 };
    ULONGLONG primaryPresentId = 0ULL;
    ULONG primaryLayerId = 0u;
    ULONG i, enabledCount = 0u;

    if (A == NULL || A->ppPlanes == NULL || A->PlaneCount == 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    A->OutputFlags.Value = 0u;

    if (A->VidPnSourceId != 0u) {
        return STATUS_SUCCESS;
    }

    for (i = 0; i < A->PlaneCount; i++) {
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *p = A->ppPlanes[i];
        if (p == NULL) continue;
        p->OutputFlags.Value = 0u;
        if (!p->InputFlags.Enabled) continue;
        if (enabledCount < 4u) {
            g_MpoLayerIds[enabledCount] = p->LayerIndex;
            g_MpoPresentIds[enabledCount] = p->PresentId;
        }
        enabledCount++;
        if (p->ContextCount > 0u && p->ppContextData != NULL && p->ppContextData[0] != NULL) {
            if (primaryAlloc == NULL || p->LayerIndex == 0u) {
                primaryAlloc = (A740_ALLOCATION *)p->ppContextData[0]->hAllocation;
                primaryAddr = p->ppContextData[0]->SegmentAddress;
                primaryPresentId = p->PresentId;
                primaryLayerId = p->LayerIndex;
            }
        }
    }
    if (enabledCount > 0u) {
        g_MpoLayerIds[0] = primaryLayerId;
        InterlockedExchange(&g_MpoPlaneCount, (LONG)(enabledCount > 4u ? 4u : enabledCount));
        InterlockedExchange(&g_MpoActive, 1);
    }

    if (primaryAlloc != NULL) {
        InterlockedExchange(&g_FlipScaled,
            (primaryAlloc->Desc.width == TB710_QSEED_SRC_W &&
             primaryAlloc->Desc.height == TB710_QSEED_SRC_H) ? 1 : 0);
        LONG mpoFlips = InterlockedIncrement(&g_MpoFlipCount);
        ULONG flipFence = (primaryAlloc->Bo != NULL) ? MsmBoLastFenceFast(primaryAlloc->Bo) : 0u;
        InterlockedIncrement(&g_FlipCount);
        {
            LONG gen = InterlockedIncrement(&g_FlipGen);
            g_FlipAddr = primaryAddr;
            InterlockedExchange(&g_FlipFence, (LONG)flipFence);
            InterlockedExchange64(&g_MpoPendingPresentId, (LONG64)primaryPresentId);
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, primaryAlloc);
            InterlockedExchange(&g_FlipGenDone, gen);
        }
        if (KeGetCurrentIrql() == PASSIVE_LEVEL && (mpoFlips <= 8 || (mpoFlips % 240) == 0)) {
            LogPrint("disp: MPO3 flip #%ld planes=%u/%u alloc=%p addr=0x%llx pid=%llu\n",
                     mpoFlips, enabledCount, A->PlaneCount, primaryAlloc,
                     (ULONGLONG)primaryAddr.QuadPart, primaryPresentId);
        }
        if (DispTryImmediateDirectFlip(primaryAlloc, primaryAddr, primaryPresentId, flipFence)) {
            return STATUS_SUCCESS;
        }
        if (!g_DispStarted) {
            return STATUS_SUCCESS;
        }
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            DispKickScanout();
        } else {
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
    return STATUS_SUCCESS;
}
