/*
 * hw.c - Xiaomi Pad 6S Pro (sheng / SM8550) Adreno 740 Hardware Engine
 *
 * Ports the live-verified SM8550 Stage 2/5B/6A/6B/6C bring-up from adreno740probe.c v1.0.0.7
 * plus dynamic 3-level 4 KiB SMMU CB0 page tables, reusable GPU VA allocator, Ring0 IB1
 * submission, fence completion, hang diagnostics, and clean StopDevice teardown.
 */
#include "adreno740.h"
#include "a740_llcc.h"

/* Physical MMIO & carveout bases */
#define PA_GCC            0x00100000ULL
#define SZ_GCC            0x001F5000UL
#define PA_KGSL           0x03D00000ULL
#define SZ_KGSL           0x00040000UL
#define PA_RSCC           0x03D50000ULL
#define SZ_RSCC           0x00010000UL
#define PA_GMU_CORE       0x03D6A000ULL
#define SZ_GMU_CORE       0x00026000UL
#define PA_GPUCC          0x03D90000ULL
#define SZ_GPUCC          0x0000A000UL
#define PA_CX_MISC        0x03D9E000ULL
#define SZ_CX_MISC        0x00002000UL /* SM8650: covers SW_FUSE_VALUE at 0x1000 */
#define PA_KGSL_SMMU      0x03DA0000ULL
#define SZ_KGSL_SMMU      0x00040000UL
#define PA_GPU_QTB        0x03DE8000ULL
#define SZ_GPU_QTB        0x00001000UL
#define PA_GMU_PDC        0x0B280000ULL
#define SZ_GMU_PDC        0x00010000UL
#define PA_APPS_RSC_DRV2  0x17A20000ULL
#define SZ_APPS_RSC_DRV2  0x00002000UL
#define PA_CMD_DB         0x81C60000ULL
#define SZ_CMD_DB         0x00020000UL
#define PA_ZAP_REGION     0x9B09A000ULL
#define SZ_ZAP_REGION     0x00002000UL
#define PA_TSENS2         0x0C22A000ULL /* SM8650 tsens2 TM (gpuss0..7 = sensors 1..8) */
#define SZ_TSENS2         0x00001000UL
#define PA_GICD           0x17100000ULL /* SM8550 GIC-600 Distributor (read-only telemetry) */
#define SZ_GICD           0x00008000UL  /* Covers GICD_CTLR..GICD_IROUTER[1019] (0x6000..0x7FD8) */
#define A740_GIC_INTID_GPU  0x14Cu      /* GIC_SPI 300 -> INTID 332 */
#define A740_GIC_INTID_MDSS 0x073u      /* GIC_SPI 83  -> INTID 115 */

/* Qualcomm Adreno SMMU-500 hardware PRR (Partially Resident Resource) registers
 * Verified against mainline Linux drivers/iommu/arm/arm-smmu/arm-smmu.h + arm-smmu-qcom.c */
#define ARM_SMMU_GFX_PRR_CFG_LADDR 0x6008U
#define ARM_SMMU_GFX_PRR_CFG_UADDR 0x600CU
#define ARM_SMMU_CB_ACTLR_PRR      (1u << 5)

/* GCC / GPUCC / GMU / RSCC / PDC / KGSL register offsets (SM8650 Lanai) */
#define GCC_GPLL0_MODE             0x00000U
#define GCC_APCS_CLK_BR_ENA_VOTE   0x52000U
#define GCC_APCS_GPLL_ENA_VOTE     0x52020U /* SM8650 GCC (was 0x52018 on SM8550) */
#define GCC_GPU_BCR                0x71000U
#define GCC_GPU_CFG_AHB_CBCR       0x71004U
#define GCC_GPU_MEMNOC_GFX_CBCR    0x71010U
#define GCC_GPU_SNOC_DVM_GFX_CBCR  0x71018U
#define GCC_DDRSS_GPU_AXI_CBCR     0x71154U

#define GPUCC_PLL0_BASE            0x0000U
#define GPUCC_PLL1_BASE            0x1000U
#define PLL_OFF_MODE               0x00U
#define PLL_OFF_OPMODE             0x04U
#define PLL_OFF_L_VAL              0x10U
#define PLL_OFF_ALPHA_VAL          0x14U
#define PLL_OFF_USER_CTL           0x18U
#define PLL_OFF_USER_CTL_U         0x1CU
#define PLL_OFF_CONFIG_CTL         0x20U
#define PLL_OFF_CONFIG_CTL_U       0x24U
#define PLL_OFF_CONFIG_CTL_U1      0x28U
#define PLL_OFF_TEST_CTL_U         0x30U
#define PLL_OFF_TEST_CTL_U1        0x34U
#define PLL_OFF_TEST_CTL_U2        0x38U

#define GPUCC_HLOS1_VOTE_SMMU_CBCR 0x7000U
#define GPUCC_CXO_AON_CBCR         0x9004U
#define GPUCC_DEMET_CBCR           0x900CU
#define GPUCC_GX_BCR               0x9058U
#define GPUCC_GX_GDSCR             0x905CU
#define GPUCC_GX_CFG_GDSCR         0x9060U
#define GPUCC_CX_BCR               0x9104U
#define GPUCC_CX_GDSCR             0x9108U
#define GPUCC_AHB_CBCR             0x911CU
#define GPUCC_CRC_AHB_CBCR         0x9120U
#define GPUCC_CX_GMU_CBCR          0x913CU
#define GPUCC_CXO_CBCR             0x9144U
#define GPUCC_HUB_CX_INT_CBCR      0x9148U
#define GPUCC_CX_FF_CBCR           0x914CU
#define GPUCC_MEMNOC_GFX_CBCR      0x9150U
#define GPUCC_GMU_RCG_CMD          0x9318U
#define GPUCC_HUB_AON_CBCR         0x93E8U
#define GPUCC_HUB_RCG_CMD          0x93ECU
#define GPUCC_FF_RCG_CMD           0x9474U
#define GPUCC_CX_GDSC_HW_CTRL      0x9168U /* SM8650 gpucc-sm8650.c (was 0x953C on SM8550) */

#define GMU_ITCM_OFF               0x03000U
#define GMU_DTCM_OFF               0x07000U
#define GMU_DTCM_VERSION_OFF       0x0AFE0U
#define GMU_ICACHE_CONFIG          0x13000U
#define GMU_DCACHE_CONFIG          0x13004U
#define GMU_SYS_BUS_CONFIG         0x1303CU
#define GMU_CM3_SYSRESET           0x14000U
#define GMU_CM3_BOOT_CONFIG        0x14004U
#define GMU_CM3_FW_BUSY            0x14068U
#define GMU_CM3_FW_INIT_RESULT     0x14070U
#define GMU_CM3_CFG                0x140B4U
#define GMU_ALWAYS_ON_CNT_L        0x14220U
#define GMU_ALWAYS_ON_CNT_H        0x14224U
#define GMU_GFX_PWR_CLK_STATUS     0x14340U
#define GMU_RPMH_HYST_CTRL         0x143C0U
#define GMU_RPMH_CTRL              0x143C4U
#define GMU_HFI_CTRL_STATUS        0x14600U
#define GMU_HFI_QTBL_INFO          0x14610U
#define GMU_HFI_QTBL_ADDR          0x14614U
#define GMU_HFI_INIT               0x14618U
#define GMU_G2H_INTR_CLEAR         0x14644U
#define GMU_G2H_INTR_INFO          0x14648U
#define GMU_G2H_INTR_MASK          0x1464CU
#define GMU_H2G_SET                0x14650U
#define GMU_GENERAL_8              0x14734U
#define GMU_GENERAL_9              0x14738U
#define GMU_GENERAL_10             0x1473CU
#define GMU_AO_HOST_INTR_CLR       0x24C10U
#define GMU_AO_HOST_INTR_STATUS    0x24C14U
#define GMU_AO_HOST_INTR_MASK      0x24C18U
#define GMU_AO_AHB_FENCE_RANGE_0   0x24C44U
#define GMU_AO_AHB_FENCE_STATUS    0x24C4CU

#define CX_MISC_TCM_RET_CNTL       0x00E4U
#define CX_MISC_SW_FUSE_VALUE      0x1000U /* REG_A7XX_CX_MISC_SW_FUSE_VALUE (dword 0x400) */
#define CX_MISC_SW_FUSE_RT_BIT     0x0004U /* A7XX_CX_MISC_SW_FUSE_VALUE_RAYTRACING */
#define RSCC_RSC_STATUS0_DRV0      0x0010U
#define RSCC_SEQ_BUSY_DRV0         0x0404U
#define RSCC_SEQ_MEM_0_DRV0        0x0550U
#define PDC_GPU_ENABLE_PDC         0x4500U
#define PDC_GPU_SEQ_START_ADDR     0x4520U

#define CB0_OFF                    0x20000U
#define CB2_OFF                    0x22000U
#define K_ATTR_PTE_NG              0x0000000000000800ULL /* ARM_LPAE_PTE_nG (ASID-tagged TTBR0 user PTEs) */
#define K_ATTR_SQE_RX              0x0000000000000EC3ULL /* RO+X NC OSH nG=1 */
#define K_ATTR_GPU_RW              0x0060000000000E43ULL /* RW+NX NC OSH nG=1 */
#define K_ATTR_GPU_RO              0x0060000000000EC3ULL /* RO+NX NC OSH nG=1 */
#define K_ATTR_GPU_RW_WB           0x0060000000000F47ULL /* RW+NX WBWA ISH nG=1 (MAIR1=0xFF) */
#define K_ATTR_GPU_RO_WB           0x0060000000000FC7ULL /* RO+NX WBWA ISH nG=1 (MAIR1=0xFF) */
#define K_ATTR_SQE_RX_GLOBAL       (K_ATTR_SQE_RX & ~K_ATTR_PTE_NG) /* TTBR1 global RO+X */
#define K_ATTR_GPU_RW_GLOBAL       (K_ATTR_GPU_RW & ~K_ATTR_PTE_NG) /* TTBR1 global RW+NX */

#define KGSL_RING_DWORDS           8192U
#define KGSL_RING_MASK             (KGSL_RING_DWORDS - 1U)
#define MEMPTRS_RING_DW            16U /* 64-byte stride per ring inside MEMPTRS page */
#define MEMPTRS_OFF_RPTR           0U  /* dword idx (+0x00) */
#define MEMPTRS_OFF_BV_RPTR        2U  /* (+0x08) */
#define MEMPTRS_OFF_FENCE_BR       4U  /* (+0x10) */
#define MEMPTRS_OFF_FENCE_BV       6U  /* (+0x18) */
#define MEMPTRS_OFF_TTBR0_LO       8U  /* (+0x20) [8]=TTBR0_LO [9]=TTBR0_HI [10]=CTX_SEQNO */
#define MEMPTRS_RING(r)            ((r) * MEMPTRS_RING_DW)

/* Hardware globals guarded by g_HwLock (lock order: g_HwLock -> g_DcvsLock -> g_TlbLock) */
static KMUTEX g_HwLock;
static KMUTEX g_DcvsLock; /* Dedicated GMU HFI DCVS/thermal mutex (mainline msm_gpu_devfreq df->lock) */
static KMUTEX g_TlbLock;
static BOOLEAN g_HwReady = FALSE;
static BOOLEAN g_HwWedged = FALSE;
static BOOLEAN g_HwHibernated = FALSE;
static BOOLEAN g_HwEverStarted = FALSE;
static BOOLEAN g_Cb0Active = FALSE;
static BOOLEAN g_Cb2Active = FALSE;
static BOOLEAN g_OobHeld = FALSE;
static BOOLEAN g_ZapLoaded = FALSE;
static BOOLEAN g_CpHalted = FALSE;
static BOOLEAN g_Cb0SafeFree = TRUE;
static BOOLEAN g_SplitPagetables = TRUE;
static ULONG g_ActiveRings = 1u; /* 4 when split TTBR1 + preempt records active, else 1 */
static BOOLEAN g_PreemptSelfTestFailed = FALSE;
static ULONGLONG g_KernVaBase = A740_TTBR1_BASE;
static ULONGLONG g_ActiveTtbr0Pa = 0ULL;
static USHORT g_ActiveAsid = 0u;
static ULONG g_FaultCount = 0;
static volatile LONG g_SuspendCount = 0;
static A740_FAULT_INFO g_LastFaultInfo;
static ULONG g_RingWptr[A740_NR_RINGS];
static BOOLEAN g_RingRestoreWptr[A740_NR_RINGS];
static ULONG g_RingSubmittedFence[A740_NR_RINGS];
static ULONGLONG g_RingTtbr0Pa[A740_NR_RINGS];
static USHORT g_RingAsid[A740_NR_RINGS];
static ULONG g_RingCtxSeqno[A740_NR_RINGS];
static UCHAR g_FenceToRing[1024]; /* Recent global fence -> ring index (0..3) */
static volatile ULONG g_CurRing = 0u;
static volatile ULONG g_NextRing = 0u;
static volatile LONG g_PreemptState = A740_PREEMPT_NONE;
static volatile LONG g_PreemptCount = 0;
static volatile LONG g_PreemptFaults = 0;
static volatile LONGLONG g_PreemptTriggerQpc = 0;
static LONGLONG g_PreemptGuardTicks = 0;
static volatile LONG g_ErrIrqCount = 0;
static volatile ULONG g_PendingErrStatus = 0u;
static ULONG g_NextFence = 3;
static volatile LONG g_LastSubmittedFence = 0;

static volatile UCHAR * g_CmdDb = NULL;
static volatile UCHAR * g_Rsc = NULL;
static volatile UCHAR * g_Gcc = NULL;
static volatile UCHAR * g_Gpucc = NULL;
static volatile UCHAR * g_CxMisc = NULL;
static volatile UCHAR * g_Rscc = NULL;
static volatile UCHAR * g_Pdc = NULL;
static volatile UCHAR * g_Smmu = NULL;
static volatile UCHAR * g_Gmu = NULL;
static volatile UCHAR * g_Kgsl = NULL;
static volatile UCHAR * g_Tsens2 = NULL;
static volatile UCHAR * g_Gicd = NULL;
static volatile UCHAR * g_Llcc0 = NULL;
static volatile UCHAR * g_LlccBcast = NULL;
static volatile UCHAR * g_LlccBcastAnd = NULL;
static BOOLEAN          g_LlccGpuActive = FALSE;
static BOOLEAN          g_LlccHtwActive = FALSE;

/* Persistent zero-filled 4 KiB PRR page (< 36-bit PA) for sparse NULL / unbacked tiles */
static PVOID            g_PrrPageVa = NULL;
static ULONGLONG        g_PrrPagePa = 0ULL;
static BOOLEAN          g_PrrHwActive = FALSE;

/* System GPU pools (<64 GB MmNonCached) */
static PVOID             g_GmuPoolVa = NULL;
static ULONGLONG         g_GmuPoolPa = 0;
static volatile ULONG *  g_SysPoolVa = NULL; /* 36 pages: 4x8 rings + memptrs + pwrup + scratch + postamble */
static ULONGLONG         g_SysPoolPa = 0;
static PVOID             g_SqePoolVa = NULL; /* 19 pages */
static ULONGLONG         g_SqePoolPa = 0;
static volatile ULONG *  g_RingVa[A740_NR_RINGS];
static volatile ULONG *  g_MemptrsVa = NULL;
static volatile ULONG *  g_PwrupVa = NULL;
static volatile ULONG *  g_PostambleVa = NULL;
static ULONG             g_PostambleLen = 0u;
static volatile ULONG *  g_HfiVa = NULL;
static A740_CP_SMMU_INFO *g_PreemptSmmuVa = NULL;
static ULONGLONG         g_PreemptSmmuPa = 0;
static PMDL              g_PreemptRecMdl[A740_NR_RINGS];
static A740_PREEMPT_RECORD *g_PreemptRecVa[A740_NR_RINGS];
static A740_SCHED_STATE  g_Sched;
static ULONG             g_HfiSeq = 8u;
static BOOLEAN           g_IfpcEnabled = FALSE;
static BOOLEAN           g_HasRayTracing = FALSE;
static ULONG             g_Sm8650ActiveOppCount = 11u; /* 11 (834MHz), 12 (903MHz), or 14 (1000MHz gated) */
static ULONGLONG         g_Sm8650MaxFreqHz = A740_MAX_FREQ_HZ;
static volatile LONG     g_CurrentFState = 0;
static volatile LONGLONG g_CurrentFreqHz = (LONGLONG)A740_MAX_FREQ_HZ;
static volatile LONG     g_UserGpuCapMhz = 0; /* 0=disabled; runtime GpuCapMhz registry cap */
static LONGLONG          g_UserGpuCapLastPollQpc = 0;
/* Cached APPS RPMh DRV2 TCS0 ARC addresses & NOMINAL/LOW_SVS indices for sleep rail drop */
static ULONG             g_ArcCxAddr = 0u, g_ArcCxNomIdx = 0u, g_ArcCxLowIdx = 0u;
static ULONG             g_ArcMxAddr = 0u, g_ArcMxNomIdx = 0u, g_ArcMxLowIdx = 0u;
static ULONG             g_ArcMxcAddr = 0u, g_ArcMxcNomIdx = 0u, g_ArcMxcLowIdx = 0u;
static ULONG             g_ArcMmcxAddr = 0u, g_ArcMmcxNomIdx = 0u, g_ArcMmcxLowIdx = 0u;
static ULONG             g_ArcGfxAddr = 0u;
static BOOLEAN           g_ArcSleepActive = FALSE;
typedef struct _A740_FENCE_WAITER {
    LIST_ENTRY Link;
    KEVENT     Event;
    ULONG      TargetFence;
} A740_FENCE_WAITER;

static KSPIN_LOCK        g_FenceWaiterLock;
static LIST_ENTRY        g_FenceWaiterList;
static BOOLEAN           g_FenceEventInit = FALSE;
static KEVENT            g_DcvsStopEvent;
static KEVENT            g_DcvsWakeEvent;
static volatile LONG     g_DcvsWakeBoostPending = 0;
static volatile LONG     g_PepBoostReqKind = 0; /* 1=TouchBoost(422MHz), 2=LaunchBoost(578MHz) */
static PCALLBACK_OBJECT  g_PepBoostCbObj = NULL;
static PVOID             g_PepBoostCbReg = NULL;
static ULONG             g_PepBoostHits = 0u;
static BOOLEAN           g_DcvsStopInit = FALSE;
static PETHREAD          g_DcvsThread = NULL;
static volatile LONG     g_IrqCount = 0;
static volatile LONG     g_IsrEntries = 0;
/* Set before the first GPU pool is freed. ISR/DPC and all DIRQL callbacks
 * must stop touching the ring/memptrs mappings once this is set. */
static volatile LONG     g_HwTeardown = 0;
static volatile LONG     g_HwIsrActive = 0;
static volatile LONG     g_FenceIrqCount = 0;
static volatile LONG     g_FenceWaiters = 0;
static volatile LONG     g_FenceIrqArmed = 0;
static volatile LONG     g_FenceIrqArmCount = 0;
static ULONG             g_LastCheckedIrqCount = 0;
static volatile ULONG    g_LastRbbmFault = 0;

#define GMU_POOL_PAGES     128u /* 6 PT + 116 data (A750 gmu_gen70900.bin: 20+28+20+38+1+1+4+4) */
#define SYS_POOL_PAGES     36u /* 32 (4 rings) + 1 memptrs + 1 pwrup + 1 scratch + 1 postamble */
#define SQE_POOL_PAGES     24u /* A750 gen70900_sqe.fw is 85,364 bytes (21 pages) */
#define PREEMPT_SMMU_PAGES A740_NR_RINGS
#define PREEMPT_REC_PAGES  (A740_PREEMPT_RECORD_SIZE / PAGE_SIZE) /* 893 pages (3572 KiB) per ring */

/* Dynamic 3-level 4 KiB page tables for CB0:
 * - TTBR1 (Kernel global SQE/RING/MEMPTRS/PWRUP/SCRATCH/PREEMPT): 1 L1 + 1 L2 + 1 L3 = 12 KiB
 * - TTBR0 (Per-process isolated A740_AS): up to 64 GiB private VA per process, lazily allocated */
#define CB0_L1_SLOTS     64u
#define A740_AS_L1_SLOTS 64u

typedef struct _A740_L2_TABLE {
    volatile ULONGLONG *Va;
    ULONGLONG           Pa;
    volatile ULONGLONG *L3Va[512];
    ULONGLONG           L3Pa[512];
} A740_L2_TABLE;

/* Reusable GPU VA interval allocator */
typedef struct _VA_NODE {
    struct _VA_NODE *Next;
    ULONGLONG        Start;
    ULONGLONG        End;
} VA_NODE;

struct _A740_AS {
    volatile LONG        Refs;
    USHORT               Asid;
    BOOLEAN              OwnsAsid;
    UCHAR                Reserved0;
    ULONG                CtxSeqno;
    volatile ULONG       LastSubmitFence;
    PVOID                ProcessTag;
    KMUTEX               Lock;
    volatile ULONGLONG  *L1Va;
    ULONGLONG            L1Pa;
    A740_L2_TABLE       *L2[A740_AS_L1_SLOTS];
    VA_NODE             *VaFreeHead;
    ULONGLONG            MappedBytes;
    ULONGLONG            VaEnd;
};

/* Unified 16-bit SMMU CB0 ASID allocator: prefers 16..255 (primary pool) and overflows into 256..1279 */
#define A740_EXT_ASID_BASE  256u
#define A740_EXT_ASID_WORDS 16u /* 1024 extended 16-bit ASIDs (256..1279) */
static A740_ASID_POOL g_HwAsidPool;
static ULONGLONG      g_HwExtAsidBitmap[A740_EXT_ASID_WORDS];
static KSPIN_LOCK     g_HwAsidLock;
static BOOLEAN        g_HwAsidPoolInit = FALSE;
static volatile LONG  g_HwNextCtxSeqno = 0;

/* Kernel TTBR1 global page tables (SQE/RING/MEMPTRS/PWRUP/SCRATCH/PREEMPT at A740_TTBR1_BASE) */
static volatile ULONGLONG *g_Cb0KernL1Va = NULL;
static ULONGLONG           g_Cb0KernL1Pa = 0;
static A740_L2_TABLE      *g_Cb0KernL2 = NULL;

/* Default kernel/fallback TTBR0 address space (ASID 1) */
static A740_AS            *g_DefaultAs = NULL;

/* MMIO & timing helpers */
static __inline VOID DmbSy(VOID) { __dmb(_ARM64_BARRIER_SY); }
static __inline VOID DsbSy(VOID) { __dsb(_ARM64_BARRIER_SY); }

static __inline ULONG R32(volatile UCHAR * base, ULONG off)
{
    DmbSy();
    ULONG v = READ_REGISTER_ULONG((volatile ULONG *)(base + off));
    DmbSy();
    return v;
}

static __inline VOID W32(volatile UCHAR * base, ULONG off, ULONG v)
{
    DmbSy();
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), v);
    DmbSy();
}

static __inline ULONGLONG R64(volatile UCHAR * base, ULONG off)
{
    DmbSy();
    ULONGLONG v = READ_REGISTER_ULONG64((volatile ULONG64 *)(base + off));
    DmbSy();
    return v;
}

static __inline VOID W64(volatile UCHAR * base, ULONG off, ULONGLONG v)
{
    DmbSy();
    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(base + off), v);
    DmbSy();
}

static __inline ULONG KgslR32(ULONG dw) { return R32(g_Kgsl, dw * 4u); }
static __inline VOID  KgslW32(ULONG dw, ULONG v) { W32(g_Kgsl, dw * 4u, v); }
static __inline ULONG GmuDwR32(ULONG dw) { return R32(g_Gmu, (dw - 0x1A800u) * 4u); }
static __inline VOID  GmuDwW32(ULONG dw, ULONG v) { W32(g_Gmu, (dw - 0x1A800u) * 4u, v); }

static VOID SleepMs(ULONG ms)
{
    LARGE_INTEGER li;
    if (ms == 0) return;
    li.QuadPart = -((LONGLONG)ms * 10000LL);
    KeDelayExecutionThread(KernelMode, FALSE, &li);
}

static VOID StallUs(ULONG us)
{
    while (us > 1000u) {
        KeStallExecutionProcessor(1000u);
        us -= 1000u;
    }
    if (us > 0u) {
        KeStallExecutionProcessor(us);
    }
}

static volatile UCHAR * MapIo(ULONGLONG pa, SIZE_T sz)
{
    PHYSICAL_ADDRESS a;
    a.QuadPart = (LONGLONG)pa;
    return (volatile UCHAR *)MmMapIoSpaceEx(a, sz, PAGE_READWRITE | PAGE_NOCACHE);
}

static VOID UnmapIo(volatile UCHAR **p, SIZE_T sz)
{
    if (*p != NULL) {
        MmUnmapIoSpace((PVOID)*p, sz);
        *p = NULL;
    }
}

static PVOID AllocContig36(SIZE_T bytes, PULONGLONG paOut)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    PVOID va;
    ULONGLONG pa;

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    bound.QuadPart = 0;
    va = MmAllocateContiguousMemorySpecifyCache(bytes, lo, hi, bound, MmNonCached);
    if (va == NULL) {
        return NULL;
    }
    pa = (ULONGLONG)MmGetPhysicalAddress(va).QuadPart;
    if ((pa & (PAGE_SIZE - 1)) != 0 || pa + bytes > (1ULL << 36)) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, MmNonCached);
        return NULL;
    }
    RtlZeroMemory(va, bytes);
    *paOut = pa;
    return va;
}

/* Coherent WBWA cached <36-bit page-table allocator for SM8550 SMMU CB0 (TCR=0xB5193519 ISH WBWA).
 * Eliminates uncached DRAM page-table writes during BO map/unmap & VM_BIND; callers issue DmbSy()
 * before publishing PTEs or issuing TLBI. */
static PVOID AllocContig36Cached(SIZE_T bytes, PULONGLONG paOut)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    PVOID va;
    ULONGLONG pa;

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    bound.QuadPart = 0;
    va = MmAllocateContiguousMemorySpecifyCache(bytes, lo, hi, bound, MmCached);
    if (va == NULL) {
        return NULL;
    }
    pa = (ULONGLONG)MmGetPhysicalAddress(va).QuadPart;
    if ((pa & (PAGE_SIZE - 1)) != 0 || pa + bytes > (1ULL << 36)) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, MmCached);
        return NULL;
    }
    RtlZeroMemory(va, bytes);
    *paOut = pa;
    return va;
}

static VOID FreeContig36Cached(PVOID va, SIZE_T bytes)
{
    if (va != NULL) {
        MmFreeContiguousMemorySpecifyCache(va, bytes, MmCached);
    }
}

/* PM4 helpers */
static ULONG Pm4Parity(ULONG v)
{
    return (0x9669u >> (0xFu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^
            (v >> 16) ^ (v >> 20) ^ (v >> 24) ^ (v >> 28)))) & 1u;
}

static ULONG Pm4Type4(ULONG reg, ULONG cnt)
{
    return 0x40000000u | (cnt & 0x7Fu) | (Pm4Parity(cnt) << 7) |
           ((reg & 0x3FFFFu) << 8) | (Pm4Parity(reg) << 27);
}

static ULONG Pm4Type7(ULONG op, ULONG cnt)
{
    return 0x70000000u | (cnt & 0x7FFFu) | (Pm4Parity(cnt) << 15) |
           ((op & 0x7Fu) << 16) | (Pm4Parity(op) << 23);
}

/* SCM call with exact mainline qcom_scm-smc.c QCOM_A6 interrupted + EBUSY retry */
static BOOLEAN ScmCall64(ULONGLONG fid, ULONGLONG arginfo,
                         ULONGLONG a0, ULONGLONG a1, ULONGLONG a2, ULONGLONG a3,
                         PULONGLONG r0Out, PULONGLONG r1Out)
{
    ULONGLONG regs[8];
    ULONGLONG curA0 = fid;
    ULONGLONG curA6 = 0ULL;
    ULONG busy = 0;

    for (ULONG tries = 0; tries < 100000u; tries++) {
        regs[0] = curA0;
        regs[1] = arginfo;
        regs[2] = a0;
        regs[3] = a1;
        regs[4] = a2;
        regs[5] = a3;
        regs[6] = curA6;
        regs[7] = 0ULL;
        A740SmcCall(regs);
        if (regs[0] == 1ULL) {
            curA0 = 1ULL;
            curA6 = regs[6];
            continue;
        }
        if (regs[0] == (ULONGLONG)(LONGLONG)-12 && busy < 20u) {
            busy++;
            SleepMs(30u);
            curA0 = fid;
            curA6 = 0ULL;
            continue;
        }
        if (r0Out) *r0Out = regs[0];
        if (r1Out) *r1Out = regs[1];
        return TRUE;
    }
    if (r0Out) *r0Out = regs[0];
    if (r1Out) *r1Out = regs[1];
    return FALSE;
}

/* Firmware file reader */
static BOOLEAN ReadFwPair(PCWSTR p1, PCWSTR p2, PUCHAR buf, ULONG cap, PULONG outLen)
{
    PCWSTR paths[2] = { p1, p2 };
    for (ULONG idx = 0; idx < 2; idx++) {
        UNICODE_STRING u;
        OBJECT_ATTRIBUTES oa;
        IO_STATUS_BLOCK iosb;
        HANDLE hf = NULL;
        ULONG total = 0;
        LARGE_INTEGER off;

        RtlInitUnicodeString(&u, paths[idx]);
        InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        if (!NT_SUCCESS(ZwCreateFile(&hf, FILE_GENERIC_READ, &oa, &iosb, NULL,
                                     FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                     FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
            continue;
        }
        off.QuadPart = 0;
        while (total < cap) {
            NTSTATUS st = ZwReadFile(hf, NULL, NULL, NULL, &iosb,
                                     buf + total, cap - total, &off, NULL);
            if (st == STATUS_END_OF_FILE || iosb.Information == 0) break;
            if (!NT_SUCCESS(st)) {
                total = 0;
                break;
            }
            total += (ULONG)iosb.Information;
            off.QuadPart = (LONGLONG)total;
        }
        ZwClose(hf);
        if (total >= 16u) {
            *outLen = total;
            return TRUE;
        }
    }
    return FALSE;
}

static __inline USHORT Le16(const UCHAR *p) { return (USHORT)(p[0] | ((USHORT)p[1] << 8)); }
static __inline ULONG  Le32(const UCHAR *p)
{
    return (ULONG)p[0] | ((ULONG)p[1] << 8) | ((ULONG)p[2] << 16) | ((ULONG)p[3] << 24);
}

/* CMD_DB & RPMh helpers */
typedef struct _CMD_DB_ARC {
    ULONG  Addr;
    USHORT Vlvls[16];
    ULONG  NumVlvls;
} CMD_DB_ARC;

static BOOLEAN CmdDbLookupArc(PCSTR name, CMD_DB_ARC *out)
{
    RtlZeroMemory(out, sizeof(*out));
    if (g_CmdDb == NULL || g_CmdDb[4] != 0xDB || g_CmdDb[5] != 0x30 ||
        g_CmdDb[6] != 0x03 || g_CmdDb[7] != 0x0C) {
        return FALSE;
    }
    SIZE_T nlen = strlen(name);
    if (nlen > 8) nlen = 8;
    for (ULONG i = 0; i < 8u; i++) {
        const volatile UCHAR *r = g_CmdDb + 8u + 16u * i;
        USHORT slv = *(const volatile USHORT *)(r + 0);
        USHORT hOff = *(const volatile USHORT *)(r + 2);
        USHORT dOff = *(const volatile USHORT *)(r + 4);
        USHORT cnt = *(const volatile USHORT *)(r + 6);
        if (slv == 0) break;
        if (144u + hOff + 24u * cnt > SZ_CMD_DB) continue;
        const volatile UCHAR *e = g_CmdDb + 144u + hOff;
        for (ULONG j = 0; j < cnt; j++, e += 24u) {
            BOOLEAN m = TRUE;
            for (ULONG k = 0; k < 8u; k++) {
                UCHAR c = (k < nlen) ? (UCHAR)name[k] : 0;
                if (e[k] != c) { m = FALSE; break; }
            }
            if (m) {
                out->Addr = *(const volatile ULONG *)(e + 16);
                USHORT alen = *(const volatile USHORT *)(e + 20);
                USHORT aoff = *(const volatile USHORT *)(e + 22);
                ULONG absOff = 144u + dOff + aoff;
                if (alen >= 2 && absOff + alen <= SZ_CMD_DB) {
                    ULONG max16 = alen >> 1;
                    const volatile USHORT *aux = (const volatile USHORT *)(g_CmdDb + absOff);
                    if (max16 > 16) max16 = 16;
                    for (ULONG idx = 0; idx < max16; idx++) {
                        out->Vlvls[idx] = aux[idx];
                        if (idx > 0 && out->Vlvls[idx - 1] != 0 && aux[idx] == 0) break;
                        out->NumVlvls = idx + 1;
                    }
                }
                return TRUE;
            }
        }
    }
    return FALSE;
}

typedef struct {
    ULONG  Addr;
    ULONG  Unit;
    USHORT Width;
    UCHAR  Vcd;
} CMD_DB_BCM;

/* Mainline drivers/soc/qcom/cmd-db.c + a6xx_gmu.c struct bcm_db lookup */
static BOOLEAN CmdDbLookupBcm(PCSTR name, CMD_DB_BCM *out)
{
    RtlZeroMemory(out, sizeof(*out));
    if (g_CmdDb == NULL || g_CmdDb[4] != 0xDB || g_CmdDb[5] != 0x30 ||
        g_CmdDb[6] != 0x03 || g_CmdDb[7] != 0x0C) {
        return FALSE;
    }
    SIZE_T nlen = strlen(name);
    if (nlen > 8) nlen = 8;
    for (ULONG i = 0; i < 8u; i++) {
        const volatile UCHAR *r = g_CmdDb + 8u + 16u * i;
        USHORT slv = *(const volatile USHORT *)(r + 0);
        USHORT hOff = *(const volatile USHORT *)(r + 2);
        USHORT dOff = *(const volatile USHORT *)(r + 4);
        USHORT cnt = *(const volatile USHORT *)(r + 6);
        if (slv == 0) break;
        if (144u + hOff + 24u * cnt > SZ_CMD_DB) continue;
        const volatile UCHAR *e = g_CmdDb + 144u + hOff;
        for (ULONG j = 0; j < cnt; j++, e += 24u) {
            BOOLEAN m = TRUE;
            for (ULONG k = 0; k < 8u; k++) {
                UCHAR c = (k < nlen) ? (UCHAR)name[k] : 0;
                if (e[k] != c) { m = FALSE; break; }
            }
            if (m) {
                out->Addr = *(const volatile ULONG *)(e + 16);
                USHORT alen = *(const volatile USHORT *)(e + 20);
                USHORT aoff = *(const volatile USHORT *)(e + 22);
                ULONG absOff = 144u + dOff + aoff;
                if (alen >= 8u && absOff + 8u <= SZ_CMD_DB) {
                    const volatile UCHAR *aux = g_CmdDb + absOff;
                    out->Unit  = *(const volatile ULONG *)(aux + 0);
                    out->Width = *(const volatile USHORT *)(aux + 4);
                    out->Vcd   = *(const volatile UCHAR *)(aux + 6);
                }
                return TRUE;
            }
        }
    }
    return FALSE;
}

static ULONG FindArcIdx(const CMD_DB_ARC *arc, USHORT minVlvl)
{
    for (ULONG i = 0; i < arc->NumVlvls; i++) {
        if (arc->Vlvls[i] >= minVlvl) return i;
    }
    for (LONG i = (LONG)arc->NumVlvls - 1; i >= 0; i--) {
        if (arc->Vlvls[i] != 0) return (ULONG)i;
    }
    return 0;
}

#define RSC_TCS_OFF 0xD00U
static BOOLEAN WaitTcs(ULONG off, ULONG mask, ULONG want, ULONG maxMs)
{
    for (ULONG us = 0; us < 200u; us++) {
        if ((R32(g_Rsc, off) & mask) == want) return TRUE;
        KeStallExecutionProcessor(1u);
    }
    for (ULONG ms = 0; ms < maxMs; ms++) {
        SleepMs(1u);
        if ((R32(g_Rsc, off) & mask) == want) return TRUE;
    }
    return (R32(g_Rsc, off) & mask) == want;
}

static BOOLEAN RpmhWriteTcs0(ULONG addr, ULONG data)
{
    ULONG svIrqEn, svCmdEn, svMsg[4], svAddr[4], svData[4], en;
    BOOLEAN ok, idle;

    if (g_Rsc == NULL || addr == 0) return FALSE;
    if (!WaitTcs(RSC_TCS_OFF + 0x28u, 1u, 1u, 10u)) return FALSE;

    svIrqEn = R32(g_Rsc, RSC_TCS_OFF + 0x00u);
    svCmdEn = R32(g_Rsc, RSC_TCS_OFF + 0x2Cu);
    for (ULONG i = 0; i < 4u; i++) {
        svMsg[i]  = R32(g_Rsc, RSC_TCS_OFF + 0x34u + 24u * i);
        svAddr[i] = R32(g_Rsc, RSC_TCS_OFF + 0x38u + 24u * i);
        svData[i] = R32(g_Rsc, RSC_TCS_OFF + 0x3Cu + 24u * i);
    }
    W32(g_Rsc, RSC_TCS_OFF + 0x08u, 1u);
    if ((svIrqEn & 1u) == 0u) W32(g_Rsc, RSC_TCS_OFF + 0x00u, svIrqEn | 1u);
    W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, 0u);
    W32(g_Rsc, RSC_TCS_OFF + 0x34u, 8u | 0x100u | 0x10000u);
    W32(g_Rsc, RSC_TCS_OFF + 0x38u, addr);
    W32(g_Rsc, RSC_TCS_OFF + 0x3Cu, data);
    W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, 1u);

    en = R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en &= ~(1u << 24); W32(g_Rsc, RSC_TCS_OFF + 0x24u, en); (void)R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en &= ~(1u << 16); W32(g_Rsc, RSC_TCS_OFF + 0x24u, en); (void)R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en |= (1u << 16);  W32(g_Rsc, RSC_TCS_OFF + 0x24u, en); (void)R32(g_Rsc, RSC_TCS_OFF + 0x24u);
    en |= (1u << 24);  W32(g_Rsc, RSC_TCS_OFF + 0x24u, en);

    ok = WaitTcs(RSC_TCS_OFF + 0x04u, 1u, 1u, 100u);
    idle = WaitTcs(RSC_TCS_OFF + 0x28u, 1u, 1u, 10u);
    if (idle) {
        W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, 0u);
        for (ULONG i = 0; i < 4u; i++) {
            W32(g_Rsc, RSC_TCS_OFF + 0x34u + 24u * i, svMsg[i]);
            W32(g_Rsc, RSC_TCS_OFF + 0x38u + 24u * i, svAddr[i]);
            W32(g_Rsc, RSC_TCS_OFF + 0x3Cu + 24u * i, svData[i]);
        }
        W32(g_Rsc, RSC_TCS_OFF + 0x2Cu, svCmdEn);
    }
    W32(g_Rsc, RSC_TCS_OFF + 0x08u, 1u);
    /* Keep bit 0 set instead of writing back stale svIrqEn so TCS1 (cam) / TCS2 (iris) bits are never clobbered. */
    return ok && idle;
}

/* Clock / PLL / RCG / Poll helpers */
static BOOLEAN PollReg(volatile UCHAR * base, ULONG off, ULONG mask, ULONG exp, ULONG timeoutUs)
{
    for (ULONG t = 0; t <= timeoutUs; t += 5u) {
        ULONG v = R32(base, off);
        if (v == 0xFFFFFFFFu) return FALSE;
        if ((v & mask) == exp) return TRUE;
        StallUs(5u);
    }
    return FALSE;
}

static BOOLEAN PollBit0Clear(volatile UCHAR * base, ULONG off, ULONG maxUs)
{
    for (ULONG t = 0; t <= maxUs; t += 5u) {
        ULONG v = R32(base, off);
        if (v != 0xFFFFFFFFu && (v & 1u) == 0u) return TRUE;
        StallUs(5u);
    }
    return FALSE;
}

static BOOLEAN EnableBranch(volatile UCHAR * base, ULONG off, BOOLEAN allowHwcg, BOOLEAN delayOnly)
{
    ULONG v = R32(base, off);
    if (v == 0xFFFFFFFFu) return FALSE;
    if ((v & 1u) == 0u) W32(base, off, v | 1u);
    if (delayOnly) {
        StallUs(15u);
        return R32(base, off) != 0xFFFFFFFFu;
    }
    for (ULONG t = 0; t <= 500u; t += 5u) {
        v = R32(base, off);
        if (v == 0xFFFFFFFFu) return FALSE;
        if ((v & 1u) && (((v & 0x80000000u) == 0u) || (allowHwcg && (v & 2u)))) return TRUE;
        StallUs(5u);
    }
    return FALSE;
}

static BOOLEAN ProgramRcg(volatile UCHAR * base, ULONG cmdOff, ULONG cfgVal)
{
    ULONG cmd = R32(base, cmdOff), cfg, newCfg;
    BOOLEAN forced = FALSE, ok;
    if (cmd == 0xFFFFFFFFu) return FALSE;
    if ((cmd & 2u) == 0u) {
        W32(base, cmdOff, cmd | 2u);
        forced = TRUE;
    }
    if (!PollReg(base, cmdOff, 0x80000000u, 0u, 500u)) return FALSE;
    cfg = R32(base, cmdOff + 4u);
    newCfg = (cfg & ~0x0010371Fu) | cfgVal;
    if (newCfg != cfg) W32(base, cmdOff + 4u, newCfg);
    cmd = R32(base, cmdOff);
    W32(base, cmdOff, cmd | 1u);
    ok = PollReg(base, cmdOff, 1u, 0u, 500u);
    if (forced) {
        cmd = R32(base, cmdOff);
        W32(base, cmdOff, cmd & ~2u);
    }
    return ok;
}

static BOOLEAN ConfigLucidPll(ULONG pllOff, ULONG lVal, ULONG alphaVal, BOOLEAN lockRun)
{
    ULONG mode = R32(g_Gpucc, pllOff + PLL_OFF_MODE);
    ULONG op, curL, curA, user;
    if (mode == 0xFFFFFFFFu) return FALSE;
    if (lockRun) {
        op = R32(g_Gpucc, pllOff + PLL_OFF_OPMODE);
        curL = R32(g_Gpucc, pllOff + PLL_OFF_L_VAL);
        curA = R32(g_Gpucc, pllOff + PLL_OFF_ALPHA_VAL);
        user = R32(g_Gpucc, pllOff + PLL_OFF_USER_CTL);
        if ((mode & 0x80000005u) == 0x80000005u && op == 1u && (user & 1u) &&
            (curL & 0xFFFFu) == lVal && (curA & 0xFFFFu) == alphaVal) {
            return TRUE;
        }
        W32(g_Gpucc, pllOff + PLL_OFF_MODE, mode & ~1u);
    } else {
        W32(g_Gpucc, pllOff + PLL_OFF_MODE, 0u);
    }
    W32(g_Gpucc, pllOff + PLL_OFF_OPMODE, 0u);
    if (!lockRun) W32(g_Gpucc, pllOff + PLL_OFF_USER_CTL, 0u);
    StallUs(2u);

    W32(g_Gpucc, pllOff + PLL_OFF_L_VAL, 0x44440000u | lVal);
    W32(g_Gpucc, pllOff + PLL_OFF_ALPHA_VAL, alphaVal);
    W32(g_Gpucc, pllOff + PLL_OFF_CONFIG_CTL, 0x20485699u);
    W32(g_Gpucc, pllOff + PLL_OFF_CONFIG_CTL_U, 0x00182261u);
    W32(g_Gpucc, pllOff + PLL_OFF_CONFIG_CTL_U1, 0x82AA299Cu);
    W32(g_Gpucc, pllOff + PLL_OFF_USER_CTL_U, 0x00000005u);
    W32(g_Gpucc, pllOff + 0x2Cu, 0u); /* PLL_OFF_TEST_CTL */
    W32(g_Gpucc, pllOff + PLL_OFF_TEST_CTL_U, 0x00000003u);
    W32(g_Gpucc, pllOff + PLL_OFF_TEST_CTL_U1, 0x00009000u);
    W32(g_Gpucc, pllOff + PLL_OFF_TEST_CTL_U2, 0x00000034u);
    if (!lockRun) {
        /* Mainline clk_lucid_ole_pll_configure: STANDBY with RESET_N de-asserted, OUTCTRL=0 */
        W32(g_Gpucc, pllOff + PLL_OFF_MODE, 4u);
        return TRUE;
    }

    mode = R32(g_Gpucc, pllOff + PLL_OFF_MODE);
    W32(g_Gpucc, pllOff + PLL_OFF_MODE, mode | 4u);
    W32(g_Gpucc, pllOff + PLL_OFF_OPMODE, 1u);
    if (!PollReg(g_Gpucc, pllOff + PLL_OFF_MODE, 0x80000000u, 0x80000000u, 1500u)) return FALSE;
    user = R32(g_Gpucc, pllOff + PLL_OFF_USER_CTL);
    W32(g_Gpucc, pllOff + PLL_OFF_USER_CTL, user | 1u);
    mode = R32(g_Gpucc, pllOff + PLL_OFF_MODE);
    W32(g_Gpucc, pllOff + PLL_OFF_MODE, mode | 1u);
    return (R32(g_Gpucc, pllOff + PLL_OFF_MODE) & 0x80000005u) == 0x80000005u;
}

static BOOLEAN CxAxiGateOpen(VOID)
{
    if (g_Gcc == NULL || g_Gpucc == NULL) return FALSE;
    ULONG bcr = R32(g_Gcc, GCC_GPU_BCR);
    ULONG cfg = R32(g_Gcc, GCC_GPU_CFG_AHB_CBCR);
    if ((bcr & 1u) != 0 || (cfg & 1u) == 0 || ((cfg & 0x80000000u) && (cfg & 2u) == 0)) return FALSE;
    ULONG cxBcr = R32(g_Gpucc, GPUCC_CX_BCR);
    ULONG cxGds = R32(g_Gpucc, GPUCC_CX_GDSCR);
    ULONG cxHw  = R32(g_Gpucc, GPUCC_CX_GDSC_HW_CTRL);
    ULONG ahb   = R32(g_Gpucc, GPUCC_AHB_CBCR);
    if (cxBcr == 0xFFFFFFFFu || (cxBcr & 1u) != 0) return FALSE;
    if ((cxGds & 0x80000001u) != 0x80000000u || cxHw == 0xFFFFFFFFu || (cxHw & 0x80000000u) == 0) return FALSE;
    if ((ahb >> 28) != 0u && (ahb >> 28) != 2u) return FALSE;
    /* On SM8650 GPUCC, HUB_AON is clk_branch2_aon (CLK_OFF=0, BIT(0) may read 0) */
    return ((R32(g_Gpucc, GPUCC_HUB_AON_CBCR) & 0x80000000u) == 0u) &&
           ((R32(g_Gpucc, GPUCC_HUB_CX_INT_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_CX_FF_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_MEMNOC_GFX_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_CXO_CBCR) & 0x80000001u) == 1u) &&
           ((R32(g_Gpucc, GPUCC_CX_GMU_CBCR) & 0x80000001u) == 1u);
}

static BOOLEAN GxAxiGateOpen(VOID)
{
    if (!CxAxiGateOpen()) return FALSE;
    ULONG gxBcr = R32(g_Gpucc, GPUCC_GX_BCR);
    ULONG gxGds = R32(g_Gpucc, GPUCC_GX_GDSCR);
    ULONG gxCfg = R32(g_Gpucc, GPUCC_GX_CFG_GDSCR);
    if (gxBcr == 0xFFFFFFFFu || (gxBcr & 1u) != 0) return FALSE;
    return ((gxGds & 0x80000001u) == 0x80000000u) && ((gxCfg & (1u << 15)) == 0u);
}

/* Per-address-space reusable GPU VA interval allocator (guarded by As->Lock) */
static VOID AsVaInitLocked(A740_AS *As, ULONGLONG VaEnd)
{
    while (As->VaFreeHead != NULL) {
        VA_NODE *n = As->VaFreeHead;
        As->VaFreeHead = n->Next;
        ExFreePoolWithTag(n, A740_POOL_TAG);
    }
    As->VaEnd = VaEnd;
    As->VaFreeHead = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
    if (As->VaFreeHead != NULL) {
        As->VaFreeHead->Next = NULL;
        As->VaFreeHead->Start = A740_VA_USER_START;
        As->VaFreeHead->End = VaEnd;
    }
}

static VOID AsVaDestroyLocked(A740_AS *As)
{
    while (As->VaFreeHead != NULL) {
        VA_NODE *n = As->VaFreeHead;
        As->VaFreeHead = n->Next;
        ExFreePoolWithTag(n, A740_POOL_TAG);
    }
}

static ULONGLONG AsVaAllocLocked(A740_AS *As, SIZE_T Bytes)
{
    ULONGLONG vaLimit = HwUserVaEnd();
    if (Bytes == 0 || (Bytes & (PAGE_SIZE - 1)) != 0) return 0;

    /* Pass 0: Prefer >= 512 MiB (0x20000000) so auto-allocated Gallium/WDDM BOs stay inside
     * proven L1 slot 0 [512 MiB..1 GiB) while keeping [0x02000000..0x20000000) (480 MiB) free
     * for Turnip bottom-up low-VA softpins; Pass 1 falls back to first-fit across [VA_START..vaLimit). */
    for (int pass = 0; pass < 2; pass++) {
        ULONGLONG minBase = (pass == 0) ? 0x20000000ULL : A740_VA_USER_START;
        VA_NODE **prev = &As->VaFreeHead;
        for (VA_NODE *cur = As->VaFreeHead; cur != NULL; prev = &cur->Next, cur = cur->Next) {
            ULONGLONG effEnd = (cur->End > vaLimit) ? vaLimit : cur->End;
            if (effEnd <= minBase || cur->Start >= effEnd) continue;
            ULONGLONG effStart = (cur->Start < minBase) ? minBase : cur->Start;
            ULONGLONG len = effEnd - effStart;
            ULONGLONG pad = (effStart == cur->Start && len >= (ULONGLONG)Bytes + 2ULL * PAGE_SIZE) ? PAGE_SIZE : 0ULL;
            ULONGLONG start = effStart + pad;
            if (len < pad + Bytes) continue;

            if (start > cur->Start) {
                VA_NODE *rem = NULL;
                if (start + Bytes < cur->End) {
                    rem = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
                    if (rem == NULL) return 0;
                    rem->Start = start + Bytes;
                    rem->End = cur->End;
                    rem->Next = cur->Next;
                    cur->Next = rem;
                }
                cur->End = start;
            } else if (start + Bytes == cur->End) {
                *prev = cur->Next;
                ExFreePoolWithTag(cur, A740_POOL_TAG);
            } else {
                cur->Start = start + Bytes;
            }
            return start;
        }
    }
    return 0;
}

static BOOLEAN AsVaReserveLocked(A740_AS *As, ULONGLONG Va, SIZE_T Bytes)
{
    VA_NODE **prev = &As->VaFreeHead;
    if (Bytes == 0 || (Va & (PAGE_SIZE - 1)) != 0 || (Bytes & (PAGE_SIZE - 1)) != 0) return FALSE;
    for (VA_NODE *cur = As->VaFreeHead; cur != NULL; prev = &cur->Next, cur = cur->Next) {
        if (Va >= cur->Start && Va + Bytes <= cur->End) {
            if (Va == cur->Start && Va + Bytes == cur->End) {
                *prev = cur->Next;
                ExFreePoolWithTag(cur, A740_POOL_TAG);
            } else if (Va == cur->Start) {
                cur->Start += Bytes;
            } else if (Va + Bytes == cur->End) {
                cur->End = Va;
            } else {
                VA_NODE *hi = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
                if (hi == NULL) return FALSE;
                hi->Start = Va + Bytes;
                hi->End = cur->End;
                hi->Next = cur->Next;
                cur->End = Va;
                cur->Next = hi;
            }
            return TRUE;
        }
    }
    return FALSE;
}

static VOID AsVaFreeLocked(A740_AS *As, ULONGLONG Va, SIZE_T Bytes)
{
    VA_NODE **prev = &As->VaFreeHead;
    VA_NODE *cur, *node;
    ULONGLONG end = Va + Bytes;

    if (Va == 0 || Bytes == 0) return;
    while (*prev != NULL && (*prev)->Start < Va) {
        prev = &(*prev)->Next;
    }
    if (prev != &As->VaFreeHead) {
        VA_NODE *pnode = CONTAINING_RECORD(prev, VA_NODE, Next);
        if (pnode->End == Va) {
            pnode->End = end;
            if (pnode->Next != NULL && pnode->End == pnode->Next->Start) {
                VA_NODE *nx = pnode->Next;
                pnode->End = nx->End;
                pnode->Next = nx->Next;
                ExFreePoolWithTag(nx, A740_POOL_TAG);
            }
            return;
        }
    }
    cur = *prev;
    if (cur != NULL && end == cur->Start) {
        cur->Start = Va;
        return;
    }
    node = (VA_NODE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VA_NODE), A740_POOL_TAG);
    if (node != NULL) {
        node->Start = Va;
        node->End = end;
        node->Next = cur;
        *prev = node;
    }
}

/* Targeted SMMU CB0 TLB invalidation (mainline arm-smmu-qcom.c flush_walk_prefer_tlbiasid).
 * Guarded by g_TlbLock so per-process unmaps never contend with g_HwLock ring submissions. */
static VOID Cb0TlbInvalidateAsid(USHORT Asid)
{
    KeWaitForSingleObject(&g_TlbLock, Executive, KernelMode, FALSE, NULL);
    if (g_Cb0Active && g_Smmu != NULL) {
        DmbSy();
        if (g_SplitPagetables && Asid != 0u) {
            W32(g_Smmu, CB0_OFF + 0x610u, (ULONG)Asid); /* ARM_SMMU_CB_S1_TLBIASID */
        } else {
            W32(g_Smmu, CB0_OFF + 0x618u, 0u);          /* CB0_TLBIALL */
        }
        W32(g_Smmu, CB0_OFF + 0x7F0u, 0xFFFFFFFFu);     /* CB0_TLBSYNC */
        (void)PollBit0Clear(g_Smmu, CB0_OFF + 0x7F4u, 1000u);
        DmbSy();
    }
    KeReleaseMutex(&g_TlbLock, FALSE);
}

static BOOLEAN AsUnmapRangeLocked(A740_AS *As, ULONGLONG Va, SIZE_T Pages, BOOLEAN FlushTlb);

static BOOLEAN AsMapRangeLockedEx(A740_AS *As, ULONGLONG Va, const PFN_NUMBER *Pfns, ULONGLONG ContigPa,
                                  SIZE_T Pages, ULONGLONG Attr, BOOLEAN FlushTlb, PBOOLEAN OutNeedFlush)
{
    BOOLEAN overwrote = FALSE;
    SIZE_T newlyMapped = 0;
    if (As == NULL || As->L1Va == NULL) return FALSE;
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Va + (ULONGLONG)p * PAGE_SIZE;
        ULONGLONG pa = (Pfns != NULL) ? ((ULONGLONG)Pfns[p] << PAGE_SHIFT) : (ContigPa + (ULONGLONG)p * PAGE_SIZE);
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);

        if (l1i >= A740_AS_L1_SLOTS || pa + PAGE_SIZE > (1ULL << 36)) {
            if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
            return FALSE;
        }
        A740_L2_TABLE *t2 = As->L2[l1i];
        if (t2 == NULL) {
            t2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (t2 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            t2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &t2->Pa);
            if (t2->Va == NULL) {
                ExFreePoolWithTag(t2, A740_POOL_TAG);
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            As->L1Va[l1i] = t2->Pa | 3ULL;
            As->L2[l1i] = t2;
        }
        if (t2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            t2->Va[l2i] = l3Pa | 3ULL;
            t2->L3Va[l2i] = l3;
            t2->L3Pa[l2i] = l3Pa;
        }
        if (t2->L3Va[l2i][l3i] != 0ULL) {
            overwrote = TRUE;
        } else {
            newlyMapped++;
        }
        t2->L3Va[l2i][l3i] = pa | Attr;
    }
    DmbSy(); /* ARMv8 SMMU never caches invalid PTEs (mainline io-pgtable-arm.c:612 wmb()) */
    if (OutNeedFlush != NULL && overwrote) {
        *OutNeedFlush = TRUE;
    }
    if (FlushTlb && overwrote) {
        Cb0TlbInvalidateAsid(As->Asid);
    }
    As->MappedBytes += (ULONGLONG)newlyMapped * PAGE_SIZE;
    return TRUE;
}

static BOOLEAN AsMapRangeLocked(A740_AS *As, ULONGLONG Va, const PFN_NUMBER *Pfns, ULONGLONG ContigPa,
                                SIZE_T Pages, ULONGLONG Attr)
{
    return AsMapRangeLockedEx(As, Va, Pfns, ContigPa, Pages, Attr, TRUE, NULL);
}

/* Map a single repeated physical page (e.g. hardware PRR zero page) across [Va, Va + Pages*4K) */
static BOOLEAN AsMapRepeatPageLockedEx(A740_AS *As, ULONGLONG Va, ULONGLONG SinglePa,
                                       SIZE_T Pages, ULONGLONG Attr, BOOLEAN FlushTlb, PBOOLEAN OutNeedFlush)
{
    BOOLEAN overwrote = FALSE;
    SIZE_T newlyMapped = 0;
    if (As == NULL || As->L1Va == NULL || SinglePa == 0ULL || SinglePa + PAGE_SIZE > (1ULL << 36)) {
        return FALSE;
    }
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Va + (ULONGLONG)p * PAGE_SIZE;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);

        if (l1i >= A740_AS_L1_SLOTS) {
            if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
            return FALSE;
        }
        A740_L2_TABLE *t2 = As->L2[l1i];
        if (t2 == NULL) {
            t2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (t2 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            t2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &t2->Pa);
            if (t2->Va == NULL) {
                ExFreePoolWithTag(t2, A740_POOL_TAG);
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            As->L1Va[l1i] = t2->Pa | 3ULL;
            As->L2[l1i] = t2;
        }
        if (t2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) {
                if (p > 0) (void)AsUnmapRangeLocked(As, Va, p, TRUE);
                return FALSE;
            }
            DmbSy();
            t2->Va[l2i] = l3Pa | 3ULL;
            t2->L3Va[l2i] = l3;
            t2->L3Pa[l2i] = l3Pa;
        }
        if (t2->L3Va[l2i][l3i] != 0ULL) {
            overwrote = TRUE;
        } else {
            newlyMapped++;
        }
        t2->L3Va[l2i][l3i] = SinglePa | Attr;
    }
    DmbSy();
    if (OutNeedFlush != NULL && overwrote) {
        *OutNeedFlush = TRUE;
    }
    if (FlushTlb && overwrote) {
        Cb0TlbInvalidateAsid(As->Asid);
    }
    As->MappedBytes += (ULONGLONG)newlyMapped * PAGE_SIZE;
    return TRUE;
}

static BOOLEAN AsUnmapRangeLocked(A740_AS *As, ULONGLONG Va, SIZE_T Pages, BOOLEAN FlushTlb)
{
    SIZE_T unmapped = 0;
    if (As == NULL) return FALSE;
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Va + (ULONGLONG)p * PAGE_SIZE;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);
        if (l1i < A740_AS_L1_SLOTS && As->L2[l1i] != NULL && As->L2[l1i]->L3Va[l2i] != NULL) {
            if (As->L2[l1i]->L3Va[l2i][l3i] != 0ULL) {
                As->L2[l1i]->L3Va[l2i][l3i] = 0ULL;
                unmapped++;
            }
        }
    }
    if (As->MappedBytes >= (ULONGLONG)unmapped * PAGE_SIZE) {
        As->MappedBytes -= (ULONGLONG)unmapped * PAGE_SIZE;
    } else {
        As->MappedBytes = 0ULL;
    }
    if (FlushTlb && unmapped > 0) {
        Cb0TlbInvalidateAsid(As->Asid);
    } else {
        DmbSy();
    }
    return (unmapped > 0) ? TRUE : FALSE;
}

static VOID AsFreeTables(A740_AS *As)
{
    if (As == NULL) return;
    for (ULONG i = 0; i < A740_AS_L1_SLOTS; i++) {
        A740_L2_TABLE *t2 = As->L2[i];
        if (t2 == NULL) continue;
        for (ULONG j = 0; j < 512u; j++) {
            if (t2->L3Va[j] != NULL) {
                FreeContig36Cached((PVOID)t2->L3Va[j], PAGE_SIZE);
            }
        }
        if (t2->Va != NULL) {
            FreeContig36Cached((PVOID)t2->Va, PAGE_SIZE);
        }
        ExFreePoolWithTag(t2, A740_POOL_TAG);
        As->L2[i] = NULL;
    }
    if (As->L1Va != NULL) {
        FreeContig36Cached((PVOID)As->L1Va, PAGE_SIZE);
        As->L1Va = NULL;
        As->L1Pa = 0ULL;
    }
}

USHORT HwAsidAlloc(VOID)
{
    USHORT asid = 0u;
    KIRQL oldIrql;

    if (!g_HwAsidPoolInit) {
        return 0u;
    }
    KeAcquireSpinLock(&g_HwAsidLock, &oldIrql);
    asid = A740AsidAlloc(&g_HwAsidPool);
    if (asid == 0u) {
        for (ULONG w = 0u; w < A740_EXT_ASID_WORDS; w++) {
            if (g_HwExtAsidBitmap[w] != ~0ULL) {
                for (ULONG b = 0u; b < 64u; b++) {
                    ULONGLONG mask = 1ULL << b;
                    if ((g_HwExtAsidBitmap[w] & mask) == 0ULL) {
                        g_HwExtAsidBitmap[w] |= mask;
                        asid = (USHORT)(A740_EXT_ASID_BASE + w * 64u + b);
                        break;
                    }
                }
                break;
            }
        }
    }
    KeReleaseSpinLock(&g_HwAsidLock, oldIrql);
    return asid;
}

VOID HwAsidFree(USHORT Asid)
{
    KIRQL oldIrql;

    if (!g_HwAsidPoolInit || Asid < A740_ASID_MIN) {
        return;
    }
    KeAcquireSpinLock(&g_HwAsidLock, &oldIrql);
    if (Asid <= A740_ASID_MAX) {
        A740AsidFree(&g_HwAsidPool, Asid);
    } else if (Asid >= A740_EXT_ASID_BASE &&
               Asid < (A740_EXT_ASID_BASE + A740_EXT_ASID_WORDS * 64u)) {
        ULONG idx = (ULONG)(Asid - A740_EXT_ASID_BASE);
        g_HwExtAsidBitmap[idx >> 6] &= ~(1ULL << (idx & 63u));
    }
    KeReleaseSpinLock(&g_HwAsidLock, oldIrql);
}

ULONG HwNextCtxSeqno(VOID)
{
    return (ULONG)InterlockedIncrement(&g_HwNextCtxSeqno);
}

A740_AS *HwAsCreate(USHORT Asid, ULONG CtxSeqno)
{
    A740_AS *as = (A740_AS *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_AS), A740_POOL_TAG);
    if (as == NULL) return NULL;
    as->Refs = 1;
    as->Asid = (Asid != 0u) ? Asid : A740_ASID_KERNEL_CB0;
    as->OwnsAsid = FALSE;
    as->CtxSeqno = CtxSeqno;
    as->LastSubmitFence = 0u;
    as->ProcessTag = NULL;
    KeInitializeMutex(&as->Lock, 0);
    as->L1Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &as->L1Pa);
    if (as->L1Va == NULL) {
        ExFreePoolWithTag(as, A740_POOL_TAG);
        return NULL;
    }
    /* Always initialize VA allocator for the full 64 GiB split-TTBR0 window so early
     * processes created before HwStart() still see the same VA ceiling as MSM_PARAM_VA_SIZE.
     * AsVaAllocLocked() and MSM_INFO_SET_IOVA enforce HwUserVaEnd() dynamically. */
    AsVaInitLocked(as, A740_VA_USER_END_SPLIT);
    return as;
}

A740_AS *HwAsCreateDevice(PVOID ProcessTag)
{
    USHORT asid = HwAsidAlloc();
    if (asid == 0u) {
        return NULL;
    }
    ULONG seq = HwNextCtxSeqno();
    A740_AS *as = HwAsCreate(asid, seq);
    if (as == NULL) {
        HwAsidFree(asid);
        return NULL;
    }
    as->OwnsAsid = TRUE;
    as->ProcessTag = ProcessTag;
    return as;
}

VOID HwAsAddRef(A740_AS *As)
{
    if (As != NULL) {
        InterlockedIncrement(&As->Refs);
    }
}

VOID HwAsRelease(A740_AS *As)
{
    if (As == NULL) return;
    if (InterlockedDecrement(&As->Refs) == 0) {
        USHORT asid = As->Asid;
        BOOLEAN ownsAsid = As->OwnsAsid;
        ULONG lastFence = As->LastSubmitFence;
        if (g_HwReady && lastFence != 0u && KeGetCurrentIrql() == PASSIVE_LEVEL &&
            !HwIsFenceDonePublic(lastFence)) {
            (void)HwWaitFence(lastFence, 2000u);
        }
        /* Ensure SMMU TLB drops all entries tagged with this ASID before freeing page tables */
        Cb0TlbInvalidateAsid(asid);
        AsVaDestroyLocked(As);
        AsFreeTables(As);
        if (ownsAsid && asid != 0u) {
            HwAsidFree(asid);
        }
        ExFreePoolWithTag(As, A740_POOL_TAG);
    }
}

A740_AS *HwDefaultAs(VOID)
{
    return g_DefaultAs;
}

static volatile LONG g_AsidLastFence[A740_ASID_TABLE_SIZE] = {0};

ULONGLONG HwAsTtbr0Pa(const A740_AS *As)   { return (As != NULL) ? As->L1Pa : 0ULL; }
USHORT    HwAsId(const A740_AS *As)        { return (As != NULL) ? As->Asid : 0u; }
PVOID     HwAsProcessTag(const A740_AS *As){ return (As != NULL) ? As->ProcessTag : NULL; }
ULONG     HwAsLastFence(const A740_AS *As) { return (As != NULL) ? As->LastSubmitFence : 0u; }
ULONG     HwAsidLastFence(USHORT Asid)     { return (Asid < A740_ASID_TABLE_SIZE) ? (ULONG)InterlockedCompareExchange(&g_AsidLastFence[Asid], 0, 0) : 0u; }

/* Kernel TTBR1 global 3-level table mapper (L1 slot 0 only, covers SQE/RING/MEMPTRS/PWRUP/PREEMPT) */
static BOOLEAN KernTtbr1MapLocked(ULONGLONG Off, ULONGLONG ContigPa, SIZE_T Pages, ULONGLONG Attr)
{
    if (g_Cb0KernL1Va == NULL) return FALSE;
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Off + (ULONGLONG)p * PAGE_SIZE;
        ULONGLONG pa = ContigPa + (ULONGLONG)p * PAGE_SIZE;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);
        if (l1i != 0u || pa + PAGE_SIZE > (1ULL << 36)) return FALSE;
        if (g_Cb0KernL2 == NULL) {
            g_Cb0KernL2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (g_Cb0KernL2 == NULL) return FALSE;
            g_Cb0KernL2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &g_Cb0KernL2->Pa);
            if (g_Cb0KernL2->Va == NULL) {
                ExFreePoolWithTag(g_Cb0KernL2, A740_POOL_TAG);
                g_Cb0KernL2 = NULL;
                return FALSE;
            }
            DmbSy();
            g_Cb0KernL1Va[0] = g_Cb0KernL2->Pa | 3ULL;
        }
        if (g_Cb0KernL2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) return FALSE;
            DmbSy();
            g_Cb0KernL2->Va[l2i] = l3Pa | 3ULL;
            g_Cb0KernL2->L3Va[l2i] = l3;
            g_Cb0KernL2->L3Pa[l2i] = l3Pa;
        }
        g_Cb0KernL2->L3Va[l2i][l3i] = pa | Attr;
    }
    DmbSy();
    return TRUE;
}

static BOOLEAN KernTtbr1MapMdlLocked(ULONGLONG Off, PMDL Mdl, SIZE_T Pages, ULONGLONG Attr)
{
    PPFN_NUMBER pfns;
    if (g_Cb0KernL1Va == NULL || Mdl == NULL) return FALSE;
    pfns = MmGetMdlPfnArray(Mdl);
    for (SIZE_T p = 0; p < Pages; p++) {
        ULONGLONG cur = Off + (ULONGLONG)p * PAGE_SIZE;
        ULONGLONG pa = ((ULONGLONG)pfns[p]) << PAGE_SHIFT;
        ULONG l1i = (ULONG)((cur >> 30) & 0x1FFu);
        ULONG l2i = (ULONG)((cur >> 21) & 0x1FFu);
        ULONG l3i = (ULONG)((cur >> 12) & 0x1FFu);
        if (l1i != 0u || pa + PAGE_SIZE > (1ULL << 36)) return FALSE;
        if (g_Cb0KernL2 == NULL) {
            g_Cb0KernL2 = (A740_L2_TABLE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(A740_L2_TABLE), A740_POOL_TAG);
            if (g_Cb0KernL2 == NULL) return FALSE;
            g_Cb0KernL2->Va = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &g_Cb0KernL2->Pa);
            if (g_Cb0KernL2->Va == NULL) {
                ExFreePoolWithTag(g_Cb0KernL2, A740_POOL_TAG);
                g_Cb0KernL2 = NULL;
                return FALSE;
            }
            DmbSy();
            g_Cb0KernL1Va[0] = g_Cb0KernL2->Pa | 3ULL;
        }
        if (g_Cb0KernL2->L3Va[l2i] == NULL) {
            ULONGLONG l3Pa = 0;
            volatile ULONGLONG *l3 = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &l3Pa);
            if (l3 == NULL) return FALSE;
            DmbSy();
            g_Cb0KernL2->Va[l2i] = l3Pa | 3ULL;
            g_Cb0KernL2->L3Va[l2i] = l3;
            g_Cb0KernL2->L3Pa[l2i] = l3Pa;
        }
        g_Cb0KernL2->L3Va[l2i][l3i] = pa | Attr;
    }
    DmbSy();
    return TRUE;
}

static VOID KernTtbr1FreeLocked(VOID)
{
    if (g_Cb0KernL2 != NULL) {
        for (ULONG j = 0; j < 512u; j++) {
            if (g_Cb0KernL2->L3Va[j] != NULL) {
                FreeContig36Cached((PVOID)g_Cb0KernL2->L3Va[j], PAGE_SIZE);
            }
        }
        if (g_Cb0KernL2->Va != NULL) {
            FreeContig36Cached((PVOID)g_Cb0KernL2->Va, PAGE_SIZE);
        }
        ExFreePoolWithTag(g_Cb0KernL2, A740_POOL_TAG);
        g_Cb0KernL2 = NULL;
    }
    if (g_Cb0KernL1Va != NULL) {
        FreeContig36Cached((PVOID)g_Cb0KernL1Va, PAGE_SIZE);
        g_Cb0KernL1Va = NULL;
        g_Cb0KernL1Pa = 0ULL;
    }
}

/* GMU HFI + RSCC + PDC boot (SM8650 Adreno 750 gmu_gen70900.bin v4.2.20) */
typedef struct { ULONG Iova, Pages, Off; } GMU_EXT;
static const GMU_EXT kGmuExtents[8] = {
    { 0x00004000u, 20u,   0u }, /* 0x12ff0 -> 19p + 1 spare */
    { 0x00100000u, 28u,  20u }, /* 0x1ab78 -> 27p + 1 spare */
    { 0x00200000u, 20u,  48u }, /* 0x12c80 -> 19p + 1 spare */
    { 0x00300000u, 38u,  68u }, /* 0x24bf8 -> 37p + 1 spare */
    { 0x60000000u,  1u, 106u }, /* dummy0 1p */
    { 0x60001000u,  1u, 107u }, /* dummy1 1p */
    { 0x60002000u,  4u, 108u }, /* GMU log 4p */
    { 0x60006000u,  4u, 112u }, /* HFI queues 4p */
};

/* SM8650 TB710FU Adreno 750 OPP & BW tables (mainline sm8650.dtsi + 903 TURBO + gated 960/1000 TURBO_L1/L2) */
#define SM8650_MAX_ACTIVE_OPPS 14u
#define SM8650_NUM_BW_LEVELS   7u
static const ULONG g_Sm8650OppFreqKhz[SM8650_MAX_ACTIVE_OPPS] = {
    231000u, 310000u, 366000u, 422000u, 500000u, 578000u,
    629000u, 680000u, 720000u, 770000u, 834000u, 903000u,
    960000u, 1000000u
};
static const USHORT g_Sm8650OppVlvl[SM8650_MAX_ACTIVE_OPPS] = {
    52u,  /* LOW_SVS_D2 */
    56u,  /* LOW_SVS_D1 */
    60u,  /* LOW_SVS_D0 */
    64u,  /* LOW_SVS    */
    80u,  /* LOW_SVS_L1 */
    128u, /* SVS        */
    144u, /* SVS_L0     */
    192u, /* SVS_L1     */
    224u, /* SVS_L2     */
    256u, /* NOM        */
    320u, /* NOM_L1     */
    384u, /* TURBO    (stock TB710FU 903 MHz) */
    416u, /* TURBO_L1 (gated 960 MHz) */
    432u  /* TURBO_L2 (gated 1000 MHz / 1 GHz) */
};
/* Unique ascending opp-peak-kBps matching a6xx_gmu_build_bw_table() on SM8650 */
static const ULONG g_Sm8650BwKbps[SM8650_NUM_BW_LEVELS] = {
    0u, 2136718u, 6074218u, 8171875u, 10687500u, 12449218u, 14398437u
};
/* Active DDR BW index per active OPP (OPP1..3 hold >=8.2-10.7 GB/s for 3200x2000 144Hz composition; idle still drops to bw=1) */
static const ULONG g_Sm8650OppBwIdx[SM8650_MAX_ACTIVE_OPPS] = {
    2u, 3u, 3u, 4u, 4u, 4u, 4u, 5u, 5u, 5u, 6u, 6u, 6u, 6u
};

/* Optional HKLM\...\Services\Adreno750\Parameters\MaxGpuMhz (REG_DWORD, default 903 safe stock max; 500..1000 override) */
static ULONG HwQueryMaxGpuMhzParam(VOID)
{
    UNICODE_STRING keyPath, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 16];
    ULONG retLen = 0u;
    ULONG maxMhz = 903u;

    RtlInitUnicodeString(&keyPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno750\\Parameters");
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa)) && hKey != NULL) {
        RtlInitUnicodeString(&valName, L"MaxGpuMhz");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &retLen))) {
            PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
            if (info->Type == REG_DWORD && info->DataLength == sizeof(ULONG)) {
                ULONG v = *(const ULONG *)info->Data;
                if (v >= 500u && v <= 1000u) {
                    maxMhz = v;
                }
            }
        }
        ZwClose(hKey);
    }
    return maxMhz;
}

/* Optional runtime cap: HKLM\...\Services\Adreno750\Parameters\GpuCapMhz (REG_DWORD).
 * 0 disables the cap; 231..1000 is rounded down to the highest active OPP <= requested.
 * Invalid values leave the previous cap unchanged. Missing value clears the cap. */
static LONG HwQueryGpuCapMhzParam(VOID)
{
    UNICODE_STRING keyPath, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 16];
    ULONG retLen = 0u;
    LONG capMhz = InterlockedCompareExchange(&g_UserGpuCapMhz, 0, 0);

    RtlInitUnicodeString(&keyPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno750\\Parameters");
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa)) && hKey != NULL) {
        RtlInitUnicodeString(&valName, L"GpuCapMhz");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &retLen))) {
            PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
            if (info->Type == REG_DWORD && info->DataLength == sizeof(ULONG)) {
                ULONG v = *(const ULONG *)info->Data;
                if (v == 0u || (v >= 231u && v <= 1000u)) {
                    capMhz = (LONG)v;
                }
            }
        } else {
            capMhz = 0;
        }
        ZwClose(hKey);
    }
    return capMhz;
}

static BOOLEAN BuildArcVoteFromCmdDb(const CMD_DB_ARC *pri, const CMD_DB_ARC *sec,
                                     USHORT vlvl, PULONG outVote)
{
    ULONG pindex = 0u, sindex = 0u;
    BOOLEAN foundPri = FALSE;
    if (pri == NULL || sec == NULL || outVote == NULL || pri->NumVlvls == 0u || sec->NumVlvls == 0u) {
        return FALSE;
    }
    if (vlvl == 0u) {
        *outVote = 0u;
        return TRUE;
    }
    for (ULONG j = 0u; j < pri->NumVlvls; j++) {
        if (pri->Vlvls[j] >= vlvl) {
            pindex = j;
            foundPri = TRUE;
            break;
        }
    }
    if (!foundPri) {
        return FALSE;
    }
    for (ULONG j = 0u; j < sec->NumVlvls; j++) {
        if (sec->Vlvls[j] >= vlvl) {
            sindex = j;
            break;
        } else if (sec->Vlvls[j] != 0u) {
            sindex = j;
        }
    }
    *outVote = (((ULONG)pri->Vlvls[pindex] & 0xFFFFu) << 16) | ((sindex & 0xFFu) << 8) | (pindex & 0xFFu);
    return TRUE;
}

static BOOLEAN HfiSendWait(volatile ULONG * hfiVa, ULONG seq, ULONG msgId,
                           const ULONG *pay, ULONG words, PCSTR label)
{
    volatile ULONG *qh0 = hfiVa + 6u, *qh1 = hfiVa + 18u;
    volatile ULONG *d0 = hfiVa + 1024u, *d1 = hfiVa + 2048u;
    ULONG r0, w0, count = words + 1u, padded = (count + 3u) & ~3u, hdr;

    DmbSy();
    r0 = qh0[10]; w0 = qh0[11];
    if (r0 >= 1024u || w0 >= 1024u || ((r0 - w0 - 1u) & 1023u) < padded) return FALSE;
    hdr = (seq << 20) | (count << 8) | (msgId & 0xFFu);
    d0[w0] = hdr;
    for (ULONG i = 0; i < words; i++) d0[(w0 + 1u + i) & 1023u] = pay[i];
    for (ULONG i = count; i < padded; i++) d0[(w0 + i) & 1023u] = 0xFAFAFAFAu;
    DmbSy();
    qh0[11] = (w0 + padded) & 1023u;
    DmbSy();
    W32(g_Gmu, GMU_H2G_SET, 1u);

    for (ULONG poll = 0; poll < 5000u; poll++) {
        DmbSy();
        ULONG r1 = qh1[10], w1 = qh1[11];
        if (r1 >= 1024u || w1 >= 1024u) return FALSE;
        if (r1 == w1) {
            qh1[8] = 1u;
            DmbSy();
            /* GMU typically ACKs in 20-80 us; fast-poll first 2 ms to minimize g_HwLock hold time */
            StallUs((poll < 100u) ? 20u : 200u);
            continue;
        }
        ULONG rhdr = d1[r1], rcnt = (rhdr >> 8) & 0xFFu, rpad = (rcnt + 3u) & ~3u;
        ULONG pkt[19];
        if (rcnt < 3u || rcnt > 19u || rpad > ((w1 - r1) & 1023u)) return FALSE;
        for (ULONG i = 0; i < rcnt; i++) pkt[i] = d1[(r1 + i) & 1023u];
        DmbSy();
        qh1[10] = (r1 + rpad) & 1023u;
        DmbSy();
        if ((rhdr & 0xFFu) == 100u || ((rhdr >> 16) & 0xFu) != 1u) return FALSE;
        if ((pkt[1] >> 20) != seq) continue;
        if (pkt[2] != 0u) {
            LogPrint("hw: HFI %s err=0x%08x\n", label, pkt[2]);
            return FALSE;
        }
        return TRUE;
    }
    LogPrint("hw: HFI %s timeout\n", label);
    return FALSE;
}

static ULONG HwQuerySleepArcVlvlParam(VOID)
{
    UNICODE_STRING keyPath, valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 16];
    ULONG retLen = 0u;
    ULONG vlvl = 0x40u; /* LOW_SVS default; set 0x100 in registry to disable sleep CX/MX drop */

    RtlInitUnicodeString(&keyPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\Adreno750\\Parameters");
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa)) && hKey != NULL) {
        RtlInitUnicodeString(&valName, L"SleepArcVlvl");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &retLen))) {
            PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
            if (info->Type == REG_DWORD && info->DataLength == sizeof(ULONG)) {
                ULONG v = *(const ULONG *)info->Data;
                if (v <= 0x100u) vlvl = v;
            }
        }
        ZwClose(hKey);
    }
    return vlvl;
}

static VOID HwApplySleepArcVotesLocked(BOOLEAN EnterSleep)
{
    if (g_Rsc == NULL) return;
    if (EnterSleep) {
        if (g_ArcSleepActive) return;
        BOOLEAN okCx = TRUE, okMx = TRUE, okMxc = TRUE, okMmcx = TRUE;
        if (g_ArcCxAddr != 0u && g_ArcCxLowIdx < g_ArcCxNomIdx) {
            okCx = RpmhWriteTcs0(g_ArcCxAddr, g_ArcCxLowIdx);
        }
        if (g_ArcMxAddr != 0u && g_ArcMxLowIdx < g_ArcMxNomIdx) {
            okMx = RpmhWriteTcs0(g_ArcMxAddr, g_ArcMxLowIdx);
        }
        if (g_ArcMxcAddr != 0u && g_ArcMxcLowIdx < g_ArcMxcNomIdx) {
            okMxc = RpmhWriteTcs0(g_ArcMxcAddr, g_ArcMxcLowIdx);
        }
        if (g_ArcMmcxAddr != 0u && g_ArcMmcxLowIdx < g_ArcMmcxNomIdx) {
            okMmcx = RpmhWriteTcs0(g_ArcMmcxAddr, g_ArcMmcxLowIdx);
        }
        g_ArcSleepActive = TRUE;
        LogPrint("hw: RPMh sleep rails cx=%u(ok=%u) mx=%u(ok=%u) mxc=%u(ok=%u) mmcx=%u(ok=%u)\n",
                 g_ArcCxLowIdx, okCx ? 1u : 0u,
                 g_ArcMxLowIdx, okMx ? 1u : 0u,
                 g_ArcMxcLowIdx, okMxc ? 1u : 0u,
                 g_ArcMmcxLowIdx, okMmcx ? 1u : 0u);
    } else {
        if (!g_ArcSleepActive) return;
        if (g_ArcCxAddr != 0u && g_ArcCxLowIdx < g_ArcCxNomIdx) {
            (void)RpmhWriteTcs0(g_ArcCxAddr, g_ArcCxNomIdx);
        }
        if (g_ArcMxAddr != 0u && g_ArcMxLowIdx < g_ArcMxNomIdx) {
            (void)RpmhWriteTcs0(g_ArcMxAddr, g_ArcMxNomIdx);
        }
        if (g_ArcMxcAddr != 0u && g_ArcMxcLowIdx < g_ArcMxcNomIdx) {
            (void)RpmhWriteTcs0(g_ArcMxcAddr, g_ArcMxcNomIdx);
        }
        if (g_ArcMmcxAddr != 0u && g_ArcMmcxLowIdx < g_ArcMmcxNomIdx) {
            (void)RpmhWriteTcs0(g_ArcMmcxAddr, g_ArcMmcxNomIdx);
        }
        g_ArcSleepActive = FALSE;
    }
}

static BOOLEAN BootPowerAndGmuLocked(PUCHAR fwBuf)
{
    CMD_DB_ARC cx, mx, mxc, mmcx, gfx;
    ULONG fwLen = 0, br, cxGds, off = 0, fwVer;
    volatile ULONGLONG *ptL1, *ptL2Lo, *ptL2Hi, *ptL3L0, *ptL3L1, *ptL3H;
    volatile UCHAR * dataVa;
    volatile ULONG * hfiVa;
    ULONG hfiMsg[160];

    g_CmdDb  = MapIo(PA_CMD_DB, SZ_CMD_DB);
    g_Rsc    = MapIo(PA_APPS_RSC_DRV2, SZ_APPS_RSC_DRV2);
    g_Gcc    = MapIo(PA_GCC, SZ_GCC);
    g_Gpucc  = MapIo(PA_GPUCC, SZ_GPUCC);
    if (!g_CmdDb || !g_Gcc || !g_Gpucc) return FALSE;

    if ((R32(g_Gcc, GCC_GPU_BCR) & 1u) != 0) {
        LogPrint("hw: GCC_GPU_BCR asserted!\n");
        return FALSE;
    }

    g_ArcCxAddr = g_ArcMxAddr = g_ArcMxcAddr = g_ArcMmcxAddr = g_ArcGfxAddr = 0u;
    g_ArcSleepActive = FALSE;
    if (g_Rsc != NULL) {
        USHORT sleepVlvl = (USHORT)HwQuerySleepArcVlvlParam();
        if (CmdDbLookupArc("cx.lvl", &cx) && cx.Addr) {
            g_ArcCxAddr   = cx.Addr;
            g_ArcCxNomIdx = FindArcIdx(&cx, 0x100u);
            g_ArcCxLowIdx = (sleepVlvl == 0u) ? 0u : FindArcIdx(&cx, sleepVlvl);
            (void)RpmhWriteTcs0(cx.Addr, g_ArcCxNomIdx);
        }
        if (CmdDbLookupArc("mx.lvl", &mx) && mx.Addr) {
            g_ArcMxAddr   = mx.Addr;
            g_ArcMxNomIdx = FindArcIdx(&mx, 0x100u);
            g_ArcMxLowIdx = (sleepVlvl == 0u) ? 0u : FindArcIdx(&mx, sleepVlvl);
            (void)RpmhWriteTcs0(mx.Addr, g_ArcMxNomIdx);
        }
        if (CmdDbLookupArc("mxc.lvl", &mxc) && mxc.Addr) {
            g_ArcMxcAddr   = mxc.Addr;
            g_ArcMxcNomIdx = FindArcIdx(&mxc, 0x100u);
            g_ArcMxcLowIdx = (sleepVlvl == 0u) ? 0u : FindArcIdx(&mxc, sleepVlvl);
            (void)RpmhWriteTcs0(mxc.Addr, g_ArcMxcNomIdx);
        }
        if (CmdDbLookupArc("mmcx.lvl", &mmcx) && mmcx.Addr) {
            g_ArcMmcxAddr   = mmcx.Addr;
            g_ArcMmcxNomIdx = FindArcIdx(&mmcx, 0x100u);
            g_ArcMmcxLowIdx = (sleepVlvl == 0u) ? 0u : FindArcIdx(&mmcx, sleepVlvl);
        }
        if (CmdDbLookupArc("gfx.lvl", &gfx) && gfx.Addr) {
            g_ArcGfxAddr = gfx.Addr;
            (void)RpmhWriteTcs0(gfx.Addr, FindArcIdx(&gfx, 0x0C0u));
        }
        SleepMs(2u);
    }

    if (!EnableBranch(g_Gcc, GCC_GPU_CFG_AHB_CBCR, TRUE, FALSE)) return FALSE;
    if ((R32(g_Gcc, GCC_APCS_GPLL_ENA_VOTE) & 1u) == 0u) {
        W32(g_Gcc, GCC_APCS_GPLL_ENA_VOTE, R32(g_Gcc, GCC_APCS_GPLL_ENA_VOTE) | 1u);
    }
    if (!PollReg(g_Gcc, GCC_GPLL0_MODE, 0x80000000u, 0x80000000u, 500u)) return FALSE;
    br = R32(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE);
    if ((br & 0x00018000u) != 0x00018000u) {
        W32(g_Gcc, GCC_APCS_CLK_BR_ENA_VOTE, br | 0x00018000u);
        StallUs(10u);
    }

    cxGds = R32(g_Gpucc, GPUCC_CX_GDSCR);
    if (cxGds & 1u) {
        W32(g_Gpucc, GPUCC_CX_GDSCR, cxGds & ~1u);
        StallUs(2u);
    }
    if (!PollReg(g_Gpucc, GPUCC_CX_GDSC_HW_CTRL, 0x80000000u, 0x80000000u, 1500u) &&
        !PollReg(g_Gpucc, GPUCC_CX_GDSCR, 0x80000000u, 0x80000000u, 1500u)) {
        LogPrint("hw: GPUCC_CX_GDSC timeout\n");
        return FALSE;
    }

    (void)EnableBranch(g_Gpucc, GPUCC_HLOS1_VOTE_SMMU_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gcc, GCC_GPU_MEMNOC_GFX_CBCR, TRUE, FALSE);
    (void)EnableBranch(g_Gcc, GCC_GPU_SNOC_DVM_GFX_CBCR, FALSE, TRUE);
    (void)EnableBranch(g_Gcc, GCC_DDRSS_GPU_AXI_CBCR, FALSE, TRUE);

    (void)ProgramRcg(g_Gpucc, GPUCC_HUB_RCG_CMD, (5u << 8) | 5u | 0x00100000u);
    (void)EnableBranch(g_Gpucc, GPUCC_HUB_AON_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_HUB_CX_INT_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_CRC_AHB_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_AHB_CBCR, FALSE, TRUE);
    (void)ProgramRcg(g_Gpucc, GPUCC_FF_RCG_CMD, (5u << 8) | 5u | 0x00100000u);
    (void)EnableBranch(g_Gpucc, GPUCC_CX_FF_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_MEMNOC_GFX_CBCR, FALSE, FALSE);

    /* SM8650 gpucc-sm8650.c: PLL0 L=0x20 alpha=0x4AAA, PLL1 L=0x1B alpha=0x1555 (520MHz / 2 = 260MHz GMU) */
    (void)ConfigLucidPll(GPUCC_PLL0_BASE, 0x20u, 0x4AAAu, FALSE);
    if (ConfigLucidPll(GPUCC_PLL1_BASE, 0x1Bu, 0x1555u, TRUE)) {
        (void)ProgramRcg(g_Gpucc, GPUCC_GMU_RCG_CMD, (3u << 8) | 3u | 0x00100000u);
    }
    (void)EnableBranch(g_Gpucc, GPUCC_CXO_AON_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_DEMET_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_CXO_CBCR, FALSE, FALSE);
    (void)EnableBranch(g_Gpucc, GPUCC_CX_GMU_CBCR, FALSE, FALSE);

    if ((R32(g_Gpucc, GPUCC_GX_GDSCR) & 1u) == 0u) {
        W32(g_Gpucc, GPUCC_GX_GDSCR, R32(g_Gpucc, GPUCC_GX_GDSCR) | 1u);
        (void)PollReg(g_Gpucc, GPUCC_GX_CFG_GDSCR, 1u << 15, 1u << 15, 3000u);
    }
    SleepMs(2u);
    if (!CxAxiGateOpen()) {
        LogPrint("hw: CX AXI gate failed: bcr=%x cfg=%x cxBcr=%x cxGds=%x cxHw=%x ahb=%x hubAon=%x hubInt=%x cxFf=%x memnoc=%x cxo=%x gmu=%x pll1=%x\n",
                 R32(g_Gcc, GCC_GPU_BCR), R32(g_Gcc, GCC_GPU_CFG_AHB_CBCR),
                 R32(g_Gpucc, GPUCC_CX_BCR), R32(g_Gpucc, GPUCC_CX_GDSCR),
                 R32(g_Gpucc, GPUCC_CX_GDSC_HW_CTRL), R32(g_Gpucc, GPUCC_AHB_CBCR),
                 R32(g_Gpucc, GPUCC_HUB_AON_CBCR), R32(g_Gpucc, GPUCC_HUB_CX_INT_CBCR),
                 R32(g_Gpucc, GPUCC_CX_FF_CBCR), R32(g_Gpucc, GPUCC_MEMNOC_GFX_CBCR),
                 R32(g_Gpucc, GPUCC_CXO_CBCR), R32(g_Gpucc, GPUCC_CX_GMU_CBCR),
                 R32(g_Gpucc, GPUCC_PLL1_BASE + PLL_OFF_MODE));
        return FALSE;
    }

    g_Gmu    = MapIo(PA_GMU_CORE, SZ_GMU_CORE);
    g_CxMisc = MapIo(PA_CX_MISC, SZ_CX_MISC);
    g_Rscc   = MapIo(PA_RSCC, SZ_RSCC);
    g_Pdc    = MapIo(PA_GMU_PDC, SZ_GMU_PDC);
    g_Smmu   = MapIo(PA_KGSL_SMMU, SZ_KGSL_SMMU);
    g_Tsens2 = MapIo(PA_TSENS2, SZ_TSENS2);
    if (!g_Gmu || !g_CxMisc || !g_Rscc || !g_Pdc || !g_Smmu || !g_Tsens2) return FALSE;

    /* Mainline a6xx_gmu.c:1236 a6xx_gmu_secure_init() (REQUIRED on Adreno 750 / SM8650):
     * qcom_scm_gpu_init_regs(QCOM_SCM_GPU_ALWAYS_EN_REQ | QCOM_SCM_GPU_TSENSE_EN_REQ = 9) */
    {
        ULONGLONG sr0 = ~0ULL, sr1 = 0ULL;
        (void)ScmCall64(0x42002801ULL, 1ULL, 9ULL, 0ULL, 0ULL, 0ULL, &sr0, &sr1);
        ULONG fuseVal = R32(g_CxMisc, CX_MISC_SW_FUSE_VALUE);
        g_HasRayTracing = ((fuseVal & CX_MISC_SW_FUSE_RT_BIT) != 0u) ? TRUE : FALSE;
        LogPrint("hw: A750 qcom_scm_gpu_init_regs(9) r0=%llx r1=%llx sw_fuse=0x%08x rt=%u\n",
                 sr0, sr1, fuseVal, g_HasRayTracing ? 1u : 0u);
        if (sr0 != 0ULL) {
            LogPrint("hw: A750 qcom_scm_gpu_init_regs failed!\n");
            return FALSE;
        }
    }

    if (R32(g_Gmu, GMU_CM3_SYSRESET) != 1u || (R32(g_Smmu, CB2_OFF) & 1u) != 0) {
        LogPrint("hw: GMU or CB2 not clean at start (rst=%x cb2=%x)\n",
                 R32(g_Gmu, GMU_CM3_SYSRESET), R32(g_Smmu, CB2_OFF));
        return FALSE;
    }

    if (!ReadFwPair(L"\\??\\C:\\Windows\\System32\\drivers\\adreno750\\gmu_gen70900.bin",
                    L"\\??\\C:\\Users\\Public\\gmu_gen70900.bin",
                    fwBuf, 131072u, &fwLen)) {
        LogPrint("hw: missing gmu_gen70900.bin\n");
        return FALSE;
    }

    g_GmuPoolVa = AllocContig36(GMU_POOL_PAGES * PAGE_SIZE, &g_GmuPoolPa);
    if (g_GmuPoolVa == NULL) return FALSE;

    ptL1   = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x0000u);
    ptL2Lo = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x1000u);
    ptL2Hi = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x2000u);
    ptL3L0 = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x3000u);
    ptL3L1 = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x4000u);
    ptL3H  = (volatile ULONGLONG *)((PUCHAR)g_GmuPoolVa + 0x5000u);

    ptL1[0] = (g_GmuPoolPa + 0x1000ULL) | 3ULL;
    ptL1[1] = (g_GmuPoolPa + 0x2000ULL) | 3ULL;
    ptL2Lo[0] = (g_GmuPoolPa + 0x3000ULL) | 3ULL;
    ptL2Lo[1] = (g_GmuPoolPa + 0x4000ULL) | 3ULL;
    ptL2Hi[256] = (g_GmuPoolPa + 0x5000ULL) | 3ULL;

    for (ULONG e = 0; e < 8u; e++) {
        for (ULONG p = 0; p < kGmuExtents[e].Pages; p++) {
            ULONGLONG va = (ULONGLONG)kGmuExtents[e].Iova + (ULONGLONG)p * PAGE_SIZE;
            ULONGLONG pa = g_GmuPoolPa + (6ULL + kGmuExtents[e].Off + p) * PAGE_SIZE;
            volatile ULONGLONG * l3 = ((va >> 21) == 0ULL) ? ptL3L0 :
                                     ((va >> 21) == 1ULL) ? ptL3L1 : ptL3H;
            l3[(va >> 12) & 0x1FFu] = pa | 0x0000000000000E03ULL;
        }
    }
    DmbSy();

    dataVa = (volatile UCHAR *)g_GmuPoolVa + 0x6000u;
    hfiVa = (volatile ULONG *)(dataVa + 112u * PAGE_SIZE);

    while (off + 16u <= fwLen) {
        ULONG addr = Le32(fwBuf + off), blen = Le32(fwBuf + off + 4u);
        off += 16u;
        if (blen > fwLen - off || (addr & 3u) || (blen & 3u)) return FALSE;
        if (blen > 0u) {
            if (addr + blen <= 0x00004000u) {
                for (ULONG w = 0; w < blen; w += 4u) W32(g_Gmu, GMU_ITCM_OFF + addr + w, Le32(fwBuf + off + w));
            } else if (addr >= 0x10004000u && (addr - 0x10004000u) + blen <= 0x00004000u) {
                ULONG db = addr - 0x10004000u;
                for (ULONG w = 0; w < blen; w += 4u) W32(g_Gmu, GMU_DTCM_OFF + db + w, Le32(fwBuf + off + w));
            } else if (addr >= 0x00004000u && addr + blen <= 0x00018000u) {
                volatile ULONG * dst = (volatile ULONG *)(dataVa + (addr - 0x00004000u));
                for (ULONG w = 0; w < blen; w += 4u) dst[w >> 2] = Le32(fwBuf + off + w);
            } else {
                LogPrint("hw: GMU fw block out of range addr=0x%08x len=0x%x\n", addr, blen);
                return FALSE;
            }
        }
        off += blen;
    }
    DmbSy();

    hfiVa[1] = 168u; hfiVa[2] = 6u; hfiVa[3] = 12u; hfiVa[4] = 3u; hfiVa[5] = 3u;
    for (ULONG q = 0; q < 3u; q++) {
        volatile ULONG * qh = hfiVa + 6u + 12u * q;
        qh[0] = 1u; qh[1] = 0x60006000u + (q + 1u) * PAGE_SIZE;
        qh[2] = 0xA00u | q; qh[3] = 1024u; qh[6] = 1u; qh[7] = 1u; qh[8] = 1u;
    }
    DmbSy();

    /* Program KGSL-SMMU CB2 for GMU (SID 5, ASID 2) */
    W32(g_Smmu, 0x0C08u, (R32(g_Smmu, 0x0C08u) & ~0x30000u) | 0x20000u);
    {
        ULONG nsacr = R32(g_Smmu, 0x0010u);
        if (nsacr & (1u << 26)) W32(g_Smmu, 0x0010u, nsacr & ~(1u << 26));
    }
    W32(g_Smmu, 0x0070u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, 0x0074u, 1000u)) return FALSE;
    W32(g_Smmu, 0x0000u, (R32(g_Smmu, 0x0000u) & ~0x00C0FC37u) | 0x00C00406u);

    W32(g_Smmu, CB2_OFF + 0x000u, 0u);
    W32(g_Smmu, CB2_OFF + 0x004u, 0x0000032Bu);
    W32(g_Smmu, CB2_OFF + 0x610u, 2u);
    W32(g_Smmu, CB2_OFF + 0x7F0u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, CB2_OFF + 0x7F4u, 1000u)) return FALSE;
    W32(g_Smmu, 0x1808u, 1u);
    W32(g_Smmu, 0x1008u, 0x0001F300u);
    W32(g_Smmu, CB2_OFF + 0x010u, 0x00038071u);
    W32(g_Smmu, CB2_OFF + 0x030u, 0x00803519u);
    W64(g_Smmu, CB2_OFF + 0x020u, g_GmuPoolPa | (2ULL << 48));
    W64(g_Smmu, CB2_OFF + 0x028u, (2ULL << 48));
    W32(g_Smmu, CB2_OFF + 0x038u, 0xF404FF44u);
    W32(g_Smmu, CB2_OFF + 0x03Cu, 0x0000EFE4u);
    W32(g_Smmu, CB2_OFF + 0x058u, R32(g_Smmu, CB2_OFF + 0x058u) & 0xC00001FEu);
    W32(g_Smmu, CB2_OFF + 0x610u, 2u);
    W32(g_Smmu, CB2_OFF + 0x7F0u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, CB2_OFF + 0x7F4u, 1000u)) return FALSE;
    W32(g_Smmu, CB2_OFF + 0x000u, 0x00C00067u);
    W32(g_Smmu, 0x0808u, 0x80000005u);
    W32(g_Smmu, 0x0C08u, 0x00000302u);
    g_Cb2Active = TRUE;

    /* PDC + RSCC SM8650 A7xx GEN3 ucode (mainline a6xx_gmu_rpmh_init() BEFORE CM3 boot!) */
    W32(g_Rscc, RSCC_RSC_STATUS0_DRV0, 1u << 24);
    {
        static const ULONG kRscPairs[][2] = {
            { 0x002Cu, 1u }, { 0x0038u, 0u }, { 0x0034u, 0u }, { 0x0040u, 0u },
            { 0x003Cu, 0u }, { 0x0048u, 0x80000021u }, { 0x0044u, 0u }, { 0x0400u, 0u },
            { 0x0020u, 0x4520u }, { 0x0024u, 0x4510u }, { 0x0028u, 0x4514u },
        };
        static const ULONG kRscSeq[5] = {
            0xEAAAE5A0u, 0xE1A1EBABu, 0xA2E0A581u, 0xECAC82E2u, 0x0020EDADu
        };
        for (ULONG i = 0; i < RTL_NUMBER_OF(kRscPairs); i++) W32(g_Rscc, kRscPairs[i][0], kRscPairs[i][1]);
        for (ULONG i = 0; i < 5u; i++) W32(g_Rscc, RSCC_SEQ_MEM_0_DRV0 + i * 4u, kRscSeq[i]);
    }
    W32(g_Pdc, PDC_GPU_SEQ_START_ADDR, 0u);
    W32(g_Pdc, PDC_GPU_ENABLE_PDC, 0x80000001u);
    DmbSy();

    W32(g_Gmu, GMU_G2H_INTR_MASK, 0xFFFFFFFFu);
    W32(g_Gmu, GMU_AO_HOST_INTR_MASK, 0x7Fu);
    W32(g_Gmu, GMU_G2H_INTR_CLEAR, 0xFFFFFFFFu);
    W32(g_Gmu, GMU_AO_HOST_INTR_CLR, 0xFFFFFFFFu);
    W32(g_Gmu, GMU_RPMH_CTRL, 1u);
    W32(g_Gmu, GMU_RPMH_HYST_CTRL, 1u);
    /* Mainline a6xx_gmu.c:950-952: Vote veto for FAL10 */
    GmuDwW32(0x1F8F1u, 1u);
    GmuDwW32(0x1F8F0u, 1u);
    W32(g_CxMisc, CX_MISC_TCM_RET_CNTL, 1u);
    W32(g_Gmu, GMU_AO_AHB_FENCE_RANGE_0, 0x80C808A0u);
    W32(g_Gmu, GMU_CM3_CFG, 0x4052u);
    W32(g_Gmu, GMU_GENERAL_9, 0u);
    W32(g_Gmu, GMU_GENERAL_10, 0x07090100u); /* Adreno 750 (C520v2 / SM8650) gmu_chipid */
    W32(g_Gmu, GMU_GENERAL_8, 0x60002003u);

    /* Mainline a6xx_gmu.c:1041: CX GBIF QSB_SIDE0..3 before GMU wake up */
    g_Kgsl = MapIo(PA_KGSL, SZ_KGSL);
    if (g_Kgsl == NULL) return FALSE;
    KgslW32(0x3C03u, 0x00071620u);
    KgslW32(0x3C04u, 0x00071620u);
    KgslW32(0x3C05u, 0x00071620u);
    KgslW32(0x3C06u, 0x00071620u);

    W32(g_Gmu, GMU_SYS_BUS_CONFIG, 1u);
    W32(g_Gmu, GMU_ICACHE_CONFIG, 1u);
    W32(g_Gmu, GMU_DCACHE_CONFIG, 1u);

    fwVer = R32(g_Gmu, GMU_DTCM_VERSION_OFF);
    W32(g_Gmu, GMU_CM3_FW_INIT_RESULT, 0u);
    W32(g_Gmu, GMU_CM3_BOOT_CONFIG, 2u);
    W32(g_Gmu, GMU_HFI_QTBL_ADDR, 0x60006000u);
    W32(g_Gmu, GMU_HFI_QTBL_INFO, 1u);
    W32(g_Gmu, GMU_CM3_SYSRESET, 1u);
    W32(g_Gmu, GMU_GENERAL_9, 0u);
    W32(g_Gmu, GMU_CM3_SYSRESET, 0u);

    {
        ULONG rmask = (fwVer <= 0x20010004u) ? 0xFFFFFFFFu : 0x1FFu;
        ULONG rwant = (fwVer <= 0x20010004u) ? 0xBABEFACEu : 0x100u;
        BOOLEAN ok = FALSE;
        for (ULONG ms = 0; ms < 500u; ms++) {
            if ((R32(g_Gmu, GMU_CM3_FW_INIT_RESULT) & rmask) == rwant) { ok = TRUE; break; }
            SleepMs(1u);
        }
        if (!ok) {
            LogPrint("hw: CM3 init timeout fwVer=0x%08x res=0x%08x busy=0x%08x g2h=0x%08x ao=0x%08x cb2_fsr=0x%08x cb2_far=0x%016llx gfsr=0x%08x\n",
                     fwVer, R32(g_Gmu, GMU_CM3_FW_INIT_RESULT), R32(g_Gmu, GMU_CM3_FW_BUSY),
                     R32(g_Gmu, GMU_G2H_INTR_INFO), R32(g_Gmu, GMU_AO_HOST_INTR_STATUS),
                     R32(g_Smmu, CB2_OFF + 0x58u), R64(g_Smmu, CB2_OFF + 0x60u),
                     R32(g_Smmu, 0x0048u));
            return FALSE;
        }
    }

    W32(g_Gmu, GMU_HFI_INIT, 1u);
    if (!PollReg(g_Gmu, GMU_HFI_CTRL_STATUS, 1u, 1u, 200000u)) {
        LogPrint("hw: HFI_INIT timeout\n");
        return FALSE;
    }

    /* HFI startup sequence (exact mainline a6xx_gmu.c + a6xx_hfi.c for SM8650 Adreno 750):
     * Dynamically builds GX/CX ARC votes and SH0/MC0/ACV/CN0 BCM tables from live cmd-db! */
    {
        CMD_DB_ARC gmxc;
        const CMD_DB_ARC *gxSec = &mx;
        CMD_DB_BCM bcmSh0, bcmMc0, bcmAcv, bcmCn0;
        ULONG sh0Addr = 327684u, mc0Addr = 327680u, acvAddr = 327784u, cn0Addr = 327736u;
        ULONG sh0Unit = 1050000u, mc0Unit = 1050000u;
        USHORT sh0Width = 16u, mc0Width = 4u;
        UCHAR sh0Vcd = 0u, mc0Vcd = 1u, acvVcd = 2u;
        ULONG ddrWaitMask = 0u;
        ULONG gxVotes[SM8650_MAX_ACTIVE_OPPS + 1u];
        ULONG gxFreqKhz[SM8650_MAX_ACTIVE_OPPS + 1u];
        ULONG cxVotes[3] = { 0u, 0u, 0u };
        static const ULONG kMk[3] = { 0u, 260000u, 625000u };
        static const USHORT kMvLvl[3] = { 0u, 64u, 128u }; /* OFF, LOW_SVS, SVS */
        ULONG numGpuLevels = 1u;

        if (CmdDbLookupArc("gmxc.lvl", &gmxc) && gmxc.NumVlvls > 0u) {
            gxSec = &gmxc;
        }
        /* Log complete live cmd-db voltage corner tables for gfx.lvl & sec (gmxc/mx) */
        {
            CHAR cBuf[256];
            SIZE_T pos = 0;
            cBuf[0] = '\0';
            for (ULONG j = 0u; j < gfx.NumVlvls && pos + 8u < sizeof(cBuf); j++) {
                if (!NT_SUCCESS(RtlStringCbPrintfA(cBuf + pos, sizeof(cBuf) - pos,
                                                   j ? ",%u" : "%u", (ULONG)gfx.Vlvls[j]))) {
                    break;
                }
                (void)RtlStringCbLengthA(cBuf, sizeof(cBuf), &pos);
            }
            LogPrint("hw: cmd-db gfx.lvl(%u): [%s]\n", gfx.NumVlvls, cBuf);
            pos = 0;
            cBuf[0] = '\0';
            for (ULONG j = 0u; j < gxSec->NumVlvls && pos + 8u < sizeof(cBuf); j++) {
                if (!NT_SUCCESS(RtlStringCbPrintfA(cBuf + pos, sizeof(cBuf) - pos,
                                                   j ? ",%u" : "%u", (ULONG)gxSec->Vlvls[j]))) {
                    break;
                }
                (void)RtlStringCbLengthA(cBuf, sizeof(cBuf), &pos);
            }
            LogPrint("hw: cmd-db %s.lvl(%u): [%s]\n",
                     (gxSec == &gmxc) ? "gmxc" : "mx", gxSec->NumVlvls, cBuf);
        }
        ULONG maxRegMhz = HwQueryMaxGpuMhzParam();
        gxVotes[0] = 0u;
        gxFreqKhz[0] = 0u;
        for (ULONG i = 0u; i < SM8650_MAX_ACTIVE_OPPS; i++) {
            ULONG v = 0u;
            if (i > 0u && g_Sm8650OppFreqKhz[i] > maxRegMhz * 1000u) {
                break;
            }
            if (!BuildArcVoteFromCmdDb(&gfx, gxSec, g_Sm8650OppVlvl[i], &v)) {
                /* Optional >834 MHz corners (903/960/1000 MHz): stop gracefully if absent */
                if (i >= 11u) break;
                LogPrint("hw: cmd-db missing gfx.lvl corner %u for %u kHz\n",
                         (ULONG)g_Sm8650OppVlvl[i], g_Sm8650OppFreqKhz[i]);
                return FALSE;
            }
            gxVotes[numGpuLevels] = v;
            gxFreqKhz[numGpuLevels] = g_Sm8650OppFreqKhz[i];
            numGpuLevels++;
        }
        g_Sm8650ActiveOppCount = numGpuLevels - 1u;
        g_Sm8650MaxFreqHz = (ULONGLONG)gxFreqKhz[numGpuLevels - 1u] * 1000ULL;

        for (ULONG i = 0u; i < 3u; i++) {
            if (!BuildArcVoteFromCmdDb(&cx, &mx, kMvLvl[i], &cxVotes[i])) {
                LogPrint("hw: cmd-db missing cx.lvl corner %u\n", (ULONG)kMvLvl[i]);
                return FALSE;
            }
        }

        if (CmdDbLookupBcm("SH0", &bcmSh0) && bcmSh0.Addr != 0u &&
            bcmSh0.Unit >= 1000u && bcmSh0.Width >= 1u && bcmSh0.Width <= 64u) {
            sh0Addr = bcmSh0.Addr; sh0Unit = bcmSh0.Unit; sh0Width = bcmSh0.Width; sh0Vcd = bcmSh0.Vcd;
        }
        if (CmdDbLookupBcm("MC0", &bcmMc0) && bcmMc0.Addr != 0u &&
            bcmMc0.Unit >= 1000u && bcmMc0.Width >= 1u && bcmMc0.Width <= 64u) {
            mc0Addr = bcmMc0.Addr; mc0Unit = bcmMc0.Unit; mc0Width = bcmMc0.Width; mc0Vcd = bcmMc0.Vcd;
        }
        if (CmdDbLookupBcm("ACV", &bcmAcv) && bcmAcv.Addr != 0u) {
            acvAddr = bcmAcv.Addr; acvVcd = bcmAcv.Vcd;
        }
        if (CmdDbLookupBcm("CN0", &bcmCn0) && bcmCn0.Addr != 0u) {
            cn0Addr = bcmCn0.Addr;
        }
        if (sh0Vcd != mc0Vcd) ddrWaitMask |= (1u << 0);
        if (mc0Vcd != acvVcd) ddrWaitMask |= (1u << 1);
        ddrWaitMask |= (1u << 2);

        ULONG hfiSeq = 1u;
        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = numGpuLevels; hfiMsg[1] = 3u;
        for (ULONG i = 0u; i < numGpuLevels; i++) {
            hfiMsg[2u + 3u * i] = gxVotes[i];
            hfiMsg[3u + 3u * i] = 0xFFFFFFFFu;
            hfiMsg[4u + 3u * i] = gxFreqKhz[i];
        }
        for (ULONG i = 0u; i < 3u; i++) {
            hfiMsg[50u + 2u * i] = cxVotes[i];
            hfiMsg[51u + 2u * i] = kMk[i];
        }
        if (!HfiSendWait(hfiVa, hfiSeq++, 4u, hfiMsg, 58u, "PERF_TBL")) {
            /* Auto-fallback to stock 903 MHz (13 levels) if GMU firmware rejects >903 MHz PERF_TBL */
            if (numGpuLevels > 13u) {
                LogPrint("hw: GMU rejected >903MHz PERF_TBL (lvls=%u), auto-fallback to 903MHz\n", numGpuLevels);
                numGpuLevels = 13u;
                g_Sm8650ActiveOppCount = 12u;
                g_Sm8650MaxFreqHz = (ULONGLONG)gxFreqKhz[12] * 1000ULL;
                RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
                hfiMsg[0] = numGpuLevels; hfiMsg[1] = 3u;
                for (ULONG i = 0u; i < numGpuLevels; i++) {
                    hfiMsg[2u + 3u * i] = gxVotes[i];
                    hfiMsg[3u + 3u * i] = 0xFFFFFFFFu;
                    hfiMsg[4u + 3u * i] = gxFreqKhz[i];
                }
                for (ULONG i = 0u; i < 3u; i++) {
                    hfiMsg[50u + 2u * i] = cxVotes[i];
                    hfiMsg[51u + 2u * i] = kMk[i];
                }
                if (!HfiSendWait(hfiVa, hfiSeq++, 4u, hfiMsg, 58u, "PERF_TBL_903")) return FALSE;
            } else {
                return FALSE;
            }
        }

        RtlZeroMemory(hfiMsg, sizeof(hfiMsg));
        hfiMsg[0] = SM8650_NUM_BW_LEVELS; hfiMsg[1] = 1u; hfiMsg[2] = 3u; hfiMsg[3] = 1u; hfiMsg[4] = ddrWaitMask;
        hfiMsg[5] = cn0Addr; hfiMsg[11] = 0x40000000u; hfiMsg[17] = 0x60000001u;
        hfiMsg[23] = sh0Addr; hfiMsg[24] = mc0Addr; hfiMsg[25] = acvAddr;
        for (ULONG i = 0u; i < SM8650_NUM_BW_LEVELS; i++) {
            uint32_t ddrCmds[3];
            A740BuildDdrBwEntry(g_Sm8650BwKbps[i],
                                sh0Unit, sh0Width, sh0Vcd,
                                mc0Unit, mc0Width, mc0Vcd,
                                acvVcd, ddrCmds);
            hfiMsg[31u + 8u * i + 0u] = ddrCmds[0];
            hfiMsg[31u + 8u * i + 1u] = ddrCmds[1];
            hfiMsg[31u + 8u * i + 2u] = ddrCmds[2];
        }
        if (!HfiSendWait(hfiVa, hfiSeq++, 3u, hfiMsg, 159u, "BW_TBL")) return FALSE;

        /* Skip HFI ACD without AOSS QMP notification (matches mainline disable_acd=1 safe mode) */
        hfiMsg[0] = 0u;
        if (!HfiSendWait(hfiVa, hfiSeq++, 14u, hfiMsg, 1u, "CORE_START")) return FALSE;
        if (!HfiSendWait(hfiVa, hfiSeq++, 10u, hfiMsg, 0u, "START")) return FALSE;
        ULONG bootPerfLvl = 1u;
        {
            ULONG maxBwKbps  = g_Sm8650BwKbps[SM8650_NUM_BW_LEVELS - 1u];
            ULONG initBwVote = A750EncodeBwVote(1u, g_Sm8650BwKbps[1], maxBwKbps);
            ULONG topPerfIdx = numGpuLevels - 1u;
            ULONG stockPerf  = (topPerfIdx > 12u) ? 12u : topPerfIdx;
            ULONG topBwIdx   = SM8650_NUM_BW_LEVELS - 1u;
            ULONG topBwVote  = A750EncodeBwVote(topBwIdx, g_Sm8650BwKbps[topBwIdx], maxBwKbps);

            hfiMsg[0] = 1u; hfiMsg[1] = 1u; hfiMsg[2] = initBwVote;
            if (!HfiSendWait(hfiVa, hfiSeq++, 30u, hfiMsg, 3u, "DCVS_VOTE")) return FALSE;
            hfiMsg[0] = 1u; hfiMsg[1] = stockPerf; hfiMsg[2] = topBwVote;
            if (HfiSendWait(hfiVa, hfiSeq++, 30u, hfiMsg, 3u, "DCVS_VOTE_TURBO")) {
                bootPerfLvl = stockPerf;
            } else {
                LogPrint("hw: DCVS_VOTE_TURBO(%u,0x%x) failed, keeping initial vote\n", stockPerf, topBwVote);
            }
            /* Probe >903 MHz (1000 MHz) once cleanly, then settle back to stock 903 MHz until heavy GPU load */
            if (topPerfIdx > 12u) {
                hfiMsg[0] = 1u; hfiMsg[1] = topPerfIdx; hfiMsg[2] = topBwVote;
                if (HfiSendWait(hfiVa, hfiSeq++, 30u, hfiMsg, 3u, "DCVS_PROBE_1GHZ")) {
                    LogPrint("hw: GMU %uMHz probe OK (lvl=%u corner=%u, gated >=%u%% & <%dC)\n",
                             gxFreqKhz[topPerfIdx] / 1000u, topPerfIdx,
                             (ULONG)g_Sm8650OppVlvl[topPerfIdx - 1u],
                             A740_GPU_TURBO_MIN_BUSY_PCT, A740_GPU_TURBO_MAX_TEMP_MC / 1000);
                    hfiMsg[0] = 1u; hfiMsg[1] = stockPerf; hfiMsg[2] = topBwVote;
                    if (HfiSendWait(hfiVa, hfiSeq++, 30u, hfiMsg, 3u, "DCVS_SETTLE_903")) {
                        bootPerfLvl = stockPerf;
                    }
                } else {
                    LogPrint("hw: GMU rejected %uMHz vote, auto-capped at 903MHz\n", gxFreqKhz[topPerfIdx] / 1000u);
                    g_Sm8650ActiveOppCount = 12u;
                    g_Sm8650MaxFreqHz = (ULONGLONG)gxFreqKhz[12] * 1000ULL;
                }
            }
        }
        /* GMU now owns VDD_GFX via GPU RSCC; release APPS DRV2 boot floor (0xC0) so 231MHz/F2 can reach LOW_SVS_D2 */
        if (g_Rsc != NULL && g_ArcGfxAddr != 0u) {
            BOOLEAN relOk = RpmhWriteTcs0(g_ArcGfxAddr, 0u);
            LogPrint("hw: released APPS DRV2 gfx.lvl boot vote -> 0 (ok=%u)\n", relOk ? 1u : 0u);
        }
        g_IfpcEnabled = FALSE;
        g_HfiVa = hfiVa;
        g_HfiSeq = hfiSeq + 2u;
        InterlockedExchange(&g_CurrentFState, 0);
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)((ULONGLONG)gxFreqKhz[bootPerfLvl] * 1000ULL));
        LogPrint("hw: A750 GMU READY lvls=%u max=%lluMHz (regCap=%uMHz) fwVer=0x%08x sec=%s cn0=0x%x bcm(SH0=0x%x:%u/%u/%u MC0=0x%x:%u/%u/%u ACV=0x%x:%u)\n",
                 numGpuLevels, g_Sm8650MaxFreqHz / 1000000ULL, maxRegMhz, fwVer,
                 (gxSec == &gmxc) ? "gmxc" : "mx", cn0Addr,
                 sh0Addr, sh0Unit, (ULONG)sh0Width, (ULONG)sh0Vcd,
                 mc0Addr, mc0Unit, (ULONG)mc0Width, (ULONG)mc0Vcd,
                 acvAddr, (ULONG)acvVcd);
    }

    W32(g_Gmu, GMU_H2G_SET, 1u << 30);
    g_OobHeld = TRUE;
    if (!PollReg(g_Gmu, GMU_G2H_INTR_INFO, 1u << 31, 1u << 31, 20000u)) {
        LogPrint("hw: OOB_REQUEST timeout\n");
        return FALSE;
    }
    W32(g_Gmu, GMU_G2H_INTR_CLEAR, 1u << 31);
    if (!GxAxiGateOpen()) {
        LogPrint("hw: GX AXI gate failed to open after OOB\n");
        return FALSE;
    }
    if (g_Kgsl == NULL) g_Kgsl = MapIo(PA_KGSL, SZ_KGSL);
    return g_Kgsl != NULL;
}

/* A750 HwInit register tables (SM8650 Adreno 750 C520v2, mainline a6xx_catalog.c) */
static const ULONG kA740Gbif[5][2] = {
    {0x3C03u, 0x00071620u}, {0x3C04u, 0x00071620u},
    {0x3C05u, 0x00071620u}, {0x3C06u, 0x00071620u}, {0x0011u, 0x02120212u},
};
static const ULONG kA740AoHwcg[3][2] = {
    {0x23B09u, 0x00020202u}, {0x23B0Au, 0x00010111u}, {0x23B0Bu, 0x00005555u},
};
static const ULONG kA740Protect[45][2] = {
    {0x0850u,0x13FC0000u},{0x0851u,0x0160050Bu},{0x0852u,0x8000050Eu},
    {0x0853u,0x80000510u},{0x0854u,0x80000534u},{0x0855u,0x027405FBu},
    {0x0856u,0x87A40699u},{0x0857u,0x802008A0u},{0x0858u,0x809008ABu},
    {0x0859u,0x05C008D0u},{0x085Au,0x81340900u},{0x085Bu,0x82C8098Du},
    {0x085Cu,0x86F80A41u},{0x085Du,0x80040DF0u},{0x085Eu,0x80000E01u},
    {0x085Fu,0x80200E07u},{0x0860u,0x830C3C00u},{0x0861u,0x7FFC3CC4u},
    {0x0862u,0x873C8630u},{0x0863u,0x80008E00u},{0x0864u,0x80008E08u},
    {0x0865u,0x807C8E50u},{0x0866u,0x8A008E80u},{0x0867u,0x876C9624u},
    {0x0868u,0x80009E40u},{0x0869u,0x80349E64u},{0x086Au,0x861C9E78u},
    {0x086Bu,0x873CA630u},{0x086Cu,0x8000AE02u},{0x086Du,0x803CAE50u},
    {0x086Eu,0x800CAE66u},{0x086Fu,0x800CAE6Fu},{0x0870u,0x800CB604u},
    {0x0871u,0xBFFCEC00u},{0x0872u,0x7FFCFC00u},{0x0873u,0x814D8400u},
    {0x0874u,0x00118454u},{0x0875u,0xFFFD8459u},{0x0876u,0xFFFDA459u},
    {0x0877u,0xFFFDC459u},{0x0878u,0x910DF400u},{0x0879u,0x01EDF844u},
    {0x087Au,0x8001F860u},{0x087Bu,0x80A9F878u},{0x087Fu,0x8001F8C0u},
};
/* Mainline Linux a6xx_catalog.c:1364-1381 a7xx_pwrup_reglist_regs (16 static regs, [15]=TPL1_DBG_ECO_CNTL1 0xB602) */
static const ULONG kA740Preempt[16] = {
    0x0E09u,0x0E0Au,0x0E07u,0x0E08u,0x0E0Bu,0x0E0Cu,0x0E0Du,0x0E0Eu,
    0x0E17u,0x0E01u,0x8E08u,0x8E28u,0x8E50u,0x0E3Au,0x0E19u,0xB602u,
};

static uint32_t LlccRd0(void *ctx, uint32_t off)   { (void)ctx; return R32(g_Llcc0, off); }
static uint32_t LlccRdBc(void *ctx, uint32_t off)  { (void)ctx; return R32(g_LlccBcast, off); }
static void     LlccWrBc(void *ctx, uint32_t off, uint32_t v) { (void)ctx; W32(g_LlccBcast, off, v); }
static uint32_t LlccRdAnd(void *ctx, uint32_t off) { (void)ctx; return R32(g_LlccBcastAnd, off); }
static void     LlccStall(void *ctx, uint32_t us)  { (void)ctx; StallUs(us); }

static VOID HwLlcActivateLocked(VOID)
{
    A740_LLCC_OPS ops;
    A740_LLCC_STATE st;
    ULONG sc0 = 0u, sc1 = 0u;

    if (g_Llcc0 == NULL)        g_Llcc0        = MapIo(A740_PA_LLCC0, A740_SZ_LLCC_MMIO);
    if (g_LlccBcast == NULL)    g_LlccBcast    = MapIo(A740_PA_LLCC_BCAST, A740_SZ_LLCC_MMIO);
    if (g_LlccBcastAnd == NULL) g_LlccBcastAnd = MapIo(A740_PA_LLCC_BCAST_AND, A740_SZ_LLCC_MMIO);
    if (g_Llcc0 == NULL || g_LlccBcast == NULL) {
        LogPrint("hw: SM8550 LLCC MMIO map failed (llcc0=%p bcast=%p)\n", g_Llcc0, g_LlccBcast);
        return;
    }

    ops.Ctx          = NULL;
    ops.ReadLlcc0    = LlccRd0;
    ops.ReadBcast    = LlccRdBc;
    ops.WriteBcast   = LlccWrBc;
    ops.ReadBcastAnd = (g_LlccBcastAnd != NULL) ? LlccRdAnd : NULL;
    ops.StallUs      = LlccStall;
    RtlZeroMemory(&st, sizeof(st));

    if (A740LlcInitAndActivate(&ops, &st)) {
        KgslW32(A740_REG_GBIF_SCACHE_CNTL1, A740LlcGbifCntl1(SM8550_LLCC_SLICE_GPU));
        KgslW32(A740_REG_GBIF_SCACHE_CNTL0, A740LlcGbifCntl0(SM8550_LLCC_SLICE_GPU));
        DsbSy();
        sc0 = KgslR32(A740_REG_GBIF_SCACHE_CNTL0);
        sc1 = KgslR32(A740_REG_GBIF_SCACHE_CNTL1);
        g_LlccGpuActive = TRUE;
        g_LlccHtwActive = (st.HtwActive != 0) ? TRUE : FALSE;
    } else {
        g_LlccGpuActive = FALSE;
        g_LlccHtwActive = FALSE;
    }

    LogPrint("hw: SM8550 LLCC ver=0x%08x banks=%u gpu(a0=%x a1=%x a2=%x prog=%d st=%x->%x act=%d) "
             "htw(a1=%x prog=%d st=%x->%x act=%d) scache=0x%08x/0x%08x\n",
             st.Version, st.NumBanks,
             st.GpuAttr0, st.GpuAttr1, st.GpuAttr2, st.GpuProgrammed,
             st.GpuStatusBefore, st.GpuStatusAfter, st.GpuActive,
             st.HtwAttr1, st.HtwProgrammed,
             st.HtwStatusBefore, st.HtwStatusAfter, st.HtwActive,
             sc0, sc1);
}

static BOOLEAN ProgramA740AndStartCpLocked(PUCHAR fwBuf)
{
    ULONG zapLen = 0;

    KgslW32(0x3C45u, 0u);
    KgslW32(0x0016u, 0u);
    KgslW32(0xF803u, 0u); KgslW32(0xF800u, 0u); KgslW32(0xF801u, 0u); KgslW32(0xF802u, 0u);

    for (ULONG i = 0; i < 3u; i++) GmuDwW32(kA740AoHwcg[i][0], kA740AoHwcg[i][1]);
    /* Adreno 750 (.hwcg = NULL in a6xx_catalog.c): P2S global CGC loader (a6xx_gpu.c:678-695) */
    KgslW32(0x00ADu, 1u); /* REG_A7XX_RBBM_CLOCK_CNTL_GLOBAL */
    KgslW32(0x011Eu, 1u); /* REG_A7XX_RBBM_CGC_GLOBAL_LOAD_CMD */
    KgslW32(0x011Fu, 1u); /* REG_A7XX_RBBM_CGC_P2S_TRIG_CMD */
    {
        BOOLEAN p2sOk = FALSE;
        for (ULONG t = 0; t < 200u; t++) {
            if (KgslR32(0x0122u) & 1u) { p2sOk = TRUE; break; }
            StallUs(1u);
        }
        if (!p2sOk) {
            LogPrint("hw: A750 RBBM_CGC_P2S_STATUS TXDONE poll timeout (0x%08x)\n", KgslR32(0x0122u));
        }
        KgslW32(0x00ADu, 0u);
    }
    for (ULONG i = 0; i < 5u; i++) KgslW32(kA740Gbif[i][0], kA740Gbif[i][1]);
    HwLlcActivateLocked();

    KgslW32(0x0E3Au, 0x010240E0u); KgslW32(0x050Bu, 0xFFFFFFFFu);
    KgslW32(0x0E09u, 0xFFFFF000u); KgslW32(0x0E0Au, 0x0001FFFFu);
    KgslW32(0x0E07u, 0xFFFFF000u); KgslW32(0x0E08u, 0x0001FFFFu);
    KgslW32(0x0E0Bu, 0x01000000u); KgslW32(0x0E0Cu, 0u);
    KgslW32(0x0E0Du, 0x012FFFFFu); KgslW32(0x0E0Eu, 0u);
    KgslW32(0x0E17u, 0x00800000u); KgslW32(0x098Du, 1u);
    KgslW32(0x0500u, 1u);          KgslW32(0x001Fu, 0x40CFFFFFu); /* Mainline A750 REG_A6XX_RBBM_INTERFACE_HANG_INT_CNTL: (1<<30)|0xcfffff */
    KgslW32(0x0E19u, 0x00000081u); KgslW32(0x0E3Cu, 0x0006690Eu);

    KgslW32(0x084Fu, 0x0000000Bu);
    for (ULONG i = 0; i < 45u; i++) KgslW32(kA740Protect[i][0], kA740Protect[i][1]);

    KgslW32(0x0844u, 0x6Fu); KgslW32(0x0AD0u, 0x0Fu); KgslW32(0x0B31u, 0x0Fu);
    KgslW32(0x0841u, 1u);   KgslW32(0x0ADAu, 1u);   KgslW32(0x0B30u, 1u);
    /* Adreno 750 a6xx_gpu.c:1416-1421: disable ubwc merged UFC req + enable TP flaghint */
    KgslW32(0x8E28u, KgslR32(0x8E28u) | (1u << 19));
    KgslW32(0xB602u, 0x000C0700u);
    KgslW32(0x8E08u, 0x00000816u); KgslW32(0xB604u, 0x00000006u); KgslW32(0xAE02u, 0x00000026u);
    for (ULONG pipe = 1u; pipe <= 2u; pipe++) {
        KgslW32(0x0A00u, pipe << 12);
        KgslW32(0x8602u, 0x00000060u);
    }
    KgslW32(0x0A00u, 0u); KgslW32(0x0E01u, 0x00600000u); KgslW32(0x0534u, 1u);

    GmuDwW32(0x23B0Eu, 0xFF000000u);
    GmuDwW32(0x1F841u, (GmuDwR32(0x1F841u) & ~0xFFu) | 0x20u);
    GmuDwW32(0x1F842u, 4u);
    GmuDwW32(0x1F840u, 1u);
    KgslW32(0x0038u, 0u);          /* Keep RBBM_INT_0 masked during polled CP_ME_INIT + ZAP while g_HwReady == FALSE! */
    KgslW32(0x0037u, 0xFFFFFFFFu); /* Clear stale RBBM_INT_0 status (prevents unclaimed level-IRQ storm on GIC_SPI 300) */
    DsbSy();
    (void)KgslR32(0x0201u);

    RtlZeroMemory((PVOID)g_MemptrsVa, PAGE_SIZE);
    ULONGLONG initDefTtbr0 = ((g_DefaultAs != NULL) ? g_DefaultAs->L1Pa : 0ULL) |
                             ((ULONGLONG)((g_DefaultAs != NULL) ? g_DefaultAs->Asid : A740_ASID_KERNEL_CB0) << 48);
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        RtlZeroMemory((PVOID)g_RingVa[r], 8u * PAGE_SIZE);
        g_RingWptr[r] = 0u;
        g_RingRestoreWptr[r] = FALSE;
        g_RingSubmittedFence[r] = 0u;
        g_RingTtbr0Pa[r] = (g_DefaultAs != NULL) ? g_DefaultAs->L1Pa : 0ULL;
        g_RingAsid[r] = (g_DefaultAs != NULL) ? g_DefaultAs->Asid : A740_ASID_KERNEL_CB0;
        g_RingCtxSeqno[r] = 0u;
        g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO]      = (ULONG)(initDefTtbr0 & 0xFFFFFFFFULL);
        g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO + 1u] = (ULONG)(initDefTtbr0 >> 32);
        g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_TTBR0_LO + 2u] = 0u;
    }
    RtlZeroMemory(g_FenceToRing, sizeof(g_FenceToRing));
    g_CurRing = 0u;
    g_NextRing = 0u;
    InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
    /* Exact mainline a7xx_patch_pwrup_reglist() (a6xx_gpu.c:809-879):
     * ifpc_list_len=0, preemption_list_len=16, dynamic_list_len=2 (GRAS_NC_MODE_CNTL 0x8602 for BR & BV). */
    g_PwrupVa[0] = 0; g_PwrupVa[1] = 0; g_PwrupVa[2] = 0;
    g_PwrupVa[3] = (16u << 8) | (2u << 16);
    {
        ULONG idx = 4u;
        for (ULONG i = 0; i < 16u; i++) {
            g_PwrupVa[idx++] = kA740Preempt[i];
            g_PwrupVa[idx++] = KgslR32(kA740Preempt[i]);
        }
        for (ULONG pipe = 1u; pipe <= 2u; pipe++) {
            KgslW32(0x0A00u, pipe << 12);
            g_PwrupVa[idx++] = pipe << 12;
            g_PwrupVa[idx++] = 0x8602u;
            g_PwrupVa[idx++] = KgslR32(0x8602u);
        }
        KgslW32(0x0A00u, 0u);
    }
    g_PostambleLen = A740BuildPreemptPostamble((uint32_t *)g_PostambleVa, PAGE_SIZE / 4u);
    DmbSy();

    ULONGLONG vaSqe     = g_KernVaBase + A740_OFF_SQE;
    ULONGLONG vaRing    = g_KernVaBase + A740_OFF_RING;
    ULONGLONG vaMemptrs = g_KernVaBase + A740_OFF_MEMPTRS;
    ULONGLONG vaPwrup   = g_KernVaBase + A740_OFF_PWRUP;
    ULONGLONG vaBrFence = vaMemptrs + (MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR) * 4ULL;

    /* Mainline a6xx_preempt_hw_init(): clear SMMU_INFO and enable GMEM save/restore */
    KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, 0u);
    KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, 0u);
    KgslW32(REG_A7XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, 1u);

    KgslW32(0x0800u, (ULONG)vaRing);                KgslW32(0x0801u, (ULONG)(vaRing >> 32));
    KgslW32(0x0802u, A740_RB_CNTL_DEFAULT);
    KgslW32(0x0804u, (ULONG)vaMemptrs);             KgslW32(0x0805u, (ULONG)(vaMemptrs >> 32));
    KgslW32(0x0A98u, (ULONG)(vaMemptrs + 8ULL));    KgslW32(0x0A99u, (ULONG)((vaMemptrs + 8ULL) >> 32));
    KgslW32(0x0807u, 0u); KgslW32(0x0885u, 0u);
    KgslW32(0x0830u, (ULONG)vaSqe);                 KgslW32(0x0831u, (ULONG)(vaSqe >> 32));

    if (R32(g_Gmu, GMU_AO_AHB_FENCE_STATUS) != 0u || KgslR32(0x0806u) != 0u) {
        LogPrint("hw: pre-SQE check fail AHB=%x RPTR=%x\n",
                 R32(g_Gmu, GMU_AO_AHB_FENCE_STATUS), KgslR32(0x0806u));
        return FALSE;
    }

    KgslW32(0x0808u, 1u);
    DmbSy();

    /* CP_ME_INIT (mainline a6xx_gpu.c:944-958 mask = 0x0000014B) -> fence 1 */
    volatile ULONG *r0va = g_RingVa[0];
    r0va[0]  = Pm4Type7(0x17u, 1u); r0va[1]  = 1u << 27;
    r0va[2]  = Pm4Type7(0x48u, 7u); r0va[3]  = 0x0000014Bu;
    r0va[4]  = 3u;                  r0va[5]  = 0x20000000u;
    r0va[6]  = 2u;                  r0va[7]  = (ULONG)vaPwrup;
    r0va[8]  = (ULONG)(vaPwrup >> 32); r0va[9]  = 1u << 31;
    r0va[10] = Pm4Type4(0x0885u, 1u); r0va[11] = 1u;
    r0va[12] = Pm4Type7(0x46u, 4u); r0va[13] = 0x88000031u;
    r0va[14] = (ULONG)vaBrFence;
    r0va[15] = (ULONG)(vaBrFence >> 32); r0va[16] = 1u;
    DmbSy();
    KgslW32(0x0807u, 17u);
    for (ULONG i = 0; i < 5000u; i++) {
        DmbSy();
        if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] >= 1u) break;
        StallUs(100u);
    }
    if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] != 1u) {
        LogPrint("hw: CP_ME_INIT timeout f=%u rptr=%x status=%x\n",
                 g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR], KgslR32(0x0806u), KgslR32(0x0210u));
        return FALSE;
    }

    /* Security transition: APERTURE(CB0) + ZAP PAS13 + CP_SET_SECURE_MODE(0) */
    {
        ULONGLONG r0 = ~0ULL, r1 = 0ULL;
        (void)ScmCall64(0x42000C1BULL, 4ULL, 0xFFFF0000ULL, 0xFFFFFFFFULL,
                        0xFFFFFFFFULL, 0xFFFFFFFFULL, &r0, &r1);
        LogPrint("hw: CP_SMMU_APERTURE(CB0) r0=%llx r1=%llx\n", r0, r1);
        if (r0 != 0 || r1 != 0) return FALSE;
    }

    if (KgslR32(0xF400u) != 0u) {
        if (!ReadFwPair(L"\\??\\C:\\Windows\\System32\\drivers\\adreno750\\gen70900_zap.mbn",
                        L"\\??\\C:\\Users\\Public\\gen70900_zap.mbn",
                        fwBuf, 131072u, &zapLen) || zapLen < 52u ||
            fwBuf[0] != 0x7F || fwBuf[1] != 'E' || fwBuf[2] != 'L' || fwBuf[3] != 'F') {
            LogPrint("hw: invalid/missing gen70900_zap.mbn\n");
            return FALSE;
        }
        ULONG phoff = Le32(fwBuf + 28), phent = Le16(fwBuf + 42), phnum = Le16(fwBuf + 44);
        ULONG hashIdx = 0;
        if (phent != 32u || phnum < 2u || phnum > 16u || (ULONGLONG)phoff + phnum * 32ULL > zapLen) return FALSE;
        for (ULONG i = 1; i < phnum; i++) {
            if (((Le32(fwBuf + phoff + i * 32u + 24u) >> 24) & 7u) == 2u) { hashIdx = i; break; }
        }
        if (hashIdx == 0) return FALSE;
        ULONGLONG zlo = ~0ULL, zhi = 0;
        BOOLEAN reloc = FALSE;
        for (ULONG i = 0; i < phnum; i++) {
            ULONG pt = Le32(fwBuf + phoff + i * 32u + 0u), fl = Le32(fwBuf + phoff + i * 32u + 24u);
            ULONG ms = Le32(fwBuf + phoff + i * 32u + 20u), pa = Le32(fwBuf + phoff + i * 32u + 12u);
            if (pt != 1u || ((fl >> 24) & 7u) == 2u || ms == 0) continue;
            if (fl & (1u << 27)) reloc = TRUE;
            if (pa < zlo) zlo = pa;
            ULONGLONG e = ((ULONGLONG)pa + ms + 0xFFFULL) & ~0xFFFULL;
            if (e > zhi) zhi = e;
        }
        if (zlo >= zhi || (zhi - zlo) > SZ_ZAP_REGION) return FALSE;
        ULONG ehSz = Le32(fwBuf + phoff + 16u), hSz = Le32(fwBuf + phoff + hashIdx * 32u + 16u);
        ULONG hOff = Le32(fwBuf + phoff + hashIdx * 32u + 4u);
        ULONG metaPages = (ehSz + hSz + 0xFFFu) >> 12;
        ULONGLONG metaPa = 0;
        PHYSICAL_ADDRESS lo32 = { 0 }, hi32, bnd32 = { 0 };
        hi32.QuadPart = 0xFFFFFFFFULL;
        PUCHAR metaVa = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(
            metaPages * PAGE_SIZE, lo32, hi32, bnd32, MmNonCached);
        if (metaVa != NULL) {
            RtlZeroMemory(metaVa, metaPages * PAGE_SIZE);
            metaPa = (ULONGLONG)MmGetPhysicalAddress(metaVa).QuadPart;
        } else {
            metaVa = (PUCHAR)AllocContig36(metaPages * PAGE_SIZE, &metaPa);
        }
        if (metaVa == NULL) return FALSE;
        RtlCopyMemory(metaVa, fwBuf, ehSz);
        RtlCopyMemory(metaVa + ehSz, fwBuf + hOff, hSz);
        DmbSy();

        ULONGLONG r0 = ~0ULL, r1 = 0;
        BOOLEAN scmDone = ScmCall64(0x42000201ULL, 2ULL | (2ULL << 6), 13ULL, metaPa, 0ULL, 0ULL, &r0, &r1);
        LogPrint("hw: PAS_INIT_IMAGE(13) done=%u r0=%llx r1=%llx metaPa=%llx\n", scmDone ? 1u : 0u, r0, r1, metaPa);
        if (scmDone && r0 == 0 && r1 == 0 && reloc) {
            scmDone = ScmCall64(0x42000202ULL, 3ULL, 13ULL, PA_ZAP_REGION, zhi - zlo, 0ULL, &r0, &r1);
            LogPrint("hw: PAS_MEM_SETUP(13) done=%u r0=%llx r1=%llx\n", scmDone ? 1u : 0u, r0, r1);
        }
        if (scmDone && r0 == 0 && r1 == 0) {
            volatile UCHAR * zreg = MapIo(PA_ZAP_REGION, SZ_ZAP_REGION);
            ULONGLONG zbase = reloc ? zlo : PA_ZAP_REGION;
            if (zreg == NULL) {
                MmFreeContiguousMemorySpecifyCache(metaVa, metaPages * PAGE_SIZE, MmNonCached);
                return FALSE;
            }
            for (ULONG i = 0; i < phnum; i++) {
                ULONG pt = Le32(fwBuf + phoff + i * 32u + 0u), fl = Le32(fwBuf + phoff + i * 32u + 24u);
                ULONG ms = Le32(fwBuf + phoff + i * 32u + 20u);
                if (pt != 1u || ((fl >> 24) & 7u) == 2u || ms == 0) continue;
                ULONGLONG pa = Le32(fwBuf + phoff + i * 32u + 12u), at = pa - zbase;
                ULONG fs = Le32(fwBuf + phoff + i * 32u + 16u), fo = Le32(fwBuf + phoff + i * 32u + 4u);
                for (ULONG b = 0; b < fs; b++) zreg[at + b] = fwBuf[fo + b];
                for (ULONG b = fs; b < ms; b++) zreg[at + b] = 0;
            }
            DmbSy();
            MmUnmapIoSpace((PVOID)zreg, SZ_ZAP_REGION); /* MUST unmap BEFORE PAS_AUTH_RESET! */
            scmDone = ScmCall64(0x42000205ULL, 1ULL, 13ULL, 0ULL, 0ULL, 0ULL, &r0, &r1);
            LogPrint("hw: PAS_AUTH_RESET(13) done=%u r0=%llx r1=%llx\n", scmDone ? 1u : 0u, r0, r1);
        }
        if (scmDone && r0 != 1ULL && r0 != 2ULL) {
            MmFreeContiguousMemorySpecifyCache(metaVa, metaPages * PAGE_SIZE, MmNonCached);
        } else {
            LogPrint("hw: retaining ZAP metaVa=%p (pa=%llx) for TZ XPU safety\n", metaVa, metaPa);
        }
        if (!scmDone || r0 != 0 || r1 != 0) return FALSE;
        g_ZapLoaded = TRUE;
    }

    r0va[17] = Pm4Type7(0x66u, 1u); r0va[18] = 0u;
    r0va[19] = Pm4Type4(0x0885u, 1u); r0va[20] = 2u;
    r0va[21] = Pm4Type7(0x46u, 4u); r0va[22] = 0x88000031u;
    r0va[23] = (ULONG)vaBrFence;
    r0va[24] = (ULONG)(vaBrFence >> 32); r0va[25] = 2u;
    DmbSy();
    KgslW32(0x0807u, 26u);
    for (ULONG i = 0; i < 5000u; i++) {
        DmbSy();
        if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] >= 2u) break;
        StallUs(100u);
    }
    if (g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] != 2u || KgslR32(0xF400u) != 0u) {
        LogPrint("hw: SECVID non-sec transition fail f=%u trust=%x\n",
                 g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR], KgslR32(0xF400u));
        return FALSE;
    }

    ULONG r0Wptr = 26u;
    ULONG baseFence = 2u;
    if (g_ActiveRings > 1u && g_PreemptRecVa[0] != NULL && g_PreemptRecVa[1] != NULL &&
        g_PreemptRecVa[2] != NULL && g_PreemptSmmuVa != NULL) {
        /* Exact mainline a7xx_preempt_start() (a6xx_gpu.c:881-899):
         * Turn CP protection off, set RING[0] NON_SECURE_SAVE_ADDR + postamble, and yield the floor
         * so SQE initializes its preemption state machine before any cross-ring switch! */
        ULONGLONG rec0Iova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE;
        ULONGLONG rec1Iova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + 1ULL * A740_PREEMPT_REC_STRIDE;
        ULONGLONG rec2Iova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + 2ULL * A740_PREEMPT_REC_STRIDE;
        ULONGLONG smmu1Iova = g_KernVaBase + A740_OFF_PREEMPT_SMMU + 1ULL * PAGE_SIZE;
        ULONGLONG smmu2Iova = g_KernVaBase + A740_OFF_PREEMPT_SMMU + 2ULL * PAGE_SIZE;
        ULONGLONG postIova  = g_KernVaBase + A740_OFF_PREEMPT_POSTAMBLE;
        ULONGLONG scratchIova = g_KernVaBase + A740_OFF_SCRATCH;
        volatile ULONG *scratchVa = g_SysPoolVa + (34u * PAGE_SIZE) / 4u;
        uint32_t pseudoPkt[24];
        uint32_t pseudoDw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec0Iova, postIova, g_PostambleLen);

        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); /* CP_THREAD_CONTROL(SYNC | BOTH) */
        r0va[r0Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(0x5Fu, 1u); /* CP_SET_PROTECTED_MODE(0) */
        r0va[r0Wptr++] = 0u;
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); /* CP_THREAD_CONTROL(BR) */
        r0va[r0Wptr++] = A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudoDw; k++) {
            r0va[r0Wptr++] = pseudoPkt[k];
        }
        /* CRITICAL (mainline a6xx_gpu.c:624-632): MUST restore CP_THREAD_CONTROL(BOTH) BEFORE
         * CP_CONTEXT_SWITCH_YIELD! Otherwise BV skips YIELD and SQE stalls forever (cntl=0x11)! */
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); /* CP_THREAD_CONTROL(BOTH) */
        r0va[r0Wptr++] = A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r0va[r0Wptr++] = 0u;
        r0va[r0Wptr++] = 0u;
        r0va[r0Wptr++] = 1u;
        r0va[r0Wptr++] = 0u;
        DmbSy();
        KgslW32(0x0807u, r0Wptr);
        for (ULONG i = 0; i < 5000u; i++) {
            DmbSy();
            if ((KgslR32(0x0806u) & KGSL_RING_MASK) == r0Wptr) break;
            StallUs(100u);
        }
        if ((KgslR32(0x0806u) & KGSL_RING_MASK) != r0Wptr) {
            LogPrint("hw: a7xx_preempt_start timeout rptr=%x want=%x status=%x cpInt=%x prot=%x -> single-ring fallback\n",
                     KgslR32(0x0806u), r0Wptr, KgslR32(0x0210u), KgslR32(0x0823u), KgslR32(0x0824u));
            g_PreemptSelfTestFailed = TRUE;
            return FALSE;
        }
        g_RingWptr[0] = r0Wptr;
        g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_RPTR] = r0Wptr;
        g_PreemptRecVa[0]->rptr = r0Wptr;
        g_PreemptRecVa[0]->wptr = r0Wptr;

        /* 20ms live hardware preemption self-test (RING[0] -> RING[2] -> RING[1] with real NOP IB1 -> RING[2]):
         * Verifies ring-level CP_CONTEXT_SWITCH_CNTL + RING[1] protected IB1 execution on this silicon before
         * handing GPU to Windows; falls back cleanly to single-ring if anything stalls or faults! */
        volatile ULONG *r2va = g_RingVa[2];
        ULONG r2Wptr = 0u;
        ULONGLONG vaBrFence2 = vaMemptrs + (MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR) * 4ULL;
        uint32_t pseudo2Dw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec2Iova, postIova, g_PostambleLen);
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r2va[r2Wptr++] = Pm4Type7(0x5Fu, 1u); r2va[r2Wptr++] = 0u;
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo2Dw; k++) {
            r2va[r2Wptr++] = pseudoPkt[k];
        }
        r2va[r2Wptr++] = Pm4Type4(0x0885u, 1u); r2va[r2Wptr++] = 3u;
        r2va[r2Wptr++] = Pm4Type7(0x46u, 4u);   r2va[r2Wptr++] = 0x88000031u;
        r2va[r2Wptr++] = (ULONG)vaBrFence2;     r2va[r2Wptr++] = (ULONG)(vaBrFence2 >> 32);
        r2va[r2Wptr++] = 3u;
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u);   r2va[r2Wptr++] = A740_CP_THREAD_BOTH;
        r2va[r2Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 1u; r2va[r2Wptr++] = 0u;

        A740_CP_SMMU_INFO *sinfo2 = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + 2u * PAGE_SIZE);
        sinfo2->ttbr0 = initDefTtbr0;
        sinfo2->context_idr = 0u;
        g_PreemptRecVa[2]->rptr = 0u;
        g_PreemptRecVa[2]->wptr = r2Wptr;
        DmbSy();

        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu2Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec2Iova >> 32));
        DmbSy();
        ULONG testCntl = A7XX_CP_CTX_SW_CNTL_LEVEL_RING | A7XX_CP_CTX_SW_CNTL_STOP;
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();

        ULONG waitUs = 0u;
        BOOLEAN swOk = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            ULONG cntlNow = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
            if ((cntlNow & A7XX_CP_CTX_SW_CNTL_STOP) == 0u &&
                g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR] >= 3u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r2Wptr) {
                swOk = TRUE;
                waitUs = i * 100u;
                break;
            }
            StallUs(100u);
        }
        if (!swOk || KgslR32(0x0823u) != 0u || KgslR32(0x0824u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(0->2) FAILED (cntl=0x%x int0=0x%x rbbm=0x%x cpInt=0x%x hwFault=0x%x prot=0x%x rptr=0x%x f2=%u) -> single-ring fallback!\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0201u), KgslR32(0x0210u),
                     KgslR32(0x0823u), KgslR32(0x0821u), KgslR32(0x0824u), KgslR32(0x0806u),
                     g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR]);
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_PreemptSelfTestFailed = TRUE;
            return FALSE;
        }
        g_RingWptr[2] = r2Wptr;
        g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_RPTR] = r2Wptr;
        g_PreemptRecVa[2]->rptr = r2Wptr;
        g_PreemptRecVa[2]->wptr = r2Wptr;

        /* Step 2: Live test RING[2] -> RING[1] with NOP IB1 on BOTH BR+BV, then RING[1] -> RING[2] */
        scratchVa[0] = Pm4Type7(0x10u, 1u); /* CP_NOP(1) */
        scratchVa[1] = 0u;
        volatile ULONG *r1va = g_RingVa[1];
        ULONG r1Wptr = 0u;
        ULONGLONG vaBrFence1 = vaMemptrs + (MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BR) * 4ULL;
        ULONGLONG vaBvFence1 = vaMemptrs + (MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BV) * 4ULL;
        uint32_t pseudo1Dw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec1Iova, postIova, g_PostambleLen);
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r1va[r1Wptr++] = Pm4Type7(0x5Fu, 1u); r1va[r1Wptr++] = 0u;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo1Dw; k++) {
            r1va[r1Wptr++] = pseudoPkt[k];
        }
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x00000101u;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x0000000Du;
        r1va[r1Wptr++] = Pm4Type7(0x3Fu, 3u); r1va[r1Wptr++] = (ULONG)scratchIova;
        r1va[r1Wptr++] = (ULONG)(scratchIova >> 32); r1va[r1Wptr++] = 2u;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x0000000Eu;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_BV;
        r1va[r1Wptr++] = Pm4Type7(0x46u, 4u); r1va[r1Wptr++] = 0x08000031u;
        r1va[r1Wptr++] = (ULONG)vaBvFence1;   r1va[r1Wptr++] = (ULONG)(vaBvFence1 >> 32); r1va[r1Wptr++] = 4u;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_BR;
        r1va[r1Wptr++] = Pm4Type7(0x14u, 4u); r1va[r1Wptr++] = 0u;
        r1va[r1Wptr++] = (ULONG)vaBvFence1;   r1va[r1Wptr++] = (ULONG)(vaBvFence1 >> 32); r1va[r1Wptr++] = 4u;
        r1va[r1Wptr++] = Pm4Type7(0x46u, 4u); r1va[r1Wptr++] = 0x88000031u;
        r1va[r1Wptr++] = (ULONG)vaBrFence1;   r1va[r1Wptr++] = (ULONG)(vaBrFence1 >> 32); r1va[r1Wptr++] = 4u;
        r1va[r1Wptr++] = Pm4Type7(0x17u, 1u); r1va[r1Wptr++] = A740_CP_THREAD_BOTH;
        r1va[r1Wptr++] = Pm4Type7(0x65u, 1u); r1va[r1Wptr++] = 0x00000100u;
        r1va[r1Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r1va[r1Wptr++] = 0u; r1va[r1Wptr++] = 0u; r1va[r1Wptr++] = 1u; r1va[r1Wptr++] = 0u;

        A740_CP_SMMU_INFO *sinfo1 = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + 1u * PAGE_SIZE);
        sinfo1->ttbr0 = initDefTtbr0;
        sinfo1->context_idr = 0u;
        g_PreemptRecVa[1]->rptr = 0u;
        g_PreemptRecVa[1]->wptr = r1Wptr;
        DmbSy();

        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu1Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu1Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec1Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec1Iova >> 32));
        DmbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();

        BOOLEAN sw1Ok = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            ULONG cntlNow = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
            if ((cntlNow & A7XX_CP_CTX_SW_CNTL_STOP) == 0u &&
                g_MemptrsVa[MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BR] >= 4u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r1Wptr) {
                sw1Ok = TRUE;
                break;
            }
            StallUs(100u);
        }
        if (!sw1Ok || KgslR32(0x0823u) != 0u || KgslR32(0x0824u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(2->1+IB1) FAILED (cntl=0x%x int0=0x%x rbbm=0x%x cpInt=0x%x prot=0x%x rptr=0x%x want=0x%x f1=%u) -> single-ring fallback!\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0201u), KgslR32(0x0210u),
                     KgslR32(0x0823u), KgslR32(0x0824u), KgslR32(0x0806u), r1Wptr,
                     g_MemptrsVa[MEMPTRS_RING(1u) + MEMPTRS_OFF_FENCE_BR]);
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_PreemptSelfTestFailed = TRUE;
            return FALSE;
        }
        g_RingWptr[1] = r1Wptr;
        g_MemptrsVa[MEMPTRS_RING(1u) + MEMPTRS_OFF_RPTR] = r1Wptr;
        g_PreemptRecVa[1]->rptr = r1Wptr;
        g_PreemptRecVa[1]->wptr = r1Wptr;

        /* Step 3: Switch RING[1] -> RING[2] WITH real pseudo-reg + fence + YIELD commands!
         * Switching into an empty ring (rptr == wptr) leaves SQE without an armed save address/YIELD
         * after postamble restore, causing the next preemption out of that ring to stall at cntl=0x1. */
        uint32_t pseudo2bDw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec2Iova, postIova, g_PostambleLen);
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u); r2va[r2Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo2bDw; k++) {
            r2va[r2Wptr++] = pseudoPkt[k];
        }
        r2va[r2Wptr++] = Pm4Type4(0x0885u, 1u); r2va[r2Wptr++] = 5u;
        r2va[r2Wptr++] = Pm4Type7(0x46u, 4u);   r2va[r2Wptr++] = 0x88000031u;
        r2va[r2Wptr++] = (ULONG)vaBrFence2;     r2va[r2Wptr++] = (ULONG)(vaBrFence2 >> 32);
        r2va[r2Wptr++] = 5u;
        r2va[r2Wptr++] = Pm4Type7(0x17u, 1u);   r2va[r2Wptr++] = A740_CP_THREAD_BOTH;
        r2va[r2Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 0u; r2va[r2Wptr++] = 1u; r2va[r2Wptr++] = 0u;
        g_PreemptRecVa[2]->wptr = r2Wptr;
        DmbSy();
        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu2Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec2Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec2Iova >> 32));
        DmbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();
        BOOLEAN swBackOk = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            if ((KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL) & A7XX_CP_CTX_SW_CNTL_STOP) == 0u &&
                g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR] >= 5u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r2Wptr) {
                swBackOk = TRUE;
                break;
            }
            StallUs(100u);
        }
        if (!swBackOk || KgslR32(0x0823u) != 0u || KgslR32(0x0824u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(1->2) FAILED (cntl=0x%x cpInt=0x%x prot=0x%x rptr=0x%x want=0x%x f2=%u) -> single-ring fallback!\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0823u), KgslR32(0x0824u),
                     KgslR32(0x0806u), r2Wptr, g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_FENCE_BR]);
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_PreemptSelfTestFailed = TRUE;
            return FALSE;
        }
        g_RingWptr[2] = r2Wptr;
        g_MemptrsVa[MEMPTRS_RING(2u) + MEMPTRS_OFF_RPTR] = r2Wptr;
        g_PreemptRecVa[2]->rptr = r2Wptr;
        g_PreemptRecVa[2]->wptr = r2Wptr;

        /* Step 4: Switch RING[2] -> RING[0] WITH real pseudo-reg + fence + YIELD commands so
         * 2->0 preemption is live-verified AND GPU boots on Ring 0 (matching Linux a6xx_preempt_hw_init
         * and DWM's immediate Ring 0 boot submits, freshly armed for 0->2 switches). */
        ULONGLONG smmu0Iova = g_KernVaBase + A740_OFF_PREEMPT_SMMU;
        A740_CP_SMMU_INFO *sinfo0 = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa);
        uint32_t pseudo0bDw = A740EmitSetPseudoReg(pseudoPkt, 24u, rec0Iova, postIova, g_PostambleLen);
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u); r0va[r0Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;
        for (uint32_t k = 0u; k < pseudo0bDw; k++) {
            r0va[r0Wptr++] = pseudoPkt[k];
        }
        r0va[r0Wptr++] = Pm4Type4(0x0885u, 1u); r0va[r0Wptr++] = 6u;
        r0va[r0Wptr++] = Pm4Type7(0x46u, 4u);   r0va[r0Wptr++] = 0x88000031u;
        r0va[r0Wptr++] = (ULONG)vaBrFence;      r0va[r0Wptr++] = (ULONG)(vaBrFence >> 32);
        r0va[r0Wptr++] = 6u;
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u);   r0va[r0Wptr++] = A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        r0va[r0Wptr++] = 0u; r0va[r0Wptr++] = 0u; r0va[r0Wptr++] = 1u; r0va[r0Wptr++] = 0u;
        sinfo0->ttbr0 = initDefTtbr0;
        sinfo0->context_idr = 0u;
        g_PreemptRecVa[0]->wptr = r0Wptr;
        DmbSy();
        KgslW32(0x0037u, 0xFFFFFFFFu);
        DsbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmu0Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmu0Iova >> 32));
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)rec0Iova);
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(rec0Iova >> 32));
        DmbSy();
        KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, testCntl);
        DmbSy();
        BOOLEAN sw0Ok = FALSE;
        for (ULONG i = 0; i < 200u; i++) {
            DmbSy();
            if ((KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL) & A7XX_CP_CTX_SW_CNTL_STOP) == 0u &&
                g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] >= 6u &&
                (KgslR32(0x0806u) & KGSL_RING_MASK) == r0Wptr) {
                sw0Ok = TRUE;
                break;
            }
            StallUs(100u);
        }
        if (!sw0Ok || KgslR32(0x0823u) != 0u || KgslR32(0x0824u) != 0u) {
            LogPrint("hw: 4-ring HW preemption SELF-TEST(2->0) FAILED (cntl=0x%x cpInt=0x%x prot=0x%x rptr=0x%x want=0x%x f0=%u) -> single-ring fallback!\n",
                     KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0823u), KgslR32(0x0824u),
                     KgslR32(0x0806u), r0Wptr, g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR]);
            KgslW32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, 0u);
            g_PreemptSelfTestFailed = TRUE;
            return FALSE;
        }
        g_RingWptr[0] = r0Wptr;
        g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_RPTR] = r0Wptr;
        g_PreemptRecVa[0]->rptr = r0Wptr;
        g_PreemptRecVa[0]->wptr = r0Wptr;
        LogPrint("hw: 4-ring HW preemption SELF-TEST PASSED (0->2->1+IB1->2->0 in %uus, cntl=0x%x, int0=0x%x, r0=%u r1=%u r2=%u)\n",
                 waitUs, KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL), KgslR32(0x0201u),
                 r0Wptr, r1Wptr, r2Wptr);
        g_CurRing = 0u;
        baseFence = 6u;
    } else {
        /* Single-ring mode: disable ringbuffer protected mode ONCE at boot (mainline a7xx_preempt_start
         * parity; HW APRIV enforces CP_PROTECT inside IB1/IB2 automatically so submits never toggle 0x5F). */
        r0va[r0Wptr++] = Pm4Type7(0x17u, 1u);
        r0va[r0Wptr++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;
        r0va[r0Wptr++] = Pm4Type7(0x5Fu, 1u);
        r0va[r0Wptr++] = 0u;
        DmbSy();
        KgslW32(0x0807u, r0Wptr);
        for (ULONG i = 0; i < 5000u; i++) {
            DmbSy();
            if ((KgslR32(0x0806u) & KGSL_RING_MASK) == r0Wptr) break;
            StallUs(100u);
        }
        g_RingWptr[0] = r0Wptr;
        g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_RPTR] = r0Wptr;
        if (g_PreemptRecVa[0] != NULL) {
            g_PreemptRecVa[0]->rptr = r0Wptr;
            g_PreemptRecVa[0]->wptr = r0Wptr;
        }
    }

    if (g_NextFence <= (baseFence + 1u)) {
        g_NextFence = baseFence + 1u;
    } else {
        /* Keep fence counter strictly monotonic across HwRecover() so pre-reset waiters
         * unblock immediately instead of cascading into repeated 5-second GPU resets. */
        g_NextFence += 16u;
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] = g_NextFence - 1u;
            g_RingSubmittedFence[r] = g_NextFence - 1u;
        }
        DmbSy();
    }
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        if (g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] < baseFence) {
            g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] = baseFence;
            g_RingSubmittedFence[r] = baseFence;
        } else if (g_RingSubmittedFence[r] < g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR]) {
            g_RingSubmittedFence[r] = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
        }
    }
    DmbSy();
    InterlockedExchange(&g_LastSubmittedFence, (LONG)g_MemptrsVa[MEMPTRS_RING(g_CurRing) + MEMPTRS_OFF_FENCE_BR]);
    return TRUE;
}

static VOID HaltCpLocked(VOID)
{
    if (g_CpHalted || g_Kgsl == NULL || !GxAxiGateOpen()) return;
    KgslW32(0x0038u, 0u);          /* Mask all RBBM_INT_0 interrupts before halting CP */
    KgslW32(0x0037u, 0xFFFFFFFFu); /* Clear any pending RBBM_INT_0 status */
    DsbSy();
    (void)KgslR32(0x0201u);
    KgslW32(0x0808u, 3u);
    DmbSy();
    KgslW32(0x3C45u, 1u);
    for (ULONG i = 0; i < 500u && (KgslR32(0x3C46u) & 1u) == 0u; i++) StallUs(100u);
    KgslW32(0x3C45u, 3u);
    for (ULONG i = 0; i < 500u && (KgslR32(0x3C46u) & 2u) == 0u; i++) StallUs(100u);
    KgslW32(0x3C45u, 0u);
    KgslW32(0x0043u, 1u);
    (void)KgslR32(0x0043u);
    StallUs(150u);
    KgslW32(0x0043u, 0u);
    (void)KgslR32(0x0043u);
    g_CpHalted = TRUE;
}

static BOOLEAN DisableCb0Locked(VOID)
{
    BOOLEAN ok = TRUE;
    KeWaitForSingleObject(&g_TlbLock, Executive, KernelMode, FALSE, NULL);
    if (!g_Cb0Active || g_Smmu == NULL) {
        KeReleaseMutex(&g_TlbLock, FALSE);
        return g_Cb0SafeFree;
    }
    W32(g_Smmu, 0x0C00u, 0x00020000u);
    W32(g_Smmu, 0x0C04u, 0x00020000u);
    W32(g_Smmu, 0x0800u, 0u);
    W32(g_Smmu, 0x0804u, 0u);
    W32(g_Smmu, CB0_OFF + 0x000u, 0u);
    W32(g_Smmu, CB0_OFF + 0x618u, 0u);
    W32(g_Smmu, CB0_OFF + 0x7F0u, 0xFFFFFFFFu);
    (void)PollBit0Clear(g_Smmu, CB0_OFF + 0x7F4u, 1000u);
    if ((g_Kgsl && GxAxiGateOpen() && KgslR32(0x0808u) != 0) || R32(g_Smmu, CB0_OFF) != 0 ||
        (R32(g_Smmu, CB0_OFF + 0x7F4u) & 1u) != 0) {
        ok = FALSE;
    }
    g_Cb0Active = FALSE;
    g_Cb0SafeFree = ok;
    g_ActiveTtbr0Pa = 0ULL;
    g_ActiveAsid = 0u;
    KeReleaseMutex(&g_TlbLock, FALSE);
    return ok;
}

static VOID HwStopLockedEx(BOOLEAN PreserveUserAs)
{
    BOOLEAN safeFreeCb0 = TRUE, safeFreeGmu = TRUE;

    InterlockedExchange(&g_HwTeardown, 1);
    for (ULONG i = 0u; i < 2000u; i++) {
        if (InterlockedCompareExchange(&g_HwIsrActive, 0, 0) == 0) {
            break;
        }
        KeStallExecutionProcessor(50u);
    }
    KeFlushQueuedDpcs();

    HaltCpLocked();
    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    g_HwReady = FALSE;
    g_HfiVa = NULL;
    safeFreeCb0 = DisableCb0Locked();

    if (g_ZapLoaded) {
        ULONGLONG r0 = ~0ULL, r1 = 0;
        (void)ScmCall64(0x42000206ULL, 1ULL, 13ULL, 0ULL, 0ULL, 0ULL, &r0, &r1);
        LogPrint("hw: PAS_SHUTDOWN(13) r0=%llx r1=%llx\n", r0, r1);
        g_ZapLoaded = FALSE;
    }

    if (g_Gmu != NULL) {
        if (g_OobHeld) {
            W32(g_Gmu, GMU_H2G_SET, 1u << 31);
            StallUs(200u);
            g_OobHeld = FALSE;
        }
        W32(g_Gmu, GMU_CM3_SYSRESET, 1u);
        (void)PollReg(g_Gmu, GMU_CM3_SYSRESET, 1u, 1u, 1000u);
        if (R32(g_Gmu, GMU_CM3_SYSRESET) != 1u) safeFreeGmu = FALSE;
    }

    if (g_Cb2Active && g_Smmu != NULL) {
        W32(g_Smmu, 0x0C08u, 0x00020302u);
        W32(g_Smmu, CB2_OFF + 0x000u, 0u);
        W32(g_Smmu, CB2_OFF + 0x610u, 2u);
        W32(g_Smmu, CB2_OFF + 0x7F0u, 0xFFFFFFFFu);
        (void)PollBit0Clear(g_Smmu, CB2_OFF + 0x7F4u, 1000u);
        W32(g_Smmu, 0x0808u, 0u);
        W32(g_Smmu, 0x0C08u, 0x00020000u);
        if (R32(g_Smmu, CB2_OFF) != 0 || (R32(g_Smmu, CB2_OFF + 0x7F4u) & 1u) != 0) safeFreeGmu = FALSE;
        g_Cb2Active = FALSE;
    }

    if (safeFreeCb0) {
        KernTtbr1FreeLocked();
        if (!PreserveUserAs && g_DefaultAs != NULL) {
            A740_AS *def = g_DefaultAs;
            g_DefaultAs = NULL;
            HwAsRelease(def);
        }
        if (!PreserveUserAs && g_PrrPageVa != NULL) {
            MmFreeContiguousMemorySpecifyCache(g_PrrPageVa, PAGE_SIZE, MmNonCached);
            g_PrrPageVa = NULL;
            g_PrrPagePa = 0ULL;
            g_PrrHwActive = FALSE;
        }
        if (g_SqePoolVa != NULL) {
            MmFreeContiguousMemorySpecifyCache(g_SqePoolVa, SQE_POOL_PAGES * PAGE_SIZE, MmNonCached);
            g_SqePoolVa = NULL;
        }
        if (g_SysPoolVa != NULL) {
            /* Close the teardown window: a racing DIRQL/DPC fence check must
             * fail the NULL test instead of dereferencing the pool we free. */
            g_MemptrsVa = NULL;
            for (ULONG r = 0; r < A740_NR_RINGS; r++) g_RingVa[r] = NULL;
            MmFreeContiguousMemorySpecifyCache((PVOID)g_SysPoolVa, SYS_POOL_PAGES * PAGE_SIZE, MmNonCached);
            g_SysPoolVa = NULL;
        }
        if (g_PreemptSmmuVa != NULL) {
            MmFreeContiguousMemorySpecifyCache((PVOID)g_PreemptSmmuVa, PREEMPT_SMMU_PAGES * PAGE_SIZE, MmNonCached);
            g_PreemptSmmuVa = NULL;
            g_PreemptSmmuPa = 0;
        }
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            if (g_PreemptRecMdl[r] != NULL) {
                /* Must unmap system VA mapped by MmGetSystemAddressForMdlSafe before freeing pages! */
                if (g_PreemptRecVa[r] != NULL) {
                    MmUnmapLockedPages(g_PreemptRecVa[r], g_PreemptRecMdl[r]);
                    g_PreemptRecVa[r] = NULL;
                }
                MmFreePagesFromMdl(g_PreemptRecMdl[r]);
                ExFreePool(g_PreemptRecMdl[r]);
                g_PreemptRecMdl[r] = NULL;
            }
        }
    } else {
        LogPrint("hw: retaining CB0 pools for DMA safety\n");
    }
    if (safeFreeGmu && g_GmuPoolVa != NULL) {
        MmFreeContiguousMemorySpecifyCache(g_GmuPoolVa, GMU_POOL_PAGES * PAGE_SIZE, MmNonCached);
        g_GmuPoolVa = NULL;
    }
    for (ULONG r = 0; r < A740_NR_RINGS; r++) g_RingVa[r] = NULL;
    g_MemptrsVa = NULL; g_PwrupVa = NULL; g_PostambleVa = NULL; g_HfiVa = NULL;
    g_ActiveRings = 1u;
    g_IfpcEnabled = FALSE;

    UnmapIo(&g_Kgsl, SZ_KGSL);     UnmapIo(&g_Gmu, SZ_GMU_CORE);
    UnmapIo(&g_Smmu, SZ_KGSL_SMMU);UnmapIo(&g_Pdc, SZ_GMU_PDC);
    UnmapIo(&g_Rscc, SZ_RSCC);     UnmapIo(&g_CxMisc, SZ_CX_MISC);
    UnmapIo(&g_Gpucc, SZ_GPUCC);   UnmapIo(&g_Gcc, SZ_GCC);
    UnmapIo(&g_Rsc, SZ_APPS_RSC_DRV2); UnmapIo(&g_CmdDb, SZ_CMD_DB);
    UnmapIo(&g_Tsens2, SZ_TSENS2);     UnmapIo(&g_Gicd, SZ_GICD);
    UnmapIo(&g_Llcc0, A740_SZ_LLCC_MMIO);
    UnmapIo(&g_LlccBcast, A740_SZ_LLCC_MMIO);
    UnmapIo(&g_LlccBcastAnd, A740_SZ_LLCC_MMIO);
    g_LlccGpuActive = FALSE;
    g_LlccHtwActive = FALSE;
    g_HwWedged = FALSE;
    KeReleaseMutex(&g_DcvsLock, FALSE);
}

static VOID HwStopLocked(VOID)
{
    HwStopLockedEx(FALSE);
}

static VOID HwDcvsResetStateLocked(VOID);

static BOOLEAN QtbEcatsVerifyLocked(ULONGLONG TestVa, ULONGLONG ExpPa, PULONGLONG OutPa)
{
    volatile UCHAR *qtb = MapIo(PA_GPU_QTB, SZ_GPU_QTB);
    BOOLEAN matched = TRUE;
    /* Under CB0_TCR2 SEP=UPSTREAM (mainline arm-smmu.h), GPU 49-bit TTBR1 addresses
     * (bit 48 = 1, e.g. 0x0001FF8000100000) are sign-extended across bits [63:49] by
     * the GPU->SMMU bridge; QTB ECATS accepts the 64-bit canonical VA directly. */
    ULONGLONG ecatsVa = (TestVa & (1ULL << 48)) ? (TestVa | 0xFFFE000000000000ULL) : TestVa;
    if (OutPa != NULL) *OutPa = 0ULL;
    if (qtb == NULL) return TRUE;
    ULONGLONG qReq = R64(qtb, 0x410u);
    if (qReq != ~0ULL && (qReq & 1ULL) == 0ULL && R64(qtb, 0x448u) == 0ULL) {
        ULONG saved = R32(g_Smmu, CB0_OFF);
        W64(qtb, 0x410u, qReq | 1ULL);
        BOOLEAN halt = FALSE;
        for (ULONG t = 0; t <= 200u; t += 5u) {
            if (R64(qtb, 0x418u) & 1ULL) { halt = TRUE; break; }
            StallUs(5u);
        }
        if (halt) {
            W32(g_Smmu, CB0_OFF, saved & ~0xC0u);
            W64(qtb, 0x430u, 0ULL); W64(qtb, 0x438u, 0x3408ULL);
            W64(qtb, 0x440u, ecatsVa); W64(qtb, 0x448u, 1ULL);
            ULONGLONG qOut = 0, qSt = 0;
            for (ULONG t = 0; t <= 200u; t += 5u) {
                qSt  = R64(qtb, 0x450u);
                qOut = R64(qtb, 0x458u);
                if ((qSt | qOut) & 1ULL) break;
                StallUs(5u);
            }
            W64(qtb, 0x448u, 0ULL);
            W32(g_Smmu, CB0_OFF, saved);
            W64(qtb, 0x410u, qReq);
            if (OutPa != NULL) *OutPa = qOut >> 12;
            matched = ((qOut >> 12) == ExpPa);
            if (!matched) {
                ULONG fsr = R32(g_Smmu, CB0_OFF + 0x058u);
                if (fsr != 0u) W32(g_Smmu, CB0_OFF + 0x058u, fsr);
                LogPrint("hw: QTB ECATS diag va=%llx qSt=%llx qOut=%llx fsr=0x%x\n",
                         ecatsVa, qSt, qOut, fsr);
            }
        } else {
            W64(qtb, 0x410u, qReq);
        }
    }
    UnmapIo(&qtb, SZ_GPU_QTB);
    return matched;
}

static BOOLEAN ProgramCb0Locked(BOOLEAN SplitMode)
{
    ULONG tcr = SplitMode ? A740_SMMU_TCR_SPLIT_39B : A740_SMMU_TCR_LEGACY_39B;
    ULONGLONG ttbr0 = g_DefaultAs->L1Pa | ((ULONGLONG)A740_ASID_KERNEL_CB0 << 48);
    ULONGLONG ttbr1 = SplitMode ? (g_Cb0KernL1Pa | ((ULONGLONG)A740_ASID_KERNEL_CB0 << 48))
                                : ((ULONGLONG)A740_ASID_KERNEL_CB0 << 48);
    /* Mainline arm-smmu-qcom.c: PREFETCH_DEEP (3<<8) | CPRE (1<<1) | CMTLB (1<<0) = 0x303 */
    ULONG actlr = 0x00000303u;

    g_PrrHwActive = FALSE;
    if (g_PrrPagePa != 0ULL) {
        W32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_LADDR, (ULONG)(g_PrrPagePa & 0xFFFFFFFFULL));
        W32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_UADDR, (ULONG)(g_PrrPagePa >> 32));
        ULONG prrLo = R32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_LADDR);
        ULONG prrHi = R32(g_Smmu, ARM_SMMU_GFX_PRR_CFG_UADDR);
        if ((((ULONGLONG)prrHi << 32) | prrLo) == g_PrrPagePa) {
            actlr |= ARM_SMMU_CB_ACTLR_PRR;
            g_PrrHwActive = TRUE;
        }
        LogPrint("hw: SMMU PRR page=0x%llx hwActive=%u cfg=%08x:%08x actlr=0x%08x\n",
                 g_PrrPagePa, g_PrrHwActive ? 1u : 0u, prrHi, prrLo, actlr);
    }

    W32(g_Smmu, 0x0C00u, 0x00020000u); W32(g_Smmu, 0x0C04u, 0x00020000u);
    W32(g_Smmu, CB0_OFF + 0x000u, 0u);
    W32(g_Smmu, CB0_OFF + 0x004u, actlr);
    W32(g_Smmu, 0x1800u, 1u); W32(g_Smmu, 0x1000u, 0x0001F300u);
    W32(g_Smmu, CB0_OFF + 0x010u, A740_SMMU_TCR2_AARCH64_36B);
    W32(g_Smmu, CB0_OFF + 0x030u, tcr);
    W64(g_Smmu, CB0_OFF + 0x020u, ttbr0);
    W64(g_Smmu, CB0_OFF + 0x028u, ttbr1);
    W32(g_Smmu, CB0_OFF + 0x038u, 0x0000FF44u);
    W32(g_Smmu, CB0_OFF + 0x03Cu, 0u);
    W32(g_Smmu, CB0_OFF + 0x058u, R32(g_Smmu, CB0_OFF + 0x058u) & 0xC00001FEu);
    W32(g_Smmu, CB0_OFF + 0x618u, 0u);
    W32(g_Smmu, CB0_OFF + 0x7F0u, 0xFFFFFFFFu);
    if (!PollBit0Clear(g_Smmu, CB0_OFF + 0x7F4u, 1000u)) return FALSE;
    W32(g_Smmu, CB0_OFF + 0x000u, 0x00001167u);
    W32(g_Smmu, 0x0C00u, 0u); W32(g_Smmu, 0x0800u, 0x80000000u);
    W32(g_Smmu, 0x0C04u, 0u); W32(g_Smmu, 0x0804u, 0x80000001u);
    g_Cb0Active = TRUE;
    g_ActiveTtbr0Pa = g_DefaultAs->L1Pa;
    g_ActiveAsid = A740_ASID_KERNEL_CB0;
    return TRUE;
}

static VOID HwReadGicSpiState(ULONG IntId, PULONG En, PULONG Pend, PULONG Act);
static VOID HwReadGicSpiDetail(ULONG IntId, PULONG Ctlr, PULONG Grp, PULONG Prio, PULONG Cfg, PULONGLONG Router);

static BOOLEAN HwStartLocked(VOID)
{
    PUCHAR fwBuf = NULL;
    ULONG sqeLen = 0, sqePayload;
    BOOLEAN ok = FALSE;
    ULONGLONG ecatsPa = 0ULL;

    if (g_HwReady) return TRUE;
    g_CpHalted = FALSE;
    g_Cb0SafeFree = TRUE;
    fwBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, 131072u, A740_POOL_TAG);
    if (fwBuf == NULL) return FALSE;

    if (!BootPowerAndGmuLocked(fwBuf)) goto fail;

    if (!ReadFwPair(L"\\??\\C:\\Windows\\System32\\drivers\\adreno750\\gen70900_sqe.fw",
                    L"\\??\\C:\\Users\\Public\\gen70900_sqe.fw",
                    fwBuf, 131072u, &sqeLen) || sqeLen < 8u || (sqeLen - 4u) > 0x18000u) {
        LogPrint("hw: missing/invalid gen70900_sqe.fw\n");
        goto fail;
    }
    sqePayload = sqeLen - 4u;

    g_SqePoolVa     = AllocContig36(SQE_POOL_PAGES * PAGE_SIZE, &g_SqePoolPa);
    g_SysPoolVa     = (volatile ULONG *)AllocContig36(SYS_POOL_PAGES * PAGE_SIZE, &g_SysPoolPa);
    g_PreemptSmmuVa = (A740_CP_SMMU_INFO *)AllocContig36(PREEMPT_SMMU_PAGES * PAGE_SIZE, &g_PreemptSmmuPa);
    g_Cb0KernL1Va   = (volatile ULONGLONG *)AllocContig36Cached(PAGE_SIZE, &g_Cb0KernL1Pa);
    if (g_PrrPageVa == NULL) {
        g_PrrPageVa = AllocContig36(PAGE_SIZE, &g_PrrPagePa);
        if (g_PrrPageVa != NULL) {
            RtlZeroMemory(g_PrrPageVa, PAGE_SIZE);
            DmbSy();
        }
    }
    if (g_Gicd == NULL) {
        g_Gicd = MapIo(PA_GICD, SZ_GICD);
    }
    if (g_DefaultAs == NULL) {
        g_DefaultAs = HwAsCreate(A740_ASID_KERNEL_CB0, 0u);
    }
    if (!g_SqePoolVa || !g_SysPoolVa || !g_PreemptSmmuVa || !g_Cb0KernL1Va || !g_DefaultAs) goto fail;

    RtlCopyMemory(g_SqePoolVa, fwBuf + 4, sqePayload);
    DmbSy();
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        g_RingVa[r] = g_SysPoolVa + ((SIZE_T)r * 8u * PAGE_SIZE) / 4u;
    }
    g_MemptrsVa   = g_SysPoolVa + (32u * PAGE_SIZE) / 4u;
    g_PwrupVa     = g_SysPoolVa + (33u * PAGE_SIZE) / 4u;
    g_PostambleVa = g_SysPoolVa + (35u * PAGE_SIZE) / 4u;

    /* Allocate 4 x 4192 KiB (1048 pages each) real hardware preemption records (non-contiguous MDLs) */
    BOOLEAN preemptAllocOk = TRUE;
    for (ULONG r = 0; r < A740_NR_RINGS; r++) {
        PHYSICAL_ADDRESS lo = { 0 }, hi, skip = { 0 };
        hi.QuadPart = A740_SMMU_PA_LIMIT;
        g_PreemptRecMdl[r] = MmAllocatePagesForMdlEx(lo, hi, skip, A740_PREEMPT_RECORD_SIZE,
                                                     MmWriteCombined, MM_ALLOCATE_FULLY_REQUIRED);
        if (g_PreemptRecMdl[r] == NULL) {
            preemptAllocOk = FALSE;
            break;
        }
        g_PreemptRecVa[r] = (A740_PREEMPT_RECORD *)MmGetSystemAddressForMdlSafe(
            g_PreemptRecMdl[r], NormalPagePriority | MdlMappingNoExecute);
        if (g_PreemptRecVa[r] == NULL) {
            preemptAllocOk = FALSE;
            break;
        }
        RtlZeroMemory(g_PreemptRecVa[r], A740_PREEMPT_RECORD_SIZE);
    }

    /* Mainline arm-smmu-qcom.c: try Split TTBR1 (kernel global) + TTBR0 (per-process) first */
    g_SplitPagetables = TRUE;
    g_KernVaBase = A740_TTBR1_BASE;
    if (!KernTtbr1MapLocked(A740_OFF_SQE, g_SqePoolPa, SQE_POOL_PAGES, K_ATTR_SQE_RX_GLOBAL) ||
        !KernTtbr1MapLocked(A740_OFF_RING, g_SysPoolPa, 32u, K_ATTR_GPU_RW_GLOBAL) ||
        !KernTtbr1MapLocked(A740_OFF_MEMPTRS, g_SysPoolPa + 32ULL * PAGE_SIZE, 4u, K_ATTR_GPU_RW_GLOBAL) ||
        !KernTtbr1MapLocked(A740_OFF_PREEMPT_SMMU, g_PreemptSmmuPa, PREEMPT_SMMU_PAGES, K_ATTR_GPU_RW_GLOBAL)) {
        goto fail;
    }
    if (preemptAllocOk) {
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            if (!KernTtbr1MapMdlLocked(A740_OFF_PREEMPT_REC_BASE + (ULONGLONG)r * A740_PREEMPT_REC_STRIDE,
                                       g_PreemptRecMdl[r], PREEMPT_REC_PAGES, K_ATTR_GPU_RW_GLOBAL)) {
                preemptAllocOk = FALSE;
                break;
            }
        }
    }

    if (!ProgramCb0Locked(TRUE)) goto fail;

    /* Hardware-verify TTBR1 translation via QTB ECATS; gracefully fall back to legacy TTBR0 if needed */
    if (QtbEcatsVerifyLocked(A740_TTBR1_BASE + A740_OFF_SQE, g_SqePoolPa, &ecatsPa)) {
        g_ActiveRings = (preemptAllocOk && !g_PreemptSelfTestFailed) ? A740_NR_RINGS : 1u;
        LogPrint("hw: QTB ECATS TTBR1 SPLIT MATCH PA=%llx (TCR=0x%08x, per-process TTBR0 active, hw_rings=%u)\n",
                 g_SqePoolPa, A740_SMMU_TCR_SPLIT_39B, g_ActiveRings);
    } else {
        LogPrint("hw: QTB ECATS TTBR1 mismatch (out=%llx exp=%llx), falling back to legacy single-TTBR0\n",
                 ecatsPa, g_SqePoolPa);
        (void)DisableCb0Locked();
        g_SplitPagetables = FALSE;
        g_KernVaBase = 0ULL;
        g_ActiveRings = 1u;
        KeWaitForSingleObject(&g_DefaultAs->Lock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN mapped =
            AsMapRangeLocked(g_DefaultAs, A740_OFF_SQE, NULL, g_SqePoolPa, SQE_POOL_PAGES, K_ATTR_SQE_RX) &&
            AsMapRangeLocked(g_DefaultAs, A740_OFF_RING, NULL, g_SysPoolPa, 32u, K_ATTR_GPU_RW) &&
            AsMapRangeLocked(g_DefaultAs, A740_OFF_MEMPTRS, NULL, g_SysPoolPa + 32ULL * PAGE_SIZE, 4u, K_ATTR_GPU_RW) &&
            AsMapRangeLocked(g_DefaultAs, A740_OFF_PREEMPT_SMMU, NULL, g_PreemptSmmuPa, PREEMPT_SMMU_PAGES, K_ATTR_GPU_RW);
        KeReleaseMutex(&g_DefaultAs->Lock, FALSE);
        if (!mapped || !ProgramCb0Locked(FALSE)) goto fail;
        if (!QtbEcatsVerifyLocked(A740_OFF_SQE, g_SqePoolPa, &ecatsPa)) {
            LogPrint("hw: QTB ECATS legacy mismatch out=%llx exp=%llx\n", ecatsPa, g_SqePoolPa);
            goto fail;
        }
        LogPrint("hw: QTB ECATS legacy MATCH PA=%llx\n", g_SqePoolPa);
    }

    /* Initialize 4 per-ring A740 hardware preemption records + SMMU info blocks (exact mainline a6xx_preempt_hw_init) */
    A740SchedInit(&g_Sched);
    {
        ULONGLONG defTtbr0 = g_DefaultAs->L1Pa | ((ULONGLONG)g_DefaultAs->Asid << 48);
        for (ULONG r = 0; r < A740_NR_RINGS; r++) {
            A740_CP_SMMU_INFO *sinfo = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)r * PAGE_SIZE);
            A740PreemptSmmuInfoInit(sinfo, defTtbr0, 0u);
            if (g_PreemptRecVa[r] != NULL) {
                A740PreemptRecordInit(g_PreemptRecVa[r],
                                      g_KernVaBase + A740_OFF_RING + (ULONGLONG)r * A740_RING_STRIDE_BYTES,
                                      g_KernVaBase + A740_OFF_MEMPTRS + (MEMPTRS_RING(r) + MEMPTRS_OFF_RPTR) * 4ULL,
                                      g_KernVaBase + A740_OFF_MEMPTRS + (MEMPTRS_RING(r) + MEMPTRS_OFF_BV_RPTR) * 4ULL,
                                      0ULL);
            }
        }
    }
    DmbSy();

    {
        BOOLEAN wasPreemptDisabled = g_PreemptSelfTestFailed;
        if (!ProgramA740AndStartCpLocked(fwBuf)) {
            if (!wasPreemptDisabled && g_PreemptSelfTestFailed) {
                /* Preemption self-test failed: cleanly reset GMU+CP preserving user AS and retry in single-ring mode */
                HwStopLockedEx(TRUE);
                ExFreePoolWithTag(fwBuf, A740_POOL_TAG);
                return HwStartLocked();
            }
            goto fail;
        }
    }

    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    InterlockedExchange(&g_HwTeardown, 0);
    g_HwReady = TRUE;
    g_HwEverStarted = TRUE;
    g_HwWedged = FALSE;
    InterlockedExchange(&g_FenceIrqArmed, 0);
    DsbSy();
    /* On-demand one-shot fence IRQ: arm ONLY CP_SW + fatal RBBM errors at boot;
     * BIT(20) CP_CACHE_FLUSH_TS is armed on-demand when a thread sleeps in HwWaitFenceEx
     * and immediately disarmed in HwIsr before GICv3 EOI so high-frequency submits never
     * trip Windows ARM64 HAL level-IRQ storm protection on GIC_SPI 300. */
    KgslW32(0x0037u, 0xFFFFFFFFu);
    DsbSy();
    (void)KgslR32(0x0201u);
    KgslW32(0x0038u, A740_RBBM_INT_CP_SW |
                     (1u << 1) | (1u << 9) | (1u << 23) | (1u << 24) | (1u << 28) | (1u << 29));
    DsbSy();
    (void)KgslR32(0x0038u);
    HwDcvsResetStateLocked();
    KeReleaseMutex(&g_DcvsLock, FALSE);
    ok = TRUE;
    {
        ULONG g300En = 0, g300P = 0, g300A = 0, gCtlr = 0, gGrp = 0, gPrio = 0, gCfg = 0;
        ULONGLONG gRouter = 0ULL;
        HwReadGicSpiState(A740_GIC_INTID_GPU, &g300En, &g300P, &g300A);
        HwReadGicSpiDetail(A740_GIC_INTID_GPU, &gCtlr, &gGrp, &gPrio, &gCfg, &gRouter);
        LogPrint("hw: Adreno 750 READY (CHIP_ID=%llx CB0(%s)+CB2+GMU+SQE+ZAP hw_rings=%u preempt=4x3572KB rt=%u max=%lluMHz prr=%u ifpc=%u llcc=%u/%u gic300=%u/%u/%u ctlr=0x%x grp=%u prio=0x%02x cfg=%u router=0x%llx)\n",
                 A740_CHIP_ID, g_SplitPagetables ? "split-TTBR0/TTBR1" : "legacy-TTBR0",
                 g_ActiveRings, g_HasRayTracing ? 1u : 0u, g_Sm8650MaxFreqHz / 1000000ULL,
                 g_PrrHwActive ? 1u : 0u, g_IfpcEnabled ? 1u : 0u,
                 g_LlccGpuActive ? 1u : 0u, g_LlccHtwActive ? 1u : 0u,
                 g300En, g300P, g300A, gCtlr, gGrp, gPrio, gCfg, gRouter);
    }

fail:
    if (!ok) HwStopLocked();
    ExFreePoolWithTag(fwBuf, A740_POOL_TAG);
    return ok;
}

static DXGKRNL_INTERFACE g_DxgkSync;
static BOOLEAN           g_DxgkSyncValid = FALSE;
static volatile LONG     g_KeepaliveRef = 0;

VOID HwBindInterruptLock(PDXGKRNL_INTERFACE Dxgk)
{
    if (Dxgk != NULL) {
        RtlCopyMemory(&g_DxgkSync, Dxgk, sizeof(g_DxgkSync));
        g_DxgkSyncValid = (g_DxgkSync.DxgkCbSynchronizeExecution != NULL);
    } else {
        g_DxgkSyncValid = FALSE;
    }
}

static BOOLEAN HwKeepaliveSyncCb(PVOID Context)
{
    BOOLEAN on = *(const BOOLEAN *)Context;
    if (g_HwTeardown || g_Gmu == NULL) {
        return TRUE;
    }
    if (on) {
        if (++g_KeepaliveRef == 1) {
            GmuDwW32(0x1F8C3u, 1u);
            DmbSy();
        }
    } else {
        if (g_KeepaliveRef > 0 && --g_KeepaliveRef == 0) {
            GmuDwW32(0x1F8C3u, 0u);
            DmbSy();
        }
    }
    return TRUE;
}

static VOID HwKeepaliveRefUpdate(BOOLEAN On)
{
    BOOLEAN onCopy = On;
    BOOLEAN syncRet = FALSE;
    if (g_DxgkSyncValid && g_DxgkSync.DxgkCbSynchronizeExecution != NULL &&
        KeGetCurrentIrql() < DISPATCH_LEVEL) {
        NTSTATUS st = g_DxgkSync.DxgkCbSynchronizeExecution(
            g_DxgkSync.DeviceHandle, HwKeepaliveSyncCb, &onCopy, 0u, &syncRet);
        if (!NT_SUCCESS(st)) {
            (void)HwKeepaliveSyncCb(&onCopy);
        }
    } else {
        (void)HwKeepaliveSyncCb(&onCopy);
    }
}

/* Public API */
static VOID HwDcvsThreadStart(VOID);
static VOID HwDcvsThreadStop(VOID);

VOID HwInit(VOID)
{
    KeInitializeMutex(&g_HwLock, 0);
    KeInitializeMutex(&g_DcvsLock, 0);
    KeInitializeMutex(&g_TlbLock, 0);
    KeInitializeSpinLock(&g_HwAsidLock);
    A740AsidPoolInit(&g_HwAsidPool);
    RtlZeroMemory(g_HwExtAsidBitmap, sizeof(g_HwExtAsidBitmap));
    g_HwNextCtxSeqno = 0;
    g_HwAsidPoolInit = TRUE;
    KeInitializeSpinLock(&g_FenceWaiterLock);
    InitializeListHead(&g_FenceWaiterList);
    g_FenceEventInit = TRUE;
    g_LastCheckedIrqCount = 0u;
    KeInitializeEvent(&g_DcvsStopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&g_DcvsWakeEvent, SynchronizationEvent, FALSE);
    g_DcvsWakeBoostPending = 0;
    g_DcvsStopInit = TRUE;
    g_DcvsThread = NULL;
    g_HwReady = FALSE; g_HwWedged = FALSE; g_FaultCount = 0;
    g_SuspendCount = 0;
    RtlZeroMemory(&g_LastFaultInfo, sizeof(g_LastFaultInfo));
    g_Cb0Active = FALSE; g_Cb2Active = FALSE; g_OobHeld = FALSE; g_ZapLoaded = FALSE;
    g_CpHalted = FALSE; g_Cb0SafeFree = TRUE;
    g_SplitPagetables = TRUE; g_KernVaBase = A740_TTBR1_BASE;
    g_ActiveTtbr0Pa = 0ULL; g_ActiveAsid = 0u;
    g_IrqCount = 0; g_IsrEntries = 0; g_FenceIrqCount = 0; g_FenceWaiters = 0; g_LastRbbmFault = 0;
    g_HwTeardown = 0; g_HwIsrActive = 0;
    g_FenceIrqArmed = 0; g_FenceIrqArmCount = 0;
    g_KeepaliveRef = 0;
}

/* Strictly read-only SM8550 GIC-600 Distributor state reader (never writes GICD!) */
static VOID HwReadGicSpiState(ULONG IntId, PULONG En, PULONG Pend, PULONG Act)
{
    ULONG reg, bit;
    if (En)   *En = 0u;
    if (Pend) *Pend = 0u;
    if (Act)  *Act = 0u;
    if (g_Gicd == NULL || IntId >= 1020u) return;
    reg = IntId >> 5;
    bit = IntId & 31u;
    if (En)   *En   = (R32(g_Gicd, 0x0100u + reg * 4u) >> bit) & 1u; /* GICD_ISENABLER */
    if (Pend) *Pend = (R32(g_Gicd, 0x0200u + reg * 4u) >> bit) & 1u; /* GICD_ISPENDR   */
    if (Act)  *Act  = (R32(g_Gicd, 0x0300u + reg * 4u) >> bit) & 1u; /* GICD_ISACTIVER */
}

static VOID HwReadGicSpiDetail(ULONG IntId, PULONG Ctlr, PULONG Grp, PULONG Prio, PULONG Cfg, PULONGLONG Router)
{
    if (Ctlr)   *Ctlr = 0u;
    if (Grp)    *Grp = 0u;
    if (Prio)   *Prio = 0u;
    if (Cfg)    *Cfg = 0u;
    if (Router) *Router = 0ULL;
    if (g_Gicd == NULL || IntId >= 1020u) return;
    if (Ctlr)   *Ctlr = R32(g_Gicd, 0x0000u);
    if (Grp)    *Grp  = (R32(g_Gicd, 0x0080u + (IntId >> 5) * 4u) >> (IntId & 31u)) & 1u;
    if (Prio)   *Prio = (R32(g_Gicd, 0x0400u + (IntId & ~3u)) >> ((IntId & 3u) * 8u)) & 0xFFu;
    if (Cfg)    *Cfg  = (R32(g_Gicd, 0x0C00u + (IntId >> 4) * 4u) >> ((IntId & 15u) * 2u)) & 3u;
    if (Router && IntId >= 32u) {
        ULONG lo = R32(g_Gicd, 0x6000u + IntId * 8u);
        ULONG hi = R32(g_Gicd, 0x6000u + IntId * 8u + 4u);
        *Router = ((ULONGLONG)hi << 32) | (ULONGLONG)lo;
    }
}

static volatile LONG g_LastTimeoutCpInt = 0;

/* Mainline Linux a6xx_irq() equivalent: GIC_SPI 300 (GSIV 0x14C) RBBM interrupt handler (DIRQL)
 * Register dword offsets verified against Linux mainline drivers/gpu/drm/msm/registers/adreno/a6xx.xml:
 *   REG_A6XX_RBBM_INT_CLEAR_CMD         = 0x0037
 *   REG_A6XX_RBBM_INT_0_MASK            = 0x0038
 *   REG_A6XX_RBBM_INT_0_STATUS          = 0x0201
 *   REG_A6XX_GMU_GMU_PWR_COL_KEEPALIVE  = 0x1F8C3
 *   REG_A6XX_GMU_AO_AHB_FENCE_CTRL      = 0x23B10
 */
#define A740_RBBM_INT_FENCE_BITS  (1u << 20) /* CP_CACHE_FLUSH_TS (fired by EVENT_WRITE_TS 0x88000031) */
#define A740_RBBM_INT_ERROR_BITS  ((1u << 1) | (1u << 9) | (1u << 23) | (1u << 24) | \
                                   (1u << 28) | (1u << 29))
#define A740_RBBM_INT_BASE_MASK   (A740_RBBM_INT_CP_SW | A740_RBBM_INT_ERROR_BITS)
#define A740_RBBM_INT_ACTIVE_MASK (A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_BASE_MASK)

static VOID HwPreemptTriggerDirql(VOID);
static BOOLEAN HwAnyOtherRingPendingDirql(VOID);
static ULONG HwPickNextRingDirql(VOID);

/* DIRQL-only one-shot arming of BIT(20) CP_CACHE_FLUSH_TS */
static VOID HwArmFenceIrqDirql(VOID)
{
    if (g_HwTeardown || !g_HwReady || g_HwWedged || g_Kgsl == NULL) {
        return;
    }
    if (InterlockedCompareExchange(&g_FenceIrqArmed, 0, 0) == 0) {
        KgslW32(0x0037u, A740_RBBM_INT_FENCE_BITS);
        DsbSy();
        (void)KgslR32(0x0201u);
        KgslW32(0x0038u, A740_RBBM_INT_ACTIVE_MASK);
        DsbSy();
        (void)KgslR32(0x0038u);
        InterlockedExchange(&g_FenceIrqArmed, 1);
        InterlockedIncrement(&g_FenceIrqArmCount);
    }
    /* Close lost-IRQ race: if g_CurRing drained right before 0x0037 cleared BIT(20),
     * trigger preemption immediately so waiting secondary rings never starve. */
    if (g_ActiveRings > 1u &&
        InterlockedCompareExchange(&g_PreemptState, 0, 0) == A740_PREEMPT_NONE &&
        HwPickNextRingDirql() != g_CurRing) {
        HwPreemptTriggerDirql();
    }
}

/* DIRQL-serialized one-shot arming of BIT(20) CP_CACHE_FLUSH_TS for sleeping fence waiters
 * and stranded secondary rings (prevents 4-ring preemption + one-shot IRQ starvation). */
static BOOLEAN HwArmFenceIrqSyncCb(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    if (g_HwTeardown || !g_HwReady || g_HwWedged || g_Kgsl == NULL) {
        return TRUE;
    }
    if (HwAnyOtherRingPendingDirql()) {
        HwPreemptTriggerDirql();
    }
    HwArmFenceIrqDirql();
    return TRUE;
}

static VOID HwArmFenceIrq(VOID)
{
    if (g_HwTeardown || !g_HwReady || g_HwWedged || g_Kgsl == NULL || KeGetCurrentIrql() > DISPATCH_LEVEL) {
        return;
    }
    if (g_DxgkSyncValid && g_DxgkSync.DxgkCbSynchronizeExecution != NULL) {
        BOOLEAN syncRet = FALSE;
        NTSTATUS st = g_DxgkSync.DxgkCbSynchronizeExecution(
            g_DxgkSync.DeviceHandle, HwArmFenceIrqSyncCb, NULL, 0u, &syncRet);
        if (!NT_SUCCESS(st) && KeGetCurrentIrql() == PASSIVE_LEVEL) {
            (void)HwArmFenceIrqSyncCb(NULL);
        }
    } else if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        (void)HwArmFenceIrqSyncCb(NULL);
    }
}

VOID HwArmFenceIrqPublic(VOID)
{
    HwArmFenceIrq();
}

/* DIRQL-safe fenced register write (exact mainline a6xx_fenced_write) */
static VOID HwFencedWriteDirql(ULONG RegDw, ULONG Val, ULONG Mask)
{
    KgslW32(RegDw, Val);
    DmbSy();
    if (g_Gmu == NULL || !g_IfpcEnabled) return;
    for (ULONG i = 0; i < 64u; i++) {
        if ((GmuDwR32(0x23B13u) & Mask) == 0u) return;
        KeStallExecutionProcessor(5u);
        KgslW32(RegDw, Val);
        DmbSy();
    }
}

static VOID HwPreemptKeepaliveDirql(BOOLEAN On)
{
    if (g_Gmu != NULL && g_IfpcEnabled) {
        GmuDwW32(REG_A6XX_GMU_PWR_COL_PREEMPT_KEEPALIVE, On ? 1u : 0u);
        DmbSy();
    }
}

/* Check whether ring r has genuinely unfinished GPU submits (never switch into a drained ring). */
static BOOLEAN HwRingHasPendingDirql(ULONG r)
{
    if (g_HwTeardown || g_MemptrsVa == NULL) {
        return FALSE;
    }
    ULONG done = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
    if ((LONG)(done - g_RingSubmittedFence[r]) >= 0) {
        return FALSE;
    }
    if (r == g_CurRing) {
        return (g_RingWptr[r] != (KgslR32(0x0806u) & KGSL_RING_MASK));
    }
    if (g_PreemptRecVa[r] != NULL) {
        ULONG recRptr = *(volatile const uint32_t *)&g_PreemptRecVa[r]->rptr & KGSL_RING_MASK;
        if (recRptr == g_RingWptr[r]) {
            return FALSE;
        }
    }
    return TRUE;
}

/* Exact mainline a6xx_preempt.h: get_next_ring() (DIRQL-safe) */
static ULONG HwPickNextRingDirql(VOID)
{
    if (g_ActiveRings <= 1u || g_MemptrsVa == NULL) return 0u;
    for (ULONG r = 0; r < g_ActiveRings; r++) {
        if (HwRingHasPendingDirql(r)) {
            return r;
        }
    }
    return g_CurRing;
}

static VOID HwPreemptIrqDirql(VOID);

/* Complete a context switch that is already latched as CP_SW in RBBM_INT_0_STATUS.
 * The latch is the same completion evidence HwIsr acts on, so this does not race an
 * in-flight switch (CNTL.STOP must also be clear). It keeps preemption working when
 * GIC SPI 300 stops being delivered to the CPU (pending=1 but no ISR entry). */
static BOOLEAN HwPreemptTryCompleteLatchedDirql(VOID)
{
    if ((KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL) & A7XX_CP_CTX_SW_CNTL_STOP) != 0u ||
        (KgslR32(0x0201u) & A740_RBBM_INT_CP_SW) == 0u) {
        return FALSE;
    }
    KgslW32(0x0037u, A740_RBBM_INT_CP_SW);
    DsbSy();
    (void)KgslR32(0x0201u);
    HwPreemptIrqDirql();
    return TRUE;
}

/* Emergency fallback reconcile. The 50 ms guard is only needed when the CP_SW latch is
 * not visible; a latched CP_SW is serviced immediately so a lost GPU IRQ does not turn
 * every ring switch into a 50 ms fence stall. */
static VOID HwPreemptReconcileDirql(VOID)
{
    LONG st = InterlockedCompareExchange(&g_PreemptState, 0, 0);
    if (g_ActiveRings > 1u && st == A740_PREEMPT_TRIGGERED) {
        ULONG cntl;
        LONGLONG now;
        LONGLONG trig;
        if (HwPreemptTryCompleteLatchedDirql()) {
            return;
        }
        cntl = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
        now = KeQueryPerformanceCounter(NULL).QuadPart;
        trig = InterlockedCompareExchange64(&g_PreemptTriggerQpc, 0, 0);
        if (A740CanReconcilePreempt((int)st, cntl,
                                    (uint64_t)(now > 0 ? now : 0),
                                    (uint64_t)(trig > 0 ? trig : 0),
                                    (uint64_t)(g_PreemptGuardTicks > 0 ? g_PreemptGuardTicks : 0))) {
            KgslW32(0x0037u, A740_RBBM_INT_CP_SW);
            DsbSy();
            (void)KgslR32(0x0201u);
            HwPreemptIrqDirql();
        }
    }
}

/* Exact mainline a6xx_preempt.c: a6xx_preempt_trigger() (called at DIRQL or under SynchronizeExecution) */
static VOID HwPreemptTriggerDirql(VOID)
{
    ULONG next;
    ULONG cntl;
    ULONGLONG smmuIova, recIova;
    A740_CP_SMMU_INFO *sinfo;
    A740_PREEMPT_RECORD *rec;

    if (g_HwTeardown || g_ActiveRings <= 1u || !g_HwReady || g_HwWedged ||
        g_PreemptSmmuVa == NULL || g_MemptrsVa == NULL) {
        return;
    }
    HwPreemptReconcileDirql();
    if (InterlockedCompareExchange(&g_PreemptState, A740_PREEMPT_START, A740_PREEMPT_NONE) != A740_PREEMPT_NONE) {
        return; /* Preemption already in flight */
    }

    next = HwPickNextRingDirql();
    if (next == g_CurRing) {
        if (g_RingRestoreWptr[g_CurRing]) {
            HwFencedWriteDirql(0x0807u, g_RingWptr[g_CurRing], 1u);
            g_RingRestoreWptr[g_CurRing] = FALSE;
        }
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
        return;
    }

    sinfo = (A740_CP_SMMU_INFO *)((PUCHAR)g_PreemptSmmuVa + (SIZE_T)next * PAGE_SIZE);
    rec = g_PreemptRecVa[next];
    if (rec == NULL) {
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
        return;
    }
    {
        /* Exact mainline a6xx_preempt.c:236-243: restore GPU-executed memptrs->ttbr0 & context_idr! */
        ULONGLONG ringTtbr0 = ((ULONGLONG)g_MemptrsVa[MEMPTRS_RING(next) + MEMPTRS_OFF_TTBR0_LO + 1u] << 32) |
                              (ULONGLONG)g_MemptrsVa[MEMPTRS_RING(next) + MEMPTRS_OFF_TTBR0_LO];
        ULONG ringCtxIdr    = g_MemptrsVa[MEMPTRS_RING(next) + MEMPTRS_OFF_TTBR0_LO + 2u];
        if (ringTtbr0 == 0ULL) {
            ringTtbr0 = g_RingTtbr0Pa[next] | ((ULONGLONG)g_RingAsid[next] << 48);
        }
        sinfo->ttbr0 = ringTtbr0;
        sinfo->context_idr = ringCtxIdr;
    }
    rec->wptr = g_RingWptr[next];
    g_RingRestoreWptr[next] = FALSE;
    DmbSy();

    HwPreemptKeepaliveDirql(TRUE);

    smmuIova = g_KernVaBase + A740_OFF_PREEMPT_SMMU + (ULONGLONG)next * PAGE_SIZE;
    recIova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + (ULONGLONG)next * A740_PREEMPT_REC_STRIDE;

    HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_LO, (ULONG)smmuIova, 2u);
    HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_SMMU_INFO_HI, (ULONG)(smmuIova >> 32), 2u);
    HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_LO, (ULONG)recIova, 2u);
    HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_HI, (ULONG)(recIova >> 32), 2u);

    /* Clear any stale CP_SW before arming STOP so HwIsr only observes this switch */
    KgslW32(0x0037u, A740_RBBM_INT_CP_SW);
    DsbSy();
    (void)KgslR32(0x0201u);

    {
        LARGE_INTEGER pf = { 0 }, pnow = KeQueryPerformanceCounter(&pf);
        if (pf.QuadPart > 0 && g_PreemptGuardTicks == 0) {
            g_PreemptGuardTicks = (pf.QuadPart * 50LL) / 1000LL; /* 50 ms guard */
        }
        InterlockedExchange64(&g_PreemptTriggerQpc, pnow.QuadPart);
    }

    g_NextRing = next;
    InterlockedExchange(&g_PreemptState, A740_PREEMPT_TRIGGERED);

    /* Clean ring-level preemption (LEVEL_RING | STOP): switches cleanly at CP_CONTEXT_SWITCH_YIELD
     * boundaries without corrupting mid-bin GMEM/BV state (no NON_PRIV_SAVE_ADDR needed). */
    cntl = A7XX_CP_CTX_SW_CNTL_LEVEL_RING | A7XX_CP_CTX_SW_CNTL_STOP;
    HwFencedWriteDirql(REG_A7XX_CP_CONTEXT_SWITCH_CNTL, cntl, 2u);
}

/* Exact mainline a6xx_preempt.c: a6xx_preempt_irq() (DIRQL on A6XX_RBBM_INT_0_MASK_CP_SW) */
static VOID HwPreemptIrqDirql(VOID)
{
    ULONG st;
    if (InterlockedCompareExchange(&g_PreemptState, A740_PREEMPT_PENDING, A740_PREEMPT_TRIGGERED) != A740_PREEMPT_TRIGGERED) {
        return;
    }
    st = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
    if ((st & A7XX_CP_CTX_SW_CNTL_STOP) != 0u) {
        InterlockedExchange(&g_PreemptState, A740_PREEMPT_FAULTED);
        InterlockedIncrement(&g_PreemptFaults);
        g_PendingErrStatus |= A740_RBBM_INT_CP_SW;
        g_HwWedged = TRUE;
        HwPreemptKeepaliveDirql(FALSE);
        return;
    }

    g_CurRing = g_NextRing;
    InterlockedIncrement(&g_PreemptCount);
    if (g_RingRestoreWptr[g_CurRing]) {
        HwFencedWriteDirql(0x0807u, g_RingWptr[g_CurRing], 1u);
        g_RingRestoreWptr[g_CurRing] = FALSE;
    }
    InterlockedExchange(&g_PreemptState, A740_PREEMPT_NONE);
    HwPreemptKeepaliveDirql(FALSE);

    /* Retrigger if an even higher-priority ring became runnable while switch was in flight,
     * and keep one-shot fence IRQ armed if a lower-priority ring still awaits resumption. */
    HwPreemptTriggerDirql();
    if (HwAnyOtherRingPendingDirql()) {
        HwArmFenceIrqDirql();
    }
}

/* Fast zero-MMIO check: does any ring other than g_CurRing have pending work, or is a preempt active? */
static BOOLEAN HwAnyOtherRingPendingDirql(VOID)
{
    if (g_HwTeardown || g_ActiveRings <= 1u || g_MemptrsVa == NULL) {
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_PreemptState, 0, 0) != A740_PREEMPT_NONE) {
        return TRUE;
    }
    if (g_RingRestoreWptr[g_CurRing]) {
        return TRUE;
    }
    for (ULONG r = 0u; r < g_ActiveRings; r++) {
        if (r == g_CurRing) {
            continue;
        }
        if (HwRingHasPendingDirql(r)) {
            return TRUE;
        }
    }
    return FALSE;
}

BOOLEAN HwIsr(PBOOLEAN QueueDpc)
{
    ULONG status, mask;

    if (QueueDpc != NULL) {
        *QueueDpc = FALSE;
    }
    if (g_HwTeardown || !g_HwReady || g_Kgsl == NULL || g_Gmu == NULL) {
        return FALSE;
    }
    InterlockedIncrement(&g_HwIsrActive);
    if (InterlockedCompareExchange(&g_HwTeardown, 0, 0) != 0) {
        InterlockedDecrement(&g_HwIsrActive);
        return FALSE;
    }
    InterlockedIncrement(&g_IsrEntries);

    if (g_IfpcEnabled) {
        if (++g_KeepaliveRef == 1) {
            GmuDwW32(0x1F8C3u, 1u);
            DmbSy();
        }
        for (ULONG t = 0; t < 200u; t++) {
            if (GmuDwR32(0x23B10u) == 0u) {
                break;
            }
            KeStallExecutionProcessor(1u);
        }
    }

    /* On-demand one-shot fence IRQ handler:
     * When BIT(20) CP_CACHE_FLUSH_TS fires, IMMEDIATELY mask BIT(20) back to BASE_MASK
     * BEFORE clearing RBBM_INT_CLEAR_CMD and returning to GICv3 EOI. This guarantees
     * SPI 300 is strictly LOW at EOI (eliminating back-to-back level-high interrupt storms
     * that trip Windows ARM64 HAL GICD_ICENABLER storm protection), while HwDpc wakes all
     * sleeping waiters so any still-pending waiter cleanly re-arms BIT(20) at PASSIVE_LEVEL. */
    mask = KgslR32(0x0038u);
    status = KgslR32(0x0201u); /* REG_A6XX_RBBM_INT_0_STATUS */
    if (status != 0u && status != 0xFFFFFFFFu) {
        BOOLEAN sawFence = FALSE;
        for (ULONG pass = 0u; pass < 8u && status != 0u && status != 0xFFFFFFFFu; pass++) {
            if (status & A740_RBBM_INT_FENCE_BITS) {
                sawFence = TRUE;
                /* One-shot disarm BIT(20) BEFORE clearing 0x0037 so a follow-up submit cannot
                 * re-assert SPI 300 while we are clearing/EOI-ing! */
                mask &= ~A740_RBBM_INT_FENCE_BITS;
                KgslW32(0x0038u, mask);
                InterlockedExchange(&g_FenceIrqArmed, 0);
            }
            KgslW32(0x0037u, status); /* REG_A6XX_RBBM_INT_CLEAR_CMD */
            DsbSy();

            if (pass == 0u) {
                InterlockedIncrement(&g_IrqCount);
            }
            if (status & A740_RBBM_INT_ERROR_BITS) {
                g_LastRbbmFault = status;
                g_PendingErrStatus |= (status & A740_RBBM_INT_ERROR_BITS);
                InterlockedIncrement(&g_ErrIrqCount);
                if (QueueDpc != NULL) *QueueDpc = TRUE;
            }
            if (status & A740_RBBM_INT_CP_SW) {
                HwPreemptIrqDirql();
            }
            if (status & A740_RBBM_INT_FENCE_BITS) {
                InterlockedIncrement(&g_FenceIrqCount);
                if (HwAnyOtherRingPendingDirql()) {
                    HwPreemptTriggerDirql();
                }
            }
            /* Re-read AFTER preemption work to ensure all enabled bits are LOW before GIC EOI */
            status = KgslR32(0x0201u);
            if ((status & mask) == 0u) {
                break;
            }
        }
        /* Mask noisy sticky error bits while keeping CP_SW active */
        if (status != 0xFFFFFFFFu &&
            ((status & mask) & ~(A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_CP_SW)) != 0u) {
            mask &= (A740_RBBM_INT_FENCE_BITS | A740_RBBM_INT_CP_SW);
            KgslW32(0x0038u, mask);
            KgslW32(0x0037u, status);
            DsbSy();
            (void)KgslR32(0x0201u);
        }
        DmbSy();
        if (QueueDpc != NULL && (sawFence || InterlockedCompareExchange(&g_FenceWaiters, 0, 0) > 0)) {
            *QueueDpc = TRUE;
        }
    }

    if (g_IfpcEnabled && g_KeepaliveRef > 0 && --g_KeepaliveRef == 0) {
        GmuDwW32(0x1F8C3u, 0u);
        DsbSy();
    }
    /* Match mainline Linux a6xx_irq() (always returns IRQ_HANDLED): GSIV 0x14C (GIC_SPI 300)
     * is Exclusive to Adreno 740 RBBM; returning FALSE on a raced/spurious status==0 wake
     * causes Windows ARM64 HAL to permanently disable SPI 300 in GICD_ICENABLER! */
    if (QueueDpc != NULL && InterlockedCompareExchange(&g_HwTeardown, 0, 0) != 0) {
        *QueueDpc = FALSE;
    }
    InterlockedDecrement(&g_HwIsrActive);
    return TRUE;
}

static BOOLEAN HwIsFenceDone(ULONG Fence)
{
    ULONG r;
    if (Fence == 0u) return TRUE;
    if (g_HwTeardown || !g_HwReady || g_MemptrsVa == NULL) return FALSE;
    DmbSy();
    if (g_ActiveRings <= 1u) {
        return (LONG)(g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR] - Fence) >= 0;
    }
    /* Check exact owning ring first (fast path: DWM ring 0 unblocks even if game ring 2 is busy!) */
    r = g_FenceToRing[Fence & 1023u];
    if (r < g_ActiveRings) {
        if ((LONG)(g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] - Fence) >= 0) {
            return TRUE;
        }
        /* If ring has no pending fence >= Fence (e.g. Fence wrapped >1024 ago), fall back to global min */
        if ((LONG)(g_RingSubmittedFence[r] - Fence) < 0) {
            return (LONG)(HwCompletedFence() - Fence) >= 0;
        }
        return FALSE;
    }
    return (LONG)(HwCompletedFence() - Fence) >= 0;
}

static VOID HwWakeFenceWaiters(BOOLEAN WakeAll)
{
    KLOCK_QUEUE_HANDLE lq;
    BOOLEAN hasPending = FALSE;

    if (g_HwTeardown || !g_FenceEventInit) {
        return;
    }
    KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
    for (PLIST_ENTRY e = g_FenceWaiterList.Flink; e != &g_FenceWaiterList; e = e->Flink) {
        A740_FENCE_WAITER *w = CONTAINING_RECORD(e, A740_FENCE_WAITER, Link);
        if (WakeAll || HwIsFenceDone(w->TargetFence)) {
            KeSetEvent(&w->Event, IO_VIDEO_INCREMENT, FALSE);
        } else {
            hasPending = TRUE;
        }
    }
    KeReleaseInStackQueuedSpinLock(&lq);

    if (!WakeAll && (hasPending || (g_ActiveRings > 1u && HwAnyOtherRingPendingDirql()))) {
        HwArmFenceIrq();
        /* Close the narrow window where a waiter's fence retired right before HwArmFenceIrq()
         * cleared stale BIT(20): re-scan satisfied waiters once after arming BIT(20). */
        if (hasPending) {
            KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
            for (PLIST_ENTRY e = g_FenceWaiterList.Flink; e != &g_FenceWaiterList; e = e->Flink) {
                A740_FENCE_WAITER *w = CONTAINING_RECORD(e, A740_FENCE_WAITER, Link);
                if (HwIsFenceDone(w->TargetFence)) {
                    KeSetEvent(&w->Event, IO_VIDEO_INCREMENT, FALSE);
                }
            }
            KeReleaseInStackQueuedSpinLock(&lq);
        }
    }
}

VOID HwDpc(VOID)
{
    /* Wake ONLY satisfied waiters (eliminating thundering-herd WakeAll storms); if unsatisfied
     * waiters or another pending ring remain, HwWakeFenceWaiters re-arms BIT(20) once cleanly. */
    if (g_HwTeardown || !g_HwReady) {
        return;
    }
    HwWakeFenceWaiters(FALSE);
    DdiTrackPollCompletion(FALSE);
}

ULONG HwIrqCount(VOID)
{
    return (ULONG)InterlockedCompareExchange(&g_IrqCount, 0, 0);
}

VOID HwGetPreemptStats(PULONG OutCount, PULONG OutFaults)
{
    if (OutCount != NULL) {
        *OutCount = (ULONG)InterlockedCompareExchange(&g_PreemptCount, 0, 0);
    }
    if (OutFaults != NULL) {
        *OutFaults = (ULONG)InterlockedCompareExchange(&g_PreemptFaults, 0, 0);
    }
}

/* Mainline Linux a6xx_gpu_busy() equivalent: GMU_CX_GMU_POWER_COUNTER_XOCLK_0 (19.2 MHz) */
ULONGLONG HwReadGpuBusyCycles(VOID)
{
    if (g_HwReady && g_Gmu != NULL) {
        ULONG hi0, lo, hi1;
        do {
            hi0 = GmuDwR32(0x1F845u);
            lo  = GmuDwR32(0x1F844u);
            hi1 = GmuDwR32(0x1F845u);
        } while (hi0 != hi1);
        return ((ULONGLONG)hi0 << 32) | lo;
    }
    return 0ULL;
}

BOOLEAN HwStart(VOID)
{
    BOOLEAN ok;
    if (g_HwReady) return TRUE;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    ok = HwStartLocked();
    KeReleaseMutex(&g_HwLock, FALSE);
    if (ok) {
        HwDcvsThreadStart();
    }
    return ok;
}

VOID HwTeardownBegin(VOID)
{
    InterlockedExchange(&g_HwTeardown, 1);
}

BOOLEAN HwTeardownInProgress(VOID)
{
    return (InterlockedCompareExchange(&g_HwTeardown, 0, 0) != 0) ? TRUE : FALSE;
}

VOID HwHaltForCleanup(VOID)
{
    HwTeardownBegin();
    DdiTrackPollCompletion(TRUE);
    HwDcvsThreadStop();
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (g_HwReady || g_Cb0Active) {
        HaltCpLocked();
        g_HwReady = FALSE;
        (void)DisableCb0Locked();
    }
    KeReleaseMutex(&g_HwLock, FALSE);
}

VOID HwStop(VOID)
{
    HwTeardownBegin();
    DdiTrackPollCompletion(TRUE);
    HwDcvsThreadStop();
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    HwStopLocked();
    KeReleaseMutex(&g_HwLock, FALSE);
}

VOID HwPrepareHibernate(VOID)
{
    DdiTrackPollCompletion(TRUE);
    HwDcvsThreadStop();
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (g_HwReady || g_Cb0Active || g_Cb2Active || g_Gmu != NULL) {
        HwStopLockedEx(TRUE);
    }
    g_HwHibernated = TRUE;
    KeReleaseMutex(&g_HwLock, FALSE);
    LogPrint("hw: prepared for S4 hibernate (TTBR0 pagetables & g_DefaultAs preserved)\n");
}

BOOLEAN HwNeedsColdReinit(VOID)
{
    if (g_HwHibernated) {
        return TRUE;
    }
    if (!g_HwEverStarted) {
        return FALSE;
    }
    if (!g_HwReady) {
        return TRUE;
    }
    if (g_Gcc == NULL || g_Gpucc == NULL || !CxAxiGateOpen()) {
        return TRUE;
    }
    if (g_Gmu != NULL && R32(g_Gmu, GMU_CM3_SYSRESET) == 1u) {
        return TRUE;
    }
    if (g_Smmu != NULL && (R32(g_Smmu, CB2_OFF) & 1u) == 0u) {
        return TRUE;
    }
    return FALSE;
}

BOOLEAN HwResumeFromHibernate(VOID)
{
    BOOLEAN ok = FALSE;

    DdiTrackPollCompletion(TRUE);
    if (!g_HwHibernated) {
        HwDcvsThreadStop();
    }
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (!g_HwHibernated && (g_HwReady || g_Cb0Active || g_Cb2Active || g_Gmu != NULL)) {
        HwStopLockedEx(TRUE);
    }
    g_HwHibernated = FALSE;
    ok = HwStartLocked();
    KeReleaseMutex(&g_HwLock, FALSE);
    if (ok) {
        MsmRemapAllBos();
        HwDcvsThreadStart();
        HwWakeFenceWaiters(TRUE);
    }
    LogPrint("hw: resume from S4 hibernate -> ok=%u ready=%u rings=%u max=%lluMHz\n",
             ok ? 1u : 0u, g_HwReady ? 1u : 0u, g_ActiveRings, g_Sm8650MaxFreqHz / 1000000ULL);
    return ok;
}

BOOLEAN   HwReady(VOID)           { return g_HwReady; }
BOOLEAN   HwWedged(VOID)          { return g_HwWedged; }
ULONG     HwFaultCount(VOID)      { return g_FaultCount; }
ULONG     HwSuspendCount(VOID)    { return (ULONG)InterlockedCompareExchange(&g_SuspendCount, 0, 0); }
BOOLEAN   HwSplitPagetables(VOID) { return g_SplitPagetables; }
ULONGLONG HwKernVaBase(VOID)      { return g_KernVaBase; }
ULONGLONG HwUserVaEnd(VOID)       { return g_SplitPagetables ? A740_VA_USER_END_SPLIT : A740_VA_USER_END_LEGACY; }

VOID HwGetLastFaultInfo(A740_FAULT_INFO *Out)
{
    if (Out == NULL) return;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    *Out = g_LastFaultInfo;
    KeReleaseMutex(&g_HwLock, FALSE);
}

/* Mainline a6xx_gpu_state_get() / devcoredump equivalent: captures full RBBM/CP/IB/GMU/SMMU/UCHE
 * state + all 4 rings + surrounding 64 PM4 ring dwords and writes to C:\Users\Public\adreno740_crash.log */
static VOID HwWriteCrashFile(PCSTR Text, ULONG Len)
{
    HANDLE hFile = NULL;
    OBJECT_ATTRIBUTES oa;
    UNICODE_STRING path;
    IO_STATUS_BLOCK iosb;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || Text == NULL || Len == 0u) return;
    RtlInitUnicodeString(&path, L"\\??\\C:\\Users\\Public\\adreno750_crash.log");
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateFile(&hFile, FILE_APPEND_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                FILE_OPEN_IF,
                                FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE | FILE_WRITE_THROUGH,
                                NULL, 0))) {
        (void)ZwWriteFile(hFile, NULL, NULL, NULL, &iosb, (PVOID)Text, Len, NULL, NULL);
        (void)ZwFlushBuffersFile(hFile, &iosb);
        ZwClose(hFile);
    }
}

static VOID HwDumpFaultStateLocked(PCSTR Reason, ULONG ErrStatus)
{
    if (g_Smmu == NULL || g_Kgsl == NULL) return;
    ULONG fsr = R32(g_Smmu, CB0_OFF + 0x58u);
    ULONGLONG faultAddr = ((ULONGLONG)R32(g_Smmu, CB0_OFF + 0x64u) << 32) | R32(g_Smmu, CB0_OFF + 0x60u);
    ULONG fsynr0 = R32(g_Smmu, CB0_OFF + 0x68u);
    ULONG fsynr1 = R32(g_Smmu, CB0_OFF + 0x6Cu);
    ULONGLONG hwTtbr0Raw = ((ULONGLONG)R32(g_Smmu, CB0_OFF + 0x24u) << 32) | R32(g_Smmu, CB0_OFF + 0x20u);
    ULONGLONG hwTtbr0Pa = hwTtbr0Raw & 0x0000FFFFFFFFFFFFULL;
    USHORT hwAsid = (USHORT)(hwTtbr0Raw >> 48);
    ULONG uchePf = KgslR32(REG_A7XX_UCHE_CLIENT_PF);
    ULONG rbbmSt = KgslR32(0x0210u);
    ULONG rbbmSt1 = KgslR32(0x0211u);
    ULONG rbbmSt2 = KgslR32(0x0212u);
    ULONG rbbmSt3 = KgslR32(0x0213u);
    ULONG rbbmInt = KgslR32(0x0201u);
    ULONG rbbmMask = KgslR32(0x0038u);
    ULONG lastFault = g_LastRbbmFault;
    ULONG effErr = (ErrStatus != 0u) ? ErrStatus : g_PendingErrStatus;
    ULONG cpRptr = KgslR32(0x0806u);
    ULONG cpWptr = KgslR32(0x0807u);
    ULONG cpInt = KgslR32(0x0823u);
    ULONG savedCpInt = (ULONG)InterlockedExchange(&g_LastTimeoutCpInt, 0);
    if (cpInt == 0u && savedCpInt != 0u) {
        cpInt = savedCpInt;
    }
    ULONG cpHwFault = KgslR32(0x0821u);
    ULONG cpProtSt = KgslR32(0x0824u);
    ULONG cpStat1 = KgslR32(0x0825u);
    ULONG cpCtxCntl = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_CNTL);
    ULONG cpCtxLvl = KgslR32(REG_A7XX_CP_CONTEXT_SWITCH_LEVEL_STATUS);
    ULONGLONG ib1Base = ((ULONGLONG)KgslR32(0x0929u) << 32) | KgslR32(0x0928u);
    ULONG ib1Rem = KgslR32(0x092Au);
    ULONGLONG ib2Base = ((ULONGLONG)KgslR32(0x092Cu) << 32) | KgslR32(0x092Bu);
    ULONG ib2Rem = KgslR32(0x092Du);
    /* A740 BV pipe diagnostics (exact offsets from mainline a6xx.xml) */
    ULONG bvProtSt = KgslR32(0x0A61u);
    ULONG bvHwFault = KgslR32(0x0A64u);
    ULONG bvRptr = KgslR32(0x0A66u);
    ULONGLONG bvIb1Base = ((ULONGLONG)KgslR32(0x0A6Eu) << 32) | KgslR32(0x0A6Du);
    ULONG bvIb1Rem = KgslR32(0x0A70u);
    ULONGLONG bvIb2Base = ((ULONGLONG)KgslR32(0x0A72u) << 32) | KgslR32(0x0A71u);
    ULONG bvIb2Rem = KgslR32(0x0A74u);
    ULONG gmuFence = g_Gmu ? GmuDwR32(0x23B10u) : 0u;
    const char *block = A740DecodeFaultBlock(fsynr1, uchePf);
    const char *type = (fsr & (1u << 1)) ? "TRANSLATION" :
                       (fsr & (1u << 3)) ? "PERMISSION"  :
                       (fsr & (1u << 4)) ? "EXTERNAL"    : "NONE";
    const char *dir  = (fsynr0 & (1u << 4)) ? "WRITE" : "READ";

    g_LastFaultInfo.Count = g_FaultCount;
    g_LastFaultInfo.Fsr = fsr;
    g_LastFaultInfo.Far = faultAddr;
    g_LastFaultInfo.Fsynr0 = fsynr0;
    g_LastFaultInfo.Fsynr1 = fsynr1;
    g_LastFaultInfo.UcheClientPf = uchePf;
    g_LastFaultInfo.RbbmStatus = rbbmSt;
    g_LastFaultInfo.CpRptr = cpRptr;
    g_LastFaultInfo.ActiveAsid = hwAsid ? hwAsid : g_ActiveAsid;
    g_LastFaultInfo.ActiveTtbr0 = hwTtbr0Pa ? hwTtbr0Pa : g_ActiveTtbr0Pa;
    RtlStringCbCopyA(g_LastFaultInfo.BlockName, sizeof(g_LastFaultInfo.BlockName), block);

    if (fsr != 0u) {
        W32(g_Smmu, CB0_OFF + 0x58u, fsr); /* W1C clear CB0_FSR */
    }
    LogPrint("hw: fault(%s) hwTtbr0=0x%llx hwAsid=%u errSt=0x%x lastRbbm=0x%x iova=0x%llx dir=%s type=%s source=%s fsr=0x%x fsynr0=0x%x fsynr1=0x%x uchePf=0x%x rbbm=0x%x rptr=0x%x\n",
             Reason, hwTtbr0Pa, (ULONG)hwAsid, effErr, lastFault, faultAddr, dir, type, block,
             fsr, fsynr0, fsynr1, uchePf, rbbmSt, cpRptr);

    /* Full mainline-style devcoredump written to C:\Users\Public\adreno740_crash.log */
    PCHAR dump = (PCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, 12288u, A740_POOL_TAG);
    if (dump != NULL) {
        SIZE_T pos = 0;
        CHAR *end = dump;
        SIZE_T rem = 12288u;
        ULONGLONG hwRbBase = ((ULONGLONG)KgslR32(0x0801u) << 32) | KgslR32(0x0800u);
        ULONG hwRing = g_CurRing;
        for (ULONG r = 0; r < g_ActiveRings; r++) {
            ULONGLONG rbase = g_KernVaBase + A740_OFF_RING + (ULONGLONG)r * A740_RING_STRIDE_BYTES;
            if (hwRbBase == rbase) {
                hwRing = r;
                break;
            }
        }
        (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
            "=== Adreno 750 GPU Crash State (reason=%s, faults=%u, curRing=%u, hwRing=%u, preempts=%ld, preemptFaults=%ld, errIrqs=%ld) ===\r\n"
            "RBBM: status=0x%08x st1=0x%08x st2=0x%08x st3=0x%08x int0=0x%08x mask0=0x%08x errSt=0x%08x lastRbbm=0x%08x\r\n"
            "CP:   rptr=0x%04x wptr=0x%04x cpInt=0x%08x hwFault=0x%08x protSt=0x%08x stat1=0x%08x ctxCntl=0x%08x ctxLvl=0x%08x\r\n"
            "BV:   rptr=0x%04x hwFault=0x%08x protSt=0x%08x ib1=0x%016llx rem=0x%x | ib2=0x%016llx rem=0x%x\r\n"
            "IB:   ib1=0x%016llx rem=0x%x | ib2=0x%016llx rem=0x%x | gmuFence=0x%08x\r\n"
            "SMMU: hwTtbr0=0x%016llx hwAsid=%u swTtbr0=0x%016llx swAsid=%u fsr=0x%08x far=0x%016llx fsynr0=0x%08x fsynr1=0x%08x (%s %s %s) uchePf=0x%08x\r\n",
            Reason, g_FaultCount, g_CurRing, hwRing, g_PreemptCount, g_PreemptFaults, g_ErrIrqCount,
            rbbmSt, rbbmSt1, rbbmSt2, rbbmSt3, rbbmInt, rbbmMask, effErr, lastFault,
            cpRptr, cpWptr, cpInt, cpHwFault, cpProtSt, cpStat1, cpCtxCntl, cpCtxLvl,
            bvRptr, bvHwFault, bvProtSt, bvIb1Base, bvIb1Rem, bvIb2Base, bvIb2Rem,
            ib1Base, ib1Rem, ib2Base, ib2Rem, gmuFence,
            hwTtbr0Pa, (ULONG)hwAsid, g_ActiveTtbr0Pa, (ULONG)g_ActiveAsid,
            fsr, faultAddr, fsynr0, fsynr1, dir, type, block, uchePf);
        for (ULONG r = 0; r < g_ActiveRings; r++) {
            ULONG rd = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR] : 0u;
            ULONG bvDone = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BV] : 0u;
            ULONG rp = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_RPTR] : 0u;
            ULONG bvrp = g_MemptrsVa ? g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_BV_RPTR] : 0u;
            ULONG recErr = g_PreemptRecVa[r] ? g_PreemptRecVa[r]->err_no : 0u;
            ULONG recRp  = g_PreemptRecVa[r] ? g_PreemptRecVa[r]->rptr : 0u;
            ULONG recWp  = g_PreemptRecVa[r] ? g_PreemptRecVa[r]->wptr : 0u;
            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                "RING[%u]: rptr=0x%04x bvRptr=0x%04x wptr=0x%04x sub=%u done=%u bvDone=%u ttbr0=0x%llx asid=%u rec[err=%u r=0x%x w=0x%x]\r\n",
                r, rp, bvrp, g_RingWptr[r], g_RingSubmittedFence[r], rd, bvDone, g_RingTtbr0Pa[r], (ULONG)g_RingAsid[r],
                recErr, recRp, recWp);
        }
        if (hwRing < A740_NR_RINGS && g_RingVa[hwRing] != NULL) {
            ULONG baseIdx = (cpRptr - 32u) & KGSL_RING_MASK;
            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0, "RING[%u] PM4 around rptr=0x%04x:\r\n", hwRing, cpRptr);
            for (ULONG i = 0; i < 64u && rem > 64u; i += 4u) {
                ULONG idx = (baseIdx + i) & KGSL_RING_MASK;
                (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                    "  [%04x] %08x %08x %08x %08x\r\n", idx,
                    g_RingVa[hwRing][idx],
                    g_RingVa[hwRing][(idx + 1u) & KGSL_RING_MASK],
                    g_RingVa[hwRing][(idx + 2u) & KGSL_RING_MASK],
                    g_RingVa[hwRing][(idx + 3u) & KGSL_RING_MASK]);
            }
        }
        if (ib1Base != 0ULL && KeGetCurrentIrql() == PASSIVE_LEVEL && hwRing < A740_NR_RINGS) {
            ULONG ibDw[16];
            ULONGLONG readTtbr0 = (hwTtbr0Pa != 0ULL) ? hwTtbr0Pa : g_RingTtbr0Pa[hwRing];
            ULONG got = MsmReadIovaDwords(readTtbr0, ib1Base, ibDw, 16u);
            if (got == 0u && readTtbr0 != g_RingTtbr0Pa[hwRing]) {
                got = MsmReadIovaDwords(g_RingTtbr0Pa[hwRing], ib1Base, ibDw, 16u);
            }
            if (got > 0u) {
                (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0, "IB1[0x%llx] first %u dwords:\r\n", ib1Base, got);
                for (ULONG i = 0; i < got && rem > 64u; i += 4u) {
                    (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                        "  [+%02x] %08x %08x %08x %08x\r\n", i,
                        ibDw[i], (i + 1u < got) ? ibDw[i + 1u] : 0u,
                        (i + 2u < got) ? ibDw[i + 2u] : 0u, (i + 3u < got) ? ibDw[i + 3u] : 0u);
                }
            }
            /* Also dump IB1 around current execution offset (size - rem, including tail when rem==0) and IB2 if active */
            if (g_RingVa[hwRing] != NULL) {
                ULONG ib1Total = 0u;
                ULONG scanBase = (cpRptr - 32u) & KGSL_RING_MASK;
                for (ULONG i = 0u; i < 48u; i++) {
                    ULONG idx = (scanBase + i) & KGSL_RING_MASK;
                    if ((g_RingVa[hwRing][idx] & 0xFFFF0000u) == 0x70BF0000u) {
                        ULONGLONG cand = ((ULONGLONG)g_RingVa[hwRing][(idx + 2u) & KGSL_RING_MASK] << 32) |
                                         (ULONGLONG)g_RingVa[hwRing][(idx + 1u) & KGSL_RING_MASK];
                        if (cand == ib1Base) {
                            ib1Total = g_RingVa[hwRing][(idx + 3u) & KGSL_RING_MASK];
                        }
                    }
                }
                if (ib1Total >= ib1Rem && ib1Total > 0u) {
                    ULONG curOff = ib1Total - ib1Rem;
                    ULONG startDw = (ib1Rem == 0u)
                                    ? ((ib1Total > 16u) ? (ib1Total - 16u) : 0u)
                                    : ((curOff >= 8u) ? (curOff - 8u) : 0u);
                    ULONG gotCur = MsmReadIovaDwords(readTtbr0, ib1Base + (ULONGLONG)startDw * 4ULL, ibDw, 16u);
                    if (gotCur > 0u) {
                        (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                            "IB1[0x%llx] around cur=0x%x (total=0x%x rem=0x%x):\r\n",
                            ib1Base, curOff, ib1Total, ib1Rem);
                        for (ULONG i = 0; i < gotCur && rem > 64u; i += 4u) {
                            (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                                "  [+%03x] %08x %08x %08x %08x\r\n", startDw + i,
                                ibDw[i], (i + 1u < gotCur) ? ibDw[i + 1u] : 0u,
                                (i + 2u < gotCur) ? ibDw[i + 2u] : 0u, (i + 3u < gotCur) ? ibDw[i + 3u] : 0u);
                        }
                    }
                }
            }
            if (ib2Base != 0ULL) {
                ULONG ib2Dw[24];
                ULONG got2 = MsmReadIovaDwords(readTtbr0, ib2Base, ib2Dw, 24u);
                if (got2 > 0u) {
                    (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0, "IB2[0x%llx] first %u dwords:\r\n", ib2Base, got2);
                    for (ULONG i = 0; i < got2 && rem > 64u; i += 4u) {
                        (void)RtlStringCbPrintfExA(end, rem, &end, &rem, 0,
                            "  [+%02x] %08x %08x %08x %08x\r\n", i,
                            ib2Dw[i], (i + 1u < got2) ? ib2Dw[i + 1u] : 0u,
                            (i + 2u < got2) ? ib2Dw[i + 2u] : 0u, (i + 3u < got2) ? ib2Dw[i + 3u] : 0u);
                    }
                }
            }
        }
        pos = (SIZE_T)(end - dump);
        HwWriteCrashFile(dump, (ULONG)pos);
        ExFreePoolWithTag(dump, A740_POOL_TAG);
    }
}

/* Mainline Linux a6xx_gpu_keepalive_vote() + irq_poll_fence() (a6xx_gpu.c:1875, a6xx_gmu.xml):
 *   REG_A6XX_GMU_GMU_PWR_COL_KEEPALIVE = 0x1F8C3 (dword)
 *   REG_A6XX_GMU_AO_AHB_FENCE_CTRL     = 0x23B10 (dword)
 *   REG_A6XX_GMU_AHB_FENCE_STATUS      = 0x23B13 (dword) */
static BOOLEAN HwKeepaliveVote(BOOLEAN On)
{
    if (g_Gmu == NULL || !g_IfpcEnabled) {
        return TRUE;
    }
    if (!On) {
        HwKeepaliveRefUpdate(FALSE);
        return TRUE;
    }
    HwKeepaliveRefUpdate(TRUE);
    for (ULONG t = 0; t < 2000u; t++) {
        if (GmuDwR32(0x23B10u) == 0u) {
            return TRUE;
        }
        StallUs(1u);
    }
    HwKeepaliveRefUpdate(FALSE);
    return FALSE;
}

/* Mainline Linux fenced_write() (a6xx_gpu.c:59-98): retries KGSL write when GMU IFPC
 * AHB fence reports WRITEDROPPED (mask BIT(0)) so CP_RB_WPTR is never silently dropped. */
static BOOLEAN HwFencedWrite(ULONG RegDw, ULONG Val, ULONG Mask)
{
    KgslW32(RegDw, Val);
    DmbSy();
    if (g_Gmu == NULL) {
        return TRUE;
    }
    for (ULONG attempt = 0; attempt < 2u; attempt++) {
        for (ULONG i = 0; i < 100u; i++) {
            ULONG st = GmuDwR32(0x23B13u);
            if ((st & Mask) == 0u) {
                return TRUE;
            }
            StallUs(10u);
            KgslW32(RegDw, Val);
            DmbSy();
        }
    }
    LogPrint("hw: fenced_write(0x%x=0x%x) AHB fence timeout status=0x%x ctrl=0x%x\n",
             RegDw, Val, GmuDwR32(0x23B13u), GmuDwR32(0x23B10u));
    return FALSE;
}

static BOOLEAN HwRecoverInternal(BOOLEAN Force)
{
    BOOLEAN ok;
    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    /* Re-check under g_HwLock so concurrent waiters never trigger back-to-back duplicate resets. */
    if (!Force && !g_HwWedged && g_HwReady) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return TRUE;
    }
    LogPrint("hw: attempting full GPU reset/recovery (mainline a6xx_recover)...\n");
    if (g_HwReady && HwKeepaliveVote(TRUE)) {
        ULONG errSnap = InterlockedExchange((volatile LONG *)&g_PendingErrStatus, 0);
        HwDumpFaultStateLocked("recover", errSnap);
        (void)HwKeepaliveVote(FALSE);
    }
    /* Preserve user per-process TTBR0 page tables + g_DefaultAs across reset (mainline a6xx_recover) */
    HwStopLockedEx(TRUE);
    ok = HwStartLocked();
    KeReleaseMutex(&g_HwLock, FALSE);
    if (ok) {
        MsmRemapAllBos();
        HwWakeFenceWaiters(TRUE);
        DdiTrackPollCompletion(TRUE);
    }
    LogFlush();
    return ok;
}

BOOLEAN HwRecover(VOID)
{
    return HwRecoverInternal(FALSE);
}

BOOLEAN HwForceRecover(VOID)
{
    return HwRecoverInternal(TRUE);
}

ULONGLONG HwTimestamp(VOID)
{
    if (g_HwReady && g_Gmu != NULL) {
        ULONG hi0, lo, hi1;
        do {
            hi0 = R32(g_Gmu, GMU_ALWAYS_ON_CNT_H);
            lo  = R32(g_Gmu, GMU_ALWAYS_ON_CNT_L);
            hi1 = R32(g_Gmu, GMU_ALWAYS_ON_CNT_H);
        } while (hi0 != hi1);
        return ((ULONGLONG)hi0 << 32) | lo;
    }
    return (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
}

ULONG HwCompletedFence(VOID)
{
    if (!g_HwReady || g_MemptrsVa == NULL) return 0;
    DmbSy();
    if (g_ActiveRings <= 1u) {
        return g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR];
    }
    /* Return conservative global watermark: min completed across busy rings, or max across all if idle */
    BOOLEAN anyBusy = FALSE;
    ULONG minBusy = 0u;
    ULONG maxDone = g_MemptrsVa[MEMPTRS_RING(0u) + MEMPTRS_OFF_FENCE_BR];
    for (ULONG r = 0; r < g_ActiveRings; r++) {
        ULONG done = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
        ULONG sub  = g_RingSubmittedFence[r];
        if ((LONG)(done - maxDone) > 0) maxDone = done;
        if ((LONG)(sub - done) > 0) {
            if (!anyBusy || (LONG)(done - minBusy) < 0) {
                minBusy = done;
                anyBusy = TRUE;
            }
        }
    }
    return anyBusy ? minBusy : maxDone;
}

ULONG HwLastSubmittedFence(VOID)
{
    return (ULONG)InterlockedCompareExchange(&g_LastSubmittedFence, 0, 0);
}

ULONG HwRingLastSubmittedFence(ULONG Ring)
{
    ULONG r = (g_ActiveRings > 1u) ? A740SchedClampPrio(Ring) : 0u;
    return (ULONG)InterlockedCompareExchange((volatile LONG *)&g_RingSubmittedFence[r], 0, 0);
}

BOOLEAN HwIsFenceDonePublic(ULONG Fence)
{
    return HwIsFenceDone(Fence);
}

BOOLEAN HwAreAllRingsIdle(VOID)
{
    if (!g_HwReady || g_HwWedged || g_MemptrsVa == NULL) {
        return TRUE;
    }
    DmbSy();
    ULONG n = (g_ActiveRings > 1u && g_ActiveRings <= A740_NR_RINGS) ? g_ActiveRings : 1u;
    for (ULONG r = 0u; r < n; r++) {
        ULONG sub  = (ULONG)InterlockedCompareExchange((volatile LONG *)&g_RingSubmittedFence[r], 0, 0);
        ULONG done = g_MemptrsVa[MEMPTRS_RING(r) + MEMPTRS_OFF_FENCE_BR];
        if (sub != 0u && (LONG)(sub - done) > 0) {
            return FALSE;
        }
    }
    return TRUE;
}

ULONG HwFenceRing(ULONG Fence)
{
    if (Fence == 0u || g_ActiveRings <= 1u) {
        return 0u;
    }
    ULONG r = g_FenceToRing[Fence & 1023u];
    return (r < g_ActiveRings) ? r : 0u;
}

BOOLEAN HwWaitFenceEx(ULONG Fence, ULONG TimeoutMs, BOOLEAN WedgeOnTimeout)
{
    LARGE_INTEGER freq = { 0 }, t0, now;

    if (Fence == 0 || HwIsFenceDone(Fence)) return TRUE;
    if (TimeoutMs == 0u) {
        return HwIsFenceDone(Fence);
    }

    t0 = KeQueryPerformanceCounter(&freq);
    ULONGLONG limitTicks = (freq.QuadPart > 0) ? ((ULONGLONG)TimeoutMs * (ULONGLONG)freq.QuadPart) / 1000ULL : 0ULL;

    /* If the target fence lives on a secondary ring not currently on hardware, kick preemption
     * immediately before micro-spinning so we never waste 500 us spinning on an unscheduled ring. */
    if (g_ActiveRings > 1u && KeGetCurrentIrql() <= DISPATCH_LEVEL &&
        HwFenceRing(Fence) != g_CurRing) {
        HwArmFenceIrq();
        if (HwIsFenceDone(Fence)) {
            return TRUE;
        }
    }

    /* Fast-path adaptive micro-spin (up to 500 us): covers 3200x2000@120Hz DWM submits
     * without paying thread context-switch & DPC wakeup latency. */
    if (freq.QuadPart > 0) {
        ULONGLONG spinLimit = ((ULONGLONG)freq.QuadPart * 500ULL) / 1000000ULL;
        if (limitTicks > 0ULL && spinLimit > limitTicks) {
            spinLimit = limitTicks;
        }
        while ((ULONGLONG)(KeQueryPerformanceCounter(NULL).QuadPart - t0.QuadPart) < spinLimit) {
            YieldProcessor();
            if (HwIsFenceDone(Fence)) {
                return TRUE;
            }
        }
    }

    if (g_FenceEventInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        A740_FENCE_WAITER waiter;
        KLOCK_QUEUE_HANDLE lq;
        BOOLEAN done = FALSE;

        KeInitializeEvent(&waiter.Event, NotificationEvent, FALSE);
        waiter.TargetFence = Fence;

        KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
        InsertTailList(&g_FenceWaiterList, &waiter.Link);
        InterlockedIncrement(&g_FenceWaiters);
        if (HwIsFenceDone(Fence)) {
            RemoveEntryList(&waiter.Link);
            InterlockedDecrement(&g_FenceWaiters);
            done = TRUE;
        }
        KeReleaseInStackQueuedSpinLock(&lq);

        if (done) {
            return TRUE;
        }

        for (;;) {
            if (HwIsFenceDone(Fence)) {
                done = TRUE;
                break;
            }
            now = KeQueryPerformanceCounter(NULL);
            ULONGLONG elapsed = (ULONGLONG)(now.QuadPart - t0.QuadPart);
            if (limitTicks > 0ULL && elapsed >= limitTicks) {
                break;
            }
            /* Race-free on-demand one-shot IRQ arm sequence:
             * 1. Reset waiter event BEFORE arming BIT(20) so an ISR+DPC firing right after
             *    HwArmFenceIrq() leaves waiter.Event signaled.
             * 2. Arm BIT(20) at DIRQL (clears stale BIT(20), unmasks BIT(20)).
             * 3. Re-check HwIsFenceDone(Fence) BEFORE sleeping -> zero lost-wakeup window! */
            KeResetEvent(&waiter.Event);
            HwArmFenceIrq();
            if (HwIsFenceDone(Fence)) {
                done = TRUE;
                break;
            }
            LARGE_INTEGER waitTo;
            waitTo.QuadPart = -20000LL; /* 2 ms fallback; one-shot IRQ+DPC wakes in <10 us */
            (void)KeWaitForSingleObject(&waiter.Event, Executive, KernelMode, FALSE, &waitTo);
        }

        KeAcquireInStackQueuedSpinLock(&g_FenceWaiterLock, &lq);
        RemoveEntryList(&waiter.Link);
        InterlockedDecrement(&g_FenceWaiters);
        KeReleaseInStackQueuedSpinLock(&lq);

        if (done || HwIsFenceDone(Fence)) {
            return TRUE;
        }
    } else {
        for (;;) {
            if (HwIsFenceDone(Fence)) {
                return TRUE;
            }
            now = KeQueryPerformanceCounter(NULL);
            if (limitTicks > 0ULL && (ULONGLONG)(now.QuadPart - t0.QuadPart) >= limitTicks) {
                break;
            }
            SleepMs(1u);
        }
    }
    if (HwIsFenceDone(Fence)) {
        return TRUE;
    }
    if (WedgeOnTimeout) {
        g_HwWedged = TRUE;
        g_FaultCount++;
        if (g_HwReady && g_Kgsl != NULL && g_Smmu != NULL && HwKeepaliveVote(TRUE)) {
            ULONG cpIntSnap = KgslR32(0x0823u);
            InterlockedExchange(&g_LastTimeoutCpInt, (LONG)cpIntSnap);
            LogPrint("hw: WAIT_FENCE(%u) TIMEOUT (%ums)! done=%u rptr=%x wptr=%x status=%x int=%x cpint=%x sc5=%x sc6=%x sc7=%x ib1=%x:%x rem=%x fsr=%x far=%x:%x fenceCtrl=%x\n",
                     Fence, TimeoutMs, HwCompletedFence(),
                     KgslR32(0x0806u), KgslR32(0x0807u), KgslR32(0x0210u), KgslR32(0x0201u),
                     cpIntSnap, KgslR32(0x0888u), KgslR32(0x0889u), KgslR32(0x088Au),
                     KgslR32(0x0929u), KgslR32(0x0928u), KgslR32(0x092Au),
                     R32(g_Smmu, CB0_OFF + 0x58u),
                     R32(g_Smmu, CB0_OFF + 0x64u), R32(g_Smmu, CB0_OFF + 0x60u),
                     g_Gmu ? GmuDwR32(0x23B10u) : 0u);
            (void)HwKeepaliveVote(FALSE);
        }
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            (void)HwRecover();
        }
    }
    return FALSE;
}

BOOLEAN HwWaitFence(ULONG Fence, ULONG TimeoutMs)
{
    return HwWaitFenceEx(Fence, TimeoutMs, TRUE);
}

/* Mainline Linux msm_gpu_devfreq.c + governor_simpleondemand.c + a6xx_gmu.c + sm8650.dtsi:
 *   - Active OPPs 0..(g_Sm8650ActiveOppCount-1) -> GMU PERF_TBL levels 1..11 (231..834 MHz)
 *     or 1..12 (+903 MHz TURBO if gfx.lvl supports corner 384)
 *   - BW indices strictly match sm8650.dtsi opp-peak-kBps (g_Sm8650BwKbps[0..6])
 *     and every nonzero HFI GX_BW_PERF_VOTE encodes A750 AB_VOTE(25%) | AB_VOTE_ENABLE!
 *   - Responsive 120 Hz devfreq simple_ondemand (constants in a740_sched.h):
 *       polling_ms = 20, upthreshold = 28%, downdifferential = 10%,
 *       wake-boost floor = OPP4 (500 MHz) for 120 ms,
 *       inactive idle drop = 600 ms -> 231 MHz (lvl=1) / bw=1 (2.14 GB/s, ACV=0)
 *   - Thermal cooling: 8 independent gpuss-0..7-thermal zones (TSENS2 1..8 @ 0x0C22A000),
 *     trip0 = 85000 mC (passive, hyst = 1000 mC), polling-delay-passive = 10 ms,
 *     exact Linux gov_step_wise.c state machine. */
#define A740_GPU_TRIP0_MC             85000
#define A740_GPU_TRIP0_HYST_MC        1000
#define A740_THERMAL_NO_TARGET        (-1)

static __inline ULONG HwSm8650MaxOppIdx(VOID)
{
    ULONG cnt = g_Sm8650ActiveOppCount;
    if (cnt == 0u) return 0u;
    if (cnt > SM8650_MAX_ACTIVE_OPPS) cnt = SM8650_MAX_ACTIVE_OPPS;
    return cnt - 1u;
}

static __inline ULONG HwSm8650OppToPerfLvl(ULONG OppIdx)
{
    return OppIdx + 1u;
}

static __inline ULONG HwSm8650OppToBwIdx(ULONG OppIdx)
{
    ULONG maxIdx = HwSm8650MaxOppIdx();
    if (OppIdx > maxIdx) OppIdx = maxIdx;
    return g_Sm8650OppBwIdx[OppIdx];
}

static __inline ULONGLONG HwSm8650OppToFreqHz(ULONG OppIdx)
{
    ULONG maxIdx = HwSm8650MaxOppIdx();
    if (OppIdx > maxIdx) OppIdx = maxIdx;
    return (ULONGLONG)g_Sm8650OppFreqKhz[OppIdx] * 1000ULL;
}

/* Highest active OPP that does not exceed the user cap; max OPP when disabled. */
static ULONG HwUserGpuCapOppIdx(VOID)
{
    LONG capMhz = InterlockedCompareExchange(&g_UserGpuCapMhz, 0, 0);
    ULONG maxIdx = HwSm8650MaxOppIdx();
    ULONG idx = 0u;
    if (capMhz <= 0) return maxIdx;
    ULONG capKhz = (ULONG)capMhz * 1000u;
    for (ULONG i = 0u; i <= maxIdx; i++) {
        if (g_Sm8650OppFreqKhz[i] <= capKhz) idx = i;
        else break;
    }
    return idx;
}

#define A740_GPU_CAP_POLL_MS 1000u
static VOID HwPollGpuCapParam(BOOLEAN Force)
{
    LARGE_INTEGER freq = { 0 }, now;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    now = KeQueryPerformanceCounter(&freq);
    if (!Force && g_UserGpuCapLastPollQpc != 0 && freq.QuadPart > 0) {
        ULONGLONG elapsedMs = ((ULONGLONG)(now.QuadPart - g_UserGpuCapLastPollQpc) * 1000ULL) / (ULONGLONG)freq.QuadPart;
        if (elapsedMs < A740_GPU_CAP_POLL_MS) return;
    }
    g_UserGpuCapLastPollQpc = now.QuadPart;
    LONG newCap = HwQueryGpuCapMhzParam();
    LONG oldCap = InterlockedExchange(&g_UserGpuCapMhz, newCap);
    if (newCap != oldCap) {
        if (newCap > 0) {
            ULONG capOpp = HwUserGpuCapOppIdx();
            LogPrint("hw: user GPU cap = %uMHz -> opp=%u (%lluMHz)\n",
                     (ULONG)newCap, capOpp, HwSm8650OppToFreqHz(capOpp) / 1000000ULL);
        } else {
            LogPrint("hw: user GPU cap cleared\n");
        }
        if (g_DcvsStopInit) {
            KeSetEvent(&g_DcvsWakeEvent, IO_VIDEO_INCREMENT, FALSE);
        }
    }
}

typedef struct _A740_GPU_TZ {
    LONG    PrevMc;
    BOOLEAN Init;
    BOOLEAN Trip0Active;
    LONG    Target; /* -1 = THERMAL_NO_TARGET, 0..maxOpp = cooling state */
} A740_GPU_TZ;

static volatile LONG     g_DcvsOppIdx = 10; /* initial_freq = top OPP (834/903 MHz) */
static ULONG             g_IdleSavedOppIdx = 0u;
static volatile LONG     g_GpuInactive = 0;
static ULONGLONG         g_DcvsLastBusy = 0;
static LONGLONG          g_DcvsLastQpc = 0;
static volatile LONGLONG g_LastSubmitQpc = 0;
static ULONGLONG         g_BoostMinHz = 0;
static LONGLONG          g_BoostEndQpc = 0;
static ULONG             g_DcvsVotes = 0;
static ULONG             g_IdleDrops = 0;
static uint32_t          g_DcvsLowStreak = 0u;
static int               g_TurboThermBlocked = 0;
static ULONG             g_GpuCoolState = 0; /* aggregated max across gpuss-0..7-thermal */
static A740_GPU_TZ       g_GpuTz[8];

static VOID HwDcvsResetStateLocked(VOID)
{
    LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
    ULONG initOpp = HwSm8650MaxOppIdx();
    if (initOpp > A740_SM8650_STOCK_MAX_OPP_IDX) initOpp = A740_SM8650_STOCK_MAX_OPP_IDX;
    InterlockedExchange(&g_DcvsOppIdx, (LONG)initOpp);
    g_IdleSavedOppIdx = 0u;
    InterlockedExchange(&g_GpuInactive, 0);
    InterlockedExchange(&g_DcvsWakeBoostPending, 0);
    InterlockedExchange(&g_PepBoostReqKind, 0);
    g_DcvsLastBusy = HwReadGpuBusyCycles();
    g_DcvsLastQpc = now.QuadPart;
    InterlockedExchange64(&g_LastSubmitQpc, now.QuadPart);
    g_BoostMinHz = 0;
    g_BoostEndQpc = 0;
    g_DcvsLowStreak = 0u;
    g_TurboThermBlocked = 0;
    g_GpuCoolState = 0;
    for (ULONG z = 0u; z < 8u; z++) {
        g_GpuTz[z].PrevMc = 0;
        g_GpuTz[z].Init = FALSE;
        g_GpuTz[z].Trip0Active = FALSE;
        g_GpuTz[z].Target = A740_THERMAL_NO_TARGET;
    }
}

static BOOLEAN HwDcvsSendVoteLocked(ULONG GpuLvl, ULONG BwIdx, ULONGLONG FreqHz, PCSTR Label)
{
    ULONG clampedBw = (BwIdx < SM8650_NUM_BW_LEVELS) ? BwIdx : (SM8650_NUM_BW_LEVELS - 1u);
    ULONG bwVote = A750EncodeBwVote(clampedBw,
                                    g_Sm8650BwKbps[clampedBw],
                                    g_Sm8650BwKbps[SM8650_NUM_BW_LEVELS - 1u]);
    ULONG msg[3] = { 1u, GpuLvl, bwVote };
    ULONG seq = g_HfiSeq++;
    if (seq == 0u || seq > 0x0FFFu) { g_HfiSeq = 8u; seq = 8u; }
    if (HfiSendWait(g_HfiVa, seq, 30u, msg, 3u, Label)) {
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)FreqHz);
        return TRUE;
    }
    return FALSE;
}

static ULONG HwFreqToOppIdx(ULONGLONG DesiredHz, ULONG MaxAllowedOpp)
{
    ULONG idx = 0u;
    ULONG maxIdx = HwSm8650MaxOppIdx();
    for (ULONG i = 0u; i <= maxIdx; i++) {
        idx = i;
        if (HwSm8650OppToFreqHz(i) >= DesiredHz) {
            break;
        }
    }
    if (idx > MaxAllowedOpp) {
        idx = MaxAllowedOpp;
    }
    return idx;
}

/* Exact mainline sm8650.dtsi gpuss-0..7-thermal (TSENS2 sensors 1..8) + gov_step_wise.c */
static BOOLEAN HwUpdateGpuThermalLocked(PLONG OutPeakMc)
{
    LONG peak = 20000;
    ULONG maxCool = 0u;
    LONG maxCoolState = (LONG)HwSm8650MaxOppIdx();
    BOOLEAN passiveActive = FALSE;

    if (g_Tsens2 == NULL) {
        if (OutPeakMc) *OutPeakMc = peak;
        return FALSE;
    }

    for (ULONG z = 0u; z < 8u; z++) {
        ULONG r = R32(g_Tsens2, 0x00A0u + (z + 1u) * 4u);
        LONG cur = 0;
        BOOLEAN valid = FALSE;
        if ((r & (1u << 21)) != 0u) {
            ULONG f = r & 0x0FFFu;
            LONG deci = (f & 0x800u) ? ((LONG)f - 0x1000) : (LONG)f;
            cur = deci * 100;
            if (cur > -40000 && cur < 130000) {
                valid = TRUE;
            }
        }
        if (!valid) continue;
        if (cur > peak) peak = cur;

        A740_GPU_TZ *tz = &g_GpuTz[z];
        LONG prev = tz->Init ? tz->PrevMc : cur;
        tz->PrevMc = cur;

        /* Linux thermal_core.c hysteresis threshold: trip on >=85C, release on <84C */
        if (!tz->Trip0Active) {
            if (cur >= A740_GPU_TRIP0_MC) {
                tz->Trip0Active = TRUE;
            }
        } else {
            if (cur < (A740_GPU_TRIP0_MC - A740_GPU_TRIP0_HYST_MC)) {
                tz->Trip0Active = FALSE;
            }
        }

        /* Exact gov_step_wise.c get_target_state() */
        LONG curState = (LONG)g_GpuCoolState;
        LONG trend = (cur > prev) ? 1 : ((cur < prev) ? -1 : 0);
        if (!tz->Init) {
            tz->Target = tz->Trip0Active ? ((curState + 1 > maxCoolState) ? maxCoolState : (curState + 1)) : A740_THERMAL_NO_TARGET;
            tz->Init = TRUE;
        } else if (tz->Trip0Active) {
            if (trend > 0) {
                tz->Target = (curState + 1 > maxCoolState) ? maxCoolState : (curState + 1);
            } else if (trend < 0) {
                LONG nextSt = curState - 1;
                if (nextSt < 1) nextSt = 1;
                if (nextSt > maxCoolState) nextSt = maxCoolState;
                tz->Target = nextSt;
            }
        } else if (trend < 0) {
            tz->Target = A740_THERMAL_NO_TARGET;
        }

        if (tz->Trip0Active || tz->Target > 0) {
            passiveActive = TRUE;
        }
        if (tz->Target > (LONG)maxCool) {
            maxCool = (ULONG)tz->Target;
        }
    }

    g_GpuCoolState = maxCool;
    if (OutPeakMc) *OutPeakMc = peak;
    return passiveActive;
}

/* Lock-free submit hook (mainline msm_devfreq_active() + msm_devfreq_boost(gpu, 2)):
 * Never acquires g_DcvsLock or blocks HwSubmitPrioEx on GMU HFI polling; signals HwDcvsThread
 * immediately whenever waking from deep idle OR after an idle gap >= 50 ms at low OPP (< 500 MHz). */
static VOID HwDcvsOnSubmitFast(VOID)
{
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    LONGLONG prevQpc = InterlockedExchange64(&g_LastSubmitQpc, now.QuadPart);
    LONG inactive = InterlockedCompareExchange(&g_GpuInactive, 0, 0);
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
    ULONGLONG idleGapMs = 0ULL;

    if (prevQpc > 0 && now.QuadPart > prevQpc && freq.QuadPart > 0) {
        idleGapMs = ((ULONGLONG)(now.QuadPart - prevQpc) * 1000ULL) / (ULONGLONG)freq.QuadPart;
    }
    if (g_DcvsStopInit &&
        A740DcvsShouldWakeBoost((int)inactive, curOpp, idleGapMs, A740_DEVFREQ_POLL_MS)) {
        if (InterlockedExchange(&g_DcvsWakeBoostPending, 1) == 0) {
            KeSetEvent(&g_DcvsWakeEvent, IO_VIDEO_INCREMENT, FALSE);
        }
    }
}

/* Lock-free DISPATCH_LEVEL-safe listener for \Callback\Tb710PepBoost (Touch/Launch GPU floor). */
static VOID HwPepBoostCallback(PVOID Context, PVOID Argument1, PVOID Argument2)
{
    ULONG kind = (ULONG)(ULONG_PTR)Argument1;
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Argument2);
    if (!g_HwReady || g_HwWedged || !g_DcvsStopInit || g_Sched.active_fstate != 0u) {
        return;
    }
    if (kind != 1u && kind != 2u) {
        return;
    }
    for (;;) {
        LONG cur = InterlockedCompareExchange(&g_PepBoostReqKind, 0, 0);
        if (cur >= (LONG)kind) break;
        if (InterlockedCompareExchange(&g_PepBoostReqKind, (LONG)kind, cur) == cur) break;
    }
    KeSetEvent(&g_DcvsWakeEvent, IO_VIDEO_INCREMENT, FALSE);
}

static VOID HwDcvsApplyPepBoostLocked(LONG Kind)
{
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    if (!g_HwReady || g_HwWedged || g_HfiVa == NULL || g_Sched.active_fstate != 0u) {
        return;
    }
    ULONG maxIdx = HwSm8650MaxOppIdx();
    ULONG maxAllowedOpp = (g_GpuCoolState < maxIdx) ? (maxIdx - g_GpuCoolState) : 0u;
    ULONG userCapOpp = HwUserGpuCapOppIdx();
    if (userCapOpp < maxAllowedOpp) maxAllowedOpp = userCapOpp;
    ULONG floorOpp = (Kind >= 2) ? A740_DCVS_LAUNCH_BOOST_OPP_IDX : A740_DCVS_TOUCH_BOOST_OPP_IDX;
    ULONG durMs    = (Kind >= 2) ? A740_DCVS_LAUNCH_BOOST_MS      : A740_DCVS_TOUCH_BOOST_MS;
    if (floorOpp > maxAllowedOpp) floorOpp = maxAllowedOpp;

    ULONGLONG floorHz = HwSm8650OppToFreqHz(floorOpp);
    if (floorHz > g_BoostMinHz) {
        g_BoostMinHz = floorHz;
    }
    if (freq.QuadPart > 0) {
        LONGLONG endQpc = now.QuadPart + ((freq.QuadPart * (LONGLONG)durMs) / 1000LL);
        if (endQpc > g_BoostEndQpc) {
            g_BoostEndQpc = endQpc;
        }
    }
    LONG wasInactive = InterlockedExchange(&g_GpuInactive, 0);
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
    ULONG targetIdx = HwFreqToOppIdx(g_BoostMinHz, maxAllowedOpp);
    g_PepBoostHits++;
    if (wasInactive || targetIdx > curOpp) {
        g_DcvsLowStreak = 0u;
        if (HwDcvsSendVoteLocked(HwSm8650OppToPerfLvl(targetIdx), HwSm8650OppToBwIdx(targetIdx),
                                 HwSm8650OppToFreqHz(targetIdx), "DCVS_PEP")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)targetIdx);
        }
    }
    g_DcvsLastQpc = now.QuadPart;
    g_DcvsLastBusy = HwReadGpuBusyCycles();
}

/* Executes under g_DcvsLock on HwDcvsThread (decoupled from g_HwLock submit mutex!) */
static VOID HwDcvsApplyWakeBoostLocked(VOID)
{
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    if (!g_HwReady || g_HwWedged || g_HfiVa == NULL || g_Sched.active_fstate != 0u) {
        return;
    }
    ULONG maxIdx = HwSm8650MaxOppIdx();
    ULONG maxAllowedOpp = (g_GpuCoolState < maxIdx) ? (maxIdx - g_GpuCoolState) : 0u;
    ULONG userCapOpp = HwUserGpuCapOppIdx();
    if (userCapOpp < maxAllowedOpp) maxAllowedOpp = userCapOpp;
    LONG wasInactive = InterlockedExchange(&g_GpuInactive, 0);
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
    ULONG baseIdx = wasInactive ? g_IdleSavedOppIdx : curOpp;
    if (baseIdx > maxAllowedOpp) {
        baseIdx = maxAllowedOpp;
    }
    /* Mainline msm_devfreq_boost(gpu, 2) tuned for 120 Hz UI: OPP4 (500 MHz) floor for 120 ms */
    g_BoostMinHz = A740DcvsWakeBoostMinHz(HwSm8650OppToFreqHz(baseIdx),
                                          HwSm8650OppToFreqHz(A740_DCVS_WAKE_BOOST_OPP_IDX));
    if (freq.QuadPart > 0) {
        g_BoostEndQpc = now.QuadPart + ((freq.QuadPart * (LONGLONG)A740_DCVS_WAKE_BOOST_MS) / 1000LL);
    }
    ULONG targetIdx = HwFreqToOppIdx(g_BoostMinHz, maxAllowedOpp);
    if (wasInactive || targetIdx > curOpp) {
        g_DcvsLowStreak = 0u;
        if (HwDcvsSendVoteLocked(HwSm8650OppToPerfLvl(targetIdx), HwSm8650OppToBwIdx(targetIdx),
                                 HwSm8650OppToFreqHz(targetIdx), "DCVS_WAKE")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)targetIdx);
        }
    }
    g_DcvsLastQpc = now.QuadPart;
    g_DcvsLastBusy = HwReadGpuBusyCycles();
}

/* Periodic mainline devfreq simple_ondemand (20 ms) + gpuss thermal (10 ms passive) + idle drop.
 * Guarded strictly by g_DcvsLock (mainline df->lock) — NEVER blocks g_HwLock ring submissions! */
static BOOLEAN HwDcvsTickLocked(VOID)
{
    LARGE_INTEGER freq = { 0 }, now;
    LONG peakMc = 20000;
    BOOLEAN passiveActive = FALSE;

    if (!g_HwReady || g_HwWedged || g_HfiVa == NULL || g_Gmu == NULL) {
        return FALSE;
    }

    if (g_Sched.active_fstate != 0u) {
        return FALSE;
    }

    HwPollGpuCapParam(FALSE);

    if (DdiTrackPendingCount() > 0) {
        DdiTrackPollCompletion(FALSE);
    }

    if (InterlockedExchange(&g_DcvsWakeBoostPending, 0) != 0) {
        HwDcvsApplyWakeBoostLocked();
    }
    {
        LONG pepKind = InterlockedExchange(&g_PepBoostReqKind, 0);
        if (pepKind > 0) {
            HwDcvsApplyPepBoostLocked(pepKind);
        }
    }

    passiveActive = HwUpdateGpuThermalLocked(&peakMc);

    now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) {
        return passiveActive;
    }

    ULONG maxIdx = HwSm8650MaxOppIdx();
    ULONG maxAllowedOpp = (g_GpuCoolState < maxIdx) ? (maxIdx - g_GpuCoolState) : 0u;
    ULONG userCapOpp = HwUserGpuCapOppIdx();
    if (userCapOpp < maxAllowedOpp) maxAllowedOpp = userCapOpp;
    ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
    if (curOpp > maxIdx) curOpp = maxIdx;

    /* Inactive idle drop -> 231 MHz (lvl=1) / bw=1 (2.14 GB/s, ACV=0) when GPU idle >= A740_INACTIVE_PERIOD_MS */
    if (InterlockedCompareExchange(&g_GpuInactive, 0, 0) == 0) {
        ULONG lastF = HwLastSubmittedFence();
        LONGLONG lastSubQpc = InterlockedCompareExchange64(&g_LastSubmitQpc, 0, 0);
        if (HwIsFenceDone(lastF) && lastSubQpc > 0 && now.QuadPart > lastSubQpc) {
            ULONGLONG idleUs = ((ULONGLONG)(now.QuadPart - lastSubQpc) * 1000000ULL) / (ULONGLONG)freq.QuadPart;
            if (idleUs >= ((ULONGLONG)A740_INACTIVE_PERIOD_MS * 1000ULL)) {
                g_IdleSavedOppIdx = curOpp;
                if (HwDcvsSendVoteLocked(1u, 1u, HwSm8650OppToFreqHz(0u), "DCVS_IDLE")) {
                    InterlockedExchange(&g_GpuInactive, 1);
                    g_IdleDrops++;
                    if (g_IdleDrops <= 8u || (g_IdleDrops % 64u) == 0u) {
                        LogPrint("hw: GPU inactive (%llums) -> 231MHz bw=1 Tgpu=%dC cool=%u drops=%u\n",
                                 idleUs / 1000ULL, (int)(peakMc / 1000), g_GpuCoolState, g_IdleDrops);
                    }
                }
                return passiveActive;
            }
        }
    } else {
        return passiveActive;
    }

    /* Immediate thermal ceiling enforcement even on 10 ms passive ticks */
    if (curOpp > maxAllowedOpp) {
        if (HwDcvsSendVoteLocked(HwSm8650OppToPerfLvl(maxAllowedOpp), HwSm8650OppToBwIdx(maxAllowedOpp),
                                 HwSm8650OppToFreqHz(maxAllowedOpp), "DCVS_THERM")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)maxAllowedOpp);
            curOpp = maxAllowedOpp;
            g_DcvsVotes++;
            LogPrint("hw: thermal throttle Tgpu=%dC cool=%u -> opp=%u (%lluMHz)\n",
                     (int)(peakMc / 1000), g_GpuCoolState, maxAllowedOpp,
                     HwSm8650OppToFreqHz(maxAllowedOpp) / 1000000ULL);
        }
    }

    ULONGLONG curBusy = HwReadGpuBusyCycles();
    if (g_DcvsLastQpc == 0 || now.QuadPart <= g_DcvsLastQpc) {
        g_DcvsLastQpc = now.QuadPart;
        g_DcvsLastBusy = curBusy;
        return passiveActive;
    }
    ULONGLONG elapsedUs = ((ULONGLONG)(now.QuadPart - g_DcvsLastQpc) * 1000000ULL) / (ULONGLONG)freq.QuadPart;
    if (elapsedUs < ((ULONGLONG)A740_DEVFREQ_POLL_MS * 1000ULL)) {
        return passiveActive;
    }
    ULONGLONG dBusy = (curBusy >= g_DcvsLastBusy) ? (curBusy - g_DcvsLastBusy) : 0ULL;
    g_DcvsLastQpc = now.QuadPart;
    g_DcvsLastBusy = curBusy;

    ULONGLONG busyUs = (dBusy * 1000ULL) / 19200ULL; /* 19.2 MHz XO clock -> us */
    if (busyUs > elapsedUs) busyUs = elapsedUs;
    ULONGLONG curHz = HwSm8650OppToFreqHz(curOpp);
    /* Smooth proportional target-utilization governor (45% target, [35%,55%] hold, >=75% panic->max) */
    ULONG busyPct = (ULONG)((busyUs * 100ULL) / elapsedUs);
    ULONGLONG desiredHz = A740DcvsComputeDesiredHz(busyUs, elapsedUs, curHz, HwSm8650OppToFreqHz(maxIdx));

    if (g_BoostMinHz > 0ULL) {
        if (now.QuadPart >= g_BoostEndQpc) {
            g_BoostMinHz = 0ULL;
        } else if (desiredHz < g_BoostMinHz) {
            desiredHz = g_BoostMinHz;
        }
    }

    ULONG minActiveOpp = A740_DCVS_ACTIVE_MIN_OPP_IDX;
    if (minActiveOpp > maxAllowedOpp) {
        minActiveOpp = maxAllowedOpp;
    }
    ULONG targetIdx = HwFreqToOppIdx(desiredHz, maxAllowedOpp);
    if (targetIdx < minActiveOpp) {
        targetIdx = minActiveOpp;
    }
    ULONG stockMax = (maxIdx < A740_SM8650_STOCK_MAX_OPP_IDX) ? maxIdx : A740_SM8650_STOCK_MAX_OPP_IDX;
    targetIdx = A740DcvsApplyTurboGate(targetIdx, stockMax, busyPct, peakMc,
                                       g_GpuCoolState, &g_TurboThermBlocked);
    targetIdx = A740DcvsApplyDownHysteresis(curOpp, targetIdx, maxAllowedOpp,
                                            &g_DcvsLowStreak, A740_DCVS_DOWN_HOLD_POLLS);
    if (targetIdx != curOpp) {
        if (HwDcvsSendVoteLocked(HwSm8650OppToPerfLvl(targetIdx), HwSm8650OppToBwIdx(targetIdx),
                                 HwSm8650OppToFreqHz(targetIdx), "DCVS_GOV")) {
            InterlockedExchange(&g_DcvsOppIdx, (LONG)targetIdx);
            g_DcvsVotes++;
            if (g_DcvsVotes <= 16u || (g_DcvsVotes % 64u) == 0u || targetIdx > stockMax) {
                LogPrint("hw: devfreq prop45 busy=%u%% Tgpu=%dC cool=%u -> opp=%u (%lluMHz bw=%u) votes=%u pep=%u\n",
                         busyPct, (int)(peakMc / 1000), g_GpuCoolState, targetIdx,
                         HwSm8650OppToFreqHz(targetIdx) / 1000000ULL, HwSm8650OppToBwIdx(targetIdx),
                         g_DcvsVotes, g_PepBoostHits);
            }
        }
    }
    return passiveActive;
}

static KSTART_ROUTINE HwDcvsThread;
static VOID HwDcvsThread(PVOID Ctx)
{
    PVOID waits[2] = { &g_DcvsStopEvent, &g_DcvsWakeEvent };
    UNREFERENCED_PARAMETER(Ctx);
    for (;;) {
        BOOLEAN passive = FALSE;
        BOOLEAN sleeping = FALSE;
        KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
        passive = HwDcvsTickLocked();
        sleeping = (g_Sched.active_fstate != 0u) ? TRUE : FALSE;
        KeReleaseMutex(&g_DcvsLock, FALSE);

        /* Suspend 20ms devfreq polling completely while GPU is in F2 (display off); F0 wake signals g_DcvsWakeEvent. */
        LARGE_INTEGER delay;
        PLARGE_INTEGER pDelay = NULL;
        if (!sleeping) {
            delay.QuadPart = -((LONGLONG)(passive ? A740_THERMAL_PASSIVE_POLL_MS : A740_DEVFREQ_POLL_MS) * 10000LL);
            pDelay = &delay;
        }
        NTSTATUS wt = KeWaitForMultipleObjects(2, waits, WaitAny, Executive, KernelMode, FALSE, pDelay, NULL);
        if (wt == STATUS_WAIT_0) {
            break;
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID HwDcvsThreadStart(VOID)
{
    HANDLE hThread = NULL;
    PETHREAD thObj = NULL;
    if (!g_DcvsStopInit || g_DcvsThread != NULL) return;
    KeClearEvent(&g_DcvsStopEvent);
    if (g_PepBoostCbReg == NULL) {
        UNICODE_STRING cbName;
        OBJECT_ATTRIBUTES cbOa;
        RtlInitUnicodeString(&cbName, L"\\Callback\\Tb710PepBoost");
        InitializeObjectAttributes(&cbOa, &cbName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT | OBJ_KERNEL_HANDLE, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&g_PepBoostCbObj, &cbOa, TRUE, TRUE)) && g_PepBoostCbObj != NULL) {
            g_PepBoostCbReg = ExRegisterCallback(g_PepBoostCbObj, HwPepBoostCallback, NULL);
            LogPrint("hw: GPU Touch/LaunchBoost callback: %s\n", g_PepBoostCbReg ? "OK" : "REGFAIL");
        }
    }
    if (NT_SUCCESS(PsCreateSystemThread(&hThread, THREAD_ALL_ACCESS, NULL, NULL, NULL, HwDcvsThread, NULL))) {
        if (NT_SUCCESS(ObReferenceObjectByHandle(hThread, SYNCHRONIZE, *PsThreadType, KernelMode, (PVOID *)&thObj, NULL))) {
            g_DcvsThread = thObj;
        }
        ZwClose(hThread);
    }
}

static VOID HwDcvsThreadStop(VOID)
{
    if (g_PepBoostCbReg != NULL) {
        ExUnregisterCallback(g_PepBoostCbReg);
        g_PepBoostCbReg = NULL;
    }
    if (g_PepBoostCbObj != NULL) {
        ObDereferenceObject(g_PepBoostCbObj);
        g_PepBoostCbObj = NULL;
    }
    if (g_DcvsThread != NULL) {
        if (g_DcvsStopInit) {
            KeSetEvent(&g_DcvsStopEvent, IO_NO_INCREMENT, FALSE);
        }
        KeWaitForSingleObject(g_DcvsThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_DcvsThread);
        g_DcvsThread = NULL;
    }
}

static BOOLEAN HwRestoreBaseIrqMaskSyncCb(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    if (g_HwTeardown || !g_HwReady || g_HwWedged || g_Kgsl == NULL) {
        return TRUE;
    }
    ULONG wantMask = (InterlockedCompareExchange(&g_FenceIrqArmed, 0, 0) != 0)
                     ? A740_RBBM_INT_ACTIVE_MASK : A740_RBBM_INT_BASE_MASK;
    if ((KgslR32(0x0038u) & A740_RBBM_INT_CP_SW) == 0u) {
        KgslW32(0x0038u, wantMask);
        DsbSy();
    }
    return TRUE;
}

NTSTATUS HwSetPowerFState(UINT FState)
{
    uint32_t gpuLvl = 9u, bwLvl = 9u;
    uint64_t freqHz = A740_MAX_FREQ_HZ;
    ULONG clamped = (FState > 2u) ? 2u : FState;
    BOOLEAN needResumeHw = (clamped == 0u);
    BOOLEAN transitioned = FALSE;

    A740IfpcFStateToOpp(clamped, &gpuLvl, &bwLvl, &freqHz);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_SUCCESS;
    }

    /* Strict lock hierarchy: g_HwLock -> g_DcvsLock (only F0 resume touches GX/IRQ under g_HwLock) */
    if (needResumeHw) {
        KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    }
    KeWaitForSingleObject(&g_DcvsLock, Executive, KernelMode, FALSE, NULL);
    if (clamped == 0u) {
        /* Restore APPS DRV2 CX/MX/MXC to NOMINAL before GMU ramps or display panel wakes */
        HwApplySleepArcVotesLocked(FALSE);
        ULONG maxIdx = HwSm8650MaxOppIdx();
        ULONG maxAllowed = (g_GpuCoolState < maxIdx) ? (maxIdx - g_GpuCoolState) : 0u;
        ULONG userCapOpp = HwUserGpuCapOppIdx();
        if (userCapOpp < maxAllowed) maxAllowed = userCapOpp;
        ULONG curOpp = (ULONG)InterlockedCompareExchange(&g_DcvsOppIdx, 0, 0);
        ULONG opp = (curOpp <= maxAllowed) ? curOpp : maxAllowed;
        gpuLvl = HwSm8650OppToPerfLvl(opp);
        bwLvl  = HwSm8650OppToBwIdx(opp);
        freqHz = HwSm8650OppToFreqHz(opp);
    } else if (clamped >= 2u && g_HwReady && !g_HwWedged) {
        /* Wait briefly for any in-flight GPU work to retire before dropping DDR BW vote to 0 */
        ULONG lastF = HwLastSubmittedFence();
        for (ULONG w = 0u; w < 50u && !HwIsFenceDone(lastF); w++) {
            SleepMs(1u);
        }
    }
    if (g_HwReady && !g_HwWedged && g_HfiVa != NULL) {
        if (g_Sched.active_fstate != clamped) {
            if (HwDcvsSendVoteLocked(gpuLvl, bwLvl, freqHz, "DCVS_FSTATE")) {
                g_Sched.active_fstate = clamped;
                g_Sched.ifpc_transitions++;
                transitioned = TRUE;
                if (clamped == 2u) {
                    InterlockedIncrement(&g_SuspendCount);
                    HwApplySleepArcVotesLocked(TRUE);
                }
                if (clamped == 0u) {
                    LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
                    InterlockedExchange(&g_GpuInactive, 0);
                    g_DcvsLastQpc = nowQpc;
                    InterlockedExchange64(&g_LastSubmitQpc, nowQpc);
                    g_DcvsLastBusy = HwReadGpuBusyCycles();
                }
                InterlockedExchange(&g_CurrentFState, (LONG)clamped);
                if (g_Sched.ifpc_transitions <= 16u || (g_Sched.ifpc_transitions % 64u) == 0u) {
                    LogPrint("hw: PoFx F%u -> GMU DCVS(gpu=%u bw=%u freq=%lluMHz ifpc=%u count=%u)\n",
                             clamped, gpuLvl, bwLvl, freqHz / 1000000ULL,
                             g_IfpcEnabled ? 1u : 0u, g_Sched.ifpc_transitions);
                }
            }
        }
    } else {
        InterlockedExchange(&g_CurrentFState, (LONG)clamped);
        InterlockedExchange64(&g_CurrentFreqHz, (LONGLONG)freqHz);
    }
    KeReleaseMutex(&g_DcvsLock, FALSE);

    if (transitioned && clamped == 0u && g_DcvsStopInit) {
        KeSetEvent(&g_DcvsWakeEvent, IO_NO_INCREMENT, FALSE);
    }

    /* On S0ix resume (F2/F1 -> F0), ensure GX AHB fence is open and base RBBM IRQ mask is armed (DIRQL-synchronized) */
    if (needResumeHw) {
        if (transitioned && g_HwReady && !g_HwWedged && HwKeepaliveVote(TRUE)) {
            (void)GxAxiGateOpen();
            if (g_DxgkSyncValid && g_DxgkSync.DxgkCbSynchronizeExecution != NULL) {
                BOOLEAN syncRet = FALSE;
                NTSTATUS sst = g_DxgkSync.DxgkCbSynchronizeExecution(
                    g_DxgkSync.DeviceHandle, HwRestoreBaseIrqMaskSyncCb, NULL, 0u, &syncRet);
                if (!NT_SUCCESS(sst)) {
                    (void)HwRestoreBaseIrqMaskSyncCb(NULL);
                }
            } else {
                (void)HwRestoreBaseIrqMaskSyncCb(NULL);
            }
            (void)HwKeepaliveVote(FALSE);
        }
        KeReleaseMutex(&g_HwLock, FALSE);
    }
    return STATUS_SUCCESS;
}

UINT HwCurrentFState(VOID)
{
    return (UINT)InterlockedCompareExchange(&g_CurrentFState, 0, 0);
}

ULONGLONG HwCurrentFreqHz(VOID)
{
    LONGLONG hz = InterlockedCompareExchange64(&g_CurrentFreqHz, 0, 0);
    return (hz > 0) ? (ULONGLONG)hz : g_Sm8650MaxFreqHz;
}

BOOLEAN HwHasRayTracing(VOID)
{
    return g_HasRayTracing;
}

ULONGLONG HwMaxFreqHz(VOID)
{
    return g_Sm8650MaxFreqHz;
}

BOOLEAN HwIfpcEnabled(VOID)
{
    return g_IfpcEnabled;
}

typedef struct _A740_FLUSH_CTX {
    ULONG   Ring;
    ULONG   NewWptr;
    ULONG   Seq;
    BOOLEAN RestoredMask;
    BOOLEAN UnstuckIrq;
    ULONG   PrevMask;
    ULONG   StuckSt;
    ULONG   StuckMask;
    ULONG   StuckIrqs;
    ULONG   StuckIsrEntries;
    ULONG   StuckCpInt;
    ULONG   StuckRbbm;
    ULONG   StuckCurRing;
    ULONG   StuckPreemptCnt;
} A740_FLUSH_CTX;

/* Exact mainline a6xx_flush() + a6xx_preempt_trigger() synchronized with HwIsr() at DIRQL */
static BOOLEAN HwSubmitFlushSyncCb(PVOID Context)
{
    A740_FLUSH_CTX *fc = (A740_FLUSH_CTX *)Context;
    ULONG r = fc->Ring;

    if (g_HwTeardown) {
        return TRUE;
    }
    /* DIRQL-serialized RBBM_INT_0 health check (never races HwIsr on 0x0037/0x0038!).
     * Under on-demand one-shot fence IRQs, BIT(20) is intentionally masked when g_FenceIrqArmed==0;
     * only ensure CP_SW stays unmasked and flag stuck BIT(20) if it remained armed across 64 submits
     * without an ISR firing. */
    if ((fc->Seq & 63u) == 0u) {
        ULONG mask = KgslR32(0x0038u);
        ULONG curIrqs = (ULONG)InterlockedCompareExchange(&g_IrqCount, 0, 0);
        LONG armed = InterlockedCompareExchange(&g_FenceIrqArmed, 0, 0);
        if ((mask & A740_RBBM_INT_CP_SW) == 0u) {
            ULONG restore = armed ? A740_RBBM_INT_ACTIVE_MASK : A740_RBBM_INT_BASE_MASK;
            KgslW32(0x0038u, mask | restore);
            DsbSy();
            fc->RestoredMask = TRUE;
            fc->PrevMask = mask;
        } else if (armed != 0 && (mask & A740_RBBM_INT_FENCE_BITS) != 0u &&
                   curIrqs == g_LastCheckedIrqCount) {
            ULONG st0 = KgslR32(0x0201u);
            if ((st0 & A740_RBBM_INT_FENCE_BITS) != 0u) {
                LONG preSt = InterlockedCompareExchange(&g_PreemptState, 0, 0);
                ULONG clearBits = st0;
                fc->UnstuckIrq = TRUE;
                fc->StuckSt = st0;
                fc->StuckMask = mask;
                fc->StuckIrqs = curIrqs;
                fc->StuckIsrEntries = (ULONG)InterlockedCompareExchange(&g_IsrEntries, 0, 0);
                fc->StuckCpInt = KgslR32(0x0823u);
                fc->StuckRbbm = KgslR32(0x0210u);
                fc->StuckCurRing = g_CurRing;
                fc->StuckPreemptCnt = (ULONG)InterlockedCompareExchange(&g_PreemptCount, 0, 0);
                /* SPI 300 has not been delivered (gic300=1/1/0, irqs/isr frozen).
                 * Previously this only cleared the latch and left all work to the IRQ;
                 * preemption then fell back to the 50 ms reconcile guard and display
                 * flips waited ~50 ms. Service the latched bits here like HwIsr does. */
                if ((st0 & A740_RBBM_INT_CP_SW) != 0u && preSt == A740_PREEMPT_TRIGGERED) {
                    /* Leave CP_SW latched: HwPreemptReconcileDirql() below will complete
                     * the switch only once CNTL.STOP is clear (and will clear the latch). */
                    clearBits &= ~A740_RBBM_INT_CP_SW;
                }
                KgslW32(0x0038u, A740_RBBM_INT_BASE_MASK);
                if (clearBits != 0u) {
                    KgslW32(0x0037u, clearBits);
                }
                DsbSy();
                if ((st0 & A740_RBBM_INT_ERROR_BITS) != 0u) {
                    g_LastRbbmFault = st0;
                    g_PendingErrStatus |= (st0 & A740_RBBM_INT_ERROR_BITS);
                    InterlockedIncrement(&g_ErrIrqCount);
                }
                if ((st0 & A740_RBBM_INT_FENCE_BITS) != 0u) {
                    InterlockedIncrement(&g_FenceIrqCount);
                }
                (void)KgslR32(0x0201u);
                InterlockedExchange(&g_FenceIrqArmed, 0);
            }
        }
        g_LastCheckedIrqCount = curIrqs;
    }

    g_RingWptr[r] = fc->NewWptr;
    InterlockedExchange((volatile LONG *)&g_RingSubmittedFence[r], (LONG)fc->Seq);
    g_FenceToRing[fc->Seq & 1023u] = (UCHAR)r;
    if (g_PreemptRecVa[r] != NULL) {
        g_PreemptRecVa[r]->wptr = fc->NewWptr;
    }
    DmbSy();

    if (g_ActiveRings <= 1u) {
        HwFencedWriteDirql(0x0807u, fc->NewWptr, 1u);
        return TRUE;
    }
    HwPreemptReconcileDirql();
    if (InterlockedCompareExchange(&g_PreemptState, 0, 0) == A740_PREEMPT_NONE && g_CurRing == r) {
        HwFencedWriteDirql(0x0807u, fc->NewWptr, 1u);
        g_RingRestoreWptr[r] = FALSE;
    } else {
        g_RingRestoreWptr[r] = TRUE;
        HwPreemptTriggerDirql();
    }
    /* If another ring still has pending work (e.g. Ring 2 waiting behind active Ring 0),
     * arm one-shot BIT(20) CP_CACHE_FLUSH_TS at DIRQL so the active ring's completion
     * immediately triggers preemption to the waiting ring instead of starving! */
    if (HwAnyOtherRingPendingDirql()) {
        HwArmFenceIrqDirql();
    }
    return TRUE;
}

static BOOLEAN HwPreemptTriggerSyncCb(PVOID Context)
{
    (void)Context;
    if (!g_HwTeardown) {
        HwPreemptTriggerDirql();
    }
    return TRUE;
}

VOID HwTriggerPreempt(ULONG TargetRing)
{
    (void)TargetRing;
    if (g_HwTeardown || KeGetCurrentIrql() != PASSIVE_LEVEL || !g_HwReady || g_HwWedged || g_ActiveRings <= 1u) {
        return;
    }
    if (g_DxgkSyncValid && g_DxgkSync.DxgkCbSynchronizeExecution != NULL) {
        BOOLEAN syncRet = FALSE;
        (void)g_DxgkSync.DxgkCbSynchronizeExecution(
            g_DxgkSync.DeviceHandle, HwPreemptTriggerSyncCb, NULL, 0u, &syncRet);
    } else {
        HwPreemptTriggerDirql();
    }
}

NTSTATUS HwSubmitPrioEx(ULONG Prio, A740_AS *As, const ULONGLONG *IbIova, const ULONG *IbDwords,
                        const BOOLEAN *IbIsCtxRestore, ULONG Count, PULONG Fence)
{
    ULONG ring = (g_ActiveRings > 1u) ? A740SchedClampPrio(Prio) : 0u;
    uint32_t smmuPkt[A740_SMMU_SWITCH_MAX_DWORDS];
    uint32_t smmuDw = 0u;
    uint32_t pseudoPkt[24];
    uint32_t pseudoDw = 0u;
    A740_AS *targetAs = NULL;
    BOOLEAN sameCtx = FALSE;
    ULONG emitCount = 0u;
    ULONG need, wptr, seq, totalDwords = 0;
    BOOLEAN space = FALSE;
    ULONGLONG vaMemptrs = g_KernVaBase + A740_OFF_MEMPTRS;
    ULONGLONG vaFenceBr = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BR) * 4ULL;
    ULONGLONG vaFenceBv = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_FENCE_BV) * 4ULL;
    ULONGLONG vaTtbr0Mem = vaMemptrs + (MEMPTRS_RING(ring) + MEMPTRS_OFF_TTBR0_LO) * 4ULL;

    if (!g_HwReady || g_RingVa[ring] == NULL || g_Kgsl == NULL) return STATUS_DEVICE_NOT_READY;
    if (Count == 0 || Count > 512u) return STATUS_INVALID_PARAMETER;

    /* Auto-boost out of F1/F2 S0ix sleep back to active F0 OPP before executing 3D workload */
    if (InterlockedCompareExchange(&g_CurrentFState, 0, 0) != 0) {
        (void)HwSetPowerFState(0u);
    }
    HwDcvsOnSubmitFast();

    KeWaitForSingleObject(&g_HwLock, Executive, KernelMode, FALSE, NULL);
    if (!g_HwReady || g_HwWedged) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_DEVICE_HARDWARE_ERROR;
    }

    /* Capture any asynchronous RBBM error IRQ into adreno740_crash.log cleanly at PASSIVE_LEVEL */
    ULONG errSt = InterlockedExchange((volatile LONG *)&g_PendingErrStatus, 0);
    if (errSt != 0u) {
        if (HwKeepaliveVote(TRUE)) {
            HwDumpFaultStateLocked("rbbm_err_irq", errSt);
            (void)HwKeepaliveVote(FALSE);
        }
    }

    /* Mainline a7xx_submit() + a6xx_set_pagetable(): emit real CP_SMMU_TABLE_UPDATE (0x53)
     * whenever the submitting context uses a different TTBR0 / ASID / CtxSeqno on this ring!
     * Also decide CTX_RESTORE_BUF skipping strictly under g_HwLock (matching Linux ring->cur_ctx_seqno)
     * so concurrent submits from two devices or a GPU recovery can NEVER skip CTX_RESTORE_BUF after
     * CP_RESET_CONTEXT_STATE(ALL) or hardware reset. */
    targetAs = (g_SplitPagetables && As != NULL && As->L1Pa != 0ULL) ? As : g_DefaultAs;
    if (g_SplitPagetables && targetAs != NULL &&
        (targetAs->L1Pa != g_RingTtbr0Pa[ring] ||
         targetAs->Asid != g_RingAsid[ring] ||
         targetAs->CtxSeqno != g_RingCtxSeqno[ring])) {
        ULONG prevSeq = g_RingSubmittedFence[ring];
        smmuDw = A740EmitSmmuTableUpdate(smmuPkt, A740_SMMU_SWITCH_MAX_DWORDS,
                                         targetAs->L1Pa, targetAs->Asid, 0u,
                                         vaFenceBr, prevSeq,
                                         vaTtbr0Mem, targetAs->CtxSeqno);
    }
    sameCtx = (smmuDw == 0u && targetAs != NULL &&
               targetAs->CtxSeqno != 0u &&
               targetAs->CtxSeqno == g_RingCtxSeqno[ring]);
    for (ULONG i = 0u; i < Count; i++) {
        if (IbIsCtxRestore != NULL && IbIsCtxRestore[i] && sameCtx) {
            continue;
        }
        emitCount++;
    }
    if (emitCount == 0u) {
        ULONG doneF = g_RingSubmittedFence[ring];
        KeReleaseMutex(&g_HwLock, FALSE);
        *Fence = (doneF != 0u) ? doneF : HwCompletedFence();
        return STATUS_SUCCESS;
    }
    if (g_ActiveRings > 1u) {
        ULONGLONG recIova  = g_KernVaBase + A740_OFF_PREEMPT_REC_BASE + (ULONGLONG)ring * A740_PREEMPT_REC_STRIDE;
        ULONGLONG postIova = g_KernVaBase + A740_OFF_PREEMPT_POSTAMBLE;
        pseudoDw = A740EmitSetPseudoReg(pseudoPkt, 24u, recIova, postIova, g_PostambleLen);
    }

    need = 64u + smmuDw + pseudoDw + 4u * emitCount;
    if (need >= KGSL_RING_DWORDS) {
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_INVALID_PARAMETER;
    }

    wptr = g_RingWptr[ring];
    if (!HwKeepaliveVote(TRUE)) {
        LogPrint("hw: submit keepalive AHB fence timeout (ctrl=0x%x)\n",
                 g_Gmu ? GmuDwR32(0x23B10u) : 0u);
        g_HwWedged = TRUE;
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_TIMEOUT;
    }
    for (ULONG ms = 0; ms < 2000u; ms++) {
        ULONG rptr = (ring == g_CurRing)
                     ? (KgslR32(0x0806u) & KGSL_RING_MASK)
                     : (g_MemptrsVa[MEMPTRS_RING(ring) + MEMPTRS_OFF_RPTR] & KGSL_RING_MASK);
        if (((rptr - wptr - 1u) & KGSL_RING_MASK) >= need) { space = TRUE; break; }
        if (ms == 1u || (ms & 15u) == 0u) {
            HwArmFenceIrq();
        }
        SleepMs(1u);
    }
    if (!space) {
        (void)HwKeepaliveVote(FALSE);
        g_HwWedged = TRUE;
        KeReleaseMutex(&g_HwLock, FALSE);
        return STATUS_TIMEOUT;
    }

    seq = g_NextFence++;
    if (g_NextFence == 0) g_NextFence = 1;
    g_FenceToRing[seq & 1023u] = (UCHAR)ring;
    if (targetAs != NULL) {
        targetAs->LastSubmitFence = seq;
        if (targetAs->Asid < A740_ASID_TABLE_SIZE) {
            InterlockedExchange(&g_AsidLastFence[targetAs->Asid], (LONG)seq);
        }
    }
    A740SchedOnSubmit(&g_Sched, ring, seq);
    volatile ULONG *rva = g_RingVa[ring];
    ULONG n = 0;
#define RW(v) do { rva[(wptr + n++) & KGSL_RING_MASK] = (ULONG)(v); } while (0)
    /* Exact mainline Linux a7xx_submit() (a6xx_gpu.c:499-633):
     * Never toggle CP_SET_PROTECTED_MODE (0x5F) per-submit in BOTH mode on A7xx!
     * HW APRIV (CP_APRIV_CNTL=0x6F / CP_BV_APRIV_CNTL=0x0F) keeps RB privileged and IB1/IB2 protected;
     * toggling 0x5F in BOTH mode raced BV against BR across IB1 boundaries and stalled CP (0x00800005). */
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_SYNC | A740_CP_THREAD_BR);
    if (smmuDw > 0u) {
        for (uint32_t k = 0u; k < smmuDw; k++) {
            RW(smmuPkt[k]);
        }
        g_RingTtbr0Pa[ring] = targetAs->L1Pa;
        g_RingAsid[ring] = targetAs->Asid;
        g_RingCtxSeqno[ring] = targetAs->CtxSeqno;
        g_ActiveTtbr0Pa = targetAs->L1Pa;
        g_ActiveAsid = targetAs->Asid;
    } else if (targetAs != NULL) {
        g_RingCtxSeqno[ring] = targetAs->CtxSeqno;
    }
    if (pseudoDw > 0u) {
        for (uint32_t k = 0u; k < pseudoDw; k++) {
            RW(pseudoPkt[k]);
        }
    }
    /* Sync BR+BV before entering user IB1 so BV never races BR's CACHE_INVALIDATE/WFI/pseudoReg! */
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH);
    RW(Pm4Type7(0x65u, 1u)); RW(0x00000101u); /* CP_SET_MARKER: IFPC_DISABLE */
    if (g_ActiveRings > 1u) {
        RW(Pm4Type7(0x65u, 1u)); RW(0x0000000Du); /* IB1LIST start */
    }
    for (ULONG i = 0; i < Count; i++) {
        if (IbIsCtxRestore != NULL && IbIsCtxRestore[i] && sameCtx) {
            continue;
        }
        RW(Pm4Type7(0x3Fu, 3u));
        RW((ULONG)IbIova[i]);
        RW((ULONG)(IbIova[i] >> 32));
        RW(IbDwords[i]);
        totalDwords += IbDwords[i];
    }
    if (g_ActiveRings > 1u) {
        RW(Pm4Type7(0x65u, 1u)); RW(0x0000000Eu); /* IB1LIST end */
    }
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BR);
    RW(Pm4Type4(0x0885u, 1u)); RW(seq);
    RW(Pm4Type7(0x46u, 1u)); RW(24u);         /* CCU_INVALIDATE_DEPTH */
    RW(Pm4Type7(0x46u, 1u)); RW(25u);         /* CCU_INVALIDATE_COLOR */
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BV);
    RW(Pm4Type7(0x46u, 4u)); RW(0x08000031u);
    RW((ULONG)vaFenceBv); RW((ULONG)(vaFenceBv >> 32)); RW(seq);
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BR);
    RW(Pm4Type7(0x14u, 4u)); RW(0u);
    RW((ULONG)vaFenceBv); RW((ULONG)(vaFenceBv >> 32)); RW(seq);
    RW(Pm4Type7(0x46u, 4u)); RW(0x88000031u);
    RW((ULONG)vaFenceBr); RW((ULONG)(vaFenceBr >> 32)); RW(seq);
    RW(Pm4Type7(0x17u, 1u)); RW(A740_CP_THREAD_BOTH);
    RW(Pm4Type7(0x65u, 1u)); RW(0x00000100u); /* IFPC_ENABLE */
    if (g_ActiveRings > 1u) {
        /* Mainline a6xx_flush_yield(): CP_CONTEXT_SWITCH_YIELD so higher-prio rings preempt cleanly */
        RW(Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u));
        RW(0u); RW(0u); RW(1u); RW(0u);
    }
#undef RW

    A740_FLUSH_CTX fc;
    RtlZeroMemory(&fc, sizeof(fc));
    fc.Ring = ring;
    fc.NewWptr = (wptr + n) & KGSL_RING_MASK;
    fc.Seq = seq;

    DmbSy();

    if (g_DxgkSyncValid && g_DxgkSync.DxgkCbSynchronizeExecution != NULL) {
        BOOLEAN syncRet = FALSE;
        NTSTATUS sst = g_DxgkSync.DxgkCbSynchronizeExecution(
            g_DxgkSync.DeviceHandle, HwSubmitFlushSyncCb, &fc, 0u, &syncRet);
        if (!NT_SUCCESS(sst)) {
            (void)HwSubmitFlushSyncCb(&fc);
        }
    } else {
        (void)HwSubmitFlushSyncCb(&fc);
    }
    (void)HwKeepaliveVote(FALSE);
    InterlockedExchange(&g_LastSubmittedFence, (LONG)seq);
    (void)totalDwords;
    *Fence = seq;
    BOOLEAN doLog = (seq <= 8u || (seq % 4096u) == 0u);
    ULONG logIrqs = doLog ? HwIrqCount() : 0u;
    ULONGLONG logBusy = doLog ? HwReadGpuBusyCycles() : 0ULL;
    UINT logFState = doLog ? HwCurrentFState() : 0u;
    ULONG logIntSt = doLog ? KgslR32(0x0201u) : 0u;
    USHORT logAsid = (targetAs != NULL) ? targetAs->Asid : g_ActiveAsid;
    static ULONG s_SwitchLog = 0;
    BOOLEAN logSwitch = (smmuDw > 0u && ++s_SwitchLog <= 16u);
    ULONGLONG logTtbr0 = targetAs ? targetAs->L1Pa : 0ULL;
    KeReleaseMutex(&g_HwLock, FALSE);

    if (fc.UnstuckIrq) {
        /* The fence IRQ could not be delivered; run the deferred completion work
         * HwDpc would have done now that we are back at PASSIVE_LEVEL. */
        HwDpc();
    }
    if (fc.RestoredMask) {
        LogPrint("hw: restored RBBM_INT_0_MASK (was 0x%08x) at seq=%u\n", fc.PrevMask, seq);
    }
    if (fc.UnstuckIrq) {
        static ULONG s_UnstuckLogs = 0;
        if (++s_UnstuckLogs <= 16u || (s_UnstuckLogs % 64u) == 0u) {
            ULONG gEn = 0, gP = 0, gA = 0, mEn = 0, mP = 0, mA = 0;
            ULONG gCtlr = 0, gGrp = 0, gPrio = 0, gCfg = 0;
            ULONGLONG gRouter = 0ULL;
            HwReadGicSpiState(A740_GIC_INTID_GPU, &gEn, &gP, &gA);
            HwReadGicSpiState(A740_GIC_INTID_MDSS, &mEn, &mP, &mA);
            HwReadGicSpiDetail(A740_GIC_INTID_GPU, &gCtlr, &gGrp, &gPrio, &gCfg, &gRouter);
            LogPrint("hw: unstuck RBBM_INT_0 (st=0x%08x mask=0x%08x irqs=%u isr=%u arms=%ld gic300=%u/%u/%u ctlr=0x%x grp=%u prio=0x%02x cfg=%u router=0x%llx gic83=%u/%u/%u cpInt=0x%x rbbm=0x%x curR=%u pre=%u cnt=%u) at seq=%u\n",
                     fc.StuckSt, fc.StuckMask, fc.StuckIrqs, fc.StuckIsrEntries,
                     InterlockedCompareExchange(&g_FenceIrqArmCount, 0, 0),
                     gEn, gP, gA, gCtlr, gGrp, gPrio, gCfg, gRouter,
                     mEn, mP, mA,
                     fc.StuckCpInt, fc.StuckRbbm, fc.StuckCurRing, fc.StuckPreemptCnt, s_UnstuckLogs, seq);
        }
    }
    if (logSwitch) {
        LogPrint("hw: CP_SMMU_TABLE_UPDATE emitted (asid=%u ttbr0=0x%llx dw=%u seq=%u)\n",
                 (ULONG)logAsid, logTtbr0, smmuDw, seq);
    }
    if (doLog) {
        ULONG gEn = 0, gP = 0, gA = 0;
        LONG trkSub = 0, trkDone = 0;
        HwReadGicSpiState(A740_GIC_INTID_GPU, &gEn, &gP, &gA);
        DdiTrackGetStats(&trkSub, &trkDone);
        LogPrint("hw: submit seq=%u ring=%u asid=%u hwIrqs=%u arms=%ld gic300=%u/%u/%u intSt=0x%x busyCycles=%llu fstate=F%u trk=%ld/%ld\n",
                 seq, ring, (ULONG)logAsid, logIrqs,
                 InterlockedCompareExchange(&g_FenceIrqArmCount, 0, 0),
                 gEn, gP, gA, logIntSt, logBusy, logFState, trkSub, trkDone);
    }
    return STATUS_SUCCESS;
}

NTSTATUS HwSubmitPrio(ULONG Prio, const ULONGLONG *IbIova, const ULONG *IbDwords, ULONG Count, PULONG Fence)
{
    return HwSubmitPrioEx(Prio, g_DefaultAs, IbIova, IbDwords, NULL, Count, Fence);
}

NTSTATUS HwSubmit(const ULONGLONG *IbIova, const ULONG *IbDwords, ULONG Count, PULONG Fence)
{
    return HwSubmitPrioEx(2u, g_DefaultAs, IbIova, IbDwords, NULL, Count, Fence);
}

/* Fine-grained per-AS VA & SMMU page-table operations (take ONLY As->Lock, never g_HwLock!) */
ULONGLONG HwAsVaAlloc(A740_AS *As, SIZE_T Size)
{
    ULONGLONG va;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return 0ULL;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    va = AsVaAllocLocked(target, Size);
    KeReleaseMutex(&target->Lock, FALSE);
    return va;
}

BOOLEAN HwAsVaReserve(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    BOOLEAN ok;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return FALSE;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsVaReserveLocked(target, Va, Size);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok;
}

VOID HwAsVaFree(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    AsVaFreeLocked(target, Va, Size);
    KeReleaseMutex(&target->Lock, FALSE);
}

NTSTATUS HwAsMapMdl(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent)
{
    BOOLEAN ok;
    ULONGLONG attr;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL || Mdl == NULL || Size == 0) return STATUS_INVALID_PARAMETER;
    if (Coherent) {
        attr = ReadOnly ? K_ATTR_GPU_RO_WB : K_ATTR_GPU_RW_WB;
    } else {
        attr = ReadOnly ? K_ATTR_GPU_RO : K_ATTR_GPU_RW;
    }
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsMapRangeLocked(target, Va, MmGetMdlPfnArray(Mdl), 0ULL, Size / PAGE_SIZE, attr);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok ? STATUS_SUCCESS : STATUS_NO_MEMORY;
}

BOOLEAN HwPrrSupported(VOID)
{
    return (g_PrrPagePa != 0ULL) ? TRUE : FALSE;
}

BOOLEAN HwPrrHwActive(VOID)
{
    return g_PrrHwActive;
}

NTSTATUS HwAsMapMdlSubrangeNoFlush(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T SrcOffsetBytes,
                                   SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent, PBOOLEAN OutNeedFlush)
{
    BOOLEAN ok;
    ULONGLONG attr;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    SIZE_T mdlBytes;
    const PFN_NUMBER *pfns;

    if (target == NULL || Mdl == NULL || Size == 0 ||
        (Va & (PAGE_SIZE - 1u)) != 0 || (SrcOffsetBytes & (PAGE_SIZE - 1u)) != 0 ||
        (Size & (PAGE_SIZE - 1u)) != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    mdlBytes = MmGetMdlByteCount(Mdl);
    if (SrcOffsetBytes > mdlBytes || Size > mdlBytes - SrcOffsetBytes) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Va < A740_VA_USER_START || Va > HwUserVaEnd() || Size > HwUserVaEnd() - Va) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Coherent) {
        attr = ReadOnly ? K_ATTR_GPU_RO_WB : K_ATTR_GPU_RW_WB;
    } else {
        attr = ReadOnly ? K_ATTR_GPU_RO : K_ATTR_GPU_RW;
    }
    pfns = MmGetMdlPfnArray(Mdl);
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsMapRangeLockedEx(target, Va, pfns + (SrcOffsetBytes >> PAGE_SHIFT), 0ULL,
                            Size >> PAGE_SHIFT, attr, FALSE, OutNeedFlush);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok ? STATUS_SUCCESS : STATUS_NO_MEMORY;
}

NTSTATUS HwAsMapMdlSubrange(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T SrcOffsetBytes,
                            SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent)
{
    BOOLEAN needFlush = FALSE;
    NTSTATUS st = HwAsMapMdlSubrangeNoFlush(As, Va, Mdl, SrcOffsetBytes, Size, ReadOnly, Coherent, &needFlush);
    if (NT_SUCCESS(st) && needFlush) {
        HwAsFlushTlb(As);
    }
    return st;
}

NTSTATUS HwAsMapNullNoFlush(A740_AS *As, ULONGLONG Va, SIZE_T Size, PBOOLEAN OutNeedFlush)
{
    BOOLEAN ok;
    ULONGLONG attr;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;

    if (target == NULL || Size == 0 || g_PrrPagePa == 0ULL ||
        (Va & (PAGE_SIZE - 1u)) != 0 || (Size & (PAGE_SIZE - 1u)) != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Va < A740_VA_USER_START || Va > HwUserVaEnd() || Size > HwUserVaEnd() - Va) {
        return STATUS_INVALID_PARAMETER;
    }
    /* When hardware SMMU PRR is active (CB_ACTLR.PRR=1 & PRR_CFG=g_PrrPagePa), map RW so
     * GPU sparse writes silently drop without permission faults while reads return 0 and
     * .rck instructions report non-resident; if PRR HW were inactive, map RO to protect the zero page. */
    attr = g_PrrHwActive ? K_ATTR_GPU_RW_WB : K_ATTR_GPU_RO_WB;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    ok = AsMapRepeatPageLockedEx(target, Va, g_PrrPagePa, Size >> PAGE_SHIFT, attr, FALSE, OutNeedFlush);
    KeReleaseMutex(&target->Lock, FALSE);
    return ok ? STATUS_SUCCESS : STATUS_NO_MEMORY;
}

NTSTATUS HwAsMapNull(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    BOOLEAN needFlush = FALSE;
    NTSTATUS st = HwAsMapNullNoFlush(As, Va, Size, &needFlush);
    if (NT_SUCCESS(st) && needFlush) {
        HwAsFlushTlb(As);
    }
    return st;
}

BOOLEAN HwAsUnmapNoFlush(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    BOOLEAN unmapped = FALSE;
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL || Va == 0ULL || Size == 0) return FALSE;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    unmapped = AsUnmapRangeLocked(target, Va, Size / PAGE_SIZE, FALSE);
    KeReleaseMutex(&target->Lock, FALSE);
    return unmapped;
}

VOID HwAsFlushTlb(A740_AS *As)
{
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL) return;
    Cb0TlbInvalidateAsid(target->Asid);
}

VOID HwAsUnmap(A740_AS *As, ULONGLONG Va, SIZE_T Size)
{
    A740_AS *target = (As != NULL) ? As : g_DefaultAs;
    if (target == NULL || Va == 0ULL || Size == 0) return;
    KeWaitForSingleObject(&target->Lock, Executive, KernelMode, FALSE, NULL);
    (void)AsUnmapRangeLocked(target, Va, Size / PAGE_SIZE, TRUE);
    KeReleaseMutex(&target->Lock, FALSE);
}

ULONGLONG VaAlloc(SIZE_T Size)                  { return HwAsVaAlloc(g_DefaultAs, Size); }
BOOLEAN   VaReserve(ULONGLONG Va, SIZE_T Size)  { return HwAsVaReserve(g_DefaultAs, Va, Size); }
VOID      VaFree(ULONGLONG Va, SIZE_T Size)     { HwAsVaFree(g_DefaultAs, Va, Size); }
NTSTATUS  MmuMap(ULONGLONG Va, PMDL Mdl, SIZE_T Size, BOOLEAN ReadOnly)
{
    return HwAsMapMdl(g_DefaultAs, Va, Mdl, Size, ReadOnly, TRUE);
}
VOID MmuUnmap(ULONGLONG Va, SIZE_T Size)        { HwAsUnmap(g_DefaultAs, Va, Size); }

/* Lock-free physical page allocators (called OUTSIDE g_BoLock and g_HwLock for fine-grained locking!) */
PMDL TgAllocPhysicalMdl(SIZE_T Size)
{
    PHYSICAL_ADDRESS lo, hi, skip;
    PMDL mdl;
    PPFN_NUMBER pfns;
    SIZE_T pages = Size / PAGE_SIZE;

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    skip.QuadPart = 0;
    mdl = MmAllocatePagesForMdlEx(lo, hi, skip, Size, MmCached, MM_ALLOCATE_FULLY_REQUIRED);
    if (mdl == NULL) return NULL;

    pfns = MmGetMdlPfnArray(mdl);
    for (SIZE_T i = 0; i < pages; i++) {
        if ((ULONGLONG)pfns[i] >= (1ULL << 24)) {
            MmFreePagesFromMdl(mdl);
            ExFreePool(mdl);
            return NULL;
        }
    }
    return mdl;
}

VOID TgFreePhysicalMdl(PMDL Mdl, PVOID KernelVa)
{
    if (Mdl == NULL) return;
    if (KernelVa != NULL) MmUnmapLockedPages(KernelVa, Mdl);
    MmFreePagesFromMdl(Mdl);
    ExFreePool(Mdl);
}

/* Pre-reserved <4 GiB contiguous WC scanout pool (6 x 25.6 MB) for DWM 3200x2000 swapchains
 * so <4 GiB fragmentation never forces 1/3 of flips onto CPU WC memcpy. */
#define A740_SCANOUT_POOL_SLOTS      6u
#define A740_SCANOUT_POOL_MIN_BYTES  ROUND_TO_PAGES(3048u * 2032u * 4u)
#define A740_SCANOUT_POOL_SLOT_BYTES ROUND_TO_PAGES(3200u * 2000u * 4u)
#define A740_QSEED_POOL_SLOTS        24u
#define A740_QSEED_POOL_SLOT_BYTES   ROUND_TO_PAGES(1600u * 1000u * 4u)

typedef struct _A740_SCANOUT_SLOT {
    PVOID     Kva;
    ULONGLONG BasePa;
    BOOLEAN   InUse;
} A740_SCANOUT_SLOT;

static KSPIN_LOCK        g_ScanoutPoolLock;
static BOOLEAN           g_ScanoutPoolLockInit = FALSE;
static A740_SCANOUT_SLOT g_ScanoutPool[A740_SCANOUT_POOL_SLOTS];
static A740_SCANOUT_SLOT g_QseedPool[A740_QSEED_POOL_SLOTS];

VOID TgContigPoolInit(VOID)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    ULONG ready = 0u;

    if (!g_ScanoutPoolLockInit) {
        KeInitializeSpinLock(&g_ScanoutPoolLock);
        RtlZeroMemory(g_ScanoutPool, sizeof(g_ScanoutPool));
        g_ScanoutPoolLockInit = TRUE;
    }
    lo.QuadPart = 0x80000000LL;
    hi.QuadPart = 0xFFFFFFFFLL;
    bound.QuadPart = 0;
    for (ULONG i = 0u; i < A740_SCANOUT_POOL_SLOTS; i++) {
        if (g_ScanoutPool[i].Kva != NULL) {
            ready++;
            continue;
        }
        PVOID kva = MmAllocateContiguousMemorySpecifyCache(A740_SCANOUT_POOL_SLOT_BYTES, lo, hi, bound, MmWriteCombined);
        if (kva == NULL) {
            break;
        }
        PHYSICAL_ADDRESS pa = MmGetPhysicalAddress(kva);
        if (pa.QuadPart == 0 || ((ULONGLONG)pa.QuadPart + A740_SCANOUT_POOL_SLOT_BYTES) > 0x100000000ULL) {
            MmFreeContiguousMemorySpecifyCache(kva, A740_SCANOUT_POOL_SLOT_BYTES, MmWriteCombined);
            continue;
        }
        RtlZeroMemory(kva, A740_SCANOUT_POOL_SLOT_BYTES);
        KIRQL irql;
        KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
        if (g_ScanoutPool[i].Kva == NULL) {
            g_ScanoutPool[i].Kva = kva;
            g_ScanoutPool[i].BasePa = (ULONGLONG)pa.QuadPart;
            g_ScanoutPool[i].InUse = FALSE;
            kva = NULL;
            ready++;
        }
        KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
        if (kva != NULL) {
            MmFreeContiguousMemorySpecifyCache(kva, A740_SCANOUT_POOL_SLOT_BYTES, MmWriteCombined);
        }
    }
    LogPrint("hw: scanout contig pool ready %u/%u slots (%llu MB each <4GiB WC)\n",
             ready, A740_SCANOUT_POOL_SLOTS, A740_SCANOUT_POOL_SLOT_BYTES / (1024ULL * 1024ULL));

    {
        ULONG qready = 0u;
        for (ULONG i = 0u; i < A740_QSEED_POOL_SLOTS; i++) {
            if (g_QseedPool[i].Kva != NULL) {
                qready++;
                continue;
            }
            PVOID kva = MmAllocateContiguousMemorySpecifyCache(A740_QSEED_POOL_SLOT_BYTES, lo, hi, bound, MmWriteCombined);
            if (kva == NULL) {
                break;
            }
            PHYSICAL_ADDRESS pa = MmGetPhysicalAddress(kva);
            if (pa.QuadPart == 0 || ((ULONGLONG)pa.QuadPart + A740_QSEED_POOL_SLOT_BYTES) > 0x100000000ULL) {
                MmFreeContiguousMemorySpecifyCache(kva, A740_QSEED_POOL_SLOT_BYTES, MmWriteCombined);
                continue;
            }
            RtlZeroMemory(kva, A740_QSEED_POOL_SLOT_BYTES);
            KIRQL irql;
            KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
            if (g_QseedPool[i].Kva == NULL) {
                g_QseedPool[i].Kva = kva;
                g_QseedPool[i].BasePa = (ULONGLONG)pa.QuadPart;
                g_QseedPool[i].InUse = FALSE;
                kva = NULL;
                qready++;
            }
            KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
            if (kva != NULL) {
                MmFreeContiguousMemorySpecifyCache(kva, A740_QSEED_POOL_SLOT_BYTES, MmWriteCombined);
            }
        }
        LogPrint("hw: qseed scanout pool ready %u/%u slots (%llu KB each <4GiB WC)\n",
                 qready, A740_QSEED_POOL_SLOTS, A740_QSEED_POOL_SLOT_BYTES / 1024ULL);
    }
}

VOID TgContigPoolCleanup(VOID)
{
    if (!g_ScanoutPoolLockInit) {
        return;
    }
    for (ULONG i = 0u; i < A740_SCANOUT_POOL_SLOTS; i++) {
        PVOID kva = NULL;
        KIRQL irql;
        KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
        if (g_ScanoutPool[i].Kva != NULL && !g_ScanoutPool[i].InUse) {
            kva = g_ScanoutPool[i].Kva;
            g_ScanoutPool[i].Kva = NULL;
            g_ScanoutPool[i].BasePa = 0ULL;
        }
        KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
        if (kva != NULL) {
            MmFreeContiguousMemorySpecifyCache(kva, A740_SCANOUT_POOL_SLOT_BYTES, MmWriteCombined);
        }
    }
    for (ULONG i = 0u; i < A740_QSEED_POOL_SLOTS; i++) {
        PVOID kva = NULL;
        KIRQL irql;
        KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
        if (g_QseedPool[i].Kva != NULL && !g_QseedPool[i].InUse) {
            kva = g_QseedPool[i].Kva;
            g_QseedPool[i].Kva = NULL;
            g_QseedPool[i].BasePa = 0ULL;
        }
        KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
        if (kva != NULL) {
            MmFreeContiguousMemorySpecifyCache(kva, A740_QSEED_POOL_SLOT_BYTES, MmWriteCombined);
        }
    }
}

PMDL TgAllocContiguousMdl(SIZE_T Size, PVOID *KernelVa)
{
    PHYSICAL_ADDRESS lo, hi, bound;
    PVOID kva = NULL;
    PMDL mdl;
    PPFN_NUMBER pfns;
    BOOLEAN fromPool = FALSE;

    if (Size == 0 || (Size & (PAGE_SIZE - 1u)) != 0 || Size > (64ULL * 1024ULL * 1024ULL)) {
        return NULL;
    }
    if (g_ScanoutPoolLockInit && Size >= A740_SCANOUT_POOL_MIN_BYTES && Size <= A740_SCANOUT_POOL_SLOT_BYTES) {
        KIRQL irql;
        KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
        for (ULONG i = 0u; i < A740_SCANOUT_POOL_SLOTS; i++) {
            if (g_ScanoutPool[i].Kva != NULL && !g_ScanoutPool[i].InUse) {
                g_ScanoutPool[i].InUse = TRUE;
                kva = g_ScanoutPool[i].Kva;
                fromPool = TRUE;
                break;
            }
        }
        KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
    }
    if (kva == NULL && g_ScanoutPoolLockInit && Size == A740_QSEED_POOL_SLOT_BYTES) {
        KIRQL irql;
        KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
        for (ULONG i = 0u; i < A740_QSEED_POOL_SLOTS; i++) {
            if (g_QseedPool[i].Kva != NULL && !g_QseedPool[i].InUse) {
                g_QseedPool[i].InUse = TRUE;
                kva = g_QseedPool[i].Kva;
                fromPool = TRUE;
                break;
            }
        }
        KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
    }
    if (kva == NULL) {
        lo.QuadPart = 0x80000000LL;
        hi.QuadPart = 0xFFFFFFFFLL;
        bound.QuadPart = 0;
        kva = MmAllocateContiguousMemorySpecifyCache(Size, lo, hi, bound, MmWriteCombined);
        if (kva == NULL) return NULL;
    }
    mdl = IoAllocateMdl(kva, (ULONG)Size, FALSE, FALSE, NULL);
    if (mdl == NULL) {
        TgFreeContiguousMdl(NULL, kva, Size);
        return NULL;
    }
    MmBuildMdlForNonPagedPool(mdl);
    pfns = MmGetMdlPfnArray(mdl);
    if (pfns == NULL || (((ULONGLONG)pfns[0] << PAGE_SHIFT) + Size) > 0x100000000ULL) {
        IoFreeMdl(mdl);
        TgFreeContiguousMdl(NULL, kva, Size);
        return NULL;
    }
    RtlZeroMemory(kva, Size);
    (void)fromPool;
    *KernelVa = kva;
    return mdl;
}

VOID TgFreeContiguousMdl(PMDL Mdl, PVOID KernelVa, SIZE_T Size)
{
    if (Mdl != NULL) IoFreeMdl(Mdl);
    if (KernelVa != NULL) {
        if (g_ScanoutPoolLockInit) {
            BOOLEAN returnedToPool = FALSE;
            KIRQL irql;
            KeAcquireSpinLock(&g_ScanoutPoolLock, &irql);
            for (ULONG i = 0u; i < A740_SCANOUT_POOL_SLOTS; i++) {
                if (g_ScanoutPool[i].Kva == KernelVa) {
                    g_ScanoutPool[i].InUse = FALSE;
                    returnedToPool = TRUE;
                    break;
                }
            }
            if (!returnedToPool) {
                for (ULONG i = 0u; i < A740_QSEED_POOL_SLOTS; i++) {
                    if (g_QseedPool[i].Kva == KernelVa) {
                        g_QseedPool[i].InUse = FALSE;
                        returnedToPool = TRUE;
                        break;
                    }
                }
            }
            KeReleaseSpinLock(&g_ScanoutPoolLock, irql);
            if (returnedToPool) {
                return;
            }
        }
        MmFreeContiguousMemorySpecifyCache(KernelVa, Size, MmWriteCombined);
    }
}

PMDL TgAllocPages(SIZE_T Size, ULONG Flags, PULONGLONG Iova, PVOID *KernelVa)
{
    PMDL mdl = TgAllocPhysicalMdl(Size);
    ULONGLONG va;
    if (mdl == NULL) return NULL;
    va = HwAsVaAlloc(g_DefaultAs, Size);
    if (va == 0ULL || !NT_SUCCESS(HwAsMapMdl(g_DefaultAs, va, mdl, Size, (Flags & MSM_BO_GPU_READONLY) != 0, TRUE))) {
        if (va != 0ULL) HwAsVaFree(g_DefaultAs, va, Size);
        TgFreePhysicalMdl(mdl, NULL);
        return NULL;
    }
    *Iova = va;
    *KernelVa = NULL;
    return mdl;
}

VOID TgFreePages(PMDL Mdl, PVOID KernelVa, SIZE_T Size, ULONGLONG Iova)
{
    if (Mdl == NULL) return;
    if (Iova != 0ULL) {
        HwAsUnmap(g_DefaultAs, Iova, Size);
        HwAsVaFree(g_DefaultAs, Iova, Size);
    }
    TgFreePhysicalMdl(Mdl, KernelVa);
}

PMDL TgAllocContiguousPages(SIZE_T Size, ULONG Flags, PULONGLONG Iova, PVOID *KernelVa)
{
    PVOID kva = NULL;
    PMDL mdl = TgAllocContiguousMdl(Size, &kva);
    ULONGLONG va;
    if (mdl == NULL) return NULL;
    va = HwAsVaAlloc(g_DefaultAs, Size);
    if (va == 0ULL || !NT_SUCCESS(HwAsMapMdl(g_DefaultAs, va, mdl, Size, (Flags & MSM_BO_GPU_READONLY) != 0, FALSE))) {
        if (va != 0ULL) HwAsVaFree(g_DefaultAs, va, Size);
        TgFreeContiguousMdl(mdl, kva, Size);
        return NULL;
    }
    *Iova = va;
    *KernelVa = kva;
    return mdl;
}

VOID TgFreeContiguousPages(PMDL Mdl, PVOID KernelVa, SIZE_T Size, ULONGLONG Iova)
{
    if (Mdl == NULL) return;
    if (Iova != 0ULL) {
        HwAsUnmap(g_DefaultAs, Iova, Size);
        HwAsVaFree(g_DefaultAs, Iova, Size);
    }
    TgFreeContiguousMdl(Mdl, KernelVa, Size);
}

ULONG HwReadTsens(VOID)
{
    /* Poll TSENS2 sensor 1 (gpuss-0) or sensor 5 (gpuss-4) */
    if (g_Tsens2 == NULL) return 0;

    /* We only mapped TM (0x0C273000), skip reading SROT (0x0C224000) CTRL to avoid faults.
     * TSENS is definitely initialized and enabled by XBL/Linux. */

    for (ULONG i = 0; i < 25; i++) {
        /* TSENS_TM_SN_STATUS for sensor 5 (gpuss-4) in TSENS2 (0x0C273000) */
        ULONG status = R32(g_Tsens2, 0x0A0u + 5u * 4u);
        if (status != 0xFFFFFFFFU && (status & (1u << 21))) {
            LONG raw = (LONG)(status & 0xFFFu);
            if (raw & 0x800) raw |= ~0xFFF;
            return (ULONG)raw; /* return in deciCelsius */
        }
        StallUs(100u);
    }
    return 0;
}
