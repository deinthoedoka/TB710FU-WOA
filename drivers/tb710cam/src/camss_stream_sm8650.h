/*
 * camss_stream_sm8650.h - SM8650 Titan Gen3 MIPI CSI-2 streaming engine for TB710FU
 *   - Rear  OV13B10 (2104x1560 RAW10, 4-lane, 560 MHz):   CSIPHY4 -> CSID_LITE0 -> VFE_LITE0 RDI0 WM0
 *   - Front GC13A2  (2104x1560 RAW10, 4-lane, 297.6 MHz): CSIPHY1 -> CSID_LITE1 -> VFE_LITE1 RDI0 WM0
 *   - Macro GC02M1  (1600x1200 RAW10, 1-lane, 336 MHz):   CSIPHY3 -> CSID_LITE0 -> VFE_LITE0 RDI0 WM0
 * Supports both GIC IRQ-driven mode (when ACPI GSIVs are provided) and PASSIVE_LEVEL
 * CSID_BUF_DONE_IRQ_STATUS polling mode (for ROOT\TB710CAM without DSDT modification).
 * Includes closed-loop AE/AGC for all 3 sensors and contrast-based continuous AF for GT9772B VCM.
 */
#ifndef CAMSS_STREAM_SM8650_H
#define CAMSS_STREAM_SM8650_H

#include "camss_hw_sm8650.h"
#include "camss_csiphy_sm8650_regs.h"
#include "camss_sensor_tables_tb710.h"
#include "camss_raw10_isp.h"

/* ---- SM8650 CSIPHY (3PH Gen2, offset = 0x1000) ---- */
#define CSIPHY8650_CMN_OFF                0x1000U
#define CSIPHY8650_CMN_CTRL(n)            (CSIPHY8650_CMN_OFF + 4U * (n))
#define CSIPHY8650_SETTLE_OV13B10         0x1EU /* 400MHz timer, 560MHz link_freq */
#define CSIPHY8650_SETTLE_GC13A2          0x20U /* 400MHz timer, 297.6MHz link_freq */
#define CSIPHY8650_SETTLE_GC02M1          0x1FU /* 400MHz timer, 336MHz link_freq */

/* ---- SM8650 CSID_LITE (camss-csid-gen3.c) ---- */
#define CSID8650_HW_VERSION               0x0000U
#define CSID8650_RST_CFG                  0x000CU
#define CSID8650_RST_CMD                  0x0010U
#define CSID8650_IRQ_CMD                  0x0014U
#define CSID8650_RUP_AUP_CMD              0x0018U
#define CSID8650_TOP_IRQ_STATUS           0x007CU
#define CSID8650_TOP_IRQ_MASK             0x0080U
#define CSID8650_TOP_IRQ_CLEAR            0x0084U
#define CSID8650_BUF_DONE_IRQ_STATUS      0x008CU
#define CSID8650_BUF_DONE_IRQ_MASK        0x0090U
#define CSID8650_BUF_DONE_IRQ_CLEAR       0x0094U
#define CSID8650_RX_IRQ_STATUS            0x009CU
#define CSID8650_RX_IRQ_MASK              0x00A0U
#define CSID8650_RX_IRQ_CLEAR             0x00A4U
#define CSID8650_RDI0_IRQ_STATUS          0x00ECU
#define CSID8650_RDI0_IRQ_MASK            0x00F0U
#define CSID8650_RDI0_IRQ_CLEAR           0x00F4U
#define CSID8650_RX_CFG0                  0x0200U
#define CSID8650_RX_CFG1                  0x0204U
#define CSID8650_RDI0_CFG0                0x0500U
#define CSID8650_RDI0_CTRL                0x0504U
#define CSID8650_RDI0_CFG1                0x0510U
#define CSID8650_RDI0_IRQ_SUB_PAT         0x0548U
#define CSID8650_RDI0_IRQ_SUB_PER         0x054CU

#define CSID8650_LITE_BUF_DONE_RDI0       (1U << 1)
#define CSID8650_RUP_AUP_RDI0             ((1U << 4) | (1U << 20))
#define CSID8650_DECODE_PAYLOAD_ONLY      0xFU
#define CSID8650_DT_RAW10                 0x2BU

/* ---- SM8650 VFE_LITE (camss-vfe-gen3.c, BUS_REG_BASE = 0x200, RDI0 = WM 0) ---- */
#define VFE8650_LITE_BUS_BASE             0x0200U
#define VFE8650_BUS_WM_CGC_OVERRIDE       (VFE8650_LITE_BUS_BASE + 0x008U)
#define VFE8650_BUS_WM_TEST_BUS_CTRL      (VFE8650_LITE_BUS_BASE + 0x0DCU)
#define VFE8650_BUS_WM0_CFG               (VFE8650_LITE_BUS_BASE + 0x200U)
#define VFE8650_BUS_WM0_IMAGE_ADDR        (VFE8650_LITE_BUS_BASE + 0x204U)
#define VFE8650_BUS_WM0_FRAME_INCR        (VFE8650_LITE_BUS_BASE + 0x208U)
#define VFE8650_BUS_WM0_IMAGE_CFG_0       (VFE8650_LITE_BUS_BASE + 0x20CU)
#define VFE8650_BUS_WM0_IMAGE_CFG_2       (VFE8650_LITE_BUS_BASE + 0x214U)
#define VFE8650_BUS_WM0_PACKER_CFG        (VFE8650_LITE_BUS_BASE + 0x218U)
#define VFE8650_BUS_WM0_IRQ_SUB_PER       (VFE8650_LITE_BUS_BASE + 0x230U)
#define VFE8650_BUS_WM0_IRQ_SUB_PAT       (VFE8650_LITE_BUS_BASE + 0x234U)
#define VFE8650_BUS_WM0_FRAMEDROP_PER     (VFE8650_LITE_BUS_BASE + 0x238U)
#define VFE8650_BUS_WM0_FRAMEDROP_PAT     (VFE8650_LITE_BUS_BASE + 0x23CU)
#define VFE8650_BUS_WM0_MMU_PREFETCH_CFG  (VFE8650_LITE_BUS_BASE + 0x260U)
#define VFE8650_BUS_WM0_MMU_PREFETCH_MAX  (VFE8650_LITE_BUS_BASE + 0x264U)

/* OV13B10 & GC13A2: 2104x1560 4-lane RAW10; GC02M1 Macro: 1600x1200 1-lane RAW10 */
#define TB710_RAW_W                       2104U
#define TB710_RAW_H                       1560U
#define TB710_RAW_STRIDE                  2640U /* ALIGN(2104 * 10 / 8 = 2630, 16) */
#define TB710_RAW_BYTES                   (TB710_RAW_STRIDE * TB710_RAW_H) /* 4,118,400 */
#define TB710_MACRO_RAW_W                 1600U
#define TB710_MACRO_RAW_H                 1200U
#define TB710_MACRO_RAW_STRIDE            2000U /* 1600 * 10 / 8 = 2000 (16-aligned) */
#define TB710_MACRO_RAW_BYTES             (TB710_MACRO_RAW_STRIDE * TB710_MACRO_RAW_H) /* 2,400,000 */

typedef VOID (*PFN_CAM_AF_DONE_CB)(uint32_t cam_idx, uint32_t focus_state);

typedef struct _CAM_STREAM_HW {
    uint32_t           cam_idx;       /* 0 = Rear OV13B10, 1 = Front GC13A2, 2 = Macro GC02M1 */
    uint32_t           csiphy_id;     /* 4 = Rear, 1 = Front, 3 = Macro */
    uint32_t           lane_cnt;      /* 4 for Rear/Front, 1 for Macro */
    uint32_t           settle_cnt;
    uint32_t           raw_w;
    uint32_t           raw_h;
    uint32_t           raw_stride;
    uint32_t           raw_bytes;

    volatile uint8_t  *cci_va;
    volatile uint8_t  *csiphy_va;
    volatile uint8_t  *csid_va;
    volatile uint8_t  *vfe_va;

    PKINTERRUPT        irq_obj;
    KDPC               frame_dpc;
    PVOID              active_pin;    /* PKSPIN when streaming */
    KSPIN_LOCK         lock;
    HANDLE             poll_thread;

    uint8_t           *dma_va[4];
    uint64_t           dma_pa[4];
    uint32_t           dma_alloc_sz;
    uint32_t           buf_cnt;
    volatile LONG      isp_busy_buf;

    CAM_ISP_STATE      isp;
    uint32_t           ae_exp;        /* current exposure lines */
    uint32_t           ae_gain;       /* current analog gain */
    uint32_t           ae_last_frame;
    uint32_t           af_state;      /* 0=locked, 1=coarse sweep, 2=fine sweep, 3=post-lock settle */
    uint32_t           af_dac;
    uint32_t           af_best_dac;
    uint32_t           af_best_score;
    uint32_t           af_fine_start;
    uint32_t           af_fine_end;
    uint32_t           af_step_frame;
    uint32_t           af_locked_score;
    uint32_t           af_locked_luma;
    uint32_t           af_retrig_cnt;
    uint32_t           af_settle_cnt;
    uint32_t           af_lock_frame;
    uint32_t           af_ema_score;
    uint32_t           af_local_try;
    uint32_t           af_manual;
    uint32_t           af_lock_logged;
    volatile LONG      af_event_pending;     /* 1 while async FOCUSMODE SET is awaiting completion */
    uint32_t           af_event_start_frame; /* frame counter when async focus started */
    uint32_t           af_tap_locked;        /* 1 when tap-to-focus LOCK/CONTINUOUSLOCK holds focus */
    uint32_t           af_ext_state;         /* KSCAMERA_EXTENDEDPROP_FOCUSSTATE (0..4) */
    uint64_t           af_ext_flags;         /* last KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE flags */
    PFN_CAM_AF_DONE_CB af_done_cb;           /* PASSIVE_LEVEL callback to fire KSEVENT on filter */
    /* Cached active ROI (preserved across cam_isp_init / stream restarts until cleared) */
    uint32_t           roi_custom;
    uint32_t           roi_x0, roi_y0, roi_x1, roi_y1; /* permille 0..1000 */
    LONG               roi_q31_l, roi_q31_t, roi_q31_r, roi_q31_b;
    uint64_t           roi_flags;
    LONG               roi_weight;
    LONG               roi_type;
    uint8_t            vcm_addr;
    uint8_t            vcm_ic_id;
    uint32_t           vcm_init_err;
    uint32_t           vcm_wr_err;

    volatile LONG      streaming;
    volatile LONG      rst_done;
    volatile uint32_t  active_buf;
    volatile uint32_t  ready_buf;
    volatile uint32_t  buf_seq;
    volatile uint32_t  hw_frames;
    volatile uint32_t  isr_count;
    uint32_t           no_frame_polls;
    uint32_t           rekick_count;
    volatile uint32_t  rx_irq_last;
    volatile uint32_t  rdi_irq_last;
    uint32_t           csid_ver;
    uint32_t           sensor_wr_ok;
    uint32_t           sensor_wr_err;
    uint32_t           last_good_exp;
    uint32_t           last_good_gain;
    uint32_t           last_good_awb_r;
    uint32_t           last_good_awb_b;
    uint32_t           last_good_dac;
} CAM_STREAM_HW;

static KMUTEX g_CciMutex;
static LONG   g_CciMutexInit = 0;

static __inline void cam_cci_lock(void) {
    if (g_CciMutexInit) KeWaitForSingleObject(&g_CciMutex, Executive, KernelMode, FALSE, NULL);
}
static __inline void cam_cci_unlock(void) {
    if (g_CciMutexInit) KeReleaseMutex(&g_CciMutex, FALSE);
}

static uint32_t cam_cci2_write_reg(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                   uint16_t reg, uint16_t val, uint8_t nbytes) {
    uint8_t b[4];
    b[0] = (uint8_t)(reg >> 8);
    b[1] = (uint8_t)(reg & 0xFFU);
    if (nbytes == 1U) {
        b[2] = (uint8_t)(val & 0xFFU);
        return cam_cci2_write(cci, m, addr7, b, 3U);
    } else {
        b[2] = (uint8_t)(val >> 8);
        b[3] = (uint8_t)(val & 0xFFU);
        return cam_cci2_write(cci, m, addr7, b, 4U);
    }
}

static uint32_t cam_cci2_write_reg8(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                    uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    return cam_cci2_write(cci, m, addr7, b, 2U);
}

static uint32_t cam_cci2_write_table(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                     const CAM_SENSOR_REG *tbl, uint32_t cnt, uint32_t *ok_cnt) {
    uint32_t first_err = 0U;
    for (uint32_t i = 0; i < cnt; i++) {
        uint32_t err = cam_cci2_write_reg(cci, m, addr7, tbl[i].reg, tbl[i].val, tbl[i].nbytes);
        if (err == 0U) {
            if (ok_cnt) (*ok_cnt)++;
        } else {
            if (first_err == 0U) first_err = err;
            err = cam_cci2_write_reg(cci, m, addr7, tbl[i].reg, tbl[i].val, tbl[i].nbytes);
            if (err == 0U && ok_cnt) (*ok_cnt)++;
        }
    }
    return first_err;
}

static uint32_t cam_cci2_write_table8(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                      const CAM_SENSOR_REG *tbl, uint32_t cnt, uint32_t *ok_cnt) {
    uint32_t first_err = 0U;
    for (uint32_t i = 0; i < cnt; i++) {
        uint32_t err = cam_cci2_write_reg8(cci, m, addr7, (uint8_t)tbl[i].reg, (uint8_t)tbl[i].val);
        if (err == 0U) {
            if (ok_cnt) (*ok_cnt)++;
        } else {
            if (first_err == 0U) first_err = err;
            err = cam_cci2_write_reg8(cci, m, addr7, (uint8_t)tbl[i].reg, (uint8_t)tbl[i].val);
            if (err == 0U && ok_cnt) (*ok_cnt)++;
        }
    }
    return first_err;
}

static void cam_csiphy8650_enable(volatile uint8_t *phy, uint8_t settle_cnt, uint32_t lane_cnt) {
    uint32_t ctrl5 = (lane_cnt == 1U) ? 0x81U : 0xD5U; /* clk + 1 or 4 data lanes */
    cam_wr32(phy, CSIPHY8650_CMN_CTRL(5), ctrl5);
    cam_wr32(phy, CSIPHY8650_CMN_CTRL(6), 0x01U); /* COMMON_PWRDN_B */
    cam_wr32(phy, CSIPHY8650_CMN_CTRL(7), 0x02U);
    cam_wr32(phy, CSIPHY8650_CMN_CTRL(0), 0x00U);

    uint32_t n = (uint32_t)(sizeof(g_CsiphySm8650Regs) / sizeof(g_CsiphySm8650Regs[0]));
    for (uint32_t i = 0; i < n; i++) {
        if (g_CsiphySm8650Regs[i].type == 2U) continue;
        uint32_t val = (g_CsiphySm8650Regs[i].type == 1U) ? (uint32_t)settle_cnt : g_CsiphySm8650Regs[i].val;
        cam_wr32(phy, g_CsiphySm8650Regs[i].addr, val);
        if (g_CsiphySm8650Regs[i].delay) {
            KeStallExecutionProcessor((ULONG)g_CsiphySm8650Regs[i].delay);
        }
    }
    for (uint32_t i = 11U; i < 22U; i++) {
        cam_wr32(phy, CSIPHY8650_CMN_CTRL(i), 0U);
    }
}

static void cam_csiphy8650_disable(volatile uint8_t *phy) {
    cam_wr32(phy, CSIPHY8650_CMN_CTRL(5), 0U);
    cam_wr32(phy, CSIPHY8650_CMN_CTRL(6), 0U);
}

static void cam_dcache_clean_inv(const void *addr, size_t len) {
    if (!addr || len == 0U) return;
    uintptr_t p   = (uintptr_t)addr & ~(uintptr_t)63U;
    uintptr_t end = (uintptr_t)addr + len;
    for (; p < end; p += 64U) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __dsb(_ARM64_BARRIER_SY);
}

/* Ensure apps_smmu (0x15000000) allows ALL 3 SM8650 CAMSS SID ranges:
 *   sm8650.dtsi: iommus = <&apps_smmu 0x800 0x20>, <&apps_smmu 0x18a0 0x40>, <&apps_smmu 0x1860 0x00>;
 * Maps all missing ranges to a single identity-bypass context bank. */
static uint32_t g_CamSmmuCb = 0xFFFFFFFFU;
static uint32_t g_CamSmmuScr0 = 0U;
static uint32_t g_CamSmmuSidr0 = 0U;
static uint32_t g_CamSmmuSidr1 = 0U;
static uint32_t g_CamSmmuFreeCnt = 0U;
static uint32_t g_CamSmmuMappedMask = 0U;
static uint32_t g_CamSmmuSmrUsed[3] = { 0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU };
static uint32_t g_CamSmmuRdSmr[3] = { 0U, 0U, 0U };
static uint32_t g_CamSmmuRdS2cr[3] = { 0U, 0U, 0U };

static void cam_smmu_ensure_bypass(void) {
    if (g_CamSmmuCb != 0xFFFFFFFFU) return;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = 0x15000000LL;
    const SIZE_T smmuSz = 0x00100000U;
    volatile uint8_t *smmu = (volatile uint8_t *)MmMapIoSpaceEx(pa, smmuSz, PAGE_READWRITE | PAGE_NOCACHE);
    if (!smmu) return;

    uint32_t scr0  = cam_rd32(smmu, 0x000U);
    uint32_t sidr0 = cam_rd32(smmu, 0x020U);
    uint32_t sidr1 = cam_rd32(smmu, 0x024U);
    g_CamSmmuScr0  = scr0;
    g_CamSmmuSidr0 = sidr0;
    g_CamSmmuSidr1 = sidr1;
    /* ARM SMMU-500 sCR0.CLIENTPD (bit 0): 1 = global bypass, 0 = translation enabled */
    if ((scr0 & 1U) != 0U) {
        g_CamSmmuCb = 0xFFFFFFFEU;
        g_CamSmmuMappedMask = 0x7U;
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }
    uint32_t pgSize  = (sidr1 & (1U << 31)) ? 0x10000U : 0x1000U;
    uint32_t numPage = 1U << (((sidr1 >> 28) & 7U) + 1U);
    uint32_t numCb   = sidr1 & 0xFFU;
    uint32_t numSmr  = sidr0 & 0xFFU;
    if (numSmr > 128U) numSmr = 128U;
    uint32_t cbBase  = numPage * pgSize;
    if (cbBase + pgSize > smmuSz || numCb < 10U) {
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }

    static const struct { uint32_t sid; uint32_t mask; } kSids[3] = {
        { 0x0800U, 0x0020U },
        { 0x18A0U, 0x0040U },
        { 0x1860U, 0x0000U },
    };
    uint32_t cbUsedMask[8] = { 0 };
    uint32_t freeSmrs[3] = { 0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU };
    uint32_t freeCnt = 0U;
    uint32_t alreadyMask = 0U;

    for (uint32_t i = 0U; i < numSmr; i++) {
        uint32_t smr  = cam_rd32(smmu, 0x0800U + 4U * i);
        uint32_t s2cr = cam_rd32(smmu, 0x0C00U + 4U * i);
        if (smr & 0x80000000U) {
            uint32_t id   = smr & 0x7FFFU;
            uint32_t mask = (smr >> 16) & 0x7FFFU;
            for (uint32_t k = 0U; k < 3U; k++) {
                if (((kSids[k].sid ^ id) & ~(mask | kSids[k].mask)) == 0U) {
                    alreadyMask |= (1U << k);
                    g_CamSmmuSmrUsed[k] = i | 0x80000000U;
                    g_CamSmmuRdSmr[k]   = smr;
                    g_CamSmmuRdS2cr[k]  = s2cr;
                }
            }
            if (((s2cr >> 16) & 3U) == 0U) {
                uint32_t cb = s2cr & 0xFFU;
                cbUsedMask[cb >> 5] |= (1U << (cb & 31U));
            }
        } else if (smr == 0U && s2cr == 0x00020000U && freeCnt < 3U) {
            freeSmrs[freeCnt++] = i;
        }
    }
    g_CamSmmuFreeCnt = freeCnt;
    g_CamSmmuMappedMask = alreadyMask;
    if (alreadyMask == 0x7U) {
        g_CamSmmuCb = 0xFFFFFFFDU;
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }
    if (freeCnt == 0U) {
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }

    uint32_t cbIdx = 0xFFFFFFFFU;
    for (INT32 c = (INT32)numCb - 3; c >= 8; c--) {
        uint32_t uc = (uint32_t)c;
        if (cbBase + (uc + 1U) * pgSize > smmuSz) continue;
        if (cbUsedMask[uc >> 5] & (1U << (uc & 31U))) continue;
        uint32_t sctlr = cam_rd32(smmu, cbBase + uc * pgSize + 0x00U);
        uint32_t fsr   = cam_rd32(smmu, cbBase + uc * pgSize + 0x58U);
        uint32_t cbar  = cam_rd32(smmu, pgSize + 4U * uc);
        uint32_t cba2r = cam_rd32(smmu, pgSize + 0x800U + 4U * uc);
        if ((sctlr & 0x61U) == 0U && (fsr & ~0x400U) == 0U &&
            ((cbar == 0U && cba2r == 0U) || (cbar == 0x0001F300U && cba2r == 1U))) {
            cbIdx = uc;
            break;
        }
    }
    if (cbIdx != 0xFFFFFFFFU) {
        uint32_t cbOff = cbBase + cbIdx * pgSize;
        cam_wr32(smmu, cbOff + 0x000U, 0U);
        cam_wr32(smmu, pgSize + 0x800U + 4U * cbIdx, 0x00000001U);
        cam_wr32(smmu, pgSize + 0x000U + 4U * cbIdx, 0x0001F300U);
        cam_wr32(smmu, cbOff + 0x010U, 0x00000060U);
        cam_wr32(smmu, cbOff + 0x020U, 0U); cam_wr32(smmu, cbOff + 0x024U, 0U);
        cam_wr32(smmu, cbOff + 0x028U, 0U); cam_wr32(smmu, cbOff + 0x02CU, 0U);
        cam_wr32(smmu, cbOff + 0x030U, 0x80A000A0U);
        cam_wr32(smmu, cbOff + 0x034U, 0U); cam_wr32(smmu, cbOff + 0x038U, 0U); cam_wr32(smmu, cbOff + 0x03CU, 0U);
        cam_wr32(smmu, cbOff + 0x000U, 0x0A5F00E0U);

        uint32_t fi = 0U;
        for (uint32_t k = 0U; k < 3U; k++) {
            if (alreadyMask & (1U << k)) continue;
            if (fi >= freeCnt) break;
            uint32_t smrIdx = freeSmrs[fi++];
            cam_wr32(smmu, 0x0C00U + 4U * smrIdx, cbIdx);
            cam_wr32(smmu, 0x0800U + 4U * smrIdx, 0x80000000U | (kSids[k].mask << 16) | kSids[k].sid);
            g_CamSmmuSmrUsed[k] = smrIdx;
            g_CamSmmuRdSmr[k]   = cam_rd32(smmu, 0x0800U + 4U * smrIdx);
            g_CamSmmuRdS2cr[k]  = cam_rd32(smmu, 0x0C00U + 4U * smrIdx);
            g_CamSmmuMappedMask |= (1U << k);
        }
        cam_wr32(smmu, 0x070U, 0U);
        for (uint32_t t = 0; t < 1000U; t++) {
            if ((cam_rd32(smmu, 0x074U) & 1U) == 0U) break;
            KeStallExecutionProcessor(10U);
        }
        g_CamSmmuCb = cbIdx;
    }
    MmUnmapIoSpace((PVOID)smmu, smmuSz);
}

static BOOLEAN cam_stream_alloc_dma(CAM_STREAM_HW *hw) {
    if (hw->dma_va[0] && hw->dma_va[1]) {
        if (hw->buf_cnt < 2U) {
            hw->buf_cnt = (hw->dma_va[3] && hw->dma_pa[3]) ? 4U
                        : ((hw->dma_va[2] && hw->dma_pa[2]) ? 3U : 2U);
        }
        return TRUE;
    }
    uint32_t sz = (hw->raw_bytes + 4095U) & ~4095U;
    PHYSICAL_ADDRESS lo, hi, bd;
    lo.QuadPart = 0;
    hi.QuadPart = 0x000000FFFFFFFFFFLL;
    bd.QuadPart = 0;
    uint32_t allocated = 0U;
    for (int i = 0; i < 4; i++) {
        if (!hw->dma_va[i]) {
            PVOID va = MmAllocateContiguousMemorySpecifyCache(sz, lo, hi, bd, MmCached);
            if (!va) {
                if (i >= 2 && allocated >= 2U) break;
                return FALSE;
            }
            uint64_t pa = (uint64_t)MmGetPhysicalAddress(va).QuadPart;
            if (!pa || (pa & 0xFFULL) || pa + sz > 0x0000010000000000ULL) {
                MmFreeContiguousMemorySpecifyCache(va, sz, MmCached);
                if (i >= 2 && allocated >= 2U) break;
                return FALSE;
            }
            RtlZeroMemory(va, sz);
            cam_dcache_clean_inv(va, sz);
            hw->dma_va[i] = (uint8_t *)va;
            hw->dma_pa[i] = pa;
        }
        allocated++;
    }
    hw->buf_cnt = (allocated >= 2U) ? allocated : 2U;
    InterlockedExchange(&hw->isp_busy_buf, -1);

    if (hw->hw_frames >= 10U) {
        hw->last_good_exp   = hw->ae_exp;
        hw->last_good_gain  = hw->ae_gain;
        hw->last_good_awb_r = hw->isp.awb_r;
        hw->last_good_awb_b = hw->isp.awb_b;
        if (hw->cam_idx == 0U && hw->af_state == 0U && hw->af_locked_score > 15U &&
            hw->af_dac >= 64U && hw->af_dac <= 960U) {
            hw->last_good_dac = hw->af_dac;
        }
    }
    hw->dma_alloc_sz = sz;
    return TRUE;
}

static const uint32_t g_Gc02m1GainTable[16] = {
    1024U, 1536U, 2035U, 2519U, 3165U, 3626U, 4147U, 4593U,
    5095U, 5697U, 6270U, 6714U, 7210U, 7686U, 8214U, 10337U,
};

static void cam_gc02m1_set_exp_gain(volatile uint8_t *cci, uint32_t exp, uint32_t gain) {
    uint32_t idx = 15U;
    while (idx > 0U && gain < g_Gc02m1GainTable[idx]) idx--;
    uint32_t fine = (gain << 10) / g_Gc02m1GainTable[idx];
    (void)cam_cci2_write_reg8(cci, 0U, TB710_MACRO_ADDR7, 0xFEU, 0x00U);
    (void)cam_cci2_write_reg8(cci, 0U, TB710_MACRO_ADDR7, 0x03U, (uint8_t)((exp >> 8) & 0x3FU));
    (void)cam_cci2_write_reg8(cci, 0U, TB710_MACRO_ADDR7, 0x04U, (uint8_t)(exp & 0xFFU));
    (void)cam_cci2_write_reg8(cci, 0U, TB710_MACRO_ADDR7, 0xB6U, (uint8_t)idx);
    (void)cam_cci2_write_reg8(cci, 0U, TB710_MACRO_ADDR7, 0xB1U, (uint8_t)((fine >> 8) & 0x3FU));
    (void)cam_cci2_write_reg8(cci, 0U, TB710_MACRO_ADDR7, 0xB2U, (uint8_t)(fine & 0xFFU));
}

static void cam_vcm_set_dac(CAM_STREAM_HW *hw, uint32_t dac) {
    if (!hw || !hw->cci_va || hw->cam_idx != 0U) return;
    if (dac > 1023U) dac = 1023U;
    uint8_t addr = hw->vcm_addr ? hw->vcm_addr : TB710_REAR_VCM_ADDR7;
    uint8_t vcm_pos[3] = { 0x03U, (uint8_t)((dac >> 8) & 0x03U), (uint8_t)(dac & 0xFFU) };
    cam_cci_lock();
    uint32_t err = cam_cci2_write(hw->cci_va, 1U, addr, vcm_pos, 3U);
    cam_cci_unlock();
    hw->vcm_wr_err = err;
    hw->af_dac = dac;
}

static void cam_vcm_init_and_probe(CAM_STREAM_HW *hw) {
    static const uint8_t kVcmAddrs[] = { 0x0CU, 0x0EU, 0x18U, 0x72U, 0x73U, 0x74U };
    if (!hw || !hw->cci_va || hw->cam_idx != 0U) return;
    uint8_t found_addr = 0U;
    uint8_t ic_id = 0U;
    uint32_t first_err = 0U;

    for (uint32_t i = 0U; i < (uint32_t)(sizeof(kVcmAddrs) / sizeof(kVcmAddrs[0])); i++) {
        uint8_t a = kVcmAddrs[i];
        uint8_t id = 0U;
        uint32_t err = cam_cci2_read_reg8(hw->cci_va, 1U, a, 0x00U, &id, 1U);
        if (err == 0U) {
            found_addr = a;
            ic_id = id;
            break;
        }
        if (i == 0U) first_err = err;
        uint8_t wake[2] = { 0x02U, 0x00U };
        err = cam_cci2_write(hw->cci_va, 1U, a, wake, 2U);
        if (err == 0U) {
            found_addr = a;
            (void)cam_cci2_read_reg8(hw->cci_va, 1U, a, 0x00U, &ic_id, 1U);
            break;
        }
    }

    if (found_addr == 0U) {
        hw->vcm_addr     = TB710_REAR_VCM_ADDR7;
        hw->vcm_ic_id    = 0U;
        hw->vcm_init_err = first_err ? first_err : 0xDEAD0005U;
        return;
    }

    hw->vcm_addr  = found_addr;
    hw->vcm_ic_id = ic_id;
    /* GT9772B: exit power-down (0x02=0x00), enable AAC ringing control (0x02=0x02), move to start DAC */
    uint8_t vcm_on[2]  = { 0x02U, 0x00U };
    uint8_t vcm_aac[2] = { 0x02U, 0x02U };
    uint32_t dac = hw->af_manual ? hw->af_dac : ((hw->af_dac >= 64U && hw->af_dac <= 960U) ? hw->af_dac : 384U);
    if (dac > 1023U) dac = 1023U;
    uint8_t vcm_pos[3] = { 0x03U, (uint8_t)((dac >> 8) & 0x03U), (uint8_t)(dac & 0xFFU) };
    uint32_t err = cam_cci2_write(hw->cci_va, 1U, found_addr, vcm_on, 2U);
    cam_sleep_ms(2U);
    if (err == 0U) err = cam_cci2_write(hw->cci_va, 1U, found_addr, vcm_aac, 2U);
    cam_sleep_ms(1U);
    if (err == 0U) err = cam_cci2_write(hw->cci_va, 1U, found_addr, vcm_pos, 3U);
    hw->vcm_init_err = err;
    hw->vcm_wr_err   = err;
    hw->af_dac       = dac;
}

static void cam_af_step(CAM_STREAM_HW *hw) {
    if (!hw || hw->cam_idx != 0U || !hw->streaming || hw->af_manual != 0U) return;
    uint32_t score = hw->isp.last_focus_score;
    uint32_t luma  = hw->isp.last_roi_luma;

    if (hw->af_state == 1U) {
        /* Coarse contrast sweep: 64..960 step 64 */
        if (score >= hw->af_best_score) {
            hw->af_best_score = score;
            hw->af_best_dac   = hw->af_dac;
        }
        if (hw->af_dac + 64U <= 960U) {
            cam_vcm_set_dac(hw, hw->af_dac + 64U);
        } else {
            uint32_t lo = (hw->af_best_dac > 64U) ? (hw->af_best_dac - 64U) : 0U;
            uint32_t hi = (hw->af_best_dac + 64U < 1023U) ? (hw->af_best_dac + 64U) : 1023U;
            hw->af_state      = 2U;
            hw->af_local_try  = 0U;
            hw->af_best_score = 0U;
            hw->af_fine_start = lo;
            hw->af_fine_end   = hi;
            cam_vcm_set_dac(hw, lo);
        }
    } else if (hw->af_state == 2U) {
        /* Fine sweep around peak, step 16 */
        if (score >= hw->af_best_score) {
            hw->af_best_score = score;
            hw->af_best_dac   = hw->af_dac;
        }
        if (hw->af_dac + 16U <= hw->af_fine_end) {
            cam_vcm_set_dac(hw, hw->af_dac + 16U);
        } else if (hw->af_local_try != 0U &&
                   (hw->af_best_dac == hw->af_fine_start || hw->af_best_dac == hw->af_fine_end)) {
            /* Peak lies outside local window: escalate cleanly to full coarse sweep */
            hw->af_state      = 1U;
            hw->af_local_try  = 0U;
            hw->af_best_score = 0U;
            hw->af_best_dac   = hw->af_dac;
            cam_vcm_set_dac(hw, 64U);
        } else {
            cam_vcm_set_dac(hw, hw->af_best_dac);
            hw->af_state      = 3U;
            hw->af_settle_cnt = 0U;
            hw->af_local_try  = 0U;
        }
    } else if (hw->af_state == 3U) {
        /* Post-lock settle (2 ticks = 6 frames) before latching baseline */
        hw->af_settle_cnt++;
        if (hw->af_settle_cnt >= 2U) {
            hw->af_locked_score = (score > 0U) ? score : hw->af_best_score;
            hw->af_ema_score    = hw->af_locked_score;
            hw->af_locked_luma  = luma;
            hw->af_lock_frame   = hw->hw_frames;
            hw->af_retrig_cnt   = 0U;
            hw->af_state        = 0U;
            hw->af_ext_state    = (hw->af_locked_score > 8U) ? 3U /* FOCUSED */ : 4U /* FAILED */;
            if (hw->af_locked_score > 15U && hw->af_dac >= 64U && hw->af_dac <= 960U) {
                hw->last_good_dac = hw->af_dac;
            }
            if (InterlockedExchange(&hw->af_event_pending, 0) != 0 && hw->af_done_cb) {
                hw->af_done_cb(hw->cam_idx, hw->af_ext_state);
            }
        }
    } else if (hw->af_tap_locked != 0U) {
        /* Hold tapped focus lock until user taps a new region or unlocks focus */
        hw->af_retrig_cnt = 0U;
    } else if (hw->af_locked_score <= 12U) {
        if (hw->hw_frames >= hw->af_lock_frame + 30U &&
            hw->isp.last_luma >= 20U && hw->isp.last_luma <= 130U && score > 15U) {
            hw->af_retrig_cnt++;
            if (hw->af_retrig_cnt >= 4U) {
                hw->af_state       = 1U;
                hw->af_local_try   = 0U;
                hw->af_best_score  = 0U;
                hw->af_best_dac    = hw->af_dac;
                hw->af_retrig_cnt  = 0U;
                hw->af_lock_logged = 0U;
                cam_vcm_set_dac(hw, 64U);
            }
        } else {
            hw->af_retrig_cnt = 0U;
        }
    } else {
        hw->af_ema_score = (hw->af_ema_score * 3U + score) >> 2;
        if (hw->hw_frames < hw->af_lock_frame + 60U) {
            /* 2s post-lock cooldown: absorb AE exposure adjustments without hunting */
            if (luma > 0U) {
                hw->af_locked_luma = (hw->af_locked_luma * 3U + luma) >> 2;
            }
            if (hw->hw_frames >= hw->af_lock_frame + 40U && hw->af_ema_score > 0U) {
                hw->af_locked_score = hw->af_ema_score;
            }
            hw->af_retrig_cnt = 0U;
            return;
        }
        if (hw->isp.last_luma < 25U || hw->isp.last_luma > 130U) {
            /* Wait for AE to settle before re-focusing on large lighting jumps */
            hw->af_retrig_cnt = 0U;
            return;
        }
        /* Scene-change re-trigger (~0.8s sustained change): local fine search first */
        BOOLEAN score_chg = (hw->af_ema_score * 100U < hw->af_locked_score * 58U ||
                             hw->af_ema_score * 100U > hw->af_locked_score * 170U);
        BOOLEAN luma_chg  = (hw->af_locked_luma > 8U) &&
                            (luma * 100U < hw->af_locked_luma * 45U ||
                             luma * 100U > hw->af_locked_luma * 210U);
        if (score_chg || luma_chg) {
            hw->af_retrig_cnt++;
            if (hw->af_retrig_cnt >= 8U) {
                uint32_t lo = (hw->af_dac > 96U) ? (hw->af_dac - 96U) : 0U;
                uint32_t hi = (hw->af_dac + 96U < 1023U) ? (hw->af_dac + 96U) : 1023U;
                hw->af_state       = 2U;
                hw->af_local_try   = 1U;
                hw->af_fine_start  = lo;
                hw->af_fine_end    = hi;
                hw->af_best_score  = 0U;
                hw->af_best_dac    = hw->af_dac;
                hw->af_retrig_cnt  = 0U;
                hw->af_lock_logged = 0U;
                cam_vcm_set_dac(hw, lo);
            }
        } else {
            hw->af_retrig_cnt = 0U;
        }
    }
}

static void cam_ae_apply(CAM_STREAM_HW *hw) {
    if (!hw || !hw->cci_va || !hw->streaming) return;
    if (hw->hw_frames == 0U) return;
    uint32_t raw_luma = hw->isp.last_luma;
    uint32_t dg       = (hw->isp.dig_gain >= 256U) ? hw->isp.dig_gain : 256U;
    uint32_t eff_luma = (raw_luma * dg) >> 8;
    if (eff_luma > 255U) eff_luma = 255U;
    uint32_t p90_eff  = (hw->isp.last_p90_luma * dg) >> 8;
    if (p90_eff > 255U) p90_eff = 255U;

    uint32_t old_exp  = hw->ae_exp;
    uint32_t old_gain = hw->ae_gain;
    uint32_t exp  = old_exp;
    uint32_t gain = old_gain;
    if (hw->cam_idx == 0U) {
        /* OV13B10: exp 8..1580 lines (VTS=0x063E=1598), gain 16..248 (1x..15.5x via <<3 to reg 0x3508) */
        if (eff_luma >= 60U && eff_luma <= 84U && p90_eff <= 200U) return;
        if (eff_luma < 60U && p90_eff < 180U) {
            if (eff_luma < 32U) {
                if (exp < 1580U) { exp = (exp * 3U) / 2U + 32U; if (exp > 1580U) exp = 1580U; }
                else if (gain < 248U) { gain = (gain * 3U) / 2U + 8U; if (gain > 248U) gain = 248U; }
            } else {
                if (exp < 1580U) { exp = (exp * 5U) / 4U + 16U; if (exp > 1580U) exp = 1580U; }
                else if (gain < 248U) { gain = (gain * 5U) / 4U + 4U; if (gain > 248U) gain = 248U; }
            }
            if (exp >= 1580U && gain >= 248U && eff_luma < 54U && p90_eff < 165U && dg < 512U) {
                dg += 24U;
                if (dg > 512U) dg = 512U;
            }
        } else if (eff_luma > 125U || p90_eff > 230U) {
            /* Fast bright-transition clamp so screen/window highlights never stay blown out */
            dg = 256U;
            if (gain > 24U) {
                gain = gain >> 1; if (gain < 16U) gain = 16U;
            } else if (exp > 8U) {
                exp = exp >> 1; if (exp < 8U) exp = 8U;
            }
        } else {
            if (dg > 256U) {
                dg = (dg > 288U) ? (dg - 32U) : 256U;
            } else if (gain > 24U) {
                gain = (gain * 3U) / 4U; if (gain < 16U) gain = 16U;
            } else if (exp > 8U) {
                exp = (exp * 3U) / 4U; if (exp < 8U) exp = 8U;
            }
        }
        hw->isp.dig_gain = dg;
        if (exp != old_exp || gain != old_gain) {
            hw->ae_exp  = exp;
            hw->ae_gain = gain;
            cam_cci_lock();
            if (exp != old_exp) {
                (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3500U, (uint16_t)((exp >> 16) & 0xFFU), 1U);
                (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3501U, (uint16_t)((exp >> 8) & 0xFFU), 1U);
                (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3502U, (uint16_t)(exp & 0xFFU), 1U);
            }
            if (gain != old_gain) {
                (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3508U, (uint16_t)((gain << 3) & 0xFFFFU), 2U);
            }
            cam_cci_unlock();
        }
    } else if (hw->cam_idx == 1U) {
        /* GC13A2: exp 8..3000 lines (VTS=3240), gain 1024..16384 (1x..16x)
         * Closed-loop on post-dig_gain eff_luma + p90 highlight guard so faces never blow out. */
        if (eff_luma >= 50U && eff_luma <= 70U && p90_eff <= 175U) return;
        if (eff_luma < 50U && p90_eff < 148U) {
            if (eff_luma < 26U) {
                if (exp < 3000U) { exp = (exp * 5U) / 4U + 24U; if (exp > 3000U) exp = 3000U; }
                else if (gain < 16384U) { gain = (gain * 5U) / 4U + 192U; if (gain > 16384U) gain = 16384U; }
            } else {
                if (exp < 3000U) { exp = (exp * 9U) / 8U + 16U; if (exp > 3000U) exp = 3000U; }
                else if (gain < 16384U) { gain = (gain * 9U) / 8U + 96U; if (gain > 16384U) gain = 16384U; }
            }
            if (exp >= 3000U && gain >= 16384U && eff_luma < 44U && p90_eff < 135U && dg < 416U) {
                dg += 16U;
                if (dg > 416U) dg = 416U;
            }
        } else if (eff_luma > 115U || p90_eff > 205U) {
            dg = 256U;
            if (gain > 1280U) {
                gain = gain >> 1; if (gain < 1024U) gain = 1024U;
            } else if (exp > 8U) {
                exp = exp >> 1; if (exp < 8U) exp = 8U;
            }
        } else {
            if (dg > 256U) {
                dg = (dg > 280U) ? (dg - 24U) : 256U;
            } else if (gain > 1280U) {
                gain = (gain * 7U) / 8U; if (gain < 1024U) gain = 1024U;
            } else if (exp > 8U) {
                exp = (exp * 7U) / 8U; if (exp < 8U) exp = 8U;
            }
        }
        hw->isp.dig_gain = dg;
        if (exp != old_exp || gain != old_gain) {
            hw->ae_exp  = exp;
            hw->ae_gain = gain;
            uint32_t g3 = gain << 3;
            cam_cci_lock();
            if (exp != old_exp) {
                (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0202U, (uint16_t)(exp & 0xFFFFU), 2U);
            }
            if (gain != old_gain) {
                (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0204U, (uint16_t)((g3 >> 16) & 0xFFU), 1U);
                (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0205U, (uint16_t)((g3 >> 8) & 0xFFU), 1U);
                (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0206U, (uint16_t)(g3 & 0xFFU), 1U);
            }
            cam_cci_unlock();
        }
    } else {
        /* GC02M1 fallback: exp 4..1250 lines */
        if (eff_luma >= 64U && eff_luma <= 86U) return;
        if (eff_luma < 64U) {
            if (exp < 1240U) { exp = (exp * 5U) / 4U + 16U; if (exp > 1240U) exp = 1240U; }
            else if (gain < 12288U) { gain = (gain * 5U) / 4U + 128U; if (gain > 12288U) gain = 12288U; }
        } else {
            if (gain > 1280U) { gain = (gain * 4U) / 5U; if (gain < 1024U) gain = 1024U; }
            else if (exp > 8U) { exp = (exp * 4U) / 5U; if (exp < 8U) exp = 8U; }
        }
        if (exp != hw->ae_exp || gain != hw->ae_gain) {
            hw->ae_exp  = exp;
            hw->ae_gain = gain;
            cam_cci_lock();
            cam_gc02m1_set_exp_gain(hw->cci_va, exp, gain);
            cam_cci_unlock();
        }
    }
}

static BOOLEAN cam_csid_service_irqs(CAM_STREAM_HW *hw) {
    if (!hw || !hw->csid_va || !hw->streaming) return FALSE;
    volatile uint8_t *csid = hw->csid_va;

    uint32_t top = cam_rd32(csid, CSID8650_TOP_IRQ_STATUS);
    if (top) cam_wr32(csid, CSID8650_TOP_IRQ_CLEAR, top);

    uint32_t rx = cam_rd32(csid, CSID8650_RX_IRQ_STATUS);
    if (rx) { cam_wr32(csid, CSID8650_RX_IRQ_CLEAR, rx); hw->rx_irq_last = rx; }

    uint32_t bd = cam_rd32(csid, CSID8650_BUF_DONE_IRQ_STATUS);
    if (bd) cam_wr32(csid, CSID8650_BUF_DONE_IRQ_CLEAR, bd);

    uint32_t rdi = cam_rd32(csid, CSID8650_RDI0_IRQ_STATUS);
    if (rdi) { cam_wr32(csid, CSID8650_RDI0_IRQ_CLEAR, rdi); hw->rdi_irq_last = rdi; }

    if ((top | rx | bd | rdi) == 0U) return FALSE;

    cam_wr32(csid, CSID8650_IRQ_CMD, 1U);
    hw->isr_count++;

    if (top & 1U) {
        InterlockedExchange(&hw->rst_done, 1);
    }

    if ((bd & CSID8650_LITE_BUF_DONE_RDI0) && hw->streaming && hw->vfe_va) {
        uint32_t cnt = (hw->buf_cnt >= 2U && hw->buf_cnt <= 4U) ? hw->buf_cnt : 2U;
        uint32_t seq = hw->buf_seq + 1U;
        uint32_t next_idx = seq % cnt;
        if (cnt >= 3U) {
            /* buf[seq % cnt] is queued for next SOF; buf[(seq-1)%cnt] may be in-flight right now;
               buf[(seq-2)%cnt] is guaranteed finished and quiescent for >= 33-66ms */
            hw->ready_buf = (seq >= 2U) ? ((seq - 2U) % cnt) : 0U;
        } else {
            hw->ready_buf = hw->active_buf % cnt;
        }
        hw->buf_seq    = seq;
        hw->active_buf = next_idx;
        if (hw->dma_pa[next_idx]) {
            cam_wr32(hw->vfe_va, VFE8650_BUS_WM0_IMAGE_ADDR, (uint32_t)(hw->dma_pa[next_idx] >> 8));
            cam_wr32(csid, CSID8650_RUP_AUP_CMD, CSID8650_RUP_AUP_RDI0);
        }
        hw->hw_frames++;
        hw->no_frame_polls = 0U;
        if (cnt < 3U || hw->hw_frames >= 5U) {
            KeInsertQueueDpc(&hw->frame_dpc, NULL, NULL);
        }
    }
    return TRUE;
}

static BOOLEAN CamCsidLiteIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    UNREFERENCED_PARAMETER(Interrupt);
    return cam_csid_service_irqs((CAM_STREAM_HW *)ServiceContext);
}

/* Polling worker for ROOT\TB710CAM when no GIC IRQ is connected + closed-loop AE + contrast AF */
static VOID CamPollThread(PVOID Ctx) {
    CAM_STREAM_HW *hw = (CAM_STREAM_HW *)Ctx;
    while (hw && hw->streaming) {
        uint32_t prev_f = hw->hw_frames;
        if (!hw->irq_obj) {
            (void)cam_csid_service_irqs(hw);
        }
        if (hw->hw_frames == prev_f) {
            hw->no_frame_polls++;
            if (hw->no_frame_polls >= 45U && hw->hw_frames > 0U && hw->streaming && hw->vfe_va && hw->csid_va) {
                uint32_t cnt = (hw->buf_cnt >= 2U && hw->buf_cnt <= 4U) ? hw->buf_cnt : 2U;
                uint32_t idx = hw->active_buf % cnt;
                if (hw->dma_pa[idx]) {
                    cam_wr32(hw->vfe_va, VFE8650_BUS_WM0_IMAGE_ADDR, (uint32_t)(hw->dma_pa[idx] >> 8));
                    cam_wr32(hw->vfe_va, VFE8650_BUS_WM0_CFG, (1U << 0) | (1U << 16));
                    cam_wr32(hw->csid_va, CSID8650_RDI0_CTRL, 1U);
                    cam_wr32(hw->csid_va, CSID8650_RUP_AUP_CMD, CSID8650_RUP_AUP_RDI0);
                }
                hw->no_frame_polls = 0U;
                hw->rekick_count++;
            }
        } else {
            hw->no_frame_polls = 0U;
        }
        uint32_t f = hw->hw_frames;
        BOOLEAN ae_settled  = (hw->isp.last_luma >= 38U && hw->isp.last_luma <= 115U);
        BOOLEAN ae_ready    = (f >= 28U && hw->isp.last_luma <= 140U) || (f >= 12U && ae_settled);
        BOOLEAN af_pending  = (InterlockedCompareExchange(&hw->af_event_pending, 0, 0) != 0);
        BOOLEAN af_sweeping = (hw->cam_idx == 0U && !hw->af_manual && hw->af_state >= 1U && hw->af_state <= 3U && (ae_settled || af_pending));
        if (!af_sweeping && f >= hw->ae_last_frame + 4U) {
            hw->ae_last_frame = f;
            cam_ae_apply(hw);
            if (!hw->irq_obj && hw->streaming) (void)cam_csid_service_irqs(hw);
        }
        if (hw->cam_idx == 0U && !hw->af_manual && (af_pending || (ae_ready && hw->isp.last_luma <= 135U)) && f >= hw->af_step_frame + 3U) {
            hw->af_step_frame = f;
            cam_af_step(hw);
            if (!hw->irq_obj && hw->streaming) (void)cam_csid_service_irqs(hw);
        }
        if (af_pending && f >= hw->af_event_start_frame + 75U) {
            hw->af_state = 0U;
            hw->af_ext_state = (hw->af_locked_score > 8U) ? 3U /* FOCUSED */ : 4U /* FAILED */;
            if (InterlockedExchange(&hw->af_event_pending, 0) != 0 && hw->af_done_cb) {
                hw->af_done_cb(hw->cam_idx, hw->af_ext_state);
            }
        }
        cam_sleep_ms(2U);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static BOOLEAN cam_stream_hw_start(CAM_STREAM_HW *hw) {
    if (!hw || !hw->cci_va || !hw->csiphy_va || !hw->csid_va || !hw->vfe_va) return FALSE;
    if (InterlockedCompareExchange(&hw->streaming, 1, 0) != 0) return TRUE;
    if (!cam_stream_alloc_dma(hw)) {
        InterlockedExchange(&hw->streaming, 0);
        return FALSE;
    }
    hw->buf_cnt = (hw->dma_va[3] && hw->dma_pa[3]) ? 4U
                : ((hw->dma_va[2] && hw->dma_pa[2]) ? 3U : 2U);
    InterlockedExchange(&hw->isp_busy_buf, -1);
    cam_smmu_ensure_bypass();
    cam_isp_init(&hw->isp, hw->cam_idx);
    if (hw->roi_custom != 0U) {
        hw->isp.af_roi_custom = hw->roi_custom;
        hw->isp.af_roi_x0     = hw->roi_x0;
        hw->isp.af_roi_y0     = hw->roi_y0;
        hw->isp.af_roi_x1     = hw->roi_x1;
        hw->isp.af_roi_y1     = hw->roi_y1;
    }
    if (hw->last_good_awb_r >= 240U && hw->last_good_awb_r <= 560U) hw->isp.awb_r = hw->last_good_awb_r;
    if (hw->last_good_awb_b >= 260U && hw->last_good_awb_b <= 660U) hw->isp.awb_b = hw->last_good_awb_b;

    hw->active_buf      = 0U;
    hw->ready_buf       = 0U;
    hw->buf_seq         = 0U;
    hw->hw_frames       = 0U;
    hw->isr_count       = 0U;
    hw->no_frame_polls  = 0U;
    hw->rekick_count    = 0U;
    hw->ae_last_frame   = 0U;
    uint32_t start_dac = (hw->last_good_dac >= 64U && hw->last_good_dac <= 960U) ? hw->last_good_dac : 384U;
    uint32_t af_lo     = (start_dac > 96U) ? (start_dac - 96U) : 64U;
    uint32_t af_hi     = (start_dac + 96U < 960U) ? (start_dac + 96U) : 960U;
    if (hw->cam_idx == 0U && !hw->af_manual) {
        hw->af_state      = 2U;
        hw->af_local_try  = 1U;
        hw->af_dac        = af_lo;
        hw->af_best_dac   = start_dac;
        hw->af_fine_start = af_lo;
        hw->af_fine_end   = af_hi;
    } else {
        hw->af_state      = 0U;
        if (!hw->af_manual) {
            hw->af_dac    = 64U;
        }
        hw->af_best_dac   = 256U;
        hw->af_fine_start = 0U;
        hw->af_fine_end   = 0U;
        hw->af_local_try  = 0U;
    }
    hw->af_best_score   = 0U;
    hw->af_step_frame   = 0U;
    hw->af_locked_score = 0U;
    hw->af_locked_luma  = 0U;
    hw->af_retrig_cnt   = 0U;
    hw->af_settle_cnt   = 0U;
    hw->af_lock_frame   = 0U;
    hw->af_ema_score    = 0U;
    hw->af_lock_logged  = 0U;
    hw->af_ext_state    = (hw->cam_idx == 0U && !hw->af_manual) ? 2U /* SEARCHING */ : 3U /* FOCUSED */;
    InterlockedExchange(&hw->af_event_pending, 0);
    hw->af_event_start_frame = 0U;
    hw->vcm_init_err    = 0U;
    hw->vcm_wr_err      = 0U;
    hw->sensor_wr_ok    = 0U;
    hw->sensor_wr_err   = 0U;
    InterlockedExchange(&hw->rst_done, 0);

    /* 1. CSIPHY4 (Rear 4-lane), CSIPHY1 (Front 4-lane), or CSIPHY3 (Macro 1-lane) */
    cam_csiphy8650_enable(hw->csiphy_va, (uint8_t)hw->settle_cnt, hw->lane_cnt ? hw->lane_cnt : 4U);

    /* 2. CSID_LITE reset + RDI0/RX config */
    volatile uint8_t *csid = hw->csid_va;
    hw->csid_ver = cam_rd32(csid, CSID8650_HW_VERSION);
    cam_wr32(csid, CSID8650_TOP_IRQ_CLEAR, 1U);
    cam_wr32(csid, CSID8650_IRQ_CMD, 1U);
    cam_wr32(csid, CSID8650_TOP_IRQ_MASK, 1U);
    cam_wr32(csid, CSID8650_BUF_DONE_IRQ_CLEAR, CSID8650_LITE_BUF_DONE_RDI0);
    cam_wr32(csid, CSID8650_IRQ_CMD, 1U);
    cam_wr32(csid, CSID8650_BUF_DONE_IRQ_MASK, CSID8650_LITE_BUF_DONE_RDI0);
    cam_wr32(csid, CSID8650_RDI0_IRQ_MASK, (1U << 23));
    cam_wr32(csid, CSID8650_RST_CFG, 0x11U);
    cam_wr32(csid, CSID8650_RST_CMD, 0x05U);
    for (uint32_t t = 0; t < 200U; t++) {
        if (hw->rst_done) break;
        if (cam_rd32(csid, CSID8650_TOP_IRQ_STATUS) & 1U) {
            cam_wr32(csid, CSID8650_TOP_IRQ_CLEAR, 1U);
            cam_wr32(csid, CSID8650_IRQ_CMD, 1U);
            break;
        }
        KeStallExecutionProcessor(50U);
    }

    cam_wr32(csid, CSID8650_TOP_IRQ_MASK, 1U);
    cam_wr32(csid, CSID8650_BUF_DONE_IRQ_CLEAR, CSID8650_LITE_BUF_DONE_RDI0);
    cam_wr32(csid, CSID8650_IRQ_CMD, 1U);
    cam_wr32(csid, CSID8650_BUF_DONE_IRQ_MASK, CSID8650_LITE_BUF_DONE_RDI0);

    uint32_t rdi_cfg0 = (1U << 6) | (1U << 8)
                      | (CSID8650_DECODE_PAYLOAD_ONLY << 12)
                      | (CSID8650_DT_RAW10 << 16);
    cam_wr32(csid, CSID8650_RDI0_CFG0, rdi_cfg0);
    cam_wr32(csid, CSID8650_RDI0_CFG1, (1U << 15) | (1U << 10) | (1U << 5) | (1U << 6) | (1U << 7) | (1U << 8));
    cam_wr32(csid, CSID8650_RDI0_IRQ_SUB_PER, 0U);
    cam_wr32(csid, CSID8650_RDI0_IRQ_SUB_PAT, 1U);
    cam_wr32(csid, CSID8650_RDI0_CTRL, 0U);
    cam_wr32(csid, CSID8650_RDI0_CFG0, rdi_cfg0 | (1U << 31));

    uint32_t lanes_m1 = (hw->lane_cnt >= 1U) ? (hw->lane_cnt - 1U) : 3U;
    uint32_t rx_cfg0 = lanes_m1 | (0x3210U << 4) | ((hw->csiphy_id + 1U) << 20);
    cam_wr32(csid, CSID8650_RX_CFG0, rx_cfg0);
    cam_wr32(csid, CSID8650_RX_CFG1, 1U);
    cam_wr32(csid, CSID8650_RDI0_CTRL, 1U);

    /* 3. VFE_LITE RDI0 WM0 DMA */
    volatile uint8_t *vfe = hw->vfe_va;
    cam_wr32(vfe, VFE8650_BUS_WM_CGC_OVERRIDE, 0x07FFFFFFU);
    cam_wr32(vfe, VFE8650_BUS_WM_TEST_BUS_CTRL, 0U);
    cam_wr32(vfe, VFE8650_BUS_WM0_IMAGE_ADDR, (uint32_t)(hw->dma_pa[0] >> 8));
    cam_wr32(vfe, VFE8650_BUS_WM0_FRAME_INCR, (uint32_t)(hw->raw_bytes >> 8));
    cam_wr32(vfe, VFE8650_BUS_WM0_IMAGE_CFG_0, 0xFFFFU);
    cam_wr32(vfe, VFE8650_BUS_WM0_IMAGE_CFG_2, 0xFFFFU);
    cam_wr32(vfe, VFE8650_BUS_WM0_PACKER_CFG, 0U);
    cam_wr32(vfe, VFE8650_BUS_WM0_FRAMEDROP_PER, 0U);
    cam_wr32(vfe, VFE8650_BUS_WM0_FRAMEDROP_PAT, 1U);
    cam_wr32(vfe, VFE8650_BUS_WM0_IRQ_SUB_PER, 0U);
    cam_wr32(vfe, VFE8650_BUS_WM0_IRQ_SUB_PAT, 1U);
    cam_wr32(vfe, VFE8650_BUS_WM0_MMU_PREFETCH_CFG, 1U);
    cam_wr32(vfe, VFE8650_BUS_WM0_MMU_PREFETCH_MAX, 0xFFFFFFFFU);
    cam_wr32(vfe, VFE8650_BUS_WM0_CFG, (1U << 0) | (1U << 16));
    cam_wr32(csid, CSID8650_RUP_AUP_CMD, CSID8650_RUP_AUP_RDI0);

    /* 4. Program sensor mode & stream-on over CCI0/CCI1 */
    cam_cci_lock();
    (void)cam_cci2_reset_init(hw->cci_va, 1U);
    if (hw->cam_idx == 0U) {
        /* Rear OV13B10 on CCI0 M1 @ 0x36 */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x0103U, 0x01U, 1U);
        cam_sleep_ms(5U);
        hw->sensor_wr_err = cam_cci2_write_table(
            hw->cci_va, 1U, TB710_REAR_ADDR7, g_Ov13b10Pll1120Regs,
            (uint32_t)(sizeof(g_Ov13b10Pll1120Regs) / sizeof(g_Ov13b10Pll1120Regs[0])), &hw->sensor_wr_ok);
        uint32_t e2 = cam_cci2_write_table(
            hw->cci_va, 1U, TB710_REAR_ADDR7, g_Ov13b10Mode2104x1560Regs,
            (uint32_t)(sizeof(g_Ov13b10Mode2104x1560Regs) / sizeof(g_Ov13b10Mode2104x1560Regs[0])), &hw->sensor_wr_ok);
        if (hw->sensor_wr_err == 0U) hw->sensor_wr_err = e2;
        /* Warm-start Rear exposure/gain from previous session or indoor default (1580, 96) */
        if (hw->last_good_exp >= 8U && hw->last_good_exp <= 1580U &&
            hw->last_good_gain >= 16U && hw->last_good_gain <= 248U) {
            hw->ae_exp  = hw->last_good_exp;
            hw->ae_gain = hw->last_good_gain;
        } else {
            hw->ae_exp  = 1580U;
            hw->ae_gain = 96U;
        }
        (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3500U, 0x00U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3501U, (uint16_t)((hw->ae_exp >> 8) & 0xFFU), 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3502U, (uint16_t)(hw->ae_exp & 0xFFU), 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x3508U, (uint16_t)(hw->ae_gain << 3), 2U);
        /* GT9772B VCM probe & init (AAC mode + move to start DAC) */
        cam_vcm_init_and_probe(hw);
        /* STREAM ON */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x0100U, 0x01U, 1U);
    } else if (hw->cam_idx == 1U) {
        /* Front GC13A2 on CCI0 M0 @ 0x39 */
        hw->sensor_wr_err = cam_cci2_write_table(
            hw->cci_va, 0U, TB710_FRONT_ADDR7, g_Gc13a2InitRegs,
            (uint32_t)(sizeof(g_Gc13a2InitRegs) / sizeof(g_Gc13a2InitRegs[0])), &hw->sensor_wr_ok);
        uint32_t e2 = cam_cci2_write_table(
            hw->cci_va, 0U, TB710_FRONT_ADDR7, g_Gc13a2Mode2104x1560Regs,
            (uint32_t)(sizeof(g_Gc13a2Mode2104x1560Regs) / sizeof(g_Gc13a2Mode2104x1560Regs[0])), &hw->sensor_wr_ok);
        if (hw->sensor_wr_err == 0U) hw->sensor_wr_err = e2;
        /* Warm-start Front exposure/gain from previous session or balanced indoor default (1600, 3072) */
        if (hw->last_good_exp >= 8U && hw->last_good_exp <= 3000U &&
            hw->last_good_gain >= 1024U && hw->last_good_gain <= 16384U) {
            hw->ae_exp  = hw->last_good_exp;
            hw->ae_gain = hw->last_good_gain;
        } else {
            hw->ae_exp  = 1600U;
            hw->ae_gain = 3072U;
        }
        uint32_t g3 = hw->ae_gain << 3;
        (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0202U, (uint16_t)hw->ae_exp, 2U);
        (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0204U, (uint16_t)((g3 >> 16) & 0xFFU), 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0205U, (uint16_t)((g3 >> 8) & 0xFFU), 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0206U, (uint16_t)(g3 & 0xFFU), 1U);
        /* STREAM ON */
        (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0100U, 0x01U, 1U);
    } else {
        /* Rear Macro GC02M1 on CCI1 M0 @ 0x37 (8-bit paged regs, 1600x1200 1-lane RAW10) */
        (void)cam_cci2_write_reg8(hw->cci_va, 0U, TB710_MACRO_ADDR7, 0xFEU, 0x00U);
        hw->sensor_wr_err = cam_cci2_write_table8(
            hw->cci_va, 0U, TB710_MACRO_ADDR7, g_Gc02m1Mode1600x1200Regs,
            (uint32_t)(sizeof(g_Gc02m1Mode1600x1200Regs) / sizeof(g_Gc02m1Mode1600x1200Regs[0])), &hw->sensor_wr_ok);
        /* Initial indoor exposure (900 lines) & 4x analog gain (4096) */
        hw->ae_exp  = 900U;
        hw->ae_gain = 4096U;
        cam_gc02m1_set_exp_gain(hw->cci_va, hw->ae_exp, hw->ae_gain);
        /* STREAM ON */
        (void)cam_cci2_write_reg8(hw->cci_va, 0U, TB710_MACRO_ADDR7, 0xFEU, 0x00U);
        (void)cam_cci2_write_reg8(hw->cci_va, 0U, TB710_MACRO_ADDR7, 0x3EU, 0x90U);
    }
    cam_cci_unlock();

    /* Start polling + AE/AF worker thread */
    HANDLE hTh = NULL;
    if (NT_SUCCESS(PsCreateSystemThread(&hTh, THREAD_ALL_ACCESS, NULL, NULL, NULL, CamPollThread, hw))) {
        hw->poll_thread = hTh;
    }
    return TRUE;
}

static void cam_stream_hw_stop(CAM_STREAM_HW *hw) {
    if (!hw) return;
    if (InterlockedCompareExchange(&hw->streaming, 0, 1) == 0) return;

    if (InterlockedExchange(&hw->af_event_pending, 0) != 0 && hw->af_done_cb) {
        hw->af_ext_state = 3U; /* FOCUSED */
        hw->af_done_cb(hw->cam_idx, hw->af_ext_state);
    }

    if (hw->poll_thread) {
        PVOID thObj = NULL;
        if (NT_SUCCESS(ObReferenceObjectByHandle(hw->poll_thread, SYNCHRONIZE, *PsThreadType, KernelMode, &thObj, NULL))) {
            LARGE_INTEGER to; to.QuadPart = -15000000LL;
            KeWaitForSingleObject(thObj, Executive, KernelMode, FALSE, &to);
            ObDereferenceObject(thObj);
        }
        ZwClose(hw->poll_thread);
        hw->poll_thread = NULL;
    }
    InterlockedExchange(&hw->isp_busy_buf, -1);

    if (hw->hw_frames >= 10U) {
        hw->last_good_exp   = hw->ae_exp;
        hw->last_good_gain  = hw->ae_gain;
        hw->last_good_awb_r = hw->isp.awb_r;
        hw->last_good_awb_b = hw->isp.awb_b;
        if (hw->cam_idx == 0U && hw->af_state == 0U && hw->af_locked_score > 15U &&
            hw->af_dac >= 64U && hw->af_dac <= 960U) {
            hw->last_good_dac = hw->af_dac;
        }
    }

    if (hw->cci_va) {
        cam_cci_lock();
        if (hw->cam_idx == 0U) {
            (void)cam_cci2_write_reg(hw->cci_va, 1U, TB710_REAR_ADDR7, 0x0100U, 0x00U, 1U);
            uint8_t vcm_pd[2] = { 0x02U, 0x01U };
            uint8_t addr = hw->vcm_addr ? hw->vcm_addr : TB710_REAR_VCM_ADDR7;
            (void)cam_cci2_write(hw->cci_va, 1U, addr, vcm_pd, 2U);
        } else if (hw->cam_idx == 1U) {
            (void)cam_cci2_write_reg(hw->cci_va, 0U, TB710_FRONT_ADDR7, 0x0100U, 0x80U, 1U);
        } else {
            (void)cam_cci2_write_reg8(hw->cci_va, 0U, TB710_MACRO_ADDR7, 0xFEU, 0x00U);
            (void)cam_cci2_write_reg8(hw->cci_va, 0U, TB710_MACRO_ADDR7, 0x3EU, 0x00U);
        }
        cam_cci_unlock();
    }
    if (hw->vfe_va) {
        cam_wr32(hw->vfe_va, VFE8650_BUS_WM0_CFG, 0U);
    }
    if (hw->csid_va) {
        cam_wr32(hw->csid_va, CSID8650_RDI0_CTRL, 0U);
        cam_wr32(hw->csid_va, CSID8650_RDI0_CFG0, 0U);
        cam_wr32(hw->csid_va, CSID8650_BUF_DONE_IRQ_MASK, 0U);
        cam_wr32(hw->csid_va, CSID8650_TOP_IRQ_MASK, 0U);
        cam_wr32(hw->csid_va, CSID8650_RX_IRQ_MASK, 0U);
        cam_wr32(hw->csid_va, CSID8650_RDI0_IRQ_MASK, 0U);
        cam_wr32(hw->csid_va, CSID8650_TOP_IRQ_CLEAR, 0xFFFFFFFFU);
        cam_wr32(hw->csid_va, CSID8650_RX_IRQ_CLEAR, 0xFFFFFFFFU);
        cam_wr32(hw->csid_va, CSID8650_BUF_DONE_IRQ_CLEAR, 0xFFFFFFFFU);
        cam_wr32(hw->csid_va, CSID8650_RDI0_IRQ_CLEAR, 0xFFFFFFFFU);
        cam_wr32(hw->csid_va, CSID8650_IRQ_CMD, 1U);
    }
    if (hw->csiphy_va) {
        cam_csiphy8650_disable(hw->csiphy_va);
    }
}

#endif /* CAMSS_STREAM_SM8650_H */
