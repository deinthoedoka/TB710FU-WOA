/*
 * camss_hw_sm8650.h - Mainline-aligned Qualcomm SM8650 Camera Subsystem hardware bring-up
 * for Lenovo Xiaoxin Pad Pro GT (TB710FU / topaz):
 *   - Rear Main 13MP : OmniVision OV13B10 (CCI0 M1 @ 0x36, CSIPHY4 4-lane, MCLK4 19.2MHz, RST GPIO 82, ID 0x560D42)
 *   - Front 13MP     : GalaxyCore GC13A2  (CCI0 M0 @ 0x39, CSIPHY1 4-lane, MCLK1 19.2MHz, RST GPIO 7,  ID 0x13A2)
 *   - Rear Macro 2MP : GalaxyCore GC02M1  (CCI1 M0 @ 0x37, CSIPHY3 1-lane, MCLK3 24MHz,   RST GPIO 109, ID 0x02E0)
 *   - Rear AF VCM    : Giantec GT9772B    (CCI0 M1 @ 0x0C, VAF L9B 2.8V)
 */
#ifndef CAMSS_HW_SM8650_H
#define CAMSS_HW_SM8650_H

#include <ntddk.h>
#include <stdint.h>

/* ---- SM8650 Physical Bases (sm8650.dtsi) ---- */
#define SM8650_CAM_PA_CMD_DB         0x81C60000ULL
#define SM8650_CAM_SZ_CMD_DB         0x00020000U
#define SM8650_CAM_PA_APPS_RSC       0x17A20000ULL
#define SM8650_CAM_SZ_APPS_RSC       0x00010000U
#define SM8650_CAM_PA_GCC            0x00100000ULL
#define SM8650_CAM_SZ_GCC            0x00040000U
#define SM8650_CAM_PA_TLMM           0x0F100000ULL
#define SM8650_CAM_SZ_TLMM           0x00300000U
#define SM8650_CAM_PA_CAMCC          0x0ADE0000ULL
#define SM8650_CAM_SZ_CAMCC          0x00020000U
#define SM8650_CAM_PA_CCI0           0x0AC15000ULL
#define SM8650_CAM_PA_CCI1           0x0AC16000ULL
#define SM8650_CAM_SZ_CCI            0x00001000U
#define SM8650_CAM_PA_CSID_WRAPPER   0x0ACB6000ULL
#define SM8650_CAM_PA_CSID_LITE0     0x0ACCB000ULL
#define SM8650_CAM_PA_VFE_LITE0      0x0ACCC000ULL
#define SM8650_CAM_PA_CSID_LITE1     0x0ACD0000ULL
#define SM8650_CAM_PA_VFE_LITE1      0x0ACD1000ULL
#define SM8650_CAM_PA_CSIPHY1        0x0ACE6000ULL
#define SM8650_CAM_PA_CSIPHY3        0x0ACEA000ULL
#define SM8650_CAM_PA_CSIPHY4        0x0ACEC000ULL

/* ---- SM8650 GCC Camera Clock Offsets (gcc-sm8650.c) ---- */
#define SM8650_GCC_CAM_BCR           0x26000U
#define SM8650_GCC_CAM_AHB_CBCR      0x26004U
#define SM8650_GCC_CAM_NRT_AHB_CBCR  0x26008U
#define SM8650_GCC_CAM_RT_AHB_CBCR   0x2600CU
#define SM8650_GCC_CAM_HF_AXI_CBCR   0x26010U
#define SM8650_GCC_CAM_SF_AXI_CBCR   0x2601CU
#define SM8650_GCC_CAM_XO_CBCR       0x26028U

/* ---- SM8650 CAM_CC Offsets (camcc-sm8650.c) ---- */
#define CAMCC_PLL0_BASE              0x00000U  /* Lucid OLE (1200/600/400 MHz) */
#define CAMCC_PLL2_BASE              0x02000U  /* Rivian EVO (960 MHz for 24MHz MCLK3) */
#define CAMCC_FAST_AHB_RCGR          0x10018U
#define CAMCC_SLOW_AHB_RCGR          0x10034U
#define CAMCC_CPHY_RX_RCGR           0x1104CU
#define CAMCC_IFE_LITE_RCGR          0x13000U
#define CAMCC_IFE_LITE_CBCR          0x13018U
#define CAMCC_CPAS_IFE_LITE_CBCR     0x13024U
#define CAMCC_IFE_LITE_CSID_RCGR     0x13028U
#define CAMCC_IFE_LITE_CSID_CBCR     0x13040U
#define CAMCC_IFE_LITE_CPHY_RX_CBCR  0x1304CU
#define CAMCC_IFE_LITE_AHB_CBCR      0x13050U
#define CAMCC_CCI0_RCGR              0x131CCU
#define CAMCC_CCI0_CBCR              0x131E4U
#define CAMCC_CCI1_RCGR              0x131E8U
#define CAMCC_CCI1_CBCR              0x13200U
#define CAMCC_CPAS_AHB_CBCR          0x13220U
#define CAMCC_CPAS_FAST_AHB_CBCR     0x1322CU
#define CAMCC_CSID_RCGR              0x13238U
#define CAMCC_CSID_CBCR              0x13250U
#define CAMCC_CAMNOC_AXI_RT_RCGR     0x1325CU
#define CAMCC_CAMNOC_AXI_RT_CBCR     0x13274U
#define CAMCC_CAMNOC_AXI_NRT_CBCR    0x13284U
#define CAMCC_CAMNOC_DCD_XO_CBCR     0x13290U
#define CAMCC_CAMNOC_XO_CBCR         0x13294U
#define CAMCC_QDSS_DEBUG_XO_CBCR     0x132B8U
#define CAMCC_TITAN_TOP_GDSCR        0x132BCU
#define CAMCC_CORE_AHB_CBCR          0x132D0U
#define CAMCC_XO_RCGR                0x132D4U
#define CAMCC_GDSC_CLK_CBCR          0x132ECU
#define CAMCC_SLEEP_CLK_CBCR         0x13308U
#define CAMCC_DRV_XO_CLK_CBCR        0x13314U
#define CAMCC_DRV_AHB_CLK_CBCR       0x13318U
#define CAMCC_MCLK1_RCGR             0x1501CU
#define CAMCC_MCLK1_CBCR             0x15034U
#define CAMCC_MCLK3_RCGR             0x15054U
#define CAMCC_MCLK3_CBCR             0x1506CU
#define CAMCC_MCLK4_RCGR             0x15070U
#define CAMCC_MCLK4_CBCR             0x15088U
#define CAMCC_CSID_CSIPHY_RX_CBCR    0x15100U
#define CAMCC_CSI1PHYTIMER_RCGR      0x15104U
#define CAMCC_CSI1PHYTIMER_CBCR      0x1511CU
#define CAMCC_CSIPHY1_CBCR           0x15120U
#define CAMCC_CSI3PHYTIMER_RCGR      0x15144U
#define CAMCC_CSI3PHYTIMER_CBCR      0x1515CU
#define CAMCC_CSIPHY3_CBCR           0x15160U
#define CAMCC_CSI4PHYTIMER_RCGR      0x15164U
#define CAMCC_CSI4PHYTIMER_CBCR      0x1517CU
#define CAMCC_CSIPHY4_CBCR           0x15180U

/* ---- Qualcomm CCI v2 Registers (i2c-qcom-cci.c) ---- */
#define CCI2_HW_VERSION              0x0000U
#define CCI2_RESET_CMD               0x0004U
#define CCI2_RESET_CMD_MASK          0x0F73F3F7U
#define CCI2_RESET_CMD_M0_MASK       0x000003F1U
#define CCI2_RESET_CMD_M1_MASK       0x0003F001U
#define CCI2_QUEUE_START             0x0008U
#define CCI2_HALT_REQ                0x0034U
#define CCI2_SCL_CTL(m)              (0x0100U + 0x100U * (m))
#define CCI2_SDA_CTL_0(m)            (0x0104U + 0x100U * (m))
#define CCI2_SDA_CTL_1(m)            (0x0108U + 0x100U * (m))
#define CCI2_SDA_CTL_2(m)            (0x010CU + 0x100U * (m))
#define CCI2_MISC_CTL(m)             (0x0110U + 0x100U * (m))
#define CCI2_READ_DATA(m)            (0x0118U + 0x100U * (m))
#define CCI2_READ_BUF_LEVEL(m)       (0x011CU + 0x100U * (m))
#define CCI2_Q_EXEC_WORD_CNT(m, n)   (0x0300U + 0x200U * (m) + 0x100U * (n))
#define CCI2_Q_CUR_WORD_CNT(m, n)    (0x0304U + 0x200U * (m) + 0x100U * (n))
#define CCI2_Q_LOAD_DATA(m, n)       (0x0310U + 0x200U * (m) + 0x100U * (n))
#define CCI2_IRQ_GLOBAL_CLEAR        0x0C00U
#define CCI2_IRQ_MASK_0              0x0C04U
#define CCI2_IRQ_CLEAR_0             0x0C08U
#define CCI2_IRQ_STATUS_0            0x0C0CU

#define CCI2_IRQ_M0_RD_DONE          (1U << 0)
#define CCI2_IRQ_M0_Q0_REPORT        (1U << 4)
#define CCI2_IRQ_M0_Q1_REPORT        (1U << 8)
#define CCI2_IRQ_M1_RD_DONE          (1U << 12)
#define CCI2_IRQ_M1_Q0_REPORT        (1U << 16)
#define CCI2_IRQ_M1_Q1_REPORT        (1U << 20)
#define CCI2_IRQ_RST_DONE_ACK        (1U << 24)
#define CCI2_IRQ_M0_HALT_ACK         (1U << 25)
#define CCI2_IRQ_M1_HALT_ACK         (1U << 26)
#define CCI2_IRQ_M0_ERROR            0x18000EE6U
#define CCI2_IRQ_M1_ERROR            0x60EE6000U

#define CCI2_OP_SET_PARAM            1U
#define CCI2_OP_REPORT               8U
#define CCI2_OP_WRITE                9U
#define CCI2_OP_READ                 10U
#define CCI2_REPORT_IRQ_EN           (1U << 8)

/* TB710FU Sensor I2C Addresses (7-bit) & GPIOs */
#define TB710_REAR_ADDR7             0x36U  /* OV13B10 on CCI0 M1 */
#define TB710_REAR_VCM_ADDR7         0x0CU  /* GT9772B on CCI0 M1 */
#define TB710_FRONT_ADDR7            0x39U  /* GC13A2  on CCI0 M0 */
#define TB710_MACRO_ADDR7            0x37U  /* GC02M1  on CCI1 M0 */
#define TB710_REAR_RST_GPIO          82U
#define TB710_FRONT_RST_GPIO         7U
#define TB710_MACRO_RST_GPIO         109U
#define TB710_MCLK1_GPIO             101U
#define TB710_MCLK3_GPIO             103U
#define TB710_MCLK4_GPIO             104U

typedef struct _CAM_SM8650_BRINGUP {
    uint32_t rpmh_mask;
    uint32_t mmcx_vlvl;
    uint32_t mxc_vlvl;
    uint32_t gcc_bcr;
    uint32_t gcc_ahb;
    uint32_t gcc_xo;
    uint32_t gcc_hf_axi;
    uint32_t titan_gdscr;
    uint32_t titan_cfg;
    uint32_t pll0_mode;
    uint32_t pll2_mode;
    uint32_t cpas_ahb;
    uint32_t camnoc_axi;
    uint32_t cci0_cbcr;
    uint32_t cci1_cbcr;
    uint32_t mclk1_cbcr;
    uint32_t mclk3_cbcr;
    uint32_t mclk4_cbcr;
    uint32_t csid_cbcr;
    uint32_t ife_lite_cbcr;
    uint32_t csiphy1_cbcr;
    uint32_t csiphy3_cbcr;
    uint32_t csiphy4_cbcr;
    uint32_t cci0_ver;
    uint32_t cci0_rst_ok;
    uint32_t cci1_ver;
    uint32_t cci1_rst_ok;
    uint32_t cci_clk_37m5;
    uint32_t rear_id;
    uint32_t rear_err;
    uint32_t front_id;
    uint32_t front_err;
    uint32_t macro_id;
    uint32_t macro_err;
} CAM_SM8650_BRINGUP;

static __inline uint32_t cam_rd32(volatile uint8_t *base, uint32_t off) {
    __dmb(_ARM64_BARRIER_SY);
    uint32_t v = *(volatile uint32_t *)(base + off);
    __dmb(_ARM64_BARRIER_SY);
    return v;
}

static __inline void cam_wr32(volatile uint8_t *base, uint32_t off, uint32_t val) {
    __dmb(_ARM64_BARRIER_SY);
    *(volatile uint32_t *)(base + off) = val;
    __dmb(_ARM64_BARRIER_SY);
}

static __inline void cam_sleep_ms(uint32_t ms) {
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

/* ---- Minimal standalone SM8650 CMD-DB + RPMh RSC DRV2 TCS1 sender ---- */
typedef struct {
    uint32_t addr;
    uint16_t levels[16];
    uint32_t level_cnt;
} CAM_RPMH_RES;

static uint16_t cam_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t cam_le32(const uint8_t *p) { return (uint32_t)cam_le16(p) | ((uint32_t)cam_le16(p + 2) << 16); }

static int cam_cmd_db_find(const uint8_t *db, uint32_t sz, const char *name, CAM_RPMH_RES *out) {
    if (!db || sz < 144U || cam_le32(db + 4U) != 0x0C0330DBU || !name || !out) return 0;
    uint8_t key[8] = {0};
    for (uint32_t i = 0; i < 8U && name[i]; i++) key[i] = (uint8_t)name[i];
    for (uint32_t s = 0; s < 8U; s++) {
        const uint8_t *slv = db + 8U + 16U * s;
        if (!cam_le16(slv)) break;
        uint32_t heads = 144U + cam_le16(slv + 2U);
        uint32_t data  = 144U + cam_le16(slv + 4U);
        uint32_t cnt   = cam_le16(slv + 6U);
        if (heads + cnt * 24U > sz) return 0;
        for (uint32_t e = 0; e < cnt; e++) {
            const uint8_t *ent = db + heads + 24U * e;
            int eq = 1;
            for (uint32_t k = 0; k < 8U; k++) {
                if (ent[k] != key[k]) { eq = 0; break; }
            }
            if (!eq) continue;
            for (size_t z = 0; z < sizeof(*out); z++) ((uint8_t *)out)[z] = 0;
            out->addr = cam_le32(ent + 16U);
            uint32_t dlen = cam_le16(ent + 20U);
            uint32_t at   = data + cam_le16(ent + 22U);
            if (!out->addr || at + dlen > sz) return 0;
            for (uint32_t l = 0; l + 1U < dlen && out->level_cnt < 16U; l += 2U) {
                uint16_t lv = cam_le16(db + at + l);
                if (out->level_cnt && !lv) break;
                out->levels[out->level_cnt++] = lv;
            }
            return 1;
        }
    }
    return 0;
}

static uint32_t cam_arc_hlvl(const CAM_RPMH_RES *res, uint16_t min_vlvl) {
    if (!res || res->level_cnt == 0U) return 1U;
    uint32_t best = 0U;
    for (uint32_t i = 0; i < res->level_cnt; i++) {
        if (res->levels[i] == 0U && i > 0U) break;
        best = i;
        if (res->levels[i] >= min_vlvl) return i;
    }
    return best;
}

/* Use TCS 1 (stride 672) to avoid colliding with Adreno750 GPU (TCS 0) */
static int cam_rpmh_send_one(volatile uint8_t *rsc, uint32_t drv_major, uint32_t addr, uint32_t data) {
    const uint32_t tcs = 1U;
    const uint32_t tcs_bit = (1U << tcs);
    const uint32_t top = 0x0D00U;
    const uint32_t base = top + 672U * tcs;
    const uint32_t irqen  = 0x00U;
    const uint32_t irqst  = 0x04U;
    const uint32_t irqclr = 0x08U;
    const uint32_t wait   = (drv_major >= 3U) ? 0x20U : 0x10U;
    const uint32_t ctrl   = (drv_major >= 3U) ? 0x24U : 0x14U;
    const uint32_t stat   = (drv_major >= 3U) ? 0x28U : 0x18U;
    const uint32_t cmden  = (drv_major >= 3U) ? 0x2CU : 0x1CU;
    const uint32_t msgid  = (drv_major >= 3U) ? 0x34U : 0x30U;
    const uint32_t caddr  = (drv_major >= 3U) ? 0x38U : 0x34U;
    const uint32_t cdata  = (drv_major >= 3U) ? 0x3CU : 0x38U;

    for (uint32_t i = 0; i < 200U; i++) {
        if ((cam_rd32(rsc, base + stat) & 1U) != 0U) break;
        KeStallExecutionProcessor(50U);
    }
    if ((cam_rd32(rsc, base + stat) & 1U) == 0U) return 0;

    uint32_t svIrq = cam_rd32(rsc, top + irqen);
    if ((svIrq & tcs_bit) == 0U) cam_wr32(rsc, top + irqen, svIrq | tcs_bit);

    cam_wr32(rsc, base + ctrl, 0U);
    cam_wr32(rsc, top + irqclr, tcs_bit);
    cam_wr32(rsc, base + cmden, 0U);
    cam_wr32(rsc, base + msgid, 8U | (1U << 8) | (1U << 16));
    cam_wr32(rsc, base + caddr, addr);
    cam_wr32(rsc, base + cdata, data);
    cam_wr32(rsc, base + wait, 1U);
    cam_wr32(rsc, base + cmden, 1U);

    uint32_t c = cam_rd32(rsc, base + ctrl);
    c &= ~(1U << 24); cam_wr32(rsc, base + ctrl, c); (void)cam_rd32(rsc, base + ctrl);
    c &= ~(1U << 16); cam_wr32(rsc, base + ctrl, c); (void)cam_rd32(rsc, base + ctrl);
    c |=  (1U << 16); cam_wr32(rsc, base + ctrl, c); (void)cam_rd32(rsc, base + ctrl);
    c |=  (1U << 24); cam_wr32(rsc, base + ctrl, c); (void)cam_rd32(rsc, base + ctrl);

    int acked = 0;
    for (uint32_t i = 0; i < 1000U; i++) {
        if ((cam_rd32(rsc, top + irqst) & tcs_bit) != 0U) { acked = 1; break; }
        KeStallExecutionProcessor(20U);
    }
    cam_wr32(rsc, top + irqclr, tcs_bit);
    cam_wr32(rsc, base + ctrl, 0U);
    cam_wr32(rsc, base + cmden, 0U);
    return acked;
}

static void cam_vote_rails(CAM_SM8650_BRINGUP *st) {
    PHYSICAL_ADDRESS pa;
    uint8_t *db = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, SM8650_CAM_SZ_CMD_DB, 'MACT');
    if (!db) return;

    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CMD_DB;
    volatile uint8_t *dbva = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CMD_DB, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_APPS_RSC;
    volatile uint8_t *rsc = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_APPS_RSC, PAGE_READWRITE | PAGE_NOCACHE);
    if (!dbva || !rsc) {
        if (dbva) MmUnmapIoSpace((PVOID)dbva, SM8650_CAM_SZ_CMD_DB);
        if (rsc)  MmUnmapIoSpace((PVOID)rsc, SM8650_CAM_SZ_APPS_RSC);
        ExFreePoolWithTag(db, 'MACT');
        return;
    }

    for (uint32_t i = 0; i < SM8650_CAM_SZ_CMD_DB; i += 4U) {
        *(uint32_t *)(db + i) = cam_rd32(dbva, i);
    }
    MmUnmapIoSpace((PVOID)dbva, SM8650_CAM_SZ_CMD_DB);

    uint32_t drv_major = (cam_rd32(rsc, 0U) >> 16) & 0xFFU;

    /* 1. ARC power domains: xo.lvl, mxc.lvl (NOM=256), mmcx.lvl (NOM=256) */
    CAM_RPMH_RES res;
    if (cam_cmd_db_find(db, SM8650_CAM_SZ_CMD_DB, "xo.lvl", &res)) {
        uint32_t hl = cam_arc_hlvl(&res, 0x80U);
        if (cam_rpmh_send_one(rsc, drv_major, res.addr, hl)) st->rpmh_mask |= (1U << 0);
    }
    if (cam_cmd_db_find(db, SM8650_CAM_SZ_CMD_DB, "mxc.lvl", &res)) {
        uint32_t hl = cam_arc_hlvl(&res, 256U);
        st->mxc_vlvl = hl;
        if (cam_rpmh_send_one(rsc, drv_major, res.addr, hl)) st->rpmh_mask |= (1U << 1);
    }
    if (cam_cmd_db_find(db, SM8650_CAM_SZ_CMD_DB, "mmcx.lvl", &res)) {
        uint32_t hl = cam_arc_hlvl(&res, 256U);
        st->mmcx_vlvl = hl;
        if (cam_rpmh_send_one(rsc, drv_major, res.addr, hl)) st->rpmh_mask |= (1U << 2);
    }

    /* 2. TB710FU VRM rails (verified in tb710fu-cameras-mainline.dtsi & stage3b.dts):
     *   CSIPHY: ldoi2 (0.88V), ldoi3 (1.2V)
     *   Rear OV13B10 + GT9772B: ldob4 (1.8V vio), ldob16 (2.8V avdd), ldob11 (1.2V dvdd), ldob9 (2.8V vaf)
     *   Front GC13A2: ldob4 (1.8V vio), ldob14 (2.8V avdd), ldog2 (1.1V dvdd)
     *   Note: bobb1/smpc1/smpc3/smpg3 are already boot-on parents; we vote them gently too if present. */
    static const struct { const char *name; uint32_t mv; } kRails[] = {
        { "ldoi2",   880U }, /* CSIPHY 0.88V */
        { "ldoi3",  1200U }, /* CSIPHY 1.2V */
        { "ldob4",  1800U }, /* Shared cam_vio 1.8V (OV13B10 + GC13A2) */
        { "ldob11", 1200U }, /* OV13B10 dvdd 1.2V (shared with panel) */
        { "ldob16", 2800U }, /* OV13B10 avdd 2.8V */
        { "ldob9",  2800U }, /* GT9772B VCM vaf 2.8V */
        { "ldob14", 2800U }, /* GC13A2 avdd 2.8V (shared with touch at 2.8V) */
        { "ldog2",  1100U }, /* GC13A2 dvdd 1.1V (fragment@82 truth) */
    };
    for (uint32_t i = 0; i < (uint32_t)(sizeof(kRails) / sizeof(kRails[0])); i++) {
        if (!cam_cmd_db_find(db, SM8650_CAM_SZ_CMD_DB, kRails[i].name, &res)) continue;
        cam_rpmh_send_one(rsc, drv_major, res.addr + 8U, 7U);         /* HPM */
        cam_rpmh_send_one(rsc, drv_major, res.addr,      kRails[i].mv);
        if (cam_rpmh_send_one(rsc, drv_major, res.addr + 4U, 1U)) {   /* ENABLE */
            st->rpmh_mask |= (1U << (3U + i));
        }
    }

    /* 3. Vote BCMs for CAMNOC HF/Config paths (CN0, MM0, MM1) */
    static const char *const kBcms[] = { "CN0", "MM0", "MM1" };
    for (uint32_t i = 0; i < 3U; i++) {
        if (cam_cmd_db_find(db, SM8650_CAM_SZ_CMD_DB, kBcms[i], &res)) {
            uint32_t vote = 0x200U;
            if (cam_rpmh_send_one(rsc, drv_major, res.addr, (1U << 30) | (1U << 29) | (vote << 14) | vote)) {
                st->rpmh_mask |= (1U << (16U + i));
            }
        }
    }

    MmUnmapIoSpace((PVOID)rsc, SM8650_CAM_SZ_APPS_RSC);
    ExFreePoolWithTag(db, 'MACT');
    cam_sleep_ms(10);
}

static uint32_t cam_enable_cbcr_hwcg(volatile uint8_t *base, uint32_t off) {
    uint32_t v = cam_rd32(base, off);
    cam_wr32(base, off, v | 1U);
    if (v & 2U) return cam_rd32(base, off);
    for (uint32_t i = 0; i < 200U; i++) {
        v = cam_rd32(base, off);
        if ((v & 0x80000000U) == 0U) break;
        KeStallExecutionProcessor(10U);
    }
    return v;
}

static uint32_t cam_enable_cbcr(volatile uint8_t *base, uint32_t off) {
    uint32_t v = cam_rd32(base, off);
    cam_wr32(base, off, v | 1U);
    for (uint32_t i = 0; i < 200U; i++) {
        v = cam_rd32(base, off);
        if ((v & 0x80000000U) == 0U) break;
        KeStallExecutionProcessor(10U);
    }
    return v;
}

static void cam_disable_cbcr(volatile uint8_t *base, uint32_t off) {
    uint32_t v = cam_rd32(base, off);
    cam_wr32(base, off, v & ~1U);
}

static void cam_rcg2_set(volatile uint8_t *cc, uint32_t cmd_off, uint32_t src, uint32_t hid,
                         uint32_t m, uint32_t n) {
    cam_wr32(cc, cmd_off, cam_rd32(cc, cmd_off) | 2U); /* ROOT_EN */
    for (uint32_t i = 0; i < 200U; i++) {
        if ((cam_rd32(cc, cmd_off) & 0x80000000U) == 0U) break;
        KeStallExecutionProcessor(5U);
    }
    uint32_t cfg = (src << 8) | (hid & 0x1FU);
    if (n != 0U) {
        cfg |= (2U << 12);
        cam_wr32(cc, cmd_off + 0x08U, m & 0xFFU);
        cam_wr32(cc, cmd_off + 0x0CU, (~(n - m)) & 0xFFU);
        cam_wr32(cc, cmd_off + 0x10U, (~(n)) & 0xFFU);
    }
    cam_wr32(cc, cmd_off + 0x04U, cfg);
    cam_wr32(cc, cmd_off + 0x00U, cam_rd32(cc, cmd_off + 0x00U) | 1U); /* UPDATE */
    for (uint32_t i = 0; i < 200U; i++) {
        if ((cam_rd32(cc, cmd_off + 0x00U) & 1U) == 0U) break;
        KeStallExecutionProcessor(5U);
    }
    cam_wr32(cc, cmd_off, cam_rd32(cc, cmd_off) & ~2U); /* clear ROOT_EN */
}

/* Lucid OLE PLL0 enable (camcc-sm8650.c: 1200 MHz MAIN, 600 MHz EVEN, 400 MHz ODD) */
static uint32_t cam_enable_pll0_lucid_ole(volatile uint8_t *cc) {
    uint32_t b = CAMCC_PLL0_BASE;
    uint32_t mode = cam_rd32(cc, b + 0x00U);
    if ((mode & (1U << 31)) != 0U && (mode & 1U) != 0U) return mode;
    cam_wr32(cc, b + 0x04U, 0U);          /* OPMODE = STANDBY */
    cam_wr32(cc, b + 0x00U, mode & ~1U);  /* clear OUTCTRL */
    cam_wr32(cc, b + 0x10U, 0x3EU | (0x44U << 16) | (0x44U << 24));
    cam_wr32(cc, b + 0x14U, 0x8000U);     /* ALPHA_VAL = 0x8000 -> 1200 MHz */
    cam_wr32(cc, b + 0x18U, 0x00008400U); /* USER_CTL (EVEN=div2, ODD=div3) */
    cam_wr32(cc, b + 0x1CU, 0x00000005U); /* USER_CTL_U */
    cam_wr32(cc, b + 0x20U, 0x20485699U); /* CONFIG_CTL */
    cam_wr32(cc, b + 0x24U, 0x00182261U); /* CONFIG_CTL_U */
    cam_wr32(cc, b + 0x28U, 0x82AA299CU); /* CONFIG_CTL_U1 */
    cam_wr32(cc, b + 0x30U, 0x00000003U); /* TEST_CTL_U */
    cam_wr32(cc, b + 0x34U, 0x00009000U); /* TEST_CTL_U1 */
    cam_wr32(cc, b + 0x38U, 0x00000034U); /* TEST_CTL_U2 */
    cam_wr32(cc, b + 0x00U, cam_rd32(cc, b + 0x00U) | 0x04U); /* RESET_N */
    KeStallExecutionProcessor(10U);
    cam_wr32(cc, b + 0x04U, 1U);          /* OPMODE = RUN */
    for (uint32_t i = 0; i < 1500U; i++) {
        if ((cam_rd32(cc, b + 0x00U) & (1U << 31)) != 0U) break;
        KeStallExecutionProcessor(1U);
    }
    cam_wr32(cc, b + 0x18U, cam_rd32(cc, b + 0x18U) | 0x07U); /* MAIN, EVEN, ODD */
    cam_wr32(cc, b + 0x00U, cam_rd32(cc, b + 0x00U) | 0x01U); /* OUTCTRL */
    return cam_rd32(cc, b + 0x00U);
}

/* Rivian EVO PLL2 enable (camcc-sm8650.c: L=0x32 -> 960 MHz for 24 MHz MCLK3) */
static uint32_t cam_enable_pll2_rivian_evo(volatile uint8_t *cc) {
    uint32_t b = CAMCC_PLL2_BASE;
    uint32_t mode = cam_rd32(cc, b + 0x00U);
    uint32_t opm  = cam_rd32(cc, b + 0x04U);
    if ((opm & 1U) != 0U && (mode & 1U) != 0U && (mode & (1U << 31)) != 0U) return mode;
    cam_wr32(cc, b + 0x1CU, 0x10000030U); /* CONFIG_CTL */
    cam_wr32(cc, b + 0x20U, 0x80890263U); /* CONFIG_CTL_U */
    cam_wr32(cc, b + 0x24U, 0x00000217U); /* CONFIG_CTL_U1 */
    cam_wr32(cc, b + 0x28U, 0x00000000U); /* TEST_CTL */
    cam_wr32(cc, b + 0x2CU, 0x00000000U); /* TEST_CTL_U */
    cam_wr32(cc, b + 0x10U, 0x00000032U); /* L_VAL = 50 (960 MHz) */
    cam_wr32(cc, b + 0x14U, 0x00000001U); /* USER_CTL */
    cam_wr32(cc, b + 0x18U, 0x00000000U); /* USER_CTL_U */
    cam_wr32(cc, b + 0x04U, 0U);          /* OPMODE = STANDBY */
    cam_wr32(cc, b + 0x00U, (mode & ~0x7U) | 0x06U); /* RESET_N | BYPASSNL, clear OUTCTRL */
    KeStallExecutionProcessor(10U);
    cam_wr32(cc, b + 0x04U, 1U);          /* OPMODE = RUN */
    for (uint32_t i = 0; i < 1500U; i++) {
        if ((cam_rd32(cc, b + 0x00U) & (1U << 31)) != 0U) break;
        KeStallExecutionProcessor(1U);
    }
    cam_wr32(cc, b + 0x14U, cam_rd32(cc, b + 0x14U) | 0x07U); /* PLL_OUT_MASK */
    cam_wr32(cc, b + 0x00U, cam_rd32(cc, b + 0x00U) | 0x01U); /* OUTCTRL */
    return cam_rd32(cc, b + 0x00U);
}

/* ---- CCI v2 Reset, Init, Write, Read ---- */
static int cam_cci2_reset_init(volatile uint8_t *cci, uint32_t is_37m5) {
    cam_wr32(cci, CCI2_IRQ_MASK_0, 0xFFFFFFFFU);
    cam_wr32(cci, CCI2_IRQ_CLEAR_0, 0xFFFFFFFFU);
    cam_wr32(cci, CCI2_IRQ_GLOBAL_CLEAR, 1U);

    cam_wr32(cci, CCI2_RESET_CMD, CCI2_RESET_CMD_MASK);
    int rst_ok = 0;
    for (uint32_t i = 0; i < 500U; i++) {
        uint32_t st = cam_rd32(cci, CCI2_IRQ_STATUS_0);
        if (st & CCI2_IRQ_RST_DONE_ACK) {
            cam_wr32(cci, CCI2_IRQ_CLEAR_0, st);
            cam_wr32(cci, CCI2_IRQ_GLOBAL_CLEAR, 1U);
            rst_ok = 1;
            break;
        }
        KeStallExecutionProcessor(20U);
    }

    for (uint32_t m = 0; m < 2U; m++) {
        if (is_37m5) {
            cam_wr32(cci, CCI2_SCL_CTL(m),   (38U << 16) | 56U);
            cam_wr32(cci, CCI2_SDA_CTL_0(m), (40U << 16) | 40U);
            cam_wr32(cci, CCI2_SDA_CTL_1(m), (22U << 16) | 35U);
            cam_wr32(cci, CCI2_SDA_CTL_2(m), (62U << 16));
            cam_wr32(cci, CCI2_MISC_CTL(m),  (6U << 4) | 3U);
        } else {
            cam_wr32(cci, CCI2_SCL_CTL(m),   (20U << 16) | 28U);
            cam_wr32(cci, CCI2_SDA_CTL_0(m), (21U << 16) | 21U);
            cam_wr32(cci, CCI2_SDA_CTL_1(m), (13U << 16) | 18U);
            cam_wr32(cci, CCI2_SDA_CTL_2(m), (32U << 16));
            cam_wr32(cci, CCI2_MISC_CTL(m),  (6U << 4) | 3U);
        }
    }
    return rst_ok;
}

static uint32_t cam_cci2_run_queue(volatile uint8_t *cci, uint32_t m, uint32_t q) {
    uint32_t cnt = cam_rd32(cci, CCI2_Q_CUR_WORD_CNT(m, q));
    cam_wr32(cci, CCI2_Q_EXEC_WORD_CNT(m, q), cnt);
    cam_wr32(cci, CCI2_IRQ_CLEAR_0, 0xFFFFFFFFU);
    cam_wr32(cci, CCI2_IRQ_GLOBAL_CLEAR, 1U);
    cam_wr32(cci, CCI2_QUEUE_START, 1U << (m * 2U + q));

    uint32_t done_mask = (m == 0U)
        ? (CCI2_IRQ_M0_RD_DONE | CCI2_IRQ_M0_Q0_REPORT | CCI2_IRQ_M0_Q1_REPORT)
        : (CCI2_IRQ_M1_RD_DONE | CCI2_IRQ_M1_Q0_REPORT | CCI2_IRQ_M1_Q1_REPORT);
    uint32_t err_mask = (m == 0U) ? CCI2_IRQ_M0_ERROR : CCI2_IRQ_M1_ERROR;

    for (uint32_t i = 0; i < 300U; i++) {
        uint32_t st = cam_rd32(cci, CCI2_IRQ_STATUS_0);
        if (st & (done_mask | err_mask)) {
            cam_wr32(cci, CCI2_IRQ_CLEAR_0, st);
            cam_wr32(cci, CCI2_IRQ_GLOBAL_CLEAR, 1U);
            if (st & err_mask) {
                cam_wr32(cci, CCI2_HALT_REQ, 1U << m);
                KeStallExecutionProcessor(100U);
                cam_wr32(cci, CCI2_RESET_CMD, (m == 0U) ? CCI2_RESET_CMD_M0_MASK : CCI2_RESET_CMD_M1_MASK);
                KeStallExecutionProcessor(100U);
                cam_wr32(cci, CCI2_IRQ_CLEAR_0, 0xFFFFFFFFU);
                cam_wr32(cci, CCI2_IRQ_GLOBAL_CLEAR, 1U);
                return st;
            }
            return 0U;
        }
        KeStallExecutionProcessor(20U);
    }
    return 0xDEAD0001U;
}

static uint32_t cam_cci2_write(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                               const uint8_t *buf, uint32_t len) {
    if (len == 0U || len > 11U) return 0xDEAD0002U;
    uint32_t q = 0U;
    cam_wr32(cci, CCI2_Q_LOAD_DATA(m, q), CCI2_OP_SET_PARAM | ((uint32_t)(addr7 & 0x7FU) << 4));
    uint8_t load[16] = {0};
    load[0] = (uint8_t)(CCI2_OP_WRITE | (len << 4));
    for (uint32_t j = 0; j < len; j++) load[1U + j] = buf[j];
    for (uint32_t j = 0; j < 1U + len; j += 4U) {
        uint32_t w = (uint32_t)load[j] | ((uint32_t)load[j + 1] << 8)
                   | ((uint32_t)load[j + 2] << 16) | ((uint32_t)load[j + 3] << 24);
        cam_wr32(cci, CCI2_Q_LOAD_DATA(m, q), w);
    }
    cam_wr32(cci, CCI2_Q_LOAD_DATA(m, q), CCI2_OP_REPORT | CCI2_REPORT_IRQ_EN);
    return cam_cci2_run_queue(cci, m, q);
}

static uint32_t cam_cci2_read(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                              uint8_t *out, uint32_t len) {
    if (len == 0U || len > 12U) return 0xDEAD0003U;
    uint32_t q = 1U;
    cam_wr32(cci, CCI2_Q_LOAD_DATA(m, q), CCI2_OP_SET_PARAM | ((uint32_t)(addr7 & 0x7FU) << 4));
    cam_wr32(cci, CCI2_Q_LOAD_DATA(m, q), CCI2_OP_READ | (len << 4));
    uint32_t err = cam_cci2_run_queue(cci, m, q);
    if (err != 0U) return err;

    uint32_t words = cam_rd32(cci, CCI2_READ_BUF_LEVEL(m));
    uint32_t idx = 0U;
    int first = 1;
    while (words > 0U) {
        uint32_t w = cam_rd32(cci, CCI2_READ_DATA(m));
        for (uint32_t i = 0; i < 4U && idx < len; i++) {
            if (first) { first = 0; continue; }
            out[idx++] = (uint8_t)((w >> (i * 8U)) & 0xFFU);
        }
        words--;
    }
    return (idx == len) ? 0U : 0xDEAD0004U;
}

static uint32_t cam_cci2_read_reg16(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                    uint16_t reg, uint8_t *out, uint32_t nbytes) {
    uint8_t rb[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFFU) };
    uint32_t err = cam_cci2_write(cci, m, addr7, rb, 2U);
    if (err != 0U) return err;
    return cam_cci2_read(cci, m, addr7, out, nbytes);
}

static uint32_t cam_cci2_read_reg8(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                   uint8_t reg, uint8_t *out, uint32_t nbytes) {
    uint32_t err = cam_cci2_write(cci, m, addr7, &reg, 1U);
    if (err != 0U) return err;
    return cam_cci2_read(cci, m, addr7, out, nbytes);
}

static void cam_tlmm_cfg(volatile uint8_t *tlmm, uint32_t gpio, uint32_t func, uint32_t drv_ma,
                         uint32_t pull, int is_out, int out_val, int i2c_pull) {
    uint32_t off = gpio * 0x1000U;
    uint32_t old = cam_rd32(tlmm, off + 0U);
    uint32_t drv = (drv_ma >= 16U) ? 7U : ((drv_ma >= 4U) ? 1U : 0U);
    uint32_t ctl = (pull & 3U) | ((func & 0xFU) << 2) | ((drv & 7U) << 6) | (is_out ? (1U << 9) : 0U);
    if (i2c_pull) ctl |= (1U << 13);
    if (old & (1U << 11)) ctl |= (1U << 12); /* egpio_present -> claim for APPS */
    if (is_out) {
        cam_wr32(tlmm, off + 4U, out_val ? 2U : 0U);
    }
    cam_wr32(tlmm, off + 0U, ctl);
}

static void cam_sm8650_power_and_probe(CAM_SM8650_BRINGUP *st) {
    for (size_t i = 0; i < sizeof(*st); i++) ((uint8_t *)st)[i] = 0;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;

    /* Step 1: RPMh MMCX + MXC + sensor/CSIPHY VRM rails + BCMs */
    cam_vote_rails(st);
    if ((st->rpmh_mask & 0x06U) != 0x06U) return;

    /* Step 2: GCC Camera clocks (preserve HW_CTL) */
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_GCC;
    volatile uint8_t *gcc = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_GCC, PAGE_READWRITE | PAGE_NOCACHE);
    if (!gcc) return;
    st->gcc_bcr = cam_rd32(gcc, SM8650_GCC_CAM_BCR);
    if (st->gcc_bcr & 1U) {
        cam_wr32(gcc, SM8650_GCC_CAM_BCR, st->gcc_bcr & ~1U);
        KeStallExecutionProcessor(10U);
        st->gcc_bcr = cam_rd32(gcc, SM8650_GCC_CAM_BCR);
    }
    st->gcc_ahb    = cam_enable_cbcr_hwcg(gcc, SM8650_GCC_CAM_AHB_CBCR);
    st->gcc_xo     = cam_enable_cbcr_hwcg(gcc, SM8650_GCC_CAM_XO_CBCR);
    (void)cam_enable_cbcr_hwcg(gcc, SM8650_GCC_CAM_NRT_AHB_CBCR);
    (void)cam_enable_cbcr_hwcg(gcc, SM8650_GCC_CAM_RT_AHB_CBCR);
    st->gcc_hf_axi = cam_enable_cbcr_hwcg(gcc, SM8650_GCC_CAM_HF_AXI_CBCR);
    (void)cam_enable_cbcr_hwcg(gcc, SM8650_GCC_CAM_SF_AXI_CBCR);
    MmUnmapIoSpace((PVOID)gcc, SM8650_CAM_SZ_GCC);
    if ((st->gcc_ahb & 1U) == 0U) return;

    /* Step 3: CAM_CC critical CBCRs + TITAN_TOP_GDSC + PLL0 + RCGs + CBCRs */
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CAMCC;
    volatile uint8_t *cc = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CAMCC, PAGE_READWRITE | PAGE_NOCACHE);
    if (!cc) return;

    /* Enable camcc-sm8650 critical CBCRs */
    cam_wr32(cc, CAMCC_GDSC_CLK_CBCR,    cam_rd32(cc, CAMCC_GDSC_CLK_CBCR)    | 1U);
    cam_wr32(cc, CAMCC_SLEEP_CLK_CBCR,   cam_rd32(cc, CAMCC_SLEEP_CLK_CBCR)   | 1U);
    cam_wr32(cc, CAMCC_DRV_XO_CLK_CBCR,  cam_rd32(cc, CAMCC_DRV_XO_CLK_CBCR)  | 1U);
    cam_wr32(cc, CAMCC_DRV_AHB_CLK_CBCR, cam_rd32(cc, CAMCC_DRV_AHB_CLK_CBCR) | 1U);

    /* CAM_CC_TITAN_TOP_GDSC (0x132BC, POLL_CFG_GDSCR | RETAIN_FF_ENABLE) */
    uint32_t gd = cam_rd32(cc, CAMCC_TITAN_TOP_GDSCR);
    uint32_t wait_mask = (0xFU << 20) | (0xFU << 16) | (0xFU << 12);
    gd = (gd & ~(0x6U | wait_mask)) | (2U << 20) | (2U << 16) | (0xFU << 12);
    cam_wr32(cc, CAMCC_TITAN_TOP_GDSCR, gd & ~1U);
    uint32_t gcfg = 0U;
    for (uint32_t i = 0; i < 2000U; i++) {
        gcfg = cam_rd32(cc, CAMCC_TITAN_TOP_GDSCR + 4U);
        if (gcfg & (1U << 16)) break;
        KeStallExecutionProcessor(1U);
    }
    KeStallExecutionProcessor(2U);
    cam_wr32(cc, CAMCC_TITAN_TOP_GDSCR, cam_rd32(cc, CAMCC_TITAN_TOP_GDSCR) | (1U << 11));
    st->titan_gdscr = cam_rd32(cc, CAMCC_TITAN_TOP_GDSCR);
    st->titan_cfg   = gcfg;
    if ((gcfg & (1U << 16)) == 0U && (st->titan_gdscr & 0x80000000U) == 0U) {
        MmUnmapIoSpace((PVOID)cc, SM8650_CAM_SZ_CAMCC);
        return;
    }

    /* Lock PLL0 (1200 MHz MAIN, 600 MHz EVEN, 400 MHz ODD) and PLL2 (960 MHz for 24 MHz MCLK3) */
    st->pll0_mode = cam_enable_pll0_lucid_ole(cc);
    uint32_t pll0_ok = ((st->pll0_mode & (1U << 31)) != 0U) ? 1U : 0U;
    st->cci_clk_37m5 = pll0_ok;
    st->pll2_mode = cam_enable_pll2_rivian_evo(cc);
    uint32_t pll2_ok = ((st->pll2_mode & (1U << 31)) != 0U) ? 1U : 0U;

    /* Unpark shared RCGs */
    cam_rcg2_set(cc, CAMCC_XO_RCGR, 0U, 1U, 0U, 0U);
    if (pll0_ok) {
        cam_rcg2_set(cc, CAMCC_SLOW_AHB_RCGR,       2U, 14U, 0U, 0U); /* 80 MHz */
        cam_rcg2_set(cc, CAMCC_FAST_AHB_RCGR,       2U,  3U, 0U, 0U); /* 300 MHz */
        cam_rcg2_set(cc, CAMCC_CAMNOC_AXI_RT_RCGR,  2U,  3U, 0U, 0U); /* 300 MHz */
        cam_rcg2_set(cc, CAMCC_CCI0_RCGR,           2U, 31U, 0U, 0U); /* 37.5 MHz */
        cam_rcg2_set(cc, CAMCC_CCI1_RCGR,           2U, 31U, 0U, 0U); /* 37.5 MHz */
        cam_rcg2_set(cc, CAMCC_CPHY_RX_RCGR,        1U,  5U, 0U, 0U); /* 400 MHz */
        cam_rcg2_set(cc, CAMCC_CSID_RCGR,           1U,  5U, 0U, 0U); /* 400 MHz */
        cam_rcg2_set(cc, CAMCC_IFE_LITE_RCGR,       1U,  5U, 0U, 0U); /* 400 MHz */
        cam_rcg2_set(cc, CAMCC_IFE_LITE_CSID_RCGR,  1U,  5U, 0U, 0U); /* 400 MHz */
        cam_rcg2_set(cc, CAMCC_CSI1PHYTIMER_RCGR,   1U,  5U, 0U, 0U); /* 400 MHz */
        cam_rcg2_set(cc, CAMCC_CSI3PHYTIMER_RCGR,   1U,  5U, 0U, 0U); /* 400 MHz */
        cam_rcg2_set(cc, CAMCC_CSI4PHYTIMER_RCGR,   1U,  5U, 0U, 0U); /* 400 MHz */
    } else {
        cam_rcg2_set(cc, CAMCC_SLOW_AHB_RCGR,       0U,  1U, 0U, 0U);
        cam_rcg2_set(cc, CAMCC_FAST_AHB_RCGR,       0U,  1U, 0U, 0U);
        cam_rcg2_set(cc, CAMCC_CAMNOC_AXI_RT_RCGR,  0U,  1U, 0U, 0U);
        cam_rcg2_set(cc, CAMCC_CCI0_RCGR,           0U,  1U, 0U, 0U);
        cam_rcg2_set(cc, CAMCC_CCI1_RCGR,           0U,  1U, 0U, 0U);
    }

    /* OV13B10 (MCLK4) & GC13A2 (MCLK1) at 19.2 MHz; GC02M1 (MCLK3) at 24 MHz (PLL2_OUT_EVEN/10 * 1/4) */
    cam_rcg2_set(cc, CAMCC_MCLK1_RCGR, 0U, 1U, 0U, 0U);
    if (pll2_ok) {
        cam_rcg2_set(cc, CAMCC_MCLK3_RCGR, 3U, 19U, 1U, 4U);
    } else {
        cam_rcg2_set(cc, CAMCC_MCLK3_RCGR, 0U, 1U, 0U, 0U);
    }
    cam_rcg2_set(cc, CAMCC_MCLK4_RCGR, 0U, 1U, 0U, 0U);

    (void)cam_enable_cbcr(cc, CAMCC_CORE_AHB_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CAMNOC_XO_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CAMNOC_DCD_XO_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_QDSS_DEBUG_XO_CBCR);
    st->cpas_ahb      = cam_enable_cbcr(cc, CAMCC_CPAS_AHB_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CPAS_FAST_AHB_CBCR);
    st->camnoc_axi    = cam_enable_cbcr(cc, CAMCC_CAMNOC_AXI_RT_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CAMNOC_AXI_NRT_CBCR);
    st->cci0_cbcr     = cam_enable_cbcr(cc, CAMCC_CCI0_CBCR);
    st->cci1_cbcr     = cam_enable_cbcr(cc, CAMCC_CCI1_CBCR);
    st->mclk1_cbcr    = cam_enable_cbcr(cc, CAMCC_MCLK1_CBCR);
    st->mclk3_cbcr    = cam_enable_cbcr(cc, CAMCC_MCLK3_CBCR);
    st->mclk4_cbcr    = cam_enable_cbcr(cc, CAMCC_MCLK4_CBCR);
    st->csid_cbcr     = cam_enable_cbcr(cc, CAMCC_CSID_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CSID_CSIPHY_RX_CBCR);
    st->ife_lite_cbcr = cam_enable_cbcr(cc, CAMCC_IFE_LITE_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CPAS_IFE_LITE_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_IFE_LITE_CSID_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_IFE_LITE_CPHY_RX_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_IFE_LITE_AHB_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CSI1PHYTIMER_CBCR);
    st->csiphy1_cbcr  = cam_enable_cbcr(cc, CAMCC_CSIPHY1_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CSI3PHYTIMER_CBCR);
    st->csiphy3_cbcr  = cam_enable_cbcr(cc, CAMCC_CSIPHY3_CBCR);
    (void)cam_enable_cbcr(cc, CAMCC_CSI4PHYTIMER_CBCR);
    st->csiphy4_cbcr  = cam_enable_cbcr(cc, CAMCC_CSIPHY4_CBCR);
    MmUnmapIoSpace((PVOID)cc, SM8650_CAM_SZ_CAMCC);

    /* Step 4: TLMM pinmux for MCLK1/3/4 (101/103/104), CCI0 (113..116), CCI1_0 (117/118), Resets (82/7/109) */
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_TLMM;
    volatile uint8_t *tlmm = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_TLMM, PAGE_READWRITE | PAGE_NOCACHE);
    if (tlmm) {
        cam_tlmm_cfg(tlmm, TB710_REAR_RST_GPIO,  0U, 2U, 0U, 1, 0, 0); /* OV13B10 RESET_N = LOW */
        cam_tlmm_cfg(tlmm, TB710_FRONT_RST_GPIO, 0U, 2U, 0U, 1, 0, 0); /* GC13A2  RESET_N = LOW */
        cam_tlmm_cfg(tlmm, TB710_MACRO_RST_GPIO, 0U, 2U, 0U, 1, 0, 0); /* GC02M1  RESET_N = LOW */
        cam_tlmm_cfg(tlmm, TB710_MCLK1_GPIO,     1U, 4U, 0U, 0, 0, 0); /* GPIO 101 = cam_mclk */
        cam_tlmm_cfg(tlmm, TB710_MCLK3_GPIO,     1U, 4U, 0U, 0, 0, 0); /* GPIO 103 = cam_mclk */
        cam_tlmm_cfg(tlmm, TB710_MCLK4_GPIO,     1U, 4U, 0U, 0, 0, 0); /* GPIO 104 = cam_aon_mclk4 */
        cam_tlmm_cfg(tlmm, 113U, 1U, 2U, 3U, 0, 0, 1); /* CCI0_0 SDA */
        cam_tlmm_cfg(tlmm, 114U, 1U, 2U, 3U, 0, 0, 1); /* CCI0_0 SCL */
        cam_tlmm_cfg(tlmm, 115U, 1U, 2U, 3U, 0, 0, 1); /* CCI0_1 SDA */
        cam_tlmm_cfg(tlmm, 116U, 1U, 2U, 3U, 0, 0, 1); /* CCI0_1 SCL */
        cam_tlmm_cfg(tlmm, 117U, 1U, 2U, 3U, 0, 0, 1); /* CCI1_0 SDA */
        cam_tlmm_cfg(tlmm, 118U, 1U, 2U, 3U, 0, 0, 1); /* CCI1_0 SCL */
        cam_sleep_ms(5);
        cam_tlmm_cfg(tlmm, TB710_REAR_RST_GPIO,  0U, 2U, 0U, 1, 1, 0); /* OV13B10 RESET_N = HIGH */
        cam_tlmm_cfg(tlmm, TB710_FRONT_RST_GPIO, 0U, 2U, 0U, 1, 1, 0); /* GC13A2  RESET_N = HIGH */
        cam_tlmm_cfg(tlmm, TB710_MACRO_RST_GPIO, 0U, 2U, 0U, 1, 1, 0); /* GC02M1  RESET_N = HIGH */
        MmUnmapIoSpace((PVOID)tlmm, SM8650_CAM_SZ_TLMM);
        cam_sleep_ms(12);
    }

    /* Step 5: Probe sensors on CCI0 (OV13B10, GC13A2) and CCI1 (GC02M1) */
    int cci_bus_on = (((st->camnoc_axi & 0x80000001U) == 1U) && ((st->cpas_ahb & 0x80000001U) == 1U));
    if (cci_bus_on && (st->cci0_cbcr & 0x80000001U) == 1U) {
        pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CCI0;
        volatile uint8_t *cci0 = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CCI, PAGE_READWRITE | PAGE_NOCACHE);
        if (cci0) {
            st->cci0_ver = cam_rd32(cci0, CCI2_HW_VERSION);
            st->cci0_rst_ok = (uint32_t)cam_cci2_reset_init(cci0, st->cci_clk_37m5);

            /* Rear OV13B10: CCI0 M1 @ 0x36, reg 0x300A (3 bytes) = 0x560D42 */
            uint8_t idr[3] = {0, 0, 0};
            st->rear_err = cam_cci2_read_reg16(cci0, 1U, TB710_REAR_ADDR7, 0x300AU, idr, 3U);
            if (st->rear_err == 0U) {
                st->rear_id = ((uint32_t)idr[0] << 16) | ((uint32_t)idr[1] << 8) | (uint32_t)idr[2];
            }

            /* Front GC13A2: CCI0 M0 @ 0x39, reg 0x03F0 (2 bytes) = 0x13A2 */
            uint8_t idf[2] = {0, 0};
            st->front_err = cam_cci2_read_reg16(cci0, 0U, TB710_FRONT_ADDR7, 0x03F0U, idf, 2U);
            if (st->front_err == 0U) {
                st->front_id = ((uint32_t)idf[0] << 8) | (uint32_t)idf[1];
            }
            MmUnmapIoSpace((PVOID)cci0, SM8650_CAM_SZ_CCI);
        }
    }
    if (cci_bus_on && (st->cci1_cbcr & 0x80000001U) == 1U) {
        pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CCI1;
        volatile uint8_t *cci1 = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CCI, PAGE_READWRITE | PAGE_NOCACHE);
        if (cci1) {
            st->cci1_ver = cam_rd32(cci1, CCI2_HW_VERSION);
            st->cci1_rst_ok = (uint32_t)cam_cci2_reset_init(cci1, st->cci_clk_37m5);

            /* Rear Macro GC02M1: CCI1 M0 @ 0x37, page 0 reg 0xF0 (2 bytes) = 0x02E0 */
            uint8_t pg0[2] = { 0xFEU, 0x00U };
            uint8_t idm[2] = {0, 0};
            st->macro_err = cam_cci2_write(cci1, 0U, TB710_MACRO_ADDR7, pg0, 2U);
            if (st->macro_err == 0U) {
                st->macro_err = cam_cci2_read_reg8(cci1, 0U, TB710_MACRO_ADDR7, 0xF0U, idm, 2U);
                if (st->macro_err == 0U) {
                    st->macro_id = ((uint32_t)idm[0] << 8) | (uint32_t)idm[1];
                }
            }
            MmUnmapIoSpace((PVOID)cci1, SM8650_CAM_SZ_CCI);
        }
    }
}

static void cam_sm8650_power_down(void) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_TLMM;
    volatile uint8_t *tlmm = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_TLMM, PAGE_READWRITE | PAGE_NOCACHE);
    if (tlmm) {
        cam_tlmm_cfg(tlmm, TB710_REAR_RST_GPIO,  0U, 2U, 0U, 1, 0, 0);
        cam_tlmm_cfg(tlmm, TB710_FRONT_RST_GPIO, 0U, 2U, 0U, 1, 0, 0);
        cam_tlmm_cfg(tlmm, TB710_MACRO_RST_GPIO, 0U, 2U, 0U, 1, 0, 0);
        MmUnmapIoSpace((PVOID)tlmm, SM8650_CAM_SZ_TLMM);
    }
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CAMCC;
    volatile uint8_t *cc = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CAMCC, PAGE_READWRITE | PAGE_NOCACHE);
    if (cc) {
        cam_disable_cbcr(cc, CAMCC_MCLK1_CBCR);
        cam_disable_cbcr(cc, CAMCC_MCLK3_CBCR);
        cam_disable_cbcr(cc, CAMCC_MCLK4_CBCR);
        MmUnmapIoSpace((PVOID)cc, SM8650_CAM_SZ_CAMCC);
    }
}

static void cam_sm8650_wake_sensors(void) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_CAMCC;
    volatile uint8_t *cc = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_CAMCC, PAGE_READWRITE | PAGE_NOCACHE);
    if (cc) {
        (void)cam_enable_cbcr(cc, CAMCC_MCLK1_CBCR);
        (void)cam_enable_cbcr(cc, CAMCC_MCLK3_CBCR);
        (void)cam_enable_cbcr(cc, CAMCC_MCLK4_CBCR);
        MmUnmapIoSpace((PVOID)cc, SM8650_CAM_SZ_CAMCC);
    }
    pa.QuadPart = (LONGLONG)SM8650_CAM_PA_TLMM;
    volatile uint8_t *tlmm = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8650_CAM_SZ_TLMM, PAGE_READWRITE | PAGE_NOCACHE);
    if (tlmm) {
        cam_tlmm_cfg(tlmm, TB710_REAR_RST_GPIO,  0U, 2U, 0U, 1, 1, 0);
        cam_tlmm_cfg(tlmm, TB710_FRONT_RST_GPIO, 0U, 2U, 0U, 1, 1, 0);
        cam_tlmm_cfg(tlmm, TB710_MACRO_RST_GPIO, 0U, 2U, 0U, 1, 1, 0);
        MmUnmapIoSpace((PVOID)tlmm, SM8650_CAM_SZ_TLMM);
    }
    cam_sleep_ms(12U);
}

#endif /* CAMSS_HW_SM8650_H */
