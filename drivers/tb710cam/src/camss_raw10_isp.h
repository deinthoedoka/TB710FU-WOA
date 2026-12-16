/*
 * camss_raw10_isp.h - Software ISP for TB710FU MIPI RAW10 (SGRBG10/SRGGB10) -> NV12
 * Features:
 *   - Black level subtraction (64/1024 = 16/256)
 *   - Gray-world Auto White Balance (AWB) with EMA smoothing
 *   - Vendor Chromatix 3x3 Color Correction Matrix (Q8 fixed-point, D50 calibrated)
 *     from com.qti.tuned.topaz_{qtech_ov13b10_main,lce_gc13a2_front,kc_gc02m1_macro}.bin
 *   - sRGB 2.2 Gamma LUT + BT.601 NV12 conversion
 *   - Frame mean luma readout (AE/AGC) + center ROI contrast sharpness score (AF)
 */
#ifndef CAMSS_RAW10_ISP_H
#define CAMSS_RAW10_ISP_H

#include <stdint.h>

typedef struct _CAM_ISP_STATE {
    uint32_t cam_idx;          /* 0 = Rear OV13B10, 1 = Front GC13A2 */
    uint32_t bayer_rggb;       /* 0 = SGRBG10 (OV13B10/GC13A2), 1 = SRGGB10 */
    uint32_t awb_r;            /* Q8 gain, default 360 */
    uint32_t awb_g;            /* Q8 gain, fixed 256 (1.0x) */
    uint32_t awb_b;            /* Q8 gain, default 420 */
    uint32_t dig_gain;         /* Q8 digital low-light gain (256..512) */
    uint32_t last_luma;        /* 0..255 linear mean luma for AE */
    uint32_t last_p90_luma;    /* 0..255 90th-percentile linear luma for highlight guard */
    uint32_t last_roi_luma;    /* 0..255 center ROI mean luma for AF normalization */
    uint32_t last_focus_score; /* Brightness-normalized center ROI sharpness metric for AF */
    uint32_t af_roi_custom;    /* 0 = default center 30%..70%, 1 = custom tap ROI (permille 0..1000) */
    uint32_t af_roi_x0;
    uint32_t af_roi_y0;
    uint32_t af_roi_x1;
    uint32_t af_roi_y1;
    int32_t  ccm[9];           /* Q8 3x3 matrix */
    uint8_t  row_buf[2][1056 * 3]; /* Cached unpacked RGB Bayer quad rows for fast bilinear scaling */
} CAM_ISP_STATE;

static const uint8_t g_CamGammaLut[256] = {
      0,  13,  22,  28,  34,  38,  42,  46,  50,  53,  56,  59,  61,  64,  66,  69,
     71,  73,  75,  77,  79,  81,  83,  85,  86,  88,  90,  92,  93,  95,  96,  98,
     99, 101, 102, 104, 105, 106, 108, 109, 110, 112, 113, 114, 115, 117, 118, 119,
    120, 121, 122, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135, 136,
    137, 138, 139, 140, 141, 142, 143, 144, 145, 146, 147, 148, 148, 149, 150, 151,
    152, 153, 154, 155, 155, 156, 157, 158, 159, 159, 160, 161, 162, 163, 163, 164,
    165, 166, 167, 167, 168, 169, 170, 170, 171, 172, 173, 173, 174, 175, 175, 176,
    177, 178, 178, 179, 180, 180, 181, 182, 182, 183, 184, 185, 185, 186, 187, 187,
    188, 189, 189, 190, 190, 191, 192, 192, 193, 194, 194, 195, 196, 196, 197, 197,
    198, 199, 199, 200, 200, 201, 202, 202, 203, 203, 204, 205, 205, 206, 206, 207,
    208, 208, 209, 209, 210, 210, 211, 212, 212, 213, 213, 214, 214, 215, 215, 216,
    216, 217, 218, 218, 219, 219, 220, 220, 221, 221, 222, 222, 223, 223, 224, 224,
    225, 226, 226, 227, 227, 228, 228, 229, 229, 230, 230, 231, 231, 232, 232, 233,
    233, 234, 234, 235, 235, 236, 236, 237, 237, 238, 238, 238, 239, 239, 240, 240,
    241, 241, 242, 242, 243, 243, 244, 244, 245, 245, 246, 246, 246, 247, 247, 248,
    248, 249, 249, 250, 250, 251, 251, 251, 252, 252, 253, 253, 254, 254, 255, 255
};

/* Soft highlight shoulder roll-off above ~75% linear so bright skin/lights do not hard-clip */
static __inline uint8_t cam_gamma_knee(int32_t v) {
    if (v <= 0) return 0U;
    if (v <= 192) return g_CamGammaLut[v];
    int32_t d = v - 192;
    int32_t comp = 192 + (d * 63) / (d + 80);
    if (comp > 255) comp = 255;
    return g_CamGammaLut[comp];
}

static __inline void cam_isp_init(CAM_ISP_STATE *isp, uint32_t cam_idx) {
    isp->cam_idx          = cam_idx;
    isp->bayer_rggb       = (cam_idx == 2U) ? 1U : 0U;
    isp->awb_r            = 360U;
    isp->awb_g            = 256U;
    isp->awb_b            = 420U;
    isp->dig_gain         = 256U;
    isp->last_luma        = 0U;
    isp->last_p90_luma    = 0U;
    isp->last_roi_luma    = 0U;
    isp->last_focus_score = 0U;
    isp->af_roi_custom    = 0U;
    isp->af_roi_x0        = 300U;
    isp->af_roi_y0        = 300U;
    isp->af_roi_x1        = 700U;
    isp->af_roi_y1        = 700U;
    if (cam_idx == 0U) {
        /* OV13B10 D50 CCM (80% vendor CCM + 20% identity to curb chroma noise, Q8) */
        static const int32_t kOvCcm[9] = {
             422, -184,   18,
             -43,  341,  -42,
             -19, -143,  418
        };
        for (int i = 0; i < 9; i++) isp->ccm[i] = kOvCcm[i];
    } else if (cam_idx == 2U) {
        /* GC02M1 D50 CCM (80% vendor CCM + 20% identity, Q8) */
        static const int32_t kMacroCcm[9] = {
             441, -191,    6,
             -57,  323,  -10,
             -31, -178,  465
        };
        for (int i = 0; i < 9; i++) isp->ccm[i] = kMacroCcm[i];
    } else {
        /* GC13A2 4000K-5000K CCM (80% vendor CCM + 20% identity, Q8) */
        static const int32_t kGcCcm[9] = {
             364,  -93,  -15,
             -45,  301,    0,
               9, -142,  389
        };
        for (int i = 0; i < 9; i++) isp->ccm[i] = kGcCcm[i];
    }
}

static __inline uint8_t cam_raw10_px8(const uint8_t *row, uint32_t x) {
    return row[(x >> 2) * 5U + (x & 3U)];
}

static __inline uint8_t cam_clamp_u8(int32_t v) {
    return (v < 0) ? 0U : ((v > 255) ? 255U : (uint8_t)v);
}

static __inline void cam_raw10_quad(const uint8_t *r0, const uint8_t *r1, uint32_t sx,
                                    uint32_t bayer_rggb, int32_t blk,
                                    int32_t *out_r, int32_t *out_g, int32_t *out_b) {
    int32_t p00 = (int32_t)cam_raw10_px8(r0, sx)      - blk;
    int32_t p01 = (int32_t)cam_raw10_px8(r0, sx + 1U) - blk;
    int32_t p10 = (int32_t)cam_raw10_px8(r1, sx)      - blk;
    int32_t p11 = (int32_t)cam_raw10_px8(r1, sx + 1U) - blk;
    p00 = (p00 <= 0) ? 0 : (((p00 * 273) >> 8) > 255 ? 255 : ((p00 * 273) >> 8));
    p01 = (p01 <= 0) ? 0 : (((p01 * 273) >> 8) > 255 ? 255 : ((p01 * 273) >> 8));
    p10 = (p10 <= 0) ? 0 : (((p10 * 273) >> 8) > 255 ? 255 : ((p10 * 273) >> 8));
    p11 = (p11 <= 0) ? 0 : (((p11 * 273) >> 8) > 255 ? 255 : ((p11 * 273) >> 8));
    if (bayer_rggb) {
        /* SRGGB10: r0=[R, G], r1=[G, B] */
        *out_r = p00;
        *out_g = (p01 + p10) >> 1;
        *out_b = p11;
    } else {
        /* SGRBG10: r0=[G, R], r1=[B, G] */
        *out_r = p01;
        *out_g = (p00 + p11) >> 1;
        *out_b = p10;
    }
}

static void cam_unpack_bayer_row(const uint8_t *r0, const uint8_t *r1, uint32_t qw,
                                 uint32_t rggb, int32_t blk, uint8_t *dst_rgb) {
    for (uint32_t qx = 0U; qx < qw; qx++) {
        int32_t r, g, b;
        cam_raw10_quad(r0, r1, qx << 1, rggb, blk, &r, &g, &b);
        uint32_t off = qx * 3U;
        dst_rgb[off + 0U] = (uint8_t)r;
        dst_rgb[off + 1U] = (uint8_t)g;
        dst_rgb[off + 2U] = (uint8_t)b;
    }
}

/* Center-crop to match dst aspect ratio and scale to dst_w x dst_h NV12 */
static void cam_raw10_isp_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                  uint32_t raw_stride, CAM_ISP_STATE *isp,
                                  uint8_t *nv12, uint32_t dst_w, uint32_t dst_h) {
    if (!raw || !nv12 || !isp || raw_w < 64U || raw_h < 64U || dst_w < 64U || dst_h < 64U) return;
    const int32_t blk = 16; /* 64 in 10-bit = 16 in 8-bit MSBs */
    const uint32_t rggb = isp->bayer_rggb;

    /* Center crop keeping even Bayer alignment */
    uint32_t crop_h = (raw_w * dst_h / dst_w) & ~1U;
    if (crop_h > raw_h) crop_h = raw_h & ~1U;
    uint32_t y_off = ((raw_h - crop_h) >> 1) & ~1U;

    /* Pass 1: Fast 32x32 grid stats for Gray-World AWB + center-weighted AE luma + p90 highlight guard */
    uint64_t luma_sum = 0ULL;
    uint64_t weight_sum = 0ULL;
    uint64_t awb_g_sum = 1ULL;
    uint64_t sum_r = 1ULL, sum_g = 1ULL, sum_b = 1ULL;
    uint32_t samples = 0U, awb_samples = 0U;
    uint16_t hist[32] = { 0 };
    uint32_t step_x = ((raw_w / 32U) & ~1U);
    uint32_t step_y = ((crop_h / 32U) & ~1U);
    if (step_x < 2U) step_x = 2U;
    if (step_y < 2U) step_y = 2U;
    uint32_t cw_x0 = raw_w >> 2;
    uint32_t cw_x1 = (raw_w * 3U) >> 2;
    uint32_t cw_y0 = y_off + (crop_h / 5U);
    uint32_t cw_y1 = y_off + ((crop_h * 4U) / 5U);
    BOOLEAN center_weight = (isp->cam_idx == 1U) ? TRUE : FALSE;

    for (uint32_t sy = y_off; sy + 3U < y_off + crop_h; sy += step_y) {
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r1 = r0 + raw_stride;
        for (uint32_t sx = 0U; sx + 3U < raw_w; sx += step_x) {
            int32_t r, g, b;
            cam_raw10_quad(r0, r1, sx, rggb, blk, &r, &g, &b);
            uint32_t w = (center_weight && sx >= cw_x0 && sx <= cw_x1 && sy >= cw_y0 && sy <= cw_y1) ? 3U : 1U;
            luma_sum += (uint64_t)g * (uint64_t)w;
            weight_sum += (uint64_t)w;
            hist[((uint32_t)g >> 3) & 31U]++;
            samples++;
            if (g >= 12 && g <= 220) {
                sum_g += (uint64_t)g;
                sum_r += (uint64_t)r;
                sum_b += (uint64_t)b;
                awb_g_sum += (uint64_t)g;
                awb_samples++;
            }
        }
    }

    /* Pass 1b: Dense AF-ROI (default center 30%..70%, or custom tap ROI, step=4) brightness-normalized contrast */
    uint64_t focus_sum = 0ULL;
    uint64_t roi_luma_sum = 0ULL;
    uint32_t focus_cnt = 0U;
    uint32_t pm_x0 = isp->af_roi_custom ? isp->af_roi_x0 : 300U;
    uint32_t pm_x1 = isp->af_roi_custom ? isp->af_roi_x1 : 700U;
    uint32_t pm_y0 = isp->af_roi_custom ? isp->af_roi_y0 : 300U;
    uint32_t pm_y1 = isp->af_roi_custom ? isp->af_roi_y1 : 700U;
    if (pm_x0 > 950U) pm_x0 = 950U;
    if (pm_y0 > 950U) pm_y0 = 950U;
    if (pm_x1 <= pm_x0 + 20U) pm_x1 = pm_x0 + 20U;
    if (pm_y1 <= pm_y0 + 20U) pm_y1 = pm_y0 + 20U;
    if (pm_x1 > 1000U) pm_x1 = 1000U;
    if (pm_y1 > 1000U) pm_y1 = 1000U;
    uint32_t roi_x0 = ((raw_w * pm_x0) / 1000U) & ~1U;
    uint32_t roi_x1 = ((raw_w * pm_x1) / 1000U) & ~1U;
    uint32_t roi_y0 = (y_off + (crop_h * pm_y0) / 1000U) & ~1U;
    uint32_t roi_y1 = (y_off + (crop_h * pm_y1) / 1000U) & ~1U;
    uint32_t gx_off = rggb ? 1U : 0U;

    if (roi_x1 + 5U >= raw_w) roi_x1 = (raw_w > 6U) ? (raw_w - 6U) : 0U;
    if (roi_y1 + 5U >= y_off + crop_h) roi_y1 = (y_off + crop_h > 6U) ? (y_off + crop_h - 6U) : y_off;
    if (roi_x0 >= roi_x1) roi_x0 = (roi_x1 >= 8U) ? (roi_x1 - 8U) : 0U;
    if (roi_y0 >= roi_y1) roi_y0 = (roi_y1 >= y_off + 8U) ? (roi_y1 - 8U) : y_off;

    for (uint32_t sy = roi_y0; sy <= roi_y1; sy += 4U) {
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r2 = r0 + (size_t)2U * raw_stride;
        const uint8_t *r4 = r2 + (size_t)2U * raw_stride;
        for (uint32_t sx = roi_x0; sx <= roi_x1; sx += 4U) {
            int32_t gc = (int32_t)cam_raw10_px8(r0, sx + gx_off);
            int32_t g1 = (int32_t)cam_raw10_px8(r0, sx + 2U + gx_off);
            int32_t g2 = (int32_t)cam_raw10_px8(r0, sx + 4U + gx_off);
            int32_t gd1 = (int32_t)cam_raw10_px8(r2, sx + gx_off);
            int32_t gd2 = (int32_t)cam_raw10_px8(r4, sx + gx_off);
            int32_t dx = g1 - gc; if (dx < 0) dx = -dx;
            int32_t dx2 = g2 - gc; if (dx2 < 0) dx2 = -dx2;
            int32_t dy = gd1 - gc; if (dy < 0) dy = -dy;
            int32_t dy2 = gd2 - gc; if (dy2 < 0) dy2 = -dy2;
            if (dx < 3) dx = 0;
            if (dx2 < 3) dx2 = 0;
            if (dy < 3) dy = 0;
            if (dy2 < 3) dy2 = 0;
            int32_t gx = dx + dx2;
            int32_t gy = dy + dy2;
            int32_t g_blk = gc - blk;
            if (g_blk < 0) g_blk = 0;
            roi_luma_sum += (uint64_t)g_blk;
            focus_sum += (uint64_t)(gx * gx + gy * gy);
            focus_cnt++;
        }
    }

    if (focus_cnt > 0U) {
        uint32_t roi_luma = (uint32_t)(roi_luma_sum / focus_cnt);
        uint64_t mean_grad = focus_sum / focus_cnt;
        uint64_t norm_denom = (uint64_t)(roi_luma + 8U) * (uint64_t)(roi_luma + 8U);
        isp->last_roi_luma = roi_luma;
        isp->last_focus_score = (uint32_t)((mean_grad * 4096ULL) / norm_denom);
    }

    if (samples > 0U && weight_sum > 0ULL) {
        isp->last_luma = (uint32_t)(luma_sum / weight_sum);
        uint32_t top_target = (samples + 9U) / 10U;
        uint32_t cum = 0U;
        uint32_t p90 = 0U;
        for (int32_t bin = 31; bin >= 0; bin--) {
            cum += hist[bin];
            if (cum >= top_target) {
                p90 = (uint32_t)bin * 8U + 4U;
                break;
            }
        }
        isp->last_p90_luma = p90;
        if (awb_samples >= 8U && sum_r > 0ULL && sum_b > 0ULL) {
            uint32_t tgt_r = (uint32_t)((sum_g * 256ULL) / sum_r);
            uint32_t tgt_b = (uint32_t)((sum_g * 256ULL) / sum_b);
            if (tgt_r < 240U) tgt_r = 240U;
            if (tgt_r > 560U) tgt_r = 560U;
            if (tgt_b < 260U) tgt_b = 260U;
            if (tgt_b > 660U) tgt_b = 660U;
            /* Smooth AWB EMA (7/8 old + 1/8 new) */
            isp->awb_r = (isp->awb_r * 7U + tgt_r) >> 3;
            isp->awb_b = (isp->awb_b * 7U + tgt_b) >> 3;
        }
    }

    /* Pass 2: Row-cached 4-Quad Bilinear Bayer Demosaic + AWB + DigGain + CCM + sRGB + 2x1 Chroma Avg NV12 */
    const uint32_t dg = (isp->dig_gain >= 256U && isp->dig_gain <= 512U) ? isp->dig_gain : 256U;
    const uint32_t gr = (isp->awb_r * dg) >> 8;
    const uint32_t gg = dg;
    const uint32_t gb = (isp->awb_b * dg) >> 8;
    const int32_t c00 = isp->ccm[0], c01 = isp->ccm[1], c02 = isp->ccm[2];
    const int32_t c10 = isp->ccm[3], c11 = isp->ccm[4], c12 = isp->ccm[5];
    const int32_t c20 = isp->ccm[6], c21 = isp->ccm[7], c22 = isp->ccm[8];

    uint32_t qw = (raw_w >> 1) - 1U;
    uint32_t qh = (crop_h >> 1) - 1U;
    if (qw > 1055U) qw = 1055U;
    if (qw < 2U) qw = 2U;
    if (qh < 2U) qh = 2U;
    uint32_t step_qx = ((qw - 1U) << 16) / dst_w;
    uint32_t step_qy = ((qh - 1U) << 16) / dst_h;

    uint8_t *y_plane  = nv12;
    uint8_t *uv_plane = nv12 + (size_t)dst_w * dst_h;
    uint32_t cur_qy0 = 0xFFFFFFFFU;
    uint32_t cur_qy1 = 0xFFFFFFFFU;
    uint32_t top_slot = 0U;

    for (uint32_t dy = 0U; dy < dst_h; dy++) {
        uint32_t qy_fp = dy * step_qy;
        uint32_t qy0   = qy_fp >> 16;
        uint32_t wy    = (qy_fp >> 8) & 0xFFU;
        if (qy0 + 1U >= qh) { qy0 = qh - 2U; wy = 256U; }
        uint32_t wy0   = 256U - wy;

        if (qy0 != cur_qy0) {
            if (qy0 == cur_qy1) {
                top_slot ^= 1U;
                uint32_t sy1 = y_off + ((qy0 + 1U) << 1);
                const uint8_t *r10 = raw + (size_t)sy1 * raw_stride;
                cam_unpack_bayer_row(r10, r10 + raw_stride, qw, rggb, blk, isp->row_buf[top_slot ^ 1U]);
            } else {
                uint32_t sy0 = y_off + (qy0 << 1);
                const uint8_t *r00 = raw + (size_t)sy0 * raw_stride;
                const uint8_t *r10 = r00 + (size_t)2U * raw_stride;
                cam_unpack_bayer_row(r00, r00 + raw_stride, qw, rggb, blk, isp->row_buf[top_slot]);
                cam_unpack_bayer_row(r10, r10 + raw_stride, qw, rggb, blk, isp->row_buf[top_slot ^ 1U]);
            }
            cur_qy0 = qy0;
            cur_qy1 = qy0 + 1U;
        }

        const uint8_t *row_a = isp->row_buf[top_slot];
        const uint8_t *row_b = isp->row_buf[top_slot ^ 1U];
        uint8_t *y_row  = y_plane + (size_t)dy * dst_w;
        uint8_t *uv_row = ((dy & 1U) == 0U) ? (uv_plane + (size_t)(dy >> 1) * dst_w) : NULL;
        uint32_t prev_r8 = 0U, prev_g8 = 0U, prev_b8 = 0U;

        for (uint32_t dx = 0U; dx < dst_w; dx++) {
            uint32_t qx_fp = dx * step_qx;
            uint32_t qx0   = qx_fp >> 16;
            uint32_t wx    = (qx_fp >> 8) & 0xFFU;
            if (qx0 + 1U >= qw) { qx0 = qw - 2U; wx = 256U; }
            uint32_t wx0   = 256U - wx;
            uint32_t o0    = qx0 * 3U;
            uint32_t o1    = o0 + 3U;

            int32_t w00 = (int32_t)(wx0 * wy0);
            int32_t w10 = (int32_t)(wx  * wy0);
            int32_t w01 = (int32_t)(wx0 * wy);
            int32_t w11 = (int32_t)(wx  * wy);

            int32_t r     = ((int32_t)row_a[o0 + 0U] * w00 + (int32_t)row_a[o1 + 0U] * w10 +
                             (int32_t)row_b[o0 + 0U] * w01 + (int32_t)row_b[o1 + 0U] * w11 + 32768) >> 16;
            int32_t g_lin = ((int32_t)row_a[o0 + 1U] * w00 + (int32_t)row_a[o1 + 1U] * w10 +
                             (int32_t)row_b[o0 + 1U] * w01 + (int32_t)row_b[o1 + 1U] * w11 + 32768) >> 16;
            int32_t b     = ((int32_t)row_a[o0 + 2U] * w00 + (int32_t)row_a[o1 + 2U] * w10 +
                             (int32_t)row_b[o0 + 2U] * w01 + (int32_t)row_b[o1 + 2U] * w11 + 32768) >> 16;

            /* AWB + Digital Low-Light Gain */
            int32_t rw = (int32_t)(((uint32_t)r * gr) >> 8);
            int32_t gw = (int32_t)(((uint32_t)g_lin * gg) >> 8);
            int32_t bw = (int32_t)(((uint32_t)b * gb) >> 8);

            /* 3x3 Vendor CCM (Q8) */
            int32_t rc = (c00 * rw + c01 * gw + c02 * bw + 128) >> 8;
            int32_t gc = (c10 * rw + c11 * gw + c12 * bw + 128) >> 8;
            int32_t bc = (c20 * rw + c21 * gw + c22 * bw + 128) >> 8;

            /* sRGB Gamma LUT with soft highlight knee */
            uint8_t r8 = cam_gamma_knee(rc);
            uint8_t g8 = cam_gamma_knee(gc);
            uint8_t b8 = cam_gamma_knee(bc);

            /* BT.601 NV12 */
            int32_t yv = ((66 * r8 + 129 * g8 + 25 * b8 + 128) >> 8) + 16;
            y_row[dx] = cam_clamp_u8(yv);

            if (uv_row) {
                if ((dx & 1U) == 0U) {
                    prev_r8 = r8; prev_g8 = g8; prev_b8 = b8;
                } else {
                    int32_t ra = (int32_t)((prev_r8 + r8) >> 1);
                    int32_t ga = (int32_t)((prev_g8 + g8) >> 1);
                    int32_t ba = (int32_t)((prev_b8 + b8) >> 1);
                    int32_t uv = ((-38 * ra - 74 * ga + 112 * ba + 128) >> 8) + 128;
                    int32_t vv = ((112 * ra - 94 * ga - 18 * ba + 128) >> 8) + 128;
                    uv_row[dx - 1U] = cam_clamp_u8(uv);
                    uv_row[dx]      = cam_clamp_u8(vv);
                }
            }
        }
    }
}

#endif /* CAMSS_RAW10_ISP_H */
