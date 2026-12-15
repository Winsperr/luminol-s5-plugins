/* Lumix DC-S5 Luminol Custom Watermark (wm.s5p) — Asset Format & Fixed-Point Blend Math
 *
 * Header-only, freestanding, zero-libc, host-testable (-DWM_HOST_TEST not required).
 *
 * .WM asset layout (little-endian, strict 8.3 filename e.g. A:\WM\01.WM):
 *   +0x00  u32  magic      "S5WM" (0x4D573553)
 *   +0x04  u16  version    1
 *   +0x06  u16  flags      0
 *   +0x08  u16  width      8 .. WM_MAX_W (512)
 *   +0x0A  u16  height     8 .. WM_MAX_H (256)
 *   +0x0C  u32  reserved   0
 *   +0x10  u8   alpha[w*h]          straight (non-premultiplied) 8-bit alpha, row-major
 *   +.....  u16  rgb565[w*h]        little-endian RGB565, row-major
 *
 * Runtime keeps the asset verbatim in the plugin heap (3 bytes/pixel, max 393,216 B)
 * and samples it with Q16 bilinear interpolation directly into the photo Y/C planes.
 */
#ifndef WM_FORMAT_H
#define WM_FORMAT_H

#include <stdint.h>

#define WM_MAGIC        0x4D573553u  /* "S5WM" little-endian */
#define WM_VERSION      1u
#define WM_HDR_SIZE     16u
#define WM_MAX_W        512u
#define WM_MAX_H        512u
#define WM_MAX_PIXELS   131072u      /* 512x256 equivalent => 393,216 B (3 B/px) in the heap */
#define WM_MIN_W        8u
#define WM_MIN_H        8u

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint16_t w;
    uint16_t h;
    uint32_t reserved;
} WmHeader; /* exactly 16 B, no padding */

static inline uint32_t wm_alpha_size(uint32_t w, uint32_t h) { return w * h; }
static inline uint32_t wm_rgb_size(uint32_t w, uint32_t h)   { return w * h * 2u; }
static inline uint32_t wm_asset_size(uint32_t w, uint32_t h) { return wm_alpha_size(w, h) + wm_rgb_size(w, h); }

static inline int wm_dims_valid(uint32_t w, uint32_t h) {
    if (w < WM_MIN_W || w > WM_MAX_W || h < WM_MIN_H || h > WM_MAX_H) return 0;
    return ((w * h) <= WM_MAX_PIXELS) ? 1 : 0;   /* portrait 256x512 and 303x432 fit too */
}

/* ---- RGB565 (LE) -> 8-bit RGB (bit-replicated, full 0..255 range) ---- */
static inline void wm_unpack565(uint16_t p, uint32_t *r, uint32_t *g, uint32_t *b) {
    uint32_t r5 = (uint32_t)((p >> 11) & 0x1Fu);
    uint32_t g6 = (uint32_t)((p >> 5)  & 0x3Fu);
    uint32_t b5 = (uint32_t)(p & 0x1Fu);
    *r = (r5 << 3) | (r5 >> 2);
    *g = (g6 << 2) | (g6 >> 4);
    *b = (b5 << 3) | (b5 >> 2);
}

/* ---- RGB(0..255) -> Y(0..255) / Cb,Cr (signed, 0 = neutral) ----
 * Matches tools/bake_s5l.py: Y = 0.299R + 0.587G + 0.114B (full range),
 * Cb = -0.168736R - 0.331264G + 0.5B, Cr = 0.5R - 0.418688G - 0.081312B.
 * Q8 fixed-point: 77/150/29, -43/-85/128, 128/-107/-21.
 */
static inline uint32_t wm_rgb_to_y(uint32_t r, uint32_t g, uint32_t b) {
    uint32_t y = (77u * r + 150u * g + 29u * b) >> 8;
    return (y > 255u) ? 255u : y;
}

static inline int32_t wm_rgb_to_cb(uint32_t r, uint32_t g, uint32_t b) {
    int32_t v = (-43 * (int32_t)r - 85 * (int32_t)g + 128 * (int32_t)b) >> 8;
    return (v > 127) ? 127 : ((v < -128) ? -128 : v);
}

static inline int32_t wm_rgb_to_cr(uint32_t r, uint32_t g, uint32_t b) {
    int32_t v = (128 * (int32_t)r - 107 * (int32_t)g - 21 * (int32_t)b) >> 8;
    return (v > 127) ? 127 : ((v < -128) ? -128 : v);
}

/* ---- Q16 bilinear sampler ----
 * fx_q16 / fy_q16 are source-space coordinates in Q16 (integer part = pixel index).
 * Returns interpolated alpha (0..255); *out_r/g/b receive interpolated RGB (0..255).
 * Edge taps clamp to the last valid pixel (no border bleeding).
 */
static inline uint32_t wm_sample(const uint8_t *a8, const uint8_t *rgb565,
                                 uint32_t sw, uint32_t sh,
                                 uint32_t fx_q16, uint32_t fy_q16,
                                 uint32_t *out_r, uint32_t *out_g, uint32_t *out_b) {
    uint32_t x0 = fx_q16 >> 16;
    uint32_t wx = (fx_q16 >> 8) & 0xFFu;
    uint32_t y0 = fy_q16 >> 16;
    uint32_t wy = (fy_q16 >> 8) & 0xFFu;

    if (x0 >= sw) { x0 = sw - 1u; wx = 0u; }
    if (y0 >= sh) { y0 = sh - 1u; wy = 0u; }
    uint32_t x1 = (x0 + 1u < sw) ? (x0 + 1u) : x0;
    uint32_t y1 = (y0 + 1u < sh) ? (y0 + 1u) : y0;

    uint32_t w00 = (256u - wx) * (256u - wy);
    uint32_t w01 = wx * (256u - wy);
    uint32_t w10 = (256u - wx) * wy;
    uint32_t w11 = wx * wy;

    uint32_t i00 = y0 * sw + x0;
    uint32_t i01 = y0 * sw + x1;
    uint32_t i10 = y1 * sw + x0;
    uint32_t i11 = y1 * sw + x1;

    uint32_t a = (uint32_t)a8[i00] * w00 + (uint32_t)a8[i01] * w01 +
                 (uint32_t)a8[i10] * w10 + (uint32_t)a8[i11] * w11;
    a >>= 16;

    uint32_t r00, g00, b00, r01, g01, b01, r10, g10, b10, r11, g11, b11;
    wm_unpack565((uint16_t)(rgb565[i00 * 2u] | ((uint16_t)rgb565[i00 * 2u + 1u] << 8)), &r00, &g00, &b00);
    wm_unpack565((uint16_t)(rgb565[i01 * 2u] | ((uint16_t)rgb565[i01 * 2u + 1u] << 8)), &r01, &g01, &b01);
    wm_unpack565((uint16_t)(rgb565[i10 * 2u] | ((uint16_t)rgb565[i10 * 2u + 1u] << 8)), &r10, &g10, &b10);
    wm_unpack565((uint16_t)(rgb565[i11 * 2u] | ((uint16_t)rgb565[i11 * 2u + 1u] << 8)), &r11, &g11, &b11);

    *out_r = (r00 * w00 + r01 * w01 + r10 * w10 + r11 * w11) >> 16;
    *out_g = (g00 * w00 + g01 * w01 + g10 * w10 + g11 * w11) >> 16;
    *out_b = (b00 * w00 + b01 * w01 + b10 * w10 + b11 * w11) >> 16;
    return a;
}

/* ---- Division-free /255 with rounding ---- */
static inline uint32_t wm_div255(uint32_t x) {
    return (x + 128u + ((x + 128u) >> 8)) >> 8;
}

/* dst/src are 0..255, a is 0..255 */
static inline uint32_t wm_blend_u8(uint32_t dst, uint32_t src, uint32_t a) {
    return wm_div255(src * a + dst * (255u - a));
}

/* dst/src are signed chroma (-128..127), a is 0..255 */
static inline int32_t wm_blend_s8(int32_t dst, int32_t src, uint32_t a) {
    int32_t v = src * (int32_t)a + dst * (int32_t)(255u - a);
    return (v >= 0) ? (int32_t)wm_div255((uint32_t)v) : -(int32_t)wm_div255((uint32_t)(-v));
}

#endif /* WM_FORMAT_H */
