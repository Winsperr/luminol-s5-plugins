/* Host Unit Tests for the Luminol Custom Watermark plugin (wm.s5p)
 *
 * Build & run:
 *   cc -Wall -Wextra -O2 -DS5_HOST_TEST -I sdk/include -I plugins tests/test_wm.c -o /tmp/test_wm && /tmp/test_wm
 *
 * Part A exercises the freestanding math in plugins/wm_inc/wm_format.h.
 * Part B drives the real photo callback from plugins/wm.c against a synthetic
 * frame mapped into the low 4 GiB (pass->y_va / c_va are 32-bit VAs), so the
 * geometry, chroma layout, clamping and blend loop are verified before the
 * plugin ever touches the camera.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include <sys/mman.h>

#include "wm_inc/wm_format.h"

/* Pull in the plugin itself (statics + wm_on_photo_pass) for the end-to-end part */
#include "../plugins/wm.c"

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (cond) { g_pass++; }                                            \
        else { g_fail++; printf("[FAIL] %s (line %d)\n", #cond, __LINE__); } \
    } while (0)

/* ============================== Part A ============================== */

static void test_header_layout(void) {
    CHECK(sizeof(WmHeader) == WM_HDR_SIZE);
    CHECK(WM_HDR_SIZE == 16u);
    CHECK(wm_asset_size(512u, 256u) == 512u * 256u * 3u);
    CHECK(wm_dims_valid(512u, 256u) == 1);
    CHECK(wm_dims_valid(513u, 256u) == 0);
    CHECK(wm_dims_valid(512u, 257u) == 0);
    CHECK(wm_dims_valid(7u, 8u) == 0);
    CHECK(wm_dims_valid(256u, 512u) == 1);   /* portrait budget */
    CHECK(wm_dims_valid(303u, 432u) == 1);
    CHECK(wm_dims_valid(512u, 512u) == 0);   /* over the 131,072 px budget */
    CHECK(wm_asset_size(512u, 256u) == 393216u);
    printf("[PASS] 1. .WM header layout & dimension limits\n");
}

static void test_rgb565_unpack(void) {
    uint32_t r, g, b;
    wm_unpack565(0xFFFFu, &r, &g, &b); CHECK(r == 255u && g == 255u && b == 255u);
    wm_unpack565(0x0000u, &r, &g, &b); CHECK(r == 0u   && g == 0u   && b == 0u);
    wm_unpack565(0xF800u, &r, &g, &b); CHECK(r == 255u && g == 0u   && b == 0u);
    wm_unpack565(0x07E0u, &r, &g, &b); CHECK(r == 0u   && g == 255u && b == 0u);
    wm_unpack565(0x001Fu, &r, &g, &b); CHECK(r == 0u   && g == 0u   && b == 255u);
    printf("[PASS] 2. RGB565 unpack endpoints\n");
}

static void test_ycbcr_accuracy(void) {
    int max_y = 0, max_c = 0;
    for (int r = 0; r < 256; r += 7) {
        for (int g = 0; g < 256; g += 5) {
            for (int b = 0; b < 256; b += 3) {
                double yd  = 0.299 * r + 0.587 * g + 0.114 * b;
                double cbd = -0.168736 * r - 0.331264 * g + 0.5 * b;
                double crd = 0.5 * r - 0.418688 * g - 0.081312 * b;
                int yi  = (int)wm_rgb_to_y((uint32_t)r, (uint32_t)g, (uint32_t)b);
                int cbi = (int)wm_rgb_to_cb((uint32_t)r, (uint32_t)g, (uint32_t)b);
                int cri = (int)wm_rgb_to_cr((uint32_t)r, (uint32_t)g, (uint32_t)b);
                int ey = (int)fabs(yi - yd);
                int ec = (int)fabs(cbi - cbd); if (ec > max_c) max_c = ec;
                ec = (int)fabs(cri - crd);     if (ec > max_c) max_c = ec;
                if (ey > max_y) max_y = ey;
            }
        }
    }
    CHECK(max_y <= 2);
    CHECK(max_c <= 2);
    CHECK(wm_rgb_to_y(255u, 255u, 255u) == 255u);
    CHECK(wm_rgb_to_cb(255u, 255u, 255u) == 0);
    CHECK(wm_rgb_to_cr(255u, 255u, 255u) == 0);
    CHECK(wm_rgb_to_cb(0u, 0u, 0u) == 0 && wm_rgb_to_cr(0u, 0u, 0u) == 0);
    printf("[PASS] 3. RGB->YCbCr fixed-point accuracy (max Y err %d, max C err %d)\n", max_y, max_c);
}

static void test_div255_and_blend(void) {
    int bad = 0;
    for (uint32_t x = 0u; x <= 255u * 255u; ++x) {
        uint32_t got = wm_div255(x);
        uint32_t exp = (x + 127u) / 255u;      /* nearest-ish reference */
        if (got != exp && got + 1u != exp && got != exp + 1u) bad++;
    }
    CHECK(bad == 0);
    CHECK(wm_blend_u8(10u, 200u, 0u)   == 10u);
    CHECK(wm_blend_u8(10u, 200u, 255u) == 200u);
    CHECK(wm_blend_u8(0u, 255u, 128u)  == 128u);
    CHECK(wm_blend_s8(-40, 60, 0)   == -40);
    CHECK(wm_blend_s8(-40, 60, 255) == 60);
    CHECK(wm_blend_s8(0, 100, 128)  == 50);
    printf("[PASS] 4. /255 rounding & alpha blend endpoints\n");
}

static void test_sampler(void) {
    const uint32_t sw = 4u, sh = 4u;
    uint8_t  a8[16], rgb[32];
    uint8_t  canary_a[4], canary_rgb[4];
    memset(canary_a, 0xA5, sizeof(canary_a));
    memset(canary_rgb, 0x5A, sizeof(canary_rgb));

    for (uint32_t i = 0u; i < 16u; ++i) {
        a8[i] = (uint8_t)(i * 16u);
        uint16_t p = (uint16_t)((i * 17u) & 0xFFFFu);
        rgb[i * 2u]      = (uint8_t)(p & 0xFFu);
        rgb[i * 2u + 1u] = (uint8_t)(p >> 8);
    }

    uint32_t r, g, b;
    /* exact pixel centres reproduce the source */
    int ok = 1;
    for (uint32_t y = 0u; y < sh; ++y) {
        for (uint32_t x = 0u; x < sw; ++x) {
            uint32_t a = wm_sample(a8, rgb, sw, sh, x << 16, y << 16, &r, &g, &b);
            uint32_t er, eg, eb;
            wm_unpack565((uint16_t)(rgb[(y * sw + x) * 2u] | (rgb[(y * sw + x) * 2u + 1u] << 8)), &er, &eg, &eb);
            if (a != a8[y * sw + x] || r != er || g != eg || b != eb) ok = 0;
        }
    }
    CHECK(ok);

    /* midpoint of a 2x2 block == rounded average */
    {
        uint32_t a = wm_sample(a8, rgb, sw, sh, (1u << 16) + (1u << 15), (1u << 16) + (1u << 15), &r, &g, &b);
        uint32_t ea = (a8[5] + a8[6] + a8[9] + a8[10] + 2u) / 4u;
        CHECK(a >= ea - 1u && a <= ea + 1u);
    }

    /* far out-of-range coordinates clamp to the last pixel, no OOB read */
    {
        uint32_t a = wm_sample(a8, rgb, sw, sh, 0xFFFF0000u, 0xFFFF0000u, &r, &g, &b);
        CHECK(a == a8[15]);
    }
    CHECK(canary_a[0] == 0xA5 && canary_rgb[0] == 0x5A);
    printf("[PASS] 5. Q16 bilinear sampler (exact taps, midpoint, edge clamp)\n");
}

/* ============================== Part B ============================== */

static void *g_base = 0;
static size_t g_size = 0;

static int alloc_low(size_t bytes) {
    g_size = (bytes + 4095u) & ~(size_t)4095u;
    void *p = mmap(0, g_size, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0);
    if (p == MAP_FAILED) return 0;
    if ((uintptr_t)p > 0xFFFFFFFFul) { munmap(p, g_size); return 0; }
    g_base = p;
    return 1;
}

typedef struct {
    uint32_t w, h, ys, cs;
    int      nv16;
    uint8_t *y;
    int8_t  *c;
} Frame;

static void frame_setup(Frame *f, uint32_t w, uint32_t h, int nv16) {
    f->w = w; f->h = h; f->nv16 = nv16;
    f->ys = (w + 31u) & ~31u;
    f->cs = f->ys;
    size_t y_bytes = (size_t)f->ys * h;
    size_t c_rows  = nv16 ? h : (h + 1u) / 2u;
    size_t c_bytes = (size_t)f->cs * c_rows;
    if (!g_base || y_bytes + c_bytes > g_size) {
        if (g_base) { munmap(g_base, g_size); g_base = 0; }
        if (!alloc_low(y_bytes + c_bytes + 4096u)) { f->y = 0; f->c = 0; return; }
    }
    f->y = (uint8_t *)g_base;
    f->c = (int8_t *)((uint8_t *)g_base + y_bytes);
    memset(f->y, 100, y_bytes);
    memset(f->c, 0, c_bytes);
    for (uint32_t r = 0u; r < c_rows; ++r)
        for (uint32_t x = 0u; x + 1u < f->cs; x += 2u) {
            f->c[r * f->cs + x]      = 10;
            f->c[r * f->cs + x + 1u] = -20;
        }
}

static void frame_snapshot(const Frame *f, uint8_t *ysnap, int8_t *csnap) {
    size_t y_bytes = (size_t)f->ys * f->h;
    size_t c_rows  = f->nv16 ? f->h : (f->h + 1u) / 2u;
    memcpy(ysnap, f->y, y_bytes);
    memcpy(csnap, f->c, (size_t)f->cs * c_rows);
}

static void pass_fill(S5PhotoPass *p, const Frame *f) {
    memset(p, 0, sizeof(*p));
    p->y_va      = (uint32_t)(uintptr_t)f->y;
    p->c_va      = (uint32_t)(uintptr_t)f->c;
    p->w         = f->w;
    p->h         = f->h;
    p->raw_h     = f->h;
    p->phys_h    = f->h;
    p->y_stride  = f->ys;
    p->c_stride  = f->cs;
    p->row_span  = (f->w + 31u) & ~31u;
    p->is_nv16   = (uint8_t)(f->nv16 ? 1 : 0);
    p->action    = S5_PHOTO_ACT_BAKE_FULL;
}

/* Asset helpers -------------------------------------------------------- */
static uint8_t *g_asset  = 0;
static uint8_t *g_tasset = 0;

static void asset_make(uint32_t w, uint32_t h, uint32_t rgb565, uint8_t alpha) {
    if (g_asset) free(g_asset);
    g_asset = (uint8_t *)malloc(wm_asset_size(w, h));
    uint8_t *a = g_asset;
    uint8_t *rgb = g_asset + w * h;
    memset(a, alpha, w * h);
    for (uint32_t i = 0u; i < w * h; ++i) {
        rgb[i * 2u]      = (uint8_t)(rgb565 & 0xFFu);
        rgb[i * 2u + 1u] = (uint8_t)(rgb565 >> 8);
    }
    s_asset   = g_asset;
    s_asset_w = w;
    s_asset_h = h;
    s_asset_slot = 0;
    s_load_state = WM_LOAD_OK;
    s_enabled = 1;
    s_deinit  = 0;
    s_opacity = WM_OP_DEF;
    for (uint32_t i = 0u; i < WM_SLOTS; ++i) s_width_pm[i] = WM_WPM_DEF;
    s_pos = 0;
    s_orient = 0;
    s_bot_dpm = WM_BOT_DPM_DEF;
    /* text layer off by default */
    if (g_tasset) { free(g_tasset); g_tasset = 0; }
    s_tasset = 0; s_tasset_w = 0u; s_tasset_h = 0u; s_tasset_slot = -1;
    s_tload_state = WM_LOAD_IDLE; s_tload_err = WM_ERR_NONE;
    s_text_sel = 0;
    s_text_hpm = WM_TXT_HPM_DEF;
}

/* Text-line asset helper (A:\WM\TXT\NN.WM) */
static void tasset_make(uint32_t w, uint32_t h, uint32_t rgb565, uint8_t alpha) {
    if (g_tasset) free(g_tasset);
    g_tasset = (uint8_t *)malloc(wm_asset_size(w, h));
    uint8_t *a = g_tasset;
    uint8_t *rgb = g_tasset + w * h;
    memset(a, alpha, w * h);
    for (uint32_t i = 0u; i < w * h; ++i) {
        rgb[i * 2u]      = (uint8_t)(rgb565 & 0xFFu);
        rgb[i * 2u + 1u] = (uint8_t)(rgb565 >> 8);
    }
    s_tasset = g_tasset;
    s_tasset_w = w;
    s_tasset_h = h;
    s_tasset_slot = 0;
    s_tload_state = WM_LOAD_OK;
}

static int frame_changed_bbox(const Frame *f, const uint8_t *ysnap, const int8_t *csnap,
                              uint32_t *x0, uint32_t *y0, uint32_t *x1, uint32_t *y1) {
    int any = 0;
    uint32_t minx = f->w, miny = f->h, maxx = 0u, maxy = 0u;
    size_t c_rows = f->nv16 ? f->h : (f->h + 1u) / 2u;
    for (uint32_t r = 0u; r < f->h; ++r) {
        for (uint32_t x = 0u; x < f->w; ++x) {
            if (f->y[r * f->ys + x] != ysnap[r * f->ys + x]) {
                any = 1;
                if (x < minx) minx = x;
                if (x > maxx) maxx = x;
                if (r < miny) miny = r;
                if (r > maxy) maxy = r;
            }
        }
    }
    for (uint32_t r = 0u; r < c_rows; ++r) {
        for (uint32_t x = 0u; x + 1u < f->cs; x += 2u) {
            int8_t cb = f->c[r * f->cs + x], cr = f->c[r * f->cs + x + 1u];
            if (cb != csnap[r * f->cs + x] || cr != csnap[r * f->cs + x + 1u]) {
                any = 1;
                uint32_t px = x;                      /* chroma byte offset == luma x */
                if (px < minx) minx = px;
                if (px + 1u > maxx) maxx = px + 1u;
                uint32_t ly = f->nv16 ? r : (r * 2u);
                if (ly < miny) miny = ly;
                if (ly > maxy) maxy = ly;
            }
        }
    }
    if (any) { *x0 = minx; *y0 = miny; *x1 = maxx; *y1 = maxy; }
    return any;
}

static void test_e2e_opaque_white(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) { printf("[SKIP] Part B (no low 4 GiB mapping available)\n"); return; }

    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    frame_snapshot(&f, ysnap, csnap);

    asset_make(128u, 64u, 0xFFFFu, 255u);            /* opaque white 128x64 */
    S5PhotoPass p;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);

    uint32_t x0, y0, x1, y1;
    int any = frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1);
    CHECK(any);
    /* box 左下: x0=97‰->99, x1=223‰->228 (宽129), 高66‰->67, 底边距74‰->75
     * tw = 1024*80/1000 = 81 -> 80 (even), th = 80*64/128 = 40 -> 39 (oy 奇数→偶数)
     * ox = 99 -> 98, oy = 512 - 75 - 39 = 398 */
    CHECK(x0 == 98u);
    CHECK(x1 == 98u + 80u - 1u);
    CHECK(y0 == 398u);
    CHECK(y1 == 398u + 39u - 1u);
    CHECK(f.y[y0 * f.ys + x0] == 255u);
    CHECK(f.y[y1 * f.ys + x1] == 255u);
    CHECK(f.c[y0 * f.cs + x0] == 0 && f.c[y0 * f.cs + x0 + 1u] == 0);
    CHECK(p.modified == 1u && p.touched_partial == 1u);
    CHECK(s_stamps == 1u);

    /* nothing outside the rectangle may change */
    CHECK(f.y[0] == ysnap[0]);
    CHECK(f.y[(y0 - 1u) * f.ys + x0] == ysnap[(y0 - 1u) * f.ys + x0]);
    CHECK(f.y[y0 * f.ys + x0 - 1u] == ysnap[y0 * f.ys + x0 - 1u]);
    CHECK(f.y[y1 * f.ys + x1 + 1u] == ysnap[y1 * f.ys + x1 + 1u]);
    printf("[PASS] 6. End-to-end opaque stamp: rect %ux%u at (%u,%u)\n", x1 - x0 + 1u, y1 - y0 + 1u, x0, y0);
    free(ysnap); free(csnap);
}

static void test_e2e_transparent_is_noop(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    frame_snapshot(&f, ysnap, csnap);

    asset_make(128u, 64u, 0xF800u, 0u);              /* fully transparent */
    S5PhotoPass p;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);

    uint32_t x0, y0, x1, y1;
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);
    CHECK(p.modified == 0u);
    printf("[PASS] 7. Fully transparent asset leaves the frame untouched\n");
    free(ysnap); free(csnap);
}

static void test_e2e_half_alpha_reference(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    asset_make(128u, 64u, 0xF800u, 128u);            /* 50 % red */
    s_opacity = 100;
    S5PhotoPass p;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);

    /* reference: dst Y=100, src Y for red = 0.299*255 = 76.2 -> 76; a = 128/255 */
    uint32_t sy = wm_rgb_to_y(255u, 0u, 0u);
    int32_t  scb = wm_rgb_to_cb(255u, 0u, 0u);
    int32_t  scr = wm_rgb_to_cr(255u, 0u, 0u);
    double a = 128.0 / 255.0;
    double ey  = sy * a + 100.0 * (1.0 - a);
    double ecb = scb * a + 10.0 * (1.0 - a);
    double ecr = scr * a + (-20.0) * (1.0 - a);

    uint32_t px = 100u, py = 398u + 5u;
    int gy = f.y[py * f.ys + px];
    int gcb = f.c[py * f.cs + px];
    int gcr = f.c[py * f.cs + px + 1u];
    CHECK(fabs((double)gy - ey) <= 2.0);
    CHECK(fabs((double)gcb - ecb) <= 3.0);
    CHECK(fabs((double)gcr - ecr) <= 3.0);
    printf("[PASS] 8. 50%% alpha blend matches reference (Y %.1f vs %.1f, Cb %.1f vs %.1f, Cr %.1f vs %.1f)\n",
           (double)gy, ey, (double)gcb, ecb, (double)gcr, ecr);
}

static void test_e2e_opacity_and_positions(void) {
    Frame f;
    if (!alloc_low(8u * 1024u * 1024u)) return;

    /* opacity 50 halves the effective alpha */
    frame_setup(&f, 1024u, 512u, 1);
    asset_make(128u, 64u, 0xFFFFu, 200u);
    s_opacity = 50;
    S5PhotoPass p;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    uint32_t py = 398u + 3u, px = 100u;
    double a = (200.0 * 0.5) / 255.0;
    double ey = 255.0 * a + 100.0 * (1.0 - a);
    CHECK(fabs((double)f.y[py * f.ys + px] - ey) <= 2.0);

    /* 右下 */
    frame_setup(&f, 1024u, 512u, 1);
    asset_make(128u, 64u, 0xFFFFu, 255u);
    s_opacity = 100;
    s_pos = 2;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    /* 右下白框右沿 891‰ -> 912, ox = 912 - 80 = 832, 末行 y = 436 */
    CHECK(f.y[436u * f.ys + 911u] == 255u);
    CHECK(f.y[436u * f.ys + 100u] == 100u);

    /* 下中 */
    frame_setup(&f, 1024u, 512u, 1);
    asset_make(128u, 64u, 0xFFFFu, 255u);
    s_pos = 1;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    /* 下中白框 431‰..557‰ -> 441..570 (宽129), ox = 441 + (129-80)/2 = 465 -> 464 */
    CHECK(f.y[436u * f.ys + 464u + 40u] == 255u);
    CHECK(f.y[436u * f.ys + 100u] == 100u);
    s_pos = 0;

    /* 3:2 frame keeps the same 8 % width rule */
    frame_setup(&f, 1200u, 800u, 1);
    asset_make(128u, 64u, 0xFFFFu, 255u);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    /* 1200x800: box x0=116, 底边距 88, tw=96, th=48 -> oy = 800-88-48 = 664 */
    uint32_t tw = 1200u * 80u / 1000u;                /* 96 */
    CHECK(f.y[711u * f.ys + 116u] == 255u);
    CHECK(f.y[711u * f.ys + 116u + tw - 1u] == 255u);
    CHECK(f.y[711u * f.ys + 116u + tw] == 100u);
    printf("[PASS] 9. Opacity scaling, 左下/下中/右下 anchors, 3:2 frame\n");
}

static void test_e2e_nv12_chroma_rows(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 0);                  /* 4:2:0 */
    if (!f.y) return;
    asset_make(128u, 64u, 0xFFFFu, 255u);            /* opaque white */
    S5PhotoPass p;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);

    uint32_t ox = 98u, tw = 80u, th = 39u;
    uint32_t oy = 512u - 75u - th;                    /* 398, even */

    /* luma: every row inside the rect is white */
    int luma_ok = 1;
    for (uint32_t r = 0u; r < th; ++r)
        for (uint32_t x = 0u; x < tw; ++x)
            if (f.y[(oy + r) * f.ys + ox + x] != 255u) luma_ok = 0;
    CHECK(luma_ok);

    /* chroma: rows covering the rect are neutral, everything else untouched */
    int chroma_in_ok = 1, chroma_out_ok = 1;
    uint32_t c_rows = (512u + 1u) / 2u;
    for (uint32_t cr = 0u; cr < c_rows; ++cr) {
        uint32_t luma_row = cr * 2u;
        int in_rect = (luma_row >= oy && luma_row < oy + th);
        for (uint32_t x = 0u; x + 1u < f.cs; x += 2u) {
            int8_t cb = f.c[cr * f.cs + x], cr_v = f.c[cr * f.cs + x + 1u];
            int in_x = (x >= ox && x < ox + tw);
            if (in_rect && in_x) {
                if (cb != 0 || cr_v != 0) chroma_in_ok = 0;
            } else {
                if (cb != 10 || cr_v != -20) chroma_out_ok = 0;
            }
        }
    }
    CHECK(chroma_in_ok);
    CHECK(chroma_out_ok);
    printf("[PASS] 10. NV12 (4:2:0) chroma row handling\n");
}

/* Portrait: the sensor frame stays landscape, the camera only rotates in EXIF.
 * The stamp must land on the SHORT edge (= bottom edge of the displayed photo)
 * and still read upright. ONE portrait direction only (camera top LEFT, grip
 * down, EXIF 8) - the v7 "手柄在上" state is folded into it. Display space of a
 * 1024x512 sensor frame: Wd = 512, Hd = 1024; doubled box 339..661‰ -> 173..338,
 * 高 168‰ -> 86, 底边 103‰ -> 52. */
static void test_e2e_portrait_orientation(void) {
    Frame f;
    S5PhotoPass p;
    size_t y_bytes = (size_t)1024u * 512u;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(y_bytes);

    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) { free(ysnap); free(csnap); return; }

    /* ---- A/B: fully opaque asset, bounding box of the stamp ---- */
    asset_make(128u, 64u, 0xFFFFu, 255u);

    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    s_orient = 1;                                   /* camera top LEFT, grip down */
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    {
        uint32_t minx = 1024u, maxx = 0u, miny = 512u, maxy = 0u;
        for (uint32_t r = 0u; r < f.h; ++r)
            for (uint32_t x = 0u; x < f.w; ++x)
                if (f.y[r * f.ys + x] != ysnap[r * f.ys + x]) {
                    if (x < minx) minx = x;
                    if (x > maxx) maxx = x;
                    if (r < miny) miny = r;
                    if (r > maxy) maxy = r;
                }
        CHECK(p.modified == 1u);
        CHECK(minx == 52u && maxx == 81u);          /* sensor LEFT edge band */
        CHECK(miny == 224u && maxy == 283u);        /* display 60x30 = 1.5x the 40x20 */
    }

    /* ---- C/D: LEFT half opaque -> display X must run along sensor y ---- */
    asset_make(128u, 64u, 0xFFFFu, 0u);
    for (uint32_t y = 0u; y < 64u; ++y)
        for (uint32_t x = 0u; x < 64u; ++x) g_asset[y * 128u + x] = 255u;

    frame_setup(&f, 1024u, 512u, 1);
    s_orient = 1;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(f.y[230u * f.ys + 60u] == 255u);          /* sy 230 = left half of the icon */
    CHECK(f.y[275u * f.ys + 60u] == 100u);          /* sy 275 = right (clear) half */
    CHECK(f.y[230u * f.ys + 20u] == 100u);          /* outside the band */

    /* ---- E/F: TOP half opaque -> display Y must run along sensor x ---- */
    asset_make(128u, 64u, 0xFFFFu, 0u);
    for (uint32_t y = 0u; y < 32u; ++y)
        for (uint32_t x = 0u; x < 128u; ++x) g_asset[y * 128u + x] = 255u;

    frame_setup(&f, 1024u, 512u, 1);
    s_orient = 1;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(f.y[250u * f.ys + 80u] == 255u);          /* sx 80 = top half */
    CHECK(f.y[250u * f.ys + 60u] == 100u);          /* sx 60 = bottom half */

    /* a v7 "竖拍·手柄在上" (2) is folded into the single portrait direction */
    frame_setup(&f, 1024u, 512u, 1);
    s_orient = 2;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(wm_orient_of() == 1);
    CHECK(f.y[230u * f.ys + 80u] == 255u);          /* same band as ori 1 (top half) */
    CHECK(f.y[230u * f.ys + 960u] == 100u);         /* nothing on the other edge */

    s_orient = 0;
    free(ysnap); free(csnap);
    printf("[PASS] 11. Portrait: stamp on the short edge, reading upright\n");
}

static void test_e2e_skips(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    asset_make(128u, 64u, 0xFFFFu, 255u);

    S5PhotoPass p;
    uint32_t x0, y0, x1, y1;

    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f); p.decimated = 1u;
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);

    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f); p.extended_geometry = 1u;
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);

    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f); p.w = 12000u;
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);

    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f); p.w = 640u; p.h = 480u;
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);

    /* disabled plugin */
    frame_snapshot(&f, ysnap, csnap);
    s_enabled = 0;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);
    s_enabled = 1;

    /* asset not loaded */
    frame_snapshot(&f, ysnap, csnap);
    s_load_state = WM_LOAD_IDLE;
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 0);
    s_load_state = WM_LOAD_OK;

    /* upscale is capped at 2x: a 32x16 asset on a 1024 px frame stamps 64 px wide */
    frame_setup(&f, 1024u, 512u, 1);
    asset_make(32u, 16u, 0xFFFFu, 255u);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(x1 - x0 + 1u == 64u);
    printf("[PASS] 11. Skip paths (decimated / XL / extended / small / disabled / unloaded) + 2x upscale cap\n");
    free(ysnap); free(csnap);
}

static void test_per_slot_width(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    S5PhotoPass p;
    uint32_t x0, y0, x1, y1;

    asset_make(128u, 64u, 0xFFFFu, 255u);

    /* out-of-range / uninitialised entries fall back to the default */
    s_width_pm[3] = 0;
    CHECK(wm_width_of_slot(3) == WM_WPM_DEF);
    s_width_pm[3] = 5000;
    CHECK(wm_width_of_slot(3) == WM_WPM_DEF);
    s_width_pm[3] = 150;
    CHECK(wm_width_of_slot(3) == 150);
    CHECK(wm_width_of_slot(-1) == WM_WPM_DEF);
    CHECK(wm_width_of_slot(99) == WM_WPM_DEF);
    s_width_pm[3] = WM_WPM_DEF;

    /* UI callbacks address their own slot */
    wm_ui_set_width_idx((void *)(intptr_t)2, 120);
    CHECK(s_width_pm[2] == 120);
    CHECK(wm_ui_get_width_idx((void *)(intptr_t)2) == 120);
    wm_ui_set_width_idx((void *)(intptr_t)2, 9999);          /* clamped */
    CHECK(s_width_pm[2] == WM_WPM_MAX);

    /* only the selected icon's row is visible */
    s_slot = 2;
    CHECK(wm_ui_vis_width_idx((void *)(intptr_t)2) == 1);
    CHECK(wm_ui_vis_width_idx((void *)(intptr_t)0) == 0);

    /* the pass uses the width of the currently selected icon */
    s_width_pm[0] = 80;    /* 8 % of 1024 = 81 -> 80 */
    s_width_pm[1] = 40;    /* 4 % of 1024 = 40 */
    s_slot = 0;
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(x1 - x0 + 1u == 80u);

    frame_setup(&f, 1024u, 512u, 1);
    s_slot = 1;
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(x1 - x0 + 1u == 40u);
    s_slot = 0;

    printf("[PASS] 13. Per-icon width (fallback, clamp, visibility, pass geometry)\n");
    free(ysnap); free(csnap);
}

static void test_path_builder(void) {
    char buf[16];
    wm_build_path(buf, (uint32_t)sizeof(buf), 0u, 0u);
    CHECK(strcmp(buf, "A:\\WM\\01.WM") == 0);
    wm_build_path(buf, (uint32_t)sizeof(buf), 7u, 1u);
    CHECK(strcmp(buf, "B:\\WM\\08.WM") == 0);
    wm_build_path(buf, (uint32_t)sizeof(buf), 9u, 0u);
    CHECK(strcmp(buf, "A:\\WM\\10.WM") == 0);
    wm_build_path(buf, (uint32_t)sizeof(buf), 15u, 0u);
    CHECK(strcmp(buf, "A:\\WM\\16.WM") == 0);
    wm_build_names_path(buf, (uint32_t)sizeof(buf), 0u);
    CHECK(strcmp(buf, "A:\\WM\\NAMES.TXT") == 0);
    wm_build_names_path(buf, (uint32_t)sizeof(buf), 1u);
    CHECK(strcmp(buf, "B:\\WM\\NAMES.TXT") == 0);

    char tb[24];
    wm_build_text_path(tb, (uint32_t)sizeof(tb), 0u, 0u);
    CHECK(strcmp(tb, "A:\\WM\\TXT\\01.WM") == 0);
    wm_build_text_path(tb, (uint32_t)sizeof(tb), 15u, 1u);
    CHECK(strcmp(tb, "B:\\WM\\TXT\\16.WM") == 0);
    wm_build_text_names_path(tb, (uint32_t)sizeof(tb), 0u);
    CHECK(strcmp(tb, "A:\\WM\\TXT\\NAMES.TXT") == 0);
    wm_build_text_names_path(tb, (uint32_t)sizeof(tb), 1u);
    CHECK(strcmp(tb, "B:\\WM\\TXT\\NAMES.TXT") == 0);
    printf("[PASS] 12. 8.3 asset / names / text path builders (16 slots)\n");
}

/* ---- NAMES.TXT parsing (mocked file API) ---- */
static const char *g_names_blob = "";
static int      mock_open(const char *path, uint32_t flags, uint32_t *out_fd) {
    (void)flags;
    if (!path || !out_fd) return -1;
    if (strstr(path, "NAMES.TXT") == 0) return -1;
    *out_fd = 1u;
    return 0;
}
static uint32_t mock_read(uint32_t fd, void *dst, uint32_t len) {
    (void)fd;
    uint32_t n = (uint32_t)strlen(g_names_blob);
    if (n > len) n = len;
    memcpy(dst, g_names_blob, n);
    return n;
}
static void mock_close(uint32_t fd) { (void)fd; }

static void test_names_parsing(void) {
    static S5CoreApi api;
    memset(&api, 0, sizeof(api));
    api.file_open = mock_open; api.file_read = mock_read; api.file_close = mock_close;
    s_api = &api;

    /* defaults survive when no file is present */
    wm_init_labels();
    g_names_blob = "";
    wm_load_names();
    CHECK(strcmp(s_name[0], "01") == 0);
    CHECK(strcmp(s_name[15], "16") == 0);

    /* one label per line, CRLF tolerated, short file keeps defaults */
    g_names_blob = "L\r\nKodak\nlumix\n";
    wm_load_names();
    CHECK(strcmp(s_name[0], "L") == 0);
    CHECK(strcmp(s_name[1], "Kodak") == 0);
    CHECK(strcmp(s_name[2], "lumix") == 0);
    CHECK(strcmp(s_name[3], "04") == 0);
    CHECK(s_slot_lbl[0] == s_name[0]);

    /* UTF-8 labels are kept verbatim */
    g_names_blob = "\xe8\xb5\x84\xe6\xba\x90" "30\n";
    wm_load_names();
    CHECK(strcmp(s_name[0], "\xe8\xb5\x84\xe6\xba\x90" "30") == 0);

    /* an over-long label is cut on a UTF-8 boundary, never mid-character */
    g_names_blob = "ABCDEFGHIJKLMNO\xe8\xb5\x84\xe6\xba\x90XYZ\n";
    wm_load_names();
    CHECK(strlen(s_name[0]) <= WM_NAME_MAX - 1u);
    CHECK((uint8_t)s_name[0][strlen(s_name[0]) - 1u] != 0xE8u);

    s_api = 0;
    printf("[PASS] 14. NAMES.TXT labels (defaults, CRLF, UTF-8, truncation)\n");
}

/* ---- Box clamp: a tall icon must shrink to the reference box ---- */
static void test_box_clamp(void) {
    Frame f;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    S5PhotoPass p;
    uint32_t x0, y0, x1, y1;

    /* 300x435 portrait icon (aspect 1.45): 80‰ wide would be 116‰ tall -> clamp to 66‰ */
    asset_make(300u, 435u, 0xFFFFu, 255u);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    /* box: x 99..228, y from 512-75=437 up to 437-67=370 -> stamp 46x67 */
    CHECK(y1 == 437u - 1u);
    CHECK(y0 == 437u - 67u);
    CHECK(x1 - x0 + 1u == 46u);
    CHECK(x0 >= 98u && x1 <= 228u);

    /* an oversized width request is clamped to the box width, never beyond it */
    frame_setup(&f, 1024u, 512u, 1);
    asset_make(512u, 256u, 0xFFFFu, 255u);
    s_width_pm[0] = 300;                       /* 30 % requested */
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(x1 <= 228u);                         /* box right edge */
    CHECK(y1 <= 437u);                         /* box bottom edge */
    CHECK(x1 - x0 + 1u <= 129u);               /* box width */
    s_width_pm[0] = WM_WPM_DEF;

    printf("[PASS] 15. Reference box clamp (tall icon shrinks, width capped at the box)\n");
    free(ysnap); free(csnap);
}

/* ---- Text line under the icon: sized by its HEIGHT, the length is free ---- */
static void test_text_layer(void) {
    Frame f;
    S5PhotoPass p;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    uint32_t x0 = 0u, y0 = 0u, x1 = 0u, y1 = 0u;

    /* landscape 左下 box on 1024x512: x 99..228, bottom edge y=437, height 67.
     * icon 512x128 @80‰      -> 80x19 on rows 418..436 (the whole box is its own again)
     * text 256x64  @16‰ tall -> 64x16 BELOW the box, rows 442..457, x 98..161 */
    asset_make(512u, 128u, 0xFFFFu, 255u);
    tasset_make(256u, 64u, 0xF800u, 255u);
    s_text_sel = 1;

    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(p.modified == 1u);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y0 == 418u);                             /* icon top                    */
    CHECK(y1 == 457u);                             /* text bottom, below the box  */
    CHECK(x0 >= 98u && x1 <= 178u);

    CHECK(f.y[420u * f.ys + 150u] != 100u);        /* icon row                    */
    CHECK(f.y[439u * f.ys + 150u] == 100u);        /* gap under the box: untouched */
    CHECK(f.y[446u * f.ys + 110u] != 100u);        /* text row                    */
    CHECK(f.y[460u * f.ys + 110u] == 100u);        /* nothing below the text      */

    /* the font size never depends on the length: the same 16‰ height, a longer line
     * (128x16, aspect 8) -> 128x16, past the box (x1 = 225), on exactly the same rows */
    tasset_make(128u, 16u, 0xF800u, 255u);
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(x1 == 225u);                             /* 98 + 128 - 1                */
    CHECK(y1 == 457u);                             /* same 16 px height           */

    /* 文字长度上限 (item 44): a line longer than the cap is shortened and keeps its
     * aspect — 256x16 @16‰ wants 256 px, the 200‰ cap on this 1024 frame is 204 px
     * -> 204x12 on rows 442..453 */
    tasset_make(256u, 16u, 0xF800u, 255u);
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(x1 == 301u);                             /* 98 + 204 - 1                */
    CHECK(y1 == 453u);                             /* 204/16 = 12 px tall         */

    /* ... and a line the cap would squeeze below 8 px is refused, never illegible:
     * 512x16 (aspect 32) -> 204 px wide -> 6 px tall -> the icon alone */
    tasset_make(512u, 16u, 0xF800u, 255u);
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y0 == 418u && y1 == 436u);               /* the icon only               */

    /* 文字高度: the setter clamps, an out-of-range or zeroed value defaults, and an
     * old 文字宽度 value can never leak in (the item is new) */
    wm_ui_set_text_hpm(0, 100);
    CHECK(s_text_hpm == WM_TXT_HPM_MAX && wm_ui_get_text_hpm(0) == WM_TXT_HPM_MAX);
    wm_ui_set_text_hpm(0, 1);
    CHECK(s_text_hpm == WM_TXT_HPM_MIN && wm_ui_get_text_hpm(0) == WM_TXT_HPM_MIN);
    s_text_hpm = 0;
    CHECK(wm_text_hpm_of() == WM_TXT_HPM_DEF);
    s_text_hpm = 40;
    CHECK(wm_text_hpm_of() == WM_TXT_HPM_DEF);
    s_text_hpm = WM_TXT_HPM_DEF;

    /* 文字长度上限: the setter clamps, an out-of-range or zeroed value defaults */
    wm_ui_set_text_lpm(0, 500);
    CHECK(s_text_lpm == WM_TXT_LPM_MAX && wm_ui_get_text_lpm(0) == WM_TXT_LPM_MAX);
    wm_ui_set_text_lpm(0, 1);
    CHECK(s_text_lpm == WM_TXT_LPM_MIN && wm_ui_get_text_lpm(0) == WM_TXT_LPM_MIN);
    s_text_lpm = 0;
    CHECK(wm_text_lpm_of() == WM_TXT_LPM_DEF);
    s_text_lpm = WM_TXT_LPM_DEF;

    /* a low-res asset is never blown up more than 2x: 2048x1024, 16‰ = 32 px tall,
     * asset 256x8 wants 1024 px wide -> capped to 512 -> 512x16 */
    {
        WmGeom g;
        CHECK(wm_geom_fit_text(2048u, 1024u, 198u, 456u, 151u, 135u, 32u, 0u,
                               256u, 8u, 0u, 0, 0xFFFFFFFFu, &g) == 1);
        CHECK(g.tw == 512u && g.th == 16u);
        /* 文字长度上限 shortens the line and keeps the aspect: 32 px tall wants
         * 1024 px, a 200‰ cap on a 2048 frame is 409 px -> 408x12 */
        CHECK(wm_geom_fit_text(2048u, 1024u, 198u, 456u, 151u, 135u, 32u, 0u,
                               256u, 8u, 0u, 0, 409u, &g) == 1);
        CHECK(g.tw == 408u && g.th == 12u);
        /* the frame edge ends the line, keeping the aspect: 1024x16 @16 px on the
         * 1024x512 frame wants 1024 px, the room is 925 -> 924x14 */
        CHECK(wm_geom_fit_text(1024u, 512u, 99u, 228u, 75u, 67u, 16u, 0u,
                               1024u, 16u, 0u, 0, 0xFFFFFFFFu, &g) == 1);
        CHECK(g.tw == 924u && g.th == 14u);
        /* a line that cannot fit at >= 8 px is refused rather than stamped illegible */
        CHECK(wm_geom_fit_text(1024u, 512u, 99u, 228u, 75u, 67u, 16u, 0u,
                               1024u, 8u, 0u, 0, 0xFFFFFFFFu, &g) == 0);
    }

    /* text off -> only the icon, resting on the box bottom */
    s_text_sel = 0;
    s_text_hpm = WM_TXT_HPM_DEF;
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y1 == 436u);
    CHECK(y0 == 418u);

    /* text selected but not loaded -> the icon still stamps, no text */
    s_text_sel = 1;
    s_tload_state = WM_LOAD_FAIL;
    s_tasset = 0;
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(p.modified == 1u);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y1 == 436u);

    s_text_sel = 0;
    free(ysnap); free(csnap);
    printf("[PASS] 16. Text line below the box (sized by height, free length, caps, missing text)\n");
}

static void test_portrait_doubled(void) {
    Frame f;
    S5PhotoPass p;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    uint32_t x0 = 0u, y0 = 0u, x1 = 0u, y1 = 0u;

    asset_make(128u, 64u, 0xFFFFu, 255u);
    s_orient = 1;                                   /* display 512 x 1024 */
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    /* display stamp = 60 x 30 -> 1.5x the 40 x 20 (v11: 2x read a little too big) */
    CHECK((x1 - x0 + 1u) == 30u);                  /* display height 30 -> sensor x span */
    CHECK((y1 - y0 + 1u) == 60u);                  /* display width  60 -> sensor y span */
    /* still inside the portrait box: display x 339..661‰ of 512 = 173..338,
     * display y from 1024-52-86=886 to 1024-52=972 -> sensor x 52..137, y 173..338 */
    CHECK(x0 >= 52u && x1 <= 137u);
    CHECK(y0 >= 173u && y1 <= 338u);

    /* the layout itself: icon 1.5x, text line 2x, length cap scaled with the text */
    {
        WmLayout lay;
        tasset_make(256u, 64u, 0xF800u, 255u);
        s_text_sel = 1;
        s_orient = 1;
        CHECK(wm_layout_build(512u, 1024u, 1u, &lay) == 1);
        CHECK(lay.icon.tw == 60u && lay.icon.th == 30u);
        CHECK(lay.has_text == 1);
        CHECK(lay.text.th == 16u && lay.text.tw == 64u);   /* 16‰ x 2 = 16 px tall */
        s_orient = 0;
        s_text_sel = 0;
    }

    s_orient = 0;
    free(ysnap); free(csnap);
    printf("[PASS] 17. Portrait: icon 1.5x (60x30), text line 2x\n");
}

/* 文字底边距 (item 42): ONLY the text line slides — the icon and its box never move,
 * and the line can never rise above the box bottom edge (so it never overlaps the icon).
 * 1024x512 landscape 左下: box bottom = 75 px, icon rows 418..436, gap 6 px,
 * text 256x64 @16‰ tall = 64x16.
 *   0     -> text rows 442..457 (the template)
 *   +6‰   -> text top at the box bottom edge, pushed to the next chroma row: 438..453
 *   -20‰  -> text rows 462..477 */
static void test_bottom_margin(void) {
    Frame f;
    S5PhotoPass p;
    frame_setup(&f, 1024u, 512u, 1);
    if (!f.y) return;
    size_t y_bytes = (size_t)f.ys * f.h;
    size_t c_bytes = (size_t)f.cs * f.h;
    uint8_t *ysnap = (uint8_t *)malloc(y_bytes);
    int8_t  *csnap = (int8_t *)malloc(c_bytes);
    uint32_t x0 = 0u, y0 = 0u, x1 = 0u, y1 = 0u;

    asset_make(512u, 128u, 0xFFFFu, 255u);          /* also resets pos/orient/底边距 */
    tasset_make(256u, 64u, 0xF800u, 255u);
    s_text_sel = 1;

    /* 0 = the template: icon rows 418..436, text rows 442..457 */
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y0 == 418u && y1 == 457u);

    /* +6‰: only the text moves up, right to the box bottom edge; the icon stays put */
    s_bot_dpm = WM_BOT_DPM_MAX;
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y0 == 418u);                             /* icon untouched */
    CHECK(y1 == 453u);                             /* text 438..453, 1 px below the icon */

    /* -20‰: only the text moves 20 px towards the frame bottom */
    s_bot_dpm = -20;
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y0 == 418u);                             /* icon untouched */
    CHECK(y1 == 477u);

    /* even a bogus positive value can never lift the text over the icon */
    s_bot_dpm = 80;
    CHECK(wm_bot_dpm_of() == WM_BOT_DPM_MAX);
    frame_setup(&f, 1024u, 512u, 1);
    frame_snapshot(&f, ysnap, csnap);
    pass_fill(&p, &f);
    wm_on_photo_pass(0, &p);
    CHECK(frame_changed_bbox(&f, ysnap, csnap, &x0, &y0, &x1, &y1) == 1);
    CHECK(y0 == 418u && y1 == 453u);

    /* the panel setter clamps, the getter reports the clamped value */
    wm_ui_set_bot_dpm(0, 500);
    CHECK(s_bot_dpm == WM_BOT_DPM_MAX && wm_ui_get_bot_dpm(0) == WM_BOT_DPM_MAX);
    wm_ui_set_bot_dpm(0, -500);
    CHECK(s_bot_dpm == WM_BOT_DPM_MIN && wm_ui_get_bot_dpm(0) == WM_BOT_DPM_MIN);
    s_bot_dpm = WM_BOT_DPM_DEF;

    /* 画面方向: two states only, the setter and the getter both fold 2 into 1 */
    wm_ui_set_orient(0, 2);
    CHECK(s_orient == 1 && wm_ui_get_orient(0) == 1);
    wm_ui_set_orient(0, -7);
    CHECK(s_orient == 0 && wm_ui_get_orient(0) == 0);

    s_text_sel = 0;
    free(ysnap); free(csnap);
    printf("[PASS] 18. 文字底边距 moves only the text; icon never moves; orientation has two states\n");
}

int main(void) {
    test_header_layout();
    test_rgb565_unpack();
    test_ycbcr_accuracy();
    test_div255_and_blend();
    test_sampler();
    test_path_builder();
    test_e2e_opaque_white();
    test_e2e_transparent_is_noop();
    test_e2e_half_alpha_reference();
    test_e2e_opacity_and_positions();
    test_e2e_nv12_chroma_rows();
    test_e2e_portrait_orientation();
    test_e2e_skips();
    test_per_slot_width();
    test_names_parsing();
    test_box_clamp();
    test_text_layer();
    test_portrait_doubled();
    test_bottom_margin();

    if (g_base) munmap(g_base, g_size);
    printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
