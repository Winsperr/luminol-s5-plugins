/* ============================================================================
 * Lumix DC-S5 Luminol — Custom Watermark Plugin (wm.s5p)
 *
 * Stamps a user-supplied icon (PNG converted to .WM by tools/make_wm.py) into
 * the bottom edge of every JPEG the camera bakes. Fully independent plugin:
 * it never reads, patches or depends on lut17 / hdrgm / any official module.
 *
 *   Assets   A:\WM\01.WM .. A:\WM\08.WM   (B:\WM\... fallback), 8.3 names
 *   Config   persisted by Core via S5_UI_FLAG_PERSIST -> _ui.<item_id>
 *   Menu     MENU -> 设置 -> 其他 -> 在线手册 (Luminol panel) -> 水印
 *
 * Geometry (all in per-mille of the DISPLAYED frame width so it survives any aspect):
 *   The icon is scaled to fit INSIDE the white box measured from the user's position
 *   templates (left / centre / right box in landscape, one centred box in portrait)
 *   and anchored to the box bottom; in portrait the displayed width is the short
 *   side, so the icon is 1.5x and the text line 2x there (v11: the icon used to be
 *   2x as well and read a little too big).  The asset is upscaled at most 2x.
 *   文字底边距 (item 42) slides ONLY the text line towards (-) or away from (+)
 *   the frame bottom; the icon and its box never move, and the text can never
 *   rise above the box bottom edge, so it can never overlap the icon.
 *   The optional text line sits BELOW the box (it never eats the icon's box).  It is
 *   sized by its HEIGHT (文字高度, item 43, default 16‰), so the font size never
 *   depends on how long the text is: a longer line simply gets longer.  The height
 *   is capped at 1/4 of the box; the length is capped by 文字长度上限 (item 44,
 *   20..200‰, default 200‰), by the frame edge and by a 2x upscale of the asset.
 *
 * Orientation (item 9, or the 画面方向 key action): the sensor frame is always
 * landscape, the camera only records the rotation in EXIF.  Two states only —
 * 横拍 and 竖拍 (camera top LEFT, grip down, EXIF 8).  "竖拍" lays the stamp out in
 * display space and maps every sensor pixel back, so the icon lands on the SHORT
 * edge = the bottom edge of the portrait photo, reading upright.
 *
 * Scaling is done in-camera with Q16 bilinear interpolation over the watermark
 * rectangle only (see wm_inc/wm_format.h); the rest of the frame is untouched.
 *
 * Redlines honoured: no libc, no libm, no VLA, no ARM BLX, stack < 1 KiB,
 * no blocking I/O inside the photo callback (asset I/O runs on a deferred job).
 * ========================================================================== */

#include <stddef.h>
#include "s5_plugin_abi.h"
#include "common/s5_photo_cdu.h"
#include "wm_inc/wm_format.h"

#define FOURCC_WM        0x314B4D57u   /* "WMK1" */
#define VA_LENS_MOUNTED  0x090C66D4u   /* u8: !=0 = 装了电子 L 卡口镜头（＝能自动对焦） */
#define WM_DIAG_FRAME 0
static uint32_t s_geo_sig = 0xFFFFFFFFu;  /* 最近一次记录过的几何签名（换屏时打一行日志） */
static uint8_t  s_geo_left = 6u;

#define WM_SLOTS         16u           /* 01.WM .. 16.WM */
#define WM_NAME_MAX      16u           /* label bytes incl. NUL (UTF-8) */
#define WM_OP_MIN        10
#define WM_OP_MAX        100
#define WM_OP_DEF        100
#define WM_WPM_MIN       20            /* 2.0 % of frame width */
#define WM_WPM_MAX       300           /* 30.0 % */
#define WM_WPM_DEF       80            /* 8.0 % */

#define WM_TXT_HPM_MIN   4             /* text line HEIGHT, per-mille of display width */
#define WM_TXT_HPM_MAX   16            /* 16‰ = just under 1/4 of the landscape box */
#define WM_TXT_HPM_DEF   16            /* v11: default is the maximum, the user wants 16‰ everywhere */
#define WM_TXT_LPM_MIN   20            /* 文字长度上限: the longest a text line may get, per-mille of display width */
#define WM_TXT_LPM_MAX   200
#define WM_TXT_LPM_DEF   200           /* default = no squeeze short of 200‰ */
#define WM_BOT_DPM_MIN   (-50)         /* 文字底边距 tweak, per-mille of the display width */
#define WM_BOT_DPM_MAX   6             /* +6 = the text line touches the box bottom edge */
#define WM_BOT_DPM_DEF   0             /* 0 = the position template as measured */
#define WM_GAP_PM        6u            /* gap between the box bottom edge and the text line */
#define WM_TXT_H_FRAC    4u            /* the text line is never taller than 1/4 of the box */
#define WM_PORT_ICON_PM  1500u         /* portrait icon 1.5x = the same physical size as landscape (v11: 2x read too big) */
#define WM_PORT_TXT_PM   2000u         /* portrait text line 2x, unchanged */
#define WM_TXT_MAX_W     1024u         /* a text line may be twice as wide as an icon */

#define WM_LOAD_IDLE     0
#define WM_LOAD_BUSY     1
#define WM_LOAD_OK       2
#define WM_LOAD_FAIL     3

#define WM_ERR_NONE      0
#define WM_ERR_API       (-1)
#define WM_ERR_MISSING   (-2)
#define WM_ERR_FORMAT    (-3)
#define WM_ERR_NOMEM     (-4)
#define WM_ERR_READ      (-5)

/* ---- Static state (small .bss; the asset itself lives in the plugin heap) ---- */
static S5CoreApi        s_api_store;
static const S5CoreApi *s_api      = 0;
static S5PhotoHandle    s_photo_h  = S5_PHOTO_INVALID_HANDLE;

static int32_t s_enabled   = 0;
static int32_t s_slot      = 0;              /* 0..7 -> 01.WM .. 08.WM */
static int32_t s_pos       = 0;              /* 0=左下 1=下中 2=右下 */
static int32_t s_opacity   = WM_OP_DEF;      /* 10..100 % */
static int32_t s_width_pm[WM_SLOTS];           /* per-icon width, per-mille of frame width */
static int32_t s_orient    = 0;              /* 0=横拍 1=竖拍 (camera top LEFT, grip down) */
static int32_t s_preview   = 1;              /* 取景预览开关，item_id 10，默认开 */
static uint32_t s_pv_key   = 0u;             /* 取景预览的版式签名：变了才重建 */
static int32_t s_bot_dpm   = WM_BOT_DPM_DEF; /* 文字底边距: text line only, up (+) / down (-) */

static char        s_name[WM_SLOTS][WM_NAME_MAX];   /* labels from A:\WM\NAMES.TXT */
static const char *s_slot_lbl[WM_SLOTS];            /* enum_labels array (pointers) */
static uint8_t     s_namebuf[WM_SLOTS * WM_NAME_MAX];

static int32_t s_text_sel  = 0;              /* 0=关, 1..16 -> A:\WM\TXT\01..16.WM */
static int32_t s_text_hpm  = WM_TXT_HPM_DEF; /* text line height, per-mille of display width */
static int32_t s_text_lpm  = WM_TXT_LPM_DEF; /* 文字长度上限, per-mille of display width */

static char        s_tname[WM_SLOTS + 1u][WM_NAME_MAX];  /* [0]="关", [1..16]=TXT labels */
static const char *s_tslot_lbl[WM_SLOTS + 1u];
static uint8_t     s_tnamebuf[WM_SLOTS * WM_NAME_MAX];

static uint8_t         *s_tasset   = 0;       /* text line asset */
static uint8_t         *s_tretired = 0;
static uint32_t         s_tasset_w = 0u;
static uint32_t         s_tasset_h = 0u;
static int32_t          s_tasset_slot = -1;
static volatile int32_t s_tload_state = WM_LOAD_IDLE;
static int32_t          s_tload_err   = WM_ERR_NONE;

static S5UiHandle  s_tab        = -1;
static S5KeyHandle s_act_panel  = S5_KEY_INVALID_HANDLE;
static S5KeyHandle s_act_orient = S5_KEY_INVALID_HANDLE;

static uint8_t         *s_asset   = 0;        /* heap: alpha[w*h] + rgb565[w*h*2] */
static uint8_t         *s_retired = 0;        /* previous asset awaiting safe free */
static uint32_t         s_asset_w = 0u;
static uint32_t         s_asset_h = 0u;
static int32_t          s_asset_slot = -1;
static volatile int32_t s_load_state = WM_LOAD_IDLE;
static int32_t          s_load_err   = WM_ERR_NONE;
static volatile int32_t s_in_photo   = 0;
static volatile int32_t s_deinit     = 0;
static uint32_t         s_stamps     = 0u;
static char             s_toast[40];
static S5UiItemSpec     s_wspec[WM_SLOTS];         /* per-icon width rows, zeroed .bss */

/* ---- Tiny string helpers (no libc) ---- */
static void wm_str_app(char *buf, uint32_t *p, uint32_t max, const char *s) {
    if (!buf || !s || max == 0u) return;
    while (*s && (*p + 1u) < max) buf[(*p)++] = *s++;
    buf[*p] = '\0';
}

static void wm_str_app_u32(char *buf, uint32_t *p, uint32_t max, uint32_t v) {
    char     tmp[10];
    uint32_t n = 0u;
    if (!buf || max == 0u) return;
    if (v == 0u) tmp[n++] = '0';
    while (v != 0u && n < (uint32_t)sizeof(tmp)) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n != 0u && (*p + 1u) < max) buf[(*p)++] = tmp[--n];
    buf[*p] = '\0';
}

static void wm_str_app_2d(char *buf, uint32_t *p, uint32_t max, uint32_t v) {
    if (v < 10u) wm_str_app(buf, p, max, "0");
    wm_str_app_u32(buf, p, max, v);
}

static inline void wm_dsb(void) {
#if defined(__arm__) || defined(__thumb__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

/* "A:\WM\01.WM" / "B:\WM\01.WM" */
static void wm_build_path(char *buf, uint32_t max, uint32_t slot, uint32_t drive) {
    uint32_t p = 0u;
    if (!buf || max == 0u) return;
    if (max < 14u) { buf[0] = '\0'; return; }
    buf[p++] = (char)(drive ? 'B' : 'A');
    buf[p++] = ':';
    buf[p++] = '\\';
    buf[p++] = 'W';
    buf[p++] = 'M';
    buf[p++] = '\\';
    buf[p++] = (char)('0' + ((slot + 1u) / 10u) % 10u);
    buf[p++] = (char)('0' + ((slot + 1u) % 10u));
    buf[p++] = '.';
    buf[p++] = 'W';
    buf[p++] = 'M';
    buf[p]   = '\0';
}

static void wm_hdr_parse(const uint8_t *b, WmHeader *h) {
    h->magic    = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    h->version  = (uint16_t)((uint16_t)b[4] | ((uint16_t)b[5] << 8));
    h->flags    = (uint16_t)((uint16_t)b[6] | ((uint16_t)b[7] << 8));
    h->w        = (uint16_t)((uint16_t)b[8] | ((uint16_t)b[9] << 8));
    h->h        = (uint16_t)((uint16_t)b[10] | ((uint16_t)b[11] << 8));
    h->reserved = (uint32_t)b[12] | ((uint32_t)b[13] << 8) | ((uint32_t)b[14] << 16) | ((uint32_t)b[15] << 24);
}

/* "A:\WM\NAMES.TXT" / "B:\WM\NAMES.TXT" */
static void wm_build_names_path(char *buf, uint32_t max, uint32_t drive) {
    uint32_t p = 0u;
    if (!buf || max < 16u) { if (buf && max) buf[0] = '\0'; return; }
    buf[p++] = (char)(drive ? 'B' : 'A');
    buf[p++] = ':';
    buf[p++] = '\\';
    buf[p++] = 'W';
    buf[p++] = 'M';
    buf[p++] = '\\';
    buf[p++] = 'N';
    buf[p++] = 'A';
    buf[p++] = 'M';
    buf[p++] = 'E';
    buf[p++] = 'S';
    buf[p++] = '.';
    buf[p++] = 'T';
    buf[p++] = 'X';
    buf[p++] = 'T';
    buf[p]   = '\0';
}

/* "A:\WM\TXT\01.WM" */
static void wm_build_text_path(char *buf, uint32_t max, uint32_t slot, uint32_t drive) {
    uint32_t p = 0u;
    if (!buf || max == 0u) return;
    if (max < 20u) { buf[0] = '\0'; return; }
    buf[p++] = (char)(drive ? 'B' : 'A');
    buf[p++] = ':';
    buf[p++] = '\\';
    buf[p++] = 'W';
    buf[p++] = 'M';
    buf[p++] = '\\';
    buf[p++] = 'T';
    buf[p++] = 'X';
    buf[p++] = 'T';
    buf[p++] = '\\';
    buf[p++] = (char)('0' + ((slot + 1u) / 10u) % 10u);
    buf[p++] = (char)('0' + ((slot + 1u) % 10u));
    buf[p++] = '.';
    buf[p++] = 'W';
    buf[p++] = 'M';
    buf[p]   = '\0';
}

/* "A:\WM\TXT\NAMES.TXT" */
static void wm_build_text_names_path(char *buf, uint32_t max, uint32_t drive) {
    uint32_t p = 0u;
    if (!buf || max == 0u) return;
    if (max < 22u) { buf[0] = '\0'; return; }
    buf[p++] = (char)(drive ? 'B' : 'A');
    buf[p++] = ':';
    buf[p++] = '\\';
    buf[p++] = 'W';
    buf[p++] = 'M';
    buf[p++] = '\\';
    buf[p++] = 'T';
    buf[p++] = 'X';
    buf[p++] = 'T';
    buf[p++] = '\\';
    buf[p++] = 'N';
    buf[p++] = 'A';
    buf[p++] = 'M';
    buf[p++] = 'E';
    buf[p++] = 'S';
    buf[p++] = '.';
    buf[p++] = 'T';
    buf[p++] = 'X';
    buf[p++] = 'T';
    buf[p]   = '\0';
}

static void wm_init_labels(void) {
    for (uint32_t i = 0u; i < WM_SLOTS; ++i) {
        s_name[i][0] = (char)('0' + ((i + 1u) / 10u) % 10u);
        s_name[i][1] = (char)('0' + ((i + 1u) % 10u));
        s_name[i][2] = '\0';
        s_slot_lbl[i] = s_name[i];
    }
    /* text picker: index 0 is the "off" entry, 1..16 mirror TXT\01..16 */
    s_tname[0][0] = '\xe5'; s_tname[0][1] = '\x85'; s_tname[0][2] = '\xb3'; s_tname[0][3] = '\0';
    s_tslot_lbl[0] = s_tname[0];
    for (uint32_t i = 0u; i < WM_SLOTS; ++i) {
        s_tname[i + 1u][0] = (char)('0' + ((i + 1u) / 10u) % 10u);
        s_tname[i + 1u][1] = (char)('0' + ((i + 1u) % 10u));
        s_tname[i + 1u][2] = '\0';
        s_tslot_lbl[i + 1u] = s_tname[i + 1u];
    }
}

/* One label per line, 01..16. Missing file or short lines keep the "NN" default.
 * `path_a` is the A: path; the first character is flipped to try B: as well. */
static void wm_names_read(char *path_a, char (*names)[WM_NAME_MAX],
                          uint8_t *buf, uint32_t bufsz) {
    if (!s_api || !s_api->file_open || !s_api->file_read || !s_api->file_close) return;
    uint32_t fd = 0u;
    for (uint32_t drive = 0u; drive < 2u; ++drive) {
        path_a[0] = (char)(drive ? 'B' : 'A');
        if (s_api->file_open(path_a, S5_FOPEN_READ, &fd) != 0) continue;
        uint32_t n = s_api->file_read(fd, buf, bufsz - 1u);
        s_api->file_close(fd);
        if (n == 0u) continue;
        buf[n] = 0u;
        uint32_t slot = 0u, p = 0u;
        while (slot < WM_SLOTS && p < n) {
            uint32_t q = p;
            while (q < n && buf[q] != '\n') q++;
            uint32_t e = q;
            if (e > p && buf[e - 1u] == '\r') e--;
            uint32_t len = e - p;
            if (len > WM_NAME_MAX - 1u) len = WM_NAME_MAX - 1u;
            for (uint32_t i = 0u; i < len; ++i) names[slot][i] = (char)buf[p + i];
            /* never split a UTF-8 sequence */
            while (len > 0u && ((uint8_t)names[slot][len - 1u] & 0xC0u) == 0x80u) len--;
            if (len > 0u && ((uint8_t)names[slot][len - 1u] & 0xC0u) == 0xC0u) len--;
            names[slot][len] = '\0';
            slot++;
            p = q + 1u;
        }
        if (s_api->ui_invalidate) s_api->ui_invalidate();
        return;
    }
}

static void wm_load_names(void) {
    char path[24];
    wm_build_names_path(path, (uint32_t)sizeof(path), 0u);
    wm_names_read(path, s_name, s_namebuf, (uint32_t)sizeof(s_namebuf));
}

static void wm_load_text_names(void) {
    char path[24];
    wm_build_text_names_path(path, (uint32_t)sizeof(path), 0u);
    wm_names_read(path, &s_tname[1], s_tnamebuf, (uint32_t)sizeof(s_tnamebuf));
}

/* ---- Asset lifecycle ---- */
static void wm_free_retired_job(void *ctx) {
    (void)ctx;
    if (s_deinit) return;                      /* on_deinit owns the final free */
    if (s_in_photo || !s_api || !s_api->heap_free) return;
    if (s_retired)  { s_api->heap_free(s_retired);  s_retired  = 0; }
    if (s_tretired) { s_api->heap_free(s_tretired); s_tretired = 0; }
}

static void wm_retire_to(uint8_t **retired, uint8_t *old) {
    if (!old) return;
    if (*retired && !s_in_photo && s_api && s_api->heap_free) {
        s_api->heap_free(*retired);            /* an older retire never got collected */
        *retired = 0;
    }
    *retired = old;
    if (s_api && s_api->sched_post_deferred)
        (void)s_api->sched_post_deferred(400u, S5_SCHED_PRIO_LOW, wm_free_retired_job, 0);
}

static void wm_retire(uint8_t *old)      { wm_retire_to(&s_retired,  old); }
static void wm_retire_text(uint8_t *old) { wm_retire_to(&s_tretired, old); }

static void wm_drop_asset(void) {
    wm_retire(s_asset);
    s_asset      = 0;
    s_asset_w    = 0u;
    s_asset_h    = 0u;
    s_asset_slot = -1;
}

static void wm_drop_text_asset(void) {
    wm_retire_text(s_tasset);
    s_tasset      = 0;
    s_tasset_w    = 0u;
    s_tasset_h    = 0u;
    s_tasset_slot = -1;
}

/* Icons are capped at WM_MAX_W; a text line may be twice as wide (same pixel budget). */
static int wm_dims_ok(uint32_t w, uint32_t h, uint32_t max_w) {
    if (w < WM_MIN_W || w > max_w || h < WM_MIN_H || h > WM_MAX_H) return 0;
    return ((w * h) <= WM_MAX_PIXELS) ? 1 : 0;
}

/* Read one .WM (A: first, then B:). Returns a heap buffer of alpha + rgb565, or 0. */
static uint8_t *wm_read_asset(char *path_a, uint32_t *out_w, uint32_t *out_h,
                              int32_t *out_err, uint32_t max_w) {
    uint8_t  hdr[WM_HDR_SIZE];
    uint32_t fd  = 0u;
    int32_t  err = WM_ERR_MISSING;

    for (uint32_t drive = 0u; drive < 2u; ++drive) {
        path_a[0] = (char)(drive ? 'B' : 'A');
        if (s_api->file_open(path_a, S5_FOPEN_READ, &fd) != 0) continue;
        if (s_api->file_read(fd, hdr, WM_HDR_SIZE) != WM_HDR_SIZE) {
            s_api->file_close(fd);
            err = WM_ERR_READ;
            continue;
        }
        WmHeader h;
        wm_hdr_parse(hdr, &h);
        if (h.magic != WM_MAGIC || h.version != WM_VERSION || !wm_dims_ok(h.w, h.h, max_w)) {
            s_api->file_close(fd);
            err = WM_ERR_FORMAT;
            continue;
        }
        uint32_t a_len = wm_alpha_size(h.w, h.h);
        uint32_t r_len = wm_rgb_size(h.w, h.h);
        uint8_t *buf = (uint8_t *)s_api->heap_alloc(a_len + r_len, 64u);
        if (!buf) {
            s_api->file_close(fd);
            err = WM_ERR_NOMEM;
            break;
        }
        uint32_t ga = s_api->file_read(fd, buf, a_len);
        uint32_t gr = s_api->file_read(fd, buf + a_len, r_len);
        s_api->file_close(fd);
        if (ga != a_len || gr != r_len) {
            s_api->heap_free(buf);
            err = WM_ERR_READ;
            continue;
        }
        *out_w   = h.w;
        *out_h   = h.h;
        *out_err = WM_ERR_NONE;
        return buf;
    }
    *out_err = err;
    return 0;
}

static void wm_load_job(void *ctx) {
    (void)ctx;
    if (s_deinit || !s_api) return;
    if (!s_api->file_open || !s_api->file_read || !s_api->file_close ||
        !s_api->heap_alloc || !s_api->heap_free) {
        s_load_err   = WM_ERR_API;
        s_load_state = WM_LOAD_FAIL;
        return;
    }

    wm_load_names();
    wm_load_text_names();

    int32_t slot = s_slot;
    if (slot < 0 || slot >= (int32_t)WM_SLOTS) slot = 0;

    s_load_state = WM_LOAD_BUSY;
    s_load_err   = WM_ERR_NONE;

    char     path[24];
    uint32_t bw  = 0u, bh = 0u;
    int32_t  err = WM_ERR_NONE;
    wm_build_path(path, (uint32_t)sizeof(path), (uint32_t)slot, 0u);
    uint8_t *buf = wm_read_asset(path, &bw, &bh, &err, WM_MAX_W);

    if (err != WM_ERR_NONE || !buf) {
        wm_drop_asset();                        /* never stamp a stale icon */
        s_load_err   = err;
        s_load_state = WM_LOAD_FAIL;
        uint32_t p = 0u;
        s_toast[0] = '\0';
        wm_str_app(s_toast, &p, (uint32_t)sizeof(s_toast), "水印图标 ");
        wm_str_app_2d(s_toast, &p, (uint32_t)sizeof(s_toast), (uint32_t)slot + 1u);
        wm_str_app(s_toast, &p, (uint32_t)sizeof(s_toast),
                   (err == WM_ERR_MISSING) ? ".WM 未找到" :
                   (err == WM_ERR_FORMAT)  ? ".WM 格式错误" :
                   (err == WM_ERR_NOMEM)   ? " 内存不足" : " 读取失败");
        if (s_api->ui_toast) s_api->ui_toast(s_toast, 2200u);
        if (s_api->log_str)  s_api->log_str("[wm] asset load failed\n");
        if (s_api->ui_invalidate) s_api->ui_invalidate();
        return;
    }

    wm_retire(s_asset);
    s_asset      = buf;
    s_asset_w    = bw;
    s_asset_h    = bh;
    s_asset_slot = slot;
    s_load_err   = WM_ERR_NONE;
    s_load_state = WM_LOAD_OK;

    /* Optional text line under the icon: a missing/broken text never blocks the icon. */
    if (s_text_sel >= 1 && s_text_sel <= (int32_t)WM_SLOTS) {
        wm_build_text_path(path, (uint32_t)sizeof(path), (uint32_t)(s_text_sel - 1), 0u);
        uint32_t tw = 0u, th = 0u;
        int32_t  terr = WM_ERR_NONE;
        uint8_t *tbuf = wm_read_asset(path, &tw, &th, &terr, WM_TXT_MAX_W);
        if (tbuf) {
            wm_retire_text(s_tasset);
            s_tasset      = tbuf;
            s_tasset_w    = tw;
            s_tasset_h    = th;
            s_tasset_slot = s_text_sel - 1;
            s_tload_err   = WM_ERR_NONE;
            s_tload_state = WM_LOAD_OK;
        } else {
            wm_drop_text_asset();
            s_tload_err   = terr;
            s_tload_state = WM_LOAD_FAIL;
        }
    } else {
        wm_drop_text_asset();
        s_tload_err   = WM_ERR_NONE;
        s_tload_state = WM_LOAD_IDLE;
    }

    wm_dsb();
    if (s_api->log_str) s_api->log_str("[wm] asset ready\n");
    if (s_api->ui_invalidate) s_api->ui_invalidate();
}

static void wm_kick_load(void) {
    if (s_deinit || !s_api || !s_api->sched_post_deferred) return;
    (void)s_api->sched_post_deferred(0u, S5_SCHED_PRIO_NORMAL, wm_load_job, 0);
}

/* ---- Data cache maintenance (64 B line aligned) ---- */
static void wm_cache_inv(uint32_t va, uint32_t bytes) {
    if (!s_api || !s_api->dcache_clean_inv) return;
    uint32_t start = va & ~63u;
    uint32_t end   = (va + bytes + 63u) & ~63u;
    if (end > start) s_api->dcache_clean_inv(start, end - start);
}

static void wm_cache_clean(uint32_t va, uint32_t bytes) {
    if (!s_api || !s_api->dcache_clean) return;
    uint32_t start = va & ~63u;
    uint32_t end   = (va + bytes + 63u) & ~63u;
    if (end > start) s_api->dcache_clean(start, end - start);
}

/* Per-icon width (per-mille of the frame width). Out-of-range entries — including
 * the zero-initialised .bss state before any KV replay — fall back to the default. */
static int32_t wm_width_of_slot(int32_t slot) {
    if (slot < 0 || slot >= (int32_t)WM_SLOTS) return WM_WPM_DEF;
    int32_t v = s_width_pm[slot];
    return (v < WM_WPM_MIN || v > WM_WPM_MAX) ? WM_WPM_DEF : v;
}

/* Text height in per-mille of the display width.  The item is new (item 43), so an
 * out-of-range or zeroed value simply falls back to the default. */
static int32_t wm_text_hpm_of(void) {
    int32_t v = s_text_hpm;
    if (v < WM_TXT_HPM_MIN || v > WM_TXT_HPM_MAX) return WM_TXT_HPM_DEF;
    return v;
}

/* 文字长度上限 in per-mille of the display width: the longest a text line may get.
 * A longer line is shortened and keeps its aspect (so it also gets a little lower). */
static int32_t wm_text_lpm_of(void) {
    int32_t v = s_text_lpm;
    if (v < WM_TXT_LPM_MIN || v > WM_TXT_LPM_MAX) return WM_TXT_LPM_DEF;
    return v;
}

/* 底边距 tweak in per-mille of the display width: + moves the block away from the
 * frame bottom, - towards it, 0 keeps the measured template position. */
static int32_t wm_bot_dpm_of(void) {
    int32_t v = s_bot_dpm;
    if (v < WM_BOT_DPM_MIN) return WM_BOT_DPM_MIN;
    if (v > WM_BOT_DPM_MAX) return WM_BOT_DPM_MAX;
    return v;
}

/* Two orientations only; a v7 "竖拍·手柄在上" (2) is folded into 竖拍. */
static int32_t wm_orient_of(void) {
    return (s_orient > 0) ? 1 : 0;
}

/* ============================================================================
 * Photo pass: bilinear-scale the asset into the bottom band of the frame
 *
 * The sensor frame is ALWAYS landscape (6000x4000 ...) even for a portrait
 * shot - the camera only records the rotation in EXIF. So for portrait the
 * stamp is laid out in DISPLAY space (Wd x Hd = h x w) and every sensor pixel
 * is mapped back into that space before sampling the asset:
 *   竖拍 (camera top LEFT, grip down, EXIF 8): Xd = sy, Yd = w-1-sx
 * ========================================================================== */
typedef struct {
    uint32_t Wd, Hd;          /* displayed frame size           */
    uint32_t tw, th;          /* stamp size in display pixels   */
    uint32_t ox, oy;          /* stamp origin in display pixels */
    uint32_t step_x, step_y;  /* Q16 asset step per display px  */
} WmGeom;

/* White-box regions measured from the user's position templates, in per-mille of
 * the DISPLAYED frame width (landscape 6322x4215 / portrait 4215x6322):
 *   landscape  3 boxes 799x415 px, bottom edge 470 px above the frame bottom
 *   portrait   1 centred box 679x355 px, bottom edge 435 px above the frame bottom
 * A stamp is scaled to fit INSIDE the box and anchored to its bottom corner, so
 * no icon can ever spill outside the reference block.  The optional text line is
 * the one exception: it sits BELOW the box (height <= 1/4 of the box, length not
 * limited by the box) so the icon keeps the whole reference block.
 * Portrait is DOUBLED (box and requested width): the displayed width is the
 * SHORT side there, so the same 80‰ looked much smaller than in landscape. */
typedef struct {
    uint32_t x0, x1;          /* box left / right edge          */
    uint32_t bot;             /* box bottom edge above frame bottom */
    uint32_t h;               /* box height                     */
} WmBox;

static const WmBox k_box_land[3] = {
    {  97u, 223u,  74u, 66u },   /* 左下 */
    { 431u, 557u,  74u, 66u },   /* 下中 */
    { 764u, 891u,  74u, 66u },   /* 右下 */
};
/* The portrait template only has the centred box: every anchor maps to it.
 * Width 161‰ -> 322‰, height 84‰ -> 168‰ (both doubled, still centred). */
static const WmBox k_box_port[3] = {
    { 339u, 661u, 103u, 168u },
    { 339u, 661u, 103u, 168u },
    { 339u, 661u, 103u, 168u },
};

/* Fit one asset into the box: clamp the width to the box and to a 2x upscale,
 * clamp the height to avail_h, then anchor it at the requested side with its
 * bottom edge `bottom_off` above the box bottom. 0 = cannot be placed. */
static int wm_geom_fit(uint32_t Wd, uint32_t Hd, uint32_t box_x0, uint32_t box_w,
                       uint32_t box_bot, uint32_t bottom_off, uint32_t avail_h,
                       uint32_t req_w, uint32_t pos, uint32_t sw, uint32_t sh, WmGeom *g) {
    if (sw < WM_MIN_W || sh < WM_MIN_H) return 0;
    if (box_w < 16u || avail_h < 8u) return 0;

    uint32_t tw = req_w;
    if (tw < 16u) tw = 16u;
    if (tw > sw * 2u) tw = sw * 2u;            /* at most 2x bilinear upscale */
    if (tw > box_w) tw = box_w;
    tw &= ~1u;                                 /* whole chroma pairs only */
    if (tw < 8u) return 0;

    uint32_t th = (tw * sh) / sw;
    if (th > avail_h) {                        /* too tall: shrink to the available height */
        th = avail_h;
        tw = (th * sw) / sh;
        tw &= ~1u;
    }
    if (th < 8u) th = 8u;
    if (tw < 8u || tw > box_w || th > avail_h) return 0;
    if (box_bot + bottom_off + th > Hd) return 0;

    uint32_t ox;
    if (pos == 0u)      ox = box_x0;                        /* 左下 */
    else if (pos == 2u) ox = box_x0 + box_w - tw;           /* 右下 */
    else                ox = box_x0 + (box_w - tw) / 2u;    /* 下中 */
    ox &= ~1u;                                              /* chroma pair alignment */
    if (ox + tw > Wd) return 0;

    uint32_t oy = Hd - box_bot - bottom_off - th;
    if ((oy & 1u) != 0u && th > 8u) {          /* 4:2:0: keep every stamped row on a chroma row */
        th -= 1u;
        oy  = Hd - box_bot - bottom_off - th;
    }

    g->Wd = Wd; g->Hd = Hd; g->tw = tw; g->th = th;
    g->ox = ox;
    g->oy = oy;
    g->step_x = (tw > 1u) ? (((sw - 1u) << 16) / (tw - 1u)) : 0u;
    g->step_y = (th > 1u) ? (((sh - 1u) << 16) / (th - 1u)) : 0u;
    return 1;
}

/* Text line: it lives BELOW the reference box (never inside it, so the icon keeps
 * the whole box).  It is sized by its HEIGHT (`req_h`, 文字高度) so the font size
 * never depends on the text length: a longer line just gets longer.  The height is
 * capped at 1/4 of the box height, and the length is NOT clamped to the box — only
 * to the frame edge and to a 2x upscale of the asset.
 * `dpm` is 文字底边距: it slides THIS LINE ONLY (the icon never moves) and can
 * never lift the line above the box bottom edge, so it can never overlap the icon.
 * `len_cap` is 文字长度上限 in display pixels: the line never gets longer than that. */
static int wm_geom_fit_text(uint32_t Wd, uint32_t Hd, uint32_t box_x0, uint32_t box_x1,
                            uint32_t box_bot, uint32_t box_h, uint32_t req_h,
                            uint32_t pos, uint32_t sw, uint32_t sh, uint32_t min_oy,
                            int32_t dpm, uint32_t len_cap, WmGeom *g) {
    if (sw < WM_MIN_W || sh < WM_MIN_H) return 0;
    uint32_t max_h = box_h / WM_TXT_H_FRAC;
    uint32_t gap   = (Wd * WM_GAP_PM) / 1000u;
    if (max_h < 8u) return 0;

    /* 文字底边距: + lifts the line (at most up to the box bottom edge), - drops it */
    uint32_t tbot = box_bot;
    if (dpm > 0) {
        uint32_t m   = (Wd * (uint32_t)dpm) / 1000u;
        uint32_t lim = box_bot + gap;            /* top of the line = box bottom edge */
        tbot = (tbot + m > lim) ? lim : (tbot + m);
    } else if (dpm < 0) {
        uint32_t m = (Wd * (uint32_t)(-dpm)) / 1000u;
        tbot = (m < tbot) ? (tbot - m) : 0u;
    }
    if (tbot < gap + 8u) return 0;

    /* room from the anchor edge to the frame edge — the box does NOT limit the length */
    uint32_t avail_w;
    if (pos == 0u)      avail_w = (Wd > box_x0) ? (Wd - box_x0) : 0u;
    else if (pos == 2u) avail_w = box_x1;
    else {
        uint32_t c = (box_x0 + box_x1) / 2u;
        uint32_t l = c, r = (Wd > c) ? (Wd - c) : 0u;
        avail_w = (l < r) ? (l * 2u) : (r * 2u);
    }
    if (avail_w < 16u) return 0;

    /* sized by its HEIGHT: the font size never depends on how long the text is */
    uint32_t th = req_h;
    if (th < 8u)    th = 8u;
    if (th > max_h) th = max_h;                /* never taller than 1/4 of the box */
    uint32_t tw = (th * sw) / sh;
    if (tw > sw * 2u)  tw = sw * 2u;           /* at most 2x bilinear upscale */
    if (tw > avail_w) tw = avail_w;            /* the frame edge ends the line */
    if (tw > len_cap) tw = len_cap;            /* 文字长度上限 (item 44) */
    tw &= ~1u;                                 /* whole chroma pairs only */
    if (tw < 8u) return 0;
    if (tw * sh < th * sw) th = (tw * sh) / sw;/* a cap shortened it: keep the aspect */
    if (th < 8u || th > max_h) return 0;       /* too small to read -> no text at all */
    if (gap + th > tbot) return 0;             /* would run off the bottom of the frame */

    uint32_t ox;
    if (pos == 0u)      ox = box_x0;                                   /* 左下 */
    else if (pos == 2u) ox = (box_x1 > tw) ? (box_x1 - tw) : 0u;        /* 右下 */
    else {
        uint32_t c = (box_x0 + box_x1) / 2u;
        ox = (c > tw / 2u) ? (c - tw / 2u) : 0u;                        /* 下中 */
    }
    ox &= ~1u;
    if (ox + tw > Wd) return 0;

    uint32_t oy = Hd - tbot + gap;             /* just below the box bottom edge */
    if ((oy & 1u) != 0u) oy -= 1u;             /* 4:2:0: start on a chroma row */
    if (oy < min_oy) {                         /* never overlap the icon */
        oy = min_oy;
        if ((oy & 1u) != 0u) oy += 1u;
    }
    if (oy + th > Hd) return 0;                /* would run off the bottom of the frame */

    g->Wd = Wd; g->Hd = Hd; g->tw = tw; g->th = th;
    g->ox = ox;
    g->oy = oy;
    g->step_x = (tw > 1u) ? (((sw - 1u) << 16) / (tw - 1u)) : 0u;
    g->step_y = (th > 1u) ? (((sh - 1u) << 16) / (th - 1u)) : 0u;
    return 1;
}

typedef struct {
    WmGeom icon;
    WmGeom text;
    int    has_text;
} WmLayout;

/* Icon inside the reference box (exactly as before the text layer existed),
 * optional text line BELOW the box. */
static int wm_layout_build(uint32_t Wd, uint32_t Hd, uint32_t ori, WmLayout *lay) {
    uint32_t pos = (uint32_t)s_pos;
    if (pos > 2u) pos = 0u;
    if (ori != 0u) pos = 1u;                   /* portrait: centred box only */

    const WmBox *bx = (ori == 0u) ? &k_box_land[pos] : &k_box_port[pos];

    uint32_t box_x0  = (Wd * bx->x0) / 1000u;
    uint32_t box_x1  = (Wd * bx->x1) / 1000u;
    uint32_t box_w   = (box_x1 > box_x0) ? (box_x1 - box_x0) : 0u;
    uint32_t box_h   = (Wd * bx->h) / 1000u;
    uint32_t box_bot = (Wd * bx->bot) / 1000u;
    if (box_w < 16u || box_h < 8u) return 0;

    uint32_t iscale = (ori == 0u) ? 1000u : WM_PORT_ICON_PM;
    uint32_t tscale = (ori == 0u) ? 1000u : WM_PORT_TXT_PM;

    /* icon: the whole box is its own */
    uint32_t req = (Wd * (uint32_t)wm_width_of_slot(s_slot)) / 1000u;
    req = (req * iscale) / 1000u;
    if (!wm_geom_fit(Wd, Hd, box_x0, box_w, box_bot, 0u, box_h,
                     req, pos, s_asset_w, s_asset_h, &lay->icon)) return 0;

    /* text: below the box, never inside it.  文字底边距 slides ONLY this line — the
     * icon keeps the template position, and the line can never rise above the box
     * bottom edge, so it can never overlap the icon. */
    lay->has_text = 0;
    if (s_text_sel >= 1 && s_text_sel <= (int32_t)WM_SLOTS &&
        s_tload_state == WM_LOAD_OK && s_tasset) {
        uint32_t treq = (Wd * (uint32_t)wm_text_hpm_of()) / 1000u;
        treq = (treq * tscale) / 1000u;
        uint32_t lcap = (Wd * (uint32_t)wm_text_lpm_of()) / 1000u;
        lcap = (lcap * tscale) / 1000u;
        if (wm_geom_fit_text(Wd, Hd, box_x0, box_x1, box_bot, box_h,
                             treq, pos, s_tasset_w, s_tasset_h,
                             lay->icon.oy + lay->icon.th, wm_bot_dpm_of(), lcap,
                             &lay->text))
            lay->has_text = 1;
    }
    return 1;
}

/* 整幅图高度：h 只是"本次编码这一段"的行数——估计通道里它是降采样后的行数，
 * 剩余相位通道里它才是整幅高度；phys_h 才是整幅。 */
static uint32_t wm_img_h(const S5PhotoPass *p) {
    return (p && p->phys_h) ? p->phys_h : (p ? p->h : 0u);
}

/* 整幅第 P 行在本次通道里的地址。返回 0 = 这一行不在本通道（由同一次拍摄的另一个通道负责）。
 * 一张 12MP JPEG 会分两次交给插件：先是一张降采样"估计"通道（只含第 0、k、2k… 行），
 * 随后是"剩余相位"通道（按切片补齐剩下的行）。两个通道合起来才是整幅图，
 * 所以所有按行的操作都必须先问这一行在不在本通道里。 */
static int wm_row_addr(const S5PhotoPass *p, uint32_t P, uint32_t x_off,
                       uint32_t *y_addr, uint32_t *c_addr, int *do_c) {
    if (!p) return 0;
    for (uint32_t si = 0u; si < p->slice_count && si < S5_PHOTO_MAX_SLICES; ++si) {
        const S5PhotoSlice *sl = &p->slices[si];
        if (P < sl->phys_row0 || sl->phys_step == 0u) continue;
        const uint32_t d = P - sl->phys_row0;
        if ((d % sl->phys_step) != 0u) continue;
        const uint32_t r = d / sl->phys_step;
        if (r >= sl->h) continue;
        if (y_addr) *y_addr = sl->y_va + r * sl->ys + x_off;
        if (p->is_nv16) {
            if (c_addr) *c_addr = sl->c_va + r * sl->cs + x_off;
            if (do_c)   *do_c   = 1;
        } else if (sl->phys_row0 == 0u && sl->phys_step == 1u) {
            /* 4:2:0：两行共用一条色度行，只在偶数整幅行上写 */
            if (c_addr) *c_addr = sl->c_va + (r >> 1) * sl->cs + x_off;
            if (do_c)   *do_c   = ((P & 1u) == 0u) ? 1 : 0;
        } else {
            if (c_addr) *c_addr = 0u;
            if (do_c)   *do_c   = 0;
        }
        return 1;
    }
    return 0;
}

/* Landscape: display space == sensor space, straight push down the rows. */
static uint32_t wm_stamp_flat(S5PhotoPass *pass, const WmGeom *g, uint32_t op,
                              const uint8_t *asset, uint32_t sw, uint32_t sh) {
    const uint8_t *a8  = asset;
    const uint8_t *rgb = asset + (sw * sh);
    uint32_t wrote = 0u;

    for (uint32_t r = 0u; r < g->th; ++r) {
        uint32_t fy  = r * g->step_y;
        uint32_t row = g->oy + r;                 /* 整幅行号 */

        uint32_t y_base, c_base;
        int      do_c;
        if (!wm_row_addr(pass, row, g->ox, &y_base, &c_base, &do_c)) continue;
        if (pass->y_cached) wm_cache_inv(y_base, g->tw);
        if (do_c && pass->c_cached) wm_cache_inv(c_base, g->tw);

        uint8_t *yp = (uint8_t *)(uintptr_t)y_base;
        int8_t  *cp = (int8_t *)(uintptr_t)c_base;

        for (uint32_t px = 0u; px < g->tw; px += 2u) {
            uint32_t r0, g0, b0, r1, g1, b1;
            uint32_t a0 = wm_sample(a8, rgb, sw, sh, px * g->step_x, fy, &r0, &g0, &b0);
            uint32_t a1 = 0u;
            uint32_t have1 = (px + 1u < g->tw) ? 1u : 0u;
            if (have1) a1 = wm_sample(a8, rgb, sw, sh, (px + 1u) * g->step_x, fy, &r1, &g1, &b1);

            uint32_t A0 = (a0 * op) / 100u;
            uint32_t A1 = (a1 * op) / 100u;

            if (A0 != 0u)
                yp[px] = (uint8_t)wm_blend_u8(yp[px], wm_rgb_to_y(r0, g0, b0), A0);
            if (have1 && A1 != 0u)
                yp[px + 1u] = (uint8_t)wm_blend_u8(yp[px + 1u], wm_rgb_to_y(r1, g1, b1), A1);
            if (A0 != 0u || (have1 && A1 != 0u)) wrote = 1u;

            if (do_c) {
                uint32_t A   = A0;
                int32_t  scb = wm_rgb_to_cb(r0, g0, b0);
                int32_t  scr = wm_rgb_to_cr(r0, g0, b0);
                if (have1 && A1 > A0) {
                    A   = A1;
                    scb = wm_rgb_to_cb(r1, g1, b1);
                    scr = wm_rgb_to_cr(r1, g1, b1);
                }
                if (A != 0u) {
                    cp[px]      = (int8_t)wm_blend_s8(cp[px],      scb, A);
                    cp[px + 1u] = (int8_t)wm_blend_s8(cp[px + 1u], scr, A);
                }
            }
        }

        if (pass->y_cached) wm_cache_clean(y_base, g->tw);
        if (do_c && pass->c_cached) wm_cache_clean(c_base, g->tw);
    }
    return wrote;
}

/* Portrait: pull every sensor pixel back into display space, then sample. */
static uint32_t wm_stamp_rotated(S5PhotoPass *pass, const WmGeom *g, uint32_t op,
                                 const uint8_t *asset, uint32_t sw, uint32_t sh) {
    const uint32_t w = pass->w, h = wm_img_h(pass);
    const uint8_t *a8  = asset;
    const uint8_t *rgb = asset + (sw * sh);

    /* display rect -> sensor bounding box (Xd = sy, Yd = w-1-sx) */
    uint32_t x0 = (w > g->oy + g->th) ? (w - g->oy - g->th) : 0u;
    uint32_t x1 = (w > g->oy) ? (w - 1u - g->oy) : 0u;
    uint32_t y0 = g->ox;
    uint32_t y1 = g->ox + g->tw - 1u;
    if (x1 >= w) x1 = w - 1u;
    if (y1 >= h) y1 = h - 1u;
    if (x0 > x1 || y0 > y1) return 0u;
    x0 &= ~1u;                       /* whole chroma pairs */
    const uint32_t span = (x1 - x0) + 1u;

    uint32_t wrote = 0u;
    for (uint32_t row = y0; row <= y1; ++row) {
        uint32_t y_base, c_base;
        int      do_c;
        if (!wm_row_addr(pass, row, x0, &y_base, &c_base, &do_c)) continue;
        if (pass->y_cached) wm_cache_inv(y_base, span);
        if (do_c && pass->c_cached) wm_cache_inv(c_base, span);

        uint8_t *yp = (uint8_t *)(uintptr_t)y_base;
        int8_t  *cp = (int8_t *)(uintptr_t)c_base;

        const uint32_t Xd = row;

        for (uint32_t px = 0u; px < span; px += 2u) {
            uint32_t sx0 = x0 + px;
            uint32_t sx1 = sx0 + 1u;
            uint32_t have1 = (sx1 <= x1) ? 1u : 0u;
            uint32_t r0 = 0u, g0 = 0u, b0 = 0u, r1 = 0u, g1 = 0u, b1 = 0u;
            uint32_t A0 = 0u, A1 = 0u;

            uint32_t Yd = w - 1u - sx0;
            if (Xd >= g->ox && Xd < g->ox + g->tw && Yd >= g->oy && Yd < g->oy + g->th) {
                uint32_t a = wm_sample(a8, rgb, sw, sh,
                                       (Xd - g->ox) * g->step_x, (Yd - g->oy) * g->step_y,
                                       &r0, &g0, &b0);
                A0 = (a * op) / 100u;
            }
            if (have1) {
                uint32_t Yd1 = w - 1u - sx1;
                if (Xd >= g->ox && Xd < g->ox + g->tw && Yd1 >= g->oy && Yd1 < g->oy + g->th) {
                    uint32_t a = wm_sample(a8, rgb, sw, sh,
                                           (Xd - g->ox) * g->step_x, (Yd1 - g->oy) * g->step_y,
                                           &r1, &g1, &b1);
                    A1 = (a * op) / 100u;
                }
            }

            if (A0 != 0u)
                yp[px] = (uint8_t)wm_blend_u8(yp[px], wm_rgb_to_y(r0, g0, b0), A0);
            if (have1 && A1 != 0u)
                yp[px + 1u] = (uint8_t)wm_blend_u8(yp[px + 1u], wm_rgb_to_y(r1, g1, b1), A1);
            if (A0 != 0u || (have1 && A1 != 0u)) wrote = 1u;

            if (do_c) {
                uint32_t A   = A0;
                int32_t  scb = wm_rgb_to_cb(r0, g0, b0);
                int32_t  scr = wm_rgb_to_cr(r0, g0, b0);
                if (have1 && A1 > A0) {
                    A   = A1;
                    scb = wm_rgb_to_cb(r1, g1, b1);
                    scr = wm_rgb_to_cr(r1, g1, b1);
                }
                if (A != 0u) {
                    cp[px]      = (int8_t)wm_blend_s8(cp[px],      scb, A);
                    cp[px + 1u] = (int8_t)wm_blend_s8(cp[px + 1u], scr, A);
                }
            }
        }

        if (pass->y_cached) wm_cache_clean(y_base, span);
        if (do_c && pass->c_cached) wm_cache_clean(c_base, span);
    }
    return wrote;
}

/* 半格模拟并入本插件（实现见文件后半段）：合成与"不出水印"共用同一个本地开关。
 * 回调里绝不碰文件系统——中心半幅缓存在托管堆里。上一版把 file_exists() 写进这个
 * 回调，照片管线在同一个上下文里自己等自己的 FS 锁，相机直接锁死。 */
static int32_t  s_half_mode = 0;   /* 0 关 / 1 开；开关状态存在插件 KV "_half.on"，开机自动恢复 */
static uint8_t  s_half_silent = 0u;    /* 开机自动恢复时不要把 toast 弹出来 */
static uint32_t s_half_shot_ms = 0u;   /* 最近一次处理照片通道的时刻（黑屏期间不画 HUD） */
/* HUD 渲染诊断：对焦时蒙版会不会被丢帧，看每秒的调用次数和各类提前返回次数 */
static uint32_t s_hud_stat_ms = 0u;
static uint32_t s_hud_calls = 0u, s_hud_gate = 0u, s_hud_sz = 0u, s_hud_blk = 0u;
static uint32_t s_hud_dupe = 0u, s_hud_last_ms = 0u, s_hud_min_gap = 999u;   /* 同一帧被画两次的计数 */
static uint8_t  s_hud_log_left = 24u;
static uint8_t  s_hud_vp_left = 16u;
static uint32_t s_hud_vp_w = 0u, s_hud_vp_h = 0u, s_hud_img_w = 0u, s_hud_img_h = 0u;
static uint32_t s_boot_t0 = 0u;        /* on_register 进来的时刻，用来量开机加载耗时 */
static uint8_t  s_half_why  = 0u;  /* 最近一张没生效的原因：0 生效 / 1 通道不对 / 2 非 12MP 档 / 4 RAW */
static uint32_t s_half_last_w = 0u, s_half_last_h = 0u;   /* 最近一张的整幅画幅（w × phys_h），给状态行看 */
static uint32_t s_half_last_act = 0u;                      /* 最近一张的通道类型 S5_PHOTO_ACT_* */
static uint8_t  s_half_last_op = 0u;  /* 最近一张成片做的是哪种处理：1 第 1 格 / 2 第 2 格；0 没做 */
/* 清理第 1 格的排队状态：照片回调只读它，真正的状态变化都在延迟任务里做 */
#define HALF_CLEAN_HOLD_MS    500u    /* 相机停在回放里时，隔多久再看一眼屏幕 */
#define HALF_CLEAN_HOLD_MAX   240u    /* 最多等多久（240 × 0.5 s = 2 分钟） */
static uint8_t  s_half_clean_hold = 0u;  /* 因为屏幕停在回放/自动回看里而推迟的次数 */
static uint8_t  s_half_clean_wait = 0u;  /* 还有一张第 1 格没删，在等屏幕回到取景 */
static uint8_t  s_half_clean_chain = 0u; /* 已经有一个清理任务排在队列里，别重复排 */
static void half_on_photo_pass(S5PhotoPass *p);
static void half_preview_pass(S5PhotoPass *p);
static void half_drop_pair_ex(int rebase);
static void half_note_stray(void);
static void half_base_job(void *ctx);
static void half_clean_job(void *ctx);
static int  half_gate_fail(const S5PhotoPass *p);
static void wm_log_pass(const S5PhotoPass *p);
static void wm_half_apply_active(void);

static void wm_on_photo_pass(void *ctx, S5PhotoPass *pass) {
    (void)ctx;
    if (!pass || s_deinit) return;

    /* 上一对还有第 1 格没删（当时相机停在回放里，等太久放弃了）：现在既然在拍新的一张，
     * 回放肯定已经关了，重新排一次清理任务。chain 标志保证不会重复排。 */
    if (s_half_clean_wait && !s_half_clean_chain && s_api && s_api->sched_post_deferred) {
        s_half_clean_chain = 1u;
        (void)s_api->sched_post_deferred(HALF_CLEAN_HOLD_MS, S5_SCHED_PRIO_LOW, half_clean_job, 0);
    }

    if (s_api->tick_ms) s_half_shot_ms = s_api->tick_ms();

    wm_log_pass(pass);

    /* 状态行只记"成片"通道：屏幕预览那一路（1620×1080）不是成片，别让它盖掉真实画幅 */
    if (pass->w >= 2000u) {
        s_half_last_w   = pass->w;
        s_half_last_h   = wm_img_h(pass);
        s_half_last_act = pass->action;
    }

    /* 半格模式：过了硬门槛才合成（并整帧不出水印）；不满足就当普通照片走水印流程 */
    if (s_half_mode) {
        const int why = half_gate_fail(pass);
        if (pass->w >= 2000u) {
            s_half_why = (uint8_t)why;
            if (why != 0) s_half_last_op = 0u;      /* 成片没拼（门槛没过），预览也别拼 */
        }
        if (why == 0) { half_on_photo_pass(pass); return; }
        /* 屏幕预览那一路：跟着成片拼，而且不盖水印（成片半格时本来就没有水印） */
        if (pass->w < 2000u && s_half_last_op) { half_preview_pass(pass); return; }
        /* 这一张成片不是半格的一格（画幅/格式不对），它会按普通照片写盘：
         * 基线编号往后挪一格；正在拍的那一对也作废（第 1 格已经写盘，再挪一格）。
         * 不挪的话，下一对的编号就会错位，去覆盖别人的照片。 */
        if (pass->w >= 2000u && !pass->decimated && pass->action != S5_PHOTO_ACT_BAKE_EST)
            half_note_stray();
    }

    if (!s_enabled) return;
    if (pass->extended_geometry) return;
    if (pass->w == S5_CDU_96MP_WIDTH) return;          /* XL 96 MP JPEG: out of scope */
    if (pass->w < 1024u) return;
    const uint32_t H = wm_img_h(pass);
    if (H < 512u) return;
    if (s_load_state != WM_LOAD_OK || !s_asset) return;

    uint32_t ori = (uint32_t)wm_orient_of();

    WmLayout lay;
    if (!wm_layout_build((ori == 0u) ? pass->w : H,
                         (ori == 0u) ? H : pass->w, ori, &lay)) return;

    uint32_t op = (uint32_t)s_opacity;
    if (op > 100u) op = 100u;

    s_in_photo = 1;
    uint32_t wrote;
    if (ori == 0u) {
        wrote = wm_stamp_flat(pass, &lay.icon, op, s_asset, s_asset_w, s_asset_h);
        if (lay.has_text)
            wrote |= wm_stamp_flat(pass, &lay.text, op, s_tasset, s_tasset_w, s_tasset_h);
    } else {
        wrote = wm_stamp_rotated(pass, &lay.icon, op, s_asset, s_asset_w, s_asset_h);
        if (lay.has_text)
            wrote |= wm_stamp_rotated(pass, &lay.text, op, s_tasset, s_tasset_w, s_tasset_h);
    }
    wm_dsb();
    if (wrote != 0u) {
        pass->modified        = 1u;
        pass->touched_partial = 1u;
        s_stamps++;
    }
    s_in_photo = 0;
}

static void wm_on_exif(void *ctx, char *out_note, uint32_t cap) {
    (void)ctx;
    if (!out_note || cap == 0u) return;
    out_note[0] = '\0';
    if (s_deinit || !s_enabled || s_load_state != WM_LOAD_OK) return;
    uint32_t p = 0u;
    wm_str_app(out_note, &p, cap, "WM:");
    wm_str_app_2d(out_note, &p, cap, (uint32_t)(s_asset_slot < 0 ? 0 : s_asset_slot) + 1u);
    if (s_tload_state == WM_LOAD_OK && s_tasset_slot >= 0) {
        wm_str_app(out_note, &p, cap, "+T");
        wm_str_app_2d(out_note, &p, cap, (uint32_t)s_tasset_slot + 1u);
    }
}

/* ============================================================================
 * UI glue
 * ========================================================================== */
static int32_t wm_ui_get_i32(void *ctx) { return *(volatile int32_t *)ctx; }

static void wm_notify_cfg(void) {
    if (!s_api || s_photo_h == S5_PHOTO_INVALID_HANDLE) return;
    if (s_api->photo_notify_cfg_changed) s_api->photo_notify_cfg_changed(s_photo_h);
}

static void wm_half_hud_sync(void);

static void wm_ui_set_enabled(void *ctx, int32_t v) {
    (void)ctx;
    int en = v ? 1 : 0;
    if (en == s_enabled) return;
    s_enabled = en;
    wm_dsb();
    wm_half_apply_active();          /* 半格开着时关水印也不能把回调摘掉 */
    if (en && s_load_state != WM_LOAD_OK) wm_kick_load();
    wm_notify_cfg();
    wm_half_hud_sync();              /* 水印开关决定取景预览画不画 */
}

static void wm_ui_set_slot(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > (int32_t)WM_SLOTS - 1) v = (int32_t)WM_SLOTS - 1;
    if (v == s_slot && s_load_state == WM_LOAD_OK && s_asset_slot == v) return;
    s_slot = v;
    wm_kick_load();
    wm_notify_cfg();
    /* the per-icon width row follows the selected icon */
    if (s_api && s_api->ui_invalidate) s_api->ui_invalidate();
}

static void wm_ui_set_pos(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_pos = v;
    wm_notify_cfg();
}

static int32_t wm_ui_get_orient(void *ctx) {
    (void)ctx;
    return wm_orient_of();
}

static void wm_ui_set_orient(void *ctx, int32_t v) {
    (void)ctx;
    s_orient = (v > 0) ? 1 : 0;
    wm_notify_cfg();
}

static int32_t wm_ui_get_bot_dpm(void *ctx) {
    (void)ctx;
    return wm_bot_dpm_of();
}

static void wm_ui_set_bot_dpm(void *ctx, int32_t v) {
    (void)ctx;
    if (v < WM_BOT_DPM_MIN) v = WM_BOT_DPM_MIN;
    if (v > WM_BOT_DPM_MAX) v = WM_BOT_DPM_MAX;
    s_bot_dpm = v;
    wm_notify_cfg();
}

static void wm_ui_set_opacity(void *ctx, int32_t v) {
    (void)ctx;
    if (v < WM_OP_MIN) v = WM_OP_MIN;
    if (v > WM_OP_MAX) v = WM_OP_MAX;
    s_opacity = v;
    wm_notify_cfg();
}

/* Width is stored per icon: each slot owns one hidden PERSIST row (item_id 20..27)
 * and only the row of the currently selected icon is visible. */
static int32_t wm_ui_get_width_idx(void *ctx) {
    return wm_width_of_slot((int32_t)(intptr_t)ctx);
}

static void wm_ui_set_width_idx(void *ctx, int32_t v) {
    int32_t idx = (int32_t)(intptr_t)ctx;
    if (idx < 0 || idx >= (int32_t)WM_SLOTS) return;
    if (v < WM_WPM_MIN) v = WM_WPM_MIN;
    if (v > WM_WPM_MAX) v = WM_WPM_MAX;
    s_width_pm[idx] = v;
    wm_notify_cfg();
}

static int wm_ui_vis_width_idx(void *ctx) {
    return ((int32_t)(intptr_t)ctx == s_slot) ? 1 : 0;
}

static int32_t wm_ui_get_text(void *ctx) {
    (void)ctx;
    return s_text_sel;
}

static void wm_ui_set_text(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > (int32_t)WM_SLOTS) v = (int32_t)WM_SLOTS;
    if (v == s_text_sel) return;
    s_text_sel = v;
    wm_kick_load();
    wm_notify_cfg();
    if (s_api && s_api->ui_invalidate) s_api->ui_invalidate();
}

static int32_t wm_ui_get_text_hpm(void *ctx) {
    (void)ctx;
    return wm_text_hpm_of();
}

static void wm_ui_set_text_hpm(void *ctx, int32_t v) {
    (void)ctx;
    if (v < WM_TXT_HPM_MIN) v = WM_TXT_HPM_MIN;
    if (v > WM_TXT_HPM_MAX) v = WM_TXT_HPM_MAX;
    s_text_hpm = v;
    wm_notify_cfg();
}

static int32_t wm_ui_get_text_lpm(void *ctx) {
    (void)ctx;
    return wm_text_lpm_of();
}

static void wm_ui_set_text_lpm(void *ctx, int32_t v) {
    (void)ctx;
    if (v < WM_TXT_LPM_MIN) v = WM_TXT_LPM_MIN;
    if (v > WM_TXT_LPM_MAX) v = WM_TXT_LPM_MAX;
    s_text_lpm = v;
    wm_notify_cfg();
}

/* Persist a panel value right away: the shortcut may be used without ever opening
 * the panel, and the panel close is what normally flushes the KV. */
static void wm_persist_item(uint32_t item_id, int32_t v) {
    if (!s_api || !s_api->kv_open_self || !s_api->kv_set_i32) return;
    S5KvHandle h = s_api->kv_open_self();
    if (h == S5_KV_INVALID_HANDLE) return;
    char     key[12];
    uint32_t p = 0u;
    wm_str_app(key, &p, (uint32_t)sizeof(key), "_ui.");
    wm_str_app_u32(key, &p, (uint32_t)sizeof(key), item_id);
    (void)s_api->kv_set_i32(h, key, v);
    if (s_api->kv_flush) (void)s_api->kv_flush();
}

/* 半格开关状态单独存一条：菜单项不走 PERSIST 重放（开机时重放会在配置线程里
 * 直接分配 13 MB 半幅缓存，太早），这里只存一个 0/1，恢复交给 on_config_ready。 */
static void wm_persist_half(void) {
    /* 除了 KV，再在卡上留一个 1 字节的标记。KV 是按插件实例分区的，热加载（devlink push）
     * 换到新槽位后读不到旧分区，看不到这行标记的半格状态就永远不会自己亮起来。 */
    if (s_api && s_api->file_write_all) {
        char on = s_half_mode ? '1' : '0';
        (void)s_api->file_write_all("A:\\HALF\\ON", &on, 1u);
    }
    if (!s_api || !s_api->kv_open_self || !s_api->kv_set_i32) return;
    S5KvHandle h = s_api->kv_open_self();
    if (h == S5_KV_INVALID_HANDLE) return;
    (void)s_api->kv_set_i32(h, "_half.on", s_half_mode ? 1 : 0);
    if (s_api->kv_flush) (void)s_api->kv_flush();
}

/* Bound in Luminol 全局设置 -> 按键映射: opens this plugin's page directly. */
static int wm_on_action_panel(void *ctx, const S5KeyEvent *ev) {
    (void)ctx; (void)ev;
    if (!s_api || !s_api->ui_open || s_tab < 0) return S5_KEY_PASS;
    if (s_api->ui_is_open && s_api->ui_is_open()) return S5_KEY_PASS;
    s_api->ui_open(s_tab);
    return S5_KEY_CONSUME;
}

/* Bound in Luminol 全局设置 -> 按键映射: one key cycles 横拍 -> 竖拍 -> 关闭 -> 横拍. */
static int wm_on_action_orient(void *ctx, const S5KeyEvent *ev) {
    (void)ctx; (void)ev;
    if (!s_enabled) {                                  /* 关 -> 横拍 */
        s_enabled = 1;
        s_orient  = 0;
    } else if (wm_orient_of() == 0) {                  /* 横拍 -> 竖拍 */
        s_orient = 1;
    } else {                                           /* 竖拍 -> 关 */
        s_enabled = 0;
    }
    wm_dsb();
    wm_half_apply_active();                            /* 关水印时半格开着也不能摘回调 */
    if (s_enabled && s_load_state != WM_LOAD_OK) wm_kick_load();
    wm_notify_cfg();
    wm_persist_item(1u, s_enabled);                    /* item_id 1 = 启用水印 */
    wm_persist_item(9u, s_orient);                     /* item_id 9 = 画面方向 */
    wm_half_hud_sync();                                /* 预览跟着开关走 */
    if (s_api && s_api->ui_toast)
        s_api->ui_toast(!s_enabled ? "直出水印：关"
                                   : (s_orient ? "直出水印：竖拍" : "直出水印：横拍"), 1500u);
    if (s_api && s_api->ui_invalidate) s_api->ui_invalidate();
    return S5_KEY_CONSUME;
}

static void wm_ui_action_reload(void *ctx) {
    (void)ctx;
    s_load_state = WM_LOAD_IDLE;
    s_pv_key     = 0u;                      /* 素材可能换了：取景预览强制重建 */
    wm_kick_load();
    if (s_api && s_api->ui_toast) s_api->ui_toast("正在重新加载水印图标", 1200u);
}

static void wm_ui_format_status(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (!buf || max_len == 0u) return;
    uint32_t p = 0u;
    buf[0] = '\0';
    if (s_load_state == WM_LOAD_OK && s_asset) {
        wm_str_app(buf, &p, max_len, "图标 ");
        wm_str_app_2d(buf, &p, max_len, (uint32_t)(s_asset_slot < 0 ? 0 : s_asset_slot) + 1u);
        wm_str_app(buf, &p, max_len, " ");
        wm_str_app_u32(buf, &p, max_len, s_asset_w);
        wm_str_app(buf, &p, max_len, "x");
        wm_str_app_u32(buf, &p, max_len, s_asset_h);
        if (s_text_sel > 0) {
            wm_str_app(buf, &p, max_len, " 文字");
            wm_str_app_2d(buf, &p, max_len, (uint32_t)s_text_sel);
            if (s_tload_state != WM_LOAD_OK) wm_str_app(buf, &p, max_len, "(未载入)");
        }
        wm_str_app(buf, &p, max_len, " 已印:");
        wm_str_app_u32(buf, &p, max_len, s_stamps);
    } else if (s_load_state == WM_LOAD_BUSY) {
        wm_str_app(buf, &p, max_len, "加载中");
    } else if (s_load_state == WM_LOAD_FAIL) {
        wm_str_app(buf, &p, max_len, "失败:");
        wm_str_app(buf, &p, max_len,
                   (s_load_err == WM_ERR_MISSING) ? "未找到 .WM" :
                   (s_load_err == WM_ERR_FORMAT)  ? "格式错误" :
                   (s_load_err == WM_ERR_NOMEM)   ? "内存不足" : "读取失败");
    } else {
        wm_str_app(buf, &p, max_len, "未加载");
    }
}

static const char *const k_pos_lbl[3] = { "左下", "下中", "右下" };
static const char *const k_orient_lbl[2] = { "横拍", "竖拍" };

/* ============================================================================
 * 半格模拟 (Half-Frame Diptych)
 *
 * 把一张 3:2 画面当成 35mm 半格相机的两格，每格取画面**正中**的半幅
 * （镜头中心画质最好），取景时屏幕上画两条竖线标出这块区域：
 *   第 1 张：只保留中心半幅，两侧涂白；中心半幅原样存进托管堆
 *   第 2 张：把第 1 张的中心半幅贴到左侧，本张的中心半幅整体右移到右侧，中缝涂白
 *   每对出两张文件：一张"中心半幅 + 两侧留白"，一张完整拼图；两张都不出水印。
 *
 * 为什么并进 wm：半格模式不能出水印，而插件之间没有安全的内存通道
 *   （KV 是每插件独立命名空间，pass 结构里没有"跳过叠加"的字段，
 *    touched_partial 被 lut17/wm 自己占用，不能当暗号），所以"合成"和
 *   "不出水印"必须是同一个插件里的同一个开关。
 *
 * 铁律（见文件头）：照片回调里不做阻塞 I/O。半幅缓存放在托管堆，一次都不碰
 *   文件系统。hdrgm 同样是"回调只抄内存、文件读写放后台任务"。
 *   记录格式探测（看上一张有没有 .RW2）也只放在菜单回调里。
 *
 * 缓存布局：Y = hw*h 字节；色度 = ch 行、每行 cw 字节。
 *   档 0 全量       cw = hw,     ch = nv16 ? h : h/2    12MP 3:2 NV16 需 10.7 MB
 *   档 1 色度纵减半  cw = hw,     ch = 档0 ch / 2
 *   档 2 色度双减半  cw = hw / 2, ch = 档0 ch / 2
 *   按堆里实际最大空闲自动挑第一档装得下的；都不行就不合成、只记错误。
 *
 * 硬门槛（不满足就整张当普通照片走水印流程，半格完全不生效）：
 *   1) 像素数必须在 12MP 档（8.0~12.5 MP）。12MP 最流畅。
 *      画幅比不限：3:2 / 4:3 / 16:9 / 1:1 都能拆——取正中半幅，两格并排后
 *      成片还是原来的画幅。屏幕框线按上一张的画幅算（比屏幕窄的画幅两侧有黑边）。
 *   2) 记录格式必须是"仅 JPG"。插件读不到相机当前设置，只能看上一张写没写 .RW2：
 *      开着半格录 RAW+JPEG 的话，缩放回放放的是 RAW 原图，拼接会凭空消失。
 * ========================================================================== */
#define HALF_GAP_COUNT  5u
#define HALF_MARGIN     (256u * 1024u)   /* 留给堆里其他人的余量 */
#define HALF_MIN_PIXELS  8000000u        /* 12MP 各画幅里最小的是 1:1 8.95 MP */
#define HALF_MAX_PIXELS 12500000u        /* 12MP 各画幅里最大的是 4:3 12.0 MP */

static const int32_t     k_half_gap_px[HALF_GAP_COUNT]  = { 0, 8, 16, 32, 64 };
static const char *const k_half_gap_lbl[HALF_GAP_COUNT] = { "0", "8", "16", "32", "64" };

#define HALF_BORDER_COUNT  5u
static const int32_t     k_half_border_px[HALF_BORDER_COUNT]  = { 0, 16, 32, 48, 64 };
static const char *const k_half_border_lbl[HALF_BORDER_COUNT] = { "关", "16", "32", "48", "64" };

static int32_t  s_half_gap    = 0;    /* item 51: 中缝宽度档位 */
static int32_t  s_half_border = 2;    /* item 57: 白色边框宽度档位（默认 32 px） */
static int32_t  s_half_clean  = 1;    /* item 58: 拍完自动清理第 1 格（默认开） */
#define HALF_CLEAN_DELAY_MS   2500u   /* 拍完第 2 格后等多久再去删第 1 格 */
#define HALF_CLEAN_RETRY_MAX  3u      /* 第 2 格还没写完盘时最多重试几次 */
static uint8_t  s_half_base_ok    = 0u;
static uint8_t  s_half_base_try  = 0u;   /* 正在拍一对时推迟记基线的次数 */
static uint8_t  s_half_clean_try  = 0u;
static uint32_t s_half_base_num   = 0u;   /* 拍第 1 格那一刻，卡上最新一张的编号 */
static uint32_t s_half_clean_del  = 0u;   /* 累计删掉几张 */
static uint32_t s_half_clean_skip = 0u;   /* 累计因为条件不满足没删 */
static uint8_t  s_half_pend   = 0u;   /* 0 = 下一张是第 1 格，1 = 下一张是第 2 格 */
static uint8_t  s_half_in_shot = 0u;  /* 本次拍摄已处理过第一个通道（估计通道），还没到提交点 */
static uint8_t  s_half_sub    = 0u;   /* 缓存色度档位 0/1/2 */
static uint8_t  s_half_nomem  = 0u;   /* 上次分配失败 */
static uint8_t  s_half_nv16   = 0u;
static uint8_t *s_half_buf    = 0;    /* heap：中心半幅缓存 */
static uint32_t s_half_cap    = 0u;   /* 已分配字节 */
static uint32_t s_half_cw     = 0u;   /* 缓存色度行字节数 */
static uint32_t s_half_ch     = 0u;   /* 缓存色度行数 */
static uint32_t s_half_w = 0u, s_half_h = 0u, s_half_hw = 0u, s_half_gappx = 0u;
static uint32_t s_half_firsts = 0u, s_half_pairs = 0u, s_half_errs = 0u;
static S5UiHandle s_half_tab = -1;
static S5UiHandle s_half_hud = -1;    /* 取景框线 HUD */
static int32_t  s_half_raw    = -1;   /* 记录格式：-1 未知 / 0 仅 JPG / 1 上一张是 RAW+JPEG */

static void half_log(const char *s) {
    if (s_api && s_api->log_str) s_api->log_str(s);
}

/* 刚拍的这张成片不是半格的一格（画幅/格式不对），它会按普通照片写盘：
 * 基线编号往后挪一格；正在拍的那一对也作废（第 1 格已经写盘，再挪一格）。
 * 不挪的话，下一对的编号就会错位，去覆盖别人的照片。 */
static void half_note_stray(void) {
    half_drop_pair_ex(0);
    s_half_base_num += 1u;
    s_half_errs++;
    half_log("[half] not a half frame, baseline moved\n");
}

/* 开机把堆的实际空闲打进日志：半格缓存能开多大档位全看这个数 */
static void half_log_heap(void) {
    if (!s_api || !s_api->heap_get_stats || !s_api->log_str) return;
    S5HeapStats st;
    s_api->heap_get_stats(&st);
    char     b[96];
    uint32_t p = 0u;
    b[0] = '\0';
    wm_str_app(b, &p, (uint32_t)sizeof(b), "[half] heap backend=");
    wm_str_app_u32(b, &p, (uint32_t)sizeof(b), st.backend);
    wm_str_app(b, &p, (uint32_t)sizeof(b), " pool=");
    wm_str_app_u32(b, &p, (uint32_t)sizeof(b), st.pool_size);
    wm_str_app(b, &p, (uint32_t)sizeof(b), " free=");
    wm_str_app_u32(b, &p, (uint32_t)sizeof(b), st.free_bytes);
    wm_str_app(b, &p, (uint32_t)sizeof(b), " largest=");
    wm_str_app_u32(b, &p, (uint32_t)sizeof(b), st.largest_free);
    wm_str_app(b, &p, (uint32_t)sizeof(b), "\n");
    s_api->log_str(b);
}

static int32_t half_border_of(void) {
    int32_t i = s_half_border;
    if (i < 0) i = 0;
    if (i > (int32_t)HALF_BORDER_COUNT - 1) i = (int32_t)HALF_BORDER_COUNT - 1;
    return i;
}

static uint32_t half_border_px(void) { return (uint32_t)k_half_border_px[half_border_of()]; }

static uint32_t half_half_width(uint32_t w, uint32_t gap) {
    if (w <= gap) return 0u;
    return ((w - gap) / 2u) & ~1u;    /* 偶数，色度成对 */
}

/* KV 回放是直接写进变量、不经过 setter 的，所以每次读都要夹一次范围 */
static int32_t half_gap_of(void) {
    int32_t i = s_half_gap;
    if (i < 0) i = 0;
    if (i > (int32_t)HALF_GAP_COUNT - 1) i = (int32_t)HALF_GAP_COUNT - 1;
    return i;
}

static int half_pass_ok(const S5PhotoPass *p) {
    if (!p) return 0;
    if (p->extended_geometry) return 0;
    if (p->w == S5_CDU_96MP_WIDTH) return 0;   /* XL 96 MP 多 pass：不做 */
    /* 主图会以三种形式送到：整幅一次过（NV12）、降采样估计（NV16）、
     * 剩余相位切片（NV16）。三种都要处理，合起来才是整幅图。 */
    if (p->action != S5_PHOTO_ACT_BAKE_FULL &&
        p->action != S5_PHOTO_ACT_BAKE_EST &&
        p->action != S5_PHOTO_ACT_BAKE_REMAINDER) return 0;
    if (p->slice_count == 0u) return 0;
    if (p->w < 1024u) return 0;
    if (wm_img_h(p) < 512u) return 0;
    return 1;
}

/* 中心半幅在帧里的左边界：偶数，色度成对 */
static uint32_t half_center_x(uint32_t w, uint32_t hw) {
    if (w <= hw) return 0u;
    return ((w - hw) / 2u) & ~1u;
}

/* 硬门槛。返回 0 = 可以合成；非 0 = 整张当普通照片（原因记进 s_half_why）。
 * 只读帧元数据，不碰文件系统、不申请内存，可以安全放在照片回调里。 */
static int half_gate_fail(const S5PhotoPass *p) {
    if (!p) return 1;
    /* 尺寸必须用整幅物理高度：h 只是"本次编码这一段"的行数。 */
    const uint32_t fh = wm_img_h(p);
    if (!half_pass_ok(p)) return 1;
    const uint32_t px = p->w * fh;
    if (px < HALF_MIN_PIXELS || px > HALF_MAX_PIXELS) return 2;   /* 不是 12MP 档 */
    if (s_half_raw == 1) return 4;                                 /* 上一张是 RAW+JPEG */
    return 0;
}

/* 诊断：把每个照片通道的几何写进日志（只读元数据 + 环形日志，IRQ 自旋锁，不阻塞）。
 * 一张照片会来好几个通道（主图 / 估计 / 剩余相位 / 预览），门槛到底卡在哪个一眼可见。 */
static void wm_log_pass(const S5PhotoPass *p) {
    if (!p) return;
    char     b[120];
    uint32_t q = 0u;
    b[0] = '\0';
    wm_str_app(b, &q, (uint32_t)sizeof(b), "[wm] pass w=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->w);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " h=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->h);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " rawh=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->raw_h);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " physh=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->phys_h);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " act=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->action);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " est=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->is_est);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " dec=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->decimated);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " k=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->est_k);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " sl=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->slice_count);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " nv16=");
    wm_str_app_u32(b, &q, (uint32_t)sizeof(b), p->is_nv16);
    wm_str_app(b, &q, (uint32_t)sizeof(b), "\n");
    half_log(b);
}

static uint32_t half_need_bytes(uint32_t hw, uint32_t h, int nv16, uint32_t sub,
                                uint32_t *out_cw, uint32_t *out_ch) {
    const uint32_t ch_full = nv16 ? h : (h >> 1);
    uint32_t cw = hw;
    uint32_t ch = ch_full;
    if (sub >= 1u) ch = ch_full >> 1;
    if (sub >= 2u) cw = hw >> 1;
    if (out_cw) *out_cw = cw;
    if (out_ch) *out_ch = ch;
    return hw * h + cw * ch;
}

/* 作废当前这一对。
 * 第 1 格已经写盘了（或者正在写），所以基线编号要往后挪一格——
 * 挪完基线仍然准，不需要再重扫卡去记基线（重扫反而会把连着拍的那几对甩在后面）。
 * 没有正在拍的对时，rebase=1 才安排一次重记基线。 */
static void half_drop_pair_ex(int rebase) {
    const int had = (s_half_pend || s_half_in_shot) ? 1 : 0;
    s_half_pend    = 0u;
    s_half_in_shot = 0u;
    s_half_last_op = 0u;
    s_half_w = s_half_h = s_half_hw = s_half_gappx = 0u;
    s_half_nv16 = 0u;
    if (had) { s_half_base_num += 1u; return; }
    if (rebase && s_half_mode && s_half_clean && !s_deinit && s_api && s_api->sched_post_deferred)
        (void)s_api->sched_post_deferred(HALF_CLEAN_DELAY_MS, S5_SCHED_PRIO_LOW, half_base_job, 0);
}

static void half_drop_pair(void) { half_drop_pair_ex(1); }

static void half_free_buf(void) {
    if (s_half_buf && s_api && s_api->heap_free) s_api->heap_free(s_half_buf);
    s_half_buf = 0;
    s_half_cap = 0u;
    s_half_cw = s_half_ch = 0u;
    s_half_sub = 0u;
}

/* 缓存容量阶梯：12MP 3:2 最坏是 NV16 档 0 的 10,672,000 B。
 * 分配只在菜单回调里做——照片回调里不申请内存：堆同样是任务锁，而现有插件
 * 没有一个在照片回调里 heap_alloc 过，不冒这个险。 */
static const uint32_t k_half_cap_ladder[4] = { 13000000u, 12000000u, 9000000u, 6000000u };

static int half_alloc_buf(void) {
    if (!s_api || !s_api->heap_alloc) return -1;
    half_free_buf();
    uint32_t avail = 0u;
    if (s_api->heap_get_stats) {
        S5HeapStats st;
        s_api->heap_get_stats(&st);
        avail = st.largest_free;
    }
    avail = (avail > HALF_MARGIN) ? (avail - HALF_MARGIN) : 0u;
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint32_t want = k_half_cap_ladder[i];
        if (want > avail) continue;
        uint8_t *nb = (uint8_t *)s_api->heap_alloc(want, 64u);
        if (!nb) continue;
        s_half_buf = nb;
        s_half_cap = want;
        char     b[48];
        uint32_t p = 0u;
        b[0] = '\0';
        wm_str_app(b, &p, (uint32_t)sizeof(b), "[half] buf=");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), want);
        wm_str_app(b, &p, (uint32_t)sizeof(b), "\n");
        half_log(b);
        return 0;
    }
    return -1;
}

/* 照片回调里只挑档位、绝不分配：返回装得下的最好色度档位，装不下返回 -1 */
static int half_pick_sub(uint32_t hw, uint32_t h, int nv16) {
    if (!s_half_buf || s_half_cap == 0u) return -1;
    for (uint32_t sub = 0u; sub <= 2u; ++sub) {
        const uint32_t need = half_need_bytes(hw, h, nv16, sub, &s_half_cw, &s_half_ch);
        if (need != 0u && need <= s_half_cap) { s_half_sub = (uint8_t)sub; return 0; }
    }
    return -1;
}

/* 第 1 张：把中心半幅 [x0, x0+hw) 按行抄进堆缓存 */
static void half_save(S5PhotoPass *p, uint32_t x0, uint32_t hw, uint32_t H) {
    const int      nv16 = p->is_nv16 ? 1 : 0;
    uint8_t *dst = s_half_buf;

    for (uint32_t P = 0u; P < H; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, x0, &yb, &cb, &do_c)) continue;
        if (p->y_cached) wm_cache_inv(yb, hw);
        const uint8_t *src = (const uint8_t *)(uintptr_t)yb;
        uint8_t       *d   = dst + P * hw;
        for (uint32_t i = 0u; i < hw; ++i) d[i] = src[i];
    }
    dst += hw * H;

    const uint32_t ch_full = nv16 ? H : (H >> 1);
    const uint32_t step    = (s_half_ch > 0u) ? (ch_full / s_half_ch) : 1u;
    for (uint32_t P = 0u; P < H; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, x0, &yb, &cb, &do_c)) continue;
        if (!do_c) continue;
        const uint32_t F = nv16 ? P : (P >> 1);          /* 帧里的色度行号 */
        if (step > 1u && (F % step) != 0u) continue;
        const uint32_t cr = F / step;
        if (cr >= s_half_ch) continue;
        if (p->c_cached) wm_cache_inv(cb, hw);
        const uint8_t *src = (const uint8_t *)(uintptr_t)cb;
        uint8_t       *d   = dst + cr * s_half_cw;
        if (s_half_cw == hw) {
            for (uint32_t i = 0u; i < hw; ++i) d[i] = src[i];
        } else {                              /* 横向减半：隔一个 (Cb,Cr) 对取一个 */
            for (uint32_t k = 0u; k < (s_half_cw >> 1); ++k) {
                d[2u * k]      = src[4u * k];
                d[2u * k + 1u] = src[4u * k + 1u];
            }
        }
    }
    if (s_api->dcache_clean) wm_cache_clean((uint32_t)(uintptr_t)s_half_buf, s_half_cap);
}

/* 第 2 张：把堆缓存贴回帧里 [x0, x0+hw) */
static void half_load(S5PhotoPass *p, uint32_t x0, uint32_t hw, uint32_t H) {
    const int      nv16 = p->is_nv16 ? 1 : 0;
    const uint8_t *src  = s_half_buf;

    if (s_api->dcache_clean_inv) wm_cache_inv((uint32_t)(uintptr_t)s_half_buf, s_half_cap);

    for (uint32_t P = 0u; P < H; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, x0, &yb, &cb, &do_c)) continue;
        if (p->y_cached) wm_cache_inv(yb, hw);
        uint8_t       *d = (uint8_t *)(uintptr_t)yb;
        const uint8_t *s = src + P * hw;
        for (uint32_t i = 0u; i < hw; ++i) d[i] = s[i];
        if (p->y_cached) wm_cache_clean(yb, hw);
    }
    src += hw * H;

    const uint32_t ch_full = nv16 ? H : (H >> 1);
    const uint32_t step    = (s_half_ch > 0u) ? (ch_full / s_half_ch) : 1u;
    for (uint32_t P = 0u; P < H; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, x0, &yb, &cb, &do_c)) continue;
        if (!do_c) continue;
        const uint32_t F  = nv16 ? P : (P >> 1);
        const uint32_t sr = (step > 1u) ? (F / step) : F;
        if (sr >= s_half_ch) continue;
        if (p->c_cached) wm_cache_inv(cb, hw);
        uint8_t       *d = (uint8_t *)(uintptr_t)cb;
        const uint8_t *s = src + sr * s_half_cw;
        if (s_half_cw == hw) {
            for (uint32_t i = 0u; i < hw; ++i) d[i] = s[i];
        } else {                              /* 横向减半：每个存下来的对复制两次 */
            for (uint32_t k = 0u; k < (s_half_cw >> 1); ++k) {
                const uint8_t b0 = s[2u * k], b1 = s[2u * k + 1u];
                d[4u * k]      = b0; d[4u * k + 1u] = b1;
                d[4u * k + 2u] = b0; d[4u * k + 3u] = b1;
            }
        }
        if (p->c_cached) wm_cache_clean(cb, hw);
    }
}

/* 把 [x0, x1) 涂成纯白。
 * 亮度平面是满幅 0..255（wm_rgb_to_y 同款），所以白 = 255；
 * 色度平面是有符号的（wm_rgb_to_cb/cr、hdrgm 都按 int8_t 读），中性值是 0 而不是 128
 * ——上一版按"有限范围黑"写了 128，当成有符号就是 Cb=Cr=-128，涂出来是纯绿。 */
static void half_blank(S5PhotoPass *p, uint32_t x0, uint32_t x1) {
    if (x1 <= x0) return;
    const uint32_t cnt = x1 - x0;
    const uint32_t H   = wm_img_h(p);
    for (uint32_t P = 0u; P < H; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, x0, &yb, &cb, &do_c)) continue;
        if (p->y_cached) wm_cache_inv(yb, cnt);
        uint8_t *yp = (uint8_t *)(uintptr_t)yb;
        for (uint32_t i = 0u; i < cnt; ++i) yp[i] = 255u;
        if (p->y_cached) wm_cache_clean(yb, cnt);

        if (do_c) {
            if (p->c_cached) wm_cache_inv(cb, cnt);
            uint8_t *cp = (uint8_t *)(uintptr_t)cb;
            for (uint32_t i = 0u; i < cnt; ++i) cp[i] = 0u;
            if (p->c_cached) wm_cache_clean(cb, cnt);
        }
    }
}

/* 源和目的重叠时的安全搬移：d 比 s 高 shift 字节，必须从高地址往低地址搬。
 * 写到位置 p 时，p 作为源只会被 p+shift 读到，而 p+shift 已经处理完了。
 * shift >= 64 时按 64 字节块降序搬（块内升序即可），速度比逐字节降序快得多。 */
static void half_copy_desc(uint8_t *s, uint8_t *d, uint32_t n, uint32_t shift) {
    if (shift >= 64u) {
        uint32_t i = n;
        while (i > 0u) {
            const uint32_t blk  = (i >= 64u) ? 64u : i;
            const uint32_t base = i - blk;
            for (uint32_t k = 0u; k < blk; ++k) d[base + k] = s[base + k];
            i = base;
        }
    } else {
        for (uint32_t k = n; k > 0u; --k) d[k - 1u] = s[k - 1u];
    }
}

/* 第 2 张：把本张的中心半幅 [x0, x0+hw) 整体右移 shift 字节，落到 [w-hw, w)。
 * 源和目的重叠（shift < hw），所以走 half_copy_desc 的降序搬移。 */
/* 整幅行号 r0..r1 整行涂白（按切片解析地址，本通道没有的行自动跳过） */
static void half_blank_rows(S5PhotoPass *p, uint32_t r0, uint32_t r1) {
    if (!p || r1 <= r0) return;
    const uint32_t w = p->w;
    for (uint32_t P = r0; P < r1; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, 0u, &yb, &cb, &do_c)) continue;
        if (p->y_cached) wm_cache_inv(yb, w);
        uint8_t *yp = (uint8_t *)(uintptr_t)yb;
        for (uint32_t i = 0u; i < w; ++i) yp[i] = 255u;
        if (p->y_cached) wm_cache_clean(yb, w);
        if (do_c) {
            if (p->c_cached) wm_cache_inv(cb, w);
            uint8_t *cp = (uint8_t *)(uintptr_t)cb;
            for (uint32_t i = 0u; i < w; ++i) cp[i] = 0u;
            if (p->c_cached) wm_cache_clean(cb, w);
        }
    }
}

/* 成品四周加白色边框。n 会被取成偶数，色度才能成对写。 */
static void half_frame_border(S5PhotoPass *p, uint32_t n) {
    if (!p) return;
    n &= ~1u;
    if (n == 0u) return;
    const uint32_t w  = p->w;
    const uint32_t Hp = wm_img_h(p);
    if (n * 2u >= w || n * 2u >= Hp) return;      /* 边框不能把画面吃光 */
    half_blank_rows(p, 0u, n);
    half_blank_rows(p, Hp - n, Hp);
    half_blank(p, 0u, n);
    half_blank(p, w - n, w);
}

static void half_shift_right(S5PhotoPass *p, uint32_t x0, uint32_t hw, uint32_t w) {
    if (w <= hw || x0 >= (w - hw)) return;
    const uint32_t shift = (w - hw) - x0;
    const uint32_t H     = wm_img_h(p);
    for (uint32_t P = 0u; P < H; ++P) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, P, x0, &yb, &cb, &do_c)) continue;
        if (p->y_cached) wm_cache_inv(yb, hw);
        half_copy_desc((uint8_t *)(uintptr_t)yb, (uint8_t *)(uintptr_t)(yb + shift), hw, shift);
        if (p->y_cached) wm_cache_clean(yb + shift, hw);

        if (do_c) {
            if (p->c_cached) wm_cache_inv(cb, hw);
            half_copy_desc((uint8_t *)(uintptr_t)cb, (uint8_t *)(uintptr_t)(cb + shift), hw, shift);
            if (p->c_cached) wm_cache_clean(cb + shift, hw);
        }
    }
}

static void half_on_photo_pass(S5PhotoPass *p) {
    if (!half_pass_ok(p)) return;

    const uint32_t w   = p->w;
    const uint32_t Hp  = wm_img_h(p);
    const uint32_t gap = (uint32_t)k_half_gap_px[half_gap_of()];
    const uint32_t hw  = half_half_width(w, gap);
    const uint32_t x0  = half_center_x(w, hw);
    if (hw < 16u || (hw + gap) >= w || x0 < 2u) { s_half_errs++; return; }

    /* 一次拍摄会来两个通道（估计 + 剩余相位）：像素两边都要处理，
     * 但"第 1 格 / 第 2 格"的状态只能在后一个通道上翻一次。 */
    const int commit = (p->decimated || p->action == S5_PHOTO_ACT_BAKE_EST) ? 0 : 1;

    /* 上一对没拍完但几何变了：丢掉旧对，本张直接当新的第 1 张。
     * 高度要留容差：估计通道的 phys_h 是"降采样行数 × k"，会被 MCU 取整撑大几行
     * （实测 2850），剩余相位通道给的才是真实高度（2848）——这不是画幅变了。 */
    int paired = (s_half_pend || s_half_in_shot) ? 1 : 0;
    if (paired && (w != s_half_w || hw != s_half_hw || gap != s_half_gappx ||
                   p->is_nv16 != s_half_nv16 ||
                   (Hp > s_half_h ? (Hp - s_half_h) : (s_half_h - Hp)) > 16u)) {
        half_drop_pair();
        paired = 0;
        s_half_errs++;
        half_log("[half] geometry changed, pair dropped\n");
    }

    /* 缓存行数在整对里必须固定：两个通道的 phys_h 差几行，缓存的色度区起点
     * （亮度区之后）就会错位。所以整对沿用第一张第一个通道给的行数。 */
    const uint32_t H = paired ? s_half_h : Hp;

    if (!s_half_pend) {
        if (half_pick_sub(hw, H, p->is_nv16 ? 1 : 0) != 0) {
            s_half_errs++;
            s_half_nomem = 1u;
            half_log("[half] frame too large for half buffer\n");
            return;
        }
        s_half_nomem = 0u;
        half_save(p, x0, hw, H);          /* 中心半幅进堆 */
        half_blank(p, 0u, x0);            /* 左侧留白 */
        half_blank(p, x0 + hw, w);        /* 右侧留白 */
        half_frame_border(p, half_border_px());
        p->modified        = 1u;
        p->touched_partial = 1u;
        if (!paired) {
            s_half_w     = w;
            s_half_h     = H;
            s_half_hw    = hw;
            s_half_gappx = gap;
            s_half_nv16  = p->is_nv16;
        }
        s_half_in_shot = 1u;
        if (commit) {
            s_half_in_shot = 0u;
            s_half_pend    = 1u;
            s_half_last_op = 1u;
            s_half_firsts++;
        }
        return;
    }

    if (!s_half_buf) {
        if (commit) { s_half_pend = 0u; s_half_in_shot = 0u; s_half_errs++; }
        return;
    }
    half_shift_right(p, x0, hw, w);   /* 本张中心半幅右移就位 */
    half_load(p, 0u, hw, H);          /* 第 1 张的中心半幅贴到左侧 */
    half_blank(p, hw, w - hw);        /* 中缝涂白 */
    half_frame_border(p, half_border_px());
    p->modified        = 1u;
    p->touched_partial = 1u;
    if (commit) {
        s_half_in_shot = 0u;
        s_half_last_op = 2u;
        s_half_pairs++;
        s_half_pend = 0u;
        /* 等第 2 格写完盘，再去删第 1 格那张 */
        if (s_half_clean && s_api && s_api->sched_post_deferred) {
            s_half_clean_try   = 0u;
            s_half_clean_hold  = 0u;
            s_half_clean_wait  = 1u;    /* 这一对的第 1 格还等着被删 */
            s_half_clean_chain = 1u;    /* 队列里已经有一个任务了 */
            (void)s_api->sched_post_deferred(HALF_CLEAN_DELAY_MS, S5_SCHED_PRIO_LOW,
                                             half_clean_job, 0);
        }
    }
}

/* 屏幕预览那一路（1620×1080 的 postview）也要跟着拼：它和成片是同一张照片的缩小版，
 * 但几何不同（宽度只有成片的 1/2.6），所以缓存要按比例抽样贴回去。
 * 预览不改配对状态——它总是跟在成片的两个通道之后到。 */
static void half_load_scaled(S5PhotoPass *p, uint32_t x0, uint32_t hw_p) {
    if (!s_half_buf || s_half_cw != s_half_hw) return;      /* 只在色度全量时做 */
    hw_p &= ~1u;                                             /* 色度按对写，宽度必须是偶数 */
    const uint32_t Hp = wm_img_h(p);
    if (Hp == 0u || s_half_h == 0u || s_half_hw == 0u || hw_p == 0u) return;
    const uint8_t *cl = s_half_buf;                          /* 亮度：s_half_h 行 × s_half_hw */
    const uint8_t *cc = s_half_buf + s_half_hw * s_half_h;   /* 色度：s_half_ch 行 × s_half_cw */

    if (s_api->dcache_clean_inv) wm_cache_inv((uint32_t)(uintptr_t)s_half_buf, s_half_cap);

    const uint32_t pairs_p = hw_p >> 1;                      /* 预览这一段有多少对 (Cb,Cr) */
    const uint32_t pairs_c = s_half_cw >> 1;                 /* 缓存里有多少对 */

    for (uint32_t r = 0u; r < Hp; ++r) {
        uint32_t yb, cb; int do_c;
        if (!wm_row_addr(p, r, x0, &yb, &cb, &do_c)) continue;
        if (!do_c) continue;
        const uint32_t Pc = (r * s_half_h)  / Hp;            /* 缓存里的亮度行 */
        const uint32_t Fc = (r * s_half_ch) / Hp;            /* 缓存里的色度行 */
        if (Pc >= s_half_h || Fc >= s_half_ch) continue;
        const uint8_t *sl = cl + Pc * s_half_hw;
        const uint8_t *sc = cc + Fc * s_half_cw;
        if (p->y_cached) wm_cache_inv(yb, hw_p);
        if (p->c_cached) wm_cache_inv(cb, hw_p);
        uint8_t *yp = (uint8_t *)(uintptr_t)yb;
        uint8_t *cp = (uint8_t *)(uintptr_t)cb;
        /* 亮度逐列取样 */
        for (uint32_t c = 0u; c < hw_p; ++c) {
            const uint32_t k = (c * s_half_hw) / hw_p;
            yp[c] = sl[(k < s_half_hw) ? k : (s_half_hw - 1u)];
        }
        /* 色度必须整对搬：预览第 j 对 ← 缓存第 kj 对。
         * 上一版按"字节"逐个映射还把下标取成偶数，结果奇数位（Cr）拿到的是缓存的 Cb，
         * Cb/Cr 整个对调——预览左半边颜色全跑偏，缩放后读成片才是对的。 */
        for (uint32_t j = 0u; j < pairs_p; ++j) {
            uint32_t kj = (j * pairs_c) / pairs_p;
            if (kj >= pairs_c) kj = pairs_c - 1u;
            cp[2u * j]      = sc[2u * kj];
            cp[2u * j + 1u] = sc[2u * kj + 1u];
        }
        if (p->y_cached) wm_cache_clean(yb, hw_p);
        if (p->c_cached) wm_cache_clean(cb, hw_p);
    }
}

static void half_preview_pass(S5PhotoPass *p) {
    if (!p || !s_half_buf || !s_half_last_op) return;
    if (p->w >= 2000u || p->w < 512u || !p->is_nv16) return;
    if (p->decimated || p->action != S5_PHOTO_ACT_BAKE_FULL) return;
    if (s_half_w == 0u || s_half_h == 0u || s_half_hw == 0u) return;

    /* 预览必须和成片同比例，否则贴回去会错位 */
    const uint32_t Hp = wm_img_h(p);
    const uint32_t a  = p->w * s_half_h;
    const uint32_t b  = Hp * s_half_w;
    if (a == 0u || b == 0u) return;
    const uint32_t diff = (a > b) ? (a - b) : (b - a);
    if (diff * 50u > a) return;                            /* 比例差超过 2% 就不拼 */

    const uint32_t w   = p->w;
    const uint32_t gap = ((uint32_t)k_half_gap_px[half_gap_of()] * w) / s_half_w;  /* 中缝按比例缩 */
    const uint32_t hw  = half_half_width(w, gap);
    const uint32_t x0  = half_center_x(w, hw);
    if (hw < 8u || x0 < 2u || (hw + gap) >= w) return;

    if (s_half_last_op == 1u) {
        half_blank(p, 0u, x0);            /* 第 1 格：两侧留白 */
        half_blank(p, x0 + hw, w);
    } else {
        half_shift_right(p, x0, hw, w);   /* 第 2 格：中心半幅右移 + 贴回第 1 格 + 中缝留白 */
        half_load_scaled(p, 0u, hw);
        half_blank(p, hw, w - hw);
    }
    half_frame_border(p, (half_border_px() * w) / s_half_w);   /* 边框按比例缩 */
    p->modified        = 1u;
    p->touched_partial = 1u;
}

/* ============================================================================
 * 记录格式探测（只在菜单回调里跑，绝不进照片回调）
 * 插件读不到相机当前的记录格式设置，只能看上一张实际写没写 .RW2：
 * 扫 A:\DCIM 里编号最大的子目录，再看里面编号最大的那一张有没有 RAW 兄弟。
 * 菜单打开时相机不在写盘，不会和固件自己的 FAT 写入撞车。
 * ========================================================================== */
typedef struct {
    char     name[S5_DIR_NAME_MAX];
    uint32_t len;
    int      have;
} HalfDirPick;

typedef struct {
    char     stem[S5_DIR_NAME_MAX];
    uint32_t len;
    int      have;
    int      raw;
} HalfFilePick;

static HalfDirPick  s_half_dp;
static HalfFilePick s_half_fp;
static char         s_half_path[64];

static int half_name_cmp(const char *a, uint32_t al, const char *b, uint32_t bl) {
    const uint32_t n = (al < bl) ? al : bl;
    for (uint32_t i = 0u; i < n; ++i) {
        const uint8_t ca = (uint8_t)a[i], cb = (uint8_t)b[i];
        if (ca != cb) return (ca > cb) ? 1 : -1;
    }
    if (al == bl) return 0;
    return (al > bl) ? 1 : -1;
}

static uint32_t half_name_len(const char *s) {
    uint32_t n = 0u;
    while (n < S5_DIR_NAME_MAX && s[n] != '\0') n++;
    return n;
}

static int half_dir_cb(const S5DirEntry *e, void *ctx) {
    HalfDirPick *pk = (HalfDirPick *)ctx;
    if (!e || !pk) return 0;
    if ((e->attr & S5_DIR_ATTR_DIR) == 0u) return 1;
    const uint32_t n = half_name_len(e->name);
    if (n == 0u || n >= S5_DIR_NAME_MAX) return 1;
    if (!pk->have || half_name_cmp(e->name, n, pk->name, pk->len) > 0) {
        for (uint32_t i = 0u; i < n; ++i) pk->name[i] = e->name[i];
        pk->name[n] = '\0';
        pk->len  = n;
        pk->have = 1;
    }
    return 1;
}

static int half_file_cb(const S5DirEntry *e, void *ctx) {
    HalfFilePick *pk = (HalfFilePick *)ctx;
    if (!e || !pk) return 0;
    if ((e->attr & S5_DIR_ATTR_DIR) != 0u) return 1;
    const uint32_t n = half_name_len(e->name);
    if (n == 0u || n >= S5_DIR_NAME_MAX) return 1;
    uint32_t dot = n;
    for (uint32_t i = 0u; i < n; ++i) if (e->name[i] == '.') dot = i;
    if (dot == 0u || dot + 4u != n) return 1;      /* 只认 8.3 的照片文件 */
    const char *x = &e->name[dot + 1u];
    const int is_rw2 = (x[0] == 'R' || x[0] == 'r') &&
                       (x[1] == 'W' || x[1] == 'w') && (x[2] == '2');
    const int c = pk->have ? half_name_cmp(e->name, dot, pk->stem, pk->len) : 1;
    if (c > 0) {
        for (uint32_t i = 0u; i < dot; ++i) pk->stem[i] = e->name[i];
        pk->stem[dot] = '\0';
        pk->len  = dot;
        pk->have = 1;
        pk->raw  = is_rw2;
    } else if (c == 0 && is_rw2) {
        pk->raw = 1;                               /* 同编号的 RAW 兄弟 */
    }
    return 1;
}

/* 从 JPEG 文件头里读出宽高（找 SOF0/SOF1/SOF2 标记）。只读开头一小段，
 * 缓冲放托管堆——插件栈只有 1 KiB。 */
static int half_jpeg_dims(const char *path, uint32_t *out_w, uint32_t *out_h) {
    if (!s_api || !s_api->file_open || !s_api->file_read || !s_api->file_close ||
        !s_api->heap_alloc || !s_api->heap_free) return -1;
    const uint32_t N = 131072u;
    uint8_t *buf = (uint8_t *)s_api->heap_alloc(N, 64u);
    if (!buf) return -1;
    uint32_t fd = 0u;
    int rc = -1;
    if (s_api->file_open(path, S5_FOPEN_READ, &fd) == 0) {
        const uint32_t got = s_api->file_read(fd, buf, N);
        if (got > 16u && buf[0] == 0xFFu && buf[1] == 0xD8u) {
            uint32_t i = 2u;
            while (i + 9u < got) {
                if (buf[i] != 0xFFu) { i++; continue; }
                const uint8_t m = buf[i + 1u];
                if (m == 0xFFu) { i++; continue; }
                if (m == 0xD8u || m == 0x01u || (m >= 0xD0u && m <= 0xD7u)) { i += 2u; continue; }
                const uint32_t seg = ((uint32_t)buf[i + 2u] << 8) | buf[i + 3u];
                if (seg < 2u) break;
                if (m == 0xC0u || m == 0xC1u || m == 0xC2u) {          /* SOF0 / SOF1 / SOF2 */
                    *out_h = ((uint32_t)buf[i + 5u] << 8) | buf[i + 6u];
                    *out_w = ((uint32_t)buf[i + 7u] << 8) | buf[i + 8u];
                    rc = 0;
                    break;
                }
                if (m == 0xDAu) break;                                /* SOS：后面是压缩数据 */
                i += 2u + seg;
            }
        }
        s_api->file_close(fd);
    }
    s_api->heap_free(buf);
    return rc;
}

static int half_probe_raw(void) {
    s_half_raw = -1;
    if (!s_api || !s_api->dir_list) { half_log("[half] raw probe: no dir_list\n"); return -1; }
    s_half_dp.len = 0u; s_half_dp.have = 0; s_half_dp.name[0] = '\0';
    if (s_api->dir_list("A:\\DCIM", half_dir_cb, &s_half_dp) < 0 || !s_half_dp.have) {
        half_log("[half] raw probe: no A:\\DCIM\n");
        return -1;
    }
    uint32_t p = 0u;
    s_half_path[0] = '\0';
    wm_str_app(s_half_path, &p, (uint32_t)sizeof(s_half_path), "A:\\DCIM\\");
    wm_str_app(s_half_path, &p, (uint32_t)sizeof(s_half_path), s_half_dp.name);
    s_half_fp.len = 0u; s_half_fp.have = 0; s_half_fp.raw = 0; s_half_fp.stem[0] = '\0';
    if (s_api->dir_list(s_half_path, half_file_cb, &s_half_fp) < 0 || !s_half_fp.have) {
        half_log("[half] raw probe: no files in ");
        half_log(s_half_path);
        half_log("\n");
        return -1;
    }
    s_half_raw = s_half_fp.raw ? 1 : 0;

    /* 顺手把上一张的宽高也从文件头里读出来：这样刚打开半格就能判断生不生效，
     * 不用为了看一眼状态先拍一张测试图（那张会被算成第 1 格，正式拍就从第 2 格开始了）。
     * 读的是卡上最新那张的规格，不是相机当前设置——设置改了仍然要拍一张才更新。 */
    {
        char     jp[96];
        uint32_t q = 0u;
        jp[0] = '\0';
        wm_str_app(jp, &q, (uint32_t)sizeof(jp), s_half_path);
        wm_str_app(jp, &q, (uint32_t)sizeof(jp), "\\");
        wm_str_app(jp, &q, (uint32_t)sizeof(jp), s_half_fp.stem);
        wm_str_app(jp, &q, (uint32_t)sizeof(jp), ".JPG");
        uint32_t jw = 0u, jh = 0u;
        if (half_jpeg_dims(jp, &jw, &jh) == 0 && jw >= 1024u && jh >= 512u) {
            s_half_last_w = jw;
            s_half_last_h = jh;
            s_half_why    = 0u;
        }
    }

    char     b[96];
    uint32_t q = 0u;
    b[0] = '\0';
    wm_str_app(b, &q, (uint32_t)sizeof(b), "[half] raw probe dir=");
    wm_str_app(b, &q, (uint32_t)sizeof(b), s_half_dp.name);
    wm_str_app(b, &q, (uint32_t)sizeof(b), " stem=");
    wm_str_app(b, &q, (uint32_t)sizeof(b), s_half_fp.stem);
    wm_str_app(b, &q, (uint32_t)sizeof(b), s_half_fp.raw ? " raw=1\n" : " raw=0\n");
    half_log(b);
    return 0;
}

/* 开机时 config-ready 来得比卡挂载还早（实测 t≈3s 时 A:\DCIM 还列不出来）：
 * 探针读不到规格，界面就一直停在"待确认"，第一对的基线也没记上——
 * 于是第一张被当成测试图占掉 1 格，成片再把它覆盖掉。
 * 这里每 800ms 重试一次，卡一挂上就把规格和基线补齐。 */
static uint8_t s_boot_probe_left = 0u;

static void wm_half_boot_job(void *ctx) {
    (void)ctx;
    if (s_deinit || !s_api || !s_half_mode) return;
    if (half_probe_raw() == 0) {
        half_base_job(0);
        half_log("[half] boot probe ok\n");
        return;
    }
    if (s_boot_probe_left && s_api->sched_post_deferred) {
        s_boot_probe_left--;
        (void)s_api->sched_post_deferred(800u, S5_SCHED_PRIO_LOW, wm_half_boot_job, 0);
    }
}


/* ==========================================================================
 * 拍完自动处理第 1 格
 * 做法：把拼好的成片整份写进第 1 格那个编号里（覆盖，不删文件）。
 * 为什么不删：相机的回放索引里第 1 格这个编号还在，文件被我们在外面删掉以后，
 * 往左翻就会停在"无法查看"上；把内容换掉，编号还在、图也是成片，两边都干净。
 * 碰文件系统必须避开照片回调：回调期间持 fs_io_lock，在里面再调文件系统会自己等
 * 自己，相机直接死机。所以做成延迟任务——拍第 2 格时排一个 2.5 秒后的低优先级任务。
 * 六道保险全过才动手，任何一条不成立就跳过（宁可留着，也绝不碰错别人的照片）：
 *   1) 半格还开着、当前没有在拍新的一对；
 *   2) 相机不在回放 / 自动回看里（回放列表是进入回放那一刻扫出来的）；
 *   3) 次新那张的编号正好是基线 + 1（基线 = 拍第 1 格那一刻卡上最新那张的编号）；
 *   4) 最新那张的编号正好是基线 + 2（说明第 2 格已经写完盘）；
 *   5) 最新那张明显比次新那张大（第 2 格是两幅画面，第 1 格只有一幅）；
 *   6) 成片末尾是 JPEG 的 EOI（确认整份写完了，才不会拷出半张坏图）。
 * ========================================================================== */

typedef struct {
    char     name[2][S5_DIR_NAME_MAX];
    uint32_t len[2];
    uint32_t num[2];
    uint64_t size[2];
    uint8_t  have;
} HalfTop2;

static HalfTop2 s_half_top2;

/* 按编号定向找一对：want[0] = 第 1 格，want[1] = 第 2 格（成片）。
 * 连着拍的时候，卡上最新两张早就是后面那一对了——靠"最新两张"认对会认错，
 * 所以改成按基线编号直接找，不管卡上现在最新的是哪张。 */
typedef struct {
    uint32_t want[2];
    char     name[2][S5_DIR_NAME_MAX];
    uint32_t len[2];
    uint64_t size[2];
    uint8_t  have[2];
} HalfPairScan;

static HalfPairScan s_half_pair;
static char     s_half_del_path[96];   /* 第 1 格：要被成片覆盖的那张 */
static char     s_half_src_path[96];   /* 第 2 格：拼好的成片，拷贝源 */
#define HALF_COPY_BUF  131072u         /* 拷贝缓冲 128 KiB：放托管堆，栈只有 1 KiB */

/* 取文件名主干末尾那段数字：P1227523 -> 7523；没有数字返回 0 */
static uint32_t half_stem_num(const char *name, uint32_t len) {
    uint32_t i = len;
    while (i > 0u && name[i - 1u] >= '0' && name[i - 1u] <= '9') i--;
    if (i == len) return 0u;
    if ((len - i) > 9u) return 0u;
    uint32_t v = 0u;
    for (uint32_t k = i; k < len; ++k) v = v * 10u + (uint32_t)(name[k] - '0');
    return v;
}

static int half_top2_cb(const S5DirEntry *e, void *ctx) {
    HalfTop2 *t = (HalfTop2 *)ctx;
    if (!e || !t) return 0;
    if ((e->attr & S5_DIR_ATTR_DIR) != 0u) return 1;
    const uint32_t n = half_name_len(e->name);
    if (n == 0u || n >= S5_DIR_NAME_MAX) return 1;
    uint32_t dot = n;
    for (uint32_t i = 0u; i < n; ++i) if (e->name[i] == '.') dot = i;
    if (dot == 0u || dot + 4u != n) return 1;              /* 只认 8.3 */
    const char *x = &e->name[dot + 1u];
    if (!((x[0] == 'J' || x[0] == 'j') && (x[1] == 'P' || x[1] == 'p') &&
          (x[2] == 'G' || x[2] == 'g'))) return 1;         /* 只认 JPG */
    const uint32_t num = half_stem_num(e->name, dot);
    if (num == 0u) return 1;
    if (t->have >= 1u && num == t->num[0]) return 1;
    if (t->have >= 2u && num == t->num[1]) return 1;
    if (t->have == 0u || num > t->num[0]) {
        if (t->have >= 1u) {                               /* 旧的第一名降到第二名 */
            for (uint32_t i = 0u; i < t->len[0]; ++i) t->name[1][i] = t->name[0][i];
            t->name[1][t->len[0]] = '\0';
            t->len[1]  = t->len[0];
            t->num[1]  = t->num[0];
            t->size[1] = t->size[0];
        }
        for (uint32_t i = 0u; i < n; ++i) t->name[0][i] = e->name[i];
        t->name[0][n] = '\0';
        t->len[0]  = n;
        t->num[0]  = num;
        t->size[0] = e->size;
        if (t->have < 2u) t->have++;
    } else if (t->have == 1u || num > t->num[1]) {
        for (uint32_t i = 0u; i < n; ++i) t->name[1][i] = e->name[i];
        t->name[1][n] = '\0';
        t->len[1]  = n;
        t->num[1]  = num;
        t->size[1] = e->size;
        if (t->have < 2u) t->have++;
    }
    return 1;
}

/* 扫 A:\DCIM 里编号最大的子目录，把它里面编号最大的两张 JPG 记进 s_half_top2 */
static int half_scan_top2(void) {
    if (!s_api || !s_api->dir_list) return -1;
    s_half_dp.len = 0u; s_half_dp.have = 0; s_half_dp.name[0] = '\0';
    if (s_api->dir_list("A:\\DCIM", half_dir_cb, &s_half_dp) < 0 || !s_half_dp.have) return -1;
    uint32_t p = 0u;
    s_half_path[0] = '\0';
    wm_str_app(s_half_path, &p, (uint32_t)sizeof(s_half_path), "A:\\DCIM\\");
    wm_str_app(s_half_path, &p, (uint32_t)sizeof(s_half_path), s_half_dp.name);
    s_half_top2.have = 0u;
    if (s_api->dir_list(s_half_path, half_top2_cb, &s_half_top2) < 0 || !s_half_top2.have) return -1;
    return 0;
}

static int half_pair_cb(const S5DirEntry *e, void *ctx) {
    HalfPairScan *t = (HalfPairScan *)ctx;
    if (!e || !t) return 0;
    if ((e->attr & S5_DIR_ATTR_DIR) != 0u) return 1;
    const uint32_t n = half_name_len(e->name);
    if (n == 0u || n >= S5_DIR_NAME_MAX) return 1;
    uint32_t dot = n;
    for (uint32_t i = 0u; i < n; ++i) if (e->name[i] == '.') dot = i;
    if (dot == 0u || dot + 4u != n) return 1;              /* 只认 8.3 */
    const char *x = &e->name[dot + 1u];
    if (!((x[0] == 'J' || x[0] == 'j') && (x[1] == 'P' || x[1] == 'p') &&
          (x[2] == 'G' || x[2] == 'g'))) return 1;         /* 只认 JPG */
    const uint32_t num = half_stem_num(e->name, dot);
    if (num == 0u) return 1;
    for (uint32_t k = 0u; k < 2u; ++k) {
        if (num != t->want[k] || t->have[k]) continue;
        for (uint32_t i = 0u; i < n; ++i) t->name[k][i] = e->name[i];
        t->name[k][n] = '\0';
        t->len[k]  = n;
        t->size[k] = e->size;
        t->have[k] = 1u;
    }
    return 1;
}

/* 找 base+1（第 1 格）和 base+2（第 2 格）这两张；找到哪张算哪张 */
static int half_scan_pair(uint32_t base) {
    if (!s_api || !s_api->dir_list) return -1;
    s_half_dp.len = 0u; s_half_dp.have = 0; s_half_dp.name[0] = '\0';
    if (s_api->dir_list("A:\\DCIM", half_dir_cb, &s_half_dp) < 0 || !s_half_dp.have) return -1;
    uint32_t p = 0u;
    s_half_path[0] = '\0';
    wm_str_app(s_half_path, &p, (uint32_t)sizeof(s_half_path), "A:\\DCIM\\");
    wm_str_app(s_half_path, &p, (uint32_t)sizeof(s_half_path), s_half_dp.name);
    s_half_pair.want[0] = base + 1u;
    s_half_pair.want[1] = base + 2u;
    s_half_pair.have[0] = 0u;
    s_half_pair.have[1] = 0u;
    if (s_api->dir_list(s_half_path, half_pair_cb, &s_half_pair) < 0) return -1;
    return 0;
}

/* 拍第 1 格那一刻排的任务：记下卡上最新一张的编号当基线 */
static void half_base_job(void *ctx) {
    (void)ctx;
    if (s_deinit || !s_api || !s_api->dir_list) return;
    /* 正在拍一对的时候不能记基线：那时候"最新那张"是这一对的第 1 格，
     * 记下来下一对就全错位了。等这一对拍完再记。 */
    if (s_half_pend || s_half_in_shot) {
        if (s_half_base_try < 8u && s_api->sched_post_deferred) {
            s_half_base_try++;
            (void)s_api->sched_post_deferred(1000u, S5_SCHED_PRIO_LOW, half_base_job, 0);
        }
        return;
    }
    s_half_base_try = 0u;
    if (half_scan_top2() != 0) { s_half_base_ok = 0u; return; }
    s_half_base_num = s_half_top2.num[0];
    s_half_base_ok  = 1u;
}

/* 成片是不是已经完整写完盘：文件末尾这一段里必须能找到 JPEG 的 EOI (FF D9)。
 * 不能只看最后两个字节——松下写出来的 JPEG 在 EOI 后面还跟着三百多字节的尾巴，
 * 上一版就是死在这里（"最后两字节是 FF D9"永远不成立，于是每次都跳过）。
 * 扫描范围有限，熵编码数据里 FF 只会跟 00 或标记，不会出现 FF D9，所以不会误判。 */
#define HALF_EOI_SCAN  4096u

static int half_jpeg_complete(const char *path, uint64_t size) {
    if (!s_api || !s_api->file_open || !s_api->file_seek || !s_api->file_read ||
        !s_api->file_close || !s_api->heap_alloc || !s_api->heap_free) return 0;
    if (size < 8u || size > 0x7FFFFFFFu) return 0;
    const uint32_t n = (size > (uint64_t)HALF_EOI_SCAN) ? HALF_EOI_SCAN : (uint32_t)size;
    uint8_t *buf = (uint8_t *)s_api->heap_alloc(n, 64u);
    if (!buf) return 0;
    uint32_t fd = 0u;
    int ok = 0;
    if (s_api->file_open(path, S5_FOPEN_READ, &fd) == 0) {
        if (s_api->file_seek(fd, (int32_t)(size - (uint64_t)n), S5_SEEK_SET) == 0) {
            const uint32_t got = s_api->file_read(fd, buf, n);
            for (uint32_t i = 0u; i + 1u < got; ++i) {
                if (buf[i] == 0xFFu && buf[i + 1u] == 0xD9u) { ok = 1; break; }
            }
        }
        s_api->file_close(fd);
    }
    s_api->heap_free(buf);
    return ok;
}

/* 把 src 整份写进 dst（覆盖），写完再核对总字节数。
 * 调用方保证 src 不比 dst 小（或者已经先把 dst 删掉），这样即使固件的"写打开"
 * 不截断旧文件，也不会留下旧内容的尾巴。 */
static int half_copy_file(const char *src, const char *dst, uint64_t expect) {
    if (!s_api || !s_api->file_open || !s_api->file_read || !s_api->file_write ||
        !s_api->file_close || !s_api->heap_alloc || !s_api->heap_free) return -1;
    uint32_t fsrc = 0u, fdst = 0u;
    if (s_api->file_open(src, S5_FOPEN_READ, &fsrc) != 0) return -1;
    if (s_api->file_open(dst, S5_FOPEN_WRITE, &fdst) != 0) {
        s_api->file_close(fsrc);
        return -1;
    }
    uint8_t *buf = (uint8_t *)s_api->heap_alloc(HALF_COPY_BUF, 64u);
    if (!buf) { s_api->file_close(fsrc); s_api->file_close(fdst); return -1; }
    int      rc    = 0;
    uint64_t total = 0u;
    for (;;) {
        const uint32_t got = s_api->file_read(fsrc, buf, HALF_COPY_BUF);
        if (got == 0u) break;
        if (s_api->file_write(fdst, buf, got) != 0) { rc = -1; break; }
        total += (uint64_t)got;
    }
    s_api->heap_free(buf);
    s_api->file_close(fsrc);
    s_api->file_close(fdst);
    if (rc == 0 && total != expect) rc = -1;   /* 读少了：写出来的不是完整的一份 */
    return rc;
}

/* 相机此刻是不是停在回放 / 自动回看 / 过渡画面里？
 * 相机的回放列表是进入回放那一刻扫出来的：列表里还在的文件被我们删掉，往左翻就会停在
 * "无法查看"上。所以回放期间一律不删，等屏幕回到取景或菜单里再删。 */
static int half_screen_blocks_delete(void) {
    if (!s_api) return 0;
    if (s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, key_get_screen_state) +
                                        sizeof(s_api->key_get_screen_state))) return 0;
    if (!s_api->key_get_screen_state) return 0;   /* 旧核心读不到屏幕状态：保持原行为，不拦 */
    S5ScreenState st;
    st.scope_mask = 0u; st.screen_id = 0u; st.disp_mode = 0u; st.is_live_shooting = 0u;
    const uint32_t scope = s_api->key_get_screen_state(&st);
    if (scope == S5_KEY_SCOPE_PLAYBACK || scope == S5_KEY_SCOPE_OTHER) return 1;
    if (st.disp_mode == 2u) return 1;             /* 2 = 回放 / 自动回看 */
    if (!st.is_live_shooting && scope != S5_KEY_SCOPE_MENU) return 1;
    return 0;
}

/* 现在不能删（屏幕在回放里 / 正在拍）：过一会儿再看一眼；等太久就放弃这一轮，
 * 留给下一次拍摄或开菜单时再触发。 */
static void half_clean_defer(void) {
    s_half_clean_wait = 1u;
    if (!s_api || !s_api->sched_post_deferred) return;
    if (s_half_clean_hold >= HALF_CLEAN_HOLD_MAX) {
        half_log("[half] clean deferred: playback\n");
        return;                                   /* 链断了，下次拍摄/开菜单时再排 */
    }
    s_half_clean_hold++;
    s_half_clean_chain = 1u;
    (void)s_api->sched_post_deferred(HALF_CLEAN_HOLD_MS, S5_SCHED_PRIO_LOW, half_clean_job, 0);
}

/* 拍完第 2 格排的任务：等它写完盘，把第 1 格那张删掉 */
#define HALF_QUEUE_MAX  4u      /* 一次任务最多连着处理几对（连着拍的时候不止一对在等） */

static void half_clean_job(void *ctx) {
    (void)ctx;
    if (s_deinit || !s_api || !s_api->dir_list || !s_api->file_unlink) return;
    s_half_clean_chain = 0u;                      /* 我已经在跑了，队列里不再有我 */
    if (!s_half_clean || !s_half_mode || !s_half_base_ok) {
        s_half_clean_try = 0u; s_half_clean_hold = 0u; s_half_clean_wait = 0u;
        return;
    }
    if (s_half_pend || s_half_in_shot) {          /* 正在拍新的一对：等这一张忙完 */
        half_clean_defer();
        return;
    }
    if (half_screen_blocks_delete()) {            /* 相机停在回放/自动回看里：先不动 */
        half_clean_defer();
        return;
    }
    s_half_clean_hold = 0u;

    /* 按基线编号一对一对地处理：连着拍的时候，卡上最新两张早就是后面那一对了，
     * 靠"最新两张"认对会认错（上一版连着拍失效就栽在这儿）。 */
    for (uint32_t round = 0u; round < HALF_QUEUE_MAX; ++round) {
        const uint32_t want_new = s_half_base_num + 2u;   /* 第 2 格（成片）的编号 */

        if (half_scan_pair(s_half_base_num) != 0) {
            if (s_half_clean_try < HALF_CLEAN_RETRY_MAX) {
                s_half_clean_try++;
                s_half_clean_chain = 1u;
                (void)s_api->sched_post_deferred(1000u, S5_SCHED_PRIO_LOW, half_clean_job, 0);
                return;
            }
            s_half_clean_try  = 0u;
            s_half_clean_wait = 0u;
            s_half_clean_skip++;
            half_log("[half] clean skipped: card unreadable\n");
            (void)s_api->sched_post_deferred(0u, S5_SCHED_PRIO_LOW, half_base_job, 0);
            return;
        }

        if (!s_half_pair.have[0] || !s_half_pair.have[1]) {
            /* 这一对还没拍完，或者根本没有：不是错误，等下一次拍摄再排任务 */
            s_half_clean_try  = 0u;
            s_half_clean_wait = 0u;
            return;
        }

        const uint64_t sz_old = s_half_pair.size[0];
        const uint64_t sz_new = s_half_pair.size[1];

        /* 第 2 格是两幅画面，不该比第 1 格一幅还小；不像一对说明基线已经不可信，重记 */
        if (sz_new * 10u < sz_old * 9u) {
            s_half_clean_try  = 0u;
            s_half_clean_wait = 0u;
            s_half_clean_skip++;
            half_log("[half] clean skipped: size\n");
            (void)s_api->sched_post_deferred(0u, S5_SCHED_PRIO_LOW, half_base_job, 0);
            return;
        }

        /* 不删文件，而是把成片整份写进第 1 格那个编号里：
         * 相机的回放索引里第 1 格这个编号还在，文件没了往左翻就停在"无法查看"上；
         * 把内容换掉，编号还在、图也是成片，两边都干净。 */
        uint32_t p = 0u;
        s_half_src_path[0] = '\0';
        wm_str_app(s_half_src_path, &p, (uint32_t)sizeof(s_half_src_path), s_half_path);
        wm_str_app(s_half_src_path, &p, (uint32_t)sizeof(s_half_src_path), "\\");
        wm_str_app(s_half_src_path, &p, (uint32_t)sizeof(s_half_src_path), s_half_pair.name[1]);
        p = 0u;
        s_half_del_path[0] = '\0';
        wm_str_app(s_half_del_path, &p, (uint32_t)sizeof(s_half_del_path), s_half_path);
        wm_str_app(s_half_del_path, &p, (uint32_t)sizeof(s_half_del_path), "\\");
        wm_str_app(s_half_del_path, &p, (uint32_t)sizeof(s_half_del_path), s_half_pair.name[0]);

        /* 成片必须已经完整写完盘（末尾 4 KB 里找得到 JPEG 的 EOI），否则宁可再等等 */
        if (!half_jpeg_complete(s_half_src_path, sz_new)) {
            if (s_half_clean_try < HALF_CLEAN_RETRY_MAX) {
                s_half_clean_try++;
                s_half_clean_chain = 1u;
                (void)s_api->sched_post_deferred(1000u, S5_SCHED_PRIO_LOW, half_clean_job, 0);
                return;
            }
            s_half_clean_try  = 0u;
            s_half_clean_wait = 0u;
            s_half_clean_skip++;
            s_half_base_num   = want_new;          /* 这一对放弃，接着处理后面排队的那几对 */
            half_log("[half] clean skipped: composite not complete\n");
            continue;
        }

        /* 成片比第 1 格小的时候，原地覆盖会留下旧文件的尾巴：先删再写，保证是完整的一份 */
        if (sz_new < sz_old) (void)s_api->file_unlink(s_half_del_path);

        const int rc = half_copy_file(s_half_src_path, s_half_del_path, sz_new);
        s_half_clean_try = 0u;
        if (rc != 0) {
            s_half_clean_wait = 0u;
            s_half_clean_skip++;
            s_half_base_num   = want_new;
            half_log("[half] replace failed\n");
            continue;
        }
        s_half_clean_del++;
        s_half_base_num = want_new;                /* 下一对的基线 = 第 2 格 */
        s_half_base_ok  = 1u;
        half_log("[half] first frame replaced\n");
    }

    /* 队列还没清完：接着排一次 */
    s_half_clean_wait  = 1u;
    s_half_clean_chain = 1u;
    (void)s_api->sched_post_deferred(500u, S5_SCHED_PRIO_LOW, half_clean_job, 0);
}

/* 水印或半格任一开启，照片回调都要挂在效果链上 */
static void wm_half_apply_active(void) {
    if (!s_api || !s_api->photo_set_active) return;
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE)
        (void)s_api->photo_set_active(s_photo_h, (s_enabled || s_half_mode) ? 1 : 0);
}

/* 取景框线：两条竖线标出中心半幅（左右各 1/4 处）。只在实时取景里画。 */
/* 画幅名（给状态行和 HUD 用） */
static const char *half_aspect_name(uint32_t w, uint32_t h) {
    if (w == 0u || h == 0u) return "?";
    const uint32_t r = (w * 100u) / h;            /* 宽高比 ×100 */
    if (r >= 95u  && r <= 105u) return "1:1";
    if (r >= 128u && r <= 138u) return "4:3";
    if (r >= 145u && r <= 155u) return "3:2";
    if (r >= 172u && r <= 182u) return "16:9";
    if (r >= 265u && r <= 275u) return "65:24";
    return "?";
}

/* 右边这块要回答的是"半格现在到底生不生效、不生效差在哪、怎么改"。
 * 判据和 half_gate_fail 完全一样（12MP 档 + 仅 JPG + 通道支持 + 缓存装得下），
 * 数据来自上一张实际拍出来的照片——插件读不到相机当前的设置。 */
static char s_half_spec[24];      /* 规格串，如 "12M 3:2" */

typedef struct {
    const char *title;            /* 32px：半格生效 / 半格无效 / 待确认 */
    const char *spec;             /* 32px，带框：上一张的像素数和画幅 */
    const char *why;              /* 24px：差在哪 */
    const char *fix;              /* 24px：怎么改 */
    uint8_t     col;              /* 标题颜色 */
    int         ok;
} HalfDiag;

static void half_diag(HalfDiag *d) {
    uint32_t p = 0u;
    s_half_spec[0] = '\0';
    const int have = (s_half_last_w != 0u && s_half_last_h != 0u) ? 1 : 0;
    if (have) {
        wm_str_app_u32(s_half_spec, &p, (uint32_t)sizeof(s_half_spec),
                       (s_half_last_w * s_half_last_h) / 1000000u);
        wm_str_app(s_half_spec, &p, (uint32_t)sizeof(s_half_spec), "M ");
        wm_str_app(s_half_spec, &p, (uint32_t)sizeof(s_half_spec),
                   half_aspect_name(s_half_last_w, s_half_last_h));
    } else {
        wm_str_app(s_half_spec, &p, (uint32_t)sizeof(s_half_spec), "-");
    }

    d->spec = s_half_spec;
    d->ok   = 0;
    d->col  = (uint8_t)S5_UI_COL_MUTED;
    d->title = "待确认";
    d->why   = "还没拍过";
    d->fix   = "先拍一张";
    if (!have) return;

    d->col   = (uint8_t)S5_UI_COL_RED;
    d->title = "半格无效";
    if (s_half_nomem) { d->why = "缓存装不下"; d->fix = "请重启相机"; return; }
    if (s_half_raw == 1) { d->why = "记录格式不符"; d->fix = "请设仅 JPG"; return; }
    const uint32_t px = s_half_last_w * s_half_last_h;
    if (px > HALF_MAX_PIXELS) { d->why = "图像尺寸过大"; d->fix = "请设 12M"; return; }
    if (px < HALF_MIN_PIXELS) { d->why = "图像尺寸过小"; d->fix = "请设 12M"; return; }
    if (s_half_why == 1u) { d->why = "通道不支持"; d->fix = "请用 JPG"; return; }

    d->ok    = 1;
    d->col   = (uint8_t)S5_UI_COL_AMBER;
    d->title = "半格生效";
    d->why   = "当前格式";
    d->fix   = "符合要求";
}

/* 以 cx 为中线画一行字；比 max_w 还宽就不画（宁可不写，也不压到框线上去） */
static int32_t half_text_c(int32_t cx, int32_t y, uint8_t style, uint8_t col,
                           const char *s, int32_t max_w) {
    if (!s_api || !s_api->gfx_draw_text || !s || !s[0]) return 0;
    const int32_t w = s_api->gfx_measure_text ? s_api->gfx_measure_text(style, s) : 0;
    if (w <= 0 || w > max_w) return 0;
    s_api->gfx_draw_text(cx - w / 2, y, style, col, s);
    return w;
}

/* 空心框（背景是半透明蒙版，不能"先铺后擦"，只能画四条边） */
static void half_box(int32_t x, int32_t y, int32_t w, int32_t h, int32_t t, uint32_t rgba8) {
    if (!s_api || !s_api->gfx_fill_rrect || w <= 2 * t || h <= 2 * t) return;
    s_api->gfx_fill_rrect(x, y, w, t, 0, rgba8);
    s_api->gfx_fill_rrect(x, y + h - t, w, t, 0, rgba8);
    s_api->gfx_fill_rrect(x, y, t, h, 0, rgba8);
    s_api->gfx_fill_rrect(x + w - t, y, t, h, 0, rgba8);
}

/* 装的是不是电子 L 卡口镜头（能自动对焦的那种）。
 * 手动镜头不会自动对焦，也就不会触发相机合焦那一瞬的补 swap，两侧压暗可以放心保留；
 * 自动镜头合焦时蒙版会被多画一遍（50% 叠成 75%，看起来"更黑一层"），干脆不画。 */
static int wm_lens_is_af(void) {
    return *(const volatile uint8_t *)(uintptr_t)VA_LENS_MOUNTED != 0u ? 1 : 0;
}

/* 两侧压暗蒙版：把 50% 黑拆成 20 个极细的步叠出来。
 * 这层 overlay 直接画在取景画面上、绘制前不清屏：相机在合焦那一瞬会把同一个缓冲
 * 再 swap 一次，我们的绘制函数就在同一帧里被调两遍——白框和文字画两遍没区别，
 * 但半透明整块会 50% -> 75%，肉眼就是两侧"更黑一层"。
 * 步数越细，多画一遍的落差越小；但每多一遍要多吃约 0.7ms 的帧时间。
 * 实测 8 步（16 次填充）→ 47ms/帧，20 步（40 次）→ 63ms/帧（取景掉到 15fps），
 * 所以折中在 10 步：52% -> 55%，落差 3%，帧时间仍在 50ms 左右。
 * （曾试过按"两次调用间隔 < 40ms 就整层跳过"，但相机出帧有抖动、会误判成正常帧，
 *   导致蒙版整帧消失、变成亮闪，已撤掉。） */
static void half_dim_rect(int32_t x0, int32_t y0, int32_t w, int32_t h) {
    if (!s_api || !s_api->gfx_fill_rrect || w <= 0 || h <= 0) return;
    /* 分 10 遍、每遍 7% 黑叠出 ~52%：#RRGGBBAA 里前六位是 RGB，末两位才是 alpha。
     * 为什么不一次画 0x80：相机合焦那一瞬会把同一个缓冲再 swap 一次，我们的绘制函数
     * 于是在同一帧里多画一遍——半透明整块会从 50% 叠成 75%，肉眼就是两侧"暗一下"。
     * 不能改用不透明像素：实测细条纹渲染宽度只有标称的 0.43 倍，最多铺到 21%，
     * 用户实测就是"两侧完全没压暗"。 */
    for (int32_t i = 0; i < 10; i++)
        s_api->gfx_fill_rrect(x0, y0, w, h, 0, 0x00000012u);
}

/* ============================================================================
 * 取景预览：水印按成片同一套版式画在取景器里，拍照前就能看到位置和样式
 * ============================================================================
 * 插件 ABI 只有矩形和文字，没有图像 blit；核心这次加了"一次画 n 个同色矩形"的批量
 * 接口（gfx_fill_rects）。预览因此量化成 ≤24 个颜色桶：每个桶一次批量绘制，行内同桶
 * 像素并成一段（RLE）。几何全部走 wm_layout_build + 与成片相同的采样映射（竖拍时
 * Xd = 行、Yd = 宽-1-列），所以预览和成片是同一套坐标，不会"预览在这、成片在那"。
 *
 * 重建只在版式签名变化时做一次（换图标 / 换方向 / 换屏幕尺寸…），平时每帧只是按桶重放。
 * 缓冲区全部放静态区：插件栈必须 < 1 KiB，HUD 回调里不能开大数组。 */
#define WM_PV_MAX_RUNS     768u
#define WM_PV_MAX_BUCKETS  24u
#define WM_PV_MAX_RECT     256u   /* 与核心 S5_GFX_RECT_BATCH_MAX 一致 */
#define WM_PV_SAMPLES      256u
#define WM_PV_NOBUCKET     0xFFu
#define WM_PV_MIN_ALPHA    10u    /* 淡到这个程度以下直接不画，免得整幅预览都是噪点 */

static int16_t  s_pv_runs[4u * WM_PV_MAX_RUNS];      /* 每段 4 个 int16：x, y, w, h */
static int16_t  s_pv_tmp[4u * WM_PV_MAX_RUNS];
static uint8_t  s_pv_runb[WM_PV_MAX_RUNS];
static uint32_t s_pv_nrun = 0u;
static uint32_t s_pv_nb   = 0u;
static uint32_t s_pv_col[WM_PV_MAX_BUCKETS];         /* 0xRRGGBBAA */
static uint16_t s_pv_first[WM_PV_MAX_BUCKETS];
static uint16_t s_pv_cnt[WM_PV_MAX_BUCKETS];
static uint32_t s_pv_fill[WM_PV_MAX_BUCKETS];
static uint8_t  s_pv_ready = 0u;
static uint8_t  s_pv_log_left = 8u;
static uint32_t s_pv_builds = 0u;

static uint8_t  s_pv_samp[WM_PV_SAMPLES * 4u];       /* 建调色板用的采样点 (r,g,b,a) */
static uint32_t s_pv_cent[WM_PV_MAX_BUCKETS * 4u];
static uint32_t s_pv_acc[WM_PV_MAX_BUCKETS * 4u];
static uint32_t s_pv_nacc[WM_PV_MAX_BUCKETS];

typedef struct {
    int32_t x0, y0, x1, y1;                          /* 屏幕包围盒（含端点） */
} WmPvBox;

static int wm_pv_have_api(void) {
    return s_api && s_api->gfx_fill_rects &&
           s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, gfx_fill_rects) +
                                            sizeof(s_api->gfx_fill_rects));
}

/* 水印矩形（显示空间）-> 屏幕包围盒。竖拍时显示空间的 X 是屏幕的行、Y 是"宽-1-列"，
 * 与 wm_stamp_rotated 的映射一致。 */
static void wm_pv_box(const WmGeom *g, uint32_t ori, int32_t ix0, int32_t iy0,
                      uint32_t iw, int32_t surf_w, int32_t surf_h,
                      WmPvBox *bx) {
    if (ori == 0u) {
        bx->x0 = ix0 + (int32_t)g->ox;
        bx->y0 = iy0 + (int32_t)g->oy;
        bx->x1 = bx->x0 + (int32_t)g->tw - 1;
        bx->y1 = bx->y0 + (int32_t)g->th - 1;
    } else {
        bx->y0 = iy0 + (int32_t)g->ox;
        bx->y1 = bx->y0 + (int32_t)g->tw - 1;
        bx->x1 = ix0 + (int32_t)iw - 1 - (int32_t)g->oy;
        bx->x0 = bx->x1 - (int32_t)g->th + 1;
    }
    if (bx->x0 < 0) bx->x0 = 0;
    if (bx->y0 < 0) bx->y0 = 0;
    if (bx->x1 > surf_w - 1) bx->x1 = surf_w - 1;
    if (bx->y1 > surf_h - 1) bx->y1 = surf_h - 1;
}

/* 屏幕像素 -> 素材采样。返回 alpha(0..255)；不在水印矩形内返回 0。 */
static uint32_t wm_pv_px(const WmGeom *g, const uint8_t *a8, const uint8_t *rgb,
                         uint32_t sw, uint32_t sh, uint32_t ori, uint32_t op,
                         int32_t ix0, int32_t iy0, uint32_t iw,
                         int32_t px, int32_t py,
                         uint32_t *r, uint32_t *gg, uint32_t *b) {
    uint32_t Xd, Yd;
    if (ori == 0u) { Xd = (uint32_t)(px - ix0); Yd = (uint32_t)(py - iy0); }
    else           { Xd = (uint32_t)(py - iy0); Yd = (uint32_t)(ix0 + (int32_t)iw - 1 - px); }
    if (Xd < g->ox || Xd >= g->ox + g->tw || Yd < g->oy || Yd >= g->oy + g->th) return 0u;
    const uint32_t a = wm_sample(a8, rgb, sw, sh,
                                 (Xd - g->ox) * g->step_x, (Yd - g->oy) * g->step_y,
                                 r, gg, b);
    return (a * op) / 100u;
}

static uint32_t wm_pv_dist(const uint32_t *c, uint32_t r, uint32_t g, uint32_t b, uint32_t a) {
    const uint32_t dr = (c[0] > r) ? c[0] - r : r - c[0];
    const uint32_t dg = (c[1] > g) ? c[1] - g : g - c[1];
    const uint32_t db = (c[2] > b) ? c[2] - b : b - c[2];
    const uint32_t da = (c[3] > a) ? c[3] - a : a - c[3];
    return dr * dr + dg * dg + db * db + da * da;
}

static uint32_t wm_pv_nearest(uint32_t nb, uint32_t r, uint32_t g, uint32_t b, uint32_t a) {
    uint32_t best = 0u, bestd = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < nb; ++i) {
        const uint32_t d = wm_pv_dist(&s_pv_cent[i * 4u], r, g, b, a);
        if (d < bestd) { bestd = d; best = i; }
    }
    return best;
}

/* 调色板：最远点初始化 + 6 轮 k-means（整数欧氏距离，颜色和 alpha 一起聚）。
 * 桶数固定 ≤24 —— 每帧最多 24 次批量绘制，再多就要拖 HUD 的帧。 */
static uint32_t wm_pv_kmeans(uint32_t ns) {
    if (ns == 0u) return 0u;
    const uint32_t nb = (ns < WM_PV_MAX_BUCKETS) ? ns : WM_PV_MAX_BUCKETS;

    for (uint32_t j = 0u; j < 4u; ++j) s_pv_cent[j] = s_pv_samp[j];
    for (uint32_t k = 1u; k < nb; ++k) {
        uint32_t best = 0u, bestd = 0u;
        for (uint32_t i = 0u; i < ns; ++i) {
            const uint8_t *p = &s_pv_samp[i * 4u];
            uint32_t dmin = 0xFFFFFFFFu;
            for (uint32_t j = 0u; j < k; ++j) {
                const uint32_t d = wm_pv_dist(&s_pv_cent[j * 4u], p[0], p[1], p[2], p[3]);
                if (d < dmin) dmin = d;
            }
            if (dmin > bestd) { bestd = dmin; best = i; }
        }
        const uint8_t *p = &s_pv_samp[best * 4u];
        for (uint32_t j = 0u; j < 4u; ++j) s_pv_cent[k * 4u + j] = p[j];
    }

    for (uint32_t it = 0u; it < 6u; ++it) {
        for (uint32_t i = 0u; i < nb; ++i) {
            for (uint32_t j = 0u; j < 4u; ++j) s_pv_acc[i * 4u + j] = 0u;
            s_pv_nacc[i] = 0u;
        }
        for (uint32_t i = 0u; i < ns; ++i) {
            const uint8_t *p = &s_pv_samp[i * 4u];
            const uint32_t b = wm_pv_nearest(nb, p[0], p[1], p[2], p[3]);
            for (uint32_t j = 0u; j < 4u; ++j) s_pv_acc[b * 4u + j] += p[j];
            s_pv_nacc[b]++;
        }
        for (uint32_t i = 0u; i < nb; ++i) {
            if (!s_pv_nacc[i]) continue;            /* 空桶保持原值 */
            for (uint32_t j = 0u; j < 4u; ++j)
                s_pv_cent[i * 4u + j] = s_pv_acc[i * 4u + j] / s_pv_nacc[i];
        }
    }
    return nb;
}

/* 采样建调色板：按 stride 隔点取，最多 WM_PV_SAMPLES 个。 */
static uint32_t wm_pv_collect(const WmGeom *g, const uint8_t *asset, uint32_t sw, uint32_t sh,
                              uint32_t ori, uint32_t op, int32_t ix0, int32_t iy0,
                              uint32_t iw, int32_t surf_w, int32_t surf_h,
                              uint32_t ns, uint32_t stride) {
    const uint8_t *a8 = asset, *rgb = asset + (sw * sh);
    WmPvBox bx;
    wm_pv_box(g, ori, ix0, iy0, iw, surf_w, surf_h, &bx);
    if (bx.x1 < bx.x0 || bx.y1 < bx.y0) return ns;
    const uint32_t w = (uint32_t)(bx.x1 - bx.x0 + 1);
    const uint32_t h = (uint32_t)(bx.y1 - bx.y0 + 1);
    for (uint32_t y = 0u; y < h; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            if (((y * w + x) % stride) != 0u) continue;
            if (ns >= WM_PV_SAMPLES) return ns;
            uint32_t r, gg, b;
            const uint32_t a = wm_pv_px(g, a8, rgb, sw, sh, ori, op, ix0, iy0, iw,
                                        bx.x0 + (int32_t)x, bx.y0 + (int32_t)y, &r, &gg, &b);
            if (a < WM_PV_MIN_ALPHA) continue;
            s_pv_samp[ns * 4u + 0u] = (uint8_t)r;
            s_pv_samp[ns * 4u + 1u] = (uint8_t)gg;
            s_pv_samp[ns * 4u + 2u] = (uint8_t)b;
            s_pv_samp[ns * 4u + 3u] = (uint8_t)a;
            ns++;
        }
    }
    return ns;
}

static void wm_pv_push(int32_t x, int32_t y, uint32_t w, uint32_t h, uint32_t b) {
    if (w == 0u || h == 0u || b >= WM_PV_MAX_BUCKETS) return;
    if (s_pv_nrun >= WM_PV_MAX_RUNS) return;       /* 超上限：调用方会降一档分辨率重来 */
    int16_t *r = &s_pv_tmp[s_pv_nrun * 4u];
    r[0] = (int16_t)x; r[1] = (int16_t)y; r[2] = (int16_t)w; r[3] = (int16_t)h;
    s_pv_runb[s_pv_nrun] = (uint8_t)b;
    s_pv_nrun++;
}

/* 逐行采样并把同桶像素并成一段。scale = 每个预览像素占几块屏幕像素（段数超上限时调用方
 * 会加大它重来：照片式水印 1:1 采样能有上千段，HUD 是 30fps，段数必须封顶）。 */
static void wm_pv_emit(const WmGeom *g, const uint8_t *asset, uint32_t sw, uint32_t sh,
                       uint32_t ori, uint32_t op, int32_t ix0, int32_t iy0,
                       uint32_t iw, int32_t surf_w, int32_t surf_h, uint32_t scale) {
    const uint8_t *a8 = asset, *rgb = asset + (sw * sh);
    WmPvBox bx;
    wm_pv_box(g, ori, ix0, iy0, iw, surf_w, surf_h, &bx);
    if (bx.x1 < bx.x0 || bx.y1 < bx.y0) return;
    const uint32_t w = (uint32_t)(bx.x1 - bx.x0 + 1) / scale;
    const uint32_t h = (uint32_t)(bx.y1 - bx.y0 + 1) / scale;
    for (uint32_t y = 0u; y < h; ++y) {
        const int32_t py = bx.y0 + (int32_t)(y * scale);
        uint32_t rx = 0u, rn = 0u, rb = WM_PV_NOBUCKET;
        for (uint32_t x = 0u; x <= w; ++x) {                /* 多跑一格把最后一段收尾 */
            uint32_t b = WM_PV_NOBUCKET;
            if (x < w) {
                uint32_t r, gg, bb;
                const uint32_t a = wm_pv_px(g, a8, rgb, sw, sh, ori, op, ix0, iy0, iw,
                                            bx.x0 + (int32_t)(x * scale), py, &r, &gg, &bb);
                if (a >= WM_PV_MIN_ALPHA) b = wm_pv_nearest(s_pv_nb, r, gg, bb, a);
            }
            if (b == rb) { if (b != WM_PV_NOBUCKET) rn++; continue; }
            if (rn) wm_pv_push(bx.x0 + (int32_t)(rx * scale), py, rn * scale, scale, rb);
            rx = x; rb = b; rn = (b == WM_PV_NOBUCKET) ? 0u : 1u;
        }
    }
}

/* 版式签名：这些量里任何一个变了，预览就得重建。 */
static uint32_t wm_pv_sig(uint32_t iw, uint32_t ih) {
    uint32_t k = 0x9E3779B9u;
    k = k * 31u + (uint32_t)s_enabled;
    k = k * 31u + (uint32_t)wm_orient_of();
    k = k * 31u + (uint32_t)s_slot;
    k = k * 31u + (uint32_t)s_pos;
    k = k * 31u + (uint32_t)s_opacity;
    k = k * 31u + (uint32_t)s_text_sel;
    k = k * 31u + (uint32_t)wm_width_of_slot(s_slot);
    k = k * 31u + (uint32_t)wm_bot_dpm_of();
    k = k * 31u + (uint32_t)wm_text_hpm_of();
    k = k * 31u + (uint32_t)wm_text_lpm_of();
    k = k * 31u + (uint32_t)(uintptr_t)s_asset;
    k = k * 31u + s_asset_w;
    k = k * 31u + s_asset_h;
    k = k * 31u + (uint32_t)(uintptr_t)s_tasset;
    k = k * 31u + s_tasset_w;
    k = k * 31u + s_tasset_h;
    k = k * 31u + iw;
    k = k * 31u + ih;
    return k;
}

/* 按版式把预览重建一遍（只在签名变化时调用）。 */
static void wm_pv_build(int32_t surf_w, int32_t surf_h, int32_t ix0, int32_t iy0,
                        uint32_t iw, uint32_t ih) {
    s_pv_ready = 0u;
    s_pv_nrun  = 0u;
    s_pv_nb    = 0u;
    if (!wm_pv_have_api()) return;
    if (!s_enabled || !s_preview || s_half_mode) return;
    if (s_load_state != WM_LOAD_OK || !s_asset) return;
    if (iw < 64u || ih < 32u) return;

    const uint32_t ori = (uint32_t)wm_orient_of();
    const uint32_t op  = (uint32_t)s_opacity;
    WmLayout lay;
    if (!wm_layout_build((ori == 0u) ? iw : ih, (ori == 0u) ? ih : iw, ori, &lay)) return;

    const uint32_t px_icon = lay.icon.tw * lay.icon.th;
    const uint32_t px_text = (lay.has_text && s_tasset) ? (lay.text.tw * lay.text.th) : 0u;
    const uint32_t total   = px_icon + px_text;
    if (total == 0u) return;
    uint32_t stride = total / WM_PV_SAMPLES;
    if (stride == 0u) stride = 1u;

    /* 1) 采样 -> 调色板 */
    uint32_t ns = wm_pv_collect(&lay.icon, s_asset, s_asset_w, s_asset_h, ori, op,
                                ix0, iy0, iw, surf_w, surf_h, 0u, stride);
    if (px_text)
        ns = wm_pv_collect(&lay.text, s_tasset, s_tasset_w, s_tasset_h, ori, op,
                           ix0, iy0, iw, surf_w, surf_h, ns, stride);
    s_pv_nb = wm_pv_kmeans(ns);
    if (s_pv_nb == 0u) return;
    for (uint32_t i = 0u; i < s_pv_nb; ++i)
        s_pv_col[i] = (s_pv_cent[i * 4u + 0u] << 24) | (s_pv_cent[i * 4u + 1u] << 16) |
                      (s_pv_cent[i * 4u + 2u] <<  8) |  s_pv_cent[i * 4u + 3u];

    /* 2) 逐行采样 + 并段。段数顶到上限就整幅降一档分辨率重来（1x1 -> 2x2 -> 4x4 像素一块），
     *    位置和尺寸不变，只是变粗一点；4x4 还超就只能截断，那种水印本来就看不清。 */
    for (uint32_t scale = 1u; scale <= 4u; ++scale) {
        s_pv_nrun = 0u;
        wm_pv_emit(&lay.icon, s_asset, s_asset_w, s_asset_h, ori, op,
                   ix0, iy0, iw, surf_w, surf_h, scale);
        if (px_text)
            wm_pv_emit(&lay.text, s_tasset, s_tasset_w, s_tasset_h, ori, op,
                       ix0, iy0, iw, surf_w, surf_h, scale);
        if (s_pv_nrun < WM_PV_MAX_RUNS) break;
    }
    if (s_pv_nrun == 0u) return;

    /* 3) 按桶计数排序：同桶的段挨在一起，每帧每个桶一次批量绘制 */
    for (uint32_t i = 0u; i < s_pv_nb; ++i) s_pv_cnt[i] = 0u;
    for (uint32_t i = 0u; i < s_pv_nrun; ++i) s_pv_cnt[s_pv_runb[i]]++;
    uint32_t off = 0u;
    for (uint32_t i = 0u; i < s_pv_nb; ++i) {
        s_pv_first[i] = (uint16_t)off;
        s_pv_fill[i]  = off;
        off += s_pv_cnt[i];
    }
    for (uint32_t i = 0u; i < s_pv_nrun; ++i) {
        const uint32_t b = s_pv_runb[i];
        const uint32_t d = s_pv_fill[b]++;
        s_pv_runs[d * 4u + 0u] = s_pv_tmp[i * 4u + 0u];
        s_pv_runs[d * 4u + 1u] = s_pv_tmp[i * 4u + 1u];
        s_pv_runs[d * 4u + 2u] = s_pv_tmp[i * 4u + 2u];
        s_pv_runs[d * 4u + 3u] = s_pv_tmp[i * 4u + 3u];
    }

    s_pv_ready = 1u;
    s_pv_builds++;
    if (s_api->log_str && s_pv_log_left) {
        s_pv_log_left--;
        char     b[112];
        uint32_t p = 0u;
        b[0] = '\0';
        wm_str_app(b, &p, (uint32_t)sizeof(b), "[wm] pv n=");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_pv_builds);
        wm_str_app(b, &p, (uint32_t)sizeof(b), " buckets=");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_pv_nb);
        wm_str_app(b, &p, (uint32_t)sizeof(b), " runs=");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_pv_nrun);
        wm_str_app(b, &p, (uint32_t)sizeof(b), " icon=");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), lay.icon.tw);
        wm_str_app(b, &p, (uint32_t)sizeof(b), "x");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), lay.icon.th);
        wm_str_app(b, &p, (uint32_t)sizeof(b), " img=");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), iw);
        wm_str_app(b, &p, (uint32_t)sizeof(b), "x");
        wm_str_app_u32(b, &p, (uint32_t)sizeof(b), ih);
        wm_str_app(b, &p, (uint32_t)sizeof(b), "\n");
        s_api->log_str(b);
    }
}

static void wm_pv_draw(void) {
    if (!s_pv_ready || !wm_pv_have_api()) return;
    for (uint32_t b = 0u; b < s_pv_nb; ++b) {
        uint32_t left = s_pv_cnt[b];
        if (!left) continue;
        const int16_t *r = &s_pv_runs[(uint32_t)s_pv_first[b] * 4u];
        while (left) {
            const uint32_t n = (left > WM_PV_MAX_RECT) ? WM_PV_MAX_RECT : left;
            s_api->gfx_fill_rects(r, n, s_pv_col[b]);
            r    += n * 4u;
            left -= n;
        }
    }
}

static void wm_ui_set_preview(void *ctx, int32_t v) {
    (void)ctx;
    s_preview = v ? 1 : 0;
    s_pv_key  = 0u;                                   /* 签名清零：下一次 HUD 回调强制重建 */
    wm_half_hud_sync();
}

/* 半格取景 HUD：
 *   - 两侧（不参与拼合）盖半透明黑，中间是取景的半幅，两条白线标出边界；
 *   - 左边写步骤：1 | 2 两个格子，该拍第 1 张亮第 1 格，拍完第 1 张两格都亮；
 *   - 右边写当前格式，以及这套格式下半格生不生效。
 * 蒙版和框线画在"取景画面"上而不是整块屏幕上：比屏幕窄的画幅（4:3 / 1:1）
 * 两侧本来就有黑边。画幅只能从上一张照片读，所以换画幅后要拍一张才会更新。 */
static void wm_hud_render(void *ctx, int32_t surf_w, int32_t surf_h) {
    (void)ctx;
    if (!s_api || !s_api->gfx_fill_rrect) return;
    if (s_deinit) return;
    const int want_half = s_half_mode ? 1 : 0;
    const int want_pv   = (s_enabled && s_preview && !s_half_mode) ? 1 : 0;   /* 半格成片不出水印，预览也不画 */
    if (!want_half && !want_pv) return;

    /* 诊断：半格开着时这一路每帧都会被调进来，统计每秒调用次数与各类提前返回次数。
     * 对焦时若 n 突然翻倍 -> 同一帧被画了两次（蒙版叠两层 alpha，看起来就是闪）；
     * 若 gate/blk 涨 -> 是判据把人挡掉了。最多打 24 行，别刷爆 4KB 环形日志。
     * 只在半格开着时统计：水印预览也走这一路，别把半格的诊断额度吃光。 */
    if (want_half && s_api->tick_ms) {
        uint32_t now = s_api->tick_ms();
        if (s_hud_stat_ms == 0u) {
            s_hud_stat_ms = now;
        } else if ((uint32_t)(now - s_hud_stat_ms) >= 1000u) {
            s_hud_stat_ms = now;
            if (s_api->log_str && s_hud_log_left) {
                char     b[80];
                uint32_t p = 0u;
                b[0] = '\0';
                wm_str_app(b, &p, (uint32_t)sizeof(b), "[half] hud1s n=");
                wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_hud_calls);
                wm_str_app(b, &p, (uint32_t)sizeof(b), " gate=");
                wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_hud_gate);
                wm_str_app(b, &p, (uint32_t)sizeof(b), " blk=");
                wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_hud_blk);
                wm_str_app(b, &p, (uint32_t)sizeof(b), " sz=");
                wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_hud_sz);
                wm_str_app(b, &p, (uint32_t)sizeof(b), " d=");
                wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_hud_dupe);
                wm_str_app(b, &p, (uint32_t)sizeof(b), " mg=");
                wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_hud_min_gap);
                wm_str_app(b, &p, (uint32_t)sizeof(b), "\n");
                s_api->log_str(b);
                s_hud_log_left--;
            }
            s_hud_calls = s_hud_gate = s_hud_blk = s_hud_sz = 0u;
            s_hud_dupe = 0u; s_hud_min_gap = 999u;
        }
    }
    if (want_half) s_hud_calls++;

    /* 同一帧被调两遍的证据：两次调用间隔 < 6ms（取景一帧 16.6ms，正常不会这么密） */
    if (want_half && s_api->tick_ms) {
        uint32_t nw = s_api->tick_ms();
        if (s_hud_last_ms != 0u) {
            uint32_t gap = (uint32_t)(nw - s_hud_last_ms);
            if (gap < 6u) s_hud_dupe++;
            if (gap < s_hud_min_gap) s_hud_min_gap = gap;
        }
        s_hud_last_ms = nw;
    }

    /* 视口 / 画幅一变，蒙版的矩形就跟着变；对焦时若这两组数在抖，看起来就是"蒙版闪"。 */
    if (want_half && ((uint32_t)surf_w != s_hud_vp_w || (uint32_t)surf_h != s_hud_vp_h ||
        s_half_last_w != s_hud_img_w || s_half_last_h != s_hud_img_h)) {
        s_hud_vp_w  = (uint32_t)surf_w;
        s_hud_vp_h  = (uint32_t)surf_h;
        s_hud_img_w = s_half_last_w;
        s_hud_img_h = s_half_last_h;
        if (s_api->log_str && s_hud_vp_left) {
            char     b[64];
            uint32_t p = 0u;
            b[0] = '\0';
            wm_str_app(b, &p, (uint32_t)sizeof(b), "[half] vp ");
            wm_str_app_u32(b, &p, (uint32_t)sizeof(b), (uint32_t)surf_w);
            wm_str_app(b, &p, (uint32_t)sizeof(b), "x");
            wm_str_app_u32(b, &p, (uint32_t)sizeof(b), (uint32_t)surf_h);
            wm_str_app(b, &p, (uint32_t)sizeof(b), " img ");
            wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_half_last_w);
            wm_str_app(b, &p, (uint32_t)sizeof(b), "x");
            wm_str_app_u32(b, &p, (uint32_t)sizeof(b), s_half_last_h);
            wm_str_app(b, &p, (uint32_t)sizeof(b), "\n");
            s_api->log_str(b);
            s_hud_vp_left--;
        }
    }

    /* 只在取景屏上画。这里必须看原始字段，不能看 scope / is_live_shooting：
     *   - is_live_shooting 要求 busy==0，半按对焦时 busy 置 1 -> 蒙版消失一下再回来（闪）；
     *   - key_get_screen_state() 在 busy!=0 时把 scope 判成 MENU，同样会闪。
     * 对焦期间 screen_id 一直是 0x1001、disp_mode 也不是 2，所以只看这两个字段。 */
    if (s_api->key_get_screen_state) {
        S5ScreenState st;
        st.scope_mask = 0u; st.screen_id = 0u; st.disp_mode = 0u; st.is_live_shooting = 0u;
        (void)s_api->key_get_screen_state(&st);
        if (st.screen_id != 0x1001u) { s_hud_gate++; return; }   /* 不是取景屏（菜单 / 回放 / 其它） */
        if (st.disp_mode == 2u)      { s_hud_gate++; return; }   /* 自动回看 */
    } else if (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, is_live_shooting_view) +
                                                sizeof(s_api->is_live_shooting_view)) &&
               s_api->is_live_shooting_view && !s_api->is_live_shooting_view()) {
        s_hud_gate++;
        return;                                          /* 旧核心：退回原来的判据 */
    }
    if (s_api->tick_ms && (s_api->tick_ms() - s_half_shot_ms) < 300u) { s_hud_blk++; return; }   /* 刚拍完这一张，黑屏还没恢复 */
    if (surf_w < 64 || surf_h < 32) { s_hud_sz++; return; }

    /* 换到 EVF / HDMI 时布局会走另一套尺寸，打一行现场数据便于判断（最多 6 行） */
    if (s_api->log_str && s_geo_left) {
        uint32_t disp  = *(const volatile uint32_t *)(uintptr_t)0x0B14BFC0u;
        uint32_t osdw  = *(const volatile uint16_t *)(uintptr_t)0x0B3742ECu;
        uint32_t osdh  = *(const volatile uint16_t *)(uintptr_t)0x0B3742EEu;
        uint32_t sig   = (disp & 0xFFu) ^ ((uint32_t)surf_w << 16) ^ (uint32_t)surf_h
                       ^ (osdw << 8) ^ (osdh << 24);
        if (sig != s_geo_sig) {
            char     g[64];
            uint32_t gp = 0u;
            s_geo_sig = sig;
            g[0] = '\0';
            wm_str_app(g, &gp, (uint32_t)sizeof(g), "[wm] geo surf=");
            wm_str_app_u32(g, &gp, (uint32_t)sizeof(g), (uint32_t)surf_w);
            wm_str_app(g, &gp, (uint32_t)sizeof(g), "x");
            wm_str_app_u32(g, &gp, (uint32_t)sizeof(g), (uint32_t)surf_h);
            wm_str_app(g, &gp, (uint32_t)sizeof(g), " disp=");
            wm_str_app_u32(g, &gp, (uint32_t)sizeof(g), disp & 0xFFu);
            wm_str_app(g, &gp, (uint32_t)sizeof(g), " osd=");
            wm_str_app_u32(g, &gp, (uint32_t)sizeof(g), osdw);
            wm_str_app(g, &gp, (uint32_t)sizeof(g), "x");
            wm_str_app_u32(g, &gp, (uint32_t)sizeof(g), osdh);
            wm_str_app(g, &gp, (uint32_t)sizeof(g), "\n");
            s_api->log_str(g);
            s_geo_left--;
        }
    }

#if WM_DIAG_FRAME
    /* 诊断用：沿 (0,0)-(surf_w,surf_h) 画一圈青边，用来判断"布局坐标系"到底落在屏幕哪个位置。
     * 只在定位问题时打开，定位完就关。 */
    {
        const uint32_t dc = 0x00D8F0FFu;
        s_api->gfx_fill_rrect(0, 0, surf_w, 4, 0, dc);
        s_api->gfx_fill_rrect(0, surf_h - 4, surf_w, 4, 0, dc);
        s_api->gfx_fill_rrect(0, 0, 4, surf_h, 0, dc);
        s_api->gfx_fill_rrect(surf_w - 4, 0, 4, surf_h, 0, dc);
    }
#endif

    /* 取景画面在屏幕上的矩形 */
    int32_t ix0 = 0, iy0 = 0, iw = surf_w, ih = surf_h;
    if (s_half_last_w != 0u && s_half_last_h != 0u) {
        if (s_half_last_w * (uint32_t)surf_h < (uint32_t)surf_w * s_half_last_h) {
            ih  = surf_h;                                          /* 画面比屏幕窄：按高撑满 */
            iw  = (int32_t)(((uint32_t)surf_h * s_half_last_w) / s_half_last_h);
            ix0 = (surf_w - iw) / 2;
        } else {
            iw  = surf_w;                                          /* 比屏幕宽：按宽撑满 */
            ih  = (int32_t)(((uint32_t)surf_w * s_half_last_h) / s_half_last_w);
            iy0 = (surf_h - ih) / 2;
        }
    }
    if (iw < 64 || ih < 32) return;

    /* 水印取景预览：版式签名变了才重建，平时每帧只是按桶重放 */
    if (want_pv) {
        const uint32_t key = wm_pv_sig((uint32_t)iw, (uint32_t)ih);
        if (key != s_pv_key) {
            s_pv_key = key;
            wm_pv_build(surf_w, surf_h, ix0, iy0, (uint32_t)iw, (uint32_t)ih);
        }
        wm_pv_draw();
    }

    if (!want_half) return;

    int32_t lw = iw / 300;
    if (lw < 2) lw = 2;
    if (lw > 6) lw = 6;
    const int32_t xl   = ix0 + iw / 4;                  /* 左框线左边 */
    const int32_t xr   = ix0 + iw - (iw / 4) - lw;      /* 右框线左边 */
    const int32_t r0   = xr + lw;                       /* 右侧蒙版起点 */
    const int32_t rw   = ix0 + iw - r0;                 /* 右侧蒙版宽度 */
    const int32_t lmask = xl - ix0;                     /* 左侧蒙版宽度 */

    /* 两侧压暗：自动镜头不画（合焦那一瞬会被叠成两层，看着就是"更黑一层"），
     * 手动镜头没有对焦动作，照常压暗。框线两种镜头都画。 */
    const int lens_af = wm_lens_is_af();
    if (!lens_af) {
        if (lmask > 0) half_dim_rect(ix0, iy0, lmask, ih);
        if (rw > 0)    half_dim_rect(r0,  iy0, rw,    ih);
    }

    /* 框线压在蒙版与取景区的交界上 */
    s_api->gfx_fill_rrect(xl, iy0, lw, ih, 0, 0xFFB316C8u);
    s_api->gfx_fill_rrect(xr, iy0, lw, ih, 0, 0xFFB316C8u);

    const int second = s_half_pend ? 1 : 0;             /* 1 = 下一张是第 2 格 */

    /* 左边：1 | 2 步骤指示（白框，两格，该拍的那格亮橙） */
    {
        const int32_t bd = 4, gap = 4, bh = 84;
        int32_t bw = lmask - 24;
        if (bw > 136) bw = 136;
        if (bw >= 76) {
            const int32_t bx = ix0 + (lmask - bw) / 2;
            const int32_t by = iy0 + (ih - bh) / 2;
            const int32_t cw = (bw - 2 * bd - gap) / 2;
            const int32_t ch = bh - 2 * bd;
            s_api->gfx_fill_rrect(bx, by, bw, bh, 0, 0xFFFFFFFFu);              /* 白底：露出来的就是边框和分隔线 */
            s_api->gfx_fill_rrect(bx + bd, by + bd, cw, ch, 0, 0xFFB316FFu);    /* 第 1 格 */
            s_api->gfx_fill_rrect(bx + bd + cw + gap, by + bd, cw, ch, 0,
                                  second ? 0xFFB316FFu : 0x3A3A3AFFu);          /* 第 2 格 */
            if (s_api->gfx_draw_text) {
                const int32_t ty = by + bd + (ch - 31) / 2;                     /* 32px 字号的墨迹高 31 */
                half_text_c(bx + bd + cw / 2, ty, 0u, (uint8_t)S5_UI_COL_WHITE, "1", cw);
                half_text_c(bx + bd + cw + gap + cw / 2, ty, 0u, (uint8_t)S5_UI_COL_WHITE, "2", cw);
            }
        }
    }

    /* 右边：半格现在生不生效 + 不生效差在哪 + 怎么改 */
    if (s_api->gfx_draw_text && rw >= 96) {
        HalfDiag d;
        half_diag(&d);
        const int32_t cx = r0 + rw / 2;
        int32_t y = iy0 + (ih - 146) / 2;
        half_text_c(cx, y, 0u, d.col, d.title, rw);                        /* 32px */
        y += 32 + 10;
        {
            const int32_t w2 = s_api->gfx_measure_text ? s_api->gfx_measure_text(0u, d.spec) : 0;
            if (w2 > 0 && w2 + 16 <= rw)
                half_box(cx - w2 / 2 - 8, y - 4, w2 + 16, 32 + 8, 2,
                         d.ok ? 0xFFB316FFu : 0xA8A8A8FFu);
        }
        half_text_c(cx, y, 0u, (uint8_t)(d.ok ? S5_UI_COL_AMBER : S5_UI_COL_MUTED),
                    d.spec, rw);                                          /* 32px，带框 */
        y += 32 + 18;
        half_text_c(cx, y, 1u, (uint8_t)S5_UI_COL_AMBER, d.why, rw);      /* 24px */
        y += 24 + 6;
        half_text_c(cx, y, 1u, (uint8_t)S5_UI_COL_AMBER, d.fix, rw);      /* 24px */
    }
}

static void wm_half_hud_sync(void) {
    if (!s_api || !s_api->ui_set_hud_visible || s_half_hud < 0) return;
    /* 半格蒙版要画；水印开着且取了景预览也要画（预览走同一个 HUD 回调） */
    const int vis = (s_half_mode || (s_enabled && s_preview)) ? 1 : 0;
    (void)s_api->ui_set_hud_visible(s_half_hud, vis);
}

static void wm_ui_set_half_mode(void *ctx, int32_t v) {
    (void)ctx;
    v = v ? 1 : 0;
    if (v == s_half_mode) return;
    half_drop_pair();
    if (v) {
        half_probe_raw();                     /* 菜单回调里可以放心读盘 */
        half_base_job(0);                     /* 顺便记下此刻卡上最新一张的编号，当第一对的基线 */
        if (s_half_raw == 1) {                /* 上一张是 RAW+JPEG：缩放回放看不到拼接，干脆不开 */
            s_half_mode  = 0;
            s_half_nomem = 0u;
            wm_dsb();
            wm_half_apply_active();
            wm_half_hud_sync();
            wm_notify_cfg();
            wm_persist_half();
            if (s_api && s_api->ui_toast)
                s_api->ui_toast("上一张是 RAW+JPEG：请设成仅 JPG 再拍一张", 2600u);
            return;
        }
        if (half_alloc_buf() != 0) {          /* 装不下就干脆不开，回调里就不会再碰半格 */
            s_half_nomem = 1u;
            s_half_mode  = 0;
            wm_dsb();
            wm_half_apply_active();
            wm_half_hud_sync();
            wm_notify_cfg();
            wm_persist_half();
            if (s_api && s_api->ui_toast) s_api->ui_toast("内存不足，半格未开启", 1800u);
            return;
        }
        s_half_nomem = 0u;
        s_half_mode  = 1;
    } else {
        half_free_buf();                      /* 关掉就把内存还给堆 */
        s_half_mode = 0;
    }
    wm_dsb();
    wm_half_apply_active();
    wm_half_hud_sync();
    wm_notify_cfg();
    wm_persist_half();
    if (!s_half_silent && s_api && s_api->ui_toast)
        s_api->ui_toast(s_half_mode ? "半格模拟 开：下一张拍中心半幅" : "半格模拟 关", 1600u);
}

static int32_t wm_ui_get_half_gap(void *ctx) { (void)ctx; return half_gap_of(); }

static int32_t wm_ui_get_half_border(void *ctx) { (void)ctx; return half_border_of(); }

static void wm_ui_set_half_border(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > (int32_t)HALF_BORDER_COUNT - 1) v = (int32_t)HALF_BORDER_COUNT - 1;
    if (v == s_half_border) return;
    s_half_border = v;
    half_drop_pair();                   /* 换了边框宽度，正在拍的那一对作废 */
    wm_notify_cfg();
}

static void wm_ui_set_half_clean(void *ctx, int32_t v) {
    (void)ctx;
    s_half_clean = v ? 1 : 0;
    wm_notify_cfg();
}

static void wm_ui_format_half_clean(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (!buf || max_len == 0u) return;
    /* 菜单开着 = 屏幕不在回放里：还欠着的第 1 格现在可以删了 */
    if (s_half_clean_wait && !s_half_clean_chain && s_api && s_api->sched_post_deferred) {
        s_half_clean_chain = 1u;
        (void)s_api->sched_post_deferred(HALF_CLEAN_HOLD_MS, S5_SCHED_PRIO_LOW, half_clean_job, 0);
    }
    uint32_t p = 0u;
    buf[0] = '\0';
    if (!s_half_clean) { wm_str_app(buf, &p, max_len, "已关闭"); return; }
    wm_str_app(buf, &p, max_len, "已覆盖 ");
    wm_str_app_u32(buf, &p, max_len, s_half_clean_del);
    wm_str_app(buf, &p, max_len, " 张  跳过 ");
    wm_str_app_u32(buf, &p, max_len, s_half_clean_skip);
    wm_str_app(buf, &p, max_len, s_half_base_ok ? "  基线就绪" : "  基线未知");
    if (s_half_clean_wait) wm_str_app(buf, &p, max_len, "  待处理 1 张");
}

static void wm_ui_set_half_gap(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > (int32_t)HALF_GAP_COUNT - 1) v = (int32_t)HALF_GAP_COUNT - 1;
    if (v == s_half_gap) return;
    s_half_gap = v;
    half_drop_pair();                   /* 换了中缝宽度，正在拍的那一对作废 */
    wm_notify_cfg();
}

static void wm_ui_half_drop(void *ctx) {
    (void)ctx;
    half_drop_pair();
    if (s_api && s_api->ui_toast) s_api->ui_toast("已放弃当前半格", 1400u);
}

static void wm_ui_format_half(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (!buf || max_len == 0u) return;
    uint32_t p = 0u;
    buf[0] = '\0';
    if (!s_half_mode)   { wm_str_app(buf, &p, max_len, "未启用"); return; }
    if (s_half_nomem)   { wm_str_app(buf, &p, max_len, "内存不足，无法合成"); return; }
    wm_str_app(buf, &p, max_len, s_half_pend ? "下一张：第 2 格" : "下一张：第 1 格");
    wm_str_app(buf, &p, max_len, "  已合成 ");
    wm_str_app_u32(buf, &p, max_len, s_half_pairs);
    wm_str_app(buf, &p, max_len, " 对  错 ");
    wm_str_app_u32(buf, &p, max_len, s_half_errs);
    wm_str_app(buf, &p, max_len, " 次");
}

static void wm_ui_format_half_buf(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (!buf || max_len == 0u) return;
    uint32_t p = 0u;
    buf[0] = '\0';
    if (!s_half_buf) { wm_str_app(buf, &p, max_len, "未分配"); return; }
    wm_str_app(buf, &p, max_len,
               (s_half_sub == 0u) ? "全量色度 " :
               (s_half_sub == 1u) ? "色度纵向减半 " : "色度双向减半 ");
    wm_str_app_u32(buf, &p, max_len, s_half_cap / 1024u);
    wm_str_app(buf, &p, max_len, " KB");
}

/* 画幅门槛：最近一张的画幅 + 过没过 12MP 档 */
static void wm_ui_format_half_gate(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (!buf || max_len == 0u) return;
    uint32_t p = 0u;
    buf[0] = '\0';
    if (s_half_last_w == 0u) { wm_str_app(buf, &p, max_len, "尚未拍摄"); return; }
    wm_str_app_u32(buf, &p, max_len, s_half_last_w);
    wm_str_app(buf, &p, max_len, "x");
    wm_str_app_u32(buf, &p, max_len, s_half_last_h);
    wm_str_app(buf, &p, max_len, " 通道");
    wm_str_app_u32(buf, &p, max_len, s_half_last_act);
    switch (s_half_why) {
    case 0u:  wm_str_app(buf, &p, max_len, "  12MP 档，生效"); break;
    case 2u:  wm_str_app(buf, &p, max_len, "  非 12MP 档，未生效"); break;
    case 4u:  wm_str_app(buf, &p, max_len, "  RAW+JPEG，未生效"); break;
    default:  wm_str_app(buf, &p, max_len, "  通道不匹配，未生效"); break;
    }
}

/* 记录格式：插件只能看上一张写没写 .RW2 */
static void wm_ui_format_half_raw(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (!buf || max_len == 0u) return;
    uint32_t p = 0u;
    buf[0] = '\0';
    if (s_half_raw == 0)      wm_str_app(buf, &p, max_len, "仅 JPG  可以合成");
    else if (s_half_raw == 1) wm_str_app(buf, &p, max_len, "上一张 RAW+JPEG  不能合成");
    else                      wm_str_app(buf, &p, max_len, "未知（拍一张后自动识别）");
}

/* ============================================================================
 * ABI v3 lifecycle
 * ========================================================================== */
static void wm_late_restore_job(void *ctx);
static int wm_on_register(const S5PluginCtx *ctx) {
    if (!ctx) return -1;
    if (s5_plugin_bind_api(ctx, &s_api_store) != 0) return -2;
    s_api = &s_api_store;
    if (s_api->tick_ms) s_boot_t0 = s_api->tick_ms();
    /* 热加载（devlink push）时 core 不会再发 config_ready，补一次半格恢复，
     * 免得换包之后还得手动把半格再打开一遍。 */
    if (s_api->sched_post_deferred)
        (void)s_api->sched_post_deferred(300u, S5_SCHED_PRIO_LOW, wm_late_restore_job, 0);
    if (!s_api->photo_register || !s_api->ui_add_l1_tab || !s_api->ui_register_item) return -3;

    /* per-icon widths: keep any value already replayed from KV, default the rest */
    for (uint32_t i = 0u; i < WM_SLOTS; ++i)
        if (s_width_pm[i] == 0) s_width_pm[i] = WM_WPM_DEF;

    wm_init_labels();      /* "01".."16"; A:\WM\NAMES.TXT replaces them on first load */

    S5PhotoEffectSpec ps;
    ps.plugin_fourcc = FOURCC_WM;
    ps.flags         = S5_PHOTO_FLAG_DECIMATED_NV16 | S5_PHOTO_FLAG_NV12;
    ps.min_w         = 1024u;
    ps.min_h         = 512u;
    ps.ctx           = 0;
    ps.process       = wm_on_photo_pass;
    ps.on_exif       = wm_on_exif;

    s_photo_h = s_api->photo_register(&ps);
    if (s_photo_h == S5_PHOTO_INVALID_HANDLE) return -4;
    if (s_api->photo_set_active) (void)s_api->photo_set_active(s_photo_h, 0);

    S5UiHandle tab = s_api->ui_add_l1_tab("直出水印", FOURCC_WM);
    s_tab = tab;
    if (tab < 0) {
        if (s_api->photo_unregister) (void)s_api->photo_unregister(s_photo_h);
        s_photo_h = S5_PHOTO_INVALID_HANDLE;
        return -5;
    }

    static const S5UiItemSpec it_en = {
        .plugin_fourcc = FOURCC_WM, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "启用水印",
        .ctx = (void *)&s_enabled, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_enabled,
    };
    static const S5UiItemSpec it_slot = {
        .plugin_fourcc = FOURCC_WM, .item_id = 2u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "图标",
        .enum_count = (uint8_t)WM_SLOTS, .enum_labels = (const char *const *)s_slot_lbl,
        .ctx = (void *)&s_slot, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_slot,
    };
    static const S5UiItemSpec it_pos = {
        .plugin_fourcc = FOURCC_WM, .item_id = 3u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "位置 (竖拍固定居中)",
        .enum_count = 3u, .enum_labels = k_pos_lbl,
        .ctx = (void *)&s_pos, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_pos,
    };
    static const S5UiItemSpec it_ori = {
        .plugin_fourcc = FOURCC_WM, .item_id = 9u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "画面方向",
        .enum_count = 2u, .enum_labels = k_orient_lbl,
        .ctx = (void *)&s_orient, .get_val = wm_ui_get_orient, .set_val = wm_ui_set_orient,
    };
    static const S5UiItemSpec it_pv = {
        .plugin_fourcc = FOURCC_WM, .item_id = 10u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "取景预览",
        .ctx = (void *)&s_preview, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_preview,
    };
    static const S5UiItemSpec it_bot = {
        .plugin_fourcc = FOURCC_WM, .item_id = 42u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "文字底边距 (0=模板)",
        .int_min = WM_BOT_DPM_MIN, .int_max = WM_BOT_DPM_MAX, .int_step = 5, .int_fast_step = 10,
        .int_unit = "‰",
        .ctx = (void *)&s_bot_dpm, .get_val = wm_ui_get_bot_dpm, .set_val = wm_ui_set_bot_dpm,
    };
    static const S5UiItemSpec it_op = {
        .plugin_fourcc = FOURCC_WM, .item_id = 4u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "不透明度",
        .int_min = WM_OP_MIN, .int_max = WM_OP_MAX, .int_step = 5, .int_fast_step = 10,
        .int_unit = "%",
        .ctx = (void *)&s_opacity, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_opacity,
    };
    static const S5UiItemSpec it_txt = {
        .plugin_fourcc = FOURCC_WM, .item_id = 40u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "文字 (白框下方)",
        .enum_count = (uint8_t)(WM_SLOTS + 1u), .enum_labels = (const char *const *)s_tslot_lbl,
        .ctx = 0, .get_val = wm_ui_get_text, .set_val = wm_ui_set_text,
    };
    static const S5UiItemSpec it_th = {
        .plugin_fourcc = FOURCC_WM, .item_id = 43u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "文字高度",
        .int_min = WM_TXT_HPM_MIN, .int_max = WM_TXT_HPM_MAX, .int_step = 1, .int_fast_step = 2,
        .int_unit = "‰",
        .ctx = (void *)&s_text_hpm, .get_val = wm_ui_get_text_hpm, .set_val = wm_ui_set_text_hpm,
    };
    static const S5UiItemSpec it_tl = {
        .plugin_fourcc = FOURCC_WM, .item_id = 44u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "文字长度上限",
        .int_min = WM_TXT_LPM_MIN, .int_max = WM_TXT_LPM_MAX, .int_step = 10, .int_fast_step = 20,
        .int_unit = "‰",
        .ctx = (void *)&s_text_lpm, .get_val = wm_ui_get_text_lpm, .set_val = wm_ui_set_text_lpm,
    };
    static const S5UiItemSpec it_st = {
        .plugin_fourcc = FOURCC_WM, .item_id = 7u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "运行状态",
        .format_val = wm_ui_format_status,
    };
    static const S5UiItemSpec it_re = {
        .plugin_fourcc = FOURCC_WM, .item_id = 8u, .kind = S5_UI_ACTION,
        .label = "重新加载图标",
        .on_action = wm_ui_action_reload,
    };

    if (s_api->ui_register_item(tab, &it_en)   < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_slot) < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_pos)  < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_ori)  < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_pv)   < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_bot)  < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_op)   < 0) goto fail;
    /* One hidden width row per icon (item_id 20..27); only the selected icon's row shows.
     * Built field-by-field into a zeroed static array — a struct copy would emit a
     * memset() call and plugins link with -nostdlib. */
    for (uint32_t i = 0u; i < WM_SLOTS; ++i) {
        S5UiItemSpec *sp  = &s_wspec[i];
        sp->plugin_fourcc = FOURCC_WM;
        sp->item_id       = (uint16_t)(20u + i);
        sp->kind          = S5_UI_INT;
        sp->flags         = S5_UI_FLAG_PERSIST;
        sp->label         = "宽度 (随图标记忆)";
        sp->int_min       = WM_WPM_MIN;
        sp->int_max       = WM_WPM_MAX;
        sp->int_step      = 10;
        sp->int_fast_step = 20;
        sp->int_unit      = "‰";
        sp->ctx           = (void *)(intptr_t)i;
        sp->get_val       = wm_ui_get_width_idx;
        sp->set_val       = wm_ui_set_width_idx;
        sp->is_visible    = wm_ui_vis_width_idx;
        if (s_api->ui_register_item(tab, sp) < 0) goto fail;
    }
    if (s_api->ui_register_item(tab, &it_txt)  < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_th)   < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_tl)   < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_st)   < 0) goto fail;
    if (s_api->ui_register_item(tab, &it_re)   < 0) goto fail;

    /* 半格模拟：优先单独一个 L1 页；核心若不允许同一插件开两个页，就挂到水印页末尾。
     * 这几项注册失败只记日志，绝不让整个水印插件加载失败。 */
    S5UiHandle htab = s_api->ui_add_l1_tab("半格模拟", FOURCC_WM);
    if (htab < 0) htab = tab;
    s_half_tab = htab;

    static const S5UiItemSpec it_hm = {
        .plugin_fourcc = FOURCC_WM, .item_id = 50u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_HIGHLIGHT_ON,          /* 不持久化：每次开机默认关 */
        .label = "半格模拟",
        .ctx = (void *)&s_half_mode, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_half_mode,
    };
    static const S5UiItemSpec it_hg = {
        .plugin_fourcc = FOURCC_WM, .item_id = 51u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "中缝宽度 (像素)",
        .enum_count = (uint8_t)HALF_GAP_COUNT, .enum_labels = k_half_gap_lbl,
        .ctx = (void *)&s_half_gap, .get_val = wm_ui_get_half_gap, .set_val = wm_ui_set_half_gap,
    };
    static const S5UiItemSpec it_hd = {
        .plugin_fourcc = FOURCC_WM, .item_id = 52u, .kind = S5_UI_ACTION,
        .label = "放弃当前半格",
        .on_action = wm_ui_half_drop,
    };
    static const S5UiItemSpec it_hs = {
        .plugin_fourcc = FOURCC_WM, .item_id = 53u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "半格状态",
        .format_val = wm_ui_format_half,
    };
    static const S5UiItemSpec it_hb = {
        .plugin_fourcc = FOURCC_WM, .item_id = 54u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "半幅缓存",
        .format_val = wm_ui_format_half_buf,
    };
    static const S5UiItemSpec it_hgate = {
        .plugin_fourcc = FOURCC_WM, .item_id = 55u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "画幅门槛 (需 12MP 档)",
        .format_val = wm_ui_format_half_gate,
    };
    static const S5UiItemSpec it_hbd = {
        .plugin_fourcc = FOURCC_WM, .item_id = 57u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "白色边框 (像素)",
        .enum_count = (uint8_t)HALF_BORDER_COUNT, .enum_labels = k_half_border_lbl,
        .ctx = (void *)&s_half_border, .get_val = wm_ui_get_half_border, .set_val = wm_ui_set_half_border,
    };
    static const S5UiItemSpec it_hcl = {
        .plugin_fourcc = FOURCC_WM, .item_id = 58u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST,
        .label = "拍完自动覆盖第 1 格",
        .ctx = (void *)&s_half_clean, .get_val = wm_ui_get_i32, .set_val = wm_ui_set_half_clean,
    };
    static const S5UiItemSpec it_hcs = {
        .plugin_fourcc = FOURCC_WM, .item_id = 59u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "覆盖状态",
        .format_val = wm_ui_format_half_clean,
    };
    static const S5UiItemSpec it_hraw = {
        .plugin_fourcc = FOURCC_WM, .item_id = 56u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "记录格式 (需仅 JPG)",
        .format_val = wm_ui_format_half_raw,
    };
    if (s_api->ui_register_item(htab, &it_hm) < 0 || s_api->ui_register_item(htab, &it_hg) < 0 ||
        s_api->ui_register_item(htab, &it_hd) < 0 || s_api->ui_register_item(htab, &it_hs) < 0 ||
        s_api->ui_register_item(htab, &it_hb) < 0 ||
        s_api->ui_register_item(htab, &it_hgate) < 0 ||
        s_api->ui_register_item(htab, &it_hraw) < 0 ||
        s_api->ui_register_item(htab, &it_hbd) < 0 ||
        s_api->ui_register_item(htab, &it_hcl) < 0 ||
        s_api->ui_register_item(htab, &it_hcs) < 0) {
        if (s_api->log_str) s_api->log_str("[half] ui register failed\n");
    }

    /* 取景框线 HUD：只在半格开着时可见（默认不可见） */
    if (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, ui_register_hud) +
                                         sizeof(s_api->ui_register_hud)) &&
        s_api->ui_register_hud && s_api->ui_set_hud_visible) {
        S5UiHudSpec hud_spec;
        hud_spec.plugin_fourcc = FOURCC_WM;
        hud_spec.name          = "WM_HALF_HUD";
        hud_spec.refresh_ms    = 33u;   /* 30fps：对焦时相机自己重画 OSD 会把蒙版擦掉，靠这个频率补回来 */
        hud_spec.reserved      = 0u;
        hud_spec.ctx           = 0;
        hud_spec.on_render     = wm_hud_render;
        hud_spec.on_key        = 0;
        s_half_hud = s_api->ui_register_hud(&hud_spec);
        if (s_half_hud >= 0) (void)s_api->ui_set_hud_visible(s_half_hud, 0);
        else if (s_api->log_str) s_api->log_str("[half] hud register failed\n");
    }

    /* Rebindable actions: unbound by default, bound in 全局设置 -> 按键映射 */
    if (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_register_action) +
                                         sizeof(s_api->key_register_action)) &&
        s_api->key_register_action) {
        static const S5KeyActionSpec act_panel = {
            .plugin_fourcc   = FOURCC_WM,
            .action_id       = 1u,
            .long_press_ms   = 0u,
            .label           = "直出水印面板",
            .default_key_id  = 0u,
            .default_hold_id = 0u,
            .scope_mask      = S5_KEY_SCOPE_LIVEVIEW,
            .ev_mask         = S5_KEY_EV_PRESS,
            .priority        = 12,
            .ctx             = 0,
            .on_action       = wm_on_action_panel,
        };
        static const S5KeyActionSpec act_orient = {
            .plugin_fourcc   = FOURCC_WM,
            .action_id       = 2u,
            .long_press_ms   = 0u,
            .label           = "直出水印 横竖关切换",
            .default_key_id  = 0u,
            .default_hold_id = 0u,
            .scope_mask      = S5_KEY_SCOPE_LIVEVIEW,
            .ev_mask         = S5_KEY_EV_PRESS,
            .priority        = 12,
            .ctx             = 0,
            .on_action       = wm_on_action_orient,
        };
        s_act_panel  = s_api->key_register_action(&act_panel);
        s_act_orient = s_api->key_register_action(&act_orient);
    }

    if (s_api->log_str)
        s_api->log_str("[wm] custom watermark plugin registered (A:\\WM\\01.WM..16.WM)\n");
    return 0;

fail:
    if (s_api->photo_unregister) (void)s_api->photo_unregister(s_photo_h);
    s_photo_h = S5_PHOTO_INVALID_HANDLE;
    return -6;
}

/* 热加载时补一次"开机恢复"：KV 里 _half.on = 1 就把半格打开（等价于开机的自动恢复） */
static void wm_late_restore_job(void *ctx) {
    (void)ctx;
    if (s_deinit || !s_api || s_half_mode) return;
    if (!s_api->kv_open_self || !s_api->kv_get_i32) return;
    S5KvHandle h = s_api->kv_open_self();
    int32_t on = 0;
    if (h == S5_KV_INVALID_HANDLE || s_api->kv_get_i32(h, "_half.on", &on) != S5_KV_OK) on = 0;
    if (!on && s_api->file_read_all) {
        char     c  = 0;
        uint32_t rd = 0u;
        if (s_api->file_read_all("A:\\HALF\\ON", &c, 1u, &rd) == 0u && rd == 1u && c == '1') on = 1;
    }
    if (!on) return;
    s_half_silent = 1u;
    wm_ui_set_half_mode(0, 1);
    s_half_silent = 0u;
    wm_half_apply_active();
    if (s_api->log_str)
        s_api->log_str(s_half_mode ? "[half] late restore on\n" : "[half] late restore failed\n");
    if (s_half_mode && s_api->sched_post_deferred && s_half_last_w == 0u) {
        s_boot_probe_left = 8u;
        (void)s_api->sched_post_deferred(300u, S5_SCHED_PRIO_LOW, wm_half_boot_job, 0);
    }
}

static void wm_on_config_ready(const S5PluginCtx *ctx) {
    (void)ctx;
    if (s_deinit) return;
    wm_load_names();          /* so the panel shows real names before the first shot */
    wm_load_text_names();
    half_log_heap();          /* 半格缓存能开多大档位全看堆里空闲，日志里留个数 */
    wm_half_apply_active();   /* 水印或半格任一开启都要挂上照片回调 */

    /* 开机恢复半格开关：KV 里 "_half.on" = 1 就自动打开（上次是开着关机的） */
    if (s_api->kv_open_self && s_api->kv_get_i32 && !s_half_mode) {
        S5KvHandle h = s_api->kv_open_self();
        int32_t on = 0;
        if (h != S5_KV_INVALID_HANDLE && s_api->kv_get_i32(h, "_half.on", &on) == S5_KV_OK && on) {
            s_half_silent = 1u;                 /* 开机别弹"半格模拟 开" */
            wm_ui_set_half_mode(0, 1);
            s_half_silent = 0u;
            wm_half_apply_active();
            if (s_api->log_str)
                s_api->log_str(s_half_mode ? "[half] restore on\n" : "[half] restore failed\n");
            /* 卡还没挂上时这条探针一定是空的：留一串重试，把规格和基线补回来 */
            if (s_half_mode && s_api->sched_post_deferred && s_half_last_w == 0u) {
                s_boot_probe_left = 8u;
                (void)s_api->sched_post_deferred(800u, S5_SCHED_PRIO_LOW, wm_half_boot_job, 0);
            }
        }
    }

    /* 开机加载耗时：t=相机启动到配置就绪的毫秒数，reg+=插件自己注册花了多久 */
    if (s_api->log_str && s_api->tick_ms) {
        char     b[64];
        uint32_t q = 0u;
        b[0] = '\0';
        wm_str_app(b, &q, (uint32_t)sizeof(b), "[wm] boot t=");
        wm_str_app_u32(b, &q, (uint32_t)sizeof(b), s_api->tick_ms());
        wm_str_app(b, &q, (uint32_t)sizeof(b), "ms reg+");
        wm_str_app_u32(b, &q, (uint32_t)sizeof(b), s_api->tick_ms() - s_boot_t0);
        wm_str_app(b, &q, (uint32_t)sizeof(b), "ms\n");
        s_api->log_str(b);
    }

    wm_half_hud_sync();      /* 水印开着且取了景预览，HUD 就要亮起来 */
    if (!s_enabled) return;
    if (s_load_state != WM_LOAD_OK) wm_kick_load();
}

static void wm_on_deinit(const S5PluginCtx *ctx, s5_deinit_reason_t reason) {
    (void)ctx;
    (void)reason;
    s_deinit = 1;
    s_enabled = 0;
    if (s_api && s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api->photo_unregister) {
        (void)s_api->photo_unregister(s_photo_h);
        s_photo_h = S5_PHOTO_INVALID_HANDLE;
    }
    if (s_api && s_api->key_unregister_action) {
        if (s_act_panel  != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister_action(s_act_panel);
        if (s_act_orient != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister_action(s_act_orient);
        s_act_panel = s_act_orient = S5_KEY_INVALID_HANDLE;
    }
    if (s_api && s_api->heap_free) {
        if (s_asset)    { s_api->heap_free(s_asset);    s_asset    = 0; }
        if (s_retired)  { s_api->heap_free(s_retired);  s_retired  = 0; }
        if (s_tasset)   { s_api->heap_free(s_tasset);   s_tasset   = 0; }
        if (s_tretired) { s_api->heap_free(s_tretired); s_tretired = 0; }
    }
    half_free_buf();             /* 半格中心半幅缓存 */
    s_half_mode = 0;
    if (s_api && s_api->ui_set_hud_visible && s_half_hud >= 0)
        (void)s_api->ui_set_hud_visible(s_half_hud, 0);
    if (s_api && s_api->log_str) s_api->log_str("[wm] deinit\n");
}

static const S5PluginDesc g_wm_desc = {
    .magic           = S5_PLUGIN_DESC_MAGIC,
    .abi_major       = S5_PLUGIN_ABI_MAJOR,
    .name            = "wm",
    .flags           = 0u,
    .on_register     = wm_on_register,
    .on_config_ready = wm_on_config_ready,
    .on_deinit       = wm_on_deinit,
};

#ifndef S5_HOST_TEST
__attribute__((section(".text.s5_plugin_entry")))
#endif
const S5PluginDesc *s5_plugin_entry(void) {
    return &g_wm_desc;
}
