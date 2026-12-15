/* High-Precision 17^3 Direct-YCbCr SOOC JPEG LUT Plugin (lut17.s5p)
 *
 * Key upgrades over legacy 9^3 6-bit 0xBEEF JPEG baking:
 *   1. True 17^3 (4,913-node) full 8-bit Direct-YCbCr->YCbCr tetrahedral interpolation
 *      (exact bit-accurate identity across 0..255, neutral chroma 128 on grid node 8).
 *   2. ARMv7-A NEON SIMD 16-pixel branchless tetrahedral kernel (hardware-verified 15/15
 *      PASS on real DC-S5 Cortex-A7 VFPv4-D32 + RTOS full D0..D31 context save) +
 *      4.8 KB L1-resident Y-only odd-pixel LUT + per-row L1 D-Cache streaming + PLD prefetch.
 *   3. Optional 2x2 Bayer ordered spatial dithering on the 4-bit tetrahedral remainder
 *      (eliminates 8-bit banding in smooth skies & skin tones, zero noise on flat areas).
 *   4. Zero-overhead LUT strength blending (0..100%) pre-baked into both 17^3 JPEG LUT
 *      and 9^3 0xBEEF Live View ISP table (works for ALL built-in presets & SD .S5L slots!).
 *   5. Direct CDU Hardware JPEG Encoder hooks (03_program @ 0x06890D38 & 0x0677A6E6) with
 *      Pass-2 rate-control deduplication (zero double-baking, zero 07_postboot3 touches).
 */
#include <stddef.h>
#include "s5_plugin_abi.h"
#include "s5_prof.h"
#include "common/s5_photo_cdu.h"
#include "common/s5_lv_lut.h"
#include "common/s5_smp_pool.h"
#include <arm_neon.h>

#define ADDR_LIVE_CLOCK        0x08AA047Au /* Verified 0x06795EBE: u16 yr, u8 mon,day,hr,min,sec */

#define FOURCC_LUT17           0x3731544Cu /* "LT17" */

/* S5L1 binary container layout (17^3 = 22,660 B, 33^3 = 146,756 B, 32B-aligned blocks) */
#define S5L_MAGIC              0x314C3553u /* "S5L1" */
#define S5L_VERSION            1u
#define S5L_FLAG_BEEF9         0x01u
#define S5L_FLAG_YCBCR17       0x02u
#define S5L_FLAG_YCBCR33       0x04u
#define S5L_HEADER_SIZE        64u
#define S5L_BEEF9_WORDS        1472u       /* 2,944 B (32B aligned) */
#define S5L_YCBCR17_NODES      (17u * 17u * 17u) /* 4,913  (19,652 B) */
#define S5L_YCBCR33_NODES      (33u * 33u * 33u) /* 35,937 (143,748 B) */
#define S5L17_TOTAL_SIZE       (S5L_HEADER_SIZE + S5L_BEEF9_WORDS * 2u + S5L_YCBCR17_NODES * 4u)
#define S5L33_TOTAL_SIZE       (S5L_HEADER_SIZE + S5L_BEEF9_WORDS * 2u + S5L_YCBCR33_NODES * 4u)

#define MODE_OFF               0
#define MAX_SD_LUTS            256u
#define AUTO_SCAN_MAX          100u
#define AUTO_SCAN_MISS_LIMIT   3u
#define AUTO_SCAN_EMPTY_LIMIT  2u
#define IO_CHUNK_SIZE          4096u
#define S5L_CACHE_MAGIC        0x48434143u /* "CACH" stored inside S5LHeader.reserved[0..19] */

enum {
    LUT_FMT_S5L  = 0u,
    LUT_FMT_VLT  = 1u,
    LUT_FMT_CUBE = 2u,
};

typedef struct {
    char    fname[S5_DIR_NAME_MAX]; /* FAT32 8.3 or exFAT long filename (*.S5L / *.VLT / *.CUB / *.CUBE) */
    uint8_t drv;                    /* 0='A', 1='B' */
    uint8_t grid;                   /* Target Direct-YCbCr grid: 17 or 33 */
    uint8_t fmt;                    /* LUT_FMT_* */
    uint8_t style;                  /* LUT_STYLE_*: target camera Photo Style (picker filter) */
    char    title[24];              /* Display title from S5L1 header or TITLE "..." */
} S5LutEntry;

/* Target Photo Style a LUT was graded for. Stored in S5LHeader.reserved[S5L_HDR_STYLE_IDX]
 * (0 in every pre-existing .S5L = unknown), read from "#LUMIXPHOTOSTYLE <TAG>" in .CUBE
 * headers, or taken from a "(TAG)" title suffix as a fallback. Codes are an on-disk format:
 * append only, never renumber. Tags follow Panasonic's LUMIX Real Time LUT convention. */
enum {
    LUT_STYLE_NONE      = 0u,
    LUT_STYLE_VLOG      = 1u,   /* VLOG      V-Log */
    LUT_STYLE_STD       = 2u,   /* STD       Standard */
    LUT_STYLE_NAT       = 3u,   /* NAT       Natural */
    LUT_STYLE_VIVD      = 4u,   /* VIVD      Vivid */
    LUT_STYLE_LCLASN    = 5u,   /* LCLASN    L.ClassicNeo */
    LUT_STYLE_FLAT      = 6u,   /* FLAT      Flat */
    LUT_STYLE_LAND      = 7u,   /* LAND      Scenery / Landscape */
    LUT_STYLE_PORT      = 8u,   /* PORT      Portrait */
    LUT_STYLE_MONO      = 9u,   /* MONO      Monochrome */
    LUT_STYLE_LMONO     = 10u,  /* LMONO     L.Monochrome */
    LUT_STYLE_LMONOD    = 11u,  /* LMONOD    L.Monochrome D */
    LUT_STYLE_LMONOS    = 12u,  /* LMONOS    L.Monochrome S */
    LUT_STYLE_CNED2     = 13u,  /* CNED2     Cinelike D2 */
    LUT_STYLE_CNEV2     = 14u,  /* CNEV2     Cinelike V2 */
    LUT_STYLE_709L      = 15u,  /* 709L      Like709 */
    LUT_STYLE_HLG       = 16u,  /* 2100HLG   Like2100 (HLG) */
    LUT_STYLE_MAX       = 16u,
};

/* Canonical tag per LUT_STYLE_* (picker header, "(TAG)" suffix, bake_s5l.py --style) */
static const char LUT_STYLE_TAGS[LUT_STYLE_MAX + 1u][8] = {
    "", "VLOG", "STD", "NAT", "VIVD", "LCLASN", "FLAT", "LAND", "PORT",
    "MONO", "LMONO", "LMONOD", "LMONOS", "CNED2", "CNEV2", "709L", "2100HLG",
};

/* 生效格调 (s_all_styles) */
enum {
    LUT_APPLY_VLOG_CUSTOM = 0,  /* V-Log & Custom 1..10 only */
    LUT_APPLY_ALL         = 1,  /* every Photo Style */
    LUT_APPLY_MATCH       = 2,  /* only the style the LUT is tagged for; picker lists matching LUTs */
};

/* Internal 4x4 Bayer dithering strength modes (selected automatically from s_dither + photo_style) */
enum {
    LUT_DITHER_OFF    = 0,  /* 关闭: 纯四舍五入 (+4/+8), Identity 0-LSB 精确无损 */
    LUT_DITHER_STD    = 1,  /* 标准(4x4): 对称 4x4 有序 Bayer (±0.625 LSB), 非 Log 格调自动启用 */
    LUT_DITHER_STRONG = 2,  /* 强(V-Log): 宽幅 4x4 有序 Bayer (±1.50 LSB), V-Log 格调自动启用 */
};
#define S5L_HDR_STYLE_IDX 23u /* header +0x3F; reserved[0..19] carry CACHE meta in LUT/CACHE files */

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t flags;
    uint32_t crc32;
    char     title[24];
    uint8_t  reserved[24];
} S5LHeader;

typedef struct {
    uint32_t magic;      /* S5L_CACHE_MAGIC ("CACH") */
    uint32_t src_size;   /* Exact byte size of source .VLT / .CUB / .CUBE */
    uint32_t head_crc;   /* CRC32 of first min(src_size, 4096) bytes */
    uint32_t tail_crc;   /* CRC32 of last min(src_size, 4096) bytes */
    uint32_t src_grid;   /* Parsed source 3D grid dimension (e.g. 17, 33, 65) */
} S5LCacheMeta;

typedef struct {
    S5LHeader hdr;
    uint16_t  beef9[S5L_BEEF9_WORDS];      /* +0x0040 (2,944 B, 32B aligned, pristine 100%) */
    uint32_t  ycbcr[S5L_YCBCR33_NODES];    /* +0x0BC0 (143,748 B, active strength-blended) */
    uint32_t  ycbcr_raw[S5L_YCBCR33_NODES];/* +0x23D44 (143,748 B, pristine 100% cache) */
    uint8_t   tail_pad64[56];              /* Pad to 64B D-Cache line alignment */
    uint8_t   y17[S5L_YCBCR17_NODES] __attribute__((aligned(64))); /* 4.9 KB L1-hot 17^3 Y table */
    uint8_t   tail_buf[IO_CHUNK_SIZE] __attribute__((aligned(64))); /* 4 KB rolling CRC32 tail window */
} S5LLoadBuf;

enum {
    PROF_PH_INV  = 0u,
    PROF_PH_PIX  = 1u,
    PROF_PH_CLN  = 2u,
    PROF_PH_WAIT = 3u,
    PROF_PH_STMP = 4u,
    PROF_PH_CNT  = 5u,
};

typedef struct {
    uint64_t cyc_inv;
    uint64_t cyc_pix;
    uint64_t cyc_cln;
} Lut17StripProf;

typedef struct {
    const S5PhotoSlice *slices;
    uint32_t            slice_count;
    uint32_t            strip_end[S5_PHOTO_MAX_SLICES];
    uint32_t            w;
    int                 y_cached;
    int                 c_cached;
    int                 use_dith;
    uint8_t             grid;
    uint8_t             is_nv16;
    uint8_t             is_mono;
    uint8_t             _pad;
    Lut17StripProf     *main_prof;
} S5LutDispatchCtx;

/* Per-worker row counters isolated onto separate 64-byte Cortex-A7 cache lines (zero false sharing) */
typedef struct {
    uint32_t rows;
    uint32_t _pad[15];
} Lut17WorkerRows;

static Lut17WorkerRows s_worker_rows[3] __attribute__((aligned(64)));

/* ============================================================================
 * Persistent Static State (.bss — keeps RTOS stack tiny & hook next slots valid)
 * ============================================================================ */
static const S5CoreApi *s_api           = 0;
static S5CoreApi        s_api_store;
static S5KvHandle       s_kv            = S5_KV_INVALID_HANDLE;
static S5PhotoHandle    s_photo_h       = S5_PHOTO_INVALID_HANDLE;
static s5_lv_style_fn   s_next_hlg      = 0;
static s5_lv_style_fn   s_next_style    = 0;
static s5_lv_apply_fn   s_next_lv_apply = 0;
static S5HookId         s_id_hlg        = S5_HOOK_INVALID_ID;
static S5HookId         s_id_style      = S5_HOOK_INVALID_ID;
static S5HookId         s_id_lv_apply   = S5_HOOK_INVALID_ID;
static S5SchedHandle    s_hb_timer      = S5_SCHED_INVALID_HANDLE;

/* Managed DRAM heap buffers (allocated lazily via api->heap_alloc so lut17.s5p stays ~73 KiB
 * in RWX Arena 2 and consumes 0 B heap when no LUTs exist on SD!) */
static S5LLoadBuf      *s_lut_buf     = 0;
static S5LutEntry      *s_catalog     = 0;
static S5LHeader        s_scan_hdr    __attribute__((aligned(64)));
static uint8_t          s_io_buf[IO_CHUNK_SIZE]       __attribute__((aligned(64)));
static uint16_t         s_beef_act[S5L_BEEF9_WORDS]   __attribute__((aligned(64)));
static uint32_t         s_w_stk[2][1024]              __attribute__((aligned(64)));
static uint8_t          s_labidx_mask[(MAX_SD_LUTS + 7u) / 8u];
static uint32_t         s_catalog_cnt = 0u;

enum {
    PICKER_KEY_AF_MODE  = 0, /* Default: Rear [•] AF Mode / Focus Point (b0 0x00020000) */
    PICKER_KEY_FN1_DEL  = 1, /* Rear [🗑/↩/Fn1] button in Live View ONLY (b0 0x00000080) */
    PICKER_KEY_FN2      = 2, /* Front lens-side Fn2 button (b0 0x00100000) */
    PICKER_KEY_DISP     = 3, /* DISP button (b0 0x00000040) */
    PICKER_KEY_OFF      = 4, /* Disabled */
};

/* HUD 屏幕提示位置（item_id 14）：默认左上，避开左下角音频电平表 */
#define BADGE_POS_TL 0
#define BADGE_POS_TR 1
#define BADGE_POS_BL 2
#define BADGE_POS_BR 3

/* User-configurable settings (auto-persisted via DevKit UI KV) */
static int32_t          s_enabled     = 1;
static uint8_t          s_catalog_deferred = 0u;
static int32_t          s_mode        = 1;   /* 0=OFF, 1..s_catalog_cnt = active SD LUT */
static int32_t          s_strength    = 100; /* 0..100% */
static int32_t          s_dither      = 1; /* 4x4 Bayer ordered dithering (auto-strong on V-Log) */
static int32_t          s_all_styles  = LUT_APPLY_ALL; /* 生效格调: LUT_APPLY_* */
static int32_t          s_lv_sync     = 0;   /* Optional Live View ISP 0xBEEF sync (default OFF) */
static int32_t          s_stamp_fmt   = 0;   /* 0=OFF, 1..6 = Retro Quartz Red Date Stamp format */
static int32_t          s_stamp_size  = 1;   /* 0=Small, 1=Medium(default), 2=Large */
static int32_t          s_smp_en      = 1;   /* 3-Core SMP multi-threading (toggleable for A/B) */
static int32_t          s_picker_key  = PICKER_KEY_AF_MODE; /* Live View LUT picker hotkey */
static int32_t          s_badge_pos   = BADGE_POS_TL; /* 屏幕提示位置: BADGE_POS_* */

static S5UiHandle       s_hud_h       = S5_UI_INVALID_HANDLE;
static S5KeyHandle      s_key_h       = S5_KEY_INVALID_HANDLE;
static S5KeyHandle      s_key_modal_h = S5_KEY_INVALID_HANDLE; /* picker 打开期间的模态钩子（高优先级） */
static S5KeyHandle      s_act_h       = S5_KEY_INVALID_HANDLE;
static uint8_t          s_picker_open = 0u;
static uint16_t         s_picker_scroll = 0u;
static volatile uint8_t s_hud_redraw_pending = 0u; /* 重配置锁被占导致本帧没画，由 50ms 心跳补画 */
static uint32_t         s_diag_note_cnt = 0u;      /* picker 状态诊断计数（上限 24 行） */
static uint32_t         s_diag_key_cnt  = 0u;      /* 按键事件诊断计数（上限 40 行） */

/* Runtime telemetry & shared Photo Pipeline SDK state (LV / SMP) */
static uint8_t          s_lut_ready    = 0u;
static uint8_t          s_lut_grid     = 17u; /* 17 or 33 */
static uint8_t          s_lut_is_mono  = 0u;  /* 1 iff all active LUT nodes have Cb==128 && Cr==128 */
static uint8_t          s_beef_ready   = 0u;
static uint8_t          s_sd_err       = 0u;  /* 0=ok, 1=open fail, 2=hdr/size bad, 3=crc bad */
static uint8_t          s_loaded_drv   = 0u;  /* 0='A', 1='B' */
static uint8_t          s_last_rebaked = 0u;  /* 1 if last load performed a runtime .VLT/.CUB/.CUBE rebake */
static uint32_t         s_calls_a      = 0u;
static uint32_t         s_calls_b      = 0u;
static uint32_t         s_jpg_hits     = 0u;
static uint32_t         s_last_skip    = 0u; /* 0=none/ok, 1=off, 2=style, 7=est_skip */
static uint32_t         s_last_w       = 0u;
static uint32_t         s_last_h       = 0u;
static char             s_active_title[24];
static uint32_t         s_last_tab_ms    = 0u;
static uint32_t         s_last_rescan_ms = 0u;
static uint32_t         s_last_watch_ms  = 0u;
static uint32_t         s_labidx_len     = 0u;
static uint32_t         s_labidx_crc     = 0u;
static uint8_t          s_tab_seen       = 0u;
static volatile uint8_t s_rescan_due     = 0u;

static S5ProfSession    s_cur_prof;
static S5LvLutState     s_lv;
static S5SmpPool        s_smp         __attribute__((aligned(64)));
static volatile uint32_t s_unloading       = 0u;
static volatile uint32_t s_reconfig_active = 0u;

/* HUD picker writes KV to RAM only; the Luminol menu flushes on close (s5_ui_close -> cfg_save),
 * but the picker never opens the menu, so dirty KV needs an explicit flush to SD or a power
 * cycle loses the pick. Debounced while scrolling, immediate once the picker collapses. */
#define KV_FLUSH_DEBOUNCE_TICKS 12u   /* 12 x 50 ms heartbeat = 600 ms idle */
static volatile uint32_t s_kv_flush_pending = 0u;
static uint32_t          s_kv_flush_wait    = 0u;

static inline int lut17_reconfig_try_enter(void) {
    if (s_unloading)
        return 0;
    if (s5_atomic_fetch_add_u32(&s_reconfig_active, 1u) != 0u) {
        s5_atomic_fetch_add_u32(&s_reconfig_active, 0xFFFFFFFFu);
        s5_dsb_sy();
        return 0;
    }
    s5_dmb_sy();
    if (s_unloading) {
        s5_atomic_fetch_add_u32(&s_reconfig_active, 0xFFFFFFFFu);
        s5_dsb_sy();
        return 0;
    }
    return 1;
}

static inline int lut17_reconfig_enter(void) {
    for (uint32_t waited = 0u; waited < 2000u; waited += 2u) {
        if (lut17_reconfig_try_enter())
            return 1;
        if (s_unloading)
            return 0;
        if (s_api && s_api->yield_ms)
            s_api->yield_ms(2u);
        else
            s5_cpu_yield();
    }
    return 0;
}

static inline void lut17_reconfig_leave(void) {
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_reconfig_active, 0xFFFFFFFFu);
    s5_dsb_sy();
}

/* Hardware micro-profiler snapshot for live UI status & unified S5_DK.LOG telemetry */
static S5ProfSession    s_prof;

/* ============================================================================
 * Small Zero-Dependency Helpers (Strict Alignment Safe)
 * ============================================================================ */

static inline uint8_t clamp_u8(int32_t v) {
    uint32_t out;
    __asm__("usat %0, #8, %1" : "=r"(out) : "r"(v));
    return (uint8_t)out;
}

static inline uint32_t get32_le(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void mem_copy_u8(void *dst, const void *src, uint32_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (uint32_t i = 0u; i < n; ++i)
        d[i] = s[i];
}

static void mem_zero_u8(void *dst, uint32_t n) {
    uint8_t *d = (uint8_t *)dst;
    for (uint32_t i = 0u; i < n; ++i)
        d[i] = 0u;
}

static void str_copy(char *dst, const char *src, uint32_t cap) {
    if (cap == 0u) return;
    uint32_t i = 0u;
    while (src[i] && i + 1u < cap) {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

static void str_append(char *dst, uint32_t *pos, uint32_t cap, const char *s) {
    while (*s && *pos + 1u < cap)
        dst[(*pos)++] = *s++;
    dst[*pos] = '\0';
}

static void str_append_u32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    char tmp[12];
    uint32_t n = 0u;
    if (v == 0u) {
        if (*pos + 1u < cap) dst[(*pos)++] = '0';
        dst[*pos] = '\0';
        return;
    }
    while (v > 0u && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u && *pos + 1u < cap)
        dst[(*pos)++] = tmp[--n];
    dst[*pos] = '\0';
}

/* Compact IEEE 802.3 CRC32 (nibble-table, 64 B rodata, zero stack overhead) */
static uint32_t calc_crc32_step(uint32_t crc, const uint8_t *data, uint32_t len) {
    static const uint32_t LUT[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
        0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
        0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
    };
    for (uint32_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        crc = (crc >> 4) ^ LUT[crc & 0xFu];
        crc = (crc >> 4) ^ LUT[crc & 0xFu];
    }
    return crc;
}

static uint32_t calc_crc32(const uint8_t *data, uint32_t len) {
    return ~calc_crc32_step(0xFFFFFFFFu, data, len);
}

/* ============================================================================
 * 9^3 0xBEEF Live View ISP Packer + 17^3 Strength Blender (Pure Integer)
 * ============================================================================ */

/* Verified Panasonic DC-S5 V2.9 (MC801) 0x06E39EB4 9^3 octant slot map */
static const uint16_t BEEF9_SLOT_OFF[729] = {
    0, 125, 1, 126, 2, 127, 3, 128, 96, 405, 505, 406, 506, 407, 507, 408,
    508, 485, 16, 141, 17, 142, 18, 143, 19, 144, 100, 421, 521, 422, 522, 423,
    523, 424, 524, 489, 32, 157, 33, 158, 34, 159, 35, 160, 104, 437, 537, 438,
    538, 439, 539, 440, 540, 493, 48, 173, 49, 174, 50, 175, 51, 176, 108, 453,
    553, 454, 554, 455, 555, 456, 556, 497, 64, 189, 65, 190, 66, 191, 67, 192,
    116, 225, 325, 226, 326, 227, 327, 228, 328, 305, 585, 665, 586, 666, 587, 667,
    588, 668, 649, 241, 341, 242, 342, 243, 343, 244, 344, 309, 601, 681, 602, 682,
    603, 683, 604, 684, 653, 257, 357, 258, 358, 259, 359, 260, 360, 313, 617, 697,
    618, 698, 619, 699, 620, 700, 657, 273, 373, 274, 374, 275, 375, 276, 376, 317,
    633, 713, 634, 714, 635, 715, 636, 716, 661, 289, 389, 290, 390, 291, 391, 292,
    392, 321, 4, 129, 5, 130, 6, 131, 7, 132, 97, 409, 509, 410, 510, 411,
    511, 412, 512, 486, 20, 145, 21, 146, 22, 147, 23, 148, 101, 425, 525, 426,
    526, 427, 527, 428, 528, 490, 36, 161, 37, 162, 38, 163, 39, 164, 105, 441,
    541, 442, 542, 443, 543, 444, 544, 494, 52, 177, 53, 178, 54, 179, 55, 180,
    109, 457, 557, 458, 558, 459, 559, 460, 560, 498, 68, 193, 69, 194, 70, 195,
    71, 196, 117, 229, 329, 230, 330, 231, 331, 232, 332, 306, 589, 669, 590, 670,
    591, 671, 592, 672, 650, 245, 345, 246, 346, 247, 347, 248, 348, 310, 605, 685,
    606, 686, 607, 687, 608, 688, 654, 261, 361, 262, 362, 263, 363, 264, 364, 314,
    621, 701, 622, 702, 623, 703, 624, 704, 658, 277, 377, 278, 378, 279, 379, 280,
    380, 318, 637, 717, 638, 718, 639, 719, 640, 720, 662, 293, 393, 294, 394, 295,
    395, 296, 396, 322, 8, 133, 9, 134, 10, 135, 11, 136, 98, 413, 513, 414,
    514, 415, 515, 416, 516, 487, 24, 149, 25, 150, 26, 151, 27, 152, 102, 429,
    529, 430, 530, 431, 531, 432, 532, 491, 40, 165, 41, 166, 42, 167, 43, 168,
    106, 445, 545, 446, 546, 447, 547, 448, 548, 495, 56, 181, 57, 182, 58, 183,
    59, 184, 110, 461, 561, 462, 562, 463, 563, 464, 564, 499, 72, 197, 73, 198,
    74, 199, 75, 200, 118, 233, 333, 234, 334, 235, 335, 236, 336, 307, 593, 673,
    594, 674, 595, 675, 596, 676, 651, 249, 349, 250, 350, 251, 351, 252, 352, 311,
    609, 689, 610, 690, 611, 691, 612, 692, 655, 265, 365, 266, 366, 267, 367, 268,
    368, 315, 625, 705, 626, 706, 627, 707, 628, 708, 659, 281, 381, 282, 382, 283,
    383, 284, 384, 319, 641, 721, 642, 722, 643, 723, 644, 724, 663, 297, 397, 298,
    398, 299, 399, 300, 400, 323, 12, 137, 13, 138, 14, 139, 15, 140, 99, 417,
    517, 418, 518, 419, 519, 420, 520, 488, 28, 153, 29, 154, 30, 155, 31, 156,
    103, 433, 533, 434, 534, 435, 535, 436, 536, 492, 44, 169, 45, 170, 46, 171,
    47, 172, 107, 449, 549, 450, 550, 451, 551, 452, 552, 496, 60, 185, 61, 186,
    62, 187, 63, 188, 111, 465, 565, 466, 566, 467, 567, 468, 568, 500, 76, 201,
    77, 202, 78, 203, 79, 204, 119, 237, 337, 238, 338, 239, 339, 240, 340, 308,
    597, 677, 598, 678, 599, 679, 600, 680, 652, 253, 353, 254, 354, 255, 355, 256,
    356, 312, 613, 693, 614, 694, 615, 695, 616, 696, 656, 269, 369, 270, 370, 271,
    371, 272, 372, 316, 629, 709, 630, 710, 631, 711, 632, 712, 660, 285, 385, 286,
    386, 287, 387, 288, 388, 320, 645, 725, 646, 726, 647, 727, 648, 728, 664, 301,
    401, 302, 402, 303, 403, 304, 404, 324, 80, 205, 81, 206, 82, 207, 83, 208,
    120, 469, 569, 470, 570, 471, 571, 472, 572, 501, 84, 209, 85, 210, 86, 211,
    87, 212, 121, 473, 573, 474, 574, 475, 575, 476, 576, 502, 88, 213, 89, 214,
    90, 215, 91, 216, 122, 477, 577, 478, 578, 479, 579, 480, 580, 503, 92, 217,
    93, 218, 94, 219, 95, 220, 123, 481, 581, 482, 582, 483, 583, 484, 584, 504,
    112, 221, 113, 222, 114, 223, 115, 224, 124
};

/* Pack active 9^3 0xBEEF ISP Live View table from pristine s_lut_buf->beef9 (100% or
 * fast RGB linear blend at <100% strength), falling back to YCbCr sampling if needed.
 * Keeps s_beef_act[0..1] == {0xBEEF, 1} intact throughout rebuilds and cleans D-Cache. */
static void rebuild_beef9_active(void) {
    if (!s_lut_ready || !s_lut_buf) {
        s_beef_ready = 0u;
        return;
    }

    int32_t pct = s_strength;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;

    if ((s_lut_buf->hdr.flags & S5L_FLAG_BEEF9) != 0u &&
        s_lut_buf->beef9[0] == 0xBEEFu && s_lut_buf->beef9[1] == 1u) {
        if (pct == 100) {
            for (uint32_t i = 2u; i < S5L_BEEF9_WORDS; ++i)
                s_beef_act[i] = s_lut_buf->beef9[i];
        } else {
            uint32_t alpha = (uint32_t)((pct * 256 + 50) / 100);
            uint32_t inv   = 256u - alpha;
            for (uint32_t i = 2u + 729u * 2u; i < S5L_BEEF9_WORDS; ++i)
                s_beef_act[i] = 0u;
            for (uint32_t bi = 0u; bi < 9u; ++bi) {
                uint32_t id_b6 = (bi * 63u + 4u) >> 3;
                for (uint32_t gi = 0u; gi < 9u; ++gi) {
                    uint32_t id_g6 = (gi * 63u + 4u) >> 3;
                    for (uint32_t ri = 0u; ri < 9u; ++ri) {
                        uint32_t id_r6 = (ri * 63u + 4u) >> 3;
                        uint32_t slot = BEEF9_SLOT_OFF[bi * 81u + gi * 9u + ri];
                        uint32_t w0 = s_lut_buf->beef9[2u + slot * 2u];
                        uint32_t w1 = s_lut_buf->beef9[2u + slot * 2u + 1u];
                        uint32_t r6 = (((w0 & 0x3Fu) * alpha) + id_r6 * inv + 128u) >> 8;
                        uint32_t b6 = ((((w0 >> 6) & 0x3Fu) * alpha) + id_b6 * inv + 128u) >> 8;
                        uint32_t g6_raw = ((w0 >> 12) & 0x0Fu) | ((w1 & 0x03u) << 4);
                        uint32_t g6 = ((g6_raw * alpha) + id_g6 * inv + 128u) >> 8;
                        s_beef_act[2u + slot * 2u]      = (uint16_t)((r6 & 0x3Fu) | ((b6 & 0x3Fu) << 6) | ((g6 & 0x0Fu) << 12));
                        s_beef_act[2u + slot * 2u + 1u] = (uint16_t)((g6 >> 4) & 0x03u);
                    }
                }
            }
        }
        s_beef_act[0] = 0xBEEFu;
        s_beef_act[1] = 1u;
        __asm__ volatile("dmb sy" ::: "memory");
        if (s_api && s_api->dcache_clean)
            s_api->dcache_clean((uint32_t)(uintptr_t)&s_beef_act[0], S5L_BEEF9_WORDS * 2u);
        s_lv.pending_dirty = 1u;
        s_beef_ready = 1u;
        return;
    }

    /* Fallback path: bake 9^3 0xBEEF from active 17^3 or 33^3 s_lut_buf->ycbcr */
    for (uint32_t i = 2u + 729u * 2u; i < S5L_BEEF9_WORDS; ++i)
        s_beef_act[i] = 0u;

    const int is33     = (s_lut_grid == 33u);
    const uint32_t scb = is33 ? 33u : 17u;
    const uint32_t scr = is33 ? 1089u : 289u;
    const uint32_t sdg = scr + scb + 1u;
    const uint32_t sh  = is33 ? 3u : 4u;
    const uint32_t msk = is33 ? 7u : 15u;
    const uint32_t thr = is33 ? 252u : 248u;
    const uint32_t scl = is33 ? 8u : 16u;
    const uint32_t rnd = is33 ? 4u : 8u;

    for (uint32_t bi = 0u; bi < 9u; ++bi) {
        int32_t b = (int32_t)((bi == 8u) ? 255u : (bi << 5));
        for (uint32_t gi = 0u; gi < 9u; ++gi) {
            int32_t g = (int32_t)((gi == 8u) ? 255u : (gi << 5));
            for (uint32_t ri = 0u; ri < 9u; ++ri) {
                int32_t r = (int32_t)((ri == 8u) ? 255u : (ri << 5));
                uint32_t y_u  = (uint32_t)clamp_u8((77 * r + 150 * g + 29 * b + 128) >> 8);
                uint32_t cb_u = (uint32_t)clamp_u8(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128);
                uint32_t cr_u = (uint32_t)clamp_u8(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128);

                const uint32_t *p = s_lut_buf->ycbcr + (cr_u >> sh) * scr + (cb_u >> sh) * scb + (y_u >> sh);
                uint32_t yw  = (y_u  & msk) + (y_u  >= thr ? 1u : 0u);
                uint32_t cbw = (cb_u & msk) + (cb_u >= thr ? 1u : 0u);
                uint32_t crw = (cr_u & msk) + (cr_u >= thr ? 1u : 0u);
                uint32_t v0 = p[0], v3 = p[sdg], v1, v2, w1, w2, w3;
                if (cbw >= crw) {
                    if (yw >= cbw)      { v1 = p[1];   v2 = p[scb + 1u]; w1 = yw;  w2 = cbw; w3 = crw; }
                    else if (yw >= crw) { v1 = p[scb]; v2 = p[scb + 1u]; w1 = cbw; w2 = yw;  w3 = crw; }
                    else                { v1 = p[scb]; v2 = p[scr + scb]; w1 = cbw; w2 = crw; w3 = yw;  }
                } else {
                    if (yw >= crw)      { v1 = p[1];   v2 = p[scr + 1u]; w1 = yw;  w2 = crw; w3 = cbw; }
                    else if (yw >= cbw) { v1 = p[scr]; v2 = p[scr + 1u]; w1 = crw; w2 = yw;  w3 = cbw; }
                    else                { v1 = p[scr]; v2 = p[scr + scb]; w1 = crw; w2 = cbw; w3 = yw;  }
                }
                uint32_t k0 = scl - w1, k1 = w1 - w2, k2 = w2 - w3, k3 = w3;
                uint32_t ycr = (v0 & 0x00FF00FFu) * k0 + (v1 & 0x00FF00FFu) * k1 +
                               (v2 & 0x00FF00FFu) * k2 + (v3 & 0x00FF00FFu) * k3 + (rnd | (rnd << 16));
                uint32_t cbv = ((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                               ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3 + rnd;

                int32_t yo  = (int32_t)((ycr >> sh) & 0xFFu);
                int32_t cbo = (int32_t)((cbv >> sh) & 0xFFu) - 128;
                int32_t cro = (int32_t)((ycr >> (16u + sh)) & 0xFFu) - 128;

                uint32_t ro = (uint32_t)clamp_u8(yo + ((359 * cro + 128) >> 8));
                uint32_t go = (uint32_t)clamp_u8(yo - ((88 * cbo + 183 * cro + 128) >> 8));
                uint32_t bo = (uint32_t)clamp_u8(yo + ((454 * cbo + 128) >> 8));

                uint32_t r6 = (ro * 63u + 127u) / 255u;
                uint32_t g6 = (go * 63u + 127u) / 255u;
                uint32_t b6 = (bo * 63u + 127u) / 255u;
                uint32_t slot = BEEF9_SLOT_OFF[bi * 81u + gi * 9u + ri];
                s_beef_act[2u + slot * 2u]      = (uint16_t)((r6 & 0x3Fu) | ((b6 & 0x3Fu) << 6) | ((g6 & 0x0Fu) << 12));
                s_beef_act[2u + slot * 2u + 1u] = (uint16_t)((g6 >> 4) & 0x03u);
            }
        }
    }
    s_beef_act[0] = 0xBEEFu;
    s_beef_act[1] = 1u;
    __asm__ volatile("dmb sy" ::: "memory");
    if (s_api && s_api->dcache_clean)
        s_api->dcache_clean((uint32_t)(uintptr_t)&s_beef_act[0], S5L_BEEF9_WORDS * 2u);
    s_lv.pending_dirty = 1u;
    s_beef_ready = 1u;
}

/* Blend pristine s_lut_buf->ycbcr_raw -> active s_lut_buf->ycbcr according to s_strength (0..100%)
 * without mutating ycbcr_raw (zero SD re-read or .VLT/.CUBE re-bake on strength adjustment).
 * Also detects 100% monochrome LUTs (all nodes Cb==128 && Cr==128) for bit-exact L1-only fast path. */
static void rebuild_active_lut(void) {
    if (!s_lut_ready || !s_lut_buf) {
        s_beef_ready  = 0u;
        s_lut_is_mono = 0u;
        return;
    }

    int32_t pct = s_strength;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;

    const uint32_t grid = (s_lut_grid == 33u) ? 33u : 17u;
    const uint32_t sh   = (grid == 33u) ? 3u : 4u;
    int is_mono = 1;

    if (pct == 100) {
        const uint32_t nodes = grid * grid * grid;
        for (uint32_t i = 0u; i < nodes; ++i) {
            uint32_t v = s_lut_buf->ycbcr_raw[i];
            if ((v & 0x00FFFF00u) != 0x00808000u)
                is_mono = 0;
            s_lut_buf->ycbcr[i] = v;
            if (grid == 17u)
                s_lut_buf->y17[i] = (uint8_t)(v & 0xFFu);
        }
        s_lut_is_mono = (uint8_t)is_mono;
        rebuild_beef9_active();
        return;
    }

    uint32_t alpha = (uint32_t)((pct * 256 + 50) / 100);
    uint32_t inv   = 256u - alpha;
    uint32_t idx   = 0u;

    for (uint32_t cr_i = 0u; cr_i < grid; ++cr_i) {
        uint32_t id_cr = (cr_i == grid - 1u) ? 255u : (cr_i << sh);
        for (uint32_t cb_i = 0u; cb_i < grid; ++cb_i) {
            uint32_t id_cb = (cb_i == grid - 1u) ? 255u : (cb_i << sh);
            for (uint32_t y_i = 0u; y_i < grid; ++y_i) {
                uint32_t id_y = (y_i == grid - 1u) ? 255u : (y_i << sh);
                uint32_t raw  = s_lut_buf->ycbcr_raw[idx];
                uint32_t ry   = raw & 0xFFu;
                uint32_t rcb  = (raw >> 8) & 0xFFu;
                uint32_t rcr  = (raw >> 16) & 0xFFu;

                uint32_t oy   = (ry * alpha + id_y * inv + 128u) >> 8;
                uint32_t ocb  = (rcb * alpha + id_cb * inv + 128u) >> 8;
                uint32_t ocr  = (rcr * alpha + id_cr * inv + 128u) >> 8;
                uint32_t outv = (oy & 0xFFu) | ((ocb & 0xFFu) << 8) | ((ocr & 0xFFu) << 16);
                if ((outv & 0x00FFFF00u) != 0x00808000u)
                    is_mono = 0;
                if (grid == 17u)
                    s_lut_buf->y17[idx] = (uint8_t)oy;
                s_lut_buf->ycbcr[idx++] = outv;
            }
        }
    }
    s_lut_is_mono = (uint8_t)is_mono;
    rebuild_beef9_active();
}

/* ============================================================================
 * Optional Live View ISP 3D-LUT Hardware Sync (via common/s5_lv_lut.h)
 * ============================================================================ */

/* ----------------------------------------------------------------------------
 * Camera Photo Style byte (0x08CC1864) -> LUT_STYLE_*  &  生效格调 apply gate
 * ---------------------------------------------------------------------------- */

static uint8_t lut17_style_of_ps(uint8_t ps) {
    if (s5_photo_style_is_vlog(ps))
        return LUT_STYLE_VLOG;            /* 0x0A / 0x0B (is_vlog_style 0x066A07F4) */
    /* DC-S5 V2.90 native Photo Style byte. The camera's menu order table at
     * 03_program 0x0708B90C lists these IDs. The native MakerNote switch at
     * 0x067A3B28 independently translates them to EXIF tag 0x0089. */
    switch (ps) {
    case 0x00u: return LUT_STYLE_STD;
    case 0x01u: return LUT_STYLE_VIVD;
    case 0x02u: return LUT_STYLE_NAT;
    case 0x03u: return LUT_STYLE_MONO;
    case 0x04u: return LUT_STYLE_LMONO;
    case 0x05u: return LUT_STYLE_LAND;
    case 0x06u: return LUT_STYLE_PORT;
    case 0x09u: return LUT_STYLE_709L;
    case 0x0Cu: return LUT_STYLE_HLG; /* Like2100, distinct from HLG Photo variants */
    case 0x0Du: return LUT_STYLE_LMONOD;
    case 0x0Eu: return LUT_STYLE_FLAT;
    case 0x0Fu: return LUT_STYLE_CNED2;
    case 0x10u: return LUT_STYLE_CNEV2;
    case 0x1Cu: return LUT_STYLE_LCLASN;
    case 0x1Du: return LUT_STYLE_LMONOS;
    default:    return LUT_STYLE_NONE;
    }
}

/* Tag of the selected LUT (LUT_STYLE_NONE when off / untagged) */
static uint8_t lut17_active_lut_style(void) {
    if (!s_catalog || s_mode <= 0 || (uint32_t)s_mode > s_catalog_cnt)
        return LUT_STYLE_NONE;
    return s_catalog[s_mode - 1].style;
}

/* 生效格调 gate: should the active LUT be applied while the camera is in Photo Style ps? */
static int lut17_style_allows(uint8_t ps) {
    if (s_all_styles != LUT_APPLY_MATCH)
        return s5_photo_style_matches_lut(ps, s_all_styles);
    uint8_t want = lut17_active_lut_style();
    return (want == LUT_STYLE_NONE || lut17_style_of_ps(ps) == want) ? 1 : 0;
}

static int lv_lut_should_enable(uint32_t style) {
    return s_lv_sync && s_enabled && s_mode != MODE_OFF &&
           s_strength > 0 && s_beef_ready &&
           s5_lv_lut_beef_valid(&s_lv) &&
           lut17_style_allows((uint8_t)style);
}

/* AVIO 取景 3D-LUT 状态诊断：开机复位有没有跑、Slot 1 指向谁、VA 类型/状态寄存器、
 * 平面 setter 缓存、抑制位，以及表内容校验和。用来确认"开机暗部发黄"到底卡在哪一步。 */
static uint32_t s_lv_diag_cnt = 0u;
static void str_append_hex32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v);

/* FNV-1a over the 9^3 hardware table: tells "表内容对不对" apart from "硬件有没有重新取表". */
static uint32_t lut17_beef_checksum(void) {
    if (!s_lv.beef_addr) return 0u;
    const volatile uint16_t *p = (const volatile uint16_t *)(uintptr_t)s_lv.beef_addr;
    uint32_t ck = 0x811C9DC5u;
    for (uint32_t i = 0u; i < (S5_LV_BEEF9_BYTES / 2u); ++i)
        ck = (ck ^ (uint32_t)p[i]) * 16777619u;
    return ck;
}

static void lut17_lv_diag(const char *tag) {
    if (s_lv_diag_cnt >= 32u || !s_api || !s_api->log_str) return;
    s_lv_diag_cnt++;
    const volatile uint32_t *sp = (const volatile uint32_t *)(uintptr_t)S5_VA_LV_SLOT_PTRS;
    const volatile uint8_t  *pc = (const volatile uint8_t  *)(uintptr_t)0x08AA0C90u;
    uint32_t s1     = sp ? sp[1] : 0u;
    uint32_t v_lcd  = *(const volatile uint32_t *)(uintptr_t)S5_VA_LV_LCD_VA_TYPE;
    uint32_t v_hdmi = *(const volatile uint32_t *)(uintptr_t)S5_VA_LV_HDMI_VA_TYPE;
    uint32_t st_lcd = *(const volatile uint32_t *)(uintptr_t)0x08BDC330u;
    uint32_t st_hdm = *(const volatile uint32_t *)(uintptr_t)0x08BDC334u;
    uint32_t pc_l   = (uint32_t)pc[0x24] | ((uint32_t)pc[0x25] << 8) | ((uint32_t)pc[0x26] << 16);
    uint32_t pc_h   = (uint32_t)pc[0x27] | ((uint32_t)pc[0x28] << 8) | ((uint32_t)pc[0x29] << 16);
    uint32_t dm     = *(const volatile uint8_t *)(uintptr_t)S5_VA_LV_DISP_MODE;
    uint32_t sup    = *(const volatile uint8_t *)(uintptr_t)S5_VA_LV_SUPPRESS;
    char line[224];
    uint32_t p = 0u;
    line[0] = '\0';
    str_append(line, &p, sizeof(line), "[lut17] lv ");
    str_append(line, &p, sizeof(line), tag);
    str_append(line, &p, sizeof(line), " bs=");
    str_append_u32(line, &p, sizeof(line), (uint32_t)s_lv.boot_sync);
    str_append(line, &p, sizeof(line), " dm=");
    str_append_u32(line, &p, sizeof(line), dm);
    str_append(line, &p, sizeof(line), " ap=");
    str_append_u32(line, &p, sizeof(line), (uint32_t)s_lv.applied);
    str_append(line, &p, sizeof(line), " pd=");
    str_append_u32(line, &p, sizeof(line), (uint32_t)s_lv.pending_dirty);
    str_append(line, &p, sizeof(line), " po=");
    str_append_u32(line, &p, sizeof(line), (uint32_t)s_lv.plane_off_hits);
    str_append(line, &p, sizeof(line), " s1=0x");
    str_append_hex32(line, &p, sizeof(line), s1);
    str_append(line, &p, sizeof(line), " beef=0x");
    str_append_hex32(line, &p, sizeof(line), s_lv.beef_addr);
    str_append(line, &p, sizeof(line), " vl=0x");
    str_append_hex32(line, &p, sizeof(line), v_lcd);
    str_append(line, &p, sizeof(line), " vh=0x");
    str_append_hex32(line, &p, sizeof(line), v_hdmi);
    str_append(line, &p, sizeof(line), " st=0x");
    str_append_hex32(line, &p, sizeof(line), (st_lcd & 0xFFFFu) | ((st_hdm & 0xFFFFu) << 16));
    str_append(line, &p, sizeof(line), " pc=0x");
    str_append_hex32(line, &p, sizeof(line), (pc_l & 0xFFFFFFu) | ((pc_h & 0xFFu) << 24));
    str_append(line, &p, sizeof(line), " sup=");
    str_append_u32(line, &p, sizeof(line), sup);
    str_append(line, &p, sizeof(line), " ck=0x");
    str_append_hex32(line, &p, sizeof(line), lut17_beef_checksum());
    str_append(line, &p, sizeof(line), "\n");
    s_api->log_str(line);
}

/* 开机后取景 3D-LUT 复检：相机自己的显示初始化有时会在我们绑好 Slot 1 之后把平面 3D-LUT
 * 重新配置掉——表现就是开机取景暗部发黄、拍一张（回放把平面关一次再开）才恢复。
 * 这里在开机后按 250ms→4s 递增间隔无条件重新绑表 + 真关再开 5 次，并把当时的状态打进日志，
 * 用来看清"被覆盖"到底发生在哪一步。 */
#define LUT17_LV_RECHECK_MAX 5u
static uint32_t s_lv_recheck_left = 0u;
static uint32_t s_lv_recheck_ms   = 0u;
static uint32_t s_lv_recheck_gap  = 250u;
static uint32_t s_lv_recheck_hits = 0u;

static void lut17_lv_recheck_arm(void) {
    s_lv_recheck_left = LUT17_LV_RECHECK_MAX;
    s_lv_recheck_ms   = 0u;
    s_lv_recheck_gap  = 250u;
}

static void lut17_lv_recheck(void) {
    if (!s_enabled || !s_lut_ready || !s_beef_ready) return;
    if (s5_lv_read_disp_mode(&s_lv) == 2u) return;      /* 回放中不动 */
    if (s5_lv_read_suppress(&s_lv) != 0u) return;
    if (!lv_lut_should_enable(s5_lv_read_photo_style(&s_lv))) return;
    s5_lv_lut_mark_force_dirty(&s_lv);
    s5_lv_call_plane_set(&s_lv, 0u, 1u);                /* 真关：逼硬件下次打开时重取 Slot 1 */
    s5_lv_lut_bind_slot1(&s_lv);
    s5_lv_call_fw_apply(&s_lv, 1u, 1u, 1u);             /* 再开 */
    s_lv_recheck_hits++;
    lut17_lv_diag("recheck");
}

static void sync_liveview_isp(void) {
    uint32_t style = s5_lv_read_photo_style(&s_lv);
    int want = lv_lut_should_enable(style);
    uint8_t was_new = (s_lv.pending_dirty || s_lv.boot_sync) ? 1u : 0u;
    s5_lv_lut_sync(&s_lv, want);
    if (was_new != 0u || s_lv_diag_cnt < 3u)
        lut17_lv_diag(want ? "sync-on" : "sync-off");
}

/* ============================================================================
 * Dynamic SD LUT Catalog (.S5L / .VLT / .CUB / exFAT .CUBE, up to 256 slots)
 * + Streaming Fixed-Point Runtime Rebaker & Persistent A:\LUT\CACHE\*.S5L
 * ============================================================================ */

static char ascii_upper(char c) {
    return (c >= 'a' && c <= 'z') ? (char)(c - ('a' - 'A')) : c;
}

static int str_cmp_ci(const char *a, const char *b) {
    while (*a && *b) {
        uint8_t ca = (uint8_t)ascii_upper(*a);
        uint8_t cb = (uint8_t)ascii_upper(*b);
        if (ca != cb)
            return (ca < cb) ? -1 : 1;
        ++a; ++b;
    }
    if (*a == '\0' && *b == '\0') return 0;
    return (*a == '\0') ? -1 : 1;
}

static int str_eq_ci(const char *a, const char *b) {
    return str_cmp_ci(a, b) == 0;
}

static int has_stream_fs(void) {
    return (s_api &&
            s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, file_close) + sizeof(s_api->file_close)) &&
            s_api->file_open && s_api->file_read && s_api->file_seek && s_api->file_close) ? 1 : 0;
}

static int has_dir_list(void) {
    return (s_api &&
            s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, dir_list) + sizeof(s_api->dir_list)) &&
            s_api->dir_list != 0) ? 1 : 0;
}

/* Validate & normalize *.S5L / *.VLT / *.CUB (8.3 FAT32) or exFAT long filenames (<= 63 chars).
 * Sets *out_fmt to LUT_FMT_* and preserves exact filename case when upper_ascii == 0 (for dir_list). */
static int norm_lut_name(const char *in, char out[S5_DIR_NAME_MAX], uint8_t *out_fmt, int upper_ascii) {
    if (!in || in[0] == '\0' || in[0] == '.')
        return 0;

    uint32_t len = 0u;
    uint32_t last_dot = 0xFFFFFFFFu;
    while (in[len] != '\0') {
        char c = in[len];
        if (c == '\\' || c == '/' || c == ':' || (uint8_t)c < 0x20u || (uint8_t)c >= 0x7Fu)
            return 0;
        if (c == '.')
            last_dot = len;
        if (len + 1u >= S5_DIR_NAME_MAX)
            return 0;
        out[len] = upper_ascii ? ascii_upper(c) : c;
        len++;
    }
    out[len] = '\0';

    if (last_dot == 0xFFFFFFFFu || last_dot == 0u)
        return 0;
    uint32_t ext_off = last_dot + 1u;
    uint32_t ext_len = len - ext_off;
    const char *e = in + ext_off;
    char e0 = ascii_upper(e[0]);
    char e1 = ascii_upper(e[1]);
    char e2 = ascii_upper(e[2]);
    char e3 = (ext_len == 4u) ? ascii_upper(e[3]) : '\0';

    if (ext_len == 3u && e0 == 'S' && e1 == '5' && e2 == 'L') {
        if (out_fmt) *out_fmt = LUT_FMT_S5L;
        return 1;
    }
    if (ext_len == 3u && e0 == 'V' && e1 == 'L' && e2 == 'T') {
        if (out_fmt) *out_fmt = LUT_FMT_VLT;
        return 1;
    }
    if ((ext_len == 3u && e0 == 'C' && e1 == 'U' && e2 == 'B') ||
        (ext_len == 4u && e0 == 'C' && e1 == 'U' && e2 == 'B' && e3 == 'E')) {
        if (out_fmt) *out_fmt = LUT_FMT_CUBE;
        return 1;
    }
    return 0;
}

static void build_lut_path(char dst[80], uint8_t drv, const char *fname) {
    uint32_t pos = 0u;
    dst[pos++] = (drv == 0u) ? 'A' : 'B';
    dst[pos++] = ':';
    dst[pos++] = '\\';
    dst[pos++] = 'L';
    dst[pos++] = 'U';
    dst[pos++] = 'T';
    dst[pos++] = '\\';
    for (uint32_t i = 0u; fname[i] && pos < 79u; ++i)
        dst[pos++] = fname[i];
    dst[pos] = '\0';
}

static int is_fat83_stem_char(char c) {
    char u = ascii_upper(c);
    return (u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || u == '_' || u == '-';
}

/* Deterministic strict FAT32 8.3 cache path: <A|B>:\LUT\CACHE\<stem+tag>.S5L (stem <= 8 [A-Z0-9_-]) */
static void build_cache_path(char dst[32], uint8_t drv, const char *fname, uint8_t fmt) {
    static const char HEX[] = "0123456789ABCDEF";
    uint32_t pos = 0u;
    dst[pos++] = (drv == 0u) ? 'A' : 'B';
    dst[pos++] = ':'; dst[pos++] = '\\';
    dst[pos++] = 'L'; dst[pos++] = 'U'; dst[pos++] = 'T'; dst[pos++] = '\\';
    dst[pos++] = 'C'; dst[pos++] = 'A'; dst[pos++] = 'C'; dst[pos++] = 'H'; dst[pos++] = 'E'; dst[pos++] = '\\';

    uint32_t last_dot = 0xFFFFFFFFu;
    uint32_t fn_len = 0u;
    char up_fn[S5_DIR_NAME_MAX];
    while (fname[fn_len] != '\0' && fn_len + 1u < S5_DIR_NAME_MAX) {
        if (fname[fn_len] == '.')
            last_dot = fn_len;
        up_fn[fn_len] = ascii_upper(fname[fn_len]);
        fn_len++;
    }
    up_fn[fn_len] = '\0';

    uint32_t stem_len = (last_dot != 0xFFFFFFFFu) ? last_dot : fn_len;
    int simple_stem = (stem_len >= 1u && stem_len <= 7u) ? 1 : 0;
    for (uint32_t i = 0u; i < stem_len && simple_stem; ++i) {
        if (!is_fat83_stem_char(up_fn[i]))
            simple_stem = 0;
    }

    char tag = (fmt == LUT_FMT_VLT) ? 'V'
             : ((last_dot != 0xFFFFFFFFu && (fn_len - last_dot) == 5u) ? 'E' : 'C');
    if (simple_stem) {
        for (uint32_t i = 0u; i < stem_len && pos < 27u; ++i)
            dst[pos++] = up_fn[i];
        dst[pos++] = tag;
    } else {
        uint32_t pfx_cnt = 0u;
        for (uint32_t i = 0u; i < stem_len && pfx_cnt < 4u && pos < 27u; ++i) {
            if (is_fat83_stem_char(up_fn[i])) {
                dst[pos++] = up_fn[i];
                pfx_cnt++;
            }
        }
        if (pfx_cnt == 0u)
            dst[pos++] = 'L';
        uint32_t h = calc_crc32((const uint8_t *)up_fn, fn_len) & 0xFFFFu;
        dst[pos++] = HEX[(h >> 12) & 0xFu];
        dst[pos++] = HEX[(h >> 8) & 0xFu];
        dst[pos++] = HEX[(h >> 4) & 0xFu];
        dst[pos++] = HEX[h & 0xFu];
    }
    dst[pos++] = '.'; dst[pos++] = 'S'; dst[pos++] = '5'; dst[pos++] = 'L'; dst[pos] = '\0';
}

static int ascii_ci_starts(const char *s, const char *pfx) {
    uint32_t i = 0u;
    while (pfx[i] != '\0') {
        if (ascii_upper(s[i]) != pfx[i])
            return 0;
        i++;
    }
    return 1;
}

/* Bounded case-insensitive token match: s[0..len) must equal upper-case tok exactly */
static int ascii_ci_token_eq(const char *s, uint32_t len, const char *tok) {
    uint32_t i = 0u;
    while (i < len && tok[i] != '\0') {
        if (ascii_upper(s[i]) != tok[i])
            return 0;
        i++;
    }
    return (i == len && tok[i] == '\0') ? 1 : 0;
}

/* Map a LUMIX Photo Style token ("STD", "VIVD", "CNED2", "VLOG", ...) to LUT_STYLE_* */
static uint8_t lut_style_from_token(const char *s, uint32_t len) {
    for (uint32_t i = 1u; i <= LUT_STYLE_MAX; ++i) {
        if (ascii_ci_token_eq(s, len, LUT_STYLE_TAGS[i]))
            return (uint8_t)i;
    }
    /* Same-style spellings used by other LUMIX models (GH7: "HLG"; S1II: "2100HLGF") */
    if (ascii_ci_token_eq(s, len, "HLG") || ascii_ci_token_eq(s, len, "2100HLGF"))
        return LUT_STYLE_HLG;
    return LUT_STYLE_NONE;
}

/* Fallback: last "(TAG)" / "(TAG?)" group in a display title, e.g. "Warm Skin (STD)" */
static uint8_t lut_style_from_title(const char *t) {
    uint32_t open = 0xFFFFFFFFu;
    uint32_t close = 0xFFFFFFFFu;
    for (uint32_t i = 0u; t[i] != '\0' && i < 24u; ++i) {
        if (t[i] == '(') { open = i; close = 0xFFFFFFFFu; }
        else if (t[i] == ')' && open != 0xFFFFFFFFu) close = i;
    }
    if (open == 0xFFFFFFFFu || close == 0xFFFFFFFFu || close <= open + 1u)
        return LUT_STYLE_NONE;
    uint32_t len = close - open - 1u;
    if (t[close - 1u] == '?' && len > 1u)
        len--; /* "(VLOG?)" = tagged but unsure: still filed under V-Log */
    return lut_style_from_token(t + open + 1u, len);
}

static uint8_t lut_style_sanitize(uint8_t s) {
    return (s <= LUT_STYLE_MAX) ? s : LUT_STYLE_NONE;
}

static uint32_t parse_u32_tok(const char *s) {
    uint32_t v = 0u;
    while (*s == ' ' || *s == '\t') s++;
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (uint32_t)(*s - '0');
        s++;
    }
    return v;
}

/* Fast 512-byte header probe for .VLT / .CUB / .CUBE without loading multi-MB body */
static int __attribute__((noinline)) probe_vlt_cube_header(const char *buf, uint32_t len,
                                                           const char *fname, uint8_t fmt,
                                                           uint8_t drv, S5LutEntry *out_e) {
    if (!buf || len == 0u || !out_e)
        return 0;

    uint8_t src_grid = 17u;
    uint8_t style = LUT_STYLE_NONE;
    int saw_valid = 0;
    int has_explicit_size = 0;
    char title[24];
    title[0] = '\0';
    for (uint32_t i = 0u; fname[i] && fname[i] != '.' && i < 23u; ++i) {
        title[i] = fname[i];
        title[i + 1u] = '\0';
    }

    uint32_t pos = 0u;
    while (pos < len) {
        while (pos < len && (buf[pos] == ' ' || buf[pos] == '\t' || buf[pos] == '\r' || buf[pos] == '\n'))
            pos++;
        if (pos >= len) break;
        if (pos == 0u && len >= 3u && (uint8_t)buf[0] == 0xEFu && (uint8_t)buf[1] == 0xBBu && (uint8_t)buf[2] == 0xBFu) {
            pos += 3u;
            continue;
        }
        uint32_t line_start = pos;
        while (pos < len && buf[pos] != '\r' && buf[pos] != '\n')
            pos++;
        uint32_t line_end = pos;
        if (buf[line_start] == '#') {
            saw_valid = 1;
            /* LUMIX Lab / Real Time LUT convention: "#LUMIXPHOTOSTYLE STD" */
            if (line_end > line_start + 16u && ascii_ci_starts(buf + line_start, "#LUMIXPHOTOSTYLE")) {
                uint32_t t0 = line_start + 16u;
                while (t0 < line_end && (buf[t0] == ' ' || buf[t0] == '\t')) t0++;
                uint32_t t1 = t0;
                while (t1 < line_end && buf[t1] != ' ' && buf[t1] != '\t') t1++;
                style = lut_style_from_token(buf + t0, t1 - t0);
            }
            continue;
        }
        if (ascii_ci_starts(buf + line_start, "TITLE")) {
            saw_valid = 1;
            uint32_t q1 = line_start + 5u;
            while (q1 < line_end && buf[q1] != '"') q1++;
            if (q1 < line_end) {
                q1++;
                uint32_t ti = 0u;
                while (q1 < line_end && buf[q1] != '"' && ti < 23u)
                    title[ti++] = buf[q1++];
                title[ti] = '\0';
            }
            continue;
        }
        if (ascii_ci_starts(buf + line_start, "VLT_")) {
            saw_valid = 1;
            if (!has_explicit_size)
                src_grid = 17u;
            continue;
        }
        if (ascii_ci_starts(buf + line_start, "LUT_3D_SIZE") && line_end > line_start + 11u) {
            saw_valid = 1;
            uint32_t n = parse_u32_tok(buf + line_start + 11u);
            if (n >= 2u && n <= 65u) {
                src_grid = (uint8_t)n;
                has_explicit_size = 1;
            }
            continue;
        }
        if (ascii_ci_starts(buf + line_start, "LUT_3D") && line_end > line_start + 6u) {
            saw_valid = 1;
            uint32_t n = parse_u32_tok(buf + line_start + 6u);
            if (n >= 2u && n <= 65u) {
                src_grid = (uint8_t)n;
                has_explicit_size = 1;
            }
            continue;
        }
        if (ascii_ci_starts(buf + line_start, "LUT_1D") ||
            ascii_ci_starts(buf + line_start, "DOMAIN_")) {
            saw_valid = 1;
            continue;
        }
        char c0 = buf[line_start];
        if ((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '+' || c0 == '.') {
            saw_valid = 1;
            break; /* Header ended cleanly */
        }
    }
    if (!saw_valid)
        return 0;

    str_copy(out_e->fname, fname, sizeof(out_e->fname));
    out_e->drv  = drv;
    out_e->grid = (src_grid >= 33u) ? 33u : 17u;
    out_e->fmt  = fmt;
    str_copy(out_e->title, title[0] ? title : fname, sizeof(out_e->title));
    out_e->style = (style != LUT_STYLE_NONE) ? style : lut_style_from_title(out_e->title);
    return 1;
}

static int lut_ensure_catalog(void) {
    if (s_catalog)
        return 1;
    if (!s_api ||
        s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, heap_alloc) + sizeof(s_api->heap_alloc)) ||
        !s_api->heap_alloc) {
        return 0;
    }
    s_catalog = (S5LutEntry *)s_api->heap_alloc((uint32_t)(sizeof(S5LutEntry) * MAX_SD_LUTS), 64u);
    return (s_catalog != 0) ? 1 : 0;
}

static int catalog_contains(const char *fname) {
    if (!s_catalog)
        return 0;
    for (uint32_t i = 0u; i < s_catalog_cnt; ++i) {
        if (str_eq_ci(s_catalog[i].fname, fname))
            return 1;
    }
    return 0;
}

/* Probe 64-byte S5L1 or 512-byte VLT/CUBE header and append to catalog ONLY if valid */
static int __attribute__((noinline)) try_add_catalog_entry_ex(const char *raw_name, int prefer_drv,
                                                               int exact_drv, int upper_ascii) {
    if (s_catalog_cnt >= MAX_SD_LUTS || !s_api)
        return 0;
    char norm[S5_DIR_NAME_MAX];
    uint8_t fmt = LUT_FMT_S5L;
    if (!norm_lut_name(raw_name, norm, &fmt, upper_ascii))
        return 0;
    if (catalog_contains(norm))
        return 1; /* already present -> counts as existing */

    uint32_t drv_order[2] = { (prefer_drv == 1) ? 1u : 0u, (prefer_drv == 1) ? 0u : 1u };
    uint32_t max_k = exact_drv ? 1u : 2u;
    for (uint32_t k = 0u; k < max_k; ++k) {
        char path[80];
        uint32_t got = 0u;
        uint8_t drv = (uint8_t)drv_order[k];
        build_lut_path(path, drv, norm);
        if (fmt == LUT_FMT_S5L) {
            if (s_api->file_read_all(path, &s_scan_hdr, (uint32_t)sizeof(s_scan_hdr), &got) == 0 &&
                got == (uint32_t)sizeof(s_scan_hdr) &&
                s_scan_hdr.magic == S5L_MAGIC &&
                s_scan_hdr.version == S5L_VERSION &&
                (s_scan_hdr.flags & (S5L_FLAG_YCBCR17 | S5L_FLAG_YCBCR33)) != 0u) {
                if (!lut_ensure_catalog())
                    return 0;
                S5LutEntry *e = &s_catalog[s_catalog_cnt++];
                str_copy(e->fname, norm, sizeof(e->fname));
                e->drv  = drv;
                e->grid = (s_scan_hdr.flags & S5L_FLAG_YCBCR33) ? 33u : 17u;
                e->fmt  = LUT_FMT_S5L;
                s_scan_hdr.title[23] = '\0';
                str_copy(e->title, s_scan_hdr.title[0] ? s_scan_hdr.title : norm, sizeof(e->title));
                e->style = lut_style_sanitize(s_scan_hdr.reserved[S5L_HDR_STYLE_IDX]);
                if (e->style == LUT_STYLE_NONE)
                    e->style = lut_style_from_title(e->title);
                return 1;
            }
        } else {
            if (has_stream_fs()) {
                uint32_t pfd = 0u;
                if (s_api->file_open(path, S5_FOPEN_READ, &pfd) == 0) {
                    got = s_api->file_read(pfd, s_io_buf, 512u);
                    s_api->file_close(pfd);
                }
            } else {
                (void)s_api->file_read_all(path, s_io_buf, 512u, &got);
            }
            if (got > 0u) {
                S5LutEntry tmp;
                if (probe_vlt_cube_header((const char *)s_io_buf, got, norm, fmt, drv, &tmp)) {
                    if (!lut_ensure_catalog())
                        return 0;
                    mem_copy_u8(&s_catalog[s_catalog_cnt], &tmp, (uint32_t)sizeof(tmp));
                    s5_dmb_sy();
                    s_catalog_cnt++;
                    return 1;
                }
            }
        }
    }
    return 0;
}

static int try_add_catalog_entry(const char *raw_name, int prefer_drv) {
    return try_add_catalog_entry_ex(raw_name, prefer_drv, 0, 1);
}

static void scan_manifest_file(const char *path, int prefer_drv) {
    if (!s_api ||
        s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, heap_free) + sizeof(s_api->heap_free)) ||
        !s_api->heap_alloc || !s_api->heap_free)
        return;
    char *mbuf = (char *)s_api->heap_alloc(4096u, 64u);
    if (!mbuf)
        return;
    uint32_t got = 0u;
    if (s_api->file_read_all(path, mbuf, 4095u, &got) != 0 || got == 0u) {
        s_api->heap_free(mbuf);
        return;
    }
    mbuf[got] = '\0';

    uint32_t i = 0u;
    while (i < got && s_catalog_cnt < MAX_SD_LUTS) {
        while (i < got && (mbuf[i] == ' ' || mbuf[i] == '\t' || mbuf[i] == '\r' || mbuf[i] == '\n'))
            ++i;
        if (i >= got) break;
        if (mbuf[i] == '#') {
            while (i < got && mbuf[i] != '\n') ++i;
            continue;
        }
        char tok[S5_DIR_NAME_MAX];
        uint32_t t = 0u;
        while (i < got && mbuf[i] != '\r' && mbuf[i] != '\n' &&
               mbuf[i] != '#' && mbuf[i] != ' ' && mbuf[i] != '\t') {
            if (t + 1u < sizeof(tok)) tok[t++] = mbuf[i];
            ++i;
        }
        tok[t] = '\0';
        while (i < got && mbuf[i] != '\n') ++i;
        if (t >= 5u)
            (void)try_add_catalog_entry(tok, prefer_drv);
    }
    s_api->heap_free(mbuf);
}

typedef struct {
    char    name[S5_DIR_NAME_MAX];
    uint8_t drv;
    uint8_t fmt;
    uint8_t pad[2];
} S5DirLutCand;

typedef struct {
    S5DirLutCand *cands;
    uint32_t      cnt;
    uint32_t      cap;
    uint8_t       cur_drv;
} S5DirScanCtx;

/* Phase 1 (runs under non-reentrant fs_io_lock): pure in-memory filtering ONLY, zero file I/O! */
static int lut17_dir_cb(const S5DirEntry *entry, void *ctx) {
    if (!entry || !ctx)
        return 0;
    S5DirScanCtx *dctx = (S5DirScanCtx *)ctx;
    if ((entry->attr & (S5_DIR_ATTR_DIR | S5_DIR_ATTR_HIDDEN | S5_DIR_ATTR_SYSTEM | S5_DIR_ATTR_VOLUME)) != 0u)
        return 1;
    if (entry->name[0] == '\0' || entry->name[0] == '.')
        return 1;
    if (entry->size == 0u || entry->size > (16u * 1024u * 1024u))
        return 1;

    char norm[S5_DIR_NAME_MAX];
    uint8_t fmt = LUT_FMT_S5L;
    if (!norm_lut_name(entry->name, norm, &fmt, 0))
        return 1;
    if (catalog_contains(norm))
        return 1;
    for (uint32_t i = 0u; i < dctx->cnt; ++i) {
        if (str_eq_ci(dctx->cands[i].name, norm))
            return 1; /* A: preferred over B: on duplicate filename */
    }
    if (s_catalog_cnt + dctx->cnt >= dctx->cap)
        return 0;

    S5DirLutCand *dst = &dctx->cands[dctx->cnt++];
    str_copy(dst->name, norm, sizeof(dst->name));
    dst->drv = dctx->cur_drv;
    dst->fmt = fmt;
    dst->pad[0] = 0u;
    dst->pad[1] = 0u;
    return (s_catalog_cnt + dctx->cnt < dctx->cap) ? 1 : 0;
}

static void mem_copy_u8(void *dst, const void *src, uint32_t n);

/* Phase 2: enumerate A:\LUT & B:\LUT safely, sort combined candidates alphabetically, then probe headers. */
static int __attribute__((noinline)) scan_dir_luts(void) {
    if (!has_dir_list() || !s_api->heap_alloc || !s_api->heap_free)
        return 0;
    S5DirLutCand *cands = (S5DirLutCand *)s_api->heap_alloc(MAX_SD_LUTS * (uint32_t)sizeof(S5DirLutCand), 8u);
    if (!cands)
        return 0;

    S5DirScanCtx dctx;
    dctx.cands   = cands;
    dctx.cnt     = 0u;
    dctx.cap     = MAX_SD_LUTS;
    dctx.cur_drv = 0u;
    (void)s_api->dir_list("A:\\LUT", lut17_dir_cb, &dctx);

    if (s_catalog_cnt + dctx.cnt < dctx.cap) {
        dctx.cur_drv = 1u;
        (void)s_api->dir_list("B:\\LUT", lut17_dir_cb, &dctx);
    }

    for (uint32_t i = 1u; i < dctx.cnt; ++i) {
        S5DirLutCand key;
        mem_copy_u8(&key, &cands[i], (uint32_t)sizeof(S5DirLutCand));
        uint32_t j = i;
        while (j > 0u) {
            int cmp = str_cmp_ci(cands[j - 1u].name, key.name);
            if (cmp < 0 || (cmp == 0 && cands[j - 1u].drv <= key.drv))
                break;
            mem_copy_u8(&cands[j], &cands[j - 1u], (uint32_t)sizeof(S5DirLutCand));
            j--;
        }
        mem_copy_u8(&cands[j], &key, (uint32_t)sizeof(S5DirLutCand));
    }

    for (uint32_t i = 0u; i < dctx.cnt && s_catalog_cnt < MAX_SD_LUTS; ++i)
        (void)try_add_catalog_entry_ex(cands[i].name, (int)cands[i].drv, 1, 0);

    s_api->heap_free(cands);
    return 1;
}

/* Overlay LUMIX Lab friendly LUT names from A:\LUT\LABIDX.BIN ("LLIX") onto LLxx.CUB/VLT entries */
static void __attribute__((noinline)) apply_labidx_titles(void) {
    s_labidx_len = 0u;
    s_labidx_crc = 0u;
    if (!s_api || !s_api->file_read_all) return;
    uint32_t got = 0u;
    if (s_api->file_read_all("A:\\LUT\\LABIDX.BIN", s_io_buf, IO_CHUNK_SIZE, &got) != 0 || got < 12u)
        return;
    s_labidx_len = got;
    s_labidx_crc = calc_crc32(s_io_buf, got);
    if (!s_catalog || s_catalog_cnt == 0u) return;
    if (get32_le(s_io_buf) != 0x58494C4Cu || get32_le(s_io_buf + 4u) != 1u) /* "LLIX" v1 */
        return;
    uint32_t cnt = get32_le(s_io_buf + 8u);
    if (cnt > 39u) cnt = 39u;
    for (uint32_t s = 0u; s < cnt; ++s) {
        uint32_t off = 12u + s * 92u;
        if (off + 92u > got) break;
        if (s_io_buf[off] == 0u) continue; /* unused slot */
        s_io_buf[off + 27u] = 0u; /* force NUL-termination for fname83[16] */
        s_io_buf[off + 91u] = 0u; /* force NUL-termination for name[64] */
        const char *fn = (const char *)(s_io_buf + off + 12u);
        const char *nm = (const char *)(s_io_buf + off + 28u);
        if (fn[0] == '\0' || nm[0] == '\0') continue;
        for (uint32_t k = 0u; k < s_catalog_cnt; ++k) {
            if (s_catalog[k].drv == 0u && str_eq_ci(s_catalog[k].fname, fn)) {
                str_copy(s_catalog[k].title, nm, sizeof(s_catalog[k].title));
                s_labidx_mask[k >> 3] |= (uint8_t)(1u << (k & 7u));
                break;
            }
        }
    }
}

static void scan_sd_luts(void) {
    s_catalog_cnt = 0u;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(s_labidx_mask); ++i)
        s_labidx_mask[i] = 0u;
    if (!s_api) return;

    /* 1. Manifest files (explicit user priority ordering across A:/B:) */
    scan_manifest_file("A:\\LUT\\S5L.TXT", 0);
    scan_manifest_file("B:\\LUT\\S5L.TXT", 1);
    scan_manifest_file("A:\\LUT\\LIST.TXT", 0);
    scan_manifest_file("B:\\LUT\\LIST.TXT", 1);

    /* 2. Native directory enumeration via Core api->dir_list (discovers arbitrary *.S5L / *.VLT / *.CUB / *.CUBE) */
    if (scan_dir_luts()) {
        apply_labidx_titles();
        return;
    }

    /* 3. Legacy fallback ONLY when Core lacks api->dir_list: numbered 001..100 auto-scan */
    static const char *const EXTS[4] = { ".S5L", ".VLT", ".CUB", ".CUBE" };
    uint32_t consec_miss = 0u;
    for (uint32_t n = 1u; n <= AUTO_SCAN_MAX && s_catalog_cnt < MAX_SD_LUTS; ++n) {
        int slot_hit = 0;
        for (uint32_t ei = 0u; ei < 4u && s_catalog_cnt < MAX_SD_LUTS; ++ei) {
            char num[12];
            num[0] = (char)('0' + (n / 100u));
            num[1] = (char)('0' + ((n / 10u) % 10u));
            num[2] = (char)('0' + (n % 10u));
            const char *ext = EXTS[ei];
            uint32_t ep = 3u;
            for (uint32_t j = 0u; ext[j]; ++j)
                num[ep++] = ext[j];
            num[ep] = '\0';
            if (try_add_catalog_entry(num, 0))
                slot_hit = 1;
        }
        if (slot_hit) {
            consec_miss = 0u;
        } else {
            uint32_t lim = (s_catalog_cnt == 0u) ? AUTO_SCAN_EMPTY_LIMIT : AUTO_SCAN_MISS_LIMIT;
            if (++consec_miss >= lim)
                break;
        }
    }
    apply_labidx_titles();
}

static int lut_ensure_buf(void) {
    if (s_lut_buf)
        return 1;
    if (!s_api ||
        s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, heap_alloc) + sizeof(s_api->heap_alloc)) ||
        !s_api->heap_alloc) {
        return 0;
    }
    s_lut_buf = (S5LLoadBuf *)s_api->heap_alloc((uint32_t)sizeof(S5LLoadBuf), 64u);
    return (s_lut_buf != 0) ? 1 : 0;
}

/* ============================================================================
 * Runtime Streaming .VLT / .CUB / .CUBE Parser, Integer Q15 Rebaker & .S5L Cache
 * ============================================================================ */

static uint32_t div_u64_u32(uint64_t num, uint32_t den) {
    if (den == 0u) return 0u;
    uint64_t rem = 0u, quo = 0u;
    for (int b = 63; b >= 0; --b) {
        rem = (rem << 1) | ((num >> b) & 1u);
        if (rem >= (uint64_t)den) {
            rem -= (uint64_t)den;
            quo |= (1ULL << b);
        }
    }
    return (uint32_t)quo;
}

typedef struct {
    char      line_buf[128];
    uint32_t  line_len;
    int32_t   dom_min_q15[3];
    int32_t   dom_max_q15[3];
    uint16_t *rgb;
    uint32_t  lut_n;
    uint32_t  expected;
    uint32_t  count;
    uint32_t  skip_1d;
    uint8_t   is_vlt;
    uint8_t   has_explicit_size;
    uint8_t   has_domain;
    uint8_t   seen_float;
    uint8_t   error;
    char      title[24];
    uint32_t  total_bytes;
    uint32_t  head_crc;
    uint32_t  tail_len;
} S5CubeParseState;

static S5CubeParseState s_parse __attribute__((aligned(64)));

static inline uint16_t clamp_q15(int32_t v) {
    if (v <= 0) return 0u;
    if (v >= 32768) return 32768u;
    return (uint16_t)v;
}

/* Pure 32-bit integer fixed-point parser -> Q15 (1.0 == 32768), zero libgcc 64-bit div. */
static int __attribute__((noinline)) parse_fp_q15(const char **pp, int32_t *out_q15, int *out_is_float) {
    const char *p = *pp;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') return 0;

    int neg = 0;
    if (*p == '-') { neg = 1; p++; }
    else if (*p == '+') { p++; }

    uint32_t ip = 0u;
    int saw_digit = 0;
    while (*p >= '0' && *p <= '9') {
        saw_digit = 1;
        if (ip < 65000u) ip = ip * 10u + (uint32_t)(*p - '0');
        p++;
    }
    uint32_t frac = 0u, scale = 1u;
    int is_flt = 0;
    if (*p == '.') {
        is_flt = 1;
        p++;
        while (*p >= '0' && *p <= '9') {
            saw_digit = 1;
            if (scale < 100000u) {
                frac = frac * 10u + (uint32_t)(*p - '0');
                scale *= 10u;
            }
            p++;
        }
    }
    if (!saw_digit) return 0;

    uint32_t frac_q15 = (frac * 32768u + (scale >> 1)) / scale;
    uint32_t mag_q15 = (ip << 15) + frac_q15;
    if (*p == 'e' || *p == 'E') {
        is_flt = 1;
        p++;
        int eneg = 0;
        if (*p == '-') { eneg = 1; p++; }
        else if (*p == '+') { p++; }
        int exp = 0;
        while (*p >= '0' && *p <= '9') {
            if (exp < 12) exp = exp * 10 + (*p - '0');
            p++;
        }
        for (int e = 0; e < exp && e < 12; ++e) {
            if (eneg) mag_q15 = (mag_q15 + 5u) / 10u;
            else      mag_q15 = (mag_q15 < 200000000u) ? (mag_q15 * 10u) : 200000000u;
        }
    }
    *out_q15 = neg ? -(int32_t)mag_q15 : (int32_t)mag_q15;
    if (out_is_float) *out_is_float = is_flt;
    *pp = p;
    return 1;
}

static int parse_ensure_rgb_buf(uint32_t lut_n) {
    if (s_parse.rgb) return 1;
    if (lut_n < 2u || lut_n > 65u) return 0;
    uint32_t nodes = lut_n * lut_n * lut_n;
    if (!s_api || !s_api->heap_alloc) return 0;
    s_parse.lut_n    = lut_n;
    s_parse.expected = nodes;
    s_parse.rgb      = (uint16_t *)s_api->heap_alloc(nodes * 3u * (uint32_t)sizeof(uint16_t), 64u);
    return (s_parse.rgb != 0) ? 1 : 0;
}

static void __attribute__((noinline)) parse_vlt_cube_line(char *line, uint32_t len) {
    if (s_parse.error) return;
    if (len >= 3u && (uint8_t)line[0] == 0xEFu && (uint8_t)line[1] == 0xBBu && (uint8_t)line[2] == 0xBFu) {
        line += 3;
        len  -= 3u;
    }
    uint32_t s = 0u;
    while (s < len && (line[s] == ' ' || line[s] == '\t')) s++;
    while (len > s && (line[len - 1u] == ' ' || line[len - 1u] == '\t' || line[len - 1u] == '\r'))
        len--;
    line[len] = '\0';
    const char *p = line + s;
    if (*p == '\0' || *p == '#')
        return;

    if (ascii_ci_starts(p, "TITLE")) {
        const char *q1 = p + 5u;
        while (*q1 && *q1 != '"') q1++;
        if (*q1 == '"') {
            q1++;
            uint32_t ti = 0u;
            while (*q1 && *q1 != '"' && ti < 23u)
                s_parse.title[ti++] = *q1++;
            s_parse.title[ti] = '\0';
        }
        return;
    }
    if (ascii_ci_starts(p, "VLT_")) {
        s_parse.is_vlt = 1u;
        if (!s_parse.has_explicit_size)
            s_parse.lut_n = 17u;
        return;
    }
    if (ascii_ci_starts(p, "LUT_1D_SIZE")) {
        s_parse.skip_1d = parse_u32_tok(p + 11u);
        return;
    }
    if (ascii_ci_starts(p, "LUT_3D_SIZE")) {
        uint32_t n = parse_u32_tok(p + 11u);
        if (n < 2u || n > 65u || s_parse.rgb) { s_parse.error = 1u; return; }
        s_parse.lut_n = n;
        s_parse.has_explicit_size = 1u;
        return;
    }
    if (ascii_ci_starts(p, "LUT_3D")) {
        uint32_t n = parse_u32_tok(p + 6u);
        if (n >= 2u && n <= 65u && !s_parse.rgb) {
            s_parse.lut_n = n;
            s_parse.has_explicit_size = 1u;
        }
        return;
    }
    if (ascii_ci_starts(p, "DOMAIN_MIN") || ascii_ci_starts(p, "DOMAIN_MAX")) {
        int is_max = ascii_ci_starts(p, "DOMAIN_MAX");
        const char *q = p + 10u;
        int32_t *dst = is_max ? s_parse.dom_max_q15 : s_parse.dom_min_q15;
        (void)parse_fp_q15(&q, &dst[0], 0);
        (void)parse_fp_q15(&q, &dst[1], 0);
        (void)parse_fp_q15(&q, &dst[2], 0);
        s_parse.has_domain = 1u;
        return;
    }

    char c0 = *p;
    if (!((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '+' || c0 == '.'))
        return;

    if (s_parse.skip_1d > 0u) {
        s_parse.skip_1d--;
        return;
    }

    int32_t r15 = 0, g15 = 0, b15 = 0;
    int f0 = 0, f1 = 0, f2 = 0;
    if (!parse_fp_q15(&p, &r15, &f0) || !parse_fp_q15(&p, &g15, &f1) || !parse_fp_q15(&p, &b15, &f2))
        return;

    if (!s_parse.rgb && !parse_ensure_rgb_buf(s_parse.lut_n)) {
        s_parse.error = 1u;
        return;
    }
    if (s_parse.count >= s_parse.expected)
        return;

    if (f0 || f1 || f2)
        s_parse.seen_float = 1u;
    if (!s_parse.is_vlt && !s_parse.seen_float && !s_parse.has_domain && !f0 && !f1 && !f2 &&
        (r15 > (16 << 15) || g15 > (16 << 15) || b15 > (16 << 15))) {
        s_parse.is_vlt = 1u;
    }

    uint16_t *out = s_parse.rgb + s_parse.count * 3u;
    int32_t vals[3] = { r15, g15, b15 };
    for (uint32_t ch = 0u; ch < 3u; ++ch) {
        int32_t q15 = vals[ch];
        if (s_parse.is_vlt)
            q15 = (q15 <= 0) ? 0 : (int32_t)(((uint32_t)q15 + 2047u) / 4095u);
        out[ch] = clamp_q15(q15);
    }
    s_parse.count++;
}

static int __attribute__((noinline)) parse_vlt_cube_stream(const char *path, const S5LutEntry *e,
                                                           S5LCacheMeta *out_meta) {
    if (!has_stream_fs())
        return 0;

    uint32_t fd = 0u;
    if (s_api->file_open(path, S5_FOPEN_READ, &fd) != 0)
        return 0;

    s_parse.line_len          = 0u;
    s_parse.dom_min_q15[0]    = 0; s_parse.dom_min_q15[1] = 0; s_parse.dom_min_q15[2] = 0;
    s_parse.dom_max_q15[0]    = 32768; s_parse.dom_max_q15[1] = 32768; s_parse.dom_max_q15[2] = 32768;
    s_parse.rgb               = 0;
    s_parse.lut_n             = 17u;
    s_parse.expected          = 0u;
    s_parse.count             = 0u;
    s_parse.skip_1d           = 0u;
    s_parse.is_vlt            = (e->fmt == LUT_FMT_VLT) ? 1u : 0u;
    s_parse.has_explicit_size = 0u;
    s_parse.has_domain        = 0u;
    s_parse.seen_float        = 0u;
    s_parse.error             = 0u;
    s_parse.total_bytes       = 0u;
    s_parse.head_crc          = 0u;
    s_parse.tail_len          = 0u;
    str_copy(s_parse.title, e->title[0] ? e->title : e->fname, sizeof(s_parse.title));

    for (;;) {
        if (s_unloading) {
            s_parse.error = 1u;
            break;
        }
        uint32_t got = s_api->file_read(fd, s_io_buf, IO_CHUNK_SIZE);
        if (got == 0u)
            break;

        if (s_parse.total_bytes == 0u)
            s_parse.head_crc = calc_crc32(s_io_buf, got);
        s_parse.total_bytes += got;

        /* Maintain rolling last-4096-byte tail window in 1 sequential pass */
        uint8_t *tbuf = s_lut_buf->tail_buf;
        if (got >= IO_CHUNK_SIZE) {
            mem_copy_u8(tbuf, s_io_buf + (got - IO_CHUNK_SIZE), IO_CHUNK_SIZE);
            s_parse.tail_len = IO_CHUNK_SIZE;
        } else if (s_parse.tail_len + got <= IO_CHUNK_SIZE) {
            mem_copy_u8(tbuf + s_parse.tail_len, s_io_buf, got);
            s_parse.tail_len += got;
        } else {
            uint32_t shift = s_parse.tail_len + got - IO_CHUNK_SIZE;
            uint32_t keep  = s_parse.tail_len - shift;
            for (uint32_t k = 0u; k < keep; ++k)
                tbuf[k] = tbuf[k + shift];
            mem_copy_u8(tbuf + keep, s_io_buf, got);
            s_parse.tail_len = IO_CHUNK_SIZE;
        }

        if (!s_parse.error) {
            for (uint32_t i = 0u; i < got; ++i) {
                char c = (char)s_io_buf[i];
                if (c == '\n' || c == '\r') {
                    if (s_parse.line_len > 0u) {
                        parse_vlt_cube_line(s_parse.line_buf, s_parse.line_len);
                        s_parse.line_len = 0u;
                    }
                } else if (s_parse.line_len + 1u < sizeof(s_parse.line_buf)) {
                    s_parse.line_buf[s_parse.line_len++] = c;
                }
            }
        }
    }
    s_api->file_close(fd);

    if (s_parse.line_len > 0u && !s_parse.error) {
        parse_vlt_cube_line(s_parse.line_buf, s_parse.line_len);
        s_parse.line_len = 0u;
    }

    if (s_parse.error || !s_parse.rgb || s_parse.expected == 0u || s_parse.count < s_parse.expected) {
        if (s_parse.rgb && s_api->heap_free) {
            s_api->heap_free(s_parse.rgb);
            s_parse.rgb = 0;
        }
        return 0;
    }

    if (out_meta) {
        out_meta->magic    = S5L_CACHE_MAGIC;
        out_meta->src_size = s_parse.total_bytes;
        out_meta->head_crc = s_parse.head_crc;
        out_meta->tail_crc = calc_crc32(s_lut_buf->tail_buf, s_parse.tail_len);
        out_meta->src_grid = s_parse.lut_n;
    }
    return 1;
}

/* Pure integer 6-simplex tetrahedral interpolation over RGB LUT in Q15 (0..32768) */
static void sample_rgb_q15(const uint16_t *rgb, uint32_t n,
                           uint32_t r15, uint32_t g15, uint32_t b15,
                           uint32_t *out_r15, uint32_t *out_g15, uint32_t *out_b15) {
    uint32_t sc = n - 1u;
    uint32_t rf = r15 * sc, gf = g15 * sc, bf = b15 * sc;
    uint32_t ri = rf >> 15, gi = gf >> 15, bi = bf >> 15;
    if (ri > n - 2u) ri = n - 2u;
    if (gi > n - 2u) gi = n - 2u;
    if (bi > n - 2u) bi = n - 2u;
    uint32_t dr = rf - (ri << 15);
    uint32_t dg = gf - (gi << 15);
    uint32_t db = bf - (bi << 15);

    uint32_t sn  = n * 3u;
    uint32_t sn2 = n * sn;
    const uint16_t *p = rgb + bi * sn2 + gi * sn + ri * 3u;
    const uint16_t *c0 = p;
    const uint16_t *c7 = p + sn2 + sn + 3u;
    const uint16_t *c1, *c2;
    uint32_t w1, w2, w3;

    if (dr >= dg) {
        if (dg >= db)      { c1 = p + 3u;  c2 = p + sn + 3u;  w1 = dr; w2 = dg; w3 = db; }
        else if (dr >= db) { c1 = p + 3u;  c2 = p + sn2 + 3u; w1 = dr; w2 = db; w3 = dg; }
        else               { c1 = p + sn2; c2 = p + sn2 + 3u; w1 = db; w2 = dr; w3 = dg; }
    } else {
        if (db > dg)       { c1 = p + sn2; c2 = p + sn2 + sn; w1 = db; w2 = dg; w3 = dr; }
        else if (db > dr)  { c1 = p + sn;  c2 = p + sn2 + sn; w1 = dg; w2 = db; w3 = dr; }
        else               { c1 = p + sn;  c2 = p + sn + 3u;  w1 = dg; w2 = dr; w3 = db; }
    }

    uint32_t k0 = 32768u - w1, k1 = w1 - w2, k2 = w2 - w3, k3 = w3;
    *out_r15 = ((uint32_t)c0[0] * k0 + (uint32_t)c1[0] * k1 + (uint32_t)c2[0] * k2 + (uint32_t)c7[0] * k3 + 16384u) >> 15;
    *out_g15 = ((uint32_t)c0[1] * k0 + (uint32_t)c1[1] * k1 + (uint32_t)c2[1] * k2 + (uint32_t)c7[1] * k3 + 16384u) >> 15;
    *out_b15 = ((uint32_t)c0[2] * k0 + (uint32_t)c1[2] * k1 + (uint32_t)c2[2] * k2 + (uint32_t)c7[2] * k3 + 16384u) >> 15;
}

typedef struct {
    const uint16_t *rgb;
    uint32_t        src_n;
    uint32_t        dst_grid;
    int32_t         dom_min_q15[3];
    int32_t         dom_max_q15[3];
} S5RebakeYcbcrCtx;

/* Adobe Cube LUT 1.0 spec: DOMAIN_MIN / DOMAIN_MAX normalize INPUT coordinates into [0..32768]. */
static inline uint32_t norm_dom_q15(uint32_t in15, int32_t dmin, int32_t dmax) {
    if (dmin == 0 && dmax == 32768)
        return in15;
    int32_t span = dmax - dmin;
    if (span <= 0)
        return in15;
    int32_t rel = (int32_t)in15 - dmin;
    if (rel <= 0)
        return 0u;
    if (rel >= span)
        return 32768u;
    uint64_t num = ((uint64_t)(uint32_t)rel << 15) + ((uint32_t)span >> 1);
    return (uint32_t)div_u64_u32(num, (uint32_t)span);
}

static void __attribute__((noinline)) rebake_ycbcr_cr_range(const S5RebakeYcbcrCtx *ctx,
                                                            uint32_t cr0, uint32_t cr1) {
    const uint32_t grid = ctx->dst_grid;
    const uint32_t step = (grid == 33u) ? 8u : 16u;
    const uint32_t g2   = grid * grid;

    for (uint32_t cr_i = cr0; cr_i < cr1; ++cr_i) {
        if (s_unloading)
            return;
        int32_t cr_v = (int32_t)((cr_i * step > 255u) ? 255u : (cr_i * step)) - 128;
        for (uint32_t cb_i = 0u; cb_i < grid; ++cb_i) {
            int32_t cb_v = (int32_t)((cb_i * step > 255u) ? 255u : (cb_i * step)) - 128;
            uint32_t *dst_row = s_lut_buf->ycbcr_raw + cr_i * g2 + cb_i * grid;
            for (uint32_t y_i = 0u; y_i < grid; ++y_i) {
                int32_t y_v = (int32_t)((y_i * step > 255u) ? 255u : (y_i * step));
                /* BT.601 Full-Range YCbCr -> RGB Q15 using pure 32-bit hardware sdiv */
                int32_t r_u = (y_v * 16384 + 22970 * cr_v) * 2;
                int32_t g_u = (y_v * 16384 - 5638 * cb_v - 11700 * cr_v) * 2;
                int32_t b_u = (y_v * 16384 + 29032 * cb_v) * 2;

                uint32_t r15 = norm_dom_q15(clamp_q15((r_u <= 0) ? 0 : ((r_u + 127) / 255)),
                                            ctx->dom_min_q15[0], ctx->dom_max_q15[0]);
                uint32_t g15 = norm_dom_q15(clamp_q15((g_u <= 0) ? 0 : ((g_u + 127) / 255)),
                                            ctx->dom_min_q15[1], ctx->dom_max_q15[1]);
                uint32_t b15 = norm_dom_q15(clamp_q15((b_u <= 0) ? 0 : ((b_u + 127) / 255)),
                                            ctx->dom_min_q15[2], ctx->dom_max_q15[2]);

                uint32_t ro = 0u, go = 0u, bo = 0u;
                sample_rgb_q15(ctx->rgb, ctx->src_n, r15, g15, b15, &ro, &go, &bo);

                /* BT.601 Full-Range RGB Q15 -> YCbCr u8 (exact sum=32768 / 0 -> bit-exact gray) */
                uint32_t y15   = (9798u * ro + 19235u * go + 3735u * bo + 16384u) >> 15;
                uint32_t yo    = (uint32_t)clamp_u8((int32_t)((y15 * 255u + 16384u) >> 15));
                int32_t  cb15  = -5529 * (int32_t)ro - 10855 * (int32_t)go + 16384 * (int32_t)bo;
                int32_t  cr15  = 16384 * (int32_t)ro - 13720 * (int32_t)go - 2664  * (int32_t)bo;
                int64_t  cb255 = (int64_t)cb15 * 255LL;
                int64_t  cr255 = (int64_t)cr15 * 255LL;
                int32_t  cbs   = (int32_t)((cb255 + (1LL << 29)) >> 30);
                int32_t  crs   = (int32_t)((cr255 + (1LL << 29)) >> 30);
                if (cbs < -128) cbs = -128; else if (cbs > 127) cbs = 127;
                if (crs < -128) crs = -128; else if (crs > 127) crs = 127;

                dst_row[y_i] = (yo & 0xFFu) | (((uint32_t)(cbs + 128) & 0xFFu) << 8) |
                               (((uint32_t)(crs + 128) & 0xFFu) << 16);
            }
        }
    }
}

static void rebake_ycbcr_smp_cb(void *user_ctx, uint32_t u0, uint32_t u1, uint32_t worker_idx) {
    (void)worker_idx;
    rebake_ycbcr_cr_range((const S5RebakeYcbcrCtx *)user_ctx, u0, u1);
}

static void __attribute__((noinline)) rebake_rgb_to_s5l(const uint16_t *rgb, uint32_t src_n,
                                                        uint32_t dst_grid, const char *title,
                                                        const S5LCacheMeta *meta,
                                                        const int32_t dmin[3], const int32_t dmax[3]) {
    /* 1. Direct RGB->RGB 9^3 0xBEEF (avoids intermediate YCbCr roundtrip loss) */
    s_lut_buf->beef9[0] = 0xBEEFu;
    s_lut_buf->beef9[1] = 1u;
    for (uint32_t i = 2u + 729u * 2u; i < S5L_BEEF9_WORDS; ++i)
        s_lut_buf->beef9[i] = 0u;

    for (uint32_t bi = 0u; bi < 9u; ++bi) {
        uint32_t b15 = norm_dom_q15(bi << 12, dmin[2], dmax[2]);
        for (uint32_t gi = 0u; gi < 9u; ++gi) {
            uint32_t g15 = norm_dom_q15(gi << 12, dmin[1], dmax[1]);
            for (uint32_t ri = 0u; ri < 9u; ++ri) {
                uint32_t r15 = norm_dom_q15(ri << 12, dmin[0], dmax[0]);
                uint32_t ro = 0u, go = 0u, bo = 0u;
                sample_rgb_q15(rgb, src_n, r15, g15, b15, &ro, &go, &bo);
                uint32_t r6 = (ro * 63u + 16384u) >> 15;
                uint32_t g6 = (go * 63u + 16384u) >> 15;
                uint32_t b6 = (bo * 63u + 16384u) >> 15;
                if (r6 > 63u) r6 = 63u;
                if (g6 > 63u) g6 = 63u;
                if (b6 > 63u) b6 = 63u;
                uint32_t slot = BEEF9_SLOT_OFF[bi * 81u + gi * 9u + ri];
                s_lut_buf->beef9[2u + slot * 2u]      = (uint16_t)((r6 & 0x3Fu) | ((b6 & 0x3Fu) << 6) | ((g6 & 0x0Fu) << 12));
                s_lut_buf->beef9[2u + slot * 2u + 1u] = (uint16_t)((g6 >> 4) & 0x03u);
            }
        }
    }

    /* 2. Direct-YCbCr 17^3 or 33^3 into ycbcr_raw (3-Core SMP accelerated for 33^3!) */
    S5RebakeYcbcrCtx rctx;
    rctx.rgb            = rgb;
    rctx.src_n          = src_n;
    rctx.dst_grid       = dst_grid;
    rctx.dom_min_q15[0] = dmin[0]; rctx.dom_min_q15[1] = dmin[1]; rctx.dom_min_q15[2] = dmin[2];
    rctx.dom_max_q15[0] = dmax[0]; rctx.dom_max_q15[1] = dmax[1]; rctx.dom_max_q15[2] = dmax[2];
    S5SmpRunStats st;
    s5_smp_pool_run(&s_smp, (s_smp_en && dst_grid == 33u) ? 1 : 0, dst_grid, 4u, dst_grid,
                    rebake_ycbcr_smp_cb, &rctx, &st);

    /* 3. Build canonical S5L1 header + "CACH" source fingerprint + CRC32 */
    mem_zero_u8(&s_lut_buf->hdr, sizeof(s_lut_buf->hdr));
    s_lut_buf->hdr.magic   = S5L_MAGIC;
    s_lut_buf->hdr.version = S5L_VERSION;
    s_lut_buf->hdr.flags   = S5L_FLAG_BEEF9 | ((dst_grid == 33u) ? S5L_FLAG_YCBCR33 : S5L_FLAG_YCBCR17);
    str_copy(s_lut_buf->hdr.title, title, sizeof(s_lut_buf->hdr.title));
    if (meta)
        mem_copy_u8(s_lut_buf->hdr.reserved, meta, sizeof(*meta));

    uint32_t ycbcr_bytes = dst_grid * dst_grid * dst_grid * 4u;
    uint32_t crc = calc_crc32_step(0xFFFFFFFFu, (const uint8_t *)s_lut_buf->beef9, S5L_BEEF9_WORDS * 2u);
    crc = calc_crc32_step(crc, (const uint8_t *)s_lut_buf->ycbcr_raw, ycbcr_bytes);
    s_lut_buf->hdr.crc32 = ~crc;
}

static int __attribute__((noinline)) verify_source_matches_cache(const char *src_path,
                                                                 const S5LCacheMeta *meta) {
    uint32_t sfd = 0u;
    if (meta->src_size == 0u || s_api->file_open(src_path, S5_FOPEN_READ, &sfd) != 0)
        return 0;

    int ok = 0;
    if (meta->src_size <= IO_CHUNK_SIZE) {
        uint32_t got = s_api->file_read(sfd, s_io_buf, IO_CHUNK_SIZE);
        uint8_t eof_b = 0u;
        if (got == meta->src_size && s_api->file_read(sfd, &eof_b, 1u) == 0u) {
            uint32_t hc = calc_crc32(s_io_buf, got);
            if (hc == meta->head_crc && hc == meta->tail_crc)
                ok = 1;
        }
    } else {
        uint8_t eof_b = 0u;
        if (s_api->file_seek(sfd, (int32_t)meta->src_size, S5_SEEK_SET) == 0 &&
            s_api->file_read(sfd, &eof_b, 1u) == 0u &&
            s_api->file_seek(sfd, 0, S5_SEEK_SET) == 0) {
            uint32_t hg = s_api->file_read(sfd, s_io_buf, IO_CHUNK_SIZE);
            if (hg == IO_CHUNK_SIZE && calc_crc32(s_io_buf, IO_CHUNK_SIZE) == meta->head_crc &&
                s_api->file_seek(sfd, -(int32_t)IO_CHUNK_SIZE, S5_SEEK_END) == 0) {
                uint32_t tg = s_api->file_read(sfd, s_lut_buf->tail_buf, IO_CHUNK_SIZE);
                if (tg == IO_CHUNK_SIZE && calc_crc32(s_lut_buf->tail_buf, IO_CHUNK_SIZE) == meta->tail_crc)
                    ok = 1;
            }
        }
    }
    s_api->file_close(sfd);
    return ok;
}

static int __attribute__((noinline)) try_load_cached_s5l(const char *src_path, const char *cache_path,
                                                         uint8_t *out_grid) {
    if (!has_stream_fs())
        return 0;

    uint32_t cfd = 0u;
    if (s_api->file_open(cache_path, S5_FOPEN_READ, &cfd) != 0)
        return 0;

    uint32_t hg = s_api->file_read(cfd, &s_lut_buf->hdr, S5L_HEADER_SIZE);
    S5LCacheMeta meta;
    mem_copy_u8(&meta, s_lut_buf->hdr.reserved, sizeof(meta));

    uint8_t grid = 0u;
    if ((s_lut_buf->hdr.flags & S5L_FLAG_YCBCR33) != 0u)      grid = 33u;
    else if ((s_lut_buf->hdr.flags & S5L_FLAG_YCBCR17) != 0u) grid = 17u;

    if (hg != S5L_HEADER_SIZE ||
        s_lut_buf->hdr.magic != S5L_MAGIC ||
        s_lut_buf->hdr.version != S5L_VERSION ||
        meta.magic != S5L_CACHE_MAGIC ||
        grid == 0u ||
        !verify_source_matches_cache(src_path, &meta)) {
        s_api->file_close(cfd);
        return 0;
    }

    uint32_t beef_bytes  = S5L_BEEF9_WORDS * 2u;
    uint32_t ycbcr_bytes = (uint32_t)grid * (uint32_t)grid * (uint32_t)grid * 4u;
    uint32_t bg = s_api->file_read(cfd, s_lut_buf->beef9, beef_bytes);
    uint32_t yg = s_api->file_read(cfd, s_lut_buf->ycbcr_raw, ycbcr_bytes);
    uint8_t extra = 0u;
    uint32_t eg = s_api->file_read(cfd, &extra, 1u);
    s_api->file_close(cfd);

    if (bg != beef_bytes || yg != ycbcr_bytes || eg != 0u)
        return 0;

    uint32_t crc = calc_crc32_step(0xFFFFFFFFu, (const uint8_t *)s_lut_buf->beef9, beef_bytes);
    crc = calc_crc32_step(crc, (const uint8_t *)s_lut_buf->ycbcr_raw, ycbcr_bytes);
    if (~crc != s_lut_buf->hdr.crc32)
        return 0;

    *out_grid = grid;
    return 1;
}

static void __attribute__((noinline)) save_cached_s5l(const char *cache_path, uint32_t dst_grid) {
    if (!has_stream_fs())
        return;
    uint32_t wfd = 0u;
    if (s_api->file_open(cache_path, S5_FOPEN_WRITE | S5_FOPEN_MKDIR, &wfd) != 0)
        return;
    uint32_t ycbcr_bytes = dst_grid * dst_grid * dst_grid * 4u;
    if (s_api->file_write(wfd, &s_lut_buf->hdr, S5L_HEADER_SIZE) == 0 &&
        s_api->file_write(wfd, s_lut_buf->beef9, S5L_BEEF9_WORDS * 2u) == 0) {
        (void)s_api->file_write(wfd, s_lut_buf->ycbcr_raw, ycbcr_bytes);
    }
    s_api->file_close(wfd);
}

static int __attribute__((noinline)) load_catalog_s5l(uint32_t idx_0based) {
    s_last_rebaked = 0u;
    if (!s_catalog || idx_0based >= s_catalog_cnt || !s_api) {
        s_sd_err = 1u;
        return 0;
    }
    if (!lut_ensure_buf()) {
        s_sd_err = 1u;
        return 0;
    }
    const S5LutEntry *e = &s_catalog[idx_0based];
    char path[80];
    build_lut_path(path, e->drv, e->fname);

    uint8_t grid = 0u;
    if (e->fmt == LUT_FMT_S5L) {
        uint32_t got = 0u;
        uint32_t max_read = S5L33_TOTAL_SIZE + 1u;
        if (max_read > (uint32_t)sizeof(S5LLoadBuf))
            max_read = (uint32_t)sizeof(S5LLoadBuf);
        if (s_api->file_read_all(path, s_lut_buf, max_read, &got) != 0 || got == 0u) {
            s_sd_err = 1u;
            return 0;
        }
        if (s_lut_buf->hdr.magic == S5L_MAGIC && s_lut_buf->hdr.version == S5L_VERSION) {
            if ((s_lut_buf->hdr.flags & S5L_FLAG_YCBCR33) != 0u && got == S5L33_TOTAL_SIZE)
                grid = 33u;
            else if ((s_lut_buf->hdr.flags & S5L_FLAG_YCBCR17) != 0u && got == S5L17_TOTAL_SIZE)
                grid = 17u;
        }
        if (grid == 0u) {
            s_sd_err = 2u;
            return 0;
        }
        const uint8_t *body = ((const uint8_t *)s_lut_buf) + S5L_HEADER_SIZE;
        uint32_t crc = calc_crc32(body, got - S5L_HEADER_SIZE);
        if (crc != s_lut_buf->hdr.crc32) {
            s_sd_err = 3u;
            return 0;
        }
        uint32_t nodes = (uint32_t)grid * (uint32_t)grid * (uint32_t)grid;
        mem_copy_u8(s_lut_buf->ycbcr_raw, s_lut_buf->ycbcr, nodes * 4u);
    } else {
        char cache_path[32];
        build_cache_path(cache_path, e->drv, e->fname, e->fmt);
        if (!try_load_cached_s5l(path, cache_path, &grid)) {
            S5LCacheMeta meta;
            if (!parse_vlt_cube_stream(path, e, &meta)) {
                s_sd_err = (s_parse.total_bytes == 0u) ? 1u : 2u;
                return 0;
            }
            grid = (meta.src_grid >= 33u) ? 33u : 17u;
            rebake_rgb_to_s5l(s_parse.rgb, meta.src_grid, grid, s_parse.title, &meta,
                              s_parse.dom_min_q15, s_parse.dom_max_q15);
            if (s_api->heap_free)
                s_api->heap_free(s_parse.rgb);
            s_parse.rgb = 0;
            if (s_unloading) {
                s_sd_err = 1u;
                return 0;
            }
            save_cached_s5l(cache_path, grid);
            s_last_rebaked = 1u;
        }
    }

    s_sd_err = 0u;
    s_loaded_drv = e->drv;
    s_lut_grid = grid;
    /* NOTE: s_lut_ready is published AFTER rebuild_active_lut() populates ycbcr/s_lut17_y/s_lut_is_mono,
     * and s_beef_ready is published ONLY by rebuild_beef9_active() AFTER D-Cache clean! */
    s_lut_buf->hdr.title[23] = '\0';
    if ((s_labidx_mask[idx_0based >> 3] & (uint8_t)(1u << (idx_0based & 7u))) != 0u && e->title[0]) {
        str_copy(s_active_title, e->title, sizeof(s_active_title));
    } else {
        str_copy(s_active_title, s_lut_buf->hdr.title[0] ? s_lut_buf->hdr.title : e->title, sizeof(s_active_title));
        if (s_lut_buf->hdr.title[0])
            str_copy(s_catalog[idx_0based].title, s_lut_buf->hdr.title, sizeof(s_catalog[idx_0based].title));
    }
    return 1;
}

/* Formats an elegant, pure printable-ASCII EXIF note for Core's Software (0x0131) writer.
 * Result fits inside S5_PHOTO_EXIF_NOTE_MAX (48 B) so "Ver.2.9 | <note>" is <= 63 chars:
 *   - 100% LUT:              "Cinema TealOrange"
 *   - <100% LUT:             "Cinema TealOrange (50%)"
 *   - LUT + Time Stamp:      "Cinema TealOrange (50%) | TimeStamp"
 *   - Stamp only:            "TimeStamp" */
static __attribute__((noinline)) void lut17_format_exif_note(int do_lut, int do_stamp,
                                                             char *out, uint32_t cap) {
    if (!out || cap == 0u)
        return;
    out[0] = '\0';
    if (!do_lut && !do_stamp)
        return;

    uint32_t pos = 0u;
    if (do_lut) {
        char name[24];
        uint32_t npos = 0u;
        int started = 0;
        for (uint32_t i = 0u; i < sizeof(s_active_title) && s_active_title[i] != '\0' && npos + 1u < sizeof(name); ++i) {
            uint8_t c = (uint8_t)s_active_title[i];
            if (c < 0x20u || c > 0x7Eu || c == '"' || c == '|' || c == '/')
                continue;
            if (!started && c == ' ')
                continue;
            started = 1;
            name[npos++] = (char)c;
        }
        while (npos > 0u && name[npos - 1u] == ' ')
            npos--;
        name[npos] = '\0';

        if (npos == 0u && s_catalog && s_mode > 0 && (uint32_t)(s_mode - 1) < s_catalog_cnt) {
            const char *fn = s_catalog[s_mode - 1].fname;
            for (uint32_t i = 0u; fn[i] != '\0' && fn[i] != '.' && npos + 1u < sizeof(name); ++i)
                name[npos++] = fn[i];
            name[npos] = '\0';
        }
        if (npos == 0u)
            str_copy(name, "Custom", sizeof(name));

        str_append(out, &pos, cap, name);
        if (s_strength > 0 && s_strength < 100) {
            str_append(out, &pos, cap, " (");
            str_append_u32(out, &pos, cap, (uint32_t)s_strength);
            str_append(out, &pos, cap, "%)");
        }
        if (do_stamp)
            str_append(out, &pos, cap, " | TimeStamp");
    } else {
        str_append(out, &pos, cap, "TimeStamp");
    }
}

static void lut17_on_exif(void *ctx, char *out_note, uint32_t cap) {
    (void)ctx;
    int do_lut = (s_enabled && s_lut_ready && s_lut_buf != 0 && s_strength > 0 &&
                  lut17_style_allows(s5_photo_style_read())) ? 1 : 0;
    int do_stamp = (s_stamp_fmt > 0) ? 1 : 0;
    lut17_format_exif_note(do_lut, do_stamp, out_note, cap);
}

/* Drain any in-flight CDU pass (and its s_smp usage) under Core lock before mutating s_lut_buf or s_smp */
static void lut17_drain_cdu_for_reconfig(void) {
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, photo_set_active) + sizeof(s_api->photo_set_active)) &&
        s_api->photo_set_active) {
        (void)s_api->photo_set_active(s_photo_h, 0);
    }
}

static void lut17_sync_photo_state(void) {
    if (!s_api || s_photo_h == S5_PHOTO_INVALID_HANDLE)
        return;
    int do_lut   = (s_enabled && s_lut_ready && s_lut_buf != 0 && s_strength > 0);
    int do_stamp = (s_stamp_fmt > 0);
    int active   = (do_lut || do_stamp) ? 1 : 0;
    (void)s_api->photo_set_active(s_photo_h, active);
    s_api->photo_notify_cfg_changed(s_photo_h);
    if (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, photo_set_exif) + sizeof(s_api->photo_set_exif)) &&
        s_api->photo_set_exif) {
        int style_lut = (do_lut && lut17_style_allows(s5_photo_style_read())) ? 1 : 0;
        if (style_lut || do_stamp) {
            char note[S5_PHOTO_EXIF_NOTE_MAX];
            lut17_format_exif_note(style_lut, do_stamp, note, sizeof(note));
            (void)s_api->photo_set_exif(s_photo_h, note);
        } else {
            (void)s_api->photo_set_exif(s_photo_h, 0);
        }
    }
}

static void apply_current_mode(void) {
    lut17_drain_cdu_for_reconfig();
    s_lut_ready    = 0u;
    s_lut_is_mono  = 0u;
    s_beef_ready   = 0u;
    s_sd_err       = 0u;
    s_last_rebaked = 0u;
    s5_dmb_sy();

    if (s_catalog_cnt == 0u) {
        s_mode = MODE_OFF;
        str_copy(s_active_title, "无可用LUT", sizeof(s_active_title));
        lut17_sync_photo_state();
        sync_liveview_isp();
        return;
    }

    if (s_mode == MODE_OFF) {
        str_copy(s_active_title, "关闭", sizeof(s_active_title));
        lut17_sync_photo_state();
        sync_liveview_isp();
        return;
    }

    if (s_mode > (int32_t)s_catalog_cnt)
        s_mode = (int32_t)s_catalog_cnt;
    if (s_mode < 1)
        s_mode = 1;

    if (load_catalog_s5l((uint32_t)(s_mode - 1))) {
        s_lut_ready = 1u;
        rebuild_active_lut();
        s5_dmb_sy();
    } else {
        s_lut_ready = 0u;
        str_copy(s_active_title, "SD加载失败", sizeof(s_active_title));
    }
    lut17_sync_photo_state();
    sync_liveview_isp();
}

/* ============================================================================
 * High-Precision 17^3 / 33^3 Direct-YCbCr Tetrahedral + 4x4 Ordered Bayer Kernel
 *
 * Grid nodes:
 *   17^3: k in 0..16 sit at min(k*16, 255), w = (v & 15) + (v >= 248), shift >> 4.
 *   33^3: k in 0..32 sit at min(k*8,  255), w = (v &  7) + (v >= 252), shift >> 3.
 *
 * 4x4 Ordered Bayer tables (exact mirror symmetry, zero DC bias: mean=3.5 / 7.5):
 *   Mode 0 (OFF):       constant +4 (33^3) / +8 (17^3) -> 0-LSB bit-exact Identity.
 *   Mode 1 (Std 4x4):   [-1..+8] (33^3) / [-2..+17] (17^3), +-0.625 LSB -> eliminates
 *                       the ~38% zero-dither collapse on exact-integer 33^3 V-Log steps
 *                       while keeping RMSE ~0.52 LSB.
 *   Mode 2 (Strong):    [-8..+15] (33^3) / [-16..+31] (17^3), +-1.50 LSB (5:6:5 split
 *                       at integer nodes) -> bridges 2-3 LSB V-Log steep-curve steps.
 *
 * Both NEON (vqshrun_n_s16) and scalar tails perform signed arithmetic shift right
 * with [0..255] saturation for 0-LSB NEON/scalar parity, and NV16/NV12 chroma uses its
 * own 2D subsampled coordinate (c_phase, (x >> 1) & 3) to avoid 1D scanline striping.
 * ============================================================================ */

static const int16_t BAYER33_4X4[3][4][4] __attribute__((aligned(16))) = {
    /* 0: OFF (+4 nearest rounding) */
    {
        {  4,  4,  4,  4 },
        {  4,  4,  4,  4 },
        {  4,  4,  4,  4 },
        {  4,  4,  4,  4 },
    },
    /* 1: Standard 4x4 Bayer [-1..+8], mean = 3.50, +-0.625 LSB */
    {
        { -1,  4,  0,  5 },
        {  6,  1,  7,  3 },
        {  1,  6,  0,  4 },
        {  8,  3,  7,  2 },
    },
    /* 2: Strong (V-Log) 4x4 Bayer [-8..+15], mean = 3.50, +-1.50 LSB */
    {
        { -8,  4, -5,  7 },
        { 10, -2, 13,  1 },
        { -3,  9, -6,  6 },
        { 15,  3, 12,  0 },
    },
};

static const int16_t BAYER17_4X4[3][4][4] __attribute__((aligned(16))) = {
    /* 0: OFF (+8 nearest rounding) */
    {
        {  8,  8,  8,  8 },
        {  8,  8,  8,  8 },
        {  8,  8,  8,  8 },
        {  8,  8,  8,  8 },
    },
    /* 1: Standard 4x4 Bayer [-2..+17], mean = 7.50, +-0.625 LSB */
    {
        { -2,  8,  1, 11 },
        { 13,  3, 16,  6 },
        {  2, 12, -1,  9 },
        { 17,  7, 14,  4 },
    },
    /* 2: Strong (V-Log) 4x4 Bayer [-16..+31], mean = 7.50, +-1.50 LSB */
    {
        { -16,  9, -10, 15 },
        {  22, -3,  28,  3 },
        {  -7, 18, -13, 12 },
        {  31,  6,  25,  0 },
    },
};

static inline uint8_t lut17_shr_clamp_u8(int32_t v, uint32_t sh) {
    if (v <= 0)
        return 0u;
    uint32_t q = (uint32_t)v >> sh;
    return (q > 255u) ? 255u : (uint8_t)q;
}

static inline int16x8_t lut17_pack_vd_y(int16_t a, int16_t b) {
    const int16_t v[8] = { a, b, a, b, a, b, a, b };
    return vld1q_s16(v);
}

static inline int16x8_t lut17_pack_vd_c(int16_t y0, int16_t c0, int16_t y2, int16_t c1) {
    const int16_t v[8] = { y0, c0, c0, 0, y2, c1, c1, 0 };
    return vld1q_s16(v);
}

static inline void process_pair_ycbcr17(
    const uint32_t *p_uv,
    uint32_t y0, uint32_t y1,
    uint32_t cb_w, uint32_t cr_w, int cb_ge_cr,
    int32_t dy0, int32_t dy1, int32_t dc,
    unsigned char *yp, int8_t *cp)
{
    const uint32_t scb = 17u, scr = 289u, s_diag = 307u;

    /* Pixel 0 (even): signed saturating shift matching NEON vqshrun_n_s16 */
    const uint32_t *p0 = p_uv + (y0 >> 4);
    uint32_t yw0 = (y0 & 15u) + (y0 >= 248u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[s_diag], v1, v2;
    uint32_t w1, w2, w3;

    if (cb_ge_cr) {
        if (yw0 >= cb_w)      { v1 = p0[1];   v2 = p0[scb + 1u]; w1 = yw0;  w2 = cb_w; w3 = cr_w; }
        else if (yw0 >= cr_w) { v1 = p0[scb]; v2 = p0[scb + 1u]; w1 = cb_w; w2 = yw0;  w3 = cr_w; }
        else                  { v1 = p0[scb]; v2 = p0[scr + scb]; w1 = cb_w; w2 = cr_w; w3 = yw0; }
    } else {
        if (yw0 >= cr_w)      { v1 = p0[1];   v2 = p0[scr + 1u]; w1 = yw0;  w2 = cr_w; w3 = cb_w; }
        else if (yw0 >= cb_w) { v1 = p0[scr]; v2 = p0[scr + 1u]; w1 = cr_w; w2 = yw0;  w3 = cb_w; }
        else                  { v1 = p0[scr]; v2 = p0[scr + scb]; w1 = cr_w; w2 = cb_w; w3 = yw0; }
    }

    uint32_t k0 = 16u - w1;
    uint32_t k1 = w1 - w2;
    uint32_t k2 = w2 - w3;
    uint32_t k3 = w3;

    int32_t yv  = (int32_t)((v0 & 0xFFu) * k0 + (v1 & 0xFFu) * k1 +
                            (v2 & 0xFFu) * k2 + (v3 & 0xFFu) * k3) + dy0;
    int32_t cbv = (int32_t)(((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                            ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3) + dc;
    int32_t crv = (int32_t)(((v0 >> 16) & 0xFFu) * k0 + ((v1 >> 16) & 0xFFu) * k1 +
                            ((v2 >> 16) & 0xFFu) * k2 + ((v3 >> 16) & 0xFFu) * k3) + dc;

    yp[0] = lut17_shr_clamp_u8(yv, 4u);
    cp[0] = (int8_t)((int32_t)lut17_shr_clamp_u8(cbv, 4u) - 128);
    cp[1] = (int8_t)((int32_t)lut17_shr_clamp_u8(crv, 4u) - 128);

    /* Pixel 1 (odd): ONLY Y1' needed for 4:2:2 NV16 */
    const uint8_t *p1b = (const uint8_t *)(p_uv + (y1 >> 4));
    uint32_t yw1 = (y1 & 15u) + (y1 >= 248u ? 1u : 0u);
    uint32_t q0 = p1b[0], q3 = p1b[s_diag << 2], q1, q2;
    uint32_t u1, u2, u3;

    if (cb_ge_cr) {
        if (yw1 >= cb_w)      { q1 = p1b[4];        q2 = p1b[(scb + 1u) << 2]; u1 = yw1;  u2 = cb_w; u3 = cr_w; }
        else if (yw1 >= cr_w) { q1 = p1b[scb << 2]; q2 = p1b[(scb + 1u) << 2]; u1 = cb_w; u2 = yw1;  u3 = cr_w; }
        else                  { q1 = p1b[scb << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cb_w; u2 = cr_w; u3 = yw1; }
    } else {
        if (yw1 >= cr_w)      { q1 = p1b[4];        q2 = p1b[(scr + 1u) << 2]; u1 = yw1;  u2 = cr_w; u3 = cb_w; }
        else if (yw1 >= cb_w) { q1 = p1b[scr << 2]; q2 = p1b[(scr + 1u) << 2]; u1 = cr_w; u2 = yw1;  u3 = cb_w; }
        else                  { q1 = p1b[scr << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cr_w; u2 = cb_w; u3 = yw1; }
    }

    uint32_t j0 = 16u - u1;
    uint32_t j1 = u1 - u2;
    uint32_t j2 = u2 - u3;
    uint32_t j3 = u3;
    int32_t y1v = (int32_t)(q0 * j0 + q1 * j1 + q2 * j2 + q3 * j3) + dy1;
    yp[1] = lut17_shr_clamp_u8(y1v, 4u);
}

/* High-Precision 33^3 Direct-YCbCr Tetrahedral Scalar Pair Kernel (NV16 tail + NV12).
 * Grid nodes k in 0..32 sit at min(k*8, 255); neutral 128 lands exactly on node 16!
 * Weight mapping w = (v & 7) + (v >= 252) produces 100% bit-exact identity across 0..255. */
static inline void process_pair_ycbcr33(
    const uint32_t *p_uv,
    uint32_t y0, uint32_t y1,
    uint32_t cb_w, uint32_t cr_w, int cb_ge_cr,
    int32_t dy0, int32_t dy1, int32_t dc,
    unsigned char *yp, int8_t *cp)
{
    const uint32_t scb = 33u, scr = 1089u, s_diag = 1123u;

    const uint32_t *p0 = p_uv + (y0 >> 3);
    uint32_t yw0 = (y0 & 7u) + (y0 >= 252u ? 1u : 0u);
    uint32_t v0 = p0[0], v3 = p0[s_diag], v1, v2;
    uint32_t w1, w2, w3;

    if (cb_ge_cr) {
        if (yw0 >= cb_w)      { v1 = p0[1];   v2 = p0[scb + 1u]; w1 = yw0;  w2 = cb_w; w3 = cr_w; }
        else if (yw0 >= cr_w) { v1 = p0[scb]; v2 = p0[scb + 1u]; w1 = cb_w; w2 = yw0;  w3 = cr_w; }
        else                  { v1 = p0[scb]; v2 = p0[scr + scb]; w1 = cb_w; w2 = cr_w; w3 = yw0; }
    } else {
        if (yw0 >= cr_w)      { v1 = p0[1];   v2 = p0[scr + 1u]; w1 = yw0;  w2 = cr_w; w3 = cb_w; }
        else if (yw0 >= cb_w) { v1 = p0[scr]; v2 = p0[scr + 1u]; w1 = cr_w; w2 = yw0;  w3 = cb_w; }
        else                  { v1 = p0[scr]; v2 = p0[scr + scb]; w1 = cr_w; w2 = cb_w; w3 = yw0; }
    }

    uint32_t k0 = 8u - w1;
    uint32_t k1 = w1 - w2;
    uint32_t k2 = w2 - w3;
    uint32_t k3 = w3;

    int32_t yv  = (int32_t)((v0 & 0xFFu) * k0 + (v1 & 0xFFu) * k1 +
                            (v2 & 0xFFu) * k2 + (v3 & 0xFFu) * k3) + dy0;
    int32_t cbv = (int32_t)(((v0 >> 8) & 0xFFu) * k0 + ((v1 >> 8) & 0xFFu) * k1 +
                            ((v2 >> 8) & 0xFFu) * k2 + ((v3 >> 8) & 0xFFu) * k3) + dc;
    int32_t crv = (int32_t)(((v0 >> 16) & 0xFFu) * k0 + ((v1 >> 16) & 0xFFu) * k1 +
                            ((v2 >> 16) & 0xFFu) * k2 + ((v3 >> 16) & 0xFFu) * k3) + dc;

    yp[0] = lut17_shr_clamp_u8(yv, 3u);
    cp[0] = (int8_t)((int32_t)lut17_shr_clamp_u8(cbv, 3u) - 128);
    cp[1] = (int8_t)((int32_t)lut17_shr_clamp_u8(crv, 3u) - 128);

    const uint8_t *p1b = (const uint8_t *)(p_uv + (y1 >> 3));
    uint32_t yw1 = (y1 & 7u) + (y1 >= 252u ? 1u : 0u);
    uint32_t q0 = p1b[0], q3 = p1b[s_diag << 2], q1, q2;
    uint32_t u1, u2, u3;

    if (cb_ge_cr) {
        if (yw1 >= cb_w)      { q1 = p1b[4];        q2 = p1b[(scb + 1u) << 2]; u1 = yw1;  u2 = cb_w; u3 = cr_w; }
        else if (yw1 >= cr_w) { q1 = p1b[scb << 2]; q2 = p1b[(scb + 1u) << 2]; u1 = cb_w; u2 = yw1;  u3 = cr_w; }
        else                  { q1 = p1b[scb << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cb_w; u2 = cr_w; u3 = yw1; }
    } else {
        if (yw1 >= cr_w)      { q1 = p1b[4];        q2 = p1b[(scr + 1u) << 2]; u1 = yw1;  u2 = cr_w; u3 = cb_w; }
        else if (yw1 >= cb_w) { q1 = p1b[scr << 2]; q2 = p1b[(scr + 1u) << 2]; u1 = cr_w; u2 = yw1;  u3 = cb_w; }
        else                  { q1 = p1b[scr << 2]; q2 = p1b[(scr + scb) << 2]; u1 = cr_w; u2 = cb_w; u3 = yw1; }
    }

    uint32_t j0 = 8u - u1;
    uint32_t j1 = u1 - u2;
    uint32_t j2 = u2 - u3;
    uint32_t j3 = u3;
    int32_t y1v = (int32_t)(q0 * j0 + q1 * j1 + q2 * j2 + q3 * j3) + dy1;
    yp[1] = lut17_shr_clamp_u8(y1v, 3u);
}

/* ============================================================================
 * 64-Byte Cortex-A7 Strip-Batched D-Cache Maintenance (4x unrolled = 256 B/iter)
 *   - DCCIMVAC (c7, c14, 1): Clean-and-Invalidate BEFORE reading cached frames.
 *     Preserves any dirty pixels written by upstream photo plugins chained in
 *     s5_photo.c (whereas DCIMVAC would silently drop them), while clean
 *     DMA-received lines incur zero writeback traffic on Cortex-A7.
 *   - DCCMVAC  (c7, c10, 1): Clean AFTER CPU writes so hardware CDU DMA reads
 *     fresh pixels; 16x fewer global DSB SY barriers via strip batching.
 * ============================================================================ */

static inline void lut17_dcache_row_clean_inv_nodsb(uint32_t va, uint32_t bytes) {
    uint32_t p   = va & ~63u;
    uint32_t end = (va + bytes + 63u) & ~63u;
    for (; p + 256u <= end; p += 256u) {
        uint32_t p1 = p + 64u, p2 = p + 128u, p3 = p + 192u;
        __asm__ volatile(
            "mcr p15, 0, %0, c7, c14, 1\n\t"
            "mcr p15, 0, %1, c7, c14, 1\n\t"
            "mcr p15, 0, %2, c7, c14, 1\n\t"
            "mcr p15, 0, %3, c7, c14, 1"
            :: "r"(p), "r"(p1), "r"(p2), "r"(p3) : "memory");
    }
    for (; p < end; p += 64u)
        __asm__ volatile("mcr p15, 0, %0, c7, c14, 1" :: "r"(p) : "memory");
}

static inline void lut17_dcache_row_clean_nodsb(uint32_t va, uint32_t bytes) {
    uint32_t p   = va & ~63u;
    uint32_t end = (va + bytes + 63u) & ~63u;
    for (; p + 256u <= end; p += 256u) {
        uint32_t p1 = p + 64u, p2 = p + 128u, p3 = p + 192u;
        __asm__ volatile(
            "mcr p15, 0, %0, c7, c10, 1\n\t"
            "mcr p15, 0, %1, c7, c10, 1\n\t"
            "mcr p15, 0, %2, c7, c10, 1\n\t"
            "mcr p15, 0, %3, c7, c10, 1"
            :: "r"(p), "r"(p1), "r"(p2), "r"(p3) : "memory");
    }
    for (; p < end; p += 64u)
        __asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"(p) : "memory");
}

/* ============================================================================
 * Interleaved 2-Pixel ARMv7-A NEON Kernels (17^3 & 33^3, NV16 & NV12)
 *   - Combines V2's 2-pixel interleaved gathers & hidden vst1->ldrh
 *     store-forwarding with Luminol's bit-exact 0..255 endpoints & 2x2 Bayer!
 *   - Includes bit-exact Monochrome L1-only fast paths (0-LSB identical to color
 *     when all active LUT nodes have Cb==128 && Cr==128, e.g. Tri-X B&W!).
 *   - NV12 color kernels average row-0 & row-1 chroma via 1-cycle vhadd_u8
 *     (0-LSB bit-exact to ((int32_t)ca + (int32_t)cb2) >> 1 for all int8 pairs).
 * ============================================================================ */

static const uint32_t TET17_OFF1[8] __attribute__((aligned(8))) = {
    (306u << 16) | 289u,
    (306u << 16) | 289u,
    (306u << 16) |  17u,
    ( 18u << 16) |  17u,
    (290u << 16) | 289u,
    (290u << 16) |   1u,
    ( 18u << 16) |   1u,
    ( 18u << 16) |   1u,
};

static const uint32_t TET17_OFF4[8] __attribute__((aligned(8))) = {
    ((306u * 4u) << 16) | (289u * 4u),
    ((306u * 4u) << 16) | (289u * 4u),
    ((306u * 4u) << 16) | ( 17u * 4u),
    (( 18u * 4u) << 16) | ( 17u * 4u),
    ((290u * 4u) << 16) | (289u * 4u),
    ((290u * 4u) << 16) | (  1u * 4u),
    (( 18u * 4u) << 16) | (  1u * 4u),
    (( 18u * 4u) << 16) | (  1u * 4u),
};

static const uint32_t TET33_OFF4[8] __attribute__((aligned(8))) = {
    ((1122u * 4u) << 16) | (1089u * 4u),
    ((1122u * 4u) << 16) | (1089u * 4u),
    ((1122u * 4u) << 16) | (  33u * 4u),
    ((  34u * 4u) << 16) | (  33u * 4u),
    ((1090u * 4u) << 16) | (1089u * 4u),
    ((1090u * 4u) << 16) | (   1u * 4u),
    ((  34u * 4u) << 16) | (   1u * 4u),
    ((  34u * 4u) << 16) | (   1u * 4u),
};

/* Packed 24-byte stack struct: idx[8] (+0..+15) + cd[8] (+16..+23) -> 1 base GPR! */
typedef struct {
    uint16_t idx[8];
    uint8_t  cd[8];
} Lut17GatherBuf;

/* Interleaved 2-pixel 4-corner 17^3 Y gather from 4.9 KB L1-resident s_lut17_y */
#define LUT17_GATHER_Y17_PAIR(LUTY, TET1, GBUF, L0, L1, Q0, Q1, Q2, Q3) do { \
    uint32_t _p0, _p1, _o0, _o1, _t; \
    __asm__ volatile( \
        "ldrh   %[_p0], [%[gb], #" #L0 " * 2]\n\t" \
        "ldrh   %[_p1], [%[gb], #" #L1 " * 2]\n\t" \
        "ldrb   %[_o0], [%[gb], #16 + " #L0 "]\n\t" \
        "ldrb   %[_o1], [%[gb], #16 + " #L1 "]\n\t" \
        "add    %[_p0], %[luty], %[_p0]\n\t" \
        "add    %[_p1], %[luty], %[_p1]\n\t" \
        "ldr    %[_o0], [%[tet], %[_o0], lsl #2]\n\t" \
        "ldr    %[_o1], [%[tet], %[_o1], lsl #2]\n\t" \
        "vld1.8 {%P[q0][" #L0 "]}, [%[_p0]]\n\t" \
        "vld1.8 {%P[q0][" #L1 "]}, [%[_p1]]\n\t" \
        "uxtah  %[_t],  %[_p0], %[_o0]\n\t" \
        "add    %[_o0], %[_p0], %[_o0], lsr #16\n\t" \
        "vld1.8 {%P[q1][" #L0 "]}, [%[_t]]\n\t" \
        "uxtah  %[_t],  %[_p1], %[_o1]\n\t" \
        "add    %[_o1], %[_p1], %[_o1], lsr #16\n\t" \
        "vld1.8 {%P[q1][" #L1 "]}, [%[_t]]\n\t" \
        "add    %[_p0], %[_p0], #307\n\t" \
        "vld1.8 {%P[q2][" #L0 "]}, [%[_o0]]\n\t" \
        "add    %[_p1], %[_p1], #307\n\t" \
        "vld1.8 {%P[q2][" #L1 "]}, [%[_o1]]\n\t" \
        "vld1.8 {%P[q3][" #L0 "]}, [%[_p0]]\n\t" \
        "vld1.8 {%P[q3][" #L1 "]}, [%[_p1]]\n\t" \
        : [_p0] "=&r"(_p0), [_p1] "=&r"(_p1), [_o0] "=&r"(_o0), [_o1] "=&r"(_o1), \
          [_t] "=&r"(_t), \
          [q0] "+w"(Q0), [q1] "+w"(Q1), [q2] "+w"(Q2), [q3] "+w"(Q3) \
        : [luty] "r"(LUTY), [tet] "r"(TET1), [gb] "r"(&(GBUF)), \
          "m"(GBUF) \
    ); \
} while (0)

/* Interleaved 2-pixel 4-corner 17^3 YCbCr gather into lanes (0, 1) of d0..d3 (:32 aligned) */
#define LUT17_GATHER_C17_PAIR(LUT4B, TET4, GBUF, I0, I1, D0, D1, D2, D3) do { \
    uint32_t _p0, _p1, _o0, _o1, _t; \
    __asm__ volatile( \
        "ldrh    %[_p0], [%[gb], #" #I0 " * 2]\n\t" \
        "ldrh    %[_p1], [%[gb], #" #I1 " * 2]\n\t" \
        "ldrb    %[_o0], [%[gb], #16 + " #I0 "]\n\t" \
        "ldrb    %[_o1], [%[gb], #16 + " #I1 "]\n\t" \
        "add     %[_p0], %[lut4], %[_p0], lsl #2\n\t" \
        "add     %[_p1], %[lut4], %[_p1], lsl #2\n\t" \
        "ldr     %[_o0], [%[tet], %[_o0], lsl #2]\n\t" \
        "ldr     %[_o1], [%[tet], %[_o1], lsl #2]\n\t" \
        "vld1.32 {%P[d0][0]}, [%[_p0]:32]\n\t" \
        "vld1.32 {%P[d0][1]}, [%[_p1]:32]\n\t" \
        "uxtah   %[_t],  %[_p0], %[_o0]\n\t" \
        "add     %[_o0], %[_p0], %[_o0], lsr #16\n\t" \
        "vld1.32 {%P[d1][0]}, [%[_t]:32]\n\t" \
        "uxtah   %[_t],  %[_p1], %[_o1]\n\t" \
        "add     %[_o1], %[_p1], %[_o1], lsr #16\n\t" \
        "vld1.32 {%P[d1][1]}, [%[_t]:32]\n\t" \
        "add     %[_p0], %[_p0], #1228\n\t" \
        "vld1.32 {%P[d2][0]}, [%[_o0]:32]\n\t" \
        "add     %[_p1], %[_p1], #1228\n\t" \
        "vld1.32 {%P[d2][1]}, [%[_o1]:32]\n\t" \
        "vld1.32 {%P[d3][0]}, [%[_p0]:32]\n\t" \
        "vld1.32 {%P[d3][1]}, [%[_p1]:32]\n\t" \
        : [_p0] "=&r"(_p0), [_p1] "=&r"(_p1), [_o0] "=&r"(_o0), [_o1] "=&r"(_o1), \
          [_t] "=&r"(_t), \
          [d0] "+w"(D0), [d1] "+w"(D1), [d2] "+w"(D2), [d3] "+w"(D3) \
        : [lut4] "r"(LUT4B), [tet] "r"(TET4), [gb] "r"(&(GBUF)), \
          "m"(GBUF) \
    ); \
} while (0)

/* Interleaved 2-pixel 4-corner 33^3 Y gather reading byte-0 (Y') directly from L1-warmed lut4
 * (diag4 = 1123 * 4 = 4492 = 0x1100 + 0x8C: zero extra GPRs, zero duplicate 35 KB table!) */
#define LUT17_GATHER_Y33_PAIR(LUT4B, TET4, GBUF, L0, L1, Q0, Q1, Q2, Q3) do { \
    uint32_t _p0, _p1, _o0, _o1, _t; \
    __asm__ volatile( \
        "ldrh   %[_p0], [%[gb], #" #L0 " * 2]\n\t" \
        "ldrh   %[_p1], [%[gb], #" #L1 " * 2]\n\t" \
        "ldrb   %[_o0], [%[gb], #16 + " #L0 "]\n\t" \
        "ldrb   %[_o1], [%[gb], #16 + " #L1 "]\n\t" \
        "add    %[_p0], %[lut4], %[_p0], lsl #2\n\t" \
        "add    %[_p1], %[lut4], %[_p1], lsl #2\n\t" \
        "ldr    %[_o0], [%[tet], %[_o0], lsl #2]\n\t" \
        "ldr    %[_o1], [%[tet], %[_o1], lsl #2]\n\t" \
        "vld1.8 {%P[q0][" #L0 "]}, [%[_p0]]\n\t" \
        "vld1.8 {%P[q0][" #L1 "]}, [%[_p1]]\n\t" \
        "uxtah  %[_t],  %[_p0], %[_o0]\n\t" \
        "add    %[_o0], %[_p0], %[_o0], lsr #16\n\t" \
        "vld1.8 {%P[q1][" #L0 "]}, [%[_t]]\n\t" \
        "uxtah  %[_t],  %[_p1], %[_o1]\n\t" \
        "add    %[_o1], %[_p1], %[_o1], lsr #16\n\t" \
        "vld1.8 {%P[q1][" #L1 "]}, [%[_t]]\n\t" \
        "add    %[_p0], %[_p0], #0x1100\n\t" \
        "vld1.8 {%P[q2][" #L0 "]}, [%[_o0]]\n\t" \
        "add    %[_p1], %[_p1], #0x1100\n\t" \
        "vld1.8 {%P[q2][" #L1 "]}, [%[_o1]]\n\t" \
        "add    %[_p0], %[_p0], #0x8C\n\t" \
        "add    %[_p1], %[_p1], #0x8C\n\t" \
        "vld1.8 {%P[q3][" #L0 "]}, [%[_p0]]\n\t" \
        "vld1.8 {%P[q3][" #L1 "]}, [%[_p1]]\n\t" \
        : [_p0] "=&r"(_p0), [_p1] "=&r"(_p1), [_o0] "=&r"(_o0), [_o1] "=&r"(_o1), \
          [_t] "=&r"(_t), \
          [q0] "+w"(Q0), [q1] "+w"(Q1), [q2] "+w"(Q2), [q3] "+w"(Q3) \
        : [lut4] "r"(LUT4B), [tet] "r"(TET4), [gb] "r"(&(GBUF)), \
          "m"(GBUF) \
    ); \
} while (0)

/* Interleaved 2-pixel 4-corner 33^3 YCbCr gather into lanes (0, 1) of d0..d3 (:32 aligned) */
#define LUT17_GATHER_C33_PAIR(LUT4B, TET4, GBUF, I0, I1, D0, D1, D2, D3) do { \
    uint32_t _p0, _p1, _o0, _o1, _t; \
    __asm__ volatile( \
        "ldrh    %[_p0], [%[gb], #" #I0 " * 2]\n\t" \
        "ldrh    %[_p1], [%[gb], #" #I1 " * 2]\n\t" \
        "ldrb    %[_o0], [%[gb], #16 + " #I0 "]\n\t" \
        "ldrb    %[_o1], [%[gb], #16 + " #I1 "]\n\t" \
        "add     %[_p0], %[lut4], %[_p0], lsl #2\n\t" \
        "add     %[_p1], %[lut4], %[_p1], lsl #2\n\t" \
        "ldr     %[_o0], [%[tet], %[_o0], lsl #2]\n\t" \
        "ldr     %[_o1], [%[tet], %[_o1], lsl #2]\n\t" \
        "vld1.32 {%P[d0][0]}, [%[_p0]:32]\n\t" \
        "vld1.32 {%P[d0][1]}, [%[_p1]:32]\n\t" \
        "uxtah   %[_t],  %[_p0], %[_o0]\n\t" \
        "add     %[_o0], %[_p0], %[_o0], lsr #16\n\t" \
        "vld1.32 {%P[d1][0]}, [%[_t]:32]\n\t" \
        "uxtah   %[_t],  %[_p1], %[_o1]\n\t" \
        "add     %[_o1], %[_p1], %[_o1], lsr #16\n\t" \
        "vld1.32 {%P[d1][1]}, [%[_t]:32]\n\t" \
        "add     %[_p0], %[_p0], #0x1100\n\t" \
        "vld1.32 {%P[d2][0]}, [%[_o0]:32]\n\t" \
        "add     %[_p1], %[_p1], #0x1100\n\t" \
        "vld1.32 {%P[d2][1]}, [%[_o1]:32]\n\t" \
        "add     %[_p0], %[_p0], #0x8C\n\t" \
        "add     %[_p1], %[_p1], #0x8C\n\t" \
        "vld1.32 {%P[d3][0]}, [%[_p0]:32]\n\t" \
        "vld1.32 {%P[d3][1]}, [%[_p1]:32]\n\t" \
        : [_p0] "=&r"(_p0), [_p1] "=&r"(_p1), [_o0] "=&r"(_o0), [_o1] "=&r"(_o1), \
          [_t] "=&r"(_t), \
          [d0] "+w"(D0), [d1] "+w"(D1), [d2] "+w"(D2), [d3] "+w"(D3) \
        : [lut4] "r"(LUT4B), [tet] "r"(TET4), [gb] "r"(&(GBUF)), \
          "m"(GBUF) \
    ); \
} while (0)

__attribute__((optimize("O3"), always_inline))
static inline uint8x8_t lut17_neon_y8_interp17(
    const uint8_t *luty, const uint32_t *tet1, uint8x8_t vy,
    uint8x8_t cbw, uint8x8_t crw, uint8x8_t m_cb_cr,
    uint16x8_t uv_base, int16x8_t vd)
{
    Lut17GatherBuf gb;
    vst1q_u16(gb.idx, vaddw_u8(uv_base, vshr_n_u8(vy, 4)));

    uint8x8_t yw   = vsub_u8(vand_u8(vy, vdup_n_u8(15u)), vcge_u8(vy, vdup_n_u8(248u)));
    uint8x8_t cd_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(yw, cbw), vdup_n_u8(4u)), m_cb_cr),
                             vand_u8(vcge_u8(yw, crw), vdup_n_u8(1u)));
    vst1_u8(gb.cd, cd_v);

    /* Hide vst1 -> ldrh store-buffer drain behind 9-op sorting & weight calculation */
    uint8x8_t mx = vmax_u8(yw, cbw);
    uint8x8_t mn = vmin_u8(yw, cbw);
    uint8x8_t w1 = vmax_u8(mx, crw);
    uint8x8_t t  = vmin_u8(mx, crw);
    uint8x8_t w2 = vmax_u8(mn, t);
    uint8x8_t w3 = vmin_u8(mn, t);
    uint8x8_t k0 = vsub_u8(vdup_n_u8(16u), w1);
    uint8x8_t k1 = vsub_u8(w1, w2);
    uint8x8_t k2 = vsub_u8(w2, w3);

    uint8x8_t q0 = vdup_n_u8(0u), q1 = vdup_n_u8(0u);
    uint8x8_t q2 = vdup_n_u8(0u), q3 = vdup_n_u8(0u);
    LUT17_GATHER_Y17_PAIR(luty, tet1, gb, 0, 1, q0, q1, q2, q3);
    LUT17_GATHER_Y17_PAIR(luty, tet1, gb, 2, 3, q0, q1, q2, q3);
    LUT17_GATHER_Y17_PAIR(luty, tet1, gb, 4, 5, q0, q1, q2, q3);
    LUT17_GATHER_Y17_PAIR(luty, tet1, gb, 6, 7, q0, q1, q2, q3);

    uint16x8_t acc = vmull_u8(q0, k0);
    acc = vmlal_u8(acc, q1, k1);
    acc = vmlal_u8(acc, q2, k2);
    acc = vmlal_u8(acc, q3, w3);
    return vqshrun_n_s16(vaddq_s16(vreinterpretq_s16_u16(acc), vd), 4);
}

__attribute__((optimize("O3"), always_inline))
static inline uint8x8_t lut17_neon_y8_interp33(
    const uint8_t *lut4_b, const uint32_t *tet4, uint8x8_t vy,
    uint8x8_t cbw, uint8x8_t crw, uint8x8_t m_cb_cr,
    uint16x8_t uv_base, int16x8_t vd)
{
    Lut17GatherBuf gb;
    vst1q_u16(gb.idx, vaddw_u8(uv_base, vshr_n_u8(vy, 3)));

    uint8x8_t yw   = vsub_u8(vand_u8(vy, vdup_n_u8(7u)), vcge_u8(vy, vdup_n_u8(252u)));
    uint8x8_t cd_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(yw, cbw), vdup_n_u8(4u)), m_cb_cr),
                             vand_u8(vcge_u8(yw, crw), vdup_n_u8(1u)));
    vst1_u8(gb.cd, cd_v);

    uint8x8_t mx = vmax_u8(yw, cbw);
    uint8x8_t mn = vmin_u8(yw, cbw);
    uint8x8_t w1 = vmax_u8(mx, crw);
    uint8x8_t t  = vmin_u8(mx, crw);
    uint8x8_t w2 = vmax_u8(mn, t);
    uint8x8_t w3 = vmin_u8(mn, t);
    uint8x8_t k0 = vsub_u8(vdup_n_u8(8u), w1);
    uint8x8_t k1 = vsub_u8(w1, w2);
    uint8x8_t k2 = vsub_u8(w2, w3);

    uint8x8_t q0 = vdup_n_u8(0u), q1 = vdup_n_u8(0u);
    uint8x8_t q2 = vdup_n_u8(0u), q3 = vdup_n_u8(0u);
    LUT17_GATHER_Y33_PAIR(lut4_b, tet4, gb, 0, 1, q0, q1, q2, q3);
    LUT17_GATHER_Y33_PAIR(lut4_b, tet4, gb, 2, 3, q0, q1, q2, q3);
    LUT17_GATHER_Y33_PAIR(lut4_b, tet4, gb, 4, 5, q0, q1, q2, q3);
    LUT17_GATHER_Y33_PAIR(lut4_b, tet4, gb, 6, 7, q0, q1, q2, q3);

    uint16x8_t acc = vmull_u8(q0, k0);
    acc = vmlal_u8(acc, q1, k1);
    acc = vmlal_u8(acc, q2, k2);
    acc = vmlal_u8(acc, q3, w3);
    return vqshrun_n_s16(vaddq_s16(vreinterpretq_s16_u16(acc), vd), 3);
}

#define LUT17_EVEN2_INTERP17(LUT4B, TET4, GBUF, I0, I1, EK0, EK1, EK2, EK3, TBL, VD, D0, D1, D2, D3, OUT_D) do { \
    LUT17_GATHER_C17_PAIR(LUT4B, TET4, GBUF, I0, I1, D0, D1, D2, D3); \
    uint16x8_t _s = vmull_u8(vreinterpret_u8_u32(D0), vtbl1_u8(EK0, TBL)); \
    _s = vmlal_u8(_s, vreinterpret_u8_u32(D1), vtbl1_u8(EK1, TBL)); \
    _s = vmlal_u8(_s, vreinterpret_u8_u32(D2), vtbl1_u8(EK2, TBL)); \
    _s = vmlal_u8(_s, vreinterpret_u8_u32(D3), vtbl1_u8(EK3, TBL)); \
    (OUT_D) = vqshrun_n_s16(vaddq_s16(vreinterpretq_s16_u16(_s), VD), 4); \
} while (0)

#define LUT17_EVEN2_INTERP33(LUT4B, TET4, GBUF, I0, I1, EK0, EK1, EK2, EK3, TBL, VD, D0, D1, D2, D3, OUT_D) do { \
    LUT17_GATHER_C33_PAIR(LUT4B, TET4, GBUF, I0, I1, D0, D1, D2, D3); \
    uint16x8_t _s = vmull_u8(vreinterpret_u8_u32(D0), vtbl1_u8(EK0, TBL)); \
    _s = vmlal_u8(_s, vreinterpret_u8_u32(D1), vtbl1_u8(EK1, TBL)); \
    _s = vmlal_u8(_s, vreinterpret_u8_u32(D2), vtbl1_u8(EK2, TBL)); \
    _s = vmlal_u8(_s, vreinterpret_u8_u32(D3), vtbl1_u8(EK3, TBL)); \
    (OUT_D) = vqshrun_n_s16(vaddq_s16(vreinterpretq_s16_u16(_s), VD), 3); \
} while (0)

/* 8-pixel 17^3 YCbCr color gather + tetrahedral interpolation helper (returns unsigned Y/Cb/Cr) */
__attribute__((optimize("O3"), always_inline))
static inline void lut17_neon_ycbcr8_interp17(
    const uint8_t *lut4_b, const uint32_t *tet4, uint8x8_t vy,
    uint8x8_t cbw, uint8x8_t crw, uint8x8_t m_cb_cr,
    uint16x8_t uv_base, int16x8_t vd01, int16x8_t vd23,
    uint8x8_t *out_y, uint8x8_t *out_cb_u8, uint8x8_t *out_cr_u8)
{
    static const uint8_t BCAST_01[8] __attribute__((aligned(8))) = { 0, 0, 0, 0, 1, 1, 1, 1 };
    Lut17GatherBuf gb;
    vst1q_u16(gb.idx, vaddw_u8(uv_base, vshr_n_u8(vy, 4)));

    uint8x8_t yw   = vsub_u8(vand_u8(vy, vdup_n_u8(15u)), vcge_u8(vy, vdup_n_u8(248u)));
    uint8x8_t cd_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(yw, cbw), vdup_n_u8(4u)), m_cb_cr),
                             vand_u8(vcge_u8(yw, crw), vdup_n_u8(1u)));
    vst1_u8(gb.cd, cd_v);

    uint8x8_t mx  = vmax_u8(yw, cbw), mn = vmin_u8(yw, cbw);
    uint8x8_t w1  = vmax_u8(mx, crw), t  = vmin_u8(mx, crw);
    uint8x8_t w2  = vmax_u8(mn, t),   w3 = vmin_u8(mn, t);
    uint8x8_t ek0 = vsub_u8(vdup_n_u8(16u), w1);
    uint8x8_t ek1 = vsub_u8(w1, w2);
    uint8x8_t ek2 = vsub_u8(w2, w3);
    uint8x8_t ek3 = w3;

    const uint8x8_t  v2    = vdup_n_u8(2u);
    uint8x8_t        tbl   = vld1_u8(BCAST_01);
    uint32x2_t td0 = vdup_n_u32(0u), td1 = vdup_n_u32(0u);
    uint32x2_t td2 = vdup_n_u32(0u), td3 = vdup_n_u32(0u);
    uint8x8_t r01, r23, r45, r67;
    LUT17_EVEN2_INTERP17(lut4_b, tet4, gb, 0, 1, ek0, ek1, ek2, ek3, tbl, vd01, td0, td1, td2, td3, r01);
    tbl = vadd_u8(tbl, v2);
    LUT17_EVEN2_INTERP17(lut4_b, tet4, gb, 2, 3, ek0, ek1, ek2, ek3, tbl, vd23, td0, td1, td2, td3, r23);
    tbl = vadd_u8(tbl, v2);
    LUT17_EVEN2_INTERP17(lut4_b, tet4, gb, 4, 5, ek0, ek1, ek2, ek3, tbl, vd01, td0, td1, td2, td3, r45);
    tbl = vadd_u8(tbl, v2);
    LUT17_EVEN2_INTERP17(lut4_b, tet4, gb, 6, 7, ek0, ek1, ek2, ek3, tbl, vd23, td0, td1, td2, td3, r67);

    uint8x16x2_t u0  = vuzpq_u8(vcombine_u8(r01, r23), vcombine_u8(r45, r67));
    uint8x8x2_t  ycr = vuzp_u8(vget_low_u8(u0.val[0]), vget_high_u8(u0.val[0]));
    uint8x8x2_t  cbz = vuzp_u8(vget_low_u8(u0.val[1]), vget_high_u8(u0.val[1]));
    *out_y     = ycr.val[0];
    *out_cb_u8 = cbz.val[0];
    *out_cr_u8 = ycr.val[1];
}

/* 8-pixel 33^3 YCbCr color gather + tetrahedral interpolation helper (returns unsigned Y/Cb/Cr) */
__attribute__((optimize("O3"), always_inline))
static inline void lut17_neon_ycbcr8_interp33(
    const uint8_t *lut4_b, const uint32_t *tet4, uint8x8_t vy,
    uint8x8_t cbw, uint8x8_t crw, uint8x8_t m_cb_cr,
    uint16x8_t uv_base, int16x8_t vd01, int16x8_t vd23,
    uint8x8_t *out_y, uint8x8_t *out_cb_u8, uint8x8_t *out_cr_u8)
{
    static const uint8_t BCAST_01[8] __attribute__((aligned(8))) = { 0, 0, 0, 0, 1, 1, 1, 1 };
    Lut17GatherBuf gb;
    vst1q_u16(gb.idx, vaddw_u8(uv_base, vshr_n_u8(vy, 3)));

    uint8x8_t yw   = vsub_u8(vand_u8(vy, vdup_n_u8(7u)), vcge_u8(vy, vdup_n_u8(252u)));
    uint8x8_t cd_v = vorr_u8(vorr_u8(vand_u8(vcge_u8(yw, cbw), vdup_n_u8(4u)), m_cb_cr),
                             vand_u8(vcge_u8(yw, crw), vdup_n_u8(1u)));
    vst1_u8(gb.cd, cd_v);

    uint8x8_t mx  = vmax_u8(yw, cbw), mn = vmin_u8(yw, cbw);
    uint8x8_t w1  = vmax_u8(mx, crw), t  = vmin_u8(mx, crw);
    uint8x8_t w2  = vmax_u8(mn, t),   w3 = vmin_u8(mn, t);
    uint8x8_t ek0 = vsub_u8(vdup_n_u8(8u), w1);
    uint8x8_t ek1 = vsub_u8(w1, w2);
    uint8x8_t ek2 = vsub_u8(w2, w3);
    uint8x8_t ek3 = w3;

    const uint8x8_t  v2    = vdup_n_u8(2u);
    uint8x8_t        tbl   = vld1_u8(BCAST_01);
    uint32x2_t td0 = vdup_n_u32(0u), td1 = vdup_n_u32(0u);
    uint32x2_t td2 = vdup_n_u32(0u), td3 = vdup_n_u32(0u);
    uint8x8_t r01, r23, r45, r67;
    LUT17_EVEN2_INTERP33(lut4_b, tet4, gb, 0, 1, ek0, ek1, ek2, ek3, tbl, vd01, td0, td1, td2, td3, r01);
    tbl = vadd_u8(tbl, v2);
    LUT17_EVEN2_INTERP33(lut4_b, tet4, gb, 2, 3, ek0, ek1, ek2, ek3, tbl, vd23, td0, td1, td2, td3, r23);
    tbl = vadd_u8(tbl, v2);
    LUT17_EVEN2_INTERP33(lut4_b, tet4, gb, 4, 5, ek0, ek1, ek2, ek3, tbl, vd01, td0, td1, td2, td3, r45);
    tbl = vadd_u8(tbl, v2);
    LUT17_EVEN2_INTERP33(lut4_b, tet4, gb, 6, 7, ek0, ek1, ek2, ek3, tbl, vd23, td0, td1, td2, td3, r67);

    uint8x16x2_t u0  = vuzpq_u8(vcombine_u8(r01, r23), vcombine_u8(r45, r67));
    uint8x8x2_t  ycr = vuzp_u8(vget_low_u8(u0.val[0]), vget_high_u8(u0.val[0]));
    uint8x8x2_t  cbz = vuzp_u8(vget_low_u8(u0.val[1]), vget_high_u8(u0.val[1]));
    *out_y     = ycr.val[0];
    *out_cb_u8 = cbz.val[0];
    *out_cr_u8 = ycr.val[1];
}

/* 16-pixel Interleaved NEON 17^3 NV16 (4:2:2) Color Row Baker (Bit-Exact 0..255 + 4x4 2D Bayer) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_row_nv16_17_neon(uint8_t *y_row, int8_t *c_row, uint32_t w,
                                        const uint8_t *y17, const uint32_t *lut4,
                                        const int16_t *dy, const int16_t *dc) {
    const uint8_t  *lut4_b = (const uint8_t *)(const void *)lut4;
    const uint32_t *tet1   = TET17_OFF1;
    const uint32_t *tet4   = TET17_OFF4;
    const int16x8_t vd_odd = lut17_pack_vd_y(dy[1], dy[3]);
    const int16x8_t vd_c01 = lut17_pack_vd_c(dy[0], dc[0], dy[2], dc[1]);
    const int16x8_t vd_c23 = lut17_pack_vd_c(dy[0], dc[2], dy[2], dc[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row + x + 128u, 1, 0);

        uint8x8x2_t vy = vld2_u8(y_row + x);
        uint8x8x2_t vc = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb  = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr  = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(15u)), vcge_u8(vcb, vdup_n_u8(248u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(15u)), vcge_u8(vcr, vdup_n_u8(248u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 4);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshll_n_u8(cri, 8), cri, vdup_n_u8(33u)),
                                      vshr_n_u8(vcb, 4), vdup_n_u8(17u));

        uint8x8_t out_y1 = lut17_neon_y8_interp17(y17, tet1, vy.val[1], cbw, crw, m_cb_cr,
                                                  uv_base, vd_odd);

        uint8x8_t out_y0, out_cb, out_cr;
        lut17_neon_ycbcr8_interp17(lut4_b, tet4, vy.val[0], cbw, crw, m_cb_cr,
                                   uv_base, vd_c01, vd_c23, &out_y0, &out_cb, &out_cr);

        uint8x8x2_t y_out = {{ out_y0, out_y1 }};
        uint8x8x2_t c_out = {{ veor_u8(out_cb, vdup_n_u8(0x80u)),
                               veor_u8(out_cr, vdup_n_u8(0x80u)) }};
        vst2_u8(y_row + x, y_out);
        vst2_u8((uint8_t *)(c_row + x), c_out);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
        uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
        process_pair_ycbcr17(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy[x & 3u], (int32_t)dy[(x + 1u) & 3u],
                             (int32_t)dc[(x >> 1) & 3u],
                             y_row + x, c_row + x);
    }
}

/* 16-pixel Interleaved NEON 17^3 NV16 Monochrome Fast Path (100% L1-hot 4.9 KB y17, 0-LSB exact!) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_row_nv16_17_mono_neon(uint8_t *y_row, int8_t *c_row, uint32_t w,
                                             const uint8_t *y17, const uint32_t *lut4,
                                             const int16_t *dy) {
    const uint8x16_t vzero   = vdupq_n_u8(0u);
    const uint32_t  *tet1    = TET17_OFF1;
    const int16x8_t  vd_even = lut17_pack_vd_y(dy[0], dy[2]);
    const int16x8_t  vd_odd  = lut17_pack_vd_y(dy[1], dy[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row + x + 128u, 1, 0);

        uint8x8x2_t vy = vld2_u8(y_row + x);
        uint8x8x2_t vc = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb  = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr  = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(15u)), vcge_u8(vcb, vdup_n_u8(248u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(15u)), vcge_u8(vcr, vdup_n_u8(248u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 4);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshll_n_u8(cri, 8), cri, vdup_n_u8(33u)),
                                      vshr_n_u8(vcb, 4), vdup_n_u8(17u));

        uint8x8_t out_y0 = lut17_neon_y8_interp17(y17, tet1, vy.val[0], cbw, crw, m_cb_cr,
                                                  uv_base, vd_even);
        uint8x8_t out_y1 = lut17_neon_y8_interp17(y17, tet1, vy.val[1], cbw, crw, m_cb_cr,
                                                  uv_base, vd_odd);
        uint8x8x2_t y_out = {{ out_y0, out_y1 }};
        vst2_u8(y_row + x, y_out);
        vst1q_u8((uint8_t *)(c_row + x), vzero);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
        uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
        int8_t ctmp[2];
        process_pair_ycbcr17(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy[x & 3u], (int32_t)dy[(x + 1u) & 3u], 8,
                             y_row + x, ctmp);
        c_row[x]      = 0;
        c_row[x + 1u] = 0;
    }
}

/* 16-pixel Interleaved NEON 33^3 NV16 (4:2:2) Color Row Baker (EVEN first to warm L1 lines!) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_row_nv16_33_neon(uint8_t *y_row, int8_t *c_row, uint32_t w,
                                        const uint32_t *lut4,
                                        const int16_t *dy, const int16_t *dc) {
    const uint8_t  *lut4_b = (const uint8_t *)(const void *)lut4;
    const uint32_t *tet4   = TET33_OFF4;
    const int16x8_t vd_odd = lut17_pack_vd_y(dy[1], dy[3]);
    const int16x8_t vd_c01 = lut17_pack_vd_c(dy[0], dc[0], dy[2], dc[1]);
    const int16x8_t vd_c23 = lut17_pack_vd_c(dy[0], dc[2], dy[2], dc[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row + x + 128u, 1, 0);

        uint8x8x2_t vy = vld2_u8(y_row + x);
        uint8x8x2_t vc = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb  = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr  = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(7u)), vcge_u8(vcb, vdup_n_u8(252u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(7u)), vcge_u8(vcr, vdup_n_u8(252u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 3);
        uint8x8_t cbi     = vshr_n_u8(vcb, 3);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshlq_n_u16(vmovl_u8(cri), 10),
                                               cri, vdup_n_u8(65u)),
                                      cbi, vdup_n_u8(33u));

        /* Phase A: 8 EVEN pixels first (warms L1 cache lines for adjacent odd pixels) */
        uint8x8_t out_y0, out_cb, out_cr;
        lut17_neon_ycbcr8_interp33(lut4_b, tet4, vy.val[0], cbw, crw, m_cb_cr,
                                   uv_base, vd_c01, vd_c23, &out_y0, &out_cb, &out_cr);
        uint8x8x2_t c_out = {{ veor_u8(out_cb, vdup_n_u8(0x80u)),
                               veor_u8(out_cr, vdup_n_u8(0x80u)) }};
        vst2_u8((uint8_t *)(c_row + x), c_out);

        /* Phase B: 8 ODD pixels directly reading byte-0 (Y') of L1-warmed lut4 */
        uint8x8_t out_y1 = lut17_neon_y8_interp33(lut4_b, tet4, vy.val[1], cbw, crw, m_cb_cr,
                                                  uv_base, vd_odd);
        uint8x8x2_t y_out = {{ out_y0, out_y1 }};
        vst2_u8(y_row + x, y_out);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
        uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
        process_pair_ycbcr33(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy[x & 3u], (int32_t)dy[(x + 1u) & 3u],
                             (int32_t)dc[(x >> 1) & 3u],
                             y_row + x, c_row + x);
    }
}

/* 16-pixel Interleaved NEON 33^3 NV16 Monochrome Fast Path (0-LSB bit-exact!) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_row_nv16_33_mono_neon(uint8_t *y_row, int8_t *c_row, uint32_t w,
                                             const uint32_t *lut4, const int16_t *dy) {
    const uint8x16_t vzero   = vdupq_n_u8(0u);
    const uint8_t   *lut4_b  = (const uint8_t *)(const void *)lut4;
    const uint32_t  *tet4    = TET33_OFF4;
    const int16x8_t  vd_even = lut17_pack_vd_y(dy[0], dy[2]);
    const int16x8_t  vd_odd  = lut17_pack_vd_y(dy[1], dy[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row + x + 128u, 1, 0);

        uint8x8x2_t vy = vld2_u8(y_row + x);
        uint8x8x2_t vc = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb  = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr  = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(7u)), vcge_u8(vcb, vdup_n_u8(252u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(7u)), vcge_u8(vcr, vdup_n_u8(252u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 3);
        uint8x8_t cbi     = vshr_n_u8(vcb, 3);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshlq_n_u16(vmovl_u8(cri), 10),
                                               cri, vdup_n_u8(65u)),
                                      cbi, vdup_n_u8(33u));

        uint8x8_t out_y0 = lut17_neon_y8_interp33(lut4_b, tet4, vy.val[0], cbw, crw, m_cb_cr,
                                                  uv_base, vd_even);
        uint8x8_t out_y1 = lut17_neon_y8_interp33(lut4_b, tet4, vy.val[1], cbw, crw, m_cb_cr,
                                                  uv_base, vd_odd);
        uint8x8x2_t y_out = {{ out_y0, out_y1 }};
        vst2_u8(y_row + x, y_out);
        vst1q_u8((uint8_t *)(c_row + x), vzero);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
        uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
        int8_t ctmp[2];
        process_pair_ycbcr33(p_uv, y_row[x], y_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy[x & 3u], (int32_t)dy[(x + 1u) & 3u], 4,
                             y_row + x, ctmp);
        c_row[x]      = 0;
        c_row[x + 1u] = 0;
    }
}

/* 32-pixel (2x16) Interleaved NEON 17^3 NV12 (4:2:0) Color 2-Row Baker (0-LSB exact row0+row1 chroma avg) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_pair_nv12_17_neon(uint8_t *y0_row, uint8_t *y1_row, int8_t *c_row,
                                         uint32_t w, const uint8_t *y17, const uint32_t *lut4,
                                         const int16_t *dy0, const int16_t *dy1, const int16_t *dc) {
    const uint8_t  *lut4_b  = (const uint8_t *)(const void *)lut4;
    const uint32_t *tet1    = TET17_OFF1;
    const uint32_t *tet4    = TET17_OFF4;
    const int16x8_t vd0_odd = lut17_pack_vd_y(dy0[1], dy0[3]);
    const int16x8_t vd0_c01 = lut17_pack_vd_c(dy0[0], dc[0], dy0[2], dc[1]);
    const int16x8_t vd0_c23 = lut17_pack_vd_c(dy0[0], dc[2], dy0[2], dc[3]);
    const int16x8_t vd1_odd = lut17_pack_vd_y(dy1[1], dy1[3]);
    const int16x8_t vd1_c01 = lut17_pack_vd_c(dy1[0], dc[0], dy1[2], dc[1]);
    const int16x8_t vd1_c23 = lut17_pack_vd_c(dy1[0], dc[2], dy1[2], dc[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y0_row + x + 128u, 1, 0);
        __builtin_prefetch(y1_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row  + x + 128u, 1, 0);

        uint8x8x2_t vy0 = vld2_u8(y0_row + x);
        uint8x8x2_t vy1 = vld2_u8(y1_row + x);
        uint8x8x2_t vc  = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb   = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr   = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(15u)), vcge_u8(vcb, vdup_n_u8(248u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(15u)), vcge_u8(vcr, vdup_n_u8(248u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 4);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshll_n_u8(cri, 8), cri, vdup_n_u8(33u)),
                                      vshr_n_u8(vcb, 4), vdup_n_u8(17u));

        /* Row 0: odd via L1 y17, even via YCbCr lut4 -> store y0_row immediately */
        uint8x8_t out_y01 = lut17_neon_y8_interp17(y17, tet1, vy0.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd0_odd);
        uint8x8_t out_y00, cb0_u8, cr0_u8;
        lut17_neon_ycbcr8_interp17(lut4_b, tet4, vy0.val[0], cbw, crw, m_cb_cr,
                                   uv_base, vd0_c01, vd0_c23, &out_y00, &cb0_u8, &cr0_u8);
        uint8x8x2_t y0_out = {{ out_y00, out_y01 }};
        vst2_u8(y0_row + x, y0_out);

        /* Row 1: odd via L1 y17, even via YCbCr lut4 -> store y1_row & averaged chroma */
        uint8x8_t out_y11 = lut17_neon_y8_interp17(y17, tet1, vy1.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd1_odd);
        uint8x8_t out_y10, cb1_u8, cr1_u8;
        lut17_neon_ycbcr8_interp17(lut4_b, tet4, vy1.val[0], cbw, crw, m_cb_cr,
                                   uv_base, vd1_c01, vd1_c23, &out_y10, &cb1_u8, &cr1_u8);
        uint8x8x2_t y1_out = {{ out_y10, out_y11 }};
        vst2_u8(y1_row + x, y1_out);

        /* vhadd_u8(u0, u1) ^ 0x80 == (int8_t)(((int32_t)s0 + (int32_t)s1) >> 1) bit-exact! */
        uint8x8x2_t c_out = {{ veor_u8(vhadd_u8(cb0_u8, cb1_u8), vdup_n_u8(0x80u)),
                               veor_u8(vhadd_u8(cr0_u8, cr1_u8), vdup_n_u8(0x80u)) }};
        vst2_u8((uint8_t *)(c_row + x), c_out);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
        uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
        int32_t dc0 = (int32_t)dc[(x >> 1) & 3u];
        int8_t ca[2], cb2[2];
        process_pair_ycbcr17(p_uv, y0_row[x], y0_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy0[x & 3u], (int32_t)dy0[(x + 1u) & 3u], dc0,
                             y0_row + x, ca);
        process_pair_ycbcr17(p_uv, y1_row[x], y1_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy1[x & 3u], (int32_t)dy1[(x + 1u) & 3u], dc0,
                             y1_row + x, cb2);
        c_row[x]      = (int8_t)(((int32_t)ca[0] + (int32_t)cb2[0]) >> 1);
        c_row[x + 1u] = (int8_t)(((int32_t)ca[1] + (int32_t)cb2[1]) >> 1);
    }
}

/* 32-pixel (2x16) Interleaved NEON 17^3 NV12 Monochrome Fast Path (100% L1-hot 4.9 KB y17, 0-LSB exact!) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_pair_nv12_17_mono_neon(uint8_t *y0_row, uint8_t *y1_row, int8_t *c_row,
                                              uint32_t w, const uint8_t *y17, const uint32_t *lut4,
                                              const int16_t *dy0, const int16_t *dy1) {
    const uint8x16_t vzero    = vdupq_n_u8(0u);
    const uint32_t  *tet1     = TET17_OFF1;
    const int16x8_t  vd0_even = lut17_pack_vd_y(dy0[0], dy0[2]);
    const int16x8_t  vd0_odd  = lut17_pack_vd_y(dy0[1], dy0[3]);
    const int16x8_t  vd1_even = lut17_pack_vd_y(dy1[0], dy1[2]);
    const int16x8_t  vd1_odd  = lut17_pack_vd_y(dy1[1], dy1[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y0_row + x + 128u, 1, 0);
        __builtin_prefetch(y1_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row  + x + 128u, 1, 0);

        uint8x8x2_t vy0 = vld2_u8(y0_row + x);
        uint8x8x2_t vy1 = vld2_u8(y1_row + x);
        uint8x8x2_t vc  = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb   = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr   = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(15u)), vcge_u8(vcb, vdup_n_u8(248u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(15u)), vcge_u8(vcr, vdup_n_u8(248u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 4);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshll_n_u8(cri, 8), cri, vdup_n_u8(33u)),
                                      vshr_n_u8(vcb, 4), vdup_n_u8(17u));

        uint8x8_t out_y00 = lut17_neon_y8_interp17(y17, tet1, vy0.val[0], cbw, crw, m_cb_cr,
                                                   uv_base, vd0_even);
        uint8x8_t out_y01 = lut17_neon_y8_interp17(y17, tet1, vy0.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd0_odd);
        uint8x8x2_t y0_out = {{ out_y00, out_y01 }};
        vst2_u8(y0_row + x, y0_out);

        uint8x8_t out_y10 = lut17_neon_y8_interp17(y17, tet1, vy1.val[0], cbw, crw, m_cb_cr,
                                                   uv_base, vd1_even);
        uint8x8_t out_y11 = lut17_neon_y8_interp17(y17, tet1, vy1.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd1_odd);
        uint8x8x2_t y1_out = {{ out_y10, out_y11 }};
        vst2_u8(y1_row + x, y1_out);
        vst1q_u8((uint8_t *)(c_row + x), vzero);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 4) * 289u + (cb_u >> 4) * 17u;
        uint32_t cb_w = (cb_u & 15u) + (cb_u >= 248u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 15u) + (cr_u >= 248u ? 1u : 0u);
        int8_t ca[2], cb2[2];
        process_pair_ycbcr17(p_uv, y0_row[x], y0_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy0[x & 3u], (int32_t)dy0[(x + 1u) & 3u], 8,
                             y0_row + x, ca);
        process_pair_ycbcr17(p_uv, y1_row[x], y1_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy1[x & 3u], (int32_t)dy1[(x + 1u) & 3u], 8,
                             y1_row + x, cb2);
        c_row[x]      = 0;
        c_row[x + 1u] = 0;
    }
}

/* 32-pixel (2x16) Interleaved NEON 33^3 NV12 (4:2:0) Color 2-Row Baker (0-LSB exact row0+row1 chroma avg) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_pair_nv12_33_neon(uint8_t *y0_row, uint8_t *y1_row, int8_t *c_row,
                                         uint32_t w, const uint32_t *lut4,
                                         const int16_t *dy0, const int16_t *dy1, const int16_t *dc) {
    const uint8_t  *lut4_b  = (const uint8_t *)(const void *)lut4;
    const uint32_t *tet4    = TET33_OFF4;
    const int16x8_t vd0_odd = lut17_pack_vd_y(dy0[1], dy0[3]);
    const int16x8_t vd0_c01 = lut17_pack_vd_c(dy0[0], dc[0], dy0[2], dc[1]);
    const int16x8_t vd0_c23 = lut17_pack_vd_c(dy0[0], dc[2], dy0[2], dc[3]);
    const int16x8_t vd1_odd = lut17_pack_vd_y(dy1[1], dy1[3]);
    const int16x8_t vd1_c01 = lut17_pack_vd_c(dy1[0], dc[0], dy1[2], dc[1]);
    const int16x8_t vd1_c23 = lut17_pack_vd_c(dy1[0], dc[2], dy1[2], dc[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y0_row + x + 128u, 1, 0);
        __builtin_prefetch(y1_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row  + x + 128u, 1, 0);

        uint8x8x2_t vy0 = vld2_u8(y0_row + x);
        uint8x8x2_t vy1 = vld2_u8(y1_row + x);
        uint8x8x2_t vc  = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb   = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr   = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(7u)), vcge_u8(vcb, vdup_n_u8(252u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(7u)), vcge_u8(vcr, vdup_n_u8(252u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 3);
        uint8x8_t cbi     = vshr_n_u8(vcb, 3);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshlq_n_u16(vmovl_u8(cri), 10),
                                               cri, vdup_n_u8(65u)),
                                      cbi, vdup_n_u8(33u));

        /* Row 0: even first (warms L1 lines), then odd -> store y0_row */
        uint8x8_t out_y00, cb0_u8, cr0_u8;
        lut17_neon_ycbcr8_interp33(lut4_b, tet4, vy0.val[0], cbw, crw, m_cb_cr,
                                   uv_base, vd0_c01, vd0_c23, &out_y00, &cb0_u8, &cr0_u8);
        uint8x8_t out_y01 = lut17_neon_y8_interp33(lut4_b, tet4, vy0.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd0_odd);
        uint8x8x2_t y0_out = {{ out_y00, out_y01 }};
        vst2_u8(y0_row + x, y0_out);

        /* Row 1: even first, then odd -> store y1_row & averaged chroma */
        uint8x8_t out_y10, cb1_u8, cr1_u8;
        lut17_neon_ycbcr8_interp33(lut4_b, tet4, vy1.val[0], cbw, crw, m_cb_cr,
                                   uv_base, vd1_c01, vd1_c23, &out_y10, &cb1_u8, &cr1_u8);
        uint8x8_t out_y11 = lut17_neon_y8_interp33(lut4_b, tet4, vy1.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd1_odd);
        uint8x8x2_t y1_out = {{ out_y10, out_y11 }};
        vst2_u8(y1_row + x, y1_out);

        uint8x8x2_t c_out = {{ veor_u8(vhadd_u8(cb0_u8, cb1_u8), vdup_n_u8(0x80u)),
                               veor_u8(vhadd_u8(cr0_u8, cr1_u8), vdup_n_u8(0x80u)) }};
        vst2_u8((uint8_t *)(c_row + x), c_out);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
        uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
        int32_t dc0 = (int32_t)dc[(x >> 1) & 3u];
        int8_t ca[2], cb2[2];
        process_pair_ycbcr33(p_uv, y0_row[x], y0_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy0[x & 3u], (int32_t)dy0[(x + 1u) & 3u], dc0,
                             y0_row + x, ca);
        process_pair_ycbcr33(p_uv, y1_row[x], y1_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy1[x & 3u], (int32_t)dy1[(x + 1u) & 3u], dc0,
                             y1_row + x, cb2);
        c_row[x]      = (int8_t)(((int32_t)ca[0] + (int32_t)cb2[0]) >> 1);
        c_row[x + 1u] = (int8_t)(((int32_t)ca[1] + (int32_t)cb2[1]) >> 1);
    }
}

/* 32-pixel (2x16) Interleaved NEON 33^3 NV12 Monochrome Fast Path (0-LSB bit-exact!) */
__attribute__((optimize("O3"), hot, noinline))
static void lut17_bake_pair_nv12_33_mono_neon(uint8_t *y0_row, uint8_t *y1_row, int8_t *c_row,
                                              uint32_t w, const uint32_t *lut4,
                                              const int16_t *dy0, const int16_t *dy1) {
    const uint8x16_t vzero    = vdupq_n_u8(0u);
    const uint8_t   *lut4_b   = (const uint8_t *)(const void *)lut4;
    const uint32_t  *tet4     = TET33_OFF4;
    const int16x8_t  vd0_even = lut17_pack_vd_y(dy0[0], dy0[2]);
    const int16x8_t  vd0_odd  = lut17_pack_vd_y(dy0[1], dy0[3]);
    const int16x8_t  vd1_even = lut17_pack_vd_y(dy1[0], dy1[2]);
    const int16x8_t  vd1_odd  = lut17_pack_vd_y(dy1[1], dy1[3]);

    uint32_t x = 0u;
    for (; x + 16u <= w; x += 16u) {
        __builtin_prefetch(y0_row + x + 128u, 1, 0);
        __builtin_prefetch(y1_row + x + 128u, 1, 0);
        __builtin_prefetch(c_row  + x + 128u, 1, 0);

        uint8x8x2_t vy0 = vld2_u8(y0_row + x);
        uint8x8x2_t vy1 = vld2_u8(y1_row + x);
        uint8x8x2_t vc  = vld2_u8((const uint8_t *)(c_row + x));
        uint8x8_t vcb   = veor_u8(vc.val[0], vdup_n_u8(0x80u));
        uint8x8_t vcr   = veor_u8(vc.val[1], vdup_n_u8(0x80u));

        uint8x8_t cbw     = vsub_u8(vand_u8(vcb, vdup_n_u8(7u)), vcge_u8(vcb, vdup_n_u8(252u)));
        uint8x8_t crw     = vsub_u8(vand_u8(vcr, vdup_n_u8(7u)), vcge_u8(vcr, vdup_n_u8(252u)));
        uint8x8_t m_cb_cr = vand_u8(vcge_u8(cbw, crw), vdup_n_u8(2u));
        uint8x8_t cri     = vshr_n_u8(vcr, 3);
        uint8x8_t cbi     = vshr_n_u8(vcb, 3);
        uint16x8_t uv_base = vmlal_u8(vmlal_u8(vshlq_n_u16(vmovl_u8(cri), 10),
                                               cri, vdup_n_u8(65u)),
                                      cbi, vdup_n_u8(33u));

        uint8x8_t out_y00 = lut17_neon_y8_interp33(lut4_b, tet4, vy0.val[0], cbw, crw, m_cb_cr,
                                                   uv_base, vd0_even);
        uint8x8_t out_y01 = lut17_neon_y8_interp33(lut4_b, tet4, vy0.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd0_odd);
        uint8x8x2_t y0_out = {{ out_y00, out_y01 }};
        vst2_u8(y0_row + x, y0_out);

        uint8x8_t out_y10 = lut17_neon_y8_interp33(lut4_b, tet4, vy1.val[0], cbw, crw, m_cb_cr,
                                                   uv_base, vd1_even);
        uint8x8_t out_y11 = lut17_neon_y8_interp33(lut4_b, tet4, vy1.val[1], cbw, crw, m_cb_cr,
                                                   uv_base, vd1_odd);
        uint8x8x2_t y1_out = {{ out_y10, out_y11 }};
        vst2_u8(y1_row + x, y1_out);
        vst1q_u8((uint8_t *)(c_row + x), vzero);
    }

    for (; x + 1u < w; x += 2u) {
        uint32_t cb_u = (uint32_t)((int32_t)c_row[x] + 128);
        uint32_t cr_u = (uint32_t)((int32_t)c_row[x + 1u] + 128);
        const uint32_t *p_uv = lut4 + (cr_u >> 3) * 1089u + (cb_u >> 3) * 33u;
        uint32_t cb_w = (cb_u & 7u) + (cb_u >= 252u ? 1u : 0u);
        uint32_t cr_w = (cr_u & 7u) + (cr_u >= 252u ? 1u : 0u);
        int8_t ca[2], cb2[2];
        process_pair_ycbcr33(p_uv, y0_row[x], y0_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy0[x & 3u], (int32_t)dy0[(x + 1u) & 3u], 4,
                             y0_row + x, ca);
        process_pair_ycbcr33(p_uv, y1_row[x], y1_row[x + 1u], cb_w, cr_w,
                             cb_w >= cr_w,
                             (int32_t)dy1[x & 3u], (int32_t)dy1[(x + 1u) & 3u], 4,
                             y1_row + x, cb2);
        c_row[x]      = 0;
        c_row[x + 1u] = 0;
    }
}

/* ============================================================================
 * 16-Row Strip-Batched D-Cache + Unified Single-Barrier Multi-Slice SMP Engine
 * ============================================================================ */

static void lut17_bake_nv16_strip(uint32_t y_va, uint32_t c_va, uint32_t w,
                                  uint32_t r0, uint32_t r1,
                                  uint32_t ys, uint32_t cs,
                                  int y_cached, int c_cached, int dith_mode,
                                  uint32_t phys_row0, uint32_t phys_step,
                                  uint8_t grid, uint8_t is_mono,
                                  Lut17StripProf *prof) {
    const uint32_t *const lut4 = s_lut_buf->ycbcr;
    const uint8_t  *const luty = s_lut_buf->y17;
    const uint32_t dm = (dith_mode >= LUT_DITHER_OFF && dith_mode <= LUT_DITHER_STRONG)
                        ? (uint32_t)dith_mode : (uint32_t)LUT_DITHER_STD;

    /* Strip-batched 64B DCCIMVAC before ONE single DSB SY (safe for photo plugin chains!) */
    uint32_t t0 = prof ? s5_prof_cyc() : 0u;
    if (y_cached || c_cached) {
        for (uint32_t row = r0; row < r1; ++row) {
            if (y_cached) lut17_dcache_row_clean_inv_nodsb(y_va + row * ys, w);
            if (c_cached) lut17_dcache_row_clean_inv_nodsb(c_va + row * cs, w);
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
    uint32_t t1 = prof ? s5_prof_cyc() : 0u;
    if (prof)
        prof->cyc_inv += (uint64_t)(uint32_t)(t1 - t0);

    const int is33 = (grid == 33u);
    for (uint32_t row = r0; row < r1; ++row) {
        uint32_t y_row_va = y_va + row * ys;
        uint32_t c_row_va = c_va + row * cs;
        uint32_t tp0 = prof ? s5_prof_cyc() : 0u;

        /* Exact physical frame row modulo 4: seamless 4x4 Bayer phase across Pass-1 & Pass-2! */
        uint32_t ph = (phys_row0 + row * phys_step) & 3u;
        if (is33) {
            const int16_t *drow = BAYER33_4X4[dm][ph];
            if (is_mono) {
                lut17_bake_row_nv16_33_mono_neon((uint8_t *)(uintptr_t)y_row_va,
                                                 (int8_t  *)(uintptr_t)c_row_va, w, lut4, drow);
            } else {
                lut17_bake_row_nv16_33_neon((uint8_t *)(uintptr_t)y_row_va,
                                            (int8_t  *)(uintptr_t)c_row_va, w, lut4, drow, drow);
            }
        } else {
            const int16_t *drow = BAYER17_4X4[dm][ph];
            if (is_mono) {
                lut17_bake_row_nv16_17_mono_neon((uint8_t *)(uintptr_t)y_row_va,
                                                 (int8_t  *)(uintptr_t)c_row_va, w, luty, lut4, drow);
            } else {
                lut17_bake_row_nv16_17_neon((uint8_t *)(uintptr_t)y_row_va,
                                            (int8_t  *)(uintptr_t)c_row_va, w, luty, lut4, drow, drow);
            }
        }

        uint32_t tp1 = prof ? s5_prof_cyc() : 0u;
        if (y_cached) lut17_dcache_row_clean_nodsb(y_row_va, w);
        if (c_cached) lut17_dcache_row_clean_nodsb(c_row_va, w);
        if (prof) {
            uint32_t tp2 = s5_prof_cyc();
            prof->cyc_pix += (uint64_t)(uint32_t)(tp1 - tp0);
            prof->cyc_cln += (uint64_t)(uint32_t)(tp2 - tp1);
        }
    }
}

static void lut17_bake_nv12_strip(uint32_t y_va, uint32_t c_va, uint32_t w,
                                  uint32_t r0, uint32_t r1,
                                  uint32_t ys, uint32_t cs,
                                  int y_cached, int c_cached, int dith_mode,
                                  uint32_t phys_row0,
                                  uint8_t grid, uint8_t is_mono,
                                  Lut17StripProf *prof) {
    const uint32_t *const lut4 = s_lut_buf->ycbcr;
    const uint8_t  *const luty = s_lut_buf->y17;
    const uint32_t dm = (dith_mode >= LUT_DITHER_OFF && dith_mode <= LUT_DITHER_STRONG)
                        ? (uint32_t)dith_mode : (uint32_t)LUT_DITHER_STD;

    uint32_t t0 = prof ? s5_prof_cyc() : 0u;
    if (y_cached || c_cached) {
        for (uint32_t row = r0; row + 1u < r1; row += 2u) {
            if (y_cached) {
                lut17_dcache_row_clean_inv_nodsb(y_va + row * ys, w);
                lut17_dcache_row_clean_inv_nodsb(y_va + (row + 1u) * ys, w);
            }
            if (c_cached)
                lut17_dcache_row_clean_inv_nodsb(c_va + (row >> 1) * cs, w);
        }
        __asm__ volatile("dsb sy" ::: "memory");
    }
    uint32_t t1 = prof ? s5_prof_cyc() : 0u;
    if (prof)
        prof->cyc_inv += (uint64_t)(uint32_t)(t1 - t0);

    const int is33 = (grid == 33u);

    for (uint32_t row = r0; row + 1u < r1; row += 2u) {
        uint32_t y0_va = y_va + row * ys;
        uint32_t y1_va = y_va + (row + 1u) * ys;
        uint32_t cr_va = c_va + (row >> 1) * cs;
        uint32_t tp0 = prof ? s5_prof_cyc() : 0u;
        uint32_t pr  = phys_row0 + row;

        if (is33) {
            const int16_t *dy0 = BAYER33_4X4[dm][pr & 3u];
            const int16_t *dy1 = BAYER33_4X4[dm][(pr + 1u) & 3u];
            const int16_t *dc  = BAYER33_4X4[dm][(pr >> 1) & 3u];
            if (is_mono) {
                lut17_bake_pair_nv12_33_mono_neon((uint8_t *)(uintptr_t)y0_va,
                                                  (uint8_t *)(uintptr_t)y1_va,
                                                  (int8_t  *)(uintptr_t)cr_va,
                                                  w, lut4, dy0, dy1);
            } else {
                lut17_bake_pair_nv12_33_neon((uint8_t *)(uintptr_t)y0_va,
                                             (uint8_t *)(uintptr_t)y1_va,
                                             (int8_t  *)(uintptr_t)cr_va,
                                             w, lut4, dy0, dy1, dc);
            }
        } else {
            const int16_t *dy0 = BAYER17_4X4[dm][pr & 3u];
            const int16_t *dy1 = BAYER17_4X4[dm][(pr + 1u) & 3u];
            const int16_t *dc  = BAYER17_4X4[dm][(pr >> 1) & 3u];
            if (is_mono) {
                lut17_bake_pair_nv12_17_mono_neon((uint8_t *)(uintptr_t)y0_va,
                                                  (uint8_t *)(uintptr_t)y1_va,
                                                  (int8_t  *)(uintptr_t)cr_va,
                                                  w, luty, lut4, dy0, dy1);
            } else {
                lut17_bake_pair_nv12_17_neon((uint8_t *)(uintptr_t)y0_va,
                                             (uint8_t *)(uintptr_t)y1_va,
                                             (int8_t  *)(uintptr_t)cr_va,
                                             w, luty, lut4, dy0, dy1, dc);
            }
        }

        uint32_t tp1 = prof ? s5_prof_cyc() : 0u;
        if (y_cached) {
            lut17_dcache_row_clean_nodsb(y0_va, w);
            lut17_dcache_row_clean_nodsb(y1_va, w);
        }
        if (c_cached) lut17_dcache_row_clean_nodsb(cr_va, w);
        if (prof) {
            uint32_t tp2 = s5_prof_cyc();
            prof->cyc_pix += (uint64_t)(uint32_t)(tp1 - tp0);
            prof->cyc_cln += (uint64_t)(uint32_t)(tp2 - tp1);
        }
    }
}

static void lut17_smp_dispatch_cb(void *user_ctx, uint32_t u0, uint32_t u1, uint32_t worker_idx) {
    S5LutDispatchCtx *d = (S5LutDispatchCtx *)user_ctx;
    Lut17StripProf *prof = (worker_idx == 0u) ? d->main_prof : 0;
    uint32_t rows_acc = 0u;

    for (uint32_t s = u0; s < u1; ++s) {
        uint32_t si = 0u;
        while (si + 1u < d->slice_count && s >= d->strip_end[si])
            ++si;
        const S5PhotoSlice *sl = &d->slices[si];
        uint32_t base_s = (si > 0u) ? d->strip_end[si - 1u] : 0u;
        uint32_t r0     = (s - base_s) * 16u;
        uint32_t h_lim  = d->is_nv16 ? sl->h : (sl->h & ~1u);
        if (r0 >= h_lim)
            continue;
        uint32_t r1 = r0 + 16u;
        if (r1 > h_lim)
            r1 = h_lim;

        if (d->is_nv16) {
            lut17_bake_nv16_strip(sl->y_va, sl->c_va, d->w, r0, r1, sl->ys, sl->cs,
                                  d->y_cached, d->c_cached, d->use_dith,
                                  sl->phys_row0, sl->phys_step, d->grid, d->is_mono, prof);
        } else {
            lut17_bake_nv12_strip(sl->y_va, sl->c_va, d->w, r0, r1, sl->ys, sl->cs,
                                  d->y_cached, d->c_cached, d->use_dith,
                                  sl->phys_row0, d->grid, d->is_mono, prof);
        }
        rows_acc += (r1 - r0);
    }
    if (worker_idx < 3u)
        s_worker_rows[worker_idx].rows += rows_acc;
}

static void apply_lut17_pass_slices(const S5PhotoPass *pass, int use_dith,
                                    S5ProfSession *out_prof) {
    if (!pass || pass->slice_count == 0u)
        return;

    Lut17StripProf sp = { 0u, 0u, 0u };
    S5LutDispatchCtx dctx;
    dctx.slices            = pass->slices;
    dctx.slice_count       = pass->slice_count;
    dctx.w                 = pass->w;
    dctx.y_cached          = pass->y_cached;
    dctx.c_cached          = pass->c_cached;
    dctx.use_dith          = use_dith;
    dctx.grid              = s_lut_grid;
    dctx.is_nv16           = pass->is_nv16;
    dctx.is_mono           = s_lut_is_mono;
    dctx._pad              = 0u;
    dctx.main_prof         = &sp;
    s_worker_rows[0].rows  = 0u;
    s_worker_rows[1].rows  = 0u;
    s_worker_rows[2].rows  = 0u;

    uint32_t total_strips = 0u;
    for (uint32_t si = 0u; si < pass->slice_count && si < S5_PHOTO_MAX_SLICES; ++si) {
        uint32_t sh = pass->is_nv16 ? pass->slices[si].h : (pass->slices[si].h & ~1u);
        total_strips += (sh + 15u) >> 4;
        dctx.strip_end[si] = total_strips;
    }
    if (total_strips == 0u)
        return;

    S5SmpRunStats st;
    uint32_t cur_core = s5_prof_core_id();
    /* ONE single SMP launch & dormancy join across ALL slices (Pass-2 k=3 zero mid-frame barrier!) */
    s5_smp_pool_run(&s_smp, s_smp_en, total_strips, 1u, 4u, lut17_smp_dispatch_cb, &dctx, &st);

    if (out_prof) {
        out_prof->phase_cyc[PROF_PH_INV]  = sp.cyc_inv;
        out_prof->phase_cyc[PROF_PH_PIX]  = sp.cyc_pix;
        out_prof->phase_cyc[PROF_PH_CLN]  = sp.cyc_cln;
        out_prof->phase_cyc[PROF_PH_WAIT] = st.cyc_wait;
        out_prof->cpu_core                = cur_core;
        out_prof->core_work[0]            = s_worker_rows[0].rows;
        out_prof->core_work[1]            = s_worker_rows[1].rows;
        out_prof->core_work[2]            = s_worker_rows[2].rows;
        out_prof->main_units              = pass->w * s_worker_rows[0].rows;
        out_prof->w_core[0]               = st.w_core[0];
        out_prof->w_core[1]               = st.w_core[1];
        out_prof->smp_used                = st.smp_used;
    }
}

/* ============================================================================
 * Retro 35mm Film Camera Quartz Red Date/Time Stamp (Pure Integer SDF + Glow)
 * ============================================================================ */

typedef struct {
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
} S5ClockTime;

/* Read verified DC-S5 V2.9 live camera clock RAM struct (0x08AA047A, 2B-aligned).
 * Uses byte-wise double-read consistency loop (alignment-safe under -mno-unaligned-access). */
static void read_camera_clock(S5ClockTime *out) {
    const volatile uint8_t *p = (const volatile uint8_t *)(uintptr_t)ADDR_LIVE_CLOCK;
    uint8_t a[7], b[7];
    for (uint32_t tries = 0u; tries < 4u; ++tries) {
        for (uint32_t i = 0u; i < 7u; ++i) a[i] = p[i];
        __asm__ volatile("dmb sy" ::: "memory");
        for (uint32_t i = 0u; i < 7u; ++i) b[i] = p[i];
        int same = 1;
        for (uint32_t i = 0u; i < 7u; ++i) {
            if (a[i] != b[i]) { same = 0; break; }
        }
        if (same) break;
    }
    uint16_t yr = (uint16_t)((uint16_t)a[0] | ((uint16_t)a[1] << 8));
    if (yr >= 2000u && yr <= 2099u &&
        a[2] >= 1u && a[2] <= 12u &&
        a[3] >= 1u && a[3] <= 31u &&
        a[4] <= 23u && a[5] <= 59u && a[6] <= 59u) {
        out->year  = yr;
        out->month = a[2];
        out->day   = a[3];
        out->hour  = a[4];
        out->min   = a[5];
        out->sec   = a[6];
    } else {
        out->year  = 2026u;
        out->month = 1u;
        out->day   = 19u;
        out->hour  = 21u;
        out->min   = 34u;
        out->sec   = 0u;
    }
}

static void stamp_put_ch(char *out, uint32_t *pos, uint32_t cap, char c) {
    if (*pos + 1u < cap) {
        out[*pos] = c;
        (*pos)++;
        out[*pos] = '\0';
    }
}

static void stamp_put2(char *out, uint32_t *pos, uint32_t cap, uint32_t v, char pad) {
    uint32_t tens = (v / 10u) % 10u;
    uint32_t ones = v % 10u;
    if (tens == 0u && pad != '0') {
        if (pad != '\0')
            stamp_put_ch(out, pos, cap, pad);
    } else {
        stamp_put_ch(out, pos, cap, (char)('0' + tens));
    }
    stamp_put_ch(out, pos, cap, (char)('0' + ones));
}

static uint32_t format_stamp_text(int32_t fmt, const S5ClockTime *t, char *out, uint32_t cap) {
    uint32_t pos = 0u;
    if (cap == 0u) return 0u;
    out[0] = '\0';
    uint32_t yy = (uint32_t)(t->year % 100u);
    switch (fmt) {
    case 1: /* '26  1 19  (Classic 35mm Contax/Ricoh quartz date back) */
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->month, ' ');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, ' ');
        break;
    case 2: /* 1 19 '26  (US M D 'YY) */
        stamp_put2(out, &pos, cap, t->month, '\0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, ' ');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        break;
    case 3: /* 19 21:34  (Day + 24h Time) */
        stamp_put2(out, &pos, cap, t->day, ' ');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->hour, '0');
        stamp_put_ch(out, &pos, cap, ':');
        stamp_put2(out, &pos, cap, t->min, '0');
        break;
    case 4: /* '26 01 19  (Zero-padded 'YY MM DD) */
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->month, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, '0');
        break;
    case 5: /* 2026.01.19 */
        stamp_put2(out, &pos, cap, (uint32_t)(t->year / 100u), '0');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, '.');
        stamp_put2(out, &pos, cap, t->month, '0');
        stamp_put_ch(out, &pos, cap, '.');
        stamp_put2(out, &pos, cap, t->day, '0');
        break;
    case 6: /* '26 1 19 21:34 */
        stamp_put_ch(out, &pos, cap, '\'');
        stamp_put2(out, &pos, cap, yy, '0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->month, '\0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->day, '\0');
        stamp_put_ch(out, &pos, cap, ' ');
        stamp_put2(out, &pos, cap, t->hour, '0');
        stamp_put_ch(out, &pos, cap, ':');
        stamp_put2(out, &pos, cap, t->min, '0');
        break;
    default:
        break;
    }
    return pos;
}

/* Classic 7-segment LED bitmasks: bit0=a(top), 1=b(tr), 2=c(br), 3=d(bot), 4=e(bl), 5=f(tl), 6=g(mid) */
static const uint8_t SEG7_MASK[10] = {
    0x3Fu, /* 0 */
    0x06u, /* 1 (b+c right-aligned, authentic quartz LCD/LED spacing) */
    0x5Bu, /* 2 */
    0x4Fu, /* 3 */
    0x66u, /* 4 */
    0x6Du, /* 5 */
    0x7Du, /* 6 */
    0x07u, /* 7 */
    0x7Fu, /* 8 */
    0x6Fu  /* 9 */
};

static uint32_t glyph_advance_256(char ch) {
    if (ch >= '0' && ch <= '9') return 188u;
    if (ch == '\'')             return 96u;
    if (ch == ':')              return 104u;
    if (ch == '.')              return 96u;
    if (ch == ' ')              return 196u;
    return 120u;
}

typedef struct {
    int16_t gx0;
    int16_t gx1;
    int16_t gy0;
    int16_t gy1;
} S5StampSeg;

#define STAMP_TILE_W       256u
#define STAMP_R_HALO       64u

/* Static .bss stroke & 16B-aligned L1-resident tile exposure accumulators (2,816 B, zero stack!) */
static S5StampSeg s_stamp_segs[96];
static uint16_t   s_stamp_ec[2][STAMP_TILE_W] __attribute__((aligned(16)));
static uint16_t   s_stamp_eh[2][STAMP_TILE_W] __attribute__((aligned(16)));

static uint32_t build_stamp_segs(const char *text, uint32_t len, uint32_t *out_adv256) {
    uint32_t n = 0u;
    int32_t off = 0;
    for (uint32_t i = 0u; i < len; ++i) {
        char ch = text[i];
        if (ch >= '0' && ch <= '9') {
            uint8_t m = SEG7_MASK[ch - '0'];
            #define EMIT_SEG(x0, x1, y0, y1) do { \
                if (n < 96u) { \
                    s_stamp_segs[n].gx0 = (int16_t)(off + (x0)); \
                    s_stamp_segs[n].gx1 = (int16_t)(off + (x1)); \
                    s_stamp_segs[n].gy0 = (int16_t)(y0); \
                    s_stamp_segs[n].gy1 = (int16_t)(y1); \
                    ++n; \
                } \
            } while (0)
            /* Sculpted 35mm quartz 7-segment LED mask: full-span outer horizontal bars (x=38..114)
             * yield smooth rounded outer corners without boxy step-notches at 24MP, while vertical
             * gaps (50..104 / 152..206) produce the authentic crimson mid-waist pinch on 1/0/8. */
            if (m & 0x01u) EMIT_SEG( 38, 114,  24,  24); /* a (top) */
            if (m & 0x02u) EMIT_SEG(130, 130,  50, 104); /* b (tr)  */
            if (m & 0x04u) EMIT_SEG(130, 130, 152, 206); /* c (br)  */
            if (m & 0x08u) EMIT_SEG( 38, 114, 232, 232); /* d (bot) */
            if (m & 0x10u) EMIT_SEG( 22,  22, 152, 206); /* e (bl)  */
            if (m & 0x20u) EMIT_SEG( 22,  22,  50, 104); /* f (tl)  */
            if (m & 0x40u) EMIT_SEG( 42, 110, 128, 128); /* g (mid) */
            #undef EMIT_SEG
        } else if (ch == '\'') {
            if (n < 96u) {
                s_stamp_segs[n].gx0 = (int16_t)(off + 34);
                s_stamp_segs[n].gx1 = (int16_t)(off + 34);
                s_stamp_segs[n].gy0 = 0;
                s_stamp_segs[n].gy1 = 26;
                ++n;
            }
        } else if (ch == ':') {
            if (n + 1u < 96u) {
                s_stamp_segs[n].gx0 = (int16_t)(off + 50);
                s_stamp_segs[n].gx1 = (int16_t)(off + 50);
                s_stamp_segs[n].gy0 = 84;
                s_stamp_segs[n].gy1 = 84;
                ++n;
                s_stamp_segs[n].gx0 = (int16_t)(off + 50);
                s_stamp_segs[n].gx1 = (int16_t)(off + 50);
                s_stamp_segs[n].gy0 = 172;
                s_stamp_segs[n].gy1 = 172;
                ++n;
            }
        } else if (ch == '.') {
            if (n < 96u) {
                s_stamp_segs[n].gx0 = (int16_t)(off + 50);
                s_stamp_segs[n].gx1 = (int16_t)(off + 50);
                s_stamp_segs[n].gy0 = 224;
                s_stamp_segs[n].gy1 = 224;
                ++n;
            }
        }
        off += (int32_t)glyph_advance_256(ch);
    }
    *out_adv256 = (uint32_t)off;
    return n;
}

static inline void stamp_zero_tile_neon(uint16_t *ec_buf, uint16_t *eh_buf, uint32_t tw) {
    uint16x8_t vz = vdupq_n_u16(0u);
    for (uint32_t i = 0u; i < tw; i += 8u) {
        vst1q_u16(ec_buf + i, vz);
        vst1q_u16(eh_buf + i, vz);
    }
}

/* 100% ARMv7-A NEON 8-pixel optical PSF exposure accumulator (ZERO LUTs, ZERO scalar tail):
 *   Core PSF: ((clamp(1023 - d2, 0..1023) >> 2)^3) >> 16  (matches exp(-(d/16.5)^2.25) within ~1%)
 *   Halo PSF: ((clamp(4095 - d2, 0..4095) >> 4)^3) >> 16  (matches exp(-d2/(2*24.5^2)) within ~2%)
 * Lazily zeroes the 16B-aligned L1 tile buffers on first overlapping segment; returns 1 if hit. */
__attribute__((optimize("O3", "no-tree-loop-distribute-patterns")))
static int stamp_accum_tile_row_neon(uint32_t n_segs, int32_t gy, int32_t shear_q16,
                                     uint32_t ox, uint32_t dh, uint32_t step_x_q16,
                                     uint32_t tx0, uint32_t tx1,
                                     uint16_t *ec_buf, uint16_t *eh_buf) {
    uint32_t tw = tx1 - tx0;
    int32_t shear = shear_q16 >> 16;
    int dirty = 0;

    const int16x8_t vzero_s16 = vdupq_n_s16(0);
    const int16x8_t v64_s16   = vdupq_n_s16(64);
    const int16x8_t v1023_s16 = vdupq_n_s16(1023);
    const int16x8_t v4095_s16 = vdupq_n_s16(4095);
    const int32_t   st        = (int32_t)step_x_q16;
    const int32x4_t vstep8    = vdupq_n_s32(st * 8);

    for (uint32_t si = 0u; si < n_segs; ++si) {
        const S5StampSeg *s = &s_stamp_segs[si];
        int32_t dy = (gy < s->gy0) ? (s->gy0 - gy) : ((gy > s->gy1) ? (gy - s->gy1) : 0);
        if ((uint32_t)dy >= STAMP_R_HALO) continue;

        int32_t sx0 = (int32_t)s->gx0 + shear - (int32_t)STAMP_R_HALO;
        int32_t sx1 = (int32_t)s->gx1 + shear + (int32_t)STAMP_R_HALO;
        int32_t px0 = (int32_t)ox + ((sx0 * (int32_t)dh) >> 8) - 2;
        int32_t px1 = (int32_t)ox + (((sx1 * (int32_t)dh) + 255) >> 8) + 2;
        if (px0 < (int32_t)tx0) px0 = (int32_t)tx0;
        if (px1 > (int32_t)tx1) px1 = (int32_t)tx1;
        if (px0 >= px1) continue;

        if (!dirty) {
            stamp_zero_tile_neon(ec_buf, eh_buf, tw);
            dirty = 1;
        }

        uint32_t lx0 = ((uint32_t)px0 - tx0) & ~7u;
        uint32_t lx1 = (((uint32_t)px1 - tx0) + 7u) & ~7u;
        if (lx1 > tw) lx1 = tw;

        const int16x8_t vdy2  = vdupq_n_s16((int16_t)(dy * dy));
        const int16x8_t vsgx0 = vdupq_n_s16(s->gx0);
        const int16x8_t vsgx1 = vdupq_n_s16(s->gx1);

        int32_t g0 = ((int32_t)(tx0 + lx0) - (int32_t)ox) * st + (int32_t)(step_x_q16 >> 1) - shear_q16;
        int32x4_t vg_lo = vdupq_n_s32(g0);
        vg_lo = vsetq_lane_s32(g0 + st,     vg_lo, 1);
        vg_lo = vsetq_lane_s32(g0 + st * 2, vg_lo, 2);
        vg_lo = vsetq_lane_s32(g0 + st * 3, vg_lo, 3);
        int32x4_t vg_hi = vaddq_s32(vg_lo, vdupq_n_s32(st * 4));

        for (uint32_t lx = lx0; lx < lx1; lx += 8u) {
            int16x8_t vg = vcombine_s16(vshrn_n_s32(vg_lo, 16), vshrn_n_s32(vg_hi, 16));
            vg_lo = vaddq_s32(vg_lo, vstep8);
            vg_hi = vaddq_s32(vg_hi, vstep8);

            int16x8_t vdx = vmaxq_s16(vmaxq_s16(vsubq_s16(vsgx0, vg), vsubq_s16(vg, vsgx1)), vzero_s16);
            vdx = vminq_s16(vdx, v64_s16);
            int16x8_t vd2 = vmlaq_s16(vdy2, vdx, vdx);

            uint16x8_t vuc  = vshrq_n_u16(vreinterpretq_u16_s16(vmaxq_s16(vsubq_s16(v1023_s16, vd2), vzero_s16)), 2);
            uint16x8_t vuc2 = vshrq_n_u16(vmulq_u16(vuc, vuc), 8);
            uint16x8_t vuc3 = vshrq_n_u16(vmulq_u16(vuc2, vuc), 8);

            uint16x8_t vuh  = vshrq_n_u16(vreinterpretq_u16_s16(vmaxq_s16(vsubq_s16(v4095_s16, vd2), vzero_s16)), 4);
            uint16x8_t vuh2 = vshrq_n_u16(vmulq_u16(vuh, vuh), 8);
            uint16x8_t vuh3 = vshrq_n_u16(vmulq_u16(vuh2, vuh), 8);

            vst1q_u16(ec_buf + lx, vaddq_u16(vld1q_u16(ec_buf + lx), vuc3));
            vst1q_u16(eh_buf + lx, vaddq_u16(vld1q_u16(eh_buf + lx), vuh3));
        }
    }
    return dirty;
}

/* 100% ARMv7-A NEON 8-pixel photographic film H-D shoulder + BT.601 YCbCr<->RGB + Screen/DIR blend:
 *   - Evaluates 8 pixels simultaneously with ZERO LUT lookups and ZERO scalar branches.
 *   - Packs BT.601 coefficients into 3 D-registers (v*_lane_*) + vshl #6 for *64 to avoid spills.
 *   - Bit-exact pass-through on untouched lanes (ec|eh == 0) via hardware VBSL mask.
 *   - Returns 8 output Y bytes + 4 pairwise-summed Cb/Cr int16x4 lanes for 4:2:2 or 4:2:0 writeback. */
static inline void quartz_blend_8px_neon(uint8x8_t vy_orig, int8x8_t vcb_orig8, int8x8_t vcr_orig8,
                                         uint16x8_t vec, uint16x8_t veh,
                                         uint8x8_t *vy_out, int16x4_t *vcb_pair, int16x4_t *vcr_pair) {
    const uint16x8_t v255_u16 = vdupq_n_u16(255u);
    const uint16x8_t v256_u16 = vdupq_n_u16(256u);
    const int16x8_t  vzero_s  = vdupq_n_s16(0);
    const int16x8_t  v255_s   = vdupq_n_s16(255);

    static const int16_t  COEF_YUV[4] = { 180, 44, 92, 227 };
    static const int16_t  COEF_C[4]   = { -22, -42, -54, -10 };
    static const uint16_t COEF_Y[4]   = { 77u, 150u, 29u, 56u };
    const int16x4_t  vcyuv = vld1_s16(COEF_YUV);
    const int16x4_t  vcc   = vld1_s16(COEF_C);
    const uint16x4_t vcy   = vld1_u16(COEF_Y);

    /* 1. Film H-D shoulder emission curves (R saturates first; G/B steeper toe -> deep red halo!) */
    uint16x8_t ver  = vminq_u16(vaddq_u16(vec, vshrq_n_u16(veh, 2)), vdupq_n_u16(474u));
    uint16x8_t vxr  = vshrq_n_u16(vmulq_n_u16(ver, 138u), 8);
    uint16x8_t vtr  = vsubq_u16(v255_u16, vxr);
    uint16x8_t vtr2 = vshrq_n_u16(vmulq_u16(vtr, vtr), 8);
    uint16x8_t vtr4 = vshrq_n_u16(vmulq_u16(vtr2, vtr2), 8);
    uint16x8_t vemr = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vtr4), 243u), 8);

    uint16x8_t veg  = vminq_u16(vaddq_u16(vec, vshrq_n_u16(veh, 4)), vdupq_n_u16(296u));
    uint16x8_t vsg  = vshrq_n_u16(vmulq_n_u16(veg, 220u), 8);
    uint16x8_t vsg2 = vshrq_n_u16(vmulq_u16(vsg, vsg), 8);
    uint16x8_t vig  = vsubq_u16(v255_u16, vsg2);
    uint16x8_t vemg = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vshrq_n_u16(vmulq_u16(vig, vig), 8)), 49u), 8);

    uint16x8_t veb  = vminq_u16(vec, vdupq_n_u16(314u));
    uint16x8_t vsb  = vshrq_n_u16(vmulq_n_u16(veb, 208u), 8);
    uint16x8_t vsb2 = vshrq_n_u16(vmulq_u16(vsb, vsb), 8);
    uint16x8_t vsb3 = vshrq_n_u16(vmulq_u16(vsb2, vsb), 8);
    uint16x8_t vib  = vsubq_u16(v255_u16, vsb3);
    uint16x8_t vemb = vshrq_n_u16(vmulq_n_u16(vsubq_u16(v255_u16, vshrq_n_u16(vmulq_u16(vib, vib), 8)), 26u), 8);

    /* 2. Fast Q7 BT.601 YCbCr -> RGB (100% int16x8_t, zero 32-bit widening!) */
    int16x8_t vy_s  = vreinterpretq_s16_u16(vmovl_u8(vy_orig));
    int16x8_t vcb_s = vmovl_s8(vcb_orig8);
    int16x8_t vcr_s = vmovl_s8(vcr_orig8);

    int16x8_t vr_s = vaddq_s16(vy_s, vrshrq_n_s16(vmulq_lane_s16(vcr_s, vcyuv, 0), 7));
    int16x8_t vg_s = vsubq_s16(vy_s, vrshrq_n_s16(vmlaq_lane_s16(vmulq_lane_s16(vcb_s, vcyuv, 1), vcr_s, vcyuv, 2), 7));
    int16x8_t vb_s = vaddq_s16(vy_s, vrshrq_n_s16(vmulq_lane_s16(vcb_s, vcyuv, 3), 7));

    uint16x8_t vr = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vr_s, vzero_s), v255_s));
    uint16x8_t vg = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vg_s, vzero_s), v255_s));
    uint16x8_t vb = vreinterpretq_u16_s16(vminq_s16(vmaxq_s16(vb_s, vzero_s), v255_s));

    /* 3. Photographic Screen blend + gentle DIR red-layer dye suppression on G/B (56/256) */
    uint16x8_t vatt = vsubq_u16(v256_u16, vshrq_n_u16(vmulq_lane_u16(vemr, vcy, 3), 8));
    uint16x8_t vga  = vshrq_n_u16(vmulq_u16(vg, vatt), 8);
    uint16x8_t vba  = vshrq_n_u16(vmulq_u16(vb, vatt), 8);

    uint16x8_t vnr = vaddq_u16(vr,  vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vr),  vemr), 8));
    uint16x8_t vng = vaddq_u16(vga, vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vga), vemg), 8));
    uint16x8_t vnb = vaddq_u16(vba, vshrq_n_u16(vmulq_u16(vsubq_u16(v255_u16, vba), vemb), 8));

    /* 4. Fast Q7/Q8 BT.601 RGB -> YCbCr (exact neutral gray Cb=Cr=0, *64 via shift!) */
    uint16x8_t vy_sum = vmlaq_lane_u16(vmlaq_lane_u16(vmulq_lane_u16(vnr, vcy, 0), vng, vcy, 1), vnb, vcy, 2);
    uint8x8_t  vy_new = vqrshrn_n_u16(vy_sum, 8);

    int16x8_t nr_s = vreinterpretq_s16_u16(vnr);
    int16x8_t ng_s = vreinterpretq_s16_u16(vng);
    int16x8_t nb_s = vreinterpretq_s16_u16(vnb);
    int16x8_t vcb_sum = vmlaq_lane_s16(vmlaq_lane_s16(vshlq_n_s16(nb_s, 6), nr_s, vcc, 0), ng_s, vcc, 1);
    int16x8_t vcr_sum = vmlaq_lane_s16(vmlaq_lane_s16(vshlq_n_s16(nr_s, 6), ng_s, vcc, 2), nb_s, vcc, 3);
    int8x8_t  vcb_new = vqrshrn_n_s16(vcb_sum, 7);
    int8x8_t  vcr_new = vqrshrn_n_s16(vcr_sum, 7);

    /* 5. Bit-exact pass-through on untouched pixels & hardware pairwise chroma sum */
    uint16x8_t vor   = vorrq_u16(vec, veh);
    uint8x8_t  vmask = vmovn_u16(vtstq_u16(vor, vor));
    *vy_out   = vbsl_u8(vmask, vy_new, vy_orig);
    *vcb_pair = vpaddl_s8(vbsl_s8(vmask, vcb_new, vcb_orig8));
    *vcr_pair = vpaddl_s8(vbsl_s8(vmask, vcr_new, vcr_orig8));
}

__attribute__((optimize("O3", "no-tree-loop-distribute-patterns"), noinline))
static void apply_quartz_date_stamp(uint32_t y_va, uint32_t c_va,
                                    uint32_t w, uint32_t h,
                                    uint32_t ys, uint32_t cs,
                                    uint32_t fmt_48, int y_cached, int c_cached,
                                    int need_inv) {
    S5ClockTime clk;
    read_camera_clock(&clk);
    char text[20];
    uint32_t len = format_stamp_text(s_stamp_fmt, &clk, text, (uint32_t)sizeof(text));
    if (len == 0u || len > 18u)
        return;

    uint32_t total_adv256 = 0u;
    uint32_t n_segs = build_stamp_segs(text, len, &total_adv256);
    if (n_segs == 0u)
        return;

    /* Reference-calibrated 35mm quartz digit height: Small=2.5%, Medium=3.2% (exact match), Large=4.2% of H */
    static const uint32_t SIZE_PM[3] = { 25u, 32u, 42u };
    uint32_t sz_idx = (s_stamp_size >= 0 && s_stamp_size <= 2) ? (uint32_t)s_stamp_size : 1u;
    uint32_t dh = (h * SIZE_PM[sz_idx]) / 1000u;
    if (dh < 20u)  dh = 20u;
    if (dh > 320u) dh = 320u;

    /* Trim trailing inter-digit kerning on the rightmost character */
    if (total_adv256 > 40u) total_adv256 -= 40u;

    uint32_t text_w   = (total_adv256 * dh + 128u) >> 8;
    uint32_t pad_px   = ((STAMP_R_HALO * dh) >> 8) + 4u;
    /* Authentic 35mm film-gate margins expressed relative to frame height H:
     * On 3:2 (6000x4000 / 1024x682): margin_r = 32.2%*H = 21.5%*W, margin_b = 8.7%*H!
     * Automatically stays proportional on 16:9 / 4:3 and clamps gracefully on narrow/portrait frames. */
    uint32_t margin_r = (h * 322u) / 1000u;
    uint32_t margin_b = (h * 87u)  / 1000u;
    if (text_w + pad_px * 2u + 16u >= w) return;
    if (dh + margin_b + pad_px * 2u + 8u >= h) return;
    uint32_t max_mr = w - text_w - pad_px * 2u - 16u;
    if (margin_r > max_mr) {
        uint32_t fallback_mr = w / 12u;
        margin_r = (fallback_mr < max_mr) ? fallback_mr : max_mr;
    }

    uint32_t ox = w - margin_r - text_w;
    uint32_t oy = h - margin_b - dh;

    uint32_t bx0 = (ox > pad_px) ? (ox - pad_px) : 0u;
    uint32_t bx1 = ox + text_w + pad_px + 2u;
    uint32_t by0 = (oy > pad_px) ? (oy - pad_px) : 0u;
    uint32_t by1 = oy + dh + pad_px + 2u;
    /* Align horizontal bounds to 8px NEON vectors (zero scalar tail loops!) */
    bx0 &= ~7u;
    bx1 = (bx1 + 7u) & ~7u;
    if (bx1 > w) bx1 = w & ~7u;
    by0 &= ~1u;
    by1 = (by1 + 1u) & ~1u;
    if (by1 > h) by1 = h & ~1u;
    if (bx0 >= bx1 || by0 >= by1) return;

    /* Fixed-point X reciprocal (Q16): eliminates ALL inner-loop integer divisions! */
    uint32_t step_x_q16 = (256u << 16) / dh;

    /* 64B Cortex-A7 cache-line aligned horizontal span (DCCIMVAC preserves upstream chains) */
    uint32_t ca_off  = bx0 & ~63u;
    uint32_t ca_end  = (bx1 + 63u) & ~63u;
    uint32_t ca_span = ca_end - ca_off;

    if (fmt_48 != 0u) {
        /* NV16 4:2:2: 100% 8-pixel NEON PSF accumulation + 8-pixel NEON film Screen composite */
        for (uint32_t y = by0; y < by1; ++y) {
            int32_t gy        = (((int32_t)y - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
            int32_t shear_q16 = ((256 - gy) * 14) << 8;
            uint32_t y_row_va = y_va + y * ys;
            uint32_t c_row_va = c_va + y * cs;
            uint8_t *y_row    = (uint8_t *)(uintptr_t)y_row_va;
            int8_t  *c_row    = (int8_t  *)(uintptr_t)c_row_va;
            int row_dirty     = 0;

            for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += STAMP_TILE_W) {
                uint32_t tx1 = tx0 + STAMP_TILE_W;
                if (tx1 > bx1) tx1 = bx1;
                if (!stamp_accum_tile_row_neon(n_segs, gy, shear_q16, ox, dh, step_x_q16,
                                               tx0, tx1, s_stamp_ec[0], s_stamp_eh[0]))
                    continue;

                if (!row_dirty) {
                    if (need_inv) {
                        if (y_cached) lut17_dcache_row_clean_inv_nodsb(y_row_va + ca_off, ca_span);
                        if (c_cached) lut17_dcache_row_clean_inv_nodsb(c_row_va + ca_off, ca_span);
                        if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
                    }
                    row_dirty = 1;
                }

                uint32_t tw = tx1 - tx0;
                for (uint32_t lx = 0u; lx < tw; lx += 8u) {
                    uint16x8_t vec = vld1q_u16(s_stamp_ec[0] + lx);
                    uint16x8_t veh = vld1q_u16(s_stamp_eh[0] + lx);
                    uint16x8_t vor = vorrq_u16(vec, veh);
                    uint32x2_t v32 = vorr_u32(vreinterpret_u32_u16(vget_low_u16(vor)),
                                              vreinterpret_u32_u16(vget_high_u16(vor)));
                    if ((vget_lane_u32(v32, 0) | vget_lane_u32(v32, 1)) == 0u) continue;

                    uint32_t x = tx0 + lx;
                    int8x8_t vc8 = vld1_s8(c_row + x);
                    int8x8x2_t vuzp = vuzp_s8(vc8, vc8);
                    int8x8_t vcb8 = vzip_s8(vuzp.val[0], vuzp.val[0]).val[0];
                    int8x8_t vcr8 = vzip_s8(vuzp.val[1], vuzp.val[1]).val[0];

                    uint8x8_t vy_out;
                    int16x4_t vcb_p, vcr_p;
                    quartz_blend_8px_neon(vld1_u8(y_row + x), vcb8, vcr8, vec, veh,
                                          &vy_out, &vcb_p, &vcr_p);
                    vst1_u8(y_row + x, vy_out);

                    int16x4_t vcb_h = vshr_n_s16(vcb_p, 1);
                    int16x4_t vcr_h = vshr_n_s16(vcr_p, 1);
                    int8x8_t  vcb4  = vmovn_s16(vcombine_s16(vcb_h, vcb_h));
                    int8x8_t  vcr4  = vmovn_s16(vcombine_s16(vcr_h, vcr_h));
                    vst1_s8(c_row + x, vzip_s8(vcb4, vcr4).val[0]);
                }
            }
            if (row_dirty) {
                if (y_cached) lut17_dcache_row_clean_nodsb(y_row_va + ca_off, ca_span);
                if (c_cached) lut17_dcache_row_clean_nodsb(c_row_va + ca_off, ca_span);
            }
        }
    } else {
        /* NV12 4:2:0: 100% 8x2-pixel NEON PSF accumulation + 8x2-pixel NEON film composite */
        for (uint32_t y = by0; y < by1; y += 2u) {
            int32_t gy0        = (((int32_t)y - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
            int32_t gy1        = (((int32_t)(y + 1u) - (int32_t)oy) * 2 + 1) * 128 / (int32_t)dh;
            int32_t shear0_q16 = ((256 - gy0) * 14) << 8;
            int32_t shear1_q16 = ((256 - gy1) * 14) << 8;
            uint32_t y0_va     = y_va + y * ys;
            uint32_t y1_va     = y0_va + ys;
            uint32_t cr_va     = c_va + (y >> 1) * cs;
            uint8_t *y0_row    = (uint8_t *)(uintptr_t)y0_va;
            uint8_t *y1_row    = (uint8_t *)(uintptr_t)y1_va;
            int8_t  *c_row     = (int8_t  *)(uintptr_t)cr_va;
            int row_dirty      = 0;

            for (uint32_t tx0 = bx0; tx0 < bx1; tx0 += STAMP_TILE_W) {
                uint32_t tx1 = tx0 + STAMP_TILE_W;
                if (tx1 > bx1) tx1 = bx1;
                uint32_t tw = tx1 - tx0;
                int d0 = stamp_accum_tile_row_neon(n_segs, gy0, shear0_q16, ox, dh, step_x_q16,
                                                   tx0, tx1, s_stamp_ec[0], s_stamp_eh[0]);
                int d1 = stamp_accum_tile_row_neon(n_segs, gy1, shear1_q16, ox, dh, step_x_q16,
                                                   tx0, tx1, s_stamp_ec[1], s_stamp_eh[1]);
                if (!d0 && !d1) continue;
                if (!d0) stamp_zero_tile_neon(s_stamp_ec[0], s_stamp_eh[0], tw);
                if (!d1) stamp_zero_tile_neon(s_stamp_ec[1], s_stamp_eh[1], tw);

                if (!row_dirty) {
                    if (need_inv) {
                        if (y_cached) {
                            lut17_dcache_row_clean_inv_nodsb(y0_va + ca_off, ca_span);
                            lut17_dcache_row_clean_inv_nodsb(y1_va + ca_off, ca_span);
                        }
                        if (c_cached) lut17_dcache_row_clean_inv_nodsb(cr_va + ca_off, ca_span);
                        if (y_cached || c_cached) __asm__ volatile("dsb sy" ::: "memory");
                    }
                    row_dirty = 1;
                }

                for (uint32_t lx = 0u; lx < tw; lx += 8u) {
                    uint16x8_t vec0 = vld1q_u16(s_stamp_ec[0] + lx);
                    uint16x8_t veh0 = vld1q_u16(s_stamp_eh[0] + lx);
                    uint16x8_t vec1 = vld1q_u16(s_stamp_ec[1] + lx);
                    uint16x8_t veh1 = vld1q_u16(s_stamp_eh[1] + lx);
                    uint16x8_t vor  = vorrq_u16(vorrq_u16(vec0, veh0), vorrq_u16(vec1, veh1));
                    uint32x2_t v32  = vorr_u32(vreinterpret_u32_u16(vget_low_u16(vor)),
                                               vreinterpret_u32_u16(vget_high_u16(vor)));
                    if ((vget_lane_u32(v32, 0) | vget_lane_u32(v32, 1)) == 0u) continue;

                    uint32_t x = tx0 + lx;
                    int8x8_t vc8 = vld1_s8(c_row + x);
                    int8x8x2_t vuzp = vuzp_s8(vc8, vc8);
                    int8x8_t vcb8 = vzip_s8(vuzp.val[0], vuzp.val[0]).val[0];
                    int8x8_t vcr8 = vzip_s8(vuzp.val[1], vuzp.val[1]).val[0];

                    uint8x8_t vy0_out, vy1_out;
                    int16x4_t vcb0_p, vcr0_p, vcb1_p, vcr1_p;
                    quartz_blend_8px_neon(vld1_u8(y0_row + x), vcb8, vcr8, vec0, veh0,
                                          &vy0_out, &vcb0_p, &vcr0_p);
                    quartz_blend_8px_neon(vld1_u8(y1_row + x), vcb8, vcr8, vec1, veh1,
                                          &vy1_out, &vcb1_p, &vcr1_p);
                    vst1_u8(y0_row + x, vy0_out);
                    vst1_u8(y1_row + x, vy1_out);

                    int16x4_t vcb_q = vrshr_n_s16(vadd_s16(vcb0_p, vcb1_p), 2);
                    int16x4_t vcr_q = vrshr_n_s16(vadd_s16(vcr0_p, vcr1_p), 2);
                    int8x8_t  vcb4  = vmovn_s16(vcombine_s16(vcb_q, vcb_q));
                    int8x8_t  vcr4  = vmovn_s16(vcombine_s16(vcr_q, vcr_q));
                    vst1_s8(c_row + x, vzip_s8(vcb4, vcr4).val[0]);
                }
            }
            if (row_dirty) {
                if (y_cached) {
                    lut17_dcache_row_clean_nodsb(y0_va + ca_off, ca_span);
                    lut17_dcache_row_clean_nodsb(y1_va + ca_off, ca_span);
                }
                if (c_cached) lut17_dcache_row_clean_nodsb(cr_va + ca_off, ca_span);
            }
        }
    }
    if (y_cached || c_cached)
        __asm__ volatile("dsb sy" ::: "memory");
}

static void lut17_on_photo_pass(void *ctx, S5PhotoPass *pass) {
    (void)ctx;
    if (!pass)
        return;

    if (pass->site == 'A') s_calls_a++;
    else                   s_calls_b++;

    uint8_t cached_flags = (uint8_t)((pass->y_cached ? 1u : 0u) | (pass->c_cached ? 2u : 0u));

    int do_stamp = s_stamp_fmt > 0 && !pass->extended_geometry && pass->w != S5_CDU_96MP_WIDTH;
    int do_lut   = (s_enabled && s_lut_ready && s_lut_buf != 0 && s_strength > 0);
    if (!lut17_style_allows(pass->photo_style))
        do_lut = 0;

    if (pass->decimated && !do_lut) {
        s_last_skip = 7u;
        return;
    }

    if (!do_lut && !do_stamp) {
        if (pass->set_exif)
            pass->set_exif(pass, 0);
        s_last_skip = (!s_enabled || !s_lut_ready || s_strength <= 0) ? 1u : 2u;
        return;
    }

    /* Start s5_prof.h hardware profiling session (1ms RTOS tick @ 0x08AB6394 + PMCCNTR + MMU PAR) */
    static const char *const PROF_NAMES[PROF_PH_CNT] = { "inv", "pix", "cln", "wait", "stmp" };
    s5_prof_begin(&s_cur_prof, PROF_NAMES, (uint8_t)PROF_PH_CNT, pass->w, pass->h,
                  pass->y_va, s_lut_buf ? (uint32_t)(uintptr_t)s_lut_buf->ycbcr : 0u);
    s_cur_prof.unit_phase_idx = PROF_PH_PIX;
    s_cur_prof.flags          = cached_flags;

    /* Apply Interleaved NEON 17^3/33^3 LUT (unified single-barrier 3-core SMP for NV16 & NV12!) */
    if (do_lut) {
        int dith_mode = LUT_DITHER_OFF;
        if (s_dither) {
            dith_mode = s5_photo_style_is_vlog(pass->photo_style)
                        ? LUT_DITHER_STRONG : LUT_DITHER_STD;
        }
        apply_lut17_pass_slices(pass, dith_mode, &s_cur_prof);
    }

    /* Apply Retro 35mm Film Camera Quartz Red Date Stamp AFTER LUT (never on decimated est view) */
    if (do_stamp && !pass->decimated) {
        uint32_t ts0 = s5_prof_cyc();
        apply_quartz_date_stamp(pass->y_va, pass->c_va, pass->w, pass->h,
                                pass->y_stride, pass->c_stride,
                                pass->is_nv16 ? 1u : 0u, pass->y_cached, pass->c_cached,
                                (!do_lut || pass->skip_step > 1u));
        s5_prof_add_cyc(&s_cur_prof, PROF_PH_STMP, s5_prof_cyc() - ts0);
    }

    s5_prof_end(&s_cur_prof);

    /* Preserve the largest still frame (e.g. 6000x4000) so smaller previews (1920x1280) never clobber it */
    if (!pass->decimated &&
        (s_prof.dim_w == 0u || (pass->w * pass->h) >= (s_prof.dim_w * s_prof.dim_h)))
        s5_prof_copy(&s_prof, &s_cur_prof);

    if (!pass->decimated)
        s_jpg_hits++;
    s_last_skip = 0u;
    s_last_w    = pass->w;
    s_last_h    = pass->h;

    if (pass->set_exif) {
        char exif_note[S5_PHOTO_EXIF_NOTE_MAX];
        lut17_format_exif_note(do_lut, do_stamp, exif_note, sizeof(exif_note));
        pass->set_exif(pass, exif_note);
    }

    pass->modified        = 1u;
    pass->touched_partial = do_lut ? 0u : 1u;

    S5_API_LOG_BLOCK(s_api, {
        char line[160];
        uint32_t lp = 0u;
        uint32_t dag_ref = 0u;
        uint32_t dag_hits = (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, photo_get_dag_stats) + sizeof(s_api->photo_get_dag_stats)) &&
                             s_api->photo_get_dag_stats)
                            ? s_api->photo_get_dag_stats(&dag_ref) : 0u;
        line[0] = '\0';
        str_append(line, &lp, sizeof(line), "[lut17] baked=");
        str_append_u32(line, &lp, sizeof(line), s_jpg_hits);
        str_append(line, &lp, sizeof(line), " DAG=");
        str_append_u32(line, &lp, sizeof(line), dag_ref);
        str_append(line, &lp, sizeof(line), "/");
        str_append_u32(line, &lp, sizeof(line), dag_hits);
        str_append(line, &lp, sizeof(line), " ");
        str_append_u32(line, &lp, sizeof(line), pass->w);
        str_append(line, &lp, sizeof(line), "x");
        str_append_u32(line, &lp, sizeof(line), pass->h);
        str_append(line, &lp, sizeof(line), " g=");
        str_append_u32(line, &lp, sizeof(line), (uint32_t)s_lut_grid);
        str_append(line, &lp, sizeof(line), " pri=");
        str_append_u32(line, &lp, sizeof(line), s_smp.w_pri);
        str_append(line, &lp, sizeof(line), " mono=");
        str_append_u32(line, &lp, sizeof(line), (uint32_t)s_lut_is_mono);
        str_append(line, &lp, sizeof(line), " rows=");
        str_append_u32(line, &lp, sizeof(line), s_cur_prof.core_work[0]);
        str_append(line, &lp, sizeof(line), "/");
        str_append_u32(line, &lp, sizeof(line), s_cur_prof.core_work[1]);
        str_append(line, &lp, sizeof(line), "/");
        str_append_u32(line, &lp, sizeof(line), s_cur_prof.core_work[2]);
        str_append(line, &lp, sizeof(line), " dt=");
        str_append_u32(line, &lp, sizeof(line), s_cur_prof.dt_ms);
        str_append(line, &lp, sizeof(line), "ms\n");
        s_api->log_str(line);
    });
}

/* Hot-unload & warm-reboot cleanup: signal unload -> detach Photo effect (drains CDU & drops DAG refcount) ->
 * drain any active UI reconfig/rebake -> shutdown SMP workers -> restore LV Slot 1 -> free heap if quiescent */
static void lut17_on_deinit(s5_deinit_reason_t reason) {
    s_unloading         = 1u;
    s_rescan_due        = 0u;
    s_enabled           = 0;
    s_lv_sync           = 0;
    s_picker_open       = 0u;
    s_hud_h             = S5_UI_INVALID_HANDLE;
    s_smp.shutting_down = 1u;
    s_smp.running       = 0u;
    s5_dsb_sy();

    /* Fast power-off path (dram_sleep @ 0x0644F9BE): pure RAM slot restore only —
     * NEVER sleep (yield_ms), join SMP workers, invoke AVIO IPC (0x066AE6BD), or call heap_free! */
    if (reason == S5_DEINIT_POWER_OFF) {
        s_hb_timer    = S5_SCHED_INVALID_HANDLE;
        s_act_h       = S5_KEY_INVALID_HANDLE;
        s_key_h       = S5_KEY_INVALID_HANDLE;
        s_key_modal_h = S5_KEY_INVALID_HANDLE;
        s_photo_h     = S5_PHOTO_INVALID_HANDLE;
        s_lut_ready   = 0u;
        s_lut_is_mono = 0u;
        s5_lv_lut_restore_slot1(&s_lv);
        s_lv.applied  = 0u;
        s5_dmb_sy();
        return;
    }

    if (s_hb_timer != S5_SCHED_INVALID_HANDLE && s_api && s_api->sched_del_timer) {
        (void)s_api->sched_del_timer(s_hb_timer);
        s_hb_timer = S5_SCHED_INVALID_HANDLE;
    }

    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_unregister_action) + sizeof(s_api->key_unregister_action)) &&
        s_api->key_unregister_action) {
        (void)s_api->key_unregister_action(s_act_h);
        s_act_h = S5_KEY_INVALID_HANDLE;
    }

    if (s_key_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_unregister) + sizeof(s_api->key_unregister)) &&
        s_api->key_unregister) {
        (void)s_api->key_unregister(s_key_h);
        s_key_h = S5_KEY_INVALID_HANDLE;
    }

    if (s_key_modal_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_unregister) + sizeof(s_api->key_unregister)) &&
        s_api->key_unregister) {
        (void)s_api->key_unregister(s_key_modal_h);
        s_key_modal_h = S5_KEY_INVALID_HANDLE;
    }

    /* 1. Detach from Core Photo Pipeline Service (drains any in-flight CDU pass under Core lock) */
    if (s_photo_h != S5_PHOTO_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, photo_unregister) + sizeof(s_api->photo_unregister)) &&
        s_api->photo_unregister) {
        (void)s_api->photo_unregister(s_photo_h);
        s_photo_h = S5_PHOTO_INVALID_HANDLE;
    }

    /* 2. Drain any concurrent UI reconfig / .VLT/.CUBE rebake before tearing down pool or heap */
    for (uint32_t wait_ms = 0u; s_reconfig_active != 0u && wait_ms < 2000u; wait_ms += 2u) {
        if (s_api && s_api->yield_ms)
            s_api->yield_ms(2u);
        else
            s5_cpu_yield();
        s5_dmb_sy();
    }

    /* 3. Shut down SMP worker tasks cleanly before our code/stack memory is zeroed */
    int smp_rc = s5_smp_pool_shutdown(&s_smp, s_api);

    /* 4. Restore stock Live View ISP 0xBEEF pointer if previously redirected to s_beef_act */
    sync_liveview_isp();

    /* 5. Release managed DRAM heap buffers ONLY when both UI reconfig & SMP workers are 100% quiescent */
    s_lut_ready   = 0u;
    s_lut_is_mono = 0u;
    s5_dmb_sy();
    if (s_reconfig_active == 0u && smp_rc == 0 && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, heap_free) + sizeof(s_api->heap_free)) &&
        s_api->heap_free) {
        if (s_lut_buf) {
            s_api->heap_free(s_lut_buf);
            s_lut_buf = 0;
        }
        if (s_catalog) {
            s_api->heap_free(s_catalog);
            s_catalog = 0;
            s_catalog_cnt = 0u;
        }
    }
}

/* Live View / Playback 3D-LUT hooks inside 0x066AE6EC (via common/s5_lv_lut.h) */
static int lut17_lv_hlg_gate(uint32_t style) {
    return s5_lv_lut_on_hlg_gate(&s_lv, style, lv_lut_should_enable(style), s_next_hlg);
}

static int lut17_lv_style_gate(uint32_t style) {
    return s5_lv_lut_on_style_gate(&s_lv, style, lv_lut_should_enable(style), s_next_style);
}

static void lut17_lv_lut_apply_hook(uint32_t slot, uint32_t lcd_en, uint32_t hdmi_en) {
    uint32_t style = s5_lv_read_photo_style(&s_lv);
    int suppress_pb = (s_enabled && s_lut_ready && s_strength > 0);
    uint8_t was_new = (s_lv.pending_dirty || s_lv.boot_sync) ? 1u : 0u;
    s5_lv_lut_on_apply(&s_lv, slot, lcd_en, hdmi_en,
                       lv_lut_should_enable(style), suppress_pb, s_next_lv_apply);
    if (was_new != 0u || s_lv_diag_cnt < 6u)
        lut17_lv_diag("apply");
}

/* ============================================================================
 * Declarative DevKit UI Callbacks (Pure-Black Left Rail Control Panel)
 * ============================================================================ */

static const char *const STYLE_LABELS[3] = {
    "仅V-Log/自定",
    "全部照片格调",
    "匹配当前格调",
};

static const char *const STAMP_SIZE_LABELS[3] = {
    "小",
    "中",
    "大",
};

static const char *const PICKER_KEY_LABELS[5] = {
    "对焦点键",
    "Fn1(删除键)",
    "Fn2(前键)",
    "DISP键",
    "关闭",
};

static const char *const BADGE_POS_LABELS[4] = {
    "左上",
    "右上",
    "左下",
    "右下",
};

static int32_t get_i32(void *ctx) { return *(int32_t *)ctx; }

static void lut17_invalidate_hud(void) {
    if (s_hud_h != S5_UI_INVALID_HANDLE && s_api && s_api->ui_invalidate)
        s_api->ui_invalidate();
}

static void lut17_restore_active_lut_kv(void);

static void set_enabled(void *ctx, int32_t v) {
    (void)ctx;
    int32_t nv = v ? 1 : 0;
    int32_t prev = s_enabled;
    int ui_open = (s_api && s_api->ui_is_open && s_api->ui_is_open()) ? 1 : 0;
    s_enabled = nv;
    if (nv && s_catalog_deferred) {
        if (!ui_open) {
            /* Boot-time KV replay: keep deferred for on_config_ready() -> s5_sched PRIO_HIGH! */
            return;
        }
        if (lut17_reconfig_enter()) {
            s_catalog_deferred = 0u;
            scan_sd_luts();
            lut17_restore_active_lut_kv();
            apply_current_mode();
            lut17_reconfig_leave();
        }
    } else if (nv == prev && !ui_open) {
        return;
    }
    lut17_sync_photo_state();
    sync_liveview_isp();
    lut17_invalidate_hud();
}

static uint32_t lut17_active_picker_row(void);
static void     lut17_sync_picker_scroll(uint32_t active_row);

static void lut17_schedule_rescan_on_open(void) {
    uint32_t hw = *(const volatile uint32_t *)(uintptr_t)0x08AB6394u;
    if (hw == 0u || s_last_rescan_ms == 0u || (hw - s_last_rescan_ms) > 1000u)
        s_rescan_due = 1u;
}

static void rescan_sd_luts_live_locked(int show_toast, int force_reload) {
    uint32_t now_ms = *(const volatile uint32_t *)(uintptr_t)0x08AB6394u;
    s_last_rescan_ms = now_ms;
    s_last_watch_ms  = now_ms;
    char prev_fn[S5_DIR_NAME_MAX];
    char prev_title[sizeof(s_active_title)];
    prev_fn[0] = '\0';
    str_copy(prev_title, s_active_title, sizeof(prev_title));
    uint8_t prev_drv = 0u;
    int prev_mode = s_mode;
    if (prev_mode > 0 && s_catalog && (uint32_t)prev_mode <= s_catalog_cnt) {
        str_copy(prev_fn, s_catalog[prev_mode - 1].fname, sizeof(prev_fn));
        prev_drv = s_catalog[prev_mode - 1].drv;
    }

    if (s_catalog_deferred) {
        s_catalog_deferred = 0u;
        scan_sd_luts();
        lut17_restore_active_lut_kv();
        if (s_enabled)
            apply_current_mode();
        if (!s_unloading && s_api && s_api->ui_invalidate &&
            ((s_api->ui_is_open && s_api->ui_is_open()) || s_picker_open))
            s_api->ui_invalidate();
        return;
    }

    scan_sd_luts();

    int new_mode = prev_mode;
    int title_changed = 0;
    if (prev_fn[0] != '\0' && s_catalog) {
        new_mode = 0;
        for (uint32_t i = 0u; i < s_catalog_cnt; ++i) {
            if (s_catalog[i].drv == prev_drv && str_eq_ci(s_catalog[i].fname, prev_fn)) {
                new_mode = (int)(i + 1u);
                if (!str_eq_ci(prev_title, s_catalog[i].title))
                    title_changed = 1;
                str_copy(s_active_title, s_catalog[i].title, sizeof(s_active_title));
                break;
            }
        }
    } else if (new_mode > (int)s_catalog_cnt) {
        new_mode = (int)s_catalog_cnt;
    }

    if (new_mode != s_mode || title_changed || ((show_toast || force_reload) && new_mode > 0)) {
        s_mode = new_mode;
        apply_current_mode();
    }
    if (!s_unloading) {
        if (s_picker_open)
            lut17_sync_picker_scroll(lut17_active_picker_row());
        if (s_api && s_api->ui_invalidate)
            s_api->ui_invalidate();
        if (s_picker_open && s_api && s_api->fw_commit_ui)
            s_api->fw_commit_ui();
        if (show_toast && s_api && s_api->ui_toast)
            s_api->ui_toast((s_catalog_cnt > 0u) ? "已刷新LUT列表" : "A:\\LUT 无可用LUT", 1400u);
    }
}

static void rescan_sd_luts_live(int show_toast, int force_reload) {
    if (!lut17_reconfig_enter())
        return;
    rescan_sd_luts_live_locked(show_toast, force_reload);
    lut17_reconfig_leave();
}

/* Lightweight change probe while the Quick LUT Picker is open (~3.6 KB LABIDX.BIN CRC32;
 * avoids clearing s_catalog_cnt or redrawing OSD unless LUMIX Lab actually mutated a slot). */
static int lut17_labidx_changed_locked(void) {
    if (!s_api || !s_api->file_read_all)
        return 0;
    uint32_t got = 0u;
    uint32_t crc = 0u;
    if (s_api->file_read_all("A:\\LUT\\LABIDX.BIN", s_io_buf, IO_CHUNK_SIZE, &got) == 0 && got >= 12u) {
        crc = calc_crc32(s_io_buf, got);
    } else {
        got = 0u;
    }
    return (got != s_labidx_len || crc != s_labidx_crc) ? 1 : 0;
}

/* ---- 开机自检 / 门控诊断（环形日志只有 4KB：只在状态变化时打，且有上限） ---- */
static uint32_t s_diag_mask       = 0xFFFFFFFFu;
static uint32_t s_diag_cnt        = 0u;
static uint32_t s_boot_retry_left = 0u;
static uint32_t s_boot_retry_ms   = 0u;

#define LUT17_BOOT_RETRY_MAX 12u
#define LUT17_BOOT_RETRY_GAP 400u

static void lut17_diag_kv(char *b, uint32_t *p, uint32_t cap, const char *k, uint32_t v) {
    str_append(b, p, cap, k);
    str_append_u32(b, p, cap, v);
}

/* 上游新版删掉了十六进制追加助手，本地诊断日志仍要用，补一个等价实现 */
static void str_append_hex32(char *dst, uint32_t *pos, uint32_t cap, uint32_t v) {
    static const char hx[] = "0123456789ABCDEF";
    for (int i = 7; i >= 0; --i) {
        char c[2];
        c[0] = hx[(v >> ((uint32_t)i * 4u)) & 0xFu];
        c[1] = '\0';
        str_append(dst, pos, cap, c);
    }
}

static void lut17_boot_log(const char *tag) {
    if (!s_api || !s_api->log_str || !s5_api_log_enabled(s_api)) return;
    char b[120];
    uint32_t p = 0u;
    str_append(b, &p, sizeof(b), "[lut17] ");
    str_append(b, &p, sizeof(b), tag);
    lut17_diag_kv(b, &p, sizeof(b), " en=", (uint32_t)(s_enabled ? 1 : 0));
    lut17_diag_kv(b, &p, sizeof(b), " def=", (uint32_t)s_catalog_deferred);
    lut17_diag_kv(b, &p, sizeof(b), " cat=", (uint32_t)s_catalog_cnt);
    lut17_diag_kv(b, &p, sizeof(b), " mode=", (uint32_t)(s_mode < 0 ? 0 : s_mode));
    lut17_diag_kv(b, &p, sizeof(b), " rdy=", (uint32_t)s_lut_ready);
    lut17_diag_kv(b, &p, sizeof(b), " pk=", (uint32_t)(s_picker_key < 0 ? 0 : s_picker_key));
    str_append(b, &p, sizeof(b), "\n");
    s_api->log_str(b);
}

/* 诊断：picker 状态变化与按键事件。调试日志关闭时不写；两类计数各有上限，避免刷爆环形日志。
 * 目的：下次上机若仍"选几次就跳出"，日志能直接指出是哪一个出口收起的。 */
static void lut17_diag_emit(const char *tag, uint32_t a, uint32_t b) {
    if (!s_api || !s_api->log_str || !s5_api_log_enabled(s_api)) return;
    char buf[120];
    uint32_t p = 0u;
    str_append(buf, &p, sizeof(buf), "[lut17] ");
    str_append(buf, &p, sizeof(buf), tag);
    str_append(buf, &p, sizeof(buf), " a=0x");
    str_append_hex32(buf, &p, sizeof(buf), a);
    str_append(buf, &p, sizeof(buf), " b=0x");
    str_append_hex32(buf, &p, sizeof(buf), b);
    str_append(buf, &p, sizeof(buf), "\n");
    s_api->log_str(buf);
}

static void lut17_diag_note(const char *tag, uint32_t a, uint32_t b) {
    if (s_diag_note_cnt >= 24u) return;
    s_diag_note_cnt++;
    lut17_diag_emit(tag, a, b);
}

static void lut17_diag_key(const char *tag, uint32_t a, uint32_t b) {
    if (s_diag_key_cnt >= 40u) return;
    s_diag_key_cnt++;
    lut17_diag_emit(tag, a, b);
}

/* Safe s5_sched periodic timer (50 ms): executes deferred SD LUT rescan outside OSD render priority */
static void lut17_timer_cb(void *ctx, uint32_t now_ms) {
    (void)ctx;
    /* picker 因重配置锁（切换 LUT / 扫盘）没画出来：补一次重绘，
     * 否则界面会"消失"在屏幕上，看起来就像自己跳出了选择界面。 */
    if (s_hud_redraw_pending && !s_unloading) {
        s_hud_redraw_pending = 0u;
        lut17_invalidate_hud();
    }
    /* 开机兜底：目录重建 / 当前 LUT 恢复如果开机时没跑成（SD 尚未就绪、延迟任务没被泵、
     * 重配置锁被占），这里按 400ms 间隔有上限地重试，跑成即停，不拖慢日常开机。 */
    if (s_boot_retry_left && !s_unloading) {
        uint32_t hw = now_ms ? now_ms : *(const volatile uint32_t *)(uintptr_t)0x08AB6394u;
        if (hw == 0u || (uint32_t)(hw - s_boot_retry_ms) >= LUT17_BOOT_RETRY_GAP) {
            s_boot_retry_ms = hw;
            if (!s_enabled) {
                s_boot_retry_left = 0u;
            } else if (s_lut_ready) {
                /* 只有真正把当前 LUT 建起来才算完成。别用"目录里已经有文件 + 没开 LUT"提前收工：
                 * 开机头一次扫盘经常只看到目录缓存里的一部分（实测 cat=3），那时 s_mode 还是 0，
                 * 以前就是这样误判成"没事可做"，把后面的重试全停了。 */
                s_boot_retry_left = 0u;
                lut17_boot_log("boot-ok");
                lut17_lv_recheck_arm();
            } else {
                s_boot_retry_left--;
                if (lut17_reconfig_enter()) {
                    s_catalog_deferred = 0u;
                    scan_sd_luts();
                    lut17_restore_active_lut_kv();
                    apply_current_mode();
                    lut17_sync_photo_state();
                    sync_liveview_isp();
                    lut17_reconfig_leave();
                    lut17_boot_log("retry");
                } else {
                    lut17_boot_log("retry-lock");
                }
            }
        }
    }
    if (s_lv_recheck_left && !s_unloading) {
        uint32_t hw = now_ms ? now_ms : *(const volatile uint32_t *)(uintptr_t)0x08AB6394u;
        if (hw != 0u && (uint32_t)(hw - s_lv_recheck_ms) >= s_lv_recheck_gap) {
            s_lv_recheck_ms = hw;
            s_lv_recheck_left--;
            if (s_lv_recheck_gap < 4000u) s_lv_recheck_gap *= 2u;
            lut17_lv_recheck();
        }
    }
    if (s_kv_flush_pending && !s_unloading) {
        /* Picker still open: wait for the scroll to settle; collapsed: flush on the next tick */
        if (!s_picker_open || ++s_kv_flush_wait >= KV_FLUSH_DEBOUNCE_TICKS) {
            if (s_api && s_api->kv_flush)
                (void)s_api->kv_flush();
            s_kv_flush_pending = 0u;
            s_kv_flush_wait    = 0u;
        }
    }
    if (s_rescan_due && !s_unloading) {
        if (lut17_reconfig_try_enter()) {
            s_rescan_due = 0u;
            rescan_sd_luts_live_locked(0, 0);
            lut17_reconfig_leave();
        }
    } else if (s_picker_open && !s_unloading) {
        uint32_t hw = now_ms ? now_ms : *(const volatile uint32_t *)(uintptr_t)0x08AB6394u;
        if (hw != 0u && (hw - s_last_watch_ms) >= 800u) {
            if (lut17_reconfig_try_enter()) {
                s_last_watch_ms = hw;
                if (lut17_labidx_changed_locked())
                    rescan_sd_luts_live_locked(0, 1);
                lut17_reconfig_leave();
            }
        }
    }
}

static void on_rescan_luts(void *ctx) {
    (void)ctx;
    rescan_sd_luts_live(1, 1);
}

static void lut17_save_active_lut_kv(void) {
    if (!s_api || s_kv == S5_KV_INVALID_HANDLE || !s_api->kv_set_str)
        return;
    char val[S5_DIR_NAME_MAX + 4u];
    val[0] = '\0';
    if (s_mode > 0 && s_catalog && (uint32_t)s_mode <= s_catalog_cnt) {
        uint32_t pos = 0u;
        str_append(val, &pos, sizeof(val), (s_catalog[s_mode - 1].drv == 0u) ? "A:" : "B:");
        str_append(val, &pos, sizeof(val), s_catalog[s_mode - 1].fname);
    }
    (void)s_api->kv_set_str(s_kv, "active_lut", val);
    if (s_api->ui_mark_cfg_dirty)
        s_api->ui_mark_cfg_dirty();
    /* Menu path is flushed by s5_ui_close(); picker path needs its own flush to SD */
    s_kv_flush_pending = 1u;
    s_kv_flush_wait    = 0u;
}

/* Picker strength tweak: the framework only writes a PERSIST item's key (_ui.<item_id>) inside
 * s5_ui_cfg_save() on menu close, so a picker-side change would be lost on power cycle.
 * Mirror the item value into its own KV key and request the debounced flush. */
static void lut17_persist_strength_kv(void) {
    if (s_api && s_kv != S5_KV_INVALID_HANDLE && s_api->kv_set_i32)
        (void)s_api->kv_set_i32(s_kv, "_ui.3", s_strength);   /* item_id 3 = LUT 强度 */
    if (s_api && s_api->ui_mark_cfg_dirty)
        s_api->ui_mark_cfg_dirty();
    s_kv_flush_pending = 1u;
    s_kv_flush_wait    = 0u;
}

static void lut17_restore_active_lut_kv(void) {
    s_mode = (s_catalog_cnt > 0u) ? 1 : MODE_OFF;
    if (!s_api || s_kv == S5_KV_INVALID_HANDLE)
        return;
    char saved[S5_DIR_NAME_MAX + 4u];
    saved[0] = '\0';
    if (s_api->kv_get_str &&
        s_api->kv_get_str(s_kv, "active_lut", saved, sizeof(saved), 0) == S5_KV_OK) {
        if (saved[0] == '\0') {
            s_mode = MODE_OFF;
            return;
        }
        uint8_t want_drv = 0xFFu;
        const char *want_fn = saved;
        if ((saved[0] == 'A' || saved[0] == 'a' || saved[0] == 'B' || saved[0] == 'b') &&
            saved[1] == ':') {
            want_drv = (saved[0] == 'B' || saved[0] == 'b') ? 1u : 0u;
            want_fn  = saved + 2;
        }
        if (s_catalog) {
            for (uint32_t i = 0u; i < s_catalog_cnt; ++i) {
                if ((want_drv == 0xFFu || s_catalog[i].drv == want_drv) &&
                    str_eq_ci(s_catalog[i].fname, want_fn)) {
                    s_mode = (int32_t)(i + 1u);
                    return;
                }
            }
            /* Fallback: match filename on either slot if card swapped */
            for (uint32_t i = 0u; i < s_catalog_cnt; ++i) {
                if (str_eq_ci(s_catalog[i].fname, want_fn)) {
                    s_mode = (int32_t)(i + 1u);
                    return;
                }
            }
        }
        s_mode = (s_catalog_cnt > 0u) ? 1 : MODE_OFF;
        return;
    }
    /* Legacy upgrade path: migrate old integer _ui.2 slot index once */
    int32_t old_idx = 0;
    if (s_api->kv_get_i32 && s_api->kv_get_i32(s_kv, "_ui.2", &old_idx) == S5_KV_OK) {
        if (old_idx <= 0) s_mode = MODE_OFF;
        else if ((uint32_t)old_idx <= s_catalog_cnt) s_mode = old_idx;
        else s_mode = (int32_t)s_catalog_cnt;
    }
}

static void set_mode(void *ctx, int32_t v) {
    (void)ctx;
    if (!lut17_reconfig_enter())
        return;
    if (s_catalog_deferred) {
        s_catalog_deferred = 0u;
        scan_sd_luts();
    }
    if (s_catalog_cnt == 0u) {
        v = 0;
    } else if (v < 0) {
        v = 0;
    } else if (v > (int32_t)s_catalog_cnt) {
        v = (int32_t)s_catalog_cnt;
    }
    if (v == s_mode && (v == 0 || (s_lut_ready && s_sd_err == 0u))) {
        lut17_reconfig_leave();
        return;
    }
    s_mode = v;
    s_prof.dim_w = 0u; /* refresh profiler snapshot cleanly when switching 17^3 <-> 33^3 */
    apply_current_mode();
    lut17_save_active_lut_kv();
    if (!s_unloading)
        lut17_invalidate_hud();
    if (!s_unloading && s_sd_err != 0u && s_api && s_api->ui_toast) {
        if (s_sd_err == 1u)      s_api->ui_toast("LUT 读取失败", 1600u);
        else if (s_sd_err == 2u) s_api->ui_toast("LUT 文件头或格式异常", 1600u);
        else                     s_api->ui_toast("LUT 校验失败", 1600u);
    } else if (!s_unloading && s_sd_err == 0u && s_last_rebaked && s_api && s_api->ui_toast &&
               s_api->ui_is_open && s_api->ui_is_open()) {
        s_api->ui_toast("已烘焙并缓存 LUT", 1200u);
    }
    lut17_reconfig_leave();
}

static void format_mode(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    /* Trigger a single deferred uiTSK SD rescan on tab re-entry (>1.5s gap);
     * NEVER perform blocking SD I/O inside high-priority OSD render or continuously poll. */
    if (s_api && !s_unloading && (!s_api->ui_is_open || s_api->ui_is_open())) {
        if (s_catalog_deferred) {
            s_rescan_due = 1u;
        }
        uint32_t hw = *(const volatile uint32_t *)(uintptr_t)0x08AB6394u;
        if (hw != 0u) {
            if (!s_tab_seen || (hw - s_last_tab_ms) > 1500u) {
                s_tab_seen = 1u;
                s_rescan_due = 1u;
            }
            s_last_tab_ms = hw;
        }
    }
    uint32_t pos = 0u;
    if (s_catalog_cnt == 0u) {
        str_copy(buf, "无可用LUT", max_len);
        return;
    }
    if (s_mode <= 0) {
        str_copy(buf, "关闭 (直通)", max_len);
        return;
    }
    uint32_t idx = (uint32_t)s_mode;
    if (idx > s_catalog_cnt) idx = s_catalog_cnt;
    str_append_u32(buf, &pos, max_len, idx);
    str_append(buf, &pos, max_len, "/");
    str_append_u32(buf, &pos, max_len, s_catalog_cnt);
    str_append(buf, &pos, max_len, " ");
    if (s_sd_err != 0u) {
        str_append(buf, &pos, max_len, "校验失败:");
        str_append_u32(buf, &pos, max_len, (uint32_t)s_sd_err);
    } else {
        str_append(buf, &pos, max_len, (s_loaded_drv == 0u) ? "A:" : "B:");
        if (s_lut_grid == 33u)
            str_append(buf, &pos, max_len, "[33]");
        str_append(buf, &pos, max_len, s_active_title);
    }
}

static void set_strength(void *ctx, int32_t v) {
    (void)ctx;
    if (!lut17_reconfig_enter())
        return;
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    if (v == s_strength && (s_lut_ready || !s_enabled)) {
        lut17_reconfig_leave();
        return;
    }
    s_strength = v;
    if (!s_enabled && s_catalog_deferred) {
        lut17_reconfig_leave();
        return;
    }
    if (s_lut_ready && s_lut_buf) {
        lut17_drain_cdu_for_reconfig();
        rebuild_active_lut();
        s5_dmb_sy();
        lut17_sync_photo_state();
        sync_liveview_isp();
    } else {
        apply_current_mode();
    }
    if (!s_unloading)
        lut17_invalidate_hud();
    lut17_reconfig_leave();
}

static void set_dither(void *ctx, int32_t v) {
    (void)ctx;
    s_dither = v ? 1 : 0;
    lut17_sync_photo_state();
}

static void set_all_styles(void *ctx, int32_t v) {
    (void)ctx;
    s_all_styles = (v < LUT_APPLY_VLOG_CUSTOM || v > LUT_APPLY_MATCH) ? LUT_APPLY_ALL : v;
    s_picker_scroll = 0u;
    lut17_sync_photo_state();
    sync_liveview_isp();
    lut17_invalidate_hud();
}

static void set_lv_sync(void *ctx, int32_t v) {
    (void)ctx;
    s_lv_sync = v ? 1 : 0;
    sync_liveview_isp();
}

static void set_stamp_fmt(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 6) v = 6;
    s_stamp_fmt = v;
    lut17_sync_photo_state();
}

static void format_stamp_fmt(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (s_stamp_fmt <= 0) {
        str_copy(buf, "关闭", max_len);
        return;
    }
    S5ClockTime clk;
    read_camera_clock(&clk);
    format_stamp_text(s_stamp_fmt, &clk, buf, max_len);
}

static void set_stamp_size(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > 2) v = 2;
    s_stamp_size = v;
    lut17_sync_photo_state();
}

static void set_smp_en(void *ctx, int32_t v) {
    (void)ctx;
    s_smp_en = v ? 1 : 0;
    s_prof.dim_w = 0u; /* reset cached profiler snapshot for clean A/B comparison */
}

static void set_picker_key(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > PICKER_KEY_OFF) v = PICKER_KEY_OFF;
    s_picker_key = v;
    if (s_picker_key == PICKER_KEY_OFF) {
        if (s_picker_open) lut17_diag_note("close", 11u, 0u);
        s_picker_open = 0u;
    }

    uint32_t kid = 0u;
    if (s_picker_key == PICKER_KEY_AF_MODE)      kid = S5_KEY_ID_AF_MODE;
    else if (s_picker_key == PICKER_KEY_FN1_DEL) kid = S5_KEY_ID_DELETE;
    else if (s_picker_key == PICKER_KEY_FN2)     kid = S5_KEY_ID_FN2;
    else if (s_picker_key == PICKER_KEY_DISP)    kid = S5_KEY_ID_DISP;

    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_set_binding) + sizeof(s_api->key_action_set_binding)) &&
        s_api->key_action_set_binding) {
        (void)s_api->key_action_set_binding(s_act_h, kid, 0u);
    }

    int active = (kid != 0u) ? 1 : 0;
    if (s_hud_h != S5_UI_INVALID_HANDLE && s_api && s_api->ui_set_hud_visible)
        (void)s_api->ui_set_hud_visible(s_hud_h, active);
    if (s_key_h != S5_KEY_INVALID_HANDLE && s_api && s_api->key_set_active)
        (void)s_api->key_set_active(s_key_h, active);
}

static void set_badge_pos(void *ctx, int32_t v) {
    (void)ctx;
    if (v < 0) v = 0;
    if (v > BADGE_POS_BR) v = BADGE_POS_BR;
    s_badge_pos = v;
    if (!s_unloading)
        lut17_invalidate_hud();
}

static void format_picker_key(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_get_binding) + sizeof(s_api->key_action_get_binding)) &&
        s_api->key_action_get_binding) {
        S5KeyBindingInfo bi;
        if (s_api->key_action_get_binding(s_act_h, &bi) == 0) {
            if (bi.key_id == 0u) {
                str_copy(buf, "关闭", max_len);
                return;
            }
            if (bi.hold_key_id == 0u) {
                if (bi.key_id == S5_KEY_ID_AF_MODE) { str_copy(buf, PICKER_KEY_LABELS[0], max_len); return; }
                if (bi.key_id == S5_KEY_ID_DELETE)  { str_copy(buf, PICKER_KEY_LABELS[1], max_len); return; }
                if (bi.key_id == S5_KEY_ID_FN2)     { str_copy(buf, PICKER_KEY_LABELS[2], max_len); return; }
                if (bi.key_id == S5_KEY_ID_DISP)    { str_copy(buf, PICKER_KEY_LABELS[3], max_len); return; }
            }
            if (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_get_desc) + sizeof(s_api->key_get_desc)) &&
                s_api->key_get_desc) {
                uint32_t pos = 0u;
                buf[0] = '\0';
                if (bi.hold_key_id != 0u) {
                    const S5KeyDesc *hd = s_api->key_get_desc(bi.hold_key_id);
                    str_append(buf, &pos, max_len, (hd && hd->label) ? hd->label : "组合");
                    str_append(buf, &pos, max_len, "+");
                }
                const S5KeyDesc *kd = s_api->key_get_desc(bi.key_id);
                str_append(buf, &pos, max_len, (kd && kd->label) ? kd->label : "已绑定");
                return;
            }
        }
    }
    uint32_t idx = (s_picker_key >= 0 && s_picker_key <= PICKER_KEY_OFF) ? (uint32_t)s_picker_key : 0u;
    str_copy(buf, PICKER_KEY_LABELS[idx], max_len);
}

/* ============================================================================
 * Live View Translucent LUT Selector & Minimal 1-Line Status HUD
 * ============================================================================ */

#define PICKER_VIS_ROWS 6u

static int lut17_is_trigger_key(uint32_t key) {
    if (key == 0u)
        return 0;
    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_get_binding) + sizeof(s_api->key_action_get_binding)) &&
        s_api->key_action_get_binding) {
        S5KeyBindingInfo bi;
        if (s_api->key_action_get_binding(s_act_h, &bi) == 0) {
            if (bi.key_id == 0u)
                return 0;
            if (bi.key_id == S5_KEY_ID_AF_MODE || bi.key_id == S5_KEY_ID_FN3)
                return (key == S5_UI_KEY_AF_MODE || key == S5_UI_KEY_FN3);
            if (s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_get_desc) + sizeof(s_api->key_get_desc)) &&
                s_api->key_get_desc) {
                const S5KeyDesc *kd = s_api->key_get_desc(bi.key_id);
                if (kd && kd->ui_key != 0u)
                    return (key == kd->ui_key);
            }
            return 0;
        }
    }
    if (s_picker_key == PICKER_KEY_AF_MODE) return (key == S5_UI_KEY_AF_MODE || key == S5_UI_KEY_FN3);
    if (s_picker_key == PICKER_KEY_FN1_DEL) return (key == S5_UI_KEY_DELETE);
    if (s_picker_key == PICKER_KEY_FN2)     return (key == S5_UI_KEY_FN2);
    if (s_picker_key == PICKER_KEY_DISP)    return (key == S5_UI_KEY_DISP);
    return 0;
}

static uint32_t lut17_active_picker_row(void) {
    if (!s_enabled || s_mode <= 0)
        return 0u;
    if ((uint32_t)s_mode > s_catalog_cnt)
        return s_catalog_cnt;
    return (uint32_t)s_mode;
}

/* ----------------------------------------------------------------------------
 * Photo-Style-Aware Picker Filter
 *
 * With 生效格调 = 匹配当前格调, a LUT tagged for a Photo Style (S5L header byte,
 * .CUBE "#LUMIXPHOTOSTYLE <TAG>", or "(TAG)" title suffix) is only listed - and only
 * applied (lut17_style_allows) - while the camera is in that style; untagged LUTs are
 * always listed and applied. In a style with no tagged LUTs (or one lut17_style_of_ps
 * does not classify, e.g. Custom 1..4) only untagged LUTs are listed, matching what
 * would actually be applied. Other 生效格调 values list the whole catalog as before.
 * Row indices are catalog rows (0 = off, n = s_catalog[n-1]);
 * s_picker_scroll is kept in visible-row space.
 * ---------------------------------------------------------------------------- */

static uint8_t lut17_style_now(void) {
    return lut17_style_of_ps(s5_photo_style_read());
}

#define LUT17_FILTER_UNTAGGED 0xFFu /* unclassified style: list untagged LUTs only */

/* Active filter: LUT_STYLE_* to list that style (+ untagged), LUT17_FILTER_UNTAGGED,
 * or LUT_STYLE_NONE to list the whole catalog (生效格调 != 匹配当前格调) */
static uint8_t lut17_picker_filter(void) {
    if (s_all_styles != LUT_APPLY_MATCH || !s_catalog)
        return LUT_STYLE_NONE;
    uint8_t want = lut17_style_now();
    return (want == LUT_STYLE_NONE) ? LUT17_FILTER_UNTAGGED : want;
}

static int lut17_row_visible(uint32_t row, uint8_t ft) {
    if (row == 0u || ft == LUT_STYLE_NONE || !s_catalog)
        return 1;
    uint8_t st = s_catalog[row - 1u].style;
    return (st == ft || st == LUT_STYLE_NONE) ? 1 : 0;
}

/* Number of visible rows, including row 0 ("off") */
static uint32_t lut17_vis_count(uint8_t ft) {
    uint32_t cat_cnt = s_catalog ? s_catalog_cnt : 0u;
    uint32_t n = 0u;
    for (uint32_t row = 0u; row <= cat_cnt; ++row)
        n += (uint32_t)lut17_row_visible(row, ft);
    return n;
}

/* Visible index -> catalog row (clamped to the last visible row) */
static uint32_t lut17_vis_to_row(uint32_t v, uint8_t ft) {
    uint32_t cat_cnt = s_catalog ? s_catalog_cnt : 0u;
    uint32_t last = 0u;
    for (uint32_t row = 0u; row <= cat_cnt; ++row) {
        if (!lut17_row_visible(row, ft))
            continue;
        if (v == 0u)
            return row;
        v--;
        last = row;
    }
    return last;
}

/* Catalog row -> visible index; *found = 0 when the row is filtered out */
static uint32_t lut17_row_to_vis(uint32_t row, uint8_t ft, int *found) {
    uint32_t v = 0u;
    for (uint32_t r = 0u; r < row; ++r)
        v += (uint32_t)lut17_row_visible(r, ft);
    if (found)
        *found = lut17_row_visible(row, ft);
    return v;
}

static void lut17_sync_picker_scroll(uint32_t row) {
    uint8_t ft = lut17_picker_filter();
    int found = 0;
    uint32_t sel = lut17_row_to_vis(row, ft, &found);
    if (!found)
        sel = 0u;
    uint32_t total = lut17_vis_count(ft);
    uint32_t sc = (uint32_t)s_picker_scroll;
    if (sel < sc)
        sc = sel;
    else if (sel >= sc + PICKER_VIS_ROWS)
        sc = sel - PICKER_VIS_ROWS + 1u;
    if (total <= PICKER_VIS_ROWS)
        sc = 0u;
    else if (sc > total - PICKER_VIS_ROWS)
        sc = total - PICKER_VIS_ROWS;
    s_picker_scroll = (uint16_t)sc;
}

static void lut17_picker_select_row(uint32_t row) {
    if (s_unloading) return;
    uint32_t cat_cnt = s_catalog ? s_catalog_cnt : 0u;
    if (row > cat_cnt) row = cat_cnt;
    if (row == 0u) {
        set_mode(0, 0);
    } else {
        s_enabled = 1;
        set_mode(0, (int32_t)row);
    }
    lut17_sync_picker_scroll(row);
    if (s_api && s_api->ui_mark_cfg_dirty)
        s_api->ui_mark_cfg_dirty();
    lut17_invalidate_hud();
}

static void lut17_draw_text_trunc(int32_t x, int32_t y, uint8_t style, uint8_t col,
                                  int32_t max_w, int align_right, const char *s) {
    if (!s || !s[0] || max_w <= 0 || !s_api ||
        !s_api->gfx_measure_text || !s_api->gfx_draw_text)
        return;

    int32_t full_w = s_api->gfx_measure_text(style, s);
    if (full_w <= max_w) {
        int32_t dx = align_right ? (x + max_w - full_w) : x;
        s_api->gfx_draw_text(dx, y, style, col, s);
        return;
    }

    char tmp[64];
    uint32_t len = 0u;
    while (s[len] && len + 4u < sizeof(tmp)) {
        tmp[len] = s[len];
        len++;
    }
    while (len > 0u) {
        /* Trim back to UTF-8 codepoint boundary (skip continuation bytes 10xxxxxx) */
        len--;
        while (len > 0u && (((uint8_t)tmp[len] & 0xC0u) == 0x80u))
            len--;
        tmp[len] = '.';
        tmp[len + 1u] = '.';
        tmp[len + 2u] = '.';
        tmp[len + 3u] = '\0';
        int32_t tw = s_api->gfx_measure_text(style, tmp);
        if (tw <= max_w) {
            int32_t dx = align_right ? (x + max_w - tw) : x;
            if (dx < x) dx = x;
            s_api->gfx_draw_text(dx, y, style, col, tmp);
            return;
        }
    }
}

static void lut17_hud_render_badge(int32_t surf_w, int32_t surf_h) {
    if (!s_enabled || !s_lut_ready || s_mode <= 0)
        return;

    char badge[48];
    uint32_t pos = 0u;
    str_append(badge, &pos, sizeof(badge), "LUT | ");
    str_append(badge, &pos, sizeof(badge),
               s_active_title[0] ? s_active_title : "Custom");
    int paused = !lut17_style_allows(s5_photo_style_read());
    if (paused) {
        str_append(badge, &pos, sizeof(badge), "  格调不符");
    } else if (s_strength < 100) {
        str_append(badge, &pos, sizeof(badge), "  ");
        str_append_u32(badge, &pos, sizeof(badge), (uint32_t)s_strength);
        str_append(badge, &pos, sizeof(badge), "%");
    }

    int32_t max_tw = surf_w - 96;
    if (max_tw > 380) max_tw = 380;
    if (max_tw < 120) max_tw = 120;
    int32_t tw = s_api->gfx_measure_text(1u, badge);
    if (tw > max_tw) tw = max_tw;

    /* 胶囊版式：左右留白对称、圆点与文字整体居中，文字按 FDL 实测字高垂直居中 */
    const int32_t pill_h    = 34;
    const int32_t badge_ink = 23;      /* style 1 = 24px，FDL 实测字高 = 字号 - 1 */
    const int32_t dot_w     = 8;
    const int32_t dot_gap   = 8;
    const int32_t pad_x     = 14;
    int32_t pill_w = pad_x + dot_w + dot_gap + tw + pad_x;
    int32_t px, py;
    switch (s_badge_pos) {
    case BADGE_POS_TR:                     /* 右上：状态行下方，右对齐 */
        px = surf_w - 24 - pill_w;
        py = 64;
        break;
    case BADGE_POS_BL:                     /* 左下：旧位置，会压住音频电平表 */
        px = 24;
        py = (surf_h >= 240) ? (surf_h - 114) : 12;
        break;
    case BADGE_POS_BR:                     /* 右下：右边距加宽，让开触控标签栏 */
        px = surf_w - 60 - pill_w;
        py = (surf_h >= 240) ? (surf_h - 114) : 12;
        break;
    case BADGE_POS_TL:
    default:                               /* 左上：状态行下方（默认） */
        px = 24;
        py = 64;
        break;
    }
    if (px < 12) px = 12;
    if (py < 12) py = 12;

    int32_t dot_x  = px + pad_x;
    int32_t text_x = dot_x + dot_w + dot_gap;
    int32_t text_y = py + (pill_h - badge_ink) / 2;   /* 文字在胶囊里垂直居中 */

    s_api->gfx_fill_rrect(px - 1, py - 1, pill_w + 2, pill_h + 2, 18, 0xFFFFFF30u);
    s_api->gfx_fill_rrect(px, py, pill_w, pill_h, 17, 0x0B0D12BAu);
    s_api->gfx_fill_rrect(dot_x, py + (pill_h - dot_w) / 2, dot_w, dot_w, 4,
                          paused ? 0xA2A8B2FFu : 0xF0AD14FFu);
    lut17_draw_text_trunc(text_x, text_y, 1u, paused ? S5_UI_COL_MUTED : S5_UI_COL_WHITE,
                          max_tw, 0, badge);
}

/* 箭头（"<" / ">"）：用 3px 方块堆两条 45° 斜臂，1px 细线在部分通路上会被缩到 0.43 倍宽。
 * 几何：尖端在 cx -/+ r；上臂 (cx, cy-r) → 尖端，下臂 尖端 → (cx, cy+r)，两臂必须在尖端汇合。
 * 旧实现把两臂端点都算到 cx 上，画出来是两条断开的斜线（左右箭头显示错误）。 */
static void lut17_draw_chevron(int32_t cx, int32_t cy, int32_t r, int dir, uint32_t rgba) {
    if (!s_api || !s_api->gfx_fill_rrect || r < 2)
        return;
    int32_t tip_x = cx + ((dir < 0) ? -r : r);
    for (int32_t k = 0; k <= r; ++k) {
        int32_t ux = cx + ((dir < 0) ? -k : k);        /* 上臂：(cx, cy-r) → 尖端 */
        int32_t uy = cy - r + k;
        int32_t lx = tip_x + ((dir < 0) ? k : -k);     /* 下臂：尖端 → (cx, cy+r) */
        int32_t ly = cy + k;
        s_api->gfx_fill_rrect(ux - 1, uy - 1, 3, 3, 0, rgba);
        s_api->gfx_fill_rrect(lx - 1, ly - 1, 3, 3, 0, rgba);
    }
}

/* 上下箭头（▲ / ▼）：与左右箭头同一套 3px 方块堆臂，尖端在 cy -/+ r，两臂在尖端汇合 */
static void lut17_draw_chevron_v(int32_t cx, int32_t cy, int32_t r, int dir, uint32_t rgba) {
    if (!s_api || !s_api->gfx_fill_rrect || r < 2)
        return;
    for (int32_t k = 0; k <= r; ++k) {
        int32_t lx = cx - r + k;                        /* 左臂：(cx-r, cy) → 尖端 */
        int32_t ly = cy + ((dir < 0) ? -k : k);
        int32_t rx = cx + r - k;                        /* 右臂：(cx+r, cy) → 尖端 */
        s_api->gfx_fill_rrect(lx - 1, ly - 1, 3, 3, 0, rgba);
        s_api->gfx_fill_rrect(rx - 1, ly - 1, 3, 3, 0, rgba);
    }
}

/* 字号：与核心 sdk/src/s5_ui_render.c 的 S5_FDL_SIZE_* 保持一致（FDL 实测字高 = 字号 - 1） */
#define PICKER_STYLE_NAME  2u     /* 40px：LUT 名（核心新增的大号字） */
#define PICKER_PX_NAME     40
#define PICKER_STYLE_ROW   0u     /* 32px：强度标签 / 百分比 */
#define PICKER_PX_ROW      32
#define PICKER_STYLE_META  1u     /* 24px：序号小字 */
#define PICKER_PX_META     24

/* 快捷 LUT 选择器（新版式）：
 *   - 单个半透明深色框 + 琥珀描边，整体水平居中，不压住取景画面
 *   - 第 1 行：当前 LUT 名（大号字，水平 + 垂直都居中），两端 ▲ ▼ 提示"上下切换"
 *   - 第 2 行：序号 / 网格点数（小字居中；校验失败时提示）
 *   - 第 3 行：强度指示条（左右键调节），两端带 ◀ ▶ 提示
 * 交互：上下（或拨盘）切换 LUT，左右调强度，半按快门收起。 */
static void lut17_hud_render_picker(int32_t surf_w, int32_t surf_h) {
    if (!s_api || !s_api->gfx_fill_rrect || !s_api->gfx_draw_text || !s_api->gfx_measure_text)
        return;
    if (surf_w < 240 || surf_h < 200)
        return;

    uint32_t sel = lut17_active_picker_row();
    uint8_t  ft  = lut17_picker_filter();
    int      sel_found = 0;
    uint32_t vsel  = lut17_row_to_vis(sel, ft, &sel_found);
    uint32_t vtotal = lut17_vis_count(ft);

    const char *name = (sel == 0u || !s_catalog)
        ? "关闭 (直通)"
        : (s_catalog[sel - 1u].title[0] ? s_catalog[sel - 1u].title : s_catalog[sel - 1u].fname);

    /* ---- 版式：三行文字 + 上下留白，框高由内容算出，保证每行都精确居中 ---- */
    const int32_t pad_top = 12, gap12 = 6, gap23 = 12, pad_bot = 14;
    const int32_t name_ink = PICKER_PX_NAME - 1;
    const int32_t meta_ink = PICKER_PX_META - 1;
    const int32_t row_ink  = PICKER_PX_ROW  - 1;

    int32_t bar_w = surf_w - 96;
    if (bar_w > 640) bar_w = 640;
    if (bar_w < 300) bar_w = 300;
    int32_t bar_h = pad_top + name_ink + gap12 + meta_ink + gap23 + row_ink + pad_bot;
    int32_t bx = (surf_w - bar_w) / 2;
    int32_t by = 60;                       /* 让开顶部状态行 */
    if (by + bar_h + 16 > surf_h)
        by = 8;

    /* 纯 50% 黑底，不描边：原来先铺了一层不透明琥珀底板再盖深色，
     * 结果整块都被染黄、而且完全不透明。现在直接半透明压在取景画面上。 */
    s_api->gfx_fill_rrect(bx, by, bar_w, bar_h, 12, 0x00000080u);

    /* ---- 第 1 行：LUT 名（大号字，水平 + 垂直居中）+ 两端 ▲ ▼ ---- */
    int32_t name_y = by + pad_top;
    lut17_draw_chevron_v(bx + 32, name_y + name_ink / 2, 10, -1, 0xF4F6F9FFu);
    lut17_draw_chevron_v(bx + bar_w - 32, name_y + name_ink / 2, 10, +1, 0xF4F6F9FFu);

    int32_t name_max = bar_w - 128;
    if (name_max < 80) name_max = 80;
    int32_t full_w = s_api->gfx_measure_text(PICKER_STYLE_NAME, name);
    int32_t blk_w  = (full_w <= name_max) ? full_w : name_max;   /* 截断时按块宽居中，不再左对齐 */
    lut17_draw_text_trunc(bx + (bar_w - blk_w) / 2, name_y, PICKER_STYLE_NAME,
                          S5_UI_COL_WHITE, name_max, 0, name);

    /* ---- 第 2 行：序号 / 网格点数（小字居中；校验失败时提示） ---- */
    char meta[40];
    uint32_t mp = 0u;
    uint8_t meta_col = S5_UI_COL_MUTED;
    if (s_sd_err != 0u) {
        str_copy(meta, "校验失败", sizeof(meta));
        meta_col = S5_UI_COL_AMBER;
    } else {
        str_append(meta, &mp, sizeof(meta), "LUT ");
        if (sel_found) str_append_u32(meta, &mp, sizeof(meta), vsel);
        else           str_append(meta, &mp, sizeof(meta), "-");
        str_append(meta, &mp, sizeof(meta), "/");
        str_append_u32(meta, &mp, sizeof(meta), (vtotal > 0u) ? (vtotal - 1u) : 0u);
        if (sel > 0u && s_catalog) {
            str_append(meta, &mp, sizeof(meta), (s_catalog[sel - 1u].grid == 33u) ? "  33" : "  17");
        }
    }
    int32_t meta_y = name_y + name_ink + gap12;
    int32_t meta_w = s_api->gfx_measure_text(PICKER_STYLE_META, meta);
    if (meta_w > bar_w - 40) meta_w = bar_w - 40;
    lut17_draw_text_trunc(bx + (bar_w - meta_w) / 2, meta_y, PICKER_STYLE_META, meta_col,
                          bar_w - 40, 0, meta);

    /* ---- 第 3 行：强度（左右键调节），标签左、百分比右、指示条居中 ---- */
    int32_t row_y = meta_y + meta_ink + gap23;
    int32_t pct = s_strength;
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;

    char pbuf[12];
    uint32_t ppos = 0u;
    str_append_u32(pbuf, &ppos, sizeof(pbuf), (uint32_t)pct);
    str_append(pbuf, &ppos, sizeof(pbuf), "%");

    int32_t label_w = s_api->gfx_measure_text(PICKER_STYLE_ROW, "强度");
    int32_t pct_w   = s_api->gfx_measure_text(PICKER_STYLE_ROW, pbuf);
    const int32_t pad_x = 20;
    lut17_draw_text_trunc(bx + pad_x, row_y, PICKER_STYLE_ROW, S5_UI_COL_MUTED, label_w + 8, 0, "强度");
    lut17_draw_text_trunc(bx + bar_w - pad_x - pct_w, row_y, PICKER_STYLE_ROW,
                          (sel > 0u) ? S5_UI_COL_AMBER : S5_UI_COL_MUTED, pct_w + 8, 0, pbuf);

    int32_t ty  = row_y + row_ink / 2 - 5;              /* 指示条与本行文字垂直居中 */
    int32_t tx0 = bx + pad_x + label_w + 34;            /* 左侧留给 ◀ */
    int32_t tx1 = bx + bar_w - pad_x - pct_w - 34;      /* 右侧留给 ▶ */
    if (tx1 - tx0 < 60) {
        tx0 = bx + pad_x + label_w + 12;
        tx1 = bx + bar_w - pad_x - pct_w - 12;
    }
    int32_t tw = tx1 - tx0;
    if (tw < 24) tw = 24;
    s_api->gfx_fill_rrect(tx0, ty, tw, 10, 5, 0xFFFFFF30u);
    int32_t fill_w = (tw * pct) / 100;
    if (fill_w > 0) {
        if (fill_w < 10) fill_w = 10;
        s_api->gfx_fill_rrect(tx0, ty, fill_w, 10, 5,
                              (sel > 0u) ? 0xF0AD14FFu : 0xA2A8B299u);
    }
    int32_t knob_x = tx0 + fill_w - 7;
    if (knob_x < tx0 - 2)       knob_x = tx0 - 2;
    if (knob_x > tx1 - 12)      knob_x = tx1 - 12;
    s_api->gfx_fill_rrect(knob_x, ty - 4, 14, 18, 7, 0xF4F6F9FFu);
    lut17_draw_chevron(tx0 - 18, ty + 5, 7, -1, 0xA2A8B2FFu);
    lut17_draw_chevron(tx1 + 18, ty + 5, 7, +1, 0xA2A8B2FFu);
}

static int lut17_read_screen(S5ScreenState *st) {
    if (!s_api ||
        s_api->struct_size < (uint32_t)(offsetof(S5CoreApi, key_get_screen_state) +
                                        sizeof(s_api->key_get_screen_state)) ||
        !s_api->key_get_screen_state)
        return 0;
    st->scope_mask = 0u; st->screen_id = 0u; st->disp_mode = 0u; st->is_live_shooting = 0u;
    (void)s_api->key_get_screen_state(st);
    return 1;
}

static int lut17_is_live_shooting(void) {
    /* 实测（DC-S5 V2.90）：取景屏 screen_id=0x1001；系统菜单=0x0001；卡槽对话框=0x10AB；
     * 回放=0x3xxx；USB/联机=0x5004。所以门控只认 screen_id==0x1001（外加排除回放 disp_mode==2），
     * 不再要求 busy==0 / lv_act==1 / disp_en!=0 / disp_supp==0 —— 自动对焦镜头开机后这些字段要等
     * 第一次操作才置位，原先的严格判据会让徽标"按一下才出现"；而只看 0xF000/0x7000 段又会把
     * 菜单（0x0001）漏掉，导致徽标压到菜单上。 */
    S5ScreenState st;
    if (lut17_read_screen(&st)) {
        if (st.disp_mode == 2u) return 0;        /* 回放 / 自动回看 */
        if (st.screen_id != 0x1001u) return 0;   /* 只有取景屏才画 */
        return 1;
    }
    if (s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, is_live_shooting_view) +
                                         sizeof(s_api->is_live_shooting_view)) &&
        s_api->is_live_shooting_view) {
        return s_api->is_live_shooting_view();
    }
    return (s5_lv_read_disp_mode(&s_lv) != 2u) ? 1 : 0;
}

static int lut17_has_active_picker(void) {
    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_get_binding) + sizeof(s_api->key_action_get_binding)) &&
        s_api->key_action_get_binding) {
        S5KeyBindingInfo bi;
        if (s_api->key_action_get_binding(s_act_h, &bi) == 0)
            return (bi.key_id != 0u) ? 1 : 0;
    }
    return (s_picker_key != PICKER_KEY_OFF) ? 1 : 0;
}

static void lut17_hud_render(void *ctx, int32_t surf_w, int32_t surf_h) {
    (void)ctx;
    if (!s_api || !s_api->gfx_fill_rrect || !s_api->gfx_draw_text || !s_api->gfx_measure_text)
        return;
    /* 诊断：只在"被哪一条挡住"发生变化时打一行，最多 24 行，避免刷爆 4KB 环形日志 */
    uint32_t m = 0u;
    if (s_unloading)                m |= 1u;
    if (!lut17_is_live_shooting())  m |= 2u;
    if (!lut17_has_active_picker()) m |= 4u;
    if (!s_enabled)                 m |= 8u;
    if (!s_lut_ready)               m |= 16u;
    if (s_mode <= 0)                m |= 32u;
    if (m != s_diag_mask && s_diag_cnt < 24u) {
        s_diag_mask = m;
        s_diag_cnt++;
        char b[120];
        uint32_t p = 0u;
        str_append(b, &p, sizeof(b), "[lut17] hud m=");
        str_append_u32(b, &p, sizeof(b), m);
        S5ScreenState st;
        if (lut17_read_screen(&st)) {
            str_append(b, &p, sizeof(b), " scr=0x");
            str_append_hex32(b, &p, sizeof(b), st.screen_id);
            lut17_diag_kv(b, &p, sizeof(b), " dm=", st.disp_mode);
        }
        lut17_diag_kv(b, &p, sizeof(b), " cat=", (uint32_t)s_catalog_cnt);
        lut17_diag_kv(b, &p, sizeof(b), " mode=", (uint32_t)(s_mode < 0 ? 0 : s_mode));
        lut17_diag_kv(b, &p, sizeof(b), " rdy=", (uint32_t)s_lut_ready);
        str_append(b, &p, sizeof(b), "\n");
        if (s_api->log_str && s5_api_log_enabled(s_api)) s_api->log_str(b);
    }
    /* 只有硬门控才收起 picker：卸载中(bit0) / 触发键没绑定(bit2)。
     * 未启用(bit3)、LUT 加载中(bit4)、关闭档(bit5) 在切换 LUT 时都会瞬时出现，
     * 屏幕状态(bit1) 也会抖动——它们一律只影响"本帧画不画"，绝不能再把 picker 收掉。 */
    if (m & (1u | 4u)) {
        if (s_picker_open) lut17_diag_note("close-gate", m, 0u);
        s_picker_open = 0u;
        return;
    }
    if (m & 2u)
        return;             /* 不在取景屏：只是不画，picker 状态保持 */
    if (!s_picker_open && m)
        return;             /* 徽标：未启用 / 加载中 / 关闭档仍然不画 */
    /* Synchronize with heartbeat SD rescan so EGL never reads a partially-rebuilt s_catalog[] */
    if (!lut17_reconfig_try_enter()) {
        /* 切换 LUT / 扫盘占用重配置锁：本帧不画，交给 50ms 心跳补画，
         * 否则 picker 会"消失"在屏幕上（看起来就像自己跳出了选择界面）。 */
        s_hud_redraw_pending = 1u;
        lut17_diag_note("skip-lock", m, (uint32_t)s_picker_open);
        return;
    }
    s_hud_redraw_pending = 0u;
    if (s_picker_open)
        lut17_hud_render_picker(surf_w, surf_h);
    else
        lut17_hud_render_badge(surf_w, surf_h);
    lut17_reconfig_leave();
}

/* 收起 picker 的唯一出口：原来散落在很多路径里（屏幕状态抖动、ui_key=0、任意其它按键…），
 * 这正是"随机退出"的来源。现在只有半按/全按快门与触发键能走到这里。
 * why = 收起原因编号，写进诊断日志，便于上机后直接定位是谁收的。 */
static void lut17_picker_collapse(uint32_t why) {
    if (!s_picker_open)
        return;
    s_picker_open = 0u;
    lut17_diag_note("close", why, 0u);
    if (s_api) {
        if (s_api->ui_invalidate) s_api->ui_invalidate();
        if (s_api->fw_commit_ui)  s_api->fw_commit_ui();
    }
}

/* picker 导航：上/下（方向键、摇杆、前后拨盘）切换 LUT，左/右调强度。返回 1 = 已处理 */
static int lut17_picker_nav(uint32_t key) {
    uint8_t ft = lut17_picker_filter();
    int cur_found = 0;
    uint32_t cur = lut17_row_to_vis(lut17_active_picker_row(), ft, &cur_found);
    uint32_t total = lut17_vis_count(ft);
    if (total == 0u)
        return 1;

    if (key == S5_UI_KEY_UP || key == S5_UI_KEY_DIAL_L) {
        uint32_t next = (!cur_found || cur == 0u) ? (total - 1u) : (cur - 1u);
        lut17_picker_select_row(lut17_vis_to_row(next, ft));
        return 1;
    }
    if (key == S5_UI_KEY_DOWN || key == S5_UI_KEY_DIAL_R) {
        uint32_t next = !cur_found ? ((total > 1u) ? 1u : 0u)
                                   : ((cur + 1u >= total) ? 0u : (cur + 1u));
        lut17_picker_select_row(lut17_vis_to_row(next, ft));
        return 1;
    }
    if (key == S5_UI_KEY_LEFT) {
        set_strength(0, s_strength - 5);
        lut17_persist_strength_kv();
        return 1;
    }
    if (key == S5_UI_KEY_RIGHT) {
        set_strength(0, s_strength + 5);
        lut17_persist_strength_kv();
        return 1;
    }
    return 0;
}

/* 触发键按 key_id 判定（绑定到 ui_key=0 的键时 ui_key 判据会失效） */
static int lut17_is_trigger_key_id(uint32_t key_id) {
    if (key_id == 0u)
        return 0;
    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_get_binding) + sizeof(s_api->key_action_get_binding)) &&
        s_api->key_action_get_binding) {
        S5KeyBindingInfo bi;
        if (s_api->key_action_get_binding(s_act_h, &bi) == 0)
            return (bi.key_id != 0u && bi.key_id == key_id) ? 1 : 0;
    }
    if (s_picker_key == PICKER_KEY_AF_MODE)
        return (key_id == S5_KEY_ID_AF_MODE || key_id == S5_KEY_ID_FN3 || key_id == S5_KEY_ID_AF_MF) ? 1 : 0;
    if (s_picker_key == PICKER_KEY_FN1_DEL) return (key_id == S5_KEY_ID_DELETE) ? 1 : 0;
    if (s_picker_key == PICKER_KEY_FN2)     return (key_id == S5_KEY_ID_FN2) ? 1 : 0;
    if (s_picker_key == PICKER_KEY_DISP)    return (key_id == S5_KEY_ID_DISP) ? 1 : 0;
    return 0;
}

/* picker 打开期间的模态钩子（优先级 40，先于动作注册表）。
 *   - 半按 / 全按快门：收起并透传，相机照常对焦/拍摄（唯一允许"退出"的按键）
 *   - 触发键：收起（等价 toggle）
 *   - 触屏：吃掉但不收起
 *   - 方向键 / 摇杆 / 拨盘：先给 picker（切换 LUT、调强度），不再被快捷键抢走
 *   - 其余按键（含 ui_key=0 的摇杆斜向、Fn 拨杆等）：吃掉但不收起 */
static int lut17_on_modal_key(void *ctx, const S5KeyEvent *ev) {
    (void)ctx;
    if (s_unloading || !ev || !s_picker_open)
        return S5_KEY_PASS;

    lut17_diag_key("modal", ev->key_id, ev->ui_key);

    uint32_t k = ev->ui_key;
    if (k == 0u) {
        /* 摇杆斜向在按键表里 ui_key=0，按上下处理，避免误判成"其它动作" */
        if (ev->key_id == S5_KEY_ID_JOY_UL || ev->key_id == S5_KEY_ID_JOY_UR)      k = S5_UI_KEY_UP;
        else if (ev->key_id == S5_KEY_ID_JOY_DL || ev->key_id == S5_KEY_ID_JOY_DR) k = S5_UI_KEY_DOWN;
    }
    int is_nav = (k == S5_UI_KEY_UP || k == S5_UI_KEY_DOWN || k == S5_UI_KEY_LEFT ||
                  k == S5_UI_KEY_RIGHT || k == S5_UI_KEY_DIAL_L || k == S5_UI_KEY_DIAL_R);

    /* 半按 / 全按快门：收起并透传。b0 触发位只在"主键不是导航键"时才认，
     * 否则摇杆 / 拨盘事件里带到的快门位会被误判成快门，把 picker 收掉。 */
    if (ev->key_id == S5_KEY_ID_SHUTTER_HALF || ev->key_id == S5_KEY_ID_SHUTTER_FULL ||
        (!is_nav && (ev->b0_trig & (0x00000100u | 0x00000200u)) != 0u)) {
        lut17_picker_collapse(1u);
        return S5_KEY_PASS;
    }

    if (lut17_is_trigger_key_id(ev->key_id) || lut17_is_trigger_key(ev->ui_key)) {
        lut17_picker_collapse(2u);
        return S5_KEY_CONSUME_ALL;
    }

    if (ev->touch_ev != 0u)
        return S5_KEY_CONSUME_ALL;

    if (lut17_picker_nav(k)) {
        if (s_api && s_api->fw_commit_ui) s_api->fw_commit_ui();
        return S5_KEY_CONSUME_ALL;
    }
    return S5_KEY_CONSUME_ALL;
}

/* HUD 自带按键回调（仅在没有按键钩子的旧核心里使用）：规则与模态钩子一致 */
static int lut17_hud_on_key(void *ctx, uint32_t key) {
    (void)ctx;
    if (s_unloading) {
        s_picker_open = 0u;
        return 0;
    }
    if (!lut17_has_active_picker())
        return 0;                           /* 查不到绑定：只是不响应，不再收起 picker */
    if (!s_picker_open) {
        if (!lut17_is_live_shooting())
            return 0;                       /* 不再因屏幕状态收起 */
        if (lut17_is_trigger_key(key)) {
            s_picker_open = 1u;
            lut17_diag_note("open", 3u, 0u);
            lut17_sync_picker_scroll(lut17_active_picker_row());
            lut17_schedule_rescan_on_open();
            return 1;
        }
        return 0;
    }

    if (key == S5_UI_KEY_SHUTTER_HALF || key == S5_UI_KEY_SHUTTER_FULL) {
        lut17_picker_collapse(3u);
        return 0;                           /* 透传：相机照常对焦/拍摄 */
    }
    if (lut17_is_trigger_key(key)) {
        lut17_picker_collapse(4u);
        return 1;
    }
    if (lut17_picker_nav(key)) {
        if (s_api && s_api->fw_commit_ui) s_api->fw_commit_ui();
        return 1;
    }
    return 1;                               /* 其它按键（含触屏）：消费但不收起 */
}

static int lut17_on_picker_action(void *ctx, const S5KeyEvent *ev) {
    (void)ctx;
    if (s_unloading || !ev)
        return S5_KEY_PASS;
    if (!lut17_is_live_shooting())
        return S5_KEY_PASS;                 /* 不在取景屏：不响应，也不再收起 picker */
    if (ev->ev_flags & S5_KEY_EV_PRESS) {
        /* If user rebound picker from Global Keymap after setting 关闭, ensure HUD & key hook are active */
        if (s_hud_h != S5_UI_INVALID_HANDLE && s_api && s_api->ui_set_hud_visible)
            (void)s_api->ui_set_hud_visible(s_hud_h, 1);
        if (s_key_h != S5_KEY_INVALID_HANDLE && s_api && s_api->key_set_active)
            (void)s_api->key_set_active(s_key_h, 1);
        if (s_picker_open) {
            lut17_picker_collapse(7u);      /* 触发键 toggle：收起 */
        } else {
            s_picker_open = 1u;
            lut17_diag_note("open", 7u, 0u);
            lut17_sync_picker_scroll(lut17_active_picker_row());
            lut17_schedule_rescan_on_open();
            if (s_api) {
                if (s_api->ui_invalidate) s_api->ui_invalidate();
                if (s_api->fw_commit_ui)  s_api->fw_commit_ui();
            }
        }
        return S5_KEY_CONSUME;
    }
    if (ev->ev_flags & S5_KEY_EV_REPEAT)
        return S5_KEY_CONSUME;
    return S5_KEY_PASS;
}

static int lut17_bound_to_delete(void) {
    if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
        s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_get_binding) + sizeof(s_api->key_action_get_binding)) &&
        s_api->key_action_get_binding) {
        S5KeyBindingInfo bi;
        if (s_api->key_action_get_binding(s_act_h, &bi) == 0)
            return (bi.key_id == S5_KEY_ID_DELETE && bi.hold_key_id == 0u) ? 1 : 0;
    }
    return (s_picker_key == PICKER_KEY_FN1_DEL) ? 1 : 0;
}

static int lut17_on_phys_key(void *ctx, const S5KeyEvent *ev) {
    if (s_unloading || !ev) return S5_KEY_PASS;
    /* picker 打开期间：与模态钩子同一套规则。旧实现会因 ui_key=0 / 伴生位 / "查不到绑定"
     * 把 picker 误收起（"选几次就跳出"），这里彻底不再改写 s_picker_open，
     * 只有半按 / 全按快门与触发键能收起。模态钩子(priority 40)正常时这里根本不会被调用，
     * 留着是为了模态钩子没注册上时仍然行为正确。 */
    if (s_picker_open) {
        lut17_diag_key("oldhook", ev->key_id, ev->ui_key);
        uint32_t k = ev->ui_key;
        if (k == 0u) {
            if (ev->key_id == S5_KEY_ID_JOY_UL || ev->key_id == S5_KEY_ID_JOY_UR)      k = S5_UI_KEY_UP;
            else if (ev->key_id == S5_KEY_ID_JOY_DL || ev->key_id == S5_KEY_ID_JOY_DR) k = S5_UI_KEY_DOWN;
        }
        int is_nav = (k == S5_UI_KEY_UP || k == S5_UI_KEY_DOWN || k == S5_UI_KEY_LEFT ||
                      k == S5_UI_KEY_RIGHT || k == S5_UI_KEY_DIAL_L || k == S5_UI_KEY_DIAL_R);
        if (ev->key_id == S5_KEY_ID_SHUTTER_HALF || ev->key_id == S5_KEY_ID_SHUTTER_FULL ||
            ev->ui_key == S5_UI_KEY_SHUTTER_HALF || ev->ui_key == S5_UI_KEY_SHUTTER_FULL ||
            (!is_nav && (ev->b0_trig & (0x00000100u | 0x00000200u)) != 0u)) {
            lut17_picker_collapse(5u);
            return S5_KEY_PASS;
        }
        if (lut17_is_trigger_key_id(ev->key_id) || lut17_is_trigger_key(ev->ui_key)) {
            lut17_picker_collapse(6u);
            return S5_KEY_CONSUME_ALL;
        }
        if (ev->touch_ev != 0u)
            return S5_KEY_CONSUME_ALL;
        if (lut17_picker_nav(k)) {
            if (s_api && s_api->fw_commit_ui) s_api->fw_commit_ui();
            return S5_KEY_CONSUME_ALL;
        }
        return S5_KEY_CONSUME_ALL;
    }
    /* Real DC-S5 hardware sets companion b1 bits (DELETE_LONG 0x1000 / BACK_ALT 0x4000)
     * in the same key packet as b0 0x00000080 (Fn1/Delete). After Slot 0 (picker action)
     * surgically strips b0 0x80 and toggles s_picker_open, Slot 1 (S5_KEY_ID_ANY) sees
     * the leftover companion bit in the same tick; consume it silently (unless Shutter
     * S1/S2 is pressed) so it neither self-collapses the picker nor leaks to firmware! */
    if (lut17_is_live_shooting() && lut17_bound_to_delete() &&
        (ev->key_id == S5_KEY_ID_DELETE_LONG || ev->key_id == S5_KEY_ID_BACK_ALT ||
         ev->ui_key == S5_UI_KEY_DELETE_LONG) &&
        (ev->b0_trig & (0x00000100u | 0x00000200u)) == 0u) {
        return S5_KEY_CONSUME_ALL;
    }
    if (!s_picker_open) {
        if (s_act_h != S5_KEY_INVALID_HANDLE && s_api &&
            s_api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_action_get_binding) + sizeof(s_api->key_action_get_binding)) &&
            s_api->key_action_get_binding) {
            S5KeyBindingInfo bi;
            if (s_api->key_action_get_binding(s_act_h, &bi) == 0 &&
                bi.key_id == S5_KEY_ID_AF_MODE && bi.hold_key_id == 0u &&
                ev->key_id == S5_KEY_ID_AF_MF) {
                return lut17_on_picker_action(ctx, ev);
            }
            return S5_KEY_PASS;
        }
        if (s_picker_key == PICKER_KEY_FN1_DEL && ev->key_id != S5_KEY_ID_DELETE)
            return S5_KEY_PASS;
    }
    if ((ev->ev_flags & S5_KEY_EV_PRESS) == 0u) {
        if (!s_picker_open)
            return S5_KEY_PASS;
        if (lut17_is_trigger_key(ev->ui_key) ||
            ev->ui_key == S5_UI_KEY_CENTER || ev->ui_key == S5_UI_KEY_SET)
            return S5_KEY_CONSUME_ALL;
        if (ev->ui_key != S5_UI_KEY_UP && ev->ui_key != S5_UI_KEY_DOWN &&
            ev->ui_key != S5_UI_KEY_LEFT && ev->ui_key != S5_UI_KEY_RIGHT)
            return S5_KEY_PASS;
    }
    if (ev->ui_key == 0u) {
        /* 旧逻辑：ui_key=0 一律收起 picker（摇杆斜向 / 触屏 / 未映射位都会误触发）。
         * 现在只有半按快门能收起：picker 打开时吃掉，其余情况透传。 */
        if (s_picker_open)
            return S5_KEY_CONSUME_ALL;
        return S5_KEY_PASS;
    }
    if (lut17_hud_on_key(ctx, ev->ui_key)) {
        if (s_api && s_api->fw_commit_ui)
            s_api->fw_commit_ui();
        return S5_KEY_CONSUME_ALL;
    }
    return S5_KEY_PASS;
}

static void format_status(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    uint32_t pos = 0u;
    uint32_t tot = s_calls_a + s_calls_b;
    if (s_photo_h == S5_PHOTO_INVALID_HANDLE) {
        str_append(buf, &pos, max_len, "照片管线注册失败");
    } else if ((!s_enabled || !s_lut_ready) && s_stamp_fmt == 0) {
        str_append(buf, &pos, max_len, "CDU待机");
    } else if (s_jpg_hits > 0u) {
        str_append(buf, &pos, max_len, "已烘:");
        str_append_u32(buf, &pos, max_len, s_jpg_hits);
        if (s_prof.dim_w > 0u) {
            S5ProfSummary ps;
            s5_prof_summarize(&s_prof, &ps);
            str_append(buf, &pos, max_len, "(");
            str_append_u32(buf, &pos, max_len, (uint32_t)s_lut_grid);
            str_append(buf, &pos, max_len, ") ");
            str_append_u32(buf, &pos, max_len, s_prof.dt_ms);
            str_append(buf, &pos, max_len, "ms ");
            str_append_u32(buf, &pos, max_len, ps.active_cores);
            str_append(buf, &pos, max_len, "核");
        } else {
            str_append(buf, &pos, max_len, " ");
            str_append_u32(buf, &pos, max_len, s_last_w);
            str_append(buf, &pos, max_len, "x");
            str_append_u32(buf, &pos, max_len, s_last_h);
        }
    } else if (tot > 0u) {
        str_append(buf, &pos, max_len, "调:");
        str_append_u32(buf, &pos, max_len, tot);
        str_append(buf, &pos, max_len, " 跳:");
        str_append_u32(buf, &pos, max_len, s_last_skip);
    } else {
        str_append(buf, &pos, max_len, "PH:OK 拍:0张");
    }
}

/* ============================================================================
 * Plugin Entry Point (ABI v3 S5PluginDesc)
 * ============================================================================ */

static int lut17_on_register(const S5PluginCtx *ctx) {
    if (s5_plugin_bind_api(ctx, &s_api_store) != 0)
        return -1;
    const S5CoreApi *api = &s_api_store;
    s_api      = api;
    s_hb_timer = S5_SCHED_INVALID_HANDLE;
    s_kv       = (api->kv_open_self) ? api->kv_open_self() : S5_KV_INVALID_HANDLE;
    s5_lv_lut_init(&s_lv, api, s_beef_act);
    s5_smp_pool_init(&s_smp, s_w_stk, (uint32_t)sizeof(s_w_stk[0]), S5_SMP_BG_WORKER_PRI);

    /* Pre-check KV enable state; ALWAYS defer A:/B:\LUT directory & active LUT load off
     * s5_devkit_main()! When enabled, lut17_on_config_ready() schedules a PRIO_HIGH deferred
     * job that hydrates the catalog & active LUT on the very first uiTSK heartbeat (~10 ms
     * after boot), cutting ~37 ms of synchronous SD I/O from the boot critical path. */
    if (s_kv != S5_KV_INVALID_HANDLE && api->kv_get_i32) {
        int32_t en_kv = 1;
        if (api->kv_get_i32(s_kv, "_ui.1", &en_kv) == S5_KV_OK)
            s_enabled = en_kv ? 1 : 0;
    }
    s_catalog_deferred = 1u;
    if (!s_enabled)
        s_mode = MODE_OFF;
    /* 开机兜底重试 + 诊断计数归零（热重载后也要重新武装） */
    s_boot_retry_left = LUT17_BOOT_RETRY_MAX;
    s_boot_retry_ms   = 0u;
    s_diag_mask       = 0xFFFFFFFFu;
    s_diag_cnt        = 0u;

    /* Attach all 3 Live View LUT BL callsites inside 0x066AE6EC (zero global inline hooks!) */
    if (api->hook_bl(S5_VA_LV_HLG_GATE_CALL, (void *)lut17_lv_hlg_gate,
                     &s_id_hlg, (void **)&s_next_hlg) != S5_HOOK_OK)
        return -2;
    if (api->hook_bl(S5_VA_LV_STYLE_GATE_CALL, (void *)lut17_lv_style_gate,
                     &s_id_style, (void **)&s_next_style) != S5_HOOK_OK)
        return -2;
    if (api->hook_bl(S5_VA_LV_LUT_APPLY_CALL, (void *)lut17_lv_lut_apply_hook,
                     &s_id_lv_apply, (void **)&s_next_lv_apply) != S5_HOOK_OK)
        return -2;

    /* Register with Core Photo Processing Pipeline Service (100% oblivious to CDU & DAG!) */
    if (api->struct_size < (uint32_t)(offsetof(S5CoreApi, photo_register) + sizeof(api->photo_register)) ||
        !api->photo_register)
        return -2;
    static const S5PhotoEffectSpec photo_spec = {
        .plugin_fourcc = FOURCC_LUT17,
        .flags         = S5_PHOTO_FLAG_DECIMATED_NV16 | S5_PHOTO_FLAG_NV12 |
                         S5_PHOTO_FLAG_96MP_JPEG | S5_PHOTO_FLAG_HIGHRES_JPEG,
        .min_w         = 1024u,
        .min_h         = 512u,
        .ctx           = 0,
        .process       = lut17_on_photo_pass,
        .on_exif       = lut17_on_exif,
    };
    s_photo_h = api->photo_register(&photo_spec);
    if (s_photo_h == S5_PHOTO_INVALID_HANDLE)
        return -2;
    lut17_sync_photo_state();

    /* Register clean L1-only menu tab ("LUT") — hides L2 rail for wide readable layout */
    S5UiHandle l1 = api->ui_add_l1_tab("LUT", FOURCC_LUT17);
    if (l1 < 0)
        return -3;

    static const S5UiItemSpec it_en = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "启用直出LUT",
        .ctx = &s_enabled, .get_val = get_i32, .set_val = set_enabled,
    };
    static S5UiItemSpec it_mode = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 2u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "当前LUT",
        .int_min = 0, .int_max = 0, .int_step = 1, .int_fast_step = 1,
        .ctx = &s_mode, .get_val = get_i32, .set_val = set_mode, .format_val = format_mode,
    };
    it_mode.int_max = (int16_t)MAX_SD_LUTS;
    it_mode.int_fast_step = (s_catalog_cnt >= 20u) ? 10 : 1;
    static const S5UiItemSpec it_str = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 3u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "LUT强度",
        .int_min = 0, .int_max = 100, .int_step = 5, .int_fast_step = 20, .int_unit = "%",
        .ctx = &s_strength, .get_val = get_i32, .set_val = set_strength,
    };
    static const S5UiItemSpec it_dith = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 4u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "Bayer防断层",
        .ctx = &s_dither, .get_val = get_i32, .set_val = set_dither,
    };
    static const S5UiItemSpec it_sty = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 5u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "生效格调",
        .enum_labels = STYLE_LABELS, .enum_count = 3u,
        .ctx = &s_all_styles, .get_val = get_i32, .set_val = set_all_styles,
    };
    static const S5UiItemSpec it_lv = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 6u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "实时预览",
        .ctx = &s_lv_sync, .get_val = get_i32, .set_val = set_lv_sync,
    };
    static const S5UiItemSpec it_stamp = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 10u, .kind = S5_UI_INT,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON | S5_UI_FLAG_LIVE,
        .refresh_ms = 1000u,
        .label = "时间水印",
        .int_min = 0, .int_max = 6, .int_step = 1, .int_fast_step = 1,
        .ctx = &s_stamp_fmt, .get_val = get_i32, .set_val = set_stamp_fmt,
        .format_val = format_stamp_fmt,
    };
    static const S5UiItemSpec it_stsz = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 11u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "水印大小",
        .enum_labels = STAMP_SIZE_LABELS, .enum_count = 3u,
        .ctx = &s_stamp_size, .get_val = get_i32, .set_val = set_stamp_size,
    };
    static const S5UiItemSpec it_stat = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 7u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 250u,
        .label = "运行状态",
        .format_val = format_status,
    };
    static const S5UiItemSpec it_smp = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 9u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "多核SMP加速",
        .ctx = &s_smp_en, .get_val = get_i32, .set_val = set_smp_en,
    };
    static const S5UiItemSpec it_picker = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 12u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "快捷选择器",
        .enum_labels = PICKER_KEY_LABELS, .enum_count = 5u,
        .ctx = &s_picker_key, .get_val = get_i32, .set_val = set_picker_key,
        .format_val = format_picker_key,
    };
    static const S5UiItemSpec it_rescan = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 13u, .kind = S5_UI_ACTION,
        .flags = 0u,
        .label = "刷新LUT列表",
        .on_action = on_rescan_luts,
    };
    static const S5UiItemSpec it_bpos = {
        .plugin_fourcc = FOURCC_LUT17, .item_id = 14u, .kind = S5_UI_ENUM,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "屏幕提示位置",
        .enum_labels = BADGE_POS_LABELS, .enum_count = 4u,
        .ctx = &s_badge_pos, .get_val = get_i32, .set_val = set_badge_pos,
    };

    /* Page 1 (rows 0..5): daily shooting workflow controls */
    if (api->ui_register_item(l1, &it_en)     < 0) return -10;
    if (api->ui_register_item(l1, &it_mode)   < 0) return -11;
    if (api->ui_register_item(l1, &it_str)    < 0) return -12;
    if (api->ui_register_item(l1, &it_lv)     < 0) return -15;
    if (api->ui_register_item(l1, &it_stamp)  < 0) return -19;
    if (api->ui_register_item(l1, &it_stsz)   < 0) return -20;
    /* Page 2 (rows 6..11): advanced rendering, performance, Live Picker hotkey & catalog rescan */
    if (api->ui_register_item(l1, &it_sty)    < 0) return -14;
    if (api->ui_register_item(l1, &it_dith)   < 0) return -13;
    if (api->ui_register_item(l1, &it_smp)    < 0) return -18;
    if (api->ui_register_item(l1, &it_stat)   < 0) return -16;
    if (api->ui_register_item(l1, &it_picker) < 0) return -21;
    if (api->ui_register_item(l1, &it_rescan) < 0) return -22;
    /* Page 3 (row 13): on-screen LUT badge placement */
    if (api->ui_register_item(l1, &it_bpos)   < 0) return -23;

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_register_action) + sizeof(api->key_register_action)) &&
        api->key_register_action) {
        static const S5KeyActionSpec act_spec = {
            .plugin_fourcc   = FOURCC_LUT17,
            .action_id       = 1u,
            .long_press_ms   = 0u,
            .label           = "LUT 快捷选择器",
            .default_key_id  = S5_KEY_ID_AF_MODE,
            .default_hold_id = 0u,
            .scope_mask      = S5_KEY_SCOPE_LIVEVIEW,
            .ev_mask         = S5_KEY_EV_PRESS | S5_KEY_EV_REPEAT,
            .priority        = 12,
            .ctx             = 0,
            .on_action       = lut17_on_picker_action,
        };
        s_act_h = api->key_register_action(&act_spec);
    }

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_register) + sizeof(api->key_register)) &&
        api->key_register && api->key_set_active) {
        static const S5KeyHookSpec key_spec = {
            .plugin_fourcc = FOURCC_LUT17,
            .key_id        = S5_KEY_ID_ANY,
            .scope_mask    = S5_KEY_SCOPE_LIVEVIEW,
            .ev_mask       = S5_KEY_EV_PRESS | S5_KEY_EV_REPEAT,
            .priority      = 10,
            .ctx           = 0,
            .on_key        = lut17_on_phys_key,
        };
        s_key_h = api->key_register(&key_spec);
        if (s_key_h != S5_KEY_INVALID_HANDLE)
            (void)api->key_set_active(s_key_h, (s_act_h != S5_KEY_INVALID_HANDLE || s_picker_key != PICKER_KEY_OFF) ? 1 : 0);
    }

    /* picker 打开期间的模态钩子：优先级 40 > 动作注册表(12)，方向键先给 picker，
     * 触屏与其它按键一律吃掉但不收起，只有半按/全按快门（和触发键）能收起。 */
    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, key_register) + sizeof(api->key_register)) &&
        api->key_register && api->key_set_active) {
        static const S5KeyHookSpec modal_spec = {
            .plugin_fourcc = FOURCC_LUT17,
            .key_id        = S5_KEY_ID_ANY,
            .scope_mask    = S5_KEY_SCOPE_LIVEVIEW,
            .ev_mask       = S5_KEY_EV_PRESS | S5_KEY_EV_REPEAT,
            .priority      = 40,
            .ctx           = 0,
            .on_key        = lut17_on_modal_key,
        };
        s_key_modal_h = api->key_register(&modal_spec);
        if (s_key_modal_h != S5_KEY_INVALID_HANDLE)
            (void)api->key_set_active(s_key_modal_h, 1);
    }

    if (api->struct_size >= (uint32_t)(offsetof(S5CoreApi, ui_register_hud) + sizeof(api->ui_register_hud)) &&
        api->ui_register_hud && api->ui_set_hud_visible) {
        S5UiHudSpec hud_spec = {
            .plugin_fourcc = FOURCC_LUT17,
            .name          = "LUT17_HUD",
            .refresh_ms    = 0u,
            .ctx           = 0,
            .on_render     = lut17_hud_render,
            .on_key        = (s_key_h != S5_KEY_INVALID_HANDLE) ? 0 : lut17_hud_on_key,
        };
        s_hud_h = api->ui_register_hud(&hud_spec);
        if (s_hud_h >= 0)
            (void)api->ui_set_hud_visible(s_hud_h, (s_act_h != S5_KEY_INVALID_HANDLE || s_picker_key != PICKER_KEY_OFF) ? 1 : 0);
    }

    /* Attach unified s5_sched periodic timer (0 extra 0x06475E62 hooks!) */
    if (api->sched_add_timer)
        s_hb_timer = api->sched_add_timer(50u, lut17_timer_cb, 0);

    S5_API_LOG(api, "[lut17] initialized (CDU A/B + NEON + 3-Core SMP + PMU Profiler)\n");
    lut17_boot_log("init");
    lut17_diag_note("hooks", (uint32_t)s_key_h, (uint32_t)s_key_modal_h);
    lut17_diag_note("handles", (uint32_t)s_act_h, (uint32_t)s_hud_h);
    return 0;
}

static void lut17_boot_hydrate_cb(void *ctx) {
    (void)ctx;
    if (s_unloading || !s_enabled || !s_catalog_deferred) {
        lut17_boot_log("hydrate-skip");
        return;
    }
    if (!lut17_reconfig_enter()) {
        lut17_boot_log("hydrate-lock");
        return;
    }
    if (!s_unloading && s_enabled && s_catalog_deferred) {
        s_catalog_deferred = 0u;
        scan_sd_luts();
        lut17_restore_active_lut_kv();
        apply_current_mode();
        lut17_sync_photo_state();
        sync_liveview_isp();
        lut17_boot_log("hydrate");
        lut17_lv_recheck_arm();
        if (!s_unloading && s_api && s_api->ui_invalidate &&
            ((s_api->ui_is_open && s_api->ui_is_open()) || s_picker_open))
            s_api->ui_invalidate();
    }
    lut17_reconfig_leave();
}

static void lut17_on_config_ready(const S5PluginCtx *ctx) {
    (void)ctx;
    if (!s_enabled || !s_catalog_deferred || s_unloading) {
        lut17_boot_log("cfg-skip");
        return;
    }
    /* 冷开机（未按任何键、也未经 USB 弹窗）时 uiTSK 心跳还没跑起来，s5_sched 的
     * deferred job 根本不会被执行 —— 实测只有"碰一下相机"后才补上，表现为开机后
     * 徽标和取景 LUT 都不出现。所以这里必须在插件配置线程上同步做掉：此刻核心刚
     * 读完 A:\MODS\LIST.TXT，SD 已经挂好，扫目录 + 恢复当前 LUT 约 37 ms，代价可接受。 */
    lut17_boot_log("cfg-direct");
    lut17_boot_hydrate_cb(0);
}

static void lut17_deinit_v3(const S5PluginCtx *ctx, s5_deinit_reason_t reason) {
    (void)ctx;
    lut17_on_deinit(reason);
}

static const S5PluginDesc g_lut17_desc = {
    .magic           = S5_PLUGIN_DESC_MAGIC,
    .abi_major       = S5_PLUGIN_ABI_MAJOR,
    .name            = "lut17",
    .flags           = S5_PLG_FLAG_NONE,
    .on_register     = lut17_on_register,
    .on_config_ready = lut17_on_config_ready,
    .on_deinit       = lut17_deinit_v3,
};

__attribute__((section(".text.s5_plugin_entry")))
const S5PluginDesc *s5_plugin_entry(void) {
    return &g_lut17_desc;
}
