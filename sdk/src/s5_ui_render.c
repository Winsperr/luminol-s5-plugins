/* Lumix DC-S5 (V2.9) DevKit Pure-Black Minimal OpenVG 1.0.1 / DMP Renderer
 *
 * Strictly follows LUMIX_UI_DESIGN_SPEC.md + Real-Hardware DMP Constraints:
 *   - Pure Black (#000000) via hardware vgClear() (100% opaque coverage even if native
 *     menu left VG_MASKING=0x1130 or VG_SCISSORING=0x1131 active!)
 *   - Solid Panasonic Amber (#F0AD14) highlight (ZERO gradients)
 *   - Native Official Panasonic FDL Vector Font Engine (05_postboot1 @ 0x072A09B7 /
 *     0x072A09F1 / 0x072A09BF + global FDL context @ 0x0B14BF4C):
 *       * ZERO embedded font blob (-536 KB .rodata!) -> S5_DK.BIN shrinks to ~32 KB!
 *       * ZERO 220 KB bitmap glyph cache (-220 KB .bss!) & ZERO intra-frame COVF evictions!
 *       * Full 10 MiB official osdover.bin multi-language vector glyph set (SC/TC/JA/EN)
 *         rendered natively in the same OpenVG eglSwapBuffers pass!
 *   - Complete OpenVG state save/restore (13 scalar/paint states + VG_CLEAR_COLOR + 4 matrices)
 *   - SoftFP-ABI, zero malloc, zero per-frame GPU handle leaks
 */
#include "s5_ui_abi.h"
#include "s5_kv_abi.h"
#include "s5_heap_abi.h"
#include "s5_sdk.h"
#include "common/s5_bits.h"

/* Khronos OpenVG 1.1 / EGL 1.4 hardware-verified constants (0x064DC988 / 0x064C3952) */
#define EGL_SUCCESS            0x3000u
#define EGL_HEIGHT             0x3056u
#define EGL_WIDTH              0x3057u
#define EGL_DRAW               0x3059u
#define EGL_OPENVG_API         0x30A1u

#define VG_MATRIX_MODE         0x1100u
#define VG_FILL_RULE           0x1101u
#define VG_IMAGE_QUALITY       0x1102u
#define VG_RENDERING_QUALITY   0x1103u
#define VG_BLEND_MODE          0x1104u
#define VG_IMAGE_MODE          0x1105u
#define VG_STROKE_LINE_WIDTH   0x1110u
#define VG_STROKE_JOIN_STYLE   0x1112u
#define VG_CLEAR_COLOR         0x1121u
#define VG_MASKING             0x1130u
#define VG_SCISSORING          0x1131u
#define VG_COLOR_TRANSFORM     0x1170u

#define VG_MATRIX_PATH_U2S     0x1400u
#define VG_MATRIX_IMAGE_U2S    0x1401u
#define VG_MATRIX_FILL_P2U     0x1402u
#define VG_MATRIX_STROKE_P2U   0x1403u

#define VG_NON_ZERO            0x1901u
#define VG_RENDERING_BETTER    0x1202u
#define VG_BLEND_SRC_OVER      0x2001u
#define VG_DRAW_IMAGE_NORMAL   0x1F00u
#define VG_IMAGE_QUAL_BETTER   0x0004u

#define VG_STROKE_PATH         1u
#define VG_FILL_PATH           2u

#define VG_PAINT_TYPE          0x1A00u
#define VG_PAINT_COLOR         0x1A01u
#define VG_PAINT_TYPE_COLOR    0x1B00u

#define VG_FMT_SRGBA_8888_PRE  0xC2u

#define SEG_CLOSE              0x00u
#define SEG_MOVE_TO            0x02u
#define SEG_LINE_TO            0x04u
#define SEG_QUAD_TO            0x0Au
#define VG_PATH_DATATYPE_S_16  1u

#define F32_0_0                0x00000000u
#define F32_0_5                0x3F000000u
#define F32_1_0                0x3F800000u
#define F32_NEG_1_0            0xBF800000u
#define F32_NEG_0_5            0xBF000000u
#define F32_1_5                0x3FC00000u
#define F32_2_0                0x40000000u

/* Official Panasonic V2.90 FDL Vector Font Engine (05_postboot1)
 * Verified from 05_postboot1.bin @ 0x07281F14..0x072822F2 & 0x072F52D6:
 *   - 0x0B14BF44: FDL engine handle (0x072A9522), 10 font slots, 384 KiB pool @ 0x0ABC366C
 *   - 0x0B14BF4C: Active mode-1 FDL font context used by 0x072A061C (text_create_path)
 *   - 0x0B14BF50: Active stock font bank ID (0=Base/EN/EU, 1=JA, 2=SC, 3=TC, 4=KR, 5..7=other)
 *   - 0x06F4968C: Stock FDL RTOS semaphore ID (0x00000138)
 *   - Base font (Bank 0): 0x073D7BA4 (0x0005AB81 B, 2,411 glyphs: ASCII + symbols)
 *   - SC font   (Bank 2): [20] osdover NAND 0x4138B4EC (= 0x0F12B4EC + 0x32260000),
 *                         0x000FDAE4 B (21,107 glyphs: 100% Unicode CJK U+4E00..U+9FA5).
 *     Read 512B-sector-aligned from 0x4138B400 (len 0x000FDC00, hdr @ +0xEC) so 0x068098B2
 *     takes its pure aligned multi-sector DMA path with zero unaligned CPU head/tail copies! */
#define S5_FDL_ENGINE_PTR_VA   0x0B14BF44u
#define S5_FDL_CTX8_PTR_VA     0x0B14BF48u
#define S5_FDL_CTX_PTR_VA      0x0B14BF4Cu
#define S5_FDL_BANK_ID_VA      0x0B14BF50u
#define S5_FDL_SEM_ID_VA       0x06F4968Cu
#define S5_FDL_ENTRY_VA        0x072A09B6u
#define S5_FDL_OPEN_ENTRY_VA   0x072A50BAu
#define S5_FDL_CLOSE_ENTRY_VA  0x072A5206u
#define S5_FDL_BANK_SC         2u
#define S5_FDL_BASE_FONT_VA    0x073D7BA4u
#define S5_FDL_BASE_FONT_SIZE  0x0005AB81u
#define S5_FDL_SC_NAND_ALIGN   0x4138B400u
#define S5_FDL_SC_HDR_OFF      0x000000ECu
#define S5_FDL_SC_FONT_SIZE    0x000FDAE4u
#define S5_FDL_SC_READ_SIZE          0x000FDC00u
#define S5_FDL_RTOS_SYSTIM_VA        0x08AB6394u /* Real-HW 1,000 Hz 1 ms monotonic SYSTIM counter */
#define S5_FDL_CLOSE_WAIT_STEP_MS    2u
#define S5_FDL_CLOSE_WAIT_MAX_ITERS  100u        /* 200 ms bounded quiescence wait against init/render */
#define S5_FDL_REOPEN_MAX_FAILS      6u          /* Exponential backoff cap (250ms..8000ms) */
#define S5_FDL_SIZE_MAIN             32u         /* Style 0: Header / list labels & values (real-LCD ergonomics) */
#define S5_FDL_SIZE_SUB              24u         /* Style 1: Sub-captions / toast / paging hints */
#define S5_FDL_SIZE_BIG              40u         /* Style 2: 大号标题（lut17 快捷选择器主名称） */

/* IEEE-754 float32 color constants (passed as uint32_t bit-patterns via softfp OpenVG ABI)
 * Pure neutral charcoal hierarchy (#000000/#141414/#1F1F1F/#282828/#383838) + Panasonic Amber (#FFB316) signal */
static const uint32_t C_BLACK[4]        = { 0x00000000u, 0x00000000u, 0x00000000u, 0x3F800000u }; /* #000000 sunken */
static const uint32_t C_SURF[4]         = { 0x3DA0A0A1u, 0x3DA0A0A1u, 0x3DA0A0A1u, 0x3F800000u }; /* #141414 surface */
static const uint32_t C_SURF_RAISED[4]  = { 0x3DF8F8F9u, 0x3DF8F8F9u, 0x3DF8F8F9u, 0x3F800000u }; /* #1F1F1F raised */
static const uint32_t C_SURF_MUTED[4]   = { 0x3E20A0A1u, 0x3E20A0A1u, 0x3E20A0A1u, 0x3F800000u }; /* #282828 muted */
static const uint32_t C_ZEBRA[4]        = { 0x3DB0B0B1u, 0x3DB0B0B1u, 0x3DB0B0B1u, 0x3F800000u }; /* #161616 even row */
static const uint32_t C_RAIL_FOOTER[4]  = { 0x3D909091u, 0x3D909091u, 0x3D909091u, 0x3F800000u }; /* #121212 rail footer */
static const uint32_t C_LINE[4]         = { 0x3E60E0E1u, 0x3E60E0E1u, 0x3E60E0E1u, 0x3F800000u }; /* #383838 line */
static const uint32_t C_LINE_STRONG[4]  = { 0x3EC4C4C5u, 0x3EC4C4C5u, 0x3EC4C4C5u, 0x3F800000u }; /* #626262 ancestor bar */
static const uint32_t C_HIGHLIGHT[4]    = { 0x3F800000u, 0x3F33B3B4u, 0x3DB0B0B1u, 0x3F800000u }; /* #FFB316 Lumix amber */
static const uint32_t C_DIALOG_SCRIM[4] = { 0x00000000u, 0x00000000u, 0x00000000u, 0x3F3D70A4u }; /* 74% black scrim */
static const uint32_t C_DOT_SAVED[4]    = { 0x00000000u, 0x3F58D8D9u, 0x3EE4E4E5u, 0x3F800000u }; /* #00D872 saved */
static const uint32_t C_DOT_ERR[4]      = { 0x3F77F7F8u, 0x3E808081u, 0x3E808081u, 0x3F800000u }; /* #F74040 no SD */
static const uint32_t C_ARROW_DIM[4]    = { 0x3E78F8F9u, 0x3E78F8F9u, 0x3E78F8F9u, 0x3F800000u }; /* #3E3E3E dim arrow */
static const uint32_t C_ARROW_LIT[4]    = { 0x3F5CDCDDu, 0x3F5CDCDDu, 0x3F5CDCDDu, 0x3F800000u }; /* #DCDCDC lit arrow */
static const uint32_t C_TRACK[4]        = { 0x3E008081u, 0x3E008081u, 0x3E008081u, 0x3F800000u }; /* #202020 scroll track */
static const uint32_t C_THUMB[4]        = { 0x3F0A8A8Bu, 0x3F0A8A8Bu, 0x3F0A8A8Bu, 0x3F800000u }; /* #8A8A8A scroll thumb */
static const uint32_t C_MUTED_ICON[4]   = { 0x3F20A0A1u, 0x3F20A0A1u, 0x3F20A0A1u, 0x3F800000u }; /* #A0A0A0 */
static const uint32_t C_DARK_ICON[4]    = { 0x3DC8C8C9u, 0x3DC8C8C9u, 0x3DC8C8C9u, 0x3F800000u }; /* #191919 */

static volatile uint32_t s_render_busy   = 0u;
static volatile uint32_t s_render_closed = 0u;
static int32_t           s_cur_surf_h = 640;
/* EVF 行加倍（1024x384 视口 / 1024x768 扫描区）：整个 overlay 画在 1024x768 的逻辑空间里，
 * 结束时把 Y 压一半贴到上半个扫描区，屏上比例才和 LCD 一致。0 = 正常，1 = 压一半。 */
static uint8_t           s_ui_anam = 0u;
static int32_t           s_anam_top = 0;   /* 逻辑空间 y=0（顶边）落在设备的第几行 */
static S5UiHandle        s_render_vis_ids[S5_UI_PAGE_MAX_VIS];
static S5UiRailView      s_render_rail;

#ifndef S5_HOST_TEST
/* Dedicated Simplified-Chinese FDL context for non-CN cameras (UK/EU/US/JP/TC/KR/AR).
 * Keeps Panasonic's 0x0D180800 buffer, 0x0B14BF4C handle, 0x0B14BF50 bank, and UTF-16 OSD untouched!
 * All cross-task FDL state is declared volatile and paired with s5_dmb_sy() barriers. */
static uint8_t *volatile s_sc_font_buf                = 0;
static uint32_t          s_sc_desc[2];
static uint32_t          s_base_desc[2];
static volatile uint32_t s_fdl_sc_ctx                 = 0u;
static volatile uint32_t s_fdl_sc_engine              = 0u;
static volatile uint32_t s_fdl_sc_ctx_hdr0            = 0u;
static volatile uint32_t s_fdl_sc_ctx_hdr2            = 0u;
static volatile uint32_t s_fdl_sc_closing             = 0u;
static volatile uint32_t s_fdl_sc_zombie_ctx          = 0u;
static volatile uint32_t s_fdl_sc_zombie_eng          = 0u;
static volatile uint32_t s_fdl_sc_zombie_hdr0         = 0u;
static volatile uint32_t s_fdl_sc_zombie_hdr2         = 0u;
static volatile uint32_t s_fdl_invalidated_ctx        = 0u;
static uint8_t *volatile s_sc_zombie_font_buf         = 0;
static volatile uint8_t  s_sc_load_failed             = 0u;
static volatile uint32_t s_sc_init_busy               = 0u;
static volatile uint32_t s_fdl_draw_busy              = 0u;
static volatile uint32_t s_sc_reopen_fail_cnt         = 0u;
static volatile uint32_t s_sc_reopen_backoff_until_ms = 0u;
static volatile uint32_t s_sc_reopen_skip_calls       = 0u;
static void ui_fdl_close_sc_ctx_for_sleep(void);
#endif

/* Exact integer -> IEEE-754 float32 bit-pattern converter (ZERO VFP/FPU!) */
static uint32_t ui_i32_to_f32(int32_t v) {
    if (v == 0) return 0u;
    uint32_t sign = 0u;
    uint32_t u = (uint32_t)v;
    if (v < 0) {
        sign = 0x80000000u;
        u = (uint32_t)(-v);
    }
    uint32_t lz = (uint32_t)__builtin_clz(u);
    uint32_t exp = 31u - lz;
    uint32_t mant = (exp <= 23u) ? (u << (23u - exp)) : (u >> (exp - 23u));
    return sign | ((exp + 127u) << 23) | (mant & 0x007FFFFFu);
}

static uint32_t ui_u8_to_f32(uint8_t v) {
    if (v == 0u) return 0x00000000u;
    if (v == 255u) return 0x3F800000u;
    uint32_t m = (uint32_t)v;
    int exp = 127 - 1;
    while ((m & 0x80u) == 0u) {
        m <<= 1;
        exp--;
    }
    return ((uint32_t)exp << 23) | ((m & 0x7Fu) << 16);
}

/* 装 PATH_U2S 变换：正常屏 = 单位矩阵；EVF 行加倍 = 纵向 1/2 并贴到上半个扫描区。
 * 调用前 VG_MATRIX_MODE 必须是 PATH_U2S。 */
static void ui_anam_path_matrix(int32_t surf_h) {
    s5_fw_vg_load_identity();
    if (s_ui_anam) {
        int32_t base = s_anam_top - surf_h / 2;   /* A: 768-384=384 ; B: 384-384=0 */
        if (base != 0)
            s5_fw_vg_translate(F32_0_0, ui_i32_to_f32(base));
        s5_fw_vg_scale(F32_1_0, F32_0_5);
    }
}

/* ========================= GPU ASSET LIFECYCLE & ERROR CAPTURE ========================= */

static void ui_reset_gpu_handles(void) {
    g_ui_state.gpu_ready    = 0u;
    g_ui_state.paint_fill   = 0u;
    g_ui_state.paint_stroke = 0u;
    g_ui_state.img_white    = 0u;
    g_ui_state.img_dark     = 0u;
    g_ui_state.img_muted    = 0u;
    g_ui_state.gpu_ctx      = 0u;
    g_ui_state.gpu_dpy      = 0u;
    g_ui_state.gpu_epoch    = 0u;
}

int s5_ui_is_rendering(void) {
    s5_dmb_sy();
    return s_render_busy ? 1 : 0;
}

void s5_ui_on_egl_context_lost(uint32_t dpy, uint32_t ctx, int is_terminate) {
    if (is_terminate) {
        uint32_t old_ctx = g_ui_state.gpu_ctx;
        g_ui_state.egl_terminate_cnt++;
        g_ui_state.egl_epoch++;
        ui_reset_gpu_handles();
#ifndef S5_HOST_TEST
        ui_fdl_close_sc_ctx_for_sleep();
#endif
        s5_ui_diag_event("ETRM", dpy, old_ctx, g_ui_state.visible);
        return;
    }

    g_ui_state.egl_destroy_ctx_cnt++;
    int matched = (g_ui_state.gpu_ready != 0u) &&
                  (ctx == g_ui_state.gpu_ctx || g_ui_state.gpu_ctx == 0u || ctx == 0u);
    if (matched) {
        g_ui_state.egl_epoch++;
        ui_reset_gpu_handles();
    }
    s5_ui_diag_event("EDST", dpy, ctx, (uint32_t)matched);
}

static uint32_t ui_check_vg_err(uint32_t stage, uint32_t ctx, uint32_t surf) {
    uint32_t err = s5_fw_vg_get_error();
    if (err != 0u) {
        g_ui_state.vg_err_cnt++;
        g_ui_state.last_vg_err   = err;
        g_ui_state.last_vg_stage = stage;
        s5_ui_diag_event("VGER", (stage << 16) | (err & 0xFFFFu), ctx, surf);
    }
    return err;
}

static int ui_ensure_gpu_assets(uint32_t dpy, uint32_t cur_ctx) {
    if (g_ui_state.gpu_ready) {
        if (g_ui_state.gpu_ctx == cur_ctx &&
            g_ui_state.gpu_dpy == dpy &&
            g_ui_state.gpu_epoch == g_ui_state.egl_epoch &&
            g_ui_state.paint_fill != 0u &&
            g_ui_state.paint_stroke != 0u) {
            return 1;
        }
        /* Context changed or EGL epoch advanced without our hook clearing handles first */
        s5_ui_diag_event("GCTX", g_ui_state.gpu_ctx, cur_ctx,
                         (g_ui_state.gpu_epoch << 16) | (g_ui_state.egl_epoch & 0xFFFFu));
        ui_reset_gpu_handles();
    }

    uint32_t pf = s5_fw_vg_create_paint();
    uint32_t ps = s5_fw_vg_create_paint();

    if (pf == 0u || ps == 0u) {
        uint32_t vge = ui_check_vg_err(S5_UI_VG_STAGE_INIT, cur_ctx, 0u);
        uint32_t ege = s5_fw_egl_get_error();
        if (ege != EGL_SUCCESS) g_ui_state.last_egl_err = ege;
        if (pf != 0u) s5_fw_vg_destroy_paint(pf);
        if (ps != 0u) s5_fw_vg_destroy_paint(ps);
        ui_reset_gpu_handles();
        s5_ui_diag_event("GERR", (vge << 16) | (ege & 0xFFFFu), (pf << 16) | (ps & 0xFFFFu), 0u);
        return 0;
    }

    g_ui_state.paint_fill   = pf;
    g_ui_state.paint_stroke = ps;
    g_ui_state.img_white    = 0u; /* Native FDL vector font: zero bitmap texture needed! */
    g_ui_state.img_dark     = 0u;
    g_ui_state.img_muted    = 0u;
    g_ui_state.gpu_ctx      = cur_ctx;
    g_ui_state.gpu_dpy      = dpy;
    g_ui_state.gpu_epoch    = g_ui_state.egl_epoch;
    g_ui_state.gpu_ready    = 1u;
    g_ui_state.gpu_reinit_cnt++;
    s5_ui_diag_event("GINI", cur_ctx, (pf << 16) | (ps & 0xFFFFu), 0u);
    return 1;
}

/* ========================= LOW-LEVEL VECTOR PRIMITIVES ========================= */

static void ui_set_solid(uint32_t paint, const uint32_t *rgba) {
    s5_fw_vg_set_param_i(paint, VG_PAINT_TYPE, (int32_t)VG_PAINT_TYPE_COLOR);
    s5_fw_vg_set_param_fv(paint, VG_PAINT_COLOR, 4, rgba);
}

static void ui_draw_rect(int32_t surf_h, int32_t x, int32_t y_top, int32_t w, int32_t h, uint32_t modes) {
    if (w <= 0 || h <= 0) return;
    if (s_ui_anam && h < 2) h = 2;   /* 纵向压一半后 1px 细线只剩 0.5px，会整条消失 */
    int16_t x0 = (int16_t)x, x1 = (int16_t)(x + w);
    int16_t y0 = (int16_t)(surf_h - y_top - h), y1 = (int16_t)(surf_h - y_top);
    static const uint8_t segs[5] = { SEG_MOVE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_CLOSE };
    int16_t coords[8] = { x0, y0,  x1, y0,  x1, y1,  x0, y1 };
    s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0, 5, segs, coords, modes);
}

static void ui_draw_rrect(int32_t surf_h, int32_t x, int32_t y_top, int32_t w, int32_t h,
                          int32_t r, uint32_t modes) {
    if (w <= 0 || h <= 0) return;
    if (s_ui_anam && h < 2) h = 2;
    if (r <= 0) {
        ui_draw_rect(surf_h, x, y_top, w, h, modes);
        return;
    }
    if (r * 2 > w) r = w / 2;
    if (r * 2 > h) r = h / 2;
    int16_t x0 = (int16_t)x, x1 = (int16_t)(x + w);
    int16_t y0 = (int16_t)(surf_h - y_top - h), y1 = (int16_t)(surf_h - y_top);
    int16_t rr = (int16_t)r;
    static const uint8_t segs[10] = {
        SEG_MOVE_TO, SEG_LINE_TO, SEG_QUAD_TO,
        SEG_LINE_TO, SEG_QUAD_TO,
        SEG_LINE_TO, SEG_QUAD_TO,
        SEG_LINE_TO, SEG_QUAD_TO, SEG_CLOSE
    };
    int16_t coords[26] = {
        (int16_t)(x0 + rr), y0,
        (int16_t)(x1 - rr), y0,
        x1, y0,  x1, (int16_t)(y0 + rr),
        x1, (int16_t)(y1 - rr),
        x1, y1,  (int16_t)(x1 - rr), y1,
        (int16_t)(x0 + rr), y1,
        x0, y1,  x0, (int16_t)(y1 - rr),
        x0, (int16_t)(y0 + rr),
        x0, y0,  (int16_t)(x0 + rr), y0,
    };
    s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0, 10, segs, coords, modes);
}

static void ui_fill_solid_rect(int32_t surf_h, int32_t x, int32_t y_top, int32_t w, int32_t h,
                               const uint32_t *col) {
    ui_set_solid(g_ui_state.paint_fill, col);
    ui_draw_rect(surf_h, x, y_top, w, h, VG_FILL_PATH);
}

/* 45-degree chamfered top-right corner (mechanical action / active focus) */
static void ui_fill_cut_tr(int32_t surf_h, int32_t x, int32_t y_top, int32_t w, int32_t h,
                           int32_t cut, const uint32_t *col) {
    if (w <= 0 || h <= 0) return;
    if (cut <= 0) { ui_fill_solid_rect(surf_h, x, y_top, w, h, col); return; }
    if (cut > w) cut = w;
    if (cut > h) cut = h;
    int16_t x0 = (int16_t)x, x1 = (int16_t)(x + w);
    int16_t y0 = (int16_t)(surf_h - y_top - h), y1 = (int16_t)(surf_h - y_top);
    int16_t c  = (int16_t)cut;
    static const uint8_t segs[6] = { SEG_MOVE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_CLOSE };
    int16_t coords[10] = {
        x0, y1,
        (int16_t)(x1 - c), y1,
        x1, (int16_t)(y1 - c),
        x1, y0,
        x0, y0,
    };
    ui_set_solid(g_ui_state.paint_fill, col);
    s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0, 6, segs, coords, VG_FILL_PATH);
}

/* double-slash editorial header prefix (two crisp 17-deg slanted parallelograms) */
static void ui_draw_double_slash(int32_t surf_h, int32_t x, int32_t y_top, int32_t h,
                                 const uint32_t *col) {
    int32_t slant = 7, thick = 4, pitch = 9;
    int16_t y1 = (int16_t)(surf_h - y_top);
    int16_t y0 = (int16_t)(surf_h - (y_top + h));
    static const uint8_t segs[5] = { SEG_MOVE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_CLOSE };
    ui_set_solid(g_ui_state.paint_fill, col);
    for (int32_t i = 0; i < 2; ++i) {
        int32_t bx = x + i * pitch;
        int16_t coords[8] = {
            (int16_t)(bx + slant),         y1,
            (int16_t)(bx + slant + thick), y1,
            (int16_t)(bx + thick),         y0,
            (int16_t)bx,                   y0,
        };
        s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0, 5, segs, coords, VG_FILL_PATH);
    }
}

static void ui_draw_chevron(int32_t surf_h, int32_t cx, int32_t cy_top, const uint32_t *col) {
    ui_set_solid(g_ui_state.paint_stroke, col);
    s5_fw_vg_setf(VG_STROKE_LINE_WIDTH, F32_2_0);
    int16_t y = (int16_t)(surf_h - cy_top);
    static const uint8_t segs[3] = { SEG_MOVE_TO, SEG_LINE_TO, SEG_LINE_TO };
    int16_t coords[6] = {
        (int16_t)(cx - 6), (int16_t)(y + 10),
        (int16_t)(cx + 5), y,
        (int16_t)(cx - 6), (int16_t)(y - 10),
    };
    s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0, 3, segs, coords, VG_STROKE_PATH);
}

static void ui_draw_tri(int32_t surf_h, int32_t cx, int32_t cy_top, int32_t half_w, int32_t half_h,
                        int dir_down, const uint32_t *col) {
    ui_set_solid(g_ui_state.paint_fill, col);
    int16_t y_apex = (int16_t)(surf_h - (dir_down ? (cy_top + half_h) : (cy_top - half_h)));
    int16_t y_base = (int16_t)(surf_h - (dir_down ? (cy_top - half_h) : (cy_top + half_h)));
    static const uint8_t segs[4] = { SEG_MOVE_TO, SEG_LINE_TO, SEG_LINE_TO, SEG_CLOSE };
    int16_t coords[6] = {
        (int16_t)cx,            y_apex,
        (int16_t)(cx - half_w), y_base,
        (int16_t)(cx + half_w), y_base,
    };
    s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0, 4, segs, coords, VG_FILL_PATH);
}

/* ========================= NATIVE OFFICIAL FDL VECTOR FONT ENGINE ========================= */

static uint32_t ui_next_utf8(const uint8_t **pp) {
    const uint8_t *p = *pp;
    uint32_t cp;
    if (p[0] < 0x80u) {
        cp = p[0]; *pp = p + 1;
    } else if ((p[0] & 0xE0u) == 0xC0u && p[1]) {
        cp = ((uint32_t)(p[0] & 0x1Fu) << 6) | (p[1] & 0x3Fu); *pp = p + 2;
    } else if ((p[0] & 0xF0u) == 0xE0u && p[1] && p[2]) {
        cp = ((uint32_t)(p[0] & 0x0Fu) << 12) | ((uint32_t)(p[1] & 0x3Fu) << 6) | (p[2] & 0x3Fu); *pp = p + 3;
    } else if ((p[0] & 0xF8u) == 0xF0u && p[1] && p[2] && p[3]) {
        cp = ((uint32_t)(p[0] & 0x07u) << 18) | ((uint32_t)(p[1] & 0x3Fu) << 12) |
             ((uint32_t)(p[2] & 0x3Fu) << 6) | (p[3] & 0x3Fu);
        *pp = p + 4;
    } else {
        cp = 0x20u; *pp = p + 1;
    }
    return cp;
}

static uint32_t ui_color_rgba(uint32_t color_id) {
    if (color_id == S5_UI_COL_DARK)
        return 0x191919FFu; /* #191919 --ef-on-action */
    if (color_id == S5_UI_COL_MUTED)
        return 0xA8A8A8FFu; /* #A8A8A8 neutral ink-secondary */
    if (color_id == S5_UI_COL_AMBER)
        return 0xFFB316FFu; /* #FFB316 Panasonic System Amber */
    if (color_id == S5_UI_COL_GREEN)
        return 0x00D872FFu; /* #00D872 --ef-success */
    if (color_id == S5_UI_COL_RED)
        return 0xF74040FFu; /* #F74040 --ef-danger */
    if (color_id == S5_UI_COL_CYAN)
        return 0x33E6F2FFu; /* #33E6F2 */
    return 0xFAFAFAFFu;     /* #FAFAFA --ef-ink (dark) */
}

static uint8_t ui_style_px(uint32_t style) {
    if (style == 1u) return S5_FDL_SIZE_SUB;
    if (style == 2u) return S5_FDL_SIZE_BIG;
    return S5_FDL_SIZE_MAIN;
}

/* Exact vertical centering for real DC-S5 FDL vector font:
 * Hardware-measured ink height is (size_px - 1) across FDL sizes (e.g. 26->25, 32->31, 24->23). */
static int32_t ui_text_vcenter(int32_t box_y, int32_t box_h, uint32_t style) {
    int32_t ink_h = (int32_t)ui_style_px(style) - 1;
    return box_y + (box_h - ink_h) / 2;
}

static int ui_fdl_ready(void) {
#ifdef S5_HOST_TEST
    return 0;
#else
    if (*(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA == 0u)
        return 0;
    if (*(const volatile uint16_t *)(uintptr_t)S5_FDL_ENTRY_VA == 0xFFFFu)
        return 0;
    return 1;
#endif
}

#ifndef S5_HOST_TEST
static int ui_fdl_hdr_valid(const uint8_t *p) {
    static const uint8_t k_magic[9] = { 'F', 'D', 'L', ' ', 'F', 'o', 'n', 't', 0u };
    if (!p) return 0;
    for (uint32_t i = 0u; i < 9u; ++i) {
        if (p[i] != k_magic[i]) return 0;
    }
    return 1;
}

static int ui_has_non_ascii(const char *s) {
    if (!s) return 0;
    const uint8_t *p = (const uint8_t *)s;
    while (*p) {
        if (*p >= 0x80u) return 1;
        p++;
    }
    return 0;
}

/* Bounded ARMv7 32-bit LDREX/STREX compare-and-swap.
 * Earlyclobber "=&r" on st guarantees STREX Rd != Rt && Rd != Rn (ARMv7 legal encoding). */
static int ui_atomic_cas_u32(volatile uint32_t *ptr, uint32_t expected, uint32_t desired) {
    uint32_t cur, st;
    s5_dmb_sy();
    for (uint32_t tries = 0u; tries < 64u; ++tries) {
        __asm__ volatile(
            "ldrex %0, [%2]\n\t"
            "cmp   %0, %3\n\t"
            "bne   1f\n\t"
            "strex %1, %4, [%2]\n\t"
            "b     2f\n\t"
            "1:\n\t"
            "clrex\n\t"
            "mov   %1, #1\n\t"
            "2:\n\t"
            : "=&r"(cur), "=&r"(st)
            : "r"(ptr), "r"(expected), "r"(desired)
            : "cc", "memory");
        if (cur != expected)
            return 0;
        if (st == 0u) {
            s5_dmb_sy();
            return 1;
        }
    }
    return 0;
}

static uint32_t ui_fdl_now_ms(void) {
    uint32_t hw = *(const volatile uint32_t *)(uintptr_t)S5_FDL_RTOS_SYSTIM_VA;
    return (hw != 0u) ? hw : g_ui_state.now_ms;
}

static void ui_fdl_reset_reopen_backoff(void) {
    s_sc_reopen_fail_cnt         = 0u;
    s_sc_reopen_backoff_until_ms = 0u;
    s_sc_reopen_skip_calls       = 0u;
    s5_dmb_sy();
}

static void ui_fdl_record_reopen_fail(void) {
    uint32_t cnt = s_sc_reopen_fail_cnt + 1u;
    if (cnt > S5_FDL_REOPEN_MAX_FAILS)
        cnt = S5_FDL_REOPEN_MAX_FAILS;
    s_sc_reopen_fail_cnt = cnt;
    /* Exponential time backoff: 250ms, 500ms, 1000ms, 2000ms, 4000ms, 8000ms */
    uint32_t delay_ms = 125u << cnt;
    uint32_t now = ui_fdl_now_ms();
    if (now != 0u) {
        uint32_t until = now + delay_ms;
        if (until == 0u) until = 1u;
        s_sc_reopen_backoff_until_ms = until;
    } else {
        s_sc_reopen_backoff_until_ms = 0u;
    }
    /* Call-count fallback when SYSTIM/now_ms == 0: skip 16, 32, 64, 128, 256, 512 attempts */
    s_sc_reopen_skip_calls = 8u << cnt;
    s5_dmb_sy();
}

static int ui_fdl_reopen_backoff_active(void) {
    if (s_sc_reopen_fail_cnt == 0u)
        return 0;
    uint32_t now   = ui_fdl_now_ms();
    uint32_t until = s_sc_reopen_backoff_until_ms;
    if (now != 0u && until != 0u)
        return ((int32_t)(now - until) < 0) ? 1 : 0;
    uint32_t rem = s_sc_reopen_skip_calls;
    if (rem > 0u) {
        (void)ui_atomic_cas_u32(&s_sc_reopen_skip_calls, rem, rem - 1u);
        return 1;
    }
    return 0;
}

static int ui_fdl_wait_render_idle(void) {
    for (uint32_t i = 0u; i < S5_FDL_CLOSE_WAIT_MAX_ITERS; ++i) {
        s5_dmb_sy();
        if (s_render_busy == 0u && s_fdl_draw_busy == 0u)
            return 1;
        s5_yield_ms(S5_FDL_CLOSE_WAIT_STEP_MS);
    }
    s5_dmb_sy();
    return (s_render_busy == 0u && s_fdl_draw_busy == 0u) ? 1 : 0;
}

#define S5_FDL_SEM_TIMEOUT_MS 50

static int ui_fdl_sem_lock(uint32_t *out_sem) {
    if (out_sem) *out_sem = 0u;
    uint32_t sem = *(const volatile uint32_t *)(uintptr_t)S5_FDL_SEM_ID_VA;
    if (sem < 1u || sem > 0x7FFEu)
        return 0;
    /* Bounded timed wait (0x0677BAE2) prevents indefinite UI deadlock if stock holds FDL sem */
    if (s5_fw_rtos_twai_sem(sem, S5_FDL_SEM_TIMEOUT_MS) != 0)
        return 0;
    if (out_sem) *out_sem = sem;
    return 1;
}

static void ui_fdl_sem_unlock(uint32_t sem) {
    if (sem >= 1u && sem <= 0x7FFEu)
        (void)s5_fw_rtos_sig_sem(sem);
}

/* Open our dedicated mode-1 SC FDL context against Panasonic's live FDL engine (pure RAM, <0.1ms).
 * Caller MUST hold s_sc_init_busy AND the stock FDL semaphore (0x06F4968C) and ensure s_sc_font_buf != NULL. */
static int ui_fdl_open_sc_ctx_locked(uint32_t engine) {
    uint8_t *font_buf = s_sc_font_buf;
    s5_dmb_sy();
    if (!font_buf || engine == 0u)
        return 0;
    if (*(const volatile uint16_t *)(uintptr_t)S5_FDL_OPEN_ENTRY_VA == 0xFFFFu)
        return 0;
    uint32_t ctx = s5_fw_fdl_open_font_mem(engine, s_sc_desc, 1u, s_base_desc, 0);
    if (ctx == 0u)
        return 0;

    /* Mirror exact stock mode-1 properties (05_postboot1 @ 0x07282054..0x0728206E & 0x07282286..0x072822E2) */
    static const uint8_t k_props[8] = { 0u, 1u, 2u, 4u, 5u, 0x32u, 0x3Cu, 0x2Bu };
    static const uint8_t k_vals[8]  = { 0u, 0x18u, 0x18u, 0u, 0u, 0u, 0u, 1u };
    for (uint32_t i = 0u; i < 8u; ++i)
        (void)s5_fw_fdl_set_prop(ctx, (uint32_t)k_props[i], (uint32_t)k_vals[i], 0u);

    /* Snapshot live FDL context header words (verified at 0x072A5224 / 0x072A523C) and publish
     * s_fdl_sc_engine BEFORE s_fdl_sc_ctx with full barrier so readers observing ctx != 0
     * are guaranteed to observe the matching engine and initialized properties. */
    s_fdl_invalidated_ctx = 0u;
    s_fdl_sc_ctx_hdr0     = ((ctx & 3u) == 0u) ? *(const volatile uint32_t *)(uintptr_t)ctx : 0u;
    s_fdl_sc_ctx_hdr2     = ((ctx & 3u) == 0u) ? *(const volatile uint32_t *)(uintptr_t)(ctx + 8u) : 0u;
    s_fdl_sc_engine       = engine;
    s5_dmb_sy();
    s_fdl_sc_ctx          = ctx;
    s5_dmb_sy();
    return 1;
}

/* Reap deferred zombie FDL context handle and/or 1 MiB font buffer retained after a prior
 * render-busy timeout or wai_sem() failure. Caller MUST hold s_sc_init_busy == 1u. */
static void ui_fdl_reap_zombies_locked(int wait_render) {
    uint32_t zctx = s_fdl_sc_zombie_ctx;
    s5_dmb_sy();
    uint32_t zeng = s_fdl_sc_zombie_eng;
    if (zctx != 0u) {
        uint32_t live_eng  = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
        uint32_t live_ctx8 = *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX8_PTR_VA;
        uint32_t live_ctx1 = *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA;
        uint32_t zhdr0     = s_fdl_sc_zombie_hdr0;
        uint32_t zhdr2     = s_fdl_sc_zombie_hdr2;
        int still_valid = (zeng != 0u && live_eng == zeng &&
                           zctx != live_ctx8 && zctx != live_ctx1 &&
                           (zctx & 3u) == 0u && zhdr0 != 0u &&
                           *(const volatile uint32_t *)(uintptr_t)zctx == zhdr0 &&
                           *(const volatile uint32_t *)(uintptr_t)(zctx + 8u) == zhdr2);
        if (!still_valid) {
            /* Engine was torn down/rebuilt or zctx was already reclaimed by stock FDL_Deinit */
            s_fdl_sc_zombie_ctx  = 0u;
            s_fdl_sc_zombie_eng  = 0u;
            s_fdl_sc_zombie_hdr0 = 0u;
            s_fdl_sc_zombie_hdr2 = 0u;
            s5_dmb_sy();
        } else {
            int idle = wait_render ? ui_fdl_wait_render_idle()
                                   : (s_render_busy == 0u && s_fdl_draw_busy == 0u);
            if (idle && *(const volatile uint16_t *)(uintptr_t)S5_FDL_CLOSE_ENTRY_VA != 0xFFFFu) {
                uint32_t sem = 0u;
                if (ui_fdl_sem_lock(&sem)) {
                    if (*(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA == zeng &&
                        zctx != *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX8_PTR_VA &&
                        zctx != *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA &&
                        *(const volatile uint32_t *)(uintptr_t)zctx == zhdr0 &&
                        *(const volatile uint32_t *)(uintptr_t)(zctx + 8u) == zhdr2) {
                        (void)s5_fw_fdl_close_font(zctx);
                        s5_ui_diag_event("FDLZ", zeng, zctx, 1u);
                    }
                    ui_fdl_sem_unlock(sem);
                    s_fdl_sc_zombie_ctx  = 0u;
                    s_fdl_sc_zombie_eng  = 0u;
                    s_fdl_sc_zombie_hdr0 = 0u;
                    s_fdl_sc_zombie_hdr2 = 0u;
                    s5_dmb_sy();
                }
            }
        }
    }

    uint8_t *zbuf = s_sc_zombie_font_buf;
    s5_dmb_sy();
    uint32_t inv_ctx = s_fdl_invalidated_ctx;
    int inv_in_slot = (inv_ctx != 0u &&
                       *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA == inv_ctx);
    if (zbuf != 0 && s_fdl_sc_ctx == 0u && s_fdl_sc_zombie_ctx == 0u && !inv_in_slot) {
        int idle = wait_render ? ui_fdl_wait_render_idle()
                               : (s_render_busy == 0u && s_fdl_draw_busy == 0u);
        if (idle) {
            s_sc_zombie_font_buf = 0;
            s5_dmb_sy();
            s5_heap_free(zbuf);
            s5_ui_diag_event("FDLZ", (uint32_t)(uintptr_t)zbuf, 0u, 2u);
        }
    }
}

/* Free s_sc_font_buf safely; caller MUST hold s_sc_init_busy == 1 and have s_fdl_sc_ctx == 0.
 * If render is still busy after bounded wait (or a zombie/invalidated ctx still references it),
 * retain pointer in s_sc_zombie_font_buf for deferred cleanup so the 1 MiB buffer never leaks. */
static void ui_fdl_free_font_buf_locked(void) {
    uint8_t *buf = s_sc_font_buf;
    if (!buf)
        return;
    s_sc_font_buf = 0;
    s_sc_desc[0]  = 0u;
    s_sc_desc[1]  = 0u;
    s5_dmb_sy();
    uint32_t inv_ctx = s_fdl_invalidated_ctx;
    int inv_in_slot = (inv_ctx != 0u &&
                       *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA == inv_ctx);
    if (s_fdl_sc_zombie_ctx == 0u && !inv_in_slot && ui_fdl_wait_render_idle()) {
        s5_heap_free(buf);
    } else {
        s_sc_zombie_font_buf = buf;
        s5_dmb_sy();
        s5_ui_diag_event("FDLT", 3u, (uint32_t)(uintptr_t)buf, 0u);
    }
}

/* Concurrency-safe close of s_fdl_sc_ctx (used by eglTerminate AND bank==2 SC language switch).
 * Serializes against BOTH s_sc_init_busy and s_render_busy/s_fdl_draw_busy with bounded waits.
 * On render-busy timeout or wai_sem() failure, retains the handle in s_fdl_sc_zombie_ctx for
 * deferred cleanup (zero handle leak and zero use-after-free). */
static void ui_fdl_close_sc_ctx_for_sleep(void) {
    /* 1. Serialize against in-flight init/reopen via bounded wait on s_sc_init_busy */
    int got_init_lock = 0;
    for (uint32_t i = 0u; i < S5_FDL_CLOSE_WAIT_MAX_ITERS; ++i) {
        if (__sync_lock_test_and_set(&s_sc_init_busy, 1u) == 0u) {
            got_init_lock = 1;
            break;
        }
        s5_yield_ms(S5_FDL_CLOSE_WAIT_STEP_MS);
    }
    if (!got_init_lock) {
        /* s_fdl_sc_ctx remains intact for next close / heartbeat cleanup */
        s5_ui_diag_event("FDLT", 1u, s_sc_init_busy, s_render_busy);
        return;
    }
    s5_dmb_sy();

    /* Reap any prior deferred zombie before closing the active context */
    ui_fdl_reap_zombies_locked(1);

    /* 2. Block new renders from grabbing s_fdl_sc_ctx via s_fdl_sc_closing WITHOUT discarding
     *    the handle yet (allows an in-flight draw to invalidate s_fdl_sc_ctx if stock closed it!). */
    uint32_t ctx = s_fdl_sc_ctx;
    s5_dmb_sy();
    uint32_t eng  = s_fdl_sc_engine;
    uint32_t hdr0 = s_fdl_sc_ctx_hdr0;
    uint32_t hdr2 = s_fdl_sc_ctx_hdr2;
    ui_fdl_reset_reopen_backoff();

    if (ctx == 0u) {
        s_fdl_sc_engine   = 0u;
        s_fdl_sc_ctx_hdr0 = 0u;
        s_fdl_sc_ctx_hdr2 = 0u;
        s5_dmb_sy();
        __sync_lock_release(&s_sc_init_busy);
        return;
    }

    s_fdl_sc_closing = 1u;
    s5_dmb_sy();

    /* 3. Drain any active render / FDL text draw BEFORE closing ctx (deadlock-free:
     *    render only uses non-blocking TAS on s_sc_init_busy and we do not hold sem yet) */
    int idle = ui_fdl_wait_render_idle();

    /* Re-read s_fdl_sc_ctx after draining: an in-flight draw may have detected stock closing it! */
    ctx = s_fdl_sc_ctx;
    s5_dmb_sy();

    if (ctx == 0u) {
        s_fdl_sc_engine   = 0u;
        s_fdl_sc_ctx_hdr0 = 0u;
        s_fdl_sc_ctx_hdr2 = 0u;
        s_fdl_sc_closing  = 0u;
        s5_dmb_sy();
        __sync_lock_release(&s_sc_init_busy);
        return;
    }

    if (!idle) {
        /* Atomically claim ctx from s_fdl_sc_ctx (CAS ctx -> 0) BEFORE publishing it as a zombie!
         * Paired with Dekker check against s_fdl_invalidated_ctx so an in-flight draw that saw
         * stock close ctx can NEVER have its invalidated handle republished into s_fdl_sc_zombie_ctx! */
        if (ui_atomic_cas_u32(&s_fdl_sc_ctx, ctx, 0u)) {
            s_fdl_sc_engine      = 0u;
            s_fdl_sc_ctx_hdr0    = 0u;
            s_fdl_sc_ctx_hdr2    = 0u;
            s_fdl_sc_zombie_eng  = eng;
            s_fdl_sc_zombie_hdr0 = hdr0;
            s_fdl_sc_zombie_hdr2 = hdr2;
            s5_dmb_sy();
            s_fdl_sc_zombie_ctx  = ctx;
            s5_dmb_sy();
            if (s_fdl_invalidated_ctx == ctx) {
                if (ui_atomic_cas_u32(&s_fdl_sc_zombie_ctx, ctx, 0u)) {
                    s_fdl_sc_zombie_eng  = 0u;
                    s_fdl_sc_zombie_hdr0 = 0u;
                    s_fdl_sc_zombie_hdr2 = 0u;
                }
            }
        }
        s_fdl_sc_closing = 0u;
        s5_ui_diag_event("FDLT", 2u, ctx, eng);
        s5_dmb_sy();
        __sync_lock_release(&s_sc_init_busy);
        return;
    }

    /* 4. Render is idle: atomically claim s_fdl_sc_ctx and close if still valid & not invalidated */
    int claimed = ui_atomic_cas_u32(&s_fdl_sc_ctx, ctx, 0u);
    s_fdl_sc_engine   = 0u;
    s_fdl_sc_ctx_hdr0 = 0u;
    s_fdl_sc_ctx_hdr2 = 0u;
    s5_dmb_sy();

    if (claimed && s_fdl_invalidated_ctx != ctx && eng != 0u &&
        *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA == eng &&
        *(const volatile uint16_t *)(uintptr_t)S5_FDL_CLOSE_ENTRY_VA != 0xFFFFu) {
        uint32_t sem = 0u;
        if (ui_fdl_sem_lock(&sem)) {
            if (*(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA == eng) {
                (void)s5_fw_fdl_close_font(ctx);
                s5_ui_diag_event("FDLC", eng, ctx, *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA);
            }
            ui_fdl_sem_unlock(sem);
        } else {
            /* wai_sem() failed: never call sig_sem() or close unlocked; retain handle for deferred reap! */
            s_fdl_sc_zombie_eng  = eng;
            s_fdl_sc_zombie_hdr0 = hdr0;
            s_fdl_sc_zombie_hdr2 = hdr2;
            s5_dmb_sy();
            s_fdl_sc_zombie_ctx  = ctx;
            s5_dmb_sy();
            s5_ui_diag_event("FDLS", 1u, eng, ctx);
        }
    }

    s_fdl_sc_closing = 0u;
    s5_dmb_sy();
    __sync_lock_release(&s_sc_init_busy);
    /* Keep s_sc_font_buf resident in s5_heap so wake-from-sleep reopens in <0.1ms with 0 NAND I/O! */
}
#endif

/* Ensure Panasonic's built-in 21,107-glyph Simplified Chinese FDL font ([20] osdover NAND) is ready
 * on non-CN cameras (UK/EU/US/JP/TC/KR/AR). MUST be called OUTSIDE eglSwapBuffers! */
void s5_ui_ensure_cjk_font(void) {
#ifndef S5_HOST_TEST
    if (*(const volatile uint16_t *)(uintptr_t)S5_FDL_ENTRY_VA == 0xFFFFu)
        return;

    /* Opportunistic deferred cleanup for any zombie handle/font buffer retained after prior timeout/sem fail */
    s5_dmb_sy();
    if (s_fdl_sc_zombie_ctx != 0u || s_sc_zombie_font_buf != 0) {
        if (__sync_lock_test_and_set(&s_sc_init_busy, 1u) == 0u) {
            s5_dmb_sy();
            ui_fdl_reap_zombies_locked(1);
            s5_dmb_sy();
            __sync_lock_release(&s_sc_init_busy);
        }
    }

    uint32_t engine    = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
    uint32_t stock_ctx = *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA;
    if (engine == 0u || stock_ctx == 0u)
        return;
    uint32_t bank = *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA;
    if (bank == S5_FDL_BANK_SC) {
        /* Stock camera uses Simplified Chinese Bank 2:
         * if an extra SC ctx was opened earlier (e.g. EN -> SC switch), close it to return the FDL pool slot! */
        s5_dmb_sy();
        if (s_fdl_sc_ctx != 0u || s_sc_init_busy != 0u)
            ui_fdl_close_sc_ctx_for_sleep();
        return;
    }
    if (s_sc_load_failed != 0u)
        return;

    /* Snapshot volatile FDL state once with acquire barrier (ctx -> dmb -> engine) */
    uint32_t snap_ctx = s_fdl_sc_ctx;
    s5_dmb_sy();
    uint32_t snap_eng = s_fdl_sc_engine;
    if (snap_ctx != 0u && snap_eng == engine)
        return;

    /* Respect reopen backoff when font buffer is already resident (e.g. post-sleep wake) */
    uint8_t *snap_buf = s_sc_font_buf;
    s5_dmb_sy();
    if (snap_buf != 0 && ui_fdl_reopen_backoff_active())
        return;

    if (__sync_lock_test_and_set(&s_sc_init_busy, 1u) != 0u)
        return;
    s5_dmb_sy();

    /* Reap any pending zombie before allocating a new buffer or opening a new FDL slot */
    ui_fdl_reap_zombies_locked(1);
    if (s_fdl_sc_zombie_ctx != 0u || s_sc_zombie_font_buf != 0 ||
        s_sc_load_failed != 0u ||
        *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA == S5_FDL_BANK_SC) {
        s5_dmb_sy();
        __sync_lock_release(&s_sc_init_busy);
        return;
    }

    /* Step 1: One-time sector-aligned NAND DMA read of [20] osdover SC FDL font into Core-owned s5_heap */
    int newly_alloc = 0;
    uint8_t *font_buf = s_sc_font_buf;
    s5_dmb_sy();
    if (!font_buf) {
        if (!ui_fdl_hdr_valid((const uint8_t *)(uintptr_t)S5_FDL_BASE_FONT_VA)) {
            s5_dmb_sy();
            __sync_lock_release(&s_sc_init_busy);
            return;
        }
        /* Core owner (-1) prevents a failing plugin init calling s5_heap_free_owner() from freeing this! */
        uint8_t *buf = (uint8_t *)s5_heap_alloc_for_owner(S5_FDL_SC_READ_SIZE, 64u, -1);
        if (!buf) {
            s5_dmb_sy();
            __sync_lock_release(&s_sc_init_busy);
            return;
        }
        s5_dcache_clean_inv((uint32_t)(uintptr_t)buf, S5_FDL_SC_READ_SIZE);
        int32_t rc = s5_fw_nand_read_cached(S5_FDL_SC_NAND_ALIGN, buf, S5_FDL_SC_READ_SIZE);
        s5_dcache_inval((uint32_t)(uintptr_t)buf, S5_FDL_SC_READ_SIZE);
        if (rc != 0 || !ui_fdl_hdr_valid(buf + S5_FDL_SC_HDR_OFF)) {
            s5_heap_free(buf);
            s_sc_load_failed = 1u;
            s5_ui_diag_event("FDLE", (uint32_t)rc, bank, engine);
            s5_dmb_sy();
            __sync_lock_release(&s_sc_init_busy);
            return;
        }
        s_sc_desc[0]   = (uint32_t)(uintptr_t)(buf + S5_FDL_SC_HDR_OFF);
        s_sc_desc[1]   = S5_FDL_SC_FONT_SIZE;
        s_base_desc[0] = S5_FDL_BASE_FONT_VA;
        s_base_desc[1] = S5_FDL_BASE_FONT_SIZE;
        s5_dmb_sy();
        s_sc_font_buf  = buf;
        s5_dmb_sy();
        newly_alloc    = 1;
    }

    /* Step 2: Open dedicated mode-1 SC context against current FDL engine (re-opens cleanly after sleep!) */
    uint32_t cur_ctx = s_fdl_sc_ctx;
    s5_dmb_sy();
    uint32_t cur_eng = s_fdl_sc_engine;
    uint32_t cur_fw_eng = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
    if (cur_fw_eng != 0u && (cur_ctx == 0u || cur_eng != cur_fw_eng)) {
        s_fdl_sc_ctx      = 0u;
        s5_dmb_sy();
        s_fdl_sc_engine   = 0u;
        s_fdl_sc_ctx_hdr0 = 0u;
        s_fdl_sc_ctx_hdr2 = 0u;
        s5_dmb_sy();

        uint32_t sem = 0u;
        if (!ui_fdl_sem_lock(&sem)) {
            /* wai_sem() failed: abort cleanly and NEVER call sig_sem()! */
            s5_ui_diag_event("FDLS", 2u, cur_fw_eng, bank);
            if (newly_alloc)
                ui_fdl_free_font_buf_locked();
            else
                ui_fdl_record_reopen_fail();
        } else {
            uint32_t live_eng  = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
            uint32_t live_bank = *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA;
            int ok = (live_eng != 0u && live_bank != S5_FDL_BANK_SC)
                ? ui_fdl_open_sc_ctx_locked(live_eng) : 0;
            uint32_t opened_ctx = s_fdl_sc_ctx;
            ui_fdl_sem_unlock(sem);

            if (ok) {
                ui_fdl_reset_reopen_backoff();
                s5_ui_diag_event("FDLO", live_eng, opened_ctx, live_bank);
            } else if (live_eng != 0u && live_bank != S5_FDL_BANK_SC) {
                if (newly_alloc) {
                    /* Initial Step 2 open failed after allocating 1 MiB font buffer: free it immediately! */
                    ui_fdl_free_font_buf_locked();
                    s_sc_load_failed = 1u;
                } else {
                    ui_fdl_record_reopen_fail();
                    if (s_sc_reopen_fail_cnt >= S5_FDL_REOPEN_MAX_FAILS) {
                        ui_fdl_free_font_buf_locked();
                        s_sc_load_failed = 1u;
                    }
                }
                s5_ui_diag_event("FDLF", live_eng, live_bank, (uint32_t)newly_alloc);
            } else if (newly_alloc && live_bank == S5_FDL_BANK_SC) {
                ui_fdl_free_font_buf_locked();
            }
        }
    }

    s5_dmb_sy();
    __sync_lock_release(&s_sc_init_busy);
#endif
}

void s5_ui_render_reset(void) {
    s_render_closed = 0u;
    s5_dmb_sy();
}

/* Pure-RAM teardown for dram_sleep (0x0644F9BE): ZERO RTOS semaphore, ZERO NAND I/O, ZERO FDL calls! */
void s5_ui_render_shutdown(void) {
    s_render_closed = 1u;
    s5_dmb_sy();
#ifndef S5_HOST_TEST
    s_fdl_sc_ctx                 = 0u;
    s_fdl_sc_engine              = 0u;
    s_fdl_sc_ctx_hdr0            = 0u;
    s_fdl_sc_ctx_hdr2            = 0u;
    s_fdl_sc_closing             = 0u;
    s_fdl_sc_zombie_ctx          = 0u;
    s_fdl_sc_zombie_eng          = 0u;
    s_fdl_sc_zombie_hdr0         = 0u;
    s_fdl_sc_zombie_hdr2         = 0u;
    s_fdl_invalidated_ctx        = 0u;
    s_sc_zombie_font_buf         = 0;
    s_sc_font_buf                = 0;
    s_sc_load_failed             = 0u;
    s_sc_init_busy               = 0u;
    s_fdl_draw_busy              = 0u;
    s_sc_reopen_fail_cnt         = 0u;
    s_sc_reopen_backoff_until_ms = 0u;
    s_sc_reopen_skip_calls       = 0u;
    s5_dmb_sy();
#endif
}

/* Pure-integer proportional advance table for ASCII 0x20..0x7E in 1/32 em units */
static const uint8_t s_ascii_w32[95] = {
    10, 10, 13, 20, 19, 27, 23,  8, 12, 12, 16, 20, 10, 12, 10, 13, /* 0x20..0x2F: space..slash */
    19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 10, 10, 20, 20, 20, 18, /* 0x30..0x3F: 0-9 : ; < = > ? */
    29, 22, 22, 22, 23, 20, 19, 24, 23, 10, 17, 22, 19, 27, 23, 25, /* 0x40..0x4F: @ A-O */
    21, 25, 22, 21, 20, 23, 21, 29, 21, 20, 20, 12, 13, 12, 18, 18, /* 0x50..0x5F: P-Z [ \ ] ^ _ */
    11, 18, 19, 17, 19, 18, 12, 19, 19,  9,  9, 18,  9, 28, 19, 19, /* 0x60..0x6F: ` a-o */
    19, 19, 13, 16, 12, 19, 17, 25, 17, 17, 16, 13, 10, 13, 20      /* 0x70..0x7E: p-z { | } ~ */
};

static int32_t ui_char_width_px(uint32_t style, uint32_t cp) {
    int32_t sz = (int32_t)ui_style_px(style);
    if (cp >= 0x20u && cp <= 0x7Eu)
        return ((int32_t)s_ascii_w32[cp - 0x20u] * sz + 16) >> 5;
    if (cp >= 0x2E80u)
        return sz; /* Fullwidth CJK Hanzi / punctuation */
    return (sz * 18 + 16) >> 5;
}

static int32_t ui_measure_text_span(uint8_t style, const char *s, const char *end) {
    if (!s) return 0;
    const uint8_t *p = (const uint8_t *)s;
    const uint8_t *e = (const uint8_t *)end;
    int32_t cx = 0;
    while (*p && (!e || p < e)) {
        uint32_t cp = ui_next_utf8(&p);
        cx += ui_char_width_px((uint32_t)style, cp);
    }
    return cx;
}

int32_t s5_ui_gfx_measure_text(uint8_t style, const char *s) {
    return ui_measure_text_span(style, s, 0);
}

static void ui_draw_fdl_str(int32_t surf_h, uint32_t color_id, uint32_t style,
                            int32_t x, int32_t y_top, const char *utf8) {
    if (!utf8 || !utf8[0] || !ui_fdl_ready())
        return;

    uint8_t sz = ui_style_px(style);
    uint8_t desc[12] = { sz, sz, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };
#ifndef S5_HOST_TEST
    volatile uint32_t *const ctx_slot = (volatile uint32_t *)(uintptr_t)S5_FDL_CTX_PTR_VA;
    uint32_t orig_ctx    = 0u;
    uint32_t orig_ctx8   = 0u;
    uint32_t used_sc_ctx = 0u;
    uint32_t used_eng    = 0u;
    uint32_t used_bank   = 0u;
    int swapped = 0;
    int draw_counted = 0;

    if (ui_has_non_ascii(utf8)) {
        /* Mark FDL draw active + full barrier BEFORE checking s_fdl_sc_closing / snapshotting
         * s_fdl_sc_ctx so ui_fdl_close_sc_ctx_for_sleep() cannot close sc_ctx underneath us! */
        s5_atomic_fetch_add_u32(&s_fdl_draw_busy, 1u);
        s5_dmb_sy();
        draw_counted = 1;

        uint32_t eng  = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
        uint32_t bank = *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA;
        if (eng != 0u && bank != S5_FDL_BANK_SC && s_fdl_sc_closing == 0u) {
            /* Snapshot volatile FDL state once with acquire barrier (ctx -> dmb -> engine) */
            uint32_t sc_ctx = s_fdl_sc_ctx;
            s5_dmb_sy();
            uint32_t sc_eng = s_fdl_sc_engine;
            uint8_t *font_buf = s_sc_font_buf;
            uint8_t  load_failed = s_sc_load_failed;

            /* Pure-RAM instant reopen if camera woke from sleep with s_sc_font_buf still resident;
             * gated by exponential backoff so failures never hammer eglSwapBuffers every frame. */
            if ((sc_ctx == 0u || sc_eng != eng) &&
                font_buf != 0 && load_failed == 0u &&
                !ui_fdl_reopen_backoff_active()) {
                if (__sync_lock_test_and_set(&s_sc_init_busy, 1u) == 0u) {
                    s5_dmb_sy();
                    /* Non-blocking zombie check: discards stale post-FDL_Deinit zombies on wake,
                     * while refusing to open a duplicate slot if a live zombie awaits heartbeat reap. */
                    ui_fdl_reap_zombies_locked(0);
                    uint32_t re_ctx = s_fdl_sc_ctx;
                    s5_dmb_sy();
                    uint32_t re_eng = s_fdl_sc_engine;
                    uint8_t *re_buf = s_sc_font_buf;
                    if (s_fdl_sc_zombie_ctx == 0u && s_fdl_sc_closing == 0u &&
                        (re_ctx == 0u || re_eng != eng) &&
                        re_buf != 0 && s_sc_load_failed == 0u) {
                        s_fdl_sc_ctx      = 0u;
                        s5_dmb_sy();
                        s_fdl_sc_engine   = 0u;
                        s_fdl_sc_ctx_hdr0 = 0u;
                        s_fdl_sc_ctx_hdr2 = 0u;
                        s5_dmb_sy();
                        uint32_t sem = 0u;
                        if (ui_fdl_sem_lock(&sem)) {
                            uint32_t live_eng  = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
                            uint32_t live_bank = *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA;
                            if (live_eng != 0u && live_bank != S5_FDL_BANK_SC) {
                                if (ui_fdl_open_sc_ctx_locked(live_eng)) {
                                    ui_fdl_reset_reopen_backoff();
                                } else {
                                    ui_fdl_record_reopen_fail();
                                    s5_ui_diag_event("FDLR", live_eng, s_sc_reopen_fail_cnt, live_bank);
                                }
                            }
                            ui_fdl_sem_unlock(sem);
                        } else {
                            ui_fdl_record_reopen_fail();
                            s5_ui_diag_event("FDLS", 3u, eng, bank);
                        }
                    }
                    s5_dmb_sy();
                    __sync_lock_release(&s_sc_init_busy);

                    /* Refresh snapshot after reopen attempt */
                    sc_ctx = s_fdl_sc_ctx;
                    s5_dmb_sy();
                    sc_eng = s_fdl_sc_engine;
                }
            }

            if (s_fdl_sc_closing == 0u && sc_ctx != 0u && sc_eng == eng) {
                /* Serialize snapshot of (engine, ctx8, bank, ctx1) + swap against stock
                 * FDL_SelectFontBank() / FDL_Deinit() via FDL sem 0x138 (released BEFORE
                 * calling s5_fw_text_create_path() so zero self-deadlock!). */
                uint32_t swap_sem = 0u;
                if (ui_fdl_sem_lock(&swap_sem)) {
                    uint32_t live_eng  = *(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA;
                    uint32_t live_bank = *(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA;
                    uint32_t live_ctx8 = *(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX8_PTR_VA;
                    uint32_t cur       = *ctx_slot;
                    int bail_null = (cur == 0u);
                    if (!bail_null && live_eng == eng && live_bank == bank &&
                        live_bank != S5_FDL_BANK_SC && cur != sc_ctx &&
                        s_fdl_sc_closing == 0u && s_fdl_sc_ctx == sc_ctx) {
                        if (ui_atomic_cas_u32(ctx_slot, cur, sc_ctx)) {
                            orig_ctx    = cur;
                            orig_ctx8   = live_ctx8;
                            used_sc_ctx = sc_ctx;
                            used_eng    = live_eng;
                            used_bank   = live_bank;
                            swapped     = 1;
                        }
                    }
                    ui_fdl_sem_unlock(swap_sem);
                    if (bail_null) {
                        s5_dmb_sy();
                        s5_atomic_fetch_add_u32(&s_fdl_draw_busy, 0xFFFFFFFFu);
                        return;
                    }
                }
            }
        }
    }
#endif
    uint32_t path = s5_fw_text_create_path(desc, utf8);
#ifndef S5_HOST_TEST
    if (swapped && orig_ctx != 0u) {
        /* Acquire FDL sem 0x138 (already released by s5_fw_text_create_path() -> zero deadlock!)
         * to make stock_changed check + 0x0B14BF4C CAS restore atomic with respect to stock
         * FDL_SelectFontBank() / FDL_Deinit(). If wai_sem() fails (sem_ok == 0), NEVER run an
         * unlocked CAS restore (would reopen the ABA window) and NEVER call sig_sem() — invalidate
         * used_sc_ctx cleanly instead! */
        uint32_t rest_sem = 0u;
        int sem_ok = ui_fdl_sem_lock(&rest_sem);
        int stock_changed = 0;
        int cas_ok = 0;
        if (sem_ok) {
            s5_dmb_sy();
            stock_changed =
                (*(const volatile uint32_t *)(uintptr_t)S5_FDL_ENGINE_PTR_VA != used_eng) ||
                (*(const volatile uint32_t *)(uintptr_t)S5_FDL_CTX8_PTR_VA   != orig_ctx8) ||
                (*(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA    != used_bank);
            if (!stock_changed) {
                cas_ok = ui_atomic_cas_u32(ctx_slot, used_sc_ctx, orig_ctx);
            }
            ui_fdl_sem_unlock(rest_sem);
        }
        if (!sem_ok || stock_changed || !cas_ok) {
            /* Record invalidation BEFORE CAS-clearing active & zombie slots (Dekker-paired with
             * ui_fdl_close_sc_ctx_for_sleep() so an invalidated handle can NEVER be republished
             * as a zombie, reused (UAF), or double-closed!). */
            s_fdl_invalidated_ctx = used_sc_ctx;
            s5_dmb_sy();
            if (ui_atomic_cas_u32(&s_fdl_sc_ctx, used_sc_ctx, 0u)) {
                (void)ui_atomic_cas_u32(&s_fdl_sc_engine, used_eng, 0u);
            }
            if (ui_atomic_cas_u32(&s_fdl_sc_zombie_ctx, used_sc_ctx, 0u)) {
                (void)ui_atomic_cas_u32(&s_fdl_sc_zombie_eng, used_eng, 0u);
            }
            uint32_t reason = !sem_ok ? 3u : (stock_changed ? 1u : 2u);
            s5_ui_diag_event("FDLI", used_sc_ctx, *ctx_slot,
                             (*(const volatile uint32_t *)(uintptr_t)S5_FDL_BANK_ID_VA << 16) |
                             reason);
        }
    }
    if (draw_counted) {
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_fdl_draw_busy, 0xFFFFFFFFu);
    }
#endif
    if (path == 0u)
        return;

    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_PATH_U2S);
    s5_fw_vg_load_identity();
    if (s_ui_anam) {
        /* EVF 行加倍：字高只占一半设备行，屏上逐行翻倍后恢复成 32px 的观感 */
        s5_fw_vg_translate(ui_i32_to_f32(x), ui_i32_to_f32(s_anam_top));
        s5_fw_vg_scale(F32_1_0, F32_NEG_0_5);
        s5_fw_vg_translate(F32_0_0, ui_i32_to_f32(y_top));
    } else {
        s5_fw_vg_translate(ui_i32_to_f32(x), ui_i32_to_f32(surf_h - y_top));
        s5_fw_vg_scale(F32_1_0, F32_NEG_1_0);
    }
    (void)s5_fw_text_draw_path(desc, path, ui_color_rgba(color_id));
    s5_fw_text_release_path(path);

    /* Restore identity path matrix & our persistent fill/stroke paints (0x072A09F0 destroys its temp paint!) */
    ui_anam_path_matrix(surf_h);
    s5_fw_vg_set_paint(g_ui_state.paint_fill, VG_FILL_PATH);
    s5_fw_vg_set_paint(g_ui_state.paint_stroke, VG_STROKE_PATH);
}

static void ui_draw_text_col(int32_t surf_h, uint32_t color_id, uint32_t style,
                             int32_t x, int32_t y_top, const char *s) {
    ui_draw_fdl_str(surf_h, color_id, style, x, y_top, s);
}

/* Overflow-safe UTF-8 text drawer: guarantees text stays inside [x, x + max_w].
 * Automatically truncates at a valid UTF-8 codepoint boundary with "..." in a single FDL draw! */
static void ui_draw_text_fit(int32_t surf_h, uint32_t color_id, uint32_t style,
                             int32_t x, int32_t y_top, int32_t max_w, int align_right, const char *s) {
    if (!s || !s[0] || max_w <= 0) return;
    int32_t full_w = ui_measure_text_span((uint8_t)style, s, 0);
    if (full_w <= max_w) {
        int32_t draw_x = align_right ? (x + max_w - full_w) : x;
        ui_draw_fdl_str(surf_h, color_id, style, draw_x, y_top, s);
        return;
    }

    int32_t ell_w = ui_measure_text_span((uint8_t)style, "...", 0);
    if (ell_w > max_w) return;

    int32_t budget = max_w - ell_w;
    char tmp[128];
    const uint8_t *p = (const uint8_t *)s;
    const char *cut = s;
    int32_t cx = 0;
    while (*p) {
        const uint8_t *prev = p;
        uint32_t cp = ui_next_utf8(&p);
        int32_t adv = ui_char_width_px(style, cp);
        if (cx + adv > budget || (uint32_t)((const char *)p - s) > sizeof(tmp) - 4u) {
            cut = (const char *)prev;
            break;
        }
        cx += adv;
        cut = (const char *)p;
    }

    uint32_t n = 0u;
    const char *sp = s;
    while (sp < cut && n + 4u < sizeof(tmp))
        tmp[n++] = *sp++;
    tmp[n++] = '.';
    tmp[n++] = '.';
    tmp[n++] = '.';
    tmp[n]   = '\0';

    int32_t drawn_w = cx + ell_w;
    int32_t draw_x = align_right ? (x + max_w - drawn_w) : x;
    if (draw_x < x) draw_x = x;
    ui_draw_fdl_str(surf_h, color_id, style, draw_x, y_top, tmp);
}

/* Public HUD-friendly OpenVG helpers (exposed via S5CoreApi) */
void s5_ui_gfx_fill_rrect(int32_t x, int32_t y, int32_t w, int32_t h, int32_t r, uint32_t rgba8) {
    if (!g_ui_state.gpu_ready || !g_ui_state.paint_fill)
        return;
    uint32_t col[4] = {
        ui_u8_to_f32((uint8_t)((rgba8 >> 24) & 0xFFu)),
        ui_u8_to_f32((uint8_t)((rgba8 >> 16) & 0xFFu)),
        ui_u8_to_f32((uint8_t)((rgba8 >>  8) & 0xFFu)),
        ui_u8_to_f32((uint8_t)((rgba8      ) & 0xFFu)),
    };
    ui_set_solid(g_ui_state.paint_fill, col);
    if (r <= 0)
        ui_draw_rect(s_cur_surf_h, x, y, w, h, VG_FILL_PATH);
    else
        ui_draw_rrect(s_cur_surf_h, x, y, w, h, r, VG_FILL_PATH);
}

/* 一次画 n 个同色实心矩形：整个批次合成一条路径，只发一次 draw_path_dmp。
 * 插件侧逐个调 fill_rrect 画小位图要几百次调用（HUD 是 30fps，会拖帧），
 * 这里把 n 个矩形写成 n 个闭合子路径，坐标与 ui_draw_rect 完全同一套（y 翻转）。 */
#define S5_GFX_RECT_BATCH_MAX 256u

void s5_ui_gfx_fill_rects(const int16_t *xywh, uint32_t n, uint32_t rgba8) {
    if (!g_ui_state.gpu_ready || !g_ui_state.paint_fill)
        return;
    if (!xywh || n == 0u)
        return;
    if (n > S5_GFX_RECT_BATCH_MAX) n = S5_GFX_RECT_BATCH_MAX;

    uint32_t col[4] = {
        ui_u8_to_f32((uint8_t)((rgba8 >> 24) & 0xFFu)),
        ui_u8_to_f32((uint8_t)((rgba8 >> 16) & 0xFFu)),
        ui_u8_to_f32((uint8_t)((rgba8 >>  8) & 0xFFu)),
        ui_u8_to_f32((uint8_t)((rgba8      ) & 0xFFu)),
    };
    ui_set_solid(g_ui_state.paint_fill, col);

    /* 每个矩形都是同一段 5 个段类型，段表只填一次 */
    static uint8_t segs[5u * S5_GFX_RECT_BATCH_MAX];
    static int16_t coords[8u * S5_GFX_RECT_BATCH_MAX];
    static uint8_t segs_ready = 0u;
    if (!segs_ready) {
        for (uint32_t i = 0u; i < S5_GFX_RECT_BATCH_MAX; ++i) {
            segs[i * 5u + 0u] = SEG_MOVE_TO;
            segs[i * 5u + 1u] = SEG_LINE_TO;
            segs[i * 5u + 2u] = SEG_LINE_TO;
            segs[i * 5u + 3u] = SEG_LINE_TO;
            segs[i * 5u + 4u] = SEG_CLOSE;
        }
        segs_ready = 1u;
    }

    const int32_t surf_h = s_cur_surf_h;
    uint32_t m = 0u;                       /* 真正画出去的矩形数（空矩形跳过，段表不能留洞） */
    for (uint32_t i = 0u; i < n; ++i) {
        const int32_t x = xywh[i * 4u + 0u];
        const int32_t y = xywh[i * 4u + 1u];
        const int32_t w = xywh[i * 4u + 2u];
        int32_t       h = xywh[i * 4u + 3u];
        if (w <= 0 || h <= 0) continue;
        if (s_ui_anam && h < 2) h = 2;     /* 与 ui_draw_rect 一致：压半后 1px 行会整条消失 */
        int16_t *c = &coords[m * 8u];
        c[0] = (int16_t)x;         c[1] = (int16_t)(surf_h - y - h);
        c[2] = (int16_t)(x + w);   c[3] = (int16_t)(surf_h - y - h);
        c[4] = (int16_t)(x + w);   c[5] = (int16_t)(surf_h - y);
        c[6] = (int16_t)x;         c[7] = (int16_t)(surf_h - y);
        m++;
    }
    if (m == 0u) return;

    s5_fw_vg_draw_path_dmp(0u, VG_PATH_DATATYPE_S_16, F32_1_0, F32_0_0,
                           (int32_t)(5u * m), segs, coords, VG_FILL_PATH);
}

void s5_ui_gfx_draw_text(int32_t x, int32_t y, uint8_t style, uint8_t color_id, const char *utf8) {
    if (!g_ui_state.gpu_ready)
        return;
    ui_draw_text_col(s_cur_surf_h, (uint32_t)color_id, (uint32_t)style, x, y, utf8);
}

static void ui_fmt_page_counter(char *dst, uint32_t max_len, uint32_t cur_p, uint32_t tot_p) {
    if (max_len < 6u) return;
    if (cur_p > 99u) cur_p = 99u;
    if (tot_p > 99u) tot_p = 99u;
    uint32_t p = 0u;
    if (cur_p >= 10u) dst[p++] = (char)('0' + (cur_p / 10u));
    dst[p++] = (char)('0' + (cur_p % 10u));
    dst[p++] = '/';
    if (tot_p >= 10u) dst[p++] = (char)('0' + (tot_p / 10u));
    dst[p++] = (char)('0' + (tot_p % 10u));
    dst[p] = '\0';
}

/* ========================= MODAL DIALOG ========================= */

/* Auto-wrap helper for dialog body: splits on explicit '\n' AND wraps cleanly at UTF-8 codepoint
 * boundaries whenever a line exceeds max_w (guarantees DISP full-text viewer shows zero '...' truncation!). */
static int ui_dialog_layout_lines(const char *msg, int32_t max_w, int max_lines,
                                  const char **starts, uint32_t *lens) {
    int n_lines = 0;
    const char *p = msg;
    while (p && *p && n_lines < max_lines) {
        const char *line_start = p;
        const char *line_end   = p;
        int32_t cx = 0;
        while (*p && *p != '\n') {
            if (*p == '\r') { p++; continue; }
            const uint8_t *up = (const uint8_t *)p;
            uint32_t cp = ui_next_utf8(&up);
            int32_t adv = ui_char_width_px(0u, cp);
            if (cx > 0 && cx + adv > max_w && n_lines + 1 < max_lines) {
                break;
            }
            cx += adv;
            p = (const char *)up;
            line_end = p;
        }
        starts[n_lines] = line_start;
        lens[n_lines]   = (uint32_t)(line_end - line_start);
        n_lines++;
        if (*p == '\n') p++;
    }
    return n_lines;
}

static void ui_render_dialog(int32_t vp_w, int32_t vp_h, int32_t surf_w, int32_t surf_h,
                             const S5UiDialogView *dlg) {
    if (!dlg || !dlg->active) return;

    /* 1. Pure black 74% scrim (zero color tint, zero blur) */
    ui_fill_solid_rect(surf_h, 0, 0, surf_w, surf_h, C_DIALOG_SCRIM);

    /* 2. Centered borderless square charcoal dialog over pure black 74% scrim (scaled for 3.0" LCD legibility) */
    int32_t dw = (vp_w >= 760) ? 720 : (vp_w - 48);
    int32_t dh = 344;
    int32_t dx = (vp_w - dw) / 2;
    int32_t dy = (vp_h - dh) / 2;
    int32_t hdr_h = 80;

    ui_fill_solid_rect(surf_h, dx, dy, dw, dh, C_SURF);

    /* 3. Clean elevated charcoal header (#1F1F1F) + full-width 3px amber underline (borderless) */
    ui_fill_solid_rect(surf_h, dx, dy, dw, hdr_h, C_SURF_RAISED);
    ui_fill_solid_rect(surf_h, dx, dy + hdr_h - 3, dw, 3, C_HIGHLIGHT);

    /* Clean white title horizontally & vertically centered in header */
    int32_t title_w = s5_ui_gfx_measure_text(0u, dlg->title);
    int32_t title_ty = ui_text_vcenter(dy, hdr_h - 3, 0u);
    if (title_w <= dw - 64) {
        ui_draw_text_col(surf_h, S5_UI_COL_WHITE, 0u, dx + (dw - title_w) / 2, title_ty, dlg->title);
    } else {
        ui_draw_text_fit(surf_h, S5_UI_COL_WHITE, 0u, dx + 32, title_ty, dw - 64, 0, dlg->title);
    }

    /* 4. Multi-line Auto-Wrapped Message Body (up to 4 lines, UTF-8 safe, zero truncation for DISP full-text) */
    int32_t body_max_w = dw - 68;
    const char *lstarts[4];
    uint32_t    llens[4];
    int n_lines = ui_dialog_layout_lines(dlg->message, body_max_w, 4, lstarts, llens);
    int32_t line_y    = (n_lines <= 2) ? (dy + hdr_h + 28) : ((n_lines == 3) ? (dy + hdr_h + 22) : (dy + hdr_h + 14));
    int32_t line_step = (n_lines <= 2) ? 46 : ((n_lines == 3) ? 42 : 40);
    for (int line = 0; line < n_lines; ++line) {
        char lbuf[S5_UI_DIALOG_MSG_MAX];
        uint32_t n = 0u;
        for (uint32_t i = 0u; i < llens[line] && n + 1u < sizeof(lbuf); ++i) {
            char ch = lstarts[line][i];
            if (ch != '\r') lbuf[n++] = ch;
        }
        lbuf[n] = '\0';
        ui_draw_text_fit(surf_h, S5_UI_COL_WHITE, 0u, dx + 34, line_y, body_max_w, 0, lbuf);
        line_y += line_step;
    }

    /* 5. Action Buttons — focused = cut-tr 12px Lumix Amber, unfocused = borderless muted charcoal */
    int32_t by = dy + dh - 82;
    int32_t bh = 58;
    int32_t bw = 236;
    uint32_t cnt = (dlg->btn_count == 2u) ? 2u : 1u;

    for (uint32_t b = 0u; b < cnt; ++b) {
        int32_t bx;
        if (cnt == 1u) {
            bx = dx + (dw - bw) / 2;
        } else {
            int32_t gap = 32;
            int32_t total_w = bw * 2 + gap;
            bx = dx + (dw - total_w) / 2 + (int32_t)b * (bw + gap);
        }

        int focused = (b == dlg->focus_btn);
        if (focused) {
            ui_fill_cut_tr(surf_h, bx, by, bw, bh, 12, C_HIGHLIGHT);
        } else {
            ui_fill_solid_rect(surf_h, bx, by, bw, bh, C_SURF_MUTED);
        }

        int32_t tw = s5_ui_gfx_measure_text(0u, dlg->btn_labels[b]);
        int32_t btn_pad = 12;
        int32_t btn_ty = ui_text_vcenter(by, bh, 0u);
        if (tw <= bw - 2 * btn_pad) {
            ui_draw_text_col(surf_h, focused ? S5_UI_COL_DARK : S5_UI_COL_WHITE, 0u,
                             bx + (bw - tw) / 2, btn_ty, dlg->btn_labels[b]);
        } else {
            ui_draw_text_fit(surf_h, focused ? S5_UI_COL_DARK : S5_UI_COL_WHITE, 0u,
                             bx + btn_pad, btn_ty, bw - 2 * btn_pad, 0, dlg->btn_labels[b]);
        }
    }
}

/* Unified 4-sided LIST container padding (12px separating every list from dividers/header/footer/scrollbar)
 * with seamless stacked 70px rows, symmetric 10px|4px|10px left accent bar spacing, and matching 4px scrollbar. */
#define S5_UI_HDR_H            80
#define S5_UI_L1_W             252 /* expanded L1 plugin rail (collapses to 40px when 3 columns exist & L3 focused) */
#define S5_UI_L2_W             230 /* always-expanded L2 secondary menu width */
#define S5_UI_LIST_PAD         12  /* uniform 4-sided list outer padding & symmetric L/R padding around scrollbar */
#define S5_UI_ROW_H            70
#define S5_UI_ROW_STEP         70  /* seamless rows inside each list container */
#define S5_UI_ROW_BAR_INSET    10  /* equal 10px left & 10px right spacing around the 4px vertical accent bar */
#define S5_UI_ROW_BAR_W        4
#define S5_UI_ROW_TEXT_PAD     (S5_UI_ROW_BAR_INSET + S5_UI_ROW_BAR_W + S5_UI_ROW_BAR_INSET) /* 24px */
#define S5_UI_SB_W             S5_UI_ROW_BAR_W /* 4px scrollbar matching selected-row vertical accent bar */
#define S5_UI_L1_COLLAPSED_PAD 18              /* generous symmetric L/R padding around collapsed L1 vertical bars */
#define S5_UI_L1_COLLAPSED_W   (S5_UI_L1_COLLAPSED_PAD + S5_UI_ROW_BAR_W + S5_UI_L1_COLLAPSED_PAD) /* 40px */
#define S5_UI_DOT_RIGHT_OFFSET 32              /* comfortable 21px margin from outer LED ring (r=11) to right screen edge */

/* Exact layout-matched ellipsis truncation detector used by DISP full-text viewer in s5_ui_mgr.c */
int s5_ui_render_check_truncated(uint8_t focus_zone, int has_l2, int show_chevron,
                                 const char *label, const char *value,
                                 int *out_lbl_trunc, int *out_val_trunc) {
    int lbl_t = 0, val_t = 0;
    int32_t vp_w = (g_ui_diag.used_w >= 320 && g_ui_diag.used_w <= 1920) ? g_ui_diag.used_w : 960;

    if (focus_zone == S5_UI_FOCUS_L1) {
        int32_t max_w = (S5_UI_L1_W - S5_UI_LIST_PAD * 2) - S5_UI_ROW_TEXT_PAD - 2;
        if (label && label[0] && s5_ui_gfx_measure_text(0u, label) > max_w)
            lbl_t = 1;
    } else if (focus_zone == S5_UI_FOCUS_L2) {
        int32_t max_w = (S5_UI_L2_W - S5_UI_LIST_PAD * 2) - S5_UI_ROW_TEXT_PAD - 2;
        if (label && label[0] && s5_ui_gfx_measure_text(0u, label) > max_w)
            lbl_t = 1;
    } else {
        int32_t sb_x = vp_w - S5_UI_LIST_PAD - S5_UI_SB_W;
        int32_t div_x = has_l2 ? (S5_UI_L1_COLLAPSED_W + 1 + S5_UI_L2_W) : S5_UI_L1_W;
        int32_t rx = div_x + 1 + S5_UI_LIST_PAD;
        int32_t rw = (sb_x - S5_UI_LIST_PAD) - rx;
        int32_t val_right_pad = show_chevron ? (S5_UI_ROW_TEXT_PAD + 22) : S5_UI_ROW_TEXT_PAD;
        int32_t content_w = rw - S5_UI_ROW_TEXT_PAD - val_right_pad;
        if (content_w < 0) content_w = 0;
        int32_t lw = (label && label[0]) ? s5_ui_gfx_measure_text(0u, label) : 0;
        int32_t vw = (value && value[0]) ? s5_ui_gfx_measure_text(0u, value) : 0;
        if (vw == 0) {
            if (lw > content_w) lbl_t = 1;
        } else {
            int32_t avail = content_w - 16;
            if (avail < 0) avail = 0;
            if (lw + vw > avail) {
                int32_t half = avail / 2;
                int32_t lbl_w, val_w;
                if (lw <= half)      { lbl_w = lw;   val_w = avail - lw; }
                else if (vw <= half) { val_w = vw;   lbl_w = avail - vw; }
                else                 { lbl_w = half; val_w = avail - half; }
                if (lw > lbl_w) lbl_t = 1;
                if (vw > val_w) val_t = 1;
            }
        }
    }

    if (out_lbl_trunc) *out_lbl_trunc = lbl_t;
    if (out_val_trunc) *out_val_trunc = val_t;
    return (lbl_t || val_t) ? 1 : 0;
}

/* ========================= VERTICAL RAIL HELPER (RECTILINEAR + DYNAMIC L1 BAR-ONLY COLLAPSE) ========================= */

static void ui_render_rail_col(int32_t surf_h, int32_t vp_h, int32_t hdr_h, int32_t rail_x, int32_t rail_w,
                               const S5UiHandle *ids, uint8_t count, uint8_t sel, uint8_t scroll,
                               int is_focused_col, int is_direct_parent, int is_collapsed) {
    int overflow = (count > S5_UI_RAIL_ROWS_MAX) ? 1 : 0;
    int32_t row_y0   = hdr_h + S5_UI_LIST_PAD;
    int32_t row_h    = S5_UI_ROW_H;
    int32_t row_step = S5_UI_ROW_STEP;
    int32_t box_x    = rail_x + S5_UI_LIST_PAD;
    int32_t box_w    = rail_w - S5_UI_LIST_PAD * 2;
    int32_t bar_h    = row_h / 2;

    uint32_t vis = (count > scroll) ? (uint32_t)(count - scroll) : 0u;
    if (vis > S5_UI_RAIL_ROWS_MAX) vis = S5_UI_RAIL_ROWS_MAX;

    if (is_collapsed) {
        /* Collapsed rail: show ONLY the 4px vertical bars (amber = active tab, grey = inactive tabs) */
        int32_t bar_x = rail_x + (rail_w - S5_UI_ROW_BAR_W) / 2;
        for (uint32_t r = 0u; r < vis; ++r) {
            uint32_t idx = (uint32_t)scroll + r;
            int32_t ty = row_y0 + (int32_t)r * row_step;
            int32_t bar_y = ty + (row_h - bar_h) / 2;
            const uint32_t *bcol = (idx == sel) ? C_HIGHLIGHT : C_LINE_STRONG;
            ui_fill_solid_rect(surf_h, bar_x, bar_y, S5_UI_ROW_BAR_W, bar_h, bcol);
        }
        if (overflow) {
            int can_up = (scroll > 0u) ? 1 : 0;
            int can_dn = ((uint32_t)scroll + S5_UI_RAIL_ROWS_MAX < (uint32_t)count) ? 1 : 0;
            int32_t band_y0 = row_y0 + (int32_t)S5_UI_RAIL_ROWS_MAX * row_step + S5_UI_LIST_PAD;
            int32_t band_h = vp_h - band_y0;
            if (band_h > 48) band_h = 48;
            if (band_h < 28) band_h = 28;
            int32_t cx = rail_x + rail_w / 2;
            ui_fill_solid_rect(surf_h, rail_x, band_y0, rail_w, band_h, C_RAIL_FOOTER);
            ui_fill_solid_rect(surf_h, rail_x, band_y0, rail_w, 1, C_LINE);
            ui_draw_tri(surf_h, cx, band_y0 + band_h / 2 - 7, 5, 4, 0, can_up ? C_ARROW_LIT : C_ARROW_DIM);
            ui_draw_tri(surf_h, cx, band_y0 + band_h / 2 + 7, 5, 4, 1, can_dn ? C_ARROW_LIT : C_ARROW_DIM);
        }
        return;
    }

    for (uint32_t r = 0u; r < vis; ++r) {
        uint32_t idx = (uint32_t)scroll + r;
        int32_t ty = row_y0 + (int32_t)r * row_step;
        int32_t bar_y = ty + (row_h - bar_h) / 2;
        int is_act = (idx == sel);
        int is_foc = (is_act && is_focused_col);
        uint32_t tcol = S5_UI_COL_MUTED;

        if (is_foc) {
            /* Seamless Panasonic Amber row inside padded list container + 4px half-height dark accent bar */
            ui_fill_solid_rect(surf_h, box_x, ty, box_w, row_h, C_HIGHLIGHT);
            ui_fill_solid_rect(surf_h, box_x + S5_UI_ROW_BAR_INSET, bar_y, S5_UI_ROW_BAR_W, bar_h, C_DARK_ICON);
            tcol = S5_UI_COL_DARK;
        } else if (is_act && is_direct_parent) {
            ui_fill_solid_rect(surf_h, box_x, ty, box_w, row_h, C_SURF_RAISED);
            ui_fill_solid_rect(surf_h, box_x + S5_UI_ROW_BAR_INSET, bar_y, S5_UI_ROW_BAR_W, bar_h, C_HIGHLIGHT);
            tcol = S5_UI_COL_WHITE;
        } else if (is_act) {
            ui_fill_solid_rect(surf_h, box_x, ty, box_w, row_h, C_SURF);
            ui_fill_solid_rect(surf_h, box_x + S5_UI_ROW_BAR_INSET, bar_y, S5_UI_ROW_BAR_W, bar_h, C_LINE_STRONG);
            tcol = S5_UI_COL_WHITE;
        }

        const char *tname = s5_ui_get_page_title(ids[idx]);
        ui_draw_text_fit(surf_h, tcol, 0u, box_x + S5_UI_ROW_TEXT_PAD, ui_text_vcenter(ty, row_h, 0u),
                         box_w - S5_UI_ROW_TEXT_PAD - 2, 0, tname);
    }

    /* Unified bidirectional bottom paging footer ("▲   sel/count   ▼") separated by uniform 12px bottom list padding */
    if (overflow) {
        int can_up = (scroll > 0u) ? 1 : 0;
        int can_dn = ((uint32_t)scroll + S5_UI_RAIL_ROWS_MAX < (uint32_t)count) ? 1 : 0;
        const uint32_t *up_col = can_up ? (is_focused_col ? C_HIGHLIGHT : C_ARROW_LIT) : C_ARROW_DIM;
        const uint32_t *dn_col = can_dn ? (is_focused_col ? C_HIGHLIGHT : C_ARROW_LIT) : C_ARROW_DIM;
        char ctxt[12];
        ui_fmt_page_counter(ctxt, sizeof(ctxt), (uint32_t)sel + 1u, (uint32_t)count);
        int32_t cw = s5_ui_gfx_measure_text(1u, ctxt);

        int32_t band_y0 = row_y0 + (int32_t)S5_UI_RAIL_ROWS_MAX * row_step + S5_UI_LIST_PAD;
        int32_t band_h = vp_h - band_y0;
        if (band_h > 48) band_h = 48;
        if (band_h < 28) band_h = 28;
        int32_t band_cy = band_y0 + band_h / 2;

        ui_fill_solid_rect(surf_h, rail_x, band_y0, rail_w, band_h, C_RAIL_FOOTER);
        ui_fill_solid_rect(surf_h, rail_x, band_y0, rail_w, 1, C_LINE);
        ui_draw_tri(surf_h, rail_x + 30, band_cy, 7, 5, 0, up_col);
        ui_draw_text_col(surf_h, is_focused_col ? S5_UI_COL_AMBER : S5_UI_COL_MUTED, 1u,
                         rail_x + (rail_w - cw) / 2, ui_text_vcenter(band_y0, band_h, 1u), ctxt);
        ui_draw_tri(surf_h, rail_x + rail_w - 30, band_cy, 7, 5, 1, dn_col);
    }
}

/* ========================= MAIN CONTROL PANEL ========================= */

static void ui_render_panel(int32_t vp_w, int32_t vp_h, int32_t surf_w, int32_t surf_h, int has_toast) {
    uint32_t cursor = 0u, scroll_top = 0u, depth = 1u;
    S5UiHandle nav_stack[S5_UI_NAV_DEPTH];
    s5_ui_get_rail_view(&s_render_rail);
    s5_ui_get_nav_view(&cursor, &scroll_top, nav_stack, &depth);
    S5UiHandle cur_page = nav_stack[depth - 1u];

    uint32_t total_items = s5_ui_collect_visible_items(cur_page, s_render_vis_ids, S5_UI_PAGE_MAX_VIS);

    /* 1. Fixed Full-Screen Pure Black Backdrop via hardware vgClear()
     *    (ignores mask, blend & matrices — 100.0% opaque coverage on every frame!) */
    s5_fw_vg_setfv(VG_CLEAR_COLOR, 4, C_BLACK);
    s5_fw_vg_clear(0, 0, surf_w, surf_h);

    /* 2. Top Header Bar (y=0..79, 80px) // Editorial Title anchored over S5_UI_L1_W + Top Toast + Precision Status LED */
    int32_t hdr_h = S5_UI_HDR_H;
    int list_focused = (s_render_rail.focus_zone == S5_UI_FOCUS_LIST);
    int l1_focused   = (s_render_rail.focus_zone == S5_UI_FOCUS_L1);
    int l2_focused   = (s_render_rail.focus_zone == S5_UI_FOCUS_L2);
    /* Dynamic L1 collapse: when all 3 columns (L1 + L2 + L3) exist and focus enters rightmost L3 list,
     * collapse leftmost L1 plugin rail to a 40px vertical bar-only rail while keeping L2 expanded! */
    int l1_collapsed = (s_render_rail.has_l2 && list_focused) ? 1 : 0;
    int32_t l1_w     = l1_collapsed ? S5_UI_L1_COLLAPSED_W : S5_UI_L1_W;
    int32_t l2_x     = l1_w + 1;
    int32_t l2_w     = S5_UI_L2_W;

    ui_fill_solid_rect(surf_h, 0, hdr_h - 1, vp_w, 1, C_LINE);
    const char *hdr_title = "Luminol";
    if (depth > 1u) {
        const char *st = s5_ui_get_page_title(cur_page);
        if (st && st[0]) hdr_title = st;
    }
    /* Optical centering over fixed S5_UI_L1_W [0..252] so "// Luminol" stays rock-steady when L1 collapses/expands */
    int32_t slash_w = 20;
    int32_t gap_w   = 13;
    int32_t raw_tw  = s5_ui_gfx_measure_text(0u, hdr_title);
    int32_t l1_txt_cap = S5_UI_L1_W - slash_w - gap_w - 24;
    int32_t hdr_max_w = (raw_tw <= l1_txt_cap || has_toast) ? l1_txt_cap : (vp_w - 190);
    if (hdr_max_w < 80) hdr_max_w = 80;
    int32_t drawn_tw = (raw_tw <= hdr_max_w) ? raw_tw : hdr_max_w;
    int32_t block_x = (S5_UI_L1_W - (gap_w + drawn_tw)) / 2;
    int32_t slash_x = block_x - slash_w;
    if (slash_x < 12) {
        slash_x = 12;
        block_x = slash_x + slash_w;
    }
    ui_draw_double_slash(surf_h, slash_x, (hdr_h - 1 - 24) / 2, 24, C_HIGHLIGHT);
    ui_draw_text_fit(surf_h, S5_UI_COL_WHITE, 0u, block_x + gap_w, ui_text_vcenter(0, hdr_h - 1, 0u), hdr_max_w, 0, hdr_title);

    /* Header right: minimalist precision config save status LED with comfortable right margin (dot_cx = vp_w - 32)
     * Permanent 4px right scrollbar has symmetric 12px left & 12px right padding (sb_x = 944..948). */
    int is_dirty = (g_ui_state.cfg_status == S5_UI_CFG_DIRTY || g_kv_state.dirty != 0u) ? 1 : 0;
    int is_err   = (!is_dirty && g_ui_state.cfg_status == S5_UI_CFG_NO_SD) ? 1 : 0;
    const uint32_t *dot_col  = is_dirty ? C_HIGHLIGHT : (is_err ? C_DOT_ERR : C_DOT_SAVED);
    const uint32_t *ring_col = is_dirty ? C_HIGHLIGHT : (is_err ? C_DOT_ERR : C_LINE);
    int32_t sb_x   = vp_w - S5_UI_LIST_PAD - S5_UI_SB_W; /* 944..948 */
    int32_t dot_cx = vp_w - S5_UI_DOT_RIGHT_OFFSET;      /* 928 — comfortable 21px from outer ring (r=11) to 960 */
    int32_t dot_cy = (hdr_h - 1) / 2;
    ui_set_solid(g_ui_state.paint_fill, C_SURF_RAISED);
    ui_set_solid(g_ui_state.paint_stroke, ring_col);
    s5_fw_vg_setf(VG_STROKE_LINE_WIDTH, F32_1_5);
    ui_draw_rrect(surf_h, dot_cx - 11, dot_cy - 11, 22, 22, 11, VG_FILL_PATH | VG_STROKE_PATH);
    ui_set_solid(g_ui_state.paint_fill, dot_col);
    ui_draw_rrect(surf_h, dot_cx - 6, dot_cy - 6, 12, 12, 6, VG_FILL_PATH);

    /* 3. Dynamic Left Primary Rail (L1: collapses to 40px bar-only rail on 3-col L3 focus) & Expanded L2 Rail */
    ui_fill_solid_rect(surf_h, l1_w, hdr_h, 1, vp_h - hdr_h, C_LINE);
    int l1_is_parent = s_render_rail.has_l2 ? l2_focused : list_focused;
    ui_render_rail_col(surf_h, vp_h, hdr_h, 0, l1_w,
                       s_render_rail.l1_ids, s_render_rail.l1_count,
                       s_render_rail.l1_sel, s_render_rail.l1_scroll,
                       l1_focused, l1_is_parent, l1_collapsed);

    if (s_render_rail.has_l2) {
        ui_fill_solid_rect(surf_h, l2_x + l2_w, hdr_h, 1, vp_h - hdr_h, C_LINE);
        ui_render_rail_col(surf_h, vp_h, hdr_h, l2_x, l2_w,
                           s_render_rail.l2_ids, s_render_rail.l2_count,
                           s_render_rail.l2_sel, s_render_rail.l2_scroll,
                           l2_focused, list_focused, 0);
    }

    /* 4. Right Main Content List — uniform 12px outer list padding on ALL 4 sides (left from divider, top below header,
     *    right to permanent 4px scrollbar, bottom above footer line) with seamless 70px stacked rows */
    int32_t rx = (s_render_rail.has_l2 ? (l2_x + l2_w + 1) : (l1_w + 1)) + S5_UI_LIST_PAD;
    int32_t rw = (sb_x - S5_UI_LIST_PAD) - rx;
    int32_t ry0 = hdr_h + S5_UI_LIST_PAD;
    int32_t rh = S5_UI_ROW_H;
    int32_t rstep = S5_UI_ROW_STEP;

    uint32_t rows_to_draw = (total_items > scroll_top) ? (total_items - scroll_top) : 0u;
    if (rows_to_draw > S5_UI_ROWS_PER_PAGE) rows_to_draw = S5_UI_ROWS_PER_PAGE;

    if (S5_LOG_ENABLED()) {
        g_ui_diag.rx = rx;
        g_ui_diag.rw = rw;
        g_ui_diag.row_count = (rows_to_draw > S5_UI_DIAG_MAX_ROWS) ? (uint8_t)S5_UI_DIAG_MAX_ROWS : (uint8_t)rows_to_draw;
    } else {
        g_ui_diag.row_count = 0u;
    }

    if (rows_to_draw == 0u) {
        const char *empty_msg = "当前分类暂无项目";
        int32_t ew = s5_ui_gfx_measure_text(0u, empty_msg);
        ui_draw_text_col(surf_h, S5_UI_COL_MUTED, 0u,
                         rx + (rw - ew) / 2, ui_text_vcenter(hdr_h, vp_h - hdr_h, 0u), empty_msg);
    }

    for (uint32_t r = 0u; r < rows_to_draw; ++r) {
        uint32_t idx = scroll_top + r;
        S5UiHandle item_id = s_render_vis_ids[idx];
        S5UiItemSpec sp_copy;
        if (!s5_ui_get_item_spec_copy(item_id, &sp_copy) || !sp_copy.label) continue;
        const S5UiItemSpec *sp = &sp_copy;

        int32_t ry = ry0 + (int32_t)r * rstep;
        int32_t rbar_h = rh / 2;
        int32_t rbar_y = ry + (rh - rbar_h) / 2;
        int sel = (list_focused && idx == cursor);
        int preview_sel = (!list_focused && idx == cursor);

        if (sel) {
            ui_fill_solid_rect(surf_h, rx, ry, rw, rh, C_HIGHLIGHT);
            ui_fill_solid_rect(surf_h, rx + S5_UI_ROW_BAR_INSET, rbar_y, S5_UI_ROW_BAR_W, rbar_h, C_DARK_ICON);
        } else {
            if ((r & 1u) != 0u)
                ui_fill_solid_rect(surf_h, rx, ry, rw, rh, C_ZEBRA);
            if (preview_sel)
                ui_fill_solid_rect(surf_h, rx + S5_UI_ROW_BAR_INSET, rbar_y, S5_UI_ROW_BAR_W, rbar_h, C_HIGHLIGHT);
        }

        uint32_t lbl_col = sel ? S5_UI_COL_DARK
                               : (preview_sel ? S5_UI_COL_AMBER
                                              : ((sp->flags & S5_UI_FLAG_DISABLED) ? S5_UI_COL_MUTED : S5_UI_COL_WHITE));

        char vbuf[S5_UI_VAL_TEXT_MAX];
        int is_active = 0;
        s5_ui_format_item_value(item_id, vbuf, sizeof(vbuf), &is_active);

        int show_chevron = (sp->kind != S5_UI_INFO);
        uint32_t val_col = sel ? S5_UI_COL_DARK
                               : (preview_sel ? S5_UI_COL_AMBER
                                              : (is_active ? S5_UI_COL_WHITE : S5_UI_COL_MUTED));

        int32_t pad_l = S5_UI_ROW_TEXT_PAD;
        int32_t val_right_pad = show_chevron ? (S5_UI_ROW_TEXT_PAD + 22) : S5_UI_ROW_TEXT_PAD;
        int32_t lbl_x = rx + pad_l;
        int32_t val_right_x = rx + rw - val_right_pad;
        int32_t content_w = val_right_x - lbl_x;
        int32_t text_y = ui_text_vcenter(ry, rh, 0u);

        if (vbuf[0] == '\0') {
            ui_draw_text_fit(surf_h, lbl_col, 0u, lbl_x, text_y, content_w, 0, sp->label);
            if (S5_LOG_ENABLED() && r < S5_UI_DIAG_MAX_ROWS) {
                g_ui_diag.rows[r].lw = s5_ui_gfx_measure_text(0u, sp->label);
                g_ui_diag.rows[r].vw = 0;
                g_ui_diag.rows[r].lbl_w = content_w;
                g_ui_diag.rows[r].val_w = 0;
                g_ui_diag.rows[r].val_rx = val_right_x;
            }
        } else {
            int32_t min_gap = 16;
            int32_t avail = content_w - min_gap;
            if (avail < 0) avail = 0;
            int32_t lw = s5_ui_gfx_measure_text(0u, sp->label);
            int32_t vw = s5_ui_gfx_measure_text(0u, vbuf);
            int32_t lbl_w, val_w;
            if (lw + vw <= avail) {
                lbl_w = lw;
                val_w = vw;
            } else {
                int32_t half = avail / 2;
                if (lw <= half) {
                    lbl_w = lw;
                    val_w = avail - lw;
                } else if (vw <= half) {
                    val_w = vw;
                    lbl_w = avail - vw;
                } else {
                    lbl_w = half;
                    val_w = avail - half;
                }
            }
            if (S5_LOG_ENABLED() && r < S5_UI_DIAG_MAX_ROWS) {
                g_ui_diag.rows[r].lw = lw;
                g_ui_diag.rows[r].vw = vw;
                g_ui_diag.rows[r].lbl_w = lbl_w;
                g_ui_diag.rows[r].val_w = val_w;
                g_ui_diag.rows[r].val_rx = val_right_x;
            }
            ui_draw_text_fit(surf_h, lbl_col, 0u, lbl_x, text_y, lbl_w, 0, sp->label);
            ui_draw_text_fit(surf_h, val_col, 0u, val_right_x - val_w, text_y, val_w, 1, vbuf);
        }

        if (show_chevron) {
            const uint32_t *chev_col = sel ? C_DARK_ICON : (preview_sel ? C_HIGHLIGHT : C_MUTED_ICON);
            ui_draw_chevron(surf_h, rx + rw - (S5_UI_ROW_TEXT_PAD + 5), ry + rh / 2, chev_col);
        }
    }

    /* 5. Permanent Right Vertical Scrollbar (4px wide — exact match to selected-row vertical bar;
     *    equal 12px left & right padding; spans Row 0 top through Row 6 bottom) */
    int32_t trk_h = (int32_t)S5_UI_ROWS_PER_PAGE * rstep;
    if (ry0 + trk_h > vp_h - S5_UI_LIST_PAD) trk_h = vp_h - ry0 - S5_UI_LIST_PAD;
    if (trk_h < 120) trk_h = 120;
    ui_fill_solid_rect(surf_h, sb_x, ry0, S5_UI_SB_W, trk_h, C_TRACK);
    if (total_items > S5_UI_ROWS_PER_PAGE) {
        int32_t inner_h = trk_h - 4;
        int32_t thumb_h = (inner_h * (int32_t)S5_UI_ROWS_PER_PAGE) / (int32_t)total_items;
        if (thumb_h < 48) thumb_h = 48;
        uint32_t cur_clamped = (cursor < total_items) ? cursor : (total_items - 1u);
        int32_t thumb_y = ry0 + 2 + ((inner_h - thumb_h) * (int32_t)cur_clamped) / (int32_t)(total_items - 1u);
        ui_fill_solid_rect(surf_h, sb_x, thumb_y, S5_UI_SB_W, thumb_h, C_THUMB);
    } else {
        ui_fill_solid_rect(surf_h, sb_x, ry0, S5_UI_SB_W, trk_h, C_LINE);
    }
}

/* Top Open Editorial Toast — clean borderless text right-aligned with breathing room left of the save status LED
 * + full-screen-width 3px amber notification rail along the header divider (falls back to clean centered dark strip
 * when floating over Live View with panel closed). */
static void ui_render_toast(int32_t vp_w, int32_t surf_h, const char *toast, int panel_open) {
    if (!toast || !toast[0]) return;
    int32_t hdr_h = S5_UI_HDR_H;
    if (panel_open) {
        int32_t dot_cx = vp_w - S5_UI_DOT_RIGHT_OFFSET; /* 928 */
        int32_t slot_l = S5_UI_L1_W + 24;
        int32_t slot_r = dot_cx - 11 - 24; /* 893 — 24px clean gap left of save LED outer ring (917) */
        if (slot_r - slot_l < 120) {
            slot_l = 16;
            slot_r = vp_w - 64;
        }
        int32_t max_w = slot_r - slot_l;
        if (max_w < 80) max_w = 80;
        ui_draw_text_fit(surf_h, S5_UI_COL_WHITE, 1u, slot_l,
                         ui_text_vcenter(0, hdr_h - 3, 1u), max_w, 1, toast);
        ui_fill_solid_rect(surf_h, 0, hdr_h - 3, vp_w, 3, C_HIGHLIGHT);
    } else {
        int32_t slot_l = 32;
        int32_t slot_r = vp_w - 32;
        int32_t max_w = slot_r - slot_l;
        if (max_w < 120) max_w = 120;
        int32_t raw_tw = s5_ui_gfx_measure_text(1u, toast);
        int32_t max_txt_w = max_w - 48;
        if (max_txt_w < 60) max_txt_w = 60;
        int32_t txt_w = (raw_tw <= max_txt_w) ? raw_tw : max_txt_w;
        int32_t plate_w = txt_w + 48;
        int32_t plate_x = (vp_w - plate_w) / 2;
        int32_t ty = 14;
        int32_t th = 50;
        ui_fill_solid_rect(surf_h, plate_x, ty, plate_w, th, C_SURF);
        ui_fill_solid_rect(surf_h, plate_x, ty + th - 3, plate_w, 3, C_HIGHLIGHT);
        ui_draw_text_fit(surf_h, S5_UI_COL_WHITE, 1u, plate_x + 24,
                         ui_text_vcenter(ty, th - 3, 1u), txt_w, 0, toast);
    }
}

/* Query the physically visible scanout viewport inside the EGL surface from Panasonic postboot1
 * display table @ 0x0B352DE8 (stride 0x38, verified in 05_postboot1.bin @ 0x07287DE4 & 0x0728823E):
 *   On DC-S5 Rear LCD (mode 0), EGL surface is 1024x768 (tile-aligned), while LCD hardware scanout
 *   displays ONLY top-left 960x640 (x in [0,960), y_top in [0,640), OpenVG vg_y in [128,768)).
 *   On EVF (mode 1) it is 1024x768; on HDMI it is 1280x720 / 1920x1080. */
static void ui_resolve_visible_viewport(uint32_t surf, int32_t surf_w, int32_t surf_h,
                                        int32_t *out_vp_w, int32_t *out_vp_h) {
    int32_t vp_w = surf_w;
    int32_t vp_h = surf_h;
#ifndef S5_HOST_TEST
    uint32_t disp_idx = *(const volatile uint32_t *)(uintptr_t)0x0B14BFC0u;
    uint32_t mode0    = *(const volatile uint32_t *)(uintptr_t)0x0B14BFC8u;
    g_ui_diag.pb1_osd_w    = *(const volatile uint16_t *)(uintptr_t)0x0B3742ECu;
    g_ui_diag.pb1_osd_h    = *(const volatile uint16_t *)(uintptr_t)0x0B3742EEu;
    g_ui_diag.pb1_mode_idx = ((disp_idx & 0xFFu) << 8) | (mode0 & 0xFFu);
    g_ui_diag.pb1_vp_w     = 0u;
    g_ui_diag.pb1_vp_h     = 0u;

    int matched = 0;
    for (uint32_t i = 0u; i < 2u; ++i) {
        const volatile uint32_t *d = (const volatile uint32_t *)(uintptr_t)(0x0B352DE8u + i * 0x38u);
        uint32_t win_ptr = d[11]; /* +0x2C: S5EglWin* (win[1] == egl_surf) */
        if (win_ptr >= 0x08000000u && win_ptr < 0x10000000u && (win_ptr & 3u) == 0u) {
            uint32_t win_surf = *(const volatile uint32_t *)(uintptr_t)(win_ptr + 4u);
            if (win_surf == surf) {
                uint32_t vw = d[6]; /* +0x18: vis_w */
                uint32_t vh = d[7]; /* +0x1C: vis_h */
                g_ui_diag.pb1_vp_w = vw;
                g_ui_diag.pb1_vp_h = vh;
                if (vw >= 320u && vw <= (uint32_t)surf_w && vh >= 240u && vh <= (uint32_t)surf_h) {
                    vp_w = (int32_t)vw;
                    vp_h = (int32_t)vh;
                    matched = 1;
                    break;
                }
            }
        }
    }
    if (!matched && disp_idx < 2u) {
        const volatile uint32_t *d = (const volatile uint32_t *)(uintptr_t)(0x0B352DE8u + disp_idx * 0x38u);
        if (d[12] == (uint32_t)surf_w && d[13] == (uint32_t)surf_h) {
            uint32_t vw = d[6];
            uint32_t vh = d[7];
            g_ui_diag.pb1_vp_w = vw;
            g_ui_diag.pb1_vp_h = vh;
            if (vw >= 320u && vw <= (uint32_t)surf_w && vh >= 240u && vh <= (uint32_t)surf_h) {
                vp_w = (int32_t)vw;
                vp_h = (int32_t)vh;
            }
        }
    }
#else
    (void)surf;
#endif
    *out_vp_w = vp_w;
    *out_vp_h = vp_h;
}

/* ========================= EGL SWAP ENTRYPOINT (COMPLETE STATE SAVE/RESTORE) ========================= */

static S5UiDialogView s_render_dlg_snap;
static char           s_render_toast_snap[S5_UI_TOAST_MAX];

void s5_ui_render_overlay(uint32_t dpy, uint32_t surf) {
    if (s_render_closed)
        return;
    int has_dlg   = s5_ui_snapshot_dialog(&s_render_dlg_snap);
    int has_toast = s5_ui_snapshot_toast(s_render_toast_snap, sizeof(s_render_toast_snap));
    if (!g_ui_state.visible && !has_dlg && !has_toast && !s5_ui_has_active_huds())
        return;

    /* 0. Re-entrancy & strict EGL API / Context / Surface pre-flight validation!
     *    Prevents drawing into OpenGL ES contexts, unbound contexts, or secondary surfaces. */
#ifndef S5_HOST_TEST
    if (__sync_lock_test_and_set(&s_render_busy, 1u) != 0u) {
        g_ui_state.render_skip_cnt++;
        s5_ui_diag_event("SKIP", S5_UI_SKIP_REENTRANT, dpy, surf);
        return;
    }
#else
    if (s_render_busy) {
        g_ui_state.render_skip_cnt++;
        return;
    }
    s_render_busy = 1u;
#endif
    s5_dmb_sy();
    if (s_render_closed || s5_ui_is_mutating())
        goto out_unlock;

    uint32_t cur_api  = s5_fw_egl_query_api();
    uint32_t cur_ctx  = s5_fw_egl_get_current_ctx();
    uint32_t cur_draw = s5_fw_egl_get_current_surf(EGL_DRAW);
    g_ui_diag.last_api       = cur_api;
    g_ui_diag.last_ctx       = cur_ctx;
    g_ui_diag.last_draw_surf = cur_draw;

    if (cur_api != EGL_OPENVG_API) {
        g_ui_state.render_skip_cnt++;
        s5_ui_diag_event("SKIP", S5_UI_SKIP_NOT_VG_API, cur_api, surf);
        goto out_unlock;
    }
    if (cur_ctx == 0u) {
        g_ui_state.render_skip_cnt++;
        s5_ui_diag_event("SKIP", S5_UI_SKIP_NO_CTX, dpy, surf);
        goto out_unlock;
    }
    if (cur_draw != 0u && cur_draw != surf) {
        g_ui_state.render_skip_cnt++;
        s5_ui_diag_event("SKIP", S5_UI_SKIP_SURF_MISMATCH, cur_draw, surf);
        goto out_unlock;
    }

    int32_t surf_w = 960, surf_h = 640;
    int32_t qw = 0, qh = 0;
    uint32_t qw_ok = s5_fw_egl_query_surface(dpy, surf, EGL_WIDTH, &qw);
    uint32_t qh_ok = s5_fw_egl_query_surface(dpy, surf, EGL_HEIGHT, &qh);
    if (qw_ok && qw >= 320 && qw <= 1920)  surf_w = qw;
    if (qh_ok && qh >= 240 && qh <= 1200)  surf_h = qh;
    int32_t vp_w = surf_w, vp_h = surf_h;
    ui_resolve_visible_viewport(surf, surf_w, surf_h, &vp_w, &vp_h);

    /* EVF（DC-S5）：postboot1 给的可见视口是 1024x384，而面板实际是 1024x768 —— 扫描时逐行翻倍。
     * 直接把 384 当屏幕高度排版，所有插件 UI 都会被纵向拉成两倍，看着就是"被收窄"。
     * 改成：按 1024x768 逻辑空间排版，画的时候把 Y 压一半、贴到扫描区的上半个，屏上比例就与 LCD 一致。
     *   情况 A：EGL 面仍是 1024x768，内容压到设备 384..768 行（s_anam_top = 768）
     *   情况 B：EGL 面本身就是 1024x384，内容压到 0..384 行（s_anam_top = 384）  */
    s_ui_anam  = 0u;
    s_anam_top = 0;
    if (vp_h >= 300 && vp_h <= 420 && vp_w >= 960 && (int32_t)(vp_w / vp_h) >= 2) {
        s_ui_anam  = 1u;
        s_anam_top = (surf_h >= 700) ? surf_h : (vp_h * 2);   /* 768 / 384 */
    }
    int32_t surf_h_l = s_ui_anam ? (vp_h * 2) : surf_h;       /* 逻辑翻转高度 */
    int32_t vp_h_l   = s_ui_anam ? (vp_h * 2) : vp_h;         /* 逻辑排版高度 */
    /* OpenVG bottom-up Y flip MUST use full EGL surf_h (768), while layout uses visible vp_w x vp_h (960x640)! */
    s_cur_surf_h = surf_h_l;

    /* Capture any pre-existing OpenVG error before our overlay touches state */
    (void)ui_check_vg_err(S5_UI_VG_STAGE_PRE, cur_ctx, surf);

    /* 1. Save ALL 13 scalar/paint OpenVG 1.1 states + VG_CLEAR_COLOR + 4 matrices */
    int32_t  prev_masking = s5_fw_vg_geti(VG_MASKING);
    int32_t  prev_scissor = s5_fw_vg_geti(VG_SCISSORING);
    int32_t  prev_ctrans  = s5_fw_vg_geti(VG_COLOR_TRANSFORM);
    int32_t  prev_mmode   = s5_fw_vg_geti(VG_MATRIX_MODE);
    int32_t  prev_blend   = s5_fw_vg_geti(VG_BLEND_MODE);
    int32_t  prev_imode   = s5_fw_vg_geti(VG_IMAGE_MODE);
    int32_t  prev_rqual   = s5_fw_vg_geti(VG_RENDERING_QUALITY);
    int32_t  prev_iqual   = s5_fw_vg_geti(VG_IMAGE_QUALITY);
    int32_t  prev_frule   = s5_fw_vg_geti(VG_FILL_RULE);
    int32_t  prev_join    = s5_fw_vg_geti(VG_STROKE_JOIN_STYLE);
    uint32_t prev_lw_f32  = s5_fw_vg_getf(VG_STROKE_LINE_WIDTH);
    uint32_t prev_pfill   = s5_fw_vg_get_paint(VG_FILL_PATH);
    uint32_t prev_pstrk   = s5_fw_vg_get_paint(VG_STROKE_PATH);
    uint32_t prev_clear[4] = { 0u, 0u, 0u, 0u };
    s5_fw_vg_getfv(VG_CLEAR_COLOR, 4, prev_clear);

    uint32_t mat_path[9], mat_img[9], mat_fpaint[9], mat_spaint[9];
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_PATH_U2S);   s5_fw_vg_get_matrix(mat_path);   s5_fw_vg_load_identity();
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_IMAGE_U2S);  s5_fw_vg_get_matrix(mat_img);    s5_fw_vg_load_identity();
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_FILL_P2U);   s5_fw_vg_get_matrix(mat_fpaint); s5_fw_vg_load_identity();
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_STROKE_P2U); s5_fw_vg_get_matrix(mat_spaint); s5_fw_vg_load_identity();

    /* Capture real-hardware EGL / OpenVG / postboot1 viewport telemetry into RAM (zero I/O in EGL!) */
    g_ui_diag.dpy          = dpy;
    g_ui_diag.surf         = surf;
    g_ui_diag.qw_ok        = qw_ok;
    g_ui_diag.qw_val       = qw;
    g_ui_diag.qh_ok        = qh_ok;
    g_ui_diag.qh_val       = qh;
    g_ui_diag.used_w       = vp_w;
    g_ui_diag.used_h       = (uint32_t)surf_h_l;
    g_ui_diag.prev_masking = prev_masking;
    g_ui_diag.prev_scissor = prev_scissor;
    g_ui_diag.prev_ctrans  = prev_ctrans;
    g_ui_diag.mat_path_sx  = mat_path[0];
    g_ui_diag.mat_path_sy  = mat_path[4];
    g_ui_diag.mat_path_tx  = mat_path[6];
    g_ui_diag.mat_path_ty  = mat_path[7];
    g_ui_diag.mat_img_sx   = mat_img[0];
    g_ui_diag.mat_img_sy   = mat_img[4];
    g_ui_diag.mat_img_tx   = mat_img[6];
    g_ui_diag.mat_img_ty   = mat_img[7];
    if (S5_LOG_ENABLED() && !g_ui_diag.captured) {
        g_ui_diag.captured = 1u;
        g_ui_diag.need_flush = 1u;
    }

    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_PATH_U2S);
    s5_fw_vg_seti(VG_MASKING, 0);
    s5_fw_vg_seti(VG_SCISSORING, 0);
    s5_fw_vg_seti(VG_COLOR_TRANSFORM, 0);
    s5_fw_vg_seti(VG_BLEND_MODE, (int32_t)VG_BLEND_SRC_OVER);
    s5_fw_vg_seti(VG_IMAGE_MODE, (int32_t)VG_DRAW_IMAGE_NORMAL);
    s5_fw_vg_seti(VG_RENDERING_QUALITY, (int32_t)VG_RENDERING_BETTER);
    s5_fw_vg_seti(VG_IMAGE_QUALITY, (int32_t)VG_IMAGE_QUAL_BETTER);
    s5_fw_vg_seti(VG_FILL_RULE, (int32_t)VG_NON_ZERO);

    /* 2. Ensure context-matched GPU paints & 128B-aligned zero-copy glyph cache image.
     *    CRITICAL: If asset creation fails, abort BEFORE vgClear() so we NEVER black-screen! */
    int paints_swapped = 0;
    if (!ui_ensure_gpu_assets(dpy, cur_ctx)) {
        g_ui_state.render_skip_cnt++;
        s5_ui_diag_event("SKIP", S5_UI_SKIP_INIT_FAIL, cur_ctx, surf);
        goto out_restore;
    }
    (void)ui_check_vg_err(S5_UI_VG_STAGE_INIT, cur_ctx, surf);

    s5_fw_vg_set_paint(g_ui_state.paint_fill, VG_FILL_PATH);
    s5_fw_vg_set_paint(g_ui_state.paint_stroke, VG_STROKE_PATH);
    paints_swapped = 1;
    if (ui_check_vg_err(S5_UI_VG_STAGE_SAVE, cur_ctx, surf) != 0u) {
        /* Handle rejected (e.g. context was recycled outside our hook) -> force reinit next frame! */
        ui_reset_gpu_handles();
        goto out_restore;
    }

    /* 3. Render Control Panel or active HUDs, then float Modal Dialog & Top Toast on top! */
    /* EVF 行加倍时先装上"纵向压一半"的 PATH 变换：矩形/直角/箭头/字形全部跟着走。 */
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_PATH_U2S);
    ui_anam_path_matrix(surf_h_l);

    if (g_ui_state.visible)
        ui_render_panel(vp_w, vp_h_l, surf_w, surf_h_l, has_toast);
    else if (s5_ui_has_active_huds())
        s5_ui_render_active_huds(vp_w, vp_h_l);

    if (has_dlg)
        ui_render_dialog(vp_w, vp_h_l, surf_w, surf_h_l, &s_render_dlg_snap);

    if (has_toast)
        ui_render_toast(vp_w, surf_h_l, s_render_toast_snap, g_ui_state.visible ? 1 : 0);
    if (ui_check_vg_err(S5_UI_VG_STAGE_DRAW, cur_ctx, surf) == 0x1000u /* VG_BAD_HANDLE_ERROR */) {
        ui_reset_gpu_handles();
    }

    g_ui_state.render_count++;

out_restore:
    /* 4. Restore ALL OpenVG 1.1 states in strict reverse order */
    s5_fw_vg_setfv(VG_CLEAR_COLOR, 4, prev_clear);
    if (paints_swapped) {
        s5_fw_vg_set_paint(prev_pfill, VG_FILL_PATH);
        s5_fw_vg_set_paint(prev_pstrk, VG_STROKE_PATH);
    }
    s5_fw_vg_setf(VG_STROKE_LINE_WIDTH, prev_lw_f32);
    s5_fw_vg_seti(VG_STROKE_JOIN_STYLE, prev_join);
    s5_fw_vg_seti(VG_FILL_RULE, prev_frule);
    s5_fw_vg_seti(VG_IMAGE_QUALITY, prev_iqual);
    s5_fw_vg_seti(VG_RENDERING_QUALITY, prev_rqual);
    s5_fw_vg_seti(VG_IMAGE_MODE, prev_imode);
    s5_fw_vg_seti(VG_BLEND_MODE, prev_blend);
    s5_fw_vg_seti(VG_COLOR_TRANSFORM, prev_ctrans);
    s5_fw_vg_seti(VG_SCISSORING, prev_scissor);
    s5_fw_vg_seti(VG_MASKING, prev_masking);
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_STROKE_P2U); s5_fw_vg_load_matrix(mat_spaint);
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_FILL_P2U);   s5_fw_vg_load_matrix(mat_fpaint);
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_IMAGE_U2S);  s5_fw_vg_load_matrix(mat_img);
    s5_fw_vg_seti(VG_MATRIX_MODE, (int32_t)VG_MATRIX_PATH_U2S);   s5_fw_vg_load_matrix(mat_path);
    s5_fw_vg_seti(VG_MATRIX_MODE, prev_mmode);
    (void)ui_check_vg_err(S5_UI_VG_STAGE_RESTORE, cur_ctx, surf);

out_unlock:
#ifndef S5_HOST_TEST
    s5_dmb_sy();
    __sync_lock_release(&s_render_busy);
#else
    s_render_busy = 0u;
#endif
}
