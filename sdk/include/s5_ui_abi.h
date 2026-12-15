#ifndef S5_UI_ABI_H
#define S5_UI_ABI_H

#include <stdint.h>

/* ============================================================================
 * Lumix DC-S5 (V2.9) DevKit Dynamic UI Framework ABI
 *
 * Design baseline: LUMIX_UI_DESIGN_SPEC.md
 *   - Pure Black (#000000) + Solid Panasonic Amber (#F0AD14) highlight
 *   - Source Han Sans SC / Noto Sans SC 8-bit anti-aliased OpenVG atlas
 *   - Full-Screen Official Replica + Right-Pane Fusion dual modes
 *   - Entry: Setup -> Others -> Online Manual (0x01CA, 0x0685942A), dynamically
 *            renamed via 05_postboot1 string-lookup hooks (0x073636F2 / 0x073636AC)
 *            to "Luminol" (0 bytes patched in 20_osdover.bin!)
 *   - 3-Tier Dynamic Refresh:
 *       L1: Event-driven immediate commit_ui() (0% idle CPU/GPU)
 *       L2: Plugin/Hook Push via api->ui_invalidate() (throttled)
 *       L3: Periodic Live Ticker (default cap 10Hz=100ms, per-item min 50ms=20Hz)
 *           with FNV-1a dirty-diff suppression (skips GPU redraw when unchanged)
 * ============================================================================ */

#define S5_UI_STATE_MAGIC         0x49553553u /* "S5UI" */
#define S5_UI_CFG_MAGIC           0x4B443553u /* "S5DK" */
#define S5_UI_CFG_VERSION         1u

#define S5_UI_MAX_PAGES           64u
#define S5_UI_MAX_ITEMS          512u        /* Promoted lazily to s5_heap when >32 items */
#define S5_UI_MAX_HUDS           24u
#define S5_UI_PAGE_MAX_VIS        64u        /* Max visible items collected per page */
#define S5_UI_NAV_DEPTH           3u
#define S5_UI_ROWS_PER_PAGE       7u         /* No bottom footer bar -> 7 crisp rows fit cleanly */
#define S5_UI_RAIL_ROWS_MAX       7u         /* Visible slots per vertical L1/L2 rail */
#define S5_UI_VAL_TEXT_MAX        64u
#define S5_UI_TOAST_MAX           48u
#define S5_UI_DIALOG_TITLE_MAX    48u
#define S5_UI_DIALOG_MSG_MAX      160u
#define S5_UI_DIALOG_BTN_MAX      24u

/* Focus column inside the left-rail control panel */
#define S5_UI_FOCUS_L1            0u         /* Left primary vertical rail (一级菜单) */
#define S5_UI_FOCUS_L2            1u         /* Left secondary vertical rail (二级菜单) */
#define S5_UI_FOCUS_LIST          2u         /* Right content list (右侧条目列表) */

#define S5_UI_DEFAULT_REFRESH_MS  100u        /* 10 Hz default Live Ticker cap */
#define S5_UI_MIN_REFRESH_MS      50u         /* 20 Hz hard upper frequency limit */
#define S5_UI_POLL_TICK_MS        20u         /* Nominal physical key poll tick (~50 Hz) */

typedef int32_t S5UiHandle;
#define S5_UI_INVALID_HANDLE      ((S5UiHandle)-1)
#define S5_UI_PAGE_ROOT           ((S5UiHandle)0)

/* 6 standard declarative row widgets (LUMIX_UI_DESIGN_SPEC.md Section 4) */
typedef enum {
    S5_UI_TOGGLE  = 0u, /* Boolean switch: 开启 / 关闭 */
    S5_UI_ENUM    = 1u, /* String enum list < value > */
    S5_UI_INT     = 2u, /* Integer stepper (min..max, step, fast_step, unit) */
    S5_UI_ACTION  = 3u, /* One-shot button callback (执行 >) */
    S5_UI_SUBPAGE = 4u, /* Push child page onto 3-level navigation stack */
    S5_UI_INFO    = 5u, /* Read-only status / live telemetry row (no > arrow) */
} S5UiItemKind;

/* Item behavior flags */
#define S5_UI_FLAG_NONE           0x00u
#define S5_UI_FLAG_PERSIST        0x01u /* Auto-persist to A:\S5_DEVKIT.CFG TLV */
#define S5_UI_FLAG_HIGHLIGHT_ON   0x02u /* Render non-zero value in bright white when unselected */
#define S5_UI_FLAG_LIVE           0x04u /* Enable L3 periodic dynamic refresh with dirty-diff */
#define S5_UI_FLAG_DISABLED       0x08u /* Greyed-out read-only */

/* Config status badge in header */
#define S5_UI_CFG_DEFAULT         0u    /* 默认 */
#define S5_UI_CFG_LOADED          1u    /* SD卡已加载 */
#define S5_UI_CFG_SAVED           2u    /* SD卡已保存 */
#define S5_UI_CFG_DIRTY           3u    /* 未保存 */
#define S5_UI_CFG_NO_SD           4u    /* 无SD卡 */

/* Text color IDs for HUD gfx_draw_text */
#define S5_UI_COL_WHITE           0u
#define S5_UI_COL_DARK            1u
#define S5_UI_COL_MUTED           2u
#define S5_UI_COL_AMBER           3u
#define S5_UI_COL_GREEN           4u
#define S5_UI_COL_RED             5u
#define S5_UI_COL_CYAN            6u

/* Standard UI key codes (matching verified DC-S5 V2.9 0x0663EB5A / 0x06F10054 table:
 *   b0 0x01=LEFT->3, 0x02=RIGHT->4, 0x04=UP->5, 0x08=DOWN->6, 0x10=CENTER->7) */
#define S5_UI_KEY_LEFT            3u
#define S5_UI_KEY_RIGHT           4u
#define S5_UI_KEY_UP              5u
#define S5_UI_KEY_DOWN            6u
#define S5_UI_KEY_CENTER          7u
#define S5_UI_KEY_PLAY            8u
#define S5_UI_KEY_DISP            12u
#define S5_UI_KEY_Q_MENU          15u
#define S5_UI_KEY_DIAL_L          16u        /* Top Front/Rear Dial CCW (step -1 in list / up in rail) */
#define S5_UI_KEY_DIAL_R          17u        /* Top Front/Rear Dial CW  (step +1 in list / down in rail) */
#define S5_UI_KEY_DELETE          18u        /* b0 0x00000080 / b1 0x00004000 / touch pkt[19] 0x840 (Back / Trash / LiveView Fn1) */
#define S5_UI_KEY_SHUTTER_HALF    19u        /* b0 0x00000100 (S1 Half-Shutter) */
#define S5_UI_KEY_SHUTTER_FULL    20u        /* b0 0x00000200 (S2 Full-Shutter) */
#define S5_UI_KEY_AF_ON           21u        /* b0 0x00000400 (AF/AE Lock / AF-ON) */
#define S5_UI_KEY_MOVIE           22u        /* b0 0x00000800 (REC) */
#define S5_UI_KEY_LVF             23u        /* b0 0x00004000 (LCD/EVF) */
#define S5_UI_KEY_FN1             24u        /* b0 0x00080000 (Top-deck Fn1) */
#define S5_UI_KEY_FN2             25u        /* b0 0x00100000 (Front Fn2) */
#define S5_UI_KEY_ISO             26u        /* b0 0x00800000 */
#define S5_UI_KEY_WB              27u        /* b0 0x01000000 */
#define S5_UI_KEY_EXPOSE          28u        /* b0 0x02000000 (+/-) */
#define S5_UI_KEY_DELETE_LONG     29u        /* b1 0x00001000 (Long-press Delete/Back) */
#define S5_UI_KEY_AF_MODE         30u        /* b0 0x00020000 (KEY_AF_MF: rear [•] AF Mode / Focus Point) */
#define S5_UI_KEY_FN3             31u        /* b0 0x00200000 (KEY_FUNCTION_3) */
#define S5_UI_KEY_SET             58u
#define S5_UI_KEY_OPEN_PANEL      0x100u     /* DevLink synthetic action: open Luminol panel */
#define S5_UI_KEY_CLOSE_PANEL     0x101u     /* DevLink synthetic action: close Luminol panel */

/* Declarative UI item descriptor passed to api->ui_register_item() */
typedef struct S5UiItemSpec {
    uint32_t           plugin_fourcc; /* Namespace FourCC e.g. 'ALPH', 'BETA' */
    uint16_t           item_id;       /* Unique ID within plugin_fourcc (persisted key) */
    uint8_t            kind;          /* S5UiItemKind */
    uint8_t            flags;         /* S5_UI_FLAG_* */
    const char        *label;         /* Left-aligned UTF-8 label */

    /* S5_UI_ENUM parameters */
    const char *const *enum_labels;
    uint8_t            enum_count;
    uint8_t            reserved[3];

    /* S5_UI_INT parameters */
    int16_t            int_min;
    int16_t            int_max;
    int16_t            int_step;
    int16_t            int_fast_step;
    const char        *int_unit;      /* Optional suffix e.g. "Mbps", "ms", "%" */

    /* S5_UI_SUBPAGE target */
    S5UiHandle         target_page;

    /* L3 Dynamic Refresh interval (ms); 0 = use S5_UI_DEFAULT_REFRESH_MS (100ms) when FLAG_LIVE set */
    uint16_t           refresh_ms;
    uint16_t           reserved2;

    /* Callbacks & private plugin context (all optional -> NULL allowed) */
    void              *ctx;
    int32_t          (*get_val)(void *ctx);
    void             (*set_val)(void *ctx, int32_t new_val);
    void             (*on_action)(void *ctx);
    void             (*format_val)(void *ctx, char *buf, uint32_t max_len);
    int              (*is_visible)(void *ctx);
} S5UiItemSpec;

/* Independent viewfinder HUD overlay descriptor passed to api->ui_register_hud() */
typedef struct S5UiHudSpec {
    uint32_t    plugin_fourcc;
    const char *name;
    uint16_t    refresh_ms;           /* 0 = passive camera cadence, >=50 = L3 periodic refresh */
    uint16_t    reserved;
    void       *ctx;
    void      (*on_render)(void *ctx, int32_t surf_w, int32_t surf_h);
    int       (*on_key)(void *ctx, uint32_t key); /* return 1=consumed, 0=passthrough */
} S5UiHudSpec;

/* Modal dialog / popup descriptor passed to api->ui_show_dialog() */
typedef struct S5UiDialogSpec {
    const char *title;            /* Popup header title (UTF-8) */
    const char *message;          /* Body text (UTF-8, supports '\n' line breaks up to 3 lines) */
    const char *btn_left;         /* Button 0 label (default "取消" if 2 buttons, or "确定" if 1 button) */
    const char *btn_right;        /* Button 1 label (NULL -> single-button alert popup; non-NULL -> 2-button confirm) */
    uint8_t     default_btn;      /* Initial focused button: 0=left, 1=right */
    uint8_t     reserved[3];
    void       *ctx;
    void      (*on_result)(void *ctx, int32_t btn_idx); /* 0=left, 1=right, -1=cancelled via Q/BACK */
} S5UiDialogSpec;

/* Read-only snapshot of active modal dialog for renderer */
typedef struct {
    uint8_t active;
    uint8_t btn_count;            /* 1 or 2 */
    uint8_t focus_btn;            /* 0 or 1 */
    uint8_t pad;
    char    title[S5_UI_DIALOG_TITLE_MAX];
    char    message[S5_UI_DIALOG_MSG_MAX];
    char    btn_labels[2][S5_UI_DIALOG_BTN_MAX];
} S5UiDialogView;

/* Read-only snapshot of left vertical L1/L2 rails & focus zone for renderer */
typedef struct {
    uint8_t    focus_zone;        /* S5_UI_FOCUS_L1 / L2 / LIST */
    uint8_t    has_l2;            /* 1 if active L1 tab has >=1 L2 sub-tabs */
    uint8_t    l1_count;
    uint8_t    l1_sel;
    uint8_t    l1_scroll;
    uint8_t    l2_count;
    uint8_t    l2_sel;
    uint8_t    l2_scroll;
    S5UiHandle l1_ids[S5_UI_MAX_PAGES];
    S5UiHandle l2_ids[S5_UI_MAX_PAGES];
    S5UiHandle active_l1;
    S5UiHandle active_l2;         /* S5_UI_INVALID_HANDLE if !has_l2 */
} S5UiRailView;

/* Observable UI runtime telemetry (exported for QEMU & host verification) */
typedef struct {
    uint32_t magic;                   /* S5_UI_STATE_MAGIC */
    uint8_t  visible;                 /* 0=closed, 1=control panel open */
    uint8_t  dialog_open;             /* 0=none, 1=modal dialog popup active */
    uint8_t  cfg_status;              /* S5_UI_CFG_* */
    uint8_t  nav_depth;               /* 1..S5_UI_NAV_DEPTH */
    uint8_t  page_count;
    uint8_t  item_count;
    uint8_t  hud_count;
    uint8_t  dirty;
    uint32_t now_ms;                  /* Monotonic tick clock (ms) */
    uint32_t open_count;
    uint32_t render_count;
    uint32_t key_events;
    uint32_t blocked_phys_events;     /* Anti-penetration interceptions */
    uint32_t total_commits;           /* commit_ui() calls issued */
    uint32_t live_tick_checks;        /* L3 ticker evaluations */
    uint32_t live_diff_redraws;       /* L3 redraws triggered because content changed */
    uint32_t live_skipped_nochange;   /* L3 ticks skipped because content hash unchanged */
    uint32_t cfg_loaded_records;
    uint32_t cfg_saved_records;
    uint32_t gpu_ready;
    uint32_t paint_fill;
    uint32_t paint_stroke;
    uint32_t img_white;
    uint32_t img_dark;
    uint32_t img_muted;
    /* EGL/OpenVG lifecycle & diagnostic telemetry (appended; preserves all prior offsets!) */
    uint32_t gpu_ctx;                 /* EGLContext that owns paint_fill/paint_stroke/img_white */
    uint32_t gpu_dpy;                 /* EGLDisplay that owns GPU assets */
    uint32_t gpu_epoch;               /* egl_epoch when GPU assets were created */
    uint32_t egl_epoch;               /* Incremented on every eglDestroyContext / eglTerminate */
    uint32_t egl_destroy_ctx_cnt;     /* Total eglDestroyContext calls observed */
    uint32_t egl_terminate_cnt;       /* Total eglTerminate calls observed */
    uint32_t gpu_reinit_cnt;          /* Total times GPU assets were created/recreated */
    uint32_t render_skip_cnt;         /* Swaps skipped (wrong API/ctx/surface/re-entrant/init fail) */
    uint32_t vg_err_cnt;              /* Total non-zero vgGetError() observations */
    uint32_t last_vg_err;             /* Most recent non-zero vgGetError() code */
    uint32_t last_vg_stage;           /* 1=pre, 2=init, 3=save, 4=draw, 5=restore */
    uint32_t last_egl_err;            /* Most recent non-EGL_SUCCESS eglGetError() code */
    uint32_t cache_evict_inter;       /* Inter-frame vgFinish() glyph cache evictions */
    uint32_t cache_evict_intra;       /* Intra-frame vgFinish() overflow evictions (>128 glyphs) */
    uint32_t pb1_heal_cnt;            /* 05_postboot1.bin hook self-heal count */
    uint32_t diag_flush_cnt;          /* Number of UI-initiated unified S5_DK.LOG flushes to SD */
    uint32_t total_item_count;        /* Exact active item count (>255 safe; item_count saturates at 255) */
} S5UiRuntimeState;

/* OpenVG error checkpoint stage IDs (stored in g_ui_state.last_vg_stage) */
#define S5_UI_VG_STAGE_PRE        1u
#define S5_UI_VG_STAGE_INIT       2u
#define S5_UI_VG_STAGE_SAVE       3u
#define S5_UI_VG_STAGE_DRAW       4u
#define S5_UI_VG_STAGE_RESTORE    5u

/* Render skip reason codes logged via s5_ui_diag_event("SKIP", reason, a, b) */
#define S5_UI_SKIP_REENTRANT      1u
#define S5_UI_SKIP_NOT_VG_API     2u
#define S5_UI_SKIP_NO_CTX         3u
#define S5_UI_SKIP_SURF_MISMATCH  4u
#define S5_UI_SKIP_INIT_FAIL      5u

/* Real-hardware UI diagnostic telemetry (dumped to unified A:\S5_DK.LOG when Debug Log is ON) */
#define S5_UI_DIAG_MAX_KEYS  16u
#define S5_UI_DIAG_MAX_ROWS  4u
#define S5_UI_DIAG_MAX_EVTS  24u

typedef struct {
    uint32_t ms;
    char     tag[4];
    uint32_t a;
    uint32_t b;
    uint32_t c;
} S5UiDiagEventRec;

typedef struct {
    uint32_t b0_trig;
    uint32_t b0_rep;
    uint32_t b1_trig;
    uint32_t b2_trig;
    uint8_t  key;
    uint8_t  zone_before;
    uint8_t  zone_after;
    uint8_t  l1_sel;
    uint8_t  l2_sel;
    uint8_t  cursor;
    uint8_t  nav_depth;
    uint8_t  has_l2;
} S5UiDiagKeyRec;

typedef struct {
    int32_t lw;
    int32_t vw;
    int32_t lbl_w;
    int32_t val_w;
    int32_t val_rx;
} S5UiDiagRowRec;

typedef struct {
    uint8_t        captured;
    uint8_t        need_flush;
    uint8_t        key_count;
    uint8_t        key_head;
    uint32_t       dpy;
    uint32_t       surf;
    uint32_t       qw_ok;
    int32_t        qw_val;
    uint32_t       qh_ok;
    int32_t        qh_val;
    int32_t        used_w;
    int32_t        used_h;
    int32_t        prev_masking;
    int32_t        prev_scissor;
    uint32_t       mat_path_sx;
    uint32_t       mat_path_sy;
    uint32_t       mat_path_tx;
    uint32_t       mat_path_ty;
    uint32_t       mat_img_sx;
    uint32_t       mat_img_sy;
    uint32_t       mat_img_tx;
    uint32_t       mat_img_ty;
    uint16_t       pb1_osd_w;
    uint16_t       pb1_osd_h;
    uint32_t       pb1_mode_idx;
    uint32_t       pb1_vp_w;
    uint32_t       pb1_vp_h;
    int32_t        rx;
    int32_t        rw;
    uint8_t          row_count;
    uint8_t          evt_count;
    uint8_t          evt_head;
    uint8_t          pad;
    uint32_t         last_api;
    uint32_t         last_ctx;
    uint32_t         last_draw_surf;
    int32_t          prev_ctrans;
    S5UiDiagRowRec   rows[S5_UI_DIAG_MAX_ROWS];
    S5UiDiagKeyRec   keys[S5_UI_DIAG_MAX_KEYS];
    S5UiDiagEventRec events[S5_UI_DIAG_MAX_EVTS];
} S5UiDiagState;

extern S5UiRuntimeState g_ui_state;
extern S5UiDiagState    g_ui_diag;

int  s5_ui_flush_diag_log(void);
void s5_ui_diag_event(const char *tag, uint32_t a, uint32_t b, uint32_t c);
void s5_ui_on_egl_context_lost(uint32_t dpy, uint32_t ctx, int is_terminate);
int  s5_ui_is_rendering(void);
int  s5_ui_is_cb_active(void);

/* Internal Core <-> UI Manager API (linked into S5_DEVKIT.BIN) */
void       s5_ui_init(void);
void       s5_ui_install_phys_gate_hook(void);
void       s5_ui_install_hooks(void);
void       s5_ui_set_loading_owner(int32_t owner_slot);
void       s5_ui_rollback_owner(int32_t owner_slot);
void       s5_ui_finalize_boot(void);
void       s5_ui_shutdown(void);
void       s5_ui_shutdown_poweroff(void);

S5UiHandle s5_ui_add_l1_tab(const char *title, uint32_t plugin_fourcc);
S5UiHandle s5_ui_add_l2_tab(S5UiHandle l1_tab, const char *title);
S5UiHandle s5_ui_create_page(const char *title, uint32_t plugin_fourcc);
S5UiHandle s5_ui_register_item(S5UiHandle page, const S5UiItemSpec *spec);
int        s5_ui_unregister_item(S5UiHandle item);
S5UiHandle s5_ui_register_hud(const S5UiHudSpec *spec);
int        s5_ui_set_hud_visible(S5UiHandle hud, int visible);

void       s5_ui_invalidate(void);
void       s5_ui_mark_cfg_dirty(void);
void       s5_ui_toast(const char *utf8_msg, uint16_t duration_ms);
int        s5_ui_show_dialog(const S5UiDialogSpec *spec);
void       s5_ui_close_dialog(void);
int        s5_ui_is_dialog_open(void);
int        s5_ui_is_open(void);
void       s5_ui_open(S5UiHandle page);
void       s5_ui_close(int save_cfg);

/* Input & Dynamic Refresh entrypoints (also directly callable by tests) */
int        s5_ui_handle_key(uint32_t key);
int        s5_ui_inject_key(uint32_t key);
int        s5_ui_drain_injected_key(void);
void       s5_ui_on_poll_tick(uint32_t elapsed_ms);
int        s5_ui_cfg_load(void);
int        s5_ui_cfg_load_owner(int32_t owner_slot);
int        s5_ui_cfg_save(void);
void       s5_ui_reset_defaults(void);
void       s5_ui_refresh_system_pages(void);
void       s5_ui_request_system_refresh(void);
void       s5_ui_process_pending_ops(void);
void       s5_ui_flush_pre_poweroff(void);
int        s5_ui_is_mutating(void);

/* Renderer entrypoints (implemented in s5_ui_render.c) */
void       s5_ui_ensure_cjk_font(void);
void       s5_ui_render_reset(void);
void       s5_ui_render_shutdown(void);
void       s5_ui_render_overlay(uint32_t dpy, uint32_t surf);
void       s5_ui_gfx_fill_rrect(int32_t x, int32_t y, int32_t w, int32_t h, int32_t r, uint32_t rgba8);
void       s5_ui_gfx_draw_text(int32_t x, int32_t y, uint8_t style, uint8_t color_id, const char *utf8);
int32_t    s5_ui_gfx_measure_text(uint8_t style, const char *utf8);
/* 一次画 n 个同色实心矩形：xywh 指向 4*n 个 int16（x, y, w, h，屏幕左上原点）。
 * 走单次 draw_path_dmp，给"小位图"（水印取景预览）用——逐个调 fill_rrect 要几百次。 */
void       s5_ui_gfx_fill_rects(const int16_t *xywh, uint32_t n, uint32_t rgba8);

/* Renderer data accessors exposed by s5_ui_mgr.c */
const char *s5_ui_get_page_title(S5UiHandle page);
S5UiHandle  s5_ui_get_current_page(void);
void        s5_ui_get_nav_view(uint32_t *out_cursor, uint32_t *out_scroll_top,
                               S5UiHandle *out_stack, uint32_t *out_depth);
void        s5_ui_get_rail_view(S5UiRailView *out_view);
uint32_t    s5_ui_collect_visible_items(S5UiHandle page, S5UiHandle *out_ids, uint32_t max_ids);
const S5UiItemSpec *s5_ui_get_item_spec(S5UiHandle item);
int         s5_ui_get_item_spec_copy(S5UiHandle item, S5UiItemSpec *out_spec);
void        s5_ui_format_item_value(S5UiHandle item, char *buf, uint32_t max_len, int *out_is_active);
const char           *s5_ui_get_active_toast(void);
int                   s5_ui_snapshot_toast(char *out_buf, uint32_t max_len);
const S5UiDialogView *s5_ui_get_active_dialog(void);
int                   s5_ui_snapshot_dialog(S5UiDialogView *out_dlg);
void                  s5_ui_render_active_huds(int32_t surf_w, int32_t surf_h);
int         s5_ui_has_active_huds(void);

#endif /* S5_UI_ABI_H */
