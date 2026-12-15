/* Lumix DC-S5 (V2.9) DevKit Dynamic UI Manager
 *
 * Responsibilities:
 *   1. Runtime UI Registration Registry (Pages, 6 Standard Widgets, HUDs)
 *      - Strict LIST.TXT + init()-call registration ordering
 *      - Automatic owner-slot rollback if a plugin's s5_plugin_init() fails
 *      - Runtime unregister & dynamic is_visible() filtering
 *   2. 3-Level Navigation Stack & 6-Row Windowed Pagination
 *   3. 3-Tier Dynamic Refresh Engine:
 *      - L1: Event-driven immediate commit_ui() (0% idle CPU/GPU)
 *      - L2: Plugin/Hook Push via s5_ui_invalidate() (50ms throttle)
 *      - L3: Periodic Live Ticker (default cap 10Hz=100ms, per-item min 50ms=20Hz)
 *            with FNV-1a content dirty-diff suppression
 *   4. Pure-C Dynamic Hook Wiring (ZERO NAND patches, ZERO naked assembly):
 *      - 0x0685942A (Setup -> Others -> Online Manual -> "Luminol")
 *      - 0x06642F5C (Physical key poll ticker)
 *      - 0x0663EB5A / 0x0663E87E / 0x0663FE34 / 0x0663E3A6 (4-way anti-penetration)
 *      - 0x064759C6 (Soft key dispatch for QEMU / serial test injection)
 *      - 0x064C3CDA (eglSwapBuffers OpenVG overlay)
 *   5. Unified Key-Value Config Persistence via s5_kv (A:\S5_UD_A.BIN / S5_UD_B.BIN)
 */
#include "s5_ui_abi.h"
#include "s5_key_abi.h"
#include "s5_plugin_abi.h"
#include "s5_kv_abi.h"
#include "s5_heap_abi.h"
#include "s5_sched_abi.h"
#include "s5_sdk.h"
#include "common/s5_bits.h"

#define VA_ONLINE_MANUAL_CALL   0x0685942Au
#define VA_SOFT_KEY_CALL        0x064759C6u
#define VA_UI_HEARTBEAT_CALL    0x06475E62u /* uiTSK loop BL 0x06832C1C (runs ~100 Hz even when idle!) */
#define VA_PHYS_KEY_GATE_CALL   0x06642F5Cu
#define VA_RTOS_SYSTIM_MS       0x08AB6394u /* Real-HW verified 1,000 Hz 1 ms monotonic SYSTIM counter */
#define VA_PHYS_DISPATCH_MAIN   0x0663EB5Au
#define VA_PHYS_DISPATCH_REP    0x0663E87Eu
#define VA_PHYS_DISPATCH_ALT    0x0663FE34u
#define VA_PHYS_DISPATCH_DIAL   0x0663E3A6u
#define VA_EGL_TERMINATE        0x064C111Cu
#define VA_EGL_DESTROY_CONTEXT  0x064C33EEu
#define VA_EGL_SWAP_BUFFERS     0x064C3CDAu
#define VA_OSD_GET_CHAR         0x073636ACu
#define VA_OSD_GET_STR          0x073636F2u

#define S5_OSD_STR_ID_ONLINE_MANUAL 0x084Au /* 2,122: 在线使用手册 / 線上手冊 / Online Manual */

#define S5_UI_FOURCC_SYS        0x53595335u /* "5SYS" */

#define S5_UI_PAGE_LEVEL_SUBPAGE  0u /* Standalone subpage pushed from S5_UI_SUBPAGE */
#define S5_UI_PAGE_LEVEL_L1       1u /* Left primary vertical rail tab (一级菜单) */
#define S5_UI_PAGE_LEVEL_L2       2u /* Left secondary vertical rail tab (二级菜单) */

typedef struct {
    uint8_t     used;
    int8_t      owner_slot;
    int8_t      parent_page; /* -1 for L1/subpage, or L1 handle for L2 */
    uint8_t     level;       /* S5_UI_PAGE_LEVEL_* */
    uint32_t    plugin_fourcc;
    const char *title;
} S5UiPageSlot;

typedef struct {
    uint8_t      used;
    int8_t       owner_slot;
    uint8_t      page_id;
    uint8_t      has_default;
    int32_t      default_val;
    uint32_t     last_check_ms;
    uint32_t     last_hash;
    uint8_t      has_hash;
    uint8_t      pad2[3];
    S5UiItemSpec spec;
} S5UiItemSlot;

typedef struct {
    uint8_t     used;
    int8_t      owner_slot;
    uint8_t     visible;
    uint8_t     pad;
    uint32_t    last_check_ms;
    S5UiHudSpec spec;
} S5UiHudSlot;

typedef struct {
    S5UiHandle page;
    uint32_t   cursor;
    uint32_t   scroll_top;
} S5UiNavFrame;

S5UiRuntimeState g_ui_state;
S5UiDiagState    g_ui_diag;

#define S5_UI_INLINE_PAGES 16u
#define S5_UI_INLINE_ITEMS 32u

static S5UiPageSlot  s_pages_inline[S5_UI_INLINE_PAGES];
static S5UiItemSlot  s_items_inline[S5_UI_INLINE_ITEMS];
static S5UiPageSlot *s_pages         = s_pages_inline;
static S5UiItemSlot *s_items         = s_items_inline;
static uint32_t      s_page_cap      = S5_UI_INLINE_PAGES;
static uint32_t      s_item_cap      = S5_UI_INLINE_ITEMS;
static uint8_t       s_pages_on_heap = 0u;
static uint8_t       s_items_on_heap = 0u;
static S5UiHudSlot   s_huds[S5_UI_MAX_HUDS];
static S5UiNavFrame  s_nav[S5_UI_NAV_DEPTH];
#define S5_UI_DIAG_BUF_CAP  3072u
#ifndef S5_HOST_TEST
static uint32_t     s_last_diag_flush_ms = 0u;
#endif

static int32_t  s_loading_owner = -1;
static uint32_t s_last_commit_ms = 0u;
static volatile uint32_t s_ui_cb_depth = 0u;

int s5_ui_is_cb_active(void) {
    s5_dmb_sy();
    return s_ui_cb_depth != 0u;
}
#ifndef S5_HOST_TEST
static uint32_t s_poll_seq = 0u;
static uint32_t s_last_consumed_seq = 0u;
static uint32_t s_key_dispatched_seq = 0u;
static uint32_t s_hud_blocked_seq = 0u;
static uint32_t s_open_guard_until_ms = 0u;
static uint32_t s_last_hw_ms = 0u;
static uint32_t s_last_hb_ms = 0u;
static uint8_t  s_hw_ms_init = 0u;
static uint8_t  s_hb_div     = 0u;
static uint8_t  s_boot_hb_logged = 0u;
#endif

static char     s_toast_msg[S5_UI_TOAST_MAX];
static uint32_t s_toast_expire_ms = 0u;
static volatile uint8_t s_toast_commit_req = 0u;
static volatile uint32_t s_toast_seq = 0u;

static S5UiDialogView s_dialog;
static volatile uint32_t s_dialog_seq = 0u;
static void          *s_dialog_ctx = 0;
static void         (*s_dialog_cb)(void *ctx, int32_t btn_idx) = 0;

static S5UiHandle     s_sys_l2_plgs   = S5_UI_INVALID_HANDLE;
static S5UiHandle     s_sys_l2_keymap = S5_UI_INVALID_HANDLE;
static char           s_act_labels[S5_KEY_MAX_ACTIONS][32];
static char                 s_plg_row_labels[2][S5_PLUGIN_CATALOG_MAX][S5_PLUGIN_NAME_MAX];
static S5PluginCatalogEntry s_plg_snap[S5_PLUGIN_CATALOG_MAX];
static uint8_t              s_plg_label_bank      = 0u;
static S5TaskMutex          s_ui_sys_lock         = S5_TASK_MUTEX_INIT;
static S5TaskMutex          s_ui_tbl_lock         = S5_TASK_MUTEX_INIT;
static S5TaskMutex          s_list_flush_lock     = S5_TASK_MUTEX_INIT;
static volatile uint32_t    s_ui_item_seq         = 0u;
static volatile uint32_t    s_ui_sys_mutating     = 0u;

#define UI_PLG_LIST_DEBOUNCE_MS 600u

static S5TryLock         s_plg_op_busy         = S5_TRYLOCK_INIT;
static volatile uint8_t  s_sys_refresh_pending = 0u;
static volatile uint8_t  s_plg_scan_pending    = 0u;
static volatile uint8_t  s_ui_poff_flushed     = 0u;
static volatile uint32_t s_plg_list_dirty      = 0u;
static volatile uint32_t s_plg_list_retry      = 0u;
static volatile uint8_t  s_plg_list_due_now    = 0u;
static volatile uint32_t s_plg_list_ms         = 0u;
static volatile uint8_t  s_plg_mgr_entered     = 0u;

static inline void ui_item_write_begin(void) {
    (void)s5_atomic_fetch_add_u32(&s_ui_item_seq, 1u);
    s5_dmb_sy();
}

static inline void ui_item_write_end(void) {
    s5_dmb_sy();
    (void)s5_atomic_fetch_add_u32(&s_ui_item_seq, 1u);
}

static S5UiHandle     s_mgr_vis_ids[S5_UI_PAGE_MAX_VIS];
static S5UiHandle     s_mgr_l1_ids[S5_UI_MAX_PAGES];
static S5UiHandle     s_mgr_l2_ids[S5_UI_MAX_PAGES];
static char           s_plg_dlg_msg[S5_UI_DIALOG_MSG_MAX];
static char           s_key_learn_msg[S5_UI_DIALOG_MSG_MAX];
static char           s_key_toast_buf[S5_UI_TOAST_MAX];
static S5KeyHandle    s_learn_target_act = S5_KEY_INVALID_HANDLE;

/* Left-rail focus & selection state (L1 primary rail + optional L2 secondary rail + right list) */
static uint8_t        s_focus_zone = S5_UI_FOCUS_LIST;
static uint8_t        s_l1_sel     = 0u;
static uint8_t        s_l1_scroll  = 0u;
static uint8_t        s_l2_sel     = 0u;
static uint8_t        s_l2_scroll  = 0u;

#ifndef S5_HOST_TEST
/* Dynamic hook next pointers & IDs */
typedef void     (*online_manual_fn)(uint32_t mode, uint32_t flag);
typedef void     (*soft_key_fn)(uint32_t *ev);
typedef void     (*ui_heartbeat_fn)(void);
typedef int      (*phys_gate_fn)(void);
typedef void     (*phys_disp_fn)(uint32_t *pkt);
typedef uint32_t (*egl_term_fn)(uint32_t dpy);
typedef uint32_t (*egl_destroy_ctx_fn)(uint32_t dpy, uint32_t ctx);
typedef uint32_t (*egl_swap_fn)(uint32_t dpy, uint32_t surf);
typedef const uint16_t *(*osd_get_str_fn)(uint32_t str_id);
typedef uint16_t (*osd_get_char_fn)(uint32_t str_id, uint32_t char_idx);

static online_manual_fn   s_next_online_manual = 0;
static soft_key_fn        s_next_soft_key      = 0;
static ui_heartbeat_fn    s_next_ui_heartbeat  = 0;
static phys_gate_fn       s_next_phys_gate     = 0;
static phys_disp_fn       s_next_phys_main     = 0;
static phys_disp_fn       s_next_phys_rep      = 0;
static phys_disp_fn       s_next_phys_alt      = 0;
static phys_disp_fn       s_next_phys_dial     = 0;
static egl_term_fn        s_next_egl_terminate = 0;
static egl_destroy_ctx_fn s_next_egl_destroy_ctx = 0;
static egl_swap_fn        s_next_egl_swap      = 0;
static osd_get_str_fn     s_next_osd_get_str   = 0;
static osd_get_char_fn    s_next_osd_get_char  = 0;

static S5HookId s_hk_online_manual   = S5_HOOK_INVALID_ID;
static S5HookId s_hk_soft_key        = S5_HOOK_INVALID_ID;
static S5HookId s_hk_ui_heartbeat    = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_gate       = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_main       = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_rep        = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_alt        = S5_HOOK_INVALID_ID;
static S5HookId s_hk_phys_dial       = S5_HOOK_INVALID_ID;
static S5HookId s_hk_egl_terminate   = S5_HOOK_INVALID_ID;
static S5HookId s_hk_egl_destroy_ctx = S5_HOOK_INVALID_ID;
static S5HookId s_hk_egl_swap        = S5_HOOK_INVALID_ID;
static S5HookId s_hk_osd_get_str     = S5_HOOK_INVALID_ID;
static S5HookId s_hk_osd_get_char    = S5_HOOK_INVALID_ID;

/* UTF-16LE dynamic menu label (ZERO 20_osdover.bin NAND modification; reverts to stock if SD removed!) */
static const uint16_t k_menu_title_luminol[8] = {
    'L','u','m','i','n','o','l', 0
};
#endif

/* ========================= SMALL FREESTANDING HELPERS ========================= */

static void ui_strcpy_lim(char *dst, const char *src, uint32_t max_len) {
    if (!dst || max_len == 0u) return;
    if (!src) { dst[0] = '\0'; return; }
    uint32_t i = 0u;
    while (i + 1u < max_len && src[i]) {
        dst[i] = src[i];
        i++;
    }
    /* Avoid splitting a multi-byte UTF-8 character ONLY when truncation lands mid-codepoint */
    if ((((uint8_t)src[i] & 0xC0u) == 0x80u) && i > 0u) {
        while (i > 0u && (((uint8_t)dst[i - 1u] & 0xC0u) == 0x80u))
            i--;
        if (i > 0u && ((uint8_t)dst[i - 1u] >= 0xC0u))
            i--;
    }
    dst[i] = '\0';
}

static void ui_strcat_lim(char *dst, const char *src, uint32_t max_len) {
    if (!dst || !src || max_len == 0u) return;
    uint32_t len = 0u;
    while (len < max_len && dst[len]) len++;
    if (len >= max_len) return;
    ui_strcpy_lim(dst + len, src, max_len - len);
}

static void ui_fmt_int(char *dst, uint32_t max_len, int32_t val) {
    if (!dst || max_len < 2u) return;
    char tmp[16];
    uint32_t k = 0u;
    uint32_t pos = 0u;
    uint32_t u;
    if (val < 0) {
        dst[pos++] = '-';
        u = (uint32_t)(-(val + 1)) + 1u;
    } else {
        u = (uint32_t)val;
    }
    if (u == 0u) {
        tmp[k++] = '0';
    } else {
        while (u > 0u && k < 12u) {
            tmp[k++] = (char)('0' + (u % 10u));
            u /= 10u;
        }
    }
    while (k > 0u && pos + 1u < max_len)
        dst[pos++] = tmp[--k];
    dst[pos] = '\0';
}

static uint32_t ui_fnv1a(uint32_t h, const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0u; i < len; ++i) {
        h ^= data[i];
        h *= 16777619u;
    }
    return h;
}

static void ui_commit_now(int force) {
    if (!force) {
        uint32_t dt = g_ui_state.now_ms - s_last_commit_ms;
        if (s_last_commit_ms != 0u && dt < S5_UI_MIN_REFRESH_MS) {
            g_ui_state.dirty = 1u;
            return;
        }
    }
    g_ui_state.dirty = 0u;
    s_last_commit_ms = g_ui_state.now_ms;
    g_ui_state.total_commits++;
    s5_fw_commit_ui();
}

/* ========================= DYNAMIC TWO-TIER TABLE MANAGEMENT ========================= */

static void ui_set_total_items(uint32_t total) {
    g_ui_state.total_item_count = total;
    g_ui_state.item_count = (total > 255u) ? 255u : (uint8_t)total;
}

static void ui_release_heap_tables(void) {
    S5UiPageSlot *old_pages = (s_pages_on_heap && s_pages && s_pages != s_pages_inline) ? s_pages : 0;
    S5UiItemSlot *old_items = (s_items_on_heap && s_items && s_items != s_items_inline) ? s_items : 0;

    if (old_pages || old_items) {
#ifndef S5_HOST_TEST
        /* Drain in-flight EGL renders & UI callbacks BEFORE shrinking cap / swapping pointers
         * so concurrent ui_load_pages()/ui_load_items() readers never pair old cap with inline ptr! */
        for (uint32_t w = 0u; (s5_ui_is_rendering() || s5_ui_is_cb_active()) && w < 200u; w += 2u)
            s5_yield_ms(2u);
        /* Safety-first: if a render pass or callback is still active after timeout, skip shrink & free */
        if (s5_ui_is_rendering() || s5_ui_is_cb_active())
            return;
#endif
    }

    /* Shrink capacities FIRST with release barrier, then switch pointers back to static inline tables! */
    s_page_cap      = S5_UI_INLINE_PAGES;
    s_item_cap      = S5_UI_INLINE_ITEMS;
    s5_dmb_sy();
    s_pages         = s_pages_inline;
    s_items         = s_items_inline;
    s_pages_on_heap = 0u;
    s_items_on_heap = 0u;
    s5_dmb_sy();

    if (old_pages || old_items) {
#ifndef S5_HOST_TEST
        /* Re-drain after pointer swap before releasing dynamic backing memory */
        for (uint32_t w = 0u; (s5_ui_is_rendering() || s5_ui_is_cb_active()) && w < 200u; w += 2u)
            s5_yield_ms(2u);
        if (s5_ui_is_rendering() || s5_ui_is_cb_active())
            return;
#endif
        S5HeapStats hs;
        s5_heap_get_stats(&hs);
        if (hs.alloc_count != 0u) {
            if (old_pages) s5_heap_free(old_pages);
            if (old_items) s5_heap_free(old_items);
        }
    }
}

/* Acquire-paired table readers: pairs with ui_promote_*() release barriers so any reader
 * observing the promoted capacity is guaranteed to observe the promoted heap pointer. */
static inline uint32_t ui_load_pages(S5UiPageSlot **out_ptr) {
    uint32_t cap = *(const volatile uint32_t *)&s_page_cap;
    s5_dmb_sy();
    *out_ptr = *(S5UiPageSlot *const volatile *)&s_pages;
    return cap;
}

static inline uint32_t ui_load_items(S5UiItemSlot **out_ptr) {
    uint32_t cap = *(const volatile uint32_t *)&s_item_cap;
    s5_dmb_sy();
    *out_ptr = *(S5UiItemSlot *const volatile *)&s_items;
    return cap;
}

static int8_t ui_resolve_owner(uintptr_t caller_pc, const void *hint_ptr) {
    if (hint_ptr) {
        int32_t by_hint = s5_plugin_find_owner_by_pc((uintptr_t)hint_ptr & ~(uintptr_t)1u);
        if (by_hint >= 0) return (int8_t)by_hint;
    }
    if (caller_pc != 0u) {
        int32_t by_pc = s5_plugin_find_owner_by_pc(caller_pc & ~(uintptr_t)1u);
        if (by_pc >= 0) return (int8_t)by_pc;
    }
    return (int8_t)s_loading_owner;
}

static int ui_promote_pages(void) {
    if (s_pages_on_heap || s_page_cap >= S5_UI_MAX_PAGES)
        return 0;
    uint32_t bytes = S5_UI_MAX_PAGES * (uint32_t)sizeof(S5UiPageSlot);
    S5UiPageSlot *buf = (S5UiPageSlot *)s5_heap_alloc_for_owner(bytes, 8u, -1);
    if (!buf)
        return 0;
    uint8_t *dst = (uint8_t *)buf;
    const uint8_t *src = (const uint8_t *)s_pages;
    uint32_t copy_bytes = s_page_cap * (uint32_t)sizeof(S5UiPageSlot);
    for (uint32_t i = 0u; i < copy_bytes; ++i) dst[i] = src[i];
    for (uint32_t i = copy_bytes; i < bytes; ++i) dst[i] = 0u;
    s5_dmb_sy();
    s_pages = buf;
    s5_dmb_sy();
    s_page_cap = S5_UI_MAX_PAGES;
    s_pages_on_heap = 1u;
    s5_dmb_sy();
    return 1;
}

static int ui_promote_items(void) {
    if (s_items_on_heap || s_item_cap >= S5_UI_MAX_ITEMS)
        return 0;
    uint32_t bytes = S5_UI_MAX_ITEMS * (uint32_t)sizeof(S5UiItemSlot);
    S5UiItemSlot *buf = (S5UiItemSlot *)s5_heap_alloc_for_owner(bytes, 8u, -1);
    if (!buf)
        return 0;
    uint8_t *dst = (uint8_t *)buf;
    const uint8_t *src = (const uint8_t *)s_items;
    uint32_t copy_bytes = s_item_cap * (uint32_t)sizeof(S5UiItemSlot);
    for (uint32_t i = 0u; i < copy_bytes; ++i) dst[i] = src[i];
    for (uint32_t i = copy_bytes; i < bytes; ++i) dst[i] = 0u;
    s5_dmb_sy();
    s_items = buf;
    s5_dmb_sy();
    s_item_cap = S5_UI_MAX_ITEMS;
    s_items_on_heap = 1u;
    s5_dmb_sy();
    return 1;
}

/* ========================= NAV & ITEM FILTERING ========================= */

static int ui_item_is_visible_slot(uint32_t idx) {
    S5UiItemSpec sp_copy;
    if (!s5_ui_get_item_spec_copy((S5UiHandle)idx, &sp_copy))
        return 0;
    if (sp_copy.is_visible) {
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
        s5_dmb_sy();
        int vis = sp_copy.is_visible(sp_copy.ctx) ? 1 : 0;
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        return vis;
    }
    return 1;
}

uint32_t s5_ui_collect_visible_items(S5UiHandle page, S5UiHandle *out_ids, uint32_t max_ids) {
    uint32_t n = 0u;
    S5UiPageSlot *pages = 0;
    S5UiItemSlot *items = 0;
    uint32_t pcap = ui_load_pages(&pages);
    if (page < 0 || (uint32_t)page >= pcap || !pages[page].used)
        return 0u;
    uint32_t icap = ui_load_items(&items);
    for (uint32_t i = 0u; i < icap && n < max_ids; ++i) {
        if (items[i].used && (S5UiHandle)items[i].page_id == page && ui_item_is_visible_slot(i)) {
            if (out_ids) out_ids[n] = (S5UiHandle)i;
            n++;
        }
    }
    return n;
}

static int ui_page_has_any_item(S5UiHandle page) {
    S5UiItemSlot *items = 0;
    uint32_t icap = ui_load_items(&items);
    for (uint32_t i = 0u; i < icap; ++i) {
        if (items[i].used && (S5UiHandle)items[i].page_id == page)
            return 1;
    }
    return 0;
}

static uint32_t ui_collect_l2_tabs(S5UiHandle l1_page, S5UiHandle *out_ids, uint32_t max_ids) {
    uint32_t n = 0u;
    S5UiPageSlot *pages = 0;
    uint32_t pcap = ui_load_pages(&pages);
    if (l1_page < 0 || (uint32_t)l1_page >= pcap || !pages[l1_page].used)
        return 0u;
    for (uint32_t p = 1u; p < pcap && n < max_ids; ++p) {
        if (pages[p].used &&
            pages[p].level == S5_UI_PAGE_LEVEL_L2 &&
            pages[p].parent_page == (int8_t)l1_page) {
            if (out_ids) out_ids[n] = (S5UiHandle)p;
            n++;
        }
    }
    return n;
}

static uint32_t ui_collect_l1_tabs(S5UiHandle *out_ids, uint32_t max_ids) {
    uint32_t n = 0u;
    S5UiPageSlot *pages = 0;
    uint32_t pcap = ui_load_pages(&pages);
    /* 1. Plugin-registered L1 tabs first (strict LIST.TXT order!) */
    for (uint32_t p = 1u; p < pcap && n < max_ids; ++p) {
        if (!pages[p].used || pages[p].level != S5_UI_PAGE_LEVEL_L1)
            continue;
        if (pages[p].plugin_fourcc == S5_UI_FOURCC_SYS)
            continue;
        if (out_ids) out_ids[n] = (S5UiHandle)p;
        n++;
    }
    /* 2. Legacy S5_UI_PAGE_ROOT (slot 0, "插件功能") ONLY if plugins registered items/L2 under it */
    if (n < max_ids && pcap > 0u && pages[0].used && pages[0].level == S5_UI_PAGE_LEVEL_L1 &&
        (ui_page_has_any_item(0) || ui_collect_l2_tabs(0, 0, 1u) > 0u)) {
        if (out_ids) out_ids[n] = (S5UiHandle)0;
        n++;
    }
    /* 3. Built-in system L1 tabs ("全局设置") always last */
    for (uint32_t p = 1u; p < pcap && n < max_ids; ++p) {
        if (!pages[p].used || pages[p].level != S5_UI_PAGE_LEVEL_L1)
            continue;
        if (pages[p].plugin_fourcc != S5_UI_FOURCC_SYS)
            continue;
        if (out_ids) out_ids[n] = (S5UiHandle)p;
        n++;
    }
    return n;
}

static void ui_clamp_rail_scroll(uint8_t sel, uint32_t count, uint8_t *io_scroll) {
    if (count <= S5_UI_RAIL_ROWS_MAX) {
        *io_scroll = 0u;
        return;
    }
    if (sel < *io_scroll)
        *io_scroll = sel;
    if (sel >= *io_scroll + S5_UI_RAIL_ROWS_MAX)
        *io_scroll = (uint8_t)(sel - S5_UI_RAIL_ROWS_MAX + 1u);
    if ((uint32_t)*io_scroll + S5_UI_RAIL_ROWS_MAX > count)
        *io_scroll = (uint8_t)(count - S5_UI_RAIL_ROWS_MAX);
}

static void ui_clamp_nav_top(void) {
    if (g_ui_state.nav_depth == 0u) {
        g_ui_state.nav_depth = 1u;
        s_nav[0].page = S5_UI_PAGE_ROOT;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
    }
    S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
    uint32_t count = s5_ui_collect_visible_items(top->page, 0, S5_UI_MAX_ITEMS);
    if (count == 0u) {
        top->cursor = 0u;
        top->scroll_top = 0u;
        return;
    }
    if (top->cursor >= count)
        top->cursor = count - 1u;
    if (top->cursor < top->scroll_top)
        top->scroll_top = top->cursor;
    if (top->cursor >= top->scroll_top + S5_UI_ROWS_PER_PAGE)
        top->scroll_top = top->cursor - S5_UI_ROWS_PER_PAGE + 1u;
    if (count <= S5_UI_ROWS_PER_PAGE) {
        top->scroll_top = 0u;
    } else if (top->scroll_top + S5_UI_ROWS_PER_PAGE > count) {
        top->scroll_top = count - S5_UI_ROWS_PER_PAGE;
    }
}

/* Zero-buffer L1/L2 rail lookup helpers (safe across DevLink & uiTSK without touching s_mgr_l1/l2_ids!) */
static int ui_l1_lookup(S5UiHandle target_l1, uint32_t want_idx,
                        S5UiHandle *out_handle, uint32_t *out_idx, uint32_t *out_cnt) {
    uint32_t n = 0u;
    int found = 0;
    S5UiHandle at_want = S5_UI_INVALID_HANDLE;
    S5UiPageSlot *pages = 0;
    uint32_t pcap = ui_load_pages(&pages);
    for (uint32_t p = 1u; p < pcap; ++p) {
        if (!pages[p].used || pages[p].level != S5_UI_PAGE_LEVEL_L1 ||
            pages[p].plugin_fourcc == S5_UI_FOURCC_SYS)
            continue;
        if ((S5UiHandle)p == target_l1) { found = 1; if (out_idx) *out_idx = n; }
        if (n == want_idx) at_want = (S5UiHandle)p;
        n++;
    }
    if (pcap > 0u && pages[0].used && pages[0].level == S5_UI_PAGE_LEVEL_L1 &&
        (ui_page_has_any_item(0) || ui_collect_l2_tabs(0, 0, 1u) > 0u)) {
        if (target_l1 == (S5UiHandle)0) { found = 1; if (out_idx) *out_idx = n; }
        if (n == want_idx) at_want = (S5UiHandle)0;
        n++;
    }
    for (uint32_t p = 1u; p < pcap; ++p) {
        if (!pages[p].used || pages[p].level != S5_UI_PAGE_LEVEL_L1 ||
            pages[p].plugin_fourcc != S5_UI_FOURCC_SYS)
            continue;
        if ((S5UiHandle)p == target_l1) { found = 1; if (out_idx) *out_idx = n; }
        if (n == want_idx) at_want = (S5UiHandle)p;
        n++;
    }
    if (out_handle) *out_handle = at_want;
    if (out_cnt) *out_cnt = n;
    return found;
}

static int ui_l2_lookup(S5UiHandle l1_page, S5UiHandle target_l2, uint32_t want_idx,
                        S5UiHandle *out_handle, uint32_t *out_idx, uint32_t *out_cnt) {
    uint32_t n = 0u;
    int found = 0;
    S5UiHandle at_want = S5_UI_INVALID_HANDLE;
    S5UiPageSlot *pages = 0;
    uint32_t pcap = ui_load_pages(&pages);
    for (uint32_t p = 1u; p < pcap; ++p) {
        if (pages[p].used && pages[p].level == S5_UI_PAGE_LEVEL_L2 &&
            pages[p].parent_page == (int8_t)l1_page) {
            if ((S5UiHandle)p == target_l2) { found = 1; if (out_idx) *out_idx = n; }
            if (n == want_idx) at_want = (S5UiHandle)p;
            n++;
        }
    }
    if (out_handle) *out_handle = at_want;
    if (out_cnt) *out_cnt = n;
    return found;
}

static void ui_reanchor_to_page_locked(S5UiHandle target_page, int preserve_cursor) {
    uint32_t l1_cnt = 0u;
    S5UiHandle first_l1 = S5_UI_INVALID_HANDLE;
    (void)ui_l1_lookup(S5_UI_INVALID_HANDLE, 0u, &first_l1, 0, &l1_cnt);
    if (l1_cnt == 0u) {
        s_l1_sel = 0u; s_l1_scroll = 0u;
        s_l2_sel = 0u; s_l2_scroll = 0u;
        g_ui_state.nav_depth = 1u;
        s_nav[0].page = S5_UI_PAGE_ROOT;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
        ui_clamp_nav_top();
        s5_dmb_sy();
        return;
    }

    int matched = 0;
    S5UiHandle target_l1 = S5_UI_INVALID_HANDLE;
    S5UiHandle target_l2 = S5_UI_INVALID_HANDLE;
    if (target_page >= 0 && (uint32_t)target_page < s_page_cap && s_pages[target_page].used) {
        if (s_pages[target_page].level == S5_UI_PAGE_LEVEL_L2) {
            target_l2 = target_page;
            target_l1 = (S5UiHandle)s_pages[target_page].parent_page;
        } else if (s_pages[target_page].level == S5_UI_PAGE_LEVEL_L1) {
            target_l1 = target_page;
        }
    }

    uint32_t l1_idx = 0u;
    if (target_l1 >= 0 && ui_l1_lookup(target_l1, 0u, 0, &l1_idx, &l1_cnt)) {
        if (target_l2 >= 0) {
            uint32_t l2_idx = 0u, l2_cnt = 0u;
            if (ui_l2_lookup(target_l1, target_l2, 0u, 0, &l2_idx, &l2_cnt)) {
                s_l1_sel = (uint8_t)l1_idx;
                ui_clamp_rail_scroll(s_l1_sel, l1_cnt, &s_l1_scroll);
                s_l2_sel = (uint8_t)l2_idx;
                ui_clamp_rail_scroll(s_l2_sel, l2_cnt, &s_l2_scroll);
                s_nav[0].page = target_l2;
                matched = 1;
            }
        } else {
            uint32_t l2_cnt = 0u;
            S5UiHandle first_l2 = S5_UI_INVALID_HANDLE;
            (void)ui_l2_lookup(target_l1, S5_UI_INVALID_HANDLE, 0u, &first_l2, 0, &l2_cnt);
            s_l1_sel = (uint8_t)l1_idx;
            ui_clamp_rail_scroll(s_l1_sel, l1_cnt, &s_l1_scroll);
            s_l2_sel = 0u; s_l2_scroll = 0u;
            s_nav[0].page = (l2_cnt > 0u && first_l2 >= 0) ? first_l2 : target_l1;
            matched = 1;
        }
    }

    if (!matched) {
        /* Fallback when target page disappeared or became hidden (e.g. empty S5_UI_PAGE_ROOT) */
        uint32_t l2_cnt = 0u;
        S5UiHandle first_l2 = S5_UI_INVALID_HANDLE;
        (void)ui_l2_lookup(first_l1, S5_UI_INVALID_HANDLE, 0u, &first_l2, 0, &l2_cnt);
        s_l1_sel = 0u; s_l1_scroll = 0u;
        s_l2_sel = 0u; s_l2_scroll = 0u;
        s_focus_zone = S5_UI_FOCUS_L1;
        g_ui_state.nav_depth = 1u;
        s_nav[0].page = (l2_cnt > 0u && first_l2 >= 0) ? first_l2 : first_l1;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
    } else if (!preserve_cursor) {
        g_ui_state.nav_depth = 1u;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
    }
    ui_clamp_nav_top();
    s5_dmb_sy();
}

static void ui_reanchor_to_page(S5UiHandle target_page, int preserve_cursor) {
    s5_mutex_lock(&s_ui_tbl_lock);
    ui_reanchor_to_page_locked(target_page, preserve_cursor);
    s5_mutex_unlock(&s_ui_tbl_lock);
}

static void ui_check_plg_mgr_transition(S5UiHandle content_page) {
    if (!g_ui_state.visible)
        return;
    if (s_sys_l2_plgs >= 0 && content_page == s_sys_l2_plgs) {
        if (!s_plg_mgr_entered) {
            s_plg_mgr_entered  = 1u;
            s_plg_scan_pending = 1u;
        }
    } else if (s_plg_mgr_entered) {
        s_plg_mgr_entered = 0u;
        if (s_plg_list_dirty || s_plg_list_retry)
            s_plg_list_due_now = 1u;
    }
}

static void ui_sync_active_content_page(int reset_list_cursor) {
    uint32_t l1_cnt = ui_collect_l1_tabs(s_mgr_l1_ids, S5_UI_MAX_PAGES);
    if (l1_cnt == 0u) {
        s_l1_sel = 0u; s_l1_scroll = 0u;
        s_l2_sel = 0u; s_l2_scroll = 0u;
        s_nav[0].page = S5_UI_PAGE_ROOT;
        if (reset_list_cursor) {
            g_ui_state.nav_depth = 1u;
            s_nav[0].cursor = 0u;
            s_nav[0].scroll_top = 0u;
        }
        ui_clamp_nav_top();
        ui_check_plg_mgr_transition(S5_UI_PAGE_ROOT);
        return;
    }

    if (s_l1_sel >= l1_cnt) s_l1_sel = (uint8_t)(l1_cnt - 1u);
    ui_clamp_rail_scroll(s_l1_sel, l1_cnt, &s_l1_scroll);
    S5UiHandle active_l1 = s_mgr_l1_ids[s_l1_sel];

    uint32_t l2_cnt = ui_collect_l2_tabs(active_l1, s_mgr_l2_ids, S5_UI_MAX_PAGES);
    S5UiHandle content_page = active_l1;
    if (l2_cnt > 0u) {
        if (s_l2_sel >= l2_cnt) s_l2_sel = (uint8_t)(l2_cnt - 1u);
        ui_clamp_rail_scroll(s_l2_sel, l2_cnt, &s_l2_scroll);
        content_page = s_mgr_l2_ids[s_l2_sel];
    } else {
        s_l2_sel = 0u;
        s_l2_scroll = 0u;
        if (s_focus_zone == S5_UI_FOCUS_L2)
            s_focus_zone = S5_UI_FOCUS_L1;
    }

    s_nav[0].page = content_page;
    if (reset_list_cursor) {
        g_ui_state.nav_depth = 1u;
        s_nav[0].cursor = 0u;
        s_nav[0].scroll_top = 0u;
    }
    ui_clamp_nav_top();
    ui_check_plg_mgr_transition(content_page);
    s5_dmb_sy();
}

/* ========================= VALUE FORMATTING & HASHING ========================= */

void s5_ui_format_item_value(S5UiHandle item, char *buf, uint32_t max_len, int *out_is_active) {
    if (out_is_active) *out_is_active = 0;
    if (!buf || max_len == 0u) return;
    buf[0] = '\0';

    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    S5UiItemSpec sp_copy;
    if (!s5_ui_get_item_spec_copy(item, &sp_copy)) {
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        return;
    }

    const S5UiItemSpec *sp = &sp_copy;
    int32_t val = sp->get_val ? sp->get_val(sp->ctx) : 0;

    if (sp->format_val) {
        sp->format_val(sp->ctx, buf, max_len);
        if (out_is_active && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON) && val != 0)
            *out_is_active = 1;
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        return;
    }

    switch (sp->kind) {
    case S5_UI_TOGGLE:
        ui_strcpy_lim(buf, val ? "开启" : "关闭", max_len);
        if (out_is_active && val != 0 && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON))
            *out_is_active = 1;
        break;
    case S5_UI_ENUM:
        if (sp->enum_labels && sp->enum_count > 0u) {
            uint32_t idx = (val >= 0 && (uint32_t)val < sp->enum_count) ? (uint32_t)val : 0u;
            ui_strcpy_lim(buf, sp->enum_labels[idx] ? sp->enum_labels[idx] : "", max_len);
            if (out_is_active && idx != 0u && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON))
                *out_is_active = 1;
        }
        break;
    case S5_UI_INT:
        ui_fmt_int(buf, max_len, val);
        if (sp->int_unit && sp->int_unit[0]) {
            ui_strcat_lim(buf, " ", max_len);
            ui_strcat_lim(buf, sp->int_unit, max_len);
        }
        if (out_is_active && val != 0 && (sp->flags & S5_UI_FLAG_HIGHLIGHT_ON))
            *out_is_active = 1;
        break;
    case S5_UI_ACTION:
        ui_strcpy_lim(buf, "执行", max_len);
        break;
    case S5_UI_SUBPAGE:
        buf[0] = '\0';
        break;
    case S5_UI_INFO:
        ui_fmt_int(buf, max_len, val);
        break;
    default:
        break;
    }
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
}

static uint32_t ui_compute_item_hash(S5UiHandle item) {
    char vbuf[S5_UI_VAL_TEXT_MAX];
    int active = 0;
    s5_ui_format_item_value(item, vbuf, sizeof(vbuf), &active);
    uint32_t h = 2166136261u;
    uint32_t len = 0u;
    while (vbuf[len]) len++;
    h = ui_fnv1a(h, (const uint8_t *)vbuf, len);
    uint8_t act_b = (uint8_t)active;
    h = ui_fnv1a(h, &act_b, 1u);
    return h;
}

/* ========================= PUBLIC REGISTRATION API ========================= */

void s5_ui_set_loading_owner(int32_t owner_slot) {
    s_loading_owner = owner_slot;
}

void s5_ui_rollback_owner(int32_t owner_slot) {
    if (owner_slot < 0) return;
    if (g_ui_state.dialog_open)
        s5_ui_close_dialog();

    s5_mutex_lock(&s_ui_tbl_lock);
    ui_item_write_begin();
    for (uint32_t i = 0u; i < s_item_cap; ++i) {
        if (s_items[i].used && s_items[i].owner_slot == (int8_t)owner_slot) {
            s_items[i].used = 0u;
            if (g_ui_state.total_item_count > 0u)
                ui_set_total_items(g_ui_state.total_item_count - 1u);
        }
    }
    ui_item_write_end();

    for (uint32_t p = 1u; p < s_page_cap; ++p) {
        if (s_pages[p].used && s_pages[p].owner_slot == (int8_t)owner_slot) {
            s_pages[p].used = 0u;
            if (g_ui_state.page_count > 0u) g_ui_state.page_count--;
        }
    }
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (s_huds[h].used && s_huds[h].owner_slot == (int8_t)owner_slot) {
            s_huds[h].used = 0u;
            s_huds[h].visible = 0u;
            if (g_ui_state.hud_count > 0u) g_ui_state.hud_count--;
        }
    }
    /* Ensure nav stack never references a removed/hidden plugin page without touching s_mgr_l1/l2_ids */
    int nav_broken = 0;
    for (uint32_t d = 0u; d < g_ui_state.nav_depth && d < S5_UI_NAV_DEPTH; ++d) {
        S5UiHandle pg = s_nav[d].page;
        if (pg < 0 || (uint32_t)pg >= s_page_cap || !s_pages[pg].used) {
            nav_broken = 1;
            break;
        }
    }
    if (nav_broken) {
        ui_reanchor_to_page_locked(S5_UI_INVALID_HANDLE, 0);
    } else {
        ui_reanchor_to_page_locked(s_nav[0].page, 1);
    }
    s5_mutex_unlock(&s_ui_tbl_lock);
    s5_dmb_sy();
}

static S5UiHandle ui_alloc_page_slot(const char *title, uint32_t plugin_fourcc, int8_t parent_page, uint8_t level, int8_t owner) {
    if (!title || !title[0]) return S5_UI_INVALID_HANDLE;
    s5_mutex_lock(&s_ui_tbl_lock);
    for (int pass = 0; pass < 2; ++pass) {
        for (uint32_t p = 1u; p < s_page_cap; ++p) {
            if (!s_pages[p].used) {
                s_pages[p].owner_slot = owner;
                s_pages[p].parent_page = parent_page;
                s_pages[p].level = level;
                s_pages[p].plugin_fourcc = plugin_fourcc;
                s_pages[p].title = title;
                s5_dmb_sy();
                s_pages[p].used = 1u;
                s5_dmb_sy();
                g_ui_state.page_count++;
                s5_mutex_unlock(&s_ui_tbl_lock);
                return (S5UiHandle)p;
            }
        }
        if (pass == 0 && !ui_promote_pages())
            break;
    }
    s5_mutex_unlock(&s_ui_tbl_lock);
    return S5_UI_INVALID_HANDLE;
}

S5UiHandle s5_ui_add_l1_tab(const char *title, uint32_t plugin_fourcc) {
    int8_t owner = ui_resolve_owner((uintptr_t)__builtin_return_address(0), title);
    return ui_alloc_page_slot(title, plugin_fourcc, -1, S5_UI_PAGE_LEVEL_L1, owner);
}

S5UiHandle s5_ui_add_l2_tab(S5UiHandle l1_tab, const char *title) {
    if (l1_tab < 0 || (uint32_t)l1_tab >= s_page_cap || !s_pages[l1_tab].used)
        return S5_UI_INVALID_HANDLE;
    if (s_pages[l1_tab].level != S5_UI_PAGE_LEVEL_L1)
        return S5_UI_INVALID_HANDLE;
    int8_t owner = ui_resolve_owner((uintptr_t)__builtin_return_address(0), title);
    return ui_alloc_page_slot(title, s_pages[l1_tab].plugin_fourcc, (int8_t)l1_tab, S5_UI_PAGE_LEVEL_L2, owner);
}

S5UiHandle s5_ui_create_page(const char *title, uint32_t plugin_fourcc) {
    int8_t owner = ui_resolve_owner((uintptr_t)__builtin_return_address(0), title);
    return ui_alloc_page_slot(title, plugin_fourcc, -1, S5_UI_PAGE_LEVEL_SUBPAGE, owner);
}

static S5UiHandle ui_register_item_owned(S5UiHandle page, const S5UiItemSpec *spec, int8_t owner) {
    if (!spec || !spec->label) return S5_UI_INVALID_HANDLE;
    if (spec->kind > S5_UI_INFO) return S5_UI_INVALID_HANDLE;

    /* Evaluate optional default getter BEFORE locking s_ui_tbl_lock (never call plugin code under lock!) */
    int32_t def_val = 0;
    uint8_t has_def = 0u;
    if ((spec->flags & S5_UI_FLAG_PERSIST) && spec->get_val) {
        def_val = spec->get_val(spec->ctx);
        has_def = 1u;
    }

    s5_mutex_lock(&s_ui_tbl_lock);
    if (page < 0 || (uint32_t)page >= s_page_cap || !s_pages[page].used) {
        s5_mutex_unlock(&s_ui_tbl_lock);
        return S5_UI_INVALID_HANDLE;
    }
    if (spec->kind == S5_UI_SUBPAGE) {
        if (spec->target_page <= 0 || (uint32_t)spec->target_page >= s_page_cap || !s_pages[spec->target_page].used) {
            s5_mutex_unlock(&s_ui_tbl_lock);
            return S5_UI_INVALID_HANDLE;
        }
    }

    for (int pass = 0; pass < 2; ++pass) {
        for (uint32_t i = 0u; i < s_item_cap; ++i) {
            if (!s_items[i].used) {
                ui_item_write_begin();
                s_items[i].owner_slot = owner;
                s_items[i].page_id = (uint8_t)page;
                s_items[i].has_default = has_def;
                s_items[i].default_val = def_val;
                s_items[i].last_check_ms = 0u;
                s_items[i].last_hash = 0u;
                s_items[i].has_hash = 0u;
                s_items[i].spec = *spec;
                s5_dmb_sy();
                s_items[i].used = 1u;
                ui_item_write_end();
                ui_set_total_items(g_ui_state.total_item_count + 1u);
                s5_mutex_unlock(&s_ui_tbl_lock);
                return (S5UiHandle)i;
            }
        }
        if (pass == 0 && !ui_promote_items())
            break;
    }
    s5_mutex_unlock(&s_ui_tbl_lock);
    return S5_UI_INVALID_HANDLE;
}

S5UiHandle s5_ui_register_item(S5UiHandle page, const S5UiItemSpec *spec) {
    if (!spec || !spec->label) return S5_UI_INVALID_HANDLE;
    int8_t owner = ui_resolve_owner((uintptr_t)__builtin_return_address(0), spec->label);
    return ui_register_item_owned(page, spec, owner);
}

int s5_ui_unregister_item(S5UiHandle item) {
    s5_mutex_lock(&s_ui_tbl_lock);
    if (item < 0 || (uint32_t)item >= s_item_cap || !s_items[item].used) {
        s5_mutex_unlock(&s_ui_tbl_lock);
        return -1;
    }
    ui_item_write_begin();
    s_items[item].used = 0u;
    ui_item_write_end();
    if (g_ui_state.total_item_count > 0u)
        ui_set_total_items(g_ui_state.total_item_count - 1u);
    ui_clamp_nav_top();
    s5_mutex_unlock(&s_ui_tbl_lock);
    if (g_ui_state.visible)
        s5_ui_invalidate();
    return 0;
}

S5UiHandle s5_ui_register_hud(const S5UiHudSpec *spec) {
    if (!spec || !spec->on_render) return S5_UI_INVALID_HANDLE;
    int8_t owner = ui_resolve_owner((uintptr_t)__builtin_return_address(0), (const void *)(uintptr_t)spec->on_render);
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (!s_huds[h].used) {
            s_huds[h].used = 1u;
            s_huds[h].owner_slot = owner;
            s_huds[h].visible = 0u;
            s_huds[h].last_check_ms = 0u;
            s_huds[h].spec = *spec;
            g_ui_state.hud_count++;
            return (S5UiHandle)h;
        }
    }
    return S5_UI_INVALID_HANDLE;
}

int s5_ui_set_hud_visible(S5UiHandle hud, int visible) {
    if (hud < 0 || (uint32_t)hud >= S5_UI_MAX_HUDS || !s_huds[hud].used)
        return -1;
    s_huds[hud].visible = visible ? 1u : 0u;
    ui_commit_now(1);
    return 0;
}

void s5_ui_invalidate(void) {
    if (!g_ui_state.visible && !g_ui_state.dialog_open && !s5_ui_has_active_huds())
        return;
    ui_commit_now(0);
}

void s5_ui_mark_cfg_dirty(void) {
    g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
}

static void ui_sync_clock_ms(uint32_t fallback_dt_ms) {
#ifndef S5_HOST_TEST
    uint32_t hw = *(const volatile uint32_t *)(uintptr_t)VA_RTOS_SYSTIM_MS;
    if (hw != 0u) {
        if (!s_hw_ms_init) {
            s_last_hw_ms = hw;
            s_last_hb_ms = hw;
            s5_dmb_sy();
            s_hw_ms_init = 1u;
            g_ui_state.now_ms += fallback_dt_ms;
        } else {
            for (;;) {
                uint32_t prev = s_last_hw_ms;
                int32_t  diff = (int32_t)(hw - prev);
                if (diff <= 0)
                    break;
                if (__sync_bool_compare_and_swap(&s_last_hw_ms, prev, hw)) {
                    (void)s5_atomic_fetch_add_u32(&g_ui_state.now_ms, (uint32_t)diff);
                    break;
                }
            }
        }
        return;
    }
#endif
    g_ui_state.now_ms += fallback_dt_ms;
}

void s5_ui_toast(const char *utf8_msg, uint16_t duration_ms) {
    /* Seqlock-style atomic update (odd=writing, even=stable) so EGL never reads torn bytes */
    (void)s5_atomic_fetch_add_u32(&s_toast_seq, 1u);
    s5_dmb_sy();
    if (!utf8_msg || !utf8_msg[0]) {
        s_toast_msg[0] = '\0';
        s_toast_expire_ms = 0u;
        s5_dmb_sy();
        (void)s5_atomic_fetch_add_u32(&s_toast_seq, 1u);
        return;
    }
    ui_sync_clock_ms(0u);
    ui_strcpy_lim(s_toast_msg, utf8_msg, sizeof(s_toast_msg));
    uint32_t dur = (duration_ms < 200u) ? 200u : (uint32_t)duration_ms;
    s_toast_expire_ms = g_ui_state.now_ms + dur;
    if (s_toast_expire_ms == 0u) s_toast_expire_ms = 1u;
    s5_dmb_sy();
    (void)s5_atomic_fetch_add_u32(&s_toast_seq, 1u);
#ifdef S5_HOST_TEST
    ui_commit_now(1);
#else
    /* Defer commit to uiTSK heartbeat so DevLink/PTP/other tasks never call s5_fw_commit_ui() cross-thread */
    s_toast_commit_req = 1u;
    g_ui_state.dirty = 1u;
    s5_dmb_sy();
#endif
}

int s5_ui_show_dialog(const S5UiDialogSpec *spec) {
    if (!spec) return -1;
    /* Cancel any prior Key Learn if a new dialog overwrites an existing learn dialog */
    if (s_dialog.active && s5_key_learn_is_active() && spec->on_result != s_dialog_cb)
        s5_key_learn_cancel();

    S5UiDialogView tmp;
    uint8_t *p = (uint8_t *)&tmp;
    for (uint32_t i = 0u; i < sizeof(tmp); ++i) p[i] = 0u;

    ui_strcpy_lim(tmp.title, (spec->title && spec->title[0]) ? spec->title : "提示", sizeof(tmp.title));
    ui_strcpy_lim(tmp.message, spec->message ? spec->message : "", sizeof(tmp.message));

    if (spec->btn_right && spec->btn_right[0]) {
        tmp.btn_count = 2u;
        ui_strcpy_lim(tmp.btn_labels[0],
                      (spec->btn_left && spec->btn_left[0]) ? spec->btn_left : "取消",
                      sizeof(tmp.btn_labels[0]));
        ui_strcpy_lim(tmp.btn_labels[1], spec->btn_right, sizeof(tmp.btn_labels[1]));
        tmp.focus_btn = (spec->default_btn != 0u) ? 1u : 0u;
    } else {
        tmp.btn_count = 1u;
        ui_strcpy_lim(tmp.btn_labels[0],
                      (spec->btn_left && spec->btn_left[0]) ? spec->btn_left : "确定",
                      sizeof(tmp.btn_labels[0]));
        tmp.focus_btn = 0u;
    }
    tmp.active = 1u;

    (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    s5_dmb_sy();
    s_dialog     = tmp;
    s_dialog_ctx = spec->ctx;
    s_dialog_cb  = spec->on_result;
    g_ui_state.dialog_open = 1u;
    s5_dmb_sy();
    (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    ui_commit_now(1);
    return 0;
}

void s5_ui_close_dialog(void) {
    if (!s_dialog.active && !g_ui_state.dialog_open) return;
    if (s5_key_learn_is_active())
        s5_key_learn_cancel();
    (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    s5_dmb_sy();
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    g_ui_state.dialog_open = 0u;
    s5_dmb_sy();
    (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    ui_commit_now(1);
}

int s5_ui_is_dialog_open(void) {
    return (s_dialog.active || g_ui_state.dialog_open) ? 1 : 0;
}

int s5_ui_is_open(void) {
    return g_ui_state.visible ? 1 : 0;
}

void s5_ui_open(S5UiHandle page) {
    uint32_t l1_cnt = ui_collect_l1_tabs(s_mgr_l1_ids, S5_UI_MAX_PAGES);

    s_l1_sel = 0u; s_l1_scroll = 0u;
    s_l2_sel = 0u; s_l2_scroll = 0u;
    g_ui_state.nav_depth = 1u;

    if (page > 0 && (uint32_t)page < s_page_cap && s_pages[page].used) {
        if (s_pages[page].level == S5_UI_PAGE_LEVEL_L1) {
            for (uint32_t i = 0u; i < l1_cnt; ++i) {
                if (s_mgr_l1_ids[i] == page) { s_l1_sel = (uint8_t)i; break; }
            }
        } else if (s_pages[page].level == S5_UI_PAGE_LEVEL_L2) {
            S5UiHandle parent = (S5UiHandle)s_pages[page].parent_page;
            for (uint32_t i = 0u; i < l1_cnt; ++i) {
                if (s_mgr_l1_ids[i] == parent) { s_l1_sel = (uint8_t)i; break; }
            }
            uint32_t l2_cnt = ui_collect_l2_tabs(parent, s_mgr_l2_ids, S5_UI_MAX_PAGES);
            for (uint32_t j = 0u; j < l2_cnt; ++j) {
                if (s_mgr_l2_ids[j] == page) { s_l2_sel = (uint8_t)j; break; }
            }
        }
    }

    ui_sync_active_content_page(1);
    if (page > 0 && (uint32_t)page < s_page_cap && s_pages[page].used &&
        s_pages[page].level == S5_UI_PAGE_LEVEL_SUBPAGE) {
        g_ui_state.nav_depth = 2u;
        s_nav[1].page = page;
        s_nav[1].cursor = 0u;
        s_nav[1].scroll_top = 0u;
        ui_clamp_nav_top();
    }

    uint32_t item_cnt = s5_ui_collect_visible_items(s_nav[g_ui_state.nav_depth - 1u].page, 0, S5_UI_PAGE_MAX_VIS);
    if (item_cnt > 0u) {
        s_focus_zone = S5_UI_FOCUS_LIST;
    } else if (l1_cnt > 0u && ui_collect_l2_tabs(s_mgr_l1_ids[s_l1_sel], 0, 1u) > 0u) {
        s_focus_zone = S5_UI_FOCUS_L2;
    } else {
        s_focus_zone = S5_UI_FOCUS_L1;
    }

    g_ui_state.open_count++;
    g_ui_state.visible = 1u;
    g_ui_diag.captured = 0u;
    ui_check_plg_mgr_transition(s_nav[0].page);
    s5_ui_diag_event("OPEN", (uint32_t)page, g_ui_state.gpu_ready, g_ui_state.egl_epoch);
#ifndef S5_HOST_TEST
    s5_ui_ensure_cjk_font();
#endif
    ui_commit_now(1);
}

void s5_ui_close(int save_cfg) {
    if (s5_key_learn_is_active())
        s5_key_learn_cancel();
    (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    s5_dmb_sy();
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    g_ui_state.dialog_open = 0u;
    s5_dmb_sy();
    (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    if (save_cfg && (g_ui_state.cfg_status == S5_UI_CFG_DIRTY || g_kv_state.dirty != 0u))
        (void)s5_ui_cfg_save();
    s_plg_mgr_entered = 0u;
    if (s_plg_list_dirty || s_plg_list_retry)
        s_plg_list_due_now = 1u;
    g_ui_state.visible = 0u;
    s5_ui_diag_event("CLOS", (uint32_t)save_cfg, g_ui_state.render_count, g_ui_state.vg_err_cnt);
#ifndef S5_HOST_TEST
    s5_ui_flush_diag_log();
#endif
    ui_commit_now(1);
}

/* ========================= INTERACTION & NAVIGATION ========================= */

static void ui_adjust_item(S5UiHandle item, int dir, int is_set) {
    S5UiItemSpec sp_copy;
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    if (!s5_ui_get_item_spec_copy(item, &sp_copy)) {
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        return;
    }
    const S5UiItemSpec *sp = &sp_copy;
    if (sp->flags & S5_UI_FLAG_DISABLED) {
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        return;
    }

    switch (sp->kind) {
    case S5_UI_TOGGLE: {
        int32_t cur = sp->get_val ? sp->get_val(sp->ctx) : 0;
        int32_t nv = cur ? 0 : 1;
        if (sp->set_val) sp->set_val(sp->ctx, nv);
        if (sp->flags & S5_UI_FLAG_PERSIST) g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        break;
    }
    case S5_UI_ENUM: {
        if (sp->enum_count == 0u) break;
        int32_t cur = sp->get_val ? sp->get_val(sp->ctx) : 0;
        int32_t cnt = (int32_t)sp->enum_count;
        int32_t nv = cur + ((dir < 0) ? -1 : 1);
        if (nv < 0) nv = cnt - 1;
        if (nv >= cnt) nv = 0;
        if (sp->set_val) sp->set_val(sp->ctx, nv);
        if (sp->flags & S5_UI_FLAG_PERSIST) g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        break;
    }
    case S5_UI_INT: {
        if (is_set && sp->on_action) {
            sp->on_action(sp->ctx);
            break;
        }
        int32_t cur = sp->get_val ? sp->get_val(sp->ctx) : (int32_t)sp->int_min;
        int32_t base_step = (sp->int_step > 0) ? (int32_t)sp->int_step : 1;
        int32_t range = (int32_t)sp->int_max - (int32_t)sp->int_min;
        int32_t def_fast = (range >= 10) ? 10 : base_step;
        int32_t step = is_set
            ? ((sp->int_fast_step > 0) ? (int32_t)sp->int_fast_step : def_fast)
            : base_step;
        int32_t nv = cur + ((dir < 0) ? -step : step);
        if (is_set && dir > 0 && cur >= (int32_t)sp->int_max)
            nv = (int32_t)sp->int_min;
        else if (nv < (int32_t)sp->int_min)
            nv = (int32_t)sp->int_min;
        else if (nv > (int32_t)sp->int_max)
            nv = (int32_t)sp->int_max;
        if (sp->set_val) sp->set_val(sp->ctx, nv);
        if (sp->flags & S5_UI_FLAG_PERSIST) g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        break;
    }
    case S5_UI_ACTION:
        if (is_set && sp->on_action)
            sp->on_action(sp->ctx);
        break;
    case S5_UI_SUBPAGE:
        if ((is_set || dir > 0) && g_ui_state.nav_depth < S5_UI_NAV_DEPTH) {
            S5UiNavFrame *nf = &s_nav[g_ui_state.nav_depth++];
            nf->page = sp->target_page;
            nf->cursor = 0u;
            nf->scroll_top = 0u;
            ui_clamp_nav_top();
        }
        break;
    case S5_UI_INFO:
    default:
        break;
    }
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
}

extern int  s5_ui_render_check_truncated(uint8_t focus_zone, int has_l2, int show_chevron,
                                         const char *label, const char *value,
                                         int *out_lbl_trunc, int *out_val_trunc);

/* DISP key: inspect full untruncated text whenever the focused L1/L2/L3 item is ellipsized with "...".
 * Pressing DISP on a non-truncated item gives a quiet non-intrusive toast instead of accidentally resetting settings. */
static void ui_on_disp_full_text(uint32_t l1_cnt, uint32_t l2_cnt) {
    char msg[S5_UI_DIALOG_MSG_MAX];
    char title_buf[S5_UI_DIALOG_TITLE_MAX];
    const char *dlg_title = "完整内容";
    msg[0] = '\0';

    if (s_focus_zone == S5_UI_FOCUS_L1) {
        if (l1_cnt == 0u || s_l1_sel >= l1_cnt) return;
        const char *t = s5_ui_get_page_title(s_mgr_l1_ids[s_l1_sel]);
        if (!t || !t[0]) return;
        if (!s5_ui_render_check_truncated(S5_UI_FOCUS_L1, l2_cnt > 0u ? 1 : 0, 0, t, 0, 0, 0)) {
            s5_ui_toast("当前文本已完整显示", 1200u);
            return;
        }
        dlg_title = "完整名称";
        ui_strcpy_lim(msg, t, sizeof(msg));
    } else if (s_focus_zone == S5_UI_FOCUS_L2) {
        if (l2_cnt == 0u || s_l2_sel >= l2_cnt) return;
        const char *t = s5_ui_get_page_title(s_mgr_l2_ids[s_l2_sel]);
        if (!t || !t[0]) return;
        if (!s5_ui_render_check_truncated(S5_UI_FOCUS_L2, 1, 0, t, 0, 0, 0)) {
            s5_ui_toast("当前文本已完整显示", 1200u);
            return;
        }
        dlg_title = "完整名称";
        ui_strcpy_lim(msg, t, sizeof(msg));
    } else {
        if (g_ui_state.nav_depth == 0u || !s_items) return;
        S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
        uint32_t count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_PAGE_MAX_VIS);
        if (count == 0u || top->cursor >= count) return;
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        S5UiItemSpec sp_copy;
        if (!s5_ui_get_item_spec_copy(cur_id, &sp_copy)) return;
        const S5UiItemSpec *sp = &sp_copy;
        char vbuf[S5_UI_VAL_TEXT_MAX];
        int is_act = 0;
        s5_ui_format_item_value(cur_id, vbuf, sizeof(vbuf), &is_act);
        int lbl_t = 0, val_t = 0;
        if (!s5_ui_render_check_truncated(S5_UI_FOCUS_LIST, l2_cnt > 0u ? 1 : 0,
                                          sp->kind != S5_UI_INFO ? 1 : 0,
                                          sp->label, vbuf, &lbl_t, &val_t)) {
            s5_ui_toast("当前文本已完整显示", 1200u);
            return;
        }
        uint32_t llen = 0u;
        if (sp->label) {
            while (sp->label[llen]) llen++;
        }
        if (val_t && !lbl_t && sp->label && llen < (uint32_t)sizeof(title_buf)) {
            ui_strcpy_lim(title_buf, sp->label, sizeof(title_buf));
            dlg_title = title_buf;
            ui_strcpy_lim(msg, vbuf, sizeof(msg));
        } else {
            ui_strcpy_lim(msg, sp->label ? sp->label : "", sizeof(msg));
            if (vbuf[0]) {
                ui_strcat_lim(msg, "\n", sizeof(msg));
                ui_strcat_lim(msg, vbuf, sizeof(msg));
            }
        }
    }

    S5UiDialogSpec dlg;
    for (uint32_t i = 0u; i < sizeof(dlg); ++i) ((uint8_t *)&dlg)[i] = 0u;
    dlg.title       = dlg_title;
    dlg.message     = msg;
    dlg.btn_left    = "关闭";
    dlg.btn_right   = 0;
    dlg.default_btn = 0u;
    dlg.on_result   = 0;
    (void)s5_ui_show_dialog(&dlg);
}

void s5_ui_reset_defaults(void) {
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    for (uint32_t i = 0u; i < s_item_cap; ++i) {
        if (!s_items[i].used || !s_items[i].spec.set_val) continue;
        S5UiItemSpec *sp = &s_items[i].spec;
        if (!(sp->flags & S5_UI_FLAG_PERSIST)) continue;
        if (s_items[i].has_default) {
            sp->set_val(sp->ctx, s_items[i].default_val);
        } else if (sp->kind == S5_UI_TOGGLE || sp->kind == S5_UI_ENUM) {
            sp->set_val(sp->ctx, 0);
        } else if (sp->kind == S5_UI_INT) {
            sp->set_val(sp->ctx, (int32_t)sp->int_min);
        }
    }
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
    s5_key_reset_defaults();
    g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
    s5_ui_toast("已恢复默认", 1200u);
}

static int ui_is_back_key(uint32_t key) {
    return (key == S5_UI_KEY_Q_MENU || key == S5_UI_KEY_PLAY ||
            key == S5_UI_KEY_DELETE || key == S5_UI_KEY_DELETE_LONG);
}

static int ui_is_shutter_key(uint32_t key) {
    return (key == S5_UI_KEY_SHUTTER_HALF || key == S5_UI_KEY_SHUTTER_FULL);
}

static void ui_sys_on_plg_move(uint32_t cat_idx, int delta);
static void ui_sys_on_plg_toggle(void *ctx);
static void ui_sys_on_plg_detail(void *ctx);

int s5_ui_handle_key(uint32_t key) {
    /* 0. Active Modal Dialog captures ALL keys exclusively until dismissed! */
    if (s_dialog.active) {
        g_ui_state.key_events++;
        if (ui_is_shutter_key(key)) {
            void (*cb)(void *, int32_t) = s_dialog_cb;
            void *ctx = s_dialog_ctx;
            (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
            s5_dmb_sy();
            s_dialog.active = 0u;
            s_dialog_ctx = 0;
            s_dialog_cb = 0;
            g_ui_state.dialog_open = 0u;
            s5_dmb_sy();
            (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
            if (cb) {
                s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
                s5_dmb_sy();
                cb(ctx, -1);
                s5_dmb_sy();
                s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
            }
            s5_ui_close(1);
            return 1;
        }
        if (s_dialog.btn_count == 2u &&
            (key == S5_UI_KEY_LEFT   || key == S5_UI_KEY_RIGHT ||
             key == S5_UI_KEY_UP     || key == S5_UI_KEY_DOWN  ||
             key == S5_UI_KEY_DIAL_L || key == S5_UI_KEY_DIAL_R)) {
            s_dialog.focus_btn = s_dialog.focus_btn ? 0u : 1u;
            ui_commit_now(1);
            return 1;
        }
        if (key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) {
            int32_t chosen = (int32_t)s_dialog.focus_btn;
            void (*cb)(void *, int32_t) = s_dialog_cb;
            void *ctx = s_dialog_ctx;
            (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
            s5_dmb_sy();
            s_dialog.active = 0u;
            s_dialog_ctx = 0;
            s_dialog_cb = 0;
            g_ui_state.dialog_open = 0u;
            s5_dmb_sy();
            (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
            if (cb) {
                s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
                s5_dmb_sy();
                cb(ctx, chosen);
                s5_dmb_sy();
                s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
            }
            ui_commit_now(1);
            return 1;
        }
        if (ui_is_back_key(key) || (s_dialog.btn_count == 1u && key == S5_UI_KEY_DISP)) {
            void (*cb)(void *, int32_t) = s_dialog_cb;
            void *ctx = s_dialog_ctx;
            (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
            s5_dmb_sy();
            s_dialog.active = 0u;
            s_dialog_ctx = 0;
            s_dialog_cb = 0;
            g_ui_state.dialog_open = 0u;
            s5_dmb_sy();
            (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
            if (cb) {
                s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
                s5_dmb_sy();
                cb(ctx, -1);
                s5_dmb_sy();
                s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
            }
            ui_commit_now(1);
            return 1;
        }
        return 1;
    }

    /* 1. If control panel is closed, let active HUDs inspect the key first */
    if (!g_ui_state.visible) {
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
        s5_dmb_sy();
        for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
            if (s_huds[h].used && s_huds[h].visible && s_huds[h].spec.on_key) {
                if (s_huds[h].spec.on_key(s_huds[h].spec.ctx, key)) {
                    s5_dmb_sy();
                    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
                    g_ui_state.key_events++;
                    ui_commit_now(1);
                    return 1;
                }
            }
        }
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        return 0;
    }

    g_ui_state.key_events++;
    if (ui_is_shutter_key(key)) {
        s5_ui_close(1);
        return 1;
    }
    ui_sync_active_content_page(0);

    uint32_t l1_cnt = ui_collect_l1_tabs(s_mgr_l1_ids, S5_UI_MAX_PAGES);
    S5UiHandle active_l1 = (l1_cnt > 0u) ? s_mgr_l1_ids[s_l1_sel] : S5_UI_PAGE_ROOT;
    uint32_t l2_cnt = ui_collect_l2_tabs(active_l1, s_mgr_l2_ids, S5_UI_MAX_PAGES);

    /* 2. Left Primary Vertical Rail (一级菜单) */
    if (s_focus_zone == S5_UI_FOCUS_L1) {
        if ((key == S5_UI_KEY_UP || key == S5_UI_KEY_DIAL_L) && l1_cnt > 0u) {
            s_l1_sel = (s_l1_sel == 0u) ? (uint8_t)(l1_cnt - 1u) : (uint8_t)(s_l1_sel - 1u);
            s_l2_sel = 0u;
            ui_sync_active_content_page(1);
        } else if ((key == S5_UI_KEY_DOWN || key == S5_UI_KEY_DIAL_R) && l1_cnt > 0u) {
            s_l1_sel = (uint8_t)((s_l1_sel + 1u >= l1_cnt) ? 0u : (s_l1_sel + 1u));
            s_l2_sel = 0u;
            ui_sync_active_content_page(1);
        } else if (key == S5_UI_KEY_RIGHT || key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) {
            if (l2_cnt > 0u) {
                s_focus_zone = S5_UI_FOCUS_L2;
            } else if (s5_ui_collect_visible_items(s_nav[0].page, 0, S5_UI_MAX_ITEMS) > 0u) {
                s_focus_zone = S5_UI_FOCUS_LIST;
            }
        } else if (key == S5_UI_KEY_DISP) {
            ui_on_disp_full_text(l1_cnt, l2_cnt);
        } else if (ui_is_back_key(key)) {
            s5_ui_close(1);
            return 1;
        }
        ui_commit_now(1);
        return 1;
    }

    /* 3. Left Secondary Vertical Rail (二级菜单) */
    if (s_focus_zone == S5_UI_FOCUS_L2) {
        if ((key == S5_UI_KEY_UP || key == S5_UI_KEY_DIAL_L) && l2_cnt > 0u) {
            s_l2_sel = (s_l2_sel == 0u) ? (uint8_t)(l2_cnt - 1u) : (uint8_t)(s_l2_sel - 1u);
            ui_sync_active_content_page(1);
        } else if ((key == S5_UI_KEY_DOWN || key == S5_UI_KEY_DIAL_R) && l2_cnt > 0u) {
            s_l2_sel = (uint8_t)((s_l2_sel + 1u >= l2_cnt) ? 0u : (s_l2_sel + 1u));
            ui_sync_active_content_page(1);
        } else if (key == S5_UI_KEY_RIGHT || key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) {
            if (s5_ui_collect_visible_items(s_nav[0].page, 0, S5_UI_MAX_ITEMS) > 0u)
                s_focus_zone = S5_UI_FOCUS_LIST;
        } else if (key == S5_UI_KEY_LEFT) {
            s_focus_zone = S5_UI_FOCUS_L1;
        } else if (key == S5_UI_KEY_DISP) {
            ui_on_disp_full_text(l1_cnt, l2_cnt);
        } else if (ui_is_back_key(key)) {
            s5_ui_close(1);
            return 1;
        }
        ui_commit_now(1);
        return 1;
    }

    /* 4. Right Content List (右侧详细菜单)
     *    - UP / DOWN    : move cursor within current detail list
     *    - LEFT         : pop subpage -> or return to L2 (if present) -> or return to L1
     *    - RIGHT        : enter S5_UI_SUBPAGE ONLY (pure hierarchy navigation; never mutates values!)
     *    - SET / CENTER : activate / toggle / cycle / step / enter subpage
     *    - DIAL_L / R   : fine step -1 / +1 on TOGGLE / ENUM / INT */
    S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
    uint32_t count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_PAGE_MAX_VIS);
    if (count > 0u && top->cursor >= count)
        top->cursor = count - 1u;

    if (key == S5_UI_KEY_UP && count > 0u) {
        top->cursor = (top->cursor == 0u) ? (count - 1u) : (top->cursor - 1u);
        ui_clamp_nav_top();
    } else if (key == S5_UI_KEY_DOWN && count > 0u) {
        top->cursor = (top->cursor + 1u >= count) ? 0u : (top->cursor + 1u);
        ui_clamp_nav_top();
    } else if (key == S5_UI_KEY_LEFT) {
        if (g_ui_state.nav_depth > 1u) {
            g_ui_state.nav_depth--;
            ui_clamp_nav_top();
        } else if (l2_cnt > 0u) {
            s_focus_zone = S5_UI_FOCUS_L2;
        } else {
            s_focus_zone = S5_UI_FOCUS_L1;
        }
    } else if (key == S5_UI_KEY_RIGHT && count > 0u && top->cursor < count) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        S5UiItemSpec cur_sp;
        if (s5_ui_get_item_spec_copy(cur_id, &cur_sp) && cur_sp.kind == S5_UI_SUBPAGE)
            ui_adjust_item(cur_id, +1, 0);
    } else if (key == S5_UI_KEY_DIAL_L && count > 0u && top->cursor < count) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        S5UiItemSpec cur_sp;
        if (s_sys_l2_plgs >= 0 && top->page == s_sys_l2_plgs &&
            s5_ui_get_item_spec_copy(cur_id, &cur_sp) &&
            cur_sp.plugin_fourcc == S5_UI_FOURCC_SYS &&
            cur_sp.item_id >= 0xF101u &&
            cur_sp.item_id < (uint16_t)(0xF101u + S5_PLUGIN_CATALOG_MAX)) {
            ui_sys_on_plg_move((uint32_t)(cur_sp.item_id - 0xF101u), -1);
        } else {
            ui_adjust_item(cur_id, -1, 0);
        }
    } else if (key == S5_UI_KEY_DIAL_R && count > 0u && top->cursor < count) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        S5UiItemSpec cur_sp;
        if (s_sys_l2_plgs >= 0 && top->page == s_sys_l2_plgs &&
            s5_ui_get_item_spec_copy(cur_id, &cur_sp) &&
            cur_sp.plugin_fourcc == S5_UI_FOURCC_SYS &&
            cur_sp.item_id >= 0xF101u &&
            cur_sp.item_id < (uint16_t)(0xF101u + S5_PLUGIN_CATALOG_MAX)) {
            ui_sys_on_plg_move((uint32_t)(cur_sp.item_id - 0xF101u), +1);
        } else {
            ui_adjust_item(cur_id, +1, 0);
        }
    } else if ((key == S5_UI_KEY_SET || key == S5_UI_KEY_CENTER) && count > 0u && top->cursor < count) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        S5UiItemSpec cur_sp;
        if (s_sys_l2_plgs >= 0 && top->page == s_sys_l2_plgs &&
            s5_ui_get_item_spec_copy(cur_id, &cur_sp) &&
            cur_sp.plugin_fourcc == S5_UI_FOURCC_SYS &&
            cur_sp.item_id >= 0xF101u &&
            cur_sp.item_id < (uint16_t)(0xF101u + S5_PLUGIN_CATALOG_MAX)) {
            /* Built-in Core handler: invoke directly without s_ui_cb_depth to prevent AB-BA lock inversion with s_plg_lock */
            ui_sys_on_plg_toggle((void *)(uintptr_t)(cur_sp.item_id - 0xF101u));
        } else {
            ui_adjust_item(cur_id, +1, 1);
        }
    } else if (key == S5_UI_KEY_DISP) {
        if (s_sys_l2_plgs >= 0 && top->page == s_sys_l2_plgs && count > 0u && top->cursor < count) {
            S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
            S5UiItemSpec cur_sp;
            if (s5_ui_get_item_spec_copy(cur_id, &cur_sp) &&
                cur_sp.plugin_fourcc == S5_UI_FOURCC_SYS &&
                cur_sp.item_id >= 0xF101u &&
                cur_sp.item_id < (uint16_t)(0xF101u + S5_PLUGIN_CATALOG_MAX)) {
                ui_sys_on_plg_detail((void *)(uintptr_t)(cur_sp.item_id - 0xF101u));
            } else {
                ui_on_disp_full_text(l1_cnt, l2_cnt);
            }
        } else {
            ui_on_disp_full_text(l1_cnt, l2_cnt);
        }
    } else if (ui_is_back_key(key)) {
        if (g_ui_state.nav_depth > 1u) {
            g_ui_state.nav_depth--;
            ui_clamp_nav_top();
        } else {
            s5_ui_close(1);
            return 1;
        }
    }

    /* Update live hash snapshot after user mutation so next ticker doesn't double-draw */
    top = &s_nav[g_ui_state.nav_depth - 1u];
    count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_PAGE_MAX_VIS);
    if (s_focus_zone == S5_UI_FOCUS_LIST && count > 0u && top->cursor < count) {
        S5UiHandle cur_id = s_mgr_vis_ids[top->cursor];
        S5UiItemSpec cur_sp;
        if (s5_ui_get_item_spec_copy(cur_id, &cur_sp) && (cur_sp.flags & S5_UI_FLAG_LIVE)) {
            uint32_t h = ui_compute_item_hash(cur_id);
            S5UiItemSlot *items = 0;
            uint32_t icap = ui_load_items(&items);
            if (cur_id >= 0 && (uint32_t)cur_id < icap && items[cur_id].used) {
                items[cur_id].last_hash = h;
                items[cur_id].has_hash = 1u;
                items[cur_id].last_check_ms = g_ui_state.now_ms;
            }
        }
    }

    ui_commit_now(1);
    return 1;
}

/* ========================= L3 PERIODIC LIVE TICKER ========================= */

void s5_ui_on_poll_tick(uint32_t elapsed_ms) {
    ui_sync_clock_ms((elapsed_ms == 0u) ? S5_UI_POLL_TICK_MS : elapsed_ms);

    /* 0. Drive cross-CPU network ring (returns immediately when disabled -> 0 overhead) */
    (void)s5_net_poll();

    int need_redraw = 0;
    int force_redraw = 0;

    /* 1. Toast expiration check (wrap-safe signed delta; forces immediate repaint!) */
    if (s_toast_msg[0] && s_toast_expire_ms != 0u &&
        (int32_t)(g_ui_state.now_ms - s_toast_expire_ms) >= 0) {
        s_toast_msg[0] = '\0';
        s_toast_expire_ms = 0u;
        need_redraw = 1;
        force_redraw = 1;
    }

    /* 2. Pending throttled L2 ui_invalidate() flush */
    if (g_ui_state.dirty && (g_ui_state.now_ms - s_last_commit_ms >= S5_UI_MIN_REFRESH_MS)) {
        need_redraw = 1;
    }

    /* 3. Visible L3 S5_UI_FLAG_LIVE items with FNV-1a dirty-diff suppression */
    if (g_ui_state.visible) {
        ui_clamp_nav_top();
        S5UiNavFrame *top = &s_nav[g_ui_state.nav_depth - 1u];
        uint32_t count = s5_ui_collect_visible_items(top->page, s_mgr_vis_ids, S5_UI_PAGE_MAX_VIS);
        uint32_t end_row = top->scroll_top + S5_UI_ROWS_PER_PAGE;
        if (end_row > count) end_row = count;

        for (uint32_t r = top->scroll_top; r < end_row; ++r) {
            S5UiHandle id = s_mgr_vis_ids[r];
            S5UiItemSlot *slot = &s_items[id];
            if (!(slot->spec.flags & S5_UI_FLAG_LIVE)) continue;
            uint32_t period = slot->spec.refresh_ms;
            if (period == 0u) period = S5_UI_DEFAULT_REFRESH_MS;
            if (period < S5_UI_MIN_REFRESH_MS) period = S5_UI_MIN_REFRESH_MS;
            if (slot->has_hash && (g_ui_state.now_ms - slot->last_check_ms) < period)
                continue;

            slot->last_check_ms = g_ui_state.now_ms;
            g_ui_state.live_tick_checks++;
            uint32_t h = ui_compute_item_hash(id);
            if (!slot->has_hash || h != slot->last_hash) {
                slot->last_hash = h;
                slot->has_hash = 1u;
                g_ui_state.live_diff_redraws++;
                need_redraw = 1;
            } else {
                g_ui_state.live_skipped_nochange++;
            }
        }
    }

    /* 4. Active HUD periodic refresh (gated out while Luminol menu is open,
     *    and out of Playback / Stock Menu / Dialogs on real HW) */
    int hud_tick_ok = g_ui_state.visible ? 0 : 1;
#ifndef S5_HOST_TEST
    if (hud_tick_ok) {
        uint8_t  va_m = *(const volatile uint8_t  *)(uintptr_t)0x08AA0CA7u;
        uint16_t scr  = *(const volatile uint16_t *)(uintptr_t)0x0B392E98u;
        if (va_m == 2u || (scr != 0u && scr != 0x1001u)) {
            hud_tick_ok = 0;
        } else if (scr == 0x1001u) {
            if (*(const volatile uint8_t  *)(uintptr_t)0x0B392E90u != 0u ||
                *(const volatile uint8_t  *)(uintptr_t)0x0B392E91u != 0u ||
                *(const volatile uint8_t  *)(uintptr_t)0x0B392E92u != 0u ||
                *(const volatile uint16_t *)(uintptr_t)0x0B392E94u != 0u ||
                *(const volatile uint8_t  *)(uintptr_t)0x0B392ED3u != 0u ||
                *(const volatile uint8_t  *)(uintptr_t)0x0B392ED4u != 0u) {
                hud_tick_ok = 0;
            }
        }
    }
#endif
    if (hud_tick_ok) {
        for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
            if (!s_huds[h].used || !s_huds[h].visible || s_huds[h].spec.refresh_ms == 0u)
                continue;
            uint32_t period = s_huds[h].spec.refresh_ms;
            if (period < S5_UI_MIN_REFRESH_MS) period = S5_UI_MIN_REFRESH_MS;
            if ((g_ui_state.now_ms - s_huds[h].last_check_ms) >= period) {
                s_huds[h].last_check_ms = g_ui_state.now_ms;
                need_redraw = 1;
            }
        }
    }

    if (need_redraw)
        ui_commit_now(force_redraw);

    /* 5. Drain pending plugin manager safepoint operations (outside UI render/cb & sched) */
    s5_ui_process_pending_ops();

#ifndef S5_HOST_TEST
    if (S5_LOG_ENABLED() && g_ui_diag.need_flush && !s5_ui_is_rendering()) {
        uint32_t dt_flush = g_ui_state.now_ms - s_last_diag_flush_ms;
        if (s_last_diag_flush_ms == 0u || dt_flush >= 1500u) {
            int frc = s5_ui_flush_diag_log();
            if (frc != S5_ERR_BUSY) {
                g_ui_diag.need_flush = 0u;
                s_last_diag_flush_ms = g_ui_state.now_ms;
            }
        }
    }
#endif
}

/* ========================= UNIFIED KV CONFIG PERSISTENCE ========================= */

static S5KvHandle ui_item_kv_handle(const S5UiItemSlot *slot) {
    if (slot->owner_slot >= 0 && (uint32_t)slot->owner_slot < g_plugin_ledger.listed_count)
        return s5_kv_open_internal(g_plugin_ledger.records[slot->owner_slot].name, 0u);
    return s5_kv_open_internal(S5_KV_SYS_MOD_NAME, 1u);
}

static void ui_item_kv_key(uint16_t item_id, char *buf, uint32_t cap) {
    ui_strcpy_lim(buf, "_ui.", cap);
    char nbuf[12];
    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)item_id);
    ui_strcat_lim(buf, nbuf, cap);
}

int s5_ui_cfg_save(void) {
    uint32_t rec_cnt = 0u;
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    for (uint32_t i = 0u; i < s_item_cap; ++i) {
        if (!s_items[i].used) continue;
        const S5UiItemSpec *sp = &s_items[i].spec;
        if (!(sp->flags & S5_UI_FLAG_PERSIST) || !sp->get_val) continue;

        S5KvHandle h = ui_item_kv_handle(&s_items[i]);
        if (h == S5_KV_INVALID_HANDLE) continue;
        char key[20];
        ui_item_kv_key(sp->item_id, key, sizeof(key));
        if (s5_kv_set_i32(h, key, sp->get_val(sp->ctx)) == S5_KV_OK)
            rec_cnt++;
    }
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);

    rec_cnt += (uint32_t)s5_key_cfg_save();

    if (s5_kv_flush() == S5_KV_OK) {
        g_ui_state.cfg_status = S5_UI_CFG_SAVED;
        g_ui_state.cfg_saved_records = rec_cnt;
        return (int)rec_cnt;
    }
    g_ui_state.cfg_status = S5_UI_CFG_NO_SD;
    return -1;
}

int s5_ui_cfg_load_owner(int32_t owner_slot) {
    if (g_kv_state.entry_count == 0u) {
        if (owner_slot < 0) {
            g_ui_state.cfg_status = S5_UI_CFG_DEFAULT;
            g_ui_state.cfg_loaded_records = 0u;
        }
        return 0;
    }

    uint32_t applied = 0u;
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    for (uint32_t i = 0u; i < s_item_cap; ++i) {
        if (!s_items[i].used) continue;
        if (owner_slot >= 0 && (int32_t)s_items[i].owner_slot != owner_slot) continue;
        S5UiItemSpec *sp = &s_items[i].spec;
        if (!(sp->flags & S5_UI_FLAG_PERSIST) || !sp->set_val) continue;

        S5KvHandle h = ui_item_kv_handle(&s_items[i]);
        if (h == S5_KV_INVALID_HANDLE) continue;
        char key[20];
        ui_item_kv_key(sp->item_id, key, sizeof(key));
        int32_t val = 0;
        if (s5_kv_get_i32(h, key, &val) == S5_KV_OK) {
            uint32_t t0 = s5_sys_tick_ms();
            sp->set_val(sp->ctx, val);
            uint32_t dt = s5_sys_tick_ms() - t0;
            if (dt >= 5u) {
                S5_LOG_BLOCK({
                    char cl[64];
                    uint32_t p = 0u;
                    s5_fmt_str(cl, &p, sizeof(cl), "[prof] cfg ");
                    uint32_t fc = sp->plugin_fourcc;
                    for (uint32_t b = 0u; b < 4u && p + 1u < sizeof(cl); ++b) {
                        char c = (char)((fc >> (b * 8u)) & 0xFFu);
                        cl[p++] = (c >= 0x20 && c <= 0x7E) ? c : '?';
                    }
                    cl[p] = '\0';
                    s5_fmt_str(cl, &p, sizeof(cl), ".");
                    s5_fmt_u32(cl, &p, sizeof(cl), sp->item_id);
                    s5_fmt_str(cl, &p, sizeof(cl), "=");
                    s5_fmt_u32(cl, &p, sizeof(cl), dt);
                    s5_fmt_str(cl, &p, sizeof(cl), "ms\n");
                    s5_log_str(cl);
                });
            }
            applied++;
        }
    }
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);

    applied += (uint32_t)s5_key_cfg_load_owner(owner_slot);

    if (owner_slot < 0) {
        g_ui_state.cfg_status = (applied > 0u || g_kv_state.load_ok_slots != 0u)
                                  ? S5_UI_CFG_LOADED : S5_UI_CFG_DEFAULT;
        g_ui_state.cfg_loaded_records = applied;
    }
    return (int)applied;
}

int s5_ui_cfg_load(void) {
    return s5_ui_cfg_load_owner(-1);
}

/* ========================= BOOT FINALIZATION & GLOBAL SETTINGS ========================= */

static void ui_append_hex8(char *dst, uint32_t max_len, uint32_t v) {
    static const char HEX[] = "0123456789ABCDEF";
    char tmp[11];
    tmp[0] = '0';
    tmp[1] = 'x';
    for (uint32_t i = 0u; i < 8u; ++i)
        tmp[2u + i] = HEX[(v >> (28u - i * 4u)) & 0xFu];
    tmp[10] = '\0';
    ui_strcat_lim(dst, tmp, max_len);
}

void s5_ui_diag_event(const char *tag, uint32_t a, uint32_t b, uint32_t c) {
    if (!S5_LOG_ENABLED()) return;
    uint32_t idx = (uint32_t)g_ui_diag.evt_head % S5_UI_DIAG_MAX_EVTS;
    S5UiDiagEventRec *er = &g_ui_diag.events[idx];
    er->ms = g_ui_state.now_ms;
    for (uint32_t i = 0u; i < 4u; ++i)
        er->tag[i] = (tag && tag[i]) ? tag[i] : ' ';
    er->a = a;
    er->b = b;
    er->c = c;
    g_ui_diag.evt_head = (uint8_t)((g_ui_diag.evt_head + 1u) % S5_UI_DIAG_MAX_EVTS);
    if (g_ui_diag.evt_count < S5_UI_DIAG_MAX_EVTS) g_ui_diag.evt_count++;
    g_ui_diag.need_flush = 1u;

    /* Mirror critical lifecycle/error events to warm-reboot persistent RAM ring log @ 0x07202040 */
    if (tag && (tag[0] == 'V' || tag[0] == 'E' || tag[0] == 'G' || tag[0] == 'C' || tag[0] == 'P')) {
        char line[64];
        line[0] = '[';
        line[1] = er->tag[0];
        line[2] = er->tag[1];
        line[3] = er->tag[2];
        line[4] = er->tag[3];
        line[5] = ']';
        line[6] = ' ';
        line[7] = '\0';
        ui_append_hex8(line, sizeof(line), a);
        ui_strcat_lim(line, " ", sizeof(line));
        ui_append_hex8(line, sizeof(line), b);
        ui_strcat_lim(line, " ", sizeof(line));
        ui_append_hex8(line, sizeof(line), c);
        ui_strcat_lim(line, "\n", sizeof(line));
        S5_LOG(line);
    }
}

static void ui_format_diag_section(char *out_buf, uint32_t *out_pos, uint32_t out_cap) {
    if (!out_buf || !out_pos || *out_pos >= out_cap || (out_cap - *out_pos) <= 64u) return;
    char *b = out_buf + *out_pos;
    uint32_t cap = out_cap - *out_pos;
    if (cap > S5_UI_DIAG_BUF_CAP) cap = S5_UI_DIAG_BUF_CAP;
    char nbuf[16];
    b[0] = '\0';

    ui_strcat_lim(b, "=== S5_UI_DIAG ===\n", cap);
    ui_strcat_lim(b, "egl dpy=", cap); ui_append_hex8(b, cap, g_ui_diag.dpy);
    ui_strcat_lim(b, " surf=", cap);   ui_append_hex8(b, cap, g_ui_diag.surf);
    ui_strcat_lim(b, " ctx=", cap);    ui_append_hex8(b, cap, g_ui_diag.last_ctx);
    ui_strcat_lim(b, " api=", cap);    ui_append_hex8(b, cap, g_ui_diag.last_api);
    ui_strcat_lim(b, " draw=", cap);   ui_append_hex8(b, cap, g_ui_diag.last_draw_surf);
    ui_strcat_lim(b, "\n", cap);

    ui_strcat_lim(b, "surf qw_ok=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.qw_ok); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " qw=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.qw_val); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " qh_ok=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.qh_ok); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " qh=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.qh_val); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " used=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.used_w); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "x", cap);        ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.used_h); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);

    ui_strcat_lim(b, "gpu rdy=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.gpu_ready); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " reinit=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.gpu_reinit_cnt); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " ep=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.gpu_epoch); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "/", cap);        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.egl_epoch); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " edst=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.egl_destroy_ctx_cnt); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " etrm=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.egl_terminate_cnt); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " rnd=", cap);    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.render_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " skip=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.render_skip_cnt); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);

    ui_strcat_lim(b, "err vg=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.vg_err_cnt); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " last=", cap);   ui_append_hex8(b, cap, g_ui_state.last_vg_err);
    ui_strcat_lim(b, " stg=", cap);    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.last_vg_stage); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " egl=", cap);    ui_append_hex8(b, cap, g_ui_state.last_egl_err);
    ui_strcat_lim(b, " ev=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.cache_evict_inter); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "/", cap);        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.cache_evict_intra); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " pb1h=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_state.pb1_heal_cnt); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);

    ui_strcat_lim(b, "hdl pf=", cap);  ui_append_hex8(b, cap, g_ui_state.paint_fill);
    ui_strcat_lim(b, " ps=", cap);     ui_append_hex8(b, cap, g_ui_state.paint_stroke);
    ui_strcat_lim(b, " img=", cap);    ui_append_hex8(b, cap, g_ui_state.img_white);
    ui_strcat_lim(b, " octx=", cap);   ui_append_hex8(b, cap, g_ui_state.gpu_ctx);
    ui_strcat_lim(b, " ctr=", cap);    ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.prev_ctrans); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);

    ui_strcat_lim(b, "pb1 osd=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.pb1_osd_w); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "x", cap);        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.pb1_osd_h); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " mode=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.pb1_mode_idx); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " vp=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.pb1_vp_w); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "x", cap);        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.pb1_vp_h); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " msk=", cap);    ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.prev_masking); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " sci=", cap);    ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.prev_scissor); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);

    ui_strcat_lim(b, "mat_p=", cap); ui_append_hex8(b, cap, g_ui_diag.mat_path_sx);
    ui_strcat_lim(b, ",", cap);      ui_append_hex8(b, cap, g_ui_diag.mat_path_sy);
    ui_strcat_lim(b, ",", cap);      ui_append_hex8(b, cap, g_ui_diag.mat_path_tx);
    ui_strcat_lim(b, ",", cap);      ui_append_hex8(b, cap, g_ui_diag.mat_path_ty);
    ui_strcat_lim(b, " mat_i=", cap); ui_append_hex8(b, cap, g_ui_diag.mat_img_sx);
    ui_strcat_lim(b, ",", cap);      ui_append_hex8(b, cap, g_ui_diag.mat_img_sy);
    ui_strcat_lim(b, "\n", cap);

    S5UiRailView rv;
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    s5_ui_get_rail_view(&rv);
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, (uint32_t)-1);
    ui_strcat_lim(b, "rail zone=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rv.focus_zone); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " has_l2=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rv.has_l2); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " l1=", cap);       ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rv.l1_sel); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "/", cap);          ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rv.l1_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " l2=", cap);       ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rv.l2_sel); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "/", cap);          ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rv.l2_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " rx=", cap);       ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rx); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " rw=", cap);       ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rw); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);

    for (uint32_t r = 0u; r < g_ui_diag.row_count && r < S5_UI_DIAG_MAX_ROWS; ++r) {
        ui_strcat_lim(b, "row[", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)r); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, "] lw=", cap); ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rows[r].lw); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " vw=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rows[r].vw); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " bw=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rows[r].lbl_w); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, "/", cap);     ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rows[r].val_w); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " rx=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), g_ui_diag.rows[r].val_rx); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, "\n", cap);
    }

    ui_strcat_lim(b, "plg list=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_plugin_ledger.list_found); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " cnt=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_plugin_ledger.listed_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " ok=", cap);      ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_plugin_ledger.loaded_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, " err=", cap);     ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_plugin_ledger.failed_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "\n", cap);
    for (uint32_t i = 0u; i < g_plugin_ledger.listed_count && i < 8u; ++i) {
        ui_strcat_lim(b, "  P:", cap); ui_strcat_lim(b, g_plugin_ledger.records[i].name, cap);
        ui_strcat_lim(b, " st=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_plugin_ledger.records[i].status); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " rc=", cap); ui_fmt_int(nbuf, sizeof(nbuf), g_plugin_ledger.records[i].init_rc); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, "\n", cap);
    }

    ui_strcat_lim(b, "pages:\n", cap);
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
    s5_dmb_sy();
    {
        S5UiPageSlot *pages = 0;
        S5UiItemSlot *items = 0;
        uint32_t pcap = ui_load_pages(&pages);
        uint32_t icap = ui_load_items(&items);
        for (uint32_t p = 0u; pages && p < pcap; ++p) {
            if (!pages[p].used) continue;
            uint32_t it_cnt = 0u;
            for (uint32_t ii = 0u; items && ii < icap; ++ii) {
                if (items[ii].used && (S5UiHandle)items[ii].page_id == (S5UiHandle)p)
                    it_cnt++;
            }
            const char *title = pages[p].title;
            ui_strcat_lim(b, "  pg=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)p); ui_strcat_lim(b, nbuf, cap);
            ui_strcat_lim(b, " lv=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)pages[p].level); ui_strcat_lim(b, nbuf, cap);
            ui_strcat_lim(b, " par=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)pages[p].parent_page); ui_strcat_lim(b, nbuf, cap);
            ui_strcat_lim(b, " it=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)it_cnt); ui_strcat_lim(b, nbuf, cap);
            ui_strcat_lim(b, " t=", cap);   ui_strcat_lim(b, title ? title : "", cap);
            ui_strcat_lim(b, "\n", cap);
        }
    }
    s5_dmb_sy();
    s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);

    ui_strcat_lim(b, "keys(", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.key_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "):\n", cap);
    uint32_t kc = (g_ui_diag.key_count > S5_UI_DIAG_MAX_KEYS) ? S5_UI_DIAG_MAX_KEYS : (uint32_t)g_ui_diag.key_count;
    for (uint32_t i = 0u; i < kc; ++i) {
        const S5UiDiagKeyRec *kr = &g_ui_diag.keys[i];
        ui_strcat_lim(b, "  b0=", cap); ui_append_hex8(b, cap, kr->b0_trig);
        ui_strcat_lim(b, "/", cap);     ui_append_hex8(b, cap, kr->b0_rep);
        ui_strcat_lim(b, " b1=", cap);  ui_append_hex8(b, cap, kr->b1_trig);
        ui_strcat_lim(b, " b2=", cap);  ui_append_hex8(b, cap, kr->b2_trig);
        ui_strcat_lim(b, " k=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->key); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " z=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->zone_before); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, "->", cap);    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->zone_after); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " l1=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->l1_sel); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " l2=", cap);  ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->l2_sel); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " c=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->cursor); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " d=", cap);   ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kr->nav_depth); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, "\n", cap);
    }

    ui_strcat_lim(b, "evts(", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_ui_diag.evt_count); ui_strcat_lim(b, nbuf, cap);
    ui_strcat_lim(b, "):\n", cap);
    uint32_t ec = (g_ui_diag.evt_count > S5_UI_DIAG_MAX_EVTS) ? S5_UI_DIAG_MAX_EVTS : (uint32_t)g_ui_diag.evt_count;
    uint32_t estart = (g_ui_diag.evt_count < S5_UI_DIAG_MAX_EVTS) ? 0u : (uint32_t)g_ui_diag.evt_head;
    for (uint32_t i = 0u; i < ec; ++i) {
        const S5UiDiagEventRec *er = &g_ui_diag.events[(estart + i) % S5_UI_DIAG_MAX_EVTS];
        char tbuf[6];
        tbuf[0] = er->tag[0]; tbuf[1] = er->tag[1]; tbuf[2] = er->tag[2]; tbuf[3] = er->tag[3]; tbuf[4] = '\0';
        ui_strcat_lim(b, "  @", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)er->ms); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " ", cap);   ui_strcat_lim(b, tbuf, cap);
        ui_strcat_lim(b, " ", cap);   ui_append_hex8(b, cap, er->a);
        ui_strcat_lim(b, " ", cap);   ui_append_hex8(b, cap, er->b);
        ui_strcat_lim(b, " ", cap);   ui_append_hex8(b, cap, er->c);
        ui_strcat_lim(b, "\n", cap);
    }

    S5KeyCaptureInfo kcap;
    if (s5_key_get_last_capture(&kcap) == S5_OK) {
        const S5KeyDesc *kd = s5_key_get_desc(kcap.key_id);
        ui_strcat_lim(b, "last_key id=", cap); ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kcap.key_id); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " b=", cap);          ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kcap.bank); ui_strcat_lim(b, nbuf, cap);
        ui_strcat_lim(b, " m=", cap);          ui_append_hex8(b, cap, kcap.mask);
        ui_strcat_lim(b, " scr=", cap);        ui_append_hex8(b, cap, (uint32_t)kcap.screen_id);
        ui_strcat_lim(b, " dm=", cap);         ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)kcap.disp_mode); ui_strcat_lim(b, nbuf, cap);
        if (kd && kd->name) {
            ui_strcat_lim(b, " ", cap);
            ui_strcat_lim(b, kd->name, cap);
        }
        ui_strcat_lim(b, "\n", cap);
    }

    uint32_t len = 0u;
    while (len < cap && b[len]) len++;
    *out_pos += len;
}

int s5_ui_flush_diag_log(void) {
#ifdef S5_HOST_TEST
    return S5_OK;
#else
    if (!S5_LOG_ENABLED()) return S5_OK;
    int rc = s5_log_flush_sd();
    if (rc == S5_OK) {
        g_ui_state.diag_flush_cnt++;
        g_ui_diag.need_flush = 0u;
        s_last_diag_flush_ms = g_ui_state.now_ms;
    }
    return rc;
#endif
}

static const char *ui_plg_status_text(uint8_t status) {
    switch (status) {
    case S5_PLG_OK:        return "已启用";
    case S5_PLG_UNLOADED:  return "已卸载";
    case S5_PLG_QUIESCING: return "正在静默";
    case S5_PLG_ERR_OPEN:  return "失败:未找到";
    case S5_PLG_ERR_HDR:   return "失败:格式错";
    case S5_PLG_ERR_CRC:   return "失败:CRC错";
    case S5_PLG_ERR_OOM:   return "失败:内存满";
    case S5_PLG_ERR_RELOC: return "失败:重定位";
    case S5_PLG_ERR_INIT:  return "失败:初始化";
    default:               return "失败:未知";
    }
}

static void ui_sys_fmt_global_summary(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    char nbuf[16];
    uint32_t cat_cnt = s5_plugin_catalog_count();
    uint32_t free_kb = s5_plugin_arena_free_bytes() / 1024u;
    buf[0] = '\0';
    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)g_plugin_ledger.loaded_count);
    ui_strcat_lim(buf, nbuf, max_len);
    if (cat_cnt > 0u) {
        ui_strcat_lim(buf, "/", max_len);
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)cat_cnt);
        ui_strcat_lim(buf, nbuf, max_len);
    }
    ui_strcat_lim(buf, " · ", max_len);
    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)free_kb);
    ui_strcat_lim(buf, nbuf, max_len);
    ui_strcat_lim(buf, "KB", max_len);
}

static int32_t ui_sys_get_plg_ok(void *ctx) {
    uint32_t idx = (uint32_t)(uintptr_t)ctx;
    S5PluginCatalogEntry ent;
    if (s5_plugin_catalog_get(idx, &ent) != S5_OK || !ent.enabled)
        return 0;
    if (ent.ledger_slot >= 0 && (uint32_t)ent.ledger_slot < S5_PLUGIN_MAX_COUNT) {
        uint8_t st = g_plugin_ledger.records[ent.ledger_slot].status;
        return (st == S5_PLG_OK || st == S5_PLG_UNLOADED) ? 1 : 0;
    }
    return 1;
}

static void ui_sys_fmt_plg_status(void *ctx, char *buf, uint32_t max_len) {
    uint32_t idx = (uint32_t)(uintptr_t)ctx;
    S5PluginCatalogEntry ent;
    if (s5_plugin_catalog_get(idx, &ent) != S5_OK) {
        ui_strcpy_lim(buf, "未知", max_len);
        return;
    }
    if (ent.ledger_slot >= 0 && (uint32_t)ent.ledger_slot < S5_PLUGIN_MAX_COUNT) {
        uint8_t st = g_plugin_ledger.records[ent.ledger_slot].status;
        if (st == S5_PLG_OK) {
            ui_strcpy_lim(buf, ent.enabled ? "已启用" : "待重启关闭", max_len);
            return;
        }
        if (st == S5_PLG_UNLOADED) {
            ui_strcpy_lim(buf, ent.enabled ? "待重启启用" : "已关闭", max_len);
            return;
        }
        if (!ent.enabled) {
            ui_strcpy_lim(buf, "已关闭", max_len);
            return;
        }
        ui_strcpy_lim(buf, ui_plg_status_text(st), max_len);
        return;
    }
    ui_strcpy_lim(buf, ent.enabled ? "待重启启用" : "已关闭", max_len);
}

static void ui_sys_fmt_no_plg(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    ui_strcpy_lim(buf, g_plugin_ledger.list_found ? "MODS 无插件" : "未发现 .s5p", max_len);
}

static void ui_sys_on_plg_detail(void *ctx) {
    uint32_t idx = (uint32_t)(uintptr_t)ctx;
    if (idx >= S5_PLUGIN_CATALOG_MAX) return;
    S5PluginCatalogEntry ent;
    if (s5_plugin_catalog_get(idx, &ent) != S5_OK) return;

    const S5PluginRecord *rec = (ent.ledger_slot >= 0 && (uint32_t)ent.ledger_slot < S5_PLUGIN_MAX_COUNT)
        ? &g_plugin_ledger.records[ent.ledger_slot] : 0;

    char nbuf[16];
    s_plg_dlg_msg[0] = '\0';
    ui_strcat_lim(s_plg_dlg_msg, "序号: #", sizeof(s_plg_dlg_msg));
    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)(idx + 1u));
    ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
    ui_strcat_lim(s_plg_dlg_msg, "  状态: ", sizeof(s_plg_dlg_msg));

    if (rec && rec->status == S5_PLG_OK) {
        ui_strcat_lim(s_plg_dlg_msg, ent.enabled ? "已启用\n代码: " : "待重启关闭\n代码: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rec->payload_size);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, " B  数据: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rec->bss_size);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, " B\n基址: ", sizeof(s_plg_dlg_msg));
        ui_append_hex8(s_plg_dlg_msg, sizeof(s_plg_dlg_msg), rec->load_base);
        ui_strcat_lim(s_plg_dlg_msg, "\nSET开关 · 拨轮调序(重启生效)", sizeof(s_plg_dlg_msg));
    } else if (!rec || rec->status == S5_PLG_UNLOADED) {
        if (ent.enabled) {
            ui_strcat_lim(s_plg_dlg_msg, "待重启启用\n已排入启动清单 · 拨轮可调序\n重启相机后正式加载", sizeof(s_plg_dlg_msg));
        } else {
            ui_strcat_lim(s_plg_dlg_msg, "已关闭\n配置已保留在 KV 中\nSET一键启用(重启生效)", sizeof(s_plg_dlg_msg));
        }
    } else {
        ui_strcat_lim(s_plg_dlg_msg, ent.enabled ? ui_plg_status_text(rec->status) : "已关闭", sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, "\n错误码: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)rec->status);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, "  返回: ", sizeof(s_plg_dlg_msg));
        ui_fmt_int(nbuf, sizeof(nbuf), rec->init_rc);
        ui_strcat_lim(s_plg_dlg_msg, nbuf, sizeof(s_plg_dlg_msg));
        ui_strcat_lim(s_plg_dlg_msg, "\nSET开关 · 修改后重启生效", sizeof(s_plg_dlg_msg));
    }

    S5UiDialogSpec dlg;
    uint8_t *dp = (uint8_t *)&dlg;
    for (uint32_t i = 0u; i < sizeof(dlg); ++i) dp[i] = 0u;
    dlg.title    = ent.name;
    dlg.message  = s_plg_dlg_msg;
    dlg.btn_left = "确定";
    (void)s5_ui_show_dialog(&dlg);
}

static void ui_sys_on_plg_toggle(void *ctx) {
    uint32_t idx = (uint32_t)(uintptr_t)ctx;
    S5PluginCatalogEntry ent;
    if (s5_plugin_catalog_get(idx, &ent) != S5_OK)
        return;

    int want_en = ent.enabled ? 0 : 1;
    int new_idx = s5_plugin_catalog_set_enabled(ent.name, want_en);
    if (new_idx == S5_ERR_BUSY) {
        s5_ui_toast("已达 24 插件上限", 1500u);
        return;
    }
    if (new_idx < 0)
        return;

    ui_sync_clock_ms(0u);
    s_plg_list_ms      = g_ui_state.now_ms;
    s_plg_list_due_now = 1u;
    s5_dmb_sy();
    s_plg_list_dirty   = 1u;
    s5_dmb_sy();

    s5_ui_refresh_system_pages();
    if (s_sys_l2_plgs >= 0 && g_ui_state.nav_depth >= 1u && s_nav[0].page == s_sys_l2_plgs) {
        s_nav[0].cursor = (uint32_t)new_idx;
        ui_reanchor_to_page(s_sys_l2_plgs, 1);
    }

    char tbuf[S5_UI_TOAST_MAX];
    tbuf[0] = '\0';
    if (want_en) {
        char nbuf[12];
        ui_strcat_lim(tbuf, "已启用 #", sizeof(tbuf));
        ui_fmt_int(nbuf, sizeof(nbuf), new_idx + 1);
        ui_strcat_lim(tbuf, nbuf, sizeof(tbuf));
        ui_strcat_lim(tbuf, "，重启后生效", sizeof(tbuf));
    } else {
        ui_strcat_lim(tbuf, "已关闭 ", sizeof(tbuf));
        ui_strcat_lim(tbuf, ent.name, sizeof(tbuf));
        ui_strcat_lim(tbuf, "，重启生效", sizeof(tbuf));
    }
    s5_ui_toast(tbuf, 1800u);
}

static void ui_sys_on_plg_move(uint32_t cat_idx, int delta) {
    S5PluginCatalogEntry ent;
    if (s5_plugin_catalog_get(cat_idx, &ent) != S5_OK)
        return;
    if (!ent.enabled) {
        s5_ui_toast("仅已启用插件可调序", 1200u);
        return;
    }
    int new_idx = s5_plugin_catalog_move(ent.name, delta);
    if (new_idx < 0)
        return;

    ui_sync_clock_ms(0u);
    s_plg_list_ms      = g_ui_state.now_ms;
    s_plg_list_due_now = 0u;
    s5_dmb_sy();
    s_plg_list_dirty   = 1u;
    s5_dmb_sy();

    s5_ui_refresh_system_pages();
    if (s_sys_l2_plgs >= 0 && g_ui_state.nav_depth >= 1u && s_nav[0].page == s_sys_l2_plgs) {
        s_nav[0].cursor = (uint32_t)new_idx;
        ui_reanchor_to_page(s_sys_l2_plgs, 1);
    }

    char nbuf[12];
    char tbuf[S5_UI_TOAST_MAX];
    tbuf[0] = '\0';
    ui_strcat_lim(tbuf, "#", sizeof(tbuf));
    ui_fmt_int(nbuf, sizeof(nbuf), new_idx + 1);
    ui_strcat_lim(tbuf, nbuf, sizeof(tbuf));
    ui_strcat_lim(tbuf, " ", sizeof(tbuf));
    ui_strcat_lim(tbuf, ent.name, sizeof(tbuf));
    ui_strcat_lim(tbuf, " (重启生效)", sizeof(tbuf));
    s5_ui_toast(tbuf, 1200u);
}

static int ui_flush_list_locked(int *out_saved) {
    if (out_saved) *out_saved = 0;
    s5_mutex_lock(&s_list_flush_lock);
    /* Wait for any direct s5_plugin_list_save() call to finish & close() */
    s5_plugin_list_wait_idle();
    uint32_t had_dirty = __sync_lock_test_and_set(&s_plg_list_dirty, 0u);
    uint32_t had_retry = __sync_lock_test_and_set(&s_plg_list_retry, 0u);
    int rc = S5_OK;
    if (had_dirty != 0u || had_retry != 0u) {
        s_plg_list_due_now = 0u;
        rc = s5_plugin_list_save();
        if (rc != S5_OK) {
            s_plg_list_retry = 1u;
        } else if (out_saved) {
            *out_saved = 1;
        }
    }
    s5_mutex_unlock(&s_list_flush_lock);
    return rc;
}

void s5_ui_process_pending_ops(void) {
    if (s_ui_poff_flushed)
        return;
    int need_list = (s_plg_list_dirty != 0u || (s_plg_list_retry != 0u && s_plg_list_due_now != 0u)) ? 1 : 0;
    if (!s_sys_refresh_pending && !s_plg_scan_pending && !need_list)
        return;
#ifndef S5_HOST_TEST
    if (s5_ui_is_rendering())
        return;
#endif
    if (s5_ui_is_cb_active() || s5_sched_is_busy())
        return;
    if (!s5_trylock_acquire(&s_plg_op_busy))
        return;

    /* 0. Deferred system-page refresh (e.g. triggered from DevLink thread or while EGL was busy) */
    if (s_sys_refresh_pending) {
        s_sys_refresh_pending = 0u;
        s5_ui_refresh_system_pages();
        if (g_ui_state.visible)
            ui_commit_now(1);
    }

    /* 1. Auto-scan A:\MODS\*.s5p when entering Plugin Management */
    if (s_plg_scan_pending && !s_ui_poff_flushed) {
        s_plg_scan_pending = 0u;
        S5UiHandle saved_page = (g_ui_state.nav_depth >= 1u) ? s_nav[0].page : S5_UI_INVALID_HANDLE;
        int added = s5_plugin_catalog_scan_sd();
        s5_ui_refresh_system_pages();
        if (saved_page >= 0)
            ui_reanchor_to_page(saved_page, 1);
        if (added > 0) {
            char nbuf[12];
            char tbuf[S5_UI_TOAST_MAX];
            tbuf[0] = '\0';
            ui_strcat_lim(tbuf, "新发现 ", sizeof(tbuf));
            ui_fmt_int(nbuf, sizeof(nbuf), added);
            ui_strcat_lim(tbuf, nbuf, sizeof(tbuf));
            ui_strcat_lim(tbuf, " 个插件", sizeof(tbuf));
            s5_ui_toast(tbuf, 1400u);
        }
        if (g_ui_state.visible)
            ui_commit_now(1);
    }

    /* 2. Persist modified LIST.TXT to SD (serialized via s_list_flush_lock with pre-poweroff flush!) */
    if (!s_ui_poff_flushed && (s_plg_list_dirty || (s_plg_list_retry && s_plg_list_due_now))) {
        int was_immediate = s_plg_list_due_now ? 1 : 0;
        int due = (!g_ui_state.visible || was_immediate ||
                   (g_ui_state.nav_depth >= 1u && s_nav[0].page != s_sys_l2_plgs) ||
                   (int32_t)(g_ui_state.now_ms - s_plg_list_ms) >= (int32_t)UI_PLG_LIST_DEBOUNCE_MS) ? 1 : 0;
        if (due) {
            int did_save = 0;
            int src = ui_flush_list_locked(&did_save);
            if (g_ui_state.visible && (src != S5_OK || did_save)) {
                if (src != S5_OK) {
                    s5_ui_toast("清单保存失败：无 SD 卡", 1600u);
                } else if (!was_immediate) {
                    s5_ui_toast("清单已保存，重启后生效", 1600u);
                }
                ui_commit_now(1);
            }
        }
    }

    s5_trylock_release(&s_plg_op_busy);
}

static int32_t ui_sys_get_debug_log(void *ctx) {
    (void)ctx;
    return s5_log_is_enabled();
}

static void ui_sys_set_debug_log(void *ctx, int32_t v) {
    (void)ctx;
    s5_log_set_enabled(v ? 1 : 0);
    if (v)
        S5_LOG("[core] debug_log=ON\n");
}

static void ui_sys_on_save_cfg(void *ctx) {
    (void)ctx;
    int rc = s5_ui_cfg_save();
#ifndef S5_HOST_TEST
    if (S5_LOG_ENABLED())
        s5_ui_flush_diag_log();
#endif
    if (rc >= 0)
        s5_ui_toast(S5_LOG_ENABLED() ? "配置与日志已保存到 SD 卡" : "配置已保存到 SD 卡", 1500u);
    else
        s5_ui_toast("保存失败：无 SD 卡", 1500u);
}

static void ui_sys_reset_confirm_cb(void *ctx, int32_t btn_idx) {
    (void)ctx;
    if (btn_idx == 1)
        s5_ui_reset_defaults();
}

static void ui_sys_on_reset_defaults(void *ctx) {
    (void)ctx;
    static const S5UiDialogSpec dlg = {
        .title       = "恢复默认设置",
        .message     = "确定将所有插件的设置\n恢复为默认值吗？",
        .btn_left    = "取消",
        .btn_right   = "确认",
        .default_btn = 0u,
        .on_result   = ui_sys_reset_confirm_cb,
    };
    (void)s5_ui_show_dialog(&dlg);
}

static const uint32_t k_bind_presets[] = {
    0u,
    S5_KEY_ID_AF_MODE,
    S5_KEY_ID_DELETE,
    S5_KEY_ID_FN2,
    S5_KEY_ID_DISP,
    S5_KEY_ID_AF_ON,
    S5_KEY_ID_MOVIE,
    S5_KEY_ID_LVF,
    S5_KEY_ID_LENS_FN,
    S5_KEY_ID_JOY_CENTER,
    S5_KEY_ID_ISO,
    S5_KEY_ID_WB,
    S5_KEY_ID_EXPOSE,
    S5_KEY_ID_GRIP_FN,
    S5_KEY_ID_AF_MF,
};
#define K_BIND_PRESET_CNT ((uint32_t)(sizeof(k_bind_presets) / sizeof(k_bind_presets[0])))

static void ui_sys_on_key_learn_dlg_res(void *ctx, int32_t btn_idx) {
    (void)ctx;
    if (btn_idx < 0 || btn_idx == 0)
        s5_key_learn_cancel();
}

static void ui_sys_on_key_learn_captured(void *ctx, const S5KeyCaptureInfo *cap) {
    (void)ctx;
    s5_ui_close_dialog();
    if (!cap) {
        s5_ui_toast("已取消按键绑定", 1200u);
        return;
    }
    if (s_learn_target_act < 0)
        return;
    if (s5_key_action_set_binding(s_learn_target_act, cap->key_id, cap->hold_key_id) == S5_OK) {
        g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
        S5KeyBindingInfo bi;
        const S5KeyDesc *kd = s5_key_get_desc(cap->key_id);
        const S5KeyDesc *hd = (cap->hold_key_id != 0u) ? s5_key_get_desc(cap->hold_key_id) : 0;
        s_key_toast_buf[0] = '\0';
        ui_strcat_lim(s_key_toast_buf, "已绑定: ", sizeof(s_key_toast_buf));
        if (hd && hd->label) {
            ui_strcat_lim(s_key_toast_buf, hd->label, sizeof(s_key_toast_buf));
            ui_strcat_lim(s_key_toast_buf, "+", sizeof(s_key_toast_buf));
        }
        ui_strcat_lim(s_key_toast_buf, (kd && kd->label) ? kd->label : "按键", sizeof(s_key_toast_buf));
        if (s5_key_action_get_binding(s_learn_target_act, &bi) == S5_OK && bi.has_conflict)
            ui_strcat_lim(s_key_toast_buf, "(冲突)", sizeof(s_key_toast_buf));
        s5_ui_toast(s_key_toast_buf, 1600u);
    }
}

static void ui_sys_on_spy_captured(void *ctx, const S5KeyCaptureInfo *cap) {
    (void)ctx;
    s5_ui_close_dialog();
    if (!cap) {
        s5_ui_toast("已退出按键监听", 1200u);
        return;
    }
    const S5KeyDesc *kd = s5_key_get_desc(cap->key_id);
    s_key_toast_buf[0] = '\0';
    ui_strcat_lim(s_key_toast_buf, "捕获: ", sizeof(s_key_toast_buf));
    ui_strcat_lim(s_key_toast_buf, (kd && kd->label) ? kd->label : "未知", sizeof(s_key_toast_buf));
    ui_strcat_lim(s_key_toast_buf, " ", sizeof(s_key_toast_buf));
    ui_append_hex8(s_key_toast_buf, sizeof(s_key_toast_buf), cap->mask);
    s5_ui_toast(s_key_toast_buf, 1800u);
}

static int32_t ui_sys_get_action_preset(void *ctx) {
    S5KeyHandle ah = (S5KeyHandle)(intptr_t)ctx;
    S5KeyBindingInfo bi;
    if (s5_key_action_get_binding(ah, &bi) != S5_OK || bi.key_id == 0u)
        return 0;
    if (bi.hold_key_id == 0u) {
        for (uint32_t i = 0u; i < K_BIND_PRESET_CNT; ++i) {
            if (k_bind_presets[i] == bi.key_id)
                return (int32_t)i;
        }
    }
    return 1;
}

static void ui_sys_set_action_preset(void *ctx, int32_t v) {
    S5KeyHandle ah = (S5KeyHandle)(intptr_t)ctx;
    uint32_t idx = (v >= 0 && (uint32_t)v < K_BIND_PRESET_CNT) ? (uint32_t)v : 0u;
    if (s5_key_action_set_binding(ah, k_bind_presets[idx], 0u) == S5_OK)
        g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
}

static void ui_sys_fmt_action_binding(void *ctx, char *buf, uint32_t max_len) {
    S5KeyHandle ah = (S5KeyHandle)(intptr_t)ctx;
    S5KeyBindingInfo bi;
    if (s5_key_action_get_binding(ah, &bi) != S5_OK || bi.key_id == 0u) {
        ui_strcpy_lim(buf, "未绑定", max_len);
        return;
    }
    buf[0] = '\0';
    if (bi.has_conflict)
        ui_strcat_lim(buf, "[冲突]", max_len);
    if (bi.hold_key_id != 0u) {
        const S5KeyDesc *hd = s5_key_get_desc(bi.hold_key_id);
        ui_strcat_lim(buf, (hd && hd->label) ? hd->label : "组合", max_len);
        ui_strcat_lim(buf, "+", max_len);
    }
    const S5KeyDesc *kd = s5_key_get_desc(bi.key_id);
    ui_strcat_lim(buf, (kd && kd->label) ? kd->label : "已绑定", max_len);
}

/* 动作行按 SET 后先给"绑定按键 / 解绑"二选一。
 * 学习模式会把所有物理按键吃掉（s5_key_learn_try_capture 先行拦截），所以"解绑"不能
 * 做成学习对话框里的按钮——那个对话框只有半按快门能退出，按钮永远按不到。 */
static void ui_sys_on_action_menu_res(void *ctx, int32_t btn_idx) {
    S5KeyHandle ah = (S5KeyHandle)(intptr_t)ctx;
    if (btn_idx == 1) {                                   /* 解绑 */
        if (s5_key_action_set_binding(ah, 0u, 0u) == S5_OK) {
            g_ui_state.cfg_status = S5_UI_CFG_DIRTY;
            s5_ui_toast("已解绑", 1200u);
        } else {
            s5_ui_toast("解绑失败", 1200u);
        }
        return;
    }
    if (btn_idx != 0) return;                             /* Q/BACK：什么都不做 */
    s_learn_target_act = ah;
    ui_strcpy_lim(s_key_learn_msg,
                  "请按下要绑定的按键\n(支持按住修饰键组合)\n半按快门取消",
                  sizeof(s_key_learn_msg));
    S5UiDialogSpec dlg;
    uint8_t *dp = (uint8_t *)&dlg;
    for (uint32_t i = 0u; i < sizeof(dlg); ++i) dp[i] = 0u;
    dlg.title     = s5_key_action_get_label(ah);
    dlg.message   = s_key_learn_msg;
    dlg.btn_left  = "取消";
    dlg.on_result = ui_sys_on_key_learn_dlg_res;
    if (s5_key_learn_start(ui_sys_on_key_learn_captured, 0) == S5_OK)
        (void)s5_ui_show_dialog(&dlg);
}

static void ui_sys_on_action_learn(void *ctx) {
    S5KeyHandle ah = (S5KeyHandle)(intptr_t)ctx;
    char cur[40];
    ui_sys_fmt_action_binding(ctx, cur, sizeof(cur));
    ui_strcpy_lim(s_key_learn_msg, "当前: ", sizeof(s_key_learn_msg));
    ui_strcat_lim(s_key_learn_msg, cur, sizeof(s_key_learn_msg));
    S5UiDialogSpec dlg;
    uint8_t *dp = (uint8_t *)&dlg;
    for (uint32_t i = 0u; i < sizeof(dlg); ++i) dp[i] = 0u;
    dlg.title       = s5_key_action_get_label(ah);
    dlg.message     = s_key_learn_msg;
    dlg.btn_left    = "绑定按键";
    dlg.btn_right   = "解绑";
    dlg.default_btn = 0u;
    dlg.ctx         = (void *)(intptr_t)ah;
    dlg.on_result   = ui_sys_on_action_menu_res;
    (void)s5_ui_show_dialog(&dlg);
}

static void ui_sys_fmt_spy_last(void *ctx, char *buf, uint32_t max_len) {
    (void)ctx;
    S5KeyCaptureInfo cap;
    if (s5_key_get_last_capture(&cap) != S5_OK) {
        ui_strcpy_lim(buf, "按SET捕获", max_len);
        return;
    }
    const S5KeyDesc *kd = s5_key_get_desc(cap.key_id);
    char nbuf[12];
    buf[0] = '\0';
    ui_strcat_lim(buf, (kd && kd->label) ? kd->label : "未知", max_len);
    ui_strcat_lim(buf, " #", max_len);
    ui_fmt_int(nbuf, sizeof(nbuf), (int32_t)cap.key_id);
    ui_strcat_lim(buf, nbuf, max_len);
}

static void ui_sys_on_spy_start(void *ctx) {
    (void)ctx;
    ui_strcpy_lim(s_key_learn_msg,
                  "按键监听模式已开启\n请按任意物理键查看定义\n半按快门取消",
                  sizeof(s_key_learn_msg));
    static const S5UiDialogSpec dlg = {
        .title     = "按键诊断监听",
        .message   = s_key_learn_msg,
        .btn_left  = "取消",
        .on_result = ui_sys_on_key_learn_dlg_res,
    };
    if (s5_key_learn_start(ui_sys_on_spy_captured, 0) == S5_OK)
        (void)s5_ui_show_dialog(&dlg);
}

static void ui_clear_page_items_sys(S5UiHandle page) {
    s5_mutex_lock(&s_ui_tbl_lock);
    if (page >= 0 && (uint32_t)page < s_page_cap) {
        ui_item_write_begin();
        for (uint32_t i = 0u; i < s_item_cap; ++i) {
            if (s_items[i].used && (S5UiHandle)s_items[i].page_id == page) {
                s_items[i].used = 0u;
                if (g_ui_state.total_item_count > 0u)
                    ui_set_total_items(g_ui_state.total_item_count - 1u);
            }
        }
        ui_item_write_end();
    }
    s5_mutex_unlock(&s_ui_tbl_lock);
}

void s5_ui_request_system_refresh(void) {
#ifdef S5_HOST_TEST
    s5_ui_refresh_system_pages();
#else
    s_sys_refresh_pending = 1u;
    s5_dmb_sy();
#endif
}

int s5_ui_is_mutating(void) {
    s5_dmb_sy();
    return s_ui_sys_mutating ? 1 : 0;
}

void s5_ui_refresh_system_pages(void) {
    s5_mutex_lock(&s_ui_sys_lock);

    /* Take atomic full catalog snapshot under s_plg_lock BEFORE Dekker EGL handshake (0 dropped rows!) */
    uint32_t cat_cnt = s5_plugin_catalog_snapshot(s_plg_snap, S5_PLUGIN_CATALOG_MAX);

#ifndef S5_HOST_TEST
    /* Dekker mutual exclusion with EGL thread: block new EGL frames, wait for current frame to exit */
    s_ui_sys_mutating = 1u;
    s5_dmb_sy();
    for (uint32_t w = 0u; s5_ui_is_rendering() && w < 50u; w += 2u)
        s5_yield_ms(2u);
    if (s5_ui_is_rendering()) {
        s_ui_sys_mutating = 0u;
        s5_dmb_sy();
        s_sys_refresh_pending = 1u;
        s5_mutex_unlock(&s_ui_sys_lock);
        return;
    }
#endif

    if (s_sys_l2_plgs >= 0 && (uint32_t)s_sys_l2_plgs < s_page_cap && s_pages[s_sys_l2_plgs].used) {
        ui_clear_page_items_sys(s_sys_l2_plgs);
        if (cat_cnt == 0u) {
            static const S5UiItemSpec no_plg = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF100u,
                .kind          = S5_UI_INFO,
                .label         = "当前无可用插件",
                .format_val    = ui_sys_fmt_no_plg,
            };
            (void)ui_register_item_owned(s_sys_l2_plgs, &no_plg, -1);
        } else {
            /* Write into inactive label bank while EGL is excluded so readers never observe torn strings */
            uint8_t bank = (uint8_t)(s_plg_label_bank ^ 1u);
            s_plg_label_bank = bank;
            for (uint32_t i = 0u; i < cat_cnt && i < S5_PLUGIN_CATALOG_MAX; ++i) {
                const S5PluginCatalogEntry *ent = &s_plg_snap[i];
                ui_strcpy_lim(s_plg_row_labels[bank][i], ent->name, sizeof(s_plg_row_labels[bank][i]));
                int is_ok = ent->enabled ? 1 : 0;
                if (is_ok && ent->ledger_slot >= 0 && (uint32_t)ent->ledger_slot < S5_PLUGIN_MAX_COUNT) {
                    uint8_t st = g_plugin_ledger.records[ent->ledger_slot].status;
                    if (st != S5_PLG_OK && st != S5_PLG_UNLOADED)
                        is_ok = 0;
                }
                S5UiItemSpec plg_row;
                uint8_t *rp = (uint8_t *)&plg_row;
                for (uint32_t k = 0u; k < sizeof(plg_row); ++k) rp[k] = 0u;
                plg_row.plugin_fourcc = S5_UI_FOURCC_SYS;
                plg_row.item_id       = (uint16_t)(0xF101u + i);
                plg_row.kind          = S5_UI_ACTION;
                plg_row.flags         = is_ok ? S5_UI_FLAG_HIGHLIGHT_ON : S5_UI_FLAG_NONE;
                plg_row.label         = s_plg_row_labels[bank][i];
                plg_row.ctx           = (void *)(uintptr_t)i;
                plg_row.get_val       = ui_sys_get_plg_ok;
                plg_row.format_val    = ui_sys_fmt_plg_status;
                plg_row.on_action     = ui_sys_on_plg_toggle;
                (void)ui_register_item_owned(s_sys_l2_plgs, &plg_row, -1);
            }
        }
    }

    if (s_sys_l2_keymap >= 0 && (uint32_t)s_sys_l2_keymap < s_page_cap && s_pages[s_sys_l2_keymap].used) {
        ui_clear_page_items_sys(s_sys_l2_keymap);
        uint32_t act_cnt = s5_key_action_count();
        if (act_cnt == 0u) {
            static const S5UiItemSpec no_act = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF200u,
                .kind          = S5_UI_INFO,
                .label         = "暂无可绑定动作",
            };
            (void)ui_register_item_owned(s_sys_l2_keymap, &no_act, -1);
        } else {
            for (uint32_t i = 0u; i < act_cnt && i < S5_KEY_MAX_ACTIONS; ++i) {
                S5KeyHandle ah = s5_key_action_get_handle_at(i);
                if (ah < 0 || (uint32_t)ah >= S5_KEY_MAX_ACTIONS) continue;
                /* Copy label into Core static storage so unloading a plugin never leaves a dangling .rodata pointer */
                ui_strcpy_lim(s_act_labels[ah], s5_key_action_get_label(ah), sizeof(s_act_labels[ah]));
                S5UiItemSpec act_row;
                uint8_t *ap = (uint8_t *)&act_row;
                for (uint32_t k = 0u; k < sizeof(act_row); ++k) ap[k] = 0u;
                act_row.plugin_fourcc = S5_UI_FOURCC_SYS;
                act_row.item_id       = (uint16_t)(0xF201u + i);
                act_row.kind          = S5_UI_INT;
                act_row.flags         = S5_UI_FLAG_HIGHLIGHT_ON;
                act_row.label         = s_act_labels[ah];
                act_row.int_min       = 0;
                act_row.int_max       = (int16_t)(K_BIND_PRESET_CNT - 1u);
                act_row.int_step      = 1;
                act_row.ctx           = (void *)(intptr_t)ah;
                act_row.get_val       = ui_sys_get_action_preset;
                act_row.set_val       = ui_sys_set_action_preset;
                act_row.format_val    = ui_sys_fmt_action_binding;
                act_row.on_action     = ui_sys_on_action_learn;
                (void)ui_register_item_owned(s_sys_l2_keymap, &act_row, -1);
            }
        }
        static const S5UiItemSpec spy_row = {
            .plugin_fourcc = S5_UI_FOURCC_SYS,
            .item_id       = 0xF220u,
            .kind          = S5_UI_ACTION,
            .flags         = S5_UI_FLAG_LIVE,
            .refresh_ms    = 200u,
            .label         = "按键诊断监听",
            .format_val    = ui_sys_fmt_spy_last,
            .on_action     = ui_sys_on_spy_start,
        };
        (void)ui_register_item_owned(s_sys_l2_keymap, &spy_row, -1);
    }

    if (g_ui_state.nav_depth >= 1u && s_nav[0].page >= 0 &&
        (uint32_t)s_nav[0].page < s_page_cap && s_pages[s_nav[0].page].used) {
        ui_reanchor_to_page(s_nav[0].page, 1);
    } else {
        ui_clamp_nav_top();
    }
    s_ui_sys_mutating = 0u;
    s5_dmb_sy();
    s5_mutex_unlock(&s_ui_sys_lock);
}

void s5_ui_finalize_boot(void) {
    s5_ui_set_loading_owner(-1);

    /* Built-in Left-Rail L1 Tab: "全局设置"
     *   - L2 Tab 1: "插件管理" (auto-scans MODS\*.s5p; SET one-click toggle; DIAL reorder; DISP details)
     *   - L2 Tab 2: "配置管理" (save config / reset defaults / plugin & arena summary)
     * Each plugin independently decides whether to create L1-only tabs, L1+L2 tabs, or no UI at all. */
    S5UiHandle l1_global = s5_ui_add_l1_tab("全局设置", S5_UI_FOURCC_SYS);
    if (l1_global >= 0) {
        s_sys_l2_plgs = s5_ui_add_l2_tab(l1_global, "插件管理");

        S5UiHandle l2_cfg = s5_ui_add_l2_tab(l1_global, "配置管理");
        if (l2_cfg >= 0) {
            static const S5UiItemSpec sys_save = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF002u,
                .kind          = S5_UI_ACTION,
                .label         = "保存当前配置",
                .on_action     = ui_sys_on_save_cfg,
            };
            static const S5UiItemSpec sys_reset = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF003u,
                .kind          = S5_UI_ACTION,
                .label         = "恢复默认设置",
                .on_action     = ui_sys_on_reset_defaults,
            };
            static const S5UiItemSpec sys_cnt = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = 0xF004u,
                .kind          = S5_UI_INFO,
                .label         = "已启用插件数",
                .format_val    = ui_sys_fmt_global_summary,
            };
            static const S5UiItemSpec sys_dbg = {
                .plugin_fourcc = S5_UI_FOURCC_SYS,
                .item_id       = S5_UI_ITEM_DEBUG_LOG,
                .kind          = S5_UI_TOGGLE,
                .flags         = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
                .label         = "调试日志",
                .get_val       = ui_sys_get_debug_log,
                .set_val       = ui_sys_set_debug_log,
            };
            (void)s5_ui_register_item(l2_cfg, &sys_save);
            (void)s5_ui_register_item(l2_cfg, &sys_reset);
            (void)s5_ui_register_item(l2_cfg, &sys_cnt);
            S5UiHandle dbg_h = s5_ui_register_item(l2_cfg, &sys_dbg);
            if (dbg_h >= 0 && (uint32_t)dbg_h < s_item_cap) {
                /* Default is always OFF (0) even if early boot preloaded ON from KV */
                s_items[dbg_h].default_val = 0;
                s_items[dbg_h].has_default = 1u;
            }
        }

        s_sys_l2_keymap = s5_ui_add_l2_tab(l1_global, "按键映射");
        s5_ui_refresh_system_pages();
    }

    (void)s5_ui_cfg_load();
    ui_sync_active_content_page(1);
}

/* ========================= SYNTHETIC KEY INJECTION (DEVLINK) ========================= */

#define S5_UI_INJ_Q_CAP 8u
static uint32_t          s_inj_q[S5_UI_INJ_Q_CAP];
static volatile uint32_t s_inj_head = 0u;
static volatile uint32_t s_inj_tail = 0u;

int s5_ui_inject_key(uint32_t key) {
    if (key == 0u) return S5_ERR_INVAL;
    uint32_t h = s_inj_head;
    uint32_t t = s_inj_tail;
    s5_dmb_sy();
    if ((uint32_t)(h - t) >= S5_UI_INJ_Q_CAP)
        return S5_ERR_BUSY;
    s_inj_q[h % S5_UI_INJ_Q_CAP] = key;
    s5_dmb_sy();
    s_inj_head = h + 1u;
    return S5_OK;
}

int s5_ui_drain_injected_key(void) {
    uint32_t t = s_inj_tail;
    if (t == s_inj_head) return 0; /* Lock-free fast-path for ~100 Hz idle uiTSK heartbeat */
    s5_dmb_sy();
    uint32_t key = s_inj_q[t % S5_UI_INJ_Q_CAP];
    s5_dmb_sy();
    s_inj_tail = t + 1u;
    if (key == 0u) return 0;
    if (key == S5_UI_KEY_OPEN_PANEL) {
        s5_ui_open(S5_UI_PAGE_ROOT);
        return 1;
    }
    if (key == S5_UI_KEY_CLOSE_PANEL) {
        s5_ui_close(1);
        return 1;
    }
    return s5_ui_handle_key(key);
}

/* ========================= PURE-C DYNAMIC HOOK CALLBACKS ========================= */

#ifndef S5_HOST_TEST
/* Entry #1: Setup -> Others -> Online Manual (0x0685942A: BL 0x068A35A6)
 * Returns cleanly to 0x0685942E -> 0x068598D0 -> auto commit_ui! */
static void ui_hook_online_manual(uint32_t mode, uint32_t flag) {
    (void)mode;
    (void)flag;
    s5_ui_open(S5_UI_PAGE_ROOT);
    /* Absorb any in-flight/bouncing SET/RIGHT from the native menu press that opened Luminol! */
    s_last_consumed_seq = s_poll_seq;
    s_open_guard_until_ms = g_ui_state.now_ms + 200u;
}

/* Entry #2: Soft key dispatch (0x064759C6) — used by QEMU & serial test injection */
static void ui_hook_soft_key(uint32_t *ev) {
    if (ev && ev[1] == 1u) {
        if ((g_ui_state.visible || g_ui_state.dialog_open) &&
            s_open_guard_until_ms != 0u &&
            (int32_t)(g_ui_state.now_ms - s_open_guard_until_ms) < 0 &&
            !ui_is_back_key(ev[0]) && !ui_is_shutter_key(ev[0])) {
            return;
        }
        if (s5_ui_handle_key(ev[0]))
            return;
    }
    if (s_next_soft_key)
        s_next_soft_key(ev);
}

static int  ui_try_install_postboot1_hooks(void);
extern void s5_devlink_poll_heal(void);
extern void s5_photo_poll_heal(void);

/* Entry #2B: uiTSK Periodic Heartbeat (0x06475E62: BL 0x06832C1C)
 * Runs continuously inside native uiTSK (~100 Hz even when idle with zero key presses!).
 *   1. Drains synthetic DevLink keys on EVERY beat (<=10 ms latency, 100% thread-safe on uiTSK).
 *   2. Advances real 1 ms SYSTIM clock (0x08AB6394) every 50 ms so Toasts auto-dismiss right
 *      on time and S5_UI_FLAG_LIVE items auto-refresh without pressing any button.
 *   3. Periodically self-heals 05_postboot1 & 09_postboot5 hooks even when idle. */
static void ui_hook_heartbeat(void) {
    (void)s5_ui_drain_injected_key();
    if (s_toast_commit_req) {
        s_toast_commit_req = 0u;
        s5_dmb_sy();
        ui_commit_now(1);
    }
    int polled_net = 0;
    uint32_t hw = *(const volatile uint32_t *)(uintptr_t)VA_RTOS_SYSTIM_MS;
    s5_key_remote_tick(hw);
    if (hw != 0u) {
        if (!s_hw_ms_init || (hw - s_last_hb_ms) >= 50u) {
            s_last_hb_ms = hw;
            int need_ui = (g_ui_state.visible || g_ui_state.dialog_open ||
                           s_toast_msg[0] || g_ui_state.dirty || s5_ui_has_active_huds()) ? 1 : 0;
            if (!s_boot_hb_logged) {
                s_boot_hb_logged = 1u;
                uint32_t t_cjk0 = s5_sys_tick_ms();
                if (need_ui)
                    s5_ui_ensure_cjk_font();
                uint32_t ms_cjk = s5_sys_tick_ms() - t_cjk0;
                S5_LOG_BLOCK({
                    char hbline[64];
                    uint32_t p = 0u;
                    s5_fmt_str(hbline, &p, sizeof(hbline), "[prof] hb1 at=");
                    s5_fmt_u32(hbline, &p, sizeof(hbline), hw);
                    s5_fmt_str(hbline, &p, sizeof(hbline), "ms cjk=");
                    s5_fmt_u32(hbline, &p, sizeof(hbline), ms_cjk);
                    s5_fmt_str(hbline, &p, sizeof(hbline), "ms\n");
                    s5_log_str(hbline);
                });
            } else if (need_ui) {
                s5_ui_ensure_cjk_font();
            }
            if (need_ui) {
                s5_ui_on_poll_tick(0u);
                polled_net = 1;
            }
            if ((++s_hb_div & 7u) == 0u) {
                (void)ui_try_install_postboot1_hooks();
                s5_devlink_poll_heal();
                s5_photo_poll_heal();
            }
        }
    }
    if (!polled_net)
        (void)s5_net_poll(); /* Strict 0-overhead early exit when disabled; ~100 Hz net/BT pump */
    s5_ui_process_pending_ops();
    (void)s5_sched_tick(hw);
    if (s_next_ui_heartbeat)
        s_next_ui_heartbeat();
}

static const uint16_t *ui_hook_osd_get_str(uint32_t str_id);
static uint16_t ui_hook_osd_get_char(uint32_t str_id, uint32_t char_idx);

static int ui_try_install_postboot1_hooks(void) {
#ifdef S5_HOST_TEST
    return 0;
#else
    /* 05_postboot1.bin (0x07267000) is DMA-loaded asynchronously from NAND after 03_program boots!
     * Wait until exact stock prologue 70b5 0446 (0x4604B570) appears in RAM — AND automatically
     * re-install if postboot1 DMA overwrites it later! */
    const uint32_t STOCK_PROLOGUE = 0x4604B570u; /* push {r4,r5,r6,lr}; mov r4, r0 */
    /* Aligned halfword reads (VA_OSD_GET_STR = 0x073636F2 is 4n+2 aligned) */
    const volatile uint16_t *p_str = (const volatile uint16_t *)(uintptr_t)VA_OSD_GET_STR;
    const volatile uint16_t *p_chr = (const volatile uint16_t *)(uintptr_t)VA_OSD_GET_CHAR;
    uint32_t w_str = (uint32_t)p_str[0] | ((uint32_t)p_str[1] << 16);
    uint32_t w_chr = (uint32_t)p_chr[0] | ((uint32_t)p_chr[1] << 16);
    int installed = 0;

    if (w_str == STOCK_PROLOGUE) {
        int was_hooked = (s_hk_osd_get_str != S5_HOOK_INVALID_ID);
        if (was_hooked) {
            (void)s5_hook_remove(s_hk_osd_get_str);
            s_hk_osd_get_str = S5_HOOK_INVALID_ID;
        }
        if (s5_hook_inline(VA_OSD_GET_STR, (void *)ui_hook_osd_get_str, &s_hk_osd_get_str, (void **)&s_next_osd_get_str) == S5_HOOK_OK) {
            installed++;
            if (was_hooked) {
                g_ui_state.pb1_heal_cnt++;
                s5_ui_diag_event("PB1H", 1u, g_ui_state.pb1_heal_cnt, w_str);
            }
        }
    }
    if (w_chr == STOCK_PROLOGUE) {
        int was_hooked = (s_hk_osd_get_char != S5_HOOK_INVALID_ID);
        if (was_hooked) {
            (void)s5_hook_remove(s_hk_osd_get_char);
            s_hk_osd_get_char = S5_HOOK_INVALID_ID;
        }
        if (s5_hook_inline(VA_OSD_GET_CHAR, (void *)ui_hook_osd_get_char, &s_hk_osd_get_char, (void **)&s_next_osd_get_char) == S5_HOOK_OK) {
            installed++;
            if (was_hooked) {
                g_ui_state.pb1_heal_cnt++;
                s5_ui_diag_event("PB1H", 2u, g_ui_state.pb1_heal_cnt, w_chr);
            }
        }
    }
    return installed;
#endif
}

static uint32_t ui_decode_phys_pkt(const uint32_t *pkt) {
    if (!pkt) return 0u;
    /* Official DC-S5 V2.9 bitmasks verified directly from 03_program.bin @ 0x06F10054..0x06F10278
     * and 0x0663EB5A:
     *   pkt[1] (+0x04 b0_trig) & pkt[2] (+0x08 b0_rep):
     *     bit0 (0x01)=KEY_LEFT, bit1 (0x02)=KEY_RIGHT, bit2 (0x04)=KEY_UP, bit3 (0x08)=KEY_DOWN,
     *     bit4 (0x10)=KEY_CENTER, bit5 (0x20)=KEY_PLAY, bit6 (0x40)=KEY_DISPLAY,
     *     bit7 (0x80)=KEY_DELETE/BACK, bit8 (0x100)=SHUTTER_HALF, bit9 (0x200)=SHUTTER_FULL,
     *     bit10 (0x400)=AF_ON, bit11 (0x800)=MOVIE, bit13 (0x2000)=KEY_Q_MENU, bit14 (0x4000)=LVF,
     *     bit17 (0x20000)=KEY_AF_MF, bit19 (0x80000)=FN1, bit20 (0x100000)=FN2,
     *     bit21 (0x200000)=KEY_FUNCTION_3 ([•] AF Mode), bit23 (0x800000)=ISO,
     *     bit24 (0x1000000)=WB, bit25 (0x2000000)=EXPOSE, bit26 (0x04000000)=CONTROL_DIAL_LEFT,
     *     bit27 (0x08000000)=RIGHT
     *   pkt[5] (+0x14 b1_trig):
     *     bits 0,2,4,6 (0x55)=Front/Rear/Grip Dial CCW (DIAL_L),
     *     bits 1,3,5,7 (0xAA)=Front/Rear/Grip Dial CW  (DIAL_R),
     *     bit12 (0x1000)=KEY_DELETE_LONG_PRESS, bit14 (0x4000)=BACK, bit21 (0x00200000)=KEY_SET
     *   pkt[9] (+0x24 b2_trig) & pkt[10] (+0x28 b2_rep) (Joystick + Grip):
     *     0x01|0x20=LEFT, 0x02|0x40=RIGHT, 0x04|0x80=UP, 0x08|0x100=DOWN, 0x10|0x200=CENTER */
    uint32_t b0_trig = pkt[1];
    uint32_t b0_rep  = pkt[2];
    uint32_t b1_trig = pkt[5];
    uint32_t b2_trig = pkt[9];
    uint32_t b2_rep  = pkt[10];
    uint32_t touch_ev = pkt[19]; /* +0x4C touch/remote softkey table (0x06F0FD8C: 0x840 = BACK) */
    uint32_t b0_nav  = b0_trig | b0_rep;
    uint32_t b2_nav  = b2_trig | b2_rep;

    /* Shutter takes highest priority so HUDs & Control Panel collapse & pass through immediately */
    if (b0_trig & 0x00000200u)                                                       return S5_UI_KEY_SHUTTER_FULL;
    if (b0_trig & 0x00000100u)                                                       return S5_UI_KEY_SHUTTER_HALF;
    if ((b0_nav & 0x00000004u) || (b2_nav & 0x00000084u) || (b0_trig & 0x04000000u)) return S5_UI_KEY_UP;
    if ((b0_nav & 0x00000008u) || (b2_nav & 0x00000108u) || (b0_trig & 0x08000000u)) return S5_UI_KEY_DOWN;
    if ((b0_nav & 0x00000001u) || (b2_nav & 0x00000021u))                            return S5_UI_KEY_LEFT;
    if ((b0_nav & 0x00000002u) || (b2_nav & 0x00000042u))                            return S5_UI_KEY_RIGHT;
    if (b1_trig & 0x00000055u)                                                       return S5_UI_KEY_DIAL_L;
    if (b1_trig & 0x000000AAu)                                                       return S5_UI_KEY_DIAL_R;
    if ((b0_trig & 0x00000010u) || (b2_trig & 0x00000210u) || (b1_trig & 0x00200000u)) return S5_UI_KEY_CENTER;
    if ((b0_trig & 0x00000080u) || (b1_trig & 0x00004000u) || (touch_ev & 0x00000840u))
                                                                                     return S5_UI_KEY_DELETE;
    if (b1_trig & 0x00001000u)                                                       return S5_UI_KEY_DELETE_LONG;
    if (b0_trig & 0x00220000u)                                                       return S5_UI_KEY_AF_MODE;
    if (b0_trig & 0x00080000u)                                                       return S5_UI_KEY_FN1;
    if (b0_trig & 0x00100000u)                                                       return S5_UI_KEY_FN2;
    if (b0_trig & 0x00000040u)                                                       return S5_UI_KEY_DISP;
    if (b0_trig & 0x00002000u)                                                       return S5_UI_KEY_Q_MENU;
    if (b0_trig & 0x00000020u)                                                       return S5_UI_KEY_PLAY;
    if (b0_trig & 0x00000400u)                                                       return S5_UI_KEY_AF_ON;
    if (b0_trig & 0x00000800u)                                                       return S5_UI_KEY_MOVIE;
    if (b0_trig & 0x00004000u)                                                       return S5_UI_KEY_LVF;
    if (b0_trig & 0x00800000u)                                                       return S5_UI_KEY_ISO;
    if (b0_trig & 0x01000000u)                                                       return S5_UI_KEY_WB;
    if (b0_trig & 0x02000000u)                                                       return S5_UI_KEY_EXPOSE;
    return 0u;
}

/* Weak hooks for DevLink postboot5 & Photo EXIF postboot3 self-healing */
__attribute__((weak)) void s5_devlink_poll_heal(void) {}
__attribute__((weak)) void s5_photo_poll_heal(void) {}

/* Entry #3: Physical key poll gate (0x06642F5C) — captures pkt=[sp+0x48] BEFORE 0x066BFD22/0x066ADCFC!
 * Drives L3 Live Ticker + postboot1/postboot3/postboot5 self-heal + hardware-proven direct button interception! */
static int __attribute__((used, noinline)) ui_hook_phys_gate_with_pkt(uint32_t *pkt) {
    s_poll_seq++;
    if ((s_poll_seq & 7u) == 0u) {
        (void)ui_try_install_postboot1_hooks();
        s5_devlink_poll_heal();
        s5_photo_poll_heal();
    }
    (void)s5_ui_drain_injected_key();
    s5_ui_on_poll_tick(S5_UI_POLL_TICK_MS);

    if (s5_key_learn_is_active() && pkt) {
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
        s5_dmb_sy();
        int cap_ok = s5_key_learn_try_capture(pkt);
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        if (cap_ok) {
            s_last_consumed_seq = s_poll_seq;
            s_hud_blocked_seq   = s_poll_seq;
            g_ui_state.blocked_phys_events++;
            return 1;
        }
    }

    if ((g_ui_state.visible || g_ui_state.dialog_open) && pkt) {
        uint32_t key = ui_decode_phys_pkt(pkt);
        uint32_t any_ev = pkt[1] | pkt[2] | pkt[5] | pkt[9] | pkt[10] | pkt[19];
        /* Guard against phantom/residual SET/RIGHT press right after opening Luminol (never block Back or Shutter!) */
        if (s_open_guard_until_ms != 0u) {
            if ((int32_t)(g_ui_state.now_ms - s_open_guard_until_ms) < 0) {
                if (any_ev == 0u) {
                    s_open_guard_until_ms = 0u; /* Key released -> clear guard immediately! */
                } else if (key == S5_UI_KEY_CENTER || key == S5_UI_KEY_SET || key == S5_UI_KEY_RIGHT) {
                    g_ui_state.blocked_phys_events++;
                    return 1;
                }
            } else {
                s_open_guard_until_ms = 0u;
            }
        }
        int shutter_passthru = 0;
        if (any_ev != 0u && s_last_consumed_seq != s_poll_seq) {
            uint8_t zb = s_focus_zone;
            if (key != 0u) {
                s_last_consumed_seq = s_poll_seq;
                (void)s5_ui_handle_key(key);
                if (ui_is_shutter_key(key)) {
                    s_key_dispatched_seq = s_poll_seq;
                    shutter_passthru = 1;
                }
            }
            if (S5_LOG_ENABLED()) {
                uint32_t idx = (uint32_t)g_ui_diag.key_head % S5_UI_DIAG_MAX_KEYS;
                S5UiDiagKeyRec *kr = &g_ui_diag.keys[idx];
                kr->b0_trig     = pkt[1];
                kr->b0_rep      = pkt[2];
                kr->b1_trig     = pkt[5];
                kr->b2_trig     = pkt[9];
                kr->key         = (uint8_t)key;
                kr->zone_before = zb;
                kr->zone_after  = s_focus_zone;
                kr->l1_sel      = s_l1_sel;
                kr->l2_sel      = s_l2_sel;
                kr->cursor      = (uint8_t)s_nav[g_ui_state.nav_depth ? (g_ui_state.nav_depth - 1u) : 0u].cursor;
                kr->nav_depth   = g_ui_state.nav_depth;
                kr->has_l2      = 0u;
                g_ui_diag.key_head = (uint8_t)((g_ui_diag.key_head + 1u) % S5_UI_DIAG_MAX_KEYS);
                if (g_ui_diag.key_count < S5_UI_DIAG_MAX_KEYS) g_ui_diag.key_count++;
            }
        }
        if (shutter_passthru)
            return s_next_phys_gate ? s_next_phys_gate() : 0; /* Pass shutter S1/S2 through so native menu exits too! */
        g_ui_state.blocked_phys_events++;
        return 1; /* 0x06642F60 (cbnz r0, 0x06642F82) skips native MAIN/REP/ALT! */
    }

    if (s5_key_has_active_hooks() && pkt && s_key_dispatched_seq != s_poll_seq) {
        s_key_dispatched_seq = s_poll_seq;
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
        s5_dmb_sy();
        int key_consumed = s5_key_dispatch_pkt(pkt);
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        if (key_consumed) {
            s_last_consumed_seq = s_poll_seq;
            s_hud_blocked_seq = s_poll_seq;
            g_ui_state.blocked_phys_events++;
            return 1;
        }
    }

    if (s5_ui_has_active_huds() && pkt) {
        uint32_t key = ui_decode_phys_pkt(pkt);
        if (key != 0u && s_last_consumed_seq != s_poll_seq) {
            s_last_consumed_seq = s_poll_seq;
            if (s5_ui_handle_key(key)) {
                s_hud_blocked_seq = s_poll_seq;
                g_ui_state.blocked_phys_events++;
                return 1;
            }
        }
    }

    return s_next_phys_gate ? s_next_phys_gate() : 0;
}

__attribute__((naked)) static void ui_hook_phys_poll_gate(void) {
    __asm__ volatile(
        "add r0, sp, #0x48\n\t"
        "push {r4, lr}\n\t"
        "bl ui_hook_phys_gate_with_pkt\n\t"
        "pop {r4, pc}\n\t"
    );
}

/* Shared 4-way Pure-C Anti-Penetration handler for 0x0663EB5A / E87E / FE34 / E3A6 */
static int ui_intercept_phys_pkt(uint32_t *pkt) {
    if (s5_key_learn_is_active()) {
        if (pkt) {
            s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
            s5_dmb_sy();
            int cap_ok = s5_key_learn_try_capture(pkt);
            s5_dmb_sy();
            s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
            if (cap_ok) {
                s_last_consumed_seq = s_poll_seq;
                s_hud_blocked_seq   = s_poll_seq;
            }
        }
        g_ui_state.blocked_phys_events++;
        return 1;
    }
    if (!g_ui_state.visible && !g_ui_state.dialog_open &&
        !s5_ui_has_active_huds() && !s5_key_has_active_hooks())
        return 0;

    uint32_t key = ui_decode_phys_pkt(pkt);
    if (g_ui_state.visible || g_ui_state.dialog_open) {
        if (s_open_guard_until_ms != 0u && (int32_t)(g_ui_state.now_ms - s_open_guard_until_ms) < 0) {
            if (key == S5_UI_KEY_CENTER || key == S5_UI_KEY_SET || key == S5_UI_KEY_RIGHT) {
                g_ui_state.blocked_phys_events++;
                return 1;
            }
        }
        if (ui_is_shutter_key(key)) {
            if (s_last_consumed_seq != s_poll_seq) {
                s_last_consumed_seq = s_poll_seq;
                s_key_dispatched_seq = s_poll_seq;
                (void)s5_ui_handle_key(key);
            }
            return 0; /* Pass shutter S1/S2 through so native menu exits back to Live View! */
        }
        g_ui_state.blocked_phys_events++;
        if (key != 0u && s_last_consumed_seq != s_poll_seq) {
            s_last_consumed_seq = s_poll_seq;
            (void)s5_ui_handle_key(key);
        }
        return 1; /* Strict anti-penetration while Control Panel or Modal Dialog is open */
    }

    /* Core Physical Key & HUD anti-leak: block ALL 4 dispatchers in the same tick if consumed! */
    if (s_hud_blocked_seq == s_poll_seq)
        return 1;
    if (s5_key_has_active_hooks() && pkt && s_key_dispatched_seq != s_poll_seq) {
        s_key_dispatched_seq = s_poll_seq;
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 1u);
        s5_dmb_sy();
        int key_consumed = s5_key_dispatch_pkt(pkt);
        s5_dmb_sy();
        s5_atomic_fetch_add_u32(&s_ui_cb_depth, 0xFFFFFFFFu);
        if (key_consumed) {
            s_last_consumed_seq = s_poll_seq;
            s_hud_blocked_seq = s_poll_seq;
            g_ui_state.blocked_phys_events++;
            return 1;
        }
    }
    if (key != 0u && s_last_consumed_seq != s_poll_seq) {
        s_last_consumed_seq = s_poll_seq;
        if (s5_ui_handle_key(key)) {
            s_hud_blocked_seq = s_poll_seq;
            g_ui_state.blocked_phys_events++;
            return 1;
        }
    }
    return 0;
}

static void ui_hook_phys_main(uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_main) s_next_phys_main(pkt);
}

static void ui_hook_phys_rep(uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_rep) s_next_phys_rep(pkt);
}

static void ui_hook_phys_alt(uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_alt) s_next_phys_alt(pkt);
}

static void ui_hook_phys_dial(uint32_t *pkt) {
    if (ui_intercept_phys_pkt(pkt)) return;
    if (s_next_phys_dial) s_next_phys_dial(pkt);
}

/* Entry #4A: eglDestroyContext (0x064C33EE) — invalidate cached VG handles if our owning context is destroyed!
 * Called during mode switches (0x0729311A/0x07299350) AND before sleep! */
static uint32_t ui_hook_egl_destroy_ctx(uint32_t dpy, uint32_t ctx) {
    s5_ui_on_egl_context_lost(dpy, ctx, 0);
    return s_next_egl_destroy_ctx ? s_next_egl_destroy_ctx(dpy, ctx) : 0u;
}

/* Entry #4B: eglTerminate (0x064C111C) — invalidate ALL GPU assets & cleanly dismiss open menu on sleep/GPU reset!
 * Called by 05_postboot1 @ 0x072ED5BA / 0x072ED5FE / 0x07396004 during Sleep and GPU memory switches. */
static uint32_t ui_hook_egl_terminate(uint32_t dpy) {
    s5_ui_on_egl_context_lost(dpy, 0u, 1);
    if (s5_key_learn_is_active())
        s5_key_learn_cancel();
    if (g_ui_state.visible || g_ui_state.dialog_open) {
        (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
        s5_dmb_sy();
        g_ui_state.visible     = 0u;
        g_ui_state.dialog_open = 0u;
        s_dialog.active        = 0u;
        s_dialog_ctx           = 0;
        s_dialog_cb            = 0;
        s5_dmb_sy();
        (void)s5_atomic_fetch_add_u32(&s_dialog_seq, 1u);
    }
    s_plg_mgr_entered = 0u;
    if (s_plg_list_dirty || s_plg_list_retry)
        s_plg_list_due_now = 1u;
    return s_next_egl_terminate ? s_next_egl_terminate(dpy) : 0u;
}

/* Entry #4C: eglSwapBuffers (0x064C3CDA) — OpenVG overlay before native presentation */
static uint32_t ui_hook_egl_swap(uint32_t dpy, uint32_t surf) {
    if (g_ui_state.visible || g_ui_state.dialog_open || s5_ui_has_active_huds() || s5_ui_get_active_toast() != 0)
        s5_ui_render_overlay(dpy, surf);
    return s_next_egl_swap ? s_next_egl_swap(dpy, surf) : 0u;
}

/* Entry #5: Dynamic Menu String Lookup Hooks in 05_postboot1.bin (0x073636F2 & 0x073636AC)
 * Intercepts str_id == 0x084A ("在线使用手册" / "線上手冊" / "Online Manual") at runtime and returns
 * S5_DK.BIN .rodata UTF-16LE "Luminol" — ZERO 20_osdover.bin / 05_postboot1.bin NAND patch! */
static const uint16_t *ui_select_menu_title(void) {
    return k_menu_title_luminol;
}

static const uint16_t *ui_hook_osd_get_str(uint32_t str_id) {
    if (str_id == S5_OSD_STR_ID_ONLINE_MANUAL)
        return ui_select_menu_title();
    return s_next_osd_get_str ? s_next_osd_get_str(str_id) : 0;
}

static uint16_t ui_hook_osd_get_char(uint32_t str_id, uint32_t char_idx) {
    if (str_id == S5_OSD_STR_ID_ONLINE_MANUAL) {
        const uint16_t *s = ui_select_menu_title();
        uint32_t i = 0u;
        while (s[i] != 0u && i < char_idx) i++;
        return s[i];
    }
    return s_next_osd_get_char ? s_next_osd_get_char(str_id, char_idx) : 0u;
}
#endif

/* ========================= LIFECYCLE & ACCESSORS ========================= */

void s5_ui_init(void) {
    ui_release_heap_tables();
    s5_log_register_ui_cb(ui_format_diag_section);

    uint8_t *p;
    p = (uint8_t *)&g_ui_state;      for (uint32_t i = 0u; i < sizeof(g_ui_state); ++i)      p[i] = 0u;
    p = (uint8_t *)&g_ui_diag;       for (uint32_t i = 0u; i < sizeof(g_ui_diag); ++i)       p[i] = 0u;
    p = (uint8_t *)s_pages_inline;   for (uint32_t i = 0u; i < sizeof(s_pages_inline); ++i)  p[i] = 0u;
    p = (uint8_t *)s_items_inline;   for (uint32_t i = 0u; i < sizeof(s_items_inline); ++i)  p[i] = 0u;
    p = (uint8_t *)s_huds;           for (uint32_t i = 0u; i < sizeof(s_huds); ++i)          p[i] = 0u;
    p = (uint8_t *)s_nav;            for (uint32_t i = 0u; i < sizeof(s_nav); ++i)           p[i] = 0u;
    p = (uint8_t *)&s_dialog;        for (uint32_t i = 0u; i < sizeof(s_dialog); ++i)        p[i] = 0u;

    s_loading_owner = -1;
    s_last_commit_ms = 0u;
    s_ui_cb_depth = 0u;
#ifndef S5_HOST_TEST
    s_poll_seq = 1u;
    s_last_consumed_seq = 0u;
    s_key_dispatched_seq = 0u;
    s_hud_blocked_seq = 0u;
    s_open_guard_until_ms = 0u;
    s_last_diag_flush_ms = 0u;
    s_last_hw_ms = 0u;
    s_last_hb_ms = 0u;
    s_hw_ms_init = 0u;
    s_hb_div     = 0u;
    s_boot_hb_logged = 0u;
#endif
    s_toast_msg[0] = '\0';
    s_toast_expire_ms = 0u;
    s_toast_commit_req = 0u;
    s_toast_seq = 0u;
    s_dialog_seq = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    s_sys_l2_plgs = S5_UI_INVALID_HANDLE;
    s_sys_l2_keymap = S5_UI_INVALID_HANDLE;
    s_plg_label_bank = 0u;
    s5_mutex_init(&s_ui_sys_lock);
    s5_mutex_init(&s_ui_tbl_lock);
    s5_mutex_init(&s_list_flush_lock);
    s_ui_item_seq = 0u;
    s_ui_sys_mutating = 0u;
    s5_trylock_init(&s_plg_op_busy);
    s_sys_refresh_pending = 0u;
    s_plg_scan_pending = 0u;
    s_ui_poff_flushed = 0u;
    s_plg_list_dirty = 0u;
    s_plg_list_retry = 0u;
    s_plg_list_due_now = 0u;
    s_plg_list_ms = 0u;
    s_plg_mgr_entered = 0u;
    s_inj_head = 0u;
    s_inj_tail = 0u;
    s_focus_zone = S5_UI_FOCUS_LIST;
    s_l1_sel = 0u;
    s_l1_scroll = 0u;
    s_l2_sel = 0u;
    s_l2_scroll = 0u;

    /* Slot 0: default legacy L1 tab (auto-hidden on L1 rail if unused!) */
    s_pages[0].used = 1u;
    s_pages[0].owner_slot = -1;
    s_pages[0].parent_page = -1;
    s_pages[0].level = S5_UI_PAGE_LEVEL_L1;
    s_pages[0].plugin_fourcc = S5_UI_FOURCC_SYS;
    s_pages[0].title = "插件功能";

    g_ui_state.magic = S5_UI_STATE_MAGIC;
    g_ui_state.page_count = 1u;
    g_ui_state.nav_depth = 1u;
    s_nav[0].page = S5_UI_PAGE_ROOT;
#ifndef S5_HOST_TEST
    s5_ui_render_reset();
#endif
}

void s5_ui_install_phys_gate_hook(void) {
#ifndef S5_HOST_TEST
    /* Must install BEFORE s5_plugin_mgr_load_list() so ui_hook_phys_poll_gate's
     * naked `add r0, sp, #0x48` is ALWAYS HEAD of the 0x06642F5C hook chain! */
    if (s_hk_phys_gate == S5_HOOK_INVALID_ID) {
        (void)s5_hook_bl(VA_PHYS_KEY_GATE_CALL, (void *)ui_hook_phys_poll_gate,
                         &s_hk_phys_gate, (void **)&s_next_phys_gate);
    }
#endif
}

void s5_ui_install_hooks(void) {
#ifndef S5_HOST_TEST
    s5_ui_install_phys_gate_hook();
    (void)s5_hook_bl(VA_ONLINE_MANUAL_CALL, (void *)ui_hook_online_manual, &s_hk_online_manual, (void **)&s_next_online_manual);
    (void)s5_hook_bl(VA_SOFT_KEY_CALL,      (void *)ui_hook_soft_key,      &s_hk_soft_key,      (void **)&s_next_soft_key);
    (void)s5_hook_bl(VA_UI_HEARTBEAT_CALL,  (void *)ui_hook_heartbeat,     &s_hk_ui_heartbeat,  (void **)&s_next_ui_heartbeat);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_MAIN, (void *)ui_hook_phys_main, &s_hk_phys_main,     (void **)&s_next_phys_main);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_REP,  (void *)ui_hook_phys_rep,  &s_hk_phys_rep,      (void **)&s_next_phys_rep);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_ALT,  (void *)ui_hook_phys_alt,  &s_hk_phys_alt,      (void **)&s_next_phys_alt);
    (void)s5_hook_inline(VA_PHYS_DISPATCH_DIAL, (void *)ui_hook_phys_dial, &s_hk_phys_dial,     (void **)&s_next_phys_dial);
    (void)s5_hook_inline(VA_EGL_TERMINATE,      (void *)ui_hook_egl_terminate,   &s_hk_egl_terminate,   (void **)&s_next_egl_terminate);
    (void)s5_hook_inline(VA_EGL_DESTROY_CONTEXT,(void *)ui_hook_egl_destroy_ctx, &s_hk_egl_destroy_ctx, (void **)&s_next_egl_destroy_ctx);
    (void)s5_hook_inline(VA_EGL_SWAP_BUFFERS,   (void *)ui_hook_egl_swap,  &s_hk_egl_swap,      (void **)&s_next_egl_swap);
    (void)ui_try_install_postboot1_hooks();
#endif
}

void s5_ui_flush_pre_poweroff(void) {
    s_ui_poff_flushed = 1u;
    s5_dmb_sy();
    (void)ui_flush_list_locked(0);
}

void s5_ui_shutdown(void) {
    s5_log_register_ui_cb(0);
    s5_log_drain_flushes();
#ifndef S5_HOST_TEST
    s5_ui_render_shutdown();
#endif
    s_sys_refresh_pending = 0u;
    s_plg_scan_pending    = 0u;
    s_plg_list_dirty      = 0u;
    s_plg_list_retry      = 0u;
    s_plg_list_due_now    = 0u;
    s_plg_mgr_entered     = 0u;
    s_ui_sys_mutating     = 0u;
    g_ui_state.visible = 0u;
    g_ui_state.dialog_open = 0u;
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) s_huds[h].visible = 0u;
    ui_release_heap_tables();
}

void s5_ui_shutdown_poweroff(void) {
    s5_log_register_ui_cb(0);
    /* dram_sleep fast RAM-only path: skip yield_ms(2) & s5_heap_free() (Core frees the
     * entire heap slab in s5_heap_shutdown_poweroff() immediately afterwards). */
    s_sys_refresh_pending = 0u;
    s_plg_scan_pending    = 0u;
    s_plg_list_dirty      = 0u;
    s_plg_list_retry      = 0u;
    s_plg_list_due_now    = 0u;
    s_plg_mgr_entered     = 0u;
    s_ui_sys_mutating     = 0u;
    g_ui_state.visible = 0u;
    g_ui_state.dialog_open = 0u;
    s_dialog.active = 0u;
    s_dialog_ctx = 0;
    s_dialog_cb = 0;
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) s_huds[h].visible = 0u;
    s_page_cap      = S5_UI_INLINE_PAGES;
    s_item_cap      = S5_UI_INLINE_ITEMS;
    s5_dmb_sy();
    s_pages         = s_pages_inline;
    s_items         = s_items_inline;
    s_pages_on_heap = 0u;
    s_items_on_heap = 0u;
    s5_dmb_sy();
}

const char *s5_ui_get_page_title(S5UiHandle page) {
    S5UiPageSlot *pages = 0;
    uint32_t pcap = ui_load_pages(&pages);
    if (page < 0 || (uint32_t)page >= pcap || !pages[page].used)
        return "";
    return pages[page].title ? pages[page].title : "";
}

S5UiHandle s5_ui_get_current_page(void) {
    ui_clamp_nav_top();
    return s_nav[g_ui_state.nav_depth - 1u].page;
}

/* Strictly read-only accessors for EGL render thread (NEVER mutate nav/rail globals!) */
void s5_ui_get_nav_view(uint32_t *out_cursor, uint32_t *out_scroll_top,
                        S5UiHandle *out_stack, uint32_t *out_depth) {
    uint32_t depth = g_ui_state.nav_depth;
    if (depth == 0u) depth = 1u;
    if (depth > S5_UI_NAV_DEPTH) depth = S5_UI_NAV_DEPTH;
    S5UiNavFrame top = s_nav[depth - 1u];
    uint32_t count = s5_ui_collect_visible_items(top.page, 0, S5_UI_MAX_ITEMS);
    if (count == 0u) {
        top.cursor = 0u;
        top.scroll_top = 0u;
    } else {
        if (top.cursor >= count) top.cursor = count - 1u;
        if (top.cursor < top.scroll_top) top.scroll_top = top.cursor;
        if (top.cursor >= top.scroll_top + S5_UI_ROWS_PER_PAGE)
            top.scroll_top = top.cursor - S5_UI_ROWS_PER_PAGE + 1u;
        if (count <= S5_UI_ROWS_PER_PAGE) top.scroll_top = 0u;
        else if (top.scroll_top + S5_UI_ROWS_PER_PAGE > count)
            top.scroll_top = count - S5_UI_ROWS_PER_PAGE;
    }
    if (out_cursor) *out_cursor = top.cursor;
    if (out_scroll_top) *out_scroll_top = top.scroll_top;
    if (out_depth) *out_depth = depth;
    if (out_stack) {
        for (uint32_t i = 0u; i < depth; ++i)
            out_stack[i] = s_nav[i].page;
    }
}

void s5_ui_get_rail_view(S5UiRailView *out_view) {
    if (!out_view) return;
    uint8_t *p = (uint8_t *)out_view;
    for (uint32_t i = 0u; i < sizeof(*out_view); ++i) p[i] = 0u;

    uint32_t l1_cnt = ui_collect_l1_tabs(out_view->l1_ids, S5_UI_MAX_PAGES);
    uint8_t l1_sel = s_l1_sel;
    uint8_t l1_scr = s_l1_scroll;
    if (l1_cnt > 0u) {
        if (l1_sel >= l1_cnt) l1_sel = (uint8_t)(l1_cnt - 1u);
        ui_clamp_rail_scroll(l1_sel, l1_cnt, &l1_scr);
    } else {
        l1_sel = 0u;
        l1_scr = 0u;
    }
    out_view->focus_zone = s_focus_zone;
    out_view->l1_count   = (uint8_t)l1_cnt;
    out_view->l1_sel     = l1_sel;
    out_view->l1_scroll  = l1_scr;
    out_view->active_l1  = (l1_cnt > 0u) ? out_view->l1_ids[l1_sel] : S5_UI_INVALID_HANDLE;
    out_view->active_l2  = S5_UI_INVALID_HANDLE;

    if (out_view->active_l1 >= 0) {
        uint32_t l2_cnt = ui_collect_l2_tabs(out_view->active_l1, out_view->l2_ids, S5_UI_MAX_PAGES);
        if (l2_cnt > 0u) {
            uint8_t l2_sel = s_l2_sel;
            uint8_t l2_scr = s_l2_scroll;
            if (l2_sel >= l2_cnt) l2_sel = (uint8_t)(l2_cnt - 1u);
            ui_clamp_rail_scroll(l2_sel, l2_cnt, &l2_scr);
            out_view->has_l2    = 1u;
            out_view->l2_count  = (uint8_t)l2_cnt;
            out_view->l2_sel    = l2_sel;
            out_view->l2_scroll = l2_scr;
            out_view->active_l2 = out_view->l2_ids[l2_sel];
        } else if (out_view->focus_zone == S5_UI_FOCUS_L2) {
            out_view->focus_zone = S5_UI_FOCUS_L1;
        }
    }
}

const S5UiItemSpec *s5_ui_get_item_spec(S5UiHandle item) {
    S5UiItemSlot *items = 0;
    uint32_t icap = ui_load_items(&items);
    if (item < 0 || (uint32_t)item >= icap || !items[item].used)
        return 0;
    return &items[item].spec;
}

int s5_ui_get_item_spec_copy(S5UiHandle item, S5UiItemSpec *out_spec) {
    if (!out_spec || item < 0) return 0;
    for (uint32_t tries = 0u; tries < 16u; ++tries) {
        uint32_t seq0 = s_ui_item_seq;
        s5_dmb_sy();
        if (seq0 & 1u) {
#ifndef S5_HOST_TEST
            __asm__ volatile("yield" ::: "memory");
#endif
            continue;
        }
        S5UiItemSlot *items = 0;
        uint32_t icap = ui_load_items(&items);
        if ((uint32_t)item >= icap || !items[item].used) {
            s5_dmb_sy();
            if (s_ui_item_seq == seq0)
                return 0;
            continue;
        }
        S5UiItemSpec snap = items[item].spec;
        s5_dmb_sy();
        if (s_ui_item_seq == seq0) {
            *out_spec = snap;
            return 1;
        }
    }
    return 0;
}

const char *s5_ui_get_active_toast(void) {
    if (!s_toast_msg[0]) return 0;
    ui_sync_clock_ms(0u);
    if (s_toast_expire_ms != 0u && (int32_t)(g_ui_state.now_ms - s_toast_expire_ms) >= 0) {
        s_toast_msg[0] = '\0';
        s_toast_expire_ms = 0u;
        return 0;
    }
    return s_toast_msg;
}

int s5_ui_snapshot_toast(char *out_buf, uint32_t max_len) {
    if (!out_buf || max_len == 0u) return 0;
    out_buf[0] = '\0';
    for (uint32_t tries = 0u; tries < 4u; ++tries) {
        uint32_t seq1 = s_toast_seq;
        if (seq1 & 1u) continue;
        s5_dmb_sy();
        if (!s_toast_msg[0]) return 0;
        ui_sync_clock_ms(0u);
        uint32_t exp = s_toast_expire_ms;
        if (exp != 0u && (int32_t)(g_ui_state.now_ms - exp) >= 0) {
            s_toast_msg[0] = '\0';
            s_toast_expire_ms = 0u;
            return 0;
        }
        ui_strcpy_lim(out_buf, s_toast_msg, max_len);
        s5_dmb_sy();
        if (s_toast_seq == seq1)
            return out_buf[0] ? 1 : 0;
    }
    return 0;
}

const S5UiDialogView *s5_ui_get_active_dialog(void) {
    return s_dialog.active ? &s_dialog : 0;
}

int s5_ui_snapshot_dialog(S5UiDialogView *out_dlg) {
    if (!out_dlg) return 0;
    for (uint32_t tries = 0u; tries < 4u; ++tries) {
        uint32_t seq1 = s_dialog_seq;
        if (seq1 & 1u) continue;
        s5_dmb_sy();
        if (!s_dialog.active) return 0;
        *out_dlg = s_dialog;
        s5_dmb_sy();
        if (s_dialog_seq == seq1)
            return out_dlg->active ? 1 : 0;
    }
    return 0;
}

int s5_ui_has_active_huds(void) {
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (s_huds[h].used && s_huds[h].visible) return 1;
    }
    return 0;
}

void s5_ui_render_active_huds(int32_t surf_w, int32_t surf_h) {
    for (uint32_t h = 0u; h < S5_UI_MAX_HUDS; ++h) {
        if (s_huds[h].used && s_huds[h].visible && s_huds[h].spec.on_render)
            s_huds[h].spec.on_render(s_huds[h].spec.ctx, surf_w, surf_h);
    }
}
