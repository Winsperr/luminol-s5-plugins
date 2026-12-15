#ifndef S5_PLUGIN_ABI_H
#define S5_PLUGIN_ABI_H

#include <stddef.h>
#include <stdint.h>
#include "s5_memmap.h"
#include "s5_service_abi.h"

/* ============================================================================
 * Lumix DC-S5 Relocatable Plugin ABI v3 ("S5P3") — Service Registry + Staged Lifecycle
 *
 * Deployment on SD card (strict FAT32 8.3):
 *   A:\S5_DK.BIN             (Stage-2 Core Runtime: Service Registry + Scheduler + UI + Loader)
 *   A:\MODS\LIST.TXT         (Explicit startup, hook, & UI order, 1 filename per line!)
 *   A:\MODS\*.s5p            (Relocatable "S5P3" plugins exporting s5_plugin_entry())
 *
 * Lifecycle (strictly staged to keep cold/warm boot < 150 ms):
 *   1. on_register(ctx)       : Pure-RAM registration (UI/KV/Hooks/Services). 0 heavy I/O!
 *   2. on_config_ready(ctx)   : Called ONCE after batch KV restore completes; post DeferredJobs.
 *   3. on_deinit(ctx, reason) : Explicit S5_DEINIT_UNLOAD vs fast S5_DEINIT_POWER_OFF.
 * ============================================================================ */

#define S5_PLUGIN_HDR_MAGIC        0x33503553u  /* "S5P3" */
#define S5_PLUGIN_DESC_MAGIC       0x33443553u  /* "S5D3" */
#define S5_PLUGIN_ABI_MAJOR        3u
#define S5_PLUGIN_ABI_MINOR        0u

#define S5_PLUGIN_ARENA_ADDR       S5_MM_PLG_ARENA0_BASE    /* Arena 0 primary: 392 KB RWX (0x07205000..0x07266FFF) */
#define S5_PLUGIN_ARENA_SIZE       S5_MM_PLG_ARENA0_SIZE
#define S5_PLUGIN_ARENA1_ADDR      S5_MM_PLG_ARENA1_BASE    /* Arena 1 core-tail: 512 KB contiguous RWX (0x07140000..0x071BFFFF) */
#define S5_PLUGIN_ARENA1_SIZE      S5_MM_PLG_ARENA1_SIZE
#define S5_DEVLINK_STAGE_ADDR      S5_MM_DEVLINK_STAGE_BASE /* DevLink USB RX staging buffer: 256 KB (0x071C0000..0x071FFFFF) */
#define S5_DEVLINK_STAGE_SIZE      S5_MM_DEVLINK_STAGE_SIZE
#define S5_PLUGIN_ARENA2_ADDR      S5_MM_PLG_ARENA2_BASE    /* Arena 2 pre-gate cave: 108 KB RWX (0x070DD000..0x070F7FFF) */
#define S5_PLUGIN_ARENA2_SIZE      S5_MM_PLG_ARENA2_SIZE
#define S5_PB3_BASE_ADDR           0x07707000u  /* 07_postboot3.bin cached Low-VA load base */
#define S5_PB3_LOAD_MAGIC          0x44414F4Cu  /* "LOAD" header magic once TID 254 loads postboot3 */
#define S5_PLUGIN_ARENA_SEG_COUNT  3u
#define S5_PLUGIN_ARENA_TOTAL_SIZE (S5_PLUGIN_ARENA_SIZE + S5_PLUGIN_ARENA1_SIZE + S5_PLUGIN_ARENA2_SIZE) /* 1,012 KB */
#define S5_PLUGIN_MAX_COUNT        24u
#define S5_PLUGIN_NAME_MAX         32u
#define S5_PLUGIN_TRACE_MAX        64u

#define S5_PLG_OK                 0u
#define S5_PLG_ERR_OPEN           1u
#define S5_PLG_ERR_HDR            2u
#define S5_PLG_ERR_CRC            3u
#define S5_PLG_ERR_OOM            4u
#define S5_PLG_ERR_RELOC          5u
#define S5_PLG_ERR_INIT           6u
#define S5_PLG_UNLOADED           7u
#define S5_PLG_QUIESCING          8u

#define S5_PLUGIN_CATALOG_MAX     32u

/* Streaming File I/O flags & seek origins (compatible with Panasonic FS whence 1/2/4) */
#ifndef S5_FOPEN_READ
#define S5_FOPEN_READ    0u
#define S5_FOPEN_WRITE   1u
#define S5_FOPEN_MKDIR   2u
#define S5_SEEK_SET      0u
#define S5_SEEK_CUR      1u
#define S5_SEEK_END      2u
#endif

/* 32-byte header at offset 0 of every *.s5p file:
 *   [S5PluginHeader (32 B)] [payload (payload_size B, 4B-aligned)] [relocs (reloc_count * 4 B)]
 *   CRC32 is computed over payload[0..payload_size) || relocs[0..reloc_count*4).
 */
typedef struct {
    uint32_t magic;        /* S5_PLUGIN_HDR_MAGIC ("S5P3") */
    uint32_t abi_major;    /* S5_PLUGIN_ABI_MAJOR (3) */
    uint32_t entry_off;    /* Thumb offset from load_base (|1) of s5_plugin_entry() */
    uint32_t payload_size; /* 4-byte padded progbits length (exact start of .bss) */
    uint32_t bss_size;     /* bytes to zero at load_base + payload_size */
    uint32_t reloc_count;  /* number of uint32_t R_ARM_ABS32 byte offsets following payload */
    uint32_t crc32;        /* IEEE 802.3 CRC32 over payload + reloc table */
    uint32_t flags;        /* reserved, 0 */
} S5PluginHeader;

typedef enum {
    S5_DEINIT_UNLOAD    = 0u, /* Hot-unload via DevLink: full quiescence & cleanup */
    S5_DEINIT_POWER_OFF = 1u, /* dram_sleep / cold_reboot: fast RAM teardown, avoid slow sleeps/SD I/O */
} s5_deinit_reason_t;

typedef struct S5PluginCtx {
    uint32_t    abi_major;      /* S5_PLUGIN_ABI_MAJOR (3) */
    uint32_t    abi_minor;      /* S5_PLUGIN_ABI_MINOR (0) */
    int32_t     plugin_slot;    /* 0..S5_PLUGIN_MAX_COUNT-1 */
    const char *plugin_name;    /* LIST.TXT filename */
    const void *(*query_service)(uint32_t fourcc, uint32_t min_ver);
    int         (*register_service)(uint32_t fourcc, uint32_t ver, const void *vtable);
    int         (*unregister_service)(uint32_t fourcc);
} S5PluginCtx;

#define S5_PLG_FLAG_NONE          0u
#define S5_PLG_FLAG_ALLOW_NEON    (1u << 0) /* Legacy/informational: VFPv4-D32 + NEONv2 (softfp) is enabled by default for all plugins */

typedef struct S5PluginDesc {
    uint32_t    magic;          /* S5_PLUGIN_DESC_MAGIC ("S5D3") */
    uint32_t    abi_major;      /* S5_PLUGIN_ABI_MAJOR (3) */
    const char *name;           /* Short human/canonical name */
    uint32_t    flags;          /* S5_PLG_FLAG_* */
    int  (*on_register)(const S5PluginCtx *ctx);
    void (*on_config_ready)(const S5PluginCtx *ctx);
    void (*on_deinit)(const S5PluginCtx *ctx, s5_deinit_reason_t reason);
} S5PluginDesc;

typedef const S5PluginDesc *(*s5_plugin_entry_fn)(void);

/* ============================================================================
 * Optional Plugin-Side Convenience Aggregate (populated purely on the plugin
 * side via ctx->query_service(); NEVER allocated or exported by Core!).
 * Allows multi-header plugins (lut17/spktr/lumixlab/netssh) to keep internal
 * helpers clean while speaking 100% pure ABI v3 Service Registry with Core.
 * ============================================================================ */
typedef struct {
    uint32_t abi_major;
    uint32_t struct_size;
    /* Hook */
    int      (*hook_bl)(uint32_t callsite, void *replacement, S5HookId *out_id, void **next_fn_slot);
    int      (*hook_inline)(uint32_t func_addr, void *replacement, S5HookId *out_id, void **next_fn_slot);
    int      (*hook_remove)(S5HookId id);
    uint32_t (*hook_active_count)(void);
    /* Sys */
    void     (*dcache_clean)(uint32_t addr, uint32_t bytes);
    void     (*dcache_clean_inv)(uint32_t addr, uint32_t bytes);
    void     (*icache_sync_smp)(uint32_t addr, uint32_t bytes);
    void     (*yield_ms)(uint32_t ms);
    uint32_t (*tick_ms)(void);
    /* FS */
    int      (*file_read_all)(const char *path, void *dst, uint32_t max_len, uint32_t *out_read);
    int      (*file_write_all)(const char *path, const void *data, uint32_t len);
    /* UI */
    void       (*gfx_rect_rgba8)(int32_t x, int32_t y, int32_t w, int32_t h,
                                 uint8_t r, uint8_t g, uint8_t b, uint8_t a);
    void       (*gfx_fill_rrect)(int32_t x, int32_t y, int32_t w, int32_t h, int32_t r, uint32_t rgba8);
    void       (*gfx_draw_text)(int32_t x, int32_t y, uint8_t style, uint8_t color_id, const char *utf8);
    int32_t    (*gfx_measure_text)(uint8_t style, const char *utf8);
    uint32_t   (*fw_egl_query_surface)(uint32_t dpy, uint32_t surf, uint32_t attr, int32_t *val);
    void       (*fw_commit_ui)(void);
    S5UiHandle (*ui_add_l1_tab)(const char *title, uint32_t plugin_fourcc);
    S5UiHandle (*ui_add_l2_tab)(S5UiHandle l1_tab, const char *title);
    S5UiHandle (*ui_create_page)(const char *title, uint32_t plugin_fourcc);
    S5UiHandle (*ui_register_item)(S5UiHandle page, const S5UiItemSpec *spec);
    int        (*ui_unregister_item)(S5UiHandle item);
    S5UiHandle (*ui_register_hud)(const S5UiHudSpec *spec);
    int        (*ui_set_hud_visible)(S5UiHandle hud, int visible);
    void       (*ui_invalidate)(void);
    void       (*ui_mark_cfg_dirty)(void);
    void       (*ui_toast)(const char *utf8_msg, uint16_t duration_ms);
    int        (*ui_show_dialog)(const S5UiDialogSpec *spec);
    void       (*ui_close_dialog)(void);
    int        (*ui_is_open)(void);
    void       (*ui_open)(S5UiHandle page);
    void       (*ui_close)(int save_cfg);
    /* Sys log/trace */
    void       (*log_str)(const char *msg);
    void       (*trace_push)(char tag);
    /* KV */
    S5KvHandle  (*kv_open_self)(void);
    const char *(*kv_mod_name)(S5KvHandle h);
    int         (*kv_get_i32)(S5KvHandle h, const char *key, int32_t *out_val);
    int         (*kv_set_i32)(S5KvHandle h, const char *key, int32_t val);
    int         (*kv_get_u32)(S5KvHandle h, const char *key, uint32_t *out_val);
    int         (*kv_set_u32)(S5KvHandle h, const char *key, uint32_t val);
    int         (*kv_get_i64)(S5KvHandle h, const char *key, int64_t *out_val);
    int         (*kv_set_i64)(S5KvHandle h, const char *key, int64_t val);
    int         (*kv_get_str)(S5KvHandle h, const char *key, char *dst, uint32_t cap, uint32_t *out_len);
    int         (*kv_set_str)(S5KvHandle h, const char *key, const char *str);
    int         (*kv_get_blob)(S5KvHandle h, const char *key, void *dst, uint32_t cap, uint32_t *out_len);
    int         (*kv_set_blob)(S5KvHandle h, const char *key, const void *src, uint32_t len);
    int         (*kv_exists)(S5KvHandle h, const char *key, uint8_t *out_type, uint32_t *out_len);
    int         (*kv_del)(S5KvHandle h, const char *key);
    int         (*kv_clear_self)(S5KvHandle h);
    int         (*kv_flush)(void);
    /* Heap */
    void       *(*heap_alloc)(uint32_t size, uint32_t align);
    void        (*heap_free)(void *ptr);
    void        (*heap_get_stats)(S5HeapStats *out_stats);
    /* Photo */
    S5PhotoHandle (*photo_register)(const S5PhotoEffectSpec *spec);
    int           (*photo_unregister)(S5PhotoHandle h);
    int           (*photo_set_active)(S5PhotoHandle h, int active);
    void          (*photo_notify_cfg_changed)(S5PhotoHandle h);
    uint32_t      (*photo_get_dag_stats)(uint32_t *out_refcount);
    int           (*photo_set_exif)(S5PhotoHandle h, const char *note);
    /* Streaming FS */
    int           (*file_open)(const char *path, uint32_t flags, uint32_t *out_fd);
    uint32_t      (*file_read)(uint32_t fd, void *dst, uint32_t len);
    int           (*file_write)(uint32_t fd, const void *data, uint32_t len);
    int           (*file_seek)(uint32_t fd, int32_t offset, uint32_t whence);
    void          (*file_close)(uint32_t fd);
    int           (*dir_list)(const char *dir_path, s5_dir_cb cb, void *ctx);
    /* Key */
    S5KeyHandle      (*key_register)(const S5KeyHookSpec *spec);
    int              (*key_unregister)(S5KeyHandle h);
    int              (*key_set_active)(S5KeyHandle h, int active);
    uint32_t         (*key_get_screen_state)(S5ScreenState *out_state);
    const S5KeyDesc *(*key_get_desc)(uint32_t key_id);
    uint32_t         (*key_desc_count)(void);
    int              (*is_live_shooting_view)(void);
    S5KeyHandle      (*key_register_action)(const S5KeyActionSpec *spec);
    int              (*key_unregister_action)(S5KeyHandle action_h);
    int              (*key_action_set_binding)(S5KeyHandle action_h, uint32_t key_id, uint32_t hold_key_id);
    int              (*key_action_get_binding)(S5KeyHandle action_h, S5KeyBindingInfo *out_info);
    int              (*key_learn_start)(s5_key_learn_cb_fn cb, void *ctx);
    void             (*key_learn_cancel)(void);
    int              (*key_get_last_capture)(S5KeyCaptureInfo *out_cap);
    /* FS 8.3 + Crypto + Reboot */
    int           (*file_validate_83)(const char *path);
    void          (*fw_sha256)(const void *data, uint32_t len, uint8_t *out32);
    void          (*hw_cold_reboot)(void);
    /* Net */
    int           (*net_set_enabled)(int enable);
    int           (*net_is_enabled)(void);
    int           (*net_get_status)(S5NetStatus *out);
    int           (*net_tcp_listen)(uint16_t port, s5_net_accept_cb on_accept, s5_net_event_cb on_event, void *ctx);
    int           (*net_tcp_unlisten)(int32_t listener_id);
    int           (*net_tcp_connect)(uint32_t ipv4_be, uint16_t port, s5_net_event_cb on_event, void *ctx);
    int           (*net_tcp_send)(int32_t conn_id, const void *data, uint32_t len);
    int           (*net_tcp_close)(int32_t conn_id);
    int           (*net_poll)(void);
    int           (*net_udp_open)(uint16_t local_port, uint32_t flags, s5_net_udp_cb on_event, void *ctx);
    int           (*net_udp_sendto)(int32_t udp_id, uint32_t peer_ipv4_be, uint16_t peer_port,
                                    const void *data, uint32_t len);
    int           (*net_udp_close)(int32_t udp_id);
    /* BT */
    int           (*bt_set_enabled)(int enable, uint32_t flags);
    int           (*bt_get_status)(S5BtStatus *out);
    int           (*bt_register_cb)(s5_bt_event_cb on_event, void *ctx);
    int           (*bt_unregister_cb)(int32_t handle);
    int           (*bt_hci_send)(const uint8_t *h4_pkt, uint32_t len);
    int           (*bt_scan_start)(uint8_t active, uint16_t interval_ms, uint16_t window_ms, uint8_t mode);
    int           (*bt_scan_stop)(void);
    int           (*bt_adv_start)(const char *name, const uint8_t *mfg_data, uint8_t mfg_len, uint16_t interval_ms);
    int           (*bt_adv_stop)(void);
    /* Net ZC & v2 */
    void         *(*net_zc_tx_alloc)(int32_t *out_slot);
    void          (*net_zc_tx_free)(int32_t slot_id);
    int           (*net_zc_tx_send_tcp)(int32_t slot_id, int32_t conn_id, uint32_t len);
    int           (*net_zc_tx_send_udp)(int32_t slot_id, int32_t udp_id, uint32_t peer_ipv4_be,
                                        uint16_t peer_port, uint32_t len);
    int           (*net_zc_rx_retain)(const void *buf);
    void          (*net_zc_rx_release)(int32_t slot_id);
    uint16_t      (*net_udp_get_port)(int32_t udp_id);
    int           (*net_wifi_ctrl)(const S5NetWifiCtrlReq *req);
    int           (*net_send_phys)(int32_t handle, const S5NetSendPhysDesc *desc);
    int           (*bt_adv_raw)(uint8_t connectable, uint16_t interval_ms,
                                const uint8_t *adv_data, uint8_t adv_len,
                                const uint8_t *scan_rsp, uint8_t scan_rsp_len);
    /* Scheduler (ABI v3) */
    S5SchedHandle (*sched_add_timer)(uint32_t interval_ms, s5_sched_timer_cb cb, void *ctx);
    int           (*sched_del_timer)(S5SchedHandle h);
    int           (*sched_set_timer_enabled)(S5SchedHandle h, int enabled);
    int           (*sched_post_deferred)(uint32_t delay_ms, uint8_t prio, s5_sched_job_cb cb, void *ctx);
    void          (*sched_get_stats)(S5SchedStats *out_stats);
    /* FS v2 (ABI v3.1) */
    int           (*file_unlink)(const char *path);
    int           (*file_exists)(const char *path);
    int           (*dir_exists)(const char *dir_path);
    int           (*file_size64)(uint32_t fd, uint64_t *out_size);
    /* Sys v2 unified debug-log control (ABI v3.2) */
    int           (*log_is_enabled)(void);
    int           (*log_flush)(void);
    /* 批量矩形（ABI v3.3）。追加在结构末尾：卡上旧插件按旧偏移读前面的字段，
     * 中间插字段会让它们全部错位。 */
    void          (*gfx_fill_rects)(const int16_t *xywh, uint32_t n, uint32_t rgba8);
} S5CoreApi;

/* ============================================================================
 * Unified Plugin Debug Log Helpers & Macros (Global Settings -> Debug Log)
 *
 * All plugin logs MUST use these macros and NEVER write per-plugin *.LOG files
 * on the SD card. All logs consolidate into the persistent RAM ring buffer and
 * the single unified A:\S5_DK.LOG (fallback B:\S5_DK.LOG).
 * Note: *_LOG_FLUSH is task-context ONLY (never call from ISR or POWER_OFF).
 * ============================================================================ */
static inline int s5_sys_log_enabled(const S5SysSvc *sys) {
    return (sys &&
            sys->struct_size >= (uint32_t)(offsetof(S5SysSvc, log_is_enabled) + sizeof(sys->log_is_enabled)) &&
            sys->log_is_enabled && sys->log_is_enabled() != 0) ? 1 : 0;
}

static inline int s5_sys_log_flush(const S5SysSvc *sys) {
    if (!s5_sys_log_enabled(sys))
        return 0;
    if (sys->struct_size < (uint32_t)(offsetof(S5SysSvc, log_flush) + sizeof(sys->log_flush)) || !sys->log_flush)
        return -1;
    return sys->log_flush();
}

static inline int s5_api_log_enabled(const S5CoreApi *api) {
    return (api &&
            api->struct_size >= (uint32_t)(offsetof(S5CoreApi, log_is_enabled) + sizeof(api->log_is_enabled)) &&
            api->log_is_enabled && api->log_is_enabled() != 0) ? 1 : 0;
}

static inline int s5_api_log_flush(const S5CoreApi *api) {
    if (!s5_api_log_enabled(api))
        return 0;
    if (api->struct_size < (uint32_t)(offsetof(S5CoreApi, log_flush) + sizeof(api->log_flush)) || !api->log_flush)
        return -1;
    return api->log_flush();
}

#define S5_SYS_LOG_ENABLED(sys)  s5_sys_log_enabled((sys))
#define S5_SYS_LOG(sys, msg) \
    do { \
        const S5SysSvc *_s5_sys_ = (sys); \
        if (s5_sys_log_enabled(_s5_sys_) && _s5_sys_->log_str) \
            _s5_sys_->log_str((msg)); \
    } while (0)
#define S5_SYS_LOG_BLOCK(sys, ...) \
    do { \
        const S5SysSvc *_s5_sys_ = (sys); \
        if (s5_sys_log_enabled(_s5_sys_) && _s5_sys_->log_str) { __VA_ARGS__ } \
    } while (0)
#define S5_SYS_LOG_FLUSH(sys)    ((void)s5_sys_log_flush((sys)))

#define S5_API_LOG_ENABLED(api)  s5_api_log_enabled((api))
#define S5_API_LOG(api, msg) \
    do { \
        const S5CoreApi *_s5_api_ = (api); \
        if (s5_api_log_enabled(_s5_api_) && _s5_api_->log_str) \
            _s5_api_->log_str((msg)); \
    } while (0)
#define S5_API_LOG_BLOCK(api, ...) \
    do { \
        const S5CoreApi *_s5_api_ = (api); \
        if (s5_api_log_enabled(_s5_api_) && _s5_api_->log_str) { __VA_ARGS__ } \
    } while (0)
#define S5_API_LOG_FLUSH(api)    ((void)s5_api_log_flush((api)))

static inline int s5_plugin_bind_api(const S5PluginCtx *ctx, S5CoreApi *out) {
    if (!ctx || !out || ctx->abi_major != S5_PLUGIN_ABI_MAJOR || !ctx->query_service)
        return -1;
    uint8_t *p = (uint8_t *)out;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*out); ++i) p[i] = 0u;
    out->abi_major   = ctx->abi_major;
    out->struct_size = (uint32_t)sizeof(*out);

    const S5SysSvc   *sys   = (const S5SysSvc *)ctx->query_service(S5_SVC_SYS, 1u);
    const S5SchedSvc *sched = (const S5SchedSvc *)ctx->query_service(S5_SVC_SCHED, 1u);
    const S5HookSvc  *hk    = (const S5HookSvc *)ctx->query_service(S5_SVC_HOOK, 1u);
    const S5HeapSvc  *hp    = (const S5HeapSvc *)ctx->query_service(S5_SVC_HEAP, 1u);
    const S5FsSvc    *fs    = (const S5FsSvc *)ctx->query_service(S5_SVC_FS, 1u);
    const S5KvSvc    *kv    = (const S5KvSvc *)ctx->query_service(S5_SVC_KV, 1u);
    const S5UiSvc    *ui    = (const S5UiSvc *)ctx->query_service(S5_SVC_UI, 1u);
    const S5KeySvc   *key   = (const S5KeySvc *)ctx->query_service(S5_SVC_KEY, 1u);
    const S5PhotoSvc *ph    = (const S5PhotoSvc *)ctx->query_service(S5_SVC_PHOTO, 1u);
    const S5NetSvc   *net   = (const S5NetSvc *)ctx->query_service(S5_SVC_NET, 1u);
    const S5BtSvc    *bt    = (const S5BtSvc *)ctx->query_service(S5_SVC_BT, 1u);
    if (!sys || sys->struct_size < (uint32_t)(offsetof(S5SysSvc, hw_cold_reboot) + sizeof(sys->hw_cold_reboot)) ||
        !hk  || hk->struct_size  < (uint32_t)sizeof(S5HookSvc))
        return -2;

    out->dcache_clean = sys->dcache_clean; out->dcache_clean_inv = sys->dcache_clean_inv;
    out->icache_sync_smp = sys->icache_sync_smp; out->yield_ms = sys->yield_ms;
    out->tick_ms = sys->tick_ms; out->log_str = sys->log_str; out->trace_push = sys->trace_push;
    out->fw_sha256 = sys->fw_sha256; out->hw_cold_reboot = sys->hw_cold_reboot;
    if (sys->struct_size >= (uint32_t)(offsetof(S5SysSvc, log_flush) + sizeof(sys->log_flush))) {
        out->log_is_enabled = sys->log_is_enabled;
        out->log_flush      = sys->log_flush;
    }

    out->hook_bl = hk->hook_bl; out->hook_inline = hk->hook_inline;
    out->hook_remove = hk->hook_remove; out->hook_active_count = hk->hook_active_count;

    if (sched && sched->struct_size >= (uint32_t)sizeof(S5SchedSvc)) {
        out->sched_add_timer = sched->add_timer; out->sched_del_timer = sched->del_timer;
        out->sched_set_timer_enabled = sched->set_timer_enabled;
        out->sched_post_deferred = sched->post_deferred; out->sched_get_stats = sched->get_stats;
    }
    if (hp && hp->struct_size >= (uint32_t)sizeof(S5HeapSvc)) {
        out->heap_alloc = hp->alloc; out->heap_free = hp->free; out->heap_get_stats = hp->get_stats;
    }
    if (fs && fs->struct_size >= (uint32_t)(offsetof(S5FsSvc, validate_83) + sizeof(fs->validate_83))) {
        out->file_read_all = fs->read_all; out->file_write_all = fs->write_all;
        out->file_open = fs->open; out->file_read = fs->read; out->file_write = fs->write;
        out->file_seek = fs->seek; out->file_close = fs->close;
        out->dir_list = fs->dir_list; out->file_validate_83 = fs->validate_83;
        if (fs->struct_size >= (uint32_t)(offsetof(S5FsSvc, size64) + sizeof(fs->size64))) {
            out->file_unlink = fs->unlink; out->file_exists = fs->file_exists;
            out->dir_exists  = fs->dir_exists; out->file_size64 = fs->size64;
        }
    }
    if (kv && kv->struct_size >= (uint32_t)sizeof(S5KvSvc)) {
        out->kv_open_self = kv->open_self; out->kv_mod_name = kv->mod_name;
        out->kv_get_i32 = kv->get_i32; out->kv_set_i32 = kv->set_i32;
        out->kv_get_u32 = kv->get_u32; out->kv_set_u32 = kv->set_u32;
        out->kv_get_i64 = kv->get_i64; out->kv_set_i64 = kv->set_i64;
        out->kv_get_str = kv->get_str; out->kv_set_str = kv->set_str;
        out->kv_get_blob = kv->get_blob; out->kv_set_blob = kv->set_blob;
        out->kv_exists = kv->exists; out->kv_del = kv->del;
        out->kv_clear_self = kv->clear_self; out->kv_flush = kv->flush;
    }
    if (ui && ui->struct_size >= (uint32_t)sizeof(S5UiSvc)) {
        out->gfx_rect_rgba8 = ui->gfx_rect_rgba8; out->gfx_fill_rrect = ui->gfx_fill_rrect;
        out->gfx_draw_text = ui->gfx_draw_text; out->gfx_measure_text = ui->gfx_measure_text;
        out->fw_egl_query_surface = ui->fw_egl_query_surface; out->fw_commit_ui = ui->fw_commit_ui;
        out->ui_add_l1_tab = ui->add_l1_tab; out->ui_add_l2_tab = ui->add_l2_tab;
        out->ui_create_page = ui->create_page; out->ui_register_item = ui->register_item;
        out->ui_unregister_item = ui->unregister_item; out->ui_register_hud = ui->register_hud;
        out->ui_set_hud_visible = ui->set_hud_visible; out->ui_invalidate = ui->invalidate;
        out->ui_mark_cfg_dirty = ui->mark_cfg_dirty; out->ui_toast = ui->toast;
        out->ui_show_dialog = ui->show_dialog; out->ui_close_dialog = ui->close_dialog;
        out->ui_is_open = ui->is_open; out->ui_open = ui->open; out->ui_close = ui->close;
        /* ABI v3.3：老核心的 S5UiSvc 没有这个字段，struct_size 兜不到就留空 */
        if (ui->struct_size >= (uint32_t)(offsetof(S5UiSvc, gfx_fill_rects) +
                                          sizeof(ui->gfx_fill_rects)))
            out->gfx_fill_rects = ui->gfx_fill_rects;
    }
    if (key && key->struct_size >= (uint32_t)sizeof(S5KeySvc)) {
        out->key_register = key->register_hook; out->key_unregister = key->unregister_hook;
        out->key_set_active = key->set_active; out->key_get_screen_state = key->get_screen_state;
        out->key_get_desc = key->get_desc; out->key_desc_count = key->desc_count;
        out->is_live_shooting_view = key->is_live_shooting_view;
        out->key_register_action = key->register_action; out->key_unregister_action = key->unregister_action;
        out->key_action_set_binding = key->action_set_binding; out->key_action_get_binding = key->action_get_binding;
        out->key_learn_start = key->learn_start; out->key_learn_cancel = key->learn_cancel;
        out->key_get_last_capture = key->get_last_capture;
    }
    if (ph && ph->struct_size >= (uint32_t)sizeof(S5PhotoSvc)) {
        out->photo_register = ph->register_effect; out->photo_unregister = ph->unregister_effect;
        out->photo_set_active = ph->set_active; out->photo_notify_cfg_changed = ph->notify_cfg_changed;
        out->photo_get_dag_stats = ph->get_dag_stats; out->photo_set_exif = ph->set_exif;
    }
    if (net && net->struct_size >= (uint32_t)sizeof(S5NetSvc)) {
        out->net_set_enabled = net->set_enabled; out->net_is_enabled = net->is_enabled;
        out->net_get_status = net->get_status; out->net_tcp_listen = net->tcp_listen;
        out->net_tcp_unlisten = net->tcp_unlisten; out->net_tcp_connect = net->tcp_connect;
        out->net_tcp_send = net->tcp_send; out->net_tcp_close = net->tcp_close; out->net_poll = net->poll;
        out->net_udp_open = net->udp_open; out->net_udp_sendto = net->udp_sendto;
        out->net_udp_close = net->udp_close; out->net_udp_get_port = net->udp_get_port;
        out->net_zc_tx_alloc = net->zc_tx_alloc; out->net_zc_tx_free = net->zc_tx_free;
        out->net_zc_tx_send_tcp = net->zc_tx_send_tcp; out->net_zc_tx_send_udp = net->zc_tx_send_udp;
        out->net_zc_rx_retain = net->zc_rx_retain; out->net_zc_rx_release = net->zc_rx_release;
        out->net_wifi_ctrl = net->wifi_ctrl; out->net_send_phys = net->send_phys;
    }
    if (bt && bt->struct_size >= (uint32_t)sizeof(S5BtSvc)) {
        out->bt_set_enabled = bt->set_enabled; out->bt_get_status = bt->get_status;
        out->bt_register_cb = bt->register_cb; out->bt_unregister_cb = bt->unregister_cb;
        out->bt_hci_send = bt->hci_send; out->bt_scan_start = bt->scan_start;
        out->bt_scan_stop = bt->scan_stop; out->bt_adv_start = bt->adv_start;
        out->bt_adv_stop = bt->adv_stop; out->bt_adv_raw = bt->adv_raw;
    }
    return 0;
}

typedef struct {
    char     name[S5_PLUGIN_NAME_MAX];
    uint32_t load_base;
    uint32_t payload_size;
    uint32_t bss_size;
    uint32_t crc32;
    int32_t  init_rc;
    uint8_t  status;       /* S5_PLG_* */
    uint8_t  reserved[3];
} S5PluginRecord;

typedef struct {
    uint32_t       magic;                        /* 0x474C5053 ("SPLG") */
    uint8_t        list_found;                   /* 1 if LIST.TXT existed */
    uint8_t        list_drive;                   /* 0='A', 1='B' */
    uint8_t        listed_count;                 /* total valid entries parsed from LIST.TXT */
    uint8_t        loaded_count;                 /* plugins successfully loaded & initialized */
    uint8_t        failed_count;                 /* listed plugins that failed open/crc/reloc/init */
    uint8_t        trace_len;
    uint8_t        reserved[2];
    uint32_t       arena_used_bytes;
    char           trace_buf[S5_PLUGIN_TRACE_MAX];
    S5PluginRecord records[S5_PLUGIN_MAX_COUNT];
} S5PluginLedger;

typedef struct {
    char    name[S5_PLUGIN_NAME_MAX]; /* Canonical 8.3 filename e.g. "lut17.s5p" */
    uint8_t enabled;                  /* 1 = enabled in LIST.TXT, 0 = disabled (# or SD scan) */
    uint8_t in_list_txt;              /* 1 = listed in LIST.TXT (active or # commented), 0 = SD scan only */
    int8_t  ledger_slot;              /* 0..S5_PLUGIN_MAX_COUNT-1 if present in g_plugin_ledger, else -1 */
    uint8_t reserved;
} S5PluginCatalogEntry;

extern S5PluginLedger g_plugin_ledger;

void     s5_plugin_mgr_init(void);
int      s5_plugin_mgr_load_list(void);
void     s5_plugin_notify_config_ready(void);
int      s5_plugin_hot_load(const char *name, const uint8_t *s5p_buf, uint32_t s5p_len,
                            uint32_t *out_slot, uint32_t *out_load_base, int32_t *out_init_rc);
int      s5_plugin_unload(const char *name);
uint32_t s5_plugin_catalog_count(void);
uint32_t s5_plugin_catalog_snapshot(S5PluginCatalogEntry *out_buf, uint32_t max_entries);
int      s5_plugin_catalog_get(uint32_t idx, S5PluginCatalogEntry *out_entry);
int      s5_plugin_catalog_find(const char *name);
int      s5_plugin_catalog_scan_sd(void);
int      s5_plugin_catalog_set_enabled(const char *name, int enable);
int      s5_plugin_catalog_move(const char *name, int delta);
int      s5_plugin_catalog_needs_reboot(void);
int      s5_plugin_list_save(void);
void     s5_plugin_list_wait_idle(void);
void     s5_plugin_deinit_all(s5_deinit_reason_t reason);
int32_t     s5_plugin_find_owner_by_pc(uintptr_t pc);
const char *s5_plugin_find_name_by_pc(uintptr_t pc);
uint32_t s5_plugin_arena_free_bytes(void);
void     s5_plugin_trace_push(char tag);
void     s5_plugin_trace_clear(void);

#ifdef S5_HOST_TEST
typedef const S5PluginDesc *(*s5_host_plugin_resolver_fn)(const char *name, uint32_t load_base);
void     s5_plugin_host_set_resolver(s5_host_plugin_resolver_fn fn);
#endif

#endif /* S5_PLUGIN_ABI_H */
