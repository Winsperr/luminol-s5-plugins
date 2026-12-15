#ifndef S5_SERVICE_ABI_H
#define S5_SERVICE_ABI_H

#include <stdint.h>
#include "s5_hook.h"
#include "s5_ui_abi.h"
#include "s5_kv_abi.h"
#include "s5_heap_abi.h"
#include "s5_photo_abi.h"
#include "s5_key_abi.h"
#include "s5_fs_abi.h"
#include "s5_net_abi.h"
#include "s5_bt_abi.h"
#include "s5_sched_abi.h"

/* ============================================================================
 * Luminol ABI v3 Modular Service Registry (s5_service_abi.h)
 *
 * Replaces the monolithic 115-pointer S5CoreApi with 11 versioned, domain-
 * isolated service tables queried by FourCC + minimum version, PLUS dynamic
 * plugin-to-plugin service registration (auto-unregistered on hot-unload).
 * ============================================================================ */

#define S5_SVC_MAX_COUNT   32u

#define S5_SVC_SYS         0x33535953u /* "SYS3" */
#define S5_SVC_SCHED       0x33484353u /* "SCH3" */
#define S5_SVC_HOOK        0x334B4F48u /* "HOK3" */
#define S5_SVC_HEAP        0x33504548u /* "HEP3" */
#define S5_SVC_FS          0x20335346u /* "FS3 " */
#define S5_SVC_KV          0x2033564Bu /* "KV3 " */
#define S5_SVC_UI          0x20334955u /* "UI3 " */
#define S5_SVC_KEY         0x3359454Bu /* "KEY3" */
#define S5_SVC_PHOTO       0x334F4850u /* "PHO3" */
#define S5_SVC_NET         0x3354454Eu /* "NET3" */
#define S5_SVC_BT          0x20335442u /* "BT3 " */

/* --- 1. System / Cache / Clock / Logging / Crypto (v2 adds unified debug-log control) --- */
typedef struct {
    uint32_t version;
    uint32_t struct_size;
    void     (*dcache_clean)(uint32_t addr, uint32_t bytes);
    void     (*dcache_clean_inv)(uint32_t addr, uint32_t bytes);
    void     (*icache_sync_smp)(uint32_t addr, uint32_t bytes);
    void     (*yield_ms)(uint32_t ms);
    uint32_t (*tick_ms)(void);
    void     (*log_str)(const char *msg);
    void     (*trace_push)(char tag);
    void     (*fw_sha256)(const void *data, uint32_t len, uint8_t *out32);
    void     (*hw_cold_reboot)(void);
    /* v2 extensions (backward-compatible via struct_size) */
    int      (*log_is_enabled)(void);
    /* Task-context ONLY (performs heap alloc & SD I/O): NEVER call from ISR or S5_DEINIT_POWER_OFF! */
    int      (*log_flush)(void);
} S5SysSvc;

/* --- 2. Unified Cooperative Scheduler & Deferred Work --- */
typedef struct {
    uint32_t      version;
    uint32_t      struct_size;
    S5SchedHandle (*add_timer)(uint32_t interval_ms, s5_sched_timer_cb cb, void *ctx);
    int           (*del_timer)(S5SchedHandle h);
    int           (*set_timer_enabled)(S5SchedHandle h, int enabled);
    int           (*post_deferred)(uint32_t delay_ms, uint8_t prio, s5_sched_job_cb cb, void *ctx);
    void          (*get_stats)(S5SchedStats *out_stats);
} S5SchedSvc;

/* --- 3. Chained Dynamic Hook Engine --- */
typedef struct {
    uint32_t version;
    uint32_t struct_size;
    int      (*hook_bl)(uint32_t callsite, void *replacement, S5HookId *out_id, void **next_fn_slot);
    int      (*hook_inline)(uint32_t func_addr, void *replacement, S5HookId *out_id, void **next_fn_slot);
    int      (*hook_remove)(S5HookId id);
    uint32_t (*hook_active_count)(void);
} S5HookSvc;

/* --- 4. Managed Dynamic DRAM Heap --- */
typedef struct {
    uint32_t version;
    uint32_t struct_size;
    void    *(*alloc)(uint32_t size, uint32_t align);
    void     (*free)(void *ptr);
    void     (*get_stats)(S5HeapStats *out_stats);
} S5HeapSvc;

/* --- 5. Filesystem & Directory Enumeration (v2 adds unlink / exists / dir_exists / size64) --- */
typedef struct {
    uint32_t version;
    uint32_t struct_size;
    int      (*read_all)(const char *path, void *dst, uint32_t max_len, uint32_t *out_read);
    int      (*write_all)(const char *path, const void *data, uint32_t len);
    int      (*open)(const char *path, uint32_t flags, uint32_t *out_fd);
    uint32_t (*read)(uint32_t fd, void *dst, uint32_t len);
    int      (*write)(uint32_t fd, const void *data, uint32_t len);
    int      (*seek)(uint32_t fd, int32_t offset, uint32_t whence);
    void     (*close)(uint32_t fd);
    int      (*dir_list)(const char *dir_path, s5_dir_cb cb, void *ctx);
    int      (*validate_83)(const char *path);
    /* v2 extensions (backward-compatible via struct_size) */
    int      (*unlink)(const char *path);
    int      (*file_exists)(const char *path);
    int      (*dir_exists)(const char *dir_path);
    int      (*size64)(uint32_t fd, uint64_t *out_size);
} S5FsSvc;

/* --- 6. Scoped Persistent A/B Key-Value Store --- */
typedef struct {
    uint32_t    version;
    uint32_t    struct_size;
    S5KvHandle  (*open_self)(void);
    const char *(*mod_name)(S5KvHandle h);
    int         (*get_i32)(S5KvHandle h, const char *key, int32_t *out_val);
    int         (*set_i32)(S5KvHandle h, const char *key, int32_t val);
    int         (*get_u32)(S5KvHandle h, const char *key, uint32_t *out_val);
    int         (*set_u32)(S5KvHandle h, const char *key, uint32_t val);
    int         (*get_i64)(S5KvHandle h, const char *key, int64_t *out_val);
    int         (*set_i64)(S5KvHandle h, const char *key, int64_t val);
    int         (*get_str)(S5KvHandle h, const char *key, char *dst, uint32_t cap, uint32_t *out_len);
    int         (*set_str)(S5KvHandle h, const char *key, const char *str);
    int         (*get_blob)(S5KvHandle h, const char *key, void *dst, uint32_t cap, uint32_t *out_len);
    int         (*set_blob)(S5KvHandle h, const char *key, const void *src, uint32_t len);
    int         (*exists)(S5KvHandle h, const char *key, uint8_t *out_type, uint32_t *out_len);
    int         (*del)(S5KvHandle h, const char *key);
    int         (*clear_self)(S5KvHandle h);
    int         (*flush)(void);
} S5KvSvc;

/* --- 7. Declarative UI Framework & OpenVG Primitives --- */
typedef struct {
    uint32_t   version;
    uint32_t   struct_size;
    void       (*gfx_rect_rgba8)(int32_t x, int32_t y, int32_t w, int32_t h,
                                 uint8_t r, uint8_t g, uint8_t b, uint8_t a);
    void       (*gfx_fill_rrect)(int32_t x, int32_t y, int32_t w, int32_t h, int32_t r, uint32_t rgba8);
    void       (*gfx_draw_text)(int32_t x, int32_t y, uint8_t style, uint8_t color_id, const char *utf8);
    int32_t    (*gfx_measure_text)(uint8_t style, const char *utf8);
    uint32_t   (*fw_egl_query_surface)(uint32_t dpy, uint32_t surf, uint32_t attr, int32_t *val);
    void       (*fw_commit_ui)(void);
    S5UiHandle (*add_l1_tab)(const char *title, uint32_t plugin_fourcc);
    S5UiHandle (*add_l2_tab)(S5UiHandle l1_tab, const char *title);
    S5UiHandle (*create_page)(const char *title, uint32_t plugin_fourcc);
    S5UiHandle (*register_item)(S5UiHandle page, const S5UiItemSpec *spec);
    int        (*unregister_item)(S5UiHandle item);
    S5UiHandle (*register_hud)(const S5UiHudSpec *spec);
    int        (*set_hud_visible)(S5UiHandle hud, int visible);
    void       (*invalidate)(void);
    void       (*mark_cfg_dirty)(void);
    void       (*toast)(const char *utf8_msg, uint16_t duration_ms);
    int        (*show_dialog)(const S5UiDialogSpec *spec);
    void       (*close_dialog)(void);
    int        (*is_open)(void);
    void       (*open)(S5UiHandle page);
    void       (*close)(int save_cfg);
    /* 追加字段：批量矩形（ABI v3.3）。必须留在结构末尾——卡上旧插件按旧偏移读前面
     * 的字段，中间插一个字段会让它们全部错位。 */
    void       (*gfx_fill_rects)(const int16_t *xywh, uint32_t n, uint32_t rgba8);
} S5UiSvc;

/* --- 8. Physical Key Interception & Rebindable Action Registry --- */
typedef struct {
    uint32_t         version;
    uint32_t         struct_size;
    S5KeyHandle      (*register_hook)(const S5KeyHookSpec *spec);
    int              (*unregister_hook)(S5KeyHandle h);
    int              (*set_active)(S5KeyHandle h, int active);
    uint32_t         (*get_screen_state)(S5ScreenState *out_state);
    const S5KeyDesc *(*get_desc)(uint32_t key_id);
    uint32_t         (*desc_count)(void);
    int              (*is_live_shooting_view)(void);
    S5KeyHandle      (*register_action)(const S5KeyActionSpec *spec);
    int              (*unregister_action)(S5KeyHandle action_h);
    int              (*action_set_binding)(S5KeyHandle action_h, uint32_t key_id, uint32_t hold_key_id);
    int              (*action_get_binding)(S5KeyHandle action_h, S5KeyBindingInfo *out_info);
    int              (*learn_start)(s5_key_learn_cb_fn cb, void *ctx);
    void             (*learn_cancel)(void);
    int              (*get_last_capture)(S5KeyCaptureInfo *out_cap);
} S5KeySvc;

/* --- 9. Core Photo Processing Pipeline (CDU / Still-DAG / EXIF) --- */
typedef struct {
    uint32_t      version;
    uint32_t      struct_size;
    S5PhotoHandle (*register_effect)(const S5PhotoEffectSpec *spec);
    int           (*unregister_effect)(S5PhotoHandle h);
    int           (*set_active)(S5PhotoHandle h, int active);
    void          (*notify_cfg_changed)(S5PhotoHandle h);
    uint32_t      (*get_dag_stats)(uint32_t *out_refcount);
    int           (*set_exif)(S5PhotoHandle h, const char *note);
} S5PhotoSvc;

/* --- 10. Cross-CPU Network Layer (TCP / UDP / Zero-Copy / Wi-Fi) --- */
typedef struct {
    uint32_t version;
    uint32_t struct_size;
    int      (*set_enabled)(int enable);
    int      (*is_enabled)(void);
    int      (*get_status)(S5NetStatus *out);
    int      (*tcp_listen)(uint16_t port, s5_net_accept_cb on_accept, s5_net_event_cb on_event, void *ctx);
    int      (*tcp_unlisten)(int32_t listener_id);
    int      (*tcp_connect)(uint32_t ipv4_be, uint16_t port, s5_net_event_cb on_event, void *ctx);
    int      (*tcp_send)(int32_t conn_id, const void *data, uint32_t len);
    int      (*tcp_close)(int32_t conn_id);
    int      (*poll)(void);
    int      (*udp_open)(uint16_t local_port, uint32_t flags, s5_net_udp_cb on_event, void *ctx);
    int      (*udp_sendto)(int32_t udp_id, uint32_t peer_ipv4_be, uint16_t peer_port,
                           const void *data, uint32_t len);
    int      (*udp_close)(int32_t udp_id);
    uint16_t (*udp_get_port)(int32_t udp_id);
    void    *(*zc_tx_alloc)(int32_t *out_slot);
    void     (*zc_tx_free)(int32_t slot_id);
    int      (*zc_tx_send_tcp)(int32_t slot_id, int32_t conn_id, uint32_t len);
    int      (*zc_tx_send_udp)(int32_t slot_id, int32_t udp_id, uint32_t peer_ipv4_be,
                               uint16_t peer_port, uint32_t len);
    int      (*zc_rx_retain)(const void *buf);
    void     (*zc_rx_release)(int32_t slot_id);
    int      (*wifi_ctrl)(const S5NetWifiCtrlReq *req);
    int      (*send_phys)(int32_t handle, const S5NetSendPhysDesc *desc);
} S5NetSvc;

/* --- 11. Cross-CPU Bluetooth Layer (HCI / Scan / BLE Adv) --- */
typedef struct {
    uint32_t version;
    uint32_t struct_size;
    int      (*set_enabled)(int enable, uint32_t flags);
    int      (*get_status)(S5BtStatus *out);
    int      (*register_cb)(s5_bt_event_cb on_event, void *ctx);
    int      (*unregister_cb)(int32_t handle);
    int      (*hci_send)(const uint8_t *h4_pkt, uint32_t len);
    int      (*scan_start)(uint8_t active, uint16_t interval_ms, uint16_t window_ms, uint8_t mode);
    int      (*scan_stop)(void);
    int      (*adv_start)(const char *name, const uint8_t *mfg_data, uint8_t mfg_len, uint16_t interval_ms);
    int      (*adv_stop)(void);
    int      (*adv_raw)(uint8_t connectable, uint16_t interval_ms,
                        const uint8_t *adv_data, uint8_t adv_len,
                        const uint8_t *scan_rsp, uint8_t scan_rsp_len);
} S5BtSvc;

/* Core-internal Service Registry API */
void        s5_service_init(void);
void        s5_service_shutdown(void);
void        s5_service_shutdown_poweroff(void);
void        s5_service_set_loading_owner(int32_t owner_slot);
int         s5_service_try_release_owner(int32_t owner_slot);
uint32_t    s5_service_release_owner(int32_t owner_slot);
uint32_t    s5_service_has_consumers(int32_t owner_slot);
void        s5_service_release_consumer(int32_t consumer_slot);
int         s5_service_register(uint32_t fourcc, uint32_t version, const void *vtable);
int         s5_service_unregister(uint32_t fourcc);
const void *s5_service_query(uint32_t fourcc, uint32_t min_version);
uint32_t    s5_service_count(void);

#endif /* S5_SERVICE_ABI_H */
