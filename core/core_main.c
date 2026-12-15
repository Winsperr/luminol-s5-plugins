/* Stage-2 Core Runtime (A:\S5_DK.BIN @ 0x07100000) — ABI v3 Modular Service Registry
 *
 * Hosts:
 *   1. Clean-slate Tail-Appended Chained Dynamic Hook Engine (s5_hook.c)
 *   2. Modular Service Registry (s5_service.c — 11 versioned domain services + plugin export)
 *   3. Unified Cooperative Scheduler & Deferred Work Engine (s5_sched.c)
 *   4. Dynamic UI Framework (s5_ui_mgr.c + s5_ui_render.c)
 *   5. Strictly Explicit LIST.TXT Multi-Plugin Relocatable Loader ("S5P3", s5_plugin_mgr.c)
 *   6. Core safety self-tests (hardware redline firewall & Thumb-2 PC-relative rejector)
 */
#include "s5_sdk.h"
#include "s5_plugin_abi.h"
#include "s5_ui_abi.h"
#include "s5_devlink.h"
#include <stddef.h>
#include "s5_sched_abi.h"

#define CORE_MAGIC              0x33524F43u /* "COR3" */
#define VA_UNSAFE_PCREL_SITE    0x06832924u /* Real stock cbz r0 -> MUST reject (-5) */
#define VA_CH4_PROTECTED        0x063C8BE2u /* Ch4 early boot -> MUST block (-2) */
#define VA_SAFE_UPDATER_GATE    0x070F8000u /* Safe-To-Flash gate -> MUST block (-2) */
#define VA_POWER_OFF_DRAM_SLEEP 0x0644F9BEu /* Sole dram_sleep / power-off entry in 03_program.bin */
#define VA_POFF_PRE_FLUSH_A     0x066C0038u /* BL 0x066BFE9A (pre-EEPROM / pre-SD-unmount shutdown) */
#define VA_POFF_PRE_FLUSH_B     0x066C114Eu /* BL 0x066BFE9A (S6 pre-EEPROM / pre-SD-unmount shutdown) */

typedef struct {
    uint32_t magic;
    uint32_t init_count;
    int32_t  rc_unsafe_pcrel;   /* MUST be S5_HOOK_ERR_UNSAFE_PROLOGUE (-5) */
    int32_t  rc_ch4_firewall;   /* MUST be S5_HOOK_ERR_PROTECTED (-2) */
    int32_t  rc_gate_firewall;  /* MUST be S5_HOOK_ERR_PROTECTED (-2) */
    int32_t  plugins_loaded;
    uint32_t ui_item_count;
    uint32_t ui_page_count;
    uint32_t ui_hud_count;
} S5CoreState;

S5CoreState g_core_state;

static void core_cold_reboot(void);

/* ============================================================================
 * 11 Modular Domain Service Tables (Registered into Core Service Registry)
 * ============================================================================ */

static const S5SysSvc g_svc_sys = {
    .version          = 2u,
    .struct_size      = (uint32_t)sizeof(S5SysSvc),
    .dcache_clean     = s5_dcache_clean,
    .dcache_clean_inv = s5_dcache_clean_inv,
    .icache_sync_smp  = s5_icache_sync_smp,
    .yield_ms         = s5_yield_ms,
    .tick_ms          = s5_sys_tick_ms,
    .log_str          = s5_log_str,
    .trace_push       = s5_plugin_trace_push,
    .fw_sha256        = s5_fw_sha256,
    .hw_cold_reboot   = core_cold_reboot,
    .log_is_enabled   = s5_log_is_enabled,
    .log_flush        = s5_log_flush_sd,
};

static const S5SchedSvc g_svc_sched = {
    .version           = 1u,
    .struct_size       = (uint32_t)sizeof(S5SchedSvc),
    .add_timer         = s5_sched_add_timer,
    .del_timer         = s5_sched_del_timer,
    .set_timer_enabled = s5_sched_set_timer_enabled,
    .post_deferred     = s5_sched_post_deferred,
    .get_stats         = s5_sched_get_stats,
};

static const S5HookSvc g_svc_hook = {
    .version           = 1u,
    .struct_size       = (uint32_t)sizeof(S5HookSvc),
    .hook_bl           = s5_hook_bl,
    .hook_inline       = s5_hook_inline,
    .hook_remove       = s5_hook_remove,
    .hook_active_count = s5_hook_active_count,
};

static const S5HeapSvc g_svc_heap = {
    .version     = 1u,
    .struct_size = (uint32_t)sizeof(S5HeapSvc),
    .alloc       = s5_heap_alloc,
    .free        = s5_heap_free,
    .get_stats   = s5_heap_get_stats,
};

static const S5FsSvc g_svc_fs = {
    .version     = 2u,
    .struct_size = (uint32_t)sizeof(S5FsSvc),
    .read_all    = s5_file_read_all,
    .write_all   = s5_file_write_all,
    .open        = s5_file_open,
    .read        = s5_file_stream_read,
    .write       = s5_file_stream_write,
    .seek        = s5_file_stream_seek,
    .close       = s5_file_stream_close,
    .dir_list    = s5_dir_list,
    .validate_83 = s5_file_validate_83,
    .unlink      = s5_file_unlink,
    .file_exists = s5_file_exists,
    .dir_exists  = s5_dir_exists,
    .size64      = s5_file_size64,
};

static const S5KvSvc g_svc_kv = {
    .version     = 1u,
    .struct_size = (uint32_t)sizeof(S5KvSvc),
    .open_self   = s5_kv_open_self,
    .mod_name    = s5_kv_mod_name,
    .get_i32     = s5_kv_get_i32,
    .set_i32     = s5_kv_set_i32,
    .get_u32     = s5_kv_get_u32,
    .set_u32     = s5_kv_set_u32,
    .get_i64     = s5_kv_get_i64,
    .set_i64     = s5_kv_set_i64,
    .get_str     = s5_kv_get_str,
    .set_str     = s5_kv_set_str,
    .get_blob    = s5_kv_get_blob,
    .set_blob    = s5_kv_set_blob,
    .exists      = s5_kv_exists,
    .del         = s5_kv_del,
    .clear_self  = s5_kv_clear_self,
    .flush       = s5_kv_flush,
};

static const S5UiSvc g_svc_ui = {
    .version              = 1u,
    .struct_size          = (uint32_t)sizeof(S5UiSvc),
    .gfx_rect_rgba8       = s5_gfx_rect_rgba8,
    .gfx_fill_rrect       = s5_ui_gfx_fill_rrect,
    .gfx_draw_text        = s5_ui_gfx_draw_text,
    .gfx_measure_text     = s5_ui_gfx_measure_text,
    .fw_egl_query_surface = s5_fw_egl_query_surface,
    .fw_commit_ui         = s5_fw_commit_ui,
    .add_l1_tab           = s5_ui_add_l1_tab,
    .add_l2_tab           = s5_ui_add_l2_tab,
    .create_page          = s5_ui_create_page,
    .register_item        = s5_ui_register_item,
    .unregister_item      = s5_ui_unregister_item,
    .register_hud         = s5_ui_register_hud,
    .set_hud_visible      = s5_ui_set_hud_visible,
    .invalidate           = s5_ui_invalidate,
    .mark_cfg_dirty       = s5_ui_mark_cfg_dirty,
    .toast                = s5_ui_toast,
    .show_dialog          = s5_ui_show_dialog,
    .close_dialog         = s5_ui_close_dialog,
    .is_open              = s5_ui_is_open,
    .open                 = s5_ui_open,
    .close                = s5_ui_close,
    .gfx_fill_rects       = s5_ui_gfx_fill_rects,
};

static const S5KeySvc g_svc_key = {
    .version               = 1u,
    .struct_size           = (uint32_t)sizeof(S5KeySvc),
    .register_hook         = s5_key_register,
    .unregister_hook       = s5_key_unregister,
    .set_active            = s5_key_set_active,
    .get_screen_state      = s5_key_get_screen_state,
    .get_desc              = s5_key_get_desc,
    .desc_count            = s5_key_desc_count,
    .is_live_shooting_view = s5_is_live_shooting_view,
    .register_action       = s5_key_register_action,
    .unregister_action     = s5_key_unregister_action,
    .action_set_binding    = s5_key_action_set_binding,
    .action_get_binding    = s5_key_action_get_binding,
    .learn_start           = s5_key_learn_start,
    .learn_cancel          = s5_key_learn_cancel,
    .get_last_capture      = s5_key_get_last_capture,
};

static const S5PhotoSvc g_svc_photo = {
    .version            = 1u,
    .struct_size        = (uint32_t)sizeof(S5PhotoSvc),
    .register_effect    = s5_photo_register,
    .unregister_effect  = s5_photo_unregister,
    .set_active         = s5_photo_set_active,
    .notify_cfg_changed = s5_photo_notify_cfg_changed,
    .get_dag_stats      = s5_photo_get_dag_stats,
    .set_exif           = s5_photo_set_exif,
};

static const S5NetSvc g_svc_net = {
    .version        = 1u,
    .struct_size    = (uint32_t)sizeof(S5NetSvc),
    .set_enabled    = s5_net_set_enabled,
    .is_enabled     = s5_net_is_enabled,
    .get_status     = s5_net_get_status,
    .tcp_listen     = s5_net_tcp_listen,
    .tcp_unlisten   = s5_net_tcp_unlisten,
    .tcp_connect    = s5_net_tcp_connect,
    .tcp_send       = s5_net_tcp_send,
    .tcp_close      = s5_net_tcp_close,
    .poll           = s5_net_poll,
    .udp_open       = s5_net_udp_open,
    .udp_sendto     = s5_net_udp_sendto,
    .udp_close      = s5_net_udp_close,
    .udp_get_port   = s5_net_udp_get_port,
    .zc_tx_alloc    = s5_net_zc_tx_alloc,
    .zc_tx_free     = s5_net_zc_tx_free,
    .zc_tx_send_tcp = s5_net_zc_tx_send_tcp,
    .zc_tx_send_udp = s5_net_zc_tx_send_udp,
    .zc_rx_retain   = s5_net_zc_rx_retain,
    .zc_rx_release  = s5_net_zc_rx_release,
    .wifi_ctrl      = s5_net_wifi_ctrl,
    .send_phys      = s5_net_send_phys,
};

static const S5BtSvc g_svc_bt = {
    .version       = 1u,
    .struct_size   = (uint32_t)sizeof(S5BtSvc),
    .set_enabled   = s5_bt_set_enabled,
    .get_status    = s5_bt_get_status,
    .register_cb   = s5_bt_register_cb,
    .unregister_cb = s5_bt_unregister_cb,
    .hci_send      = s5_bt_hci_send,
    .scan_start    = s5_bt_scan_start,
    .scan_stop     = s5_bt_scan_stop,
    .adv_start     = s5_bt_adv_start,
    .adv_stop      = s5_bt_adv_stop,
    .adv_raw       = s5_bt_adv_raw,
};

static void core_register_services(void) {
    s5_service_init();
    (void)s5_service_register(S5_SVC_SYS,   g_svc_sys.version, &g_svc_sys);
    (void)s5_service_register(S5_SVC_SCHED, 1u, &g_svc_sched);
    (void)s5_service_register(S5_SVC_HOOK,  1u, &g_svc_hook);
    (void)s5_service_register(S5_SVC_HEAP,  1u, &g_svc_heap);
    (void)s5_service_register(S5_SVC_FS,    g_svc_fs.version, &g_svc_fs);
    (void)s5_service_register(S5_SVC_KV,    1u, &g_svc_kv);
    (void)s5_service_register(S5_SVC_UI,    1u, &g_svc_ui);
    (void)s5_service_register(S5_SVC_KEY,   1u, &g_svc_key);
    (void)s5_service_register(S5_SVC_PHOTO, 1u, &g_svc_photo);
    (void)s5_service_register(S5_SVC_NET,   1u, &g_svc_net);
    (void)s5_service_register(S5_SVC_BT,    1u, &g_svc_bt);
}

static volatile S5BootstrapEnv *s_boot_env       = 0;
static S5HookId                 s_hk_power_off   = S5_HOOK_INVALID_ID;
static S5HookId                 s_hk_pre_poff_a  = S5_HOOK_INVALID_ID;
static S5HookId                 s_hk_pre_poff_b  = S5_HOOK_INVALID_ID;
static void                   (*s_next_power_off)(void) = 0;
static uint32_t               (*s_next_pre_poff_a)(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3) = 0;
static uint32_t               (*s_next_pre_poff_b)(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3) = 0;
static volatile uint32_t        s_powering_off   = 0u;
static volatile uint32_t        s_pre_poff_done  = 0u;

static void dummy_stub(void) {}

/* Pre-power-off flush (runs at BL 0x066BFE9A BEFORE EEPROM NAND commit & BEFORE SD unmount):
 * safely closes any active DevLink FILE_WRITE stream, flushes dirty KV to SD while mounted,
 * and gracefully tears down s5_net / MT6630 while CPU3 Linux & PMIC SPI are still live. */
static void core_pre_power_off_flush(void) {
    if (__sync_lock_test_and_set(&s_pre_poff_done, 1u) != 0u)
        return;
    s5_devlink_flush_pre_poweroff();
    s5_ui_flush_pre_poweroff();
    if (g_kv_state.initialized && g_kv_state.dirty)
        (void)s5_kv_flush();
    s5_net_prepare_shutdown();
    s5_net_shutdown();
}

static uint32_t core_hook_pre_poff_a(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3) {
    core_pre_power_off_flush();
    return s_next_pre_poff_a ? s_next_pre_poff_a(r0, r1, r2, r3) : 0u;
}

static uint32_t core_hook_pre_poff_b(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3) {
    core_pre_power_off_flush();
    return s_next_pre_poff_b ? s_next_pre_poff_b(r0, r1, r2, r3) : 0u;
}

/* Intercept 0x0644F9BE (s5_fw_power_off_dram_sleep, runs AFTER SD unmount):
 * Strictly non-blocking pure-RAM teardown (ZERO FS calls, ZERO yield_ms, ZERO unbounded mutexes),
 * then clear env->loaded = 0 so Stage-1 reloads cleanly on next power-ON. */
static void core_hook_power_off(void) {
    void (*orig_tramp)(void) = s_next_power_off;
    if (__sync_lock_test_and_set(&s_powering_off, 1u) == 0u) {
        uint32_t t0 = s5_sys_tick_ms();
        S5_LOG("[core] pwr_off -> unload for warm-boot reload\n");
        /* Block SD log flushes BEFORE heap/UI teardown (pure-RAM ring log remains active for [prof] pwr_off=) */
        s5_log_disable_sd();
        s5_net_prepare_shutdown();
        s5_sched_shutdown_poweroff();
        s5_devlink_shutdown_poweroff();
        s5_ui_shutdown_poweroff();
        s5_plugin_deinit_all(S5_DEINIT_POWER_OFF);
        s5_service_shutdown_poweroff();
        s5_net_shutdown_poweroff();
        s5_key_shutdown();
        s5_photo_shutdown_poweroff();
        s5_hook_remove_all_poweroff();
        s5_kv_shutdown_poweroff();
        s5_heap_shutdown_poweroff();
        s_hk_power_off  = S5_HOOK_INVALID_ID;
        s_hk_pre_poff_a = S5_HOOK_INVALID_ID;
        s_hk_pre_poff_b = S5_HOOK_INVALID_ID;
        s_next_power_off  = 0;
        s_next_pre_poff_a = 0;
        s_next_pre_poff_b = 0;

        S5_LOG_BLOCK({
            char pline[48];
            uint32_t ppos = 0u;
            s5_fmt_str(pline, &ppos, sizeof(pline), "[prof] pwr_off=");
            s5_fmt_u32(pline, &ppos, sizeof(pline), s5_sys_tick_ms() - t0);
            s5_fmt_str(pline, &ppos, sizeof(pline), "ms\n");
            s5_log_str(pline);
        });
        s5_log_shutdown_poweroff();

        volatile S5BootstrapEnv *env = s_boot_env
            ? s_boot_env
            : (volatile S5BootstrapEnv *)(uintptr_t)S5_BOOT_ENV_ADDR;
        if (env && env->magic == S5_DK_ENV_MAGIC) {
            env->loaded         = 0u;
            env->probe_attempts = 0u;
            env->load_err       = S5_LOAD_OK;
            __asm__ volatile("dmb sy" ::: "memory");
            s5_dcache_clean((uint32_t)(uintptr_t)env, (uint32_t)sizeof(S5BootstrapEnv));
        }
        ((void (*)(void))(uintptr_t)(VA_POWER_OFF_DRAM_SLEEP | 1u))();
        return;
    }
    if (orig_tramp) orig_tramp();
}

int core_shutdown(void) {
    s5_net_prepare_shutdown();
    s5_sched_shutdown();
    s5_devlink_shutdown();
    s5_ui_shutdown();
    s5_plugin_deinit_all(S5_DEINIT_UNLOAD);
    s5_service_shutdown();
    s5_net_shutdown();
    s5_key_shutdown();
    s5_photo_shutdown();
    s5_hook_remove_all();
    s5_kv_shutdown();
    s5_log_shutdown();
    s5_heap_shutdown();
    s_hk_power_off  = S5_HOOK_INVALID_ID;
    s_hk_pre_poff_a = S5_HOOK_INVALID_ID;
    s_hk_pre_poff_b = S5_HOOK_INVALID_ID;
    s_next_power_off  = 0;
    s_next_pre_poff_a = 0;
    s_next_pre_poff_b = 0;
    return (int)s5_hook_active_count();
}

static void core_cold_reboot(void) {
    if (__sync_lock_test_and_set(&s_powering_off, 1u) != 0u) return;
    S5_LOG("[core] cold_reboot requested\n");
    (void)s5_ui_cfg_save();
    s5_ui_flush_pre_poweroff();
    (void)s5_kv_flush();
    s5_devlink_flush_pre_poweroff();
    s5_net_prepare_shutdown();
    s5_sched_shutdown();
    s5_devlink_shutdown();
    s5_ui_shutdown();
    s5_plugin_deinit_all(S5_DEINIT_UNLOAD);
    s5_service_shutdown();
    s5_net_shutdown();
    s5_key_shutdown();
    s5_photo_shutdown();
    s5_hook_remove_all();
    s5_kv_shutdown();
    s5_log_shutdown();
    s5_heap_shutdown();
    s_hk_power_off  = S5_HOOK_INVALID_ID;
    s_hk_pre_poff_a = S5_HOOK_INVALID_ID;
    s_hk_pre_poff_b = S5_HOOK_INVALID_ID;
    s_next_power_off  = 0;
    s_next_pre_poff_a = 0;
    s_next_pre_poff_b = 0;
#ifndef S5_HOST_TEST
    volatile uint8_t *warm_flag = (volatile uint8_t *)(uintptr_t)0x70029CF4u;
    *warm_flag = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    s5_fw_hw_reboot();
}

static void core_append_str(char *buf, uint32_t *pos, uint32_t cap, const char *s) {
    if (!buf || !pos || !s || cap == 0u) return;
    while (*s && *pos < cap - 1u) buf[(*pos)++] = *s++;
    if (*pos < cap) buf[*pos] = '\0';
}

static void core_append_hex8(char *buf, uint32_t *pos, uint32_t cap, uint32_t v) {
    if (!buf || !pos || cap == 0u) return;
    static const char HEX[] = "0123456789ABCDEF";
    for (int sh = 28; sh >= 0 && *pos < cap - 1u; sh -= 4)
        buf[(*pos)++] = HEX[(v >> sh) & 0xFu];
    if (*pos < cap) buf[*pos] = '\0';
}

#ifndef S5_HOST_TEST
static int core_va_readable(uint32_t va) {
    uint32_t sctlr = 0u;
    __asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(sctlr));
    if ((sctlr & 1u) == 0u)
        return 1;
    uint32_t par = 1u;
    __asm__ volatile(
        "mcr p15, 0, %1, c7, c8, 0\n\t"
        "isb\n\t"
        "mrc p15, 0, %0, c7, c4, 0"
        : "=r"(par) : "r"(va) : "memory"
    );
    return ((par & 1u) == 0u) ? 1 : 0;
}
#endif

static uint32_t core_rd32_half(uint32_t va) {
    const volatile uint16_t *p = (const volatile uint16_t *)(uintptr_t)va;
    return (uint32_t)p[0] | ((uint32_t)p[1] << 16);
}

static void core_format_diag_header(char *log, uint32_t *pos, uint32_t cap) {
    if (!log || !pos || cap == 0u) return;
    volatile S5BootstrapEnv *env = s_boot_env
        ? s_boot_env
        : (volatile S5BootstrapEnv *)(uintptr_t)S5_BOOT_ENV_ADDR;
    volatile S5BootGuard *bg = (volatile S5BootGuard *)(uintptr_t)S5_BOOT_GUARD_ADDR;
    uint32_t boots = (bg->magic == S5_BOOT_GUARD_MAGIC) ? bg->total_boots : 0u;
    uint32_t drv   = (env && env->magic == S5_DK_ENV_MAGIC) ? env->drive_idx : 0u;
    core_append_str(log, pos, cap, "S5_CORE_V3_UI_OK\n");
    core_append_str(log, pos, cap, "drv=");
    core_append_str(log, pos, cap, (drv == 0u) ? "A" : "B");
    core_append_str(log, pos, cap, " bt=");
    core_append_hex8(log, pos, cap, boots);
    core_append_str(log, pos, cap, " po=");
    core_append_str(log, pos, cap, (s_hk_power_off != S5_HOOK_INVALID_ID) ? "1" : "0");
    core_append_str(log, pos, cap, " plg=");
    core_append_hex8(log, pos, cap, (uint32_t)g_core_state.plugins_loaded);
    core_append_str(log, pos, cap, " hk=");
    core_append_hex8(log, pos, cap, s5_hook_active_count());
    core_append_str(log, pos, cap, " ui=");
    core_append_hex8(log, pos, cap, g_ui_state.total_item_count);
    core_append_str(log, pos, cap, " pb1=");
    core_append_hex8(log, pos, cap, core_rd32_half(0x073636F2u));
    core_append_str(log, pos, cap, " om=");
    core_append_hex8(log, pos, cap, core_rd32_half(0x0685942Au));
#ifndef S5_HOST_TEST
    /* Read-only boot-chain crash/AON telemetry (0x7C0151F4 flags/DFSR, 0x7C015200 Fault PC),
     * guarded by ARMv7 ATS1CPR so minimal L2 QEMU page tables without 0x7Cxxxxxx never abort. */
    if (core_va_readable(0x7C0151F4u) && core_va_readable(0x7C015200u)) {
        uint32_t rst_fl = *(const volatile uint32_t *)(uintptr_t)0x7C0151F4u;
        uint32_t flt_pc = *(const volatile uint32_t *)(uintptr_t)0x7C015200u;
        core_append_str(log, pos, cap, " rst=");
        core_append_hex8(log, pos, cap, rst_fl);
        core_append_str(log, pos, cap, " fpc=");
        core_append_hex8(log, pos, cap, flt_pc);
    }
#endif
    core_append_str(log, pos, cap, "\n");
}

static void core_deferred_diag_log(void *ctx) {
    (void)ctx;
    S5_LOG_FLUSH();
}

__attribute__((section(".text.s5_devkit_main")))
int s5_devkit_main(volatile S5BootstrapEnv *env) {
    if (!env || env->magic != S5_DK_ENV_MAGIC || env->abi_major != S5_DK_ABI_MAJOR)
        return -1;

    uint32_t t_entry = s5_sys_tick_ms();
    s_boot_env       = env;
    s_powering_off   = 0u;
    s_pre_poff_done  = 0u;
    s_hk_power_off   = S5_HOOK_INVALID_ID;
    s_hk_pre_poff_a  = S5_HOOK_INVALID_ID;
    s_hk_pre_poff_b  = S5_HOOK_INVALID_ID;
    s_next_power_off  = 0;
    s_next_pre_poff_a = 0;
    s_next_pre_poff_b = 0;

    s5_log_set_enabled(0);
    s5_log_set_boot_drive(env->drive_idx);
    s5_log_register_header_cb(core_format_diag_header);

    s5_hook_init();
    s5_heap_init();
    s5_ui_init();
    uint32_t t_kv0 = s5_sys_tick_ms();
    s5_kv_init(env->drive_idx);
    uint32_t ms_kv = s5_sys_tick_ms() - t_kv0;

    /* Preload persisted Global Settings -> Debug Log switch BEFORE early Core/plugin logs */
    s5_log_load_cfg();
    s5_heap_log_init_status();

    S5_LOG_BLOCK({
        volatile S5BootGuard *bg = (volatile S5BootGuard *)(uintptr_t)S5_BOOT_GUARD_ADDR;
        uint32_t boots = (bg->magic == S5_BOOT_GUARD_MAGIC) ? bg->total_boots : 0u;
        char hdr[80];
        uint32_t p = 0u;
        s5_fmt_str(hdr, &p, sizeof(hdr), "[prof] boot bt=");
        s5_fmt_u32(hdr, &p, sizeof(hdr), boots);
        s5_fmt_str(hdr, &p, sizeof(hdr), " at=");
        s5_fmt_u32(hdr, &p, sizeof(hdr), t_entry);
        s5_fmt_str(hdr, &p, sizeof(hdr), "ms");
        if (env->struct_size >= (uint32_t)(offsetof(S5BootstrapEnv, stage1_ms) + sizeof(env->stage1_ms))) {
            s5_fmt_str(hdr, &p, sizeof(hdr), " s1=");
            s5_fmt_u32(hdr, &p, sizeof(hdr), env->stage1_ms);
            s5_fmt_str(hdr, &p, sizeof(hdr), "ms");
        }
        s5_fmt_str(hdr, &p, sizeof(hdr), " drv=");
        s5_fmt_str(hdr, &p, sizeof(hdr), (env->drive_idx == 0u) ? "A\n" : "B\n");
        s5_log_str(hdr);
    });

    uint32_t t_sub0 = s5_sys_tick_ms();
    s5_photo_init();
    s5_key_init();
    s5_net_init();
    s5_sched_init();
    core_register_services();
    s5_plugin_mgr_init();

    g_core_state.magic = CORE_MAGIC;
    g_core_state.init_count++;

    /* Built-in runtime safety self-checks */
    S5HookId tmp_id = S5_HOOK_INVALID_ID;
    void *tmp_next = 0;
    g_core_state.rc_unsafe_pcrel  = s5_hook_inline(VA_UNSAFE_PCREL_SITE, (void *)dummy_stub, &tmp_id, &tmp_next);
    g_core_state.rc_ch4_firewall  = s5_hook_inline(VA_CH4_PROTECTED,     (void *)dummy_stub, &tmp_id, &tmp_next);
    g_core_state.rc_gate_firewall = s5_hook_inline(VA_SAFE_UPDATER_GATE, (void *)dummy_stub, &tmp_id, &tmp_next);

    uint32_t ms_sub = s5_sys_tick_ms() - t_sub0;

    /* 0. Reserve physical key poll gate (0x06642F5C) as HEAD BEFORE any plugin loads,
     *    preserving ui_hook_phys_poll_gate's naked `add r0, sp, #0x48` invariant! */
    s5_ui_install_phys_gate_hook();

    /* 1. Load plugins explicitly listed in LIST.TXT (Stage 1: on_register) */
    uint32_t t_plg0 = s5_sys_tick_ms();
    g_core_state.plugins_loaded = s5_plugin_mgr_load_list();
    uint32_t ms_plg = s5_sys_tick_ms() - t_plg0;

    /* 2. Finalize UI & batch-restore persisted KV config, then fire Stage 2 (on_config_ready) */
    uint32_t t_cfg0 = s5_sys_tick_ms();
    s5_ui_finalize_boot();
    s5_plugin_notify_config_ready();
    uint32_t ms_cfg = s5_sys_tick_ms() - t_cfg0;

    /* 3. Install DevLink USB-C PTP hook, remaining UI hooks, pre-poff flush & dram_sleep hook */
    uint32_t t_hk0 = s5_sys_tick_ms();
    s5_devlink_init();
    s5_ui_install_hooks();
    (void)s5_hook_bl(VA_POFF_PRE_FLUSH_A, (void *)core_hook_pre_poff_a,
                     &s_hk_pre_poff_a, (void **)&s_next_pre_poff_a);
    (void)s5_hook_bl(VA_POFF_PRE_FLUSH_B, (void *)core_hook_pre_poff_b,
                     &s_hk_pre_poff_b, (void **)&s_next_pre_poff_b);
    (void)s5_hook_inline(VA_POWER_OFF_DRAM_SLEEP, (void *)core_hook_power_off,
                         &s_hk_power_off, (void **)&s_next_power_off);
    uint32_t ms_hk = s5_sys_tick_ms() - t_hk0;

    g_core_state.ui_item_count = g_ui_state.total_item_count;
    g_core_state.ui_page_count = g_ui_state.page_count;
    g_core_state.ui_hud_count  = g_ui_state.hud_count;

    /* Defer unified A:\S5_DK.LOG SD write off the boot critical path onto s5_sched (PRIO_LOW) */
    uint32_t t_log0 = s5_sys_tick_ms();
    if (S5_LOG_ENABLED()) {
        if (s5_sched_post_deferred(0u, S5_SCHED_PRIO_LOW, core_deferred_diag_log, 0) != S5_OK)
            S5_LOG_FLUSH();
    }
    uint32_t ms_log = s5_sys_tick_ms() - t_log0;
    uint32_t ms_tot = s5_sys_tick_ms() - t_entry;

    S5_LOG_BLOCK({
        char line[112];
        uint32_t p = 0u;
        s5_fmt_str(line, &p, sizeof(line), "[prof] core kv=");
        s5_fmt_u32(line, &p, sizeof(line), ms_kv);
        s5_fmt_str(line, &p, sizeof(line), " sub=");
        s5_fmt_u32(line, &p, sizeof(line), ms_sub);
        s5_fmt_str(line, &p, sizeof(line), " plg=");
        s5_fmt_u32(line, &p, sizeof(line), ms_plg);
        s5_fmt_str(line, &p, sizeof(line), " cfg=");
        s5_fmt_u32(line, &p, sizeof(line), ms_cfg);
        s5_fmt_str(line, &p, sizeof(line), " hk=");
        s5_fmt_u32(line, &p, sizeof(line), ms_hk);
        s5_fmt_str(line, &p, sizeof(line), " log=");
        s5_fmt_u32(line, &p, sizeof(line), ms_log);
        s5_fmt_str(line, &p, sizeof(line), " tot=");
        s5_fmt_u32(line, &p, sizeof(line), ms_tot);
        s5_fmt_str(line, &p, sizeof(line), "ms\n");
        s5_log_str(line);
    });

    S5_LOG("[core_v3+ui] ready\n");
    return 0;
}
