#ifndef S5_COMMON_LV_LUT_H
#define S5_COMMON_LV_LUT_H

/* ============================================================================
 * Panasonic Lumix DC-S5 (MC801 V2.9) Live View 9^3 Hardware LUT & Playback AVIO SDK
 * Header-only, freestanding, Zero-libc, -mno-unaligned-access safe.
 * Compiles cleanly for both ARMv7-A (.s5p plugins) and host tests (-DS5_HOST_TEST).
 *
 * Verified DC-S5 V2.9 (03_program.bin) Live View / Playback LUT Pipeline:
 *   1. Changing ANY camera parameter (ISO, shutter, aperture, WB, style, mode dial)
 *      calls 0x0645CED6 -> 0x0645A9B2, overwriting runtime 0x08CC576A/B/C from NVRAM
 *      (default 0) and invoking 0x064526BA -> 0x066AE6EC (lv_lut_update_all).
 *   2. Hooking ONLY the three BL callsites inside 0x066AE6EC (NEVER global inline
 *      hook_inline(0x066A07F4) which pollutes Playback/metering/ISO!):
 *        - 0x066AE702: BL 0x066A2034 (is_hlg_style)  -> HLG bypass when enabled
 *        - 0x066AE7C4: BL 0x066A07F4 (is_vlog_style) -> non-V-Log style entry
 *        - 0x066AE7DC: BL 0x066AE6BC (lv_lut_apply)  -> ISO/param survival + Playback guard
 *   3. Suppression guard ([0x08AA45B5] != 0 read by 0x066B40B6):
 *      Defers dirty pushes and disables via pending_dirty / pending_disable without
 *      leaving ADDR_LUT_FORCE_DIRTY stuck at 1.
 *   4. Playback / Auto Review HOLD ([0x08AA0CA7] == 2):
 *      ALWAYS restores stock Slot 1 pointer and suppresses AVIO V-Log View Assist
 *      (0, 0, 0) while the plugin is baking JPEGs, preventing V-Log Playback double-LUT
 *      and eliminating AVIO 3D-LUT ON<->OFF thrashing during Playback zoom!
 *   5. Disable safety:
 *      NEVER pre-zero ADDR_LCD_VA_TYPE / ADDR_HDMI_VA_TYPE before lv_lut_apply(0,0,0),
 *      otherwise avio_plane_log_change (0x067BE050) early-returns leaving LUT active.
 * ============================================================================ */

#include <stdint.h>
#include "s5_plugin_abi.h"

#define S5_VA_LV_HLG_GATE_CALL    0x066AE702u /* BL 0x066A2034 inside 0x066AE6EC */
#define S5_VA_LV_STYLE_GATE_CALL  0x066AE7C4u /* BL 0x066A07F4 inside 0x066AE6EC */
#define S5_VA_LV_LUT_APPLY_CALL   0x066AE7DCu /* BL 0x066AE6BC inside 0x066AE6EC */
#define S5_FN_LV_LUT_APPLY        0x066AE6BDu /* Thumb |1 */
/* lv_lut_apply(slot,0,0) is a NO-OP: with lcd_en==0 it simply skips the LCD branch (and the
 * same for HDMI). The only way to actually switch the plane 3D-LUT off is to call the two
 * plane setters directly with enable=0 - that is what makes the next enable re-fetch Slot 1. */
#define S5_FN_LV_LCD_SET         0x066AE541u /* Thumb |1 -> 0x066AE540 (enable, slot) LCD  plane 3D-LUT setter */
#define S5_FN_LV_HDMI_SET        0x066AE4FFu /* Thumb |1 -> 0x066AE4FE (enable, slot) HDMI plane 3D-LUT setter */

#define S5_VA_LV_PHOTO_STYLE      0x08CC1864u
#define S5_VA_LV_SLOT_PTRS        0x08A9D47Cu /* uint32_t[8]: Slot 1..4 0xBEEF pointers */
#define S5_VA_LV_FORCE_DIRTY      0x08A9D471u /* uint8_t[2]:  LCD/HDMI force-push flags */
#define S5_VA_LV_DISP_MODE        0x08AA0CA7u /* 2 = Playback/Auto Review, !=2 = Live View */
#define S5_VA_LV_LCD_DIRTY        0x08AA0CB6u
#define S5_VA_LV_HDMI_DIRTY       0x08AA0CB9u
#define S5_VA_LV_SUPPRESS         0x08AA45B5u /* !=0 -> 0x066B40B6 skips AVIO_ViewAssistSet */
#define S5_VA_LV_LCD_VA_TYPE      0x08BDC310u
#define S5_VA_LV_HDMI_VA_TYPE     0x08BDC314u

#define S5_LV_BEEF9_WORDS         1472u
#define S5_LV_BEEF9_BYTES         (S5_LV_BEEF9_WORDS * 2u) /* 2,944 B (32B aligned) */

typedef int  (*s5_lv_style_fn)(uint32_t style);
typedef void (*s5_lv_apply_fn)(uint32_t slot, uint32_t lcd_en, uint32_t hdmi_en);
typedef void (*s5_lv_plane_fn)(uint32_t enable, uint32_t slot);

#ifdef S5_HOST_TEST
/* Optional mock hardware register block for Gate 2 host-native state-machine tests */
typedef struct {
    uint32_t       slot_ptrs[8];
    uint8_t        force_dirty[2];
    uint8_t        disp_mode;
    uint8_t        lcd_dirty;
    uint8_t        hdmi_dirty;
    uint8_t        suppress;
    uint8_t        photo_style;
    uint32_t       plane_set_calls;   /* how many times the plane setters were called */
    s5_lv_apply_fn direct_apply_fn;
} S5LvMockHw;
#endif

typedef struct {
    const S5CoreApi *api;
    const uint16_t  *beef_buf;       /* 32B-aligned active 0xBEEF 9^3 table (1472 x u16) */
    uint32_t         beef_addr;      /* 32-bit target address (or mock tag in S5_HOST_TEST) */
    uint32_t         saved_slot1;
    uint32_t         apply_hits;
    uint32_t         defer_hits;
    uint32_t         plane_off_hits; /* real plane 3D-LUT OFF calls (re-fetch trigger) */
    uint8_t          applied;        /* 1 while plugin owns hardware Slot 1 */
    uint8_t          pending_dirty;  /* 1 when new beef table awaits suppression clear */
    uint8_t          pending_disable;/* 1 when deferred disable awaits suppression clear */
    uint8_t          boot_sync;      /* 1 until first Live View 0x066AE6EC confirms HW sync */
#ifdef S5_HOST_TEST
    S5LvMockHw      *mock_hw;
#endif
} S5LvLutState;

static inline void s5_lv_lut_init(S5LvLutState *st, const S5CoreApi *api,
                                  const uint16_t *beef_buf) {
    if (!st) return;
    st->api             = api;
    st->beef_buf        = beef_buf;
    st->beef_addr       = (uint32_t)(uintptr_t)beef_buf;
    st->saved_slot1     = 0u;
    st->apply_hits      = 0u;
    st->defer_hits      = 0u;
    st->plane_off_hits  = 0u;
    st->applied         = 0u;
    st->pending_dirty   = 0u;
    st->pending_disable = 0u;
    st->boot_sync       = 1u;
#ifdef S5_HOST_TEST
    st->mock_hw         = 0;
#endif
}

static inline int s5_lv_lut_beef_valid(const S5LvLutState *st) {
    return st && st->beef_buf && st->beef_buf[0] == 0xBEEFu && st->beef_buf[1] == 1u;
}

static inline uint8_t s5_lv_read_disp_mode(const S5LvLutState *st) {
#ifdef S5_HOST_TEST
    return (st && st->mock_hw) ? st->mock_hw->disp_mode : 0u;
#else
    (void)st;
    return *(const volatile uint8_t *)(uintptr_t)S5_VA_LV_DISP_MODE;
#endif
}

static inline uint8_t s5_lv_read_suppress(const S5LvLutState *st) {
#ifdef S5_HOST_TEST
    return (st && st->mock_hw) ? st->mock_hw->suppress : 0u;
#else
    (void)st;
    return *(const volatile uint8_t *)(uintptr_t)S5_VA_LV_SUPPRESS;
#endif
}

static inline uint8_t s5_lv_read_photo_style(const S5LvLutState *st) {
#ifdef S5_HOST_TEST
    return (st && st->mock_hw) ? st->mock_hw->photo_style : 0u;
#else
    (void)st;
    return *(const volatile uint8_t *)(uintptr_t)S5_VA_LV_PHOTO_STYLE;
#endif
}

static inline volatile uint32_t *s5_lv_slot_ptrs(S5LvLutState *st) {
#ifdef S5_HOST_TEST
    return (st && st->mock_hw) ? st->mock_hw->slot_ptrs : 0;
#else
    (void)st;
    return (volatile uint32_t *)(uintptr_t)S5_VA_LV_SLOT_PTRS;
#endif
}

static inline void s5_lv_mark_dirty_only(S5LvLutState *st) {
#ifdef S5_HOST_TEST
    if (st && st->mock_hw) {
        st->mock_hw->lcd_dirty  = 1u;
        st->mock_hw->hdmi_dirty = 1u;
    }
#else
    (void)st;
    *(volatile uint8_t *)(uintptr_t)S5_VA_LV_LCD_DIRTY  = 1u;
    *(volatile uint8_t *)(uintptr_t)S5_VA_LV_HDMI_DIRTY = 1u;
#endif
}

static inline void s5_lv_lut_mark_force_dirty(S5LvLutState *st) {
#ifdef S5_HOST_TEST
    if (st && st->mock_hw) {
        st->mock_hw->force_dirty[0] = 1u;
        st->mock_hw->force_dirty[1] = 1u;
        st->mock_hw->lcd_dirty      = 1u;
        st->mock_hw->hdmi_dirty     = 1u;
    }
#else
    (void)st;
    volatile uint8_t *dirty = (volatile uint8_t *)(uintptr_t)S5_VA_LV_FORCE_DIRTY;
    dirty[0] = 1u;
    dirty[1] = 1u;
    *(volatile uint8_t *)(uintptr_t)S5_VA_LV_LCD_DIRTY  = 1u;
    *(volatile uint8_t *)(uintptr_t)S5_VA_LV_HDMI_DIRTY = 1u;
#endif
}

static inline void s5_lv_lut_bind_slot1(S5LvLutState *st) {
    if (!st || !st->beef_buf) return;
    volatile uint32_t *slot_ptrs = s5_lv_slot_ptrs(st);
    if (!slot_ptrs) return;
    if (st->api && st->api->dcache_clean)
        st->api->dcache_clean(st->beef_addr, S5_LV_BEEF9_BYTES);
    if (slot_ptrs[1] != st->beef_addr && slot_ptrs[1] != 0u)
        st->saved_slot1 = slot_ptrs[1];
    slot_ptrs[1] = st->beef_addr;
}

static inline void s5_lv_lut_restore_slot1(S5LvLutState *st) {
    if (!st) return;
    volatile uint32_t *slot_ptrs = s5_lv_slot_ptrs(st);
    if (!slot_ptrs) return;
    if (slot_ptrs[1] == st->beef_addr && st->saved_slot1 != 0u)
        slot_ptrs[1] = st->saved_slot1;
}

static inline void s5_lv_call_fw_apply(S5LvLutState *st, uint32_t slot,
                                       uint32_t lcd_en, uint32_t hdmi_en) {
#ifdef S5_HOST_TEST
    if (st && st->mock_hw && st->mock_hw->direct_apply_fn)
        st->mock_hw->direct_apply_fn(slot, lcd_en, hdmi_en);
#else
    (void)st;
    ((s5_lv_apply_fn)(uintptr_t)S5_FN_LV_LUT_APPLY)(slot, lcd_en, hdmi_en);
#endif
}

/* Switch both planes' 3D-LUT to enable=0/1 for the given slot. Needed because
 * lv_lut_apply(slot,0,0) never reaches the plane setters at all. */
static inline void s5_lv_call_plane_set(S5LvLutState *st, uint32_t enable, uint32_t slot) {
    if (st && enable == 0u) st->plane_off_hits++;
#ifdef S5_HOST_TEST
    (void)slot;
    if (st && st->mock_hw) st->mock_hw->plane_set_calls++;
#else
    (void)st;
    ((s5_lv_plane_fn)(uintptr_t)S5_FN_LV_LCD_SET)(enable, slot);
    ((s5_lv_plane_fn)(uintptr_t)S5_FN_LV_HDMI_SET)(enable, slot);
#endif
}

/* Synchronize hardware Live View 9^3 LUT state immediately (called from UI toggles / deinit).
 * want_enable: caller evaluated (enabled && lv_sync && beef_ready && beef_valid && style_matches). */
static inline void s5_lv_lut_sync(S5LvLutState *st, int want_enable) {
    if (!st) return;
    volatile uint32_t *slot_ptrs = s5_lv_slot_ptrs(st);
    uint8_t disp_mode  = s5_lv_read_disp_mode(st);
    uint8_t suppressed = s5_lv_read_suppress(st);

    if (!want_enable || !s5_lv_lut_beef_valid(st)) {
        int was_active = (st->applied != 0u) ||
                         (slot_ptrs && slot_ptrs[1] == st->beef_addr) ||
                         (st->pending_disable != 0u);
        s5_lv_lut_restore_slot1(st);
        st->applied       = 0u;
        st->pending_dirty = 0u;
        if (was_active) {
            if (disp_mode != 2u && suppressed == 0u) {
                st->pending_disable = 0u;
                s5_lv_lut_mark_force_dirty(st);
                s5_lv_call_fw_apply(st, 0u, 0u, 0u);
            } else {
                st->pending_disable = 1u;
                s5_lv_mark_dirty_only(st);
                st->defer_hits++;
            }
        }
        return;
    }

    st->pending_disable = 0u;
    if ((st->pending_dirty || st->boot_sync) && disp_mode != 2u && suppressed == 0u) {
        /* Table content changed (or this is the first push after boot): switch the plane 3D-LUT
         * OFF for real before re-binding. Only a real OFF makes the following enable re-fetch
         * Slot 1 - which is why "one photo" (playback turns the LUT off) always cured the yellow
         * shadows while a bare apply(1,1,1) never did. Never pre-zero the VA_TYPE registers. */
        s5_lv_call_plane_set(st, 0u, 1u);
    }
    s5_lv_lut_bind_slot1(st);
    st->applied = 1u;

    if (disp_mode != 2u && suppressed == 0u) {
        s5_lv_lut_mark_force_dirty(st);
        st->pending_dirty = 0u;
        s5_lv_call_fw_apply(st, 1u, 1u, 1u);
    } else {
        st->pending_dirty = 1u;
        s5_lv_mark_dirty_only(st);
        st->defer_hits++;
    }
}

/* Hook handler for 0x066AE702 (BL 0x066A2034 is_hlg_style inside 0x066AE6EC) */
static inline int s5_lv_lut_on_hlg_gate(S5LvLutState *st, uint32_t style,
                                        int want_enable, s5_lv_style_fn next_hlg) {
    if (want_enable && s5_lv_lut_beef_valid(st))
        return 0;
    if (st && st->pending_disable &&
        s5_lv_read_disp_mode(st) != 2u &&
        s5_lv_read_suppress(st) == 0u) {
        s5_lv_lut_restore_slot1(st);
        s5_lv_lut_mark_force_dirty(st);
        st->pending_disable = 0u;
    }
    return next_hlg ? next_hlg(style) : 0;
}

/* Hook handler for 0x066AE7C4 (BL 0x066A07F4 is_vlog_style inside 0x066AE6EC) */
static inline int s5_lv_lut_on_style_gate(S5LvLutState *st, uint32_t style,
                                          int want_enable, s5_lv_style_fn next_style) {
    if (want_enable && s5_lv_lut_beef_valid(st))
        return 1;
    if (st && st->pending_disable &&
        s5_lv_read_disp_mode(st) != 2u &&
        s5_lv_read_suppress(st) == 0u) {
        s5_lv_lut_restore_slot1(st);
        s5_lv_lut_mark_force_dirty(st);
        st->pending_disable = 0u;
    }
    return next_style ? next_style(style) : 0;
}

/* Hook handler for 0x066AE7DC (sole BL 0x066AE6BC lv_lut_apply callsite inside 0x066AE6EC).
 *   - Live View (disp_mode != 2): survives ISO/param resets without touching NVRAM.
 *   - Playback / Auto Review HOLD (disp_mode == 2): ALWAYS restores stock Slot 1 and
 *     suppresses AVIO V-Log View Assist when suppress_playback_va != 0 (eliminates
 *     V-Log Playback double-LUT & zoom AVIO 3D-LUT ON<->OFF thrashing!). */
static inline void s5_lv_lut_on_apply(S5LvLutState *st,
                                      uint32_t slot, uint32_t lcd_en, uint32_t hdmi_en,
                                      int want_lv_enable, int suppress_playback_va,
                                      s5_lv_apply_fn next_apply) {
    uint8_t disp_mode = s5_lv_read_disp_mode(st);
    if (disp_mode != 2u) {
        if (st && want_lv_enable && s5_lv_lut_beef_valid(st)) {
            if ((st->pending_dirty || st->boot_sync) && s5_lv_read_suppress(st) == 0u) {
                /* Same real OFF as in s5_lv_lut_sync(), before the re-bind. */
                s5_lv_call_plane_set(st, 0u, 1u);
            }
            s5_lv_lut_bind_slot1(st);
            if (s5_lv_read_suppress(st) == 0u) {
                if (st->pending_dirty || st->boot_sync) {
                    s5_lv_lut_mark_force_dirty(st);
                    st->pending_dirty = 0u;
                    st->boot_sync     = 0u;
                }
            } else {
                st->pending_dirty = 1u;
                st->defer_hits++;
            }
            st->pending_disable = 0u;
            st->applied         = 1u;
            st->apply_hits++;
            if (next_apply)
                next_apply(1u, 1u, 1u);
            return;
        }
        if (st) {
            s5_lv_lut_restore_slot1(st);
            st->applied = 0u;
            if (st->pending_disable && s5_lv_read_suppress(st) == 0u) {
                s5_lv_lut_mark_force_dirty(st);
                st->pending_disable = 0u;
            }
        }
        if (next_apply)
            next_apply(slot, lcd_en, hdmi_en);
        return;
    }

    if (st) {
        if (st->applied)
            st->pending_dirty = 1u;
        s5_lv_lut_restore_slot1(st);
        st->applied = 0u;
    }
    if (suppress_playback_va && (lcd_en != 0u || hdmi_en != 0u)) {
        if (next_apply)
            next_apply(0u, 0u, 0u);
        return;
    }
    if (next_apply)
        next_apply(slot, lcd_en, hdmi_en);
}

#endif /* S5_COMMON_LV_LUT_H */
