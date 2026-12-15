/*
 * mfasst.c — 半按快门自动开启放大辅助对焦（配合手动镜头精细对焦）v9
 *
 * 行为（v3 起未变，实机已验证）：
 *   1) 半按快门（S1 按下）→ 相机照常测光/防抖（插件绝不吞半按）
 *      → 延时后向相机注入一次「摇杆中键」按下 → 相机进入自己的 MF 放大辅助
 *   2) 松开半按 / 全按快门 → 插件什么都不注入，退出放大完全交给相机自己
 *      插件只把内部记账归零，并作废还在排队的注入任务
 *
 * v9 相对 v8 的改动（v8 上机日志 + 固件复核的结论 → 修根因）：
 *   A) 门控数据源：锁存包拨杆字段 → 相机内部对焦模式 [0x08CC84D8+0xA]。
 *      v8 日志实证：菜单打开时锁存包的 bits[17:15] 不刷新（5 次标定读到的全是 0），
 *      相机在菜单里也不处理拨杆变化（内部模式同样停在旧值）。所以菜单里标定在原理上
 *      就不可行，且「菜单里拨过拨杆」之后锁存值与相机真实模式都不更新。
 *      内部对焦模式由固件 0x66AD8A0 在拨杆变化事件里写入，是相机的真实状态：
 *        拨杆码值 0 → 内部 0（默认档，实测为 AF-S）
 *        拨杆码值 1 → 内部 1（本机 MF：v7 标定值 1 + 12 次注入实证）
 *        拨杆码值 3 → 内部 2 + 置 [0x08AA0C90+0x2F] 标志（中间档 = AF-C）
 *      由日志的相邻关系（1—3、3—0）可知 3 是中间档，对应机身 S/C/MF 环上的 C。
 *   B) 标定改为**拍摄态捕获**：菜单点「标定」只是挂起，退出菜单后把拨杆拨到 MF
 *      再半按一次，插件在这次半按里读内部对焦模式并保存（这次不注入）。
 *   C) 半按检测新增**轮询锁存包**：20ms 定时器读 bank B0 held bit8（S1），上升沿即触发。
 *      v8 日志里翻转屏/自拍角度**没有任何半按事件**，而相机手动按摇杆中键能放大，
 *      最可能是自拍角度下按键事件没送到插件钩子。轮询不依赖事件投递。
 *      钩子与轮询双路径，用 200ms 去重窗口避免同一次半按注入两次。
 *   D) 屏幕门控放宽到只挡「回放 / UI 忙 / 菜单与 Luminol 面板」，不再按 screen_id
 *      白名单判定 —— 翻转屏与自拍角度一律放行（v8 日志 scr=0，门控从未拦过，
 *      失效原因不在门控；放宽是为了排除未知 screen_id 造成的误拦）。
 *   E) 面板精简：去掉屏幕状态 / 屏幕范围 / 最近事件 / 触发延时 / 注入保持
 *      （延时常量固定 60ms，保持 60ms）；新增「对焦档位」只读项，直接显示
 *      内部模式 / 拨杆码值 / 标志位 / 当前 MF 值，拨到哪一档一眼可核对。
 *   F) MF 值改用新的 item_id（27），避免 v8 持久化的「拨杆码值」被当成「内部模式」。
 *
 * 注入实现照抄 DevLink 遥控（sdk/src/s5_key.c 的 key_remote_send）：
 *   读锁存包 0x08CA967C（0x58 B）→ 清掉陈旧边沿与拨盘增量 → 置 held/trig/rel 位
 *   → 调原厂按键处理函数 0x06642D22(0, pkt)。
 *   所有注入都在调度器（uiTSK 心跳）上下文里做，绝不在按键回调里直接调，避免重入。
 *
 * 已知限制：
 *   - 插件读不到相机的放大状态，只能按自己的注入结果记账。
 *   - 相机在菜单打开时**不处理对焦拨杆**，所以拨杆必须在拍摄状态拨（菜单里拨无效），
 *     「对焦档位」只读项也要先拨好再进菜单看。
 */

#include <stddef.h>
#include <stdint.h>
#include "s5_plugin_abi.h"
#include "common/s5_str.h"

#define FOURCC_MFAS          0x5341464Du   /* "MFAS" */

/* ---- V2.90 固件地址 ---- */
#define VA_KEY_MSG_HANDLER   0x06642D22u   /* 原厂按键消息处理（Thumb，调用时 |1） */
#define VA_KEY_LATCHED_PKT   0x08CA967Cu   /* 开关状态锁存结构（包同形，0x58 B） */
#define ADDR_LENS_MOUNTED    0x090C66D4u   /* u8: !=0 = 电子 L 卡口镜头已安装 */
#define KEY_PKT_BYTES        0x58u
#define KEY_PKT_WORDS        (KEY_PKT_BYTES / 4u)
#define KEY_PKT_SW_WORD      (0x30u / 4u)  /* 开关字：bits[17:15] = 对焦模式拨杆（仅诊断） */
#define KEY_PKT_B0_HELD      0u            /* bank B0 held 字下标 */

/* ---- 相机自己的对焦模式状态（固件 0x66AD8A0 写入） ---- */
#define VA_FOCUS_MODE_INT    0x08CC84E2u   /* u8 = [0x08CC84D8+0xA] 内部对焦模式 0/1/2/3 */
#define VA_FOCUS_MF_FLAG     0x08AA0CBFu   /* u8 = [0x08AA0C90+0x2F] 拨杆值 3 时置 1 */
#define VA_SW_NORM           0x08AA0CC0u   /* u8 = [0x08AA0C90+0x30] 归一化拨杆值（映射输入） */

/* ---- 屏幕状态来源（与 Core s5_key_get_screen_state 同源，只读） ---- */
#define VA_GUI_SCREEN_ID     0x08A9288Cu   /* u16: 0x1001 = LiveView */
#define VA_GUI_LV_ACTIVE     0x08A928B4u   /* u32 */
#define VA_GUI_DISP_EN       0x08AA0F96u   /* u8  */
#define VA_GUI_DISP_SUPP     0x08AA0FF8u   /* u32 */
#define VA_UI_MODE_REC       0x08AA1110u   /* u32 */
#define VA_UI_MODE_BUSY      0x08AA1120u   /* u32 */
#define VA_LV_DISP_MODE      0x08AA0CA7u   /* u8: 2 = Playback / Auto Review */
#define GUI_SCREEN_LIVEVIEW  0x1001u

/* ---- 键位 bank/mask ---- */
#define KEYB_B0              0u
#define KEYB_B2              2u
#define MASK_S1_HALF         0x00000100u   /* 半按快门（bank B0 held/trig/rel bit8） */
#define MASK_JOY_CENTER      0x00000010u   /* 摇杆中键（bank B2） */

/* ---- 默认值与边界 ---- */
#define MF_DEF_DELAY_MS      60            /* S1 按下到注入拨杆的延时 */
#define MF_DEF_HOLD_MS       60            /* 注入按键的保持时长 */
#define MF_POLL_MS           20u           /* 轮询锁存包 S1 的周期（uiTSK ~100Hz） */

/* ---- 状态机 ---- */
#define MF_IDLE              0
#define MF_PENDING_ON        1
#define MF_ON                2

/* ---- 触发来源 ---- */
#define MF_SRC_HOOK          0u
#define MF_SRC_POLL          1u

/* ---- 诊断日志 ---- */
#define MF_LOG_N             64u
#define MF_DUMP_BYTES        16384u
#define MF_DUMP_MAX_FILE     40960u       /* 追加超过这个大小就整文件重写 */
#define MF_KIND_PRESS        0u
#define MF_KIND_SWITCH       1u
#define MF_KIND_LEARN        2u
#define MF_KIND_STATE        3u
#define MF_RES_INJECT        0u
#define MF_RES_SCREEN        1u
#define MF_RES_MODE          2u           /* 对焦模式门控拦下 */
#define MF_RES_LENS          3u
#define MF_RES_DISABLED      4u
#define MF_RES_REVAL         5u           /* 注入前复核没过 */
#define MF_RES_SWITCH        0xFEu
#define MF_RES_LEARN         0xFDu
#define MF_RES_STATE         0xFCu

static const S5CoreApi *s_api = 0;
static S5CoreApi        s_api_store;
static S5KeyHandle      s_hook_s1 = S5_KEY_INVALID_HANDLE;
static S5KeyHandle      s_hook_s2 = S5_KEY_INVALID_HANDLE;
static S5KeyHandle      s_hook_sw = S5_KEY_INVALID_HANDLE;
static S5SchedHandle    s_hb      = S5_SCHED_INVALID_HANDLE;
static S5UiHandle       s_tab     = S5_UI_INVALID_HANDLE;
static volatile int     s_deinit  = 0;

/* 面板设置（PERSIST 控件由 Core 负责落盘；初值放在 .data，Core 回放 KV 时会覆盖） */
static int32_t s_enabled  = 0;

static volatile int32_t  s_state = MF_IDLE;
static volatile uint32_t s_gen   = 0u;   /* 每次状态变化 +1，作废排队中的过期任务 */
static uint32_t s_on_count     = 0u;
static uint32_t s_skip_count   = 0u;   /* 因门控被拦下的半按次数 */
static uint32_t s_skip_screen  = 0u;   /*   其中：屏幕拦下 */
static uint32_t s_skip_lens    = 0u;   /*   其中：自动镜头拦下 */
static uint32_t s_skip_reval   = 0u;   /*   其中：注入前复核拦下 */
static uint32_t s_hook_trig    = 0u;   /* 钩子触发的半按次数 */
static uint32_t s_poll_trig    = 0u;   /* 轮询触发的半按次数 */
static uint32_t s_dup_count    = 0u;   /* 去重丢弃的次数 */
static uint32_t s_sw_events    = 0u;   /* 收到的开关变化事件数 */
static uint32_t s_state_events = 0u;   /* 状态变化记录条数 */
static uint32_t s_inj_count    = 0u;   /* 实际发出的注入次数 */
static uint32_t s_dump_seq     = 0u;   /* 第几次写诊断日志 */
static int      s_trig_done    = 0;    /* 本次半按已经触发过（钩子/轮询共用） */
static uint32_t s_s1_prev      = 0u;   /* 上一次轮询到的 S1 held 位 */
static int      s_s1_armed     = 0;    /* 采到过 0 之后才允许判上升沿 */

/* 事件遥测（仅用于诊断显示，不参与门控） */
static uint32_t s_ev_focus = 0u;
static uint32_t s_ev_fn    = 0u;
static uint32_t s_now_ms   = 0u;   /* 最近一次调度器心跳时间 */

/* 开关变化检测（用于写日志：只有开关字真的变了才记一条，拨盘增量不算） */
static uint32_t s_last_sw  = 0xFFFFFFFFu;
static uint32_t s_last_b34 = 0xFFFFFFFFu;
static uint32_t s_last_b3d = 0xFFFFFFFFu;

/* 状态变化检测（心跳里比对，变了就记一条） */
static uint32_t s_sig_a = 0u;
static uint32_t s_sig_b = 0u;
static int      s_sig_valid = 0;

typedef void (*mf_key_msg_fn)(uint32_t arg, void *pkt);

typedef struct {
    uint16_t sid;
    uint32_t rec, busy, lv, sup;
    uint8_t  en, dm;
} mf_scr_t;

typedef struct {
    uint32_t t_ms;
    uint8_t  kind, res, evf, evn;
    uint16_t sid;          /* 实时 RAM：屏幕 ID */
    uint8_t  dm, en;       /* 实时 RAM：disp_mode / 显示使能 */
    uint32_t scope;        /* 实时 RAM：Core 作用域分类 */
    uint32_t rec, busy, lv, sup;
    uint32_t sw;           /* 实时锁存包开关字 */
    uint32_t b34;
    uint8_t  b3a, b3d;
    uint16_t ev_sid;       /* 事件快照：screen_id */
    uint8_t  ev_dm;        /* 事件快照：disp_mode */
    uint8_t  ev_mask;      /* 事件快照：screen_mask 低 8 位 */
    uint8_t  gfv;          /* 锁存包 bits[17:15]（仅诊断） */
    uint8_t  imode;        /* [0x08CC84D8+0xA] 内部对焦模式（门控实际取值） */
    uint8_t  iflag;        /* [0x08AA0C90+0x2F] 标志 */
    uint8_t  fv30;         /* [0x08AA0C90+0x30] 归一化拨杆值 */
    uint8_t  lens;         /* 自动镜头标志 */
    uint8_t  src;          /* 触发来源：0=钩子 1=轮询 */
    uint8_t  s1b;          /* 触发时锁存包 S1 held 位 */
    uint8_t  pad;
} mf_rec_t;

static mf_rec_t  s_log[MF_LOG_N];
static uint32_t  s_log_i = 0u;
static uint32_t  s_log_n = 0u;
static char      s_dump[MF_DUMP_BYTES];

/* --------------------------------------------------------------------------
 * 机身状态读取（纯只读，不改固件状态）
 * ------------------------------------------------------------------------ */
static uint8_t mf_rd8(uint32_t va) {
    return *(const volatile uint8_t *)(uintptr_t)va;
}

static int mf_lens_attached(void) {
    return *(const volatile uint8_t *)(uintptr_t)ADDR_LENS_MOUNTED != 0u;
}

static uint32_t mf_pkt_word(uint32_t idx) {
    const volatile uint32_t *pkt = (const volatile uint32_t *)(uintptr_t)VA_KEY_LATCHED_PKT;
    return pkt[idx];
}

static uint32_t mf_sw_word(void) {
    return mf_pkt_word(KEY_PKT_SW_WORD);
}

static uint32_t mf_b34_word(void) {
    return mf_pkt_word(0x34u / 4u);
}

static uint32_t mf_pkt_byte(uint32_t off) {
    const volatile uint8_t *pb = (const volatile uint8_t *)(uintptr_t)VA_KEY_LATCHED_PKT;
    return pb[off];
}

/* 锁存包 bits[17:15]：对焦模式拨杆（菜单里不刷新，仅作诊断） */
static uint32_t mf_lever_value(void) {
    return (mf_sw_word() >> 15) & 0x07u;
}

/* 轮询用：半按快门当前是否按住（bank B0 held bit8） */
static uint32_t mf_s1_held(void) {
    return (mf_pkt_word(KEY_PKT_B0_HELD) & MASK_S1_HALF) ? 1u : 0u;
}

static void mf_read_scr(mf_scr_t *o) {
    o->sid  = *(const volatile uint16_t *)(uintptr_t)VA_GUI_SCREEN_ID;
    o->rec  = *(const volatile uint32_t *)(uintptr_t)VA_UI_MODE_REC;
    o->busy = *(const volatile uint32_t *)(uintptr_t)VA_UI_MODE_BUSY;
    o->lv   = *(const volatile uint32_t *)(uintptr_t)VA_GUI_LV_ACTIVE;
    o->en   = *(const volatile uint8_t  *)(uintptr_t)VA_GUI_DISP_EN;
    o->sup  = *(const volatile uint32_t *)(uintptr_t)VA_GUI_DISP_SUPP;
    o->dm   = *(const volatile uint8_t  *)(uintptr_t)VA_LV_DISP_MODE;
}

/* 与 Core s5_key_get_screen_state 同一套判定（仅诊断显示用） */
static uint32_t mf_scr_scope(const mf_scr_t *s) {
    if (s->dm != 2u && s->sid == GUI_SCREEN_LIVEVIEW && s->busy == 0u &&
        s->rec == 1u && s->lv == 1u && s->en != 0u && s->sup == 0u)
        return S5_KEY_SCOPE_LIVEVIEW;
    if (s->dm == 2u || s->rec == 2u || (s->sid & 0xF000u) == 0x3000u || s->sid == 0x5004u)
        return S5_KEY_SCOPE_PLAYBACK;
    if ((s->sid & 0xF000u) == 0x7000u || s->busy != 0u)
        return S5_KEY_SCOPE_MENU;
    return S5_KEY_SCOPE_OTHER;
}

/* v9 屏幕门控：只挡回放 / UI 忙 / 菜单与 Luminol 面板。
 * 不再按 screen_id 白名单判定，翻转屏与自拍角度一律放行。 */
static int mf_screen_ok(void) {
    mf_scr_t s;
    mf_read_scr(&s);
    if (s.dm == 2u) return 0;                           /* 回放 / 自动回看 */
    if (s.busy != 0u) return 0;                         /* UI 正在切换 */
    if (s.sid == 0x0000u || s.sid == 0x0001u) return 0; /* 菜单 / Luminol 面板 */
    return 1;
}

/* v9 门控：手动镜头 + 相机内部对焦模式 == MF 值 */

/* 心跳用的状态签名：屏幕 + 拨杆 + 内部对焦模式 + 镜头 */
static void mf_state_sig(uint32_t *a, uint32_t *b) {
    mf_scr_t s;
    uint32_t w;
    mf_read_scr(&s);
    w = mf_sw_word();
    *a = (uint32_t)s.sid
       | ((uint32_t)s.dm << 16)
       | ((uint32_t)(s.en & 0x01u) << 20)
       | (((w >> 15) & 0x07u) << 21)
       | ((uint32_t)(mf_rd8(VA_FOCUS_MODE_INT) & 0x07u) << 24)
       | ((uint32_t)(mf_rd8(VA_FOCUS_MF_FLAG) & 0x01u) << 27)
       | ((uint32_t)(mf_lens_attached() ? 1u : 0u) << 28);
    *b = (s.rec & 0x0Fu) | ((s.busy & 0x0Fu) << 4)
       | ((s.lv & 0x0Fu) << 8) | ((s.sup & 0x0Fu) << 12);
}

/* --------------------------------------------------------------------------
 * 诊断日志
 * ------------------------------------------------------------------------ */
static void mf_log_add(uint32_t kind, uint32_t res, const S5KeyEvent *ev, uint32_t src) {
    mf_rec_t *r = &s_log[s_log_i];
    mf_scr_t s;
    uint32_t w;

    mf_read_scr(&s);
    w = mf_sw_word();
    r->t_ms  = s_now_ms;
    r->kind  = (uint8_t)kind;
    r->res   = (uint8_t)res;
    r->evf   = (uint8_t)(ev ? ev->focus_lever : s_ev_focus);
    r->evn   = (uint8_t)(ev ? ev->fn_lever : s_ev_fn);
    r->sid   = s.sid;
    r->dm    = s.dm;
    r->en    = s.en;
    r->scope = mf_scr_scope(&s);
    r->rec   = s.rec;
    r->busy  = s.busy;
    r->lv    = s.lv;
    r->sup   = s.sup;
    r->sw    = w;
    r->b34   = mf_b34_word();
    r->b3a   = (uint8_t)mf_pkt_byte(0x3Au);
    r->b3d   = (uint8_t)mf_pkt_byte(0x3Du);
    r->ev_sid  = ev ? ev->screen_id : 0u;
    r->ev_dm   = ev ? ev->disp_mode : 0u;
    r->ev_mask = ev ? (uint8_t)(ev->screen_mask & 0xFFu) : 0u;
    r->gfv     = (uint8_t)((w >> 15) & 0x07u);
    r->imode   = mf_rd8(VA_FOCUS_MODE_INT);
    r->iflag   = mf_rd8(VA_FOCUS_MF_FLAG);
    r->fv30    = mf_rd8(VA_SW_NORM);
    r->lens    = (uint8_t)(mf_lens_attached() ? 1u : 0u);
    r->src     = (uint8_t)src;
    r->s1b     = (uint8_t)mf_s1_held();
    r->pad     = 0u;

    s_log_i = (s_log_i + 1u) % MF_LOG_N;
    if (s_log_n < MF_LOG_N) s_log_n++;
}

/* --------------------------------------------------------------------------
 * 按键注入：与 sdk/src/s5_key.c: key_remote_send() 相同的包构造方式
 * ------------------------------------------------------------------------ */
static void mf_send_pkt(uint32_t bank, uint32_t mask, int held, int trig, int rel) {
    uint32_t pkt[KEY_PKT_WORDS];
    const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)VA_KEY_LATCHED_PKT;
    uint8_t *pb;
    uint32_t base, i;

    for (i = 0u; i < KEY_PKT_WORDS; ++i)
        pkt[i] = src[i];

    /* 清掉三个 bank 的陈旧边沿（trig/rep/rel）与触摸字，避免把历史按键重新触发一遍 */
    for (i = 0u; i < 3u; ++i) {
        pkt[i * 4u + 1u] = 0u;
        pkt[i * 4u + 2u] = 0u;
        pkt[i * 4u + 3u] = 0u;
    }
    pkt[19] = 0u;

    /* 清掉拨盘增量（本次只注入按键，不动拨盘） */
    pb = (uint8_t *)pkt;
    pb[0x3F] = 0u;
    pb[0x41] = 0u;
    pb[0x42] = 0u;

    base = bank * 4u;
    if (held) pkt[base]      |=  mask;
    else      pkt[base]      &= ~mask;
    if (trig) pkt[base + 1u] |=  mask;
    if (rel)  pkt[base + 3u] |=  mask;

    ((mf_key_msg_fn)(uintptr_t)(VA_KEY_MSG_HANDLER | 1u))(0u, pkt);
}

/* 注入按键的第二拍：松开。永远执行（不做代数校验），避免把按键卡在「按住」状态 */
static void mf_job_release(void *ctx) {
    (void)ctx;
    if (s_deinit) return;
    mf_send_pkt(KEYB_B2, MASK_JOY_CENTER, 0, 0, 1);
}

/* 注入按键的第一拍：按下。代数不符（期间状态又变了）则丢弃 */
static void mf_job_press(void *ctx) {
    uint32_t v = (uint32_t)(uintptr_t)ctx;

    if (s_deinit || !s_api) return;
    if ((v >> 8) != (s_gen & 0x00FFFFFFu)) return;   /* 过期任务 */

    /* 注入前复核：只复核屏幕（与已实机验证在翻转屏可用的注入路径一致） */
    if (!mf_screen_ok()) {
        s_skip_reval++;
        s_state = MF_IDLE;
        mf_log_add(MF_KIND_PRESS, MF_RES_REVAL, 0, MF_SRC_HOOK);
        return;
    }

    if (s_state == MF_PENDING_ON) s_state = MF_ON;
    s_inj_count++;
    mf_send_pkt(KEYB_B2, MASK_JOY_CENTER, 1, 1, 0);

    if (s_api->sched_post_deferred)
        (void)s_api->sched_post_deferred((uint32_t)MF_DEF_HOLD_MS, S5_SCHED_PRIO_HIGH,
                                         mf_job_release, 0);
}

/* 排队一次注入（带当前代数） */
static void mf_post(uint32_t delay_ms) {
    uint32_t v;
    if (s_deinit || !s_api || !s_api->sched_post_deferred) return;
    v = (s_gen & 0x00FFFFFFu) << 8;
    (void)s_api->sched_post_deferred(delay_ms, S5_SCHED_PRIO_HIGH,
                                     mf_job_press, (void *)(uintptr_t)v);
}

/* 记账归零：退出放大完全交给相机，插件不注入任何退出按键 */
static void mf_reset(void) {
    s_gen++;
    s_state = MF_IDLE;
}

/* --------------------------------------------------------------------------
 * 半按触发（钩子与轮询共用）
 * 只改状态 + 排队任务；真正注入在调度器上下文里做。半按一律不吞键。
 * ------------------------------------------------------------------------ */
static void mf_trigger(uint32_t src, const S5KeyEvent *ev) {
    if (s_deinit || !s_api) return;

    /* 去重：钩子与轮询可能命中同一次半按 —— 本次半按只触发一次，
     * 松手（钩子 release 或轮询下降沿）时清零 */
    if (s_trig_done) {
        s_dup_count++;
        return;
    }
    s_trig_done = 1;

    if (src == MF_SRC_HOOK) s_hook_trig++; else s_poll_trig++;

    if (!s_enabled) {
        mf_log_add(MF_KIND_PRESS, MF_RES_DISABLED, ev, src);
        return;
    }

    /* 新一轮半按：先清掉上一轮记账（松手事件可能丢过），相机自己会退放大 */
    mf_reset();

    if (mf_lens_attached()) {
        s_skip_count++;
        s_skip_lens++;
        mf_log_add(MF_KIND_PRESS, MF_RES_LENS, ev, src);
    } else if (!mf_screen_ok()) {
        s_skip_count++;
        s_skip_screen++;
        mf_log_add(MF_KIND_PRESS, MF_RES_SCREEN, ev, src);
    } else {
        s_state = MF_PENDING_ON;
        s_on_count++;
        mf_log_add(MF_KIND_PRESS, MF_RES_INJECT, ev, src);
        mf_post((uint32_t)MF_DEF_DELAY_MS);
    }
}

/* --------------------------------------------------------------------------
 * 按键回调：半按一律 PASS（测光、防抖照常生效）
 * ------------------------------------------------------------------------ */
static int mf_on_key(void *ctx, const S5KeyEvent *ev) {
    (void)ctx;
    if (s_deinit || !s_api || !ev) return S5_KEY_PASS;

    s_ev_focus = ev->focus_lever;
    s_ev_fn    = ev->fn_lever;

    if (ev->key_id == S5_KEY_ID_SHUTTER_HALF) {
        if (ev->ev_flags & S5_KEY_EV_PRESS)
            mf_trigger(MF_SRC_HOOK, ev);
        else if (ev->ev_flags & S5_KEY_EV_RELEASE) {
            s_trig_done = 0;
            if (s_state != MF_IDLE) mf_reset();
        }
        return S5_KEY_PASS;
    }

    if (ev->key_id == S5_KEY_ID_SHUTTER_FULL) {
        /* 全按完全交给相机：实机确认相机会瞬间恢复全画面并拍全图。 */
        if (ev->ev_flags & S5_KEY_EV_PRESS) {
            if (s_state != MF_IDLE) mf_reset();
        }
        return S5_KEY_PASS;
    }

    return S5_KEY_PASS;
}

/* 开关变化事件（拨杆/拨盘）：只有开关字真的变了才记一条诊断，不吞任何键 */
static int mf_on_switch(void *ctx, const S5KeyEvent *ev) {
    uint32_t sw, b34, b3d;
    (void)ctx;
    if (s_deinit || !ev) return S5_KEY_PASS;

    s_ev_focus = ev->focus_lever;
    s_ev_fn    = ev->fn_lever;
    s_sw_events++;

    sw  = mf_sw_word();
    b34 = mf_b34_word();
    b3d = mf_pkt_byte(0x3Du);
    if (sw != s_last_sw || b34 != s_last_b34 || b3d != s_last_b3d) {
        s_last_sw  = sw;
        s_last_b34 = b34;
        s_last_b3d = b3d;
        mf_log_add(MF_KIND_SWITCH, MF_RES_SWITCH, ev, MF_SRC_HOOK);
    }
    return S5_KEY_PASS;
}

/* 调度器心跳（20ms）：轮询锁存包 S1 + 状态变化记录 + 标定完成提示 */
static void mf_heartbeat(void *ctx, uint32_t now_ms) {
    uint32_t a, b, s1;
    (void)ctx;
    s_now_ms = now_ms;

    /* 轮询半按：bank B0 held bit8 上升沿即触发（不依赖按键事件投递） */
    s1 = mf_s1_held();
    if (!s_s1_armed) {
        if (s1 == 0u) s_s1_armed = 1;
        s_s1_prev = s1;
    } else {
        if (s1 != 0u && s_s1_prev == 0u)
            mf_trigger(MF_SRC_POLL, 0);
        else if (s1 == 0u && s_s1_prev != 0u) {
            s_trig_done = 0;
            if (s_state != MF_IDLE) mf_reset();
        }
        s_s1_prev = s1;
    }

    mf_state_sig(&a, &b);
    if (!s_sig_valid) {
        s_sig_a = a;
        s_sig_b = b;
        s_sig_valid = 1;
        return;
    }
    if (a != s_sig_a || b != s_sig_b) {
        s_sig_a = a;
        s_sig_b = b;
        s_state_events++;
        mf_log_add(MF_KIND_STATE, MF_RES_STATE, 0, MF_SRC_HOOK);
    }
}

/* --------------------------------------------------------------------------
 * 面板控件回调
 * ------------------------------------------------------------------------ */
static int32_t mf_ui_get_i32(void *ctx) { return *(int32_t *)ctx; }
static void    mf_ui_set_bool(void *ctx, int32_t v) { *(int32_t *)ctx = v ? 1 : 0; }


static void mf_append_hex(char *buf, uint32_t *pos, uint32_t max_len, uint32_t v, int digits) {
    int i;
    for (i = digits - 1; i >= 0; --i) {
        uint32_t nib = (v >> ((uint32_t)i * 4u)) & 0x0Fu;
        s5_str_append_ch(buf, pos, max_len, (char)(nib < 10u ? ('0' + nib) : ('A' + nib - 10u)));
    }
}

static void mf_append_hex4(char *buf, uint32_t *pos, uint32_t max_len, uint32_t v) {
    mf_append_hex(buf, pos, max_len, v, 4);
}

static void mf_append_hex8(char *buf, uint32_t *pos, uint32_t max_len, uint32_t v) {
    mf_append_hex(buf, pos, max_len, v, 8);
}

static void mf_ui_format_status(void *ctx, char *buf, uint32_t max_len) {
    uint32_t pos = 0u;
    (void)ctx;
    if (!buf || max_len == 0u) return;
    buf[0] = '\0';
    if (!s_enabled) {
        s5_str_append(buf, &pos, max_len, "未启用");
        return;
    }
    s5_str_append(buf, &pos, max_len, (s_state == MF_IDLE) ? "待机" : "放大中");
    s5_str_append(buf, &pos, max_len, " · 屏");
    s5_str_append(buf, &pos, max_len, mf_screen_ok() ? "放行" : "拦截");
    s5_str_append(buf, &pos, max_len, " · 放大 ");
    s5_str_append_u32(buf, &pos, max_len, s_on_count);
    s5_str_append(buf, &pos, max_len, " · 拦 ");
    s5_str_append_u32(buf, &pos, max_len, s_skip_count);
    s5_str_append(buf, &pos, max_len, "(镜");
    s5_str_append_u32(buf, &pos, max_len, s_skip_lens);
    s5_str_append(buf, &pos, max_len, " 屏");
    s5_str_append_u32(buf, &pos, max_len, s_skip_screen);
    s5_str_append(buf, &pos, max_len, " 复");
    s5_str_append_u32(buf, &pos, max_len, s_skip_reval);
    s5_str_append(buf, &pos, max_len, ") · 钩");
    s5_str_append_u32(buf, &pos, max_len, s_hook_trig);
    s5_str_append(buf, &pos, max_len, " 轮");
    s5_str_append_u32(buf, &pos, max_len, s_poll_trig);
    s5_str_append(buf, &pos, max_len, " 注入");
    s5_str_append_u32(buf, &pos, max_len, s_inj_count);
}

static void mf_ui_format_lens(void *ctx, char *buf, uint32_t max_len) {
    uint32_t pos = 0u;
    (void)ctx;
    if (!buf || max_len == 0u) return;
    buf[0] = '\0';
    if (mf_lens_attached())
        s5_str_append(buf, &pos, max_len, "自动镜头 → 插件已停用");
    else
        s5_str_append(buf, &pos, max_len, "手动镜头 ✓");
}

/* 对焦档位：内部对焦模式（门控实际取值）+ 拨杆码值 + 标志 + 当前 MF 值
 * 注意：相机在菜单里不处理拨杆变化，必须先在拍摄状态拨好再进菜单看。 */

/* 标定：只挂起；退出菜单、拨杆拨到 MF 后半按一次，插件在这次半按里捕获内部对焦模式 */

/* 追加写文件（多次记录不互相覆盖）；失败或文件过大时整文件重写 */
static int mf_dump_save(const char *path, const char *buf, uint32_t len) {
    uint32_t fd = 0u;
    uint64_t sz = 0u;
    int rc;

    if (!s_api->file_write_all) return -1;

    if (s_api->file_open && s_api->file_seek && s_api->file_write && s_api->file_close &&
        s_api->file_size64) {
        if (s_api->file_open(path, 1u /* S5_FOPEN_WRITE */, &fd) == 0) {
            int too_big = 0;
            if (s_api->file_size64(fd, &sz) != 0) sz = 0u;
            if (sz > (uint64_t)MF_DUMP_MAX_FILE) too_big = 1;
            if (too_big) {
                s_api->file_close(fd);
            } else {
                (void)s_api->file_seek(fd, 0, 2u /* S5_SEEK_END */);
                rc = s_api->file_write(fd, buf, len);
                s_api->file_close(fd);
                if (rc == 0) return 0;
            }
        }
    }
    return s_api->file_write_all(path, buf, len);
}

/* 把诊断日志追加写到卡上 A:\MFASST.TXT（失败再试 B:\） */
static void mf_ui_action_dump(void *ctx) {
    uint32_t pos = 0u;
    uint32_t i, n;
    int rc;
    mf_scr_t s;
    (void)ctx;
    if (s_deinit || !s_api || !s_api->file_write_all) return;

    s_dump_seq++;
    s_dump[0] = '\0';
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "mfasst v12 diag #");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_dump_seq);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "\r\nenabled=");
    s5_str_append_i32(s_dump, &pos, MF_DUMP_BYTES, s_enabled);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " gate=manual-lens");
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " delay=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)MF_DEF_DELAY_MS);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " hold=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)MF_DEF_HOLD_MS);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " lens=");
    s5_str_append_i32(s_dump, &pos, MF_DUMP_BYTES, mf_lens_attached());
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "\r\ncounters: hook=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_hook_trig);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " poll=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_poll_trig);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " dup=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_dup_count);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sw=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_sw_events);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " on=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_on_count);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " inj=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_inj_count);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " skip=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_skip_count);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " scr=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_skip_screen);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " lens=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_skip_lens);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " rev=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_skip_reval);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " st=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_state_events);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " log=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s_log_n);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "\r\nnow: ");

    mf_read_scr(&s);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "id=");
    mf_append_hex4(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)s.sid);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sc=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, mf_scr_scope(&s));
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " dm=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)s.dm);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " rec=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s.rec);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " busy=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s.busy);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " lv=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s.lv);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " en=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)s.en);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sup=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, s.sup);
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sw=");
    mf_append_hex8(s_dump, &pos, MF_DUMP_BYTES, mf_sw_word());
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " s1b=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, mf_s1_held());
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " gfv=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, mf_lever_value());
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " im=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)mf_rd8(VA_FOCUS_MODE_INT));
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " if=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)mf_rd8(VA_FOCUS_MF_FLAG));
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " fv=");
    s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)mf_rd8(VA_SW_NORM));
    s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "\r\n--- events (oldest first) ---\r\n");

    /* 从最旧一条开始按时间顺序输出 */
    n = s_log_n;
    for (i = 0u; i < n; ++i) {
        uint32_t idx = (s_log_n < MF_LOG_N)
                     ? i
                     : ((s_log_i + i) % MF_LOG_N);
        const mf_rec_t *r = &s_log[idx];
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "#");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, i);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " t=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, r->t_ms);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " k=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->kind);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " r=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->res);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " src=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->src);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " s1b=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->s1b);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " id=");
        mf_append_hex4(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->sid);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sc=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, r->scope);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " dm=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->dm);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " en=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->en);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " rec=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, r->rec);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " busy=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, r->busy);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " lv=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, r->lv);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sup=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, r->sup);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " sw=");
        mf_append_hex8(s_dump, &pos, MF_DUMP_BYTES, r->sw);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " gfv=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->gfv);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " im=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->imode);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " if=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->iflag);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " fv=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->fv30);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, " lens=");
        s5_str_append_u32(s_dump, &pos, MF_DUMP_BYTES, (uint32_t)r->lens);
        s5_str_append(s_dump, &pos, MF_DUMP_BYTES, "\r\n");
    }

    rc = mf_dump_save("A:\\MFASST.TXT", s_dump, pos);
    if (rc != 0)
        rc = mf_dump_save("B:\\MFASST.TXT", s_dump, pos);
    if (s_api->ui_toast) {
        if (rc == 0) s_api->ui_toast("诊断已追加到 A:\\MFASST.TXT", 2000u);
        else         s_api->ui_toast("写诊断失败", 2000u);
    }
}

/* --------------------------------------------------------------------------
 * 生命周期
 * ------------------------------------------------------------------------ */
static int mf_on_register(const S5PluginCtx *ctx) {
    S5KeyHookSpec hs;

    if (!ctx) return -1;
    if (s5_plugin_bind_api(ctx, &s_api_store) != 0) return -2;
    s_api = &s_api_store;
    if (!s_api->ui_add_l1_tab || !s_api->ui_register_item || !s_api->key_register) return -3;

    s_tab = s_api->ui_add_l1_tab("半按放大", FOURCC_MFAS);
    if (s_tab < 0) return -4;

    static const S5UiItemSpec it_en = {
        .plugin_fourcc = FOURCC_MFAS, .item_id = 1u, .kind = S5_UI_TOGGLE,
        .flags = S5_UI_FLAG_PERSIST | S5_UI_FLAG_HIGHLIGHT_ON,
        .label = "启用半按放大",
        .ctx = &s_enabled, .get_val = mf_ui_get_i32, .set_val = mf_ui_set_bool,
    };
    static const S5UiItemSpec it_lens = {
        .plugin_fourcc = FOURCC_MFAS, .item_id = 10u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 500u,
        .label = "镜头",
        .format_val = mf_ui_format_lens,
    };
    static const S5UiItemSpec it_st = {
        .plugin_fourcc = FOURCC_MFAS, .item_id = 7u, .kind = S5_UI_INFO,
        .flags = S5_UI_FLAG_LIVE, .refresh_ms = 200u,
        .label = "运行状态",
        .format_val = mf_ui_format_status,
    };
    static const S5UiItemSpec it_dump = {
        .plugin_fourcc = FOURCC_MFAS, .item_id = 18u, .kind = S5_UI_ACTION,
        .label = "写诊断日志到卡",
        .on_action = mf_ui_action_dump,
    };

    if (s_api->ui_register_item(s_tab, &it_en)    < 0) return -5;
    if (s_api->ui_register_item(s_tab, &it_lens)  < 0) return -5;
    if (s_api->ui_register_item(s_tab, &it_st)    < 0) return -5;
    if (s_api->ui_register_item(s_tab, &it_dump)  < 0) return -5;

    /* 按键钩子：半按 + 全按。
     * 作用域用 SCOPE_ALL —— 翻转屏一展开，Core 的作用域就会掉出 LIVEVIEW，
     * 用 SCOPE_LIVEVIEW 时钩子根本不触发；v9 另有 20ms 轮询兜底。
     * 逐字段初始化（-nostdlib 下不能用结构体整体清零） */
    hs.plugin_fourcc = FOURCC_MFAS;
    hs.key_id        = S5_KEY_ID_SHUTTER_HALF;
    hs.scope_mask    = S5_KEY_SCOPE_ALL;
    hs.ev_mask       = S5_KEY_EV_PRESS | S5_KEY_EV_RELEASE;
    hs.priority      = 8;
    hs.pad[0] = 0u; hs.pad[1] = 0u; hs.pad[2] = 0u;
    hs.b0_mask = 0u; hs.b1_mask = 0u; hs.b2_mask = 0u;
    hs.ctx            = 0;
    hs.on_key         = mf_on_key;
    hs.hold_key_id    = 0u;
    hs.long_press_ms  = 0u;
    hs.pad2           = 0u;
    s_hook_s1 = s_api->key_register(&hs);

    hs.key_id = S5_KEY_ID_SHUTTER_FULL;
    s_hook_s2 = s_api->key_register(&hs);

    /* 开关变化钩子：拨杆/拨盘一动就记诊断，不吞任何键 */
    hs.key_id   = S5_KEY_ID_ANY;
    hs.ev_mask  = S5_KEY_EV_SWITCH;
    hs.priority = 0;
    hs.on_key   = mf_on_switch;
    s_hook_sw = s_api->key_register(&hs);

    if (s_hook_s1 == S5_KEY_INVALID_HANDLE || s_hook_s2 == S5_KEY_INVALID_HANDLE ||
        s_hook_sw == S5_KEY_INVALID_HANDLE) {
        if (s_api->key_unregister) {
            if (s_hook_s1 != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister(s_hook_s1);
            if (s_hook_s2 != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister(s_hook_s2);
            if (s_hook_sw != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister(s_hook_sw);
        }
        s_hook_s1 = s_hook_s2 = s_hook_sw = S5_KEY_INVALID_HANDLE;
        return -6;
    }

    /* 心跳定时器（20ms）：轮询锁存包 S1 + 状态变化记录，失败不影响钩子路径 */
    if (s_api->sched_add_timer)
        s_hb = s_api->sched_add_timer(MF_POLL_MS, mf_heartbeat, 0);

    if (s_api->log_str)
        s_api->log_str("[mfasst] half-shutter magnify assist v12 registered\n");
    return 0;
}

static void mf_on_deinit(const S5PluginCtx *ctx, s5_deinit_reason_t reason) {
    (void)ctx;
    (void)reason;
    s_deinit = 1;
    s_enabled = 0;
    s_state = MF_IDLE;
    if (s_api && s_api->key_unregister) {
        if (s_hook_s1 != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister(s_hook_s1);
        if (s_hook_s2 != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister(s_hook_s2);
        if (s_hook_sw != S5_KEY_INVALID_HANDLE) (void)s_api->key_unregister(s_hook_sw);
    }
    s_hook_s1 = s_hook_s2 = s_hook_sw = S5_KEY_INVALID_HANDLE;
    if (s_api && s_api->sched_del_timer && s_hb != S5_SCHED_INVALID_HANDLE)
        (void)s_api->sched_del_timer(s_hb);
    s_hb = S5_SCHED_INVALID_HANDLE;
    if (s_api && s_api->log_str) s_api->log_str("[mfasst] deinit\n");
}

static const S5PluginDesc g_mfasst_desc = {
    .magic           = S5_PLUGIN_DESC_MAGIC,
    .abi_major       = S5_PLUGIN_ABI_MAJOR,
    .name            = "mfasst",
    .flags           = S5_PLG_FLAG_NONE,
    .on_register     = mf_on_register,
    .on_config_ready = 0,
    .on_deinit       = mf_on_deinit,
};

__attribute__((section(".text.s5_plugin_entry")))
const S5PluginDesc *s5_plugin_entry(void) {
    return &g_mfasst_desc;
}
