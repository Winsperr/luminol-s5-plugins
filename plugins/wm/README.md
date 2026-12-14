# wm —— 直出水印 + 半格模拟（V1.0）

- V1.0：`v1.0/wm.s5p`（27,552 B）
- 定稿前构建：`beta/wm-v1.0.beta-1..10.s5p`

安装：把 `v1.0/wm.s5p` 复制到卡 `A:\MODS\`，在 `A:\MODS\LIST.TXT` 里加一行 `wm.s5p`，重启。
水印图标资源放 `A:\WM\01.WM..08.WM`（用 `../../tools/make_wm.py` 生成）。

菜单：`MENU → 设置 → 其他 → Luminol → 直出水印 / 半格模拟`

详细说明见 [`../../docs/wm.md`](../../docs/wm.md)。源码在 `src/`，需放回 Luminol 仓库的 `plugins/` 下构建。
