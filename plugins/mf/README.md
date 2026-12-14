# mf —— 半按快门自动放大辅助对焦（V1.0）

- V1.0：`v1.0/mfasst.s5p`（7,488 B）
- 定稿前构建：`beta/mf-v1.0.beta-1..6.s5p`

安装：把 `v1.0/mfasst.s5p` 复制到卡 `A:\MODS\`，在 `A:\MODS\LIST.TXT` 里加一行 `mfasst.s5p`，重启。

菜单：`MENU → 设置 → 其他 → Luminol → 半按放大`
只对**手动镜头**生效（装了电子 L 卡口镜头会跳过）。

详细说明见 [`../../docs/mf.md`](../../docs/mf.md)。源码在 `src/`，需放回 Luminol 仓库的 `plugins/` 下构建。
