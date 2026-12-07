# OpenFlowSim 确定性视觉 + 物理双门禁验收机制（VERIFICATION_GATE）

> 设计思想：吸收 `pixelcore` / `papercraft` 的 AI 产出自动化验证闭环，用「确定性采样 + 客观量化门禁 + 盲测独立裁判」彻底替代口头自评。

---

## 闭环流水线

```text
[1. 锁定规格卡] ──▶ [2. 确定性物理与离屏抓帧] ──▶ [3. 量化门禁脚本 (0/1)] ──▶ [4. 盲测 A/B 对比] ──▶ [5. 单轮单修 + Git 快照]
```

## 四段门禁定义

### Gate A：物理与确定性回归门禁（`OFS_SmokeTests`）
- **执行方式**：`ctest --test-dir build/headless-release -C Release --output-on-failure`
- **硬性指标**：
  - 同车道跟驰全过程净距 `> 4.5 m`（零穿模碰撞）；
  - 相同种子与命令流运行 100 步，位置与速度逐 bit 一致（Deterministic Replay）；
  - 1,000 车平均单步耗时 `< 2.0 ms`（50Hz 预算为 `20.0 ms`）。
- 实时安全状态按当前帧计算：几何碰撞为 `COLLISION`，`TTC < 2.0 s` 为 `WARNING`，净距不大于 `3.0 m + 1.4 s × Ego 速度` 为 `CLOSE_GAP`，否则为 `PASS`。无闭合速度时 TTC 不可用，不能据此单独判定安全；UI/报告需同时呈现当前状态与本次运行历史最小 TTC/碰撞记录。
- 上述净距与 TTC 门槛是保守筛查启发式，不构成法规认证或量产安全论证。

### Gate B：OpenGL 确定性离屏抓帧（`--capture` 契约）
- 渲染器（`OFS_Render` / `OFS_Editor`）必须内置 `--capture <out_dir>` 无交互命令行模式：
  - 固定随机种子、固定 1,000 车测试场景、固定推进至 `step = 0 / 50 / 150`；
  - 通过 OpenGL **FBO 离屏渲染**（固定分辨率 `1280x720`）直接 `glReadPixels` 导出无损 PNG；
  - 锁定 **3 个标准回归机位**：
    1. `01_top_down.png`：全局俯视路网与车流密度分布；
    2. `02_hero_chase.png`：45° 英雄跟随视角（检验车模质感、接地阴影与 Ego 高亮）；
    3. `03_street_detail.png`：低角度近景细节（检验车道线抗锯齿、刹车灯 Bloom 与远景雾效）。

### Gate C：视觉量化门禁脚本（`scripts/measure_frame.py`）
针对暗黑工业 3D 题材专门校准的硬底线门禁（退出码 `0` PASS / `1` FAIL）：

| 检查项 | 暗黑题材合格区间 | 拦截的真实事故 |
| :--- | :--- | :--- |
| `non_bg_ratio`（非背景像素占比） | `>= 5.0%` 且 `<= 92.0%` | 拦截 MVP 矩阵写反、相机看歪、全屏空图或全屏纯色糊死 |
| `p5_luma` / `p95_luma`（暗/亮分位） | `p5 >= 8.0` 且 `p95 <= 245.0` | 拦截纯黑死灰画面或全局过曝 |
| `clipped_white_pct`（纯白过曝占比） | `<= 3.0%` | 拦截 Bloom 阈值失控导致大面积泛白 |
| `toxic_color_pct`（刺眼报错色占比） | `<= 1.0%` | 拦截 Shader 编译失败默认品红 `#FF00FF` 或廉价刺眼纯绿 `#00FF00` |
| `edge_energy`（边缘梯度均值） | `>= 1.0` | 拦截画面退化为无几何细节的纯平色块（针对 4x MSAA 干净暗黑画面校准） |
| `palette_drift`（与 6 色板平均最近欧氏色差） | `<= 65.0` | 拦截色调严重偏离锁定的暗黑炭灰风格 |
| `min_alpha`（Alpha 通道完整性） | `== 255` | 拦截 `GL_BLEND` 误改写 FBO Alpha 导致外部查看器合成发灰、门禁与人眼画面不一致 |

### Gate D：盲测 A/B 对比拼图（`scripts/ab_sheet.py`）
- 每次迭代 Shader、光照或车模前，保留 `baseline/` 抓帧；改完后运行：
  ```powershell
  python scripts/ab_sheet.py --old captures/baseline/02_hero_chase.png --new captures/current/02_hero_chase.png --out captures/ab_compare.png
  ```
- 脚本随机打乱左右顺序，输出无标签拼图 `ab_compare.png` 与答案文件 `ab_compare.key.json`。
- 必须先看图盲选左右胜负，再核对 `key.json`；**新版本未明确胜出时直接 `git checkout` 回退**。
