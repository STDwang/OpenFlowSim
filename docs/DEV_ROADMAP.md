# OpenFlowSim 开发路线图、开源复用边界与高思考模型触发点

> 原则：**只手写能证明个人硬实力的核心护城河，其余非核心脏活全部复用宽松协议（MIT / Apache-2.0 / zlib）成熟开源库。**

---

## 一、开源复用边界（防重复造轮子）

### 1. 强烈建议直接复用的成熟开源组件
| 模块 | 推荐开源库 | 协议 | 省掉的工作量 |
| :--- | :--- | :--- | :--- |
| **L1 路网解析 + 3D 路面网格** | `pageldev/libOpenDRIVE` | Apache-2.0 | 省掉 2 周手写 `.xodr` XML 解析、Spiral 缓和曲线与 3D 路面/标线三角化 |
| **L4 窗口与 OpenGL 加载** | `glfw/glfw` + `glad` (GL 4.5 Core) + `g-truc/glm` | zlib / MIT | 工业标准跨平台窗口、GL 函数指针加载与 SIMD 向量矩阵库 |
| **L4 交互 UI 与实时波形** | `ocornut/imgui` (`docking` 分支) + `epezent/implot` | MIT | 省掉传统重表单开发，直接获得可停靠面板与 60fps 车速/帧耗时曲线 |
| **L4 3D 视口拖拽编辑** | `CedricGuillemet/ImGuizmo` | MIT | 直接提供 3D 平移/旋转操纵杆，鼠标拖车、设加塞触发点一步到位 |
| **L4 离屏抓帧存图** | `nothings/stb` (`stb_image_write.h`) | MIT / PD | 单头文件零依赖，把 OpenGL FBO `glReadPixels` 存成无损 PNG 喂给 `measure_frame.py` |
| **L3 OpenSCENARIO 导出** | `zeux/pugixml` | MIT | C++ 最快最轻 XML 生成库，用于导出标准 `.xosc` 场景文件 |
| **L3 外部闭环验证端** | `esmini/esmini`（现成 Release 二进制） | MPL-2.0 | 几百 MB 即可在本地直接验证 `.xosc` 导出与在线同步桥接，无需先装几十 GB 的 CARLA/UE5 |

### 2. 必须亲手写的 4 块核心护城河（绝不外包给大黑盒引擎）
1. **`OFS_Core`**：无锁双缓冲快照 `DoubleBuffer`、线程安全 `CommandQueue`、SoA 车辆状态池。
2. **`OFS_RoadNet`**：2D 空间哈希索引 `SpatialHashGrid` 与车道拓扑查询。
3. **`OFS_Simu`**：确定性多线程定步长引擎、IDM 跟驰 + MOBIL 换道模型与交互式加塞（Cut-in）事件触发器。
4. **`OFS_Render`**：原生现代 OpenGL 4.5 DSA 渲染管线（GPU Instancing 渲染万车、程序化无限抗锯齿网格 Shader、接触阴影、刹车灯 HDR Bloom、GPU Color-ID 拾取与 `--capture` 离屏抓帧）。

---

## 二、3 周 MVP 里程碑与“切换高思考模型”检查点

> 协作约定：日常编码与常规模块实现用当前主力模型高效推进；**仅在下方标注 `[高思考触发点]` 的节点，新开无上下文的高思考模型对话（如 Neon XtraHigh / Claude Opus High）做深度盲审或硬骨头攻关**，避免日常磨文档浪费额度。

| 里程碑 | 核心目标 | 验收门禁 | 高思考模型触发点 |
| :--- | :--- | :--- | :--- |
| **M0（已完成）** | 五层骨架 + ADR + 编码规范 + 无头千车冒烟测试 + 视觉门禁脚本 | `OFS_SmokeTests` PASS（`0.096 ms/step`） | 无需触发 |
| **M1：点亮 3D 暗黑视口** | 接入 GLFW + GLAD + GLM + ImGui Docking + ImPlot；原生 OpenGL 4.5 DSA Instancing 渲染 1,000 车 + 无限抗锯齿网格 + 刹车灯高亮 + `--capture` 离屏抓帧 | `measure_frame.py` 3 机位全 PASS + 首轮 `ab_sheet.py` 盲测调优 | **[高思考触发点 #1：M1 完成后]**<br>新开零上下文高思考对话，做“杭州 35K 智驾图形总监视角”代码 + 架构 + 3 机位截图盲审 |
| **M2：真实路网与 3D 车流编辑** | 集成 `libOpenDRIVE` 加载真实 `.xodr` 弯道/多车道路网；实现 MOBIL 换道 + `ImGuizmo` 3D 拖拽设 Cut-in 加塞事件 + GPU Picking 选中车辆看 `ImPlot` 曲线 | 多车道零穿模回归测试 PASS + 3D 交互编辑实机录屏 | **[高思考触发点 #2：若遇坐标/拓扑硬骨头]**<br>OpenDRIVE Frenet `(s, t)` 与世界坐标 `(x, y, z)` 跨 Junction 拓扑切换边界攻关 |
| **M3：智驾闭环桥接与发布** | `pugixml` 导出标准 `.xosc`；实现 `ISimBridge` 对接 `esmini`（及可选 CARLA Co-Sim 协议）；补充 5,000/10,000 车压测表与 60fps GIF | 双屏联调 `esmini` 跑通录屏 + 全量 CI 门禁 PASS | **[高思考触发点 #3：发布前终审]**<br>新开高思考对话模拟 30 分钟面试深挖，补齐简历亮点与高频追问应答 |
