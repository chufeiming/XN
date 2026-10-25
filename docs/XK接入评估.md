# XK 接入 XN 可行性评估

> **性质**：只读调研报告（不改实现、不改公共头）。
> **依据**：全部结论来自 XK / XN 两仓内的代码与仓内文档，**未引用任何外部资料**
> （AGENTS.md 铁律 9）。
> **扫描时点**：2026-10-20。XK 版本 `0.11.0`（`XK/include/XK/XK.h:132`），
> XN ABI 基线 `0.2.0`（`docs/ABI/XN_0.2.0-abi.txt`）。
> **证据口径**：每条结论附 `文件:行号` 或完整签名；查不到证据的一律在
> 文末「⑦ 查不到证据的结论」明列，不以推测充数。
>
> ★ **W297 订正（2026-10-23；上面两行原样保留作考古线索）**：**「XN ABI 基线 `0.2.0`
> （`docs/ABI/XN_0.2.0-abi.txt`）」的版本号与文件路径均已过期** ——
> XN 版本已递增、ABI 基线已**重拍并改名** ⇒ **路径含版本 ⇒ 必然随版本变 ⇒ 不写死**
> （与本节下方「版本字面量一律以实测为准」同纪律）。
> 现行基线路径由 `CMakeLists.txt` 的 `XN_ABI_BASELINE`（`docs/ABI/XN_<version>-abi.txt`）
> **拼出**、`tools/abi.py` 的版本串亦**从 `CMakeLists.txt` 派生** ⇒ **以实测为准**；
> 复算命令见 §⑧ 订正块。

> ⚠️ **★ 快照订正声明（2026-10-23，D-260 / D-261）**
>
> **本报告是 2026-10-20 的快照，已被 D-260 / D-261 订正。**
> ⇒ **读者不得把本报告当作今日事实源** —— **事实源是 `txt/XN/23_项目决策记录.md`（台账）**。
> ⇒ 本报告的**方法、清单与几何 API 面调研**仍可复用；**下列结论已与实现分叉**：
>
> | # | 本报告的结论 | 今日实测 | 订正出处 |
> |---|---|---|---|
> | ① | 摘要 ④ / ⑥：构建侧有硬缺口、XK 库**不可直接消费**（无 `install`/`export`/别名） | **已过期** —— XK 侧**已产出可安装的 CMake 包** | 下方「摘要订正」块 |
> | ② | 摘要 ⑦：**38** 个 `XN_NOT_IMPLEMENTED` 返回点 | 实测 **27** 处 | 下方「摘要订正」块 |
> | ② ★ **W297 订正（2026-10-23）** | ↑ ② 行的「实测 **27** 处」**已再过期** | ★ **今日实测 = 39**（直返点口径 `return XN_NOT_IMPLEMENTED`；分布 GeomPrep 13 / Strategy 13 / Sim 8 / Setup 5）⇒ ⇒ **返回点条数一律以实测为准 ＋ 复算命令**（见 §2.1 订正块） | 本波 §2.1 订正块 ＋ 摘要订正块内的 W297 再订正 |
> | ③ | §6.1：三行入口的 `文件:行号` | 已漂移 | §6.1 订正块 |
> | ④ | §6.1 的**前提**（#27「族注册表缺该键」、#12「L6 策略分派机制」） | **已被重新裁定**（D-261 ③②） | §6.1 订正块 |
> | ⑤ | §6 阶段 0（XK 侧包 + XN 侧 CMake）、阶段 1（外部引用桥 + 有效容差） | **均已完成** | §6 阶段 0/1 订正块 |
> | ⑥ | 抬头写的 XK 版本 `0.11.0` | 实测 **0.12.0** | 本块 |
>
> ⇒ ★ **XK 版本已进到 `0.12.0`**（实测：`XK/CMakeLists.txt` 的 `project(XK VERSION 0.12.0 …)`，
> 且 `-DXN_WITH_XK=ON` 配置时打印「XN: 已接入几何内核 XK 0.12.0」）⇒ 上文 `0.11.0` 已过期。
>
> ⚠️ **★ 再订正（2026-10-23，W282 复核时实测 —— XK 仓仍在演进）**：**版本字面量仍在漂** ——
> 今日实测 XK 仓 `CMakeLists.txt` 的 `project(XK VERSION 0.13.0 LANGUAGES CXX)` ⇒ **已是 0.13.0**
> （本块各处 `0.12.0` 是 2026-10-23 **上午**的快照）⇒ ⇒ **本报告内的 XK 版本字面量一律以实测为准**，
> 复算命令：`grep -n 'project(XK VERSION' <XK 仓>/CMakeLists.txt` ＋ XN 侧配置时打印的
> 「XN: 已接入几何内核 XK <版本>」⇒ ⇒ **不写死版本号**（与本节「ABI 规模锚不写死」同纪律：
> **会过期的数字写死＝自造缺陷**）。

> ⚠️ **★ 桩点计数口径卡（2026-10-25，0.7.0 第 3 波）—— 唯一真源 ＋ 复算命令**
>
> ★ **桩点计数的唯一真源是冻结清单** `tools/gates/stubclass-expect.txt`（下表第 1–2 行）
> ⇒ ★ **任何文档都不得再单独抄一份桩点条数**，只能**引本卡 ＋ 跑复算命令**。
> ★ 此前散落各处的字面值（**38 / 27 / 39 / 166** 等）**一律作废**（都是各批当日快照，**会随落码漂移**）。
>
> | 项 | 唯一真源（**不写死**） | 复算命令 | 今日实测（2026-10-25，**以实测为准**） |
> |---|---|---|---|
> | **桩点总数**（口径A 字面 / 口径B 字面 / 真桩点） | `tools/gates/stubclass-expect.txt` 的 `STUBS` 行 | `python3 tools/gates/stubclass.py --root .` | 口径A **51** ／ 口径B **52** ／ 真桩点 **50** |
> | **三档条目数**（整函数未实现 / 分支拒绝 / 纯 XK 降级） | 同上 `COUNT` 行 | 同上 | **10 / 11 / 8**（对外入口合计 **29**） |
> | 裸 `return XN_NOT_IMPLEMENTED;` 直返点（**代码级**） | —（无冻结清单 ⇒ 随落码漂） | `grep -rn 'return XN_NOT_IMPLEMENTED' src --include=*.cpp \| wc -l` | 代码级 **41**（grep 字面 **42** ⇒ 差 1 ＝ `src/Setup/Setup.cpp` 中**块注释内**的一处） |
> | 透传点（`return stRem;`，值**可能**为 `XN_NOT_IMPLEMENTED`） | — | `grep -rn 'return stRem' src --include=*.cpp` | **2**（`src/Sim/Sim.cpp`、`src/Sim/SimStations.cpp`） |
> | 全文提及数（含头注/注释，**非**返回点） | — | `grep -rn 'XN_NOT_IMPLEMENTED' src include --include=*.cpp --include=*.h \| wc -l` | **184** |
>
> - ★ **四个数是四个不同的数，勿混用**：**桩点数**／**裸直返点数**／**透传点数**／**全文提及数**。
> - ★ **桩点的三档定性以 `tools/gates/stubclass-expect.txt` 为准** ⇒ 任何文档的条数都**不**作为口径依据。
> - ★ **表内数字是 2026-10-25 的快照**（随落码漂移）⇒ **一律以复算命令的输出为准**；
>   ★ 只有**前两行**（冻结清单派生）受门禁守护 —— `tools/gates/stubclass.py` **每次提交都复算**，
>   仓内实测与冻结清单不符（期望有而实际无／实际有而期望无／档位不符）**即判红** ⇒ **口径漂移不会静默**。
> - ★ **本文以下字面数均已作废**（留作考古线索）：摘要 ⑦ 的「38 / 27 / 39」、§2.1 实测表的
>   「39 / 166」、§2.3 核对的「39」、阶段 0 验收判据 ③ 的「37」⇒ ⇒ **一律以本卡为准**。

---

## 摘要（结论先行）

1. **XK 的几何能力面足以覆盖 XN 的需求**，且与 XN 04 篇 §7 的边界总表逐行对得上
   （`txt/XN/04_几何准备设计.md:321-333`）。B-Rep / 布尔 / 偏移 / 网格化 / BVH /
   求交 / 剖切 / 距离查询全部有真实入口。
2. **但 XK 自身仍是骨架期状态**：公开头里 `XK_NOT_IMPLEMENTED` 出现 536 次、
   `src/` 701 次。布尔分流图与真共域检测**恒报未实现**。⇒ **接 XK 不等于解锁全部几何能力**。
3. **XN 侧已预留接入点，且 ABI 契约就是照 XK 设计的**：`XnGeomSet.body` 已是
   「XK 零件体的外部引用句柄」（`include/XN/GeomPrep/GeomSet.h:98-99`），
   `XnHandle` 头注明写「跨 XN/XK 的引用一律经『外部引用』对象解引用，不共享句柄」
   （`include/XN/Core/Handle.h:24`）。⇒ **接入不要求解冻 ABI**。
4. **构建侧有一个硬缺口**：`find_package(XK CONFIG)` + `XK::xk_core`（`CMakeLists.txt:327-330`）
   在 XK 仓**当前无法成立**——XK 的 CMakeLists.txt 里既无 `install()`/`export()`，
   也无 `XK::` 命名空间别名。接入第一件事是给 XK 补一个可被消费的 CMake 包。
5. **确定性**：XK 无 `sincos`、无随机数、无 `unordered_*` 迭代序依赖（证据见 ⑤），
   且并行路径刻意做成「块私有缓冲 + 按块序合并」。**唯一实锤缺口是 XK 未设
   `-ffp-contract=off`**——XK 是独立静态库，XN 侧的该旗**管不到 XK 的 TU**。
6. **XK 库当前不可直接消费**（无 install/export/别名），这是阶段 0 的全部内容。
7. **XN 侧现有 38 个 `XN_NOT_IMPLEMENTED` 返回点**（37 处直接返回 + 1 处透传），
   归属 **35 个公共入口**；其中 **32 个是 XK 可解的**、**3 个与 XK 无关**
   （#12 策略分派、#27 族注册表、#39 探测回调契约）——**后者应立即单独派工**。
   ⚠ 另：调研期间**并行工作组同期落码**，四门禁的基线数会漂（见 4.3）；
   本报告所有基线数字均以 ⑧ 节命令**复跑为准**。

> ★ **W297 订正（2026-10-23；上面第 ⑤ 条原样保留作考古线索）**：第 ⑤ 条里的
> **「唯一实锤缺口是 XK 未设 `-ffp-contract=off`」已过期 ⇒ 该缺口已闭合** ——
> XK 侧 `CMakeLists.txt` **已补** `add_compile_options(-ffp-contract=off)`
> （目录级全局旗、位于第一个 `add_library` 之前 ⇒ 覆盖 XK 全部 TU；
> MSVC 分支用等价旗 `/fp:strict`）。
> **复算命令**：`grep -n 'ffp-contract' /mnt/e/MiniMax/XK/CMakeLists.txt`。
> ⇒ ★ **第 ⑤ 条的其余部分（`sincos`／随机数／`unordered_*`／块私有缓冲）本波未复核**
> （XK 仓本波只被授权读 `CMakeLists.txt` 与版本行）⇒ **仍属 2026-10-20 快照**。
> ⇒ **第 ④⑥⑦ 三条的过期订正见下方「摘要订正」块与其中的 W297 再订正。**

> ⚠️ **摘要订正（2026-10-23，D-260 / D-261；上面第 ④⑥⑦ 三条原样保留作考古线索）**
>
> **④「构建侧有一个硬缺口」与 ⑥「XK 库当前不可直接消费（无 install/export/别名）」⇒ 均已过期。**
>
> - **实测**（2026-10-23，WSL）：XK 仓 `/mnt/e/MiniMax/XK` 的 `CMakeLists.txt` **已含**
>   `install(TARGETS xk_core xk_mesh xk_io EXPORT XKTargets)`（`:695`）、
>   `install(EXPORT XKTargets … NAMESPACE XK::)`（`:706`）、
>   `install(FILES … XKConfig.cmake)`（`:733`），以及 `XK::` 命名空间别名
>   （`:356-363`：`XK::xk_core` / `XK::xk_mesh` / `XK::xk_io`）⇒
>   ⇒ **阶段 0 的 XK 侧工作已全部完成**。
> - ⇒ **实跑验证**：`cmake --install` 后安装前缀含
>   `lib/cmake/XK/XKConfig.cmake` + `XKTargets.cmake`，导出目标实测为
>   **`XK::xk_core` / `XK::xk_io` / `XK::xk_mesh`**；XN 侧
>   `cmake -S . -B build -DXN_WITH_XK=ON` **配置成功**，日志打印
>   「**XN: 已接入几何内核 XK 0.12.0**」⇒ 构建 **0 error / 0 warning**，
>   `xn_demo` 走完「方料毛坯 → 刀路 → 连刀 → NC → 回读等价 → 工时 → 材料 → 校核」**全链**，
>   自证 **42** 项（`XK=OFF` 构型下为 33 项，诚实降级并如实标注未执行环节）。
> - ⇒ **「构建侧硬缺口」已不存在**；**接 XK 不再是「唯一外部依赖」**。
>
> **⑦「XN 侧现有 38 个 `XN_NOT_IMPLEMENTED` 返回点（37 处直接返回 + 1 处透传），归属 35 个公共入口」⇒ 条数订正为 27。**
>
> - **实测**：`grep -rn 'return XN_NOT_IMPLEMENTED' src | wc -l` ＝ **27**
>   （分布：`src/Strategy/families/` **12** 处 ＝ 11 个族生成入口 ＋ 1 个
>   `XnMultiAxis_ClassifyProbe` ／ `src/Sim/` 8 处 ／ `src/Setup/` 6 处
>   ／ `src/Strategy/Strategy.cpp` 1 处）⇒ 「38 个 / 35 个公共入口」**是 2026-10-20
>   调研当时的数，已过期**；「38 个**几何阻塞点**」（§2.2 表的编号清单）是**另一个数**，
>   **不要**与返回点数混用。
> - ⇒ ★ **但「③ 与 XK 无关、应立即单独派工」这三条**（#12 策略分派、#27 族注册表、
>   #39 探测回调契约）**的处置已变** ⇒ 见 **§6.1 订正块**（D-261 ③②③）。
>
> - ★ **W297 再订正（2026-10-23）**：**上面那个「27」本身也已过期** ——
>   今日实测 **`return XN_NOT_IMPLEMENTED` 直返点 = 39**（分布：`src/GeomPrep/` **13**
>   ／ `src/Strategy/` **13**＝`families/` 12 ＋ `Strategy.cpp` 1 ／ `src/Sim/` **8**
>   ／ `src/Setup/` **5**）⇒ ⇒ **本文所有「返回点数」一律以实测为准 ＋ 复算命令**
>   （命令与分布表见 **§2.1 订正块**）—— **不写死条数**（会随落码实时漂移）。
> ★ **本文顶部的「桩点计数口径卡」（2026-10-25）已取代本块的条数** ⇒ 上面的「**39**」**已作废** ⇒ **不在此处另抄一份**。

---

## ① XK 对外暴露的几何 API 面

### 1.1 规模与分层

- 公共头 **170 个**：`find /mnt/e/MiniMax/XK/include -name '*.h' | wc -l` → `170`。
  目录：`Algo/ Bool/ Edit/ Int/ Core/ Eco/ Feat/ Geom/ IO/ Industry/ Math/ Mesh/
  Model/ Query/ Repair/ Session/ Topo/`。
- 源码 **180 个 .cpp**：`find /mnt/e/MiniMax/XK/src -name '*.cpp' | wc -l` → `180`。
- 库目标仅 3 个静态库：`xk_core`（`CMakeLists.txt:72`）、`xk_mesh`（`:293`）、
  `xk_io`（`:303`）。

### 1.2 所有权与生命周期（**XN 接入时必须先吃透的三条规则**）

XK 与 XN 的内存纪律同源，但**具体机制不同**：

| 机制 | XK 事实 | 证据 | 对 XN 的含义 |
|---|---|---|---|
| 实体表 + 句柄 | 实体驻实体表，外部只持 `XkHandle`；`partition(24)\|slot(32)\|gen(8)`，64 位 | `XK/include/XK/Core/Handle.h:41-46` | 句柄**不可**直接塞进 XN 结构 |
| Arena（临时几何） | 只支持**整体释放**，不支持单块 free；8 字节对齐 | `XK/include/XK/Core/Mem.h:101-145` | 临时网格/三角形的**唯一**释放方式是整块销毁 |
| 注入分配器 | `XkMem_SetAllocator` 是**进程级全局**，须在任何实体创建前就位 | `XK/include/XK/Core/Mem.h:56-65` | XN 若要接管内存池，只能在**启动最早**处调一次 |

**关键细节**：XK 0.8.0 一次性把所有网格出口统一成 `(XkArena* arena, XkTriMesh* out)`
形态（`XK/include/XK/XK.h:74-93` rev7 说明）。⇒ XN 侧每个需要三角网格的入口
**都必须自带一个 Arena**，并负责整体释放。

### 1.3 线程模型

- 并行策略是**会话级策略 + 上下文级执行**的分离设计（`XK/include/XK/Core/Thread.h:9-25`）。
- 枚举 `XkParallelMode{OFF, ON_DEMAND, ALWAYS}`（`Thread.h:52-56`）；
  `XkParallel_For`（`Thread.h:130`）、`XkParallel_Batch`（`Thread.h:184`）、
  `XkParallel_SetSmp`（`Thread.h:206`）。
- 线程私有暂存 `XkThreadCtx` **只对创建线程有效**（`Thread.h:96-99`）；
  求交缓存**按线程隔离，绝不跨线程共享**（`Thread.h:224`）。
- 并行粒度枚举 `XkParallelScope{PARTITION,BATCH,DATA,PROCESS}`（`Thread.h:141-146`）。
- 实体写入须串行化：`XkParallel_For` 的 `fn` 内**不得**修改同一分区拓扑
  （`Thread.h:127`）。
- 单次派发上限 64 线程；`ON_DEMAND` 下起并行的最小项数 64
  （`XK/src/Core/Service/Thread.cpp:61-62`）。

### 1.4 确定性承诺（XK 自称）

- `XkSmpOpts::onSingleProcessor` 头注明写：**「只影响并行度，结果与串行逐位一致」**
  （`XK/include/XK/Core/Thread.h:160-164`）。
- `XkParallel_For` 头注明写：**「结果语义保持一致（唯一差别是完成顺序不可预测）」**
  （`Thread.h:125-126`）。
- 失败下标**取最小者，结果可复现**（`XK/src/Core/Service/Thread.cpp:466`，
  实现见 `Thread.cpp:482-493` 的 CAS-min 循环）。
- 逐条核对与反例见 **⑤**。

### 1.5 几何能力入口清单（面向 XN 场景）

> 下表只列 XN 04 篇 §7 边界总表点名的能力 + XN L4/L6 直接依赖的几类。
> 完整表见 `txt/XN/04_几何准备设计.md:321-333`。

| 能力 | XK 入口（签名） | 头文件:行号 | XK 侧是否诚实桩 |
|---|---|---|---|
| B-Rep 实体 | `XkStatus XkBody_Create(XkBodyType, XkBody*)` | `Topo/Body.h:105` | 真实实现 |
| B-Rep 遍历 | `XkStatus XkIter_OverFaces(XkShell, XkIter**)` / `XkIter_Next` | `Topo/Iter.h:66,88` | 真实实现 |
| B-Rep 包围盒 | `XkStatus XkBody_BBox(XkBody, XkBBox*)` | `Topo/Body.h:226` | 真实实现 |
| 布尔 | `Algo/Boolean.h`（`XkBooleanOpts` 选项族） | `Algo/Boolean.h:25-152` | **部分桩**：分流图 `Algo/Bool/Graph.h:139-140` 恒报未实现；真共域 `Algo/Bool/SameDomain.h:83-87` 恒报未实现；`matchTopology`/`regionSelect` 非零 → 未实现（`Algo/Bool/Match.h:61,69`）；分类的 `helpPoints`/`rayLen`/`propagate` 非默认 → 未实现（`Algo/Bool/Classify.h:83-85`） |
| 偏移 | `XkStatus XkOffset_Body(XkBody, double, const XkOffsetOpts*, XkBody*)` | `Algo/Offset.h:122` | 真实实现（单步）；`opts.step != 0` → 未实现（`Algo/Offset.h:98,114`） |
| 网格化/三角化 | `XkStatus XkMesh_Tessellate(XkBody, const XkTessParams*, XkArena*, XkTriMesh*)` | `Mesh/Mesh.h:162` | 真实实现 |
| 网格体积 | `XkStatus XkMesh_Volume(XkBody, const XkTessParams*, ...)` | `Mesh/Mesh.h:262` | 真实实现 |
| BVH | `XkStatus XkBvh_Build(...)` / `XkBvh_AskNearest` / `XkBvh_Clash` | `Math/Space/BVH.h:146,205,219` | 真实实现 |
| 求交 | `XkIntersect_FaceFace` / `XkIntersect_SurfSurf` / `XkIntersect_CurveCurve` | `Algo/Intersect.h:254,236,190` | 真实实现 |
| 剖切 | `XkStatus XkSection_Body(XkBody, XkHandle, XkCutKind, ...)` | `Algo/Edit/Section.h:118` | 真实实现 |
| 距离/最近点 | `XkStatus XkQuery_Distance(XkHandle, XkHandle, const XkTol*, ...)` / `XkQuery_Nearest` | `Query/Query.h:295,314` | 真实实现 |
| 投影 | `XkStatus XkProject_CurveOnBody(XkCurve, XkBody, const XkVec3*, ...)` | `Geom/Project.h:82` | 真实实现 |
| 近似/简化 | `XkApprox_CurveToNurbs` / `XkApprox_SimplifyCurve` | `Geom/Approx.h:66,123` | 真实实现 |
| 几何分析 | `XkAnalyze_SelfIntersect` / `XkAnalyze_AskCurvatureRange` | `Geom/Analyze.h:119,150` | 真实实现 |
| 变换 | `XkTrsf_Compose` / `XkTrsf_ApplyPoint` | `Geom/Transform.h:104,158` | 真实实现 |
| 残料/材料 | `XkQuery_MassProps` / `XkMass_SetDensity` | `Query/Query.h:365`, `Query/Mass.h:85` | 真实实现 |
| **有效容差** | `double XkTol_Effective(const XkTol* tol)` | `Math/Tol.h:75` | 真实实现。**注意返回 double 而非 status** ⇒ XN 侧无需错误分支，但**取不到 Session 默认容差时的行为须先验明**（可空 `tol` 的含义） |
| **缝合/治愈** | `XkStatus XkRepair_Sew(XkBody, const XkSewOpts*, XkDeltaTxn, ...)` / `XkRepair_Heal` / `XkRepair_RunPipeline` | `Repair/Repair.h:294,311,402` | 真实实现。**三者都要求 `XkDeltaTxn` 事务句柄**（⇒ XN 侧须管理一个 XK 事务上下文） |
| **会话/分区** | `XkSession_Start(const XkSessionOpts*, XkSession*)` / `XkPartition_Create(XkSession, XkPartition*)` | `Session/Session.h:75,160` | 真实实现。**XK 有独立的 Session→Partition 两级模型**，与 XN 的 `XnPartition` 是**两套** ⇒ 桥必须做分区映射 |
| **会话级并行开关** | `XkStatus XkSession_SetSmp(XkSession, int enable, int32_t maxThreads, ...)` | `Session/Session.h:117` | 真实实现（`XkSession_AskSmp` 对称，`Session.h:128`）⇒ **这是 XN 控制 XK 并行度的正规入口**，见 ⑤ 约定 2 |
| **几何检查** | `XkStatus XkRepair_Check(XkBody, const XkCheckOpts*, XkFault*, ...)` | `Repair/Repair.h:253` | 真实实现；`geom` 选项非零仍返未实现（`XK/src/Repair/Clean/Check.cpp` 盒式头 18.6 段） |

### 1.6 精度与失败契约

- 全部可失败 API 返回 `XkStatus`（32 位，高 16 位模块段 + 低 16 位段内序号）
  （`XK/include/XK/Core/Status.h:55-57,130`）。
- **失败不改写出参**是 XK 的明文纪律：`XkMem_Alloc` 失败时 `*out` 不写
  （`Mem.h:70`）、`XkOffset_Body` 整体回滚（`Offset.h:119-120`）。
- 段号一旦发布即固定、永不复用（`Status.h:70`）；共 11 个段宏
  （`Status.h:72-91`），`XK_SEG_GCS` 已随模块移出但**刻意保留**（`Status.h:80-87`）。
- ⚠ **对 XN 最重要的语义缺口**：`XK_NOT_IMPLEMENTED` 的严重级是 **MILD**
  （`Status.h:140` + `XkSeverity` 定义 `MILD = 可忽略的降级`，`Status.h:62`）。
  XN 的两段式失败契约（AGENTS.md §3.3）要求**能力缺失**与**操作失败**可区分——
  而 XK 用同一个码表达"该格式未实现"与"磁盘满"已被 XK 自己判为缺陷
  （`Status.h:157-166` 明确说明并为此新增了 `XK_IO_*` 三个 SERIOUS 码）。
  ⇒ **XN 侧需要自建一层「XK 能力缺失」的再分类**，不能直接透传 XK 状态码。

### 1.7 XK 侧诚实桩清单（决定接入后哪些能力仍不可用）

| 桩 | 证据 | 影响 |
|---|---|---|
| 布尔入体分裂 | `Algo/Bool/Graph.h:139-140`「恒报本码」 | 多片片段图批不可用 |
| 布尔真共域检测 | `Algo/Bool/SameDomain.h:83-87`「当前恒回 XK_NOT_IMPLEMENTED」 | 布尔不能按共域归并 ⇒ 复杂件布尔结果可能不完整 |
| 布尔 matchTopology / regionSelect | `Algo/Bool/Match.h:61,69` | 区域选择类布尔不可用 |
| 布尔分类非默认参数 | `Algo/Bool/Classify.h:83-85` | 只能用默认分类策略 |
| 偏移分步推进 | `Algo/Offset.h:98,114` | 大距离偏移只能单步（可能自交失败） |
| Pmark 回滚无实体级落地 | `Core/Status.h:23-29` | 布尔/偏移**失败后无法回滚**，只能丢弃分区重建；`XkDelta_Undo/Redo` 恒未实现 |
| 骨架期总纪律 | `XK/XK.h:16-17`「尚未实现的 API 一律返回 XK_NOT_IMPLEMENTED，绝不返回伪成功」 | XK 与 XN 共享同一条诚实桩铁律 ⇒ 接入期两边会同时诚实失败 |

---

## ② XN 侧当前的阻塞点清单（穷举）

### 2.1 扫描命令与总数

```bash
cd /mnt/e/MiniMax/XN
grep -rn 'XN_NOT_IMPLEMENTED' src include --include=*.cpp --include=*.h | wc -l
# → 109   （其中绝大多数是头注/注释里的文字提及，不是返回点）
```

**真实返回点**（`return XN_NOT_IMPLEMENTED;` 形态）：

```bash
grep -rn 'XN_NOT_IMPLEMENTED' src --include=*.cpp | grep 'return' | wc -l
# → 38
```

- **返回语句 37 处**（`src/**`），另加 **1 处透传**（`src/Sim/Sim.cpp:510` 的
  `return stRem;`，其值可能为 `XN_NOT_IMPLEMENTED`）。
- ⇒ **合计 38 个返回点**，归属 **35 个公共入口**（3 个是文件内静态辅助函数）。
- 分布：**L4 GeomPrep 10 / L12 Setup 8 / L10 Sim 7 / L6 Strategy 13** / L12 Plan **0**
  （Strategy 含 `Strategy.cpp` 1 + `families/` 12）。
- ⚠ **本表是快照，不是常量**：扫描期间有并行工作组在同期落码（实测 `src/Plan/Probe.cpp`
  的 `XnProbe_ApplyMeasured` 已被 L11 实施组**整体实现**、`src/Setup/Setup.cpp` 行号
  整体位移）。本表的**编号 #1~#39 保持稳定**（含已撤销的 #11），以便 ⑥ 节的交叉引用
  不失效；**行号以 ⑧ 节的可复现命令为准**，复跑时行号可能已变。

> ⚠️ **W297 订正（2026-10-23；上文原样保留作考古线索）**：上面 **「37 处直接返回 ＋
> 1 处透传 ＝ 合计 38 个返回点」**、**「分布 L4 GeomPrep 10 / L12 Setup 8 /
> L10 Sim 7 / L6 Strategy 13」**、以及本节两条命令的注释数（`109` / `38`）
> **均已过期** ⇒ 今日实测如下：
>
> | 项 | 实测（2026-10-23，WSL） | 复算命令 |
> |---|---|---|
> | **直返点总数**（`return XN_NOT_IMPLEMENTED`） | **39** | `grep -rn 'return XN_NOT_IMPLEMENTED' src --include=*.cpp \| wc -l` |
> | 分布（按层目录） | **GeomPrep 13 / Strategy 13 / Sim 8 / Setup 5** | `grep -rn 'return XN_NOT_IMPLEMENTED' src --include=*.cpp \| sed 's\|^src/\([^/]*\)/.*\|\1\|' \| sort \| uniq -c \| sort -rn` |
> | 其中 Strategy | `families/` **12** ＋ `Strategy.cpp` **1** ＝ **13** | `grep -rn 'return XN_NOT_IMPLEMENTED' src --include=*.cpp \| cut -d: -f1 \| sort \| uniq -c \| sort -rn` |
> | 透传点（`return stRem;`，其值**可能**为 `XN_NOT_IMPLEMENTED`） | **2**（`src/Sim/Sim.cpp`、`src/Sim/SimStations.cpp`） | `grep -rn 'return stRem' src --include=*.cpp` |
> | 全文提及数（含头注/注释，**非**返回点） | **166** | `grep -rn 'XN_NOT_IMPLEMENTED' src include --include=*.cpp --include=*.h \| wc -l` |
>
> - ★ **三个数字是三个不同的数，不要混用**：**直返点数**（39）／**透传点数**（2）／
>   **全文提及数**（166，含 7 行 `/// @return … XN_NOT_IMPLEMENTED` 的**文档注释**）。
> - ★ **口径提示**：旧命令 `grep 'XN_NOT_IMPLEMENTED' \| grep 'return' \| wc -l`
>   会把**文档注释行**也算进去（今日 = **47**）⇒ **本仓唯一的权威口径是
>   「`return XN_NOT_IMPLEMENTED` 直返点」**（本块表格第 1 行的命令）。
> - ⇒ ★ **本文所有返回点条数一律以实测为准 ＋ 上表复算命令** —— **不写死**。
> ★ **本文顶部的「桩点计数口径卡」（2026-10-25）已取代本块的条数** ⇒ 上面的「**39 / 166**」**已作废** ⇒ **不在此处另抄一份**。

### 2.2 逐条清单

| # | 位置 | 层 | 公共入口签名 | 缺什么 | 接入后解锁 |
|---|---|---|---|---|---|
| 1 | `src/GeomPrep/Prep.cpp:106` | L4 | `XnStatus XnPrep_AskTol(...)` | XK 有效容差算子（`XkTol_Effective`） | 全局容差统一，判据可复现 |
| 2 | `src/GeomPrep/Prep.cpp:128` | L4 | `XnStatus XnPrep_CheckStock(...)` | XK 零件包围盒 + 粗网格体积 | 毛坯/零件干涉预判 |
| 3 | `src/GeomPrep/Prep.cpp:152` | L4 | `XnStatus XnGeomPrep_Build(...)` | XK 缝合/合并/离散算子 + 本层配对生成 | **几何准备主入口**（L4 核心） |
| 4 | `src/GeomPrep/GeomSet.cpp:228` | L4 | 静态 `sFetchGeomData(...)` | XK 面遍历 + 法向提取 | （辅助）面/法向抽取 |
| 5 | `src/GeomPrep/Defeature.cpp:237` | L4 | 静态 `sResolveTolEff(...)` | XK 有效容差算子 | （辅助）容差解析 |
| 6 | `src/GeomPrep/Defeature.cpp:255` | L4 | 静态 `sCollectFeatures(...)` | XK 面遍历 + 特征识别 | （辅助）不可达特征采集 |
| 7 | `src/GeomPrep/Stock.cpp:215` | L4 | `XnStatus XnStock_Build(...)` | XK 体构造算子 | 毛坯体建模 |
| 8 | `src/GeomPrep/Stock.cpp:261` | L4 | `XnStatus XnStock_AskAllowance(...)` | XK 面域/面面积 + L5 毛坯模型 | 余量判定 |
| 9 | `src/GeomPrep/Stock.cpp:290` | L4 | `XnStatus XnStock_CheckBarFit(...)` | XK 零件最大截面外接圆直径 | 棒料装夹可行性 |
| 10 | `src/GeomPrep/Stock.cpp:320` | L4 | `XnStatus XnStock_BuildClamp(...)` | XK 夹持段体构造 | 夹持/支撑生成 |
| ~~11~~ | ~~`src/Plan/Probe.cpp`~~ | L12 | `XnStatus XnProbe_ApplyMeasured(...)` | **已撤销**：本项已被 L11 实施组**整体实现**（现返回 `XN_OK`，含来源闸门 + 校验段 + 列推进），不再返回 `XN_NOT_IMPLEMENTED` ⇒ **不再是阻塞点** | — |
| 12 | `src/Setup/Setup.cpp:812` | L12 | `XnStatus XnOperation_Generate(...)` | **不是 XK**：缺 L6 策略分派机制 | — |
| 13 | `src/Setup/StockQuery.cpp:413` | L12 | `XnStatus XnStockModel_Create(...)` | XK 包围盒查询 | 残料模型建立 |
| 14 | `src/Setup/StockQuery.cpp:731` | L12 | `XnStatus XnStockQuery_Region(...)` | 「面 → 列」几何映射 | 区域残料查询 |
| 15 | `src/Setup/StockQuery.cpp:821` | L12 | `XnStatus XnStockQuery_Corner(...)` | 边界曲线表示 | 角落残料 |
| 16 | `src/Setup/StockQuery.cpp:844` | L12 | `XnStatus XnStockQuery_Reach(...)` | 「特征 → 列」几何映射 | 可达性查询 |
| 17 | `src/Setup/StockQuery.cpp:861` | L12 | `XnStatus XnStockQuery_WallDist(...)` | 边界曲线表示 | 壁距查询 |
| 18 | `src/Setup/StockQuery.cpp:878` | L12 | `XnStatus XnStockQuery_Boundary(...)` | 边界曲线表示 | 边界残料 |
| 19 | `src/Setup/StockQuery.cpp:897` | L12 | `XnStatus XnStockQuery_LayerContour(...)` | 分层体素表示 | 分层轮廓 |
| 20 | `src/Sim/Clash.cpp:355` | L10 | `XnStatus XnSimClash_Check(...)` | 几何后端不可用 | 刀具体积干涉检查 |
| 21 | `src/Sim/Remove.cpp:222` | L10 | `XnStatus XnRemove_Predict(...)` | 残料推进引擎 | 残料预测 |
| 22 | `src/Sim/Remove.cpp:269` | L10 | `XnStatus XnRemove_Apply(...)` | 残料推进引擎 | 残料扣减 |
| 23 | `src/Sim/Remove.cpp:302` | L10 | `XnStatus XnRemove_ResidualContour(...)` | B-Rep 精化 | 残料轮廓输出 |
| 24 | `src/Sim/Sim.cpp:510` | L10 | `XnStatus XnSim_Run(...)`（透传 `stRem`） | 残料推进引擎 | 仿真主循环 |
| 25 | `src/Sim/Sim.cpp:566` | L10 | `XnStatus XnSim_CheckGouge(...)` | 真实几何（刀尖轨迹扫掠体 vs 工件） | 过切检查 |
| 26 | `src/Sim/Sim.cpp:604` | L10 | `XnStatus XnSim_CheckClash(...)` | 真实几何 | 碰撞检查 |
| 27 | `src/Strategy/Strategy.cpp:454` | L6 | `XnStatus XnStrategy_Run(...)` | **不是 XK**：族注册表缺该键的实现 | — |
| 28 | `src/Strategy/families/Contour.cpp:422` | L6 | `XnStatus XnContour_Generate(...)` | 轮廓提取 + 等距 | 3 轴侧铣轮廓 |
| 29 | `src/Strategy/families/ZLevel.cpp:411` | L6 | `XnStatus XnZLevel_Generate(...)` | 截面提取 | Z-Level 区域清除 |
| 30 | `src/Strategy/families/Pocket.cpp:429` | L6 | `XnStatus XnPocket_Generate(...)` | 区域构造 | 3 轴挖槽 |
| 31 | `src/Strategy/families/HSM.cpp:497` | L6 | `XnStatus XnHsm_Generate(...)` | 区域提取 | HSM 区域清除 |
| 32 | `src/Strategy/families/Rest.cpp:514` | L6 | `XnStatus XnRest_Generate(...)` | 残料查询 | 残料加工 |
| 33 | `src/Strategy/families/Flowline.cpp:489` | L6 | `XnStatus XnFlowline_Generate(...)` | 目标面集 + 法向场 | 平行流线铣 |
| 34 | `src/Strategy/families/Swarf.cpp:372` | L6 | `XnStatus XnSwarf_Generate(...)` | 型面法向场 | 摆线铣 |
| 35 | `src/Strategy/families/Spiral.cpp:387` | L6 | `XnStatus XnSpiral_Generate(...)` | 轮廓内偏 + 障碍 | 螺旋铣 |
| 36 | `src/Strategy/families/Trochoid.cpp:480` | L6 | `XnStatus XnTrochoid_Generate(...)` | 截面提取 + 等距 | 摆线/螺旋插补 |
| 37 | `src/Strategy/families/Parallel.cpp:413` | L6 | `XnStatus XnParallelStrat_Generate(...)` | 投影交集求取 | 平行投影加工 |
| 38 | `src/Strategy/families/MultiAxis.cpp:624` | L6 | `XnStatus XnMultiAxis_Generate(...)` | 曲面法向 + 刀轴 | 5 轴定位加工 |
| 39 | `src/Strategy/families/MultiAxis.cpp:430` | L6 | `XnStatus XnMultiAxis_ClassifyProbe(...)` | **不是 XK**：级别 2 探测回调契约未冻结（07 篇 D-08） | — |

> ⚠️ **已订正（2026-10-23，W272；上表原样保留作考古线索）**：上表 **#16
> `XnStockQuery_Reach`**（`src/Setup/StockQuery.cpp`）原把「真正缺什么」写作
> 「**「特征 → 列」几何映射**」⇒ **该表述已过期**（W272 已把该入口由**诚实桩改为真实
> 实现**）⇒ ⇒ **要分成两件事写**：
> - ★ **算法侧：已通，且不必等 XK** —— 它的「特征 → 列」是 `XnUnreach.at`
>   （零件系位置代表点）→ `locateColumn`（**O(1)**）⇒ **纯 XN 侧、不依赖 XK**
>   （本仓 `src/Setup/StockQuery.cpp` 文件头即如此表述）；
> - ★ **数据侧：真实零件的不可达报告来源仍待 XK** —— `XnGeomSet` 的**不可达特征**在
>   **无 XK 构型**下是桩 ⇒ ⇒ **算法已通、真实数据仍待 XK**（台账 D-262 已记此两分）。
> ⇒ ⇒ 故「**接入 XK 才能实现 Reach**」的**因果表述不准确**：算法侧从来就不必等 XK。
> ⇒ **本表其余行不动**（#16 仍在 B2 —— 它仍有「要等 XK 的那部分」，见 §2.3 订正块）。

### 2.3 两档归类

**档 A —「接入 XK 即可解锁」：23 条**（其中 3 条是文件内静态辅助，非公共入口）
= #1 #2 #3 #4 #5 #6 #7 #8 #9 #10 #13 #20 #21 #22 #23 #24 #25 #26 #28 #29 #30 #31 #36
—— XK 已有对应**真实实现**（非桩），XN 侧只需调用 + 簿记。
⇒ 公共入口 **20 个**（扣掉 #4/#5/#6 三个静态辅助）。

**档 B —「接入 XK 后仍有缺口」：15 条**

- **B1 缺的不是 XK，是 XN 内部机制/契约（3 条）**：#12（L6 策略分派机制）、
  #27（族注册表缺该键）、#39（级别 2 探测回调契约未冻结，07 篇 D-08）。
  ⇒ **这 3 条与 XK 接入完全无关，XK 接入不会让它们前进**，应单独排期。
  （原 #11「设备未接入」已由 L11 实施组实现并撤销。）
- **B2 XK 给了能力，但 XN 侧还缺映射/表示层（12 条）**：
  #14「面 → 列」映射、#15/#17/#18「边界曲线那半边表示」、#16「特征 → 列」映射、
  #19「分层体素那半边表示」、#32 残料查询、#33/#34 型面法向场、
  #35 轮廓内偏 + 障碍、#37 投影交集求取、#38 曲面法向 + 刀轴。
  ⇒ 需要 XK 提供能力**之后**，再补 XN 侧的索引/表示层。

**核对**：A 23 + B1 3 + B2 12 = **38** ✓（与 2.1 总数一致；#11 已撤销）。
其中 A 的 23 条含 3 条文件内静态辅助 ⇒ **公共入口：A 20 + B 15 = 35** ✓。

> ⚠️ **W297 订正（2026-10-23；上文原样保留作考古线索）**：上面那句
> **「A 23 + B1 3 + B2 12 = 38 ✓（与 2.1 总数一致）」**的**后半句「与 2.1 总数一致」
> 已不成立** —— **两个 38 本就是不同轴**，今日实测二者**不相等**：
> - **§2.1 的总数** = 「`XN_NOT_IMPLEMENTED` **返回点**数」⇒ 今日实测 **39**（见 §2.1 订正块）；
> - **本节的 38** = 「§2.2 **编号清单**的行数」（#1~#39 去掉已撤销的 #11）⇒
>   这是**清单规模**，**不是**返回点计数。
>
> ⇒ ★ **39 ≠ 38 是正常的（不是笔误）**：清单是 2026-10-20 的**枚举快照**，
> 而返回点数**随落码实时漂移** ⇒ **两者都须以实测为准**。
> ⇒ ★ **A/B 归类（23 / 3 / 12）是清单快照的归类** ⇒ 其**各条**的今日状态**已漂移**
> （§6 阶段 1 订正块已确认 **#1 `XnPrep_AskTol`**、§2.2 订正块已确认
> **#16 `XnStockQuery_Reach`** 已转为真实实现）⇒ ⇒ **「公共入口 35」是快照数，不是今日数**。
> - **复算命令**：
>   ```
>   awk '/^### 2\.2/,/^### 2\.3/' docs/XK接入评估.md | grep -c '^| [0-9]'   # §2.2 清单行数（今日 38，不含已撤销的 #11 行）
>   grep -rn 'return XN_NOT_IMPLEMENTED' src --include=*.cpp | wc -l   # 今日 39
>   ```

> ★ **本文顶部的「桩点计数口径卡」（2026-10-25）已取代本块的条数** ⇒ 上面的「**39**」**已作废** ⇒ **不在此处另抄一份**。
> ⚠️ **已订正（2026-10-23，W272；上段原样保留作考古线索）**：上段把 **#16** 列为
> **B2**「XK 给了能力，但 XN 侧还缺映射/表示层」⇒ **#16 留在 B2 的「真正缺什么」已过期**：
> **其算法侧已实现且不必等 XK**（`XnUnreach.at` → `locateColumn`，O(1)，纯 XN 侧）
> ⇒ ⇒ **#16 留在 B2 的理由应改写为「缺的是『真实零件的不可达报告来源』**
> （`XnGeomSet` 的不可达特征在无 XK 构型下是桩）⇒ **算法已通、真实数据仍待 XK**」
> ⇒ ⇒ **B2 的条数与「A 23 + B1 3 + B2 12 = 38」的核对不变**
> （#16 仍有「要等 XK 的那部分」⇒ 归类不变，变的只是**缺什么的性质**）。

### 2.4 优先级建议（解锁的用户价值 × 实现难度）

| 优先级 | 入口 | 理由 |
|---|---|---|
| **P0** | #3 `XnGeomPrep_Build` | L4 门面主入口，**下游 11 个族策略全部依赖它**；不实现则 L6 整族无法解锁 |
| **P0** | #1 `XnPrep_AskTol` | 容差是所有判据的复现性根基（`GeomSet.h:115` `tolEff`），成本最低 |
| **P1** | #7/#8/#9/#10 毛坯四件套 | 毛坯/余量/装夹是所有加工任务的**前置**，用户立刻可见 |
| **P1** | #28/#29/#30/#31 3 轴族（Contour/ZLevel/Pocket/HSM） | 覆盖面最大的 4 个 3 轴策略，XK 侧能力齐备（截面 `Algo/Edit/Section.h:118`、等距 `Algo/Offset.h:122`、布尔 `Algo/Boolean.h`） |
| **P2** | #20/#25/#26 仿真三件套 | 安全性相关；但依赖 #21/#22 残料推进先落地 |
| **P2** | #33/#34/#35/#36/#37/#38 高级族 | 价值高但依赖 P1 的几何集与容差 |
| **P3** | #4/#5/#6 三个内部辅助 | 随 P0 一起解，不单独排期 |

---

## ③ 接入的契约面影响

### 3.1 结论先行：**接入不要求解冻 ABI**

XN 的公共头**没有任何一个字段是"几何类型"**。所有几何引用都是 64 位不透明整数
`XnHandle`，且契约注释已经写明它承载的是「XK 体的外部引用句柄」：

| 证据 | 位置 |
|---|---|
| `XnHandle body; ///< XK 零件体（原始，未简化）的外部引用句柄` | `include/XN/GeomPrep/GeomSet.h:98` |
| `XnHandle sewBody; ///< 缝合/治愈后体的外部引用句柄；0 = 未缝合` | `include/XN/GeomPrep/GeomSet.h:99` |
| `XnHandle stock; ///< 毛坯模型引用` | `include/XN/GeomPrep/Stock.h:86` |
| `XnHandle geomSet; ///< 面下标所属几何集` | `include/XN/Setup/StockQuery.h:129`、`:153` |
| 「**两套句柄互不通用，不做兼容混用**——跨 XN/XK 的引用一律经『外部引用』对象解引用，不共享句柄」 | `include/XN/Core/Handle.h:21-24` |
| 「`XN_STORE_BODY = 1` ///< 外部几何实体（**XK Body / 网格**；毛坯、夹具、零件体）」 | `include/XN/Core/Store.h:81` |
| 「与 XK `XkFault` 同构」 | `include/XN/GeomPrep/GeomSet.h:82` |
| 「`XnGeomSet` **引用** XK 的几何……**不复制**几何数据」 | `txt/XN/04_几何准备设计.md:271-273` |

**关键证据**：`XN_STORE_BODY` 这个实体类别**已经存在于冻结的 ABI 里**，
且其语义注释就写着「XK Body / 网格」。⇒ **桥接槽位（外部引用实体）已预留**，
接入不需要新造类型、不需要改任何已有结构体的字段。

### 3.2 接入点的现状

| 项 | 现状 | 证据 |
|---|---|---|
| 构建期开关 | `option(XN_WITH_XK "链接同族几何内核 XK（L2 以上各层的几何来源）" ON)` —— **默认 ON** | `CMakeLists.txt:31` |
| 编译期宏 | `target_compile_definitions(xn_geomprep PUBLIC XN_HAVE_XK=1)` | `CMakeLists.txt:330` |
| 头内 `#ifdef` | **刻意没有**：4 个 GeomPrep 公共头都注明「本头刻意**不 `#ifdef`**——条件只约束实现，不约束契约」 | `include/XN/GeomPrep/GeomSet.h:26`、`Prep.h:41`、`Stock.h:34`、`Defeature.h:29` |
| 宏的传播面 | `xn_geomprep` PUBLIC 链接 ⇒ L5/L7/L10/L11/L12 经 `xn_motion → xn_setup/xn_strategy/xn_sim/xn_plan/xn_io` 全部继承 | `CMakeLists.txt:275,287,290,293,299,315,318` |
| 链接目标 | 仅 `XK::xk_core` 一个 | `CMakeLists.txt:329` |

⇒ **接入点在设计层是完备的**（宏已接好、公共头已几何无关、桥接实体类别已预留），
**缺的只是「让 XK 真的能被找到并链上」**（见 ④）。

> ⚠️ **W297 订正（2026-10-23；上表原样保留作考古线索）**：上表**两行已过期**
> （「构建期开关」「链接目标」；第三行「编译期宏」**仍成立**）——
> **接入点不再是「缺的」**：它**早已接通**。
>
> | 表行 | 原写（**保留**） | 今日实测（**以实测为准**） | 复算命令 |
> |---|---|---|---|
> | 构建期开关 | `option(XN_WITH_XK "…" ON)` —— **默认 ON** | **默认已改 `OFF`**（D-45 纪律）⇒ 「默认 ON」**已过期**。★ **归属提交以实测为准**：`git log --oneline -S'option(XN_WITH_XK' -- CMakeLists.txt` ⇒ 改 `ON`→`OFF` 的是 **`5198a30`**（D-45 同批） | `grep -n 'option(XN_WITH_XK' CMakeLists.txt` |
> | 链接目标 | 仅 `XK::xk_core` 一个 | **`XK::xk_core` ＋ `XK::xk_mesh`** ⇒ 「仅一个」**已过期**（网格能力已链入；同属 `5198a30`） | `grep -n 'target_link_libraries(xn_geomprep' CMakeLists.txt` |
> | 编译期宏 | `target_compile_definitions(xn_geomprep PUBLIC XN_HAVE_XK=1)` | **仍成立**（未变） | `grep -n 'XN_HAVE_XK=1' CMakeLists.txt` |
>
> - ⇒ ★ **「默认 ON ＋ 找不到就静默降级」的历史组合已被 D-45 拆除**：
>   默认 **`OFF`**（要接必须显式 `-DXN_WITH_XK=ON`）＋ `ON` 而找不到 XK 时**硬失败**
>   （见 §4.1 的 **G4 订正行**）⇒ ⇒ **本表首行与 §4.1 的 G4 判词现已互相一致**
>   （原文两处互相打架，本波一并消解）。
> - ⇒ **行号会漂**（今日实测：`CMakeLists.txt:44` / `:419`）⇒ **一律以命令输出为准**。

### 3.3 需要新增的契约面（**唯一一处**）

若要把「外部引用」的解引用能力暴露成公共 API（例如
`XnStatus XnBody_Resolve(XnHandle xref, ...)`），则是**纯追加**：

- 新增 1 个公共头 `include/XN/Core/XRef.h`（或并入既有 `Store.h`）；
- 新增 1 个函数声明 + 可能 1 个 `structSize` 化结构体；
- **不动任何既有结构体的字段、不动任何既有枚举的既有值**（`XnStoreClass` 已有
  `XN_STORE_BODY = 1`，**不需要新加枚举值** ⇒ 连枚举都不动）。

**ABI 代价**：`tools/abi.py` 快照会**新增条目**（漂移量 = 新增的声明数），
不产生任何**既有条目变更**。按 AGENTS.md §3.5「只追加不重排」，这属**合规**变更。
基线 `0.1.0` **尚未发布** ⇒ 此刻追加**零成本**。

> ⚠️ **W297 订正（2026-10-23；上文原样保留作考古线索）**：上句**已过期** ——
> **XN 版本已递增、ABI 基线已发布并重拍** ⇒ **「零成本」的前提（基线未发布）不再成立**：
> - **实测**：`CMakeLists.txt` 的 `project(XN … VERSION …)` 现为 **`0.4.0`**；
>   基线文件 **`docs/ABI/XN_0.4.0-abi.txt`** **已存在**（抬头 `version: 0.4.0`）
>   ⇒ ⇒ **基线已发布**，追加公共声明**不再零成本**（须走 api-review 流程更新基线）。
> - ⇒ ★ **版本号与基线文件名一律不写死**（路径含版本 ⇒ 必然随版本变）：
>   基线路径由 `CMakeLists.txt` 的 `XN_ABI_BASELINE`（`docs/ABI/XN_<version>-abi.txt`）
>   拼出、`tools/abi.py` 的版本串**从 `CMakeLists.txt` 派生** ⇒ **以实测为准**。
> - **复算命令**（**版本无关**）：
>   ```
>   grep -n 'project(XN' -A2 CMakeLists.txt          # 版本串
>   ls docs/ABI/                                     # 现行基线文件名
>   python3 tools/abi.py --root . --check --baseline "$(ls docs/ABI/XN_*-abi.txt)"
>   ```

### 3.4 对 ABI 冻结的最终判断

> **不要求解冻。** 接入 XK 的 ABI 增量 = 「可选的新增公共声明」，
> 既有 1302 条契约（`tools/abi.py --check` 实测：`63 个公共头 / 1302 条契约`）
> **一条都不需要改**。
>
> **唯一需要负责人裁决的例外**：若决定把 XK 的类型（如 `XkBody`）**直接**放进
> XN 公共头，那就必须解冻（且会把 XK 的 ABI 传染进 XN）。**强烈建议不走这条路**——
> 保持「公共头只放 `XnHandle`、XK 头只在 `src/**` 里 include」，
> 这样 D001 白名单也保持空集（见 ④）。

> ⚠️ **W297 订正（2026-10-23；上文原样保留作考古线索）**：上段那个
> **「既有 1302 条契约（`63 个公共头 / 1302 条契约`）」已过期** —— **裸数必然随落码漂**
> ⇒ 按本文 `:31-34` 自己的纪律（「**不写死**」/以实测为准）改为「**以实测为准 ＋ 复算命令**」：
>
> - **今日实测**（2026-10-23，WSL）：**65 个公共头 / 1372 条契约**
>   （分段：`[MACRO] 136` ＋ `[ENUM] 648` ＋ `[STRUCT] 228` ＋ `[TYPEDEF] 14` ＋ `[FUNC] 346`），
>   且**工作树与基线零漂移**（`abi.py --check` ⇒ `ABI OK（门禁 G5：无漂移）`）。
>   ⇒ **这个数会变** ⇒ **下表不写死**，只给**复算命令**：
>
> | 项 | 事实源 | 复算命令 |
> |---|---|---|
> | 公共头数 | 现行基线抬头 `headers:` 行 | `grep '^headers:' docs/ABI/XN_*-abi.txt` |
> | 契约条数 | 现行基线各段标题 `[MACRO] n` / `[ENUM] n` / … | `awk '/^\[/{gsub(/\]/,"",$2); s+=$2} END{print "契约总数="s}' docs/ABI/XN_*-abi.txt` |
> | 是否漂移 | 门禁 G5 | `python3 tools/abi.py --root . --check --baseline "$(ls docs/ABI/XN_*-abi.txt)"` |
>
> - ★ **路径含版本 ⇒ 不写死**：基线文件名随 `CMakeLists.txt` 的 `project(XN … VERSION …)`
>   递增 ⇒ 上表命令一律用 **`docs/ABI/XN_*-abi.txt` 通配**（版本无关、跨版本可跑）。
> - ⇒ ★ **「既有 N 条契约一条都不需要改」这句话的**结构性结论仍成立**
>   （追加式变更 ⇒ 既有条目不改），**只有那个裸数过期**。

---

## ④ 构建与工程联动

### 4.1 XN 侧 CMake 现状

```cmake
# CMakeLists.txt:31
option(XN_WITH_XK "链接同族几何内核 XK（L2 以上各层的几何来源）" ON)

# CMakeLists.txt:326-338
if(XN_WITH_XK)
    find_package(XK CONFIG QUIET)
    if(XK_FOUND)
        target_link_libraries(xn_geomprep PUBLIC XK::xk_core)
        target_compile_definitions(xn_geomprep PUBLIC XN_HAVE_XK=1)
        message(STATUS "XN: 已接入几何内核 XK ${XK_VERSION}")
    else()
        message(WARNING "XN: 未找到 XK。L0/L1 仍可完整构建；L2 以上各层将缺少几何来源。...")
    endif()
endif()
```

> ⚠️ **W297 订正（2026-10-23；上面的代码块原样保留作考古线索）**：该代码块是
> **2026-10-20 的快照**，**四处已过期** ⇒ 今日实测（`CMakeLists.txt`）：
> ① `option(XN_WITH_XK …)` 的默认值 **ON ⇒ OFF**；② `target_link_libraries` **加上了
> `XK::xk_mesh`**；③ `else()` 分支由 `message(WARNING)` **改为 `message(FATAL_ERROR)`**
> （D-45：拒绝静默降级）；④ 整块的**行号已漂**（今日实测 `CMakeLists.txt:44` /
> `:415-432`，不再是 `:31` / `:326-338`）。
> **复算命令**：
> ```
> grep -n 'option(XN_WITH_XK' CMakeLists.txt
> grep -n 'target_link_libraries(xn_geomprep' CMakeLists.txt
> sed -n '415,432p' CMakeLists.txt
> ```

**开关接好了，但当前必然落空。** 实测与缺口：

| # | 缺口 | 证据 | 后果 |
|---|---|---|---|
| **G1** | XK **没有 `install()` / `export()`**，不产出 `XKConfig.cmake` | `XK/CMakeLists.txt` 全文无 `install(` / `EXPORT` / `NAMESPACE` / `Config.cmake` | `find_package(XK CONFIG)` **永远失败** |
| **G2** | XK **没有 `XK::` 命名空间别名** | `XK/CMakeLists.txt:68` 只有 `xk_comp_${c}` 别名；全文无 `XK::` | 即使找到包，`XK::xk_core` 目标不存在 ⇒ CMake 配置期报错 |
| **G3** | 只链 `XK::xk_core`，**网格能力在 `xk_mesh`** | `XK/CMakeLists.txt:72`(core)、`:293`(mesh)、`:303`(io) | 三角化/BVH 接入须再链 `xk_mesh` |
| **G4** | `else()` 分支是 `message(WARNING)`，**不是 `FATAL_ERROR`** | `CMakeLists.txt:333-336` | ⚠ **静默降级**：默认 `ON` 却可能配成"无几何"，构建照样成功，全部几何入口静默返回 `XN_NOT_IMPLEMENTED` ⇒ 违反 AGENTS.md「覆盖披露上到门面」 |
| **G5** | XK 的 `project(XK VERSION 0.4.0)` 与 `XK.h` 的 `XK_VERSION_MINOR 11`（0.11.0）**不一致** | `XK/CMakeLists.txt:11` vs `XK/include/XK/XK.h:132` | 版本对账失真；`${XK_VERSION}` 打印出来的数是错的 |
| **G6** | XK **未设 `-ffp-contract=off`** | `XK/CMakeLists.txt:319,327` 的旗只有 `-Wall -Wextra -Werror -fno-exceptions -fno-rtti`(+Wpedantic) | 见 ⑤ |

> ⚠️ **W297 订正（2026-10-23；上表原样保留作考古线索）**：上表 **G1/G2/G3/G4/G5/G6
> 六条缺口，今日实测已全部闭合或过期** ⇒ **正文表与抬头订正块现已一致**
> （原文两处打架的地方，本波一并消解）。逐条订正如下：
>
> | # | 原判（**保留**） | 今日实测（**以实测为准**） | 复算命令 |
> |---|---|---|---|
> | **G1** | XK 没有 `install()`/`export()` ⇒ `find_package(XK CONFIG)` **永远失败** | **已闭合**：XK 侧**已产出可安装的 CMake 包**（`install(TARGETS … EXPORT XKTargets)` ＋ `install(EXPORT XKTargets … NAMESPACE XK::)` ＋ `XKConfig.cmake`）⇒ 「永远失败」**已过期** | `grep -n 'install.TARGETS\|install.EXPORT\|NAMESPACE XK::\|XKConfig.cmake' <XK 仓>/CMakeLists.txt` |
> | **G2** | XK 没有 `XK::` 命名空间别名 ⇒ 目标不存在 | **已闭合**：XK 侧**已产出 `XK::` 别名**（`XK::xk_core` / `XK::xk_mesh` / `XK::xk_io`）⇒ 「目标不存在」**已过期** | `grep -n 'XK::xk_core\|XK::xk_mesh\|XK::xk_io' <XK 仓>/CMakeLists.txt` |
> | **G3** | 只链 `XK::xk_core`，网格能力在 `xk_mesh` ⇒ 须再链 `xk_mesh` | **已闭合**：XN 侧**已链两者**（`XK::xk_core XK::xk_mesh`）⇒ 缺口**已过期** | `grep -n 'target_link_libraries.xn_geomprep' CMakeLists.txt` |
> | **G4** | `else()` 是 `message(WARNING)` ⇒ ⚠ **静默降级** | **已闭合**：`else()` 现为 **`message(FATAL_ERROR "XN: XN_WITH_XK=ON 但未找到几何内核 XK —— 拒绝静默降级（D-45）。…")`** ⇒ 「静默降级」**已过期**（默认亦已改 `OFF`，见 §3.2 订正块） | `sed -n '415,432p' CMakeLists.txt` |
> | **G5** | XK 的 `project(XK VERSION 0.4.0)` 与 `XK.h` 的 `XK_VERSION_MINOR 11` **不一致** | **已闭合**：XK 的 `project(XK VERSION …)` 与 `XK.h` 的 `XK_VERSION_MAJOR/MINOR/PATCH` **今日一致** ⇒ 「版本对账失真」**已过期**。★ **版本号不写死**（随 XK 演进漂移） | `grep -n 'project.XK VERSION' <XK 仓>/CMakeLists.txt` ／ `grep -n 'XK_VERSION_MAJOR\|XK_VERSION_MINOR\|XK_VERSION_PATCH' <XK 仓>/include/XK/XK.h` |
> | **G6** | XK **未设 `-ffp-contract=off`** | **已闭合**：XK 侧**已全局补上** `add_compile_options(-ffp-contract=off)`（MSVC 分支用 `/fp:strict`）⇒ **见 §5.1 的 F-5 订正行** | `grep -n 'ffp-contract' <XK 仓>/CMakeLists.txt` |
>
> - ★ **`<XK 仓>` = `/mnt/e/MiniMax/XK`**（XK 仓是 `123/` 的**上一层**，不是 XN 的同级）。
> - ⇒ ★ **本波把「正文表」与「抬头订正块」对齐**：抬头已承认 G1/G2 已过期（①），
>   但正文表仍写「永远失败 / 目标不存在」⇒ **本波以 ★ 订正行补齐**，
>   **原文六行一字未改**（保留作考古线索）。

### 4.2 XK 仓的构建方式（实测）

- CMake + Ninja 可用；`cmake_minimum_required(VERSION 3.20)`，`project(XK VERSION 0.4.0 LANGUAGES CXX)`，
  C++20（`XK/CMakeLists.txt:10-13`）。
- **实测**（独立 `/tmp` 目录，**未在 XK 仓内留下任何产物**）：

  ```
  cmake -S /mnt/e/MiniMax/XK -B /tmp/xk_probe_20261020 -G Ninja \
        -DCMAKE_BUILD_TYPE=Dev -DXK_WITH_GTEST=OFF      # → Configuring done / Generating done
  cmake --build /tmp/xk_probe_20261020 -j 8             # → [250/250] 退出码 0
  ```
  产物：`libxk_core.a`（2,676,198 B）、`libxk_io.a`（382,256 B）、`libxk_mesh.a`（61,418 B）。
  **无 `XKConfig.cmake`、无 `XK::` 别名**（与 G1/G2 一致）。
- 另有 `xk_tests` / `xk_bench` / `xk_fuzz` / `xk_snapshot` 四个可执行目标
  （`XK/CMakeLists.txt:423,434,447,456`）。
- GoogleTest 走 `FetchContent` 联网拉取（`XK/CMakeLists.txt:56-61`）⇒ 离线环境须
  `-DXK_WITH_GTEST=OFF`（实测本次即如此关闭）。

> ⚠️ **W297 订正（2026-10-23；上文原样保留作考古线索）**：本节是 **2026-10-20 的探针快照**，
> 其中两处**已过期**：
> - **「`project(XK VERSION 0.4.0 LANGUAGES CXX)`」已过期** ⇒ XK 版本持续演进
>   ⇒ ★ **版本号不写死**（与本文 `:31-34` 同纪律）；复算：
>   `grep -n 'project.XK VERSION' <XK 仓>/CMakeLists.txt`。
> - **「无 `XKConfig.cmake`、无 `XK::` 别名（与 G1/G2 一致）」已过期** ⇒ XK 侧**已产出**
>   可安装的 CMake 包与 `XK::` 别名（见 §4.1 的 G1/G2 订正行）⇒ **本行与 G1/G2 的原判
>   同属 2026-10-20 快照**，今日以 §4.1 订正行为准。
> - ⇒ ★ **本节其余内容（构建方式、`FetchContent` 需联网、产物名）本波未复核**
>   （XK 仓本波只被授权读 `CMakeLists.txt` 与版本行）⇒ **不作为今日事实源**。

### 4.3 门禁在 `XN_WITH_XK=ON` 下的预判

**当前基线实测**（`XN_WITH_XK=OFF`）：

| 门禁 | 实测结果 |
|---|---|
| `depscan.py` | 0 违规（63 公共头 / 13 层 / IR 面 L4.5） |
| `plancheck.py` | 0 违规 / 2 告警（L016 软阈：Strategy 头 13 个、families 源 11 个超软阈） |
| `lint.py` | 0 违规 + 9 豁免复现（**注**：调研早期实测为 1 违规——`src/Setup/Setup.cpp:481` 注释引用未定义标识符 `XnPlan_CondHolds`——同期被并行工作组修掉；**与 XK 无关**） |
| `abi.py --check` | OK，63 头 / **1302** 条契约无漂移 |

> ⚠️ **W297 订正（2026-10-23；上表原样保留作考古线索）**：上表 `abi.py --check` 行的
> **「63 头 / 1302 条契约」已过期** —— 裸数必然随落码漂 ⇒ 改为「**以实测为准 ＋ 复算命令**」：
> - **今日实测**（2026-10-23，WSL）：**65 个公共头 / 1387 条契约**，**无漂移**
>   （`abi.py --check` ⇒ `ABI OK（门禁 G5：无漂移，对基线 docs/ABI/XN_0.4.0-abi.txt）`）。
> - **复算命令**（**版本无关**，基线文件名用通配）：
>   ```
>   grep '^headers:' docs/ABI/XN_*-abi.txt
>   awk '/^\[/{gsub(/\]/,"",$2); s+=$2} END{print "契约总数="s}' docs/ABI/XN_*-abi.txt
>   python3 tools/abi.py --root . --check --baseline "$(ls docs/ABI/XN_*-abi.txt)"
>   ```
> - ★ **上表其余三行（`depscan`/`plancheck`/`lint`）本波未复核** ⇒ 仍属快照数，
>   **一律以 §⑧ 复跑为准**。

⚠ **基线会漂**：调研期间 `src/` 源文件数由 152 增至 154（并行工作组落码），
`lint.py` 违规数由 1 变 0。⇒ **表中的数字是 2026-10-20 某一时刻的快照**，
复跑 ⑧ 节命令取最新值。

**`XN_WITH_XK=ON` 后的预判：**

| 门禁 | 预判 | 依据 |
|---|---|---|
| **D001** | ⚠ **会新增违规** —— 任何在 **XN 公共头** 里 `#include "XK/..."` 都会报红 | `tools/depscan.py:202-205`：`if inc_path not in XK_HEAD_WHITELIST` 即违规；而 `XK_HEAD_WHITELIST: set[str] = set()`（`depscan.py:124`）**当前是空集** |
| **D001 的规避** | ✅ **XK 头只在 `src/**` 里 include** ⇒ D001 零违规 | `header_tree()`（`depscan.py:140-152`）**只遍历 `include/XN`**，D001/D007 **不扫 `src/`** |
| **D002** | ✅ 无新违规 | D002 判的是 XN 内部层序（`depscan.py:131`）；XK 是外部库，不参与层号判定 |
| **D003** | ✅ 无新违规 | 同层横向直连判据针对 `XN/` 头 |
| **D006** | ✅ 无新违规，但**有一条约束** | D006 扫 XK 的 `include/`+`src/` 找 `\bXn[A-Z]\w+`（`depscan.py:329`）⇒ **接入期间不得往 XK 提交任何含 `XnXxx` 符号的代码或注释**（哪怕只是注释） |
| **D007** | ✅ 现状无违规，但**有一条命名约束** | D007 只匹配 `class/struct Xn*<Sym>*` 类型声明（`depscan.py:272`），符号表 `XK_OWNED_SYMBOLS = ("Bvh","BVH","Boolean","Offset","Section","Triangul","Intersection","Intersect")`（`depscan.py:120-121`）⇒ **XN 侧不得新建名字含这些词的 `Xn*` 类型**（如 `XnBvhCache`、`XnSectionIndex`、`XnOffsetResult` 会判红） |
| **plancheck** | ⚠ 需注意 | 新增 `src/` 文件须带 L007 盒式头 11 字段；L015「include 层升序」对新增文件的 include 顺序有要求 |
| **lint** | ✅ 已有豁免 | `XN_HAVE_XK` 已在 `tools/lint-bless.txt:23-26` 登记 4 处（Defeature/GeomSet/Prep/Stock 头） |
| **abi** | ✅ 无漂移（若公共头不变） | 见 ③.4 |

**结论**：门禁侧**没有硬阻塞**——只要遵守两条纪律：
① **XK 头只进 `src/**`，不进 `include/XN/**`**（D001 免登记、ABI 零漂移）；
② **XN 侧不新建含 XK 专属词（`Bvh`/`Boolean`/`Offset`/`Section`/`Triangul`/`Intersect`）的 `Xn*` 类型名**（D007）。

---

## ⑤ 确定性风险（重点）

### 5.1 逐项核对表（全部为 XK 仓内实测）

| 维度 | XN 铁律 | XK 实测证据 | 判定 |
|---|---|---|---|
| `sincos` | 禁 | `grep -rn 'sincos' src include` → **0 命中** | ✅ 合规 |
| 随机数 | 禁（种子须固定） | `grep -rn 'rand()\|srand\|std::mt19937\|random_device\|drand48' src` → **0 命中** | ✅ 合规（**根本不用随机数**） |
| 哈希迭代序依赖 | 禁 | `grep -rn 'unordered_map\|unordered_set' src include` → **0 命中**；唯一的 `std::hash` 是 `std::hash<std::thread::id>`（`XK/src/Core/Service/Thread.cpp:111`），用途是「线程 id → POD 整数」，**不是迭代序** | ✅ 合规 |
| 排序序依赖 | 禁非升序遍历 | `grep -rn 'std::sort\|std::stable_sort' src` → **0 命中**；`std::map`/`std::set` → **0 命中** | ✅ 合规（无不稳定排序、无有序容器迭代序） |
| 浮点归约顺序 | 固定 | 全仓**无 `std::atomic<double>`/`atomic<float>`**；所有 atomic 均为整型（`Thread.cpp:72-74,465-468,560-563,614-617`） | ✅ 无原子浮点累加 |
| 并行执行序 | 固定 | `XkParallel_For` 用**原子游标动态取号**（`Thread.cpp:503` `cursor->fetch_add`）⇒ **完成顺序不可预测**；XK 头**明文承认**（`XK/include/XK/Core/Thread.h:125-126`「唯一差别是完成顺序不可预测」） | ⚠ **执行序不确定**（结果仍须由调用方保证） |
| 失败可复现 | — | 失败下标**取最小者**：`Thread.cpp:466` 注释「失败下标（取最小者，结果可复现）」，实现为 CAS-min 循环 `Thread.cpp:482-493` | ✅ 可复现 |
| 分块合并纪律 | — | XK 的做法是**块私有缓冲 + 按块序合并**，头注明写「输出与串行逐位一致（无原子累加、无共享 push_back）」 | ✅ 合规，**XN 应照抄此模式** |
| `-ffp-contract=off` | **强制**（ADR-9，`txt/XN/00_总纲与架构设计.md:167`） | XK 的 `CMakeLists.txt:319,327` 旗串为 `-Wall -Wextra -Werror -fno-exceptions -fno-rtti`(+Wpedantic)，**无 `-ffp-contract=off`**；`grep -rn 'ffp-contract' txt/XK/*.md` → **0 命中** | ❌ **缺口（唯一实锤）** |
| `-ffp-contract=off` ★ **W297 订正（2026-10-23）** | **强制**（同上行铁律） | ★ **原判已过期**：XK 侧 `CMakeLists.txt` **已补** `add_compile_options(-ffp-contract=off)`（**目录级全局旗**，位于**第一个 `add_library` 之前** ⇒ 覆盖 xk_core / xk_mesh / xk_io 与全部测试、基准 TU；MSVC 分支用等价旗 `/fp:strict`）⇒ ⇒ **缺口已闭合**。**复算命令**：`grep -n 'ffp-contract' <XK 仓>/CMakeLists.txt`（`<XK 仓>` = `/mnt/e/MiniMax/XK`） | ✅ **已闭合**（原「❌ 缺口（唯一实锤）」**已过期**） |

> ⚠️ **W297 订正（2026-10-23；上表原样保留作考古线索）**：上表**最后一行是本波唯一
> 改判的判定** ⇒ **§5.1 的 `-ffp-contract=off` 缺口从「❌ 唯一实锤」变为「✅ 已闭合」**。
> ★ **同时**：本表**其余各行的 XK 仓内证据（`sincos`／随机数／`unordered_*`／排序／
> 原子浮点／`XkParallel_For`／失败取最小者／块私有缓冲）本波未复核**
> （XK 仓本波只被授权读 `CMakeLists.txt` 与版本行）⇒ **它们仍属 2026-10-20 快照**，
> **不作为今日事实源**。

### 5.2 `-ffp-contract=off` 缺口的实际后果

> ⚠️ **W297 订正（2026-10-23；本节原样保留作考古线索）**：**本节所述的「缺口」已闭合**
> ⇒ 标题里的「缺口」在今日**不再成立**（§5.1 订正行已改判 ✅）。本节保留作为
> **「为什么这个旗必须由 XK 侧自己加」**的论证（该论证**依然有效**：
> XK 是独立静态库 ⇒ **下游项目管不到 XK 的 TU** ⇒ 该旗只能加在 XK 仓自己身上）。
> ⇒ ★ **下方「修法 (a)」已完成**（XK 侧 `CMakeLists.txt` 已含
> `add_compile_options(-ffp-contract=off)`）⇒ ⇒ **(a) 已满足，(b) 降级为可选加固**。
> **复算命令**：`grep -n 'ffp-contract' <XK 仓>/CMakeLists.txt`。
> ★ **本节其余内容（XK 侧源码行号、`XK/txt/XK/*.md` 的断言出处）本波未复核**
> （XK 仓本波只被授权读 `CMakeLists.txt` 与版本行）⇒ **不作为今日事实源**。

- XN 自己**有**这个旗：`cmake/XNPlatform.cmake:126` 的 `add_compile_options(-ffp-contract=off)`。
- 但 **XK 是独立的静态库**，其 `.o` 用 XK 自己的旗编译 ⇒
  **`add_compile_options` 是按「本项目」生效的，管不到 XK 的 TU**。
  XN 侧**无法**用 `target_compile_options` 补救——那只作用于本项目编译的目标，
  而 XK 已经是编好的 `.a`。
- 后果：XK 内部的浮点算术（如 `XK/src/Algo/Convex/Sew.cpp` 的有向体积
  `dot(a, cross(b,d))/6` 扇形和）在**启用 FMA 的目标机**上会被编译器收缩成 FMA，
  尾数与串行/无 FMA 机不同。
- ⚠ **而 XK 自己宣称**：「结果与串行逐位一致」（`XK/txt/XK/13_性能基准与验收.md:40`）、
  「TSan 预设常驻；结果与串行逐位一致（确定性并行）断言」（`XK/txt/XK/16_测试规范.md:57`）。
  **该断言只在「同一台机器 + 同一份编译产物」下成立**；跨编译器/跨机器不成立。
  ⇒ 这是**文档断言强于构建保证**的典型缺口。

**修法（只能选 (a) 或 (b)）**：
- **(a) 必做**：在 **XK 侧** `CMakeLists.txt` 补 `-ffp-contract=off`
  （与 XN 的 `cmake/XNPlatform.cmake:126` 对齐）。**这是硬性前置条件。**
- **(b) 兜底**：XN 侧新增门禁，要求 XK 产物在**统一 `-march` 基线**下编译
  （如显式关闭 FMA），并在 CI 中比对「XK 产物哈希」。

### 5.3 另一处需登记的数值行为（非非确定性）

`XK/src/Math/Solve/Pred.cpp:116-119` 在退化区回退 `long double` 精确求值。
`long double` 在 x86-64 上是**确定性的**（扩展精度 IEEE 754），
所以这**不是**非确定性源；但它造成**路径相关的精度不连续**（走快路径 vs 走慢路径结果不同）。
⇒ 影响「同输入同输出」的可复现性叙述，**须在 XN 侧记录**（XN 若对同一几何
在不同容差档下要求逐位一致，会踩到这条）。

### 5.4 结论

> **接入 XK 后，XN 的 P6 确定性断言**（并行结果与串行逐位一致）**仍成立，但需附加 5 条约定**。
> ~~前提是 §5.2 的 `-ffp-contract=off` 被补齐——**否则该断言只在单机单产物下成立**。~~
> ★ **W297 订正（2026-10-23）**：上面那句**前提已失效** ⇒ **以删除线保留作考古线索**：
> **该前提**（§5.2 的 `-ffp-contract=off` 被补齐）**已满足** —— XK 侧 `CMakeLists.txt`
> 已含 `add_compile_options(-ffp-contract=off)`（**目录级全局旗**，位于第一个
> `add_library` 之前 ⇒ 覆盖 XK 全部 TU）⇒ ⇒ **本节结论不再带前提**。
> **复算命令**：`grep -n 'ffp-contract' <XK 仓>/CMakeLists.txt`（`<XK 仓>` = `/mnt/e/MiniMax/XK`）。
> ★ **下方 5 条约定的其余各条（XK 侧源码行号、`XK/include/XK/**` 的契约行）本波未复核**
> （XK 仓本波只被授权读 `CMakeLists.txt` 与版本行）⇒ **不作为今日事实源**。

**附加约定（建议写进 XN 的 `txt/XN/23_项目决策记录.md`）**：

1. **硬性前置**：XK 必须以 `-ffp-contract=off` 编译（XK 侧改，见 5.2(a)）。
2. **并行模式**：XN 侧经 `XkSession_SetSmp(XkSession, int enable, int32_t maxThreads, ...)`
   （`XK/include/XK/Session/Session.h:117`）**显式关闭或夹到固定线程数**，
   并固定 `XkParallel_SetMode` 为 `OFF` 或默认的 `ON_DEMAND`（`Thread.cpp:72` 的默认值）；
   **禁用 `XK_PARALLEL_ALWAYS`**——`ALWAYS` 允许内核自选并行路径 ⇒ 路径依赖
   （`XK/include/XK/Core/Thread.h:55`）。
3. **块序合并**：XN 若并行调用 XK 算子，须照 XK 的既有模式做
   **块私有缓冲 + 按块序合并**（`XK/src/Repair/Clean/Check.cpp` 盒式头「parallel」段），
   **禁止**共享 `push_back` / 原子浮点累加。
4. **线程私有**：每线程一份 `XkThreadCtx`（`Thread.h:96-99`「该上下文只对创建线程有效」），
   **绝不跨线程共享求交缓存**（`Thread.h:224`）。
5. **写入串行化**：XN 不得在 `XkParallel_For` 回调内修改同一分区拓扑
   （`Thread.h:127`）；XK 侧并行只发生在 Partition 内**只读**阶段
   （`XK/txt/XK/13_性能基准与验收.md:40`）⇒ XN 的实体表写入须与之串行。

---

## ⑥ 最小可行接入路径

> 阶段编号即**建议的推进顺序**。每阶段给出：改动清单 / 风险 / 待裁点 / 验收判据。
> 「可并行」列是给排期用的——标 ✅ 的阶段内部或与其他阶段可同时开工。

### 阶段 0：打通构建，零功能（**先做，且不依赖 XN 侧任何开发**）

| 项 | 内容 |
|---|---|
| **XK 侧改动**（需 XK 组配合，我无权改） | ① `XK/CMakeLists.txt` 加 `install(TARGETS xk_core xk_mesh xk_io EXPORT XKTargets)` + `install(EXPORT XKTargets NAMESPACE XK::)` + `XKConfig.cmake`（`configure_package_config_file`）；② 补 `XK::xk_core`/`XK::xk_mesh` 别名；③ 修 `project(XK VERSION 0.4.0)` → `0.11.0`（G5）；④ 补 `-ffp-contract=off`（5.2(a)） |
| **XN 侧改动** | `CMakeLists.txt:326-338` 扩为链接 `XK::xk_core` + `XK::xk_mesh`（+ 可选 `XK::xk_io`）；`else()` 分支由 `message(WARNING)` 改 `FATAL_ERROR`（G4，防静默降级） |
| **风险** | 改 XK 侧需 XK 组排期，是**唯一的外部依赖**；G4 改 FATAL_ERROR 会让**当前所有未装 XK 的构建直接失败** ⇒ 须同步改 `tools/xn_watch.py:157`（现设 `XN_WITH_XK=OFF`）与 CI 脚本 |
| **待裁点** | ① `XN_WITH_XK` 默认值是否由 `ON` 改 `OFF`（建议：改 `OFF`，避免未装 XK 的人构建失败）；② G4 是否立即改 FATAL_ERROR（建议：改，但配套把默认开关设为 `OFF`） |
| **验收判据** | ① `cmake -S . -B build -DXN_WITH_XK=ON` 成功且日志出现「XN: 已接入几何内核 XK 0.11.0」；② `XN_HAVE_XK=1` 在 `src/Strategy/families/Contour.cpp` 与 `src/Sim/Clash.cpp` 的预处理命令行中可见；③ **全部 37 个 `return XN_NOT_IMPLEMENTED` 返回点行为不变**（逐点比对 `grep -rn 'return XN_NOT_IMPLEMENTED' src \| wc -l` 的条数与上下文；**注意条数本身会随并行工作组落码变化**）；④ 四门禁无**新增**违规（depscan D001 白名单仍为空集） |
| **可并行** | ✅ **完全独立**。XN 侧所有不依赖几何的开发（④的 B1 四条、契约冻结、文档）可同时开工 |

> ⚠️ **阶段 0 状态订正（2026-10-23，D-260 / D-261；上表原样保留作考古线索）**
>
> **★ 阶段 0 已完成**（2026-10-23 实测，WSL）：
> - **XK 侧四项全部落地** ⇒ 安装前缀实测含 `lib/cmake/XK/XKConfig.cmake` +
>   `XKTargets.cmake`，导出 **`XK::xk_core` / `XK::xk_io` / `XK::xk_mesh`**；
>   XK 版本已进到 **`0.12.0`**（上表「③ 修 `project(XK VERSION 0.4.0)` → `0.11.0`」
>   的目标值**也已过期**）。
> - **XN 侧**：`find_package(XK CONFIG)` ＋ `target_link_libraries(xn_geomprep PUBLIC
>   XK::xk_core XK::xk_mesh)` **早已就位**（D-45）；`-DXN_WITH_XK=ON` **配置成功**
>   ⇒ 「**XN: 已接入几何内核 XK 0.12.0**」⇒ 构建 **0 error / 0 warning** ⇒
>   `xn_demo` 全链走通（自证 **42** 项）。
> - ⇒ ★ **上表的验收判据 ① 已满足**（惟版本串应是 **0.12.0** 而非 `0.11.0`）；
>   **③ 已不适用** —— 返回点条数已从当时的 37 处变成今日实测 **27** 处
>   （并行工作组持续落码所致，见摘要订正块）。
> - ⇒ ★ **上表的「风险」里「G4 改 FATAL_ERROR 会让当前所有未装 XK 的构建直接失败」已不成立**
>   —— XK 已是可安装包 ⇒ 「唯一的外部依赖」解除 ⇒ **接入排期的关键路径不再是阶段 0**。

> ⚠️ **W297 订正（2026-10-23；上表与上一订正块原样保留作考古线索）**：
> - ★ **上表「XK 侧改动」的 ④「补 `-ffp-contract=off`（5.2(a)）」⇒ 已完成**
>   （XK 侧 `CMakeLists.txt` 已含 `add_compile_options(-ffp-contract=off)`，
>   目录级全局旗、位于第一个 `add_library` 之前 ⇒ 覆盖 XK 全部 TU）；
>   **复算命令**：`grep -n 'ffp-contract' <XK 仓>/CMakeLists.txt`。
>   ⇒ ⇒ **阶段 0 的 XK 侧四项（①装包 ②别名 ③版本一致 ④`ffp-contract`）今日实测全部落地**。
> - ★ **上一订正块里的版本字面量 `0.12.0`（两处）也已过期** ⇒ ★ **版本号不写死**
>   （与本文 `:31-34` 同纪律）⇒ **一律以实测为准**：
>   `grep -n 'project.XK VERSION' <XK 仓>/CMakeLists.txt`
>   ＋ XN 侧配置时打印的「XN: 已接入几何内核 XK **<版本>**」。
> - ★ **上一订正块说的「返回点条数……今日实测 27」也已过期** ⇒ 今日实测 **39**
>   （见 §2.1 订正块）⇒ ⇒ **阶段 0 验收判据 ③ 仍「不适用」**（条数随落码漂 ⇒ 不作判据）。
> ★ **本文顶部的「桩点计数口径卡」（2026-10-25）已取代本块的条数** ⇒ 上面的「**37 / 27 / 39**」**已作废** ⇒ **不在此处另抄一份**。

### 阶段 1：外部引用桥 + 有效容差（**打通"引用"这条链**）

| 项 | 内容 |
|---|---|
| **改动清单** | ① 新增 `include/XN/Core/XRef.h` + `src/Core/XRef.cpp`：**公共头只声明 `XnHandle` 级的解析入口**（如 `XnStatus XnBody_Resolve(...)`），**实体载荷（`XkHandle` + 实体类标签）留在实现侧的 `XN_STORE_BODY` 槽位里**（`include/XN/Core/Store.h:81` 已有该类，**不需新加枚举值**）；② 实现 `XnPrep_AskTol`（#1，`src/GeomPrep/Prep.cpp:106`）→ 调 `XkTol_Effective` |
| **风险** | 公共头新增 ⇒ ABI 快照**新增条目**（既有 1302 条一条不动）。XK 侧 `XkTol_Effective` 的签名须核对（**本次未查证，见 ⑦**） |
| **待裁点** | 桥实体放 L0 Core（`Xn/Core/XRef.h`）还是 L4 GeomPrep？—— **建议 L0 Core**：L4 是几何入口层，桥是更底层的引用机制；且 L0 才能被 L2+ 全部复用 |
| **验收判据** | ① `XnPrep_AskTol` 从 `XN_NOT_IMPLEMENTED` → `XN_OK`，且返回的 `tolEff` 与 `XkTol_Effective` 在同一探针实体上**逐位相同**；② `XnBody_Resolve` 能把一个 `XN_STORE_BODY` 句柄解回一个 XK 体句柄；③ `tools/abi.py --check` 报「无既有条目漂移」 |
| **可并行** | ⚠ 依赖阶段 0；但可与阶段 0 的 XK 侧改动**并行**（XN 侧先写实现，XK 侧包就绪即联调） |

> ⚠️ **阶段 1 状态订正（2026-10-23，D-260 / D-261；上表原样保留作考古线索）**
>
> **★ 阶段 1 也已完成**（2026-10-23 实测）：
> - **外部引用桥已落地**：`include/XN/Core/XRef.h` **存在**（`:113`
>   `XnStatus XnBody_Resolve(const XnPartition* part, XnHandle xref, XnXRef* out);`）
>   ＋ `src/Core/XRef.cpp:128` 的实现 ⇒ 上表「改动清单 ①」**已完成**。
> - **有效容差已接 XK**：`XnPrep_AskTol` **已实现**（`src/GeomPrep/Prep.cpp`；
>   文件头 rev2 记「`XnPrep_AskTol` 接入几何内核（XK 接入阶段 1：外部引用 …）」）
>   ⇒ 上表「改动清单 ②」**已完成**；且它是**双态**的：未链接几何内核时**诚实降级**
>   （返 `XN_NOT_IMPLEMENTED`，**不用臆造容差填出参**），链接 XK 时经
>   `XnBody_Resolve` 解回外部引用 → 向 XK 取生效容差。
> - ⇒ ★ **上表的验收判据 ①③ 已满足**；②（`XnBody_Resolve` 把 `XN_STORE_BODY` 句柄解回
>   XK 体句柄）由上表 ① 的实现覆盖。
> - ⇒ ⇒ **阶段 0 与阶段 1 都已收口** ⇒ **本报告 §6 的接入排期起点已经过去**
>   ⇒ **后续阶段的实际进展以台账为准**（尤其 0.3.0 批的 **L4 几何运算面**，
>   见 D-260 ④ / D-261 ③⑥）。

### 阶段 2：L4 几何准备主入口 + 毛坯四件套（**用户价值最高的一批**）

| 项 | 内容 |
|---|---|
| **改动清单** | `src/GeomPrep/Prep.cpp:128,152`（`XnPrep_CheckStock`、`XnGeomPrep_Build`）+ `src/GeomPrep/Stock.cpp:215,261,290,320`（`XnStock_Build`/`AskAllowance`/`CheckBarFit`/`BuildClamp`）+ 三个内部辅助 `Prep.cpp:106`、`GeomSet.cpp:228`、`Defeature.cpp:237,255` |
| **XK 依赖** | `XkRepair_Sew`/`XkRepair_Heal`（缝合）、`XkTol_Effective`（容差）、`XkBody_BBox`（`Topo/Body.h:226`）、`XkMesh_Tessellate`（`Mesh/Mesh.h:162`）+ `XkArena`（`Core/Mem.h:115`）、`XkBody_MakeFromFaces`（`Topo/Body.h:157`）、`XkOffset_Body`（`Algo/Offset.h:122`） |
| **风险** | ⚠ **XK 侧仍有桩**：`XkRepair_Sew` 的 `migrateTol`/`tolerant`/`mergeCoplanar` 仍返 `XK_NOT_IMPLEMENTED`（`XK/txt/XK/19_审计迭代台账.md:538`）；布尔真共域检测恒未实现（`XK/include/XK/Algo/Bool/SameDomain.h:85`）⇒ **复杂件可能失败**。XN 必须**如实传递失败，不得降级**（AGENTS.md §3.3「不自动修正运动」）。⚠ **2026-10-22 订正（D-215）**：本格所引 XK 台账那一行**已过期**——`migrateTol`/`tolerant` 已在 XK 侧**生效**（`include/XK/Repair/Repair.h:142-150`；`src/Repair/Clean/Sew.cpp:16-26`，R129a/R130a）；**仍成立**的是 `mergeCoplanar`：**非零时**返未实现（`Repair.h:151-152`，默认关，XK R130 的既定立场＝引擎从不合并共面面）⇒ 风险面收窄为「共面合并算子缺失」（详见 ⑨） |
| **待裁点** | ① 缝合失败的容差策略：XN 是「失败即报 `XN_PREP_UNSEWN`」还是「放宽容差重试」？（建议前者，遵守诚实桩铁律）；② 粗网格体积用 `XkMesh_Tessellate` 的多细？须定死档位（否则体积值不可复现） |
| **验收判据** | ① `XnGeomPrep_Build` 从 `XN_NOT_IMPLEMENTED` → `XN_OK`；② `XnGeomSet_Ask` 返回 `nFace > 0`、`nDomain ≥ 1`、`body` 句柄可解析回 XK 体；③ `XnStock_Build` → `XN_OK` 且产出可用毛坯体句柄；④ `XnPrep_CheckStock` → `XN_OK` 且包围盒与 `XkBody_BBox` **逐位相同**；⑤ **`GeomPrep` 的 10 个 `XN_NOT_IMPLEMENTED` 返回点全部消失** |
| **可并行** | ✅ **#1（容差）可与 #3（主入口）分两组并行**（组 ≤ 5 头约束下可行）；毛坯四件套建议单组 |

### 阶段 3：L6 三轴族（覆盖面最广）

| 项 | 内容 |
|---|---|
| **改动清单** | `families/Contour.cpp:422`（#28）、`ZLevel.cpp:411`（#29）、`Pocket.cpp:429`（#30）、`HSM.cpp:497`（#31） |
| **XK 依赖** | `XkSection_Body`（`Algo/Edit/Section.h:118`）、`XkOffset_Body`/`XkOffset_Surf`（`Algo/Offset.h:122,101`）、`Algo/Boolean.h`（余量判定）、`XkQuery_Distance`（`Query/Query.h:295`）、`XkProject_*`（`Geom/Project.h`） |
| **风险** | `XnOffsetOpts.step != 0` 在 XK 侧返未实现（`Algo/Offset.h:98`）⇒ 刀心等距**只能单步**，大偏置可能自交失败；`XkOffset_Body` 失败**整体回滚但 Pmark 无实体级落地**（`XK/include/XK/Core/Status.h:23-29`）⇒ 失败后 XN 侧几何状态可能脏，**须按"丢弃分区重建"处理** |
| **待裁点** | ① XN 侧是否允许用 `XK_PARALLEL_OFF` 之外的并行档？（建议接入期先全串行，阶段 5 再开）；② 等距自交策略选 `REJECT`/`TRIM`/`ALLOW`（建议 `REJECT`，与 `Algo/Offset.h:64` 的默认一致） |
| **验收判据** | ① 四个 `*_Generate` 从 `XN_NOT_IMPLEMENTED` → `XN_OK`；② 产出**非空刀路**（点数 > 0）且刀路点**全部落在零件外**（用 `XkQuery_Distance` 复核）；③ 同一输入跑两次，刀路点数组**逐位相同**（P6 验收） |
| **可并行** | ✅ **四个族完全可并行**（4 组，各 1 族）；⚠ 但**全部依赖阶段 2 完成** |

### 阶段 4：L10 仿真三件套 + 残料推进（**安全性**）

| 项 | 内容 |
|---|---|
| **改动清单** | `Sim/Clash.cpp:355`（#20）、`Sim/Sim.cpp:566`（#25）、`Sim/Sim.cpp:604`（#26）、`Sim/Remove.cpp:222,269,302`（#21,#22,#23） |
| **XK 依赖** | `XkBvh_Build`/`XkBvh_Clash`/`XkBvh_AskNearest`（`Math/Space/BVH.h:146,219,205`）、`XkMesh_Tessellate`、`XkQuery_Clash`（`Query/Query.h:385`） |
| **风险** | 残料推进引擎是**XN 侧算法**（不是 XK 提供），工作量被低估的风险高；`XnSim_Run`（`Sim.cpp:510`）是**透传**，必须把 21/22 的失败码如实上抛 |
| **待裁点** | ① 残料推进用「网格近似」还是「B-Rep 精确」？（`include/XN/Sim/Sim.h:15` 已定「Gouge 检测用网格近似（BVH + 刀具包络求交，快）」——须确认残料推进走哪条）；② `XN_SIM_BVH_FAIL`（`Sim.h:76`）在 BVH 构建失败时是**告警**还是**错误**？（AGENTS.md §3.3：检出问题 ≠ 执行失败 ⇒ 建议告警 + 覆盖位） |
| **验收判据** | ① 三个检查入口从 `XN_NOT_IMPLEMENTED` → `XN_OK`；② **D-18 覆盖披露**：`覆盖位被置位 ⟺ 该检查确实执行过` —— 构造一个无碰撞场景，断言覆盖位**被置位**；构造一个 BVH 失败场景，断言覆盖位**未被置位**；③ `XnRemove_Predict`/`XnRemove_Apply` → `XN_OK` 且残料体可解引用 |
| **可并行** | ✅ 仿真组与策略组可并行（但仿真**依赖**阶段 3 的刀路产出） |

### 阶段 5：L6 高级族（价值高、并行度最高）

| 项 | 内容 |
|---|---|
| **改动清单** | `families/Flowline.cpp:489`（#33）、`Swarf.cpp:372`（#34）、`Spiral.cpp:387`（#35）、`Trochoid.cpp:480`（#36）、`Parallel.cpp:413`（#37）、`MultiAxis.cpp:624`（#38） |
| **XK 依赖** | 型面法向场（`XkAnalyze_AskCurvatureRange`、`XkAnalyze_Continuity`，`Geom/Analyze.h:150,88`）、投影（`Geom/Project.h:82`）、偏移（`Algo/Offset.h`）、截面（`Algo/Edit/Section.h:118`） |
| **风险** | #33/#34/#35/#37/#38 属**档 B2**（前面归类）——XN 侧还缺"法向场/内偏/投影交集"的**映射与表示层**，工作量不止"调一下 XK" |
| **待裁点** | ① 多轴族是否在接入期就开（依赖刀轴求解，L6 另有 IK 约束）？—— 建议 #38 推迟到多轴 IK 就绪后 |
| **验收判据** | 各 `*_Generate` 从 `XN_NOT_IMPLEMENTED` → `XN_OK` 且产出非空刀路；刀路点连续（相邻点距无跳变） |
| **可并行** | ✅ **6 个族完全可并行**（6 组）——**全项目并行度最高的一段** |

### 阶段 6：L12 StockQuery 映射层

| 项 | 内容 |
|---|---|
| **改动清单** | `Setup/StockQuery.cpp:731`（#14 区域）、`:821`（#15 角落）、`:844`（#16 可达）、`:861`（#17 壁距）、`:878`（#18 边界）、`:897`（#19 分层轮廓） |
| **XK 依赖** | `XkQuery_Distance`/`XkQuery_Nearest`（`Query/Query.h:295,314`）、`XkBvh_AskNearest`、`XkQuery_ClassifyPoint`（`Query/Query.h:279`） |
| **风险** | 档 B2：缺的是 XN 侧的**「面 → 列」/「特征 → 列」映射**与**边界曲线/体素表示**，不是 XK 能力 |
| **待裁点** | ① 残料查询的**空间索引**放 XN 侧还是直接用 XK 的 BVH？（建议直接用 XK BVH，避免 D007 撞名） |
| **验收判据** | 6 个入口从 `XN_NOT_IMPLEMENTED` → `XN_OK`；同一查询两次返回**逐位相同**的数值 |
| **可并行** | ✅ 6 个入口可拆 2 组（每组 ≤ 5 头） |

### 6.1 与 XK 接入**无关**、应立即单独派工的 3 条

> 这 3 条（#12 #27 #39）**接 XK 不会让它们前进**，混进接入排期会拖慢整条链。
> （原 #11 已由 L11 实施组实现并撤销，不再列入。）

| # | 入口 | 真正缺什么 | 建议 |
|---|---|---|---|
| #27 | `src/Strategy/Strategy.cpp`（HEAD `993c0ce` 的 `:802`；W260 在途重构后为 `:915` ⇒ **行号会漂，以符号名为准**）`XnStrategy_Run` | ★ **原判「族注册表缺该键的实现」已过期** —— 族注册表**已就绪**（`s_impls[]` 11 行早已把 11 个族绑到各自的族生成入口与族描述符），`XnStrategy_Run` **已完整实现**（查槽位 → 跨区拦截 → 布局自证 → 通用参数校验 → 分派 → 族归属自洽 → 前置条件）⇒ ⇒ **真正还缺的是 #12 的 L5→L6 分派机制** | **无需再派工**（已就绪）；#12 合并处理（见下一行） |
| #12 | `src/Setup/Setup.cpp:927`（函数头；`return XN_NOT_IMPLEMENTED` 在 `:944`）`XnOperation_Generate` | ★ **L5→L6 是向上依赖**（违反「依赖只向下」，`tools/depscan.py` 强制）⇒ **不能**在 L5 合法分派 ⇒ ⇒ **裁决：分派落在 L11（Plan）**（L11→L6 是向下依赖，合法；`21 篇` §5 第 4 条的「注册表中介」正是该机制） | **本入口保持桩**（注释改为「分派在 L11」）；**L11 新入口（纯追加）由 W266 出契约草案** |
| #39 | `src/Strategy/families/MultiAxis.cpp`（HEAD `993c0ce` 的 `:445`／返回点 `:451`；W260 在途重构后为 `:452`／`:458` ⇒ **行号会漂，以符号名为准**）`XnMultiAxis_ClassifyProbe` | 级别 2 探测回调契约未冻结（07 篇 D-08）—— ★ **已有裁决**：采纳 D-08 的回调原型，但**注入点不放族 opts**（11 个族 opts 都有**精确 `structSize` 校验** ⇒ 追加字段 ≡ 破坏性）⇒ 做成**独立的新入口** | **进 0.4.0 版本批**（不进 0.3.0）⇒ 契约草案由 W266 出 |

> ⚠️ **§6.1 订正（2026-10-23，D-261；上表原样保留作考古线索）**
>
> - ★ **本节的前提已变**：「这 3 条**应立即单独派工**」⇒ **#27 已就绪（无需派工）**、
>   **#12 已裁定（分派落 L11）**、**#39 已裁定形状（独立新入口，进 0.4.0）**
>   ⇒ **三条都不是「待派工」状态**。
> - ★ **三行的 `文件:行号` 全部漂移** ⇒ 已按 **HEAD `993c0ce`** 订正，并**同时标注
>   W260 在途重构后的行号** ⇒ **该文件在重构中，行号不可作为稳定锚** ⇒
>   **以符号名为准**（`XnStrategy_Run` / `XnOperation_Generate` /
>   `XnMultiAxis_ClassifyProbe`）。
> - ⇒ **依据**：D-261 ① A（`XnOperation_Generate` 至今仍 `return XN_NOT_IMPLEMENTED`，
>   且**全仓无任何地方从 Setup 调 `XnStrategy_Run`**）＋ D-261 ③②（分派落 L11）
>   ＋ D-261 ③③（探测回调独立新入口）。

### 6.2 排期建议（并行度最大化）

```
阶段 0（XK 侧包 + XN 侧 CMake）        ← 唯一外部依赖，先启动
   │                                      ‖ 同时：④ B1 四条独立派工
   ▼
阶段 1（桥 + 容差）── XN 侧实现可与阶段 0 的 XK 侧并行
   ▼
阶段 2（L4 主入口 + 毛坯）── #1 与 #3 可分两组并行
   ▼
阶段 3（四族并行）→ 阶段 4（仿真）→ 阶段 5（六族并行）→ 阶段 6（两映射组）
```

**峰值并行度**：阶段 5 达 **6 组**；阶段 3 达 **4 组**；阶段 2 达 **2 组**。
**关键路径**：阶段 0 → 1 → 2 → 3 → 4。**总关键路径约 6 个阶段**。

---

## ⑦ 查不到证据的结论（如实列）

> 以下各项**本次未查到可引用的仓内证据**，**不作断言**。请勿把本报告未覆盖的点
> 当成"已确认无问题"。

| # | 未证事项 | 现状 | 建议补证方式 |
|---|---|---|---|
| U1 | ~~`XkTol_Effective` 的确切签名~~ | OK **已补证**：`double XkTol_Effective(const XkTol* tol)`（`XK/include/XK/Math/Tol.h:75`） | 遗留：可空 `tol` 时是否取 Session 默认容差，须读 `Tol.h:60-80` 的完整契约 |
| U2 | ~~`XkRepair_Sew`/`Heal`/`RunPipeline` 的确切签名~~ | OK **已补证**：`XK/include/XK/Repair/Repair.h:294,311,402` | 遗留：`XkDeltaTxn` 的创建/提交/回滚入口在 `Session/Delta.h`，本次未读 |
| U3 | `XkFacet_Make` / `XkFacet_ToMesh` / `XkMeshHeal_Run` 的**确切签名** | 04 篇 7 点名，本次未读 `XK/include/XK/Mesh/Facet.h`、`Mesh/Heal.h` | 阶段 2 补读（仅当走网格快通道时才需要） |
| U4 | XK 的**实体表**与 `XkHandle` 的**实际分区/slot 上界** | 头文件给了位宽（24/32/8），但本次未核实实体表实现（`XK/src/Topo/**`） | 影响 XN 桥实体的容量规划 |
| U5 | ~~XK 的 `XkSession` 生命周期要求~~ | OK **已补证**：`XkSession_Start`/`XkSession_Stop`（`Session/Session.h:75,84`）、`XkPartition_Create`（`:160`）、`XkPartition_Copy`/`Merge`（`:181,190`） | 遗留：**XK 的 Session 到 Partition 与 XN 的 Partition 是两套**，映射规则须在阶段 1 设计 |
| U6 | XK 的**线程数默认档**与 `XkParallel_AskThreads` 在多核 CI 上的实测值 | 只读到 `Thread.cpp:251-252` 的上限夹紧 | 阶段 2 后实测 |
| U7 | XK 内部**是否已有** `-ffp-contract` 相关的 `cmake/` 子目录或预设（`CMakePresets.json`） | 只查了 `CMakeLists.txt` 与 `txt/XK/*.md`；**未查 `CMakePresets.json` 全文** | 阶段 0 补查（**这是 5.2 缺口的前置确认**） |
| U8 | XK 仓是否已有**对外发布的 CMake 包**方案（`docs/` 下的打包计划） | 本次只扫了 `CMakeLists.txt` | 阶段 0 与 XK 组确认 |
| U9 | XN 的 `include/XN/GeomPrep/GeomSet.h:242` 提到「不级联」语义，**删除 XK 体时的引用计数**如何实现 | 只见注释，未见实现（实现侧 `src/GeomPrep/GeomSet.cpp:743`） | 阶段 1/2 设计桥时确认 |
| U10 | ~~XK 侧 `XkDelta_Undo/Redo` 恒未实现对 XN 的事务性要求~~ | OK **部分补证**：`XkRepair_Sew`/`Heal`/`TolFix`/`Orient`/`Untangle`/`Defeature` **全部**要求 `XkDeltaTxn` 参数（`Repair/Repair.h:294-368`）=> **XK 的事务模型是真的，但 `XkDelta_Undo/Redo` 恒未实现**（`XK/include/XK/Core/Status.h:27`） | 遗留：`XkDeltaTxn` 的创建/提交/回滚**入口签名**未查（`Session/Delta.h`）——**阶段 2 的硬前置** |
| U11 | XK 实体与 **Partition 的绑定关系** | `XkBody_Create(XkBodyType, XkBody*)`（`Topo/Body.h:105`）**入参里没有 partition**——本次未查实 XK 实体如何归属分区 | **阶段 1 桥设计的硬前置**——若 XK 实体绑 Partition，XN 的 `XnPartition` 必须与之建立映射 |

---

## ⑧ 附：本报告的扫描命令（可复现）

```bash
# ② 穷举 XN_NOT_IMPLEMENTED
cd /mnt/e/MiniMax/123/XN
grep -rn 'XN_NOT_IMPLEMENTED' src include --include=*.cpp --include=*.h | wc -l        # 109
grep -rn 'XN_NOT_IMPLEMENTED' src --include=*.cpp | grep 'return' | wc -l            # 38

# ① XK 公共头清单
find /mnt/e/MiniMax/XK/include -name '*.h' | sort | wc -l                            # 170

# ⑤ 确定性
cd /mnt/e/MiniMax/XK
grep -rn 'sincos' src include | wc -l                                                 # 0
grep -rn 'rand()\|srand\|mt19937\|random_device' src | wc -l                          # 0
grep -rn 'unordered_map\|unordered_set' src include | wc -l                          # 0
grep -rn 'std::sort\|std::stable_sort' src | wc -l                                   # 0
grep -rn 'ffp-contract' txt/XK/*.md CMakeLists.txt | wc -l                            # 0  ← 缺口

# ④ 构建
cmake -S /mnt/e/MiniMax/XK -B /tmp/xk_probe_20261020 -G Ninja \
      -DCMAKE_BUILD_TYPE=Dev -DXK_WITH_GTEST=OFF
cmake --build /tmp/xk_probe_20261020 -j 8      # [250/250] 退出码 0

# ④ 门禁基线
cd /mnt/e/MiniMax/123/XN
python3 tools/depscan.py ; python3 tools/plancheck.py
python3 tools/lint.py ; python3 tools/abi.py --check --baseline docs/ABI/XN_0.2.0-abi.txt
```

> ⚠️ **W297 订正（2026-10-23；上面的命令块原样保留作考古线索）**：本节命令块里有
> **三处已不可跑/已失准** ⇒ 今日实测给出**版本无关**的现役命令：
>
> | 原命令 | 问题 | 现役命令（**版本无关**） |
> |---|---|---|
> | `grep -rn 'XN_NOT_IMPLEMENTED' src --include=*.cpp \| grep 'return' \| wc -l` | 会把**文档注释行**算进去（今日 = 47），非权威口径 | `grep -rn 'return XN_NOT_IMPLEMENTED' src --include=*.cpp \| wc -l`（今日 = **39**） |
> | `grep -rn 'ffp-contract' txt/XK/*.md CMakeLists.txt \| wc -l`（注释「← 缺口」） | **缺口已闭合** ⇒ 今日在 XK 仓 `CMakeLists.txt` **有**命中 | `grep -n 'ffp-contract' /mnt/e/MiniMax/XK/CMakeLists.txt`（今日 **有**命中 ⇒ ✅） |
> | `python3 tools/abi.py --check --baseline docs/ABI/XN_0.2.0-abi.txt` | **基线文件已改名**（版本随 `CMakeLists.txt` 递增）⇒ 该路径**已不存在**，命令**跑不通** | `python3 tools/abi.py --root . --check --baseline "$(ls docs/ABI/XN_*-abi.txt)"` |
>
> - ★ **本文所有「会漂的数字」（返回点数 / 契约数 / 公共头数 / 版本号）一律以实测为准
>   ＋ 上表命令复算** —— **不写死**。
> - ★ **本波实测**：ABI 基线 = `docs/ABI/XN_0.4.0-abi.txt`（**65 个公共头 / 1387 条契约**，
>   工作树零漂移）；XK 版本 = **以实测为准**（`grep -n 'project.XK VERSION' /mnt/e/MiniMax/XK/CMakeLists.txt`）。

> ⚠️ **路径订正（2026-10-22，D-215；原路径保留作考古线索）**：本节原写
> `cd /mnt/e/MiniMax/XN`，该路径在**本仓迁到 `123/` 之下后已不存在** ⇒ 「可复现」
> 这句话**当时不成立**（命令一跑即 `No such file or directory`）⇒ 已改为现役路径
> `/mnt/e/MiniMax/123/XN`。XK 仓路径 `/mnt/e/MiniMax/XK` **未变**（它是 `123/` 的
> **上一层**，不是 XN 的同级）。

---

## ⑨ 订正（2026-10-22，D-215）

本节登记**本报告正文里在写作时即已失准**的表述。**注意：这不是时间推移造成的陈旧**
——所引 XK 侧依据早在 2026-10-02 的 **R130a** 就已改过，而本报告扫描时点是
2026-10-20 ⇒ 是**写作当时就没核准**。**正文原句一律保留**（作考古线索）。

| # | 位置 | 原表述（**保留**） | 订正 | 依据 |
|---|---|---|---|---|
| ① | 阶段 2「风险」格 | 「`XkRepair_Sew` 的 `migrateTol`/`tolerant`/`mergeCoplanar` 仍返 `XK_NOT_IMPLEMENTED`」 | `migrateTol` / `tolerant` **已生效**；**仍成立**的只有 `mergeCoplanar`，且是「**非零时**」才返 | `XK/include/XK/Repair/Repair.h:142-152`；`XK/src/Repair/Clean/Sew.cpp:16-26`（R129a/R130a） |
| ② | §⑧「可复现」命令 | `cd /mnt/e/MiniMax/XN` | 现役路径 `/mnt/e/MiniMax/123/XN` | 迁仓后旧路径已不存在（命令直接报 `No such file or directory`） |
| ③ | 摘要 2 | 「布尔分流图与真共域检测**恒报未实现**」 | ⚠ **本轮未复核** ⇒ 原文保留，不作结论 | 所引 `XK/include/XK/Algo/Bool/SameDomain.h:85` 本轮**未**逐行核实 |

**另两条本轮新查实的事实**（登记以免后续波次继续按旧措辞行事）：

1. **`mergeCoplanar` 的准确形态是「非零时才返未实现」**，不是「恒返」——
   `Repair.h:151-152` 原文即「非零返回 XK_NOT_IMPLEMENTED」，**默认关**；且 XK 的
   **R130 既定立场**是「**引擎从不合并共面面**」（`XK/src/Algo/Edit.cpp:180-182`）
   ⇒ 缺口的性质是 **XK 不提供该算子（设计立场）**，**不是「分支没写完」**。
2. **XK 侧有两个 `mergeCoplanar`**：`XkBooleanOpts.mergeCoplanar`（bool）与
   `XkSewOpts.mergeCoplanar`（int）——**同名不同义** ⇒ 引用时须写全所属结构体，
   否则会把两个不同的开关当成一个。

**影响面**：XN 侧 `src/GeomPrep/Prep.cpp` 曾按「恒未实现」措辞描述这三项 ⇒
已在 rev5 **原地标注订正**（**行为未变**：三个选项的值一个未动，只改注释与依据）。


---

## 附录：行号复算表（2026-10-25，0.7.0 第 3 波）

> ★ **本波在本文顶部插入了「桩点计数口径卡」⇒ 本文件其后各行行号整体后移。**
> ⇒ **按行号引用本文的外部位置**（台账 `txt/XN/23_项目决策记录.md`，★ **台账归负责人独占**）
> **行号已漂** ⇒ ⇒ 新值**集中公示**于下表（★ **既有历史行不改写** —— 台账侧由**负责人**落地）。

| 引用者（台账） | 旧行号 | 新行号 | 旧行号当时指向的内容 | 实测：旧引用**是否仍成立** |
|---|---|---|---|---|
| `23 篇:6549` / `:6733` | `docs/XK接入评估.md:7` | **7**（**未漂**） | 「XN ABI 基线 `0.2.0`（`docs/ABI/XN_0.2.0-abi.txt`）」 | ✅ **仍成立** |
| `23 篇:6549` / `:6733` | `docs/XK接入评估.md:627` | **653**（同名分隔行多处 ⇒ 只能指 §6.1 门禁预判表首行） | 表格分隔行 `\|---\|---\|` | ❌ **引用早已失效**（该行内容与引用所指的「ABI 基线引用」**无关**）⇒ 本波**不新造**指针 |
| `23 篇:13922` | `docs/XK接入评估.md:192` | **215** | `XkRepair_Sew` 表行 | ❌ **引用早已失效**（该行**没有**「称 Reach 为桩」⇒ W269 已订正该处） |
| `23 篇:13440` | `docs/XK接入评估.md:545` | **570** | G4 `message(WARNING)` 表行 | ❌ **引用早已失效**（该行**没有**「缺的是 XN 侧映射，不是 XK 能力」⇒ 该处已被订正块覆盖） |

> ★ **复算命令**（新行号实测，仓库根执行）：
> ```
> grep -n '^> XN ABI 基线' docs/XK接入评估.md
> grep -n '^| \*\*缝合/治愈\*\* |' docs/XK接入评估.md
> grep -n '^| \*\*G4\*\* |' docs/XK接入评估.md
> grep -n '^| \*\*D001\*\* | ⚠' docs/XK接入评估.md
> ```
> ⇒ ★ **台账侧（`txt/XN/23_项目决策记录.md`）的落地由负责人做**（★ 组员**不写**台账）。
