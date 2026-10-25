/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   BenchMain.cpp
 *  模块:   bench（G6 性能门禁）/ suites（27 个黄金基准套件的实现）
 *  职责:   27 个基准套件的真实实现——每个都调用引擎公共 API 并测量其耗时
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 13 篇 §2 黄金基准集的登记账**（P-01…P-05 / T-01…T-10 /
 *      K-01…K-07 / N-01…N-05，共 **27** 项；**编号**取自 13 篇 §2（K-07 为 0.6.0 新增）；
 *      **目标量级分两类**：进基线的 17 项用**本文件自测值**，不进基线的 10 项
 *      **沿用正本** ⇒ 详见下方「目标值的依据」）。
 *
 *      **每个套件测的都是引擎的真实路径**（AGENTS.md §3.1 禁假基准）：
 *      没有 sleep、没有空循环、没有与引擎无关的纯计算。套件跑的是真实公共
 *      API（`XnToolpath_*` / `XnCorner_*` / `XnIk_*` / `XnPost_Run` / `XnCl_*` /
 *      `XnProject_*` / `XnSim*` / `XnStep_*` / `XnEntry_*` / `XnAxis_Slerp` /
 *      `XnStockModel_*` / `XnStrategy_Run` …），耗时即这些调用的真实耗时。
 *
 *      **XK 未接入 ⇒ 规范路径测不了，如实上报而不是假装测到**：
 *      本工程以 `-DXN_WITH_XK=OFF` 构建，**全部 11 个策略族的生成路径**与
 *      **GeomPrep 的 3 个入口**按 AGENTS.md §3.4 的诚实桩原则降级
 *      （`XnGeomPrep_Build` / `XnStock_Build` ＝ `XN_NOT_IMPLEMENTED`；
 *      `XnGeomSet_Create` ＝ `XN_STALE_HANDLE`——零件体句柄缺失，无 B-Rep 可遍历）
 *      ⇒ 三者在 bench 侧一律报成 `status=XK_PENDING`。故：
 *        · **进基线的套件**（P/T/K/N 共 **17** 项）——其中 **11 项直接测规范路径**
 *          （P-05 / K-01 / K-02 / **K-05** / K-06 / **K-07** / N-01…N-05），另 **6 项是代测**（见下）；
 *        · **规范路径被 XK 阻塞的套件**（**9** 项）——仍然**调用规范入口**
 *          （`XnGeomPrep_Build` / `XnGeomSet_Create` / `XnStock_Build` /
 *          `XnStrategy_Run` / `XnSim_CheckGouge`），
 *          把引擎返回的 `XN_NOT_IMPLEMENTED` **如实报成 `status=XK_PENDING`**，
 *          计时列写 `-`。**它们不进基线**（`benchgate.py --write-baseline`
 *          只收 `status == OK`），所以门禁永远不会对"没有数据的路径"判绿。
 *        · **部分实现**（**1** 项：K-04「完整材料去除仿真[部分:仅时间轴]」，
 *          `status=PARTIAL`）——**也不进基线**（同上，只收 `status == OK`）。
 *        · **规范路径被 XK 阻塞、但同族另有已实现的真实内核可代测**的 **6** 项
 *          （**P-01** / T-01 / T-05 / T-07 / **T-08** / T-09）——测**该内核**
 *          （去特征判定 / 自适应离散步长 / 摆线点 / HSM 切入角 /
 *          刀轴插值＋逐点 IK / 螺旋进刀点），
 *          并在 **name 字段里标明 `[代测:…]`**（13 篇 §6 的"不得让门禁对
 *          没测的东西假绿"要求披露到位）。XK 接入后须改回规范路径并重取基线。
 *          ⇒ **计数自校**：17 ＋ 9 ＋ 1 ＝ **27** ＝ 套件总数；其中 **6** 项是
 *            「代测**且实测到计时**」（进基线）。
 *        · **T-03 / T-10：登记名按 13 篇 §2.2 的 D-272 补「[待XK·实调…]」披露**
 *          （前缀仍是正本场景 ⇒ 不破坏编号映射；后缀＝**实际调用的族**：T-03 →
 *          平行加工族 `rough_parallel`；T-10 → 等高铣族 `rough_zlevel`）⇒ ★ 但
 *          二者**与上面那 6 项不同**：它们的**实调族本身也被 XK 阻塞** ⇒ **没有
 *          计时**（`status=XK_PENDING`、计时列写 `-`）⇒ **零覆盖、不进基线**
 *          ⇒ ⇒ **故名字里不能标「代测」**（「代测」在本仓的准确含义是"**测了
 *          另一个内核、有测量产出**"⇒ 符合定义的是上面那 **6** 项）⇒ 这两条
 *          标的是「**待XK·实调…**」（保留"实调哪个族"这个有价值的信息，只去掉
 *          **不成立**的性质词）⇒ ⇒ 计数自校式**仍是 16＋9＋1**（**rev8** 已把 K-05
 *          从 `XK_PENDING` 移进基线集合 ⇒ 本式由 15＋10＋1 改为 **16＋9＋1**；
 *          本条**不改变**该式 ⇒ ⇒ 与上文「17 ＋ 9 ＋ 1 ＝ 27」**一致**）。
 *
 *      **确定性（P6）**：所有输入都由**确定性公式**生成（同样的几何、同样的
 *      参数、同样的规模），**不使用随机数、不用系统时钟**；计时用
 *      `std::chrono::steady_clock`（单调时钟，不受 NTP 调时影响）。
 *
 *      **规模分档**：`--size small|medium|large`（默认 medium）。档位只改**规模量**，
 *      不改**被测对象**（被测对象见每条套件的 `@note`）。默认档一轮**数秒**内
 *      跑完（门禁会反复跑）；大规模档位用于观察规模效应。
 *
 *      **目标值的依据（本文件的本地纪律）**：13 篇 §2 的目标量级是**场景级**的
 *      （100 万面 / 100 万 Move 规模），与本文件的 bench 目标**不是同一口径**
 *      ⇒ ⇒ 两类目标值分列、互不覆盖：
 *        · **进基线的 17 项**：其中 **15 项是时间预算**（`metric == "ms"`）⇒
 *          目标值 ＝ 本机 Release 构型 **medium 档实测 min × 1.5~2.5** 取整
 *          （**不得为了门禁变绿而放宽基线**——15% 的回退阈值由门禁冻结，见
 *          `tools/benchgate.py` 的 `REGRESSION_RATIO`；13 篇 §6 同向："不许用单点
 *          计时数字判红"、"不得为了让门禁变绿而放宽基线"）。
 *          ★ **已登记的带内偏差**（`docs/BENCH/baseline-medium.json` 同文件
 *          `target ÷ cpu_min_ms` 复算）：**T-05 ＝ 1.446、N-05 ＝ 1.330 低于下沿
 *          1.5**，**N-03 ＝ 1.501 贴下沿** ⇒ 登记在此，**不改基线、不改目标**。
 *          ★ **另 2 项不是时间目标** ⇒ **「× 1.5~2.5」这条规则对它们不成立**：
 *          **K-06**（`metric == "bits"`、目标 **0**——正本要求的是「逐位差异必须
 *          为 0」，**不是**时间预算）与 **N-02**（`metric == "check"`、目标
 *          **PASS**——正本要求的是「语义等价必须通过」）⇒ ⇒ **不得**给它们套
 *          时间倍率。
 *        · **不进基线的 10 项**（`XK_PENDING` 9 项 ＋ `PARTIAL` 1 项）：目标值
 *          **逐字沿用 13 篇 §2**（它们不参与门禁比对，目标值仅作将来 XK 接入后的
 *          验收标尺）。
 *          ★ **例外（已登记）**：**T-10** 的正本目标是「加速比 ≥ 0.8×核数」、
 *          **K-04** 的正本目标是「< 60 s，< 2 GB」，与本文件的 `< 8 s` / `< 3 ms`
 *          **量纲不同** ⇒ 本文件这两个目标值**只作占位**，**不得当作正本目标引用**。
 *      ★ 盒式头须 ≤ 400 行（BOX_SCAN_LINES）⇒「规模分档适用范围」＋「待裁 ①–⑨」全文移至盒式头后的「续篇」块（事实未删）。
 *------------------------------------------------------------------------------
 *  依赖:   Bench/Bench.h、XN/Core/{Mem,Status,Store,Thread}.h、
 *           XN/Math/{Pos,Entry,Step,AxisField}.h、XN/Tool/Tool.h、
 *           XN/Machine/Machine.h、XN/Motion/Toolpath.h、
 *           XN/Strategy/{Strategy,Common}.h + 4 个族头（ZLevel/Parallel/Flowline/Rest）、
 *           XN/IK/{IK,Inverse}.h、XN/Post/{Post,Dialect,NcWriter}.h、
 *           XN/IO/{CL,Project,XNFormat}.h、XN/Setup/{Setup,StockQuery}.h、
 *           XN/GeomPrep/{Prep,GeomSet,Defeature,Stock}.h、XN/Sim/{Clash,Sim,Time}.h
 *  导出:   main
 *  不变量: ① 套件 id 全局唯一（编号与 13 篇 §2 同源；K-07 为 0.6.0 新增）；
 *          ② 套件的输入是**确定性**的（同一档位两次运行输入逐位相同）；
 *          ③ 失败路径不改写调用方出参（遵守引擎两段式失败契约）；
 *          ④ **缓冲区容量必须与档位规模同源**（按 nOps 精确分配）——固定容量
 *             小于规模 ⇒ 越栈（见 N-05：kMaxOps=1200 < large 档 2000 ⇒ abort）
 *  线程:   单线程（各套件内部并行度固定；K-06 的正交性用例外显式对比）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev10   **W-07（0.6.0 接线侧）：新增 **K-07**「门面级碰撞接线(含刀柄+主轴头)
 *                             [解析假后端]」**——走**门面级入口** `XnSim_RunClash`（0.6.0 新增），
 *                             **不是**直调 `XnSimClash_Check` ⇒ ⇒ 门面层自身的编排开销（装配缺省表
 *                             → 委派 → 落账）**第一次有数字**（K-05 只量了直调路径）。**几何仍是
 *                             仓内解析式假后端**（与 K-05 **同一份**）⇒ **不是真实几何**。⚠️ **刀路
 *                             另建**（含非切削段）：门面的缺省表把段范围钉在 `XN_CLASHSEG_NONCUT`
 *                             ⇒ 全切削刀路会让刀柄/主轴头**一项都跑不到**；检出碰撞按**成功**计
 *                             （两段式失败契约），失败路径逐字节不改写 `rep` 由本套件**自证**。
 *      2026-10-25  rev9  ★ **K-05 的夹具类目标从「永远检不到」变成「真被查询过」**
 *                          （**零公共头改动、零 ABI 重拍**；形态甲：只动 bench ＋ 测试）：
 *                          ① **根因（此前被记成"能力缺失"，实为"实体缺失"）**：夹具类
 *                             目标检不到**不是**契约缺字段、**也不是**判定缺分支 ⇒
 *                             而是**仓内没有可绑定的夹具实体** ⇒ `opts->fixture` 恒为
 *                             0 ⇒ `src/Sim/Clash.cpp` 在目标循环里 `continue` 掉整个
 *                             夹具对象 ⇒ 覆盖位 `XN_CLASHCOV_FIXTURE` **永不置位**。
 *                          ② **处置（形态甲）**：把 `opts->fixture` 置为**同分区的非空
 *                             句柄** —— 取**仓内既有设置实体**（`XnSetup` 句柄，本文件
 *                             的 `fx.setup`）作「**夹具在场令牌**」⇒ ⇒ 该槽位**本层从
 *                             不解引用**（只判非空 ＋ 判分区）⇒ ⇒ **零公共头改动** ⇒ ⇒
 *                             **零 ABI 重拍**。
 *                          ③ **几何仍在后端**：夹具几何**不塞进公共头**（Q-04 裁定：目标
 *                             几何归后端）⇒ ⇒ 仍由**解析式假后端**提供（bench 侧的夹具
 *                             盒体与夹具区域早已就位）。
 *                          ④ **断言成对翻转**（`tests/Unit/sim/TestSimFacade.cpp`）：
 *                             正向（令牌在 ⇒ `XN_CLASHCOV_FIXTURE` **置位** ＋
 *                             `nFixtureHits > 0`）**与**反向（令牌空 ⇒ 覆盖位**不置位**）
 *                             **都**在测试里 ⇒ ⇒ **判据能红**（令牌置空 ⇒ 覆盖位回落）。
 *                          ⑤ **计数自校不变**：K-05 的**状态分布未变**（仍 `OK`）⇒ ⇒
 *                             「**16** 进基线 ＋ **9** `XK_PENDING` ＋ **1** `PARTIAL`
 *                             ＝ **26**」**原样成立** ⇒ ⇒ `tools/gates/benchstatus-expect.txt`
 *                             **不动**（套件名与状态分布**均未变**）。
 *                          ⑥ **基线须重拍（不在本条目路权）**：K-05 的**测量对象变大**
 *                             （每 Move 多 4 次夹具目标查询 ⇒ 查询量 **+33%**：12 → 16
 *                             次/Move）⇒ ⇒ 实测（本机 WSL，Release＋LTO、medium 档、
 *                             3 采样 × 1 预热）wall min **9.769 → 11.881 ms**
 *                             （**+21.6%**）⇒ ⇒ `docs/BENCH/baseline-medium.json` 的
 *                             K-05 **数字**须重拍 ⇒ 由负责人统一执行。
 *                             ★ **名字与目标值不变**：实测 **11.881 ms 仍在目标
 *                             "< 20 ms" 之内** ⇒ ⇒ 目标值**不须**改（目标值随实测
 *                             **重算**属重拍那一拍的事 ⇒ 不在此条目越权改）。
 *                             ⇒ ⇒ **登记面（名字 ＋ 目标值 ＋ 状态）零改动** ⇒ ⇒
 *                             `tools/gates/benchstatus-expect.txt` **不动**。
 *                          ⑦ ★ **残余事实（如实登记，不得抹掉）**：**生产侧仍无夹具实体**
 *                             ⇒ ⇒ 真实宿主仍给不出夹具句柄 ⇒ ⇒ **消费方仍不得把「夹具覆盖
 *                             位未置位」读成「夹具无干涉」**（本轮只打通"**查询路径**"，
 *                             **没有**打通"**真实装夹**"）。
 *                          ⑧ **文件头计数自校的一处**既有**失同步**（顺带订正，**纯注释**
 *                             **零行为改动**）：「T-03 / T-10」那条的尾句仍写着「计数自校
 *                             式仍是 15＋10＋1」—— 那是 **rev8 之前**的式子（rev8 已把
 *                             K-05 从 `XK_PENDING` 移进基线集合 ⇒ 本式改为 **16＋9＋1**）
 *                             ⇒ ⇒ 与上文「**16 ＋ 9 ＋ 1 ＝ 26**」**互相矛盾**
 *                             （**既有**失同步，**非**本轮引入）⇒ ⇒ 本轮**顺手订正**
 *                             ⇒ ⇒ 文件头的**计数自校逐条一致**。
 *      2026-10-24  rev8  G-05′（0.5.0 W-1 波）：**K-05 改打公共入口
 *                          `XnSimClash_Check` ＋ 仓内解析式假后端** ⇒ 套件
 *                          **脱离 `XK_PENDING`**（本条目**零公共头改动**）：
 *                          ① **改前**：打**门面级** `XnSim_CheckClash`，而门面**拿不到
 *                             几何后端** ⇒ 恒 `XN_NOT_IMPLEMENTED` ⇒ 恒 `XK_PENDING`
 *                             ⇒ **零覆盖**；**改后**：打**公共入口**
 *                             `XnSimClash_Check`（`include/XN/Sim/Clash.h`）——它的
 *                             几何能力是**注入点**（`XnSimClashBackend` ＋
 *                             `XnSimClashQueryFn`）⇒ ⇒ 注入**解析式假后端**（**只用
 *                             解析量**：`tip` / `axis` / `compLength` /
 *                             `compRadius` / `compOffset`）即可**真跑一遍**。
 *                          ② **登记名**：「碰撞检测(含刀柄+主轴头)[待XK]」→「**碰撞
 *                             检测(含刀柄+主轴头)[解析假后端]**」⇒ 去掉不成立的
 *                             「待XK」，并**如实披露几何是自造的解析式假后端**
 *                             （**不是真实几何**；本套件测的是**碰撞检测的编排路径**：
 *                             逐 Move × 组件 × 检测对象 × 后端查询 ＋ 命中记录）。
 *                          ③ **段范围取 `XN_CLASHSEG_ALL`**：本夹具的阶梯刀路**全是
 *                             切削段** ⇒ 默认的"只检非切削段"会让**刀柄与主轴头一项
 *                             都检不了**（漏检边界覆盖全部 Move）⇒ 取全程，让它们
 *                             **真的参与**（代价 5–10 倍时间，`Clash.h` 的注记）。
 *                          ④ **夹具对象未检**：仓内**没有独立的夹具实体句柄**
 *                             ⇒ 覆盖位 `XN_CLASHCOV_FIXTURE` **不置位** ⇒ 如实披露
 *                             （「**没检**」**不得**读成「夹具无干涉」）。
 *                             （**rev9 已改**：夹具对象**已检**（在场令牌）⇒ ⇒ 本条为
 *                             rev8 的**历史事实**，**不是**当前状态。）
 *                          ⑤ **计数自校式随之改写**：15＋10＋1＝26 ⇒ **16＋9＋1＝26**；
 *                             「进基线 15 项」⇒「**16 项**」（K-05 转为 `OK` ⇒ **进入
 *                             基线集合**）；「不进基线 11 项」⇒「**10 项**」。
 *                          ⑥ **基线须重拍**（**不在本条目路权**）：K-05 此前**不进**
 *                             基线（`XK_PENDING` 不收）⇒ 转为 `OK` 后**进入基线集合**
 *                             （名字 ＋ 数字）⇒ 由负责人统一执行。
 *                          ⑦ **目标值按本文件的口径重算**（进基线项 ＝ 实测 min
 *                             × 1.5~2.5）：release ＋ LTO、medium 档、11 采样 × 1
 *                             预热、**4 轮交替** ⇒ wall min **9.244 / 8.691 / 8.944
 *                             / 8.514 ms**（中位 **8.818 ms**；CPU min 同量级）
 *                             ⇒ 8.818 × 1.75 ≈ **15.4 ms** ⇒ 取整为 **"< 20 ms"**
 *                             （旧值 "< 30 s" 是 13 篇 §2 的**场景级**目标，量纲
 *                             不同 ⇒ 不作本文件的门禁标尺）。
 *      2026-10-24  rev7  负责人（D-272 收口 · 四项口径修正）：**K-06 改名** ＋
 *                          **K-02 改测逐点直接解** ＋ **T-03/T-10 去掉「代测」**
 *                          ＋ **T-08 后缀补「逐点」**：
 *                          ① **K-06 改名（名实相符优先）**：「仿真正交性(8线程 vs
 *                             1线程)」→「**并行分块归约正交性(8线程 vs 1线程)**」
 *                             ⇒ 事实：`XnSim_Run` 的 `parallel > 1` 被**显式拒绝**
 *                             为 `XN_NOT_IMPLEMENTED`（`src/Sim/Sim.cpp` 的 rev2
 *                             「**不留假开关**」）⇒ **仿真正交性在本构建从未执行**
 *                             ⇒ 改前那句"仿真报告逐位比对"**从未成立** ⇒ ⇒ 实测的
 *                             是**引擎并行分块归约**（`XnThread_RunChunks` ＋
 *                             `XnThread_ReduceDoubles`）的逐位比对 ⇒ **套件测的
 *                             是真东西** ⇒ **保留在门禁内，只把名字说准**。
 *                             ⇒ **零覆盖事实显式登记**（Note ＋ 文件头待裁 ⑧）
 *                             ⇒ **不得因改名而让人以为「仿真正交性」已被覆盖**。
 *                          ② **K-02 改测逐点直接解（门禁完整性）**：改前调
 *                             `XnIk_SolveIncremental`（伪逆投影），而
 *                             `include/XN/IK/Inverse.h` **明文**判它「**仅供交互
 *                             预览**，**不得用于门禁基线**。[INTERNAL]」、明写
 *                             「**增量解与逐位解不会逐位一致**」⇒ ⇒ **基线里躺着
 *                             一个被契约禁止的用例** ⇒ ⇒ 改调 **[STABLE]** 入口
 *                             `XnIk_Solve`（`src/IK/IK.cpp` 内部即调
 *                             `XnIk_SolveDetail` 逐位解；**不**直接调 `[INTERNAL]`
 *                             的 `XnIk_SolveDetail` ⇒ 基线不因内部重构而漂）
 *                             ⇒ 登记名「IK近邻增量求解」→「**IK逐点直接解求解**」
 *                             ⇒ **保留 `prev` 增量播种**（只影响分支选择度量
 *                             `Σ_k wrap180(θ_k − prev_k)²`，**只对旋转关节求和**）
 *                             ⇒ 近邻连续性保留、改的只有**入口** ⇒ Note 披露
 *                             「近邻增量入口不作门禁基线」＋「与 T-08 不同」。
 *                             ⇒ **实测**（medium 档 11 采样 × 5 轮 ⇒ min 82.333 /
 *                             85.270 / 91.091 / 91.624 / 92.057 ms ⇒ **中位
 *                             91.091 ms**；50000/50000 解出；small 18.362 ms、
 *                             large 443.554 ms）⇒ **目标值**：91.091 × 1.75 ＝
 *                             **159.4 ms** ⇒ **"< 160 ms"**（旧值 "< 220 ms" ＝
 *                             旧基线 123.017 ×1.75；**改入口后实测快了 ~26%** ⇒
 *                             目标值随实测**收紧**）。
 *                          ③ **T-03 / T-10 去掉「代测」二字**：[代测:平行加工族] →
 *                             [待XK·**实调**平行加工族]、[代测:等高铣族(本轮1组)] →
 *                             [待XK·**实调**等高铣族(本轮1组)] ⇒ 依据：实调族
 *                             本身是 **XK 桩** ⇒ **一个数都没产出** ⇒ 「代测」在
 *                             本仓的准确含义是"**测了另一个内核、有测量产出**"
 *                             ⇒ 二者是**零覆盖** ⇒ 名字保留"实调哪个族"（有价值
 *                             的信息）但去掉**不成立**的性质词 ⇒ **不进基线 ⇒
 *                             改名不影响现有 medium 基线**。
 *                          ④ **T-08 后缀补「逐点」**：「[代测:刀轴插值+五轴IK内核]」
 *                             → 「[代测:刀轴插值+**逐点**五轴IK内核]」⇒ 披露粒度与
 *                             K-02 统一（**同一个 `XnIk_Solve`，在 K-01 改前被叫
 *                             「批量IK」、在 T-08 叫「五轴IK」** ⇒ 粒度不统一）。
 *                          ⇒ **行为面**：**K-02 的测量对象变了**（入口）＋ **K-02 /
 *                             K-06 / T-08 的 name 变了** ⇒ **这三条的基线（名字 ＋
 *                             数字）必须重拍**；**T-03 / T-10 的 name 变了但不在
 *                             基线内** ⇒ 不影响现有基线；其余是注释与 Note 文本。
 *                             ⇒ **K-06 的目标值不变**（"0" —— 指标是**逐位差异
 *                             计数**，不是耗时；改名不改判据）。
 *      2026-10-24  rev6  负责人（D-272 补充 · 机型口径订正）：**K-01 的机型由 T-T
 *                          切到 T-H**（台转 + 头摆）⇒ **与 13 篇 §2.3 的字面口径
 *                          一致** ⇒ **不再需要「机型代测」披露**：
 *                          ① ★ **「结论错误」登记（反面教材，如实记）**：rev5 的
 *                             交付报告写「**T-H 机型（仓内不可得）** ⇒ 按裁决在 Note
 *                             披露代测」⇒ **该前提不成立** —— 当时的**唯一**仓库
 *                             事实是"bench 夹具只建了一台 **T-T** 机"
 *                             （`TableTableOpts` 的 `XN_KIN_TABLE_TABLE`），而
 *                             "**仓内有没有 T-H**"**从未查证**（未查
 *                             `XnKinType` 枚举、未查机床分派、未查 IK 旋转解
 *                             分派、未查单测范例）⇒ ⇒ **把来件里的「若不可得则
 *                             Note 披露」当成了既成事实** ⇒ **未验证的推断被写成
 *                             结论** ⇒ 本次按实测改正（**教训：裁决里的「若…」是
 *                             条件，不是事实；条件必须自己查**）。
 *                          ② **T-H 在仓内可得（四样齐备，均可复算）**：
 *                             `XN_KIN_TABLE_HEAD`（`include/XN/Machine/Machine.h`
 *                             的 `XnKinType`）／机床分派（`src/Machine/Machine.cpp`
 *                             的 `sCheckKinConsistency`：T-H 要求 **2 根旋转轴
 *                             ＋ ≥3 根平移轴 ＋ STRADDLE 布局**）／IK 旋转解
 *                             （`src/IK/Inverse.cpp` 的 `XnIk_RotTableHead`）／
 *                             单测范例（`tests/Unit/TestIk.cpp` 的
 *                             `TableHeadStraddleOpts`，链序 [旋Y][X][Y][Z][旋X]）。
 *                          ③ **夹具改动**：新增 T-H 机（`fx.machTH`，STRADDLE 链
 *                             [旋台][X][Y][Z][旋头]，与单测同构）＋ T-H 位姿表
 *                             （`BuildPosesTH`）⇒ K-01 的刀路改由 **T-H 的 FK
 *                             位姿**生成（`fx.posesTH`）。
 *                             ⇒ **角色化赋值**（`JointRoles` / `RolesAt`）：位姿
 *                             公式按**物理角色**（外侧旋转／内侧旋转／X／Y／Z）
 *                             赋值 ⇒ **换机型时同一角色的关节指令逐位相同**
 *                             ⇒ "只换机型"的对照才是单变量。
 *                          ④ **实测（T-H 与 T-T 同场对照，11 采样 × 4 轮交替）**：
 *                             **T-H**：50000/50000 解出、**坏 0、锁 0**、就地回填
 *                             抽查 16/16 有效；medium 档 min **93.300 / 95.531 /
 *                             98.140 / 101.431 ms**（中位 **96.84**）⇒ 目标值
 *                             **"< 175 ms"**（96.84 × 1.75 ≈ 169 ms）**不变**。
 *                             **T-T 对照**（同场、同公式、同规模）：min 95.428 /
 *                             98.280 / 98.594 / 103.031 ms（中位 **98.44**）⇒
 *                             **机型差 ≈ −1.6%**（噪声量级内 ⇒ 机型差**不显著**）。
 *                             small 档：T-H 21.081 / T-T 19.315 ms（+9.1%）；
 *                             large 档：T-H 504.365 / T-T 483.819 ms（+4.2%）。
 *                          ⑤ **登记名**：K-01 改为「批量IK(**T-H**五轴,整条刀路)」
 *                             ⇒ **name 进基线** ⇒ **基线（名字 ＋ 数字）必须
 *                             重拍**（负责人统一执行）。
 *                          ⑥ **Note 文本**：K-01 的 Note 去掉「代测机型」披露、改
 *                             为「T-H 五轴＝台转+头摆」；**T-03 / T-10 的 Note
 *                             调整为「状态码收尾」**（`bench/Bench.cpp` 的 `Note()`
 *                             尾字节吞缺陷已由负责人修复 ⇒ 状态码可完整收尾）。
 *                          ⇒ **行为面**：**K-01 的测量对象变了**（机型 ＋ 入口）⇒
 *                             **基线必须重拍**；T-03 / T-10 的 name 不变（仍不进
 *                             基线）；其余是注释与 Note 文本。
 *                          ⑦ **夹具固定开销（rev6 的 T-H 读数，取代 rev5 ⑥）**：
 *                             净值夹具开销 **20,149,619 指令 / 3,979,058 分支**
 *                             （启动 1,866,238 / 335,633）⇒ 相对基线记录的
 *                             11,351,729 / 2,185,743 ＝ **+77.5% / +82.0%**
 *                             ⇒ **超门禁夹具对称性阈值 15%** ⇒ **基线必须整体
 *                             重拍（含 `fixture_overhead`）** ⇒ 否则 G6 会以"夹具
 *                             判据失效"判红（**非产品变慢**）。
 *      2026-10-24  rev5  负责人（13 篇 §2.3 的 D-272 裁决落地）：**K-01 切到批量
 *                          入口** ＋ **两条登记名订正** ＋ **文件头分档自述重写**：
 *                          ① **K-01 改测批量入口 `XnIk_SolvePath`**（**整条刀路**为
 *                             输入）：⇒ 13 篇 §2.3 的「批量 IK」判据**首次有覆盖**
 *                             （此前全仓无套件调该入口）；**K-02 不动** ⇒ 两者
 *                             **不再测同一件事**（K-01＝刀路级批量解算，
 *                             K-02＝逐点增量解算）。
 *                             ⇒ **新夹具**：五轴刀路由**夹具预建**（`fx.ikPath`，
 *                             `BuildFiveAxisPath`）——套件函数被**整体计时** ⇒
 *                             建路若在套件内，建路开销会混进「批量解算」的测量。
 *                             ⇒ **规模分档不变**：`Scale(10000, 50000, 250000)`
 *                             （与夹具建路同源常量 `kIkMoves*`）。
 *                             ⇒ **目标值**：实测（medium 档 11 采样 × **9 轮** ⇒ min
 *                             94.96 / 95.37 / 96.79 / 97.71 / 97.75 / 98.39 /
 *                             101.78 / 102.06 / 102.37 ms ⇒ **中位 97.75 ms**）
 *                             ×1.75 ＝ **171 ms** ⇒ **"< 175 ms"**
 *                             （旧值 "< 160 ms" ＝ 旧基线 91.35 ×1.75）。
 *                             ⇒ **K-01 的套件名未改**（「批量IK(T-T五轴,整条刀路)」）
 *                             ——改用批量入口**之后**它**首次与实测一致**。
 *                             ⚠️ **已被 rev6 取代**：机型随后由 T-T 切到 **T-H**
 *                             ⇒ 名字改为「批量IK(T-H五轴,整条刀路)」（上句仅作
 *                             rev5 的考古线索）。
 *                          ② **T-03 / T-10 登记名按 13 篇 §2.2 的 D-272 补披露**
 *                             （前缀仍是正本场景 ⇒ 编号映射不破）：T-03 →
 *                             「Voronoi区域清除[代测:平行加工族]」（实调
 *                             `rough_parallel`）；T-10 → 「参数扫描(100组xT-01)
 *                             [代测:等高铣族(本轮1组)]」（实调 `rough_zlevel`、**只跑
 *                             1 组**、**不是 T-01**）⇒ **name 会进基线** ⇒ 但二者
 *                             当前**不在** medium 基线里（`XK_PENDING` 不收）⇒
 *                             **现有基线不受影响**；**K-01 的基线数字须重拍**。
 *                          ③ **文件头「规模分档」自述按 D-272 逐条重写**：**无量**
 *                             （P-02 / P-04 / T-02 / T-03：XK 桩 ⇒ 规模维度根本没
 *                             实现）⇒ **显式排除**；**扫描维度未实现**（T-10）⇒
 *                             **显式排除**；**方向相反**（T-09：bench 500000 点 vs
 *                             正本 10000 孔）⇒ **保留 bench 的 500000** ＋
 *                             **双侧显式登记**（不静默）。
 *                          ④ **删掉不存在的引用**：原「13 篇 §1 纪律 1 允许以实测为
 *                             基线」——正本 §1 的五条纪律**无此表述** ⇒ 改指**本地
 *                             纪律**（本文件的分档规则 ＋ 门禁冻结的 15% 阈值）。
 *                          ⑤ **计数自校**（15 ＋ 10 ＋ 1 ＝ 26）**不变**：T-03 /
 *                             T-10 的「代测」是**族级披露**且**无计时** ⇒ 不计入
 *                             「6 项代测且实测到计时」⇒ 分类与计数均未变。
 *                          ⑥ ★ **夹具固定开销上涨（如实登记；影响基线重拍）**：五轴
 *                             刀路在**夹具**里建 ⇒ 夹具净值开销（perf 计数器：
 *                             「建夹具跑」−「`--list` 早退」）由基线记录的
 *                             **11,351,729 指令 / 2,185,743 分支**涨到
 *                             **19,796,135 指令 / 3,947,021 分支**
 *                             （**+74% / +81%**；**rev5 的 T-T 机型读数，已被
 *                             rev6 的 T-H 读数取代**）⇒ ⇒ **超过门禁的夹具对称性
 *                             阈值（15%，`tools/benchgate.py` 的
 *                             `FIXTURE_ASYMMETRY_RATIO`）** ⇒ ⇒ **基线必须整体
 *                             重拍（含 `fixture_overhead` 字段）** ⇒ 否则 G6 会以
 *                             "夹具判据失效"判红（**那不是产品变慢的结论**——
 *                             夹具是**量具**，本条只是把量具做重了）。
 *                          ⇒ **行为面**：**K-01 的测量对象变了**（换入口 ⇒ 基线须
 *                             重拍）；**T-03 / T-10 的 name 变了**（不进现有基线）；
 *                             其余全是注释与 Note 文本（Note **不进基线、不进
 *                             G6 比较面** ⇒ 零门禁影响）。
 *      2026-10-23  rev4  负责人：**26 套件 × 13 篇 §2 口径映射只读审计**落地后的
 *                          自述订正（纪律⑲：描述失真）：
 *                          ① **文件头计数错**：原「可跑 14 ＋ XK 阻塞 10 ＋ 代测 4」
 *                             ＝ 28 ≠ 26 ⇒ 订正为「**可跑 15**（进基线）＋
 *                             **XK 阻塞 10** ＋ **部分实现 1**（K-04）＝ **26**」，
 *                             且「代测」实为 **6** 项（原只列 4 项，漏 P-01 与 T-08）
 *                             ⇒ 并给出**计数自校**式（15＋10＋1＝26）。
 *                          ② **T-08 注释失真**：原写「五轴 IK（`XnIk_SolvePath`）」，
 *                             实调为**逐点** `XnIk_Solve` ⇒ 与 K-01 同型债，一并订正。
 *                          ③ **T-10 的 Note 与代码矛盾**：原 Note 写「参数扫描 100 组」，
 *                             而代码**只跑 1 组** ⇒ Note 改为如实描述。
 *                          ④ **T-03 的 Note 括号不配对**（`rough_parallel；…`）⇒ 补全。
 *                          ⑤ 待裁⑥ 的「**未逐条核对过**」已**过期**（审计已完成）⇒
 *                             改为审计结论；审计新发现的**四条事实**登记为**待裁⑦**。
 *                          ⇒ 行为面：仅两处**运行时 Note 文本**变（Note **不进基线、
 *                             不进 G6 比较面** ⇒ 零门禁影响）；其余全是注释。
 *      2026-10-23  rev3  负责人：订正**三处陈旧自述**（批量 IK 栈越界）——旧
 *                          描述称批量入口在非 MIN_TURN 模式下块长取成整条刀路
 *                          ⇒ 越栈；该缺陷**已在 D-81 / W41（`9c0d05e`）关闭**
 *                          （块长恒 ＝ `kMinTurnBlock`；块缓冲经 Arena ⇒ 栈
 *                          占用与刀路长度无关）⇒ 本文件的自述**失真**，按
 *                          「原出处标注」体例订正（不静默改写）；**K-01 口径
 *                          不动**（换入口＝换测量对象 ⇒ 须专门一轮 ＋ 基线
 *                          重拍）⇒ 新增待裁 ⑥（机型/入口/规模三项与 13 篇
 *                          §2.3 不一致）。
 *      2026-10-23  rev2  W268：修 N-05 的**栈缓冲区溢出**——固定容量栈数组
 *                          `kMaxOps=1200` < large 档 `nOps=2000` ⇒ 越栈 ⇒
 *                          `*** buffer overflow detected ***` ⇒ abort（rc=134）
 *                          ⇒ **large 档整体不可用**；**基线 commit d32d249 同样崩**
 *                          ⇒ 长期夹具缺陷、**不是回归** ⇒ 改为**按 nOps 精确分配**
 *                          （`std::vector`；容量与规模同源 ⇒ 结构上不可越界；
 *                          bench 框架允许 `std::vector`，`src/` 的零分配铁律不适用）
 *      2026-10-20  rev1  W35：26 个黄金基准套件的真实实现（骨架期全为 nullptr）
 *============================================================================*/
/*  【盒式头续篇 · 事实一条未删，仅移位】★ **规模分档说明的适用范围（2026-10-24，D-272 逐条裁决；2026-10-24 复算补正）**：
 *      "默认档规模比它小 1~2 个数量级"**不是**对全部 26 条都成立 ⇒ **逐条登记**
 *      （bench 侧；正本侧同步登记于 13 篇 §2.2 的 D-272 表）——
 *        · **无量 ⇒ 显式排除**（不是"差 1~2 个数量级"，是"**规模维度根本没
 *          实现**"）：**P-02 / P-03 / P-04 / T-02 / T-03 / T-04 / T-06 / K-03**
 *          —— 它们的规范入口是 **XK 桩**（`XnGeomPrep_Build` /
 *          `XnGeomSet_Create` / `XnStock_Build` / `XnStrategy_Run(...)` /
 *          `XnSim_CheckGouge` 恒返回 `XN_NOT_IMPLEMENTED`
 *          或 `XN_STALE_HANDLE`）⇒ **规模维度根本不存在** ⇒ 本文件的「规模分档」
 *          纪律**不适用**（它们也不进基线，见上）。
 *        · **扫描维度未实现 ⇒ 显式排除**：**T-10** —— 名义场景是"100 组参数扫描"，
 *          而代码**只跑 1 组** ⇒ **参数组数不是「规模」** ⇒ 不套用规模分档说明。
 *        · **方向相反 ⇒ 保留 bench 侧、显式登记**：**T-09** —— 正本场景是
 *          **10000 孔**，而本套件实测 **500000 点**（bench **更大**）⇒ ⇒
 *          **保留 bench 的 500000**（量具需要分辨率：10000 孔的耗时可能低于计时
 *          分辨率）⇒ **本文件与正本双侧显式登记该分档** ⇒ **不静默**。
 *        · **同单位可比 ⇒ 成立**（唯一可谈"小 1~2 个数量级"的一类）：**K-01 /
 *          N-01 / N-04 / K-04 / K-05** —— 正本登记 **100 万 Move**，本文件 medium 档
 *          **50000 Move**（`kIkMovesMedium` / `pathMoves`）⇒ **20×（1.30 个
 *          数量级）**；其中 `K-04` 只测到时间轴（`status=PARTIAL`）。
 *        · **无规模差 ⇒ 显式登记**：**N-05** —— 正本登记"1000 工序 + 1000 刀路，
 *          medium 档；large 档 2000"，本文件 medium 档实测**工序 1000 道 + 刀路
 *          1000 条** ⇒ **差 = 0** ⇒ **不属**"小 1~2 个数量级"。
 *        · **单位不可比 ⇒ 不适用**：**P-01 / T-01 / T-05 / T-07 / T-08 / K-02 /
 *          N-02 / N-03 / K-06** —— 本文件量的是**内核点次数**（`T-01` medium 档
 *          1000000 个离散步长点）或**同一夹具刀路**（50000 Move），正本登记的是
 *          **面数 / 孔数 / 无规模** ⇒ **不得**把这两个数说成"差 N 个数量级"。
 *        · **场景级上界 vs 判别性判据 ⇒ 不适用**：**P-05** —— 13 篇 §2.1 注② 已
 *          自述该行是**上界、非判别性判据**；本文件实测的是判别性判据
 *          （0.25 mm 列网格 ＋ 标记/探针，medium 档 50000 次、150 mm 见方）⇒
 *          两者**不构成"差几个数量级"**。
 *
 *      **待裁（契约缺口；本组只登记，不在实现里偷偷绕过）**：
 *        ① ~~**批量 IK 栈越界**~~ —— **已解决（D-81 / W41；提交 `9c0d05e`）**：
 *           旧描述：非 MIN_TURN 模式下 `SolvePathCore` 把块长取成整条刀路
 *           （`blockSize = n`），块内缓冲只有 32 行 ⇒ 刀路超过 32 个 Move 即
 *           **栈越界写**（内存破坏 / SIGSEGV；不是"结果不准"）。
 *           ⇒ **现状**：`SolvePathCore` 的块长**恒等于** `kMinTurnBlock`（32）
 *           （`src/IK/Inverse.cpp`），与块缓冲容量**同一常量** ⇒ **结构上不可能
 *           越界**；块缓冲自 W257b 起**经 Arena 分配** ⇒ 栈占用与刀路长度无关。
 *           ⇒ **本文件已改用批量入口 `XnIk_SolvePath`**（D-272；本次落地）：
 *             原理由（规避越界）早已失效 ⇒ 口径变更（换测量对象）的**专门一轮**
 *             ＝ 本次 ⇒ **K-01 的基线须重拍**（详见待裁 ⑥）。
 *        ② ~~**`XnTrochoidOpts` 重名**~~ —— **已解决（D-109 / W64）**：
 *           `XN/Math/Entry.h` 与 `XN/Strategy/Trochoid.h` 曾**各自定义同名
 *           结构体**（`Strategy/HSM.h` 还间接包含后者）⇒ 同一 TU 不可同时
 *           包含这两个头 ⇒ **ODR 违规**（同名不同布局的类型同处一个程序）。
 *           ⇒ 已把 **L1 侧改名**为 `XnEntryTrochoidOpts`（**布局零变化**），
 *           L6 侧一字不改 ⇒ 两个头**现在可以同时包含**。
 *           本文件**仍不包含** `Strategy/Trochoid.h` 与 `Strategy/HSM.h`
 *           （T-05 / T-07 走 `Math/Entry.h` 的公开内核；不因此处改动作扩大
 *           基准覆盖面）。
 *        ③ **CL 上限的"默认值"未落地**：`IO/CL.h` 写 `maxMoves` / `maxBytes`
 *           "<= 0 = 引擎默认"，但 `src/IO/CL.cpp` 的导出/导入路径**直接拿原值
 *           比较**（0 ⇒ "上限 0"）⇒ 传 0 的非空刀路一律 `XN_IO_LIMIT`。
 *           本文件因此**显式给足上限**。建议：实现侧补默认替换。
 *        ④ **仿真无并行档**：`XnSim_Run` 的 `parallel > 1` 显式返回
 *           `XN_NOT_IMPLEMENTED`（`src/Sim/Sim.cpp` rev2：不留假开关）⇒
 *           13 篇 §2.3 的"仿真正交性"在本构建**无法在仿真门面上执行**；
 *           K-06 改在**引擎的真实并行路径**（`XnThread_RunChunks` +
 *           `XnThread_ReduceDoubles`）上做逐位比对。
 *        ⑤ **13 篇 P-05 的"体素 0.2 mm"与实现的"列模型 0.25 mm"不一致**：
 *           XN 实现的残料表示是列模型（`src/Setup/StockQuery.cpp` 的
 *           `kCellXY = 0.25`，06 篇 §4.4 的工程下限），体素表示随 XK 接入后
 *           另立。P-05 的名字里已标明实测的是**列模型**。
 *        ⑥ ~~**K-01 的机型/入口/规模三项与 13 篇 §2.3 的口径不一致**~~ ——
 *           **三项全部对齐（本次落地）**：入口＝批量；**机型＝T-H**；规模由
 *           「规模分档」纪律解释（不属待裁）：
 *           ▸ **入口（已做）**：13 篇 §2.3 写「**批量** IK」⇒ `SuiteK01` 改调
 *             **批量入口 `XnIk_SolvePath`**（**整条刀路**为输入，不是逐点循环）
 *             ⇒ 换测量对象 ⇒ **基线须重拍**（负责人统一执行）。
 *             ⇒ 旧实现那句"仍用逐点入口的理由不是能力缺口、只是换测量对象"的
 *             待裁状态**就此关闭**（旧理由已失效，见 `SuiteK01` 的 `@note`）。
 *           ▸ **机型＝T-H（台转 + 头摆）——**与 13 篇 §2.3 字面一致**：仓内 T-H
 *             **可得**（枚举 `XN_KIN_TABLE_HEAD`、机床分派 `sCheckKinConsistency`、
 *             IK 旋转解 `XnIk_RotTableHead`、单测范例 `tests/Unit/TestIk.cpp` 的
 *             `TableHeadStraddleOpts` **四样齐备**）⇒ 夹具新建一台 **STRADDLE**
 *             布局的 T-H 机（链序 [旋台][X][Y][Z][旋头]）⇒ 刀位取自**该机**的 FK
 *             位姿 ⇒ ⇒ **实测 50000/50000 解出、坏 0、锁 0**（T-T 对照同场实测
 *             机型差 ≈ **−1.6%**，见下「机型差实测」）⇒ ⇒ **不需要「机型代测」
 *             披露**（口径已对齐）⇒ 套件名改为「批量IK(**T-H**五轴,整条刀路)」
 *             ⇒ **name 进基线 ⇒ 基线须重拍**。
 *             ⚠️ **本条曾被误判**：早前一轮曾据"仓内夹具只有 T-T"写成"**T-H 不可得**
 *             ⇒ Note 代测披露"—— 那是**未查 `XnKinType` 枚举**的**推断**，不是
 *             实测结论 ⇒ **口径与仓库事实冲突** ⇒ 本次按实测改正（详见变更日志
 *             rev6 的"结论错误"登记）。
 *           ▸ **规模**：medium 档 50000 Move vs 正本 100 万 Move ⇒ 属「默认档
 *             小 1~2 个数量级」⇒ 由「规模分档／目标值的依据」解释 ⇒ **不属待裁**。
 *        ⑦ ~~**两条套件的「登记名」与「实测对象」不符**~~ —— **已按 13 篇 §2.2
 *           的 D-272 裁决落地**：登记名改为「正本场景 ＋ `[待XK·实调…]`」（前缀
 *           不变 ⇒ 编号映射不破；后缀与实际调用的族**逐字一致**）：
 *           ▸ **T-03**：「Voronoi区域清除[待XK·实调平行加工族]」（实调
 *             `XnStrategy_Run(rough_parallel)`；仓内无 Voronoi 族）。
 *           ▸ **T-10**：「参数扫描(100组xT-01)[待XK·实调等高铣族(本轮1组)]」（实调
 *             `XnStrategy_Run(rough_zlevel)`；**只跑 1 组**、**不是 T-01 的族**）。
 *           ⇒ ★ 二者的**实调族本身也被 XK 阻塞** ⇒ **零覆盖：无计时、不进基线**
 *             ⇒ ⇒ **名字里不标「代测」**（本仓「代测」＝"测了另一个内核、有测量
 *             产出"；符合的是上面那 **6** 项 ⇒ 这两条是**零覆盖**，不是代测）。
 *           ⇒ **基线影响（如实登记）**：二者当前**不在**
 *             `docs/BENCH/baseline-medium.json` 里（`benchgate.py --write-baseline`
 *             只收 `status == OK` ⇒ `XK_PENDING` 不收）⇒ **改名不影响现有 medium
 *             基线**；若将来在 XK=ON 档采基线，则须用**新名**重采。
 *           ⇒ **K-01 的名字**：随机型口径对齐改为「批量IK(**T-H**五轴,整条刀路)」
 *             （前缀不变 ⇒ 编号映射不破）⇒ **name 进基线** ⇒ 与 K-01 的**测量对象
 *             已变**叠加 ⇒ **K-01 的基线（名字 ＋ 数字）必须重拍**。
 *        ⑧ ★ **K-06 的「仿真正交性」今天零覆盖（外部阻塞；待正本侧登记）**：
 *           13 篇 §2.3 的 K-06 场景是「**仿真正交性**（结果逐位差异必须为 0）」，
 *           而 `XnSim_Run` 的 `parallel > 1` 被**显式拒绝**为 `XN_NOT_IMPLEMENTED`
 *           （`src/Sim/Sim.cpp` 的 rev2「**不留假开关**」）⇒ ⇒ **仿真正交性在本
 *           构建从未执行过** ⇒ 改前 K-06 的名字声称「仿真正交性」而**名实不符**
 *           （与 K-01 同型）⇒ ⇒ **登记名改为「并行分块归约正交性(8线程 vs 1线程)」
 *           （实测的是引擎的真实并行路径：`XnThread_RunChunks` ＋
 *           `XnThread_ReduceDoubles` 的逐位比对）⇒ ★ **不得因改名而让人以为
 *           「仿真正交性」已被覆盖** ⇒ 本条**零覆盖事实**须在正本侧显式登记
 *           （负责人处置）；**基线须重拍**（`name` 进基线）。
 *        ⑨ ★ **K-02 改测逐点直接解（门禁完整性）**：改前 K-02 调的是
 *           `XnIk_SolveIncremental`（伪逆投影），而 `include/XN/IK/Inverse.h`
 *           **明文**判它「**仅供交互预览**，**不得用于门禁基线**。[INTERNAL]」、
 *           且明写「**增量解与逐位解不会逐位一致**」⇒ ⇒ **基线里躺着的是一个被
 *           契约禁止的用例**（比 K-01 更隐蔽：名字当时与实测**相符**，但**实测
 *           本身被禁止**）⇒ ⇒ 改调 **[STABLE]** 入口 `XnIk_Solve`（内部即
 *           `XnIk_SolveDetail` 逐位解；**不**直接调 `[INTERNAL]` 的
 *           `XnIk_SolveDetail` ⇒ 基线不会因内部重构而漂）⇒ 登记名改为
 *           「**IK逐点直接解求解**」⇒ **基线须重拍**（名字 ＋ 数字）。
 *           ⇒ **近邻增量这条路径不可门禁化**的事实**由负责人在正本侧显式登记**
 *           ⇒ **不靠改名字糊过去**。 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/AxisField.h"
#include "XN/Math/Entry.h"
#include "XN/Math/Pos.h"
#include "XN/Math/Step.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"
#include "XN/IO/CL.h"
#include "XN/IO/Project.h"
#include "XN/IO/XNFormat.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Prep.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Tool/Tool.h"

#include "Bench.h"

namespace {

/// 套件状态码（框架的公开枚举；此处取到匿名命名空间，省去逐处限定）。
using xnb::XNB_OK;
using xnb::XNB_FAIL;
using xnb::XNB_XK;
using xnb::XNB_NOTIMPL;
using xnb::XNB_PARTIAL;

/// 累加器（防止编译器把纯调用循环优化掉）。
volatile double g_sink = 0.0;

/// 单个 Arena 的字节上限（1 GiB；大档位的 100 万 Move 刀路约 200 MB）。
constexpr int64_t kArenaBytes = 1024 * 1024 * 1024;

/// 每行的 Move 数（阶梯刀路的行宽；决定角点密度）。
constexpr int32_t kPerRow = 32;

/// FK 位姿表的条目数（五轴刀路的位姿循环长度）。
constexpr int32_t kPoseCount = 256;

/// 由 FK 生成的位姿表（刀尖 + 刀轴）。
struct Poses
{
    XnVec3 tip[kPoseCount];
    XnAxis axis[kPoseCount];
};

/// 引擎实体夹具（刀具 / 机床 / 工序；进程期共享，只建一次）。
struct Fixture
{
    XnContext*   ctx     = nullptr;
    XnPartition* part    = nullptr;
    int32_t      partId  = 0;
    XnHandle     toolFlat = XN_HANDLE_NULL;   ///< D20 平底刀
    XnHandle     toolBall = XN_HANDLE_NULL;   ///< D6 球头刀
    XnHandle     mach3    = XN_HANDLE_NULL;   ///< 三轴机
    XnHandle     mach5    = XN_HANDLE_NULL;   ///< T-T 五轴机
    XnHandle     setup    = XN_HANDLE_NULL;
    XnHandle     group    = XN_HANDLE_NULL;
    /// 族键 → 策略句柄 / 工序句柄（4 个会被规范路径探测到的族）。
    struct Family
    {
        const char* key;
        XnHandle    strat;
        XnHandle    op;
    };
    Family fams[4] = {};
    XnArena* pathArena = nullptr;             ///< 共享刀路（只读用途）
    XnToolpath* path  = nullptr;              ///< 共享阶梯刀路（10 万 Move 量级）
    int32_t    pathMoves = 0;
    XnHandle   machTH  = XN_HANDLE_NULL;      ///< T-H 五轴机（台转 + 头摆）
    XnToolpath* ikPath  = nullptr;            ///< K-01 批量 IK 的刀路（T-H 机型）
    int32_t    ikMoves  = 0;
    Poses      poses;                         ///< FK 生成的五轴位姿表（T-T 机型）
    Poses      posesTH;                       ///< FK 生成的五轴位姿表（T-H 机型）
    XnToolpath* clashPath = nullptr;          ///< K-07 门面级碰撞的刀路（**含非切削段**；预建）
    int32_t    clashMoves = 0;                ///< 该刀路的 Move 数
};

/// K-01 批量 IK 的刀路规模（分档纪律：small / medium / large）。
/// @note **夹具建路与套件实测同源**：夹具（`IkMoves`）与套件（`Scale`）都读
///       这三个常量 ⇒ 规模不会漂（**缓冲区容量必须与档位规模同源**）。
constexpr int32_t kIkMovesSmall  = 10000;
constexpr int32_t kIkMovesMedium = 50000;
constexpr int32_t kIkMovesLarge  = 250000;

/// 按规模档位取规模（0=small / 1=medium / 2=large）。
int32_t Scale(const xnb::BenchCtx& c, int32_t small, int32_t medium, int32_t large)
{
    if (c.sizeTier == 0) {
        return small;
    }
    if (c.sizeTier == 2) {
        return large;
    }
    return medium;
}

/// 按规模档位取 **K-01 批量 IK 的刀路规模**（0=small / 1=medium / 2=large）。
/// @note 与 `Scale` 同口径，但入参是**档位号**（夹具在 `main` 里建路时用得上；
///       套件里用 `Scale` 读 `BenchCtx::sizeTier` ⇒ 两者同源，见 `kIkMoves*`）。
int32_t IkMoves(int sizeTier)
{
    if (sizeTier == 0) {
        return kIkMovesSmall;
    }
    if (sizeTier == 2) {
        return kIkMovesLarge;
    }
    return kIkMovesMedium;
}

/// 建 Arena（带配额；失败返回 nullptr）。
XnArena* MakeArena()
{
    XnArenaQuota q;
    std::memset(&q, 0, sizeof(q));
    q.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    q.maxBytes   = kArenaBytes;
    XnArena* a = nullptr;
    if (XnArena_Create(&a, &q) != XN_OK) {
        return nullptr;
    }
    return a;
}

/// 单位正交基（右手系；z = 主轴，x = 参考轴，y = z × x）。
XnFrame BaseFrame()
{
    XnFrame f;
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z      = XnAxis{ 0.0, 0.0, 1.0 };
    f.x      = XnVec3{ 1.0, 0.0, 0.0 };
    f.y      = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 造一个关节定义。
XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    std::memset(&j, 0, sizeof(j));
    j.type   = type;
    j.dir    = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT   = lo;
    j.maxT   = hi;
    return j;
}

/// 三轴机（三轴机是 IK 的解析基准：旋转步恒等，IK 退化为线性解）。
XnMachineOpts ThreeAxisOpts()
{
    XnMachineOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name       = "XN_BENCH_3AXIS";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin      = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity  = 20;
    o.atc.nStations = 10;
    o.atc.initSta   = 1;
    return o;
}

/// T-T 五轴机：物理串联序 [旋1][旋2][X][Y][Z]（旋转轴全在平移块**之下**）。
XnMachineOpts TableTableOpts()
{
    XnMachineOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name       = "XN_BENCH_TT_5AXIS";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin      = XN_KIN_TABLE_TABLE;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity  = 20;
    o.atc.nStations = 10;
    o.atc.initSta   = 1;
    return o;
}

/// T-H 五轴机（**台转 + 头摆**）：物理串联序 [旋台][X][Y][Z][旋头]（**STRADDLE**）。
/// @note **布局是硬约束（建机期交叉校验）**：`XnMachine_Create` 要求「旋转轴的
///       数量与位置须与 `chain.kin` 声明的构型一致」（`src/Machine/Machine.cpp`
///       的 `sCheckKinConsistency`）⇒ `XN_KIN_TABLE_HEAD` 要求**恰好 2 根**旋转
///       轴、**≥3 根**平移轴、且两根旋转轴**一前一后**夹住平移块
///       （`XN_LAYOUT_STRADDLE`）⇒ 本链 [旋][X][Y][Z][旋] 正是该布局 ⇒ 与
///       `tests/Unit/TestIk.cpp` 的 `TableHeadStraddleOpts` **同构**。
/// @note **旋转轴取 Y、X**：与该单测的 T-H 夹具同轴向 ⇒ 两边数字可比。
XnMachineOpts TableHeadOpts()
{
    XnMachineOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name       = "XN_BENCH_TH_5AXIS";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.kin      = XN_KIN_TABLE_HEAD;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity  = 20;
    o.atc.nStations = 10;
    o.atc.initSta   = 1;
    return o;
}

/// 平底铣刀规格。
XnToolOpts FlatToolOpts(int32_t number, double dia)
{
    XnToolOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize  = static_cast<int32_t>(sizeof(XnToolOpts));
    o.number      = number;
    o.kind        = XN_TOOL_MILL;
    o.geom        = XN_GEOM_FLAT;
    o.dia         = dia;
    o.cornerR     = 0.0;
    o.fluteLen    = static_cast<int32_t>(dia * 3.0);
    o.fluteZ      = 3;
    o.shankDia    = dia * 1.5;
    o.fluteToHolder = dia * 4.0;
    o.maxVc       = 250.0;
    o.maxFz       = 0.05 * dia;
    o.name        = "XN_BENCH_FLAT";
    return o;
}

/// 长方体毛坯。
XnStock MakeBlockStock(double sx, double sy, double sz)
{
    XnStock s;
    std::memset(&s, 0, sizeof(s));
    s.type  = XN_STOCK_BLOCK;
    s.frame = BaseFrame();
    s.size  = XnVec3{ sx, sy, sz };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 造一条 Move（合规记录：刀轴为单位向量 +Z、刀号 1、恒速切削）。
XnMove MakeMove(XnMoveKind kind, double x, double y, double z, double feed)
{
    XnMove mv;
    std::memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind       = kind;
    mv.tool       = 1;
    mv.pt         = XnVec3{ x, y, z };
    mv.axis       = XnAxis{ 0.0, 0.0, 1.0 };
    mv.feed       = feed;
    mv.speedMode  = XN_SPEED_RPM;
    mv.rpm        = 3000.0;
    mv.rpmMax     = 3000.0;
    mv.arcPlane   = XN_ARC_NONE;
    mv.arcSense   = XN_ARC_CCW;
    mv.comp       = XN_COMP_OFF;
    mv.link       = XN_LINK_NONE;
    return mv;
}

/// 造一条确定性的"阶梯"刀路：每行 `kPerRow` 段直线 + 1 段换行（90° 角点）。
/// @note **无随机数**：行内沿 +X 走，步距 2 mm；换行段沿 +Y 走 2 mm。
XnStatus BuildStair(XnArena* arena, int32_t nMoves, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    st = XnToolpath_Reserve(tp, nMoves);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        const int32_t row = i / (kPerRow + 1);
        const int32_t col = i % (kPerRow + 1);
        double x = 0.0;
        double y = 0.0;
        if (col < kPerRow) {
            x = static_cast<double>(col) * 2.0;
            y = static_cast<double>(row) * 2.0;
        } else {
            x = static_cast<double>(kPerRow - 1) * 2.0;
            y = static_cast<double>(row) * 2.0 + 2.0;
        }
        XnMove mv = MakeMove(XN_MOVE_FEED, x, y, -5.0, 800.0);
        mv.link = (col == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 造一条确定性的"五轴"刀路：刀位取自 **FK 生成的可达位姿**（256 个位姿循环）。
/// @note **为什么用 FK 而不是手写刀轴**：五轴构型的旋转解在"目标刀轴落在 XY
///       平面"这类位形上是**退化的**（解不唯一），枚举分支时会越界——本工程
///       的 IK 在那种输入上会崩。FK 生成的位姿天然落在可解域内（09 篇 §6 的
///       往返校核即以此为基准），且完全确定性（关节角是 i 的确定函数）。
/// @note 关节角序列为 i 的确定函数 ⇒ 同一输入两次跑逐位相同（P6）。

/// 关节的**物理角色值**（确定性公式；**与机型无关** ⇒ 换机型时同一角色的值不变）。
/// @note **为什么要按"角色"而不是按"链槽位"赋值**：T-T 的链序是
///       [旋1][旋2][X][Y][Z]、T-H 的链序是 [旋台][X][Y][Z][旋头] ⇒ 同一个链槽位
///       在两台机器上**不是同一个零件** ⇒ 若按槽位赋值，"只换机型"的对照就变成
///       "连零件都换了" ⇒ **不可比**。按角色赋值 ⇒ 两台机器上**同一角色的关节
///       指令逐位相同** ⇒ 机型差才是对照的唯一变量。
struct JointRoles
{
    double rotOuter;  ///< 外侧旋转关节（T-T 的旋1 ／ T-H 的工作台）
    double rotInner;  ///< 内侧旋转关节（T-T 的旋2 ／ T-H 的主轴头）
    double x;         ///< X 平移
    double y;         ///< Y 平移
    double z;         ///< Z 平移
};

/// 取第 i 个位姿的角色值（确定性公式；**无随机数、无系统时钟** ⇒ P6）。
JointRoles RolesAt(int32_t i)
{
    const double u = static_cast<double>(i) * 0.05;
    JointRoles r;
    r.rotOuter = 30.0 * std::sin(u);
    r.rotInner = 25.0 * std::cos(u * 0.7);
    r.x        = 100.0 * std::sin(u * 0.3);
    r.y        = 80.0 * std::cos(u * 0.11);
    r.z        = -20.0 + 5.0 * std::sin(u * 0.17);
    return r;
}

/// 由 FK 求一个位姿（失败 ⇒ 落回一个**确定的**默认位姿，不留未初始化值）。
bool PoseFromFk(XnHandle mach, const double q[5], XnVec3* tip, XnAxis* axis)
{
    if (XnIk_Forward(mach, q, 5, tip, axis) == XN_OK) {
        return true;
    }
    *tip  = XnVec3{ 0.0, 0.0, -10.0 };
    *axis = XnAxis{ 0.0, 0.0, 1.0 };
    return false;
}

/// 生成 **T-T（台台）** 位姿表：链序 [旋1][旋2][X][Y][Z]。
/// @note 角色 ⇒ 链槽位的映射：`旋1`=旋外侧、`旋2`=旋内侧、X/Y/Z 同名。
void BuildPosesTT(XnHandle mach, Poses& p)
{
    for (int32_t i = 0; i < kPoseCount; ++i) {
        const JointRoles r = RolesAt(i);
        const double q[5] = { r.rotOuter, r.rotInner, r.x, r.y, r.z };
        (void)PoseFromFk(mach, q, &p.tip[i], &p.axis[i]);
    }
}

/// 生成 **T-H（台头）** 位姿表：链序 [旋台][X][Y][Z][旋头]。
/// @note 角色 ⇒ 链槽位的映射：`旋外侧`=工作台、`旋内侧`=主轴头、X/Y/Z 同名。
void BuildPosesTH(XnHandle mach, Poses& p)
{
    for (int32_t i = 0; i < kPoseCount; ++i) {
        const JointRoles r = RolesAt(i);
        const double q[5] = { r.rotOuter, r.x, r.y, r.z, r.rotInner };
        (void)PoseFromFk(mach, q, &p.tip[i], &p.axis[i]);
    }
}

/// 造一条**五轴**刀路（**K-01 批量 IK 的输入**）：刀位取自 **FK 生成的可达位姿**。
/// @note **为什么不用 `BuildStair`**：阶梯刀路的刀轴恒为 +Z（三轴语义）⇒ 五轴 IK
///       在上面无解（目标是五轴机的完整位姿空间）⇒ 必须用 FK 位姿。
/// @note **无随机数**：位姿来自 FK 产物（`fx.posesTH`；关节角是下标的确定函数）⇒
///       **确定性**（P6）⇒ 同一档位两次运行输入逐位相同。
/// @note **轴归一化**：IR 写入门要求 `axis` 长度 == 1（容差 1e-9，`Toolpath.cpp`
///       的 `kAxisLenTol`）⇒ 这里再过一次公共入口 `XnAxis_Normalize` ⇒ 不依赖
///       FK 的舍入位。
/// @note **坐标系**：FK 产出的刀位在**机床系**；`XnMove.pt` / `XnMove.axis` 的
///       契约是**工件系** ⇒ 本仓机床的工件系（WCS 恒等：shift 全 0、β = 0）两者
///       数值一致 ⇒ 与既有逐点 K-01 的入参口径**同源**（不是新引入的偏差）。
XnStatus BuildFiveAxisPath(XnArena* arena, const Poses& poses, int32_t nMoves, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    st = XnToolpath_Reserve(tp, nMoves);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        const int32_t k = i % kPoseCount;
        XnMove mv = MakeMove(XN_MOVE_FEED, poses.tip[k].x, poses.tip[k].y, poses.tip[k].z, 800.0);
        mv.axis = poses.axis[k];
        if (XnAxis_Normalize(&mv.axis) != XN_OK) {
            return XN_BAD_PARAM;
        }
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// **K-07 门面级碰撞的刀路**（**前置声明**；实现见文件末尾的「K-07」小节）。
/// @note **为什么放在文件末尾**：本仓《14 篇》等处按**行号**引用本文件 ⇒ ⇒ 新增代码
///       尽量排在**全部既有引用之后**⇒ ⇒ 既有行号引用的漂移最小。
XnStatus BuildClashPath(XnArena* arena, int32_t nMoves, XnToolpath** out);

/// 建夹具：上下文 / 分区 / 刀具 / 机床 / 工序。
bool SetupFixture(Fixture& fx, int32_t pathMoves, int32_t ikMoves)
{
    if (XnContext_Create(nullptr, &fx.ctx) != XN_OK) {
        return false;
    }
    if (XnStore_CreatePartition(fx.ctx, &fx.part) != XN_OK) {
        return false;
    }
    if (XnThread_PartitionId(fx.part, &fx.partId) != XN_OK) {
        return false;
    }
    if (XnThread_Bind(fx.part) != XN_OK) {
        return false;
    }

    XnToolOpts t = FlatToolOpts(1, 20.0);
    if (XnTool_Create(fx.partId, &t, &fx.toolFlat) != XN_OK) {
        return false;
    }
    t = FlatToolOpts(2, 6.0);
    if (XnTool_Create(fx.partId, &t, &fx.toolBall) != XN_OK) {
        return false;
    }

    XnMachineOpts m = ThreeAxisOpts();
    if (XnMachine_Create(fx.partId, &m, &fx.mach3) != XN_OK) {
        return false;
    }
    m = TableTableOpts();
    if (XnMachine_Create(fx.partId, &m, &fx.mach5) != XN_OK) {
        return false;
    }
    BuildPosesTT(fx.mach5, fx.poses);

    /* ── T-H 五轴机（台转 + 头摆）：**K-01 的机型**（13 篇 §2.3 的字面口径）── */
    m = TableHeadOpts();
    if (XnMachine_Create(fx.partId, &m, &fx.machTH) != XN_OK) {
        return false;
    }
    BuildPosesTH(fx.machTH, fx.posesTH);

    /* ── Setup / Group：给策略族一个可用的工序上下文 ───────────────────────── */
    XnSetup su;
    std::memset(&su, 0, sizeof(su));
    su.machine      = fx.mach3;
    su.part         = XN_HANDLE_NULL;
    su.stock        = MakeBlockStock(200.0, 200.0, 50.0);
    su.fixture.solid = XN_HANDLE_NULL;
    su.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
    su.fixture.clampPt = -1;
    /* ★ 夹具**在场**（`active`）：这是 K-05 的「**夹具在场令牌**」的语义来源
       —— 本 Setup 实体句柄会被注入 `opts->fixture`（同分区）⇒ ⇒ 夹具类目标
       真被查询过。`solid` 仍为空（**仓内无独立夹具实体**）⇒ ⇒ 夹具几何由
       **解析式假后端**提供（**不得**塞进公共头）。 */
    su.fixture.active  = 1;
    su.fixtureSetup = XN_HANDLE_NULL;
    su.seq          = 0;
    su.name         = "XN_BENCH_SETUP";
    if (XnSetup_Create(fx.partId, &su, &fx.setup) != XN_OK) {
        return false;
    }
    if (XnGroup_Create(fx.partId, fx.setup, XN_HANDLE_NULL, &fx.group) != XN_OK) {
        return false;
    }

    /* 只登记**本文件会调用规范路径**的族。
     * @note `Strategy/Trochoid.h` 与 `Strategy/HSM.h` **不登记**：这两个头与
     *       `Math/Entry.h` 曾**重名定义 `XnTrochoidOpts`**（契约缺口，已由
     *       D-109 解决——L1 侧改名 `XnEntryTrochoidOpts`）⇒ 本文件仍按
     *       **只走 `Math/Entry.h` 的公开内核**的既定范围，不扩大覆盖面。 */
    static const char* kKeys[4] = {
        XN_STRAT_KEY_ZLEVEL, XN_STRAT_KEY_PARALLEL, XN_STRAT_KEY_FLOWLINE, XN_STRAT_KEY_REST
    };
    for (int i = 0; i < 4; ++i) {
        fx.fams[i].key   = kKeys[i];
        fx.fams[i].strat = XN_HANDLE_NULL;
        fx.fams[i].op    = XN_HANDLE_NULL;
        if (XnStrategy_Find(kKeys[i], &fx.fams[i].strat) != XN_OK) {
            return false;
        }
        XnOperation op;
        std::memset(&op, 0, sizeof(op));
        op.number    = i + 1;
        op.strategy  = fx.fams[i].strat;
        op.tool      = fx.toolFlat;
        op.group     = fx.group;
        op.seq       = i;
        op.enabled   = 1;
        op.simulated = 0;
        op.stockAllow = 0.0;
        op.comment   = "XN_BENCH_OP";
        op.skipReason = XN_SKIP_NONE;
        if (XnOperation_Create(fx.partId, fx.group, &op, &fx.fams[i].op) != XN_OK) {
            return false;
        }
    }

    /* ── 共享刀路（只读用途：后处理 / CL / 仿真工时）──────────────────────── */
    fx.pathArena = MakeArena();
    if (fx.pathArena == nullptr) {
        return false;
    }
    if (BuildStair(fx.pathArena, pathMoves, &fx.path) != XN_OK) {
        return false;
    }
    fx.pathMoves = pathMoves;

    /* ── K-07 门面级碰撞的刀路（**含非切削段**；实现见文件末尾的「K-07」小节）────
     * @note **预建而非在套件里建**：同 K-01 的纪律——套件函数被**整体计时** ⇒ 建路
     *       开销若混进套件测量，测到的就不是「门面碰撞接线」而是「建路 ＋ 接线」。
     * @note **为什么要另建一条**：门面级碰撞入口 `XnSim_RunClash` 的**缺省表**把段
     *       范围钉在 `XN_CLASHSEG_NONCUT` ⇒ ⇒ **刀柄与主轴头只参与非切削段** ⇒ ⇒
     *       共享阶梯刀路（**全是切削段**）会让门面的那半个分支**一项都跑不到**
     *       ⇒ ⇒ 这条刀路按**确定性公式**掺入非切削段。 */
    if (BuildClashPath(fx.pathArena, pathMoves, &fx.clashPath) != XN_OK) {
        return false;
    }
    fx.clashMoves = pathMoves;

    /* ── 共享五轴刀路（K-01 批量 IK 的输入；**T-H 机型**）──────────────────────
     * @note **预建而非在套件里建**：套件函数被**整体计时** ⇒ 建路若在套件内，
     *       **建路开销**会混进「批量解算」的测量 ⇒ 故刀路由夹具预建，套件只
     *       调一次批量入口（`XnIk_SolvePath`）。
     * @note **可写**：批量入口**就地回填** Move 的 A/B/C 与 `jointValid`
     *       （ADR-5）⇒ 这条刀路必须是可写的共享存储。
     * @note 刀位取自 **T-H 机床的 FK 位姿**（`fx.posesTH`）⇒ 天然落在 T-H 的
     *       可解域内（与 T-T 同理，见 `BuildFiveAxisPath` 的说明）。
     * @note 与阶梯刀路共用 `pathArena`（同一把 Arena ⇒ 只增不减）。 */
    if (BuildFiveAxisPath(fx.pathArena, fx.posesTH, ikMoves, &fx.ikPath) != XN_OK) {
        return false;
    }
    fx.ikMoves = ikMoves;
    return true;
}

/// 拆夹具。
void TeardownFixture(Fixture& fx)
{
    if (fx.pathArena != nullptr) {
        XnArena_Destroy(fx.pathArena);
        fx.pathArena = nullptr;
    }
    if (fx.part != nullptr) {
        XnThread_Unbind();
        XnStore_DestroyPartition(fx.part);
        fx.part = nullptr;
    }
    if (fx.ctx != nullptr) {
        XnContext_Destroy(fx.ctx);
        fx.ctx = nullptr;
    }
}

/// 取套件上下文里的夹具指针。
const Fixture& FxOf(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    return *static_cast<const Fixture*>(c->user);
}

// ═══════════════════════════════════════════════════════════════════════════
//  P 族：几何准备与残料
// ═══════════════════════════════════════════════════════════════════════════

/// **P-01 去特征决策**：对 N 个特征半径逐个判定"该刀具能否成形该特征"。
/// @note 规范路径 `XnDefeat_Analyze` 需 XK 的面遍历与特征识别（未接入）；
///       本套件测**去特征的判定内核**（`XnTool_CheckFeature`），规模与面数同阶。
int SuiteP01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 100000, 1000000, 5000000);
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double r = 0.5 + 0.0075 * static_cast<double>(i % 1000);
        acc += static_cast<double>(XnTool_CheckFeature(fx.toolFlat, r));
    }
    g_sink += acc;
    c->Note("去特征判定内核 XnTool_CheckFeature × " + std::to_string(n) +
            "（规范路径 XnDefeat_Analyze 待 XK）");
    return XNB_OK;
}

/// **P-02 缝合与简化**：调用规范入口 `XnGeomPrep_Build`（需 XK 的缝合/离散算子）。
int SuiteP02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnPrepOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    if (XnPrep_AskDefaults(&opts) != XN_OK) {
        return XNB_FAIL;
    }
    const XnStock stock = MakeBlockStock(200.0, 200.0, 50.0);
    XnPrepReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
    const XnStatus st = XnGeomPrep_Build(fx.partId, XN_HANDLE_NULL, &stock, &opts, &rep);
    c->Note("规范路径 XnGeomPrep_Build → " + std::string(XnStatus_Text(st)));
    // ★ XK 降级判定**与 P-03 同款**（2026-10-25 负责人修正，D-294 ⑬）：
    //   本套件传的 body 句柄是 `XN_HANDLE_NULL` —— **XK 缺席时才可能拿到 B-Rep**
    //   ⇒ XK 缺席 ⇒ 走 `#ifndef XN_HAVE_XK` 桩 ⇒ 返 `XN_NOT_IMPLEMENTED`；
    //   XK 在位但无体 ⇒ 返 `XN_STALE_HANDLE`。
    //   ⇒ ★ **两者都是「测不到」，不是「能力坏了」** ⇒ 一律归 `XNB_XK`（XK_PENDING），
    //     不得落 `XNB_FAIL`。
    //   ★ **原写法只认 `XN_NOT_IMPLEMENTED`** ⇒ 在 XK=ON 构型下 P-02 被误判为 FAIL
    //     （实测：`XnGeomPrep_Build → XN_STALE_HANDLE` ⇒ 直方图多出 1 个 FAIL）
    //     ⇒ 根因是**套件侧分类缺陷**，不是 XK 侧能力坏 ⇒ 修套件，不改判据。
    if (st == XN_NOT_IMPLEMENTED || st == XN_STALE_HANDLE) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **P-03 加工面识别**：调用规范入口 `XnGeomSet_Create`（需 XK 的面遍历与法向提取）。
int SuiteP03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnHandle gs = XN_HANDLE_NULL;
    const XnStatus st = XnGeomSet_Create(fx.partId, XN_HANDLE_NULL, XN_HANDLE_NULL, arena, &gs);
    c->Note("规范路径 XnGeomSet_Create → " + std::string(XnStatus_Text(st)) +
            "（零件体句柄缺失：XK 未接入，无 B-Rep 可遍历）");
    XnArena_Destroy(arena);
    if (st == XN_NOT_IMPLEMENTED || st == XN_STALE_HANDLE) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **P-04 毛坯-零件布尔**：调用规范入口 `XnStock_Build`（需 XK 的体构造算子）。
int SuiteP04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    const XnStock stock = MakeBlockStock(200.0, 200.0, 50.0);
    XnHandle body = XN_HANDLE_NULL;
    const XnStatus st = XnStock_Build(fx.partId, &stock, arena, &body);
    c->Note("规范路径 XnStock_Build → " + std::string(XnStatus_Text(st)));
    XnArena_Destroy(arena);
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **P-05 残料模型初始化**：建列模型（0.25 mm 网格）+ 标记已加工列 + 残料探针。
/// @note 13 篇 §2.1 写的是"体素 0.2 mm"；XN 实现的残料表示是**列模型**
///       （06 篇 §4.4 的 0.25 mm 工程下限），体素表示随 XK 接入后另立。
int SuiteP05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 10000, 50000, 200000);
    const double  side = (c->sizeTier == 0) ? 100.0 : (c->sizeTier == 2 ? 300.0 : 150.0);

    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    const XnStock stock = MakeBlockStock(side, side, 50.0);
    XnStockModel* model = nullptr;
    XnStatus st = XnStockModel_Create(fx.partId, &stock, arena, &model);
    if (st != XN_OK) {
        c->Note("XnStockModel_Create → " + std::string(XnStatus_Text(st)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnStockProbe probe;
    std::memset(&probe, 0, sizeof(probe));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double x = 0.13 + 0.25 * static_cast<double>(i % 700);
        const double y = 0.13 + 0.25 * static_cast<double>((i / 700) % 700);
        acc += static_cast<double>(XnStockModel_MarkMachinedColumn(model, x, y));
        if (XnStockQuery_Probe(model, x, y, &probe) == XN_OK) {
            acc += static_cast<double>(probe.hasResidual);
        }
    }
    g_sink += acc;
    XnArena_Destroy(arena);
    c->Note("残料列模型（0.25 mm 网格，" + std::to_string(static_cast<int32_t>(side)) +
            " mm 见方）+ 标记/探针 × " + std::to_string(n));
    return XNB_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  T 族：刀路生成
// ═══════════════════════════════════════════════════════════════════════════

/// 调一次规范策略入口（几何路径），返回引擎状态码。
XnStatus RunStrategyPath(const Fixture& fx, const char* key, const void* opts)
{
    XnHandle strat = XN_HANDLE_NULL;
    XnStatus st = XnStrategy_Find(key, &strat);
    if (st != XN_OK) {
        return st;
    }
    XnHandle op = XN_HANDLE_NULL;
    for (std::size_t i = 0; i < sizeof(fx.fams) / sizeof(fx.fams[0]); ++i) {
        if (std::strcmp(fx.fams[i].key, key) == 0) {
            op = fx.fams[i].op;
            break;
        }
    }
    if (op == XN_HANDLE_NULL) {
        return XN_STRAT_FAULT;
    }
    XnStratCommon common;
    st = XnStratCommon_Default(&common);
    if (st != XN_OK) {
        return st;
    }
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XN_OOM;
    }
    /* 平行/清根两族把"残料模型"当一等输入（缺失即报错，见各族的 CheckPre），
     * 故这里给一份**小**毛坯的列模型（20×20 mm ⇒ 6400 列，建模开销可忽略）。 */
    const XnStock stockDef = MakeBlockStock(20.0, 20.0, 10.0);
    XnStockModel* stockModel = nullptr;
    XnStatus stStock = XnStockModel_Create(fx.partId, &stockDef, arena, &stockModel);
    if (stStock != XN_OK) {
        XnArena_Destroy(arena);
        return stStock;
    }
    XnToolpath* tp = nullptr;
    st = XnStrategy_Run(fx.partId, strat, op, &common, opts, arena, stockModel, &tp);
    XnArena_Destroy(arena);
    return st;
}

/// **T-01 等高铣粗加工（代测：自适应离散步长内核）**。
/// @note 规范路径 `XnStrategy_Run(rough_zlevel)` 需 XK 的截面提取与偏置；
///       本套件测**等高层距/离散步长的计算内核**（ADR-8 的 `XnStep_Adaptive`）。
int SuiteT01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 1000000, 5000000);
    XnStepOpts so;
    std::memset(&so, 0, sizeof(so));
    so.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
    so.rEff      = 10.0;
    so.chordTol  = 0.01;
    so.convex    = 0;
    double step = 0.0;
    double rhoC = 0.0;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        so.rho = 20.0 + 0.25 * static_cast<double>(i % 64);
        if (XnStep_Adaptive(&so, &step, &rhoC) == XN_OK) {
            acc += step;
        }
    }
    g_sink += acc;
    c->Note("等高自适应离散步长 XnStep_Adaptive × " + std::to_string(n) +
            "（规范路径 rough_zlevel 待 XK）");
    return XNB_OK;
}

/// **T-02 区域清除 Steeple-Despill**：规范路径 `XnStrategy_Run(rough_parallel)`。
int SuiteT02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnParallelStratOpts opts;
    XnParallelStrat_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_PARALLEL, &opts);
    c->Note("规范路径 XnStrategy_Run(rough_parallel) → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-03 Voronoi 区域清除（待XK·实调平行加工族）**：仓内**无 Voronoi 族**
///     ⇒ 按 13 篇 §2.2 的 D-272 裁决，实调**平行加工族** `rough_parallel`。
/// @note **登记名 = 正本场景 ＋ `[待XK·实调…]`**（前缀仍是正本场景 ⇒ 不破坏
///       与 13 篇 §2.2 的编号映射；后缀与实际调用的族**逐字一致** ⇒ 名字不骗人）。
/// @note ★ **本套件是「零覆盖」，不是「代测」**：实调族 `rough_parallel` 本身
///       就是 **XK 桩**（恒 `XN_NOT_IMPLEMENTED`）⇒ **没有计时**
///       （`status=XK_PENDING`、计时列写 `-`）⇒ **不进基线** ⇒ ⇒ **名字里不能
///       标「代测」**（本仓「代测」＝"测了另一个内核、**有测量产出**"⇒ 符合的是
///       P-01 / T-01 / T-05 / T-07 / T-08 / T-09 那 **6** 项）。
int SuiteT03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnParallelStratOpts opts;
    XnParallelStrat_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_PARALLEL, &opts);
    c->Note("实调族 XnStrategy_Run(rough_parallel)（正本场景＝Voronoi 区域清除；"
            "仓内无 Voronoi 族；**零覆盖**：族本身是 XK 桩，无计时、不进基线）→ " +
            std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-04 流线精加工**：规范路径 `XnStrategy_Run(fin_flowline)`。
int SuiteT04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnFlowlineOpts opts;
    XnFlowline_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_FLOWLINE, &opts);
    c->Note("规范路径 XnStrategy_Run(fin_flowline) → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-05 摆线加工（代测：摆线点计算内核）**。
/// @note 规范路径 `XnStrategy_Run(rough_trochoid)` 需 XK 的摆线区域；
///       本套件测**摆线轨迹点计算**（`XnEntry_TrochoidPoint`，摆线族的公开内核）。
int SuiteT05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 500000, 2500000);
    XnEntryTrochoidOpts to;
    std::memset(&to, 0, sizeof(to));
    to.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
    to.rcOsc      = 3.3333333333333335;   ///< Rc = D/3（D = 10）
    to.rBall      = 5.0;
    to.ae         = 0.5;                  ///< 步距 0.5 mm
    to.v          = 2000.0;
    to.omega      = 100.0;
    XnVec3 pt;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) * 0.001;
        if (XnEntry_TrochoidPoint(&to, t, &pt) == XN_OK) {
            acc += pt.x + pt.y + pt.z;
        }
    }
    g_sink += acc;
    c->Note("摆线轨迹点 XnEntry_TrochoidPoint × " + std::to_string(n) +
            "（规范路径 rough_trochoid 待 XK）");
    return XNB_OK;
}

/// **T-06 清根**：规范路径 `XnStrategy_Run(rest_corner)`。
int SuiteT06(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnRestOpts opts;
    XnRest_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_REST, &opts);
    c->Note("规范路径 XnStrategy_Run(rest_corner) → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-07 侧铣 3D HSM（代测：HSM 切入角内核）**。
/// @note 规范路径 `XnStrategy_Run(rough_hsm)` 需 XK 的叶片型腔几何；
///       本套件测**HSM 啮合切入角计算**（`XnEntry_HsmEngageAngle`）。
int SuiteT07(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 500000, 2500000);
    XnEntryTrochoidOpts to;
    std::memset(&to, 0, sizeof(to));
    to.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
    to.rcOsc      = 3.0;
    to.rBall      = 3.0;
    to.ae         = 0.5;
    to.v          = 1500.0;
    to.omega      = 120.0;
    double theta = 0.0;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        to.ae = 0.25 + 0.01 * static_cast<double>(i % 64);
        if (XnEntry_HsmEngageAngle(&to, &theta) == XN_OK) {
            acc += theta;
        }
    }
    g_sink += acc;
    c->Note("HSM 啮合切入角 XnEntry_HsmEngageAngle × " + std::to_string(n) +
            "（规范路径 rough_hsm 待 XK）");
    return XNB_OK;
}

/// **T-08 五轴综合（代测：刀轴插值 + **逐点** IK 内核）**。
/// @note 规范路径 `XnStrategy_Run(sw_blend)` 需 XK 的整体叶盘几何；
///       本套件测**刀轴场插值**（`XnAxis_Slerp`）与**五轴 IK**（`XnIk_Solve`，
///       **逐点**求解；**不是**批量入口 `XnIk_SolvePath`）。
int SuiteT08(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t nSlerp = Scale(*c, 20000, 200000, 1000000);
    const int32_t nIk    = Scale(*c, 2500, 10000, 50000);

    XnAxis a0 = XnAxis{ 1.0, 0.0, 0.0 };
    XnAxis a1 = XnAxis{ 0.0, 1.0, 0.0 };
    XnAxis out = XnAxis{ 0.0, 0.0, 1.0 };
    double acc = 0.0;
    for (int32_t i = 0; i < nSlerp; ++i) {
        const double t = static_cast<double>(i % 1000) / 1000.0;
        if (XnAxis_Slerp(&a0, &a1, t, &out) == XN_OK) {
            acc += out.x + out.y + out.z;
        }
    }

    XnIkOpts io;
    std::memset(&io, 0, sizeof(io));
    io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    io.mode       = XN_IK_NEAREST;
    io.lockAxis   = -1;
    io.nPrev      = 0;
    io.tolDeg     = 0.0;
    XnIkResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    int32_t nOk = 0;
    for (int32_t i = 0; i < nIk; ++i) {
        const int32_t k = i % kPoseCount;
        if (XnIk_Solve(fx.mach5, &fx.poses.tip[k], &fx.poses.axis[k], &io, &res) == XN_OK) {
            ++nOk;
            for (int32_t j = 0; j < 5; ++j) {
                io.prev[j] = res.joints[j];
            }
            io.nPrev = 5;
        }
    }
    g_sink += acc + static_cast<double>(nOk);
    c->Note("刀轴插值 XnAxis_Slerp × " + std::to_string(nSlerp) + " + 五轴逐点 IK XnIk_Solve × " +
            std::to_string(nIk) + "（解出 " + std::to_string(nOk) + "；规范路径 sw_blend 待 XK；"
            "与 K-02 不同：T-08 是代测混合负载）");
    return XNB_OK;
}

/// **T-09 钻孔阵列 G83（代测：螺旋进刀点内核）**。
/// @note XN 尚无钻孔策略族（族清单见 `Strategy.h` 的 `XnStratFamily`）；
///       G83 啄钻的几何内核是**螺旋进刀**（`XnEntry_HelixPoint`），本套件测它。
int SuiteT09(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 500000, 2500000);
    XnHelixOpts ho;
    std::memset(&ho, 0, sizeof(ho));
    ho.structSize = static_cast<int32_t>(sizeof(XnHelixOpts));
    ho.cx         = 0.0;
    ho.cy         = 0.0;
    ho.z0         = 5.0;
    ho.radius     = 1.0;
    ho.pitch      = 1.0;
    ho.turns      = 2.0;
    ho.sense      = 1;
    ho.rEff       = 3.0;
    ho.wallRadius = 5.0;
    ho.fluteLen   = 20.0;
    XnVec3 pt;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double theta = static_cast<double>(i) * 0.01;
        if (XnEntry_HelixPoint(&ho, theta, &pt) == XN_OK) {
            acc += pt.x + pt.y + pt.z;
        }
    }
    g_sink += acc;
    c->Note("螺旋进刀点 XnEntry_HelixPoint × " + std::to_string(n) +
            "（钻孔策略族未实现；G83 几何内核）");
    return XNB_OK;
}

/// **T-10 参数扫描（待XK·实调等高铣族；本轮只跑 1 组）**。
/// @note 13 篇 §2.2 的场景是「**100 组参数 × T-01**」；仓内**参数扫描维度未实现**
///       （无 100 组循环）⇒ 按 13 篇 §2.2 的 D-272 裁决，实调**等高铣族**
///       `rough_zlevel`（**不是** T-01 的族）⇒ 登记名的后缀把这两点都写明。
/// @note ★ **参数组数不是「规模」** ⇒ 不适用本文件的「规模分档」说明。
/// @note ★ **本套件是「零覆盖」，不是「代测」**：实调族 `rough_zlevel` 本身
///       就是 **XK 桩**（恒 `XN_NOT_IMPLEMENTED`）⇒ **没有计时**
///       （`status=XK_PENDING`、计时列写 `-`）⇒ **不进基线** ⇒ ⇒ **名字里不能
///       标「代测」**（本仓「代测」＝"测了另一个内核、**有测量产出**"⇒ 符合的是
///       P-01 / T-01 / T-05 / T-07 / T-08 / T-09 那 **6** 项）。
int SuiteT10(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnZLevelOpts opts;
    XnZLevel_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_ZLEVEL, &opts);
    c->Note("实调族 XnStrategy_Run(rough_zlevel)（参数扫描维度未实现：本轮只跑 1 组，"
            "且不是 T-01 的族；**零覆盖**：族本身是 XK 桩，无计时、不进基线）→ " +
            std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

// ═══════════════════════════════════════════════════════════════════════════
//  K 族：运动学与仿真
// ═══════════════════════════════════════════════════════════════════════════

/// **K-01 批量 IK**：把**整条刀路**交给**批量入口** `XnIk_SolvePath` 一次解算。
/// @note **入口＝批量（13 篇 §2.3 的字面口径，D-272）**：本套件自本次起**不再**
///       逐点调 `XnIk_Solve` ⇒ ⇒ 13 篇 §2.3 的「批量 IK」判据**首次有覆盖**
///       （此前 `XnIk_SolvePath` 全仓无任何套件在调 ⇒ 该判据零覆盖）；逐点那条
///       路径由 **K-02**（`XnIk_Solve`，逐点直接解）单独承担 ⇒ **两者不再测
///       同一件事**。
/// @note **为什么切回批量入口的依据是现成的**：该入口曾因非 MIN_TURN 模式下把
///       块长取成整条刀路（`blockSize = n`）而越栈（D-81 / W41，提交 `9c0d05e`）；
///       **现状**是块长**恒等于** `kMinTurnBlock`（32）且与块缓冲容量**同一常量**
///       ⇒ **结构上不可能越界**（`src/IK/Inverse.cpp` 的 `SolvePathCore`；块缓冲
///       自 W257b 起经 Arena 分配 ⇒ 栈占用与刀路长度无关）。
/// @note **刀路在夹具里预建（建路开销不计入本测量）**：套件函数被**整体计时**
///       ⇒ 建路若在套件内，建路开销会混进「批量解算」的耗时 ⇒ 故五轴刀路由
///       夹具预建（`fx.ikPath`），本套件**只**调一次批量入口。
/// @note **模式＝NEAREST**（与 K-02 同族模式）：13 篇 §2.3 的「批量 IK」未指定
///       模式 ⇒ **只换入口、不换模式** ⇒ 变的只有「测量对象」这一项。
/// @note **机型＝T-H（台转 + 头摆）**：13 篇 §2.3 写「批量 IK（100 万 Move，**T-H**
///       五轴）」⇒ 本套件的机型**与正本字面一致**（仓内的 T-H 机型**可得**：枚举
///       `XN_KIN_TABLE_HEAD`、机床分派、IK 旋转解、单测范例四样齐备；夹具链取
///       STRADDLE 布局 [旋台][X][Y][Z][旋头]，与 `tests/Unit/TestIk.cpp` 的
///       `TableHeadStraddleOpts` 同构）⇒ ⇒ **无「机型代测」披露**（口径已对齐）。
/// @note **失败语义**：`nBad > 0` ⇒ 返回 `XN_MACH_LIMIT`（该码同时覆盖「不可达」
///       与「超限」⇒ 宿主侧分不开 ⇒ **只可断言「由失败转成功」**）⇒ 本套件的
///       夹具全是 **FK 可达位姿** ⇒ 出现坏刀位即**如实报失败**，不静默当成成功。
int SuiteK01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    /* 分档纪律：规模与**夹具建路同源**（不一致 ⇒ 夹具与档位脱节 ⇒ 判失败）。 */
    const int32_t n = Scale(*c, kIkMovesSmall, kIkMovesMedium, kIkMovesLarge);
    if (fx.ikPath == nullptr || n != fx.ikMoves || fx.machTH == XN_HANDLE_NULL) {
        return XNB_FAIL;
    }

    XnIkOpts io;
    std::memset(&io, 0, sizeof(io));
    io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    io.mode       = XN_IK_NEAREST;
    io.lockAxis   = -1;
    io.nPrev      = 0;        /* 批量入口**内部**滚动 prev（不由调用方外部播种） */
    io.tolDeg     = 0.0;

    int32_t nOk = 0;
    int32_t nBad = 0;
    int32_t nLocked = 0;
    const XnStatus st = XnIk_SolvePath(fx.machTH, fx.ikPath, &io, &nOk, &nBad, &nLocked);

    /* 回填抽查（就地回填＝ADR-5 ⇒ 解以 A/B/C ＋ `jointValid` 落在**刀路里**）：
     * 抽查固定 16 条 ⇒ 代价可忽略，不污染「批量解算」的测量。 */
    double acc = 0.0;
    int32_t nFilled = 0;
    const int32_t nMoves = XnToolpath_Count(fx.ikPath);
    for (int32_t i = 0; i < 16 && i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(fx.ikPath, i, &mv) == XN_OK) {
            acc += mv->a + mv->b + mv->c;
            nFilled += (mv->jointValid != 0) ? 1 : 0;
        }
    }
    g_sink += acc;

    if (st != XN_OK) {
        c->Note("批量 IK XnIk_SolvePath × " + std::to_string(n) + "（" +
                std::string(XnStatus_Text(st)) + "；解出 " + std::to_string(nOk) + "／坏 " +
                std::to_string(nBad) + "；批量入口未成功）");
        return XNB_FAIL;
    }
    c->Note("批量 IK XnIk_SolvePath × " + std::to_string(n) + "（解出 " + std::to_string(nOk) +
            "／坏 " + std::to_string(nBad) + "／锁 " + std::to_string(nLocked) + "；NEAREST；T-H 五轴＝台转+头摆；"
            "就地回填抽查 " + std::to_string(nFilled) + "／16 条有效；口径＝13 篇 §2.3）");
    return XNB_OK;
}

/// **K-02 IK 逐点直接解求解**：逐点调 **[STABLE]** 入口 `XnIk_Solve`。
/// @note **入口＝逐点直接解（门禁完整性，D-272 补充裁决）**：本套件**不再**调
///       `XnIk_SolveIncremental` ⇒ 依据**公共头原文**：
///       · `include/XN/IK/Inverse.h` 的 `XnIk_SolveIncremental`：「增量求解（伪逆
///         投影）：**仅供交互预览**，不得用于门禁基线。[INTERNAL]」、明写
///         「**增量解与逐位解不会逐位一致**」⇒ ⇒ **G6 黄金快照／回归门禁必须走
///         逐位解** ⇒ 改前的 K-02 是「**基线里躺着一个被契约禁止的用例**」
///         （比 K-01 的「名字与实测不符」更隐蔽：名字当时与实测**相符**，但
///         **该实测本身被公共头判为不得作门禁基线**）。
///       · `include/XN/IK/IK.h` 的 `XnIk_Solve`：「逆运动学求解（刀尖 + 刀轴 →
///         关节角）。**[STABLE]**」，且 `src/IK/IK.cpp` 的 `XnIk_Solve` **内部
///         即调 `XnIk_SolveDetail`**（逐位解）⇒ ⇒ **既满足「门禁必须走逐位解」，
///         又走 [STABLE] 公共入口**（不挂 `[INTERNAL]` ⇒ 内部重构不会让基线漂）。
///         ⇒ **不直接调 `XnIk_SolveDetail`**（它是 `[INTERNAL]`：只承诺不承诺
///         API 稳定 ⇒ 基线挂在它上面有代价）。
/// @note **保留 `prev` 增量播种**（把上一点的解接成下一点的 `prev`）：分支选择
///       度量 `Σ_k wrap180(θ_k − prev_k)²`（**只对旋转关节求和**）⇒ 播种只影响
///       **选哪个分支**，**不影响"这是逐位解"这件事** ⇒ 近邻连续性保留，且与
///       改前同形（改的只有**入口**）。
/// @note **与 T-08 不是同一件测量**：`T-08` 是**代测**（刀轴插值 ＋ 五轴 IK 的
///       **混合**负载，名字带 `[代测:…]`）；本套件是**纯 IK 逐点直接解**的基准。
int SuiteK02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 10000, 50000, 250000);

    XnIkOpts io;
    std::memset(&io, 0, sizeof(io));
    io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    io.mode       = XN_IK_NEAREST;
    io.lockAxis   = -1;
    io.nPrev      = 0;
    io.tolDeg     = 0.0;

    XnIkResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    double acc = 0.0;
    int32_t nOk = 0;
    for (int32_t i = 0; i < n; ++i) {
        const int32_t k = i % kPoseCount;
        const XnVec3 tip = fx.poses.tip[k];
        const XnAxis axis = fx.poses.axis[k];
        if (XnIk_Solve(fx.mach5, &tip, &axis, &io, &res) == XN_OK) {
            ++nOk;
            acc += res.joints[0];
            for (int32_t j = 0; j < 5; ++j) {
                io.prev[j] = res.joints[j];
            }
            io.nPrev = 5;
        }
    }
    g_sink += acc;
    c->Note("逐点直接解 IK XnIk_Solve（→ XnIk_SolveDetail 逐位解）× " + std::to_string(n) +
            "（解出 " + std::to_string(nOk) + "；prev 增量播种）；**近邻增量入口 "
            "XnIk_SolveIncremental 被公共头判为 [INTERNAL]·仅供交互预览·非逐位解 ⇒ "
            "不作门禁基线**；与 T-08 不同：T-08 是代测混合负载）");
    return XNB_OK;
}

/// **K-03 Gouge 检测**：调用规范入口 `XnSim_CheckGouge`（无几何后端 ⇒ 诚实桩）。
int SuiteK03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnSimHit    hits[16];
    XnSimReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.hits       = hits;
    opts.capHits    = 16;
    const XnStatus st = XnSim_CheckGouge(fx.partId, fx.path, &opts, hits, &rep);
    c->Note("规范路径 XnSim_CheckGouge → " + std::string(XnStatus_Text(st)) +
            "（无几何后端，13 篇 §2.3 的网格法待 XK）");
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK || st == XN_SIM_GOUGE_FOUND) ? XNB_OK : XNB_FAIL;
}

/// **K-04 完整材料去除仿真（部分：仅时间轴真实执行）**。
/// @note `XnSim_Run` 的**时间轴与统计**是真做的（阶段 A）；材料去除 / 过切 /
///       碰撞三块因 XK 缺失**未执行**，引擎按 D-18 如实计入 `nSkipped`。
///       故本套件状态为 `PARTIAL`：**不进基线**（门禁不会拿它判绿）。
int SuiteK04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnSimReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.updateStock = 0;
    opts.parallel    = 1;
    const XnStatus st = XnSim_Run(fx.partId, XN_HANDLE_NULL, fx.path, fx.mach3, &opts,
                                  nullptr, &rep);
    if (st != XN_OK) {
        c->Note("XnSim_Run → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    /* 覆盖披露：未执行的检查项数必须 > 0（否则说明能力已到位，状态该改）。 */
    if (rep.nSkipped == 0) {
        c->Note("XnSim_Run 全部检查已执行（nSkipped=0）——本套件应改判 OK");
        return XNB_OK;
    }
    c->Note("XnSim_Run 时间轴（Move " + std::to_string(fx.pathMoves) + " 条，切削 " +
            std::to_string(static_cast<int32_t>(rep.cutTimeSec)) + " s）；材料去除/过切/碰撞 " +
            std::to_string(rep.nSkipped) + " 项未执行（XK 未接入）");
    return XNB_PARTIAL;
}

// ── K-05 的**解析式假后端**（仓内自造；**不引入 XK**）────────────────────────
//
// **合成场景**（工件系，mm）：每个检测对象 ＝「**轴向区间 × 以 z 轴为心的 XY 圆盘**」；
// 刀具组件 ＝「**胶囊**（轴线段 ＋ 半径）」⇒ 两者是否相交**可解析判定**，且只需查询
// 携带的**解析量**（`tip` / `axis` / `compLength` / `compRadius` / `compOffset`）
// ⇒ ⇒ **本层 XK-free**（`src/Sim/Clash.cpp` 同样只 include XN 公共头 ＋ 标准 C 头）。
//
// ★ **保守契约**（`include/XN/Sim/Clash.h` 要求后端「**宁可假阳性不可漏检**」）：
// 本后端**只在能证明分离时**回答「不相交」——① **轴向可证分离**（胶囊的 z 区间与
// 目标的 z 区间不相交）② **径向可证分离**（胶囊到 z 轴的最小水平距离 > 目标半径
// ＋ 组件半径）；**其余一律回答「相交」** ⇒ ⇒ 「算不出就说不相交」在本实现里
// **不可能发生**（这条纪律写在本处，因为它是本后端**唯一的**否定依据）。
//
// ★ **与测试侧那份假后端的关系**：`tests/Unit/sim/TestSimFacade.cpp` 另有一份
// **多分支版**；两处**不合并**（`bench/` 不在 `tests/` 的 include 路径上，反之亦然
// ⇒ 无共享夹具通道）⇒ ⇒ 但**语义必须一致** ⇒ ⇒ 两边的回答判据是**同一句话**
// （对照表见交卷报告）。
struct BenchClashScene
{
    double matBotZ;    ///< 材料（工件 / 毛坯）下表面 z（mm）
    double matTopZ;    ///< 材料上表面 z（mm）
    double matRadius;  ///< 材料的 XY 半径（mm）
    double fixBotZ;    ///< 夹具下表面 z（mm）
    double fixTopZ;    ///< 夹具上表面 z（mm）
    double fixRadius;  ///< 夹具的 XY 半径（mm）
    double holdBotZ;   ///< 刀柄 / 夹头区段下沿 z（mm）
    double holdTopZ;   ///< 刀柄 / 夹头区段上沿 z（mm）
    double holdRadius; ///< 刀柄 / 夹头区段的 XY 半径（mm）
};

/// 本套件的合成场景（材料在**切削面之下** ⇒ 刃部与材料轴向可证分离；
/// 刀柄 / 夹头是一根**极细**的圆柱 ⇒ 只有刀路起点附近会命中 ⇒ 命中集合小而有界）。
BenchClashScene BenchClashSceneOf()
{
    BenchClashScene s;
    s.matBotZ = -60.0;
    s.matTopZ = -20.0;
    s.matRadius = 500.0;
    s.fixBotZ = -80.0;
    s.fixTopZ = -45.0;
    s.fixRadius = 300.0;
    s.holdBotZ = 0.0;
    s.holdTopZ = 200.0;
    s.holdRadius = 1.0;
    return s;
}

/// 取目标对象的解析区域（轴向区间 ＋ XY 半径）。
///
/// @param scene  合成场景
/// @param target 检测对象
/// @param z0     接收轴向下沿（mm）
/// @param z1     接收轴向上沿（mm）
/// @param r      接收 XY 半径（mm）
/// @return 恒返回 true（四个检测对象都有解析区域；未知对象走保守分支）
bool BenchClashRegion(const BenchClashScene& scene, XnSimTarget target,
                       double* z0, double* z1, double* r)
{
    switch (target) {
    case XN_SIM_WORKPIECE:
    case XN_SIM_STOCK:
        *z0 = scene.matBotZ;
        *z1 = scene.matTopZ;
        *r = scene.matRadius;
        return true;
    case XN_SIM_FIXTURE:
        *z0 = scene.fixBotZ;
        *z1 = scene.fixTopZ;
        *r = scene.fixRadius;
        return true;
    case XN_SIM_HOLDER:
        *z0 = scene.holdBotZ;
        *z1 = scene.holdTopZ;
        *r = scene.holdRadius;
        return true;
    default:
        *z0 = 0.0;
        *z1 = 0.0;
        *r = 0.0;
        return false;
    }
}

/// 轴线段（二维投影）上离原点最近的点的参数 t ∈ [0,1]。
///
/// @param x0 段起点 x
/// @param y0 段起点 y
/// @param x1 段终点 x
/// @param y1 段终点 y
/// @return 参数 t（退化段返回 0）
double BenchClashClosestParam(double x0, double y0, double x1, double y1)
{
    const double vx = x1 - x0;
    const double vy = y1 - y0;
    const double vv = (vx * vx) + (vy * vy);
    if (vv <= 0.0) {
        return 0.0;  // 退化段：最近点即起点
    }
    double t = -((x0 * vx) + (y0 * vy)) / vv;
    if (t < 0.0) {
        t = 0.0;
    }
    if (t > 1.0) {
        t = 1.0;
    }
    return t;
}

/// 把 v 夹进 [lo, hi]（**不夹非有限**——非有限值已被上游守卫拦掉）。
double BenchClashClamp(double v, double lo, double hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/// **解析式假后端**：对「组件胶囊 × 目标解析区域」给出可手算的相交结论。
///
/// @param[in]  ctx 调用方上下文（指向 `BenchClashScene`）
/// @param[in]  q   求交请求（只读）
/// @param[out] ans 接收求交结论
/// @return 0 表示查询成功；非 0 表示查询本身失败
/// @note ★ **保守**：**只在能证明分离时**回答「不相交」（轴向可证分离 / 径向可证
///       分离）；**其余一律回答「相交」** ⇒ 「算不出就说不相交」不可能发生。
int32_t BenchClashQuery(void* ctx, const XnSimClashQuery* q, XnSimClashAnswer* ans)
{
    const BenchClashScene* scene = static_cast<const BenchClashScene*>(ctx);
    if (scene == nullptr || q == nullptr || ans == nullptr) {
        return 1;
    }
    /* 守卫：查询量非有限 ⇒ **查询失败**（不猜、不夹值）。 */
    if (!std::isfinite(q->tip.x) || !std::isfinite(q->tip.y) || !std::isfinite(q->tip.z) ||
        !std::isfinite(q->axis.x) || !std::isfinite(q->axis.y) || !std::isfinite(q->axis.z) ||
        !std::isfinite(q->compLength) || !std::isfinite(q->compRadius) ||
        !std::isfinite(q->compOffset)) {
        return 1;
    }

    double z0 = 0.0;
    double z1 = 0.0;
    double r = 0.0;
    const bool known = BenchClashRegion(*scene, q->target, &z0, &z1, &r);

    // ── 组件胶囊：轴线段 [P0, P1] ＋ 半径 `compRadius` ──────────────────────
    const double p0x = q->tip.x + (q->compOffset * q->axis.x);
    const double p0y = q->tip.y + (q->compOffset * q->axis.y);
    const double p0z = q->tip.z + (q->compOffset * q->axis.z);
    const double off1 = q->compOffset + q->compLength;
    const double p1x = q->tip.x + (off1 * q->axis.x);
    const double p1y = q->tip.y + (off1 * q->axis.y);
    const double p1z = q->tip.z + (off1 * q->axis.z);
    const double rad = q->compRadius;

    if (!known) {
        // 未知检测对象：无法证明分离 ⇒ **保守回答「相交」**
        ans->hit = 1;
        ans->pt = q->tip;
        ans->depth = rad;
        return 0;
    }

    // ① **轴向可证分离** ⇒ 不相交
    const double zLo = (p0z < p1z ? p0z : p1z) - rad;
    const double zHi = (p0z > p1z ? p0z : p1z) + rad;
    if (zHi < z0 || zLo > z1) {
        ans->hit = 0;
        ans->pt = q->tip;
        ans->depth = 0.0;
        return 0;
    }

    // ② **径向可证分离** ⇒ 不相交
    const double t = BenchClashClosestParam(p0x, p0y, p1x, p1y);
    const double cx = p0x + (t * (p1x - p0x));
    const double cy = p0y + (t * (p1y - p0y));
    const double d = std::sqrt((cx * cx) + (cy * cy));
    if (d > (r + rad)) {
        ans->hit = 0;
        ans->pt = q->tip;
        ans->depth = 0.0;
        return 0;
    }

    // ③ **其余 ⇒ 相交**（保守默认）
    ans->hit = 1;
    ans->pt = XnVec3{cx, cy, BenchClashClamp(p0z + (t * (p1z - p0z)), z0, z1)};
    ans->depth = rad + ((r > d) ? (r - d) : 0.0);
    return 0;
}

/// 覆盖位 → 可读文本（**未置位者不出现** ⇒ 文本即"确实检过什么"）。
///
/// @param cov 覆盖位掩码
/// @return 形如 `EDGE+HOLDER+HEAD` 的文本
std::string BenchCoverageText(uint32_t cov)
{
    std::string s;
    if ((cov & XN_CLASHCOV_EDGE) != 0u) {
        s += "EDGE";
    }
    if ((cov & XN_CLASHCOV_HOLDER) != 0u) {
        if (!s.empty()) {
            s += "+";
        }
        s += "HOLDER";
    }
    if ((cov & XN_CLASHCOV_HEAD) != 0u) {
        if (!s.empty()) {
            s += "+";
        }
        s += "HEAD";
    }
    if ((cov & XN_CLASHCOV_FIXTURE) != 0u) {
        if (!s.empty()) {
            s += "+";
        }
        s += "FIXTURE";
    }
    return s;
}

/// **K-05 碰撞检测**：调用**公共入口** `XnSimClash_Check` ＋ 仓内**解析式假后端**。
///
/// @note ★ **改打公共入口的原因**（0.5.0 W-1 · G-05′）：改前本套件打的是**门面级**
///       `XnSim_CheckClash`（`include/XN/Sim/Sim.h`），而门面**拿不到几何后端**
///       ⇒ 恒返回 `XN_NOT_IMPLEMENTED` ⇒ 套件状态恒 `XK_PENDING` ⇒ **零覆盖**。
///       而**真正可用的形态**是公共入口 `XnSimClash_Check`（`include/XN/Sim/Clash.h`）
///       —— 它的几何能力是**注入点**（`XnSimClashBackend` ＋ `XnSimClashQueryFn`）
///       ⇒ ⇒ 注入一个**解析式假后端**即可**真跑一遍** ⇒ ⇒ 本套件**不再恒
///       `XN_NOT_IMPLEMENTED`**（本条目**零公共头改动**）。
/// @note ★ **几何是自造的解析式假后端**（**不是真实几何**）：本套件测的是
///       **碰撞检测的编排路径**（逐 Move × 组件 × 检测对象 × 后端查询 ＋ 命中记录），
///       **不是**"真实几何求交的性能" ⇒ ⇒ 登记名与 Note **如实披露**这一点。
/// @note **段范围取 `XN_CLASHSEG_ALL`**：本夹具的阶梯刀路**全是切削段**
///       （`BuildStair` 一律 `XN_MOVE_FEED`）⇒ 默认的"只检非切削段"会让
///       **刀柄与主轴头一项都检不了**（漏检边界覆盖全部 Move）⇒ ⇒ 取全程，让
///       刀柄 / 主轴头**真的参与** ⇒ ⇒ 代价是 5–10 倍时间（`Clash.h` 的注记）。
/// @note ★ **夹具对象已检（在场令牌）**：仓内**没有独立的夹具实体**
///       （`XnFixture.solid` 恒为空 ⇒ 夹具几何**不在仓内**）⇒ ⇒ 本套件以
///       **同分区的 Setup 实体句柄**作「**夹具在场令牌**」（`opts->fixture`；
///       `Clash.h` 的该槽位**本层从不解引用**，只判非空 ⇒ ⇒ **零公共头改动**）
///       ⇒ ⇒ 夹具类目标**真被查询过** ⇒ ⇒ 覆盖位 `XN_CLASHCOV_FIXTURE` **置位**。
///       ⚠️ **残余事实（如实披露，不得抹掉）**：**生产侧仍无夹具实体**
///       ⇒ ⇒ 真实宿主仍给不出夹具句柄 ⇒ ⇒ **消费方仍不得把「夹具覆盖位未置位」
///       读成「夹具无干涉」**（本套件证的是"**查询路径通**"，**不是**"真实装夹
///       已被检"）⇒ 与 `Clash.h` 的「未置位即未检」语义**同向、不冲突**。
int SuiteK05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);

    /* ── 注入件：合成场景 ＋ 解析式假后端 ＋ 主轴头外形 ───────────────────── */
    const BenchClashScene scene = BenchClashSceneOf();
    XnSimClashBackend backend;
    std::memset(&backend, 0, sizeof(backend));
    backend.structSize = static_cast<int32_t>(sizeof(XnSimClashBackend));
    backend.query = BenchClashQuery;
    backend.ctx = const_cast<BenchClashScene*>(&scene);

    XnSimHeadEnv head;
    std::memset(&head, 0, sizeof(head));
    head.structSize = static_cast<int32_t>(sizeof(XnSimHeadEnv));
    head.valid = 1;
    head.radius = 10.0;
    head.height = 50.0;
    head.standoff = 100.0;

    XnSimHit hits[256];
    XnSimClashOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimClashOpts));
    opts.components = XN_CLASHCMP_ALL;
    opts.targets = XN_CLASHTGT_ALL;
    opts.segScope = XN_CLASHSEG_ALL;
    opts.skipNoJoint = 1;
    opts.mach = fx.mach3;
    /* ★ **夹具在场令牌**（同分区）：仓内**没有独立的夹具实体**（`XnFixture.solid`
       恒为空）⇒ ⇒ 以**同分区的 Setup 实体句柄**顶这个槽位 —— `Clash.h` 的
       `fixture` 槽位**本层从不解引用**（只判非空 ＋ 判分区）⇒ ⇒ 夹具类目标
       **真被查询过**（几何仍由**解析式假后端**提供，**不塞进公共头**）。
       ⇒ ⇒ **零公共头改动、零 ABI 重拍**。 */
    opts.fixture = fx.setup;
    opts.tool = fx.toolFlat;
    opts.backend = &backend;
    opts.head = &head;
    opts.hits = hits;
    opts.capHits = 256;

    XnSimClashResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));

    const XnStatus st = XnSimClash_Check(fx.partId, &opts, fx.path, &res);
    if (st != XN_OK && st != XN_SIM_CLASH_FOUND) {
        c->Note("公共入口 XnSimClash_Check → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    /* 覆盖披露：注入后端 ＋ **夹具在场令牌**后**刃口 / 刃侧 / 刀柄 / 主轴头 / 夹具
       五类都必须被检过**（否则说明能力没到位，状态该改判）。 */
    if ((res.coverage & XN_CLASHCOV_EDGE) == 0u ||
        (res.coverage & XN_CLASHCOV_HOLDER) == 0u ||
        (res.coverage & XN_CLASHCOV_HEAD) == 0u ||
        (res.coverage & XN_CLASHCOV_FIXTURE) == 0u) {
        c->Note("XnSimClash_Check 覆盖位缺项（覆盖 " + BenchCoverageText(res.coverage) +
                "）——本套件应改判");
        return XNB_FAIL;
    }
    c->Note("公共入口 XnSimClash_Check ＋ 解析式假后端（仓内自造几何，非真实求交）；"
            "Move " + std::to_string(fx.pathMoves) + "，查询 " +
            std::to_string(res.nQueries) + " 次，命中 " + std::to_string(res.nHitsTotal) +
            "，覆盖 " + BenchCoverageText(res.coverage) +
            "；夹具对象已检（在场令牌＝同分区 Setup 实体；仓内仍无独立夹具实体，"
            "真实装夹未被检）；段范围=全程（刀路全为切削段）");
    return XNB_OK;
}

/// 分块任务的工作数据（每块只写自己的槽——P6 的并行纪律）。
struct ChunkWork
{
    const XnToolpath* tp;
    double*           slots;
};

/// 分块任务：统计本块 Move 的刀尖坐标和（只写自己的输出槽）。
void ChunkTask(int32_t chunkIndex, int32_t begin, int32_t end, void* user)
{
    ChunkWork* w = static_cast<ChunkWork*>(user);
    double acc = 0.0;
    for (int32_t i = begin; i < end; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(w->tp, i, &mv) == XN_OK) {
            acc += mv->pt.x * 0.5 + mv->pt.y * 0.25 + mv->pt.z * 0.125;
        }
    }
    w->slots[chunkIndex] = acc;
}

/// **K-06 并行分块归约正交性（8 线程 vs 1 线程）**：并行分块归约 + 仿真报告逐位比对。
/// @note ★ **登记名必须如实说**：13 篇 §2.3 的场景是「**仿真正交性**（结果逐位差异
///       必须为 0）」⇒ **该场景今天零覆盖**（**外部阻塞**：`XnSim_Run` 的
///       `parallel > 1` 被**显式拒绝**为 `XN_NOT_IMPLEMENTED`，`src/Sim/Sim.cpp`
///       的 rev2「**不留假开关**」）⇒ ⇒ 本套件实测的是**引擎的并行分块归约**
///       （`XnThread_RunChunks` ＋ `XnThread_ReduceDoubles`）与 1 线程结果的
///       **逐位比对** ⇒ ⇒ 名字改为「**并行分块归约正交性**」⇒ **不得因改名而
///       让人以为「仿真正交性」已被覆盖**（见文件头待裁 ⑧）。
/// @note 改前本套件**名字声称「仿真正交性」**而仿真正交性**从未执行过**
///       （`parallel=8` 恒返回 `XN_NOT_IMPLEMENTED` ⇒ 下面那句"仿真报告逐位比对"
///       从未成立）⇒ ⇒ 与 `K-01` 同型的**名实不符**（K-01：名字与实测不符；
///       K-06：名字与实测不符 ＋ 实测对象比名字窄）。
/// @note 13 篇 §2.3 的"仿真正交性"要求结果**逐位差异为 0**。XK 未接入时
///       仿真的材料去除未执行，故此处用**引擎的并行分块归约路径**
///       （`XnThread_RunChunks` + `XnThread_ReduceDoubles`）与**仿真报告**
///       两处做逐位比对，验证"并行度不影响结果"这条纪律本身成立。
int SuiteK06(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);

    XnChunkPlan plan;
    std::memset(&plan, 0, sizeof(plan));
    plan.structSize = static_cast<int32_t>(sizeof(XnChunkPlan));
    if (XnThread_PlanChunks(fx.pathMoves, 1024, &plan) != XN_OK) {
        c->Note("XnThread_PlanChunks 失败");
        return XNB_FAIL;
    }
    if (plan.nChunks > 512) {
        c->Note("分块数 " + std::to_string(plan.nChunks) + " 超出本套件的固定槽容量");
        return XNB_FAIL;
    }
    double slots1[512];
    double slots8[512];
    ChunkWork w1;
    w1.tp = fx.path;
    w1.slots = slots1;
    ChunkWork w8;
    w8.tp = fx.path;
    w8.slots = slots8;

    XnParallelOpts po;
    std::memset(&po, 0, sizeof(po));
    po.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    po.slotBytes  = static_cast<int32_t>(sizeof(double));
    po.capSlots   = plan.nChunks;
    po.partition  = fx.partId;
    po.nUsed      = nullptr;
    po.nThreads   = 1;
    po.slots      = slots1;
    const XnStatus stRun1 = XnThread_RunChunks(&plan, &po, ChunkTask, &w1);
    if (stRun1 != XN_OK) {
        c->Note("XnThread_RunChunks(1 线程) → " + std::string(XnStatus_Text(stRun1)));
        return XNB_FAIL;
    }
    po.nThreads = 8;
    po.slots    = slots8;
    const XnStatus stRun8 = XnThread_RunChunks(&plan, &po, ChunkTask, &w8);
    if (stRun8 != XN_OK) {
        c->Note("XnThread_RunChunks(8 线程) → " + std::string(XnStatus_Text(stRun8)));
        return XNB_FAIL;
    }
    double r1 = 0.0;
    double r8 = 0.0;
    if (XnThread_ReduceDoubles(slots1, plan.nChunks, &r1) != XN_OK ||
        XnThread_ReduceDoubles(slots8, plan.nChunks, &r8) != XN_OK) {
        c->Note("XnThread_ReduceDoubles 失败");
        return XNB_FAIL;
    }
    if (std::memcmp(&r1, &r8, sizeof(double)) != 0) {
        c->Note("分块归约 1 线程 vs 8 线程结果**不一致**（" + std::to_string(r1) + " vs " +
                std::to_string(r8) + "）");
        return XNB_FAIL;
    }

    /* 仿真门面的并行档：当前**只有串行档**（`parallel > 1` ⇒ `XN_NOT_IMPLEMENTED`，
     * 见 `src/Sim/Sim.cpp` 的 rev2 说明「不留假开关」）⇒ ⇒ **13 篇 §2.3 的
     * 「仿真正交性」在本构建零覆盖**（**外部阻塞**：仿真并行档不存在）⇒ 正交性
     * 因此只能在**引擎的真实并行路径**上验证（上面的分块归约）⇒ ⇒ **登记名必须
     * 如实说**（不叫「仿真正交性」）⇒ 见文件头待裁 ⑧。 */
    XnSimReport rep1;
    XnSimReport rep8;
    std::memset(&rep1, 0, sizeof(rep1));
    std::memset(&rep8, 0, sizeof(rep8));
    rep1.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    rep8.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.updateStock = 0;
    opts.parallel    = 1;
    const XnStatus stSim1 = XnSim_Run(fx.partId, XN_HANDLE_NULL, fx.path, fx.mach3, &opts,
                                      nullptr, &rep1);
    opts.parallel = 8;
    const XnStatus stSim8 = XnSim_Run(fx.partId, XN_HANDLE_NULL, fx.path, fx.mach3, &opts,
                                      nullptr, &rep8);
    std::string simNote;
    if (stSim1 == XN_OK && stSim8 != XN_OK) {
        simNote = "（仿真 parallel=8 → " + std::string(XnStatus_Text(stSim8)) + "）";
    } else if (stSim1 == XN_OK && stSim8 == XN_OK) {
        if (std::memcmp(&rep1, &rep8, sizeof(XnSimReport)) != 0) {
            c->Note("仿真报告 1 线程 vs 8 线程**逐位不一致**");
            return XNB_FAIL;
        }
        simNote = "（仿真报告 1 vs 8 线程逐位一致）";
    } else {
        simNote = "（仿真门面不支持并行档：parallel=1 → " + std::string(XnStatus_Text(stSim1)) +
                  "，parallel=8 → " + std::string(XnStatus_Text(stSim8)) + "）";
    }
    g_sink += r1;
    c->Note("并行分块归约正交性（8 vs 1 线程）：" + std::to_string(plan.nChunks) + " 块，差异 0；"
            "**仿真正交性今天零覆盖**（仿真门面拒绝 parallel>1，不留假开关）" + simNote);
    return XNB_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  N 族：后处理与 IO
// ═══════════════════════════════════════════════════════════════════════════

/// 造一份后处理选项。
XnPostOpts MakePostOpts(XnDialect dialect, int32_t modal)
{
    XnPostOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnPostOpts));
    o.dialect    = dialect;
    o.machine    = XN_HANDLE_NULL;
    o.programNo  = 1;
    o.modal      = modal;
    o.blockJoin  = 0;
    o.metric     = 1;
    o.decimals   = 3;
    o.safetyLine = 0;
    o.wcsIndex   = 0;
    o.station    = 0;
    o.preRotDeg  = 0.0;
    return o;
}

/// **N-01 Move → FANUC NC**：`XnPost_Run` 把整条刀路翻成 FANUC 代码。
int SuiteN01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnPostOpts opts = MakePostOpts(XN_DIALECT_FANUC, 1);
    XnPostResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    const XnStatus st = XnPost_Run(XN_HANDLE_NULL, fx.path, &opts, arena, &res);
    XnArena_Destroy(arena);
    if (st != XN_OK) {
        c->Note("XnPost_Run → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(res.bytes);
    c->Note("FANUC NC 生成：Move " + std::to_string(fx.pathMoves) + " 条 → 块 " +
            std::to_string(res.nBlocks) + "，行 " + std::to_string(res.nLines) + "，字节 " +
            std::to_string(res.bytes) + "（模态压缩省 " + std::to_string(res.nModalSaved) + "）");
    return XNB_OK;
}

/// **N-02 模态压缩前后语义等价性**：压缩开/关各出一份 NC，归一化后逐块比对。
int SuiteN02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const XnDialectTable* fanuc = nullptr;
    if (XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc) != XN_OK) {
        return XNB_FAIL;
    }
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnPostOpts on = MakePostOpts(XN_DIALECT_FANUC, 1);
    XnPostOpts off = MakePostOpts(XN_DIALECT_FANUC, 0);
    XnPostResult rOn;
    XnPostResult rOff;
    std::memset(&rOn, 0, sizeof(rOn));
    std::memset(&rOff, 0, sizeof(rOff));
    rOn.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    rOff.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    if (XnPost_Run(XN_HANDLE_NULL, fx.path, &on, arena, &rOn) != XN_OK ||
        XnPost_Run(XN_HANDLE_NULL, fx.path, &off, arena, &rOff) != XN_OK) {
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnNcNorm normOn;
    XnNcNorm normOff;
    std::memset(&normOn, 0, sizeof(normOn));
    std::memset(&normOff, 0, sizeof(normOff));
    normOn.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    normOff.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    if (XnNcNormalize(arena, rOn.text, rOn.bytes, fanuc, &normOn) != XN_OK ||
        XnNcNormalize(arena, rOff.text, rOff.bytes, fanuc, &normOff) != XN_OK) {
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnNcCompareResult cmp;
    std::memset(&cmp, 0, sizeof(cmp));
    cmp.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
    const XnStatus st = XnNcCompare(&normOn, &normOff, &cmp);
    XnArena_Destroy(arena);
    if (st != XN_OK) {
        c->Note("XnNcCompare → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    if (cmp.equivalent == 0) {
        c->Note("模态压缩前后**语义不等价**（首个差异块 " + std::to_string(cmp.firstDiff) + "）");
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(cmp.nOpsA);
    c->Note("模态压缩前后归一化比对：等价（操作数 " + std::to_string(cmp.nOpsA) + "，压缩省 " +
            std::to_string(rOn.nModalSaved) + " 块）");
    return XNB_OK;
}

/// **N-03 同刀路 → 6 种方言**：逐一生成 6 家控制器代码。
int SuiteN03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    static const XnDialect kDialects[6] = {
        XN_DIALECT_GENERIC, XN_DIALECT_FANUC, XN_DIALECT_HEIDENHAIN,
        XN_DIALECT_SINUMERIK, XN_DIALECT_MAZAK, XN_DIALECT_HAAS
    };
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    int32_t nOk = 0;
    int64_t total = 0;
    for (int i = 0; i < 6; ++i) {
        XnPostOpts opts = MakePostOpts(kDialects[i], 1);
        XnPostResult res;
        std::memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        if (XnPost_Run(XN_HANDLE_NULL, fx.path, &opts, arena, &res) == XN_OK) {
            ++nOk;
            total += res.bytes;
        }
    }
    XnArena_Destroy(arena);
    if (nOk != 6) {
        c->Note("方言生成只成功 " + std::to_string(nOk) + "/6");
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(total);
    c->Note("6 种方言生成：Move " + std::to_string(fx.pathMoves) + " 条 → 共 " +
            std::to_string(total) + " 字节");
    return XNB_OK;
}

/// **N-04 刀路存档往返**：导出 CL → 导入回 IR → 再导出 → 两份逐位等价。
int SuiteN04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnClOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
    opts.form       = XN_CL_FORM_BINARY;
    opts.crlf       = 0;
    /* 上限**必须显式给足**：`CL.h` 写的是"<= 0 = 引擎默认"，但 `CL.cpp` 的
     * 导出/导入路径直接拿 `opts->maxMoves` / `opts->maxBytes` 比较，**没有
     * 做默认替换** ⇒ 传 0 等于"上限 0"，非空刀路一律 `XN_IO_LIMIT`
     * （契约缺口，见文件头"待裁"段）。 */
    opts.maxBytes   = 1024LL * 1024LL * 1024LL;   // 1 GiB
    opts.maxMoves   = 100000000;                   // 1e8

    XnClResult out1;
    std::memset(&out1, 0, sizeof(out1));
    out1.structSize = static_cast<int32_t>(sizeof(XnClResult));
    const XnStatus stExport = XnCl_Export(fx.path, &opts, arena, &out1);
    if (stExport != XN_OK) {
        c->Note("XnCl_Export → " + std::string(XnStatus_Text(stExport)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnClResult imp;
    std::memset(&imp, 0, sizeof(imp));
    imp.structSize = static_cast<int32_t>(sizeof(XnClResult));
    const XnStatus stImport = XnCl_Import(out1.data, out1.bytes, &opts, arena, &imp);
    if (stImport != XN_OK) {
        c->Note("XnCl_Import → " + std::string(XnStatus_Text(stImport)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnClResult out2;
    std::memset(&out2, 0, sizeof(out2));
    out2.structSize = static_cast<int32_t>(sizeof(XnClResult));
    const XnStatus stExport2 = XnCl_Export(imp.toolpath, &opts, arena, &out2);
    if (stExport2 != XN_OK) {
        c->Note("XnCl_Export(回写) → " + std::string(XnStatus_Text(stExport2)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnClBlob b1;
    XnClBlob b2;
    b1.structSize = static_cast<int32_t>(sizeof(XnClBlob));
    b1.data = out1.data;
    b1.bytes = out1.bytes;
    b2.structSize = static_cast<int32_t>(sizeof(XnClBlob));
    b2.data = out2.data;
    b2.bytes = out2.bytes;
    XnClDiff diff;
    std::memset(&diff, 0, sizeof(diff));
    diff.structSize = static_cast<int32_t>(sizeof(XnClDiff));
    const XnStatus st = XnCl_Equivalent(&b1, &b2, &opts, &diff);
    XnArena_Destroy(arena);
    if (st != XN_OK) {
        c->Note("XnCl_Equivalent → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    if (diff.equal == 0) {
        c->Note("CL 往返**不等价**（首个不等价记录 " + std::to_string(diff.moveIndex) + "）");
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(out1.bytes);
    c->Note("CL 往返：Move " + std::to_string(fx.pathMoves) + " 条 → " +
            std::to_string(out1.bytes) + " 字节 → 导入 " + std::to_string(imp.nMoves) +
            " 条 → 逐位等价");
    return XNB_OK;
}

/// **N-05 工程文件读写**：造 100 工序 + 100 刀路的工程，写出 → 读回 → 校验。
/// @note 13 篇 §2.4 的"100 面零件"需 XK 几何（未接入），本套件用 1 个零件资源
///       占位并以 100 道工序 + 100 条刀路承载 IO 负载。
int SuiteN05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t nOps = Scale(*c, 200, 1000, 2000);

    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnClOpts clOpts;
    std::memset(&clOpts, 0, sizeof(clOpts));
    clOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
    clOpts.form       = XN_CL_FORM_BINARY;
    clOpts.maxBytes   = 1024LL * 1024LL * 1024LL;   // 1 GiB（见 N-04 的说明：须显式给足）
    clOpts.maxMoves   = 100000000;                   // 1e8

    /* 工序 / 刀路 / 参数三张表：**按实际档位规模精确分配**（每条刀路 10 个 Move，
     * CL 二进制形态）。
     * ⚠️ **旧缺陷（长期存在，不是回归）**：此前是**固定容量栈数组**
     *     `kMaxOps = 1200`，而 large 档 `nOps = 2000` ⇒ 写越栈 ⇒ glibc 栈保护
     *     触发 `*** buffer overflow detected ***` ⇒ **abort（rc=134）** ⇒
     *     **large 档整体不可用**（基线 commit `d32d249` 同样崩 ⇒ 长期夹具缺陷）。
     *     现改为**按 nOps 精确分配**（容量与规模同源）⇒ 结构上不可能再越界，
     *     且不再把 ~0.4 MB 的表压在栈上（bench 框架允许 `std::vector`，
     *     与 `bench/Bench.cpp` 既有风格一致；`src/` 的零分配铁律不适用于 bench）。 */
    const std::size_t nSlots = static_cast<std::size_t>(nOps);
    std::vector<XnProjectPath>      paths(nSlots);
    std::vector<XnProjectOperation> ops(nSlots);
    std::vector<XnProjectParam>     params(nSlots);
    for (int32_t i = 0; i < nOps; ++i) {
        /* 索引用 `size_t`：`vector::operator[]` 的下标是 `size_type`，
         * 用有符号 `int32_t` 直接下标会触发 `-Werror=sign-conversion`。 */
        const std::size_t k = static_cast<std::size_t>(i);
        XnToolpath* tp = nullptr;
        if (BuildStair(arena, 10, &tp) != XN_OK) {
            XnArena_Destroy(arena);
            return XNB_FAIL;
        }
        XnClResult cl;
        std::memset(&cl, 0, sizeof(cl));
        cl.structSize = static_cast<int32_t>(sizeof(XnClResult));
        if (XnCl_Export(tp, &clOpts, arena, &cl) != XN_OK) {
            XnArena_Destroy(arena);
            return XNB_FAIL;
        }
        std::memset(&paths[k], 0, sizeof(paths[k]));
        paths[k].structSize  = static_cast<int32_t>(sizeof(XnProjectPath));
        paths[k].nMoves      = 10;
        paths[k].operationId = i + 1;
        paths[k].cl          = cl.data;
        paths[k].bytes       = cl.bytes;
        paths[k].crc         = XnFormat_Crc32(cl.data, cl.bytes);

        std::memset(&params[k], 0, sizeof(params[k]));
        params[k].structSize = static_cast<int32_t>(sizeof(XnProjectParam));
        params[k].type       = 1;
        params[k].key        = "zlevel_stepdown";
        params[k].num        = 2.0;

        std::memset(&ops[k], 0, sizeof(ops[k]));
        ops[k].structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
        ops[k].id         = i + 1;
        ops[k].groupId    = 1;
        ops[k].toolId     = 1;
        ops[k].number     = i + 1;
        ops[k].seq        = i;
        ops[k].enabled    = 1;
        ops[k].simulated  = 0;
        ops[k].stockAllow = 0.0;
        ops[k].strategyVersion = 1;
        ops[k].strategy   = XN_STRAT_KEY_ZLEVEL;
        ops[k].comment    = "XN_BENCH_OP";
        ops[k].nParams    = 1;
        ops[k].params     = &params[k];
    }

    XnProjectMeta meta;
    std::memset(&meta, 0, sizeof(meta));
    meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
    meta.versionMajor = 1;
    meta.versionMinor = 0;
    meta.unit = XN_UNIT_MM;
    meta.feedUnit = XN_UNIT_MM_MIN;
    meta.strategyVersion = 1;
    meta.seed = 0;
    meta.chordTol = 0.01;
    meta.surfTol = 0.01;
    meta.geomTol = 0.01;
    meta.createdUnixMs = 0;

    XnProjectMachine pmach;
    std::memset(&pmach, 0, sizeof(pmach));
    pmach.structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
    pmach.id = 1;
    pmach.settleTimeMs = 0;
    pmach.name = "XN_BENCH_3AXIS";
    pmach.chain = ThreeAxisOpts().chain;
    pmach.limit = ThreeAxisOpts().limit;
    pmach.spindle = ThreeAxisOpts().spindle;
    pmach.atc = ThreeAxisOpts().atc;
    pmach.wcs = ThreeAxisOpts().wcs;

    XnProjectTool ptool;
    std::memset(&ptool, 0, sizeof(ptool));
    ptool.structSize = static_cast<int32_t>(sizeof(XnProjectTool));
    ptool.id = 1;
    ptool.number = 1;
    ptool.kind = XN_TOOL_MILL;
    ptool.geom = XN_GEOM_FLAT;
    ptool.dia = 20.0;
    ptool.fluteLen = 60.0;
    ptool.fluteZ = 3;
    ptool.shankDia = 30.0;
    ptool.fluteToHolder = 80.0;
    ptool.name = "XN_BENCH_FLAT";

    XnProjectSetup psetup;
    std::memset(&psetup, 0, sizeof(psetup));
    psetup.structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
    psetup.id = 1;
    psetup.machineId = 1;
    psetup.partId = 1;
    psetup.seq = 0;
    psetup.name = "XN_BENCH_SETUP";
    psetup.stockType = XN_STOCK_BLOCK;
    psetup.stockFrame = BaseFrame();
    psetup.stockSize = XnVec3{ 200.0, 200.0, 50.0 };
    psetup.stockSolidId = -1;
    psetup.fixtureSolidId = -1;
    psetup.fixtureClearance = XnVec3{ 0.0, 0.0, 0.0 };
    psetup.fixtureClampPt = -1;
    psetup.fixtureActive = 0;

    XnProjectGroup pgroup;
    std::memset(&pgroup, 0, sizeof(pgroup));
    pgroup.structSize = static_cast<int32_t>(sizeof(XnProjectGroup));
    pgroup.id = 1;
    pgroup.setupId = 1;
    pgroup.geomSetId = -1;
    pgroup.seq = 0;
    pgroup.name = "XN_BENCH_GROUP";

    XnProjectResource res0;
    std::memset(&res0, 0, sizeof(res0));
    res0.structSize = static_cast<int32_t>(sizeof(XnProjectResource));
    res0.id = 1;
    res0.relPath = "part.xk";
    res0.uri = nullptr;
    res0.bytes = 0;
    res0.crc = 0;

    XnProject proj;
    std::memset(&proj, 0, sizeof(proj));
    proj.structSize = static_cast<int32_t>(sizeof(XnProject));
    proj.meta = meta;
    proj.nResources = 1;
    proj.resources = &res0;
    proj.nMachines = 1;
    proj.machines = &pmach;
    proj.nTools = 1;
    proj.tools = &ptool;
    proj.nSetups = 1;
    proj.setups = &psetup;
    proj.nGroups = 1;
    proj.groups = &pgroup;
    proj.nOperations = nOps;
    proj.operations = ops.data();
    proj.nPaths = nOps;
    proj.paths = paths.data();

    XnFormatLimits limits;
    std::memset(&limits, 0, sizeof(limits));
    limits.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));

    XnProjectDiag diag;
    std::memset(&diag, 0, sizeof(diag));
    diag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
    XnStatus st = XnProject_Validate(&proj, &limits, &diag);
    if (st != XN_OK) {
        c->Note("XnProject_Validate → " + std::string(XnStatus_Text(st)) + "（" +
                ((diag.message != nullptr) ? diag.message : "无诊断文本") + "）");
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnBytes bytes;
    std::memset(&bytes, 0, sizeof(bytes));
    bytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
    st = XnProject_Write(&proj, &limits, arena, &bytes);
    if (st != XN_OK) {
        c->Note("XnProject_Write → " + std::string(XnStatus_Text(st)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnProjectLoad load;
    std::memset(&load, 0, sizeof(load));
    load.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
    st = XnProject_Read(bytes.data, bytes.bytes, &limits, arena, &load);
    if (st != XN_OK) {
        c->Note("XnProject_Read → " + std::string(XnStatus_Text(st)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    if (load.project.nOperations != nOps) {
        c->Note("读回工序数不符：" + std::to_string(load.project.nOperations));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(bytes.bytes);
    XnArena_Destroy(arena);
    c->Note("工程文件：工序 " + std::to_string(nOps) + " 道 + 刀路 " + std::to_string(nOps) +
            " 条 → 写出 " + std::to_string(bytes.bytes) + " 字节 → 读回一致");
    return XNB_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  套件登记表
// ═══════════════════════════════════════════════════════════════════════════

/// 27 个黄金基准套件（13 篇 §2；K-07 为 0.6.0 新增）。
/// @note `name` 中的 `[代测:…]` / `[待XK]` 标记**必须保留**——它是"本行到底
///       测了什么"的唯一披露位（13 篇 §6：不得让门禁对没测的东西假绿）。
/// @note **目标值的依据**（本文件的本地分档规则 ＋ 13 篇 §6 的"不得为了让门禁
///       变绿而放宽基线"）：
///       · `XK_PENDING` 的 10 项——**逐字沿用 13 篇 §2 的场景级目标**（它们不参与
///         门禁比对，目标值是 XK 接入后的验收标尺）；
///       · 已测的 15 项——本机 **Release 构型 medium 档实测 min × 1.5~2.5** 取整
///         （**不是**拍脑袋的宽松值：门禁的 15% 回退阈值由 `tools/benchgate.py`
///         冻结，目标值只是人读的量级标尺）。
/// @note **K-07 的前置声明**（实现见文件末尾的「K-07」小节）：放在本表**之后**是
///       为了让《14 篇》等处按**行号**引用本文件的**既有条目**漂移最小。
int SuiteK07(void* vctx);

const xnb::Suite kSuites[] = {
    /* ── 几何准备与残料（P-01…P-05）───────────────────────────────────────── */
    {"P-01", "去特征决策[代测:刀具-特征可达性判定]", "ms", "< 20 ms",    SuiteP01},
    {"P-02", "100万面模型缝合并简化至5万面[待XK]",  "ms", "< 30 s",    SuiteP02},
    {"P-03", "加工面识别(法向聚类+连通性)[待XK]",    "ms", "< 10 s",    SuiteP03},
    {"P-04", "毛坯-零件布尔(10万面)[待XK]",          "ms", "< 5 s",     SuiteP04},
    {"P-05", "残料模型初始化(0.25mm列网格)+列标记/探针", "ms", "< 40 ms", SuiteP05},
    /* ── 刀路生成（T-01…T-10）——核心竞争力基准 ───────────────────────────── */
    {"T-01", "等高铣粗加工[代测:自适应离散步长内核]", "ms", "< 12 ms",    SuiteT01},
    {"T-02", "区域清除Steeple-Despill[待XK]",        "ms", "< 10 s",    SuiteT02},
    {"T-03", "Voronoi区域清除[待XK·实调平行加工族]",     "ms", "< 15 s",    SuiteT03},
    {"T-04", "流线精加工(D6公差0.01mm)[待XK]",       "ms", "< 12 s",    SuiteT04},
    {"T-05", "摆线加工[代测:摆线轨迹点内核]",         "ms", "< 20 ms",    SuiteT05},
    {"T-06", "清根(D20->D6接力三级)[待XK]",          "ms", "< 20 s",    SuiteT06},
    {"T-07", "侧铣(叶片型腔 3D HSM)[代测:HSM切入角内核]", "ms", "< 12 ms", SuiteT07},
    {"T-08", "五轴综合[代测:刀轴插值+逐点五轴IK内核]", "ms", "< 55 ms",  SuiteT08},
    {"T-09", "钻孔阵列(G83)[代测:螺旋进刀点内核]",   "ms", "< 22 ms",    SuiteT09},
    {"T-10", "参数扫描(100组xT-01)[待XK·实调等高铣族(本轮1组)]", "ms", "< 8 s", SuiteT10},
    /* ── 运动学与仿真（K-01…K-07）─────────────────────────────────────────── */
    {"K-01", "批量IK(T-H五轴,整条刀路)",             "ms", "< 175 ms",  SuiteK01},
    {"K-02", "IK逐点直接解求解",                     "ms", "< 160 ms",  SuiteK02},
    {"K-03", "Gouge检测(网格法)[待XK]",               "ms", "< 25 s",    SuiteK03},
    {"K-04", "完整材料去除仿真[部分:仅时间轴]",       "ms", "< 3 ms",    SuiteK04},
    {"K-05", "碰撞检测(含刀柄+主轴头)[解析假后端]",       "ms", "< 20 ms",   SuiteK05},
    {"K-06", "并行分块归约正交性(8线程 vs 1线程)",     "bits", "0",       SuiteK06},
    {"K-07", "门面级碰撞接线(含刀柄+主轴头)[解析假后端]", "ms", "< 15 ms", SuiteK07},
    /* ── 后处理与 IO（N-01…N-05）──────────────────────────────────────────── */
    {"N-01", "Move->FANUC NC(后处理全链)",           "ms", "< 22 ms",   SuiteN01},
    {"N-02", "模态压缩前后语义等价性",               "check", "PASS",  SuiteN02},
    {"N-03", "同刀路->6种方言",                      "ms", "< 150 ms",  SuiteN03},
    {"N-04", "刀路存档往返(CL导出->导入->再导出)",   "ms", "< 170 ms",  SuiteN04},
    {"N-05", "工程文件读写(1000工序+1000刀路)",       "ms", "< 60 ms",   SuiteN05},
};

/// 解析命令行。
xnb::Options ParseArgs(int argc, char** argv)
{
    xnb::Options opt;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--samples") == 0 && i + 1 < argc) {
            opt.samples = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--warmup") == 0 && i + 1 < argc) {
            opt.warmup = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--filter") == 0 && i + 1 < argc) {
            opt.filter = argv[++i];
        } else if (std::strcmp(argv[i], "--list") == 0) {
            opt.listOnly = true;
        } else if (std::strcmp(argv[i], "--size") == 0 && i + 1 < argc) {
            const char* v = argv[++i];
            if (std::strcmp(v, "small") == 0) {
                opt.sizeTier = 0;
            } else if (std::strcmp(v, "large") == 0) {
                opt.sizeTier = 2;
            } else if (std::strcmp(v, "medium") == 0) {
                opt.sizeTier = 1;
            } else {
                std::printf("usage: %s [--samples N] [--warmup N] [--filter <子串>] "
                            "[--size small|medium|large] [--list] [--no-strict]\n", argv[0]);
                std::exit(2);
            }
        } else if (std::strcmp(argv[i], "--no-strict") == 0) {
            opt.strict = false;
        } else {
            std::printf("usage: %s [--samples N] [--warmup N] [--filter <子串>] "
                        "[--size small|medium|large] [--list] [--no-strict]\n", argv[0]);
            std::exit(2);
        }
    }
    return opt;
}

// ═══════════════════════════════════════════════════════════════════════════
//  K-07：门面级碰撞接线（**0.6.0 新增**；实现放在本文件末尾）
// ═══════════════════════════════════════════════════════════════════════════
//
// ★ **为什么放在文件末尾**：本仓《14 篇》等处按**行号**引用本文件 ⇒ ⇒ 新增代码
//   排在**全部既有引用之后**⇒ ⇒ 既有行号引用的漂移最小（前置声明见登记表上方）。

/// **K-07 的非切削段步长**（每 8 条 Move 有一条快移）。
/// @note **确定性**（P6）：步长是**常量** ⇒ ⇒ Move 的 kind 是下标的确定函数 ⇒
///       **无随机数、无系统时钟**。
constexpr int32_t kClashRapidStride = 8;

/// **K-07 的刀路**：与 `BuildStair` 同款阶梯几何，但**每 `kClashRapidStride` 条
/// 有一条是非切削段**（`XN_MOVE_RAPID`）。
/// @note **为什么必须有非切削段**：门面级碰撞入口 `XnSim_RunClash` 的**缺省表**
///       （`src/Sim/SimFacade.h` 的 `sClashDefaultOpts`）把段范围钉在
///       `XN_CLASHSEG_NONCUT` ⇒ ⇒ **刀柄与主轴头只参与非切削段** ⇒ ⇒ 若刀路
///       全是切削段（共享阶梯刀路就是），**门面的刀柄 / 主轴头分支一项都跑不到**
///       ⇒ ⇒ 门面级碰撞接线的**那一半零测量** ⇒ ⇒ 本刀路掺入非切削段，让那两个
///       组件**真的参与**（场景与 K-05 同款 ⇒ 起点附近即产生刀柄 / 主轴头命中）。
/// @note **无随机数、无系统时钟**：位置与 kind 全是下标的确定函数（P6）。
/// @param arena   分配器（与共享刀路共用；**只读用途**）
/// @param nMoves  Move 数（与共享刀路**同规模** ⇒ 量级可比）
/// @param out     接收刀路
/// @return XNStatus 见 `BuildStair`（同款口径）
XnStatus BuildClashPath(XnArena* arena, int32_t nMoves, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    st = XnToolpath_Reserve(tp, nMoves);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        const int32_t row = i / (kPerRow + 1);
        const int32_t col = i % (kPerRow + 1);
        double x = 0.0;
        double y = 0.0;
        if (col < kPerRow) {
            x = static_cast<double>(col) * 2.0;
            y = static_cast<double>(row) * 2.0;
        } else {
            x = static_cast<double>(kPerRow - 1) * 2.0;
            y = static_cast<double>(row) * 2.0 + 2.0;
        }
        /* 非切削段：每 `kClashRapidStride` 条一条（kind 是下标的确定函数 ⇒ P6）。 */
        const bool rapid = ((i % kClashRapidStride) == 0);
        XnMove mv = MakeMove(rapid ? XN_MOVE_RAPID : XN_MOVE_FEED, x, y, -5.0, 800.0);
        mv.link = (col == 0 && !rapid) ? XN_LINK_CUT : XN_LINK_NONE;
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// **K-07 门面级碰撞接线**：走**门面级入口** `XnSim_RunClash`
/// （`include/XN/Sim/Clash.h`，**0.6.0 新增**）＋ 仓内**解析式假后端**。
/// @note ★ **与 K-05 的差别只有「入口」**：K-05 打的是**公共入口** `XnSimClash_Check`
///       （直调）；本套件打的是**门面级入口** `XnSim_RunClash` ⇒ ⇒ 门面层自身的
///       **编排开销**（装配缺省表 → 委派 → 落账）**第一次有数字**。
/// @note ★ **几何是自造的解析式假后端**（**不是真实几何**）：与 K-05 **同一份**
///       `BenchClashScene` ＋ **同一个** `BenchClashQuery` ⇒ ⇒ 两套件的差别**只有**
///       入口与刀路 ⇒ ⇒ 登记名与 Note **如实披露**这一点。
/// @note ★ **检出碰撞不是错误码**（两段式失败契约）：门面返回 `XN_SIM_CLASH_FOUND`
///       ＝ "**成功执行并告警**" ⇒ ⇒ 本套件**按成功计**，命中数如实写进 Note。
/// @note ★ **失败路径不改写调用方出参**：本套件**自证**这一点——用一个**必失败**
///       的请求（`structSize` 不符）再调一次门面，**逐字节**比对 `rep` 与
///       `clashRes` 是否**未改写**（`memcmp`）⇒ ⇒ 契约由本套件自己守。
int SuiteK07(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);

    /* ── 注入件：与 K-05 **同一份**解析式假后端 ＋ 主轴头外形 ─────────────────── */
    const BenchClashScene scene = BenchClashSceneOf();
    XnSimClashBackend backend;
    std::memset(&backend, 0, sizeof(backend));
    backend.structSize = static_cast<int32_t>(sizeof(XnSimClashBackend));
    backend.query = BenchClashQuery;
    backend.ctx = const_cast<BenchClashScene*>(&scene);

    XnSimHeadEnv head;
    std::memset(&head, 0, sizeof(head));
    head.structSize = static_cast<int32_t>(sizeof(XnSimHeadEnv));
    head.valid = 1;
    head.radius = 10.0;
    head.height = 50.0;
    head.standoff = 100.0;

    XnSimHit hits[256];
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.checkHolder = 1;   // 门面的碰撞段**恒做**（缺省表不读它）；显式写明以免误读
    /* 门面的**过切段**不执行（无残料模型）⇒ ⇒ 命中缓冲留空（容量与缓冲须自洽）。 */

    XnSimClashResult cres;
    std::memset(&cres, 0, sizeof(cres));
    cres.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));

    XnSimReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnSimReport));

    XnSimClashReq req;
    std::memset(&req, 0, sizeof(req));
    req.structSize = static_cast<int32_t>(sizeof(XnSimClashReq));
    req.part = fx.partId;
    req.op = fx.fams[0].op;      // 工序上下文 ⇒ 门面从**它**取刀具（缺省表不提供刀具）
    req.tp = fx.clashPath;
    req.mach = fx.mach3;
    req.opts = &opts;
    req.rep = &rep;
    req.backend = &backend;
    req.head = &head;
    req.clashHits = hits;
    req.clashRes = &cres;
    req.clashCapHits = 256;

    const XnStatus st = XnSim_RunClash(&req);
    /* ★ **检出碰撞不是错误码**：门面返回 `XN_SIM_CLASH_FOUND` ＝ "成功执行并告警"
       ⇒ ⇒ 按**成功**计（两段式失败契约；`Clash.h` 的 `@retval`）。 */
    if (st != XN_OK && st != XN_SIM_CLASH_FOUND) {
        c->Note("门面级入口 XnSim_RunClash → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    /* 覆盖披露：刃口 / 刀柄 / 主轴头三类组件**都应被检过**（否则说明门面的委派
       接线没到位，状态该改判）。 */
    if ((rep.coverage & XN_CLASHCOV_EDGE) == 0u ||
        (rep.coverage & XN_CLASHCOV_HOLDER) == 0u ||
        (rep.coverage & XN_CLASHCOV_HEAD) == 0u) {
        c->Note("门面级入口覆盖位缺项（覆盖 " + BenchCoverageText(rep.coverage) +
                "）——本套件应改判");
        return XNB_FAIL;
    }
    /* 碰撞**确实被检出**（刀柄 / 主轴头命中 ⇒ 门面上抛 `XN_SIM_CLASH_FOUND`）
       ⇒ ⇒ 证明本套件走的是"检出并告警"那条路，而不是"什么都没查到"。 */
    if (rep.nClash <= 0) {
        c->Note("门面级入口未检出任何刀柄 / 主轴头碰撞（nClash=0）——本套件应改判");
        return XNB_FAIL;
    }

    /* ★ **失败路径不改写调用方出参**（两段式失败契约）：用一个**必失败**的请求
       （`structSize` 不符 ⇒ 前置检查即拒）再调一次门面 ⇒ ⇒ `rep` 与 `clashRes`
       必须**逐字节未改写**（`memcmp`）⇒ ⇒ 契约由本套件**自己守**（不靠"文档说了"）。 */
    XnSimReport repBad;
    XnSimClashResult cresBad;
    std::memset(&repBad, 0, sizeof(repBad));
    std::memset(&cresBad, 0, sizeof(cresBad));
    repBad.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    cresBad.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
    const XnSimReport repBefore = repBad;
    const XnSimClashResult cresBefore = cresBad;
    XnSimClashReq bad = req;
    bad.structSize = static_cast<int32_t>(sizeof(XnSimClashReq)) + 4;   // 必失败
    bad.rep = &repBad;
    bad.clashRes = &cresBad;
    const XnStatus stBad = XnSim_RunClash(&bad);
    if (stBad != XN_BAD_PARAM ||
        std::memcmp(&repBefore, &repBad, sizeof(repBad)) != 0 ||
        std::memcmp(&cresBefore, &cresBad, sizeof(cresBad)) != 0) {
        c->Note("门面失败路径改写了出参（返回 " + std::string(XnStatus_Text(stBad)) +
                "）——两段式失败契约被破坏");
        return XNB_FAIL;
    }

    g_sink += static_cast<double>(rep.nClash);
    c->Note("门面级入口 XnSim_RunClash ＋ 解析式假后端（自造几何，非真实求交）；Move " +
            std::to_string(fx.clashMoves) + "，查询 " + std::to_string(cres.nQueries) +
            " 次，碰撞命中 " + std::to_string(rep.nClash) + "（刀柄 " +
            std::to_string(cres.nHolderHits) + "＋主轴头 " + std::to_string(cres.nHeadHits) +
            "），覆盖 " + BenchCoverageText(rep.coverage) +
            "；段范围＝门面缺省值（非切削段）；检出碰撞按成功计；失败路径未改写 rep/clashRes");
    return XNB_OK;
}

} // namespace

int main(int argc, char** argv)
{
    const xnb::Options opt = ParseArgs(argc, argv);
    if (opt.listOnly) {
        return xnb::RunBench(kSuites, sizeof(kSuites) / sizeof(kSuites[0]), opt);
    }

    /* 共享刀路的规模：随档位放大（与 13 篇的"100 万 Move"同数量级在 large 档）。 */
    Fixture fx;
    int32_t pathMoves = 50000;
    if (opt.sizeTier == 0) {
        pathMoves = 10000;
    } else if (opt.sizeTier == 2) {
        pathMoves = 200000;
    }
    /* K-01 批量 IK 的刀路规模（与 `SuiteK01` 的 `Scale` 同源常量）。 */
    const int32_t ikMoves = IkMoves(opt.sizeTier);
    if (!SetupFixture(fx, pathMoves, ikMoves)) {
        std::printf("# ERROR      : 夹具建立失败（上下文/分区/刀具/机床/刀路）。\n");
        return 3;
    }

    /* 严格模式（默认开）：有套件未测成功 ⇒ 进程返回非 0；`--no-strict` 可关。 */
    xnb::Options runOpt = opt;
    runOpt.user = &fx;
    const int rc = xnb::RunBench(kSuites, sizeof(kSuites) / sizeof(kSuites[0]), runOpt);

    TeardownFixture(fx);
    return rc;
}
