/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestMotion.cpp
 *  模块:   tests / Unit（L2 单元层）/ motion（L7 运动合成与刀路 IR）
 *  职责:   对 src/Motion/ 的 IR 写入契约、统计口径与进退刀构造做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **IR 是引擎的中端表示**：L7 之后的一切（L8 解姿态、L9 扣材料、L10 发 NC）
 *      只认 `XnMove` 数组。故本层的第一职责是**守住 IR 的不变量**，而不是"提供
 *      一个好用的数组"。本用例把三条最容易被悄悄破坏的不变量钉死：
 *
 *      ① **圆弧字段的适用范围是 kind 集合，不是数值比较**（D-39 修正）：
 *         `XN_MOVE_ARC`(2) / `XN_MOVE_HELIX`(3) / `XN_MOVE_TROCHOID`(4) 带圆弧
 *         字段；`XN_MOVE_LEAD_IN`(5) / `LEAD_OUT`(6) / `DRILL`(7) / `DWELL`(8) /
 *         `ARC_MORPH`(9) 数值也都 ≥ 2 却**语义上无圆弧** ⇒ 旧措辞「`kind >=
 *         XN_MOVE_ARC`」是范围比较写错（会强加"半径必须 > 0"）。
 *      ② **写入端只校验、不修正**：不替调用方归一化 `axis`、不替它补圆心。
 *         静默修正会把策略层的 bug 藏到五轴阶段才以"角度突变"暴露。
 *      ③ **失败不污染**：一条 Move 校验不过时，它**不得**进入流里（流长不变），
 *         否则调用方会拿到一条"半截"的 IR。
 *      ④ **写入端拒绝畸形圆弧**（D-56）：平面圆弧（`XN_MOVE_ARC`）的**起点**（前
 *         一个 Move 的 `pt`）与**终点**到 `center` 的距离必须等于 `radius`；首条即
 *         圆弧（无前点）⇒ 一并拒绝。判据**通用**（不特判"起点落在圆心"）⇒ 垃圾
 *         进就报错，不产出"看起来正常"的刀路。
 *      ⑤ **`link` 的值域是**"逐个列出的具体值"（D-149）：`XN_LINK_STATION`（工位/
 *         换面段开始）**必须放行**（否则带该标记的 Move 进不了 IR ⇒ 写出器无法按
 *         标记切换工件坐标系 ⇒ 门面路径不可达）；**值域外仍须拒**（`XN_BAD_PARAM`）
 *         ⇒ **既不漏放、也不放宽**；既有枚举值 0..4 的行为**逐位不变**。
 *
 *      **确定性优先于速度**（P6）：同一输入两次生成的 IR 必须**逐字节相同**。
 *      本用例对进退刀构造与统计汇总各做一次"两次生成、逐字节比对"。
 *
 *      **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      ① 现象——**弧长口径**：旧口径按《08 篇》§8 的"起止点对圆心的**带符号小角差**"
 *         求得，**无法表达 > 180° 的圆弧**（270° 弧按 90° 计 ⇒ 弧长低估 2/3）⇒ 低估
 *         进入**工时估算**与**碰撞路径长度 / 进退刀量** ⇒ **安全相关**的错误方向。
 *         依据——**D-55**（登记于 `23 篇`）：弧长改按**真实扫角**计（`arcSense` 参与
 *         补全、整圆恒 2π）；实现见 `src/Motion/Toolpath.cpp` 的 `sArcSweepAngle`。
 *         处置——本用例按真实扫角口径断言：同一对端点**只换旋向** ⇒ 弧长**必须不同**
 *         （90°/270° 对照组，比值 3:1），并钉住**畸形输入的降级路径**（见下 ③）；
 *         不在测试里"改口径求绿"，也不动实现。
 *         待裁——《08 篇》§8 统计表原文尚未同步为真实扫角口径，§8 与 §3.1 的长度
 *         口径需一并统一。
 *      ② 现象——`XnToolpath_Stats` 无机床参数，`rapidTime` 恒为 0。
 *         依据——`src/Motion/Toolpath.cpp` 文件头缺口 ②（已登记）。
 *         处置——遵契约（不假造快移速度），本用例不断言 `rapidTime` 的数值。
 *         待裁——`XnToolpathStats` 末尾追加机床引用，或另开带机床参数的统计入口。
 *      ③ 现象——弧的**起点或终点落在圆心**（半径向量退化）时，真实扫角**不可定**
 *         （该 Move 本身畸形）；旧的"降级产出非零长度"行为把畸形输入伪装成了
 *         一条正常刀路。
 *         依据——负责人裁决 **D-56**（登记于 `23 篇`）：**写入端通用拒绝**畸形弧
 *         （起点与终点到 `center` 的距离必须等于 `radius`；首条即圆弧亦拒），
 *         失败返回 `XN_MATH_DEGENERATE`、**流长不变**、**不改写调用方出参**；
 *         实现见 `src/Motion/Toolpath.cpp` 的 `sOnArcCircle`。
 *         处置——本用例把原"降级路径"断言改为**写入端被拒**（`MotionIrStats` 内
 *         的两处 + 同用例末尾的"写入端圆弧几何门"七组断言）；弧长统计里的退化
 *         分支降为**纵深防御**（正常路径不应再触发）。
 *         待裁——无（D-56 已裁决）；连带发现：进刀段 `Entry.cpp` 的圆弧进刀与该判据
 *         冲突（终点在刀轴上、不在圆上）——**已处置**（圆弧进刀改为"下切直线 +
 *         平面圆弧"两段式 ⇒ 起点与终点**同在圆上**）；螺旋进刀**不受**该判据约束
 *         （作用域按几何语义限定为 `XN_MOVE_ARC`），其终点不自洽是**另一个**独立
 *         缺口（IR 缺"螺旋起止方位角/螺距"字段），见 `src/Motion/Entry.cpp` 文件头
 *         缺口 ①。
 *      ④ 现象——圆弧进刀的长度预估原用**斜边式** `sqrt((ρ·ψ)² + depth²)`（出自"单条
 *         复合路径"的旧设想），与实际产出的两条 Move（"下切直线 + 平面圆弧"）不符
 *         ⇒ **系统性偏小**（低估路径长对工时估算与碰撞路径长度是**不安全**的方向）。
 *         依据——负责人裁决 **D-79**（登记于 `23 篇`）：预估改按**两段式实际路径长
 *         之和** `depth + ρ·ψ`（弧段用 D-55 的**真实扫角**口径），冻结头
 *         `include/XN/Motion/Entry.h` 的 @note 同步订正（**纯注释、零 ABI**）。
 *         处置——本用例断言：预估与实际产出两段的长度之和**逐位相同**（容差 0 ⇒
 *         位模式相同）、旧斜边式口径**偏小**（差值 > 0）、其余三种进刀
 *         （插入/斜坡/螺旋）的 `LeadLength` **逐位不变**。
 *         待裁——无（D-79 已裁决）。
 *      ⑤ 现象——**深度口径双轨**（台账 D-84 §3 / D-92 的"缺口⑥"）：`LeadLength` 的
 *         `depth` 是**入参**，产出侧 `Build` 的深度自 `opts->length` 或
 *         `lengthFactor`·R 派生 ⇒ 两者**不是同一个量** ⇒ 调用方传入与产出侧不一致的
 *         depth 时**预估与实际仍会错向**（预估值进入工时估算与碰撞路径长度 ⇒ 真实
 *         后果是过切/欠切）。
 *         依据——负责人裁决 **D-92**（缺口⑥：只追加 `XnEntry_DeriveDepth`，产出侧与
 *         该入口**同源**）；冻结头 `include/XN/Motion/Entry.h`。
 *         处置——本用例断言**核心判据**：同一组 opts/tool 下，`DeriveDepth` 的返回值
 *         == `Build` **实际产出**的进刀段深度（**测量不依赖实现内部**），并断言其
 *         合法值与**失败不改写调用方出参**（哨兵）。
 *         待裁——无（D-92 已裁决；D-84 ②"取消 `depth` 入参"为下一版候选）。
 *      ⑥ **第三类浮点入参（结构体指针承载）**（D-94）——四段全文见用例内的断言段注释
 *         （`XnEntryOpts` / `XnSmoothOpts` / **`XnCornerOpts` + `XnTool`** /
 *         **`XnLinkOpts` + `XnLinkBlock`**）。
 *      ⑦ **工位标记在 L7 内被吞**（**W119 已关闭**）——四段：
 *         现象——`src/Motion/Link.cpp` 的 `XnLink_Connect` 与 `src/Motion/Entry.cpp`
 *         的 `XnEntry_Build` 都会**改写**切块首条的 `link`：① 连刀层补打 CUT
 *         **覆盖**首条（`Link.cpp` 的 `markCut` 分支）；② 连刀层下降段按"首条是否
 *         为 CUT"二选一 ⇒ 首条是 STATION 时降为 NONE；③ 连刀层把首条**整体跳过**
 *         （三段式改写）⇒ 标记所在的 Move **从产出里消失**；④ 进刀层 `emit` 助手里
 *         `blockFirst` 补打 CUT **无条件覆盖**首条 ⇒ 首条若带 `XN_LINK_STATION`，
 *         **工位标记在 L7 内被吞**（进不了写出器）⇒ 写出器**不切换工件坐标系** ⇒
 *         换面处的坐标跳变**不可见** ⇒ **程序与刀路不一致 ⇒ 实际过切**。
 *         依据——D-149（`23 篇` §③ 3）：工位标记必须存活到写出器；工位序号 = 该标记
 *         在刀路中的**出现序号**（0 起）⇒ 标记个数一旦变化，工位序号**全体错位**。
 *         处置——**W119**（本波）：连刀层与进刀层执行**同一套不变量**（**数量守恒 /
 *         顺序守恒 / 不得后移 / 优先级 STATION > CUT > RETRACT > NONE**），且
 *         **输入无工位标记 ⇒ 产出逐字节不变**（**口径**：相对于**同一版本**的连刀
 *         实现 ⇒ 本波 W142 修了连刀层"连接段起点"这一**独立缺陷**后，该"逐字节
 *         不变"的**基准流**随之更新，见缺口 ⑧）；本用例**并入**既有用例（**未新增
 *         用例名**）断言两层的标记存活、数量、顺序、不后移与优先级。
 *         待裁——优先级已由负责人裁定（无）；连带登记：**CUT 让位后"顺延"与"丢弃"**
 *         的下游差异（`Smooth.cpp` 以 `XN_LINK_CUT` 划分切块 ⇒ 顺延时该切块的首条
 *         归入上一块）见两层文件头的缺口条。
 *      ⑧ **连刀层的"连接段起点"取上一块的**首点**而非末点**（**W142 已关闭**）——
 *         四段：
 *         现象——`src/Motion/Link.cpp` 的块循环末尾 `cur = approach;`（`approach` =
 *         **该块首条**的 `pt`）⇒ 下一块的连接段（抬刀 / 横移 / 下降）**从上一块的
 *         首点**起算，而 IR 链上刀具此时在上一块的**末点** ⇒ 连接段首条快移（抬刀
 *         组首条）的**起点**与实际刀位不符 ⇒ 抬刀段**退化为斜快移**（实测：
 *         (5,0,0) → (0,0,2)，竖直抬刀应是 (5,0,0) → (5,0,2)）。
 *         依据——《08 篇》§6.1（连接段应自**实际刀位**起算）+ 连刀层"**不允许一条
 *         斜着的快移**"。
 *         处置——**W142**：连刀层把 `cur` 改为**上一块末点的 `pt`**（＝IR 链上的
 *         实际刀位）⇒ 抬刀组首条的起点 ≡ 实际刀位（**逐块可验**），抬刀段恒竖直。
 *         **本用例侧的改动**——① 连刀族的黄金参考流**只有一处**变化：抬刀组首条
 *         的**终点 X** 0.0 → 5.0（用例内已加"与修复前逐条比对"的断言把**作用域**
 *         钉死：其余 7 条 memcmp 相同）；② 工位标记用例 ⑥ 的产出由 4 条变 5 条
 *         （**横移段**按实际刀位产出 ⇒ 标记下标 2 → 3）、其余用例的断言**逐条
 *         不变**；③ 新增一段 W142 断言（**并入**既有用例 `Unit.
 *         MotionEntryBuildDeterminism`，**未新增用例名**）逐块钉住"起点 ≡ 上一块
 *         末点 / 抬刀段竖直 / 横移段高度 ≡ 安全高度"。
 *         待裁——见 `src/Motion/Link.cpp` 文件头缺口 ⑧ 待裁 ①（横移段与"切块首条
 *         本身是接近快移"的让位关系 ⇒ 被保留的首条接近快移在 IR 链上成为**零长**
 *         Move）。
 *      ⑨ **短段合并恒丢输入的首条 Move**（**W189 已关闭**）：现象——`src/Motion/
 *         Smooth.cpp` 的 `XnSmooth_MergeShort` 在 `!haveKept` 分支只把首条赋给
 *         `kept`、**从未 `push` 进产出流** ⇒ **每次调用恒丢输入的第 1 条 Move**
 *         （1 条输入 ⇒ 产出 **0** 条；3 条无删项 ⇒ 产出 2 条）。依据——契约
 *         `include/XN/Motion/Smooth.h` 的「删除判据」：本入口**只删中间点**
 *         （d ≤ `tolChord` 且两段方向均为切削时删除该**中间点**）+"本入口只删点，
 *         **不改任何点的坐标**" ⇒ **首条 Move 永远不是"中间点"** ⇒ 它必须出现在
 *         产出里 ⇒ 这是**实现违背契约**（**不是**契约缺口）。处置——**W189**（本波）：
 *         **只补首条的写出**（`XnToolpath_Push`；失败时流长不变 ⇒ `out` 不含半条 /
 *         多余条）；删除判据、单趟前向扫描 / 删除后不回溯、P6 与"不改任何点坐标"
 *         **一律不动**；公共头**一字未改**（零 ABI）。本用例断言：① 1 条输入 ⇒ 产出
 *         1 条；② 3 条无可删中间点 ⇒ 产出 3 条且逐条等于输入；③ 3 条中间点可删 ⇒
 *         产出 2 条（首条 + 末条）⇒ **删除行为与改前逐位相同**（**仅多回首条**）；
 *         ④ 失败路径（首条 `push` 因 Arena 配额耗尽而 `XN_OOM`）⇒ `out` 流长仍为 0。
 *         待裁——无（契约明确，实现向契约靠拢）；连带登记：**`XnSmooth_MergeShort` 在
 *         `src/` 内无生产调用方**（仅 `tests/Unit/TestMotion.cpp` 与公共头提及）⇒
 *         本波**不改变任何生产链路的行为**，但该契约缺口对未来的调用方依然有效。
 *      ⑩ **`XnToolpathStats.cutTime` 的单位与契约差 60×**（**W189 已关闭**）：现象——
 *         `src/Motion/Toolpath.cpp` 的统计累加式是 `len / feed`（进给单位 mm/min ⇒
 *         得**分钟**），而契约 `include/XN/Motion/Toolpath.h` 写「`double cutTime; ///
 *         估算切削时间（s）`」⇒ **实现违背契约** ⇒ 工时**低估 60 倍**（进报价与
 *         排程）。依据——全仓工时口径**以秒为准**：L9 时间层 `src/Sim/Time.cpp` 的
 *         `segTime = len / feed * kMinToSec`（`kMinToSec = 60.0`）与 demo 的解析对照
 *         （`demo/xn_demo.cpp`：`analytic = (cutLength / kFeed) * 60.0`）**都是秒**。
 *         处置——**W189**（本波）：累加式改按 **L9 时间层同源**的 `len / feed * 60.0`
 *         （**同一乘法顺序** ⇒ 与 L9 逐位同源）；公共头**一字未改**（零 ABI）；
 *         `rapidTime` **未动**（其恒为 0 是 `src/Motion/Toolpath.cpp` 文件头缺口 ②
 *         的**已登记**缺口，**不属本波**）。本用例断言：既有断言同步改为**秒**口径，
 *         并新增 ① 10 mm @ 1000 mm/min ⇒ `cutTime == 0.6`（**位模式**相同）；② 与
 *         解析值 `(cutLength / 进给) × 60` **逐位**相同（写法仿 `demo/xn_demo.cpp`）。
 *         **不**要求与 L9 的 `cutTimeSec` 逐位相同（两者统计口径未必相同：L9 另计
 *         dwell / 进给倍率 / 工位）。待裁——无。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status}.h、
 *           XN/Math/Pos.h、XN/Tool/Tool.h、XN/Motion/{Entry,Smooth,Corner,Link,Toolpath}.h
 *  导出:   用例 Unit.MotionIrKindInvariant、Unit.MotionIrStats、
 *          Unit.MotionEntryLeadLength、Unit.MotionEntryBuildDeterminism
 *  不变量: 无圆弧的 kind 不要求有效半径；校验失败不写入流；
 *          同一输入两次产出逐字节相同；弧长按**真实扫角**计（旋向参与补全）；
 *          平面圆弧的起点与终点必须落在以 `center` 为心、`radius` 为半径的圆上；
 *          连刀层的抬刀组首条自**上一块末点**（实际刀位）起算且**竖直**（W142）；
 *          短段合并的产出**必含输入的首条 Move**（W189）；`cutTime` 的单位为**秒**
 *          （W189）
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev17 W210：并入 `XnCorner_Apply` 的**刀具几何枚举值域守卫**
 *                     断言（**未新增用例名**，并入既有用例）——`tool->geom` 是
 *                     **宿主可写**的公共枚举字段 ⇒ 域外取值**一读即 UB**
 *                     （D-109 ③）⇒ 域外 ⇒ `XN_BAD_PARAM` + 产出流**仍为空流**
 *                     （未落笔）。**注入手法**：**按位**写 99 / -1（**不写**
 *                     `= 99`——把越界整数转成枚举**本身就是第二处 UB**）。
 *      2026-10-22  rev16 W204：域外枚举取值的**字节图样**扩到**两个**（用例
 *                     `Unit.MotionIrKindInvariant` 内，**未新增用例名**）——99（高位全 0，
 *                     超上界）与 **-1**（0xFFFFFFFF，符号位为 1，低于下界）⇒ 覆盖写入门
 *                     值域守卫的**两侧**比较（`kind < XN_MOVE_RAPID` 与
 *                     `kind > XN_MOVE_ARC_MORPH`）⇒ 若守卫漏掉**下界**，-1 这一路会被
 *                     **放行** ⇒ 本断言即判红。**注入仍按字节写**（memcpy）：把越界整数
 *                     转成枚举**本身就是 UB**。
 *      2026-10-21  rev15 W189：并入 **L7 两处「违背公共头契约」缺陷**的断言
 *                     （**未新增用例名**）：① 短段合并（`Unit.MotionEntryLeadLength`
 *                     内，该用例**本就**含 `XnSmooth_MergeShort` 的调用面）：**D-a**
 *                     ——首条 Move 恒被丢弃 ⇒ 断言 1 条输入 ⇒ 产出 1 条、3 条无可删
 *                     中间点 ⇒ 产出 3 条且逐条等于输入、3 条中间点可删 ⇒ 产出 2 条
 *                     （首条 + 末条 ⇒ **删除行为与改前逐位相同，仅多回首条**）、失败
 *                     路径（首条 `push` 因 Arena 配额耗尽而 `XN_OOM`）⇒ `out` 流长
 *                     仍为 0（**无半条 / 多余条**）；② 切削工时单位（`Unit.
 *                     MotionIrStats` 内）：**D-b** ——`cutTime` 由**分钟**改**秒**
 *                     ⇒ 既有断言同步改为秒口径，并新增「10 mm @ 1000 mm/min ⇒
 *                     `cutTime == 0.6`（**位模式**相同）」与「与解析值
 *                     `(cutLength / 进给) × 60` **逐位**相同」两组断言
 *      2026-10-21  rev14 W142：并入**连接段起点**修正的断言（用例
 *                     `Unit.MotionEntryBuildDeterminism` 内，**未新增用例名**）——
 *                     连刀层 `XnLink_Connect` 的连接段改自**上一块的末点**（实际
 *                     刀位）起算 ⇒ 抬刀组首条的**起点 ≡ 实际刀位**、抬刀段**恒
 *                     竖直**（新断言段：逐块钉住起点 / 竖直 / 横移段高度）。
 *                     **既有黄金断言同步更新**（逐条清单见交付报告）：连刀族黄金
 *                     参考流的抬刀组首条**终点 X** 0.0 → 5.0（并新增"与修复前逐条
 *                     比对"的**作用域**断言）；工位标记用例 ⑥ 的产出 4 条 → 5 条
 *                     （横移段按实际刀位产出）、标记下标 2 → 3；其余断言逐条不变
 *      2026-10-21  rev13 W119：并入 **D-149 / W119** 的**工位标记**断言（用例
 *                     `Unit.MotionEntryBuildDeterminism` 内，**未新增用例名**）——
 *                     **连刀层**（`XnLink_Connect`）与**进刀层**（`XnEntry_Build`）
 *                     各一组：**数量守恒**（1 / 2 个标记 ⇒ 产出**恰好** 1 / 2 个）、
 *                     **顺序守恒**、**不得后移**（标记下标 <= 该工位首个切削 Move
 *                     下标）、**优先级**（STATION 胜出、补打的 CUT **顺延**）、
 *                     标记的**几何位置不变**、**无标记 ⇒ 产出逐字节不变**（黄金参考
 *                     流 memcmp）；连带把文件头缺口 ⑦（工位标记在 L7 内被吞）登记为
 *                     **已关闭（W119）**
 *      2026-10-20  rev12 W108：并入 D-149 的 **`link` 值域**断言（用例
 *                     `Unit.MotionIrKindInvariant` 内，**未新增用例名**）：
 *                     `XN_LINK_STATION` 放行（`XN_OK` + 读回**逐位**相等 +
 *                     整条 Move 逐字节相同）、值域外（6 / 99）**仍** `XN_BAD_PARAM`
 *                     且流长不变、既有枚举值 0..4 **仍**放行且读回逐字节相同
 *      2026-10-20  rev11 W93：并入 D-94 第三类浮点入参的**连刀族**矩阵
 *                     （`XnLinkOpts` 选项域 5 字段**恒判** + `XnLinkBlock` 块域
 *                     按"读取条件的镜像"判：`zTop` 恒判、`wallNormal` 按
 *                     `wallRamp`/`hasWall`/作 `prev` 三条件判、`zBottom`/
 *                     `bbMin`/`bbMax` **不读不拒**；含"任何落笔之前拒绝"
 *                     （输出流仍为空流）与"合法语义不被误拒"两组断言）
 *      2026-10-20  rev10  W66：释放本用例自建的 Arena（ASan/LSan 泄漏判红掩盖真实判据）。
 *      2026-10-20  rev9  W61：并入 `XN_CORNER_ROUND` 的**几何回归断言**（度→弧度因子修好
 *                     前该模式产不出任何圆弧 ⇒ 几何从未被端到端验证过）：圆弧半径 / 切点 /
 *                     圆心 / 张角 / Move 链 / 写端 D-56 逐条；另加 `feedMinRatio = 0` 语义
 *      2026-10-20  rev8  W62：并入 D-94 第三类浮点入参的**刀具侧**矩阵
 *                     （`XnTool`：半径域三字段 + 斜坡域 `maxFz`；按各入口
 *                     实际读取的字段判 ⇒ `DeriveDepth` 不拒 `maxFz`）
 *      2026-10-20  rev7  W59：并入 D-94 第三类浮点入参的**角点族**矩阵
 *                     （`XnCornerOpts` 按圆角域/限速域分开判、`XnTool` 按是否读判）
 *      2026-10-20  rev6  W56：并入第三类浮点入参（D-94）的非有限值矩阵
 *                     （`XnEntryOpts` / `XnSmoothOpts` 逐字段 + 标量 `depth`）
 *      2026-10-20  rev5  **D-92 缺口⑥**：`XnEntry_DeriveDepth` 断言并入已登记用例：
 *                     `Unit.MotionEntryLeadLength` 断言**合法值**与**失败不改写调用方
 *                     出参**（0x5A5A5A5A 哨兵）；`Unit.MotionEntryBuildDeterminism` 断言
 *                     **核心判据**：`DeriveDepth` 的返回值 == `Build` **实际产出**的深度
 *      2026-10-20  rev4  **D-79** 长度口径回归断言并入 `Unit.MotionEntryBuildDeterminism`：
 *                     断言 `XN_ENTRY_ARC` 的预估 == 实际产出两段的长度之和（**逐位**
 *                     相同，容差 0）、旧斜边式口径**偏小**（差值 > 0）、错向检查
 *                     （预估 ≤ 实际路径总长）、插入/斜坡/螺旋的 `LeadLength` **逐位不变**
 *      2026-10-20  rev3  圆弧进刀**两段式**回归用例并入 `Unit.MotionEntryBuildDeterminism`：
 *                     断言弧段起点/终点**同在圆上**（D-56）、终点 = 主体首点、切向 = 主体行进方向
 *      2026-10-20  rev2  弧长用例改造（D-55）：以"同一对端点、只换旋向"的 90°/270° 对照
 *                     组替代原"现行小角差口径"的固化断言；畸形弧的降级路径单列一条断言
 *      2026-10-20  rev1  初版（W31 测试组：L7 运动合成与刀路 IR 覆盖）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Smooth.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Motion/Link.h"

#include <math.h>
#include <string.h>

#include <limits>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 圆周率（与实现同值；不引 `M_PI`，其可移植性无保证）
constexpr double kPi = 3.14159265358979323846;

/// 一度的弧度值
constexpr double kDegPerRad = 57.29577951308232087680;

/// 非有限浮点样本（第三类浮点入参的"坏值"全集：D-94）。
struct BadFloat {
    const char* name;  ///< 样本名（NaN / +Inf / −Inf）
    double      value; ///< 样本值
};

/// 坏值全集：**逐个**喂（不抽样）——`NaN` 与 `±Inf` 的失效机理不同。
const BadFloat kBadFloats[3] = {
    { "NaN",  std::numeric_limits<double>::quiet_NaN() },
    { "+Inf", HUGE_VAL },
    { "-Inf", -HUGE_VAL },
};

/// 造一条零填充的 Move（**逐字节确定**，便于后续 memcmp 比对）。
///
/// @note 整条结构（含填充字节）先清零 ⇒ 两条同内容 Move 的 memcmp 必相等，
///       故"逐字节相同"这条判据可以用 memcmp 直接表达。
XnMove MakeMove(XnMoveKind kind, double x, double y, double z, double feed)
{
    XnMove mv;
    memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind = kind;
    mv.pt = XnVec3{x, y, z};
    mv.axis = XnAxis{0.0, 0.0, 1.0};
    mv.feed = feed;
    mv.speedMode = XN_SPEED_RPM;
    mv.rpm = 3000.0;
    mv.comp = XN_COMP_OFF;
    mv.link = XN_LINK_NONE;
    return mv;
}

/// 造一把平底铣刀（R = 3mm）。
XnTool MakeFlatTool(double dia)
{
    XnTool tool;
    memset(&tool, 0, sizeof(tool));
    tool.number = 1;
    tool.geom = XN_GEOM_FLAT;
    tool.dia = dia;
    tool.fluteLen = 30.0;
    tool.fluteZ = 3.0;
    tool.shankDia = dia;
    tool.wearR = 0.0;
    return tool;
}

/// 造一把盘铣刀（**无中心刃**：不可做插入进刀）。
XnTool MakeDiscTool(double dia)
{
    XnTool tool = MakeFlatTool(dia);
    tool.geom = XN_GEOM_DISC;
    return tool;
}

/// 造一条"首段零长 FEED + 单条圆弧"的流，产出其**切削总长**（即该段弧长）。
///
/// @param arena         内存池（工具路径归属之）
/// @param start         圆弧**起点**（首段零长 FEED 即落在此处）
/// @param end           圆弧**终点**
/// @param center        圆心
/// @param radius        半径（须 > 0，否则写入端以 `XN_MATH_DEGENERATE` 拒绝）
/// @param sense         旋向（`XN_ARC_CCW` 逆时针 / `XN_ARC_CW` 顺时针）
/// @param full          非 0 ⇒ 整圆（扫角恒 2π）
/// @param outCutLength  出参：**成功**时写入该流的切削总长；**失败时保持原值不改写**
/// @return `XN_OK`；参数非法或写入端拒绝时返回相应状态码
///
/// @note 首段 FEED 放在弧的**起点**上：它既是流的首条（无前点 ⇒ 长度 0），又是弧的
///       起点 ⇒ `cutLength` **恰等于**该段弧长，不含任何弦长污染。
/// @note 失败路径**不改写** `outCutLength`（契约：失败不污染调用方出参）。
XnStatus ArcOnlyCutLength(XnArena* arena, const XnVec3& start, const XnVec3& end,
                          const XnVec3& center, double radius, XnArcSense sense,
                          bool full, double* outCutLength)
{
    if (arena == nullptr || outCutLength == nullptr) {
        return XN_BAD_PARAM;
    }
    XnToolpath* tp = nullptr;
    const XnStatus stCreate = XnToolpath_Create(arena, &tp);
    if (stCreate != XN_OK) {
        return stCreate;
    }
    XnMove lead = MakeMove(XN_MOVE_FEED, start.x, start.y, start.z, 100.0);
    XnMove arc = MakeMove(XN_MOVE_ARC, end.x, end.y, end.z, 100.0);
    arc.center = center;
    arc.radius = radius;
    arc.arcPlane = XN_ARC_XY;
    arc.arcSense = sense;
    arc.arcFull = (full ? 1 : 0);
    const XnStatus stLead = XnToolpath_Push(tp, &lead);
    if (stLead != XN_OK) {
        return stLead;
    }
    const XnStatus stArc = XnToolpath_Push(tp, &arc);
    if (stArc != XN_OK) {
        return stArc;
    }
    XnToolpathStats stats;
    memset(&stats, 0, sizeof(stats));
    stats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    const XnStatus stStats = XnToolpath_Stats(tp, &stats);
    if (stStats != XN_OK) {
        return stStats;
    }
    *outCutLength = stats.cutLength;
    return XN_OK;
}

/// 两条刀路流是否**逐字节相同**。
///
/// @note 只在两条流的 Move 都是"零填充构造"时成立（本文件的构造方式保证之）。
bool SameStream(const XnToolpath* a, const XnToolpath* b)
{
    const int32_t na = XnToolpath_Count(a);
    const int32_t nb = XnToolpath_Count(b);
    if (na != nb) {
        return false;
    }
    for (int32_t i = 0; i < na; ++i) {
        const XnMove* ma = nullptr;
        const XnMove* mb = nullptr;
        if (XnToolpath_At(a, i, &ma) != XN_OK || XnToolpath_At(b, i, &mb) != XN_OK) {
            return false;
        }
        if (memcmp(ma, mb, sizeof(XnMove)) != 0) {
            return false;
        }
    }
    return true;
}

/// 取流中第 i 条 Move 的副本（取不到时返回零填充的空 Move）。
XnMove MoveAt(const XnToolpath* tp, int32_t i)
{
    const XnMove* mv = nullptr;
    if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
        XnMove empty;
        memset(&empty, 0, sizeof(empty));
        empty.structSize = static_cast<int32_t>(sizeof(XnMove));
        return empty;
    }
    return *mv;
}

/// 造一个切块描述（**逐字节确定**）：同区域同刀、无壁面爬升、`zTop` 给定。
///
/// @note 只填连刀入口**真读**的字段（`first` / `count` / `regionId` / `tool` /
///       `zTop`）；其余字段给零值（`hasWall = 0` ⇒ 不走壁面爬升）。
void MakeLinkBlock(XnLinkBlock* blk, int32_t first, int32_t count, double zTop)
{
    memset(blk, 0, sizeof(*blk));
    blk->first = first;
    blk->count = count;
    blk->regionId = 1;
    blk->tool = 1;
    blk->hasWall = 0;
    blk->wallNormal = XnVec3{0.0, 0.0, 1.0};
    blk->zTop = zTop;
    blk->zBottom = -5.0;
    blk->bbMin = XnVec3{-100.0, -100.0, -5.0};
    blk->bbMax = XnVec3{100.0, 100.0, 10.0};
}

/// 流里 `XN_LINK_STATION` 标记的个数（**按位取值**：不读枚举值）。
///
/// @note 工位序号 = 该标记在刀路中的**出现序号**（0 起；`src/Post/Emitter.cpp` 的
///       `++em->nStation` 与 `src/IK/Inverse.cpp` 的批量解算同口径）⇒ 标记个数
///       一旦变化，工位序号**全体错位** ⇒ 连刀层与进刀层都必须**数量守恒**。
int32_t CountStationMarks(const XnToolpath* tp)
{
    int32_t n = 0;
    const int32_t count = XnToolpath_Count(tp);
    for (int32_t i = 0; i < count; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
            continue;
        }
        int32_t raw = 0;
        memcpy(&raw, &mv->link, sizeof(raw));
        if (raw == static_cast<int32_t>(XN_LINK_STATION)) {
            ++n;
        }
    }
    return n;
}

/// 流里第 k 个 `XN_LINK_STATION` 标记的**下标**（没有则 -1）。
int32_t StationMarkIndex(const XnToolpath* tp, int32_t k)
{
    int32_t seen = 0;
    const int32_t count = XnToolpath_Count(tp);
    for (int32_t i = 0; i < count; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
            continue;
        }
        int32_t raw = 0;
        memcpy(&raw, &mv->link, sizeof(raw));
        if (raw == static_cast<int32_t>(XN_LINK_STATION)) {
            if (seen == k) {
                return i;
            }
            ++seen;
        }
    }
    return -1;
}

/// 从下标 `from` 起第一条**切削** Move 的下标（没有则 -1）。
///
/// @note 切削 = 非 `XN_MOVE_RAPID`（IR 的快移/切削二分）。
int32_t FirstCutIndexFrom(const XnToolpath* tp, int32_t from)
{
    const int32_t count = XnToolpath_Count(tp);
    for (int32_t i = (from < 0 ? 0 : from); i < count; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
            continue;
        }
        int32_t raw = 0;
        memcpy(&raw, &mv->kind, sizeof(raw));
        if (raw != static_cast<int32_t>(XN_MOVE_RAPID)) {
            return i;
        }
    }
    return -1;
}

/// 两点距离（3D，mm）。
double VecDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 向量长度（3D）。
double VecLen(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

/// 叉积（判定两向量**平行**：叉积为零向量）。
XnVec3 VecCross(const XnVec3& a, const XnVec3& b)
{
    return XnVec3{a.y * b.z - a.z * b.y,
                  a.z * b.x - a.x * b.z,
                  a.x * b.y - a.y * b.x};
}

/// 点 `pt` 到**过 `q`、方向 `u`（须为单位向量）**的直线的垂距。
double VecLineDist(const XnVec3& pt, const XnVec3& q, const XnVec3& u)
{
    const XnVec3 r = {pt.x - q.x, pt.y - q.y, pt.z - q.z};
    const XnVec3 cr = VecCross(r, u);
    return sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
}

/// **实测**产出流中进刀段的轴向深度（mm）。
///
/// @param[in]  out   产出流
/// @param[out] depth 接收实测的轴向深度
///
/// @return true = 量到（产出流含进刀段）
///
/// @note 测量法**不依赖实现内部**（否则"同源"只是一句空话）：进刀段的**起点**是
///       **接近快移**那条 Move 的 `pt`（点 A）；进刀段的**终点**是进刀段**最后
///       一条** Move 的 `pt`（恒 = 切削主体首点 p0）⇒ 轴向深度 = (A − 终点)·刀轴。
/// @note 进刀段（`XN_MOVE_LEAD_IN` / `XN_MOVE_HELIX` / `XN_MOVE_ARC`）**连续**，
///       故"最后一条"按连续性推进，不按固定下标。
bool MeasureEntryDepth(const XnToolpath* out, double* depth)
{
    const int32_t n = XnToolpath_Count(out);
    for (int32_t i = 0; i + 1 < n; ++i) {
        const XnMoveKind k1 = MoveAt(out, i + 1).kind;
        if (k1 != XN_MOVE_LEAD_IN && k1 != XN_MOVE_HELIX && k1 != XN_MOVE_ARC) {
            continue;                                   // 进刀段的下一条不是进刀 Move
        }
        if (MoveAt(out, i).kind != XN_MOVE_RAPID) {
            continue;                                   // 进刀段前面必须是接近快移
        }
        int32_t last = i + 1;
        while (last + 1 < n) {
            const XnMoveKind k2 = MoveAt(out, last + 1).kind;
            if (k2 != XN_MOVE_LEAD_IN && k2 != XN_MOVE_HELIX && k2 != XN_MOVE_ARC) {
                break;
            }
            last += 1;
        }
        const XnVec3 a = MoveAt(out, i).pt;              // 接近点 A（进刀段起点）
        const XnVec3 e = MoveAt(out, last).pt;           // 进刀段终点（= 主体首点）
        const XnAxis z = MoveAt(out, i + 1).axis;        // 刀轴（单位向量）
        const double dx = a.x - e.x;
        const double dy = a.y - e.y;
        const double dz = a.z - e.z;
        *depth = dx * z.x + dy * z.y + dz * z.z;         // (A − E)·刀轴
        return true;
    }
    return false;
}

/// 双精度值的 IEEE-754 位模式（取证用：证明两个 double **逐位**相同）。
unsigned long long DoubleBits(double v)
{
    unsigned long long u = 0;
    memcpy(&u, &v, sizeof(u));
    return u;
}

} // namespace

// ── L7-① IR 写入契约：kind 集合口径（D-39）、只校验不修正、失败不污染 ──────
XN_TEST(Unit, MotionIrKindInvariant)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_EQ(XnToolpath_Count(tp), 0);

    /* ── 带圆弧的三个 kind：半径必须 > 0，否则退化 ─────────────────────── */
    const XnMoveKind arcKinds[3] = {XN_MOVE_ARC, XN_MOVE_HELIX, XN_MOVE_TROCHOID};
    for (int32_t i = 0; i < 3; ++i) {
        XnMove mv = MakeMove(arcKinds[i], 1.0, 2.0, 3.0, 100.0);
        mv.radius = 0.0;
        mv.center = XnVec3{0.0, 0.0, 0.0};
        mv.arcPlane = XN_ARC_XY;
        mv.arcSense = XN_ARC_CCW;
        const int32_t before = XnToolpath_Count(tp);
        XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &mv), XN_MATH_DEGENERATE);
        XN_CHECK_EQ(XnToolpath_Count(tp), before);
    }

    /* ── 无圆弧的 kind（数值同样 ≥ XN_MOVE_ARC）：**不要求半径** ─────────
     * 这就是 D-39 的核心：按 kind 集合判定，不按 `kind >= XN_MOVE_ARC` 判定。 */
    const XnMoveKind plainKinds[5] = {XN_MOVE_LEAD_IN, XN_MOVE_LEAD_OUT, XN_MOVE_DRILL,
                                      XN_MOVE_DWELL, XN_MOVE_ARC_MORPH};
    for (int32_t i = 0; i < 5; ++i) {
        XnMove mv = MakeMove(plainKinds[i], 1.0, 2.0, 3.0, 100.0);
        mv.radius = 0.0;
        mv.center = XnVec3{0.0, 0.0, 0.0};
        mv.arcPlane = XN_ARC_NONE;
        const int32_t before = XnToolpath_Count(tp);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
        XN_CHECK_EQ(XnToolpath_Count(tp), before + 1);
    }

    /* ── 写入端**只校验不修正**：刀轴非单位向量 ⇒ 拒绝，且流长不变 ─────── */
    const int32_t nBefore = XnToolpath_Count(tp);
    XnMove badAxis = MakeMove(XN_MOVE_FEED, 4.0, 5.0, 6.0, 100.0);
    badAxis.axis = XnAxis{0.0, 0.0, 2.0};            // 长度 2，不是单位向量
    XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &badAxis), XN_BAD_PARAM);
    XN_CHECK_EQ(XnToolpath_Count(tp), nBefore);

    /* 零长刀轴同样被拒（长度 0 ≠ 1）。 */
    XnMove zeroAxis = MakeMove(XN_MOVE_FEED, 4.0, 5.0, 6.0, 100.0);
    zeroAxis.axis = XnAxis{0.0, 0.0, 0.0};
    XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &zeroAxis), XN_BAD_PARAM);
    XN_CHECK_EQ(XnToolpath_Count(tp), nBefore);

    /* NaN 刀轴：长度判据写成"非有限即拒"，不得让 NaN 进流。 */
    XnMove nanAxis = MakeMove(XN_MOVE_FEED, 4.0, 5.0, 6.0, 100.0);
    nanAxis.axis = XnAxis{0.0, 0.0, std::numeric_limits<double>::quiet_NaN()};
    XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &nanAxis), XN_BAD_PARAM);
    XN_CHECK_EQ(XnToolpath_Count(tp), nBefore);

    /* ── 版本化：structSize 不符 ⇒ 拒绝（绝不静默按旧布局解释）────────── */
    XnMove badSize = MakeMove(XN_MOVE_FEED, 4.0, 5.0, 6.0, 100.0);
    badSize.structSize = static_cast<int32_t>(sizeof(XnMove)) + 1;
    XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &badSize), XN_BAD_PARAM);
    XN_CHECK_EQ(XnToolpath_Count(tp), nBefore);

    /* ── 枚举字段**越界** ⇒ 写入门拒绝（`XN_BAD_PARAM`），流长不变 ──────────
     *
     * 现象：`XnMove` 的六个枚举字段（`kind` / `speedMode` / `arcPlane` /
     *       `arcSense` / `comp` / `link`）在公共头里对宿主**可写** ⇒ 宿主可写入
     *       **值域外**的取值 ⇒ 引擎**读**该字段即 UB（"读枚举判越界本身就是
     *       UB"）；pristine 树此处**接受**该 Move ⇒ 越界 kind 在统计里被**静默
     *       当成切削段**（`sIsCutting` 是**否定式**判据 ⇒ 越界值既不是 RAPID
     *       也不是 DWELL ⇒ 计入 `nCut` 与 `cutLength`）。
     * 依据：`src/IO/CL.cpp` 的 `ValidateMove` 已按**同一集合**校验过 CL 记录
     *       ⇒ 全仓只有一份"Move 枚举值域"定义。
     * 处置：写入门按该集合收口 ⇒ 值域外一律 `XN_BAD_PARAM`，**流长不变**
     *       （失败不改写调用方出参：容器计数即本入口的"出参"）。
     * 注入：**memcpy 按位写** 99（不写 `= 99`——那本身是第二处 UB）。 */
    {
        const char* fieldNames[6] = {"kind", "speedMode", "arcPlane",
                                     "arcSense", "comp", "link"};
        /* ★ W204：域外取值取**两个字节图样**——99（高位全 0，超上界）与
         * -1（0xFFFFFFFF，符号位为 1，低于下界）⇒ 覆盖值域守卫的**两侧**比较
         * （`kind < XN_MOVE_RAPID` 与 `kind > XN_MOVE_ARC_MORPH`）⇒ 若守卫的
         * 下界被漏掉（只判上界），-1 这一路会**被放行** ⇒ 本断言即判红。
         * 注入仍按**字节**写（memcpy）：把越界整数转成枚举**本身就是 UB**。 */
        const int32_t badValues[2] = {99, -1};
        for (int32_t b = 0; b < 2; ++b) {
            for (int32_t f = 0; f < 6; ++f) {
                XnMove mv = MakeMove(XN_MOVE_FEED, 11.0, 12.0, 13.0, 100.0);
                const int32_t bad = badValues[b];
                switch (f) {
                case 0: memcpy(&mv.kind, &bad, sizeof(bad)); break;
                case 1: memcpy(&mv.speedMode, &bad, sizeof(bad)); break;
                case 2: memcpy(&mv.arcPlane, &bad, sizeof(bad)); break;
                case 3: memcpy(&mv.arcSense, &bad, sizeof(bad)); break;
                case 4: memcpy(&mv.comp, &bad, sizeof(bad)); break;
                default: memcpy(&mv.link, &bad, sizeof(bad)); break;
                }
                const int32_t before = XnToolpath_Count(tp);
                XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &mv), XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(tp), before);
                XN_NOTE("enum field '%s' out-of-domain(%d) => XN_BAD_PARAM, count unchanged (%d)",
                        fieldNames[f], bad, before);
            }
        }
    }

    /* ── 空指针与越界 ─────────────────────────────────────────────────── */
    XN_CHECK_STATUS_EQ(XnToolpath_Push(nullptr, &badAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, nullptr), XN_BAD_PARAM);
    const XnMove* view = nullptr;
    XN_CHECK_STATUS_EQ(XnToolpath_At(tp, -1, &view), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnToolpath_At(tp, XnToolpath_Count(tp), &view), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnToolpath_At(tp, 0, nullptr), XN_BAD_PARAM);
    XN_CHECK_EQ(XnToolpath_Count(nullptr), 0);

    /* ── 预留：只增不减，且不改变已有内容 ─────────────────────────────── */
    XN_CHECK_STATUS_EQ(XnToolpath_Reserve(tp, 0), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnToolpath_Reserve(tp, -1), XN_BAD_PARAM);
    XN_CHECK_STATUS(XnToolpath_Reserve(tp, 128));
    XN_CHECK_EQ(XnToolpath_Count(tp), nBefore);

    /* ── 一条合规的 Move 仍可正常写入（前次的失败没有污染流）─────────── */
    XnMove good = MakeMove(XN_MOVE_FEED, 7.0, 8.0, 9.0, 100.0);
    XN_CHECK_STATUS(XnToolpath_Push(tp, &good));
    XN_CHECK_EQ(XnToolpath_Count(tp), nBefore + 1);
    XN_CHECK_STATUS(XnToolpath_At(tp, nBefore, &view));
    XN_REQUIRE_TRUE(view != nullptr);
    XN_CHECK_NEAR(view->pt.x, 7.0, 0.0, "写入的是本条 Move 本身（未被前次的失败污染）");
    XN_CHECK_NEAR(view->pt.y, 8.0, 0.0, "写入的是本条 Move 本身（未被前次的失败污染）");

    /* ── 统计入口的版本化出参：structSize 不符 ⇒ 拒绝，不写出参 ───────── */
    XnToolpathStats stats;
    memset(&stats, 0, sizeof(stats));
    stats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats)) + 1;
    stats.nMoves = 99;                               // 哨兵
    XN_CHECK_STATUS_EQ(XnToolpath_Stats(tp, &stats), XN_BAD_PARAM);
    XN_CHECK_EQ(stats.nMoves, 99);

    /* ── 合法路径**逐字节不变**：写入的那条 Move 与源结构**逐字节相同** ────
     * （放在**最后**：本块会多压一条 Move ⇒ 放在前面会挪动上面用例按
     *   `nBefore` 取下标的断言的落点。） */
    {
        XnMove src = MakeMove(XN_MOVE_FEED, 21.0, 22.0, 23.0, 250.0);
        src.speedMode = XN_SPEED_SURFACE;
        src.arcPlane = XN_ARC_XY;
        src.arcSense = XN_ARC_CW;
        src.comp = XN_COMP_LEFT;
        src.link = XN_LINK_CUT;
        const int32_t before = XnToolpath_Count(tp);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &src));
        XN_CHECK_EQ(XnToolpath_Count(tp), before + 1);
        const XnMove* view = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, before, &view));
        XN_REQUIRE_TRUE(view != nullptr);
        XN_CHECK_TRUE(memcmp(view, &src, sizeof(XnMove)) == 0);
    }

    /* ── D-149：`link` 的**值域**——工位/换面标记 `XN_LINK_STATION` 放行 ─────
     *
     * 契约：`XnLinkKind` **枚举追加** `XN_LINK_STATION = 5`（既有值 0..4 一个未动
     *       ⇒ 零布局变化）。工位/换面标记必须**存活到写出器**（写出器按它切换
     *       工件坐标系）⇒ **IR 写入门必须放行它**：放行前，带该标记的 Move
     *       **进不了 IR**（`XN_BAD_PARAM`）⇒ 门面路径不可达。
     * 依据：`src/Motion/Toolpath.cpp` 的 `sMoveEnumsInDomain`（与
     *       `src/IO/CL.cpp` 的 `ValidateMove` 同一集合：IO 侧 W109 已含该值）。
     * 处置：**只追加这一个具体值**——既不漏放（`XN_LINK_STATION` 必须进得来），
     *       也**不放宽**（值域外仍拒）；既有枚举值 0..4 的行为**逐位不变**。
     *
     * 本块放在**最后**（"合法路径逐字节不变"块之后）：它会压入 Move ⇒ 放在前面
     *   会挪动上面用例按 `nBefore` 取下标的断言的落点。 */
    {
        /* ① 工位/换面标记 ⇒ 放行，且读回**逐位**相等。 */
        XnMove stMove = MakeMove(XN_MOVE_FEED, 31.0, 0.0, 0.0, 800.0);
        stMove.link = XN_LINK_STATION;
        const int32_t stBefore = XnToolpath_Count(tp);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &stMove));
        XN_CHECK_EQ(XnToolpath_Count(tp), stBefore + 1);
        const XnMove* stView = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, stBefore, &stView));
        XN_REQUIRE_TRUE(stView != nullptr);
        /* 读回的 `link` 的**整数值**逐位等于 `XN_LINK_STATION`（按位取值，不读枚举值）。 */
        int32_t stLinkRaw = 0;
        memcpy(&stLinkRaw, &stView->link, sizeof(stLinkRaw));
        int32_t stWantRaw = 0;
        memcpy(&stWantRaw, &stMove.link, sizeof(stWantRaw));
        XN_CHECK_EQ(stLinkRaw, stWantRaw);
        XN_CHECK_EQ(stLinkRaw, static_cast<int32_t>(XN_LINK_STATION));
        /* 整条 Move **逐字节相同**（写入端只校验、不修正）。 */
        XN_CHECK_TRUE(memcmp(stView, &stMove, sizeof(XnMove)) == 0);

        /* ② **反向判据**：值域外（6 / 99）⇒ **仍** `XN_BAD_PARAM`，流长不变
         *    ⇒ 证明本波**只追加了一个具体值**，没有放宽成"什么都收"。 */
        const int32_t badLinks[2] = {6, 99};
        for (int32_t i = 0; i < 2; ++i) {
            XnMove badLink = MakeMove(XN_MOVE_FEED, 32.0, 0.0, 0.0, 800.0);
            memcpy(&badLink.link, &badLinks[i], sizeof(badLinks[i]));  // **按位写**（不写 `= 6`）
            const int32_t badBefore = XnToolpath_Count(tp);
            XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &badLink), XN_BAD_PARAM);
            XN_CHECK_EQ(XnToolpath_Count(tp), badBefore);
            XN_NOTE("link out-of-domain(%d) => XN_BAD_PARAM, count unchanged (%d)",
                    badLinks[i], badBefore);
        }

        /* ③ 既有枚举值 0..4：**仍**放行，且读回**逐字节相同**（行为逐位不变）。 */
        const XnLinkKind okLinks[5] = {XN_LINK_NONE, XN_LINK_CUT, XN_LINK_RETRACT,
                                       XN_LINK_SUB_BEGIN, XN_LINK_SUB_END};
        for (int32_t i = 0; i < 5; ++i) {
            XnMove okLink = MakeMove(XN_MOVE_FEED, 33.0, 0.0, 0.0, 800.0);
            okLink.link = okLinks[i];
            const int32_t okBefore = XnToolpath_Count(tp);
            XN_CHECK_STATUS(XnToolpath_Push(tp, &okLink));
            XN_CHECK_EQ(XnToolpath_Count(tp), okBefore + 1);
            const XnMove* okView = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tp, okBefore, &okView));
            XN_REQUIRE_TRUE(okView != nullptr);
            XN_CHECK_TRUE(memcmp(okView, &okLink, sizeof(XnMove)) == 0);
        }
    }

    /* ── W194（§5.2）：写入门校「morph 只动 axis 不动 pt」────────────────────
     *
     * 契约：`XN_MOVE_ARC_MORPH` **只动 axis 不动 pt**（公共头**三处逐字**冻结：
     *       `Toolpath.h:139` 枚举项文档 / `Smooth.h:208-209` **产出入口**的契约 /
     *       `MultiAxis.h:21-23` 族契约头）⇒ 它的 `pt` 必须与**前一条** Move 的
     *       `pt` **逐位相同**。写入门此前**漏校**（实测 `rc = 0` 被接受）⇒ 属
     *       「**公共头写了、实现没兑现**」（与 D-a / D-b 同族）⇒ W194 收口。
     * 处置：**失败闭合**——违反 ⇒ **报错拒绝**（`XN_MATH_DEGENERATE`，与 D-56 的
     *       畸形弧同款：**几何不自洽**）；**绝不静默改写 `pt`**（铁律 5）。
     * 判据写成「**kind ⇒ 语义作用域**」的**表**（本波**只登记 `ARC_MORPH` 一条**）
     *       ⇒ 不是逐个 `if` 硬编码 ⇒ 以后新增「只动姿态」的 kind 只加一行。
     *
     * ① 合规 morph（`pt` == 前一条）⇒ **仍被接受**（不得误拒）。
     * ② 违规 morph（`pt` != 前一条）⇒ **拒**，且**失败路径不写出任何内容**
     *    （流长不变 ＋ 已写内容逐字节未变）。
     * ③ 「**首条即 morph**」⇒ **判绿**：IR 的**首条 Move 不产生位移**（段长恒 0
     *    ⇒ 刀尖本来就在那儿）⇒ 首条 morph **不可能「动了 pt」** ⇒ 不变量
     *    **无从比较**（空真）⇒ 放行。**可达性实测**：仓内既有测试
     *    `tests/Unit/sim/TestSim.cpp:2836-2843` 构造**纯 `ARC_MORPH`** 刀路 ⇒
     *    判红会**打破既有断言** ⇒ 故判绿。
     * ④ morph 链（连续两条）⇒ 逐条比**前一条** ⇒ 第二条漂移即拒。 */
    {
        /* ① 合规 morph（`pt` == 前一条）⇒ 放行 */
        XnToolpath* gtp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &gtp));
        XN_REQUIRE_TRUE(gtp != nullptr);
        XnMove g0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
        XnMove g1 = MakeMove(XN_MOVE_ARC_MORPH, 0.0, 0.0, 0.0, 1000.0);
        XN_CHECK_STATUS(XnToolpath_Push(gtp, &g0));
        XN_CHECK_STATUS(XnToolpath_Push(gtp, &g1));
        XN_CHECK_EQ(XnToolpath_Count(gtp), 2);

        /* ② 违规 morph（`pt` != 前一条）⇒ 拒 ＋ 流长不变 ＋ 内容逐字节未变 */
        XnMove gBad = MakeMove(XN_MOVE_ARC_MORPH, 5.0, 5.0, 5.0, 1000.0);
        const int32_t gBefore = XnToolpath_Count(gtp);
        XN_CHECK_STATUS_EQ(XnToolpath_Push(gtp, &gBad), XN_MATH_DEGENERATE);
        XN_CHECK_EQ(XnToolpath_Count(gtp), gBefore);
        const XnMove* gView = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(gtp, gBefore - 1, &gView));
        XN_REQUIRE_TRUE(gView != nullptr);
        XN_CHECK_TRUE(memcmp(gView, &g1, sizeof(XnMove)) == 0);   // 已写内容未被污染

        /* ③ 首条即 morph ⇒ 判绿（空真；不变量无从比较） */
        XnToolpath* ftp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &ftp));
        XN_REQUIRE_TRUE(ftp != nullptr);
        XnMove f0 = MakeMove(XN_MOVE_ARC_MORPH, 0.0, 0.0, 0.0, 1000.0);
        XnMove f1 = MakeMove(XN_MOVE_ARC_MORPH, 0.0, 0.0, 0.0, 1000.0);
        XN_CHECK_STATUS(XnToolpath_Push(ftp, &f0));
        XN_CHECK_STATUS(XnToolpath_Push(ftp, &f1));
        XN_CHECK_EQ(XnToolpath_Count(ftp), 2);

        /* ④ morph 链：第二条漂移 ⇒ 拒（逐条比**前一条**） */
        XnToolpath* ctp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &ctp));
        XN_REQUIRE_TRUE(ctp != nullptr);
        XnMove c0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
        XnMove c1 = MakeMove(XN_MOVE_ARC_MORPH, 0.0, 0.0, 0.0, 1000.0);
        XnMove c2 = MakeMove(XN_MOVE_ARC_MORPH, 7.0, 7.0, 7.0, 1000.0);
        XN_CHECK_STATUS(XnToolpath_Push(ctp, &c0));
        XN_CHECK_STATUS(XnToolpath_Push(ctp, &c1));
        const int32_t cBefore = XnToolpath_Count(ctp);
        XN_CHECK_STATUS_EQ(XnToolpath_Push(ctp, &c2), XN_MATH_DEGENERATE);
        XN_CHECK_EQ(XnToolpath_Count(ctp), cBefore);
        XN_NOTE("W194 5.2: drifted morph => XN_MATH_DEGENERATE, count unchanged (%d)",
                cBefore);
    }

    XnArena_Destroy(arena);
}

// ── L7-② 统计口径：弧长 / 弦长 / 包围盒 / 进给 / 刀轴转角 + 确定性 ──────────
XN_TEST(Unit, MotionIrStats)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);
    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);

    /* 造一条"直线 + 四分之一圆弧 + 快移"的流：
     *   m0 FEED (0,0,0)   —— 首条无前点，长度不计
     *   m1 FEED (10,0,0)  —— 弦长 10
     *   m2 ARC  (20,10,0) —— 圆心 (10,10,0)、半径 10 ⇒ 四分之一圆 ⇒ 弧长 10·π/2
     *   m3 RAPID(20,0,0)  —— 快移 10
     */
    XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
    XnMove m1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 200.0);
    XnMove m2 = MakeMove(XN_MOVE_ARC, 20.0, 10.0, 0.0, 300.0);
    m2.center = XnVec3{10.0, 10.0, 0.0};
    m2.radius = 10.0;
    m2.arcPlane = XN_ARC_XY;
    m2.arcSense = XN_ARC_CCW;
    m2.arcFull = 0;
    XnMove m3 = MakeMove(XN_MOVE_RAPID, 20.0, 0.0, 0.0, 0.0);
    XN_CHECK_STATUS(XnToolpath_Push(tp, &m0));
    XN_CHECK_STATUS(XnToolpath_Push(tp, &m1));
    XN_CHECK_STATUS(XnToolpath_Push(tp, &m2));
    XN_CHECK_STATUS(XnToolpath_Push(tp, &m3));
    XN_CHECK_EQ(XnToolpath_Count(tp), 4);

    XnToolpathStats stats;
    memset(&stats, 0, sizeof(stats));
    stats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    XN_CHECK_STATUS(XnToolpath_Stats(tp, &stats));

    XN_CHECK_EQ(stats.nMoves, 4);
    /* 参与切削的：m0/m1/m2（快移 m3 不算） */
    XN_CHECK_EQ(stats.nCut, 3);
    /* 切削总长 = 0（首条无前点）+ 10（弦长）+ 10·π/2（弧长） */
    const double quarter = 10.0 * kPi * 0.5;
    XN_CHECK_NEAR(stats.cutLength, 10.0 + quarter, 1e-9,
                  "弧长按半径×真实扫角求得（D-55 口径；此段扫角 90°）");
    XN_CHECK_NEAR(stats.rapidLength, 10.0, 1e-9, "快移总长按弦长计");
    /* 切削时间 = (10/200 + (10·π/2)/300) **秒**（首条长度为 0 不计时间）
     * ⚠ **W189（D-b）**：契约（`include/XN/Motion/Toolpath.h`）写「估算切削时间
     * （**s**）」，而进给的单位是 mm/min ⇒ 修前的 `len / feed` 得的是**分钟**
     * ⇒ 与契约**差 60×**（工时低估 60 倍）。此处同步改为**秒**口径。 */
    XN_CHECK_NEAR(stats.cutTime, (10.0 / 200.0 + quarter / 300.0) * 60.0, 1e-12,
                  "W189：切削时间按长度/进给 逐段累加并换算为**秒**（×60）");

    /* ── **W189（D-b）：`cutTime` 的单位 = 秒**（单一进给下的解析对照）────────
     * 契约（`include/XN/Motion/Toolpath.h`）：`double cutTime; ///< 估算切削时间（s）`
     * ⇒ 10 mm @ 1000 mm/min ⇒ 解析值 = (10 / 1000) × 60 = **0.6 s**。
     * 判据写法仿 `demo/xn_demo.cpp` 的解析对照（`analytic = (cutLength / feed) * 60.0`）
     * ⇒ **不**要求与 L9 的 `cutTimeSec` 逐位相同（两者统计口径未必相同：L9 另计
     * dwell / 进给倍率 / 工位）。⚠ 修前本项得 **0.01**（分钟）⇒ 与契约差 60×。 */
    {
        XnToolpath* one = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &one));
        XN_REQUIRE_TRUE(one != nullptr);
        XnMove a0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
        XnMove a1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 1000.0);
        XN_CHECK_STATUS(XnToolpath_Push(one, &a0));
        XN_CHECK_STATUS(XnToolpath_Push(one, &a1));
        XnToolpathStats ss;
        memset(&ss, 0, sizeof(ss));
        ss.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
        XN_CHECK_STATUS(XnToolpath_Stats(one, &ss));
        XN_CHECK_NEAR(ss.cutLength, 10.0, 0.0, "W189：单段切削总长 = 10 mm（逐位）");
        XN_CHECK_NEAR(ss.cutTime, 0.6, 0.0,
                      "W189：10 mm @ 1000 mm/min ⇒ 切削时间 = 0.6 s（位模式相同，容差 0）");
        const double analytic = (ss.cutLength / 1000.0) * 60.0;
        XN_CHECK_NEAR(ss.cutTime, analytic, 0.0,
                      "W189：与解析值 (cutLength / 进给) × 60 **逐位**相同");
    }
    XN_CHECK_NEAR(stats.minFeed, 100.0, 0.0, "最小切削进给取自参与切削的 Move");
    XN_CHECK_NEAR(stats.maxFeed, 300.0, 0.0, "最大切削进给取自参与切削的 Move");
    /* 包围盒：全部刀尖点 */
    XN_CHECK_NEAR(stats.bbMin.x, 0.0, 0.0, "包围盒下界 X");
    XN_CHECK_NEAR(stats.bbMin.y, 0.0, 0.0, "包围盒下界 Y");
    XN_CHECK_NEAR(stats.bbMin.z, 0.0, 0.0, "包围盒下界 Z");
    XN_CHECK_NEAR(stats.bbMax.x, 20.0, 0.0, "包围盒上界 X");
    XN_CHECK_NEAR(stats.bbMax.y, 10.0, 0.0, "包围盒上界 Y");
    XN_CHECK_NEAR(stats.bbMax.z, 0.0, 0.0, "包围盒上界 Z");
    /* 刀轴全同 ⇒ 转角恒 0 */
    XN_CHECK_NEAR(stats.maxAxisTurn, 0.0, 0.0, "相邻刀轴夹角的最大值");

    /* ── 整圆：弧长按 2πR 计（起点与终点重合的场景）──────────────────────
     * 注：D-56 之后，圆的**起点与终点都必须落在圆上** ⇒ 整圆的起点取圆上一点
     * （(10,0,0)；圆心 (0,0,0)、R=10），整圆弧长仍为 62.831853072。 */
    XnToolpath* full = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &full));
    XN_REQUIRE_TRUE(full != nullptr);
    XnMove f0 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);   // 起点在圆上
    XnMove f1 = MakeMove(XN_MOVE_ARC, 10.0, 0.0, 0.0, 100.0);    // 整圆 ⇒ 终点 = 起点
    f1.center = XnVec3{0.0, 0.0, 0.0};
    f1.radius = 10.0;
    f1.arcPlane = XN_ARC_XY;
    f1.arcFull = 1;                                  // 整圆
    XN_CHECK_STATUS(XnToolpath_Push(full, &f0));
    XN_CHECK_STATUS(XnToolpath_Push(full, &f1));
    XN_CHECK_EQ(XnToolpath_Count(full), 2);
    XnToolpathStats fullStats;
    memset(&fullStats, 0, sizeof(fullStats));
    fullStats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    XN_CHECK_STATUS(XnToolpath_Stats(full, &fullStats));
    XN_CHECK_NEAR(fullStats.cutLength, 2.0 * kPi * 10.0, 1e-9, "整圆弧长 = 2πR");

    /* ── **D-55：弧长按真实扫角计**——90°/270° 旋向对照组 ────────────────
     * 构造：圆心 C=(0,0,0)、R=10、平面 XY；起点 P=(10,0,0)（极角 0°，**在圆外**、
     * 半径向量不退化 ⇒ 扫角可定）；终点取极角 ∓90° 的两点。
     * 同一对端点、**只换旋向** ⇒ 扫角互补（90° ↔ 270°）⇒ 弧长**必须不同**（3:1）。
     * ⚠ 旧口径（端点极角小角差）会把 270° 弧归一到 90° ⇒ 两侧相等 ⇒ 本组断言
     *   即"退回小角差"的回归防线。 */
    const XnVec3 cCenter = {0.0, 0.0, 0.0};
    const XnVec3 pStart = {10.0, 0.0, 0.0};           // 极角 0°（在圆外，**非圆心**）
    const XnVec3 pEndNeg = {0.0, -10.0, 0.0};          // 极角 -90°
    const XnVec3 pEndPos = {0.0, 10.0, 0.0};           // 极角 +90°
    const double rArc = 10.0;
    const double len90 = rArc * kPi * 0.5;             // 15.707963268
    const double len270 = rArc * kPi * 1.5;            // 47.123889804

    double lenCcwNeg = 0.0;
    double lenCwNeg = 0.0;
    double lenCcwPos = 0.0;
    double lenCwPos = 0.0;
    XN_CHECK_STATUS(ArcOnlyCutLength(arena, pStart, pEndNeg, cCenter, rArc, XN_ARC_CCW,
                                     false, &lenCcwNeg));
    XN_CHECK_STATUS(ArcOnlyCutLength(arena, pStart, pEndNeg, cCenter, rArc, XN_ARC_CW,
                                     false, &lenCwNeg));
    XN_CHECK_STATUS(ArcOnlyCutLength(arena, pStart, pEndPos, cCenter, rArc, XN_ARC_CCW,
                                     false, &lenCcwPos));
    XN_CHECK_STATUS(ArcOnlyCutLength(arena, pStart, pEndPos, cCenter, rArc, XN_ARC_CW,
                                     false, &lenCwPos));

    /* 组 ①：终点极角 -90°，逆时针（G03）⇒ 真实扫角 270° */
    XN_CHECK_NEAR(lenCcwNeg, len270, 1e-9,
                  "D-55：CCW 270° 弧长 = R×1.5π = 47.123889804（不按小角差 90° 计）");
    /* 组 ②：同一对端点，顺时针（G02）⇒ 真实扫角 90° */
    XN_CHECK_NEAR(lenCwNeg, len90, 1e-9,
                  "D-55：CW 90° 弧长 = R×0.5π = 15.707963268");
    /* 组 ③：终点极角 +90°，逆时针（G03）⇒ 真实扫角 90° */
    XN_CHECK_NEAR(lenCcwPos, len90, 1e-9,
                  "D-55：CCW 90° 弧长 = R×0.5π = 15.707963268");
    /* 组 ④：同一对端点，顺时针（G02）⇒ 真实扫角 270° */
    XN_CHECK_NEAR(lenCwPos, len270, 1e-9,
                  "D-55：CW 270° 弧长 = R×1.5π = 47.123889804");
    /* 组 ⑤：整圆（`arcFull`）⇒ 扫角恒 2π ⇒ 62.831853072（见上方整圆块） */

    /* 四段弧长必须**非零**（为 0 时下面的比值断言无意义） */
    XN_CHECK_TRUE(lenCcwNeg > 0.0);
    XN_CHECK_TRUE(lenCwNeg > 0.0);
    XN_CHECK_TRUE(lenCcwPos > 0.0);
    XN_CHECK_TRUE(lenCwPos > 0.0);

    /* ── **对照组的核心断言**：同一对端点、只换旋向 ⇒ 弧长**必须不同**（3:1）──
     * 若实现退回"端点极角小角差"旧口径，两侧会相等 ⇒ 下面三条即回归防线。 */
    XN_CHECK_TRUE(lenCcwNeg != lenCwNeg);
    XN_CHECK_TRUE(lenCcwPos != lenCwPos);
    XN_CHECK_NEAR(lenCcwNeg / lenCwNeg, 3.0, 1e-9,
                  "同端点换旋向：270°/90° 弧长比 = 3:1（旋向参与扫角补全）");
    XN_CHECK_NEAR(lenCwPos / lenCcwPos, 3.0, 1e-9,
                  "同端点换旋向：270°/90° 弧长比 = 3:1（旋向参与扫角补全）");

    /* ── **畸形弧：写入端被拒**（D-56）——不再是"降级产出非零长度" ──────────
     * 畸形弧（起点落在圆心 ⇒ 半径向量退化 ⇒ 真实扫角不可定）由**写入端**
     * （`XnToolpath_Push`）**直接拒绝**：返回 `XN_MATH_DEGENERATE`，**刀路不被
     * 写入**（流长不变），且**失败不改写调用方出参**（长度出参保持哨兵值）。
     * 写入端拦下 ⇒ 弧长统计里的退化分支**正常路径不再触发**（仅作纵深防御）。 */
    double lenDeg = -1.0;                            // 哨兵：失败路径不得改写
    XN_CHECK_STATUS_EQ(ArcOnlyCutLength(arena, cCenter, pEndPos, cCenter, rArc, XN_ARC_CCW,
                                        false, &lenDeg), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(lenDeg, -1.0, 0.0, "写入端拒绝畸形弧时**不改写调用方出参**");
    double lenDegCw = -1.0;                          // 哨兵
    XN_CHECK_STATUS_EQ(ArcOnlyCutLength(arena, cCenter, pEndPos, cCenter, rArc, XN_ARC_CW,
                                        false, &lenDegCw), XN_MATH_DEGENERATE);
    XN_CHECK_NEAR(lenDegCw, -1.0, 0.0, "写入端拒绝畸形弧时**不改写调用方出参**");
    XN_NOTE("畸形弧（起点落在圆心 ⇒ 半径向量退化 ⇒ 真实扫角不可定）现由**写入端**"
            "（XnToolpath_Push）直接拒绝（D-56）：返回 XN_MATH_DEGENERATE，刀路不被"
            "写入（流长不变），失败不改写调用方出参 ⇒ 弧长统计里的退化分支仅作"
            "纵深防御，正常路径不应再触发。");
    XN_NOTE("实测弧长（R=10、平面 XY、起点 (10,0,0)）：CCW 270° = %.9f；同端点 "
            "CW 90° = %.9f；CCW 90° = %.9f；同端点 CW 270° = %.9f；整圆 2πR = %.9f。",
            lenCcwNeg, lenCwNeg, lenCcwPos, lenCwPos, fullStats.cutLength);

    /* ── 确定性：同一流两次汇总，逐字段相同 ───────────────────────────── */
    XnToolpathStats again;
    memset(&again, 0, sizeof(again));
    again.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    XN_CHECK_STATUS(XnToolpath_Stats(tp, &again));
    XN_CHECK_EQ(again.nMoves, stats.nMoves);
    XN_CHECK_EQ(again.nCut, stats.nCut);
    XN_CHECK_NEAR(again.cutLength, stats.cutLength, 0.0, "两次汇总的切削总长逐位相同");
    XN_CHECK_NEAR(again.rapidLength, stats.rapidLength, 0.0, "两次汇总的快移总长逐位相同");
    XN_CHECK_NEAR(again.cutTime, stats.cutTime, 0.0, "两次汇总的切削时间逐位相同");
    XN_CHECK_NEAR(again.minFeed, stats.minFeed, 0.0, "两次汇总的最小进给逐位相同");
    XN_CHECK_NEAR(again.maxFeed, stats.maxFeed, 0.0, "两次汇总的最大进给逐位相同");
    XN_CHECK_NEAR(again.bbMax.x, stats.bbMax.x, 0.0, "两次汇总的包围盒逐位相同");
    XN_CHECK_NEAR(again.maxAxisTurn, stats.maxAxisTurn, 0.0, "两次汇总的刀轴转角逐位相同");

    /* ── **写入端圆弧几何门（D-56）**：畸形弧被拒，合法弧照常写入 ──────────
     * 判据：平面圆弧的**起点**（前一个 Move 的 `pt`）与**终点**到 `center` 的
     * 距离必须等于 `radius`；本 Move 若是**首条**（无前点）⇒ 弧没有起点 ⇒
     * 一并拒绝。失败返回 `XN_MATH_DEGENERATE`、**流长不变**、**不改写调用方
     * 出参**。判据通用（不特判"起点落在圆心"一种形态）。 */
    XnToolpath* gate = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &gate));
    XN_REQUIRE_TRUE(gate != nullptr);

    const XnVec3 ctr = {0.0, 0.0, 0.0};               // 圆心
    const double rad = 10.0;                           // 半径

    /* 造一条"平面圆弧"（XY 平面、逆时针）：终点与半径由入参给定。 */
    auto fillArc = [](XnMove* a, const XnVec3& end, const XnVec3& center, double radius) {
        *a = MakeMove(XN_MOVE_ARC, end.x, end.y, end.z, 100.0);
        a->center = center;
        a->radius = radius;
        a->arcPlane = XN_ARC_XY;
        a->arcSense = XN_ARC_CCW;
        a->arcFull = 0;
    };

    /* ── ① 合法弧：起点（前一条的 `pt`）与终点都在圆上 ⇒ 写入成功 ───────── */
    XnMove gLead = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);   // 起点在圆上
    XN_CHECK_STATUS(XnToolpath_Push(gate, &gLead));
    XnMove good;
    fillArc(&good, XnVec3{0.0, 10.0, 0.0}, ctr, rad);
    XN_CHECK_STATUS(XnToolpath_Push(gate, &good));
    XN_CHECK_EQ(XnToolpath_Count(gate), 2);
    const int32_t nGateBefore = XnToolpath_Count(gate);

    /* ── ② 终点不在圆上 ⇒ 拒绝（`XN_MATH_DEGENERATE`），且**流长不变** ──── */
    XnMove badEnd;
    fillArc(&badEnd, XnVec3{12.0, 0.0, 0.0}, ctr, rad);
    XN_CHECK_STATUS_EQ(XnToolpath_Push(gate, &badEnd), XN_MATH_DEGENERATE);
    XN_CHECK_EQ(XnToolpath_Count(gate), nGateBefore);

    /* ── ③ 半径与实际距离不符（终点在半径 10 的圆上，半径却写 12）─────── */
    XnMove badRadius;
    fillArc(&badRadius, XnVec3{0.0, 10.0, 0.0}, ctr, 12.0);
    XN_CHECK_STATUS_EQ(XnToolpath_Push(gate, &badRadius), XN_MATH_DEGENERATE);
    XN_CHECK_EQ(XnToolpath_Count(gate), nGateBefore);

    /* ── ④ 起点落在圆心（半径向量退化）⇒ 拒绝 ──────────────────────────── */
    XnMove toCenter = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
    XN_CHECK_STATUS(XnToolpath_Push(gate, &toCenter));
    const int32_t nGateBefore2 = XnToolpath_Count(gate);
    XnMove badStart;
    fillArc(&badStart, XnVec3{0.0, 10.0, 0.0}, ctr, rad);
    XN_CHECK_STATUS_EQ(XnToolpath_Push(gate, &badStart), XN_MATH_DEGENERATE);
    XN_CHECK_EQ(XnToolpath_Count(gate), nGateBefore2);

    /* ── ⑤ 首条即圆弧（无前点 ⇒ 弧没有起点）⇒ 拒绝 ────────────────────── */
    XnToolpath* gFirst = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &gFirst));
    XN_REQUIRE_TRUE(gFirst != nullptr);
    XnMove onlyArc;
    fillArc(&onlyArc, XnVec3{0.0, 10.0, 0.0}, ctr, rad);
    XN_CHECK_STATUS_EQ(XnToolpath_Push(gFirst, &onlyArc), XN_MATH_DEGENERATE);
    XN_CHECK_EQ(XnToolpath_Count(gFirst), 0);

    /* ── ⑥ 整圆的合法形态（起点 = 终点，且都在圆上）⇒ 写入成功 ─────────── */
    XnToolpath* gFull = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &gFull));
    XN_REQUIRE_TRUE(gFull != nullptr);
    XnMove g0 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
    XnMove g1;
    fillArc(&g1, XnVec3{10.0, 0.0, 0.0}, ctr, rad);
    g1.arcFull = 1;                                   // 整圆
    XN_CHECK_STATUS(XnToolpath_Push(gFull, &g0));
    XN_CHECK_STATUS(XnToolpath_Push(gFull, &g1));
    XN_CHECK_EQ(XnToolpath_Count(gFull), 2);

    /* ── ⑦ 被拒的弧**不得**进流：流里仍是原来那几条 ───────────────────── */
    const XnMove* gLast = nullptr;
    XN_CHECK_STATUS(XnToolpath_At(gate, nGateBefore2 - 1, &gLast));
    XN_REQUIRE_TRUE(gLast != nullptr);
    XN_CHECK_NEAR(gLast->pt.x, 0.0, 0.0, "被拒的弧未进流（末条仍是圆心那点）");
    XN_CHECK_NEAR(gLast->pt.y, 0.0, 0.0, "被拒的弧未进流（末条仍是圆心那点）");
    XN_CHECK_NEAR(gLast->pt.z, 0.0, 0.0, "被拒的弧未进流（末条仍是圆心那点）");

    XN_NOTE("D-56 写入端圆弧几何门：平面圆弧的起点（前一条 Move 的 pt）与终点到 "
            "center 的距离必须等于 radius（相对容差 1e-4）；首条即圆弧（无前点）亦拒；"
            "一律返回 XN_MATH_DEGENERATE，流长不变，不改写调用方出参。");
    XN_NOTE("作用域为 XN_MOVE_ARC（按几何语义划定）：XN_MOVE_HELIX（螺旋 = 圆弧 + Z "
            "同步，终点天然不在圆上）与 XN_MOVE_TROCHOID（IR 不携带摆线幅度）"
            "不适用该判据——已在 src/Motion/Toolpath.cpp 文件头缺口 ⑧ 登记。");

    XnArena_Destroy(arena);
}

// ── L7-③ 进退刀长度口径与失败分类（不可行 ⇒ 报错，不裁剪）────────────────
XN_TEST(Unit, MotionEntryLeadLength)
{
    /* ── 默认选项：各字段有唯一出处 ───────────────────────────────────── */
    XnEntryOpts opts;
    memset(&opts, 0, sizeof(opts));
    XN_CHECK_STATUS(XnEntry_Default(&opts));
    XN_CHECK_EQ(opts.structSize, static_cast<int32_t>(sizeof(XnEntryOpts)));
    XN_CHECK_EQ(opts.kind, XN_ENTRY_RAMP);
    XN_CHECK_EQ(opts.allowFallback, 0);
    XN_CHECK_EQ(opts.hasEntryDir, 0);
    XN_CHECK_NEAR(opts.rampAngleDeg, 5.0, 0.0, "默认斜坡倾角 5°");
    XN_CHECK_NEAR(opts.helixFactor, 1.5, 0.0, "默认螺旋半径系数 1.5");
    XN_CHECK_NEAR(opts.arcAngleDeg, 90.0, 0.0, "默认圆弧弧角 90°");
    XN_CHECK_NEAR(opts.lengthFactor, 2.0, 0.0, "默认自动长度系数 2.0");
    XN_CHECK_NEAR(opts.maxAxisTiltDeg, 30.0, 0.0, "默认刀轴夹角上限 30°");
    XN_CHECK_NEAR(opts.maxGrowFactor, 1.5, 0.0, "默认膨胀预算 1.5×");
    XN_CHECK_STATUS_EQ(XnEntry_Default(nullptr), XN_BAD_PARAM);

    const XnTool tool = MakeFlatTool(6.0);            // R = 3mm
    XnEntryFault fault = XN_ENTRY_FAULT_BUDGET;       // 哨兵
    double length = -1.0;                             // 哨兵

    /* ── 插入进刀：长度 = 轴向深度 ───────────────────────────────────── */
    XnEntryOpts plunge = opts;
    plunge.kind = XN_ENTRY_PLUNGE;
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS(XnEntry_LeadLength(&plunge, &tool, 2.5, &length, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    XN_CHECK_NEAR(length, 2.5, 1e-12, "插入进刀长度 = 轴向深度");

    /* 无中心刃刀具不可插入进刀 ⇒ 报不可行，**且不写出参**。 */
    const XnTool disc = MakeDiscTool(6.0);
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&plunge, &disc, 2.5, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_TOOL);
    XN_CHECK_NEAR(length, -1.0, 0.0, "失败路径不改写调用方出参");

    /* ── 斜坡进刀：长度 = depth / sin α ───────────────────────────────── */
    XnEntryOpts ramp = opts;
    ramp.kind = XN_ENTRY_RAMP;
    ramp.rampAngleDeg = 5.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS(XnEntry_LeadLength(&ramp, &tool, 2.5, &length, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    XN_CHECK_NEAR(length, 2.5 / sin(5.0 / kDegPerRad), 1e-12, "斜坡长度 = depth / sin α");

    /* 倾角超出刀具能力（2·arctan(fz_max/2R)）⇒ 报不可行，**不裁剪倾角**。 */
    XnTool weak = tool;
    weak.maxFz = 0.05;                               // ⇒ α_max ≈ 0.955° < 5°
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&ramp, &weak, 2.5, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_ANGLE);
    XN_CHECK_NEAR(length, -1.0, 0.0, "倾角超限：失败路径不改写调用方出参");

    /* 倾角非法（<= 0 或 >= 90）⇒ 报角度不可行。 */
    XnEntryOpts badAngle = ramp;
    badAngle.rampAngleDeg = 0.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&badAngle, &tool, 2.5, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_ANGLE);

    /* ── 螺旋进刀：ρ ≥ 1.2R，长度 = N·sqrt((2πρ)² + p²) ──────────────── */
    XnEntryOpts helix = opts;
    helix.kind = XN_ENTRY_HELIX;
    helix.helixFactor = 1.5;                         // ρ = 4.5
    helix.helixPitch = 1.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS(XnEntry_LeadLength(&helix, &tool, 2.0, &length, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    /* 圈数 N = ceil(depth / pitch) = 2；螺距 p = depth / N = 1.0 */
    {
        const double rho = 1.5 * 3.0;
        const double circ = 2.0 * kPi * rho;
        XN_CHECK_NEAR(length, 2.0 * sqrt(circ * circ + 1.0 * 1.0), 1e-9,
                      "螺旋长度 = N·sqrt((2πρ)² + p²)（08 篇 §3.1）");
    }

    /* ρ < 1.2R ⇒ 外圈先切硬料 ⇒ 报半径不可行，**不放大 ρ**。 */
    XnEntryOpts tightHelix = helix;
    tightHelix.helixFactor = 1.0;                    // ρ = 3 < 1.2·3
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&tightHelix, &tool, 2.0, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_RADIUS);
    XN_CHECK_NEAR(length, -1.0, 0.0, "半径不满足：失败路径不改写调用方出参");

    /* 螺距不可确定（既无 helixPitch 又无 stepDown）⇒ 报长度不可行。 */
    XnEntryOpts noPitch = helix;
    noPitch.helixPitch = 0.0;
    noPitch.stepDown = 0.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&noPitch, &tool, 2.0, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_LENGTH);

    /* ── 圆弧进刀：弧半径 ≥ R，长度 = **两段式实际路径长之和**（D-79）───────── */
    XnEntryOpts arc = opts;
    arc.kind = XN_ENTRY_ARC;
    arc.arcAngleDeg = 90.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS(XnEntry_LeadLength(&arc, &tool, 2.0, &length, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    {
        /* D-79：口径 = 下切段（`depth`）＋ 平面弧段（半径 × **真实扫角** ψ，ψ 以弧度
         * 计）。原为**斜边式** `sqrt(sweep² + depth²)`，出自"单条复合路径"的旧设想
         * ⇒ 与实际产出的两条 Move（"下切直线 + 平面圆弧"）不符、**系统性偏小**。 */
        const double arcLen = 3.0 * ((90.0 / 360.0) * 2.0 * kPi);
        XN_CHECK_NEAR(length, 2.0 + arcLen, 0.0,
                      "D-79：圆弧进刀长度 = depth + 半径 × 真实扫角（逐位相同，容差 0）");
        /* 旧斜边式口径**偏小**（差值 > 0）⇒ 订正后不再低估路径长（低估方向不安全） */
        XN_CHECK_TRUE(length > sqrt(arcLen * arcLen + 4.0));
    }

    /* 弧半径小于刀具半径 ⇒ 报半径不可行（不偷偷放大弧半径）。 */
    XnEntryOpts smallArc = arc;
    smallArc.arcRadius = 1.0;                        // < R = 3
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&smallArc, &tool, 2.0, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_RADIUS);
    XN_CHECK_NEAR(length, -1.0, 0.0, "弧半径不足：失败路径不改写调用方出参");

    /* 弧角越界（> 360°）⇒ 报角度不可行。 */
    XnEntryOpts wildArc = arc;
    wildArc.arcAngleDeg = 400.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&wildArc, &tool, 2.0, &length, &fault),
                       XN_MOTION_LEAD_INFEASIBLE);
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_ANGLE);

    /* ── 参数校验：深度必须 > 0；structSize 必须匹配 ──────────────────── */
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&ramp, &tool, 0.0, &length, &fault), XN_BAD_PARAM);
    XN_CHECK_NEAR(length, -1.0, 0.0, "深度非正：不改写调用方出参");
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&ramp, &tool, -1.0, &length, &fault), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(nullptr, &tool, 1.0, &length, &fault), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&ramp, nullptr, 1.0, &length, &fault), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&ramp, &tool, 1.0, nullptr, &fault), XN_BAD_PARAM);

    XnEntryOpts badSize = ramp;
    badSize.structSize = static_cast<int32_t>(sizeof(XnEntryOpts)) + 1;
    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&badSize, &tool, 1.0, &length, &fault),
                       XN_BAD_PARAM);

    /* ── 确定性：同一入参两次计算，长度逐位相同 ───────────────────────── */
    double l1 = 0.0;
    double l2 = 0.0;
    XN_CHECK_STATUS(XnEntry_LeadLength(&helix, &tool, 2.0, &l1, nullptr));
    XN_CHECK_STATUS(XnEntry_LeadLength(&helix, &tool, 2.0, &l2, nullptr));
    XN_CHECK_NEAR(l1, l2, 0.0, "两次计算的长度逐位相同");

    /* ── **D-92 缺口⑥**：`XnEntry_DeriveDepth` 的合法值与失败契约 ──────────
     * `DeriveDepth` 是进刀深度的**唯一真源**（`Build` 的产出深度与它**同源**）⇒
     * 调用方算路径长度时**必须**用它产出的深度当 `LeadLength` 的 `depth` 入参
     * （否则预估与实际错向 ⇒ 过切/欠切）。
     * 口径：`length` > 0 时取之，否则取 `lengthFactor`·R；**再按进刀方式**折算为
     * **轴向深度**——斜坡的 `length` 是**路径长**（轴向深度 = 路径长·sin α），
     * 其余三种的 `length` **就是**轴向深度。 */
    {
        double depth = -1.0;
        XnEntryOpts dPlunge = opts;
        dPlunge.kind = XN_ENTRY_PLUNGE;
        dPlunge.length = 2.5;
        XN_CHECK_STATUS(XnEntry_DeriveDepth(&dPlunge, &tool, &depth));
        XN_CHECK_NEAR(depth, 2.5, 0.0, "插入进刀的轴向深度 = length（逐位）");
        /* 自动长度（length <= 0）⇒ 深度 = lengthFactor·R = 2.0·3.0 = 6 */
        XnEntryOpts dAuto = dPlunge;
        dAuto.length = 0.0;
        XN_CHECK_STATUS(XnEntry_DeriveDepth(&dAuto, &tool, &depth));
        XN_CHECK_NEAR(depth, 6.0, 0.0, "自动长度：轴向深度 = lengthFactor·R（逐位）");
        /* 斜坡进刀：`length` 是**路径长** ⇒ 轴向深度 = 路径长·sin α */
        XnEntryOpts dRamp = opts;
        dRamp.kind = XN_ENTRY_RAMP;
        dRamp.rampAngleDeg = 5.0;
        dRamp.length = 6.0;
        XN_CHECK_STATUS(XnEntry_DeriveDepth(&dRamp, &tool, &depth));
        XN_CHECK_NEAR(depth, 6.0 * sin(5.0 / kDegPerRad), 0.0,
                      "斜坡进刀的轴向深度 = 路径长·sin α（逐位）");
        /* 螺旋进刀：`length` 即轴向深度 */
        XnEntryOpts dHelix = opts;
        dHelix.kind = XN_ENTRY_HELIX;
        dHelix.length = 2.0;
        XN_CHECK_STATUS(XnEntry_DeriveDepth(&dHelix, &tool, &depth));
        XN_CHECK_NEAR(depth, 2.0, 0.0, "螺旋进刀的轴向深度 = length（逐位）");
        /* 圆弧进刀：`length` 即轴向深度（两段式里的"下切量"） */
        XnEntryOpts dArc = opts;
        dArc.kind = XN_ENTRY_ARC;
        dArc.length = 2.0;
        XN_CHECK_STATUS(XnEntry_DeriveDepth(&dArc, &tool, &depth));
        XN_CHECK_NEAR(depth, 2.0, 0.0, "圆弧进刀的轴向深度 = length（逐位）");
        /* 不构造进退刀 ⇒ 无深度（与 `LeadLength` 同口径） */
        XnEntryOpts dNone = opts;
        dNone.kind = XN_ENTRY_NONE;
        XN_CHECK_STATUS(XnEntry_DeriveDepth(&dNone, &tool, &depth));
        XN_CHECK_NEAR(depth, 0.0, 0.0, "不构造进退刀：深度 = 0（逐位）");

        /* ── 失败契约：**不改写调用方出参**（哨兵实测）────────────────────── */
        const double kSentinel = 0x5A5A5A5A;             // 哨兵（0x5A5A5A5A）
        depth = kSentinel;
        XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(nullptr, &tool, &depth), XN_BAD_PARAM);
        XN_CHECK_NEAR(depth, kSentinel, 0.0, "空 opts：不改写调用方出参");
        depth = kSentinel;
        XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&dPlunge, nullptr, &depth), XN_BAD_PARAM);
        XN_CHECK_NEAR(depth, kSentinel, 0.0, "空 tool：不改写调用方出参");
        depth = kSentinel;
        XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&dPlunge, &tool, nullptr), XN_BAD_PARAM);
        depth = kSentinel;
        XnEntryOpts dBadSize = dPlunge;
        dBadSize.structSize = static_cast<int32_t>(sizeof(XnEntryOpts)) + 1;
        XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&dBadSize, &tool, &depth), XN_BAD_PARAM);
        XN_CHECK_NEAR(depth, kSentinel, 0.0, "structSize 不符：不改写调用方出参");
        /* 派生不出正深度（length <= 0 且 lengthFactor <= 0）⇒ 报不可行 */
        XnEntryOpts dNoLen = dPlunge;
        dNoLen.length = 0.0;
        dNoLen.lengthFactor = 0.0;
        depth = kSentinel;
        XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&dNoLen, &tool, &depth),
                           XN_MOTION_LEAD_INFEASIBLE);
        XN_CHECK_NEAR(depth, kSentinel, 0.0, "派生不出深度：不改写调用方出参");
    }

    /* ── D-94 第三类浮点入参（结构体指针承载）· 进退刀族 ───────────────────
     * **现象**——`XnEntryOpts` 的 10 个 `double` 字段与嵌套的 `entryDir` 向量
     * **全部**无有限性校验：修复前实测 `LeadLength` / `DeriveDepth` / `Build`
     * 对非有限入参一律返回**成功码 `XN_OK`**，且**出参被改写**成坏值
     * （如 `length` = NaN 时被当成"未指定"而**静默换用** `lengthFactor·R`；
     * `maxGrowFactor` = NaN 时预算判据恒判超限、= +Inf 时恒判不超限 ⇒
     * **预算判据静默失效**；`maxAxisTiltDeg` 非有限时刀轴夹角判据恒为 false ⇒
     * 五轴撞刀约束消失）。
     * **依据**——《23 篇》D-94（按入口签名枚举 ⇒ 必然漏掉结构体承载的浮点）、
     * D-88（"探针优先于读码"）。
     * **处置**——逐字段 `isfinite` 校验，置于**任何落笔之前**（失败时出参逐字节
     * 未改写）；**不自动修正**：不夹值、不换缺省、不静默忽略。
     * **期望码取自实测**（探针 396 条目逐条跑），不是读码推断。 */
    {
        double XnEntryOpts::* kFields[] = {
            &XnEntryOpts::length, &XnEntryOpts::lengthFactor,
            &XnEntryOpts::rampAngleDeg, &XnEntryOpts::helixFactor,
            &XnEntryOpts::helixPitch, &XnEntryOpts::stepDown,
            &XnEntryOpts::arcAngleDeg, &XnEntryOpts::arcRadius,
            &XnEntryOpts::maxAxisTiltDeg, &XnEntryOpts::maxGrowFactor,
        };
        const int kCount = static_cast<int>(sizeof(kFields) / sizeof(kFields[0]));
        for (int f = 0; f < kCount; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnEntryOpts bad = plunge;
                bad.*(kFields[f]) = kBadFloats[b].value;
                length = -1.0;
                XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&bad, &tool, 2.5, &length, nullptr),
                                   XN_BAD_PARAM);
                XN_CHECK_NEAR(length, -1.0, 0.0, "第三类浮点入参：失败不改写调用方出参");
                double depth = -1.0;
                XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&bad, &tool, &depth), XN_BAD_PARAM);
                XN_CHECK_NEAR(depth, -1.0, 0.0, "第三类浮点入参：失败不改写调用方出参");
            }
        }
        /* 嵌套向量 `entryDir` 的三分量同样须有限。 */
        for (int c = 0; c < 3; ++c) {
            for (int b = 0; b < 3; ++b) {
                XnEntryOpts bad = plunge;
                double* p = (c == 0) ? &bad.entryDir.x
                           : (c == 1) ? &bad.entryDir.y : &bad.entryDir.z;
                *p = kBadFloats[b].value;
                length = -1.0;
                XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&bad, &tool, 2.5, &length, nullptr),
                                   XN_BAD_PARAM);
                XN_CHECK_NEAR(length, -1.0, 0.0, "第三类浮点入参：失败不改写调用方出参");
                double depth = -1.0;
                XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&bad, &tool, &depth), XN_BAD_PARAM);
                XN_CHECK_NEAR(depth, -1.0, 0.0, "第三类浮点入参：失败不改写调用方出参");
            }
        }
        /* 标量入参 `depth`（**D-88 登记项，本批补落地**）：`!(depth > 0.0)` 拦得住
         * `NaN` 却拦不住 `+Inf` ⇒ 修复前 `*length` 会被写成 `Inf`（该数进入工时
         * 估算与碰撞路径长度）。 */
        for (int b = 0; b < 3; ++b) {
            length = -1.0;
            XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&plunge, &tool, kBadFloats[b].value,
                                                 &length, nullptr), XN_BAD_PARAM);
            XN_CHECK_NEAR(length, -1.0, 0.0, "depth 非有限：失败不改写调用方出参");
        }
    }

    /* ── D-94 第三类浮点入参 · 刀具侧（`XnTool`）——**按入口实际读取的字段**判 ──
     * **现象**——`XnEntryOpts` 判完了，**刀具侧**同样没判：修复前实测
     * `LeadLength` / `DeriveDepth` / `Build` 对**非有限刀具字段**一律返回
     * **成功码 `XN_OK`**，且坏值**带进产出**（`dia` = NaN ⇒ 刀具有效半径 = NaN
     * ⇒ `arcR < radius` 恒 false ⇒ **圆弧进刀的弧半径约束被静默架空**（弧半径
     * 可以小于刀具半径而不报 `FAULT_RADIUS` ⇒ 外圈先切硬料）；`radius > 0.0`
     * 恒 false ⇒ **斜坡角上限判据被静默跳过**（犁削崩刀的拦截消失））。
     * **依据**——《23 篇》D-94（结构体承载的浮点同样要判）、D-88。
     * **处置**——逐字段 `isfinite` 守卫，置于**任何落笔之前**（失败时出参逐字节
     * 未改写）；**不自动修正**：不夹值、不换缺省、不静默忽略。
     * **守卫范围按各入口实际读取的字段划分**（⇒ 不误拒）：
     *   · `sToolRadius` 读 `dia` / `cornerR` / `wearR` ⇒ **三个入口都读**；
     *   · `maxFz`（斜坡角上限判据）**只有 `LeadLength` / `Build` 读**
     *     ⇒ `DeriveDepth` **不读** ⇒ 不拒（下面**显式断言**这一点）。
     * **期望码取自实测**（探针逐条跑），不是读码推断。 */
    {
        double XnTool::* kToolFields[] = {
            &XnTool::dia, &XnTool::cornerR, &XnTool::wearR,        // 半径域 ⇒ 三个入口都拒
            &XnTool::maxFz,                                          // 斜坡域 ⇒ 仅 LeadLength/Build 拒
            &XnTool::fluteLen, &XnTool::fluteZ, &XnTool::shankDia,
            &XnTool::fluteToHolder, &XnTool::fluteRake, &XnTool::fluteHelix,
            &XnTool::maxVc, &XnTool::maxAe, &XnTool::maxAp,
            &XnTool::balance,                                         // 本层不读 ⇒ 不拒
        };
        const int kToolCount = static_cast<int>(sizeof(kToolFields) / sizeof(kToolFields[0]));
        for (int f = 0; f < kToolCount; ++f) {
            const bool radiusDomain = (f < 3);   // 半径域（三个入口都读）
            const bool rampDomain = (f == 3);    // 斜坡域（`DeriveDepth` 不读）
            for (int b = 0; b < 3; ++b) {
                XnTool badTool = tool;
                badTool.*(kToolFields[f]) = kBadFloats[b].value;
                /* `LeadLength`：读半径域 + 斜坡域 ⇒ 一律拒 */
                length = -1.0;
                if (radiusDomain || rampDomain) {
                    XN_CHECK_STATUS_EQ(XnEntry_LeadLength(&plunge, &badTool, 2.5,
                                                          &length, nullptr), XN_BAD_PARAM);
                    XN_CHECK_NEAR(length, -1.0, 0.0, "刀具侧：失败不改写调用方出参");
                } else {
                    XN_CHECK_STATUS(XnEntry_LeadLength(&plunge, &badTool, 2.5,
                                                       &length, nullptr));
                }
                /* `DeriveDepth`：**只**读半径域 ⇒ 斜坡域与不读域都**不拒** */
                double depth = -1.0;
                if (radiusDomain) {
                    XN_CHECK_STATUS_EQ(XnEntry_DeriveDepth(&plunge, &badTool, &depth),
                                       XN_BAD_PARAM);
                    XN_CHECK_NEAR(depth, -1.0, 0.0, "刀具侧：失败不改写调用方出参");
                } else {
                    XN_CHECK_STATUS(XnEntry_DeriveDepth(&plunge, &badTool, &depth));
                }
            }
        }
    }

    /* ── D-94 第三类浮点入参 · 光顺族（位置域 / 刀轴域**分开**）─────────────
     * 两套参数契约明写"**互不引用**"⇒ 校验**按入口实际读取的子集**做（跨域
     * 校验就是**过度校验**）：位置入口只校验 `pos` 域 + 膨胀预算；刀轴入口只
     * 校验 `axis` 域 + 膨胀预算；短段合并只校验 `pos.tolChord` + 膨胀预算。
     * 修复前实测：`pos.maxTurnDeg` 非有限 ⇒ 拐角**永不被识别** ⇒ 拐角被当作
     * 软弯**改写**（材料集合被改变）；`pos.relaxFactor` 非有限 ⇒ **静默降级**
     * 为"不松弛"；`maxGrowFactor` 非有限 ⇒ 预算判据恒判超限。 */
    {
        XnSmoothOpts so;
        memset(&so, 0, sizeof(so));
        XN_CHECK_STATUS(XnSmooth_Default(&so));

        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XN_REQUIRE_TRUE(arena != nullptr);
        XnToolpath* empty = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &empty));
        XN_REQUIRE_TRUE(empty != nullptr);

        double XnSmoothPosOpts::* kPosFields[] = {
            &XnSmoothPosOpts::tolChord, &XnSmoothPosOpts::maxTurnDeg,
            &XnSmoothPosOpts::relaxFactor,
        };
        double XnSmoothAxisOpts::* kAxisFields[] = {
            &XnSmoothAxisOpts::maxStepDeg, &XnSmoothAxisOpts::morphStepDeg,
        };
        for (int b = 0; b < 3; ++b) {
            /* 位置域字段 ⇒ 位置入口拒；**刀轴入口不读位置域** ⇒ 不拒。 */
            for (int f = 0; f < 3; ++f) {
                XnSmoothOpts bad = so;
                bad.pos.*(kPosFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                XN_CHECK_STATUS_EQ(XnSmooth_Positions(&bad, empty, out, nullptr),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
                XnToolpath* out2 = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out2));
                XN_CHECK_STATUS_EQ(XnSmooth_Axes(&bad, empty, out2, nullptr), XN_OK);
            }
            /* 刀轴域字段 ⇒ 刀轴入口拒；**位置入口不读刀轴域** ⇒ 不拒。 */
            for (int f = 0; f < 2; ++f) {
                XnSmoothOpts bad = so;
                bad.axis.*(kAxisFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                XN_CHECK_STATUS_EQ(XnSmooth_Axes(&bad, empty, out, nullptr), XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
                XnToolpath* out2 = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out2));
                XN_CHECK_STATUS_EQ(XnSmooth_Positions(&bad, empty, out2, nullptr), XN_OK);
            }
            /* 膨胀预算 ⇒ 三个入口都拒（它对三入口都生效）。 */
            {
                XnSmoothOpts bad = so;
                bad.maxGrowFactor = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                XN_CHECK_STATUS_EQ(XnSmooth_Positions(&bad, empty, out, nullptr),
                                   XN_BAD_PARAM);
                XnToolpath* out2 = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out2));
                XN_CHECK_STATUS_EQ(XnSmooth_Axes(&bad, empty, out2, nullptr), XN_BAD_PARAM);
                XnToolpath* out3 = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out3));
                XN_CHECK_STATUS_EQ(XnSmooth_MergeShort(&bad, empty, out3, nullptr),
                                   XN_BAD_PARAM);
            }
            /* 短段合并只读 `pos.tolChord` ⇒ 位置域的其余字段不拒。 */
            {
                XnSmoothOpts bad = so;
                bad.pos.maxTurnDeg = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                XN_CHECK_STATUS_EQ(XnSmooth_MergeShort(&bad, empty, out, nullptr), XN_OK);
            }
        }

        /* W66：释放本块自建的 Arena。**此前本块结束时未释放** ⇒ ASan / LSan
         * 报出 65624 字节泄漏（2 处分配）⇒ UBSan+ASan 构型的退出码被泄漏
         * 判红（非测试失败），掩盖真实判据。 */
        XnArena_Destroy(arena);
    }

    /* ── **W189（D-a）：短段合并必须保留首条 Move** ──────────────────────────
     * 契约（`include/XN/Motion/Smooth.h` 的「删除判据」）：本入口**只删中间点**
     * ⇒ 首条 Move **永远不是中间点** ⇒ 它必须出现在产出里。修前首条只被赋给
     * `kept` 却**从未 `push`** ⇒ **每次调用恒丢输入的第 1 条**（1 条输入 ⇒ 产出
     * **0** 条）。
     * 夹具三组（`tolChord` = 0.01 mm）：
     *   ① 1 条输入 ⇒ 产出 **1** 条（修前 0）；
     *   ② 3 条、**无可删中间点**（直角 ⇒ 偏差 d ≈ 7.07 mm > tolChord）⇒ 产出
     *      **3** 条且**逐条等于输入**（修前 2）；
     *   ③ 3 条、**中间点可删**（三点共线 ⇒ d = 0 ≤ tolChord）⇒ 产出 **2** 条
     *      （首条 + 末条）⇒ **删除行为与改前逐位相同**（改前的产出**只有末条**
     *      ⇒ 本波**仅多回首条**）。
     * 删除判据、单趟前向扫描 / 删除后不回溯、P6 与"不改任何点的坐标"**未动**。 */
    {
        XnSmoothOpts so;
        memset(&so, 0, sizeof(so));
        XN_CHECK_STATUS(XnSmooth_Default(&so));
        so.pos.tolChord = 0.01;                          // 弦高公差 0.01 mm

        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XN_REQUIRE_TRUE(arena != nullptr);

        /* 夹具 ①：1 条输入 ⇒ 产出 1 条（修前产出 0 条 ⇒ 首条恒丢）。 */
        {
            XnToolpath* in = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &in));
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
            XN_CHECK_STATUS(XnToolpath_Push(in, &m0));
            XnToolpath* out = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
            XN_CHECK_STATUS(XnSmooth_MergeShort(&so, in, out, nullptr));
            XN_CHECK_EQ(XnToolpath_Count(out), 1);
            const XnMove got0 = MoveAt(out, 0);
            XN_CHECK_EQ(memcmp(&got0, &m0, sizeof(XnMove)), 0);
        }

        /* 夹具 ②：3 条、**无可删中间点** ⇒ 产出 3 条且逐条等于输入。 */
        {
            XnToolpath* in = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &in));
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 1000.0);
            XnMove m2 = MakeMove(XN_MOVE_FEED, 10.0, 10.0, 0.0, 1000.0);
            XN_CHECK_STATUS(XnToolpath_Push(in, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(in, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(in, &m2));
            XnToolpath* out = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
            XN_CHECK_STATUS(XnSmooth_MergeShort(&so, in, out, nullptr));
            XN_CHECK_EQ(XnToolpath_Count(out), 3);
            const XnMove got0 = MoveAt(out, 0);
            const XnMove got1 = MoveAt(out, 1);
            const XnMove got2 = MoveAt(out, 2);
            XN_CHECK_EQ(memcmp(&got0, &m0, sizeof(XnMove)), 0);
            XN_CHECK_EQ(memcmp(&got1, &m1, sizeof(XnMove)), 0);
            XN_CHECK_EQ(memcmp(&got2, &m2, sizeof(XnMove)), 0);
        }

        /* 夹具 ③：3 条、**中间点可删**（三点共线 ⇒ d = 0）⇒ 产出 2 条（首条 + 末条）。 */
        {
            XnToolpath* in = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &in));
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 1000.0);
            XnMove m2 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 1000.0);
            XN_CHECK_STATUS(XnToolpath_Push(in, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(in, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(in, &m2));
            XnToolpath* out = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
            XN_CHECK_STATUS(XnSmooth_MergeShort(&so, in, out, nullptr));
            /* 改前的产出 = [m2]（**只有末条**：中间点被删、首条被丢）⇒ 本波
             * **仅多回首条** ⇒ 删除判定（删中间点）**逐位未变**。 */
            XN_CHECK_EQ(XnToolpath_Count(out), 2);
            const XnMove got0 = MoveAt(out, 0);
            const XnMove got1 = MoveAt(out, 1);
            XN_CHECK_EQ(memcmp(&got0, &m0, sizeof(XnMove)), 0);
            XN_CHECK_EQ(memcmp(&got1, &m2, sizeof(XnMove)), 0);
        }

        /* ── **失败路径**：首条 `push` 失败 ⇒ `out` **不得**出现半条 / 多余条 ──
         * 构造：把 Arena 的**分配块数**配额压到 3 ⇒ 输入流（容器 1 块 + Move 数组
         * 1 块）与输出流的容器（1 块）正好占满 3 块 ⇒ **首条 `push` 的 Move 数组
         * 分配必然 `XN_OOM`**。判据：返回 `XN_OOM` 且 `out` 的**流长仍为 0**
         * （`XnToolpath_Push` 是原子写入：先校验、再扩容、最后写 ⇒ 失败时流长
         * 不变 ⇒ 不含半条 / 多余条）。 */
        {
            XnArenaQuota quota;
            memset(&quota, 0, sizeof(quota));
            quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
            quota.maxBlocks = 3;
            XnArena* tiny = nullptr;
            XN_CHECK_STATUS(XnArena_Create(&tiny, &quota));
            XN_REQUIRE_TRUE(tiny != nullptr);
            XnToolpath* in = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(tiny, &in));
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
            XN_CHECK_STATUS(XnToolpath_Push(in, &m0));
            XnToolpath* out = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(tiny, &out));
            XN_CHECK_STATUS_EQ(XnSmooth_MergeShort(&so, in, out, nullptr), XN_OOM);
            XN_CHECK_EQ(XnToolpath_Count(out), 0);
            XnArena_Destroy(tiny);
        }

        XnArena_Destroy(arena);
    }
}

// ── L7-④ 进退刀构造：输入只读、失败不污染、两次产出逐字节相同 ─────────────
XN_TEST(Unit, MotionEntryBuildDeterminism)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnToolpath* in = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &in));
    XN_REQUIRE_TRUE(in != nullptr);
    XnMove i0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0);
    XnMove i1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
    XnMove i2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
    XN_CHECK_STATUS(XnToolpath_Push(in, &i0));
    XN_CHECK_STATUS(XnToolpath_Push(in, &i1));
    XN_CHECK_STATUS(XnToolpath_Push(in, &i2));
    XN_CHECK_EQ(XnToolpath_Count(in), 3);

    const XnTool tool = MakeFlatTool(6.0);            // R = 3mm
    XnEntryOpts opts;
    memset(&opts, 0, sizeof(opts));
    XN_CHECK_STATUS(XnEntry_Default(&opts));

    /* ── `XN_ENTRY_NONE`：逐位复制输入流（不进不退刀）──────────────────── */
    XnToolpath* copy = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &copy));
    XN_REQUIRE_TRUE(copy != nullptr);
    XnEntryOpts noneOpts = opts;
    noneOpts.kind = XN_ENTRY_NONE;
    XnEntryFault fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS(XnEntry_Build(&noneOpts, &tool, in, copy, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    XN_CHECK_EQ(XnToolpath_Count(copy), 3);
    XN_CHECK_TRUE(SameStream(in, copy));

    /* ── 斜坡进刀：产出进刀段与退刀段，且**输入流不被改写** ────────────── */
    XnEntryOpts ramp = opts;
    ramp.kind = XN_ENTRY_RAMP;
    ramp.maxGrowFactor = 0.0;                        // 不限预算（本用例单独测预算）
    XnToolpath* out1 = nullptr;
    XnToolpath* out2 = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &out1));
    XN_CHECK_STATUS(XnToolpath_Create(arena, &out2));
    XN_REQUIRE_TRUE(out1 != nullptr && out2 != nullptr);
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS(XnEntry_Build(&ramp, &tool, in, out1, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS(XnEntry_Build(&ramp, &tool, in, out2, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);

    /* 产出条数 = 输入 3 条 + 接近快移 + 进刀段 + 退刀段 = 6 */
    XN_CHECK_EQ(XnToolpath_Count(out1), 6);
    XN_CHECK_EQ(XnToolpath_Count(out2), 6);
    /* 进刀段紧邻切削主体之前，退刀段在主体之后 */
    XN_CHECK_EQ(MoveAt(out1, 2).kind, XN_MOVE_LEAD_IN);
    XN_CHECK_EQ(MoveAt(out1, 5).kind, XN_MOVE_LEAD_OUT);
    /* 接近快移在进刀段之前 */
    XN_CHECK_EQ(MoveAt(out1, 1).kind, XN_MOVE_RAPID);
    /* 进刀段的终点是切削主体的首点 */
    XN_CHECK_NEAR(MoveAt(out1, 2).pt.x, 10.0, 1e-12, "进刀段终点 = 主体首点 X");
    XN_CHECK_NEAR(MoveAt(out1, 2).pt.y, 0.0, 1e-12, "进刀段终点 = 主体首点 Y");
    XN_CHECK_NEAR(MoveAt(out1, 2).pt.z, 0.0, 1e-12, "进刀段终点 = 主体首点 Z");
    /* 进刀段不得带圆弧字段（无圆弧的 kind 写零值圆弧字段） */
    XN_CHECK_NEAR(MoveAt(out1, 2).radius, 0.0, 0.0, "无圆弧的 kind 写零值圆弧字段");
    XN_CHECK_EQ(MoveAt(out1, 2).arcPlane, XN_ARC_NONE);
    /* 关节角恒为 0（L7 不产出关节角，那是 L8 的职责） */
    XN_CHECK_EQ(MoveAt(out1, 2).jointValid, 0);

    /* ── 圆弧进刀：**两段式**（下切直线 `LEAD_IN` + 平面圆弧 `ARC`）──────────
     * 背景（D-56 写入端圆弧几何门）：平面圆弧的**起点**（前一条 Move 的 `pt`）与
     * **终点**到 `center` 的距离必须等于 `radius` ⇒ 圆弧进刀若把主体首点（刀轴
     * 上）当作弧终点，终点到圆心 = depth ≠ radius ⇒ **写入端必拒**（`XnEntry_Build`
     * 以 `XN_MATH_DEGENERATE` 失败 ⇒ 圆弧进刀整条路径不可用）。
     * ⇒ 产出侧改为两段：① 沿刀轴下切到**圆上的弧起点**；② 平面圆弧**终点 = 主体
     * 首点**（亦在圆上）⇒ 起点与终点**同在圆上** ⇒ 通过 D-56 校验。
     *
     * 本例的几何（刀轴 +Z ⇒ 基准面 XY；主体首点 p0 = (10,0,0)；主体行进方向 +X ⇒
     * 进刀水平方向 h = (1,0,0)；弧半径 ρ = 6；弧角 ψ = 90°；下切深度 = 2）：
     *   圆心   c = p0 + ρ·(n×h) = (10, 6, 0)
     *   弧起点 S = c + ρ·(−(n×h)·cos ψ − h·sin ψ) = (4, 6, 0)
     *   接近点 A = S + depth·z = (4, 6, 2)
     *   圆弧段 S→p0（逆时针，扫角 = ψ）⇒ 弧长 = ρ·ψ = 3π
     */
    XnEntryOpts arc = opts;
    arc.kind = XN_ENTRY_ARC;
    arc.arcAngleDeg = 90.0;
    arc.arcRadius = 6.0;                             // ρ = 6 ≥ 刀具半径 R = 3
    arc.length = 2.0;                                // 下切深度 = 2 mm
    arc.stepDown = 0.0;                              // 名义切深未知 ⇒ 跳过切深比例校验
    arc.maxGrowFactor = 0.0;                         // 不限膨胀预算
    XnToolpath* arcOut = nullptr;
    XnToolpath* arcOut2 = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &arcOut));
    XN_CHECK_STATUS(XnToolpath_Create(arena, &arcOut2));
    XN_REQUIRE_TRUE(arcOut != nullptr && arcOut2 != nullptr);
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS(XnEntry_Build(&arc, &tool, in, arcOut, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    /* 确定性：同一输入两次构造 ⇒ 逐字节相同 */
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS(XnEntry_Build(&arc, &tool, in, arcOut2, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    XN_CHECK_TRUE(SameStream(arcOut, arcOut2));

    /* 产出条数 = 输入 3 条 + 接近快移 + 下切直线段 + 平面圆弧 + 退刀段 = 7 */
    XN_CHECK_EQ(XnToolpath_Count(arcOut), 7);
    XN_CHECK_EQ(MoveAt(arcOut, 0).kind, XN_MOVE_RAPID);      // 输入自带的快移
    XN_CHECK_EQ(MoveAt(arcOut, 1).kind, XN_MOVE_RAPID);      // 接近快移
    XN_CHECK_EQ(MoveAt(arcOut, 2).kind, XN_MOVE_LEAD_IN);    // 下切直线段
    XN_CHECK_EQ(MoveAt(arcOut, 3).kind, XN_MOVE_ARC);        // 平面圆弧段
    XN_CHECK_EQ(MoveAt(arcOut, 4).kind, XN_MOVE_FEED);       // 切削主体首条
    XN_CHECK_EQ(MoveAt(arcOut, 6).kind, XN_MOVE_LEAD_OUT);   // 退刀段

    /* ── **几何自洽**：弧的起点与终点**同在圆上**（D-56 的判据本身）────────── */
    const XnMove arcMv = MoveAt(arcOut, 3);
    const XnMove leadMv = MoveAt(arcOut, 2);
    XN_CHECK_NEAR(VecDist(leadMv.pt, arcMv.center), arcMv.radius, 1e-9,
                  "圆弧段起点（= 前一条 Move 的 pt）落在圆上");
    XN_CHECK_NEAR(VecDist(arcMv.pt, arcMv.center), arcMv.radius, 1e-9,
                  "圆弧段终点落在圆上");
    XN_CHECK_NEAR(arcMv.radius, 6.0, 0.0, "圆弧半径 = opts.arcRadius");
    XN_CHECK_EQ(arcMv.arcPlane, XN_ARC_XY);
    XN_CHECK_EQ(arcMv.arcSense, XN_ARC_CCW);
    XN_CHECK_EQ(arcMv.arcFull, 0);
    /* 圆心 = 主体首点 + ρ·(n×h) */
    XN_CHECK_NEAR(arcMv.center.x, 10.0, 1e-12, "圆心 X");
    XN_CHECK_NEAR(arcMv.center.y, 6.0, 1e-12, "圆心 Y");
    XN_CHECK_NEAR(arcMv.center.z, 0.0, 1e-12, "圆心 Z");
    /* 圆弧终点 = 切削主体首点 ⇒ 进刀段与主体**首尾相接**（无跳变） */
    XN_CHECK_NEAR(arcMv.pt.x, 10.0, 1e-12, "圆弧终点 = 主体首点 X");
    XN_CHECK_NEAR(arcMv.pt.y, 0.0, 1e-12, "圆弧终点 = 主体首点 Y");
    XN_CHECK_NEAR(arcMv.pt.z, 0.0, 1e-12, "圆弧终点 = 主体首点 Z");
    /* 下切直线段：沿刀轴、长度 = depth，终点 = 弧起点（与主体首点同高） */
    XN_CHECK_NEAR(VecDist(MoveAt(arcOut, 1).pt, leadMv.pt), 2.0, 1e-12,
                  "下切直线段长度 = depth");
    XN_CHECK_NEAR(leadMv.pt.x, 4.0, 1e-9, "弧起点 X");
    XN_CHECK_NEAR(leadMv.pt.y, 6.0, 1e-9, "弧起点 Y");
    XN_CHECK_NEAR(leadMv.pt.z, 0.0, 1e-12, "弧起点 Z（与主体首点同高）");
    /* 下切直线段不带圆弧字段（无圆弧的 kind 写零值圆弧字段） */
    XN_CHECK_NEAR(leadMv.radius, 0.0, 0.0, "无圆弧的 kind 写零值圆弧字段");
    XN_CHECK_EQ(leadMv.arcPlane, XN_ARC_NONE);
    /* 弧在主体首点处的切向 = 进刀水平方向 h = 主体行进方向（**相切进刀**） */
    {
        const XnVec3 u = {arcMv.pt.x - arcMv.center.x, arcMv.pt.y - arcMv.center.y,
                           arcMv.pt.z - arcMv.center.z};
        const double ul = VecLen(u);
        XN_REQUIRE_TRUE(ul > 0.0);
        const XnVec3 tan = {-u.y, u.x, 0.0};         // 切向 = n×u（n = 基准面正方向 +Z）
        XN_CHECK_NEAR(VecLen(tan) / ul, 1.0, 1e-12, "切向与半径向量等长且正交");
        XN_CHECK_NEAR(tan.x / ul, 1.0, 1e-9, "弧在主体首点处的切向 = +X（主体行进方向）");
        XN_CHECK_NEAR(tan.y / ul, 0.0, 1e-9, "弧在主体首点处的切向 = +X（主体行进方向）");
    }
    /* 扫角 = ψ（不是 2π−ψ）⇒ 弧长 = ρ·ψ：由切削总长反证（若为 2π−ψ 则差 ρ·π） */
    {
        XnToolpathStats arcStats;
        memset(&arcStats, 0, sizeof(arcStats));
        arcStats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
        XN_CHECK_STATUS(XnToolpath_Stats(arcOut, &arcStats));
        /* 退刀段长度取自产出流（退刀镜像口径见 Entry.cpp 文件头缺口 ④），
         * 使本断言只锁定**圆弧段**的扫角，不绑定退刀几何。 */
        const double leadOutLen = VecDist(MoveAt(arcOut, 6).pt, MoveAt(arcOut, 5).pt);
        const double expectCut = 2.0 + 6.0 * (kPi * 0.5) + 0.0 + 10.0 + 0.0 + leadOutLen;
        XN_CHECK_NEAR(arcStats.cutLength, expectCut, 1e-9,
                      "圆弧段扫角 = ψ = 90° ⇒ 弧长 = ρ·ψ（若为 2π−ψ 则差 ρ·π）");
    }

    /* ── **D-79：长度预估 = 实际产出两段的长度之和**（"预估即事实"）────────────
     * 旧口径 `sqrt((ρ·ψ)² + depth²)`（**斜边式**）出自"单条复合路径"的旧设想，与
     * 实际产出的两条 Move 不符 ⇒ **系统性偏小**（低估路径长对工时估算与碰撞路径
     * 长度是**不安全**的方向）⇒ 预估改按**两段之和**（下切段 + 平面弧段）。
     * 本例：ρ = 6、ψ = 90°、depth = 2 ⇒ 弧段长 = 6·(π/2)，下切段长 = 2。 */
    {
        double leadLen = -1.0;                        // 哨兵
        fault = XN_ENTRY_FAULT_BUDGET;
        XN_CHECK_STATUS(XnEntry_LeadLength(&arc, &tool, 2.0, &leadLen, &fault));
        XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
        /* 实际产出：接近快移 + 下切直线段 + 平面圆弧段 ⇒ 单独汇总得"两段之和" */
        XnToolpath* seg = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &seg));
        XN_REQUIRE_TRUE(seg != nullptr);
        const XnMove mvApproach = MoveAt(arcOut, 1);    // 接近快移
        const XnMove mvLead = MoveAt(arcOut, 2);        // 下切直线段
        const XnMove mvArc = MoveAt(arcOut, 3);          // 平面圆弧段
        XN_CHECK_STATUS(XnToolpath_Push(seg, &mvApproach));
        XN_CHECK_STATUS(XnToolpath_Push(seg, &mvLead));
        XN_CHECK_STATUS(XnToolpath_Push(seg, &mvArc));
        XnToolpathStats segStats;
        memset(&segStats, 0, sizeof(segStats));
        segStats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
        XN_CHECK_STATUS(XnToolpath_Stats(seg, &segStats));
        /* 预估 == 实际两段之和（**逐位**相同 ⇒ 相对误差 = 0） */
        XN_CHECK_NEAR(leadLen, segStats.cutLength, 0.0,
                      "D-79：预估 = 实际产出两段的长度之和（逐位相同，容差 0 = 位模式相同）");
        /* 新口径 = depth + 半径 × 真实扫角（ψ 以弧度计） */
        const double arcLen = 6.0 * ((90.0 / 360.0) * 2.0 * kPi);
        XN_CHECK_NEAR(leadLen, 2.0 + arcLen, 0.0,
                      "D-79：新口径 = depth + 半径 × 真实扫角（逐位相同，容差 0）");
        /* 旧口径（斜边式）**偏小** ⇒ 差值恒为正（低估方向不安全） */
        const double oldLen = sqrt(arcLen * arcLen + 2.0 * 2.0);
        XN_CHECK_TRUE(leadLen > oldLen);
        /* 错向检查：预估覆盖**进刀两段**（不含接近快移）⇒ 不超过实际路径总长 */
        XN_CHECK_TRUE(leadLen <= segStats.cutLength + segStats.rapidLength);
        XN_NOTE("D-79 长度口径实测：预估 = %.17g（位模式 0x%016llx）= 下切段 2 + 平面"
                "弧段 %.17g；旧斜边式口径 = %.17g ⇒ 旧口径比新口径小 %.17g（小 %.3f%%）；"
                "实际两段之和 = %.17g（位模式 0x%016llx）",
                leadLen, DoubleBits(leadLen), arcLen, oldLen, leadLen - oldLen,
                100.0 * (leadLen - oldLen) / leadLen, segStats.cutLength,
                DoubleBits(segStats.cutLength));
    }

    /* ── D-79：跨多组弧角的"预估 = 实际"（扫角恢复与解析角逐位一致）────────────
     * 预估的弧段用**解析扫角**（ψ），而统计侧用**扫角恢复**（atan2 还原）⇒ 需证明
     * 两者在弧角全域**逐位一致**（否则预估与实际会差 1 ulp）。 */
    {
        const double psis[3] = {45.0, 120.0, 270.0};
        for (int32_t i = 0; i < 3; ++i) {
            XnEntryOpts a = arc;
            a.arcAngleDeg = psis[i];
            XnToolpath* o2 = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &o2));
            XN_REQUIRE_TRUE(o2 != nullptr);
            fault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS(XnEntry_Build(&a, &tool, in, o2, &fault));
            XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
            double l2 = -1.0;                          // 哨兵
            fault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS(XnEntry_LeadLength(&a, &tool, 2.0, &l2, &fault));
            XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
            XnToolpath* s2 = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &s2));
            XN_REQUIRE_TRUE(s2 != nullptr);
            const XnMove mvAp2 = MoveAt(o2, 1);
            const XnMove mvLd2 = MoveAt(o2, 2);
            const XnMove mvAr2 = MoveAt(o2, 3);
            XN_CHECK_STATUS(XnToolpath_Push(s2, &mvAp2));
            XN_CHECK_STATUS(XnToolpath_Push(s2, &mvLd2));
            XN_CHECK_STATUS(XnToolpath_Push(s2, &mvAr2));
            XnToolpathStats st2;
            memset(&st2, 0, sizeof(st2));
            st2.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
            XN_CHECK_STATUS(XnToolpath_Stats(s2, &st2));
            XN_CHECK_NEAR(l2, st2.cutLength, 0.0,
                          "D-79：跨弧角的预估 = 实际两段之和（逐位相同，容差 0）");
            /* 旧斜边式口径在任意弧角都**偏小** */
            const double arcLen2 = 6.0 * ((psis[i] / 360.0) * 2.0 * kPi);
            XN_CHECK_TRUE(l2 > sqrt(arcLen2 * arcLen2 + 4.0));
            XN_NOTE("D-79 跨弧角实测：ψ = %.1f° ⇒ 预估 = %.17g（0x%016llx）= 实际两段"
                    "之和 %.17g（0x%016llx）；旧斜边式 = %.17g",
                    psis[i], l2, DoubleBits(l2), st2.cutLength, DoubleBits(st2.cutLength),
                    sqrt(arcLen2 * arcLen2 + 4.0));
        }
    }

    /* ── D-79：**其余三种进刀的长度口径逐位不变**（插入/斜坡/螺旋本轮均未动）── */    {
        XnEntryOpts plungeOpts = opts;
        plungeOpts.kind = XN_ENTRY_PLUNGE;
        XnEntryOpts rampOpts = opts;
        rampOpts.kind = XN_ENTRY_RAMP;
        XnEntryOpts helixOpts = opts;
        helixOpts.kind = XN_ENTRY_HELIX;
        helixOpts.helixPitch = 1.0;                    // 螺距可确定（否则报长度不可行）
        double lenPlunge = -1.0;
        double lenRamp = -1.0;
        double lenHelix = -1.0;
        fault = XN_ENTRY_FAULT_BUDGET;
        XN_CHECK_STATUS(XnEntry_LeadLength(&plungeOpts, &tool, 2.5, &lenPlunge, &fault));
        XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
        XN_CHECK_NEAR(lenPlunge, 2.5, 0.0,
                      "插入进刀长度 = depth（逐位不变，容差 0）");
        fault = XN_ENTRY_FAULT_BUDGET;
        XN_CHECK_STATUS(XnEntry_LeadLength(&rampOpts, &tool, 2.5, &lenRamp, &fault));
        XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
        XN_CHECK_NEAR(lenRamp, 2.5 / sin(5.0 / kDegPerRad), 0.0,
                      "斜坡进刀长度 = depth / sin α（逐位不变，容差 0）");
        fault = XN_ENTRY_FAULT_BUDGET;
        XN_CHECK_STATUS(XnEntry_LeadLength(&helixOpts, &tool, 2.0, &lenHelix, &fault));
        XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
        {
            /* 圈数 N = ceil(depth/p) = 2、螺距 p = depth/N = 1、ρ = 1.5·R = 4.5 */
            const double rho = 1.5 * 3.0;
            const double circ = 2.0 * kPi * rho;
            XN_CHECK_NEAR(lenHelix, 2.0 * sqrt(circ * circ + 1.0 * 1.0), 0.0,
                          "螺旋进刀长度 = N·sqrt((2πρ)² + p²)（真实螺旋弧长，逐位不变）");
        }
    }

    /* ── **D-92 缺口⑥（核心判据）**：`DeriveDepth` 与 `Build` 的产出深度**同源** ──
     * 深度口径双轨的原症状：调用方给 `LeadLength` 的 `depth` 与产出侧不一致 ⇒
     * 预估与实际错向。关闭条件 = **同一组 opts/tool 下，`DeriveDepth` 的返回值
     * 必须等于 `Build` **实际产出**的进刀段深度**。
     * 测量法见 `MeasureEntryDepth`（**不依赖实现内部**）。 */
    {
        struct KindCase {
            XnEntryKind kind;      ///< 进刀方式
            double length;         ///< `opts->length`（<= 0 ⇒ 按 lengthFactor·R 自动取）
            double expect;         ///< 预期的轴向深度（mm）
        };
        const KindCase cases[5] = {
            {XN_ENTRY_PLUNGE, 2.0, 2.0},
            {XN_ENTRY_PLUNGE, 0.0, 6.0},                          // 自动长度 = 2.0·R
            {XN_ENTRY_RAMP,   6.0, 6.0 * sin(5.0 / kDegPerRad)},  // 路径长 ⇒ 轴向深度
            {XN_ENTRY_HELIX,  4.0, 4.0},
            {XN_ENTRY_ARC,    2.0, 2.0},
        };
        for (int32_t ci = 0; ci < 5; ++ci) {
            XnEntryOpts o = opts;
            o.kind = cases[ci].kind;
            o.length = cases[ci].length;
            o.stepDown = 0.0;                                  // 名义切深未知 ⇒ 跳过比例校验
            o.maxGrowFactor = 0.0;                             // 不限膨胀预算
            if (o.kind == XN_ENTRY_RAMP) {
                o.rampAngleDeg = 5.0;
            }
            if (o.kind == XN_ENTRY_HELIX) {
                o.helixPitch = 2.0;                            // 螺距可确定
            }
            if (o.kind == XN_ENTRY_ARC) {
                o.arcRadius = 6.0;                             // ρ = 6 ≥ 刀具半径 R = 3
                o.arcAngleDeg = 90.0;
            }
            double depth = -1.0;
            XN_CHECK_STATUS(XnEntry_DeriveDepth(&o, &tool, &depth));
            XN_CHECK_NEAR(depth, cases[ci].expect, 1e-12,
                          "D-92：`DeriveDepth` 的合法值（按进刀方式折算）");
            /* 产出侧：构造进退刀并**实测**进刀段深度 */
            XnToolpath* so = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &so));
            XN_REQUIRE_TRUE(so != nullptr);
            fault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS(XnEntry_Build(&o, &tool, in, so, &fault));
            XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
            double measured = -1.0;
            XN_CHECK_TRUE(MeasureEntryDepth(so, &measured));
            XN_CHECK_NEAR(measured, depth, 1e-12,
                          "D-92 核心：`DeriveDepth` == `Build` 的实际产出深度（同源）");
            XN_NOTE("D-92 同源实测：kind = %d、length = %.17g ⇒ DeriveDepth = %.17g"
                    "（0x%016llx）；Build 产出深度 = %.17g（0x%016llx）",
                    static_cast<int32_t>(o.kind), o.length, depth, DoubleBits(depth),
                    measured, DoubleBits(measured));
        }
    }

    /* ── 确定性：同一输入两次构造 ⇒ 产出**逐字节相同** ─────────────────── */
    XN_CHECK_TRUE(SameStream(out1, out2));

    /* ── 输入只读：构造后输入流逐条不变 ───────────────────────────────── */
    XN_CHECK_EQ(XnToolpath_Count(in), 3);
    XN_CHECK_EQ(MoveAt(in, 0).kind, XN_MOVE_RAPID);
    XN_CHECK_EQ(MoveAt(in, 1).kind, XN_MOVE_FEED);
    XN_CHECK_EQ(MoveAt(in, 2).kind, XN_MOVE_FEED);
    XN_CHECK_NEAR(MoveAt(in, 1).pt.x, 10.0, 0.0, "输入流未被改写（X）");
    XN_CHECK_NEAR(MoveAt(in, 2).pt.x, 20.0, 0.0, "输入流未被改写（X）");
    XN_CHECK_TRUE(SameStream(in, copy));

    /* ── 输出流必须为空流，且不得与输入同指针 ─────────────────────────── */
    XN_CHECK_STATUS_EQ(XnEntry_Build(&ramp, &tool, in, in, &fault), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnEntry_Build(&ramp, &tool, in, out1, &fault), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnEntry_Build(&ramp, nullptr, in, out1, &fault), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnEntry_Build(&ramp, &tool, nullptr, out1, &fault), XN_BAD_PARAM);

    /* ── 膨胀预算：超预算 ⇒ 报溢出（**不静默裁剪产出**）───────────────── */
    XnEntryOpts budget = ramp;
    budget.maxGrowFactor = 1.5;                      // 3 条输入 ⇒ 上限 4.5 条
    XnToolpath* tight = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tight));
    XN_REQUIRE_TRUE(tight != nullptr);
    fault = XN_ENTRY_FAULT_BUDGET;
    XN_CHECK_STATUS_EQ(XnEntry_Build(&budget, &tool, in, tight, &fault), XN_OVERFLOW);

    /* ── D-94 第三类浮点入参（结构体指针承载）· `Build` ───────────────────
     * 修复前实测：`opts` 的任一浮点字段非有限 ⇒ `Build` 返回**成功码 `XN_OK`**
     * 且产出流**被写入**（非有限值进入 IR）⇒ 成功码 + 坏刀路。
     * 修复后：一律 `XN_BAD_PARAM`，且输出流**仍为空流**（任何落笔之前拒绝）。 */
    {
        double XnEntryOpts::* kFields[] = {
            &XnEntryOpts::length, &XnEntryOpts::lengthFactor,
            &XnEntryOpts::rampAngleDeg, &XnEntryOpts::helixFactor,
            &XnEntryOpts::helixPitch, &XnEntryOpts::stepDown,
            &XnEntryOpts::arcAngleDeg, &XnEntryOpts::arcRadius,
            &XnEntryOpts::maxAxisTiltDeg, &XnEntryOpts::maxGrowFactor,
        };
        const int kCount = static_cast<int>(sizeof(kFields) / sizeof(kFields[0]));
        for (int f = 0; f < kCount; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnEntryOpts bad = ramp;
                bad.*(kFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                fault = XN_ENTRY_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnEntry_Build(&bad, &tool, in, out, &fault),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
                XN_CHECK_EQ(XnToolpath_Count(in), 3);
            }
        }
        /* 嵌套向量 `entryDir` 的三分量同样须有限。 */
        for (int c = 0; c < 3; ++c) {
            for (int b = 0; b < 3; ++b) {
                XnEntryOpts bad = ramp;
                double* p = (c == 0) ? &bad.entryDir.x
                           : (c == 1) ? &bad.entryDir.y : &bad.entryDir.z;
                *p = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                fault = XN_ENTRY_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnEntry_Build(&bad, &tool, in, out, &fault),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
            }
        }
    }

    /* ── D-94 第三类浮点入参 · 刀具侧（`XnTool`）——`Build` ──────────────────
     * 修复前实测：`tool` 的**被读取**的浮点字段非有限 ⇒ `Build` 返回**成功码
     * `XN_OK`** 且产出流**被写入**（坏半径进 IR：圆弧进刀的弧半径约束被静默
     * 架空 / 斜坡角上限判据被静默跳过）⇒ 成功码 + 坏刀路。
     * 修复后：一律 `XN_BAD_PARAM`，且输出流**仍为空流**（任何落笔之前拒绝）、
     * 输入流未被改写。守卫范围按**本入口实际读取的字段**划分（`maxFz` 属斜坡
     * 域 ⇒ 读；其余 10 个 `double` 本层不读 ⇒ 不拒 ⇒ 显式断言"不误拒"）。 */
    {
        double XnTool::* kToolFields[] = {
            &XnTool::dia, &XnTool::cornerR, &XnTool::wearR,        // 半径域 ⇒ 拒
            &XnTool::maxFz,                                          // 斜坡域 ⇒ 拒
            &XnTool::fluteLen, &XnTool::fluteZ, &XnTool::shankDia,
            &XnTool::fluteToHolder, &XnTool::fluteRake, &XnTool::fluteHelix,
            &XnTool::maxVc, &XnTool::maxAe, &XnTool::maxAp,
            &XnTool::balance,                                         // 本层不读 ⇒ 不拒
        };
        const int kToolCount = static_cast<int>(sizeof(kToolFields) / sizeof(kToolFields[0]));
        for (int f = 0; f < kToolCount; ++f) {
            const bool toolReads = (f < 4);   // dia / cornerR / wearR / maxFz
            for (int b = 0; b < 3; ++b) {
                XnTool badTool = tool;
                badTool.*(kToolFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                fault = XN_ENTRY_FAULT_BUDGET;
                if (toolReads) {
                    XN_CHECK_STATUS_EQ(XnEntry_Build(&ramp, &badTool, in, out, &fault),
                                       XN_BAD_PARAM);
                    XN_CHECK_EQ(XnToolpath_Count(out), 0);   // 任何落笔之前拒绝
                } else {
                    XN_CHECK_STATUS(XnEntry_Build(&ramp, &badTool, in, out, &fault));
                    XN_CHECK_TRUE(XnToolpath_Count(out) > 0);  // 不误拒：照常产出
                }
                XN_CHECK_EQ(XnToolpath_Count(in), 3);       // 输入流未被改写
            }
        }
    }

    /* ── D-94 第三类浮点入参 · 角点族（圆角域 / 限速域**分开**）─────────────
     * `XnCornerOpts` 的 8 个 double 分属**两个域**：`XnCorner_Apply` 只读**圆角域**
     * （`radius` / `radiusFactor` / `maxTurnDeg` / `minSegRatio` /
     * `maxGrowFactor`），`XnCorner_LimitSpeed` 只读**限速域**（`accelMax` /
     * `jerkMax` / `feedMinRatio` / `maxTurnDeg`）⇒ 两域互不引用 ⇒ 校验**按入口
     * 实际读取的子集**做（跨域校验就是**过度校验** ⇒ 误拒合法调用）。
     * `XnTool` 侧只读 `sToolRadius` 读的三个（`dia` / `cornerR` / `wearR`）⇒
     * 其余 11 个 double 本层**不读** ⇒ 不拒。
     * 修复前实测（pristine 树探针）：`maxTurnDeg` 非有限 ⇒ 拐角**永不被识别**
     * ⇒ 圆角过渡**静默不发生**（产出 = 输入的逐位副本，仍返回 `XN_OK`）；
     * `accelMax` 非有限 ⇒ **尖角向心加速度限速整条消失** ⇒ 尖角按名义进给
     * 100 mm/min 走（安全值 77.4597 mm/min）仍返回 `XN_OK` ⇒ **尖角超速**。
     * **守卫与模式无关**：守卫在模式分支**之前** ⇒ `XN_CORNER_NONE` 与
     * `XN_CORNER_ROUND` 两种模式的拒绝行为一致（故本段用默认的 `NONE` 模式
     * 断言**合法路径**——该路径是输入流的逐位副本，与 `Corner.cpp` 文件头缺口
     * ⑨ 登记的"度→弧度因子笔误"无关 ⇒ 本断言不依赖该缺陷是否已修）。 */
    {
        XnCornerOpts co;
        memset(&co, 0, sizeof(co));
        XN_CHECK_STATUS(XnCorner_Default(&co));
        co.radius = 3.0;                            // 显式圆角半径（> 0 ⇒ ρ = 3）
        co.accelMax = 2000.0;                       // 限速域：使能向心加速度约束
        co.feedMinRatio = 0.2;                      // 无圆角处的最小进给占比

        XnArena* carena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&carena, nullptr));
        XN_REQUIRE_TRUE(carena != nullptr);
        XnToolpath* cin = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(carena, &cin));
        XN_REQUIRE_TRUE(cin != nullptr);
        /* 一个 90° 拐角（XY 平面内 ⇒ 可由 `XN_ARC_XY` 表达）*/
        XnMove k0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0);
        XnMove k1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
        XnMove k2 = MakeMove(XN_MOVE_FEED, 10.0, 10.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(cin, &k0));
        XN_CHECK_STATUS(XnToolpath_Push(cin, &k1));
        XN_CHECK_STATUS(XnToolpath_Push(cin, &k2));
        XN_CHECK_EQ(XnToolpath_Count(cin), 3);

        const XnTool ctool = MakeFlatTool(6.0);     // R = 3mm

        /* 基准（合法入参）：`XN_CORNER_NONE` ⇒ 输入流的**逐位副本**（3 条）*/
        XnToolpath* cref = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(carena, &cref));
        XN_REQUIRE_TRUE(cref != nullptr);
        XnCornerFault cfault = XN_CORNER_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnCorner_Apply(&co, &ctool, cin, cref, &cfault), XN_OK);
        XN_CHECK_EQ(cfault, XN_CORNER_FAULT_NONE);
        XN_CHECK_EQ(XnToolpath_Count(cref), 3);
        XN_CHECK_EQ(MoveAt(cref, 0).kind, XN_MOVE_RAPID);
        XN_CHECK_EQ(MoveAt(cref, 1).kind, XN_MOVE_FEED);
        XN_CHECK_EQ(MoveAt(cref, 2).kind, XN_MOVE_FEED);
        XN_CHECK_TRUE(SameStream(cin, cref));       // 合法入参 ⇒ 产出逐字节相同

        /* 基准（合法入参）：限速把尖角进给从 100 限到 20（0.2 × 名义进给）*/
        XnToolpath* lref = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(carena, &lref));
        XN_REQUIRE_TRUE(lref != nullptr);
        cfault = XN_CORNER_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&co, &ctool, cin, lref, &cfault), XN_OK);
        XN_CHECK_EQ(cfault, XN_CORNER_FAULT_NONE);
        XN_CHECK_EQ(XnToolpath_Count(lref), 3);
        XN_CHECK_NEAR(MoveAt(lref, 1).feed, 20.0, 0.0, "尖角进给被限速");
        XN_CHECK_NEAR(MoveAt(lref, 2).feed, 20.0, 0.0, "尖角进给被限速");

        /* 确定性：同一输入两次圆角过渡 ⇒ 产出**逐字节相同** */
        XnToolpath* cref2 = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(carena, &cref2));
        XN_REQUIRE_TRUE(cref2 != nullptr);
        XN_CHECK_STATUS_EQ(XnCorner_Apply(&co, &ctool, cin, cref2, nullptr), XN_OK);
        XN_CHECK_TRUE(SameStream(cref, cref2));

        /* `XnCornerOpts` 的 8 个 double：按**入口实际读取的子集**判 */
        double XnCornerOpts::* kOptFields[] = {
            &XnCornerOpts::radius, &XnCornerOpts::radiusFactor,
            &XnCornerOpts::maxTurnDeg, &XnCornerOpts::minSegRatio,
            &XnCornerOpts::maxGrowFactor, &XnCornerOpts::accelMax,
            &XnCornerOpts::jerkMax, &XnCornerOpts::feedMinRatio,
        };
        const int kOptCount = static_cast<int>(sizeof(kOptFields) / sizeof(kOptFields[0]));
        for (int f = 0; f < kOptCount; ++f) {
            /* 该字段属**圆角域**（`Apply` 读）？*/
            const bool applyReads = (f < 5);
            /* 该字段属**限速域**（`LimitSpeed` 读）？*/
            const bool limitReads = (f == 2 || f >= 5);
            for (int b = 0; b < 3; ++b) {
                XnCornerOpts bad = co;
                bad.*(kOptFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(carena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                cfault = XN_CORNER_FAULT_BUDGET;
                if (applyReads) {
                    XN_CHECK_STATUS_EQ(XnCorner_Apply(&bad, &ctool, cin, out, &cfault),
                                       XN_BAD_PARAM);
                    XN_CHECK_EQ(XnToolpath_Count(out), 0);   // 任何落笔之前拒绝
                    XN_CHECK_EQ(cfault, XN_CORNER_FAULT_NONE);
                } else {
                    XN_CHECK_STATUS_EQ(XnCorner_Apply(&bad, &ctool, cin, out, &cfault),
                                       XN_OK);
                }
                XnToolpath* out2 = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(carena, &out2));
                XN_REQUIRE_TRUE(out2 != nullptr);
                cfault = XN_CORNER_FAULT_BUDGET;
                if (limitReads) {
                    XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&bad, &ctool, cin, out2,
                                                            &cfault), XN_BAD_PARAM);
                    XN_CHECK_EQ(XnToolpath_Count(out2), 0);  // 任何落笔之前拒绝
                    XN_CHECK_EQ(cfault, XN_CORNER_FAULT_NONE);
                } else {
                    XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&bad, &ctool, cin, out2,
                                                            &cfault), XN_OK);
                }
                XN_CHECK_EQ(XnToolpath_Count(cin), 3);       // 输入流未被改写
            }
        }

        /* `XnTool` 的 14 个 double：只校验 `sToolRadius` 读的三个
         * （`dia` / `cornerR` / `wearR`）⇒ 其余 11 个本层不读 ⇒ 不拒。 */
        double XnTool::* kToolFields[] = {
            &XnTool::dia, &XnTool::cornerR, &XnTool::wearR,        // 读 ⇒ 拒
            &XnTool::fluteLen, &XnTool::fluteZ, &XnTool::shankDia,
            &XnTool::fluteToHolder, &XnTool::fluteRake, &XnTool::fluteHelix,
            &XnTool::maxVc, &XnTool::maxFz, &XnTool::maxAe,
            &XnTool::maxAp, &XnTool::balance,                       // 不读 ⇒ 不拒
        };
        const int kToolCount = static_cast<int>(sizeof(kToolFields) / sizeof(kToolFields[0]));
        for (int f = 0; f < kToolCount; ++f) {
            const bool toolReads = (f < 3);
            for (int b = 0; b < 3; ++b) {
                XnTool badTool = ctool;
                badTool.*(kToolFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(carena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                cfault = XN_CORNER_FAULT_BUDGET;
                if (toolReads) {
                    XN_CHECK_STATUS_EQ(XnCorner_Apply(&co, &badTool, cin, out, &cfault),
                                       XN_BAD_PARAM);
                    XN_CHECK_EQ(XnToolpath_Count(out), 0);
                } else {
                    XN_CHECK_STATUS_EQ(XnCorner_Apply(&co, &badTool, cin, out, &cfault),
                                       XN_OK);
                }
                XnToolpath* out2 = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(carena, &out2));
                XN_REQUIRE_TRUE(out2 != nullptr);
                cfault = XN_CORNER_FAULT_BUDGET;
                if (toolReads) {
                    XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&co, &badTool, cin, out2,
                                                            &cfault), XN_BAD_PARAM);
                    XN_CHECK_EQ(XnToolpath_Count(out2), 0);
                } else {
                    XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&co, &badTool, cin, out2,
                                                            &cfault), XN_OK);
                }
            }
        }
        /* ── W210：刀具几何枚举的值域守卫 ──
         * `tool->geom` 是**公共结构 `XnTool` 的字段**、宿主**可写**（刀具由
         * **调用方**给出）⇒ 域外取值**一读即 UB**（D-109 ③）⇒ 入口必须
         * **按位取值**并判域。**注入手法**：**按位**写 99 / -1（**不写**
         * `= 99`——把越界整数转成枚举**本身就是第二处 UB**）⇒ 域外 ⇒
         * `XN_BAD_PARAM` + 产出流**仍为空流**（未落笔）。
         * ⚠️ `*fault` 由入口开头的固定落笔写入（既有契约："本入口总是写入
         * fault"）⇒ 失败路径上 `fault` 的取值与既有的浮点守卫失败路径**一致**。 */
        {
            const int32_t kOutOfRange[2] = { 99, -1 };    // 不在 XnToolGeom 值域内
            for (int oi = 0; oi < 2; ++oi) {
                XnTool badTool = ctool;
                memcpy(&badTool.geom, &kOutOfRange[oi], sizeof(kOutOfRange[oi]));
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                cfault = XN_CORNER_FAULT_BUDGET;
                const XnStatus st = XnCorner_Apply(&co, &badTool, cin, out, &cfault);
                XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);    // 任何落笔之前拒绝
                XN_CHECK_EQ(cfault, XN_CORNER_FAULT_NONE);
                XN_NOTE("W210 XnCorner_Apply：tool->geom 域外(%d) ⇒ rc=%d"
                        "（XN_BAD_PARAM=%d）；产出流条数=%d（未落笔）",
                        kOutOfRange[oi], static_cast<int>(st),
                        static_cast<int>(XN_BAD_PARAM),
                        static_cast<int>(XnToolpath_Count(out)));
            }
        }
        /* 守卫**与模式无关**：在 `XN_CORNER_ROUND` 模式下同样拒（守卫位于模式
         * 分支**之前**）⇒ 本段只钉"拒绝"，**不**钉 ROUND 模式的**合法**产出
         * （那属 `Corner.cpp` 文件头缺口 ⑨ 登记的"度→弧度因子笔误"，另行修）。 */
        {
            XnCornerOpts round = co;
            round.mode = XN_CORNER_ROUND;
            for (int b = 0; b < 3; ++b) {
                XnCornerOpts bad = round;
                bad.radius = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(carena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                cfault = XN_CORNER_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnCorner_Apply(&bad, &ctool, cin, out, &cfault),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
            }
        }
        XnArena_Destroy(carena);
    }

    /* ── W61 几何回归：`XN_CORNER_ROUND` 的圆弧几何（**首次端到端验证**）──────
     * 修 `Corner.cpp` 的度→弧度因子之前，本模式**产不出任何圆弧**（写入端
     * D-56 以 `XN_MATH_DEGENERATE` 拒）⇒ 其几何**从未被端到端验证过**（这正是
     * 它能一直坏着没人发现的原因）。本段把《08 篇》§4.1 的圆角几何逐条钉住
     * （90° 拐角、ρ = 3 mm、R = 3 mm 平底刀）：
     *   ① 圆弧半径 == `radius`；
     *   ② 两端点是两条边的**切点**（落在边所在直线上，且半径向量 ⊥ 边方向）；
     *   ③ 圆心 == 两条边**偏移线**的交点（到两边的垂距均 == ρ，且落在角平分
     *      方向上 ⇒ 是"转向那一侧"的偏移线交点）；
     *   ④ 圆弧**张角** == 拐角转角（90°）；
     *   ⑤ Move 链 == **LINE → ARC → LINE**（ARC 的 `arcSense` / `arcPlane` /
     *      `radius` 正确）；
     *   ⑥ 写端 **D-56** 校验（起/终点到圆心距离 == 半径）通过。
     * 几何自洽判据的容差取 **1e-9**（远严于写端 D-56 的 1e-4 相对容差）。 */
    {
        XnCornerOpts ro;
        memset(&ro, 0, sizeof(ro));
        XN_CHECK_STATUS(XnCorner_Default(&ro));
        ro.mode = XN_CORNER_ROUND;                   // 显式开启圆角过渡
        ro.radius = 3.0;                             // ρ = 3 mm
        ro.maxTurnDeg = 30.0;                        // 90° > 30° ⇒ 判为拐角
        ro.minSegRatio = 0.5;                        // 切距 3 ≤ 10·0.5 ⇒ 装得下
        ro.maxGrowFactor = 1.5;                      // 3 条输入 ⇒ 上限 4.5 条产出
        ro.allowFallback = 0;                        // 退化即失败（不降级）

        XnArena* rarena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&rarena, nullptr));
        XN_REQUIRE_TRUE(rarena != nullptr);
        XnToolpath* rin = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(rarena, &rin));
        XN_REQUIRE_TRUE(rin != nullptr);
        XnMove r0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0);
        XnMove r1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
        XnMove r2 = MakeMove(XN_MOVE_FEED, 10.0, 10.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(rin, &r0));
        XN_CHECK_STATUS(XnToolpath_Push(rin, &r1));
        XN_CHECK_STATUS(XnToolpath_Push(rin, &r2));

        const XnTool rtool = MakeFlatTool(6.0);      // R = 3 mm
        XnToolpath* rout = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(rarena, &rout));
        XN_REQUIRE_TRUE(rout != nullptr);
        XnCornerFault rfault = XN_CORNER_FAULT_BUDGET;
        /* 修前此处返回 `XN_MATH_DEGENERATE`（65540）且产出流只到第 2 条 */
        XN_CHECK_STATUS_EQ(XnCorner_Apply(&ro, &rtool, rin, rout, &rfault), XN_OK);
        XN_CHECK_EQ(rfault, XN_CORNER_FAULT_NONE);

        /* ⑤ Move 链 == LINE → ARC → LINE（前置的 RAPID 仍在） */
        XN_CHECK_EQ(XnToolpath_Count(rout), 4);
        XN_CHECK_EQ(MoveAt(rout, 0).kind, XN_MOVE_RAPID);
        XN_CHECK_EQ(MoveAt(rout, 1).kind, XN_MOVE_FEED);   // LINE：到切点 T1
        XN_CHECK_EQ(MoveAt(rout, 2).kind, XN_MOVE_ARC);    // ARC：T1 → T2
        XN_CHECK_EQ(MoveAt(rout, 3).kind, XN_MOVE_FEED);   // LINE：到原路径下一终点

        const XnMove mLine1 = MoveAt(rout, 1);
        const XnMove mArc = MoveAt(rout, 2);
        const XnMove mLine2 = MoveAt(rout, 3);
        const XnVec3 t1 = mLine1.pt;                  // 切点 T1
        const XnVec3 t2 = mArc.pt;                   // 切点 T2
        const XnVec3 c = mArc.center;                // 圆心 O
        const XnVec3 p = XnVec3{10.0, 0.0, 0.0};     // 拐角 P
        const XnVec3 dIn = XnVec3{1.0, 0.0, 0.0};    // 入段方向
        const XnVec3 dOut = XnVec3{0.0, 1.0, 0.0};   // 出段方向

        /* ① 圆弧半径 == ρ（IR 字段） */
        XN_CHECK_NEAR(mArc.radius, 3.0, 1e-9, "① 圆弧半径 = ρ");

        /* ⑤ ARC 的旋向 / 平面：d_in(+X) → d_out(+Y) = 逆时针（G03）；XY 面 */
        XN_CHECK_EQ(mArc.arcPlane, XN_ARC_XY);
        XN_CHECK_EQ(mArc.arcSense, XN_ARC_CCW);
        XN_CHECK_EQ(mArc.arcFull, 0);

        /* ⑥ 写端 D-56：起 / 终点到圆心的距离 == 半径（能被 Push 接受即已过） */
        XN_CHECK_NEAR(VecDist(t1, c), mArc.radius, 1e-9, "⑥ D-56：|T1 − O| = ρ");
        XN_CHECK_NEAR(VecDist(t2, c), mArc.radius, 1e-9, "⑥ D-56：|T2 − O| = ρ");

        /* ② 切点：端点在两条边所在直线上，且半径向量 ⊥ 边方向（⇒ 相切） */
        XN_CHECK_NEAR(VecLen(VecCross(XnVec3{t1.x - p.x, t1.y - p.y, t1.z - p.z}, dIn)),
                      0.0, 1e-9, "② T1 落在入边所在直线上");
        XN_CHECK_NEAR(VecLen(VecCross(XnVec3{t2.x - p.x, t2.y - p.y, t2.z - p.z}, dOut)),
                      0.0, 1e-9, "② T2 落在出边所在直线上");
        XN_CHECK_NEAR(fabs((t1.x - c.x) * dIn.x + (t1.y - c.y) * dIn.y +
                           (t1.z - c.z) * dIn.z),
                      0.0, 1e-9, "② T1 处半径向量 ⊥ 入边方向（相切）");
        XN_CHECK_NEAR(fabs((t2.x - c.x) * dOut.x + (t2.y - c.y) * dOut.y +
                           (t2.z - c.z) * dOut.z),
                      0.0, 1e-9, "② T2 处半径向量 ⊥ 出边方向（相切）");

        /* ③ 圆心 == 两条边偏移线的交点：到两边的垂距均 == ρ，且在角平分方向上 */
        XN_CHECK_NEAR(VecLineDist(c, p, dIn), mArc.radius, 1e-9,
                      "③ 圆心到入边的垂距 = ρ（落在入边偏移线上）");
        XN_CHECK_NEAR(VecLineDist(c, p, dOut), mArc.radius, 1e-9,
                      "③ 圆心到出边的垂距 = ρ（落在出边偏移线上）");
        XN_CHECK_NEAR(VecLen(VecCross(XnVec3{c.x - p.x, c.y - p.y, c.z - p.z},
                                      XnVec3{dOut.x - dIn.x, dOut.y - dIn.y,
                                             dOut.z - dIn.z})),
                      0.0, 1e-9, "③ 圆心落在转角角平分方向上（偏移线的正确一侧）");

        /* ④ 圆弧张角 == 拐角转角（90°） */
        const XnVec3 u1 = {t1.x - c.x, t1.y - c.y, t1.z - c.z};
        const XnVec3 u2 = {t2.x - c.x, t2.y - c.y, t2.z - c.z};
        const XnVec3 cr = VecCross(u1, u2);
        const double sweepDeg = atan2(VecLen(cr),
                                      u1.x * u2.x + u1.y * u2.y + u1.z * u2.z) * kDegPerRad;
        XN_CHECK_NEAR(sweepDeg, 90.0, 1e-9, "④ 圆弧张角 = 拐角转角");

        /* 90° 拐角的解析值：T1 = P − ρ·tan45°·dIn、T2 = P + ρ·tan45°·dOut、
           O = P + (ρ/cos45°)·normalize(dOut − dIn) */
        XN_CHECK_NEAR(t1.x, 7.0, 1e-9, "T1.x = P.x − ρ");
        XN_CHECK_NEAR(t1.y, 0.0, 1e-9, "T1.y = P.y");
        XN_CHECK_NEAR(t1.z, 0.0, 1e-9, "T1.z = P.z");
        XN_CHECK_NEAR(t2.x, 10.0, 1e-9, "T2.x = P.x");
        XN_CHECK_NEAR(t2.y, 3.0, 1e-9, "T2.y = P.y + ρ");
        XN_CHECK_NEAR(t2.z, 0.0, 1e-9, "T2.z = P.z");
        XN_CHECK_NEAR(c.x, 7.0, 1e-9, "O.x = P.x − ρ");
        XN_CHECK_NEAR(c.y, 3.0, 1e-9, "O.y = P.y + ρ");
        XN_CHECK_NEAR(c.z, 0.0, 1e-9, "O.z = P.z");

        /* 第三段仍是原路径的下一段（终点 = P_{i+1}），不新增零长 Move */
        XN_CHECK_NEAR(mLine2.pt.x, 10.0, 1e-12, "第三段终点 = P_{i+1}.x");
        XN_CHECK_NEAR(mLine2.pt.y, 10.0, 1e-12, "第三段终点 = P_{i+1}.y");
        XN_CHECK_EQ(XnToolpath_Count(rin), 3);        // 输入流未被改写
        XnArena_Destroy(rarena);
    }

    /* ── W194（D-c）：`ARC_MORPH` **不得**抹掉拐角（限速 + 圆角**两个现场**）────
     *
     * 契约：`XN_MOVE_ARC_MORPH` **只动 axis 不动 pt** ⇒ 它是**刀轴节点**、**不是
     *       路径顶点** ⇒ 它**既不产生**拐角、**也不抹掉**拐角。修前本层**按索引**
     *       取邻段（`v−1 / v / v+1`）⇒ morph 占了一个路径点 ⇒ 该段**长度恒 0**
     *       ⇒ 方向退化 ⇒ 该拐角被判「不是拐角」⇒ **既不限速、也不生成圆角**。
     * 修法（选项 ④）：**按 kind 跳 `ARC_MORPH` 为主 ＋ 零长段兜底**（兜底**只在
     *       跨越过 morph 时**启用 ⇒ 不含 morph 的刀路**逐位不变**）。
     *
     * ① 拐角进给**恢复**：含 morph 的刀路，其拐角进给必须与**不含 morph** 的
     *    同款刀路**一致**（修前：1000 ⇒ 限速整条消失）。
     * ② 圆角**恢复生成**：`XN_CORNER_ROUND` 的输出必须含 `XN_MOVE_ARC`（修前
     *    **无圆弧**）；且**锚在拐角上的 morph 随拐角搬到弧终点**（保持路径连续
     *    ＋「只动 axis 不动 pt」——morph 的 `pt` 须与**前一条** Move 逐位相同，
     *    而前一条是弧 ⇒ 弧的 `pt` = T2）。
     * ③ **不含 morph 的刀路逐位不变**（回归护栏：钉住解析值）。
     * ④ morph 在拐角**之前**时，行为**不变**（修前就正常 ⇒ 不得被改坏）。 */
    {
        XnCornerOpts mo;
        memset(&mo, 0, sizeof(mo));
        XN_CHECK_STATUS(XnCorner_Default(&mo));
        mo.mode = XN_CORNER_ROUND;
        mo.radius = 2.0;                             // ρ = 2 mm
        mo.maxTurnDeg = 30.0;                        // 90° > 30° ⇒ 判为拐角
        mo.minSegRatio = 0.5;                        // 切距 2 ≤ 10·0.5 ⇒ 装得下
        mo.maxGrowFactor = 1.5;
        mo.allowFallback = 0;                        // 退化即失败（不降级）
        mo.accelMax = 1000.0;                        // 拐角上限 = sqrt(1000·2)
        mo.feedMinRatio = 0.2;
        const XnTool mtool = MakeFlatTool(4.0);      // R = 2 mm
        const double kCornerAllow = 44.721359549995796;   // sqrt(1000 · 2)

        /* 两条刀路：**只差一条 morph**（morph 的 `pt` == 锚点 ⇒ 合规） */
        XnToolpath* plain = nullptr;
        XnToolpath* withMorph = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &plain));
        XN_CHECK_STATUS(XnToolpath_Create(arena, &withMorph));
        XN_REQUIRE_TRUE(plain != nullptr);
        XN_REQUIRE_TRUE(withMorph != nullptr);
        XnMove p0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
        XnMove p1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 1000.0);
        XnMove p2 = MakeMove(XN_MOVE_FEED, 10.0, 10.0, 0.0, 1000.0);
        XnMove pm = MakeMove(XN_MOVE_ARC_MORPH, 10.0, 0.0, 0.0, 1000.0);
        XN_CHECK_STATUS(XnToolpath_Push(plain, &p0));
        XN_CHECK_STATUS(XnToolpath_Push(plain, &p1));
        XN_CHECK_STATUS(XnToolpath_Push(plain, &p2));
        XN_CHECK_STATUS(XnToolpath_Push(withMorph, &p0));
        XN_CHECK_STATUS(XnToolpath_Push(withMorph, &p1));
        XN_CHECK_STATUS(XnToolpath_Push(withMorph, &pm));   // 锚在拐角点上
        XN_CHECK_STATUS(XnToolpath_Push(withMorph, &p2));

        /* ① 限速：拐角进给**恢复**（与不含 morph 的同款刀路一致） */
        XnToolpath* lplain = nullptr;
        XnToolpath* lmorph = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &lplain));
        XN_CHECK_STATUS(XnToolpath_Create(arena, &lmorph));
        XN_REQUIRE_TRUE(lplain != nullptr);
        XN_REQUIRE_TRUE(lmorph != nullptr);
        XnCornerFault mfault = XN_CORNER_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&mo, &mtool, plain, lplain, &mfault), XN_OK);
        XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&mo, &mtool, withMorph, lmorph, &mfault), XN_OK);
        XN_CHECK_NEAR(MoveAt(lplain, 1).feed, kCornerAllow, 1e-12,
                      "无 morph：拐角进给被限速（向心加速度上限）");
        XN_CHECK_NEAR(MoveAt(lmorph, 1).feed, kCornerAllow, 1e-12,
                      "含 morph：拐角进给**恢复**限速（修前为 1000）");
        XN_CHECK_NEAR(MoveAt(lmorph, 2).feed, kCornerAllow, 1e-12,
                      "含 morph：morph 的进给随前向传播链限速");
        XN_CHECK_NEAR(MoveAt(lmorph, 3).feed, kCornerAllow, 1e-12,
                      "含 morph：拐角之后的进给随链限速（修前为 1000）");

        /* ② 圆角**恢复生成** ＋ morph 随拐角搬家 */
        XnToolpath* rplain = nullptr;
        XnToolpath* rmorph = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &rplain));
        XN_CHECK_STATUS(XnToolpath_Create(arena, &rmorph));
        XN_REQUIRE_TRUE(rplain != nullptr);
        XN_REQUIRE_TRUE(rmorph != nullptr);
        mfault = XN_CORNER_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnCorner_Apply(&mo, &mtool, plain, rplain, &mfault), XN_OK);
        XN_CHECK_STATUS_EQ(XnCorner_Apply(&mo, &mtool, withMorph, rmorph, &mfault), XN_OK);
        XN_CHECK_EQ(XnToolpath_Count(rplain), 4);       // FEED, FEED(T1), ARC(T2), FEED
        XN_CHECK_EQ(MoveAt(rplain, 2).kind, XN_MOVE_ARC);
        XN_CHECK_EQ(XnToolpath_Count(rmorph), 5);       // + ARC_MORPH（随拐角搬家）
        XN_CHECK_EQ(MoveAt(rmorph, 2).kind, XN_MOVE_ARC);
        XN_CHECK_EQ(MoveAt(rmorph, 3).kind, XN_MOVE_ARC_MORPH);
        XN_CHECK_NEAR(MoveAt(rmorph, 3).pt.x, 10.0, 1e-12, "morph 随拐角搬到弧终点 T2.x");
        XN_CHECK_NEAR(MoveAt(rmorph, 3).pt.y, 2.0, 1e-12, "morph 随拐角搬到弧终点 T2.y");
        XN_CHECK_NEAR(MoveAt(rmorph, 3).pt.z, 0.0, 1e-12, "morph 随拐角搬到弧终点 T2.z");
        /* 路径连续：morph 的 `pt` 与**前一条**（弧）的 `pt` 逐位相同 */
        XN_CHECK_TRUE(MoveAt(rmorph, 3).pt.x == MoveAt(rmorph, 2).pt.x &&
                      MoveAt(rmorph, 3).pt.y == MoveAt(rmorph, 2).pt.y &&
                      MoveAt(rmorph, 3).pt.z == MoveAt(rmorph, 2).pt.z);

        /* ③ **不含 morph 的刀路逐位不变**（回归护栏：钉住解析值）
         *    容差 1e-12：**ρ·tan(45°)** 的浮点余项（2·0.9999999999999999 =
         *    1.9999999999999998 ⇒ 切点 T2.y 差 2.22e-16），非几何偏差。 */
        XN_CHECK_NEAR(MoveAt(rplain, 1).pt.x, 8.0, 1e-12, "无 morph：切点 T1.x = P.x − ρ");
        XN_CHECK_NEAR(MoveAt(rplain, 1).pt.y, 0.0, 1e-12, "无 morph：切点 T1.y = P.y");
        XN_CHECK_NEAR(MoveAt(rplain, 2).pt.x, 10.0, 1e-12, "无 morph：切点 T2.x = P.x");
        XN_CHECK_NEAR(MoveAt(rplain, 2).pt.y, 2.0, 1e-12, "无 morph：切点 T2.y = P.y + ρ");
        XN_CHECK_NEAR(MoveAt(rplain, 2).radius, 2.0, 0.0, "无 morph：圆弧半径 = ρ");
        XN_CHECK_EQ(MoveAt(rplain, 2).arcPlane, XN_ARC_XY);

        /* ④ morph 在拐角**之前** ⇒ 行为**不变**（限速照常、圆角照常生成） */
        {
            XnToolpath* before = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &before));
            XN_REQUIRE_TRUE(before != nullptr);
            XnMove b0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 1000.0);
            XnMove bm = MakeMove(XN_MOVE_ARC_MORPH, 0.0, 0.0, 0.0, 1000.0);
            XN_CHECK_STATUS(XnToolpath_Push(before, &b0));
            XN_CHECK_STATUS(XnToolpath_Push(before, &bm));
            XN_CHECK_STATUS(XnToolpath_Push(before, &p1));
            XN_CHECK_STATUS(XnToolpath_Push(before, &p2));
            XnToolpath* lbefore = nullptr;
            XnToolpath* rbefore = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &lbefore));
            XN_CHECK_STATUS(XnToolpath_Create(arena, &rbefore));
            XN_REQUIRE_TRUE(lbefore != nullptr);
            XN_REQUIRE_TRUE(rbefore != nullptr);
            mfault = XN_CORNER_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&mo, &mtool, before, lbefore, &mfault), XN_OK);
            XN_CHECK_STATUS_EQ(XnCorner_Apply(&mo, &mtool, before, rbefore, &mfault), XN_OK);
            XN_CHECK_NEAR(MoveAt(lbefore, 2).feed, kCornerAllow, 1e-12,
                          "morph 在拐角之前：拐角进给照常被限速（行为不变）");
            XN_CHECK_NEAR(MoveAt(lbefore, 3).feed, kCornerAllow, 1e-12,
                          "morph 在拐角之前：拐角之后的进给照常被限速");
            XN_CHECK_EQ(XnToolpath_Count(rbefore), 5);   // FEED, MORPH, FEED(T1), ARC, FEED
            XN_CHECK_EQ(MoveAt(rbefore, 3).kind, XN_MOVE_ARC);
            XN_CHECK_NEAR(MoveAt(rbefore, 1).pt.x, 0.0, 0.0,
                          "morph 在拐角之前：morph 原地不动（不搬家）");
        }
        XN_NOTE("W194 D-c: morph no longer eats the corner (limit speed + fillet)");
    }

    /* ── W61 语义回归：`feedMinRatio = 0` ⇒ **不设该上限**（不再塌到 IR 下限）──
     * 修前：上限取 `min(a, 0·feed)` = 0 ⇒ 进给被兜成 IR 下限 `kFeedFloor` =
     * 1e-6（实测 9.9999999999999995e-07 mm/min，塌 7.746e7 倍）；修后：`0`
     * 表示"不设该上限"⇒ 尖角进给取**向心加速度**限值 sqrt(accelMax·ρ_c)。
     * `feedMinRatio = 0.2` 的行为**不变**（上限 = 0.2·名义进给 = 20）。 */
    {
        XnCornerOpts fo;
        memset(&fo, 0, sizeof(fo));
        XN_CHECK_STATUS(XnCorner_Default(&fo));
        fo.accelMax = 2000.0;                         // sqrt(2000·3) = 77.4596669…
        fo.feedMinRatio = 0.0;                        // "不设该上限"

        XnArena* farena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&farena, nullptr));
        XN_REQUIRE_TRUE(farena != nullptr);
        XnToolpath* fin = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(farena, &fin));
        XN_REQUIRE_TRUE(fin != nullptr);
        XnMove f0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0);
        XnMove f1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
        XnMove f2 = MakeMove(XN_MOVE_FEED, 10.0, 10.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(fin, &f0));
        XN_CHECK_STATUS(XnToolpath_Push(fin, &f1));
        XN_CHECK_STATUS(XnToolpath_Push(fin, &f2));

        const XnTool ftool = MakeFlatTool(6.0);       // R = 3 mm
        XnToolpath* fout = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(farena, &fout));
        XN_REQUIRE_TRUE(fout != nullptr);
        XnCornerFault ffault = XN_CORNER_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&fo, &ftool, fin, fout, &ffault), XN_OK);
        XN_CHECK_EQ(ffault, XN_CORNER_FAULT_NONE);
        /* 修前为 9.9999999999999995e-07（IR 下限 kFeedFloor = 1e-6） */
        XN_CHECK_NEAR(MoveAt(fout, 1).feed, 77.459666924148337, 1e-9,
                      "feedMinRatio = 0 ⇒ 尖角进给取向心限值（不塌到 IR 下限）");
        XN_CHECK_NEAR(MoveAt(fout, 2).feed, 77.459666924148337, 1e-9,
                      "feedMinRatio = 0 ⇒ 尖角进给取向心限值（不塌到 IR 下限）");

        /* `feedMinRatio = 0.2` 的行为不变（上限 = 0.2·名义进给 = 20） */
        XnCornerOpts fo2 = fo;
        fo2.feedMinRatio = 0.2;
        XnToolpath* fout2 = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(farena, &fout2));
        XN_REQUIRE_TRUE(fout2 != nullptr);
        ffault = XN_CORNER_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnCorner_LimitSpeed(&fo2, &ftool, fin, fout2, &ffault), XN_OK);
        XN_CHECK_NEAR(MoveAt(fout2, 1).feed, 20.0, 1e-12, "feedMinRatio = 0.2 行为不变");
        XN_CHECK_NEAR(MoveAt(fout2, 2).feed, 20.0, 1e-12, "feedMinRatio = 0.2 行为不变");
        XnArena_Destroy(farena);
    }

    /* ── D-94 第三类浮点入参 · 连刀族（`XnLinkOpts` / `XnLinkBlock`）────────────
     * `XnLink_Connect` 的浮点入参分两域：**选项域**（`XnLinkOpts` 的 5 个
     * `double`）与**块域**（`XnLinkBlock` 的 10 个 `double`，经 `plan->blocks`
     * **指针**间接承载 ⇒ 门禁枚举不到 ⇒ 台账走**族级**登记）。
     * **判据**——选项域**恒判**（入口级读域、与数据无关；同层 `Corner.cpp` 的
     * `sApplyOptsFinite`（`radius` 在 `XN_CORNER_NONE` 模式下亦拒）与
     * `Smooth.cpp` 的 `sSmoothFieldsFinite` 同此约定）；块域按**"读取条件的
     * 镜像"**判——`zTop` **恒判**（全局与局部安全高度的唯一来源，契约未给
     * 条件有效注记）；`wallNormal` **仅当** `wallRamp != 0` 且该块
     * `hasWall != 0` 且该块会被当作 `prev` 读（`i < nBlocks - 1`）时才判
     * （公共头注记"`hasWall` 时有效"⇒ 无壁时该字段本无意义 ⇒ 不拒；末块没有
     * "下一块"⇒ 其 `hasWall` 无意义）；`zBottom` / `bbMin` / `bbMax` 本入口
     * **不读** ⇒ 不判（不误拒）。
     * **改前实测**（pristine 树探针，`src/Motion/Link.cpp` 未改前）：①
     * `clearance = NaN` ⇒ 全局安全高度变 `NaN` ⇒ 抬到安全高度的那条快移被
     * **静默省略**（产出 7 条而非 8 条）⇒ 快移**在切削高度横穿**；②
     * `zLocalRise = NaN` ⇒ 横穿快移的 Z = 0.0（切削高度）；③
     * `zSafeGlobal = NaN` ⇒ 被 `!(x > 0.0)` 静默当成"由块计划推得"⇒ 非有限
     * 入参被**静默换缺省**；④ `zSafeGlobal = +Inf` ⇒ **落笔 7 条之后**才被写
     * 门拒 ⇒ 失败时**输出流已被污染**；⑤ `maxGrowFactor = NaN` ⇒ 预算判据恒
     * 判超限 ⇒ **误报 `XN_OVERFLOW`**；⑥ 块 `zTop = NaN` ⇒ 抬刀段被静默省略；
     * ⑦ 块 `wallNormal.x = NaN` ⇒ `wn > kTinyEps` 恒假 ⇒ **贴壁爬升被静默
     * 跳过** ⇒ 快移**不避壁**。本段把上述全部"静默失效"改钉为
     * **"任何落笔之前"拒绝**（输出流仍为空流、输入流未被改写）。 */
    {
        XnLinkOpts lo;
        memset(&lo, 0, sizeof(lo));
        XN_CHECK_STATUS(XnLink_Default(&lo));
        lo.maxGrowFactor = 0.0;                       // 不限预算（隔离预算域）
        lo.zSafeGlobal = 0.0;                          // <= 0 ⇒ 由块计划 zTop 推得
        lo.clearance = 2.0;
        lo.zLocalRise = 2.0;
        lo.wallClearance = 1.0;

        XnLinkBlock lblk[2];
        memset(lblk, 0, sizeof(lblk));
        lblk[0].first = 0; lblk[0].count = 2;
        lblk[0].regionId = 1; lblk[0].tool = 1; lblk[0].hasWall = 0;
        lblk[0].wallNormal = XnVec3{0.0, 0.0, 1.0};
        lblk[0].zTop = 0.0; lblk[0].zBottom = -5.0;
        lblk[0].bbMin = XnVec3{-1.0, -1.0, -5.0};
        lblk[0].bbMax = XnVec3{1.0, 1.0, 0.0};
        lblk[1].first = 2; lblk[1].count = 2;
        lblk[1].regionId = 1; lblk[1].tool = 1; lblk[1].hasWall = 0;
        lblk[1].wallNormal = XnVec3{0.0, 0.0, 1.0};
        lblk[1].zTop = 0.0; lblk[1].zBottom = -5.0;
        lblk[1].bbMin = XnVec3{9.0, -1.0, -5.0};
        lblk[1].bbMax = XnVec3{11.0, 1.0, 0.0};
        XnLinkPlan lplan;
        lplan.blocks = lblk;
        lplan.nBlocks = 2;

        XnArena* larena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&larena, nullptr));
        XN_REQUIRE_TRUE(larena != nullptr);
        XnToolpath* lin = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(larena, &lin));
        XN_REQUIRE_TRUE(lin != nullptr);
        XnMove lm0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
        XnMove lm1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
        XnMove lm2 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
        XnMove lm3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(lin, &lm0));
        XN_CHECK_STATUS(XnToolpath_Push(lin, &lm1));
        XN_CHECK_STATUS(XnToolpath_Push(lin, &lm2));
        XN_CHECK_STATUS(XnToolpath_Push(lin, &lm3));
        XN_CHECK_EQ(XnToolpath_Count(lin), 4);

        /* 合法基线：8 条产出 = 块 0 的 2 条 + 三段式连接 3 条 + 块 1 的 2 条
         * + 末块之后抬刀 1 条；逐条钉住 kind / link / 终点。 */
        XnToolpath* lout = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(larena, &lout));
        XN_REQUIRE_TRUE(lout != nullptr);
        XnLinkFault lfault = XN_LINK_FAULT_BUDGET;     // 哨兵（须被覆盖）
        XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
        XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
        XN_CHECK_EQ(XnToolpath_Count(lout), 8);
        XN_CHECK_EQ(MoveAt(lout, 0).kind, XN_MOVE_FEED);
        XN_CHECK_EQ(MoveAt(lout, 0).link, XN_LINK_CUT);     // 切块首条补打 CUT
        XN_CHECK_NEAR(MoveAt(lout, 0).pt.x, 0.0, 0.0, "块 0 首条 x");
        XN_CHECK_EQ(MoveAt(lout, 1).link, XN_LINK_NONE);
        XN_CHECK_NEAR(MoveAt(lout, 1).pt.x, 5.0, 0.0, "块 0 次条 x");
        XN_CHECK_EQ(MoveAt(lout, 2).kind, XN_MOVE_RAPID);
        XN_CHECK_EQ(MoveAt(lout, 2).link, XN_LINK_RETRACT); // 抬刀组首条
        XN_CHECK_NEAR(MoveAt(lout, 2).pt.z, 2.0, 0.0, "抬刀段终点 Z = 局部安全高度");
        /* **W142**：抬刀组首条的**起点 ≡ 上一块末点**（实际刀位 `m1` = (5,0,0)）⇒
         * 抬刀段**竖直**（起点与终点同 XY）。**改前**：本条终点是 (0,0,2)（起点取
         * **上一块的首点** x = 0.0）⇒ 抬刀段退化为**斜快移** (5,0,0) → (0,0,2)。 */
        XN_CHECK_NEAR(MoveAt(lout, 2).pt.x, 5.0, 0.0, "抬刀段终点 X = 上一块末点的 X");
        XN_CHECK_NEAR(MoveAt(lout, 2).pt.y, 0.0, 0.0, "抬刀段终点 Y = 上一块末点的 Y");
        XN_CHECK_NEAR(MoveAt(lout, 1).pt.x, 5.0, 0.0, "抬刀段起点 = IR 链上的实际刀位");
        XN_CHECK_NEAR(MoveAt(lout, 2).feed, 0.0, 0.0, "快移不进给");
        XN_CHECK_EQ(MoveAt(lout, 3).kind, XN_MOVE_RAPID);
        XN_CHECK_EQ(MoveAt(lout, 3).link, XN_LINK_NONE);
        XN_CHECK_NEAR(MoveAt(lout, 3).pt.x, 10.0, 0.0, "横移段终点 x = 接近点 x");
        XN_CHECK_NEAR(MoveAt(lout, 3).pt.z, 2.0, 0.0, "横移段高度 = 安全高度");
        XN_CHECK_EQ(MoveAt(lout, 4).kind, XN_MOVE_RAPID);
        XN_CHECK_NEAR(MoveAt(lout, 4).pt.z, 0.0, 0.0, "下降段终点 Z = 接近点 Z");
        XN_CHECK_EQ(MoveAt(lout, 5).kind, XN_MOVE_FEED);
        XN_CHECK_EQ(MoveAt(lout, 5).link, XN_LINK_CUT);
        XN_CHECK_NEAR(MoveAt(lout, 6).pt.x, 15.0, 0.0, "块 1 末条 x");
        XN_CHECK_EQ(MoveAt(lout, 7).kind, XN_MOVE_RAPID);
        XN_CHECK_EQ(MoveAt(lout, 7).link, XN_LINK_RETRACT);
        XN_CHECK_NEAR(MoveAt(lout, 7).pt.z, 2.0, 0.0, "末块之后抬到全局安全高度");
        /* 确定性：同一输入两次连刀 ⇒ 产出**逐字节**相同 */
        XnToolpath* lout2 = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(larena, &lout2));
        XN_REQUIRE_TRUE(lout2 != nullptr);
        lfault = XN_LINK_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout2, &lfault), XN_OK);
        XN_CHECK_TRUE(SameStream(lout, lout2));

        /* 选项域 5 个 `double`：**恒判**（入口级读域、与数据无关）⇒ 非有限
         * 一律 `XN_BAD_PARAM`，且**任何落笔之前**拒绝（输出流仍为空流）。 */
        double XnLinkOpts::* kOptFields[] = {
            &XnLinkOpts::zSafeGlobal, &XnLinkOpts::clearance,
            &XnLinkOpts::zLocalRise, &XnLinkOpts::wallClearance,
            &XnLinkOpts::maxGrowFactor,
        };
        const int kOptCount = static_cast<int>(sizeof(kOptFields) / sizeof(kOptFields[0]));
        for (int f = 0; f < kOptCount; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnLinkOpts bad = lo;
                bad.*(kOptFields[f]) = kBadFloats[b].value;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                XnLinkFault fault = XN_LINK_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnLink_Connect(&bad, &lplan, lin, out, &fault),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);    // 任何落笔之前拒绝
                XN_CHECK_EQ(fault, XN_LINK_FAULT_NONE);
                XN_CHECK_EQ(XnToolpath_Count(lin), 4);    // 输入流未被改写
            }
        }

        /* 块域 `zTop`：**恒判**（安全高度的唯一来源）⇒ 块 0 与末块都拒。 */
        for (int b = 0; b < 3; ++b) {
            for (int k = 0; k < 2; ++k) {
                XnLinkBlock badBlk[2];
                memcpy(badBlk, lblk, sizeof(badBlk));
                badBlk[k].zTop = kBadFloats[b].value;
                XnLinkPlan badPlan = lplan;
                badPlan.blocks = badBlk;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                XnLinkFault fault = XN_LINK_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &badPlan, lin, out, &fault),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
                XN_CHECK_EQ(fault, XN_LINK_FAULT_NONE);
            }
        }

        /* 块域 `wallNormal`：按"读取条件的镜像"判。 */
        for (int b = 0; b < 3; ++b) {
            /* ① 读得到（`wallRamp != 0` + 块 0 `hasWall != 0` + 块 0 作 `prev`）
             *    ⇒ 拒；三个分量分别喂（NaN 的传播路径与 ±Inf 不同）。 */
            for (int c = 0; c < 3; ++c) {
                XnLinkBlock badBlk[2];
                memcpy(badBlk, lblk, sizeof(badBlk));
                badBlk[0].hasWall = 1;
                if (c == 0) {
                    badBlk[0].wallNormal.x = kBadFloats[b].value;
                } else if (c == 1) {
                    badBlk[0].wallNormal.y = kBadFloats[b].value;
                } else {
                    badBlk[0].wallNormal.z = kBadFloats[b].value;
                }
                XnLinkPlan badPlan = lplan;
                badPlan.blocks = badBlk;
                XnLinkOpts bad = lo;
                bad.wallRamp = 1;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                XnLinkFault fault = XN_LINK_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnLink_Connect(&bad, &badPlan, lin, out, &fault),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(out), 0);
                XN_CHECK_EQ(fault, XN_LINK_FAULT_NONE);
            }
            /* ② 无壁（`hasWall == 0`）⇒ 该字段本无意义 ⇒ **不拒**（不误拒）。 */
            {
                XnLinkBlock badBlk[2];
                memcpy(badBlk, lblk, sizeof(badBlk));
                badBlk[0].wallNormal.x = kBadFloats[b].value;
                XnLinkPlan badPlan = lplan;
                badPlan.blocks = badBlk;
                XnLinkOpts bad = lo;
                bad.wallRamp = 1;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                XnLinkFault fault = XN_LINK_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnLink_Connect(&bad, &badPlan, lin, out, &fault), XN_OK);
                XN_CHECK_EQ(XnToolpath_Count(out), 8);
                XN_CHECK_TRUE(SameStream(lout, out));
            }
            /* ③ 不走壁面爬升（`wallRamp == 0`）⇒ 本入口不读该字段 ⇒ **不拒**。 */
            {
                XnLinkBlock badBlk[2];
                memcpy(badBlk, lblk, sizeof(badBlk));
                badBlk[0].hasWall = 1;
                badBlk[0].wallNormal.x = kBadFloats[b].value;
                XnLinkPlan badPlan = lplan;
                badPlan.blocks = badBlk;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                XnLinkFault fault = XN_LINK_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &badPlan, lin, out, &fault), XN_OK);
                XN_CHECK_EQ(XnToolpath_Count(out), 8);
                XN_CHECK_TRUE(SameStream(lout, out));
            }
            /* ④ 末块没有"下一块"⇒ 其 `hasWall` 无意义、永不作 `prev` ⇒ **不判**。 */
            {
                XnLinkBlock badBlk[2];
                memcpy(badBlk, lblk, sizeof(badBlk));
                badBlk[1].hasWall = 1;
                badBlk[1].wallNormal.x = kBadFloats[b].value;
                XnLinkPlan badPlan = lplan;
                badPlan.blocks = badBlk;
                XnLinkOpts bad = lo;
                bad.wallRamp = 1;
                XnToolpath* out = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
                XN_REQUIRE_TRUE(out != nullptr);
                XnLinkFault fault = XN_LINK_FAULT_BUDGET;
                XN_CHECK_STATUS_EQ(XnLink_Connect(&bad, &badPlan, lin, out, &fault), XN_OK);
                XN_CHECK_EQ(XnToolpath_Count(out), 8);
                XN_CHECK_TRUE(SameStream(lout, out));
            }
        }

        /* 反向判据：块域**不读**的字段（`zBottom` / `bbMin` / `bbMax`）⇒ 非有限
         * **不得**拒（不误拒），且产出与合法基线**逐字节相同**。 */
        {
            XnLinkBlock badBlk[2];
            memcpy(badBlk, lblk, sizeof(badBlk));
            badBlk[0].zBottom = kBadFloats[0].value;
            badBlk[0].bbMin.x = kBadFloats[0].value;
            badBlk[0].bbMax.y = kBadFloats[0].value;
            badBlk[1].zBottom = kBadFloats[1].value;
            badBlk[1].bbMin.z = kBadFloats[2].value;
            XnLinkPlan badPlan = lplan;
            badPlan.blocks = badBlk;
            XnToolpath* out = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
            XN_REQUIRE_TRUE(out != nullptr);
            XnLinkFault fault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &badPlan, lin, out, &fault), XN_OK);
            XN_CHECK_EQ(XnToolpath_Count(out), 8);
            XN_CHECK_TRUE(SameStream(lout, out));
        }

        /* 合法语义**不得**被误拒：`zSafeGlobal <= 0`（由块计划推得）与
         * `maxGrowFactor <= 0`（不限预算）都是合法取值 ⇒ 不拒、产出不变。 */
        {
            XnLinkOpts neg = lo;
            neg.zSafeGlobal = -3.0;                      // <= 0 ⇒ 由块计划推得
            neg.maxGrowFactor = 0.0;                     // <= 0 ⇒ 不限预算
            XnToolpath* out = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(larena, &out));
            XN_REQUIRE_TRUE(out != nullptr);
            XnLinkFault fault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&neg, &lplan, lin, out, &fault), XN_OK);
            XN_CHECK_EQ(XnToolpath_Count(out), 8);
            XN_CHECK_TRUE(SameStream(lout, out));
        }
        XnArena_Destroy(larena);
    }

    /* ── D-149 / W119：**连刀层**的工位标记（`XN_LINK_STATION`）贯通 ──────────
     *
     * 背景——工位序号 = 该标记在刀路中的**出现序号**（0 起；`src/Post/Emitter.cpp`
     * 的 `++em->nStation` 与 `src/IK/Inverse.cpp` 的批量解算同口径）⇒ **每个工位
     * 必须恰好一个标记** ⇒ 标记个数一旦变化，工位序号**全体错位**。
     * 连刀层改前**吞标记**（三处）：① `markCut` 补打 CUT **覆盖**首条的 STATION；
     * ② 下降段按"首条是否为 CUT"二选一 ⇒ 首条是 STATION 时降为 NONE；③ 首条是
     * 接近快移时被**整体跳过** ⇒ 标记所在的 Move **从产出里消失** ⇒ 产出里工位
     * 标记**个数归零** ⇒ 写出器**不切换工件坐标系** ⇒ 换面处坐标跳变**不可见** ⇒
     * **程序与刀路不一致 ⇒ 实际过切**。
     *
     * 契约（负责人裁定）——`link` 是**单值**字段 ⇒ 冲突必须取舍：
     *   ① **数量守恒**：产出里的标记个数 == 输入里的个数；
     *   ② **顺序守恒**：标记的相对顺序与输入一致；
     *   ③ **不得后移**：第 k 个标记落在**该工位几何段的起点**（允许因下降段的
     *      生成而**前移**；不得后移到下一工位的几何里）；
     *   ④ **优先级**：STATION > CUT > RETRACT > NONE；
     *   ⑤ **既有行为逐位不变**：输入无 STATION ⇒ 产出**逐字节**不变。 */
    {
        XnLinkOpts lo;
        memset(&lo, 0, sizeof(lo));
        XN_CHECK_STATUS(XnLink_Default(&lo));
        lo.maxGrowFactor = 0.0;                      // 不限预算（隔离预算域）
        lo.zSafeGlobal = 0.0;                         // <= 0 ⇒ 由块计划 zTop 推得
        lo.clearance = 2.0;
        lo.zLocalRise = 2.0;
        lo.wallClearance = 1.0;

        XnArena* sarena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&sarena, nullptr));
        XN_REQUIRE_TRUE(sarena != nullptr);

        /* ── ① 一个工位标记：落在**切块首条的接近快移**上 ─────────────────── */
        {
            XnLinkBlock lblk[2];
            MakeLinkBlock(&lblk[0], 0, 2, 0.0);
            MakeLinkBlock(&lblk[1], 2, 3, 0.0);
            XnLinkPlan lplan;
            lplan.blocks = lblk;
            lplan.nBlocks = 2;

            XnToolpath* lin = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lin));
            XN_REQUIRE_TRUE(lin != nullptr);
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove m2 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);
            m2.link = XN_LINK_STATION;                 // 工位 0 的标记（切块 1 的首条）
            XnMove m3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            XnMove m4 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m2));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m3));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m4));
            XN_CHECK_EQ(XnToolpath_Count(lin), 5);

            XnToolpath* lout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lout));
            XN_REQUIRE_TRUE(lout != nullptr);
            XnLinkFault lfault = XN_LINK_FAULT_BUDGET; // 哨兵（须被覆盖）
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
            XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(lout), 8);

            /* **数量守恒**：产出里**恰好 1 个**工位标记（改前为 0 个 ⇒ 工位序号全体错位） */
            XN_CHECK_EQ(CountStationMarks(lout), 1);
            const int32_t sIdx = StationMarkIndex(lout, 0);
            XN_CHECK_TRUE(sIdx >= 0);
            /* 标记骑在**被改写的下降段**上（切块首条被三段式改写 ⇒ 标记随之改挂） */
            XN_CHECK_EQ(sIdx, 4);
            XN_CHECK_EQ(MoveAt(lout, sIdx).kind, XN_MOVE_RAPID);
            /* **几何位置不变**：标记所在 Move 的终点 == 输入里被标记那条 Move 的终点 */
            XN_CHECK_NEAR(MoveAt(lout, sIdx).pt.x, 10.0, 0.0, "标记的几何位置不变");
            XN_CHECK_NEAR(MoveAt(lout, sIdx).pt.z, 0.0, 0.0, "标记的几何位置不变");
            /* **不得后移**：标记下标 <= 该工位首个切削 Move 下标 */
            const int32_t cutIdx = FirstCutIndexFrom(lout, sIdx);
            XN_CHECK_TRUE(cutIdx >= 0);
            XN_CHECK_TRUE(sIdx <= cutIdx);
            XN_CHECK_EQ(cutIdx, 5);                    // 该工位的首个切削 Move 在标记之后
            /* 切块 1 的 CUT **顺延**到块内下一条不带工位标记的 Move（既有 CUT 语义未坏） */
            XN_CHECK_EQ(MoveAt(lout, cutIdx).link, XN_LINK_CUT);
            /* 输入流未被改写（只读输入） */
            XN_CHECK_EQ(CountStationMarks(lin), 1);
        }

        /* ── ② 两个工位标记：**数量守恒** + **顺序守恒** ───────────────────── */
        {
            XnLinkBlock lblk[3];
            MakeLinkBlock(&lblk[0], 0, 2, 0.0);
            MakeLinkBlock(&lblk[1], 2, 3, 0.0);
            MakeLinkBlock(&lblk[2], 5, 3, 0.0);
            XnLinkPlan lplan;
            lplan.blocks = lblk;
            lplan.nBlocks = 3;

            XnToolpath* lin = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lin));
            XN_REQUIRE_TRUE(lin != nullptr);
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove m2 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);
            m2.link = XN_LINK_STATION;                 // 工位 0
            XnMove m3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            XnMove m4 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XnMove m5 = MakeMove(XN_MOVE_RAPID, 30.0, 0.0, 0.0, 0.0);
            m5.link = XN_LINK_STATION;                 // 工位 1
            XnMove m6 = MakeMove(XN_MOVE_FEED, 35.0, 0.0, 0.0, 100.0);
            XnMove m7 = MakeMove(XN_MOVE_FEED, 40.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m2));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m3));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m4));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m5));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m6));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m7));

            XnToolpath* lout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lout));
            XN_REQUIRE_TRUE(lout != nullptr);
            XnLinkFault lfault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
            XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(lout), 13);

            /* **数量守恒**：产出里**恰好 2 个**工位标记 */
            XN_CHECK_EQ(CountStationMarks(lout), 2);
            const int32_t s0 = StationMarkIndex(lout, 0);
            const int32_t s1 = StationMarkIndex(lout, 1);
            XN_CHECK_TRUE(s0 >= 0 && s1 >= 0);
            /* **顺序守恒**：第 0 个标记在第 1 个之前 */
            XN_CHECK_TRUE(s0 < s1);
            XN_CHECK_EQ(s0, 4);
            XN_CHECK_EQ(s1, 9);
            /* 各自的**几何位置不变**（终点 == 输入里被标记那条 Move 的终点） */
            XN_CHECK_NEAR(MoveAt(lout, s0).pt.x, 10.0, 0.0, "工位 0 的几何位置");
            XN_CHECK_NEAR(MoveAt(lout, s1).pt.x, 30.0, 0.0, "工位 1 的几何位置");
            /* 各自**不得后移**到下一工位的几何里 */
            XN_CHECK_TRUE(s0 <= FirstCutIndexFrom(lout, s0));
            XN_CHECK_TRUE(s1 <= FirstCutIndexFrom(lout, s1));
        }

        /* ── ③ 无工位标记 ⇒ 产出**逐字节不变**（黄金参考流 memcmp）─────────────
         * **W142**：本参考流相对**修复前**只有**一处**不同——抬刀组首条（`r2`）的
         * **终点 X**：0.0 → 5.0（连接段的起点由**上一块的首点**修正为**上一块的
         * 末点** ＝ 实际刀位 `m1` 的 x）⇒ 抬刀段由**斜快移** (5,0,0) → (0,0,2)
         * 变为**竖直** (5,0,0) → (5,0,2)；其余 7 条**逐字节不变**（下方逐条比对
         * 把它**钉死**：与修复前的产出相比，**只有**下标 2 的 `pt.x` 不同）。 */
        {
            XnLinkBlock lblk[2];
            MakeLinkBlock(&lblk[0], 0, 2, 0.0);
            MakeLinkBlock(&lblk[1], 2, 3, 0.0);
            XnLinkPlan lplan;
            lplan.blocks = lblk;
            lplan.nBlocks = 2;

            XnToolpath* lin = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lin));
            XN_REQUIRE_TRUE(lin != nullptr);
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove m2 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);  // **不带**标记
            XnMove m3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            XnMove m4 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m2));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m3));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m4));

            XnToolpath* lout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lout));
            XN_REQUIRE_TRUE(lout != nullptr);
            XnLinkFault lfault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
            XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
            XN_CHECK_EQ(CountStationMarks(lout), 0);

            /* **黄金参考流**（**逐字节**）：改前实现的产出——改后必须**逐字节相同** */
            XnToolpath* ref = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &ref));
            XN_REQUIRE_TRUE(ref != nullptr);
            XnMove r0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            r0.link = XN_LINK_CUT;                    // 块 0 首条补打 CUT
            XnMove r1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove r2 = MakeMove(XN_MOVE_RAPID, 5.0, 0.0, 2.0, 0.0);
            r2.link = XN_LINK_RETRACT;                // 抬刀组首条（W142：自实际刀位起算）
            XnMove r3 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 2.0, 0.0);
            XnMove r4 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);
            XnMove r5 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            r5.link = XN_LINK_CUT;                    // 块 1 的 CUT（首条被改写 ⇒ 落在块内第 2 条）
            XnMove r6 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XnMove r7 = MakeMove(XN_MOVE_RAPID, 20.0, 0.0, 2.0, 0.0);
            r7.link = XN_LINK_RETRACT;                // 末块之后抬到全局安全高度
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r0));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r1));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r2));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r3));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r4));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r5));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r6));
            XN_CHECK_STATUS(XnToolpath_Push(ref, &r7));
            XN_CHECK_EQ(XnToolpath_Count(ref), 8);
            /* **逐字节**比对（`SameStream` 逐条 memcmp 整条 Move，含填充字节） */
            XN_CHECK_TRUE(SameStream(ref, lout));

            /* ── W142：**改动作用域**被钉死——与**修复前**的产出逐条比对 ────────
             * **改前**的产出（`cur` 取上一块的**首点**）：唯一与现在不同的是**下标
             * 2**（抬刀组首条）的**终点 X**：0.0（上一块**首点**的 x）→ 5.0（上一块
             * **末点**的 x ＝ 实际刀位）⇒ 其余 **7 条逐字节相同**（整条 Move 的
             * memcmp，含 kind / link / 刀号 / 补偿 / 转速 / 填充字节）⇒ 本次修复
             * **只**改了"连接段起点"，**没有**顺手改其它行为。 */
            XnToolpath* pre = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &pre));
            XN_REQUIRE_TRUE(pre != nullptr);
            XnMove p0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            p0.link = XN_LINK_CUT;                    // 块 0 首条补打 CUT
            XnMove p1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove p2 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 2.0, 0.0);   // **改前**的抬刀组首条
            p2.link = XN_LINK_RETRACT;
            XnMove p3 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 2.0, 0.0);
            XnMove p4 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);
            XnMove p5 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            p5.link = XN_LINK_CUT;                    // 块 1 的 CUT（首条被改写 ⇒ 落在块内第 2 条）
            XnMove p6 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XnMove p7 = MakeMove(XN_MOVE_RAPID, 20.0, 0.0, 2.0, 0.0);
            p7.link = XN_LINK_RETRACT;                // 末块之后抬到全局安全高度
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p0));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p1));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p2));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p3));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p4));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p5));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p6));
            XN_CHECK_STATUS(XnToolpath_Push(pre, &p7));
            XN_CHECK_EQ(XnToolpath_Count(pre), 8);
            for (int32_t i = 0; i < 8; ++i) {
                const XnMove was = MoveAt(pre, i);       // 改前
                const XnMove now = MoveAt(lout, i);      // 改后
                if (i == 2) {
                    XnMove expect = was;                 // 唯一的差异：`pt.x`
                    expect.pt.x = 5.0;
                    XN_CHECK_TRUE(memcmp(&expect, &now, sizeof(XnMove)) == 0);
                } else {
                    XN_CHECK_TRUE(memcmp(&was, &now, sizeof(XnMove)) == 0);
                }
            }
        }

        /* ── ④ 优先级：标记落在**切削**首条上 ⇒ STATION 胜出、CUT **顺延** ──── */
        {
            XnLinkBlock lblk[2];
            MakeLinkBlock(&lblk[0], 0, 2, 0.0);
            MakeLinkBlock(&lblk[1], 2, 2, 0.0);
            XnLinkPlan lplan;
            lplan.blocks = lblk;
            lplan.nBlocks = 2;

            XnToolpath* lin = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lin));
            XN_REQUIRE_TRUE(lin != nullptr);
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove m2 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
            m2.link = XN_LINK_STATION;                 // 切块 1 的首条（**切削** Move）带标记
            XnMove m3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m2));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m3));

            XnToolpath* lout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lout));
            XN_REQUIRE_TRUE(lout != nullptr);
            XnLinkFault lfault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
            XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(lout), 8);

            /* **数量守恒**（改前：补打的 CUT 覆盖 ⇒ 标记**丢失**，个数为 0） */
            XN_CHECK_EQ(CountStationMarks(lout), 1);
            const int32_t sIdx = StationMarkIndex(lout, 0);
            XN_CHECK_TRUE(sIdx >= 0);
            /* 该首条**未被改写**（不是接近快移）⇒ 标记**原地不动** */
            XN_CHECK_EQ(sIdx, 5);
            XN_CHECK_EQ(MoveAt(lout, sIdx).kind, XN_MOVE_FEED);
            /* **优先级显式断言**：工位标记**胜出**，补打的 CUT **让位** */
            XN_CHECK_EQ(MoveAt(lout, sIdx).link, XN_LINK_STATION);
            /* CUT **顺延**到块内下一条不带工位标记的 Move */
            XN_CHECK_EQ(MoveAt(lout, 6).link, XN_LINK_CUT);
            /* 下降段**不**承担标记（首条仍单独产出 ⇒ 否则一个工位两个标记） */
            XN_CHECK_EQ(MoveAt(lout, 4).link, XN_LINK_NONE);
            /* **不得后移**：标记就在该工位的首个切削 Move 上 */
            XN_CHECK_EQ(FirstCutIndexFrom(lout, 0), 0);   // 切块 0 的首个切削 Move
            XN_CHECK_TRUE(sIdx <= FirstCutIndexFrom(lout, sIdx));
        }

        /* ── ⑤ 标记落在切块**中间** ⇒ 不被补打的 CUT 覆盖 ─────────────────── */
        {
            XnLinkBlock lblk[2];
            MakeLinkBlock(&lblk[0], 0, 2, 0.0);
            MakeLinkBlock(&lblk[1], 2, 3, 0.0);
            XnLinkPlan lplan;
            lplan.blocks = lblk;
            lplan.nBlocks = 2;

            XnToolpath* lin = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lin));
            XN_REQUIRE_TRUE(lin != nullptr);
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
            XnMove m2 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);  // 首条无标记
            XnMove m3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
            m3.link = XN_LINK_STATION;                 // 标记落在块内第 2 条
            XnMove m4 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m2));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m3));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m4));

            XnToolpath* lout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lout));
            XN_REQUIRE_TRUE(lout != nullptr);
            XnLinkFault lfault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
            XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(lout), 8);

            /* **数量守恒**（改前：补打的 CUT 正好落在这一条 ⇒ 标记**丢失**） */
            XN_CHECK_EQ(CountStationMarks(lout), 1);
            const int32_t sIdx = StationMarkIndex(lout, 0);
            XN_CHECK_TRUE(sIdx >= 0);
            XN_CHECK_EQ(sIdx, 5);
            XN_CHECK_EQ(MoveAt(lout, sIdx).link, XN_LINK_STATION);
            /* CUT **顺延**到块内下一条不带工位标记的 Move */
            XN_CHECK_EQ(MoveAt(lout, 6).link, XN_LINK_CUT);
        }

        /* ── ⑥ 三段式**无下降段**（首条不被跳过、标记原地保留）──────────────── */
        {
            XnLinkBlock lblk[2];
            MakeLinkBlock(&lblk[0], 0, 2, 0.0);
            MakeLinkBlock(&lblk[1], 2, 2, 0.0);
            XnLinkPlan lplan;
            lplan.blocks = lblk;
            lplan.nBlocks = 2;

            XnToolpath* lin = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lin));
            XN_REQUIRE_TRUE(lin != nullptr);
            /* 两块的首点**同高**（Z = 局部安全高度 2.0）且**同 XY** ⇒ 抬刀组**不含
             * 抬刀段与下降段**。**W142**：横移段按**实际刀位**（＝**上一块的末点**
             * `m1` = (5,0,2)）判定 ⇒ 它与接近点 (0,0,2) 的 **XY 不同** ⇒ **横移段
             * 产出**（安全高度上的水平转移）⇒ 被保留的切块 1 首条（`m2`）在 IR 链上
             * 成为**零长**条（见 `src/Motion/Link.cpp` 文件头缺口 ⑧ 待裁 ①）。
             * **下降段仍未产出** ⇒ 切块 1 的首条**并未被改写**。 */
            XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 2.0, 100.0);
            XnMove m1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 2.0, 100.0);
            XnMove m2 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 2.0, 0.0);
            m2.link = XN_LINK_STATION;                 // 切块 1 首条（接近快移）带标记
            XnMove m3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 2.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m1));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m2));
            XN_CHECK_STATUS(XnToolpath_Push(lin, &m3));

            XnToolpath* lout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(sarena, &lout));
            XN_REQUIRE_TRUE(lout != nullptr);
            XnLinkFault lfault = XN_LINK_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnLink_Connect(&lo, &lplan, lin, lout, &lfault), XN_OK);
            XN_CHECK_EQ(lfault, XN_LINK_FAULT_NONE);
            /* **W142**：产出由 4 条变 5 条——多出的是**横移段**（下标 2：(5,0,2) →
             * (0,0,2)，高度 ≡ 安全高度）⇒ 横移**不**再由切块 1 的首条代劳。 */
            XN_CHECK_EQ(XnToolpath_Count(lout), 5);
            XN_CHECK_EQ(MoveAt(lout, 2).kind, XN_MOVE_RAPID);
            XN_CHECK_EQ(MoveAt(lout, 2).link, XN_LINK_NONE);
            XN_CHECK_NEAR(MoveAt(lout, 2).pt.x, 0.0, 0.0, "横移段终点 x = 接近点 x");
            XN_CHECK_NEAR(MoveAt(lout, 2).pt.z, 2.0, 0.0, "横移段高度 = 安全高度");

            /* **数量守恒**（改前：首条被**整体跳过** ⇒ 标记所在的 Move **消失**） */
            XN_CHECK_EQ(CountStationMarks(lout), 1);
            const int32_t sIdx = StationMarkIndex(lout, 0);
            XN_CHECK_TRUE(sIdx >= 0);
            XN_CHECK_EQ(sIdx, 3);                      // **W142**：横移段占了下标 2
            XN_CHECK_EQ(MoveAt(lout, sIdx).kind, XN_MOVE_RAPID);
            XN_CHECK_EQ(MoveAt(lout, sIdx).link, XN_LINK_STATION);
            /* **几何位置不变**（该条原地保留 ⇒ 终点不变） */
            XN_CHECK_NEAR(MoveAt(lout, sIdx).pt.x, 0.0, 0.0, "标记的几何位置不变");
            XN_CHECK_NEAR(MoveAt(lout, sIdx).pt.z, 2.0, 0.0, "标记的几何位置不变");
        }

        XnArena_Destroy(sarena);
    }

    /* ── W142：连接段自**实际刀位**（上一块末点）起算（**逐块可验**）──────────
     *
     * **现象（修复前）**——连接段（抬刀 / 横移 / 下降）自**上一块的首点**起算，而
     * IR 链上刀具此时在上一块的**末点** ⇒ 抬刀组首条的**起点**与实际刀位不符 ⇒
     * 抬刀段**退化为斜快移**（(5,0,0) → (0,0,2)，而竖直抬刀应是 (5,0,0) →
     * (5,0,2)）；更糟的情形：上一块**末点已下到切削深度**而**首点仍在安全高度**
     * ⇒ 抬刀段被**静默省略** ⇒ 横移快移**在切削高度横穿**（撞刀方向，D-98：
     * 漏报 = 过切）。
     * **依据**——《08 篇》§6.1（连接段应自**实际刀位**起算）+ 本层"**不允许一条斜着
     * 的快移**"；处置见 `src/Motion/Link.cpp`（块循环末尾 `cur` 取上一块末点）。
     * **本段断言**——① 每个抬刀组首条的**起点**（IR 链上前一条 Move 的终点）≡
     * **上一块末点**；② 抬刀段**竖直**（起点与终点同 XY）；③ 横移段的终点 Z ≡
     * **安全高度**（快移禁区口径）。
     * @note 本段 `wallRamp = 0`（不走贴壁爬升）⇒ 抬刀组首条恒可要求"竖直"
     *       （贴壁爬升段按设计**不是**竖直的，见 `src/Motion/Link.cpp` 缺口 ②）。 */
    {
        XnLinkOpts wo;
        memset(&wo, 0, sizeof(wo));
        XN_CHECK_STATUS(XnLink_Default(&wo));
        wo.maxGrowFactor = 0.0;                       // 不限预算（隔离预算域）
        wo.zSafeGlobal = 0.0;                          // <= 0 ⇒ 由块计划 zTop 推得
        wo.clearance = 2.0;
        wo.zLocalRise = 2.0;
        wo.wallClearance = 1.0;

        XnLinkBlock wblk[3];
        MakeLinkBlock(&wblk[0], 0, 2, 0.0);
        MakeLinkBlock(&wblk[1], 2, 2, 0.0);
        MakeLinkBlock(&wblk[2], 4, 2, 0.0);
        XnLinkPlan wplan;
        wplan.blocks = wblk;
        wplan.nBlocks = 3;

        XnArena* w142a = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&w142a, nullptr));
        XN_REQUIRE_TRUE(w142a != nullptr);
        XnToolpath* win = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(w142a, &win));
        XN_REQUIRE_TRUE(win != nullptr);
        /* 每块 2 条：切块首条是**接近快移**（被三段式改写）+ 一条切削；各块末点
         * 分别为 (5,0,0) / (15,0,0) / (25,0,0) ⇒ 与各块**首点**皆不同 ⇒ 修复前
         * （起点取首点）与修复后（起点取末点）的差异**逐块可辨**。 */
        XnMove w0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0);
        XnMove w1 = MakeMove(XN_MOVE_FEED, 5.0, 0.0, 0.0, 100.0);
        XnMove w2 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0);
        XnMove w3 = MakeMove(XN_MOVE_FEED, 15.0, 0.0, 0.0, 100.0);
        XnMove w4 = MakeMove(XN_MOVE_RAPID, 20.0, 0.0, 0.0, 0.0);
        XnMove w5 = MakeMove(XN_MOVE_FEED, 25.0, 0.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(win, &w0));
        XN_CHECK_STATUS(XnToolpath_Push(win, &w1));
        XN_CHECK_STATUS(XnToolpath_Push(win, &w2));
        XN_CHECK_STATUS(XnToolpath_Push(win, &w3));
        XN_CHECK_STATUS(XnToolpath_Push(win, &w4));
        XN_CHECK_STATUS(XnToolpath_Push(win, &w5));
        XN_CHECK_EQ(XnToolpath_Count(win), 6);

        XnToolpath* wout = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(w142a, &wout));
        XN_REQUIRE_TRUE(wout != nullptr);
        XnLinkFault wfault = XN_LINK_FAULT_BUDGET;     // 哨兵（须被覆盖）
        XN_CHECK_STATUS_EQ(XnLink_Connect(&wo, &wplan, win, wout, &wfault), XN_OK);
        XN_CHECK_EQ(wfault, XN_LINK_FAULT_NONE);
        /* 产出 11 条 = 块 0 的 2 条 + 连接 3 条 + 块 1 的 1 条（首条被改写）
         * + 连接 3 条 + 块 2 的 1 条 + 末块之后抬刀 1 条 */
        XN_CHECK_EQ(XnToolpath_Count(wout), 11);

        /* 抬刀组首条（`XN_LINK_RETRACT`）的下标与其**起点**（＝上一块末点） */
        const int32_t kIdx[3] = { 2, 6, 10 };
        const double  kStartX[3] = { 5.0, 15.0, 25.0 };  // 上一块末点的 x
        const double  kStartZ[3] = { 0.0, 0.0, 0.0 };    // 上一块末点的 z
        for (int i = 0; i < 3; ++i) {
            const XnMove prev = MoveAt(wout, kIdx[i] - 1);
            const XnMove cur = MoveAt(wout, kIdx[i]);
            XN_CHECK_EQ(cur.kind, XN_MOVE_RAPID);
            XN_CHECK_EQ(cur.link, XN_LINK_RETRACT);
            /* ① 起点 ≡ 上一块末点（实际刀位） */
            XN_CHECK_NEAR(prev.pt.x, kStartX[i], 0.0, "抬刀段起点 X = 上一块末点 X");
            XN_CHECK_NEAR(prev.pt.z, kStartZ[i], 0.0, "抬刀段起点 Z = 上一块末点 Z");
            /* ② 抬刀段**竖直**（起点与终点同 XY） */
            XN_CHECK_NEAR(cur.pt.x, prev.pt.x, 0.0, "抬刀段竖直：终点 X = 起点 X");
            XN_CHECK_NEAR(cur.pt.y, prev.pt.y, 0.0, "抬刀段竖直：终点 Y = 起点 Y");
            /* ③ 终点 Z ≡ 安全高度（zTop 0.0 + zLocalRise 2.0） */
            XN_CHECK_NEAR(cur.pt.z, 2.0, 0.0, "抬刀段终点 Z = 安全高度");
        }
        /* 横移段的终点 Z ≡ 安全高度（快移禁区口径） */
        XN_CHECK_NEAR(MoveAt(wout, 3).pt.z, 2.0, 0.0, "横移段高度 = 安全高度");
        XN_CHECK_NEAR(MoveAt(wout, 7).pt.z, 2.0, 0.0, "横移段高度 = 安全高度");
        /* 确定性：同一输入两次连刀 ⇒ 产出**逐字节**相同 */
        XnToolpath* wout2 = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(w142a, &wout2));
        XN_REQUIRE_TRUE(wout2 != nullptr);
        wfault = XN_LINK_FAULT_BUDGET;
        XN_CHECK_STATUS_EQ(XnLink_Connect(&wo, &wplan, win, wout2, &wfault), XN_OK);
        XN_CHECK_TRUE(SameStream(wout, wout2));
        XnArena_Destroy(w142a);
    }

    /* ── D-149 / W119：**进刀层**的工位标记（`XN_LINK_STATION`）贯通 ──────────
     *
     * 进刀层与连刀层**同一套不变量**（数量守恒 / 顺序守恒 / 不得后移 / 优先级
     * STATION > CUT > RETRACT > NONE），但**结构不同** ⇒ **处置方式不同**：
     *   · 连刀层：切块首条（接近快移）被三段式**改写** ⇒ 标记**骑到下降段**上；
     *   · 进刀层：切块首条（切削）被进刀段**改写** ⇒ 标记**前移到接近快移**上
     *     （它是该切块产出流的**第一条** = 该工位几何段的起点）；**合成的退刀段**
     *     （主体末条的拷贝）**不得携带**标记（否则一个工位两个标记）。
     * 改前进刀层的吞标记处：`emit` 助手里 `blockFirst` 补打 CUT **无条件覆盖**
     * 首条的 `link`（首条不是切削 Move 时，标记**直接丢失**）。 */
    {
        XnEntryOpts eo;
        memset(&eo, 0, sizeof(eo));
        XN_CHECK_STATUS(XnEntry_Default(&eo));
        eo.kind = XN_ENTRY_RAMP;                     // 真实进刀段（走 `emit` 助手）
        eo.maxGrowFactor = 0.0;                      // 不限预算
        const XnTool stool = MakeFlatTool(6.0);      // R = 3mm

        /* ── ① 切块首条**不是**切削 Move 且带工位标记 ⇒ 标记**原地保留** ────── */
        {
            XnToolpath* ein = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &ein));
            XN_REQUIRE_TRUE(ein != nullptr);
            XnMove e0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 5.0, 0.0);
            e0.link = XN_LINK_STATION;                // 工位 0 的标记（切块首条 = 快移）
            XnMove e1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
            XnMove e2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e0));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e1));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e2));

            XnToolpath* eout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &eout));
            XN_REQUIRE_TRUE(eout != nullptr);
            XnEntryFault efault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnEntry_Build(&eo, &stool, ein, eout, &efault), XN_OK);
            XN_CHECK_EQ(efault, XN_ENTRY_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(eout), 6);

            /* **数量守恒**（改前：补打的 CUT 覆盖 ⇒ 标记**丢失**，个数为 0） */
            XN_CHECK_EQ(CountStationMarks(eout), 1);
            const int32_t esIdx = StationMarkIndex(eout, 0);
            XN_CHECK_TRUE(esIdx >= 0);
            XN_CHECK_EQ(esIdx, 0);                    // 原地留在切块首条上
            XN_CHECK_EQ(MoveAt(eout, esIdx).kind, XN_MOVE_RAPID);
            /* **优先级显式断言**：工位标记**胜出**，补打的 CUT **让位** */
            XN_CHECK_EQ(MoveAt(eout, esIdx).link, XN_LINK_STATION);
            /* CUT **顺延**到下一条不带工位标记的 Move */
            XN_CHECK_EQ(MoveAt(eout, 1).link, XN_LINK_CUT);
            /* 输入流未被改写（只读输入） */
            XN_CHECK_EQ(CountStationMarks(ein), 1);
        }

        /* ── ② 切块首条是**切削** Move 且带工位标记 ⇒ 标记**前移**到接近快移 ── */
        {
            XnToolpath* ein = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &ein));
            XN_REQUIRE_TRUE(ein != nullptr);
            XnMove e0 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
            e0.link = XN_LINK_STATION;                // 切块首条（**切削**）带标记
            XnMove e1 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XnMove e2 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e0));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e1));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e2));

            XnToolpath* eout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &eout));
            XN_REQUIRE_TRUE(eout != nullptr);
            XnEntryFault efault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnEntry_Build(&eo, &stool, ein, eout, &efault), XN_OK);
            XN_CHECK_EQ(efault, XN_ENTRY_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(eout), 6);

            /* **数量守恒**（改前：补打的 CUT 落在接近快移上 ⇒ 标记**留在原条**
             * ⇒ 标记被**后移**到进刀段之后，违反"不得后移"） */
            XN_CHECK_EQ(CountStationMarks(eout), 1);
            const int32_t esIdx = StationMarkIndex(eout, 0);
            XN_CHECK_TRUE(esIdx >= 0);
            XN_CHECK_EQ(esIdx, 0);                    // 骑在接近快移上（产出流第一条）
            XN_CHECK_EQ(MoveAt(eout, esIdx).kind, XN_MOVE_RAPID);
            XN_CHECK_EQ(MoveAt(eout, esIdx).link, XN_LINK_STATION);
            /* CUT **顺延**到下一条不带工位标记的 Move */
            XN_CHECK_EQ(MoveAt(eout, 1).link, XN_LINK_CUT);
            /* 原切块首条**不再**带标记（否则一个工位两个标记 ⇒ 工位序号错位） */
            XN_CHECK_EQ(MoveAt(eout, 2).link, XN_LINK_NONE);
            XN_CHECK_EQ(MoveAt(eout, 2).kind, XN_MOVE_FEED);
        }

        /* ── ③ 标记落在主体末条 ⇒ **合成退刀段**不得携带标记 ──────────────── */
        {
            XnToolpath* ein = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &ein));
            XN_REQUIRE_TRUE(ein != nullptr);
            XnMove e0 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
            XnMove e1 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XnMove e2 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 100.0);
            e2.link = XN_LINK_STATION;                // 主体末条带标记（退刀段的拷贝源）
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e0));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e1));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e2));

            XnToolpath* eout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &eout));
            XN_REQUIRE_TRUE(eout != nullptr);
            XnEntryFault efault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnEntry_Build(&eo, &stool, ein, eout, &efault), XN_OK);
            XN_CHECK_EQ(efault, XN_ENTRY_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(eout), 6);

            /* **数量守恒**（改前：退刀段拷贝了末条的标记 ⇒ 一个工位**两个**标记） */
            XN_CHECK_EQ(CountStationMarks(eout), 1);
            const int32_t esIdx = StationMarkIndex(eout, 0);
            XN_CHECK_TRUE(esIdx >= 0);
            XN_CHECK_EQ(esIdx, 4);                    // 标记留在原条上
            /* **合成退刀段**（末条）**不带**标记 */
            XN_CHECK_EQ(MoveAt(eout, 5).kind, XN_MOVE_LEAD_OUT);
            XN_CHECK_EQ(MoveAt(eout, 5).link, XN_LINK_NONE);
        }

        /* ── ④ 无工位标记 ⇒ 既有行为**逐位不变**（条数/种类/标记口径）───────── */
        {
            XnToolpath* ein = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &ein));
            XN_REQUIRE_TRUE(ein != nullptr);
            XnMove e0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0);
            XnMove e1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 100.0);
            XnMove e2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e0));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e1));
            XN_CHECK_STATUS(XnToolpath_Push(ein, &e2));

            XnToolpath* eout = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &eout));
            XN_REQUIRE_TRUE(eout != nullptr);
            XnEntryFault efault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnEntry_Build(&eo, &stool, ein, eout, &efault), XN_OK);
            XN_CHECK_EQ(efault, XN_ENTRY_FAULT_NONE);
            XN_CHECK_EQ(XnToolpath_Count(eout), 6);
            XN_CHECK_EQ(CountStationMarks(eout), 0);
            /* 既有 CUT 语义未坏：切块首条仍带 CUT（补打） */
            XN_CHECK_EQ(MoveAt(eout, 0).kind, XN_MOVE_RAPID);
            XN_CHECK_EQ(MoveAt(eout, 0).link, XN_LINK_CUT);
            /* 产出结构：首条 → 接近快移 → 进刀段 → 主体 2 条 → 退刀段 */
            XN_CHECK_EQ(MoveAt(eout, 1).kind, XN_MOVE_RAPID);
            XN_CHECK_EQ(MoveAt(eout, 2).kind, XN_MOVE_LEAD_IN);
            XN_CHECK_EQ(MoveAt(eout, 3).kind, XN_MOVE_FEED);
            XN_CHECK_EQ(MoveAt(eout, 4).kind, XN_MOVE_FEED);
            XN_CHECK_EQ(MoveAt(eout, 5).kind, XN_MOVE_LEAD_OUT);
            /* 确定性：同一输入两次构造 ⇒ 产出**逐字节**相同 */
            XnToolpath* eout2 = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &eout2));
            XN_REQUIRE_TRUE(eout2 != nullptr);
            efault = XN_ENTRY_FAULT_BUDGET;
            XN_CHECK_STATUS_EQ(XnEntry_Build(&eo, &stool, ein, eout2, &efault), XN_OK);
            XN_CHECK_TRUE(SameStream(eout, eout2));
        }
    }

    XnArena_Destroy(arena);
}
