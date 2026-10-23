/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Workflow.cpp
 *  模块:   plan（L11 工艺规划） / workflow（工序编排）
 *  职责:   工序的排序键、约束检查、抑制与条件跳过
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **排序键是三级且第一级是硬约束**（12 篇 §3.1）：装夹序 `Setup.seq` →
 *      组序 `Group.seq` → 工序序 `Operation.seq`。**不同装夹不能混排**——这不是
 *      偏好，是物理事实：一次装夹是一次坐标与夹具的绑定，把两个装夹的工序交错
 *      排在一起，生成的 NC 在机床上根本装不上。本实现的 `XnWorkflow_Order`
 *      **只枚举一个装夹的子树**，故"不混排"是结构保证而非事后检查。
 *
 *      **约束检查是"有限能力"，不是通用 CSP**（12 篇 §3.1 的表）：残料依赖、
 *      刀具冲突、机床能力、毛坯余量四类。**刻意不做通用排程优化**（遗传算法 /
 *      模拟退火）：本领域的收益低、可解释性差——工艺人员不会采纳一个"最优解"
 *      却说不出理由的顺序，而**规则 + 人工微调**是工业界的实际做法（§3.1 末段）。
 *
 *      **抑制与跳过必须保留参数**（12 篇 §3.2）：`enabled = 0` 只是"这次不生成
 *      刀路"，**不是**"删掉工序"。本层的抑制入口**只动标志位，不触碰任何参数**。
 *
 *      **检查结果必须能区分"没查"与"查过没问题"**：残料依赖一类判据需要残料
 *      模型的**区域级**余量查询，而 L5 当前只提供统计量。故报告里单列**未判定
 *      计数**——把"查不出"报成"没问题"是本仓明令禁止的假绿（01 篇 §2.3 纪律三）。
 *
 *      **装夹属性只走 L5 的读入口（rev2，负责人裁决 D-41）**：排序键第一级
 *      （`Setup.seq`）与机床能力检查所需的 `Setup.machine` 都在装夹属性里。
 *      rev1 曾为拿这两个字段**直接经存储层直读装夹载荷**——那是**存储层后门**：
 *      绕过层接口读私有载荷，使 L5 各字段的语义**失去唯一出处**。L5 已补装夹
 *      读入口，本实现**全部改走它**，后门已删。
 *
 *      **跳过原因落在工序属性上（rev2，负责人裁决 D-42）**：跳过原因是**持久
 *      语义**，不是运行期状态——"这步为什么没跑"必须**随工程文件持久化**，
 *      否则重启后只剩一道空洞的缺口（12 篇 §3.2：抑制与跳过**保留参数**，
 *      参数是工艺资产）。故本层**不再自持"跳过原因"侧表**（rev1 的侧表不随
 *      工程文件持久化 ⇒ 语义在持久化边界处丢失），而是把原因写在工序属性的
 *      `skipReason` 字段（L5 的持久载体）上，经 L5 的层内写入口回写。
 *      **唯一真源**：工序属性上的 `skipReason`；本层的侧表只留**说明文本**
 *      （`XnWorkflow_SetSkip` 的 `detail`，Plan 层、不持久）——两者语义不同，
 *      **不合并**。
 *
 *      **跳过原因的判定与落库**：本层有**一处**落库入口（`XnWorkflow_SetSkip`），
 *      各判定点经它落库，判定与落库**分离**（12 篇 §7：机制与决策分离）：
 *        · `XnWorkflow_SetEnabled(op, 0)` ⇒ `XN_SKIP_DISABLED`（用户抑制）；
 *          `SetEnabled(op, 1)` ⇒ `XN_SKIP_NONE`（取消跳过）。
 *        · `XnWorkflow_Order` ⇒ 刀具不可用 ⇒ `XN_SKIP_NO_TOOL`（无刀在库）。
 *        · `XnWorkflow_Check` ⇒ 硬约束冲突 ⇒ `XN_SKIP_CONSTRAINT`；**逐工序**
 *          的判据不可得 ⇒ `XN_SKIP_UNRESOLVED`（**未判定 ≠ 无违反**，绝不可
 *          写成 `XN_SKIP_NONE`）。
 *        · 条件不成立 ⇒ `XN_SKIP_CONDITION`：`XnWorkflow_Evaluate` 依冻结头
 *          约定**只读**（"求值只读……判定结果交由上层决定是否调用
 *          `XnWorkflow_SetSkip` 落库"），故由**上层**经 `XnWorkflow_SetSkip`
 *          落库——本入口不自行改写工序状态。
 *      **自动落库只升不降**：已记录的更强原因不被后来的弱原因覆盖（见
 *      `sSkipRank`）；`XnWorkflow_SetSkip` 本身是**显式**入口，无条件写入。
 *
 *      **工位分段计划（rev5，W122）**：IR 侧已有 `XN_LINK_STATION`（段级标记），
 *      写出器 / IK / 仿真都认识它，但**引擎内没有任何生产者**（W116 缺口 ⑥）
 *      ⇒ "自动换面"不存在。本层出**元数据**（`XnStationPlanEntry`）：**工位号
 *      按装夹顺序（`Setup.seq`）连续编号**，同一装夹的工序**同号**，并标出各
 *      工位的**第一道参与工序**（`isNewStation`）⇒ 宿主照着计划给 IR 打标记。
 *      **工位号必须由本层算**：宿主若自行编号（哪怕按刀具号排），会把"装夹
 *      顺序"与"刀路顺序"搞混 ⇒ 标记序与工位表序反过来 ⇒ 写出器在错误的档位
 *      上切 G54 族 ⇒ **NC 坐标系与实际装夹完全反过来** ⇒ 偏 120.0 mm ⇒
 *      过切 / 撞夹具（W118 §2.5 的危害实例）。**本层只出元数据、不改 IR**：
 *      "多工序 → 一条 IR"的拼接层尚不存在 ⇒ 打标动作在调用方。
 *      **不自动修正**：被抑制的工序**仍参与装夹分组**（它仍是一道工序），其
 *      `isNewStation` 仍按"第一道**参与**工序"判；本层看不到 Move ⇒ **不**
 *      替调用方决定"没 Move 就不算第一道"。
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① ~~**Setup 层无读入口**~~（**rev2 已关闭**，负责人裁决 D-41）：L5 已补
 *         装夹读入口；本实现**全部改走该入口**，经存储层直读载荷的后门**已删**。
 *         理由——那是**存储层后门**：绕过层接口读私有载荷，使 L5 各字段的语义
 *         **失去唯一出处**（今天读 `stock` 走 Setup 头、明天读 `stock` 走 Store
 *         载荷，两条路可以给出不同答案）。
 *      ② ~~**跳过原因无处落库**~~（**rev2 已关闭**，负责人裁决 D-42）：原因落在
 *         `XnOperation.skipReason`（L5 的**持久载体**）上，经 L5 的层内写入口
 *         回写。rev1 的侧表（**不随工程文件持久化** ⇒ 语义在持久化边界处丢失）
 *         已降级为**只存说明文本**（Plan 层、不持久）。
 *      ③ **机床能力表缺"测头"项**：`XnMachine` 无测头字段，故 `needProbe` 一项
 *         **判不了**——计入 `nUndetermined`，**不**计入"无违反"；该工序的跳过
 *         原因记为 `XN_SKIP_UNRESOLVED`（判据不可得，**不是**"无违反"）。
 *      ④ **残料依赖判据是"整树级"的未判定**（**待裁**）：该判据需残料模型的
 *         **区域级**余量查询，而 L5 只提供统计量 ⇒ 对**每道工序**都判不了。
 *         本实现把它计入报告的 `nUndetermined`（**不**计入"无违反"），但
 *         **不**逐工序记 `XN_SKIP_UNRESOLVED`——那会让**每一道**工序都带上
 *         "未判定"标记，把逐工序的信号淹掉（且"未判定"并不等于"这一步没跑"）。
 *         待裁：是否把"整树级未判定"也上到逐工序的跳过原因上。
 *      ⑤ **无几何依赖 ⇒ 无诚实桩**：排序、抑制、条件跳过与三类可判的约束检查
 *         全是纯簿记，全部真实实现；本文件**不返回** XN_NOT_IMPLEMENTED。
 *         残料依赖一类判据**判不了**（需区域级余量查询），按纪律计入未判定。
 *      ⑥ **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类浮点入参）：本入口吃
 *         `XnResolveCtx`（`stockDim`）与 `XnOpCondition`（`cond.num`）⇒ 浮点
 *         字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**这一类。`NaN` 让
 *         `>=` / `<=` 判据**恒不成立** ⇒ **工序被静默跳过**（漏报 ⇒ 过切侧）。
 *         守卫**落在本入口**（不改共享助手 XnPlan_CondHolds 的签名），置于
 *         **既有守卫之后、任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
 *      ⑦ **"宿主如何用这份计划打标"无契约**（**rev6 已关闭**，W125）：本层只出
 *         **元数据**（工位号 + `isNewStation`），**没有**"多工序 → 一条 IR"的
 *         拼接层（公共头无 Append / Concat / Merge 入口，W120 §4 已查实）⇒
 *         "把哪几段 Move 并成一条 IR、在哪一条上打 `XN_LINK_STATION`"**在调用
 *         方**。本层**不**假装能做这件事，也**不**替调用方决定。缺口的三点：
 *         ① **拼接层缺失**（IR 侧无追加入口）；② **工序 → 段落的映射无契约**
 *         （一道工序产出几条 Move、段边界在哪，本层看不到 Move）；③ **打标后
 *         的校验缺位**（"标记序 == 宿主工位表序"这条可机械校验的不变量，现
 *         无处可判——W118 §2.4 把它放在 L8 的逐工位入口，而该入口尚未存在）。
 *         ⇒ 处置：rev6（W125）把**拼接 + 打标**一并落到本层
 *         （`XnWorkflow_AssembleStations`）：排序**复用**本层的既有口径
 *         （`sStationCmp` / `sSortStations`），标记落在**每个工位的第一条 Move**
 *         上 ⇒ **标记的出现序 == 工位号**（0 起）⇒ "标记序 == 工位表序"这条
 *         不变量**由构造保证**。残余缺口：① 工序 → 段落的映射仍是**宿主自报**
 *         （本层只搬运，不核对"该工序该有几条 Move"——IR 侧无处可问）；③ 逐工位
 *         的**回读校验**（L8）仍未落地。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、core/thread、tool/tool、
 *           machine/machine、motion/toolpath（**IR 数据契约面**，00 篇 §3.0 例外）、
 *           setup/setup、plan/template、plan/workflow
 *  导出:   XnWorkflow_Order、XnWorkflow_Check、XnWorkflow_SetEnabled、
 *          XnWorkflow_SetSkip、XnWorkflow_Evaluate、XnWorkflow_PlanStations、
 *          XnWorkflow_AssembleStations、XnWorkflow_ReportStationGaps
 *  不变量: 排序结果中同一装夹的工序连续（不同装夹不混排）；抑制 / 跳过不改变
 *          任何工艺参数（只改标志与跳过原因）；**跳过原因的唯一真源是工序
 *          属性上的 skipReason**（持久），侧表只存不持久的说明文本；报告中每条
 *          违反都带定位下标与严重级；未判定的约束单列计数，不计入"无违反"；
 *          **工位计划**：工位号按**装夹顺序**连续编号（0 起），同一装夹的工序
 *          **同号**；计划**只出元数据**（不改 IR、不替调用方打标）；
 *          **工位装配**：拼接顺序**由本层定**（与计划**同一排序口径**）⇒ 调用方
 *          不能自行决定工序先后；**每个产出 Move 的工位恰好一个** `XN_LINK_STATION`
 *          **标记**（出现序 == 工位号，0 起）；除该标记的 `link` 与（必要时）`tool`
 *          外，**所有 Move 字段逐位原样搬运**（坐标 / 刀轴 / 进给 / 转速 / 补偿一概
 *          不动）；`tool`（T 号）**仅当原值为 0 时补写本工序的刀号**，**原值非 0 者
 *          一律不改写**（查不到刀号 ⇒ 不写，保持 0 = 「不换刀」，**不臆造**）；
 *          **刀具读的两种病因可分**：「**刀具实体已删**」⇒ 不写、不失败（真实状态）；
 *          「**调用方分区用错了**」⇒ **报 `XN_WRONG_PARTITION`**（兑现 `@retval` 的
 *          **既有**承诺，**不是新增契约**）；
 *          **工位缺口对账**：**只报告、绝不代偿**（不改刀路、不补标记、不重排工位）；
 *          工位归属与工位号**复用**计划 / 装配的**同一份**口径 ⇒ 报出的 `station`
 *          是**计划工位号**（0 起），**不是**标记出现序；**缺口为零是合法结果**
 *          （`XN_OK` + `*n == 0`）
 *  线程:   ctx-confined（数据；说明文本侧表在引擎级共享，初始化期写、运行期读写）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev17 **栈帧收敛**（全仓 ≥4 KiB 栈帧治理）：两个公共入口的
 *                     栈工作区瘦身 ⇒ **输出逐位不变**，公共头**零改动**：
 *                     ① `XnWorkflow_Order`：组句柄表与工序句柄表由
 *                        `XnHandle[256]` **栈数组**（各 2 KiB）改为**两段式枚举**
 *                        （先问需求数、再按需求数取；≤ 32 项走**栈上小块**，超出才
 *                        从 **Arena** 取——本入口本就以 Arena 分配结果数组）⇒ 栈帧
 *                        4752 → 1184 B（-O2）。★ **超限语义照旧**：组数 > 256 或
 *                        单组工序数 > 256 ⇒ `XN_OVERFLOW`（两段式：需求数写在计数
 *                        里），且**检出点仍在同一处**（逐组处理途中 ⇒ 前面各组已落
 *                        的跳过记账照旧）。
 *                     ② `XnWorkflow_AssembleStations`：三张工作表由**栈上 256 项**
 *                        （≈ 13 KiB）改为**栈上 32 项 + 超限借 Arena**（调用方给的
 *                        `arena` ⇒ 零 malloc；**没给** ⇒ 建**局部 Arena**，用完即
 *                        释放——与本文件 `XnWorkflow_PlanStations` /
 *                        `XnWorkflow_ReportStationGaps` **同一模式**）⇒ 栈帧
 *                        13728 → 2096 B（-O2）。★ **对外行为逐位不变**：本层固定
 *                        上限仍是 256（公共头 `@retval` 的既有承诺："工序数超本层
 *                        固定上限且未提供 `arena` ⇒ `XN_BAD_PARAM`"照旧）；≤ 256
 *                        且未提供 `arena` ⇒ 仍是 `XN_OK`（**不新增失败**）。
 *      2026-10-22  rev16 W210：补 `XnWorkflow_Evaluate` 的**条件维度枚举值域守卫**——
 *                     `conds[i].cond.dim` 是**宿主可写**的公共枚举字段（条件表由
 *                     **调用方**给出）⇒ 域外取值**一读即 UB**（D-109 ③）⇒ 本入口
 *                     在**任何读取之前**按位取值（`sEnumRaw`）并判域，域外 ⇒
 *                     `XN_BAD_PARAM`（**只报错、绝不修正**）；置于**任何落笔之前**
 *                     ⇒ 失败时 `*out` 逐字节未改写；合法入参逐位不变。
 *                     本文件 **4 处读点**（`:1038` / `:1044` / `:1060` / `:1069`）
 *                     改**按位取值** ⇒ 与 `Template.cpp` 的**模板路径**（W73 已改）
 *                     **口径统一**；`sCondDimIsNumeric` 形参改 `const XnCondDim&`
 *                     （镜像 `Template.cpp`）、`sCondDetail` 形参改 `int32_t`
 *                     （W204 先例）⇒ 调用点不再触发 lvalue-to-rvalue 转换。
 *                     ⚠️ **`XN_COND_NONE` 仍被接受**（既有语义"无条件 ⇒ 恒执行"
 *                     一字未动；`Template.cpp` 那条路径拒 NONE —— 两条路径**本就
 *                     不同**，本波不动）。**零 ABI**（未动公共头）。
 *      2026-10-21  rev15 W159 rev2：装配层**刀具查号的两病因分离**（D-69 的兑现）——
 *                         rev1 的 `sToolNumberOf` 把 `XnTool_Ask` 的**任何**失败都折成
 *                         0（"查不到 ⇒ 不写、不失败"）⇒ **跨分区这一病因被静默吞掉**。
 *                         **改法**：`sToolNumberOf` 改判 `XnStatus`——`XN_STALE_HANDLE`
 *                         （**刀具实体已删**，**真实状态**）⇒ 仍返回 0、**不写、不失败**
 *                         （D-191 ⑥ **不变**）；`XN_WRONG_PARTITION`（**调用方分区用错
 *                         了**）⇒ **上报**，由 `XnWorkflow_AssembleStations` 返回
 *                         `XN_WRONG_PARTITION`（**兑现 `@retval` 的既有承诺**，**不是
 *                         新增契约**）；其它错误码 ⇒ 仍按"查不到"处理（**登记为待裁**）。
 *                         失败**发生在预检遍（零写入）** ⇒ `out` **逐字节未改写**
 *                         ⇒ 本层"半写"语义**不受影响**。**零 ABI**（不新增字段 /
 *                         枚举 / `structSize`；`XnMove.tool` 已在基线内）。
 *      2026-10-21  rev14 W159：装配层**补写 `XnMove.tool`（T 号）**（D-191 ③ ④ ⑤ ⑥）——
 *                         **IR 绑定缺口**的落地（与 D-190 ② 同一根因的下一处受害面）：
 *                         此前 IR **不携带「Move → 刀」绑定** ⇒ 策略层 / 连刀层 / 装配层
 *                         都不产生刀号 ⇒ 写出器的 T 字唯一真源 `XnMove.tool` **恒为 0**
 *                         ⇒ NC 里**一条 T 指令都不出** ⇒ **漏换刀 100%**（三道工序三把刀
 *                         ⇒ 漏 3 次）。**修法**：装配层在 `copy.tool == 0` 时**补写本工序
 *                         的刀号**（取号路径 `XnOpPathPair.op` ⇒ `XnOperation_Ask` ⇒
 *                         `op.tool` ⇒ `XnTool_Ask` ⇒ `XnTool.number`；**不新增字段、
 *                         不新增入口、不新增层依赖**）。**只写不改**：原值非 0（CL 读入器 /
 *                         宿主注入）⇒ **一律不改写**。**查不到 ⇒ 不写、不失败、不臆造**
 *                         （保持 0 = 「不换刀」）⇒ 本层**半写**语义之上不叠失败。
 *                         **逐条 Move 打标**（不只工序首条）⇒ 与「工序边界」解耦。
 *                         **零 ABI**（`XnMove.tool` 已在基线内 ⇒ 只写值、不改布局）。
 *                         **公共头解冻批**：`include/XN/Plan/Workflow.h` 的 @note 与
 *                         `include/XN/Motion/Toolpath.h` 的 `XnMove.tool` 尾随注记
 *                         **逐字改写**（契约必须说真话）——**只改注释、零布局、零枚举**。
 *      2026-10-21  rev7  W152：新增**工位缺口对账**入口 `XnWorkflow_ReportStationGaps`
 *                         （`XnStationGap` 为记录载体）——**只报告、绝不代偿**的
 *                         **只读**入口：报告哪些**计划工位一条 Move 都不产** ⇒ 其
 *                         `XN_LINK_STATION` **标记缺失** ⇒ **标记出现序号与计划工位号
 *                         错位**（写出器 / 仿真按**标记出现序**取 G54 族 ⇒ 后一个
 *                         工位的档位会被配给前一个工位的刀位 ⇒ 坐标系与实际装夹
 *                         **反过来**）。**工位归属与工位号复用** `sCollectStationRecs`
 *                         / `sSortStations`（**与计划 / 装配同一份实现** ⇒ 口径必然
 *                         一致）；缺口记录按 `station` **升序**输出（与既有排序口径
 *                         一致）；**两段式**（`cap` 不足 ⇒ `XN_OVERFLOW` + `*n` 写
 *                         **需求数**、`buf` **逐字节未改写**）。⚠️ **零消费者**：本波
 *                         **无生产调用方**（消费路径在宿主侧）⇒ **不是"功能已交付"**。
 *                         ⚠️ **共享助手的错误码传播口径变更（对外行为不变）**：
 *                         `sCollectStationRecs` 改为**原样传播** L5 读入口的失败码
 *                         （`XN_STALE_HANDLE` / `XN_WRONG_PARTITION`）⇒ 既有两个
 *                         入口（计划 / 装配）在调用点把"悬空"**映射回** `XN_BAD_PARAM`
 *                         ⇒ **对外行为逐字不变**（既有断言一条未动）；新的对账入口
 *                         则**原样传播** `XN_STALE_HANDLE`（宿主要能分辨"悬空"与
 *                         "跨分区"两种病因）。
 *      2026-10-21  rev6  W125：新增**工位程序装配**入口 `XnWorkflow_AssembleStations`
 *                         （`XnOpPathPair` 为入参载体）——**"多工序 → 一条 IR"的拼接层
 *                         落地**：按**装夹顺序**把多道工序的刀路首尾相接进 `out`，并
 *                         在**每个工位的第一条 Move** 上打 `XN_LINK_STATION`。
 *                         **排序口径复用**既有实现（`sStationCmp` / `sSortStations`，
 *                         **不另立排序**）⇒ 拼接顺序**由本层定** ⇒ 调用方不能自行决定
 *                         工序先后 ⇒ 不能把工位编号搞反（rev5 的缺口 ⑦ 由此关闭）。
 *                         **只改那一条 `link`**（`STATION` 覆盖原值，D-153 ⑥），
 *                         其余 Move 字段**逐位原样搬运**。**两遍**：预检遍零写入
 *                         （参数 / 句柄 / 刀路可读 / 顺序 / 标记落点）⇒ 失败时 `out`
 *                         逐字节未改写；落笔遍只 append（**不清空** `out`）。
 *                         **新增 include**：`XN/Motion/Toolpath.h`（IR 数据契约面，
 *                         00 篇 §3.0 例外）——入参含 `XnToolpath*`、出参为 `XnToolpath*`
 *                         ⇒ 必须可见。**半写语义如实登记**（见下方"落笔遍的半写"）。
 *      2026-10-21  rev5  W122：新增**工位分段计划**入口 `XnWorkflow_PlanStations`
 *                         （`XnStationPlanEntry` 为元数据载体）——**工位号由本层
 *                         按装夹顺序算** ⇒ **调用方不得自行编号**：自行编号会把
 *                         "装夹顺序"与"刀路顺序"搞混 ⇒ 写出的坐标系与实际装夹
 *                         **反过来** ⇒ 偏 120.0 mm ⇒ 过切（W118 §2.5 的危害实例）。
 *                         排序口径**复用**既有三级键（`Setup.seq` → `Group.seq`
 *                         → `Operation.seq` → 工序号）+ **调用方下标**兜底 ⇒ 键
 *                         **全序** ⇒ 与遍历顺序无关（P6）。**只出元数据**：不改 IR
 *                         （"多工序 → 一条 IR"的拼接层尚不存在 ⇒ 打标在调用方）。
 *      2026-10-20  rev4  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：工序排序 / 约束检查 /
 *                         抑制与跳过）
 *      2026-10-20  rev2  装夹属性改走 L5 读入口（负责人裁决 D-41，删存储层后门）；
 *                         跳过原因回写工序属性（负责人裁决 D-42，持久化载体），
 *                         侧表降级为只存说明文本；补 7 值跳过原因的判定与落库
 *      2026-10-20  rev3  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项，
 *                         负责人授权扩路权）：`XnWorkflow_Evaluate` 先校验
 *                         `ctx->stockDim` 与条件表**数值维度**的 `cond.num`
 *                         ⇒ 非有限 ⇒ `XN_BAD_PARAM`（置于任何落笔之前）
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 容量常量（固定容量 ⇒ 运行期零分配）────────────────────────────────────
constexpr int32_t kWfMaxGroups   = 256;  ///< 单装夹的组数上限
constexpr int32_t kWfMaxOps      = 256;  ///< 单组的工序数上限
constexpr int32_t kWfMaxSkipRows = 256;  ///< 跳过说明侧表条目数上限
constexpr int32_t kWfMaxStationItems = 256;  ///< 单次装配的工序数上限（**本层固定上限**；
                                             ///<   公共头 `@retval` 的既有承诺：
                                             ///<   超此上限且未提供 `arena` ⇒ `XN_BAD_PARAM`）

// **rev5（栈帧收敛）**：**栈上小块**的容量（工作区留在栈上的"零分配"区间）。
// ⇒ 需求数 ≤ 本值 ⇒ 工作区落在栈上（**运行期零分配**）；超出 ⇒ 借 **Arena**
// （调用方给的 `arena`，或**局部 Arena**——见 `XnWorkflow_AssembleStations` 的工作区段）。
constexpr int32_t kWfStackGroups = 32;   ///< 栈上组句柄表容量
constexpr int32_t kWfStackOps    = 32;   ///< 栈上工序句柄表容量
constexpr int32_t kWfStackStationItems = 32;  ///< 栈上装配工作区容量（三张表）

/// **Arena 守卫**：持有 Arena 指针、**析构时释放**（RAII：任何提前返回路径都不泄漏）。
///
/// @note 与 `src/IK/Inverse.cpp` 里的**同类 Arena 守卫**（析构即释放）**同一模式**
///       （拷贝语义刻意不可用——避免两次析构释放同一 Arena）。
class XnWfArenaGuard
{
public:
    XnWfArenaGuard() : m_arena(nullptr) {}
    ~XnWfArenaGuard() { XnArena_Destroy(m_arena); m_arena = nullptr; }
    void Attach(XnArena* arena) { m_arena = arena; }

private:
    XnWfArenaGuard(const XnWfArenaGuard&);
    XnWfArenaGuard& operator=(const XnWfArenaGuard&);

    XnArena* m_arena; ///< 持有的 Arena（可空 ⇒ 析构是无操作）
};

/// 跳过**说明文本**侧表条目（工序句柄 → 说明；**不持久**）。
///
/// @note **rev2（D-42）**：跳过**原因**不再存在这里——它的**唯一真源**是工序
///       属性上的 `skipReason`（L5 的持久载体，随工程文件持久化）。本表只留
///       **说明文本**（`XnWorkflow_SetSkip` 的 `detail`）：那是 Plan 层的运行时
///       信息，与持久的原因**语义不同、不合并**（12 篇 §3.2 要求"留痕"，但
///       要求留痕的是**原因**，说明文字不必持久）。
struct XnSkipRow {
    XnHandle    op;      ///< 工序句柄
    const char* detail;  ///< 说明（借用视图；须为常量或长期存活）
    int32_t     used;    ///< 非 0 = 已被占用
};

XnSkipRow s_skips[kWfMaxSkipRows];  ///< 侧表（索引升序遍历 ⇒ 确定性）
int32_t   s_skipCount = 0;          ///< 已占用条目数

// ── Arena 分配助手（类型化；经 void* 中转以避免常量性歧义）─────────────────
template <typename T>
XnStatus sAllocArray(XnArena* arena, int64_t count, T** out)
{
    if (arena == nullptr || out == nullptr || count <= 0) {
        return XN_BAD_PARAM;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_AllocArray(arena, count,
                                           static_cast<int64_t>(sizeof(T)), &raw);
    if (st != XN_OK) {
        return st;                          // XN_OOM（配额不足）
    }
    *out = static_cast<T*>(raw);
    return XN_OK;
}

/// 跳过原因的**优先级**（数值大者 = 更强）。
///
/// @note 用于"自动落库只升不降"：已记录的**更强**原因不被后来的弱原因覆盖。
///       排序依据是"离'这一步没跑'更近"：用户抑制最直接，条件不成立次之，
///       工具不可用 / 硬约束冲突是物理阻塞，"判据不可得"最弱（只是不知道）。
int32_t sSkipRankRaw(int32_t rRaw)
{
    switch (rRaw) {
        case XN_SKIP_NONE:       return 0;
        case XN_SKIP_UNRESOLVED: return 1;
        case XN_SKIP_CONSTRAINT: return 2;
        case XN_SKIP_NO_TOOL:    return 3;
        case XN_SKIP_CONDITION:  return 4;
        case XN_SKIP_DISABLED:   return 5;
        default:                 return 0;     // 非法值按"无跳过"处理
    }
}

/// 读工序上**已记录**的跳过原因（未记录 ⇒ 无跳过）。
///
/// @note **rev2（D-42）**：原因的真源是**工序属性**（持久），不再是本层的
///       侧表（不持久）——侧表只存说明文本。
XnSkipReason sSkipReasonOf(XnHandle op)
{
    XnOperation o;
    if (XnOperation_Ask(op, &o) != XN_OK) {
        return XN_SKIP_NONE;                    // 句柄悬空 ⇒ 按"无跳过"读
    }
    if (o.skipReason < static_cast<int32_t>(XN_SKIP_NONE) ||
        o.skipReason > static_cast<int32_t>(XN_SKIP_UNRESOLVED)) {
        return XN_SKIP_NONE;                    // 非法值按"无跳过"读
    }
    return static_cast<XnSkipReason>(o.skipReason);
}

/// 该工序的**有效**跳过原因（用户抑制优先于系统判定）。
///
/// @note 抑制是**用户意图**（`enabled == 0`），系统判定（条件 / 无刀 / 约束）
///       是另一回事；二者同在时，"这一步为什么没跑"的答案就是抑制——用户按下的
///       那个按钮。D-42 明确二者**不合并**，但**显示**时用户意图优先。
XnSkipReason sEffectiveReason(XnHandle handle, const XnOperation& op)
{
    if (op.enabled == 0) {
        return XN_SKIP_DISABLED;
    }
    return sSkipReasonOf(handle);
}

/// 工序所需的刀具**是否在位**（可读 ⇒ 在位；句柄为空或实体已删 ⇒ 无刀在库）。
///
/// @note 本层没有"刀库在位表"契约，故以**刀具实体可读性**为准。**如实登记**：
///       "刀具被删除"与"刀库中无此刀"在本层**不可区分**，两者都记为
///       `XN_SKIP_NO_TOOL`——从"这一步跑不了"的角度看，处置相同。
bool sToolAvailable(XnHandle tool)
{
    if (tool == XN_HANDLE_NULL) {
        return false;
    }
    XnTool t;
    return XnTool_Ask(tool, &t) == XN_OK;
}

/// 取一道工序的**刀号（T 号）**（**查不到 ⇒ 0** ⇒ 调用方保持 `tool = 0`）。
///
/// @note **取号路径**（**不新增字段、不新增入口**，D-191 ③）：`XnOpPathPair.op`
///       ⇒ `XnOperation_Ask` ⇒ `op.tool`（**刀具句柄**）⇒ `XnTool_Ask` ⇒
///       `XnTool.number`（**T 号**，1 起）。本层已有这两个读入口（`XnOperation_Ask`
///       与 `XnTool_Ask`）⇒ **不新增层依赖**。
/// @note **两病因必须可分**（rev2，W159；D-69）：刀具读的失败**不是一种病**——
///       ① **`XN_STALE_HANDLE` = 刀具实体已删**（**真实状态**）⇒ **不写、不失败**
///          （保持 `tool = 0` = 「不换刀」，**不臆造**；D-191 ⑥ **不变**）；
///       ② **`XN_WRONG_PARTITION` = 调用方分区用错了**（`XnTool_Ask` 按**线程当前
///          绑定的分区**解析句柄，见 `src/Tool/Tool.cpp` 的 `sCurrentPartition` ⇒
///          `XnStore_Lookup` 先校分区归属，见 `src/Core/Store.cpp` 的 `sResolve`）
///          ⇒ **必须上报**：调用方把 `XN_WRONG_PARTITION` 交回宿主 ⇒ 本入口的
///          `@retval`（`include/XN/Plan/Workflow.h`）**兑现**（**不是新增契约**）。
/// @note **其它错误码 ⇒ 一律按「查不到」处理**（不写、不失败）——**登记为待裁**
///       （交付报告 ⑧ 列出实测到的错误码与处置理由）。
/// @note **只读**：不写任何实体、不改任何出参（出参是返回值，不是调用方的缓冲）。
/// @param[in]  op        工序句柄。
/// @param[out] outToolNo 接收刀号（**查不到时为 0** ⇒ 调用方保持 `tool = 0`）。
/// @return XnStatus 成功返回 `XN_OK`；`XN_WRONG_PARTITION`（**调用方分区用错了**）。
XnStatus sToolNumberOf(XnHandle op, int32_t* outToolNo)
{
    *outToolNo = 0;                               // 失败路径也不写调用方出参之外的东西
    XnOperation o;
    const XnStatus stOp = XnOperation_Ask(op, &o);
    if (stOp == XN_WRONG_PARTITION) {
        return XN_WRONG_PARTITION;                // 调用方分区用错了 ⇒ 必须上报
    }
    if (stOp != XN_OK) {
        return XN_OK;                             // 句柄悬空等 ⇒ 查不到 ⇒ 不写、不失败
    }
    if (o.tool == XN_HANDLE_NULL) {
        return XN_OK;                             // 未给刀具 ⇒ 查不到
    }
    XnTool t;
    const XnStatus stTool = XnTool_Ask(o.tool, &t);
    if (stTool == XN_WRONG_PARTITION) {
        return XN_WRONG_PARTITION;                // 调用方分区用错了 ⇒ 必须上报
    }
    if (stTool != XN_OK) {
        return XN_OK;                             // 实体已删（XN_STALE_HANDLE）⇒ 查不到
    }
    *outToolNo = (t.number > 0) ? t.number : 0;   // 刀号从 1 起 ⇒ <= 0 视为查不到
    return XN_OK;
}

/// 排序键比较（装夹序 → 组序 → 工序序 → 工序号；全等则保持原序 ⇒ 稳定）。
///
/// @note **工序号不在 `XnOpOrderItem` 里**（冻结头的结构体没有该字段），故
///       兜底键由本实现**平行数组**携带，随排序一起换位。
int32_t sOrderCmp(const XnOpOrderItem& a, int32_t aNum, const XnOpOrderItem& b, int32_t bNum)
{
    if (a.setupSeq != b.setupSeq) {
        return (a.setupSeq < b.setupSeq) ? -1 : 1;
    }
    if (a.groupSeq != b.groupSeq) {
        return (a.groupSeq < b.groupSeq) ? -1 : 1;
    }
    if (a.opSeq != b.opSeq) {
        return (a.opSeq < b.opSeq) ? -1 : 1;
    }
    if (aNum != bNum) {
        return (aNum < bNum) ? -1 : 1;
    }
    return 0;
}

/// 插入排序（稳定、确定性、无分配；工序数在实操中为十量级）。
void sSortOrder(XnOpOrderItem* items, int32_t* nums, int32_t n)
{
    for (int32_t i = 1; i < n; ++i) {
        const XnOpOrderItem cur = items[i];
        const int32_t curNum = nums[i];
        int32_t j = i - 1;
        while (j >= 0 && sOrderCmp(items[j], nums[j], cur, curNum) > 0) {
            items[j + 1] = items[j];
            nums[j + 1] = nums[j];
            --j;
        }
        items[j + 1] = cur;
        nums[j + 1] = curNum;
    }
}

// ── 工位计划的内部记录与排序（**不进公共头**：L11 内部机制，不是对外契约）────
//
// **为什么工位号必须由本层算**（W118 §2.5 的危害实例）：装夹#1 原点 (0,0,0)、
// 装夹#2 原点 (120,0,0)；宿主若按**刀具号**而不是按装夹序排序 ⇒ 标记序 =
// [#2,#1] 而表序 = [#1,#2] ⇒ 写出器在 Move 0 切 G54（应是 G55）⇒ **NC 坐标系
// 与实际装夹完全反过来** ⇒ 偏 120.0 mm ⇒ 过切 / 撞夹具。⇒ 工位号**只能**由
// 引擎按**装夹顺序**算，调用方不得自行编号。
//
// **排序口径（复用既有口径，不另立排序）**：工位序 = `Setup.seq` 升序（12 篇
// §3.1 排序键的**首键**：不同装夹不能混排——一次装夹是一次坐标与夹具的绑定）；
// 工位内的工序序 = `Group.seq` → `Operation.seq` → 工序号（与 `sOrderCmp` 同一
// 套键；公共头 `Workflow.h:197-206` 的注记）；**最后一级兜底 = 调用方给定数组
// 的下标** ⇒ 键**全序** ⇒ 计划与遍历顺序无关（P6 确定性）。
struct XnStationRec {
    XnHandle setup;     ///< 所属装夹句柄（工位的**身份**）
    int32_t  setupSeq;  ///< 装夹顺序（工位排序键第一级）
    int32_t  groupSeq;  ///< 组顺序（工位内排序键第二级）
    int32_t  opSeq;     ///< 工序顺序（工位内排序键第三级）
    int32_t  opNumber;  ///< 工序号（工位内排序键第四级；`sOrderCmp` 的兜底键）
    int32_t  callerIdx; ///< 调用方给定数组中的下标（**最终**兜底键 ⇒ 键全序）
};

/// 工位计划的排序键比较（工位序 → 工位内序 → 调用方下标；全等则保持原序）。
///
/// @note **同一 `Setup.seq` 的两个不同装夹**：装夹序相同 ⇒ 用**装夹句柄**定序。
///       装夹序本应唯一（否则"装夹顺序"本身无意义），但数据未规范化时**必须**
///       给出一个**确定**的序（P6：同一输入连跑两次必须逐字节相同）⇒ 句柄是
///       唯一稳定身份，天然可作兜底键。
int32_t sStationCmp(const XnStationRec& a, const XnStationRec& b)
{
    if (a.setupSeq != b.setupSeq) {
        return (a.setupSeq < b.setupSeq) ? -1 : 1;
    }
    if (a.setup != b.setup) {
        return (a.setup < b.setup) ? -1 : 1;
    }
    if (a.groupSeq != b.groupSeq) {
        return (a.groupSeq < b.groupSeq) ? -1 : 1;
    }
    if (a.opSeq != b.opSeq) {
        return (a.opSeq < b.opSeq) ? -1 : 1;
    }
    if (a.opNumber != b.opNumber) {
        return (a.opNumber < b.opNumber) ? -1 : 1;
    }
    if (a.callerIdx != b.callerIdx) {
        return (a.callerIdx < b.callerIdx) ? -1 : 1;
    }
    return 0;
}

/// 工位计划的插入排序（稳定、确定性、无额外分配）。
void sSortStations(XnStationRec* recs, int32_t n)
{
    for (int32_t i = 1; i < n; ++i) {
        const XnStationRec cur = recs[i];
        int32_t j = i - 1;
        while (j >= 0 && sStationCmp(recs[j], cur) > 0) {
            recs[j + 1] = recs[j];
            --j;
        }
        recs[j + 1] = cur;
    }
}

/// 装配的**逐工序**工作项（按**排序后**的下标索引 ⇒ 与排序同步、无需再置换）。
///
/// @note 与**站位记录**（`sSortStations` 置换的那一份）**平行**存放：工作项若混在
///       记录里会被一起置换；分开放 ⇒ 索引口径清晰。
struct XnAsmInfo {
    int32_t nMoves; ///< 该工序的 Move 数（0 = 空刀路 ⇒ 不产 Move）
    int32_t isMark; ///< 1 = 该工序的**第一条 Move** 是本工位的**标记落点**
    int32_t toolNo; ///< 该工序的**刀号（T 号）**；0 = **查不到** ⇒ 不写（`tool` 保持 0）
};

/// 逐工序取装夹归属（**只走 L5 的读入口**：不碰存储层载荷）⇒ 填 `recs`。
///
/// @note **rev6（W125）**：本助手由 `XnWorkflow_PlanStations`（rev5）与
///       `XnWorkflow_AssembleStations`（rev6）**共用** ⇒ 两者的"装夹归属"口径
///       **必然一致**。若二者各写一份，计划里的工位号与装配出的标记序就会分叉
///       ⇒ 那正是 W118 §2.5 的危害（标记序 == 工位表序这条不变量被打破）。
/// @param[in]  part 分区号。
/// @param[in]  ops  工序句柄数组。
/// @param[in]  nOps 数组长度。
/// @param[out] recs 接收站位记录（长度 = `nOps`；**由调用方预分配**）。
/// @return XnStatus 成功返回 `XN_OK`；`XN_BAD_PARAM`（空句柄）；
///         `XN_STALE_HANDLE`（句柄**悬空**——**原样传播**，rev7/W152）；
///         `XN_WRONG_PARTITION`（句柄**属别的分区**——与"悬空"是**两种病因**）。
/// @note **rev7（W152）**：本助手**原样传播** L5 读入口的失败码（`XN_STALE_HANDLE`
///       / `XN_WRONG_PARTITION`）⇒ **调用方各自决定对外的错误码**：计划 / 装配两个
///       既有入口按**其既有文档**把"悬空"报成 `XN_BAD_PARAM`（**对外行为逐字
///       不变**）；新的**缺口对账**入口则**原样传播** `XN_STALE_HANDLE`（宿主需要
///       能分辨"悬空"与"跨分区"两种病因）。**归属口径本身一字未动**。
XnStatus sCollectStationRecs(int32_t part, const XnHandle* ops, int32_t nOps, XnStationRec* recs)
{
    for (int32_t i = 0; i < nOps; ++i) {
        const XnHandle op = ops[i];
        if (op == XN_HANDLE_NULL) {
            return XN_BAD_PARAM;               // 空句柄：非法入参
        }
        if (XN_HANDLE_PARTITION(op) != part) {
            return XN_WRONG_PARTITION;         // 真实病因：跨分区引用（D-58/D-69）
        }
        XnOperation o;
        const XnStatus stOp = XnOperation_Ask(op, &o);
        if (stOp != XN_OK) {
            return stOp;                        // 句柄悬空 ⇒ XN_STALE_HANDLE（**原样传播**）
        }
        XnGroup g;
        const XnStatus stGrp = XnGroup_Ask(o.group, &g);
        if (stGrp != XN_OK) {
            return stGrp;                       // 同上（悬空 / 跨分区）
        }
        XnSetup s;
        const XnStatus stSetup = XnSetup_Ask(g.setup, &s);
        if (stSetup != XN_OK) {
            return stSetup;                     // 同上（悬空 / 跨分区）
        }
        recs[i].setup = g.setup;
        recs[i].setupSeq = s.seq;
        recs[i].groupSeq = g.seq;
        recs[i].opSeq = o.seq;
        recs[i].opNumber = o.number;
        recs[i].callerIdx = i;
    }
    return XN_OK;
}

/// 工序在排序结果中的下标（找不到 ⇒ -1）。
int32_t sIndexOfOp(const XnOpOrder* ord, XnHandle op)
{
    if (ord == nullptr) {
        return -1;
    }
    for (int32_t i = 0; i < ord->nItems; ++i) {
        if (ord->items[i].op == op) {
            return i;
        }
    }
    return -1;
}

/// 条件不成立的说明（固定字面量 ⇒ 借用视图恒有效）。
///
/// **形参收原始整数**（`int32_t`）而**不收枚举**（D-109 ③；W204 在
/// `src/Motion/Toolpath.cpp` 的先例）：调用点传的是**按位取出**的整数值 ⇒
/// 调用点**不发生** lvalue-to-rvalue 转换 ⇒ 链路上没有枚举值的读取。
/// `switch` 的分支标签是枚举常量 ⇒ 转成整型比较，对**域内**取值**逐位等价**
/// 于改前的枚举 `switch`。
const char* sCondDetail(int32_t dimRaw)
{
    switch (dimRaw) {
        case XN_COND_MATERIAL:  return "material condition not met";
        case XN_COND_MACHINE:   return "machine condition not met";
        case XN_COND_STOCKTYPE: return "stock type condition not met";
        case XN_COND_STOCKDIM:  return "stock dimension condition not met";
        default:                return "condition not met";
    }
}

/// 判据维度是否为**数值维度**（数值维度才允许 GE / LE；与 `Template.cpp` 的
/// 同名助手**同一语义**——本处只复制"维度分类"这一**纯枚举判据**，条件求值
/// 本身仍单点实现在 XnPlan_CondHolds（`Template.cpp`）里，避免两处语义漂移）。
bool sCondDimIsNumeric(const XnCondDim& dim)
{
    const int32_t dimRaw = sEnumRaw(dim);        // **按位取值**（不读枚举值）
    return (dimRaw == XN_COND_STOCKTYPE) || (dimRaw == XN_COND_STOCKDIM);
}

/// 判定条件维度枚举是否在**登记值域**内（**按整数值判**）。
///
/// **口径**——与 `Template.cpp` 的同类守卫**同一集合**（`XN_COND_NONE` ..
/// `XN_COND_STOCKDIM`）。⚠️ **含 `XN_COND_NONE`**（= 0）：`XnWorkflow.h` 的
/// `XnOpCondition.cond.dim` 明写「`dim` 为 `XN_COND_NONE` 表示无条件 ⇒ 恒执行」
/// ⇒ 本入口**既有行为**（NONE ⇒ 跳过该判据）**一字不动**（D-102 ①）；本守卫
/// 只拒**登记值之外**的取值。（`Template.cpp` 那条路径把 NONE 当哨兵拒绝——
/// 两条路径的既有语义**本就不同**，本波**不动**它。）
bool sValidCondDimRaw(int32_t raw)
{
    switch (raw) {
    case XN_COND_NONE:
    case XN_COND_MATERIAL:
    case XN_COND_MACHINE:
    case XN_COND_STOCKTYPE:
    case XN_COND_STOCKDIM:
        return true;
    default:
        return false;
    }
}

/// 机床的旋转关节数（判定五轴联动能力）。
int32_t sRotaryJoints(const XnMachine& m)
{
    int32_t nRot = 0;
    for (int32_t i = 0; i < m.chain.nJoints && i < 6; ++i) {
        if (m.chain.joints[i].type == XN_JOINT_ROTARY) {
            ++nRot;
        }
    }
    return nRot;
}

}  // namespace

// ── 层内内部入口：条件求值（与模板的条件覆盖共用同一套语义）───────────────
//
// **不进公共头**：它是 L11 内部的共享机制，不是对外契约（同 Strategy 族入口
//   的处置方式——公共头是冻结的 ABI 面，层内协作符号只在本层可见）。
// **声明在文件作用域**（不放匿名命名空间内）：`extern "C"` 声明必须指向**外部
//   实体**，放进匿名命名空间会让读者误以为它是本 TU 的内部副本。
extern "C" int32_t XnPlan_CondHolds(const XnCond* c, const XnResolveCtx* ctx);

// ── 层内协作入口（L5 侧）：写工序属性上的**跳过原因**（**不进公共头**）─────
//
// **为什么需要它**：D-42 裁定跳过原因是**持久语义**——`skipReason` 字段落在
// **L5** 的工序属性上，而 L5 **不得**依赖 L11（依赖只向下）⇒ L11 无法直接
// 改写 L5 的实体载荷。本符号是 L5 暴露给 L11 的**唯一**合法写路径
// （实现见 src/Setup/Setup.cpp）。
// **声明在文件作用域**（不放匿名命名空间内）：`extern "C"` 声明必须指向**外部
// 实体**，放进匿名命名空间会让读者误以为它是本 TU 的内部副本。
extern "C" XnStatus XnSetup_SetOperationSkipReason(XnHandle h, int32_t reason);

namespace {

/// 自动落库跳过原因：**只升不降**（已记录的更强原因不被弱原因覆盖）。
///
/// @note 显式入口（`XnWorkflow_SetSkip`）**无条件**写入——那是调用方的明确
///       决定；本辅助只服务于**引擎自身的判定**，故取"只升不降"以免弱判据
///       覆盖强判据（例如：已记"用户抑制"的工序，不该被后来的"无刀在库"改写）。
/// @note 落库失败（句柄悬空）**不静默**：本辅助的失败交由调用点按纪律处理。
XnStatus sRecordSkip(XnHandle op, XnSkipReason reason)
{
    const XnSkipReason cur = sSkipReasonOf(op);
    if (sSkipRankRaw(sEnumRaw(cur)) >= sSkipRankRaw(sEnumRaw(reason))) {
        return XN_OK;                           // 已有更强或同等的原因
    }
    return XnWorkflow_SetSkip(op, reason, nullptr);
}

}  // namespace

// ── 按三级排序键排出一装夹的工序次序（被抑制的工序仍出现在结果里）────────
//
// **rev5（栈帧收敛）**：组句柄表与工序句柄表原是 `XnHandle[256]` **栈数组**
// （各 2 KiB ⇒ 本帧 4752 B）⇒ 改为**两段式枚举**：先问需求数，再**按需求数**取
// ——需求数 ≤ 32 时用**栈上小块**（零分配），超出才从 **Arena** 取（本入口本就
// 用 Arena 分配结果数组）⇒ 帧降到百字节级。
// ★ **超限语义照旧**：组数 > `kWfMaxGroups`（256）或单组工序数 > `kWfMaxOps`
//   （256）⇒ `XN_OVERFLOW`（两段式契约：需求数写在计数里）——原实现是"以
//   cap=256 调用被拒"，本次是"先问需求数、超上限即报溢出"⇒ **对外错误码一致**，
//   且**检出点仍在同一处**（逐组处理途中 ⇒ 前面各组已落的跳过记账照旧）。
extern "C" XnStatus XnWorkflow_Order(XnHandle setup, XnArena* arena, XnOpOrder** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(setup);
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    XnSetup s;
    const XnStatus stSetup = XnSetup_Ask(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
    }

    /* 枚举 Group（两段式：先问需求数，再按需求数取）。*/
    XnHandle stackGroups[kWfStackGroups];
    XnHandle* groups = stackGroups;
    int32_t nGroups = 0;
    XnStatus st = XnSetup_EnumerateGroups(part, setup, nullptr, 0, &nGroups);
    if (st == XN_OVERFLOW) {
        if (nGroups > kWfMaxGroups) {
            return XN_OVERFLOW;               // 需求数见 nGroups（同原语义）
        }
        if (nGroups > kWfStackGroups) {
            groups = nullptr;
            const XnStatus stGroups = sAllocArray<XnHandle>(arena, nGroups, &groups);
            if (stGroups != XN_OK) {
                return stGroups;
            }
        }
        st = XnSetup_EnumerateGroups(part, setup, groups, nGroups, &nGroups);
        if (st != XN_OK) {
            return st;                       // XN_OVERFLOW（需求数见 nGroups）
        }
    } else if (st != XN_OK) {
        return st;                           // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }

    /* 统计工序总数（决定 Arena 分配量）＋ **单组最大工序数**（决定句柄缓冲容量）。*/
    int32_t nOpsTotal = 0;
    int32_t maxOps = 0;
    for (int32_t g = 0; g < nGroups; ++g) {
        int32_t nOps = 0;
        const XnStatus stOps = XnGroup_EnumerateOperations(part, groups[g], nullptr, 0,
                                                           &nOps);
        if (stOps == XN_OVERFLOW) {
            nOpsTotal += nOps;
            if (nOps > maxOps) {
                maxOps = nOps;
            }
            continue;
        }
        if (stOps != XN_OK) {
            return stOps;
        }
        nOpsTotal += nOps;
        if (nOps > maxOps) {
            maxOps = nOps;
        }
    }

    XnOpOrderItem* items = nullptr;
    int32_t* opNumbers = nullptr;
    if (nOpsTotal > 0) {
        const XnStatus stAlloc = sAllocArray<XnOpOrderItem>(arena, nOpsTotal, &items);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
        const XnStatus stNums = sAllocArray<int32_t>(arena, nOpsTotal, &opNumbers);
        if (stNums != XN_OK) {
            return stNums;
        }
    }

    /* 工序句柄缓冲：**一块**（容量 = 单组最大工序数）；小规模走栈、大规模走 Arena。*/
    XnHandle stackOps[kWfStackOps];
    XnHandle* opsBuf = stackOps;
    int32_t opsCap = kWfStackOps;
    if (maxOps > kWfStackOps) {
        opsBuf = nullptr;
        const XnStatus stBuf = sAllocArray<XnHandle>(arena, maxOps, &opsBuf);
        if (stBuf != XN_OK) {
            return stBuf;
        }
        opsCap = maxOps;
    }

    int32_t w = 0;
    for (int32_t g = 0; g < nGroups; ++g) {
        XnGroup grp;
        const XnStatus stGrp = XnGroup_Ask(groups[g], &grp);
        if (stGrp != XN_OK) {
            return stGrp;                     // XN_STALE_HANDLE
        }
        int32_t nOps = 0;
        XnStatus stOps = XnGroup_EnumerateOperations(part, groups[g], nullptr, 0, &nOps);
        if (stOps == XN_OVERFLOW) {
            if (nOps > kWfMaxOps) {
                return XN_OVERFLOW;           // 需求数见 nOps（同原语义）
            }
            stOps = XnGroup_EnumerateOperations(part, groups[g], opsBuf, opsCap, &nOps);
            if (stOps != XN_OK) {
                return stOps;
            }
        } else if (stOps != XN_OK) {
            return stOps;
        }
        for (int32_t k = 0; k < nOps; ++k) {
            XnOperation op;
            const XnStatus stOp = XnOperation_Ask(opsBuf[k], &op);
            if (stOp != XN_OK) {
                return stOp;                  // XN_STALE_HANDLE
            }
            /* **无刀在库**的判定：工序所需的刀具在实体表里取不到（已被删除 /
             *  从未在位）⇒ 这道工序**跑不了**。判据是"刀具实体不可读"——本层
             *  没有"刀库在位表"这一契约，故以刀具实体的可读性为准（**如实
             *  登记**：刀具被删与刀库无刀在本层不可区分）。*/
            if (op.enabled != 0 && !sToolAvailable(op.tool)) {
                (void)sRecordSkip(opsBuf[k], XN_SKIP_NO_TOOL);
            }
            XnOpOrderItem& it = items[w];
            it.op = opsBuf[k];
            it.tool = op.tool;
            it.setupSeq = s.seq;
            it.groupSeq = grp.seq;
            it.opSeq = op.seq;
            it.enabled = op.enabled;
            it.skipReason = sEffectiveReason(opsBuf[k], op);
            opNumbers[w] = op.number;
            ++w;
        }
    }
    sSortOrder(items, opNumbers, w);

    XnOpOrder* order = nullptr;
    const XnStatus stOrder = sAllocArray<XnOpOrder>(arena, 1, &order);
    if (stOrder != XN_OK) {
        return stOrder;
    }
    order->structSize = static_cast<int32_t>(sizeof(XnOpOrder));
    order->nItems = w;
    order->items = items;
    *out = order;
    return XN_OK;
}

// ── 按四类约束检查一道工序次序（"查不出"与"没问题"必须可区分）────────────
extern "C" XnStatus XnWorkflow_Check(XnHandle setup, const XnOpOrder* order,
                                     const XnOpRequirement* reqs, int32_t nReqs,
                                     XnArena* arena, XnWfReport** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nReqs < 0 || (reqs == nullptr && nReqs > 0)) {
        return XN_BAD_PARAM;
    }
    XnSetup s;
    const XnStatus stSetup = XnSetup_Ask(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
    }

    /* 序未给出 ⇒ 先按默认键排再检查（临时 Arena，检查完即释放）。*/
    XnArena* tmp = nullptr;
    const XnOpOrder* ord = order;
    if (ord == nullptr) {
        XnStatus st = XnArena_Create(&tmp, nullptr);
        if (st != XN_OK) {
            return st;
        }
        XnOpOrder* gen = nullptr;
        st = XnWorkflow_Order(setup, tmp, &gen);
        if (st != XN_OK) {
            XnArena_Destroy(tmp);
            return st;
        }
        ord = gen;
    }

    /* 违反数组按上界分配（实际条数见 nViolations；多余槽位零初始化）。*/
    const int32_t maxV = 1 + ord->nItems + 3 * nReqs;
    XnWfViolation* viols = nullptr;
    const XnStatus stViol = sAllocArray<XnWfViolation>(arena, maxV, &viols);
    if (stViol != XN_OK) {
        XnArena_Destroy(tmp);
        return stViol;
    }
    int32_t nViol = 0;
    int32_t nUndet = 0;

    /* ① 残料依赖：**判不了**（需区域级余量查询，L5 只给统计量）⇒ 计入未判定，
     *    绝不计入"无违反"（把"查不出"报成"没问题"是假绿）。*/
    nUndet += ord->nItems;

    /* ② 刀具冲突：同一装夹内连续工序的换刀次数。*/
    {
        int32_t nChanges = 0;
        int32_t nDistinct = 0;
        XnHandle prev = XN_HANDLE_NULL;
        bool havePrev = false;
        for (int32_t i = 0; i < ord->nItems; ++i) {
            if (ord->items[i].enabled == 0) {
                continue;                   // 被抑制的工序不参与换刀统计
            }
            const XnHandle t = ord->items[i].tool;
            if (!havePrev || t != prev) {
                ++nChanges;
                prev = t;
                havePrev = true;
            }
            bool seen = false;
            for (int32_t j = 0; j < i; ++j) {
                if (ord->items[j].enabled != 0 && ord->items[j].tool == t) {
                    seen = true;
                    break;
                }
            }
            if (!seen) {
                ++nDistinct;
            }
        }
        if (nChanges > nDistinct) {
            XnWfViolation& v = viols[nViol];
            v.kind = XN_WFC_TOOL;
            v.sev = XN_WFSEV_WARN;
            v.opIndex = -1;
            v.detail = "tool changes exceed the lower bound (distinct tool count)";
            ++nViol;
        }
    }

    /* ③ 毛坯余量：留量应单调收敛（粗→半精→精）；偏离判**警告**不判错误。*/
    {
        double prevAllow = 0.0;
        bool havePrev = false;
        for (int32_t i = 0; i < ord->nItems; ++i) {
            if (ord->items[i].enabled == 0) {
                continue;
            }
            XnOperation op;
            if (XnOperation_Ask(ord->items[i].op, &op) != XN_OK) {
                continue;
            }
            if (havePrev && op.stockAllow > prevAllow) {
                XnWfViolation& v = viols[nViol];
                v.kind = XN_WFC_STOCKALLOW;
                v.sev = XN_WFSEV_WARN;
                v.opIndex = i;
                v.detail = "stock allowance does not converge monotonically";
                ++nViol;
            }
            prevAllow = op.stockAllow;
            havePrev = true;
        }
    }

    /* ④ 机床能力：策略所需能力机床须支持。
     *
     * **跳过原因落库**（D-42）：
     *   · 硬约束冲突（`XN_WFSEV_ERROR`：机床能力不足）⇒ `XN_SKIP_CONSTRAINT`
     *     ——这道工序在这台机床上**跑不了**（会撞刀 / 会超额定），是"约束未解"。
     *   · **判据不可得**（机床能力表缺项 / 机床读不到）⇒ `XN_SKIP_UNRESOLVED`
     *     ——**未判定 ≠ 无违反**，绝不可写成 `XN_SKIP_NONE`（那是假绿）。
     * 落库只升不降（`sRecordSkip`）：已记录的更强原因不被弱判据覆盖。*/
    {
        XnMachine m;
        const bool haveMachine = (XnMachine_Ask(s.machine, &m) == XN_OK);
        for (int32_t i = 0; i < nReqs; ++i) {
            const int32_t idx = sIndexOfOp(ord, reqs[i].op);
            if (reqs[i].needOrient != 0) {
                if (!haveMachine) {
                    ++nUndet;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_UNRESOLVED);
                } else if (m.spindle.orientable == 0) {
                    XnWfViolation& v = viols[nViol];
                    v.kind = XN_WFC_MACHINE;
                    v.sev = XN_WFSEV_ERROR;
                    v.opIndex = idx;
                    v.detail = "machine does not support spindle orientation";
                    ++nViol;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_CONSTRAINT);
                }
            }
            if (reqs[i].need5Axis != 0) {
                if (!haveMachine) {
                    ++nUndet;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_UNRESOLVED);
                } else if (sRotaryJoints(m) < 3) {
                    XnWfViolation& v = viols[nViol];
                    v.kind = XN_WFC_MACHINE;
                    v.sev = XN_WFSEV_ERROR;
                    v.opIndex = idx;
                    v.detail = "machine lacks 5-axis linkage capability";
                    ++nViol;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_CONSTRAINT);
                }
            }
            if (reqs[i].needProbe != 0) {
                ++nUndet;                    // 机床模型无测头字段 ⇒ 判不了
                (void)sRecordSkip(reqs[i].op, XN_SKIP_UNRESOLVED);
            }
        }
    }

    XnWfReport* rep = nullptr;
    const XnStatus stRep = sAllocArray<XnWfReport>(arena, 1, &rep);
    if (stRep != XN_OK) {
        XnArena_Destroy(tmp);
        return stRep;
    }
    rep->structSize = static_cast<int32_t>(sizeof(XnWfReport));
    rep->nViolations = nViol;
    rep->nUndetermined = nUndet;
    rep->violations = viols;
    *out = rep;
    XnArena_Destroy(tmp);
    return XN_OK;
}

// ── 抑制或恢复一道工序（**只改标志，保留全部参数**）───────────────────────
extern "C" XnStatus XnWorkflow_SetEnabled(XnHandle op, int32_t enabled)
{
    if (op == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    /* L5 的写入口只改 `enabled` 标志，不触碰任何工艺参数（抑制 ≠ 删除）。*/
    const XnStatus stSet = XnOperation_SetEnabled(op, enabled);
    if (stSet != XN_OK) {
        return stSet;
    }
    /* **跳过原因随抑制落库**（D-42）：抑制 ⇒ `XN_SKIP_DISABLED`（用户意图）；
     * 恢复 ⇒ `XN_SKIP_NONE`（取消跳过——冻结头："`XN_SKIP_NONE` = 取消跳过"）。
     * 恢复时复位而非保留旧值：旧的系统判定（条件 / 无刀 / 约束）**已经过期**，
     * 须由下一轮判定重写；留着旧的"用户抑制"更糟（工序明明在跑，却写着被抑制）。
     * 注意：这**只清原因、不碰参数**——参数是工艺资产（12 篇 §3.2）。*/
    return XnWorkflow_SetSkip(op, (enabled != 0) ? XN_SKIP_NONE : XN_SKIP_DISABLED,
                               nullptr);
}

// ── 记录一道工序的跳过原因（**保留全部参数**）──────────────────────────────
//
// **本层唯一的落库入口**（D-42）：各判定点经它落库，落库与判定**分离**
// （12 篇 §7：机制与决策分离）。**两处载体，语义不同、不合并**：
//   · **持久**：工序属性上的 `skipReason`（L5，随工程文件持久化）——"这步为什么
//     没跑"必须**重启后仍答得出来**，否则只剩一道空洞的缺口。
//   · **不持久**：本层的说明文本侧表（`detail`）——Plan 层的运行时说明。
extern "C" XnStatus XnWorkflow_SetSkip(XnHandle op, XnSkipReason reason,
                                        const char* detail)
{
    if (op == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    /* **按位取值**（D-109 ③）：枚举的值域只含它列出的那几个值 ⇒ **读取**越界
       枚举对象本身即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷对象
       表示（字节），不做枚举转换 ⇒ 对越界值安全。判据与错误码**一律不动**。 */
    const int32_t reasonRaw = sEnumRaw(reason);
    if (reasonRaw < XN_SKIP_NONE || reasonRaw > XN_SKIP_UNRESOLVED) {
        return XN_BAD_PARAM;                     // 非法枚举值
    }
    XnOperation o;
    const XnStatus st = XnOperation_Ask(op, &o);
    if (st != XN_OK) {
        return st;                          // XN_STALE_HANDLE
    }
    /* ① **持久载体**：回写工序属性上的跳过原因（L5 的层内写入口）。
     *    回写失败 ⇒ **不得报成功**（"落库失败却返回成功"= 假绿）；此时侧表
     *    也**不动**（两处载体不允许一个成一、一个不成）。*/
    const XnStatus stWrite = XnSetup_SetOperationSkipReason(op, reasonRaw);
    if (stWrite != XN_OK) {
        return stWrite;                      // XN_STALE_HANDLE / XN_BAD_PARAM
    }
    /* ② **不持久载体**：说明文本（`detail`）。取消跳过（`XN_SKIP_NONE`）⇒
     *    一并清掉说明，免得留下与现状矛盾的旧文字。*/
    for (int32_t i = 0; i < s_skipCount; ++i) {
        if (s_skips[i].used != 0 && s_skips[i].op == op) {
            s_skips[i].detail = (reasonRaw == XN_SKIP_NONE) ? nullptr : detail;
            return XN_OK;
        }
    }
    if (reasonRaw == XN_SKIP_NONE) {
        return XN_OK;                        // 无需登记说明
    }
    if (s_skipCount >= kWfMaxSkipRows) {
        return XN_OVERFLOW;                 // 侧表已满（**原因已落库**）
    }
    s_skips[s_skipCount].op = op;
    s_skips[s_skipCount].detail = detail;
    s_skips[s_skipCount].used = 1;
    ++s_skipCount;
    return XN_OK;
}

// ── 按上下文求值工序条件，得出逐工序的跳过判定（**只读**）────────────────
extern "C" XnStatus XnWorkflow_Evaluate(XnHandle setup, const XnOpCondition* conds,
                                        int32_t nConds, const XnResolveCtx* ctx,
                                        XnArena* arena, XnSkipSet** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nConds < 0 || (conds == nullptr && nConds > 0)) {
        return XN_BAD_PARAM;
    }
    XnSetup s;
    const XnStatus stSetup = XnSetup_Ask(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
    }
    /* **第三类浮点入参（D-94）**：`ctx->stockDim` 与条件表里的**数值阈值**
       （`cond.num`）参与条件判据求值（共享的 XnPlan_CondHolds）⇒ `NaN` 与
       任何值的比较**恒为 false** ⇒ `>=` / `<=` 判据**恒不成立** ⇒ 条件恒不成立
       ⇒ **该工序被静默跳过**（漏报 ⇒ 过切侧）；`!=` **恒成立** ⇒ 反向地误判成立。
       守卫**落在本入口**（**不改**共享助手 XnPlan_CondHolds 的签名：它返回
       `int32_t`，承载不了错误码 ⇒ 改签名会波及别的调用方）。
       置于**既有守卫之后、任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。*/
    if (ctx != nullptr && !isfinite(ctx->stockDim)) {
        return XN_BAD_PARAM;                // 形态非法：NaN / ±Inf
    }
    for (int32_t i = 0; i < nConds; ++i) {
        /* **枚举值域守卫（W210）**：`conds[i].cond.dim` 是**公共结构 `XnCond` 的
           字段**、宿主**可构造**（本入口的条件表由**调用方**给出）⇒ 域外取值
           **一读即 UB**（D-109 ③）⇒ 必须在**任何读取之前**按位取值（`sEnumRaw`）
           并判域。域外 ⇒ `XN_BAD_PARAM`（**只报错、绝不修正**：不钳位、不换缺省
           ——`00 篇` §3.3 禁"自动修正"）。置于**任何落笔之前**（本入口的落笔在
           下方 Arena 分配与 `*out = set`）⇒ 失败时 `*out` 逐字节未改写；
           合法入参逐位不变。 */
        const int32_t dimRaw = sEnumRaw(conds[i].cond.dim);   // **按位取值**（不读枚举值）
        if (!sValidCondDimRaw(dimRaw)) {
            return XN_BAD_PARAM;            // 枚举值域外 ⇒ 形态非法
        }
        if (sCondDimIsNumeric(conds[i].cond.dim) && !isfinite(conds[i].cond.num)) {
            return XN_BAD_PARAM;            // 形态非法：NaN / ±Inf
        }
    }
    int32_t nSkip = 0;
    for (int32_t i = 0; i < nConds; ++i) {
        const int32_t dimRaw = sEnumRaw(conds[i].cond.dim);   // **按位取值**（不读枚举值）
        if (dimRaw == XN_COND_NONE) {
            continue;                        // 无条件 ⇒ 恒执行
        }
        if (XnPlan_CondHolds(&conds[i].cond, ctx) == 0) {
            ++nSkip;                         // 条件不成立 ⇒ 该工序跳过
        }
    }
    XnOpSkip* items = nullptr;
    if (nSkip > 0) {
        const XnStatus stAlloc = sAllocArray<XnOpSkip>(arena, nSkip, &items);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
    }
    int32_t w = 0;
    for (int32_t i = 0; i < nConds; ++i) {
        const int32_t dimRaw = sEnumRaw(conds[i].cond.dim);   // **按位取值**（不读枚举值）
        if (dimRaw == XN_COND_NONE) {
            continue;
        }
        if (XnPlan_CondHolds(&conds[i].cond, ctx) != 0) {
            continue;                        // 条件成立 ⇒ 执行
        }
        XnOpSkip& sk = items[w];
        sk.op = conds[i].op;
        sk.reason = XN_SKIP_CONDITION;
        sk.detail = sCondDetail(dimRaw);
        ++w;
    }
    XnSkipSet* set = nullptr;
    const XnStatus stSet = sAllocArray<XnSkipSet>(arena, 1, &set);
    if (stSet != XN_OK) {
        return stSet;
    }
    set->structSize = static_cast<int32_t>(sizeof(XnSkipSet));
    set->nItems = nSkip;
    set->items = items;
    *out = set;
    return XN_OK;
}

// ── 工位分段计划：按**装夹顺序**给工序分组并编号（**工位号由本层算**）────────
//
// **本入口只出元数据，不改 IR**：IR 侧已有 `XN_LINK_STATION`（`Motion/Toolpath.h`
// 的段级标记），但**引擎内无任何生产者**（W116 缺口 ⑥）⇒ 本层出计划，宿主照着
// 计划给 IR 打标记（"多工序 → 一条 IR"的拼接层尚不存在 ⇒ 打标动作在调用方）。
//
// **为什么工位号必须由本层算**（W118 §2.5 的危害实例）：装夹#1 原点 (0,0,0)、
// 装夹#2 原点 (120,0,0)；宿主若按**刀具号**排序 ⇒ 标记序 = [#2,#1] 而表序 =
// [#1,#2] ⇒ 写出器在 Move 0 切 G54（应是 G55）⇒ **NC 坐标系与实际装夹完全
// 反过来** ⇒ 偏 120.0 mm ⇒ 过切 / 撞夹具。⇒ **调用方不得自行编号**。
//
// **不自动修正**（铁律）：被抑制的工序（`enabled = 0`）**仍然参与装夹分组**——
// 它仍是一道工序；它的 `isNewStation` 仍按"该装夹的**第一道参与工序**"判定。
// 本层**不**替调用方决定"没 Move 就不算第一道"（本层看不到 Move）⇒ 只给元数据，
// 由调用方结合"该工序有没有 Move"决定打不打标。
extern "C" XnStatus XnWorkflow_PlanStations(int32_t part, const XnHandle* ops, int32_t nOps,
                                            XnStationPlanEntry* out, int32_t cap, int32_t* nOut)
{
    /* ── ① 入参校验（**任何落笔之前** ⇒ 失败时出参逐字节未改写） ────────── */
    if (part < 0 || nOps < 0 || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (ops == nullptr && nOps > 0) {
        return XN_BAD_PARAM;                   // 有条目却没数组
    }
    if (out == nullptr && cap > 0) {
        return XN_BAD_PARAM;                   // 有容量却没接收数组
    }

    /* ── ② 空程序：**合法状态**，不报错（空程序不是失败） ─────────────── */
    if (nOps == 0) {
        if (nOut != nullptr) {
            *nOut = 0;
        }
        return XN_OK;
    }

    /* ── ③ 逐工序取装夹归属（**只走 L5 的读入口**：不碰存储层载荷） ────── */
    XnArena* scratch = nullptr;               // 临时 Arena（用完即释放）
    XnStatus st = XnArena_Create(&scratch, nullptr);
    if (st != XN_OK) {
        return st;                             // XN_OOM
    }
    XnStationRec* recs = nullptr;
    st = sAllocArray<XnStationRec>(scratch, nOps, &recs);
    if (st != XN_OK) {
        XnArena_Destroy(scratch);
        return st;                             // XN_OOM（配额不足）
    }
    /* **共用** `sCollectStationRecs`（rev6/W125）：与装配入口**同一份**装夹归属
     * 口径 ⇒ 计划里的工位号与装配出的标记序**必然一致**。*/
    const XnStatus stRecs = sCollectStationRecs(part, ops, nOps, recs);
    if (stRecs != XN_OK) {
        XnArena_Destroy(scratch);
        /* **悬空 ⇒ `XN_BAD_PARAM`**（本入口的**既有**对外口径；rev7 前由共享助手
         * 直接给出该映射）⇒ **对外行为逐字不变**；跨分区 ⇒ `XN_WRONG_PARTITION`。*/
        return (stRecs == XN_STALE_HANDLE) ? XN_BAD_PARAM : stRecs;
    }

    /* ── ④ 排序（工位序 → 工位内序 → 调用方下标） ⇒ 计划按工位顺序排列 ── */
    sSortStations(recs, nOps);

    /* ── ⑤ 容量检查（**两段式失败契约**：需求数写 `nOut`；`out` 不改写） ── */
    if (cap < nOps) {
        if (nOut != nullptr) {
            *nOut = nOps;                       // **需求数**（不是写入数）
        }
        XnArena_Destroy(scratch);
        return XN_OVERFLOW;
    }

    /* ── ⑥ 落笔：逐工位编号 + 标出各工位的**第一道参与工序** ─────────── */
    int32_t station = -1;
    XnHandle curSetup = XN_HANDLE_NULL;
    for (int32_t k = 0; k < nOps; ++k) {
        const XnStationRec& r = recs[k];
        const bool newStation = (k == 0) || (r.setup != curSetup);
        if (newStation) {
            ++station;                          // 工位号：按装夹顺序连续编号（0 起）
            curSetup = r.setup;
        }
        out[k].structSize = static_cast<int32_t>(sizeof(XnStationPlanEntry));
        out[k].opIndex = r.callerIdx;           // 回指调用方给定数组的下标
        out[k].station = station;
        out[k].isNewStation = newStation ? 1 : 0;
        out[k].pad0 = 0;
    }
    if (nOut != nullptr) {
        *nOut = nOps;
    }
    XnArena_Destroy(scratch);
    return XN_OK;
}

// ── 工位程序装配：多道工序 → **一条** IR，并逐工位打 `XN_LINK_STATION` ────────
//
// **本入口关闭 rev5 登记的缺口 ⑦**（"宿主如何用这份计划打标"无契约）：拼接层与
// 打标一并落到本层 ⇒ 宿主**不再**需要自己拼 IR、自己决定打在哪条 Move 上。
//
// **为什么"拼接顺序由本层定"是硬要求**（W118 §2.5 的危害实例）：装夹#1 原点
// (0,0,0)、装夹#2 原点 (120,0,0)；宿主若按**刀具号**而不是按**装夹序**排序 ⇒
// 标记序 = [#2,#1] 而工位表序 = [#1,#2] ⇒ 写出器在 Move 0 切 G54（应是 G55）⇒
// **NC 坐标系与实际装夹反过来** ⇒ 偏 120.0 mm ⇒ 过切 / 撞夹具。⇒ 本入口**复用**
// `sStationCmp` / `sSortStations`（**不另立排序**）：装夹序 → 装夹句柄 → 组序 →
// 工序序 → 工序号 → 调用方下标（**全序** ⇒ 与遍历顺序无关，P6）。
//
// **标记落点 = 该工位在装配结果里的第一条 Move**（**含工位 0**）：`XN_LINK_STATION`
// 的语义是"工位序号 = 该标记在刀路中的**出现序号**，0 起"⇒ 标记的出现序必须
// **等于**工位号 ⇒ 工位 0 **也必须**带标记；否则写出器会在错误的坐标系上切 G54 族。
// **某工位若一条 Move 都不产**（其工序刀路全空）⇒ 该工位**无标记**（如实登记；
// **绝不**把标记打到别工位的刀位上——那是别工位的坐标系）。
//
// **只改那一条 `link` 与（必要时）`tool`**：除"每个新工位的第一条 Move"的 `link` 被置为
// `XN_LINK_STATION` 外，**不改动任何 Move 的任何其它字段**（坐标、刀轴、进给、
// 转速、补偿……一律**原样搬运**）；**唯一的另一个例外**是 `tool`（T 号）：当它
// **原值为 0** 时**补写**本工序的刀号（`XnOperation.tool` ⇒ `XnTool.number`），
// **原值非 0 者一律不改写**（⇒ CL 读入器 / 宿主已注入的刀号**不受影响**）；
// **查不到刀号时不写**（保持 0 = "不换刀"，**不臆造**）。
//
// **两遍**：
//   ① **预检遍（零写入）**：参数 / 句柄 / 刀路可读 / 排序 / 标记落点 / 本工序刀号
//      ⇒ 失败时 `out` **逐字节未改写**；
//   ② **落笔遍**：只 append（**不清空** `out`）。
// **落笔遍的半写（如实登记）**：落笔只可能因 **Arena 配额不足**（`XnToolpath_Push`
// 内部扩容）而中止 ⇒ 此时 `out` **可能已含部分 Move**。这是 IR 层 `XnToolpath_Push`
// 的**既有语义**（OOM 时已 push 的部分留在流里）⇒ 本入口**照此实现**，**不**新增
// 回滚机制（**不越权改 IR 层口径**）。另有一类理论上的中途失败：源 Move 在入流
// **之后**被调用方**改写**（`XnToolpath_At` 给的是**只读借用视图**）⇒ 写入门按
// 枚举域 / 轴长 / 半径判据拒收 ⇒ 同样半写；这属于**调用方违反只读契约**。
extern "C" XnStatus XnWorkflow_AssembleStations(int32_t part, const XnOpPathPair* items, int32_t nItems,
                                                XnToolpath* out, XnArena* arena)
{
    /* ── ① 入参校验（**任何落笔之前** ⇒ 失败时 `out` 逐字节未改写） ────────── */
    if (part < 0 || nItems < 0) {
        return XN_BAD_PARAM;
    }
    if (items == nullptr) {
        return XN_BAD_PARAM;                   // 无对应数组
    }
    if (out == nullptr) {
        return XN_BAD_PARAM;                   // 无接收刀路
    }
    for (int32_t i = 0; i < nItems; ++i) {
        /* `structSize`：**接受 0**（未设置，视同当前版本）**或** `sizeof`；其它值
         * 是**真正的版本错配** ⇒ 拒（**绝不**静默按旧布局解释）。*/
        const int32_t ss = items[i].structSize;
        if (ss != 0 && ss != static_cast<int32_t>(sizeof(XnOpPathPair))) {
            return XN_BAD_PARAM;
        }
    }
    if (nItems == 0) {
        return XN_OK;                          // 空程序：合法状态（不产 Move）
    }

    /* ── ② 工作区（**固定容量**：栈上小块优先，超出才借 Arena）────────────────
     * ★ **rev5（栈帧收敛）**：原实现把三张表放在**栈上**（`XnStationRec[256]` +
     *   `XnHandle[256]` + `XnAsmInfo[256]` ≈ 13 KiB）⇒ 本帧 **13728 B** ⇒ 宿主
     *   线程栈（可能只有 64 KB）上直接溢出 ⇒ 改为：**栈上只留**
     *   `kWfStackStationItems` 项，超出则借 **Arena**。
     * ★ **借谁的 Arena**：调用方给了 `arena` ⇒ 用它（**正是该参数的用途**——
     *   公共头写明 "Arena（用于装配过程中的临时分配；可空）"）⇒ **零 malloc**；
     *   调用方**没给** ⇒ 建**局部 Arena**（用完即释放；与本文件
     *   `XnWorkflow_PlanStations` / `XnWorkflow_ReportStationGaps` **同一模式**，
     *   也是台账 D-259 对"无 `arena` 形参"的**先例**）。
     * ★ **对外行为逐位不变**：本层固定上限仍是 `kWfMaxStationItems`（256）⇒
     *   "工序数超上限且未提供 `arena` ⇒ `XN_BAD_PARAM`"（公共头 `@retval` 的**既有**
     *   承诺）照旧；≤ 256 且未提供 `arena` ⇒ 仍是 `XN_OK`（**不新增失败**，
     *   只多一条仅内存枯竭可达的 `XN_OOM`——局部 Arena 建不出来时）。
     */
    XnWfArenaGuard guard;                      // 局部 Arena 的自动释放（RAII）
    XnStationRec stackRecs[kWfStackStationItems];
    XnHandle     stackOps[kWfStackStationItems];
    XnAsmInfo    stackInfos[kWfStackStationItems];
    XnStationRec* recs  = stackRecs;
    XnHandle*     ops   = stackOps;
    XnAsmInfo*    infos = stackInfos;
    if (nItems > kWfStackStationItems) {
        XnArena* ws = arena;
        if (ws == nullptr) {
            if (nItems > kWfMaxStationItems) {
                /* 超上限且**未提供 Arena** ⇒ 报**参数非法**。**不**报 `XN_OVERFLOW`：
                 * 本入口**无"需求数"出参** ⇒ 两段式失败契约（`XN_OVERFLOW` 必须写出
                 * 需求数）**无法履行** ⇒ 只能报 `XN_BAD_PARAM`。*/
                return XN_BAD_PARAM;
            }
            XnArena* scratch = nullptr;       // 临时 Arena（用完即释放）
            const XnStatus stScratch = XnArena_Create(&scratch, nullptr);
            if (stScratch != XN_OK) {
                return stScratch;             // XN_OOM
            }
            guard.Attach(scratch);
            ws = scratch;
        }
        XnStatus stAlloc = sAllocArray<XnStationRec>(ws, nItems, &recs);
        if (stAlloc != XN_OK) {
            return stAlloc;                   // XN_OOM（配额不足）
        }
        stAlloc = sAllocArray<XnHandle>(ws, nItems, &ops);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
        stAlloc = sAllocArray<XnAsmInfo>(ws, nItems, &infos);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
    }
    for (int32_t i = 0; i < nItems; ++i) {
        ops[i] = items[i].op;                   // 工序句柄（装夹归属的查询键）
    }

    /* ── ③ 装夹归属（**与工位计划同一份实现** ⇒ 两者的工位口径必然一致） ─── */
    const XnStatus stRecs = sCollectStationRecs(part, ops, nItems, recs);
    if (stRecs != XN_OK) {
        /* **悬空 ⇒ `XN_BAD_PARAM`**（本入口的**既有**对外口径；rev7 前由共享助手
         * 直接给出该映射）⇒ **对外行为逐字不变**；跨分区 ⇒ `XN_WRONG_PARTITION`。*/
        return (stRecs == XN_STALE_HANDLE) ? XN_BAD_PARAM : stRecs;
    }

    /* ── ④ 排序（**复用** `sSortStations`）⇒ 拼接顺序**由本层定** ────────── */
    sSortStations(recs, nItems);

    /* ── ⑤ 预检遍（**零写入**）：刀路可读 + 算出标记落点 + 取本工序刀号 ───── */
    XnHandle curSetup = XN_HANDLE_NULL;
    int32_t stationOpen = 0;
    int32_t pendingMark = 0;                   // 1 = 本工位尚待打标记
    for (int32_t k = 0; k < nItems; ++k) {
        const XnStationRec& r = recs[k];
        const int32_t newStation = (stationOpen == 0) || (r.setup != curSetup);
        if (newStation != 0) {
            curSetup = r.setup;
            stationOpen = 1;
            pendingMark = 1;                    // 新工位 ⇒ 重新待打标记
        }
        const XnToolpath* p = items[r.callerIdx].path;
        int32_t cnt = 0;
        if (p != nullptr) {
            cnt = XnToolpath_Count(p);
            for (int32_t i = 0; i < cnt; ++i) {
                const XnMove* mv = nullptr;
                if (XnToolpath_At(p, i, &mv) != XN_OK || mv == nullptr) {
                    return XN_BAD_PARAM;       // 刀路不可读
                }
            }
        }
        infos[k].nMoves = cnt;
        infos[k].isMark = 0;
        /* **刀号（T 号）**：逐工序取一次（**查不到 ⇒ 0 ⇒ 不写**，D-191 ⑥）。
         * 取号走 `XnOperation_Ask` ⇒ `op.tool` ⇒ `XnTool_Ask` ⇒ `XnTool.number`；
         * **只读**，不写任何实体（预检遍仍是**零写入**）。
         * **rev2（W159）**：刀具读的**两种病因可分**——「**刀具实体已删**」⇒ 不写、
         * 不失败；「**调用方分区用错了**」⇒ **报 `XN_WRONG_PARTITION`**（兑现本入口
         * `@retval` 的**既有**承诺，**不是新增契约**）。失败**发生在预检遍（零写入）**
         * ⇒ `out` **逐字节未改写** ⇒ 本层的"半写"语义**不受影响**。*/
        const XnStatus stTool = sToolNumberOf(items[r.callerIdx].op, &infos[k].toolNo);
        if (stTool != XN_OK) {
            return stTool;                         // XN_WRONG_PARTITION（预检遍 ⇒ 零写入）
        }
        if (pendingMark != 0 && cnt > 0) {
            /* 本工位的**第一条 Move**（首道工序刀路为空时顺延到本工位的下一条
             * 实际 Move）= 标记落点。**绝不**跨工位顺延（下一个工位会重置
             * `pendingMark`）⇒ 不会出现"标记落在别工位的刀位上"。*/
            infos[k].isMark = 1;
            pendingMark = 0;
        }
    }

    /* ── ⑥ 落笔遍：首尾相接 append；标记落点覆盖 `link`；`tool` 原值 0 时补写 ── */
    for (int32_t k = 0; k < nItems; ++k) {
        const XnStationRec& r = recs[k];
        const XnToolpath* p = items[r.callerIdx].path;
        const int32_t cnt = infos[k].nMoves;
        for (int32_t i = 0; i < cnt; ++i) {
            const XnMove* mv = nullptr;
            const XnStatus stAt = XnToolpath_At(p, i, &mv);
            if (stAt != XN_OK || mv == nullptr) {
                return XN_BAD_PARAM;           // 预检已验过 ⇒ 理论不可达（防御）
            }
            XnMove copy = *mv;                 // **原样搬运**（整块逐位拷贝）
            if (infos[k].isMark != 0 && i == 0) {
                copy.link = XN_LINK_STATION;    // **覆盖**：STATION 胜出（D-153 ⑥）
            }
            /* **补写刀号（T 号）**：**仅当原值为 0** 时写**本工序**的刀号（D-191 ④）。
             * 原值非 0（CL 读入器 / 宿主已注入的刀号）⇒ **一律不改写**；
             * 查不到刀号（`toolNo == 0`）⇒ **不写**（保持 0 = 「不换刀」，**不臆造**）。*/
            if (copy.tool == 0 && infos[k].toolNo > 0) {
                copy.tool = infos[k].toolNo;    // **逐条**打标（不只工序首条，D-191 ⑤）
            }
            const XnStatus stPush = XnToolpath_Push(out, &copy);
            if (stPush != XN_OK) {
                return stPush;                  // 半写（见上方"落笔遍的半写"）
            }
        }
    }
    return XN_OK;
}

// ── 工位缺口对账：**只报告、绝不代偿**（rev7，W152）──────────────────────────
//
// **危害（23 篇 D-162 ③ / W148 ②）**：`XN_LINK_STATION` 标记的语义是"工位序号 =
// 该标记在刀路中的**出现序号**，0 起"⇒ 写出器（`src/Post/Emitter.cpp` 的 G54 族
// 选择一带）与仿真（`src/Sim/StationIndex.h`）都按**标记出现序**取工位档位 ⇒ 若某个
// **计划工位一条 Move 都不产** ⇒ 该工位**无标记** ⇒ ⇒ **标记出现序号与计划工位号
// 错位** ⇒ 写出器把**后一个**工位的 G54 档配给**前一个**工位的刀位 ⇒ **坐标系与
// 实际装夹反过来**（W118 §2.5 的危害实例：偏 120.0 mm）⇒ **宿主无法自省**（此前
// 没有任何公共面能报出"哪个工位没标记"）。
//
// **本入口只报告、绝不代偿**：它**不改**任何刀路、**不补**标记、**不**重排工位 ⇒
// 修不修由宿主决定（宿主可自行补一条 `XN_LINK_STATION` 标记，或重排计划）。
// ⚠️ **表述不得写成"已解决"**：本入口只让危害**可观测**，**不消除**危害
// （23 篇 D-162 ③ 的裁定原文）。
//
// **口径必然与写出器 / 仿真一致**（本波的关键约束）：工位归属与工位号**复用**
// `sCollectStationRecs` / `sSortStations`——与 `XnWorkflow_PlanStations`（计划）和
// `XnWorkflow_AssembleStations`（打标）**同一份实现** ⇒ 同一份排序、同一份装夹归属
// ⇒ 报出的 `station` 是**计划工位号**（0 起），而写出器取档用的是**标记序** ⇒
// **两者的错位正是本入口要暴露的东西**（⇒ **不要**把 `station` 写成"标记序"）。
//
// **判定**：某计划工位**一条 Move 都不产**（其全部工序的刀路皆 `NULL` 或 `Count == 0`）
// ⇒ 该工位**无标记**。该判据与 `XnWorkflow_AssembleStations` 的标记落点判据
// **同一条**（标记落在"该工位的第一条**实际** Move"上 ⇒ 工位无 Move ⇒ 无落点）。
extern "C" XnStatus XnWorkflow_ReportStationGaps(int32_t part, const XnOpPathPair* req,
                                                  int32_t nReq, XnStationGap* buf,
                                                  int32_t cap, int32_t* n)
{
    /* ── ① 入参校验（**任何落笔之前** ⇒ 失败时 `buf` / `*n` 逐字节未改写） ──── */
    if (part < 0 || nReq < 0 || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (req == nullptr && nReq > 0) {
        return XN_BAD_PARAM;                   // 有条目却没数组
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;                   // 有容量却没接收数组
    }
    if (n == nullptr) {
        return XN_BAD_PARAM;                   // 计数出参是**两段式契约**的载体 ⇒ 不可空
    }
    for (int32_t i = 0; i < nReq; ++i) {
        /* `structSize`：**接受 0**（未设置，视同当前版本）**或** `sizeof`；其它值
         * 是**真正的版本错配** ⇒ 拒（**绝不**静默按旧布局解释；与装配入口同口径）。*/
        const int32_t ss = req[i].structSize;
        if (ss != 0 && ss != static_cast<int32_t>(sizeof(XnOpPathPair))) {
            return XN_BAD_PARAM;
        }
    }
    if (nReq == 0) {
        *n = 0;                                 // 空程序：**合法状态**（无缺口）
        return XN_OK;
    }

    /* ── ② 工作区（临时 Arena；用完即释放）──────────────────────────────── */
    XnArena* scratch = nullptr;                // 临时 Arena（用完即释放）
    XnStatus st = XnArena_Create(&scratch, nullptr);
    if (st != XN_OK) {
        return st;                              // XN_OOM
    }
    XnStationRec* recs = nullptr;
    st = sAllocArray<XnStationRec>(scratch, nReq, &recs);
    if (st != XN_OK) {
        XnArena_Destroy(scratch);
        return st;                              // XN_OOM（配额不足）
    }
    XnHandle* ops = nullptr;
    st = sAllocArray<XnHandle>(scratch, nReq, &ops);
    if (st != XN_OK) {
        XnArena_Destroy(scratch);
        return st;
    }
    XnStationGap* gaps = nullptr;              // 缺口暂存（**暂不写调用方缓冲**）
    st = sAllocArray<XnStationGap>(scratch, nReq, &gaps);
    if (st != XN_OK) {
        XnArena_Destroy(scratch);
        return st;
    }
    for (int32_t i = 0; i < nReq; ++i) {
        ops[i] = req[i].op;                     // 工序句柄（装夹归属的查询键）
    }

    /* ── ③ 装夹归属（**与计划 / 装配同一份实现** ⇒ 三者的工位口径必然一致） ── */
    const XnStatus stRecs = sCollectStationRecs(part, ops, nReq, recs);
    if (stRecs != XN_OK) {
        XnArena_Destroy(scratch);
        return stRecs;                          // 空句柄 ⇒ BAD_PARAM；跨分区 ⇒ WRONG_PARTITION；
    }                                            // 悬空 ⇒ **XN_STALE_HANDLE 原样传播**

    /* ── ④ 排序（**复用** `sSortStations`）⇒ 工位序与计划 / 装配**逐位一致** ── */
    sSortStations(recs, nReq);

    /* ── ⑤ 扫描遍（**零写入到调用方缓冲**）：逐工位判定"是否一条 Move 都不产" ── */
    int32_t nGap = 0;                           // 缺口数（需求数）
    int32_t station = -1;                       // 计划工位号（0 起，与计划入口同口径）
    XnHandle curSetup = XN_HANDLE_NULL;
    int32_t stationHasMove = 0;                 // 1 = 本工位已见到**至少一条** Move
    int32_t stationFirstOp = -1;                // 本工位**第一道参与工序**（调用方下标）
    for (int32_t k = 0; k < nReq; ++k) {
        const XnStationRec& r = recs[k];
        if (station < 0 || r.setup != curSetup) {
            /* **收尾上一个工位**（它一条 Move 都不产 ⇒ **缺口**）。*/
            if (station >= 0 && stationHasMove == 0) {
                gaps[nGap].structSize = static_cast<int32_t>(sizeof(XnStationGap));
                gaps[nGap].station = station;
                gaps[nGap].opIndex = stationFirstOp;
                gaps[nGap].pad0 = 0;
                ++nGap;
            }
            ++station;                          // 工位号：按装夹顺序连续编号（0 起）
            curSetup = r.setup;
            stationHasMove = 0;
            stationFirstOp = r.callerIdx;       // 该工位的**第一道参与工序**
        }
        const XnToolpath* p = req[r.callerIdx].path;
        if (p != nullptr) {
            const int32_t cnt = XnToolpath_Count(p);
            for (int32_t i = 0; i < cnt; ++i) {
                const XnMove* mv = nullptr;
                if (XnToolpath_At(p, i, &mv) != XN_OK || mv == nullptr) {
                    XnArena_Destroy(scratch);
                    return XN_BAD_PARAM;         // 刀路不可读（与装配入口同口径）
                }
            }
            if (cnt > 0) {
                stationHasMove = 1;             // 本工位**产出了 Move** ⇒ 有标记落点
            }
        }
    }
    /* **收尾最后一个工位**（与循环内的收尾**同一条**判据）。*/
    if (station >= 0 && stationHasMove == 0) {
        gaps[nGap].structSize = static_cast<int32_t>(sizeof(XnStationGap));
        gaps[nGap].station = station;
        gaps[nGap].opIndex = stationFirstOp;
        gaps[nGap].pad0 = 0;
        ++nGap;
    }

    /* ── ⑥ 容量检查（**两段式失败契约**：需求数写 `*n`；`buf` **不改写**）────── */
    if (cap < nGap) {
        *n = nGap;                              // **需求数**（不是写入数）
        XnArena_Destroy(scratch);
        return XN_OVERFLOW;
    }

    /* ── ⑦ 落笔遍：暂存 → 调用方缓冲（**按 `station` 升序**，天然有序）────── */
    for (int32_t i = 0; i < nGap; ++i) {
        buf[i] = gaps[i];
    }
    *n = nGap;
    XnArena_Destroy(scratch);
    return XN_OK;
}
