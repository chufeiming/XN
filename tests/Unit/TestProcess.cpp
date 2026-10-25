/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestProcess.cpp
 *  模块:   tests / Unit（L2 单元层）/ process（L5 工艺建模：工艺树 + 残料模型）
 *  职责:   对 src/Setup/Setup.cpp 与 src/Setup/StockQuery.cpp 的运行期行为做断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L5 此前从未被运行期测试覆盖**（W27 覆盖 L0/L1/L2/L3/L6/L8/L11，W31 覆盖
 *      L4/L7/L10/L12）⇒ D-48 那个"新建模型读不出自己来源"的缺陷潜伏至今。本
 *      文件补上这一层：**每个读入口与写入口都真调用一次**。
 *
 *      **头号场景（D-49）**：策略引用此前**跨层断链**——L6 的注册表是引擎级静态
 *      表，而 L5 的 `XnOperation_Create` 在**分区实体表**里校验策略 ⇒ 静态表的
 *      句柄查不到 ⇒ **运行期任何工序都建不出来**（实测恒 `XN_STRAT_FAULT`）。
 *      本文件用"建工序成功"钉住修复后的链路，并钉住"按分区登记"（两个分区的
 *      策略句柄互不相同且各自可解析）。
 *
 *      **失败契约是本文件的主轴**：每个失败入口都必须"返回正确的错误码 +
 *      **不改写调用方出参**"（用哨兵值 + `memcmp` 断言逐字节未变）。
 *      `XN_OVERFLOW` 是唯一例外（两段式：必须写出**需求数**）。
 *
 *      **"无残料"是正常结果而非失败**：残料查询的"此处没有余料"必须返回
 *      `XN_OK` + `hasResidual == 0`，与"查询失败"（错误码）**可区分**——
 *      把两者混同会让清根策略把"查不到"当成"没残料"（假绿）。
 *
 *      **NaN/Inf 轴（D-88）**：浮点入参的**非有限值**（`NaN` / `±Inf`）必须被
 *      入口**显式拒绝**（`XN_BAD_PARAM`）且**不改写调用方出参**——`NaN` 与任何
 *      值的比较**恒为 false** ⇒ 它能穿过一切 `> tol` 判据 ⇒「**判据静默失效**」
 *      （不是"值不准"）。本文件用**哨兵 + `memcmp` 逐字节**证明"失败不改写"。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Handle.h、
 *           XN/Core/Mem.h、XN/Core/Status.h、XN/Core/Store.h、
 *           XN/Core/Thread.h、XN/IK/PostXf.h、XN/IK/Singular.h、
 *           XN/Machine/Machine.h、XN/Tool/Tool.h、
 *           XN/GeomPrep/Stock.h、XN/Setup/Setup.h、XN/Setup/StockQuery.h、
 *           XN/Strategy/Strategy.h、XN/Strategy/Rest.h、
 *           XN/Plan/Schedule.h、XN/Plan/Workflow.h
 *  导出:   用例 Unit.ProcessStrategyReference / Unit.ProcessTreeRoundTrip /
 *          Unit.ProcessFailureContract / Unit.ProcessStockModelRuntime /
 *          Unit.ProcessStockValidate / Unit.ProcessSkipReason
 *  不变量: 工序树建-读往返逐字段一致；失败路径不改写调用方出参；残料模型的
 *          "无残料"是正常结果；残料推进单调（回填被拒）；**残料"还有没有料"
 *          与体量账同口径**（列顶相对毛坯底面）；策略引用的两种病因可区分；
 *          **装夹序 → 组序 → 工序序**是工序编排的**唯一**排序口径（调用方不得
 *          自定）；**工位标记的出现序 == 工位号**（工位 0 也必须带标记）
 *  线程:   单线程（测试工具；实体表为分区隔离，本文件单线程多分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev18 W3：**栈帧收敛波（`src/Plan/Workflow.cpp` rev17）的回归**
 *                    （**并入既有用例** `Unit.ProcessTreeRoundTrip`，**未新增用例
 *                    名**——本仓的用例声明清单在 `tests/Framework/TestMain.cpp`
 *                    （不在本组路权）⇒ 不得新增 `XN_TEST` 名）：
 *                    ① `XnWorkflow_AssembleStations` 的**「栈上 32 项 + 超限借
 *                    Arena」**工作区（rev17 ②）：**40 件**（> 32 ⇒ 必走新分支）
 *                    ⇒ 产出与既有 ≤32 小例的**前 6 条 Move 逐字节相同**
 *                    （`memcmp` 硬判据，**含 `link`** ⇒ 标记落点也一致）、
 *                    **Move 条数 43**、**工位标记数 2**；**`arena == nullptr`**
 *                    ⇒ 局部 Arena 兜底 ⇒ 仍 `XN_OK` 且产出**逐字节相同**；
 *                    **对外上限仍是 256**（257 件且未提供 `arena` ⇒
 *                    `XN_BAD_PARAM` 且 `out` 零写入）。
 *                    ② `XnWorkflow_Order`（**本波之前全仓零测试**）：**33 组**
 *                    （组句柄表从 Arena 取）与**单组 33 道工序**（工序句柄表从
 *                    Arena 取）⇒ 逐条按公共头写明的**三级排序键**（`Setup.seq`
 *                    → `Group.seq` → `Operation.seq`）核对；**组序**用
 *                    `XnGroup_Ask` **读回**（**不靠"创建顺序 = 组序"的假设**）；
 *                    **每组工序数**与小组（3 组）**同构**（大组 = 小组形状 × 11）；
 *                    **被抑制的工序仍出现在结果里**（`enabled = 0`）；
 *                    `@retval`：`XN_BAD_PARAM`（空指针）/ `XN_STALE_HANDLE`
 *                    （句柄悬空）且**失败不改写出参**。
 *                    **既有断言一条未改**。
 *      2026-10-23  rev17 W300 单③：并入 **L11 工序分派入口**（`XnWorkflow_Dispatch`）
 *                    的断言（**并入既有用例** `Unit.ProcessStrategyReference`，
 *                    **未新增用例名**——本仓的用例声明清单在
 *                    `tests/Framework/TestMain.cpp`，新增用例须在登记）：
 *                    ① **分派真的到达族**：同一族、同一 opts，**只改"给不给残料
 *                    模型"** ⇒ 清根族的**前置条件核对**给出**两个不同的码**
 *                    （`XN_STRAT_FAULT` / `XN_NOT_IMPLEMENTED`）⇒ 证明分派走进了
 *                    **族自己的**守卫（不是通用桩）；② **与族内入口直调逐字节
 *                    一致**（L11 分派 vs `XnStrategy_Run` vs 族内入口
 *                    `XnRest_Generate`）；③ 三类非法请求（族不存在 / `opts` 的
 *                    `structSize` 不符 / 工位未绑分区）⇒ `XN_BAD_PARAM` ＋ 出参
 *                    哨兵**逐字节未改写**；④ **L5 门面行为未变**
 *                    （`XnOperation_Generate` 仍整体降级）。
 *                    **既有断言一条未改**。
 *      2026-10-23  rev16 W293：并入 **已知偏差**（可达性半径估计的**残余过切**：
 *                    墙只存在于**别的行/列** ⇒ 8 条射线扫不到 ⇒ `r_est` **大于**
 *                    真值 ⇒ 判「可达」而实际不可达 ⇒ **过切方向**）的断言
 *                    （**并入既有用例** `Unit.ProcessStockModelRuntime`，**未新增
 *                    用例名**）：钉 **方向**（`r_est` ≥ 真值 + 0.01 ⇒ 必判可达）
 *                    ＋ **量级区间**（偏差 ∈ [0.5, 1.0) mm，区间同时容纳修复态
 *                    实测 0.7376mm 与回退态实测 0.8626mm ⇒ 不锁实现逐位读数）
 *                    ＋ **对照**（同一面墙挪到特征点**所在行** ⇒ `r_est` 恰等于
 *                    真值 0.125 ⇒ 证明偏差源于「只扫本行/列」的**采样面缺失**）。
 *                    **既有断言一条未改**。
 *      2026-10-22  rev15 W210：并入两处**枚举值域守卫**断言（**未新增用例名**，
 *                     并入既有用例）：① `XnSchedule_ToolLife` 的 `tool->kind`
 *                     （**宿主可写** ⇒ 域外取值**一读即 UB**，D-109 ③）⇒ 域外 ⇒
 *                     `XN_BAD_PARAM` + 出参**逐字节未改写**；② `XnWorkflow_Evaluate`
 *                     的 `cond.dim` ⇒ 域外 ⇒ `XN_BAD_PARAM` + `*out` **未被改写**；
 *                     **反向判据**：`XN_COND_NONE`（= 0）**仍被接受**（既有语义
 *                     "无条件 ⇒ 恒执行"一字未动）。**注入手法**：**按位**写 99 / -1
 *                     （**不写** `= 99`——把越界整数转成枚举**本身就是第二处 UB**）。
 *      2026-10-21  rev14 W159：并入 **L11 装配层补写 `XnMove.tool`（T 号）**的断言
 *                    （**并入既有用例** `Unit.ProcessTreeRoundTrip`，**未新增用例
 *                    名字**）：⑥ **IR 绑定缺口**（D-191 ③ ④ ⑤ ⑥）——IR 此前**不携带
 *                    「Move → 刀」绑定** ⇒ 写出器的 T 字唯一真源恒为 0 ⇒ NC 里**一条
 *                    T 指令都不出**（漏换刀 100%）。本段钉死四条判据：① **逐条
 *                    Move** 补写**本工序**的刀号（两个工序 ⇒ 两个不同 T 号 5 / 9 ⇒
 *                    证明取的是"本工序那把刀"）；② **原值非 0 一律不改写**（宿主
 *                    注入 `tool = 7` ⇒ 装配后仍是 7）；③ **查不到刀号 ⇒ 不写、
 *                    不失败**（刀具实体已删 ⇒ `tool` 保持 0，装配仍 `XN_OK`）；④
 *                    **其余字段逐位未改**（`memcmp` 硬判据，0 容差：坐标 / 刀轴 /
 *                    进给 / 转速 / 补偿 / 关节角），且 `link` **只在标记落点**被覆盖。
 *                    **突变体自证**（实测）：去掉 `copy.tool == 0` 判据 ⇒ ② 变红；
 *                    查不到刀号时臆造 ⇒ ③ 变红；两者合并 ⇒ ② ③ 同时变红；复原 ⇒ 绿。
 *                    **既有断言一条未改**（既有 `BaseMove` 的 `tool = 1` **恒非 0**
 *                    ⇒ 本规则在既有用例上**永不触发** ⇒ 既有 `SameExceptLink`
 *                    断言全部保持原样有效）。
 *      2026-10-21  rev13 W147：并入 **残料列「双底列」**（W147：`{T, F, B}`）与
 *                    **新增写面** `XnStockModel_SetFloor` 的断言（**并入既有用例**
 *                    `Unit.ProcessStockModelRuntime`，**未新增用例名字**）：① **角区
 *                    列**（工具没够到、自身从未被切，而邻域被切到 20）的帽厚由
 *                    **毛坯全高 30** 变为 **T − F = 10**（**不再是恒 0** ⇒ 角区
 *                    残料在模型层可表达）；② `SetFloor` **只抬高本地基准面 F** ⇒
 *                    **残料顶 / 体积账 / 已加工标记一概不动**（逐项钉死）；③
 *                    **判别性**：角区列的**合法深切**（低于 F、但不低于 B）必须被
 *                    **接受**（守卫守 **B** ⇒ 否则角区列被永久楔死）；④ `SetFloor`
 *                    的**五条守卫**（不得拉低 / 不得高于材料顶 / 越界 / 空模型 /
 *                    非有限）⇒ `XN_BAD_PARAM` 且**模型逐字节未改写**；⑤ 幂等。
 *                    **既有断言一条未改**（既有的 `capThk` / `floorZ` / 体积账 /
 *                    坏值次序 / 两处写死 `XN_NOT_IMPLEMENTED` 的 P6 断言**原样
 *                    保留**）；新段用**独立模型实例** ⇒ 不动既有用例的模型状态。
 *      2026-10-21  rev12 W141：并入 **派生壁**（W141：06 篇 §4.2"边界曲线"那半边的
 *                    **可实现子集**——从**相邻列台阶**导出的**轴对齐阶梯壁**）的断言
 *                    （**并入既有用例** `Unit.ProcessStockModelRuntime`，**未新增用例
 *                    名字**）：① `XnStockQuery_Boundary` 在**有台阶**的残料上返回
 *                    **非空**壁集（7 张壁 × 4 角点 = 28 点）且**首张壁的四个角点
 *                    逐个钉住**（平面 x = 0、带 y ∈ [0,0.25]、高度 [20,30]）；
 *                    ② `XnStockQuery_WallDist`：**贴在壁上**的点 ⇒ 距离 ≈ 0、
 *                    **远离壁**的点 ⇒ **正**距离（1.5mm）、**方向上无壁** ⇒ 0；
 *                    ③ **确定性**（两次取壁集**逐字节相同**——借用视图指向同一块
 *                    暂存区 ⇒ **必须先深拷贝**再重取）；④ **"没有壁"是正常结果**
 *                    （未推进的模型 ⇒ 空壁集 + `XN_OK`，不是失败）。**既有断言一条
 *                    未改**（3 个坏值用例与 2 处写死 `XN_NOT_IMPLEMENTED` 的 P6
 *                    断言原样保留）。⚠️ 点访问经**哨兵数组兜底** ⇒ 实现缺失时断言
 *                    **转红**而非让测试进程**崩掉**（判别性实验的硬要求）。
 *      2026-10-21  rev12 W159 rev2：并入 **刀具查号两病因分离**（D-69 兑现）的断言
 *                    （**并入既有用例 `Unit.ProcessTreeRoundTrip`，未新增用例名**）：
 *                    **机制探针**——刀具读按**线程当前绑定的分区**解析句柄 ⇒ 绑到别的
 *                    分区 ⇒ `XnTool_Ask` 报 `XN_WRONG_PARTITION`（而**实体已删** ⇒
 *                    `XN_STALE_HANDLE`，rev1 的 ③ 已钉）⇒ **两病因本来可分**；失败路径
 *                    **不改写调用方出参**（哨兵 `memcmp` 为 0）；**入口级**——线程绑在
 *                    别的分区 ⇒ `XnWorkflow_AssembleStations` 报 `XN_WRONG_PARTITION`
 *                    （**兑现 `@retval` 的既有承诺**）；**句柄属别的分区**（`part` 传
 *                    分区 1 而工序在分区 0）⇒ 同码；两条路径下 **`out` 逐字节未改写**
 *                    （哨兵 Move 仍在、条数未增）。**既有断言一条未改**。
 *      2026-10-21  rev11 W125：并入 **L11 工位程序装配**（`XnWorkflow_AssembleStations`）
 *                    的断言（**并入既有用例**，**未新增用例名**）：`Unit.ProcessTreeRoundTrip`
 *                    放**语义**——两装夹各**恰好一个** `XN_LINK_STATION` 标记（工位 0
 *                    **也**带标记：标记序号 = 出现序号 0 起 ⇒ 必须等于工位号）、
 *                    **反序输入**产出与正序**逐字节相同**（硬判据）、同一装夹两道
 *                    工序⇒**中间无标记**、**标记覆盖优先级**（`STATION` 胜出）与
 *                    **别的 Move 的 `link` 一个未改**、**坐标原样搬运**（除 `link` 外
 *                    整块 `memcmp` 为 0）、**空刀路工序**（`path == NULL` 与
 *                    `Count == 0`）**跳过**且标记**顺延**到本工位的第一条**实际**
 *                    Move、整工位为空⇒**该工位无标记**、**确定性**（两次装配逐字节
 *                    相同）、**跨入口不变量**（标记数 == 计划的工位数 + 1）；
 *                    `Unit.ProcessFailureContract` 放**失败契约**——非法入参 ⇒
 *                    `XN_BAD_PARAM`、跨分区 ⇒ `XN_WRONG_PARTITION`、**出参逐字节
 *                    未改写**（Move 数仍为 0）、空输入 ⇒ `XN_OK`、失败后再装配仍成功。
 *      2026-10-21  rev10 W122：并入 **L11 工位分段计划**（`XnWorkflow_PlanStations`）
 *                    的断言（**并入既有用例**：`Unit.ProcessTreeRoundTrip` 放**语义**
 *                    ——两装夹工位号 0/1、**反序输入仍按装夹序**、同装夹同号、
 *                    只有第一道 `isNewStation = 1`、两次运行**逐字节相同**（P6）；
 *                    `Unit.ProcessFailureContract` 放**失败契约**——容量不足 ⇒
 *                    `XN_OVERFLOW` + `nOut` 写**需求数** + `out` 逐字节未改写、
 *                    空输入 ⇒ `XN_OK`/`nOut = 0`、非法入参 ⇒ `XN_BAD_PARAM` 且
 *                    出参逐字节未改写）。**未新增用例名**（用例声明清单在
 *                    `tests/Framework/TestMain.cpp`）。
 *      2026-10-20  rev9  W87：并入 **L2 刀具层**的 D-94 第三类浮点入参**逐字段
 *                    审计复核**（并入既有用例 `Unit.ProcessFailureContract`，**不
 *                    新增用例名**）：⑰-a `XnTool_Create` 的 6 个 double ×
 *                    {NaN, +Inf, -Inf} ⇒ **实际**错误码（既有守卫仍报
 *                    `XN_TOOL_FAULT`，D-102 ①；`fluteToHolder` 的 NaN / +Inf ⇒
 *                    `XN_BAD_PARAM`，`-Inf` 被既有守卫先拦 ⇒ `XN_TOOL_FAULT`）
 *                    + 句柄哨兵原样还在；⑰-b 合法路径 14 个 double **逐位不变**
 *                    （位模式硬判据，0 容差）；⑰-c `XnToolLib_Create` 的
 *                    `offX/offY/offZ` × 3 种非有限值 ⇒ `XN_BAD_PARAM` + 库句柄
 *                    哨兵未改写；⑰-d 合法条目回读**逐位不变**；⑰-e **读出口
 *                    复检**（借出视图被事后改写 ⇒ `FindByStation` ⇒
 *                    `XN_BAD_PARAM` + 出参逐字节未改写）；⑰-f
 *                    `XnTool_CheckFeature` 非有限入参 ⇒ `XN_BAD_PARAM`（既有
 *                    守卫，此前无测试钉住）；⑰-g 坏值调用前后合法结果**逐位
 *                    相同**。
 *      2026-10-20  rev8  W83：并入 **刀具枚举字段越界**的**判别性断言**（D-109 ③）
 *                    ——在既有用例 `Unit.ProcessFailureContract` 内新增 ⑯：① 合法
 *                    路径**逐位不变**——六种刀刃剖面的**有效角半径**判据（本批改动
 *                    的读点 `sEffectiveCornerRadius`）逐个钉住（牛鼻取角球段、球头/
 *                    球形取球半径、平底/盘铣/圆环面取外缘半径）⇒ "能不能进得去"
 *                    （`XN_PREP_TOO_FINE`）的判据逐个可辨；② 越界值（**按位**注入，
 *                    **不写 `= 99`**）⇒ `XN_BAD_PARAM`（**既有错误码，未变**）且
 *                    **出参哨兵原样还在**。**未新增用例名**（用例声明清单在
 *                    `tests/Framework/TestMain.cpp`）。
 *      2026-10-20  rev7  W84：并入 D-94 第三类浮点入参的 **Machine 批**矩阵
 *                    （`XnKinChain` 的 `toolFrame` / `partFrame` 与 `XnWcs` 的
 *                    `frame` / `rotary` 按各入口**实际读取**的字段判）：
 *                    `XnIkXf_Compose` 读 `partFrame` + `wcs` ⇒ 非有限 ⇒ 拒
 *                    （`XN_BAD_PARAM` + 出参哨兵逐字节未改写）；`toolFrame`
 *                    **不读 ⇒ 不拒**（出参与合法路径逐位相同）；
 *                    `XnIkXf_SwappedWcs` 的 `base` 非有限 ⇒ 拒（既有守卫）；
 *                    `XnSingular_Distance` 的 `toolFrame` / `partFrame`
 *                    **不读 ⇒ 不拒**（奇异距离逐位相同）。
 *      2026-10-20  rev6  W66：并入越界枚举值的**判别性断言**（D-109 ③）——按位注入越界值 ⇒ 期望 `XN_BAD_PARAM`、**不崩**、出参未被改写。
 *      2026-10-20  rev5  W62：并入 D-94 第三类浮点入参的 **L11 排程族**矩阵
 *                    （`XnChangeCost` / `XnTimeRecord` / `XnLifeModel` 按各入口
 *                    实际读取的字段判；`XnTool` 的 14 个 double **不读 ⇒ 不拒**）
 *      2026-10-20  rev4  W53：新增 ⑨「**第三类浮点入参**（浮点字段藏在结构体
 *                    指针里，D-94）」段：`Corner`(4 字段) / `Reach`(3 字段) /
 *                    `Region`(盒域 6 分量) / `Create`(毛坯 `size`) 的 NaN/±Inf
 *                    一律 `XN_BAD_PARAM` + 出参哨兵逐字节未改写 + 合法入参逐位
 *                    不变 + 「有限坏窗口 vs 非有限坏窗口」对照。
 *      2026-10-20  rev3  W49：新增 ⑧「非有限浮点入参（NaN/±Inf）一律被拒」
 *                    段：7 处入口的 `XN_BAD_PARAM` + 出参哨兵逐字节未改写 +
 *                    `TrimColumn` 的 **P0 专项**（NaN 不污染残料模型、随后
 *                    合法推进仍得基线值）+ 坏值调用前后合法结果逐位相同。
 *      2026-10-20  rev4  W73：IR 的 Move `kind` **越界值注入**（**并入既有用例**，
 *                    不新增用例名）：先按合法 kind 入库、**再**对已入库的那条 Move
 *                    **按位**改写 `kind`（`memcpy`，**不写 `= 99`**——那是第二处 UB）
 *                    ⇒ 读枚举判越界的守卫自身不再触发 UB（D-109 ③）⇒ 越界值
 *                    **不崩**、且与"落到 `default` 分支"逐位同结果（D-102 ①：
 *                    判据与错误码**一律不动**）。
 *      2026-10-20  rev2  W39：① 残料"还有没有料"的期望按**列顶相对毛坯底面**
 *                    更新（推进后的列 `hasResidual == 1`）并补**逐列判定与
 *                    体量账一致**的核对；② 跨区策略引用改期望 `XN_WRONG_PARTITION`
 *                    （并补"本分区未登记 ⇒ XN_STRAT_FAULT"的对照）；③ 新增
 *                    已加工标记的**来源四态**实测（NONE/PREDICTED ⇒ NA）。
 *      2026-10-20  rev1  初版（W33：L5 运行期覆盖 + D-49 策略引用链路回归）
 *      2026-10-20  rev5  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项，
 *                    负责人授权扩路权）：`XnWorkflow_Evaluate` 先校验 `ctx->stockDim`
 *                    与条件表**数值维度**的 `cond.num` ⇒ 非有限 ⇒ `XN_BAD_PARAM`
 *                    （守卫落在该入口，**不改**共享助手 `XnPlan_CondHolds` 的签名）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/IK/PostXf.h"
#include "XN/IK/Singular.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Schedule.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Material.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Tool/Tool.h"

#include <limits>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

// ── 族生成入口（族内实现文件的**导出 C 符号**；**未列入公共头**）──────────────
// @note **为何在测试里直接声明它**：族入口是**导出的 C 符号**，可被直接链接调用
//       （`tests/Unit/TestStrategy.cpp` 对 8 个族入口已用同一做法）⇒ 只有**直调
//       族入口**才能与"L11 分派"作**同族、同 opts、同上下文**的逐字节对照。
// @note ⚠️ 这些符号**不在公共头里** ⇒ 本文件的声明是**测试专用**的外部声明，
//       **不构成公共 API 承诺**，也不改变公共头的 ABI 契约。
extern "C" XnStatus XnRest_Generate(const void* opts, const XnStratCommon* common,
                                    XnHandle op, XnArena* arena, XnToolpath** out);

namespace {

/// 哨兵句柄：用于证明失败路径**不改写**调用方出参。
constexpr XnHandle kHandleSentinel = static_cast<XnHandle>(-1);

/// 哨兵计数：用于证明失败路径**不改写**调用方出参（计数类出参）。
constexpr int32_t kCountSentinel = -12345;

/// 哨兵浮点值（`0x5A5A5A5A5A5A5A5A` 的位型）：用于证明失败路径**不改写**
/// 调用方出参（浮点类出参）。
///
/// @note 用**位型**而非十进制常量 ⇒ 断言可写成 `memcmp` 逐字节比较（浮点相等
///       判据在 `NaN` 上恒假，用 `==` 验不出"出参被写成 NaN"）；该位型是
///       **有限**值（非 `NaN`、非 `±Inf`）⇒ 不会与"非有限入参"的症状混淆。
double SentinelDouble()
{
    const unsigned long long bits = 0x5A5A5A5A5A5A5A5Aull;
    double d = 0.0;
    memcpy(&d, &bits, sizeof(d));
    return d;
}

/// 测试夹具：上下文 + 分区（分区即锁域，实体创建要求调用线程已绑定分区）。
///
/// @note 第二个分区建在**同一个上下文**里 ⇒ 分区号单调分配为 0 / 1 ⇒ 两个
///       分区的句柄**分区位可区分**（用两个上下文会得到同样的分区号 0，
///       那样"按分区登记"的证明力会打折）。
struct XnTestPartition
{
    XnContext*   ctx = nullptr;   ///< 引擎上下文
    XnPartition* part = nullptr;  ///< 分区 0
    int32_t      id = 0;          ///< 分区 0 的分区号
    XnPartition* part2 = nullptr; ///< 分区 1（同上下文）
    int32_t      id2 = 0;         ///< 分区 1 的分区号
};

/// 建立夹具：创建上下文与分区 0，并把分区 0 绑定到当前线程。
bool SetupPartition(XnTestPartition* f)
{
    if (XnContext_Create(nullptr, &f->ctx) != XN_OK) {
        return false;
    }
    if (XnStore_CreatePartition(f->ctx, &f->part) != XN_OK) {
        return false;
    }
    if (XnThread_PartitionId(f->part, &f->id) != XN_OK) {
        return false;
    }
    return XnThread_Bind(f->part) == XN_OK;
}

/// 在**同一上下文**里再建一个分区（分区 1）；不改变线程绑定。
bool CreateSecondPartition(XnTestPartition* f)
{
    if (f->ctx == nullptr) {
        return false;
    }
    if (XnStore_CreatePartition(f->ctx, &f->part2) != XN_OK) {
        return false;
    }
    return XnThread_PartitionId(f->part2, &f->id2) == XN_OK;
}

/// 拆夹具：解绑线程、销毁两个分区与上下文。
void TeardownPartition(XnTestPartition* f)
{
    XnThread_Unbind();
    if (f->part2 != nullptr) {
        XnStore_DestroyPartition(f->part2);
        f->part2 = nullptr;
    }
    if (f->part != nullptr) {
        XnStore_DestroyPartition(f->part);
        f->part = nullptr;
    }
    if (f->ctx != nullptr) {
        XnContext_Destroy(f->ctx);
        f->ctx = nullptr;
    }
}

/// 构造一个关节。
XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    j.type = type;
    j.dir = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT = lo;
    j.maxT = hi;
    return j;
}

/// 构造标准刀尖参考系（z = +Z，x = +X）。
XnFrame BaseFrame()
{
    XnFrame f;
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z = XnVec3{ 0.0, 0.0, 1.0 };
    f.x = XnVec3{ 1.0, 0.0, 0.0 };
    f.y = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 构造合法的机床选项（三轴机为基底）。
XnMachineOpts BaseMachineOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W33_TEST_MACHINE";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.spindle.orientable = 1;
    o.spindle.taper = 40;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    o.atc.random = 0;
    return o;
}

/// 构造合法的刀具选项。
XnToolOpts BaseToolOpts()
{
    XnToolOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
    o.number = 1;
    o.kind = XN_TOOL_MILL;
    o.geom = XN_GEOM_FLAT;
    o.dia = 10.0;
    o.cornerR = 0.0;
    o.fluteLen = 30;
    o.fluteZ = 3;
    o.shankDia = 0.0;
    o.fluteToHolder = 0.0;
    o.maxVc = 0.0;
    o.maxFz = 0.0;
    o.name = nullptr;
    return o;
}

/// 构造合法的盒状毛坯（10 × 20 × 30；恒等右手系，原点在底面中心）。
///
/// @note 毛坯坐标系的原点约定见 `src/Setup/StockQuery.cpp` 文件头缺口 ④：
///       **原点在底面中心，局部 Z 取 [0, h]** ⇒ 包围盒 z ∈ [0, 30]。
XnStock BaseStock()
{
    XnStock s;
    s.type = XN_STOCK_BLOCK;
    s.frame = BaseFrame();
    s.size = XnVec3{ 10.0, 20.0, 30.0 };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 构造合法的装夹属性（机床在位、零件未指定、毛坯合法）。
XnSetup BaseSetupOpts(XnHandle machine)
{
    XnSetup s;
    memset(&s, 0, sizeof(s));
    s.machine = machine;
    s.part = XN_HANDLE_NULL;
    s.stock = BaseStock();
    s.fixture.solid = XN_HANDLE_NULL;
    s.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
    s.fixture.clampPt = -1;
    s.fixture.active = 0;
    s.fixtureSetup = XN_HANDLE_NULL;
    s.seq = 3;
    s.name = "W33_SETUP";
    return s;
}

/// 构造合法的工序属性（策略与刀具在位）。
XnOperation BaseOperation(XnHandle strat, XnHandle tool)
{
    XnOperation o;
    memset(&o, 0, sizeof(o));
    o.number = 0;                 // 建时由实现分配（组内工序数 + 1）
    o.strategy = strat;
    o.tool = tool;
    o.group = XN_HANDLE_NULL;     // 建时由实现确定（父引用）
    o.seq = 0;                    // 建时由实现分配
    o.enabled = 1;
    o.simulated = 0;
    o.stockAllow = 0.0;
    o.comment = nullptr;
    o.skipReason = XN_SKIP_NONE;
    return o;
}

/// 建一条"机床 + 刀具 + 装夹 + 工序组"的最小可用链。
///
/// @note 装夹创建要求**机床句柄在位**（`Setup.h`：`opts->machine` 悬空 ⇒
///       `XN_MACH_UNKNOWN`），工序创建要求**策略与刀具有效** ⇒ 三者缺一不可。
struct XnProcessChain
{
    XnHandle machine = XN_HANDLE_NULL;  ///< 机床
    XnHandle tool = XN_HANDLE_NULL;     ///< 刀具
    XnHandle setup = XN_HANDLE_NULL;    ///< 装夹
    XnHandle group = XN_HANDLE_NULL;    ///< 工序组
};

bool BuildChain(int32_t part, XnProcessChain* c)
{
    XnMachineOpts machineOpts = BaseMachineOpts();
    if (XnMachine_Create(part, &machineOpts, &c->machine) != XN_OK) {
        return false;
    }
    XnToolOpts toolOpts = BaseToolOpts();
    if (XnTool_Create(part, &toolOpts, &c->tool) != XN_OK) {
        return false;
    }
    const XnSetup setupOpts = BaseSetupOpts(c->machine);
    if (XnSetup_Create(part, &setupOpts, &c->setup) != XN_OK) {
        return false;
    }
    return XnGroup_Create(part, c->setup, XN_HANDLE_NULL, &c->group) == XN_OK;
}

/// 建一个"装夹（**给定装夹序**）→ 工序组"的最小链（**W122 工位计划用例用**）。
///
/// @note **装夹序（`Setup.seq`）是工位编号的权威来源**（12 篇 §3.1 排序键首键）
///       ⇒ 用例必须能**显式**指定它，不能靠创建顺序（`BaseSetupOpts` 固定 `seq = 3`）。
/// @note 装夹名是**借用视图**（L5 不拷贝字符串）⇒ 传**常量字面量**。
bool BuildSetupWithSeq(int32_t part, XnHandle machine, int32_t seq, const char* name,
                       XnHandle* setupOut, XnHandle* groupOut)
{
    XnSetup opts = BaseSetupOpts(machine);
    opts.seq = seq;
    opts.name = name;
    if (XnSetup_Create(part, &opts, setupOut) != XN_OK) {
        return false;
    }
    return XnGroup_Create(part, *setupOut, XN_HANDLE_NULL, groupOut) == XN_OK;
}

/// 构造一条**直线切削** Move（IR 写入门能收的合法形态）。
///
/// @note `axis` 必须是**单位向量**（`XnToolpath_Push` 强制，**不**替调用方归一化）；
///       `kind` 取 `XN_MOVE_FEED` ⇒ 不带圆弧字段（`radius = 0` 合法）⇒ 装配用例里
///       **坐标 / 刀轴 / 进给 / 转速逐位可比**（位型硬判据，0 容差）。
XnMove BaseMove(double x, double y, double z, double feed)
{
    XnMove m;
    memset(&m, 0, sizeof(m));
    m.structSize = static_cast<int32_t>(sizeof(XnMove));
    m.kind = XN_MOVE_FEED;
    m.tool = 1;
    m.pt = XnVec3{ x, y, z };
    m.axis = XnAxis{ 0.0, 0.0, 1.0 };
    m.feed = feed;
    m.speedMode = XN_SPEED_RPM;
    m.rpm = 800.0;
    m.rpmMax = 0.0;
    m.arcPlane = XN_ARC_NONE;
    m.arcSense = XN_ARC_CCW;
    m.comp = XN_COMP_OFF;
    m.link = XN_LINK_NONE;
    return m;
}

/// 判"装配结果与源 Move **除 `link` 外逐位相同**"（`memcmp` 硬判据）。
///
/// @note 做法：把装配结果那条的 `link` **还原**成源值 ⇒ 整块 `memcmp` 必须为 0
///       ⇒ 坐标 / 刀轴 / 进给 / 转速 / 补偿 / 关节角……**一个字节都没动**。
bool SameExceptLink(const XnMove& got, const XnMove& want)
{
    XnMove g = got;
    g.link = want.link;
    return memcmp(&g, &want, sizeof(XnMove)) == 0;
}

/// 判"装配结果与源 Move **除 `link` 与 `tool` 外逐位相同**"（`memcmp` 硬判据）。
///
/// @note 做法：把装配结果那条的 `link` / `tool` **还原**成源值 ⇒ 整块 `memcmp` 必须
///       为 0 ⇒ 坐标 / 刀轴 / 进给 / 转速 / 补偿 / 关节角……**一个字节都没动**。
/// @note `link`（**打标**：标记落点被 `XN_LINK_STATION` 覆盖）与 `tool`（**补写刀号**）
///       是装配层**唯一**允许改写的两个字段；其余字段一律**原样搬运**。
bool SameExceptLinkAndTool(const XnMove& got, const XnMove& want)
{
    XnMove g = got;
    g.link = want.link;
    g.tool = want.tool;
    return memcmp(&g, &want, sizeof(XnMove)) == 0;
}

/// 取刀路的第 i 条（**借用视图**；越界 ⇒ NULL）。
const XnMove* MoveAt(const XnToolpath* tp, int32_t i)
{
    const XnMove* mv = nullptr;
    if (XnToolpath_At(tp, i, &mv) != XN_OK) {
        return nullptr;
    }
    return mv;
}

/// 数刀路里 `XN_LINK_STATION` 标记的条数（= **工位数**；标记序号 = 出现序号，0 起）。
int32_t CountStationMarks(const XnToolpath* tp)
{
    int32_t n = 0;
    const int32_t cnt = XnToolpath_Count(tp);
    for (int32_t i = 0; i < cnt; ++i) {
        const XnMove* mv = MoveAt(tp, i);
        if (mv != nullptr && mv->link == XN_LINK_STATION) {
            ++n;
        }
    }
    return n;
}

/// 构造一条用于"同名重复登记"探针的参数表（以 name == NULL 结尾）。
const XnParamDesc* DummyParams()
{
    static const XnParamDesc kParams[] = {
        { "w33_dummy", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "W33 探针参数" },
        { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr }
    };
    return kParams;
}

} // namespace

// ── D-49：策略引用在分区实体表里可解析 ⇒ 工序建得出来 ─────────────────────
XN_TEST(Unit, ProcessStrategyReference)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    /* ── ① 策略句柄在**分区实体表**里可解析 ──────────────────────────────────
     * 证据不是"句柄看起来对"，而是**L5 的工序创建成功**——D-49 的原症状正是
     * `XnOperation_Create` 恒返 `XN_STRAT_FAULT`（引擎级静态注册表的句柄不在
     * 分区实体表里 ⇒ 查不到）。 */
    XnHandle strat = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
    XN_CHECK_TRUE(XnHandle_Valid(strat) != 0);

    XnProcessChain chain;
    XN_REQUIRE_TRUE(BuildChain(fx.id, &chain));

    XnOperation op = BaseOperation(strat, chain.tool);
    XnHandle oph = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, &op, &oph), XN_OK);
    XN_CHECK_TRUE(XnHandle_Valid(oph) != 0);

    /* ── ② 工序读回：策略句柄与写入时**逐位相同** ───────────────────────── */
    XnOperation view;
    memset(&view, 0, sizeof(view));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.strategy, strat);
    XN_CHECK_EQ(view.tool, chain.tool);
    XN_CHECK_EQ(view.group, chain.group);
    XN_CHECK_EQ(view.number, 1);            // 工序号从 1 起
    XN_CHECK_EQ(view.seq, 0);               // 顺序号 = 组内现有工序数
    XN_CHECK_EQ(view.enabled, 1);
    XN_CHECK_EQ(view.skipReason, XN_SKIP_NONE);

    /* ── ③ 两个分区各建一次策略 ⇒ 句柄互不相同且各自可解析 ───────────────
     * 防的回归：策略退化成"引擎级单例句柄" ⇒ 两个分区的工序树共用同一个策略
     * 句柄 ⇒ 跨分区引用无法被检出。 */
    XN_REQUIRE_TRUE(CreateSecondPartition(&fx));
    XN_CHECK_TRUE(fx.id2 != fx.id);          // 分区号可区分（同一上下文单调分配）

    XnThread_Bind(fx.part2);
    XnHandle strat2 = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat2));
    XN_CHECK_TRUE(XnHandle_Valid(strat2) != 0);
    XN_CHECK_TRUE(strat2 != strat);          // 按分区登记 ⇒ 不是全局单例

    XnProcessChain chain2;
    XN_REQUIRE_TRUE(BuildChain(fx.id2, &chain2));
    XnOperation op2 = BaseOperation(strat2, chain2.tool);
    XnHandle oph2 = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id2, chain2.group, &op2, &oph2), XN_OK);

    /* 分区 0 的策略句柄在分区 1 **不可解析**（跨区引用不得被当成"已登记"）。
     * **病因可区分**（W39 落实负责人裁决）：策略属**其它分区** ⇒ 报
     * `XN_WRONG_PARTITION`（**不是** `XN_STRAT_FAULT`"未登记"）——后者会把
     * 排查方向引到注册表上，而实际是**调用方分区用错了**。 */
    XnOperation opCross = BaseOperation(strat, chain2.tool);
    XnHandle ophCross = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id2, chain2.group, &opCross, &ophCross),
                        XN_WRONG_PARTITION);
    XN_CHECK_EQ(ophCross, kHandleSentinel);

    XnThread_Bind(fx.part);

    /* ── ④ 同名重复登记 ⇒ XN_OVERFLOW 且**原登记不被覆盖**（D-33 纪律） ──── */
    XnStrategyDesc custom;
    memset(&custom, 0, sizeof(custom));
    custom.key = "w33_custom_strategy";
    custom.name = "W33 自定义策略";
    custom.family = XN_FAM_ROUGH;
    custom.version = 1u;
    custom.optsSize = static_cast<int32_t>(sizeof(XnParamDesc) * 2);
    custom.params = DummyParams();
    custom.nParams = 1;
    custom.prereq = nullptr;

    XnHandle customH = kHandleSentinel;
    XN_CHECK_STATUS(XnStrategy_Register(fx.id, &custom, &customH));
    XN_CHECK_TRUE(XnHandle_Valid(customH) != 0);

    /* 同名重复登记：溢出（**不覆盖**），且失败路径不改写出参。 */
    XnHandle dupH = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(fx.id, &custom, &dupH), XN_OVERFLOW);
    XN_CHECK_EQ(dupH, kHandleSentinel);

    /* **原登记未被覆盖**：再查一次，句柄必须与原来完全相同。 */
    XnHandle afterDup = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find("w33_custom_strategy", &afterDup));
    XN_CHECK_EQ(afterDup, customH);

    /* 内建族同名重复登记 ⇒ 同样溢出，内建族的句柄不变。 */
    XnStrategyDesc dupBuiltin = custom;
    dupBuiltin.key = XN_STRAT_KEY_ZLEVEL;
    dupBuiltin.name = "W33 重复登记探针";
    XnHandle dupBuiltinH = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(fx.id, &dupBuiltin, &dupBuiltinH), XN_OVERFLOW);
    XN_CHECK_EQ(dupBuiltinH, kHandleSentinel);
    XnHandle zl = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &zl));
    XN_CHECK_EQ(zl, strat);

    /* ── ⑤ L11 工序分派入口（`XnWorkflow_Dispatch`）——W300 单③ ───────────────
     *
     * **分派落在 L11**（台账 D-261 ③② / D-262 ④ 的裁决 ② 与裁决 4）：L11 → L6 是
     * **向下依赖**（合法），而 L5 → L6 是**向上依赖** ⇒ L5 的 `XnOperation_Generate`
     * **保持桩**，分派入口在本层（`XN/Plan/Workflow.h`）。
     *
     * 本节钉四件事：
     *   ① **分派真的到达族**（不是通用桩）：同一族、同一 opts，**只改"给不给残料
     *      模型"** ⇒ 清根族的**前置条件核对**给出**两个不同的码**（无残料 ⇒
     *      `XN_STRAT_FAULT`；有残料 ⇒ 放行到族入口 ⇒ `XN_NOT_IMPLEMENTED`——诚实桩
     *      不产出刀路）⇒ 证明分派真的走进了**族自己的**守卫。
     *   ② **与族内入口直调逐字节一致**：L11 分派 vs L6 统一入口（`XnStrategy_Run`）
     *      vs **族内入口**（`XnRest_Generate`）⇒ 三者返回码相同、出参**逐字节**
     *      **未改写**（即三者结果一致）。
     *   ③ **三类非法请求**（族不存在 / `opts` 的 `structSize` 不符 / 工位未绑分区）
     *      ⇒ `XN_BAD_PARAM` ＋ **出参哨兵逐字节未改写**。
     *   ④ **L5 门面行为未变**：`XnOperation_Generate` 仍整体降级
     *      `XN_NOT_IMPLEMENTED`（本单**不改** L5 的可观测行为）。
     */
    XnArena* arena = nullptr;
    XN_REQUIRE_TRUE(XnArena_Create(&arena, nullptr) == XN_OK);

    XnRestOpts restOpts;
    XnRest_DefaultOpts(&restOpts);
    XN_CHECK_EQ(restOpts.structSize, static_cast<long long>(sizeof(XnRestOpts)));

    XnStratCommon common;
    XN_CHECK_STATUS(XnStratCommon_Default(&common));

    XnWfDispatchReq req;
    memset(&req, 0, sizeof(req));
    req.structSize = static_cast<int32_t>(sizeof(XnWfDispatchReq));
    req.part = fx.id;
    req.strategy = XN_STRAT_KEY_REST;
    req.op = oph;
    req.opts = &restOpts;
    req.common = &common;
    req.arena = arena;
    req.stock = nullptr;

    /* ① 无残料模型 ⇒ 清根族的**前置条件核对**报 `XN_STRAT_FAULT`（残料模型是本族
     *    的一等输入：缺失即报错，不降级）⇒ **分派真的到达了族自己的守卫**。 */
    XnToolpath* tpNoStock = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpNoStock));
    const XnToolpath* sentinelNoStock = tpNoStock;
    req.out = &tpNoStock;
    XN_CHECK_STATUS_EQ(XnWorkflow_Dispatch(&req), XN_STRAT_FAULT);
    XN_CHECK_TRUE(tpNoStock == sentinelNoStock);   // 出参哨兵逐字节未改写
    XN_CHECK_EQ(XnToolpath_Count(tpNoStock), 0);

    /* 有残料模型 ⇒ 前置条件**放行** ⇒ 进入族入口（诚实桩 ⇒ `XN_NOT_IMPLEMENTED`，
     *    不产出刀路、不写出参）⇒ **与上一条码不同** ⇒ 前置条件真的被调用了。 */
    XnStockModel stock;
    memset(&stock, 0, sizeof(stock));
    stock.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    stock.source = XN_STOCKSRC_SIMULATED;
    stock.predicted = 0;
    stock.nOps = 0;
    stock.bbMin = XnVec3{ 0.0, 0.0, 0.0 };
    stock.bbMax = XnVec3{ 10.0, 20.0, 30.0 };
    stock.residualVol = 0.0;
    stock.removedVol = 0.0;

    XnToolpath* tpWithStock = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpWithStock));
    const XnToolpath* sentinelWithStock = tpWithStock;
    req.stock = &stock;
    req.out = &tpWithStock;
    XN_CHECK_STATUS_EQ(XnWorkflow_Dispatch(&req), XN_NOT_IMPLEMENTED);
    XN_CHECK_TRUE(tpWithStock == sentinelWithStock);
    XN_CHECK_EQ(XnToolpath_Count(tpWithStock), 0);

    /* ② 与"族内入口直调"逐字节一致：三个入口给**同一族、同一 opts、同一残料**。 */
    XnHandle restH = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_REST, &restH));

    XnToolpath* tpL6 = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpL6));
    const XnToolpath* sentinelL6 = tpL6;
    const XnStatus stL6 = XnStrategy_Run(fx.id, restH, oph, &common, &restOpts,
                                          arena, &stock, &tpL6);

    XnToolpath* tpFamily = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpFamily));
    const XnToolpath* sentinelFamily = tpFamily;
    const XnStatus stFamily = XnRest_Generate(&restOpts, &common, oph, arena, &tpFamily);

    XnToolpath* tpL11 = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpL11));
    const XnToolpath* sentinelL11 = tpL11;
    req.out = &tpL11;
    const XnStatus stL11 = XnWorkflow_Dispatch(&req);

    XN_CHECK_EQ(stL11, stL6);
    XN_CHECK_EQ(stL11, stFamily);
    XN_CHECK_TRUE(tpL6 == sentinelL6);             // L6 入口未改写出参
    XN_CHECK_TRUE(tpFamily == sentinelFamily);     // 族内入口未改写出参
    XN_CHECK_TRUE(tpL11 == sentinelL11);           // L11 分派未改写出参
    XN_CHECK_EQ(XnToolpath_Count(tpL11), 0);

    /* ③ 三类非法请求 ⇒ `XN_BAD_PARAM` ＋ 出参哨兵**逐字节未改写**。 */
    /* (a) 族不存在：策略键未在注册表登记。 */
    XnToolpath* tpBadFamily = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBadFamily));
    const XnToolpath* sentinelBadFamily = tpBadFamily;
    req.strategy = "w300_no_such_family";
    req.stock = nullptr;
    req.out = &tpBadFamily;
    XN_CHECK_STATUS_EQ(XnWorkflow_Dispatch(&req), XN_BAD_PARAM);
    XN_CHECK_TRUE(tpBadFamily == sentinelBadFamily);

    /* (b) `opts` 的 `structSize` 与该族 `optsSize` 不符 ⇒ 布局不自证 ⇒ 失败
     *     （不做静默重解释：传错布局若被默许，读到的就是别人的字段）。 */
    XnToolpath* tpBadLayout = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBadLayout));
    const XnToolpath* sentinelBadLayout = tpBadLayout;
    req.strategy = XN_STRAT_KEY_REST;
    const int32_t savedStructSize = restOpts.structSize;
    restOpts.structSize = savedStructSize + 4;
    req.out = &tpBadLayout;
    XN_CHECK_STATUS_EQ(XnWorkflow_Dispatch(&req), XN_BAD_PARAM);
    XN_CHECK_TRUE(tpBadLayout == sentinelBadLayout);
    restOpts.structSize = savedStructSize;

    /* (c) 工位未绑分区：工序句柄**不带分区归属**（`XN_HANDLE_NULL`）。 */
    XnToolpath* tpBadOp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBadOp));
    const XnToolpath* sentinelBadOp = tpBadOp;
    req.op = XN_HANDLE_NULL;
    req.out = &tpBadOp;
    XN_CHECK_STATUS_EQ(XnWorkflow_Dispatch(&req), XN_BAD_PARAM);
    XN_CHECK_TRUE(tpBadOp == sentinelBadOp);
    req.op = oph;

    /* (c') 工位未绑分区：**调用线程未绑定任何分区** ⇒ 同样是 `XN_BAD_PARAM`
     *      （与"绑到了**别的**分区"＝ `XN_WRONG_PARTITION` 是**两种病因**）。 */
    XnToolpath* tpUnbound = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpUnbound));
    const XnToolpath* sentinelUnbound = tpUnbound;
    XnThread_Unbind();
    req.out = &tpUnbound;
    XN_CHECK_STATUS_EQ(XnWorkflow_Dispatch(&req), XN_BAD_PARAM);
    XN_CHECK_TRUE(tpUnbound == sentinelUnbound);
    XN_REQUIRE_TRUE(XnThread_Bind(fx.part) == XN_OK);

    /* ④ **L5 门面行为未变**：本单**不改** `XnOperation_Generate` 的可观测行为 ——
     *    它仍整体降级 `XN_NOT_IMPLEMENTED`，且**不改写**出参。 */
    XnToolpath* tpL5 = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpL5));
    const XnToolpath* sentinelL5 = tpL5;
    XN_CHECK_STATUS_EQ(XnOperation_Generate(fx.id, oph, arena, &tpL5, nullptr),
                        XN_NOT_IMPLEMENTED);
    XN_CHECK_TRUE(tpL5 == sentinelL5);

    XnArena_Destroy(arena);

    TeardownPartition(&fx);
}

// ── 工艺树：建-读往返、抑制与顺序、不级联删除 ─────────────────────────────
XN_TEST(Unit, ProcessTreeRoundTrip)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnProcessChain chain;
    XN_REQUIRE_TRUE(BuildChain(fx.id, &chain));

    /* ── 装夹属性往返（D-41 的读入口） ─────────────────────────────────── */
    XnSetup sview;
    memset(&sview, 0, sizeof(sview));
    XN_CHECK_STATUS(XnSetup_Ask(chain.setup, &sview));
    XN_CHECK_EQ(sview.machine, chain.machine);
    XN_CHECK_EQ(sview.part, XN_HANDLE_NULL);
    XN_CHECK_EQ(sview.seq, 3);
    XN_CHECK_TRUE(sview.name != nullptr && strcmp(sview.name, "W33_SETUP") == 0);
    XN_CHECK_EQ(static_cast<long long>(sview.stock.type),
                static_cast<long long>(XN_STOCK_BLOCK));
    XN_CHECK_NEAR(sview.stock.size.z, 30.0, 1e-12, "毛坯尺寸原样保留（不裁剪）");
    XN_CHECK_EQ(sview.fixture.clampPt, -1);

    /* ── 工序组属性往返 ───────────────────────────────────────────────── */
    XnHandle strat = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
    XnGroup gview;
    memset(&gview, 0, sizeof(gview));
    XN_CHECK_STATUS(XnGroup_Ask(chain.group, &gview));
    XN_CHECK_EQ(gview.setup, chain.setup);
    XN_CHECK_EQ(gview.geomSet, XN_HANDLE_NULL);
    XN_CHECK_EQ(gview.seq, 0);

    /* ── 工序：建-读往返 + 抑制 + 顺序 ────────────────────────────────── */
    XnOperation op = BaseOperation(strat, chain.tool);
    XnHandle oph = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnOperation_Create(fx.id, chain.group, &op, &oph));

    /* 同组第二道工序（取号应递增）。 */
    XnOperation opB = BaseOperation(strat, chain.tool);
    XnHandle ophB = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnOperation_Create(fx.id, chain.group, &opB, &ophB));
    XnOperation viewB;
    memset(&viewB, 0, sizeof(viewB));
    XN_CHECK_STATUS(XnOperation_Ask(ophB, &viewB));
    XN_CHECK_EQ(viewB.number, 2);
    XN_CHECK_EQ(viewB.seq, 1);

    /* 抑制：写进去能读回来（**参数保留**）。 */
    XN_CHECK_STATUS(XnOperation_SetEnabled(oph, 0));
    XnOperation view;
    memset(&view, 0, sizeof(view));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.enabled, 0);
    XN_CHECK_EQ(view.strategy, strat);       // 抑制不丢参数
    XN_CHECK_EQ(view.tool, chain.tool);
    XN_CHECK_STATUS(XnOperation_SetEnabled(oph, 1));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.enabled, 1);

    /* 顺序：可改；同组内唯一 ⇒ 占用别人的号被拒（不静默改动别人的号）。 */
    XN_CHECK_STATUS(XnOperation_SetSeq(oph, 7));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.seq, 7);
    XN_CHECK_STATUS_EQ(XnOperation_SetSeq(ophB, 7), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnOperation_SetSeq(oph, -1), XN_BAD_PARAM);
    XN_CHECK_STATUS(XnOperation_Ask(ophB, &viewB));
    XN_CHECK_EQ(viewB.seq, 1);               // 别人的号没有被改动

    /* ── 列举：两段式（顺序即契约：按槽位号严格升序） ────────────────── */
    XnHandle groups[4];
    int32_t nGroups = kCountSentinel;
    XN_CHECK_STATUS(XnSetup_EnumerateGroups(fx.id, chain.setup, groups, 4, &nGroups));
    XN_CHECK_EQ(nGroups, 1);
    XN_CHECK_EQ(groups[0], chain.group);

    XnHandle ops[4];
    int32_t nOps = kCountSentinel;
    XN_CHECK_STATUS(XnGroup_EnumerateOperations(fx.id, chain.group, ops, 4, &nOps));
    XN_CHECK_EQ(nOps, 2);
    XN_CHECK_EQ(ops[0], oph);                // 槽位号升序 ⇒ 先建的在前
    XN_CHECK_EQ(ops[1], ophB);

    /* ── 预检与删除：Setup 有子 Group ⇒ 不可删；删除**不级联** ────────── */
    int32_t canDel = kCountSentinel;
    XN_CHECK_STATUS(XnSetup_CanDelete(chain.setup, &canDel));
    XN_CHECK_TRUE(canDel != 0);

    XN_CHECK_STATUS(XnSetup_Delete(chain.setup));

    /* 不级联：子 Group 成为孤儿但**仍可读**（处置子节点是调用方的责任）。 */
    XnGroup gview2;
    memset(&gview2, 0, sizeof(gview2));
    XN_CHECK_STATUS(XnGroup_Ask(chain.group, &gview2));
    XN_CHECK_EQ(gview2.setup, chain.setup);

    /* 被删的装夹读不出来了（世代校验）。 */
    XnSetup sview2;
    memset(&sview2, 0, sizeof(sview2));
    XN_CHECK_STATUS_EQ(XnSetup_Ask(chain.setup, &sview2), XN_STALE_HANDLE);

    /* ── W122：工位分段计划（**工位号由引擎按装夹顺序算**） ─────────────────
     *
     * 危害实例（W118 §2.5）：装夹#1 原点 (0,0,0)、装夹#2 原点 (120,0,0)；宿主若
     * 按**刀具号**排序 ⇒ 标记序 = [#2,#1] 而工位表序 = [#1,#2] ⇒ 写出器在 Move 0
     * 切 G54（应是 G55）⇒ **NC 坐标系与实际装夹反过来** ⇒ 偏 120.0 mm ⇒ 过切 /
     * 撞夹具。⇒ 本段的**核心**断言：**调用方把工序数组反序传入，工位号仍按装夹
     * 序给出**（宿主无法把工位编号反）。 */
    {
        XnHandle setupA = XN_HANDLE_NULL;   // 装夹序 0
        XnHandle groupA = XN_HANDLE_NULL;
        XnHandle setupB = XN_HANDLE_NULL;   // 装夹序 1
        XnHandle groupB = XN_HANDLE_NULL;
        XN_REQUIRE_TRUE(BuildSetupWithSeq(fx.id, chain.machine, 0, "W122_SETUP_A",
                                          &setupA, &groupA));
        XN_REQUIRE_TRUE(BuildSetupWithSeq(fx.id, chain.machine, 1, "W122_SETUP_B",
                                          &setupB, &groupB));

        /* 装夹 A：两道工序（第一道 / 第二道）；装夹 B：一道工序。 */
        XnHandle ophA = XN_HANDLE_NULL;
        XnHandle ophA2 = XN_HANDLE_NULL;
        XnHandle ophB = XN_HANDLE_NULL;
        {
            XnOperation op = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupA, &op, &ophA));
            XnOperation op2 = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupA, &op2, &ophA2));
            XnOperation op3 = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupB, &op3, &ophB));
        }

        /* ① 两个装夹各一道工序 ⇒ 工位号 0 / 1；各自的第一道 isNewStation = 1。 */
        XnHandle ops1[2] = { ophA, ophB };
        XnStationPlanEntry plan1[2];
        memset(plan1, 0x5A, sizeof(plan1));
        int32_t nOut1 = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops1, 2, plan1, 2, &nOut1));
        XN_CHECK_EQ(nOut1, 2);
        XN_CHECK_EQ(plan1[0].structSize, static_cast<long long>(sizeof(XnStationPlanEntry)));
        XN_CHECK_EQ(plan1[0].opIndex, 0);
        XN_CHECK_EQ(plan1[0].station, 0);
        XN_CHECK_EQ(plan1[0].isNewStation, 1);
        XN_CHECK_EQ(plan1[1].opIndex, 1);
        XN_CHECK_EQ(plan1[1].station, 1);
        XN_CHECK_EQ(plan1[1].isNewStation, 1);

        /* ② **顺序无关（硬判据）**：调用方把数组**反序**传入 ⇒ 工位号仍按装夹
         *    序给出（装夹序小的 = 0）⇒ 宿主无法把工位编号反。 */
        XnHandle ops2[2] = { ophB, ophA };
        XnStationPlanEntry plan2[2];
        memset(plan2, 0x5A, sizeof(plan2));
        int32_t nOut2 = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops2, 2, plan2, 2, &nOut2));
        XN_CHECK_EQ(nOut2, 2);
        XN_CHECK_EQ(plan2[0].opIndex, 1);        // 计划按**工位顺序**排列
        XN_CHECK_EQ(plan2[0].station, 0);
        XN_CHECK_EQ(plan2[0].isNewStation, 1);
        XN_CHECK_EQ(plan2[1].opIndex, 0);
        XN_CHECK_EQ(plan2[1].station, 1);
        XN_CHECK_EQ(plan2[1].isNewStation, 1);

        /* ③ 同一装夹两道工序 ⇒ 两条**同** `station`，只有第一道 isNewStation = 1。 */
        XnHandle ops3[3] = { ophA, ophA2, ophB };
        XnStationPlanEntry plan3[3];
        memset(plan3, 0x5A, sizeof(plan3));
        int32_t nOut3 = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops3, 3, plan3, 3, &nOut3));
        XN_CHECK_EQ(nOut3, 3);
        XN_CHECK_EQ(plan3[0].opIndex, 0);
        XN_CHECK_EQ(plan3[0].station, 0);
        XN_CHECK_EQ(plan3[0].isNewStation, 1);
        XN_CHECK_EQ(plan3[1].opIndex, 1);
        XN_CHECK_EQ(plan3[1].station, 0);        // 同一装夹 ⇒ **同号**
        XN_CHECK_EQ(plan3[1].isNewStation, 0);   // 不是第一道 ⇒ 不打标记
        XN_CHECK_EQ(plan3[2].opIndex, 2);
        XN_CHECK_EQ(plan3[2].station, 1);
        XN_CHECK_EQ(plan3[2].isNewStation, 1);

        /* ③-b 同一装夹内**反序**传入 ⇒ "第一道"仍由**装夹内的既有排序口径**
         *      决定（`Operation.seq` → 工序号），**不由调用方数组顺序**决定。 */
        XnHandle ops4[3] = { ophA2, ophA, ophB };
        XnStationPlanEntry plan4[3];
        memset(plan4, 0x5A, sizeof(plan4));
        int32_t nOut4 = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops4, 3, plan4, 3, &nOut4));
        XN_CHECK_EQ(nOut4, 3);
        XN_CHECK_EQ(plan4[0].opIndex, 1);        // 仍是装夹 A 的**第一道**
        XN_CHECK_EQ(plan4[0].station, 0);
        XN_CHECK_EQ(plan4[0].isNewStation, 1);
        XN_CHECK_EQ(plan4[1].opIndex, 0);
        XN_CHECK_EQ(plan4[1].station, 0);
        XN_CHECK_EQ(plan4[1].isNewStation, 0);

        /* ⑦ 确定性（P6）：同一输入连跑两次 ⇒ 计划**逐字节相同**。 */
        XnStationPlanEntry plan5[3];
        XnStationPlanEntry plan6[3];
        memset(plan5, 0x5A, sizeof(plan5));
        memset(plan6, 0x5A, sizeof(plan6));
        int32_t nOut5 = kCountSentinel;
        int32_t nOut6 = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops3, 3, plan5, 3, &nOut5));
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops3, 3, plan6, 3, &nOut6));
        XN_CHECK_EQ(nOut5, nOut6);
        XN_CHECK_EQ(memcmp(plan5, plan6, sizeof(plan5)), 0);
    }

    /* ── W125：工位程序装配（**"多工序 → 一条 IR"的拼接层**） ──────────────────
     *
     * 危害实例（W118 §2.5）：装夹#1 原点 (0,0,0)、装夹#2 原点 (120,0,0)；宿主若
     * 按**刀具号**排序 ⇒ 标记序 = [#2,#1] 而工位表序 = [#1,#2] ⇒ 写出器在 Move 0
     * 切 G54（应是 G55）⇒ **NC 坐标系与实际装夹反过来** ⇒ 偏 120.0 mm ⇒ 过切 /
     * 撞夹具。⇒ 本段的**核心**断言：**调用方把工序数组反序传入，装配结果仍按
     * 装夹序**（宿主无法把工位编号反）。
     *
     * **标记落点口径**（W125 组员拍板；理由见 `src/Plan/Workflow.cpp` 说明段）：
     * 标记落在**该工位在装配结果里的第一条 Move** 上，**含工位 0**——因为
     * `XN_LINK_STATION` 的语义是"工位序号 = 该标记在刀路中的**出现序号**，0 起"
     * ⇒ 标记的出现序必须**等于**工位号；否则写出器会在错误的坐标系上切 G54 族。*/
    {
        XnHandle setupA = XN_HANDLE_NULL;   // 装夹序 0
        XnHandle groupA = XN_HANDLE_NULL;
        XnHandle setupB = XN_HANDLE_NULL;   // 装夹序 1
        XnHandle groupB = XN_HANDLE_NULL;
        XN_REQUIRE_TRUE(BuildSetupWithSeq(fx.id, chain.machine, 0, "W125_SETUP_A",
                                          &setupA, &groupA));
        XN_REQUIRE_TRUE(BuildSetupWithSeq(fx.id, chain.machine, 1, "W125_SETUP_B",
                                          &setupB, &groupB));
        XnHandle ophA = XN_HANDLE_NULL;
        XnHandle ophA2 = XN_HANDLE_NULL;
        XnHandle ophB = XN_HANDLE_NULL;
        {
            XnOperation o1 = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupA, &o1, &ophA));
            XnOperation o2 = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupA, &o2, &ophA2));
            XnOperation o3 = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupB, &o3, &ophB));
        }

        /* 源刀路：装夹 A 的两道工序（2 条 + 1 条）、装夹 B 的一道工序（3 条）。
         * A 的首条带 `XN_LINK_CUT`、B 的首条带 `XN_LINK_RETRACT` ⇒ 用来测
         * **标记覆盖优先级**（`STATION` 胜出，D-153 ⑥）。*/
        XnArena* arena = nullptr;
        XN_REQUIRE_TRUE(XnArena_Create(&arena, nullptr) == XN_OK);
        XnToolpath* pathA = nullptr;
        XnToolpath* pathA2 = nullptr;
        XnToolpath* pathB = nullptr;
        XnToolpath* pathEmpty = nullptr;
        XnToolpath* out = nullptr;
        XnToolpath* outRev = nullptr;
        XnToolpath* outDet = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathA) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathA2) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathB) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathEmpty) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &out) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outRev) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outDet) == XN_OK);
        XnMove srcA0 = BaseMove(1.0, 0.0, 0.0, 100.0);
        srcA0.link = XN_LINK_CUT;
        XnMove srcA1 = BaseMove(2.0, 0.0, 0.0, 110.0);
        XnMove srcA2 = BaseMove(3.0, 0.0, 0.0, 120.0);
        XnMove srcB0 = BaseMove(101.0, 0.0, 0.0, 130.0);
        srcB0.link = XN_LINK_RETRACT;
        XnMove srcB1 = BaseMove(102.0, 0.0, 0.0, 140.0);
        srcB1.link = XN_LINK_CUT;
        XnMove srcB2 = BaseMove(103.0, 0.0, 0.0, 150.0);
        XN_CHECK_STATUS(XnToolpath_Push(pathA, &srcA0));
        XN_CHECK_STATUS(XnToolpath_Push(pathA, &srcA1));
        XN_CHECK_STATUS(XnToolpath_Push(pathA2, &srcA2));
        XN_CHECK_STATUS(XnToolpath_Push(pathB, &srcB0));
        XN_CHECK_STATUS(XnToolpath_Push(pathB, &srcB1));
        XN_CHECK_STATUS(XnToolpath_Push(pathB, &srcB2));
        XN_CHECK_EQ(XnToolpath_Count(pathEmpty), 0);   // 空刀路（Count == 0）

        XnOpPathPair items[3];
        memset(items, 0, sizeof(items));
        for (int32_t i = 0; i < 3; ++i) {
            items[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
        }
        items[0].op = ophA;
        items[0].path = pathA;
        items[1].op = ophA2;
        items[1].path = pathA2;
        items[2].op = ophB;
        items[2].path = pathB;

        /* ① **两装夹**（A 两道工序 + B 一道）⇒ Move 数 = 2 + 1 + 3 = 6；
         *    **每个工位恰好一个**标记：A 的第一条（Move 0）与 B 的第一条（Move 3）
         *    ⇒ 工位数 = 2。*/
        XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, items, 3, out, arena));
        XN_CHECK_EQ(XnToolpath_Count(out), 6);
        XN_CHECK_EQ(CountStationMarks(out), 2);
        {
            const XnMove* m0 = MoveAt(out, 0);
            const XnMove* m1 = MoveAt(out, 1);
            const XnMove* m2 = MoveAt(out, 2);
            const XnMove* m3 = MoveAt(out, 3);
            const XnMove* m4 = MoveAt(out, 4);
            const XnMove* m5 = MoveAt(out, 5);
            XN_REQUIRE_TRUE(m0 != nullptr && m1 != nullptr && m2 != nullptr);
            XN_REQUIRE_TRUE(m3 != nullptr && m4 != nullptr && m5 != nullptr);
            /* 标记落点 = 该工位的**第一条 Move**（工位 0 也带标记）。 */
            XN_CHECK_EQ(static_cast<long long>(m0->link),
                        static_cast<long long>(XN_LINK_STATION));
            XN_CHECK_EQ(static_cast<long long>(m3->link),
                        static_cast<long long>(XN_LINK_STATION));
            /* **标记覆盖优先级**：`STATION` 胜出（源分别是 CUT / RETRACT）。 */
            XN_CHECK_EQ(static_cast<long long>(srcA0.link), static_cast<long long>(XN_LINK_CUT));
            XN_CHECK_EQ(static_cast<long long>(srcB0.link),
                        static_cast<long long>(XN_LINK_RETRACT));
            /* **别的 Move 的 `link` 一个未改**（含同工位的第二道工序）。 */
            XN_CHECK_EQ(static_cast<long long>(m1->link), static_cast<long long>(XN_LINK_NONE));
            XN_CHECK_EQ(static_cast<long long>(m2->link), static_cast<long long>(XN_LINK_NONE));
            XN_CHECK_EQ(static_cast<long long>(m4->link), static_cast<long long>(XN_LINK_CUT));
            XN_CHECK_EQ(static_cast<long long>(m5->link), static_cast<long long>(XN_LINK_NONE));
            /* **坐标原样搬运**：除 `link` 外**逐位相同**（坐标 / 刀轴 / 进给 / 转速）。 */
            XN_CHECK_TRUE(SameExceptLink(*m0, srcA0));
            XN_CHECK_TRUE(SameExceptLink(*m1, srcA1));
            XN_CHECK_TRUE(SameExceptLink(*m2, srcA2));
            XN_CHECK_TRUE(SameExceptLink(*m3, srcB0));
            XN_CHECK_TRUE(SameExceptLink(*m4, srcB1));
            XN_CHECK_TRUE(SameExceptLink(*m5, srcB2));
            XN_CHECK_NEAR(m0->pt.x, 1.0, 0.0, "坐标原样搬运（0 容差 = 位型硬判据）");
            XN_CHECK_NEAR(m3->pt.x, 101.0, 0.0, "坐标原样搬运（0 容差 = 位型硬判据）");
            XN_CHECK_NEAR(m4->feed, srcB1.feed, 0.0, "进给原样搬运");
            XN_CHECK_NEAR(m4->rpm, srcB1.rpm, 0.0, "转速原样搬运");
        }

        /* ② **反序输入（硬判据）**：调用方把数组**反序**传入 ⇒ 装配结果**逐字节
         *    相同**（顺序仍按装夹序 ⇒ 宿主无法把工位编号反）。*/
        XnOpPathPair itemsRev[3];
        memset(itemsRev, 0, sizeof(itemsRev));
        for (int32_t i = 0; i < 3; ++i) {
            itemsRev[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
        }
        itemsRev[0].op = ophB;
        itemsRev[0].path = pathB;
        itemsRev[1].op = ophA2;
        itemsRev[1].path = pathA2;
        itemsRev[2].op = ophA;
        itemsRev[2].path = pathA;
        XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsRev, 3, outRev, arena));
        XN_CHECK_EQ(XnToolpath_Count(outRev), 6);
        XN_CHECK_EQ(CountStationMarks(outRev), 2);
        {
            /* 逐条比对：反序输入与正序输入的产出**完全一致**。 */
            bool same = true;
            for (int32_t i = 0; i < 6; ++i) {
                const XnMove* a = MoveAt(out, i);
                const XnMove* b = MoveAt(outRev, i);
                if (a == nullptr || b == nullptr || memcmp(a, b, sizeof(XnMove)) != 0) {
                    same = false;
                }
            }
            XN_CHECK_TRUE(same);
            const XnMove* r0 = MoveAt(outRev, 0);
            const XnMove* r3 = MoveAt(outRev, 3);
            XN_REQUIRE_TRUE(r0 != nullptr && r3 != nullptr);
            XN_CHECK_EQ(static_cast<long long>(r0->link),
                        static_cast<long long>(XN_LINK_STATION));
            XN_CHECK_EQ(static_cast<long long>(r3->link),
                        static_cast<long long>(XN_LINK_STATION));
            XN_CHECK_NEAR(r0->pt.x, 1.0, 0.0, "反序输入后**装夹 A 仍在前**");
        }

        /* ③ **确定性**（P6）：同一输入装配两次 ⇒ 产出**逐字节相同**。 */
        XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, items, 3, outDet, arena));
        {
            bool same = true;
            for (int32_t i = 0; i < 6; ++i) {
                const XnMove* a = MoveAt(out, i);
                const XnMove* b = MoveAt(outDet, i);
                if (a == nullptr || b == nullptr || memcmp(a, b, sizeof(XnMove)) != 0) {
                    same = false;
                }
            }
            XN_CHECK_TRUE(same);
        }

        /* ④ **空刀路的工序**：① `path == NULL` ② `Count == 0` ⇒ **跳过**（不产
         *    Move），但**仍参与装夹分组**。
         *    ④-a 首道工序刀路为空、同一装夹还有第二道 ⇒ 标记**顺延**到该装夹的
         *         **第一条实际 Move**（否则该工位在 IR 里就没有标记 ⇒ 写出器不会
         *         切坐标系 ⇒ 过切侧）。
         *    ④-b 整个工位**一条 Move 都不产** ⇒ 该工位**无标记**（如实登记）⇒
         *         标记**不会**打到别工位的刀位上。*/
        {
            XnToolpath* outEmpty = nullptr;
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outEmpty) == XN_OK);
            XnOpPathPair itemsNull[3];
            memset(itemsNull, 0, sizeof(itemsNull));
            for (int32_t i = 0; i < 3; ++i) {
                itemsNull[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
            }
            itemsNull[0].op = ophA;
            itemsNull[0].path = nullptr;          // ① 空指针
            itemsNull[1].op = ophA2;
            itemsNull[1].path = pathA2;
            itemsNull[2].op = ophB;
            itemsNull[2].path = pathB;
            XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsNull, 3, outEmpty, arena));
            XN_CHECK_EQ(XnToolpath_Count(outEmpty), 4);      // 0 + 1 + 3
            XN_CHECK_EQ(CountStationMarks(outEmpty), 2);
            {
                const XnMove* e0 = MoveAt(outEmpty, 0);
                const XnMove* e1 = MoveAt(outEmpty, 1);
                XN_REQUIRE_TRUE(e0 != nullptr && e1 != nullptr);
                /* ④-a 标记顺延到装夹 A 的第一条**实际** Move。 */
                XN_CHECK_EQ(static_cast<long long>(e0->link),
                            static_cast<long long>(XN_LINK_STATION));
                XN_CHECK_TRUE(SameExceptLink(*e0, srcA2));
                XN_CHECK_EQ(static_cast<long long>(e1->link),
                            static_cast<long long>(XN_LINK_STATION));
            }

            /* ④-b：装夹 A 的**两道工序都空** ⇒ 该工位**无标记**；装夹 B 的
             *     首条仍带标记（**没有**把 A 的标记打在 B 的刀位上）。*/
            XnToolpath* outEmpty2 = nullptr;
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outEmpty2) == XN_OK);
            XnOpPathPair itemsEmpty[3];
            memset(itemsEmpty, 0, sizeof(itemsEmpty));
            for (int32_t i = 0; i < 3; ++i) {
                itemsEmpty[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
            }
            itemsEmpty[0].op = ophA;
            itemsEmpty[0].path = pathEmpty;        // ② Count == 0
            itemsEmpty[1].op = ophA2;
            itemsEmpty[1].path = nullptr;          // ① 空指针
            itemsEmpty[2].op = ophB;
            itemsEmpty[2].path = pathB;
            XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsEmpty, 3, outEmpty2, arena));
            XN_CHECK_EQ(XnToolpath_Count(outEmpty2), 3);      // 0 + 0 + 3
            XN_CHECK_EQ(CountStationMarks(outEmpty2), 1);     // **该工位无标记**
            {
                const XnMove* f0 = MoveAt(outEmpty2, 0);
                XN_REQUIRE_TRUE(f0 != nullptr);
                XN_CHECK_EQ(static_cast<long long>(f0->link),
                            static_cast<long long>(XN_LINK_STATION));
                XN_CHECK_TRUE(SameExceptLink(*f0, srcB0));
            }
        }

        /* ⑤ **跨入口不变量**：装配出的标记序号（出现序号，0 起）== `XnWorkflow_
         *    PlanStations` 给出的**工位号** ⇒ "标记序 == 工位表序"这条 W118 §2.4
         *    的不变量**由构造保证**（每个工位都产 Move 时）。*/
        {
            XnHandle ops[3] = { ophA, ophA2, ophB };
            XnStationPlanEntry plan[3];
            memset(plan, 0, sizeof(plan));
            int32_t nOutPlan = kCountSentinel;
            XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, ops, 3, plan, 3, &nOutPlan));
            XN_CHECK_EQ(nOutPlan, 3);
            XN_CHECK_EQ(plan[0].station, 0);
            XN_CHECK_EQ(plan[1].station, 0);
            XN_CHECK_EQ(plan[2].station, 1);
            /* 计划里 2 个工位（0 / 1）⇒ 装配结果里 2 个标记，出现序号 0 / 1。 */
            XN_CHECK_EQ(CountStationMarks(out), plan[2].station + 1);
        }

        /* ⑥ **W159（D-191 ③ ④ ⑤ ⑥）**：装配层**补写 `XnMove.tool`（T 号）**——
         *    **IR 绑定缺口**：IR 此前**不携带「Move → 刀」绑定**（全仓只有 CL 读入器
         *    写 `mv->tool`）⇒ 写出器的 T 字唯一真源 `XnMove.tool` **恒为 0** ⇒ NC 里
         *    **一条 T 指令都不出**（⇒ 漏换刀 100%）。本段钉死四条判据：
         *      ① **逐条 Move** 补写**本工序**的刀号（两个工序 ⇒ 两个不同 T 号 ⇒ 证明
         *         取的是"**本工序**那把刀"，不是全局一个）；
         *      ② **原值非 0 一律不改写**（宿主注入 `tool = 7` ⇒ 装配后仍是 7）；
         *      ③ **查不到刀号 ⇒ 不写、不失败**（刀具实体已删 ⇒ `tool` 保持 0，装配
         *         仍 `XN_OK`）；
         *      ④ **其余字段逐位未改**（坐标 / 刀轴 / 进给 / 转速 / 补偿 / 关节角），
         *         且 `link` **只在标记落点**被覆盖、其余原样搬运。*/
        {
            /* 三个刀具实体：**刀号互不相同**（5 / 9 / 4）⇒ 可区分"取的是哪把刀"。*/
            XnToolOpts tOpts5 = BaseToolOpts();
            tOpts5.number = 5;
            XnToolOpts tOpts9 = BaseToolOpts();
            tOpts9.number = 9;
            XnToolOpts tOpts4 = BaseToolOpts();
            tOpts4.number = 4;
            XnHandle tool5 = XN_HANDLE_NULL;
            XnHandle tool9 = XN_HANDLE_NULL;
            XnHandle tool4 = XN_HANDLE_NULL;
            XN_REQUIRE_TRUE(XnTool_Create(fx.id, &tOpts5, &tool5) == XN_OK);
            XN_REQUIRE_TRUE(XnTool_Create(fx.id, &tOpts9, &tool9) == XN_OK);
            XN_REQUIRE_TRUE(XnTool_Create(fx.id, &tOpts4, &tool4) == XN_OK);
            {
                /* **刀号确已落库**（否则下面的期望值没有意义）。*/
                XnTool probe5;
                XnTool probe9;
                XN_REQUIRE_TRUE(XnTool_Ask(tool5, &probe5) == XN_OK);
                XN_REQUIRE_TRUE(XnTool_Ask(tool9, &probe9) == XN_OK);
                XN_CHECK_EQ(probe5.number, 5);
                XN_CHECK_EQ(probe9.number, 9);
            }

            /* **每道工序各占一个组** ⇒ 组内只有一道工序 ⇒ 装配顺序**无歧义**
             * （排序键：装夹序 → 组序 → 工序序 → 工序号 → 调用方下标）。*/
            XnHandle groupT1 = XN_HANDLE_NULL;
            XnHandle groupT2 = XN_HANDLE_NULL;
            XnHandle groupT3 = XN_HANDLE_NULL;
            XnHandle groupT4 = XN_HANDLE_NULL;
            XN_REQUIRE_TRUE(XnGroup_Create(fx.id, setupA, XN_HANDLE_NULL, &groupT1) == XN_OK);
            XN_REQUIRE_TRUE(XnGroup_Create(fx.id, setupB, XN_HANDLE_NULL, &groupT2) == XN_OK);
            XN_REQUIRE_TRUE(XnGroup_Create(fx.id, setupA, XN_HANDLE_NULL, &groupT3) == XN_OK);
            XN_REQUIRE_TRUE(XnGroup_Create(fx.id, setupA, XN_HANDLE_NULL, &groupT4) == XN_OK);
            XnHandle ophT1 = XN_HANDLE_NULL;
            XnHandle ophT2 = XN_HANDLE_NULL;
            XnHandle ophT3 = XN_HANDLE_NULL;
            XnHandle ophT4 = XN_HANDLE_NULL;
            {
                XnOperation op1 = BaseOperation(strat, tool5);
                XnOperation op2 = BaseOperation(strat, tool9);
                XnOperation op3 = BaseOperation(strat, tool4);
                XnOperation op4 = BaseOperation(strat, tool5);
                XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groupT1, &op1, &ophT1) == XN_OK);
                XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groupT2, &op2, &ophT2) == XN_OK);
                XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groupT3, &op3, &ophT3) == XN_OK);
                XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groupT4, &op4, &ophT4) == XN_OK);
            }

            XnToolpath* pathT1 = nullptr;
            XnToolpath* pathT2 = nullptr;
            XnToolpath* pathT3 = nullptr;
            XnToolpath* pathT4 = nullptr;
            XnToolpath* outTool = nullptr;
            XnToolpath* outHost = nullptr;
            XnToolpath* outDead = nullptr;
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathT1) == XN_OK);
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathT2) == XN_OK);
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathT3) == XN_OK);
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathT4) == XN_OK);
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outTool) == XN_OK);
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outHost) == XN_OK);
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outDead) == XN_OK);

            /* 源刀路：`tool` **原值 0**（引擎产出形态）⇒ 装配层**应当补写**。
             * `srcT1_0` 带 `XN_LINK_CUT`、`srcT1_1` 带 `XN_COMP_LEFT` ⇒ 用来证明
             * "除 `link` / `tool` 外**逐位**未改"。*/
            XnMove srcT1_0 = BaseMove(11.0, 1.0, 2.0, 210.0);
            srcT1_0.tool = 0;
            srcT1_0.link = XN_LINK_CUT;
            XnMove srcT1_1 = BaseMove(12.0, 1.5, 2.5, 220.0);
            srcT1_1.tool = 0;
            srcT1_1.comp = XN_COMP_LEFT;
            XnMove srcT2_0 = BaseMove(111.0, 3.0, 4.0, 230.0);
            srcT2_0.tool = 0;
            XnMove srcT3_0 = BaseMove(211.0, 5.0, 6.0, 240.0);
            srcT3_0.tool = 0;
            XnMove srcT4_0 = BaseMove(311.0, 7.0, 8.0, 250.0);
            srcT4_0.tool = 7;                        // **宿主已注入的刀号** ⇒ 不得被覆盖
            XN_CHECK_STATUS(XnToolpath_Push(pathT1, &srcT1_0));
            XN_CHECK_STATUS(XnToolpath_Push(pathT1, &srcT1_1));
            XN_CHECK_STATUS(XnToolpath_Push(pathT2, &srcT2_0));
            XN_CHECK_STATUS(XnToolpath_Push(pathT3, &srcT3_0));
            XN_CHECK_STATUS(XnToolpath_Push(pathT4, &srcT4_0));

            /* ① **逐条 Move 补写本工序的刀号**：工序 T1（刀号 5，装夹 A）两条 +
             *    工序 T2（刀号 9，装夹 B）一条 ⇒ 装配序 = 装夹序 ⇒ 5 / 5 / 9。*/
            {
                XnOpPathPair itemsTool[2];
                memset(itemsTool, 0, sizeof(itemsTool));
                for (int32_t i = 0; i < 2; ++i) {
                    itemsTool[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
                }
                itemsTool[0].op = ophT1;
                itemsTool[0].path = pathT1;
                itemsTool[1].op = ophT2;
                itemsTool[1].path = pathT2;
                XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsTool, 2, outTool, arena));
                XN_CHECK_EQ(XnToolpath_Count(outTool), 3);
                const XnMove* t0 = MoveAt(outTool, 0);
                const XnMove* t1 = MoveAt(outTool, 1);
                const XnMove* t2 = MoveAt(outTool, 2);
                XN_REQUIRE_TRUE(t0 != nullptr && t1 != nullptr && t2 != nullptr);
                /* **逐条**都写上了（T1 的两条都是 5）⇒ 不是"只给工序首条打标"。*/
                XN_CHECK_EQ(t0->tool, 5);
                XN_CHECK_EQ(t1->tool, 5);
                /* **本工序**的刀号（T2 的刀号是 9，不是 T1 的 5）。*/
                XN_CHECK_EQ(t2->tool, 9);
                /* ④ **其余字段逐位未改**（`memcmp` 硬判据，0 容差）。*/
                XN_CHECK_TRUE(SameExceptLinkAndTool(*t0, srcT1_0));
                XN_CHECK_TRUE(SameExceptLinkAndTool(*t1, srcT1_1));
                XN_CHECK_TRUE(SameExceptLinkAndTool(*t2, srcT2_0));
                /* ④ **逐字段**再钉一遍（坐标 / 刀轴 / 进给 / 转速 / 补偿）。*/
                XN_CHECK_NEAR(t0->pt.x, 11.0, 0.0, "坐标原样搬运（0 容差 = 位型硬判据）");
                XN_CHECK_NEAR(t1->pt.y, 1.5, 0.0, "坐标原样搬运（0 容差 = 位型硬判据）");
                XN_CHECK_NEAR(t1->axis.z, 1.0, 0.0, "刀轴原样搬运（0 容差 = 位型硬判据）");
                XN_CHECK_NEAR(t1->feed, 220.0, 0.0, "进给原样搬运");
                XN_CHECK_NEAR(t2->rpm, 800.0, 0.0, "转速原样搬运");
                XN_CHECK_EQ(static_cast<long long>(t1->comp),
                            static_cast<long long>(XN_COMP_LEFT));
                /* ④ **`link` 只在标记落点被覆盖**：工位 0 首条 ⇒ STATION 胜出 CUT；
                 *    其余两条原样搬运。*/
                XN_CHECK_EQ(static_cast<long long>(t0->link),
                            static_cast<long long>(XN_LINK_STATION));
                XN_CHECK_EQ(static_cast<long long>(t1->link),
                            static_cast<long long>(XN_LINK_NONE));
                XN_CHECK_EQ(static_cast<long long>(t2->link),
                            static_cast<long long>(XN_LINK_STATION));
            }

            /* ② **宿主已注入的刀号不被覆盖**（`tool = 7` ⇒ 装配后仍是 7）。*/
            {
                XnOpPathPair itemsHost[1];
                memset(itemsHost, 0, sizeof(itemsHost));
                itemsHost[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
                itemsHost[0].op = ophT4;
                itemsHost[0].path = pathT4;
                XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsHost, 1, outHost, arena));
                XN_CHECK_EQ(XnToolpath_Count(outHost), 1);
                const XnMove* h0 = MoveAt(outHost, 0);
                XN_REQUIRE_TRUE(h0 != nullptr);
                XN_CHECK_EQ(h0->tool, 7);
                XN_CHECK_TRUE(SameExceptLinkAndTool(*h0, srcT4_0));
            }

            /* ③ **查不到刀号 ⇒ 不写、不失败**：刀具实体已删（世代号推进 ⇒ 句柄悬空）
             *    ⇒ `XnTool_Ask` 不可读 ⇒ `tool` **保持 0**（= 「不换刀」）⇒ 装配
             *    **仍成功**（不臆造刀号、不叠一层失败）。*/
            {
                XN_REQUIRE_TRUE(XnStore_Destroy(fx.part, tool4) == XN_OK);
                XnTool dead;
                XN_CHECK_STATUS_EQ(XnTool_Ask(tool4, &dead), XN_STALE_HANDLE);
                XnOpPathPair itemsDead[1];
                memset(itemsDead, 0, sizeof(itemsDead));
                itemsDead[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
                itemsDead[0].op = ophT3;
                itemsDead[0].path = pathT3;
                XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsDead, 1, outDead, arena));
                XN_CHECK_EQ(XnToolpath_Count(outDead), 1);
                const XnMove* d0 = MoveAt(outDead, 0);
                XN_REQUIRE_TRUE(d0 != nullptr);
                XN_CHECK_EQ(d0->tool, 0);            // **保持 0** = 「不换刀」
                XN_CHECK_TRUE(SameExceptLinkAndTool(*d0, srcT3_0));
            }

            /* ④ **W159 rev2（D-69 兑现）**：刀具查号的**两种病因可分**——
             *    ① 「**刀具实体已删**」⇒ 不写不失败（**本块 ③ 已钉**）；
             *    ② 「**调用方分区用错了**」⇒ **报 `XN_WRONG_PARTITION`**（**兑现**入口
             *       `@retval` 的**既有**承诺，**不是新增契约**）且 **`out` 逐字节未改写**
             *       （失败发生在**预检遍** ⇒ 零写入 ⇒ 本层的"半写"语义**不受影响**）。*/
            {
                /* **机制探针**：刀具读**按线程当前绑定的分区**解析句柄（`XnTool_Ask`
                 * ⇒ `sCurrentPartition` ⇒ `XnStore_Lookup` **先校分区归属**）⇒ 绑到
                 * 别的分区 ⇒ `XN_WRONG_PARTITION`；而**实体已删** ⇒ `XN_STALE_HANDLE`
                 * （本块 ③ 已钉）⇒ **两病因本来可分**（D-69）⇒ 装配层**必须**分别
                 * 处置：前者不写不失败，后者**必须上报**。*/
                XN_REQUIRE_TRUE(CreateSecondPartition(&fx));
                XN_REQUIRE_TRUE(XnThread_Bind(fx.part2) == XN_OK);
                {
                    XnTool probe;
                    memset(&probe, 0xA5, sizeof(probe));
                    XnTool sentinelProbe = probe;
                    XN_CHECK_STATUS_EQ(XnTool_Ask(tool5, &probe), XN_WRONG_PARTITION);
                    /* 失败路径**不改写调用方出参**。*/
                    XN_CHECK_EQ(memcmp(&probe, &sentinelProbe, sizeof(probe)), 0);
                }

                /* **入口级**：线程绑在**别的分区** ⇒ 装配报 `XN_WRONG_PARTITION`。*/
                XnToolpath* outCross = nullptr;
                XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outCross) == XN_OK);
                /* **哨兵**：先往 `out` 里写一条 Move ⇒ 失败后必须**逐字节未变**
                 * （`XnToolpath` 不透明 ⇒ 按**可观测面**核对：条数 + 每条 Move 的字节）。*/
                XnMove sentinel = BaseMove(999.0, 9.0, 9.0, 99.0);
                sentinel.tool = 42;
                XN_CHECK_STATUS(XnToolpath_Push(outCross, &sentinel));
                XN_REQUIRE_TRUE(XnToolpath_Count(outCross) == 1);
                {
                    XnOpPathPair itemsCross[1];
                    memset(itemsCross, 0, sizeof(itemsCross));
                    itemsCross[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
                    itemsCross[0].op = ophT1;             // 工序在分区 0
                    itemsCross[0].path = pathT1;
                    XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, itemsCross, 1,
                                                                    outCross, arena),
                                       XN_WRONG_PARTITION);
                    /* **`out` 逐字节未改写**（条数未增 + 哨兵逐字节未变）。*/
                    XN_CHECK_EQ(XnToolpath_Count(outCross), 1);
                    const XnMove* s0 = MoveAt(outCross, 0);
                    XN_REQUIRE_TRUE(s0 != nullptr);
                    XN_CHECK_EQ(memcmp(s0, &sentinel, sizeof(XnMove)), 0);
                }

                /* **入口级（同一病因的另一条触发路径）**：**句柄属别的分区**
                 * （工序在分区 0，而 `part` 传分区 1）⇒ 同样 `XN_WRONG_PARTITION`
                 * 且 `out` 同样零写入。*/
                {
                    XnToolpath* outCross2 = nullptr;
                    XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outCross2) == XN_OK);
                    XnMove sentinel2 = BaseMove(888.0, 8.0, 8.0, 88.0);
                    sentinel2.tool = 43;
                    XN_CHECK_STATUS(XnToolpath_Push(outCross2, &sentinel2));
                    XN_REQUIRE_TRUE(XnToolpath_Count(outCross2) == 1);
                    XnOpPathPair itemsCross2[1];
                    memset(itemsCross2, 0, sizeof(itemsCross2));
                    itemsCross2[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
                    itemsCross2[0].op = ophT1;            // 工序在分区 0
                    itemsCross2[0].path = pathT1;
                    XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id2, itemsCross2, 1,
                                                                    outCross2, arena),
                                       XN_WRONG_PARTITION);
                    XN_CHECK_EQ(XnToolpath_Count(outCross2), 1);
                    const XnMove* s2 = MoveAt(outCross2, 0);
                    XN_REQUIRE_TRUE(s2 != nullptr);
                    XN_CHECK_EQ(memcmp(s2, &sentinel2, sizeof(XnMove)), 0);
                }

                /* **线程绑定复位**（后续断言都在分区 0 上做）。*/
                XN_REQUIRE_TRUE(XnThread_Bind(fx.part) == XN_OK);
            }
        }

        /* ── W3：栈帧收敛波（rev17 ②）的回归 —— `XnWorkflow_AssembleStations`
         *   的「栈上 32 项 + 超限借 Arena」工作区 ─────────────────────────────
         *
         * **被测变化**（`src/Plan/Workflow.cpp` rev17 ②）：装配工作区由「栈上
         * 256 项」（三张表 ≈ 13 KiB）改为「**栈上 32 项 + 超限借 Arena**」
         * ⇒ **对外行为必须逐位不变**（公共头**零改动**）。
         *
         * **本段钉死的契约**（逐条对应公共头 `include/XN/Plan/Workflow.h` 的
         * `XnWorkflow_AssembleStations` 注释与 `@retval`）：
         *   ① **拼接顺序由本层定**（装夹序 → 组序 → 工序序 → 工序号 → 调用方下标）
         *      ⇒ 调用方**不能**自己决定工序先后 ⇒ 工位编号不会被打反；
         *   ② **每个产出的工位恰好一个** `XN_LINK_STATION` 标记（标记的出现序 ==
         *      工位号，0 起）——**含工位 0**（工位 0 也必须带标记，否则写出器不会
         *      切坐标系 ⇒ 过切侧）；
         *   ③ **只改 `link` 与（必要时）`tool`**，其余 Move 字段**逐位原样搬运**；
         *   ④ **给了 `arena` 就用它**（零 malloc）；**没给** ⇒ 建**局部 Arena**
         *      （用完即释放）⇒ 仍 `XN_OK` 且产出**逐位相同**；
         *   ⑤ **对外上限仍是 256**：超上限且**未提供 `arena`** ⇒ `XN_BAD_PARAM`
         *      （公共头 `@retval` 原文："工序数超本层固定上限且未提供 `arena`"）。
         */
        {
            /* 40 件（> 32 ⇒ 必走"超限借 Arena"分支）。**前 3 件与既有 ≤32
             *   小例逐件相同**（ophA / ophA2 / ophB ＋ 各自刀路）⇒ 40 件装配
             *   产出的**前 6 条 Move 必与既有小例逐字节相同**（**含 `link`** ⇒
             *   标记落点也一致）⇒ "与小组情形同构"有了**位型硬判据**。
             *   追加的 37 件挂在**装夹 B 的同一个组**里 ⇒ 组序不变、工序序递增
             *   ⇒ 排在 ophB **之后** ⇒ 不打乱前 6 条。*/
            constexpr int32_t kW3Extra = 37;
            XnHandle extraOps[kW3Extra];
            XnToolpath* extraPaths[kW3Extra];
            XnMove extraMoves[kW3Extra];
            for (int32_t i = 0; i < kW3Extra; ++i) {
                XnOperation opX = BaseOperation(strat, chain.tool);
                XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groupB, &opX, &extraOps[i]) == XN_OK);
                XN_REQUIRE_TRUE(XnToolpath_Create(arena, &extraPaths[i]) == XN_OK);
                extraMoves[i] = BaseMove(200.0 + static_cast<double>(i), 1.0, 2.0, 300.0);
                XN_CHECK_STATUS(XnToolpath_Push(extraPaths[i], &extraMoves[i]));
            }

            XnOpPathPair itemsW3[40];
            memset(itemsW3, 0, sizeof(itemsW3));
            for (int32_t i = 0; i < 40; ++i) {
                itemsW3[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
            }
            itemsW3[0].op = ophA;   itemsW3[0].path = pathA;
            itemsW3[1].op = ophA2;  itemsW3[1].path = pathA2;
            itemsW3[2].op = ophB;   itemsW3[2].path = pathB;
            for (int32_t i = 0; i < kW3Extra; ++i) {
                itemsW3[3 + i].op = extraOps[i];
                itemsW3[3 + i].path = extraPaths[i];
            }

            /* ① **给了 `arena`**（用调用方的 Arena ⇒ 零 malloc）⇒ `XN_OK`。*/
            XnToolpath* outW3 = nullptr;
            XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outW3) == XN_OK);
            XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsW3, 40, outW3, arena));
            /* ② **Move 条数**：2（ophA）+ 1（ophA2）+ 3（ophB）+ 37（追加件）= 43。*/
            XN_CHECK_EQ(XnToolpath_Count(outW3), 43);
            /* ③ **工位标记数**：两装夹 ⇒ **恰好 2 个** `XN_LINK_STATION`。*/
            XN_CHECK_EQ(CountStationMarks(outW3), 2);
            /* ④ **逐字段同构**：前 6 条 Move 与既有 ≤32 小例（`out`）**逐字节
             *   相同**（`memcmp` 硬判据，**含 `link`** ⇒ 标记落点也一致）。*/
            {
                bool same = true;
                for (int32_t i = 0; i < 6; ++i) {
                    const XnMove* a = MoveAt(out, i);
                    const XnMove* b = MoveAt(outW3, i);
                    if (a == nullptr || b == nullptr || memcmp(a, b, sizeof(XnMove)) != 0) {
                        same = false;
                    }
                }
                XN_CHECK_TRUE(same);
            }
            /* ⑤ **标记落点**：工位 0 的第一条（索引 0）与工位 1 的第一条（索引 3）
             *   带 `XN_LINK_STATION`；工位 1 的**第二条**（索引 4）**原样搬运**
             *   源刀路的 `XN_LINK_CUT`（标记只落在工位的**第一条** Move 上）。*/
            {
                const XnMove* w0 = MoveAt(outW3, 0);
                const XnMove* w3 = MoveAt(outW3, 3);
                const XnMove* w4 = MoveAt(outW3, 4);
                const XnMove* w5 = MoveAt(outW3, 5);
                XN_REQUIRE_TRUE(w0 != nullptr && w3 != nullptr);
                XN_REQUIRE_TRUE(w4 != nullptr && w5 != nullptr);
                XN_CHECK_EQ(static_cast<long long>(w0->link),
                            static_cast<long long>(XN_LINK_STATION));
                XN_CHECK_EQ(static_cast<long long>(w3->link),
                            static_cast<long long>(XN_LINK_STATION));
                XN_CHECK_EQ(static_cast<long long>(w4->link),
                            static_cast<long long>(XN_LINK_CUT));
                XN_CHECK_EQ(static_cast<long long>(w5->link),
                            static_cast<long long>(XN_LINK_NONE));
            }
            /* ⑥ **追加件的 Move 逐位原样搬运**（坐标 / 刀轴 / 进给 / 转速 /
             *   补偿……一个字节都没动）。*/
            {
                const XnMove* w6 = MoveAt(outW3, 6);
                XN_REQUIRE_TRUE(w6 != nullptr);
                XN_CHECK_TRUE(SameExceptLink(*w6, extraMoves[0]));
                XN_CHECK_NEAR(w6->pt.x, 200.0, 0.0, "追加件的坐标原样搬运（0 容差）");
                XN_CHECK_NEAR(w6->feed, 300.0, 0.0, "追加件的进给原样搬运");
            }

            /* ⑦ **零 malloc 兜底**：`arena == nullptr` ⇒ 入口自建**局部 Arena**
             *   （用完即释放）⇒ **仍 `XN_OK`**，且产出与"给了 arena"那次
             *   **逐字节相同**。*/
            {
                XnToolpath* outW3NoArena = nullptr;
                XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outW3NoArena) == XN_OK);
                XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, itemsW3, 40,
                                                            outW3NoArena, nullptr));
                XN_CHECK_EQ(XnToolpath_Count(outW3NoArena), 43);
                XN_CHECK_EQ(CountStationMarks(outW3NoArena), 2);
                bool same = true;
                for (int32_t i = 0; i < 43; ++i) {
                    const XnMove* a = MoveAt(outW3, i);
                    const XnMove* b = MoveAt(outW3NoArena, i);
                    if (a == nullptr || b == nullptr || memcmp(a, b, sizeof(XnMove)) != 0) {
                        same = false;
                    }
                }
                XN_CHECK_TRUE(same);
            }

            /* ⑧ **对外上限仍是 256**：超上限且**未提供 `arena`** ⇒ `XN_BAD_PARAM`
             *   （公共头 `@retval` 原文；**不是** `XN_OVERFLOW`——本入口**无**
             *   "需求数"出参 ⇒ 两段式失败契约无法履行 ⇒ 只能报 `XN_BAD_PARAM`）
             *   且 **`out` 零写入**（失败不改写出参）。*/
            {
                XnOpPathPair itemsW3Over[257];
                memset(itemsW3Over, 0, sizeof(itemsW3Over));
                for (int32_t i = 0; i < 257; ++i) {
                    itemsW3Over[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
                }
                XnToolpath* outW3Over = nullptr;
                XN_REQUIRE_TRUE(XnToolpath_Create(arena, &outW3Over) == XN_OK);
                XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, itemsW3Over, 257,
                                                              outW3Over, nullptr),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(XnToolpath_Count(outW3Over), 0);   // 失败 ⇒ 零写入
            }
        }

        XnArena_Destroy(arena);
    }

    /* ── W3：`XnWorkflow_Order`（**本波之前全仓零测试**） ─────────────────────
     *   ──────────────────────────────────────────────────────────────────────
     *
     * **被测变化**（`src/Plan/Workflow.cpp` rev17 ①）：组句柄表与工序句柄表由
     * `XnHandle[256]` **栈数组**（各 2 KiB）改为**两段式枚举**（先问需求数、再
     * 按需求数取；≤ 32 项走**栈上小块**，超出才从 **Arena** 取）⇒ **对外行为
     * 必须逐位不变**（公共头**零改动**）。
     *
     * **本段钉死的契约**（逐条对应公共头 `include/XN/Plan/Workflow.h` 的
     * `XnWorkflow_Order` 注释与 `@retval`，**逐字**读出后写成断言）：
     *   ① **排序键**：`Setup.seq` → `Group.seq` → `Operation.seq`（12 篇 §3.1）；
     *   ② 键值相等时**按工序号升序**兜底（⇒ 存档可复现，P6）；
     *   ③ **被抑制的工序仍出现在结果里**（`enabled = 0`），只是不参与生成；
     *   ④ `@retval XN_BAD_PARAM`：**空指针**（`arena` / `out`）；
     *   ⑤ `@retval XN_STALE_HANDLE`：**句柄悬空**；
     *   ⑥ **两段式失败契约**：失败期**不改写出参**（`*out` 逐字节未改写）；
     *   ⑦ **新 Arena 分支**：组数 > 32（组句柄表）与单组工序数 > 32（工序句柄
     *      表）⇒ 与小组情形**输出同构**（组序、每组工序数、错误码一致）。
     */
    {
        constexpr int32_t kW3GroupsSmall = 3;    // 小组（对照组）
        constexpr int32_t kW3GroupsLarge = 33;   // > 32 ⇒ 组句柄表从 Arena 取
        constexpr int32_t kW3MaxOpsPerGroup = 3;
        constexpr int32_t kW3MaxGroups = kW3GroupsLarge;

        XnArena* w3Arena = nullptr;
        XN_REQUIRE_TRUE(XnArena_Create(&w3Arena, nullptr) == XN_OK);

        /* 建"装夹 → nGroups 个组 → 每组 (g % 3) + 1 道工序"的链。
         *
         * @note 组序由 `XnGroup_Create` 按**创建顺序**分配（分区内在建组数）⇒
         *       组的**实际**组序另用 `XnGroup_Ask` **读回**（**不靠"创建顺序 =
         *       组序"的假设** ⇒ 断言的是**契约**而非实现的偶然）。*/
        auto buildChain = [&](const char* name, int32_t seq, int32_t nGroups,
                              XnHandle* setupOut, XnHandle* groups, XnHandle* ops,
                              int32_t* nOps) -> bool {
            XnSetup opts = BaseSetupOpts(chain.machine);
            opts.seq = seq;
            opts.name = name;
            if (XnSetup_Create(fx.id, &opts, setupOut) != XN_OK) {
                return false;
            }
            for (int32_t g = 0; g < nGroups; ++g) {
                if (XnGroup_Create(fx.id, *setupOut, XN_HANDLE_NULL, &groups[g]) != XN_OK) {
                    return false;
                }
                nOps[g] = (g % kW3MaxOpsPerGroup) + 1;
                for (int32_t k = 0; k < nOps[g]; ++k) {
                    XnOperation op = BaseOperation(strat, chain.tool);
                    if (XnOperation_Create(fx.id, groups[g], &op,
                                           &ops[g * kW3MaxOpsPerGroup + k]) != XN_OK) {
                        return false;
                    }
                }
            }
            return true;
        };

        /* 核对一个装夹的排序结果：**逐条**按公共头写明的三级排序键核对，并把
         *   "每组工序数（按输出顺序）"写进 `shape`（供两个规模对比）。*/
        auto checkOrder = [&](XnHandle setup, const XnHandle* groups, const int32_t* nOps,
                              const XnHandle* ops, int32_t nGroups, int32_t* shape) -> bool {
            XnSetup sv;
            memset(&sv, 0, sizeof(sv));
            if (XnSetup_Ask(setup, &sv) != XN_OK) {
                return false;
            }
            int32_t gseq[kW3MaxGroups];
            int32_t oseq[kW3MaxGroups * kW3MaxOpsPerGroup];
            for (int32_t g = 0; g < nGroups; ++g) {
                XnGroup gv;
                memset(&gv, 0, sizeof(gv));
                if (XnGroup_Ask(groups[g], &gv) != XN_OK) {
                    return false;
                }
                gseq[g] = gv.seq;
                for (int32_t k = 0; k < nOps[g]; ++k) {
                    XnOperation ov;
                    memset(&ov, 0, sizeof(ov));
                    if (XnOperation_Ask(ops[g * kW3MaxOpsPerGroup + k], &ov) != XN_OK) {
                        return false;
                    }
                    oseq[g * kW3MaxOpsPerGroup + k] = ov.seq;
                }
            }
            /* 期望顺序：组按 `Group.seq` 升序；组内按 `Operation.seq` 升序
             *   （两者都用**稳定**插入排序 ⇒ 同序按原下标）。*/
            int32_t gorder[kW3MaxGroups];
            for (int32_t g = 0; g < nGroups; ++g) {
                gorder[g] = g;
            }
            for (int32_t i = 1; i < nGroups; ++i) {
                const int32_t cur = gorder[i];
                int32_t j = i - 1;
                while (j >= 0 && gseq[gorder[j]] > gseq[cur]) {
                    gorder[j + 1] = gorder[j];
                    --j;
                }
                gorder[j + 1] = cur;
            }
            XnOpOrder* order = nullptr;
            const XnStatus st = XnWorkflow_Order(setup, w3Arena, &order);
            if (st != XN_OK) {
                XN_CHECK_STATUS(st);
                return false;
            }
            XN_REQUIRE_TRUE(order != nullptr);
            XN_CHECK_EQ(order->structSize, static_cast<long long>(sizeof(XnOpOrder)));
            int32_t total = 0;
            for (int32_t g = 0; g < nGroups; ++g) {
                total += nOps[g];
            }
            XN_CHECK_EQ(order->nItems, total);
            int32_t w = 0;
            for (int32_t gi = 0; gi < nGroups; ++gi) {
                const int32_t g = gorder[gi];
                int32_t oorder[kW3MaxOpsPerGroup];
                for (int32_t k = 0; k < nOps[g]; ++k) {
                    oorder[k] = k;
                }
                for (int32_t i = 1; i < nOps[g]; ++i) {
                    const int32_t cur = oorder[i];
                    int32_t j = i - 1;
                    while (j >= 0 &&
                           oseq[g * kW3MaxOpsPerGroup + oorder[j]] >
                               oseq[g * kW3MaxOpsPerGroup + cur]) {
                        oorder[j + 1] = oorder[j];
                        --j;
                    }
                    oorder[j + 1] = cur;
                }
                shape[gi] = nOps[g];
                for (int32_t k = 0; k < nOps[g]; ++k) {
                    const int32_t kk = oorder[k];
                    const XnOpOrderItem& it = order->items[w];
                    XN_CHECK_EQ(it.op, ops[g * kW3MaxOpsPerGroup + kk]);
                    XN_CHECK_EQ(it.setupSeq, sv.seq);
                    XN_CHECK_EQ(it.groupSeq, gseq[g]);
                    XN_CHECK_EQ(it.opSeq, oseq[g * kW3MaxOpsPerGroup + kk]);
                    XN_CHECK_EQ(it.tool, chain.tool);
                    ++w;
                }
            }
            XN_CHECK_EQ(w, total);
            return true;
        };

        XnHandle setupSmall = XN_HANDLE_NULL;
        XnHandle groupsSmall[kW3GroupsSmall];
        XnHandle opsSmall[kW3GroupsSmall * kW3MaxOpsPerGroup];
        int32_t nOpsSmall[kW3GroupsSmall];
        XN_REQUIRE_TRUE(buildChain("W3_ORDER_SMALL", 7, kW3GroupsSmall, &setupSmall,
                                   groupsSmall, opsSmall, nOpsSmall));

        XnHandle setupLarge = XN_HANDLE_NULL;
        XnHandle groupsLarge[kW3GroupsLarge];
        XnHandle opsLarge[kW3GroupsLarge * kW3MaxOpsPerGroup];
        int32_t nOpsLarge[kW3GroupsLarge];
        XN_REQUIRE_TRUE(buildChain("W3_ORDER_LARGE", 8, kW3GroupsLarge, &setupLarge,
                                   groupsLarge, opsLarge, nOpsLarge));

        int32_t shapeSmall[kW3GroupsSmall];
        int32_t shapeLarge[kW3GroupsLarge];
        memset(shapeSmall, 0, sizeof(shapeSmall));
        memset(shapeLarge, 0, sizeof(shapeLarge));
        XN_REQUIRE_TRUE(checkOrder(setupSmall, groupsSmall, nOpsSmall, opsSmall,
                                    kW3GroupsSmall, shapeSmall));
        XN_REQUIRE_TRUE(checkOrder(setupLarge, groupsLarge, nOpsLarge, opsLarge,
                                    kW3GroupsLarge, shapeLarge));

        /* ⑦ **大组与小组同构**：大组的"每组工序数"序列 == 小组序列**重复 11 次**
         *   （33 = 3 × 11）⇒ 组序口径、每组工序数**完全一致**。*/
        XN_CHECK_EQ(shapeSmall[0], 1);
        XN_CHECK_EQ(shapeSmall[1], 2);
        XN_CHECK_EQ(shapeSmall[2], 3);
        for (int32_t i = 0; i < kW3GroupsLarge; ++i) {
            XN_CHECK_EQ(shapeLarge[i], shapeSmall[i % kW3GroupsSmall]);
        }

        /* ⑦-b **另一条新分支**：单组 33 道工序（工序句柄表从 Arena 取）。*/
        {
            constexpr int32_t kW3OneGroupOps = 33;
            XnHandle setupOne = XN_HANDLE_NULL;
            XnHandle groupOne = XN_HANDLE_NULL;
            XnHandle opsOne[kW3OneGroupOps];
            XnSetup opts = BaseSetupOpts(chain.machine);
            opts.seq = 9;
            opts.name = "W3_ORDER_ONEGROUP";
            XN_REQUIRE_TRUE(XnSetup_Create(fx.id, &opts, &setupOne) == XN_OK);
            XN_REQUIRE_TRUE(XnGroup_Create(fx.id, setupOne, XN_HANDLE_NULL, &groupOne) == XN_OK);
            for (int32_t i = 0; i < kW3OneGroupOps; ++i) {
                XnOperation op = BaseOperation(strat, chain.tool);
                XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groupOne, &op, &opsOne[i]) == XN_OK);
            }
            XnOpOrder* order = nullptr;
            XN_CHECK_STATUS(XnWorkflow_Order(setupOne, w3Arena, &order));
            XN_REQUIRE_TRUE(order != nullptr);
            XN_CHECK_EQ(order->nItems, kW3OneGroupOps);
            /* 同一组内 ⇒ 按 `Operation.seq` 升序（= 创建序）⇒ 逐条核对。*/
            for (int32_t i = 0; i < kW3OneGroupOps; ++i) {
                XnOperation ov;
                memset(&ov, 0, sizeof(ov));
                XN_REQUIRE_TRUE(XnOperation_Ask(opsOne[i], &ov) == XN_OK);
                XN_CHECK_EQ(order->items[i].op, opsOne[i]);
                XN_CHECK_EQ(order->items[i].opSeq, ov.seq);
            }
        }

        /* ③ **被抑制的工序仍出现在结果里**（`enabled = 0`）——公共头原文：
         *   "把它从排序里抹掉会让人看不出'这里原本有一道被跳过的工序'"。*/
        {
            XN_REQUIRE_TRUE(XnOperation_SetEnabled(opsSmall[0], 0) == XN_OK);
            XnOpOrder* order = nullptr;
            XN_CHECK_STATUS(XnWorkflow_Order(setupSmall, w3Arena, &order));
            XN_REQUIRE_TRUE(order != nullptr);
            XN_CHECK_EQ(order->nItems, 6);          // **条数不变**（抑制 ≠ 删除）
            bool found = false;
            for (int32_t i = 0; i < order->nItems; ++i) {
                if (order->items[i].op == opsSmall[0]) {
                    found = true;
                    XN_CHECK_EQ(order->items[i].enabled, 0);
                }
            }
            XN_CHECK_TRUE(found);
            XN_REQUIRE_TRUE(XnOperation_SetEnabled(opsSmall[0], 1) == XN_OK);
        }

        /* ④ `@retval XN_BAD_PARAM`：**空指针**（`arena` / `out`）。
         *   **小组与大组的错误码完全一致**（错误码口径不随规模变化）。*/
        {
            XnOpOrder* ordBad = nullptr;
            XN_CHECK_STATUS_EQ(XnWorkflow_Order(setupSmall, nullptr, &ordBad), XN_BAD_PARAM);
            XN_CHECK_TRUE(ordBad == nullptr);        // 失败不改写出参
            XN_CHECK_STATUS_EQ(XnWorkflow_Order(setupSmall, w3Arena, nullptr), XN_BAD_PARAM);
            XnOpOrder* ordBadL = nullptr;
            XN_CHECK_STATUS_EQ(XnWorkflow_Order(setupLarge, nullptr, &ordBadL), XN_BAD_PARAM);
            XN_CHECK_TRUE(ordBadL == nullptr);
            XN_CHECK_STATUS_EQ(XnWorkflow_Order(setupLarge, w3Arena, nullptr), XN_BAD_PARAM);
        }

        /* ⑤ `@retval XN_STALE_HANDLE`：**句柄悬空**（装夹已删 ⇒ 世代号不符）。*/
        {
            XnSetup opts = BaseSetupOpts(chain.machine);
            opts.name = "W3_ORDER_DEAD";
            XnHandle dead = XN_HANDLE_NULL;
            XN_REQUIRE_TRUE(XnSetup_Create(fx.id, &opts, &dead) == XN_OK);
            XN_REQUIRE_TRUE(XnSetup_Delete(dead) == XN_OK);
            XnOpOrder* const kOrdSentinel =
                reinterpret_cast<XnOpOrder*>(0x5A5A5A5A5A5A5A5AULL);
            XnOpOrder* ordStale = kOrdSentinel;
            XN_CHECK_STATUS_EQ(XnWorkflow_Order(dead, w3Arena, &ordStale), XN_STALE_HANDLE);
            XN_CHECK_TRUE(ordStale == kOrdSentinel);   // 失败不改写出参
        }

        XnArena_Destroy(w3Arena);
    }

    TeardownPartition(&fx);
}

// ── 失败契约：错误码正确 + **不改写调用方出参**（逐字节未变） ───────────────
XN_TEST(Unit, ProcessFailureContract)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnProcessChain chain;
    XN_REQUIRE_TRUE(BuildChain(fx.id, &chain));
    XnHandle strat = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
    XnOperation op = BaseOperation(strat, chain.tool);
    XnHandle oph = kHandleSentinel;
    XN_CHECK_STATUS(XnOperation_Create(fx.id, chain.group, &op, &oph));

    /* ── 悬空句柄 ⇒ XN_STALE_HANDLE，出参**逐字节未变** ────────────────── */
    XnOperation view;
    memset(&view, 0xA5, sizeof(view));
    XnOperation sentinelView = view;
    const XnHandle stale = oph ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnOperation_Ask(stale, &view), XN_STALE_HANDLE);
    XN_CHECK_EQ(memcmp(&view, &sentinelView, sizeof(view)), 0);

    XnSetup sview;
    memset(&sview, 0x5A, sizeof(sview));
    XnSetup sentinelSetup = sview;
    XN_CHECK_STATUS_EQ(XnSetup_Ask(stale, &sview), XN_STALE_HANDLE);
    XN_CHECK_EQ(memcmp(&sview, &sentinelSetup, sizeof(sview)), 0);

    /* ── 空指针 ⇒ XN_BAD_PARAM，出参未变 ───────────────────────────────── */
    XN_CHECK_STATUS_EQ(XnOperation_Ask(oph, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnSetup_Ask(oph, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnGroup_Ask(oph, nullptr), XN_BAD_PARAM);

    XnHandle h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, nullptr, &h), XN_BAD_PARAM);
    XN_CHECK_EQ(h, kHandleSentinel);
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, &op, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnSetup_Create(fx.id, nullptr, &h), XN_BAD_PARAM);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ── 策略引用的**两种病因必须可区分**（W39 落实负责人裁决） ─────────────
     * ① 句柄**属其它分区** ⇒ `XN_WRONG_PARTITION`（真实病因：分区用错）。
     *    哨兵句柄 `kHandleSentinel`（全 1）的分区位 = 0xFFFF ⇒ 不属本分区
     *    ⇒ 实体表**先判分区归属、再判世代**（`src/Core/Store.cpp` 的
     *    `sResolve`）⇒ 报"跨分区引用"，**不报**"未在策略注册表登记"。 */
    XnOperation badStrat = BaseOperation(kHandleSentinel, chain.tool);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, &badStrat, &h),
                        XN_WRONG_PARTITION);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ② 句柄**在本分区、但不是活着的策略实体** ⇒ `XN_STRAT_FAULT`
     *    （真实病因：未登记）。用同分区里活着的**刀具**实体冒充策略
     *    ⇒ 实体类别不符 ⇒ 不能按策略解读 ⇒ "未登记"。 */
    XnOperation notRegistered = BaseOperation(chain.tool, chain.tool);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, &notRegistered, &h),
                        XN_STRAT_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ── 刀具引用的**两种病因必须可区分**（D-69 落地，W46 落实） ──────────────
     * ① 句柄**属其它分区** ⇒ `XN_WRONG_PARTITION`（真实病因：分区用错）。
     *    哨兵句柄 `kHandleSentinel`（全 1）的分区位 = 0xFFFF ⇒ 不属本分区
     *    ⇒ 刀具入口也按病因分流（与 D-58 的策略侧同范式）：**"属别的分区"与
     *    "没登记"是两件事，错误码必须能区分**。 */
    XnOperation badTool = BaseOperation(strat, kHandleSentinel);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, &badTool, &h),
                        XN_WRONG_PARTITION);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ② 句柄**在本分区、但不是活着的刀具实体** ⇒ `XN_TOOL_FAULT`
     *    （真实病因：未登记 / 类别不符）。用同分区里活着的**策略**实体冒充刀具
     *    ⇒ 实体类别不符 ⇒ 不能按刀具解读 ⇒ "未登记"。
     *    （没有这一条，`XN_TOOL_FAULT` 分支就失去覆盖。） */
    XnOperation wrongClassTool = BaseOperation(strat, strat);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnOperation_Create(fx.id, chain.group, &wrongClassTool, &h),
                        XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ── 跨区引用 ⇒ XN_WRONG_PARTITION（不是"悬空"，也不是"参数非法"） ─── */
    XN_REQUIRE_TRUE(CreateSecondPartition(&fx));
    XnThread_Bind(fx.part2);
    XnOperation view2;
    memset(&view2, 0xA5, sizeof(view2));
    XnOperation sentinelView2 = view2;
    XN_CHECK_STATUS_EQ(XnOperation_Ask(oph, &view2), XN_WRONG_PARTITION);
    XN_CHECK_EQ(memcmp(&view2, &sentinelView2, sizeof(view2)), 0);
    XnThread_Bind(fx.part);

    /* ── 两段式：`XN_OVERFLOW` 必须写出**需求数**；其余失败**不写** ────── */
    int32_t n = kCountSentinel;
    XN_CHECK_STATUS_EQ(XnSetup_EnumerateGroups(fx.id, chain.setup, nullptr, 0, &n),
                        XN_OVERFLOW);
    XN_CHECK_EQ(n, 1);                        // 需求数 = 子 Group 个数

    n = kCountSentinel;
    XN_CHECK_STATUS_EQ(XnGroup_EnumerateOperations(fx.id, chain.group, nullptr, 0, &n),
                        XN_OVERFLOW);
    XN_CHECK_EQ(n, 1);                        // 本组只有一道工序

    /* 非溢出失败：`*n` **不得**被改写（写 0 与"没有子节点"不可区分）。 */
    n = kCountSentinel;
    XN_CHECK_STATUS_EQ(XnSetup_EnumerateGroups(fx.id, chain.setup, nullptr, 0, nullptr),
                        XN_BAD_PARAM);
    n = kCountSentinel;
    XN_CHECK_STATUS_EQ(XnSetup_EnumerateGroups(fx.id, stale, nullptr, 0, &n), XN_STALE_HANDLE);
    XN_CHECK_EQ(n, kCountSentinel);

    /* ── D-94 第三类浮点入参（结构体指针承载）· L11 排程族（`XnSchedule_*`）──
     * **现象**——`XnSchedule_*` 的入参（`XnChangeCost` / `XnTimeRecord` /
     * `XnLifeModel` / `XnTool`）**全是结构体指针** ⇒ 浮点藏在签名之外 ⇒ 只按
     * 入口签名枚举**必然漏掉**这一类。修复前实测：非有限入参一律被**静默接受**
     * 或产出**错数**（`pitchMm` = NaN ⇒ 换刀时间变 NaN；`toolLifePct` = NaN ⇒
     * **L9 已给出的消耗被静默丢弃**（改走负荷折算）；`refMrr` = +Inf ⇒ 负荷比
     * 塌成 0 ⇒ 消耗被算成 0 ⇒ "不用换刀"）。
     * **依据**——《23 篇》D-94（结构体承载的浮点同样要判）、D-88。
     * **处置**——逐字段 `isfinite` 守卫，置于**任何落笔之前**（失败时出参逐字节
     * 未改写）；**不自动修正**：不夹值、不换缺省、不静默忽略。
     * **守卫范围按各入口实际读取的字段划分**（⇒ 不误拒）：
     *   · `XnSchedule_SumTime` 读工时链**四段**（`mrr` / `toolLifePct` 不读）；
     *   · `XnSchedule_ToolLife` 读**折算域**（`mrr` / `toolLifePct` /
     *     `cutTimeSec`）+ `XnLifeModel` 的 `baseLifeSec` / `refMrr`
     *     （`matFactor` 与标量 `remainPct` 由**既有守卫**覆盖）；
     *   · `XnSchedule_PlanToolChange` 读 `XnChangeCost` **全部三个**；
     *   · `XnTool` 的 14 个 `double` 本层**一个都不读**（只取 `tool->kind`）
     *     ⇒ **不拒**（下面显式断言"不误拒"）。 */
    {
        /* ── 共享的合法输入 ─────────────────────────────────────────────── */
        XnTimeRecord rec;
        memset(&rec, 0, sizeof(rec));
        rec.structSize = static_cast<int32_t>(sizeof(XnTimeRecord));
        rec.cutTimeSec = 100.0;
        rec.rapidTimeSec = 10.0;
        rec.changeTimeSec = 5.0;
        rec.settleTimeSec = 2.0;
        rec.mrr = 50.0;
        rec.toolLifePct = 0.1;

        XnLifeModel model;
        memset(&model, 0, sizeof(model));
        model.structSize = static_cast<int32_t>(sizeof(XnLifeModel));
        model.baseLifeSec = 3600.0;
        model.refMrr = 100.0;
        model.matFactor = 1.0;

        XnTool tool;
        memset(&tool, 0, sizeof(tool));
        tool.number = 1;
        tool.kind = XN_TOOL_MILL;
        tool.geom = XN_GEOM_FLAT;
        tool.dia = 6.0;
        tool.fluteLen = 30.0;
        tool.fluteZ = 3.0;
        tool.shankDia = 6.0;
        tool.wearR = 0.0;

        const double kBad[3] = {
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(),
        };

        /* ① `XnSchedule_ToolLife`：合法入参 ⇒ 成功，且出参被写满 */
        {
            XnToolLife out;
            memset(&out, 0xA5, sizeof(out));
            out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
            XnToolLife sentinel = out;
            XN_CHECK_STATUS(XnSchedule_ToolLife(&tool, &rec, &model, 1.0, &out));
            XN_CHECK_TRUE(memcmp(&out, &sentinel, sizeof(out)) != 0);
            XN_CHECK_NEAR(out.consumedPct, 0.1, 0.0, "L9 已给出的消耗被优先采信");
            XN_CHECK_NEAR(out.remainingPct, 0.9, 0.0, "剩余寿命 = 1 - 消耗");
            XN_CHECK_EQ(out.changeDue, 0);
        }

        /* ② `XnSchedule_ToolLife`：`XnTimeRecord` 的**被读字段**非有限 ⇒ 拒 */
        {
            double XnTimeRecord::* kRecFields[] = {
                &XnTimeRecord::mrr, &XnTimeRecord::toolLifePct,
                &XnTimeRecord::cutTimeSec,                    // 折算域：读 ⇒ 拒
                &XnTimeRecord::rapidTimeSec, &XnTimeRecord::changeTimeSec,
                &XnTimeRecord::settleTimeSec,                  // 本入口不读 ⇒ 不拒
            };
            const int kRecCount = static_cast<int>(sizeof(kRecFields) / sizeof(kRecFields[0]));
            for (int f = 0; f < kRecCount; ++f) {
                const bool recReads = (f < 3);
                for (int b = 0; b < 3; ++b) {
                    XnTimeRecord bad = rec;
                    bad.*(kRecFields[f]) = kBad[b];
                    XnToolLife out;
                    memset(&out, 0xA5, sizeof(out));
                    out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
                    XnToolLife sentinel = out;
                    if (recReads) {
                        XN_CHECK_STATUS_EQ(XnSchedule_ToolLife(&tool, &bad, &model, 1.0,
                                                               &out), XN_BAD_PARAM);
                        XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
                    } else {
                        XN_CHECK_STATUS(XnSchedule_ToolLife(&tool, &bad, &model, 1.0, &out));
                    }
                }
            }
        }

        /* ③ `XnSchedule_ToolLife`：`XnLifeModel` 的**被读字段**非有限 ⇒ 拒 */
        {
            double XnLifeModel::* kModFields[] = {
                &XnLifeModel::baseLifeSec, &XnLifeModel::refMrr,   // 读 ⇒ 拒
                &XnLifeModel::matFactor,                            // 既有守卫 ⇒ 也拒
            };
            const int kModCount = static_cast<int>(sizeof(kModFields) / sizeof(kModFields[0]));
            for (int f = 0; f < kModCount; ++f) {
                for (int b = 0; b < 3; ++b) {
                    XnLifeModel bad = model;
                    bad.*(kModFields[f]) = kBad[b];
                    XnToolLife out;
                    memset(&out, 0xA5, sizeof(out));
                    out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
                    XnToolLife sentinel = out;
                    XN_CHECK_STATUS_EQ(XnSchedule_ToolLife(&tool, &rec, &bad, 1.0, &out),
                                       XN_BAD_PARAM);
                    XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
                }
            }
        }

        /* ④ 标量入参 `remainPct` 非有限 ⇒ 拒（**既有守卫**，判据原样保留） */
        for (int b = 0; b < 3; ++b) {
            XnToolLife out;
            memset(&out, 0xA5, sizeof(out));
            out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
            XnToolLife sentinel = out;
            XN_CHECK_STATUS_EQ(XnSchedule_ToolLife(&tool, &rec, &model, kBad[b], &out),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
        }

        /* ⑤ `XnTool` 的 14 个 `double` 本入口**一个都不读** ⇒ **不拒**（不误拒） */
        {
            double XnTool::* kToolFields[] = {
                &XnTool::dia, &XnTool::cornerR, &XnTool::fluteLen, &XnTool::fluteZ,
                &XnTool::shankDia, &XnTool::fluteToHolder, &XnTool::fluteRake,
                &XnTool::fluteHelix, &XnTool::wearR, &XnTool::maxVc, &XnTool::maxFz,
                &XnTool::maxAe, &XnTool::maxAp, &XnTool::balance,
            };
            const int kToolCount = static_cast<int>(sizeof(kToolFields) / sizeof(kToolFields[0]));
            for (int f = 0; f < kToolCount; ++f) {
                for (int b = 0; b < 3; ++b) {
                    XnTool bad = tool;
                    bad.*(kToolFields[f]) = kBad[b];
                    XnToolLife out;
                    memset(&out, 0xA5, sizeof(out));
                    out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
                    XN_CHECK_STATUS(XnSchedule_ToolLife(&bad, &rec, &model, 1.0, &out));
                }
            }
        }

        /* ⑥ MILD 告警契约**不动**：消耗超剩余 ⇒ **先写满出参**再报过载 */
        {
            XnToolLife out;
            memset(&out, 0xA5, sizeof(out));
            out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
            XN_CHECK_STATUS_EQ(XnSchedule_ToolLife(&tool, &rec, &model, 0.05, &out),
                               XN_TOOL_OVERLOAD);
            XN_CHECK_EQ(out.changeDue, 1);
            XN_CHECK_NEAR(out.consumedPct, 0.1, 0.0, "过载时出参仍写满（成功 + 告警）");
            XN_CHECK_NEAR(out.remainingPct, 0.0, 0.0, "剩余寿命不记负值");
        }

        /* ⑥′ **W210：刀具用途枚举的值域守卫**——`tool->kind` 是**公共结构
         * `XnTool` 的字段**、宿主**可写**（刀具由**调用方**给出）⇒ 域外取值
         * **一读即 UB**（D-109 ③）⇒ 入口必须**按位取值**并判域。
         * **注入手法**：**按位**写 99 / -1（**不写** `= 99`——把越界整数转成枚举
         * **本身就是第二处 UB**）⇒ 域外 ⇒ `XN_BAD_PARAM` + 出参**逐字节未改写**
         * （哨兵）。 */
        {
            const int32_t kOutOfRange[2] = { 99, -1 };   // 不在 XnToolKind 值域内
            for (int oi = 0; oi < 2; ++oi) {
                XnTool bad = tool;
                memcpy(&bad.kind, &kOutOfRange[oi], sizeof(kOutOfRange[oi]));
                XnToolLife out;
                memset(&out, 0xA5, sizeof(out));
                out.structSize = static_cast<int32_t>(sizeof(XnToolLife));
                const XnToolLife sentinel = out;
                const XnStatus st = XnSchedule_ToolLife(&bad, &rec, &model, 1.0, &out);
                XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
                XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
                XN_NOTE("W210 XnSchedule_ToolLife：tool->kind 域外(%d) ⇒ rc=%d"
                        "（XN_BAD_PARAM=%d）；出参逐字节未改写=%s",
                        kOutOfRange[oi], static_cast<int>(st),
                        static_cast<int>(XN_BAD_PARAM),
                        (memcmp(&out, &sentinel, sizeof(out)) == 0) ? "是" : "否");
            }
        }

        /* ⑦ `XnSchedule_SumTime`：工时链**四段**非有限 ⇒ 拒；负荷域不拒 */
        {
            double XnTimeRecord::* kSumFields[] = {
                &XnTimeRecord::cutTimeSec, &XnTimeRecord::rapidTimeSec,
                &XnTimeRecord::changeTimeSec, &XnTimeRecord::settleTimeSec,  // 读 ⇒ 拒
                &XnTimeRecord::mrr, &XnTimeRecord::toolLifePct,              // 不读 ⇒ 不拒
            };
            const int kSumCount = static_cast<int>(sizeof(kSumFields) / sizeof(kSumFields[0]));
            for (int f = 0; f < kSumCount; ++f) {
                const bool sumReads = (f < 4);
                for (int b = 0; b < 3; ++b) {
                    XnTimeRecord bad = rec;
                    bad.*(kSumFields[f]) = kBad[b];
                    XnTimeSummary sum;
                    memset(&sum, 0xA5, sizeof(sum));
                    sum.structSize = static_cast<int32_t>(sizeof(XnTimeSummary));
                    XnTimeSummary sentinel = sum;
                    if (sumReads) {
                        XN_CHECK_STATUS_EQ(XnSchedule_SumTime(&bad, 1, &sum), XN_BAD_PARAM);
                        XN_CHECK_EQ(memcmp(&sum, &sentinel, sizeof(sum)), 0);
                    } else {
                        XN_CHECK_STATUS(XnSchedule_SumTime(&bad, 1, &sum));
                    }
                }
            }
            /* 合法记录 ⇒ 合计逐位精确（100 + 10 + 5 + 2 = 117） */
            {
                XnTimeSummary sum;
                memset(&sum, 0, sizeof(sum));
                sum.structSize = static_cast<int32_t>(sizeof(XnTimeSummary));
                XN_CHECK_STATUS(XnSchedule_SumTime(&rec, 1, &sum));
                XN_CHECK_NEAR(sum.totalTimeSec, 117.0, 0.0, "总工时 = 四段之和");
                XN_CHECK_NEAR(sum.cutTimeSec, 100.0, 0.0, "切削时间如实汇总");
            }
        }

        /* ⑧ `XnSchedule_PlanToolChange`：`XnChangeCost` 三个字段非有限 ⇒ 拒 */
        {
            XnChangeCost cost;
            memset(&cost, 0, sizeof(cost));
            cost.structSize = static_cast<int32_t>(sizeof(XnChangeCost));
            cost.timeSec = 5.0;
            cost.moveSecPerMm = 0.01;
            cost.pitchMm = 100.0;

            XnAtc atc;
            memset(&atc, 0, sizeof(atc));
            atc.capacity = 4;
            atc.nStations = 4;
            atc.initSta = 0;
            atc.random = 0;

            const int32_t kToolAt[4] = {1, 2, 3, 4};
            XnAtcLayout layout;
            memset(&layout, 0, sizeof(layout));
            layout.structSize = static_cast<int32_t>(sizeof(XnAtcLayout));
            layout.nStations = 4;
            layout.toolAt = kToolAt;

            const int32_t kSeq[2] = {1, 2};

            double XnChangeCost::* kCostFields[] = {
                &XnChangeCost::timeSec, &XnChangeCost::moveSecPerMm,
                &XnChangeCost::pitchMm,          // 三个都读 ⇒ 拒
            };
            const int kCostCount = static_cast<int>(sizeof(kCostFields) / sizeof(kCostFields[0]));
            for (int f = 0; f < kCostCount; ++f) {
                for (int b = 0; b < 3; ++b) {
                    XnChangeCost bad = cost;
                    bad.*(kCostFields[f]) = kBad[b];
                    XnArena* a2 = nullptr;
                    XN_CHECK_STATUS(XnArena_Create(&a2, nullptr));
                    XnToolChangePlan* plan = nullptr;
                    XN_CHECK_STATUS_EQ(XnSchedule_PlanToolChange(kSeq, 2, &atc, &layout,
                                                                &bad, a2, &plan),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(plan == nullptr);   // 失败路径不交付出参
                    XnArena_Destroy(a2);
                }
            }
            /* 合法成本模型 ⇒ 产出计划（换刀 2 次、行程 100 mm） */
            {
                XnArena* a2 = nullptr;
                XN_CHECK_STATUS(XnArena_Create(&a2, nullptr));
                XnToolChangePlan* plan = nullptr;
                XN_CHECK_STATUS(XnSchedule_PlanToolChange(kSeq, 2, &atc, &layout, &cost,
                                                           a2, &plan));
                XN_REQUIRE_TRUE(plan != nullptr);
                XN_CHECK_EQ(plan->nChanges, 2);
                XN_CHECK_NEAR(plan->travelMm, 100.0, 0.0, "行程 = 刀位差 × 间距");
                XN_CHECK_NEAR(plan->changeTimeSec, 11.0, 0.0, "换刀时间 = 2×5 + 100×0.01");
                XnArena_Destroy(a2);
            }
        }
    }

    /* ── D-94 第三类浮点入参（结构体指针承载）· **Machine 批** ──────────────
     * **审计对象**——Machine 层结构体（`include/XN/Machine/Machine.h`）的浮点
     * 字段，在其**消费入口**上的处置：`XnKinChain`（`toolFrame` / `partFrame`）
     * 与 `XnWcs`（`frame` 十二分量 + `shift[3]` + `rotary`）。
     * **口径**——守卫范围**严格按各入口实际读取的字段**划分（⇒ 不误拒）：
     *   ① `XnIkXf_Compose` 读 `chain->partFrame` 与 `wcs`（二者被**整体拷贝**
     *      进出参）⇒ 非有限 ⇒ 拒；`chain->toolFrame` **不读** ⇒ **不拒**；
     *   ② `XnIkXf_SwappedWcs` 读 `base` 的全部浮点字段 ⇒ 拒（**既有守卫**，
     *      判据与错误码原样保留，D-102 ①）；
     *   ③ `XnSingular_Distance` 只读 `chain.nJoints` 与 `chain.joints[].type/dir`
     *      ⇒ `toolFrame` / `partFrame` **不读** ⇒ **不拒**。
     * **依据**——《23 篇》D-94（结构体承载的浮点同样要判）、D-88、D-102 ①、
     * D-93（精确可表示量用**位模式**硬判据；FK 派生量用容差 1e-9）。 */
    {
        /* 一个 `XnFrame` 的**十二个**分量的取址（origin / x / y / z，各 xyz）。
         * `XnFrame::z` 的类型是 `XnAxis`——`typedef XnVec3 XnAxis` 的**类型别名**
         * ⇒ 与 `XnVec3` 同型，故按 `XnVec3` 的分量取址（别名的真实结构体）。 */
        auto frameSlot = [](XnFrame& f, int i) -> double* {
            switch (i) {
            case 0:  return &f.origin.x;
            case 1:  return &f.origin.y;
            case 2:  return &f.origin.z;
            case 3:  return &f.x.x;
            case 4:  return &f.x.y;
            case 5:  return &f.x.z;
            case 6:  return &f.y.x;
            case 7:  return &f.y.y;
            case 8:  return &f.y.z;
            case 9:  return &f.z.x;
            case 10: return &f.z.y;
            default: return &f.z.z;
            }
        };

        XnKinChain chain;
        memset(&chain, 0, sizeof(chain));
        chain.nJoints = 3;
        chain.kin = XN_KIN_3AXIS;
        chain.partFrame.origin = XnVec3{ 10.0, 20.0, 30.0 };
        chain.partFrame.z = XnVec3{ 0.0, 0.0, 1.0 };
        chain.partFrame.x = XnVec3{ 1.0, 0.0, 0.0 };
        chain.partFrame.y = XnVec3{ 0.0, 1.0, 0.0 };
        chain.toolFrame.origin = XnVec3{ 1.0, 2.0, 3.0 };
        chain.toolFrame.z = XnVec3{ 0.0, 0.0, 1.0 };
        chain.toolFrame.x = XnVec3{ 1.0, 0.0, 0.0 };
        chain.toolFrame.y = XnVec3{ 0.0, 1.0, 0.0 };

        XnWcs wcs;
        memset(&wcs, 0, sizeof(wcs));
        wcs.frame.origin = XnVec3{ 1.0, 2.0, 3.0 };
        wcs.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
        wcs.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
        wcs.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
        wcs.shift[0] = 4.0;
        wcs.shift[1] = 5.0;
        wcs.shift[2] = 6.0;
        wcs.rotary = 30.0;

        const double kBad[3] = {
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(),
        };

        /* ① 合法路径：出参被写满，且**逐位**等于被拷贝的源（精确可表示量 ⇒
         *    用位模式硬判据，D-93；FK 派生量才用容差 1e-9） */
        XnIkXf xf;
        memset(&xf, 0x5A, sizeof(xf));
        xf.structSize = static_cast<int32_t>(sizeof(XnIkXf));
        XN_CHECK_STATUS(XnIkXf_Compose(&chain, &wcs, &xf));
        XN_CHECK_EQ(memcmp(&xf.part, &chain.partFrame, sizeof(XnFrame)), 0);
        XN_CHECK_EQ(memcmp(&xf.wcs, &wcs, sizeof(XnWcs)), 0);
        XN_CHECK_EQ(xf.station, -1);
        const XnIkXf kLegalXf = xf;              // 合法出参的**位模式**基线

        /* ② `XnIkXf_Compose`：`partFrame` 的**十二个**分量非有限 ⇒ 拒 + 出参未改写 */
        for (int i = 0; i < 12; ++i) {
            for (int b = 0; b < 3; ++b) {
                XnKinChain bad = chain;
                *frameSlot(bad.partFrame, i) = kBad[b];
                XnIkXf out;
                memset(&out, 0x5A, sizeof(out));
                out.structSize = static_cast<int32_t>(sizeof(XnIkXf));
                XnIkXf sentinel = out;
                XN_CHECK_STATUS_EQ(XnIkXf_Compose(&bad, &wcs, &out), XN_BAD_PARAM);
                XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
            }
        }

        /* ③ `XnIkXf_Compose`：`wcs` 的**十三个**浮点（frame 十二 + rotary）非有限
         *    ⇒ 拒 + 出参未改写（`shift[3]` 是**数组**承载 ⇒ 不可逐字段枚举 ⇒
         *    走族级登记，守卫仍逐元素覆盖） */
        for (int i = 0; i < 13; ++i) {
            for (int b = 0; b < 3; ++b) {
                XnWcs bad = wcs;
                if (i < 12) {
                    *frameSlot(bad.frame, i) = kBad[b];
                } else {
                    bad.rotary = kBad[b];
                }
                XnIkXf out;
                memset(&out, 0x5A, sizeof(out));
                out.structSize = static_cast<int32_t>(sizeof(XnIkXf));
                XnIkXf sentinel = out;
                XN_CHECK_STATUS_EQ(XnIkXf_Compose(&chain, &bad, &out), XN_BAD_PARAM);
                XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
            }
        }

        /* ④ `XnIkXf_Compose`：`toolFrame` **本入口不读** ⇒ **不拒**（不误拒），
         *    且出参与合法路径**逐位相同**（位模式硬判据） */
        for (int i = 0; i < 12; ++i) {
            for (int b = 0; b < 3; ++b) {
                XnKinChain bad = chain;
                *frameSlot(bad.toolFrame, i) = kBad[b];
                XnIkXf out;
                memset(&out, 0x5A, sizeof(out));
                out.structSize = static_cast<int32_t>(sizeof(XnIkXf));
                XN_CHECK_STATUS(XnIkXf_Compose(&bad, &wcs, &out));
                XN_CHECK_EQ(memcmp(&out, &kLegalXf, sizeof(out)), 0);
            }
        }

        /* ⑤ `XnIkXf_SwappedWcs`（**既有守卫**，判据与错误码原样保留）：`base` 的
         *    浮点非有限 ⇒ 拒 + 出参未改写 */
        for (int i = 0; i < 13; ++i) {
            for (int b = 0; b < 3; ++b) {
                XnWcs bad = wcs;
                if (i < 12) {
                    *frameSlot(bad.frame, i) = kBad[b];
                } else {
                    bad.rotary = kBad[b];
                }
                XnWcs out;
                memset(&out, 0x5A, sizeof(out));
                XnWcs sentinel = out;
                XN_CHECK_STATUS_EQ(XnIkXf_SwappedWcs(&bad, 15.0, nullptr, &out),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
            }
        }

        /* ⑥ `XnSingular_Distance`：`toolFrame` / `partFrame` **本入口不读**
         *    ⇒ **不拒**（不误拒），且奇异距离与合法链**逐位相同** */
        {
            XnKinChain rot = chain;
            rot.nJoints = 3;
            rot.kin = XN_KIN_MIXED;                 // 允许 1..3 根旋转关节
            rot.joints[0].type = XN_JOINT_ROTARY;
            rot.joints[0].dir = XnVec3{ 0.0, 0.0, 1.0 };
            rot.joints[0].minT = -120.0;
            rot.joints[0].maxT = 120.0;
            rot.joints[1].type = XN_JOINT_LINEAR;
            rot.joints[1].dir = XnVec3{ 1.0, 0.0, 0.0 };
            rot.joints[2].type = XN_JOINT_LINEAR;
            rot.joints[2].dir = XnVec3{ 0.0, 1.0, 0.0 };
            const XnAxis axis = XnVec3{ 1.0, 0.0, 0.0 };
            double deg = 0.0;
            XN_CHECK_STATUS(XnSingular_Distance(&rot, &axis, &deg));
            XN_CHECK_NEAR(deg, 90.0, 1e-9, "刀轴 ⊥ 关节轴 ⇒ 奇异距离 90 度");
            for (int i = 0; i < 12; ++i) {
                for (int b = 0; b < 3; ++b) {
                    XnKinChain bad = rot;
                    *frameSlot(bad.toolFrame, i) = kBad[b];
                    double d1 = 0.0;
                    XN_CHECK_STATUS(XnSingular_Distance(&bad, &axis, &d1));
                    XN_CHECK_EQ(memcmp(&d1, &deg, sizeof(d1)), 0);
                    XnKinChain bad2 = rot;
                    *frameSlot(bad2.partFrame, i) = kBad[b];
                    double d2 = 0.0;
                    XN_CHECK_STATUS(XnSingular_Distance(&bad2, &axis, &d2));
                    XN_CHECK_EQ(memcmp(&d2, &deg, sizeof(d2)), 0);
                }
            }
        }
    }

    /* ── ⑯ W83（D-109 ③）：刀具的**枚举字段越界** ⇒ 报错 + 出参哨兵未改写 ─────
     *   防的回归：`XnTool` 是**公共结构体**、`XnToolOpts` 是**公共结构体** ⇒ 宿主
     *   **可以**构造 ⇒ 其枚举字段属**引擎外**的值 ⇒ 引擎读它时编译器假定取值
     *   **必在枚举域内** ⇒ 越界值**一读即 UB**（UBSan：`load of value 99, which is
     *   not a valid value for type 'XnToolGeom'`）⇒ "先读再判"的守卫**自身**成了
     *   缺陷。
     *   **注入手法**：**按位**改写（`memcpy`，**不写 `= 99`**——把越界的整数转成
     *   枚举**本身就是第二处 UB**）。
     *   **判据**：① 越界 ⇒ `XN_BAD_PARAM`（**既有错误码，未变**）且**出参哨兵原样
     *   还在**（刀具句柄未被改写）；② **合法路径逐位不变**——六种刀刃剖面的
     *   **有效角半径**判据（`sEffectiveCornerRadius` 的 `switch`，本批改动的读点）
     *   逐个钉住：牛鼻取**角球段**、球头/球形取**球半径**、平底/盘铣/圆环面取
     *   **外缘半径**（`dia / 2`）⇒ "能不能进得去"（`XN_PREP_TOO_FINE`）的判据
     *   逐个可辨。 */
    {
        /* ⑯-a 合法路径：六种刀刃剖面 ⇒ 有效角半径判据**逐个可辨**。 */
        const int32_t kGeoms[6] = { XN_GEOM_FLAT, XN_GEOM_BALL, XN_GEOM_BULL,
                                    XN_GEOM_DISC, XN_GEOM_SPHERE, XN_GEOM_TORUS };
        /* 期望的有效角半径（mm）：`dia = 10` ⇒ 外缘半径 5.0；牛鼻角球段 3.0；
         * 球头 / 球形球半径 5.0。 */
        const double kExpectR[6] = { 5.0, 5.0, 3.0, 5.0, 5.0, 5.0 };
        for (int32_t g = 0; g < 6; ++g) {
            XnToolOpts o = BaseToolOpts();
            o.geom = static_cast<XnToolGeom>(kGeoms[g]);
            o.cornerR = 0.0;
            if ((kGeoms[g] == XN_GEOM_BALL) || (kGeoms[g] == XN_GEOM_SPHERE)) {
                o.cornerR = 5.0;               // = dia / 2（球半径）
            } else if (kGeoms[g] == XN_GEOM_BULL) {
                o.cornerR = 3.0;               // 角球段 ∈ (0, dia/2)
            }
            XnHandle h = kHandleSentinel;
            XN_CHECK_STATUS(XnTool_Create(fx.id, &o, &h));
            XN_REQUIRE_TRUE(XnHandle_Valid(h) != 0);
            /* 有效角半径 > 最小特征 ⇒ 进不去（`XN_PREP_TOO_FINE`）。 */
            const double kMinFeat = 4.0;
            const XnStatus fs = XnTool_CheckFeature(h, kMinFeat);
            if (kExpectR[g] > kMinFeat) {
                XN_CHECK_STATUS_EQ(fs, XN_PREP_TOO_FINE);
            } else {
                XN_CHECK_STATUS_EQ(fs, XN_OK);
            }
            /* 无凹特征 ⇒ 任何刀具都进得去（既有判据不变）。 */
            XN_CHECK_STATUS(XnTool_CheckFeature(h, 0.0));
            XN_NOTE("刀具 geom=%d 有效角半径=%.1f ⇒ 最小特征 %.1f 的判据=%d",
                    kGeoms[g], kExpectR[g], kMinFeat, static_cast<int>(fs));
        }

        /* ⑯-b 越界值 ⇒ 明确错误码 + **出参哨兵未改写**。 */
        {
            XnToolOpts o = BaseToolOpts();
            const int32_t oob = 99;             // 越界值（不在 `XnToolGeom` 的值域内）
            memcpy(&o.geom, &oob, sizeof(oob)); // **按位**注入（不写 `= 99`）
            int32_t raw = 0;
            memcpy(&raw, &o.geom, sizeof(raw));
            XN_CHECK_EQ(raw, 99);
            XnHandle h = kHandleSentinel;
            XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &o, &h), XN_BAD_PARAM);
            XN_CHECK_EQ(h, kHandleSentinel);   // 出参哨兵原样还在
        }
    }

    /* ── ⑰ W87（D-94 第三类浮点入参）：L2 刀具层**逐字段**审计复核 ────────────
     *   面：`XnTool_Create`（`XnToolOpts` 的 6 个 double）、`XnToolLib_Create`
     *   （`XnToolLibEntry` 的 3 个 double）、`XnTool_CheckFeature`（直接 double
     *   入参）、`XnToolLib_FindByStation`（**读出口复检**，本批新增）。
     *   判据：① 坏值 ⇒ **实际**错误码（既有守卫的错误码**一律不动**，D-102 ①）
     *   + 出参哨兵**逐字节**未改写；② 合法入参**逐位不变**（D-93：精确可表示的
     *   量用**位模式**硬判据，0 容差）；③ 非有限 ⇒ 拒绝（不夹值、不换缺省）。 */
    {
        const double kNan = NAN;
        const double kPInf = INFINITY;
        const double kNInf = -INFINITY;

        /* 合法夹具：一把刀（下列各段共用）。 */
        XnToolOpts baseOpts = BaseToolOpts();
        XnHandle toolH = kHandleSentinel;
        XN_CHECK_STATUS(XnTool_Create(fx.id, &baseOpts, &toolH));
        XnTool baseTool;
        memset(&baseTool, 0, sizeof(baseTool));
        XN_CHECK_STATUS(XnTool_Ask(toolH, &baseTool));

        /* ⑰-a `XnTool_Create` 的 6 个 double × 3 种非有限值 ⇒ **实际**错误码。
         *   `dia` / `cornerR` / `shankDia` / `maxVc` / `maxFz` 被**既有**守卫
         *   覆盖 ⇒ 仍报 `XN_TOOL_FAULT`（D-102 ①：判据与错误码原样保留）；
         *   `fluteToHolder` 是**新增覆盖**的字段 ⇒ NaN / +Inf ⇒ `XN_BAD_PARAM`；
         *   但 `-Inf` 被**既有**守卫（`fluteToHolder < 0`）**先拦** ⇒
         *   `XN_TOOL_FAULT`（既有判据不动 ⇒ 错误码也不动）。 */
        for (int32_t field = 0; field < 6; ++field) {
            for (int32_t which = 0; which < 3; ++which) {
                const double bad = (which == 0) ? kNan : ((which == 1) ? kPInf : kNInf);
                XnToolOpts o = BaseToolOpts();
                XnStatus want = XN_BAD_PARAM;        // 新增覆盖 ⇒ 形态非法
                switch (field) {
                case 0:  o.dia = bad; want = XN_TOOL_FAULT; break;
                case 1:  o.cornerR = bad; want = XN_TOOL_FAULT; break;
                case 2:  o.shankDia = bad; want = XN_TOOL_FAULT; break;
                case 3:  o.fluteToHolder = bad;
                         want = (which == 2) ? XN_TOOL_FAULT : XN_BAD_PARAM; break;
                case 4:  o.maxVc = bad; want = XN_TOOL_FAULT; break;
                default: o.maxFz = bad; want = XN_TOOL_FAULT; break;
                }
                XnHandle h = kHandleSentinel;
                XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &o, &h), want);
                XN_CHECK_EQ(h, kHandleSentinel);     // 出参哨兵原样还在
            }
        }

        /* ⑰-b 合法路径**逐位不变**（D-93：位模式硬判据，0 容差）：14 个 double
         *   逐个与期望**逐字节**相同 ⇒ 守卫没夹值、没换缺省、没改精度。 */
        {
            const double kWant[14] = {
                10.0,  /* dia */         0.0,   /* cornerR */
                30.0,  /* fluteLen */    3.0,   /* fluteZ */
                10.0,  /* shankDia */    30.0,  /* fluteToHolder */
                0.0,   /* fluteRake */   0.0,   /* fluteHelix */
                0.0,   /* wearR */       0.0,   /* maxVc */
                0.0,   /* maxFz */       0.0,   /* maxAe */
                0.0,   /* maxAp */       0.0    /* balance */
            };
            const double* kGot[14] = {
                &baseTool.dia, &baseTool.cornerR, &baseTool.fluteLen, &baseTool.fluteZ,
                &baseTool.shankDia, &baseTool.fluteToHolder, &baseTool.fluteRake,
                &baseTool.fluteHelix, &baseTool.wearR, &baseTool.maxVc,
                &baseTool.maxFz, &baseTool.maxAe, &baseTool.maxAp, &baseTool.balance
            };
            for (int32_t i = 0; i < 14; ++i) {
                XN_CHECK_EQ(memcmp(kGot[i], &kWant[i], sizeof(double)), 0);
            }
        }

        /* ⑰-c `XnToolLib_Create`：`XnToolLibEntry` 的 3 个 double × 3 种非有限值
         *   ⇒ `XN_BAD_PARAM`（形态非法；这三个字段此前**无任何守卫** ⇒ NaN /
         *   ±Inf 被静默存进条目 ⇒ 直接进 NC 坐标）+ 库句柄哨兵逐字节未改写。 */
        XnToolLibEntry ent;
        memset(&ent, 0, sizeof(ent));
        ent.station = 1;
        ent.toolNumber = 1;
        ent.tool = toolH;
        ent.offX = 1.5;
        ent.offY = -2.5;
        ent.offZ = 0.25;
        for (int32_t f = 0; f < 3; ++f) {
            for (int32_t which = 0; which < 3; ++which) {
                const double bad = (which == 0) ? kNan : ((which == 1) ? kPInf : kNInf);
                XnToolLibEntry badEnt = ent;
                if (f == 0) {
                    badEnt.offX = bad;
                } else if (f == 1) {
                    badEnt.offY = bad;
                } else {
                    badEnt.offZ = bad;
                }
                XnToolLib lib;
                memset(&lib, 0, sizeof(lib));
                lib.structSize = static_cast<int32_t>(sizeof(XnToolLib));
                lib.name = "W87_LIB";
                lib.nEntries = 1;
                lib.entries = &badEnt;
                lib.nPresets = 0;
                lib.presets = nullptr;
                XnHandle libH = kHandleSentinel;
                XN_CHECK_STATUS_EQ(XnToolLib_Create(fx.id, &lib, &libH), XN_BAD_PARAM);
                XN_CHECK_EQ(libH, kHandleSentinel);  // 出参哨兵原样还在
            }
        }

        /* ⑰-d 合法路径**逐位不变**：库建成 ⇒ 按刀位号查回 ⇒ 三个补偿偏置与
         *   递进去的**逐字节**相同（借用视图**按值拷贝**，不夹值、不换缺省）。 */
        XnToolLib lib;
        memset(&lib, 0, sizeof(lib));
        lib.structSize = static_cast<int32_t>(sizeof(XnToolLib));
        lib.name = "W87_LIB";
        lib.nEntries = 1;
        lib.entries = &ent;
        lib.nPresets = 0;
        lib.presets = nullptr;
        XnHandle libH = kHandleSentinel;
        XN_CHECK_STATUS(XnToolLib_Create(fx.id, &lib, &libH));
        {
            XnToolLibEntry got;
            memset(&got, 0, sizeof(got));
            XN_CHECK_STATUS(XnToolLib_FindByStation(libH, 1, &got));
            XN_CHECK_EQ(memcmp(&got.offX, &ent.offX, sizeof(double)), 0);
            XN_CHECK_EQ(memcmp(&got.offY, &ent.offY, sizeof(double)), 0);
            XN_CHECK_EQ(memcmp(&got.offZ, &ent.offZ, sizeof(double)), 0);
            XN_CHECK_EQ(got.station, ent.station);
            XN_CHECK_EQ(got.toolNumber, ent.toolNumber);
        }

        /* ⑰-e **读出口复检**（本批新增）：`entries` 是**借用视图** ⇒ 调用方可以
         *   **在建库之后**改写它 ⇒ 建库时的有限性校验拦不住 ⇒ `FindByStation`
         *   （唯一把条目**物化**进出参的出口）必须复检 ⇒ 非有限 ⇒
         *   `XN_BAD_PARAM` + 出参**逐字节**未改写。 */
        {
            ent.offX = kNan;                        // 调用方事后改写借用视图
            XnToolLibEntry sentinel;
            memset(&sentinel, 0x5A, sizeof(sentinel));
            XnToolLibEntry got = sentinel;
            XN_CHECK_STATUS_EQ(XnToolLib_FindByStation(libH, 1, &got), XN_BAD_PARAM);
            XN_CHECK_EQ(memcmp(&got, &sentinel, sizeof(got)), 0);
            ent.offX = 1.5;                         // 复原
        }

        /* ⑰-f `XnTool_CheckFeature` 的直接 double 入参：非有限 ⇒ `XN_BAD_PARAM`
         *   （既有守卫；此前**无测试**钉住 ⇒ 改代码可静默丢掉它）。危害：`NaN`
         *   让 `minFeatRadius <= 0.0` 与 `R > minFeatRadius` **双双恒假** ⇒
         *   "刀具进得去"被静默判成可加工 ⇒ **漏报 = 过切**方向（D-98）。 */
        XN_CHECK_STATUS_EQ(XnTool_CheckFeature(toolH, kNan), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnTool_CheckFeature(toolH, kPInf), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnTool_CheckFeature(toolH, kNInf), XN_BAD_PARAM);

        /* ⑰-g 坏值调用**前后**的合法结果**逐位相同**：非有限入参被拒 ⇒ 实体
         *   状态不受影响（守卫写在任何落笔之前）。 */
        {
            XnToolOpts o = BaseToolOpts();
            o.fluteToHolder = kNan;
            XnHandle h = kHandleSentinel;
            XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &o, &h), XN_BAD_PARAM);
            XN_CHECK_EQ(h, kHandleSentinel);
            XnTool after;
            memset(&after, 0, sizeof(after));
            XN_CHECK_STATUS(XnTool_Ask(toolH, &after));
            XN_CHECK_EQ(memcmp(&after, &baseTool, sizeof(after)), 0);
        }
    }

    /* ── W122：工位计划的**失败契约**（错误码 + **不改写调用方出参**） ───────
     *
     * 失败契约是本文件的主轴 ⇒ 工位计划的两段式失败契约也钉在这里。
     * ⑱-a **容量不足** ⇒ `XN_OVERFLOW` 且 `nOut` 写**需求数**（两段式契约：
     *      `XN_OVERFLOW` 是**唯一**允许写出参的失败码，且只写需求数）；
     *      `out` 的内容**逐字节未改写**（失败路径不写调用方出参）。
     * ⑱-b **空输入**（`nOps == 0`）⇒ `XN_OK` + `nOut = 0`（空程序是**合法状态**，
     *      不是失败 ⇒ 不报错）。
     * ⑱-c **非法入参**（`part < 0` / `nOps < 0` / `out == NULL` 而 `cap > 0` /
     *      句柄悬空）⇒ `XN_BAD_PARAM`，出参**逐字节未改写**。 */
    {
        /* 两个装夹各一道工序（装夹序大小与失败判定无关，只用于造"需求数 = 2"）。 */
        XnHandle setupB = XN_HANDLE_NULL;
        XnHandle groupB = XN_HANDLE_NULL;
        XN_REQUIRE_TRUE(BuildSetupWithSeq(fx.id, chain.machine, 1, "W122_FAIL_SETUP_B",
                                          &setupB, &groupB));
        XnHandle ophB = XN_HANDLE_NULL;
        {
            XnOperation opB = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupB, &opB, &ophB));
        }
        XnHandle ops[2] = { oph, ophB };

        XnStationPlanEntry plan[2];
        memset(plan, 0x5A, sizeof(plan));
        XnStationPlanEntry planSentinel[2];
        memcpy(planSentinel, plan, sizeof(plan));

        /* ⑱-a 容量不足 ⇒ `XN_OVERFLOW` + **需求数**；`out` 逐字节未改写。 */
        int32_t nOut = kCountSentinel;
        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(fx.id, ops, 2, plan, 1, &nOut),
                           XN_OVERFLOW);
        XN_CHECK_EQ(nOut, 2);                       // **需求数**（不是写入数）
        XN_CHECK_EQ(memcmp(plan, planSentinel, sizeof(plan)), 0);

        /* ⑱-a2 两段式**问需求数**（`out == NULL` 且 `cap == 0`）⇒ 同样是
         *      `XN_OVERFLOW` + 需求数（与 L5 的 `XnSetup_EnumerateGroups` 同口径：
         *      仓内既有"先问需求数、再取数组"的两段式用法）。 */
        int32_t nNeed = kCountSentinel;
        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(fx.id, ops, 2, nullptr, 0, &nNeed),
                           XN_OVERFLOW);
        XN_CHECK_EQ(nNeed, 2);

        /* ⑱-b 空输入 ⇒ `XN_OK` + `nOut = 0`（空程序是合法状态）。 */
        int32_t nEmpty = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, nullptr, 0, plan, 2, &nEmpty));
        XN_CHECK_EQ(nEmpty, 0);
        XN_CHECK_EQ(memcmp(plan, planSentinel, sizeof(plan)), 0);
        int32_t nEmpty2 = kCountSentinel;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, nullptr, 0, nullptr, 0, &nEmpty2));
        XN_CHECK_EQ(nEmpty2, 0);

        /* ⑱-c 非法入参 ⇒ `XN_BAD_PARAM`，出参**逐字节未改写**。 */
        int32_t nBad = kCountSentinel;
        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(-1, ops, 2, plan, 2, &nBad),
                           XN_BAD_PARAM);              // `part < 0`
        XN_CHECK_EQ(nBad, kCountSentinel);
        XN_CHECK_EQ(memcmp(plan, planSentinel, sizeof(plan)), 0);

        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(fx.id, ops, -1, plan, 2, &nBad),
                           XN_BAD_PARAM);              // `nOps < 0`
        XN_CHECK_EQ(nBad, kCountSentinel);
        XN_CHECK_EQ(memcmp(plan, planSentinel, sizeof(plan)), 0);

        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(fx.id, ops, 2, nullptr, 2, &nBad),
                           XN_BAD_PARAM);              // `out == NULL` 而 `cap > 0`
        XN_CHECK_EQ(nBad, kCountSentinel);

        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(fx.id, ops, 2, plan, -1, &nBad),
                           XN_BAD_PARAM);              // `cap < 0`
        XN_CHECK_EQ(nBad, kCountSentinel);
        XN_CHECK_EQ(memcmp(plan, planSentinel, sizeof(plan)), 0);

        /* 句柄悬空 ⇒ `XN_BAD_PARAM`（"句柄悬空"是**参数非法**，不是"没查"）。 */
        const XnHandle stale = oph ^ static_cast<XnHandle>(0x1000000);
        XnHandle staleOps[1] = { stale };
        XN_CHECK_STATUS_EQ(XnWorkflow_PlanStations(fx.id, staleOps, 1, plan, 1, &nBad),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(nBad, kCountSentinel);
        XN_CHECK_EQ(memcmp(plan, planSentinel, sizeof(plan)), 0);
    }

    /* ── W125：工位程序装配的**失败契约**（错误码 + **不改写调用方出参**） ────
     *
     * 失败契约是本文件的主轴 ⇒ 装配入口的失败路径也钉在这里：
     * ⑲-a **非法入参**（`part < 0` / `nItems < 0` / `items == NULL` /
     *      `out == NULL` / 句柄**悬空** / `structSize` 错配）⇒ `XN_BAD_PARAM`，
     *      且 `out` **逐字节未改写**（Move 数仍为 0 ⇒ 一条都没落）。
     * ⑲-b **空输入**（`nItems == 0`）⇒ `XN_OK`（空程序是**合法状态**，不是失败）。
     * ⑲-c **跨分区句柄** ⇒ `XN_WRONG_PARTITION`（与"悬空"是**两种病因**）。
     * ⑲-d 失败之后**再装配一次**仍成功 ⇒ 失败**没有**污染 `out`。*/
    {
        XnHandle setupB = XN_HANDLE_NULL;
        XnHandle groupB = XN_HANDLE_NULL;
        XN_REQUIRE_TRUE(BuildSetupWithSeq(fx.id, chain.machine, 1, "W125_FAIL_SETUP_B",
                                          &setupB, &groupB));
        XnHandle ophB = XN_HANDLE_NULL;
        {
            XnOperation opB = BaseOperation(strat, chain.tool);
            XN_CHECK_STATUS(XnOperation_Create(fx.id, groupB, &opB, &ophB));
        }
        XnArena* arena = nullptr;
        XN_REQUIRE_TRUE(XnArena_Create(&arena, nullptr) == XN_OK);
        XnToolpath* src = nullptr;
        XnToolpath* out = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &src) == XN_OK);
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &out) == XN_OK);
        XnMove mv = BaseMove(1.0, 0.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(src, &mv));

        XnOpPathPair items[2];
        memset(items, 0, sizeof(items));
        for (int32_t i = 0; i < 2; ++i) {
            items[i].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
        }
        items[0].op = oph;
        items[0].path = src;
        items[1].op = ophB;
        items[1].path = src;

        /* ⑲-a 非法入参 ⇒ `XN_BAD_PARAM`，`out` **逐字节未改写**（Move 数 = 0）。 */
        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(-1, items, 2, out, arena),
                           XN_BAD_PARAM);                 // `part < 0`
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, items, -1, out, arena),
                           XN_BAD_PARAM);                 // `nItems < 0`
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, nullptr, 2, out, arena),
                           XN_BAD_PARAM);                 // `items == NULL`
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, items, 2, nullptr, arena),
                           XN_BAD_PARAM);                 // `out == NULL`
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        /* 句柄悬空 ⇒ `XN_BAD_PARAM`（"句柄悬空"是**参数非法**，不是"没查"）。 */
        XnOpPathPair staleItems[1];
        memset(staleItems, 0, sizeof(staleItems));
        staleItems[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
        staleItems[0].op = oph ^ static_cast<XnHandle>(0x1000000);
        staleItems[0].path = src;
        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, staleItems, 1, out, arena),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        /* ⑲-c **跨分区句柄** ⇒ `XN_WRONG_PARTITION`（**另一种病因**：分区位在
         *      bit 0..15 ⇒ 翻 bit 1 即得"别分区"的句柄）。*/
        XnOpPathPair crossItems[1];
        memset(crossItems, 0, sizeof(crossItems));
        crossItems[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
        crossItems[0].op = oph ^ static_cast<XnHandle>(0x2);
        crossItems[0].path = src;
        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, crossItems, 1, out, arena),
                           XN_WRONG_PARTITION);
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        /* `structSize` 错配 ⇒ `XN_BAD_PARAM`（**绝不**静默按旧布局解释）。 */
        XnOpPathPair badSize[1];
        memset(badSize, 0, sizeof(badSize));
        badSize[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair)) + 4;
        badSize[0].op = oph;
        badSize[0].path = src;
        XN_CHECK_STATUS_EQ(XnWorkflow_AssembleStations(fx.id, badSize, 1, out, arena),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        /* ⑲-b 空输入 ⇒ `XN_OK`（空程序是**合法状态**，不报错）。 */
        XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, items, 0, out, arena));
        XN_CHECK_EQ(XnToolpath_Count(out), 0);

        /* ⑲-d 失败之后**再装配一次**仍成功 ⇒ 失败**没有**污染 `out`。 */
        XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, items, 2, out, arena));
        XN_CHECK_EQ(XnToolpath_Count(out), 2);
        XN_CHECK_EQ(CountStationMarks(out), 2);

        XnArena_Destroy(arena);
    }

    TeardownPartition(&fx);
}

// ── 残料模型：创建 → 读 → 写（**D-48 的教训：每个入口都真调用一次**）──────
/// 可达性判定的**用例体**（定义紧随 `ProcessStockModelRuntime` 之后；先声明
/// 以便本用例调用，见其处的 @note）。
static void RunStockReachCases(int32_t partId);

XN_TEST(Unit, ProcessStockModelRuntime)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

    const XnStock stock = BaseStock();
    XnStockModel* model = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &model));
    XN_REQUIRE_TRUE(model != nullptr);

    /* ── ① 来源：新模型处于"来源未指定"，**读得出来**（D-48 的核心） ──────
     * 防的回归：`XnStockQuery_Source` 对 `XN_STOCKSRC_NONE` 报 `XN_BAD_PARAM`
     * ⇒ 新建模型永远读不出自己的来源 ⇒ 实测回写路径恒不可用。 */
    XnStockSource src = XN_STOCKSRC_MEASURED;
    XN_CHECK_STATUS(XnStockQuery_Source(model, &src));
    XN_CHECK_EQ(static_cast<long long>(src), static_cast<long long>(XN_STOCKSRC_NONE));

    /* **来源未指定 ⇒ 已加工标记不可采信** ⇒ 报 `NA`（W39 落实负责人裁决）：
     * 旧实现按列位读出 `XN_MACHINED_NO` ⇒ 那是**假断言**"没被切削过"
     * （"来源未指定"意味着**根本不知道**）。只有**权威来源**（仿真权威 /
     * 实测）才携带该信息。 */
    XnMachinedState machinedNone = XN_MACHINED_YES;
    XN_CHECK_STATUS(XnStockQuery_Machined(model, 0.0, 0.0, &machinedNone));
    XN_CHECK_EQ(static_cast<long long>(machinedNone),
                 static_cast<long long>(XN_MACHINED_NA));

    /* ── ② 能力与来源视图：`out->structSize` **须由调用方预置** ────────── */
    XnStockModelInfo info;
    memset(&info, 0, sizeof(info));
    XN_CHECK_STATUS_EQ(XnStockQuery_Info(model, &info), XN_BAD_PARAM);   // 未预置 ⇒ 拒
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    XN_CHECK_STATUS(XnStockQuery_Info(model, &info));
    XN_CHECK_EQ(info.nx, 40);                 // ceil(10 / 0.25)
    XN_CHECK_EQ(info.ny, 80);                 // ceil(20 / 0.25)
    XN_CHECK_EQ(info.nLayer, 0);              // 逐列高度场无分层量化
    XN_CHECK_NEAR(info.cellXY, 0.25, 1e-12, "XY 网格边长 = 0.25mm");
    XN_CHECK_NEAR(info.layerDZ, 0.0, 0.0, "Z 向连续 ⇒ 无分辨率下限");
    XN_CHECK_EQ(static_cast<long long>(info.source), static_cast<long long>(XN_STOCKSRC_NONE));
    XN_CHECK_NEAR(info.bbMax.z, 30.0, 1e-12, "毛坯包围盒顶面 = 30mm");
    XN_CHECK_NEAR(info.bbMin.z, 0.0, 1e-12, "毛坯包围盒底面 = 0mm");

    /* ── ③ 点查询：结构自证 + "无残料是正常结果" ───────────────────────── */
    XnStockProbe probe;
    memset(&probe, 0, sizeof(probe));
    XN_CHECK_STATUS_EQ(XnStockQuery_Probe(model, 0.0, 0.0, &probe), XN_BAD_PARAM);
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 0.0, 0.0, &probe));
    XN_CHECK_EQ(probe.hasResidual, 1);
    XN_CHECK_NEAR(probe.topZ, 30.0, 1e-12, "未加工 ⇒ 柱顶 = 毛坯顶面");
    XN_CHECK_NEAR(probe.floorZ, 0.0, 1e-12, "未加工 ⇒ 基准面 = 毛坯底面");
    XN_CHECK_NEAR(probe.capThk, 30.0, 1e-12, "残料帽厚度 = 顶 − 底");

    /* 模型之外：返回 `XN_OK` 且 `hasResidual == 0`（**不是失败**）。 */
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 1000.0, 1000.0, &probe));
    XN_CHECK_EQ(probe.hasResidual, 0);
    XN_CHECK_NEAR(probe.capThk, 0.0, 0.0, "模型之外无残料 ⇒ 帽厚度 0");

    /* 厚度与柱顶：量测基准是**调用方给的 z**。 */
    double thk = -1.0;
    XN_CHECK_STATUS(XnStockQuery_Thickness(model, 0.0, 0.0, 0.0, &thk));
    XN_CHECK_NEAR(thk, 30.0, 1e-12, "自 z=0 向上量测 = 全高");
    XN_CHECK_STATUS(XnStockQuery_Thickness(model, 0.0, 0.0, 25.0, &thk));
    XN_CHECK_NEAR(thk, 5.0, 1e-12, "自 z=25 向上量测 = 5mm");
    double topZ = -1.0;
    XN_CHECK_STATUS(XnStockQuery_TopZ(model, 0.0, 0.0, &topZ));
    XN_CHECK_NEAR(topZ, 30.0, 1e-12, "柱顶高度 = 毛坯顶面");

    /* ── ④ 写入面：来源声明**拒绝 NONE**（纪律落在写入面） ────────────── */
    XN_CHECK_STATUS_EQ(XnStockModel_SetSource(model, XN_STOCKSRC_NONE), XN_BAD_PARAM);
    src = XN_STOCKSRC_NONE;
    XN_CHECK_STATUS(XnStockQuery_Source(model, &src));
    XN_CHECK_EQ(static_cast<long long>(src), static_cast<long long>(XN_STOCKSRC_NONE));

    XN_CHECK_STATUS(XnStockModel_SetSource(model, XN_STOCKSRC_MEASURED));
    XN_CHECK_STATUS(XnStockQuery_Source(model, &src));
    XN_CHECK_EQ(static_cast<long long>(src), static_cast<long long>(XN_STOCKSRC_MEASURED));
    int32_t authoritative = 0;
    XN_CHECK_STATUS(XnStockQuery_IsAuthoritative(model, &authoritative));
    XN_CHECK_EQ(authoritative, 1);           // 实测来源是权威的

    /* 幂等：同一来源重复声明不改结果。 */
    XN_CHECK_STATUS(XnStockModel_SetSource(model, XN_STOCKSRC_MEASURED));

    /* ── ⑤ 列级已加工标记 + 残料推进（单调） ───────────────────────────── */
    XnMachinedState machined = XN_MACHINED_NA;
    XN_CHECK_STATUS(XnStockQuery_Machined(model, 0.0, 0.0, &machined));
    XN_CHECK_EQ(static_cast<long long>(machined), static_cast<long long>(XN_MACHINED_NO));

    XN_CHECK_STATUS(XnStockModel_MarkMachinedColumn(model, 0.0, 0.0));
    XN_CHECK_STATUS(XnStockQuery_Machined(model, 0.0, 0.0, &machined));
    XN_CHECK_EQ(static_cast<long long>(machined), static_cast<long long>(XN_MACHINED_YES));

    XN_CHECK_STATUS(XnStockModel_TrimColumn(model, 0.0, 0.0, 20.0));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 0.0, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 20.0, 1e-12, "推进后柱顶 = 20mm");
    /* 冻结契约明写"把该列的**已加工基准面抬到 zFloor**"⇒ `floorZ = 20`、
     * 帽厚度 = `topZ − floorZ` = 0 ⇒ **帽厚度**为 0。 */
    XN_CHECK_NEAR(probe.floorZ, 20.0, 1e-12, "已加工基准面被抬到 zFloor（冻结契约措辞）");
    XN_CHECK_NEAR(probe.capThk, 0.0, 0.0, "帽厚度 = 顶 − 基准面 = 0");
    /* **"还有没有料"按列顶相对毛坯底面判**（06 篇 §4.5："列顶高度 ⇒ 判断
     * 该位置是否还有料"）：残料推进只移除 `zFloor` **以上**的材料，`zFloor`
     * 以下的 20mm **仍在工件里、仍记在体量账上** ⇒ 该列**仍有残料**。
     * ⚠️ 这是**防漏料（⇒过切）的关键断言**：若按帽厚度判"无残料"，清根与
     *    区域清除就会跳过这一列 ⇒ 漏料 ⇒ 过切。 */
    XN_CHECK_EQ(probe.hasResidual, 1);

    /* **逐列判定与体量账同口径**（缺陷 ① 的核心）：被推进的列
     * `hasResidual == 1` ⇒ 它在体量账里的贡献 ＝ (20 − 0) × 0.0625 = 1.25 mm³；
     * 全账 ＝ 3199 列 × 30 × 0.0625 + 1.25 ＝ 5999.375 mm³。 */
    XnStockModel statsTrim;
    memset(&statsTrim, 0, sizeof(statsTrim));
    statsTrim.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS(XnStockModel_Stats(model, &statsTrim));
    XN_CHECK_NEAR(statsTrim.residualVol, 5999.375, 1e-9,
                  "体量账 = 逐列贡献之和（推进后：3199 列满高 + 推进列的 20mm）");
    XN_CHECK_NEAR(statsTrim.residualVol + statsTrim.removedVol, 6000.0, 1e-9,
                  "残料 + 已去除 = 初始材料体积（体量账守恒）");

    /* **"没有料"的列**：把另一列推进到毛坯底面 ⇒ 该列材料清空 ⇒
     * `hasResidual == 0` ⇒ 它在体量账里的贡献必须**也是 0**
     * （逐列判定与体量账对同一份材料给**同一个答案**）。 */
    XN_CHECK_STATUS(XnStockModel_TrimColumn(model, 0.25, 0.0, 0.0));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 0.25, 0.0, &probe));
    XN_CHECK_EQ(probe.hasResidual, 0);
    XN_CHECK_NEAR(probe.topZ, 0.0, 1e-12, "推进到毛坯底面 ⇒ 材料顶 = 毛坯底面");
    XN_CHECK_NEAR(probe.capThk, 0.0, 0.0, "帽厚度 = 0");
    /* 全账 ＝ 3198 列 × 30 × 0.0625 + 1.25（推进到 20 的那列）+ 0 ＝ 5997.5 */
    XnStockModel statsEmpty;
    memset(&statsEmpty, 0, sizeof(statsEmpty));
    statsEmpty.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS(XnStockModel_Stats(model, &statsEmpty));
    XN_CHECK_NEAR(statsEmpty.residualVol, 5997.5, 1e-9,
                  "清空的列在体量账里贡献 0（逐列判定与体量账一致）");
    XN_NOTE("残料的「还有没有料」口径已统一为**列顶相对毛坯底面**（06 篇 §4.5）："
            "逐列 hasResidual 与体量账 residualVol 同口径 ⇒ 漏料方向被堵死；"
            "待裁：capThk 仍按冻结头取 `topZ − floorZ`，而 TrimColumn 把 floorZ "
            "抬到 topZ ⇒ 被切过的列帽厚度恒为 0（清根若要用帽厚度判窗口，"
            "须改公共头的定义 —— 待负责人批准）。");

    /* **回填被拒**（残料不能凭空长回去）；低于底面同样被拒。 */
    XN_CHECK_STATUS_EQ(XnStockModel_TrimColumn(model, 0.0, 0.0, 25.0), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStockModel_TrimColumn(model, 0.0, 0.0, -1.0), XN_BAD_PARAM);
    /* 幂等：推进到同一高度不改结果。 */
    XN_CHECK_STATUS(XnStockModel_TrimColumn(model, 0.0, 0.0, 20.0));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 0.0, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 20.0, 1e-12, "重复推进到同一高度 ⇒ 结果不变");

    /* ── ⑥ 区域查询："区域内无残料"是**正常结果**（XN_OK + hasResidual==0） ── */
    XnStockRegion region;
    memset(&region, 0, sizeof(region));
    region.structSize = static_cast<int32_t>(sizeof(XnStockRegion));
    region.face = -1;                        // 不限面
    region.geomSet = XN_HANDLE_NULL;
    region.bbMin = XnVec3{ -1.0, -1.0, 0.0 };
    region.bbMax = XnVec3{ 1.0, 1.0, 30.0 };

    XnStockRegionStat stat;
    memset(&stat, 0, sizeof(stat));
    XN_CHECK_STATUS_EQ(XnStockQuery_Region(model, &region, &stat), XN_BAD_PARAM);  // 未预置
    stat.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    XN_CHECK_STATUS(XnStockQuery_Region(model, &region, &stat));
    XN_CHECK_EQ(stat.hasResidual, 1);
    XN_CHECK_TRUE(stat.nSampled > 0);
    XN_CHECK_EQ(stat.nMachined, 1);          // 区域里只有那一列被标记过
    XN_CHECK_TRUE(stat.residualVol > 0.0);
    /* **区域体量账与模型体量账同口径**（缺陷 ①）：采样 64 列（8 × 8，中心落在
     * [−1,1]² 内）＝ 62 列满高 + 1 列推进到 20mm + 1 列已清空 ⇒
     * 残料体积 ＝ (62×30 + 20 + 0) × 0.0625 ＝ 117.5 mm³。 */
    XN_CHECK_EQ(stat.nSampled, 64);
    XN_CHECK_NEAR(stat.residualVol, 117.5, 1e-9,
                  "区域残料体积 = 采样列的材料高度之和 × 单元面积（与模型体量账同口径）");
    /* 厚度统计仍是**帽厚度**（冻结头口径）：被切过的两列帽厚度为 0，不参与
     * 上下界 ⇒ 下界 ＝ 上界 ＝ 30，均值 = 62×30 / 64。 */
    XN_CHECK_NEAR(stat.thkMin, 30.0, 1e-12, "厚度下界按「有帽厚度的列」取");
    XN_CHECK_NEAR(stat.thkMax, 30.0, 1e-12, "厚度上界 = 30mm");
    XN_CHECK_NEAR(stat.thkAvg, 29.0625, 1e-12, "厚度均值 = 采样列帽厚度之和 / 采样列数");

    /* 区域完全在模型之外 ⇒ `XN_OK` + `hasResidual == 0`（与"查询失败"可区分）。 */
    region.bbMin = XnVec3{ 100.0, 100.0, 0.0 };
    region.bbMax = XnVec3{ 101.0, 101.0, 1.0 };
    stat.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    XN_CHECK_STATUS(XnStockQuery_Region(model, &region, &stat));
    XN_CHECK_EQ(stat.hasResidual, 0);
    XN_CHECK_EQ(stat.nSampled, 0);
    XN_CHECK_NEAR(stat.residualVol, 0.0, 0.0, "无残料区域 ⇒ 体积为 0（不是失败）");

    /* ── ⑦ 角区与可达性：`Corner` **自 0.7.0 第 5 波（W-5）起为真实实现**
     *     ⇒ **无角区是正常结果**（公共头 `:505-509` 承诺的"返回 `XN_OK` 且
     *     `*n == 0`"**兑现**）；本模型**无被切削过的列** ⇒ 资格判据
     *     （`machined == XN_MACHINED_YES`）一条都不成立 ⇒ 角区列集合为空 ⇒
     *     `XN_OK` + `*n == 0`（**不是**"永远失败"——那正是本条被钉住的行为）。
     *     `Reach` **已是真实现**（rev11 / W272）⇒ **空输入即空结果**
     *     （`XN_OK` + `*n == 0`，**不是**"永远失败"——公共头 `:539-543` 承诺的
     *     "无结果即空结果"在本入口**兑现**）。 ── */
    XnStockCornerQuery corner;
    memset(&corner, 0, sizeof(corner));
    corner.structSize = static_cast<int32_t>(sizeof(XnStockCornerQuery));
    corner.face = -1;
    corner.geomSet = XN_HANDLE_NULL;
    corner.prevToolR = 1.0;
    corner.tMin = 0.0;
    corner.tMax = 10.0;
    corner.minPocketR = 1.0;
    XnStockCorner cornerBuf[4];
    int32_t nCorner = kCountSentinel;
    XN_CHECK_STATUS(XnStockQuery_Corner(model, &corner, cornerBuf, 4, &nCorner));
    XN_CHECK_EQ(nCorner, 0);   // **成功路径才写 `*n`**（无角区 ⇒ 0，不是哨兵）

    XnStockReachQuery reach;
    memset(&reach, 0, sizeof(reach));
    reach.structSize = static_cast<int32_t>(sizeof(XnStockReachQuery));
    reach.nUnreach = 0;
    reach.unreach = nullptr;
    reach.toolR = 1.0;
    reach.tMin = 0.0;
    reach.tMax = 10.0;
    XnStockReach reachBuf[4];
    int32_t nReach = kCountSentinel;
    XN_CHECK_STATUS_EQ(XnStockQuery_Reach(model, &reach, reachBuf, 4, &nReach), XN_OK);
    XN_CHECK_EQ(nReach, 0);                // 空结果：条数 0（不是哨兵、不是失败）

    /* ── ⑧ 统计：与模型内部恒一致（体积随推进递减） ───────────────────── */
    XnStockModel stats;
    memset(&stats, 0, sizeof(stats));
    XN_CHECK_STATUS_EQ(XnStockModel_Stats(model, &stats), XN_BAD_PARAM);   // 未预置
    stats.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS(XnStockModel_Stats(model, &stats));
    XN_CHECK_TRUE(stats.removedVol > 0.0);   // 推进移除过材料
    XN_CHECK_TRUE(stats.residualVol > 0.0);
    XN_CHECK_TRUE(stats.residualVol < 10.0 * 20.0 * 30.0);

    /* ── ⑨ 已加工标记的**来源四态**（缺陷 ⑥ 的四组实测） ───────────────────
     * `XnMachinedState` 是**三态**：NO（未被切削）/ YES（已被切削）/ NA
     * （不可得：残料来源不携带该信息）。**只有权威来源（仿真权威 / 实测）
     * 携带该信息**：预测来源本就不带；**来源未指定**（NONE）则**根本不知道**
     * ⇒ 报 NO 那是**假断言**"没被切削过" ⇒ 正解是 `NA`。 */
    XnStockModel* modelPred = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelPred));
    XN_REQUIRE_TRUE(modelPred != nullptr);
    XN_CHECK_STATUS(XnStockModel_SetSource(modelPred, XN_STOCKSRC_PREDICTED));
    XnMachinedState stPred = XN_MACHINED_YES;
    XN_CHECK_STATUS(XnStockQuery_Machined(modelPred, 0.0, 0.0, &stPred));
    XN_CHECK_EQ(static_cast<long long>(stPred), static_cast<long long>(XN_MACHINED_NA));
    /* 预测来源连**写入口**都被拒（不得给它补标记＝伪造权威）。 */
    XN_CHECK_STATUS_EQ(XnStockModel_MarkMachinedColumn(modelPred, 0.0, 0.0),
                        XN_BAD_PARAM);
    /* 探针里的 `machined` 字段与列级入口**同一个答案**。 */
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelPred, 0.0, 0.0, &probe));
    XN_CHECK_EQ(static_cast<long long>(probe.machined),
                 static_cast<long long>(XN_MACHINED_NA));

    XnStockModel* modelSim = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelSim));
    XN_REQUIRE_TRUE(modelSim != nullptr);
    XN_CHECK_STATUS(XnStockModel_SetSource(modelSim, XN_STOCKSRC_SIMULATED));
    XN_CHECK_STATUS(XnStockModel_MarkMachinedColumn(modelSim, 0.0, 0.0));
    XnMachinedState stSim = XN_MACHINED_NO;
    XN_CHECK_STATUS(XnStockQuery_Machined(modelSim, 0.0, 0.0, &stSim));
    XN_CHECK_EQ(static_cast<long long>(stSim), static_cast<long long>(XN_MACHINED_YES));
    XN_CHECK_STATUS(XnStockQuery_Machined(modelSim, 0.25, 0.0, &stSim));
    XN_CHECK_EQ(static_cast<long long>(stSim), static_cast<long long>(XN_MACHINED_NO));

    XnStockModel* modelMeas = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelMeas));
    XN_REQUIRE_TRUE(modelMeas != nullptr);
    XN_CHECK_STATUS(XnStockModel_SetSource(modelMeas, XN_STOCKSRC_MEASURED));
    XN_CHECK_STATUS(XnStockModel_MarkMachinedColumn(modelMeas, 0.0, 0.0));
    XnMachinedState stMeas = XN_MACHINED_NO;
    XN_CHECK_STATUS(XnStockQuery_Machined(modelMeas, 0.0, 0.0, &stMeas));
    XN_CHECK_EQ(static_cast<long long>(stMeas), static_cast<long long>(XN_MACHINED_YES));
    XN_CHECK_STATUS(XnStockQuery_Machined(modelMeas, 0.25, 0.0, &stMeas));
    XN_CHECK_EQ(static_cast<long long>(stMeas), static_cast<long long>(XN_MACHINED_NO));

    /* ── ⑧ D-88：非有限浮点入参（NaN/±Inf）一律被拒，且**不污染残料模型** ───
     *
     * 背景（`23 篇` D-88 / D-64）：`NaN` 与任何值的比较**恒为 false** ⇒ `NaN`
     * 穿得过一切 `> tol` 判据 ⇒「**判据静默失效**」（不是"值不准"）。本组 7 处
     * 入口此前**不校验**浮点入参 ⇒ 最严重的一处是 `TrimColumn`：喂 `NaN` 返回
     * `XN_OK` 并把 `residualVol` / `removedVol` 写成 `nan` ⇒ **残料模型被永久
     * 污染** ⇒ 下游残料查询静默失真 ⇒ **漏料 ⇒ 过切**。
     *
     * 判据（**加强不是放松**）：① 非有限 ⇒ `XN_BAD_PARAM`（不夹 0、不换缺省）；
     * ② **失败路径不改写调用方出参**（哨兵 + `memcmp` 逐字节未变）；③ 合法值
     * 仍通过，且坏值调用**前后**的合法结果**逐位相同**。 */
    const double nanVal = NAN;
    const double pInfVal = INFINITY;
    const double nInfVal = -INFINITY;
    const double volSentinel = SentinelDouble();

    /* ⑧-1 **哨兵模型**：两个体量字段写成哨兵 ⇒ 喂非有限 `zFloor` 必须
     * **一个字节都不改**（这就是"残料模型被污染"的直接反证）。 */
    XnStockModel* modelSentinel = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelSentinel));
    XN_REQUIRE_TRUE(modelSentinel != nullptr);
    modelSentinel->residualVol = volSentinel;
    modelSentinel->removedVol = volSentinel;
    XN_CHECK_STATUS_EQ(XnStockModel_TrimColumn(modelSentinel, 0.0, 0.0, nanVal),
                        XN_BAD_PARAM);
    XN_CHECK_EQ(memcmp(&modelSentinel->residualVol, &volSentinel, sizeof(volSentinel)), 0);
    XN_CHECK_EQ(memcmp(&modelSentinel->removedVol, &volSentinel, sizeof(volSentinel)), 0);
    XN_CHECK_STATUS_EQ(XnStockModel_TrimColumn(modelSentinel, 0.0, 0.0, pInfVal),
                        XN_BAD_PARAM);
    XN_CHECK_EQ(memcmp(&modelSentinel->residualVol, &volSentinel, sizeof(volSentinel)), 0);
    XN_CHECK_EQ(memcmp(&modelSentinel->removedVol, &volSentinel, sizeof(volSentinel)), 0);
    XN_CHECK_STATUS_EQ(XnStockModel_TrimColumn(modelSentinel, 0.0, 0.0, nInfVal),
                        XN_BAD_PARAM);
    XN_CHECK_EQ(memcmp(&modelSentinel->residualVol, &volSentinel, sizeof(volSentinel)), 0);
    XN_CHECK_EQ(memcmp(&modelSentinel->removedVol, &volSentinel, sizeof(volSentinel)), 0);

    /* ⑧-2 **P0 专项**：真实模型上喂 `NaN` ⇒ 报参数非法且**体量账逐字节未变**；
     * 随后一次**合法**推进必须仍得正确值 ⇒ 证明模型**没被前一次调用污染**
     * （此前该列被写成 `NaN`/`Inf` ⇒ 一切合法推进恒被拒 ⇒ 残料不再更新）。 */
    XnStockModel* modelNan = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelNan));
    XN_REQUIRE_TRUE(modelNan != nullptr);
    const double volBefore = modelNan->residualVol;
    const double remBefore = modelNan->removedVol;
    XN_CHECK_STATUS_EQ(XnStockModel_TrimColumn(modelNan, 0.0, 0.0, nanVal), XN_BAD_PARAM);
    XN_CHECK_EQ(memcmp(&modelNan->residualVol, &volBefore, sizeof(volBefore)), 0);
    XN_CHECK_EQ(memcmp(&modelNan->removedVol, &remBefore, sizeof(remBefore)), 0);
    XN_CHECK_STATUS(XnStockModel_TrimColumn(modelNan, 0.0, 0.0, 20.0));
    XN_CHECK_NEAR(modelNan->residualVol, 5999.375, 1e-9,
                  "NaN 推进被拒后，合法推进的残料体积仍 = 干净模型基线");
    XN_CHECK_NEAR(modelNan->removedVol, 0.625, 1e-9,
                  "NaN 推进被拒后，合法推进的已去除体积仍 = 干净模型基线");
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelNan, 0.0, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 20.0, 1e-12, "该列柱顶没被写成 NaN（推进到 20mm）");
    XN_CHECK_NEAR(probe.floorZ, 20.0, 1e-12, "该列已加工基准面没被写成 NaN");

    /* ⑧-3 **合法值快照**：坏值调用**前后**必须**逐位相同**（下游未被带偏）。 */
    XnStockModel* modelLegal = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelLegal));
    XN_REQUIRE_TRUE(modelLegal != nullptr);
    XnStockProbe legBefore;
    memset(&legBefore, 0, sizeof(legBefore));
    legBefore.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelLegal, 0.25, 0.25, &legBefore));
    double thkBefore = 0.0;
    XN_CHECK_STATUS(XnStockQuery_Thickness(modelLegal, 0.25, 0.25, 25.0, &thkBefore));
    double topZBefore = 0.0;
    XN_CHECK_STATUS(XnStockQuery_TopZ(modelLegal, 0.25, 0.25, &topZBefore));

    /* ⑧-4 五个查询入口：非有限 ⇒ `XN_BAD_PARAM` 且**出参逐字节未改写**。 */
    {
        XnStockProbe p;
        memset(&p, 0x5A, sizeof(p));
        p.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        const XnStockProbe snap = p;
        XN_CHECK_STATUS_EQ(XnStockQuery_Probe(modelLegal, nanVal, 0.0, &p), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&p, &snap, sizeof(p)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Probe(modelLegal, 0.0, pInfVal, &p), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&p, &snap, sizeof(p)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Probe(modelLegal, 0.0, nInfVal, &p), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&p, &snap, sizeof(p)), 0);
    }
    {
        /* 越界枚举哨兵：**按位**写入（把 77 转成枚举类型**同样**越出
         * `XnMachinedState` 的值域 ⇒ 那是第二处 UB）；比对亦**按位**读
         * （直接读枚举对象本身即 UB：UBSan `load of value 77, which is not a
         * valid value for type 'XnMachinedState'`）。W66 / D-109 ③。 */
        const int32_t kOutOfRange = 77;         // 不在 XnMachinedState 值域内
        XnMachinedState st0 = XN_MACHINED_NO;
        memcpy(&st0, &kOutOfRange, sizeof(kOutOfRange));
        XnMachinedState snap = XN_MACHINED_NO;
        memcpy(&snap, &kOutOfRange, sizeof(kOutOfRange));
        XN_CHECK_STATUS_EQ(XnStockQuery_Machined(modelLegal, nanVal, 0.0, &st0),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&st0, &snap, sizeof(st0)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Machined(modelLegal, 0.0, pInfVal, &st0),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&st0, &snap, sizeof(st0)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Machined(modelLegal, 0.0, nInfVal, &st0),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&st0, &snap, sizeof(st0)), 0);
    }
    {
        double out = volSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_Thickness(modelLegal, nanVal, 0.0, 0.0, &out),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Thickness(modelLegal, 0.0, 0.0, nInfVal, &out),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Thickness(modelLegal, 0.0, pInfVal, 0.0, &out),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
    }
    {
        double out = volSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_TopZ(modelLegal, nanVal, 0.0, &out), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_TopZ(modelLegal, 0.0, pInfVal, &out), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_TopZ(modelLegal, 0.0, nInfVal, &out), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
    }
    {
        const XnVec3 pt = { 0.0, 0.0, 0.0 };
        const XnVec3 dirNan = { nanVal, 0.0, 0.0 };
        const XnVec3 dirPInf = { 0.0, 0.0, pInfVal };
        const XnVec3 ptNan = { 0.0, nanVal, 0.0 };
        double out = volSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_WallDist(modelLegal, &pt, &dirNan, &out),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_WallDist(modelLegal, &pt, &dirPInf, &out),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
        XN_CHECK_STATUS_EQ(XnStockQuery_WallDist(modelLegal, &ptNan, &dirNan, &out),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&out, &volSentinel, sizeof(out)), 0);
    }
    /* ⑧-5 `locateColumn` 的 **UB 依赖消除**：列级写入口走同一条下标换算路径，
     * 非有限坐标必须**显式**被拒（此前靠 `static_cast<int32_t>(NaN)` 的未定义
     * 行为**偶然**兜住）。 */
    XN_CHECK_STATUS_EQ(XnStockModel_MarkMachinedColumn(modelLegal, nanVal, 0.0),
                        XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStockModel_MarkMachinedColumn(modelLegal, 0.0, nInfVal),
                        XN_BAD_PARAM);

    /* ⑧-6 坏值调用**之后**，合法查询的结果与**之前逐位相同**。 */
    XnStockProbe legAfter;
    memset(&legAfter, 0, sizeof(legAfter));
    legAfter.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelLegal, 0.25, 0.25, &legAfter));
    double thkAfter = 0.0;
    XN_CHECK_STATUS(XnStockQuery_Thickness(modelLegal, 0.25, 0.25, 25.0, &thkAfter));
    double topZAfter = 0.0;
    XN_CHECK_STATUS(XnStockQuery_TopZ(modelLegal, 0.25, 0.25, &topZAfter));
    XN_CHECK_EQ(memcmp(&legAfter, &legBefore, sizeof(legAfter)), 0);
    XN_CHECK_EQ(memcmp(&thkAfter, &thkBefore, sizeof(thkAfter)), 0);
    XN_CHECK_EQ(memcmp(&topZAfter, &topZBefore, sizeof(topZAfter)), 0);
    /* 逐位不变 ≠ 恒为 0：合法值本身仍是对的。 */
    XN_CHECK_NEAR(legAfter.topZ, 30.0, 1e-12, "未加工列的柱顶仍 = 毛坯顶面");
    XN_CHECK_NEAR(thkAfter, 5.0, 1e-12, "自 z=25 向上量测仍 = 5mm");
    XN_CHECK_NEAR(topZAfter, 30.0, 1e-12, "柱顶高度仍 = 毛坯顶面");

    /* ── ⑱ W147 · 双底列（`{T, F, B}`）：角区残料在**模型层**可表达 ───────────
     *
     * 背景（W143′ 规格 + 负责人裁定）：单底列把**本地已加工基准面 F** 与
     * **该列自身切到的最低面 B** 压成一个量 ⇒ 角区列（工具没够到、自身从未被
     * 切，而邻域已加工到 20）的帽厚**恒 0** ⇒ **角区残料无处可存**。双底列把
     * 二者分开 ⇒ 角区列 `F = 20 ≠ B = 0` ⇒ 帽厚 `T − F` 是**真值**。
     *
     * 本段用**独立模型实例**（不动既有用例的模型状态 ⇒ **既有断言一条未改**）。
     * 场景（毛坯 10×20×30，`bbMin` = (−5,−10,0)，`cellXY` = 0.25）：
     *   列 (20,40)（x ∈ [0,0.25)、y ∈ [0,0.25)）⇒ 被切到 20mm（**邻域**）；
     *   列 (19,40)（x ∈ [−0.25,0)、y ∈ [0,0.25)）⇒ **角区列**：工具没够到，
     *     自身从未被切 ⇒ `T` 仍 = 毛坯顶 30、`F` = `B` = 毛坯底 0。
     */
    XnStockModel* modelCorner = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelCorner));
    XN_REQUIRE_TRUE(modelCorner != nullptr);
    XN_CHECK_STATUS(XnStockModel_SetSource(modelCorner, XN_STOCKSRC_MEASURED));

    /* 邻域被切到 20（`TrimColumn` ⇒ 该列 `T = F = B = 20`）。 */
    XN_CHECK_STATUS(XnStockModel_TrimColumn(modelCorner, 0.0, 0.0, 20.0));
    /* **角区列**：自身未被切 ⇒ `T` = 毛坯顶、`F` = `B` = 毛坯底 ⇒ 帽厚 = 毛坯全高
     * （**事实，不是缺陷**；调用方须先按 `machined` 过滤）。 */
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelCorner, -0.25, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 30.0, 1e-12, "角区列：自身未被切 ⇒ 残料总顶 = 毛坯顶");
    XN_CHECK_NEAR(probe.floorZ, 0.0, 1e-12, "角区列：未被写过 ⇒ 本地基准面 = 毛坯底");
    XN_CHECK_NEAR(probe.capThk, 30.0, 1e-12, "角区列：未被写过 ⇒ 帽厚 = 毛坯全高");

    /* **SetFloor：只抬高本地基准面 F** ⇒ 帽厚由 30 变 10（**角区残料有值了**），
     * 而**材料账与体积账一概不动**（它记的是"已加工到哪个面"，不是"切掉多少"）。 */
    const double volBeforeFloor = modelCorner->residualVol;
    const double remBeforeFloor = modelCorner->removedVol;
    XN_CHECK_STATUS(XnStockModel_SetFloor(modelCorner, -0.25, 0.0, 20.0));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelCorner, -0.25, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 30.0, 1e-12, "SetFloor **不改**残料总顶");
    XN_CHECK_NEAR(probe.floorZ, 20.0, 1e-12, "SetFloor 抬高**本地基准面 F**");
    XN_CHECK_NEAR(probe.capThk, 10.0, 1e-12, "角区列的帽厚 = T − F = 10（不再是恒 0）");
    XN_CHECK_EQ(probe.hasResidual, 1);
    XN_CHECK_NEAR(modelCorner->residualVol, volBeforeFloor, 1e-12,
                  "SetFloor **不改**残料体积（材料账不动）");
    XN_CHECK_NEAR(modelCorner->removedVol, remBeforeFloor, 1e-12,
                  "SetFloor **不改**已去除体积（材料账不动）");
    /* 写面**正交**：`machined` 标记也不动（该列从未被标记 ⇒ 仍是 NO）。 */
    XnMachinedState stFloor = XN_MACHINED_NA;
    XN_CHECK_STATUS(XnStockQuery_Machined(modelCorner, -0.25, 0.0, &stFloor));
    XN_CHECK_EQ(static_cast<long long>(stFloor), static_cast<long long>(XN_MACHINED_NO));
    /* 幂等：重复写同一个基准面不改结果。 */
    XN_CHECK_STATUS(XnStockModel_SetFloor(modelCorner, -0.25, 0.0, 20.0));
    XN_CHECK_NEAR(modelCorner->residualVol, volBeforeFloor, 1e-12,
                  "SetFloor 幂等 ⇒ 残料体积仍不变");

    /* **判别性（撤掉双底列 ⇒ 本断言转红）**：角区列的**合法深切**（`zFloor` 低于
     * F、但不低于 B）必须被**接受** ⇒ 守卫守的是 **B**（该列自身切到的最低面），
     * **不是** F（本地基准面）⇒ 否则角区列会被**永久楔死**（D-93 同族）。 */
    XN_CHECK_STATUS(XnStockModel_TrimColumn(modelCorner, -0.25, 0.0, 10.0));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelCorner, -0.25, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 10.0, 1e-12, "角区列可继续切深到 10（不被 F 误拒）");
    XN_CHECK_NEAR(probe.floorZ, 10.0, 1e-12, "切深 ⇒ 本地基准面随切深同步下移");
    XN_CHECK_NEAR(probe.capThk, 0.0, 0.0, "切到哪 ⇒ 帽厚归零（切过的列恒为 0）");
    XN_CHECK_EQ(probe.hasResidual, 1);       // 10 > 毛坯底 ⇒ 仍有残料
    /* 体积账：切深移除 (30 − 10) × 0.0625 = 1.25mm³。 */
    XN_CHECK_NEAR(modelCorner->residualVol, volBeforeFloor - 1.25, 1e-9,
                  "切深扣减材料账（SetFloor 不曾扣过）");
    XN_CHECK_NEAR(modelCorner->removedVol, remBeforeFloor + 1.25, 1e-9,
                  "切深累加已去除体积");

    /* **SetFloor 的守卫**：① 基准面只能升不能降；② 不得高于该列的材料顶（否则
     * 凭空造料）；③ 越界坐标 / 空模型 / 非有限入参一律拒 ⇒ **失败路径不改写
     * 模型**（模型与出参逐字节未变）。 */
    XN_CHECK_STATUS_EQ(XnStockModel_SetFloor(modelCorner, 0.0, 0.0, 10.0),
                        XN_BAD_PARAM);       // 低于该列当前 F = 20 ⇒ 拒（不得拉低）
    XN_CHECK_STATUS_EQ(XnStockModel_SetFloor(modelCorner, 0.0, 0.0, 25.0),
                        XN_BAD_PARAM);       // 高于该列材料顶 T = 20 ⇒ 拒（不造料）
    XN_CHECK_STATUS_EQ(XnStockModel_SetFloor(modelCorner, 100.0, 100.0, 10.0),
                        XN_BAD_PARAM);       // 列坐标越界 ⇒ 拒
    XN_CHECK_STATUS_EQ(XnStockModel_SetFloor(nullptr, 0.0, 0.0, 10.0),
                        XN_BAD_PARAM);       // 空模型 ⇒ 拒
    XN_CHECK_STATUS_EQ(XnStockModel_SetFloor(modelCorner, -0.25, 0.0, nanVal),
                        XN_BAD_PARAM);       // 非有限高度 ⇒ 拒（D-88 / D-102 ①）
    XN_CHECK_STATUS_EQ(XnStockModel_SetFloor(modelCorner, nanVal, 0.0, 10.0),
                        XN_BAD_PARAM);       // 非有限坐标 ⇒ 拒
    /* 坏值调用**之后**，模型与合法查询结果**逐位未变**（失败路径不改写出参）。 */
    XN_CHECK_NEAR(modelCorner->residualVol, volBeforeFloor - 1.25, 1e-9,
                  "SetFloor 的坏值调用未改写残料体积");
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(modelCorner, -0.25, 0.0, &probe));
    XN_CHECK_NEAR(probe.topZ, 10.0, 1e-12, "SetFloor 的坏值调用未改写残料总顶");
    XN_CHECK_NEAR(probe.floorZ, 10.0, 1e-12, "SetFloor 的坏值调用未改写本地基准面");
    XN_CHECK_NEAR(probe.capThk, 0.0, 0.0, "SetFloor 的坏值调用未改写帽厚");
    /* 幂等（写回同一个高度 ⇒ `XN_OK` 且无副作用）。 */
    XN_CHECK_STATUS(XnStockModel_SetFloor(modelCorner, -0.25, 0.0, 10.0));
    XN_CHECK_NEAR(modelCorner->residualVol, volBeforeFloor - 1.25, 1e-9,
                  "SetFloor 幂等 ⇒ 残料体积仍不变");

    /* ── ⑯ 派生壁（W141）：P5 取壁集 / P4 沿方向量壁距 ───────────────────────
     *
     * 背景（06 篇 §4.2）：残料模型是**单顶高度场**（每列只有 `topZ`/`floorZ`），
     * 表达不了"已加工面之上的余料"⇒ 纯高度场被否决（侧铣会把立柱当斜坡、切出
     * 带锥度的"假侧壁"）。本段落地**双表示**里"边界曲线"那半边的**可实现子集**：
     * **派生壁**——从**相邻列的台阶**导出的**轴对齐阶梯壁**（零新增存储、不依赖
     * XK、零维护：每次调用现算 ⇒ 模型更新路径一个字节不动）。
     *
     * 本用例的模型状态（由 ⑤ 的两次推进决定，其余列均未加工）：
     *   毛坯 10×20×30（`bbMin` = (−5,−10,0)、`bbMax` = (5,10,30)），`cellXY` = 0.25
     *   ⇒ nx = 40、ny = 80；列 (i,j) 覆盖 x ∈ [−5+0.25i, −5+0.25(i+1))、
     *     y ∈ [−10+0.25j, −10+0.25(j+1))。
     *   列 (20,40)（x ∈ [0,0.25)、y ∈ [0,0.25)）⇒ 推进到 20mm ⇒ 顶面 20；
     *   列 (21,40)（x ∈ [0.25,0.5)）⇒ 推进到 0mm ⇒ 顶面 0；
     *   其余 3198 列 ⇒ 顶面 30（未加工）。
     * ⇒ 派生壁 = 两个被推进列各自的 4 个邻列台阶 ⇒ **7 张壁**（每张 4 个角点）。
     */
    XnStockBoundary bnd;
    memset(&bnd, 0, sizeof(bnd));
    XN_CHECK_STATUS(XnStockQuery_Boundary(model, &bnd));
    XN_CHECK_TRUE(bnd.nContour > 0);            // 有台阶 ⇒ 壁集**非空**
    XN_CHECK_EQ(bnd.nContour, 7);                // 两个被推进列的邻列台阶共 7 张
    XN_CHECK_EQ(bnd.nPt, 28);                    // 每张壁 4 个角点
    XN_CHECK_TRUE(bnd.pt != nullptr);
    XN_CHECK_TRUE(bnd.start != nullptr);
    /* ⚠ **实现缺失时（视图为空）下面的点/下标访问不得解空指针** ⇒ 用哨兵数组兜底，
     *   让断言**转红**而不是让整个测试进程**崩掉**（判别性实验的硬要求：
     *   "撤掉实现 ⇒ 新断言转红"必须**看得见**，不能被段错误截断）。 */
    static const XnVec3 kNoWallPt[4] = { { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 },
                                         { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 } };
    static const int32_t kNoWallStart[2] = { -1, -1 };
    const XnVec3* ptRead = (bnd.pt != nullptr) ? bnd.pt : kNoWallPt;
    const int32_t* startRead = (bnd.start != nullptr) ? bnd.start : kNoWallStart;
    XN_CHECK_EQ(startRead[0], 0);                   // 首条壁的起点下标
    XN_CHECK_EQ(startRead[1], 4);                   // 次条壁的起点下标（每条 4 点）
    /* 第一张壁（索引升序 ⇒ 先遇 (i=20,j=40) 与 (19,40) 之间的 **X 法向壁**）：
     * 平面 x = −5 + 20×0.25 = 0，带在 y ∈ [0, 0.25]，高度区间 [20, 30]
     * （邻列顶面 20 vs 30）⇒ 四个角点按下沿两点 + 上沿两点排列。 */
    XN_CHECK_NEAR(ptRead[0].x, 0.0, 1e-12, "第一张壁的平面 x = 0");
    XN_CHECK_NEAR(ptRead[0].y, 0.0, 1e-12, "第一张壁的下沿起点 y = 0");
    XN_CHECK_NEAR(ptRead[0].z, 20.0, 1e-12, "第一张壁的下沿高度 = 20mm");
    XN_CHECK_NEAR(ptRead[1].y, 0.25, 1e-12, "第一张壁的下沿终点 y = 0.25");
    XN_CHECK_NEAR(ptRead[1].z, 20.0, 1e-12, "第一张壁的下沿终点同高");
    XN_CHECK_NEAR(ptRead[2].z, 30.0, 1e-12, "第一张壁的上沿高度 = 30mm");
    XN_CHECK_NEAR(ptRead[3].y, 0.0, 1e-12, "第一张壁的上沿回到起点 y");

    /* **P4：壁距**——① 贴在壁上的点 ⇒ ≈0；② 远离壁的点 ⇒ **正**距离；
     * ③ 方向上无壁 ⇒ 0（公共头契约明写）。 */
    const XnVec3 dirPosX = { 1.0, 0.0, 0.0 };
    const XnVec3 dirNegX = { -1.0, 0.0, 0.0 };
    double wallDist = -1.0;
    /* 壁面 x = 0.25（列 (20,40) 顶 20 ↔ 列 (21,40) 顶 0 ⇒ 高度区间 [0,20]），
     * 带在 y ∈ [0, 0.25] ⇒ 点 (0.25, 0.125, 10) **正贴在壁面上**。 */
    const XnVec3 onWall = { 0.25, 0.125, 10.0 };
    XN_CHECK_STATUS(XnStockQuery_WallDist(model, &onWall, &dirPosX, &wallDist));
    XN_CHECK_NEAR(wallDist, 0.0, 1e-12, "起点贴在壁面上 ⇒ 壁距 = 0");
    /* 远离壁的点 x = 2.0（列 (28,40)，顶 30）⇒ 沿 −X 方向的**第一个**壁在
     * x = 0.5（列 (21,40) 顶 0 ↔ 列 (22,40) 顶 30 ⇒ 高度区间 [0,30] 覆盖 z=10）
     * ⇒ 距离 = 2.0 − 0.5 = 1.5mm（**正**）。 */
    const XnVec3 farFromWall = { 2.0, 0.125, 10.0 };
    XN_CHECK_STATUS(XnStockQuery_WallDist(model, &farFromWall, &dirNegX, &wallDist));
    XN_CHECK_TRUE(wallDist > 0.0);              // 远离壁 ⇒ 正距离
    XN_CHECK_NEAR(wallDist, 1.5, 1e-12, "沿 −X 到第一张壁的距离 = 1.5mm");
    /* 同一地点、**反方向**：该方向上没有任何壁 ⇒ 0（契约明写"方向上无壁面时为 0"）。 */
    XN_CHECK_STATUS(XnStockQuery_WallDist(model, &farFromWall, &dirPosX, &wallDist));
    XN_CHECK_NEAR(wallDist, 0.0, 0.0, "方向上无壁面 ⇒ 壁距 = 0（不是失败）");

    /* **确定性**：同一模型两次取壁集**逐字节相同**。
     * ⚠️ 借用视图指向**同一块暂存区** ⇒ **必须先深拷贝**再重取，否则比的是自己。
     * ⚠️ 拷贝长度取自视图自身的计数 ⇒ 实现缺失（计数为 0）时**不拷**（不得把
     *   空指针交给 `memcpy`）。 */
    const std::size_t nPtBytes = sizeof(XnVec3) * static_cast<std::size_t>(bnd.nPt);
    const std::size_t nStartBytes = sizeof(int32_t) * static_cast<std::size_t>(bnd.nContour);
    XnVec3 ptSnap[32];
    int32_t startSnap[32];
    memset(ptSnap, 0, sizeof(ptSnap));
    memset(startSnap, 0, sizeof(startSnap));
    if (bnd.pt != nullptr && bnd.nPt > 0) {
        memcpy(ptSnap, bnd.pt, nPtBytes);
    }
    if (bnd.start != nullptr && bnd.nContour > 0) {
        memcpy(startSnap, bnd.start, nStartBytes);
    }
    XnStockBoundary bnd2;
    memset(&bnd2, 0, sizeof(bnd2));
    XN_CHECK_STATUS(XnStockQuery_Boundary(model, &bnd2));
    XN_CHECK_EQ(bnd2.nContour, bnd.nContour);
    XN_CHECK_EQ(bnd2.nPt, bnd.nPt);
    if (bnd2.pt != nullptr && bnd.nPt > 0) {
        XN_CHECK_EQ(memcmp(bnd2.pt, ptSnap, nPtBytes), 0);
    }
    if (bnd2.start != nullptr && bnd.nContour > 0) {
        XN_CHECK_EQ(memcmp(bnd2.start, startSnap, nStartBytes), 0);
    }

    /* **"没有壁"是正常结果**：未推进过的模型（`modelLegal`，全列等高）⇒ 空壁集，
     * 返回 `XN_OK`（不是失败、不是"缺实现"）。 */
    XnStockBoundary bndEmpty;
    memset(&bndEmpty, 0, sizeof(bndEmpty));
    XN_CHECK_STATUS(XnStockQuery_Boundary(modelLegal, &bndEmpty));
    XN_CHECK_EQ(bndEmpty.nContour, 0);           // 无台阶 ⇒ 无壁（正常结果）
    XN_CHECK_EQ(bndEmpty.nPt, 0);

    /* **包围盒守卫**：`model->bbMin` 是**公共头里的可写字段** ⇒ 调用方**能**在
     * 模型建出后把它改成 `NaN`/`±Inf`；本波的两个入口用它的 X/Y 做**网格线坐标**
     * 换算 ⇒ 非有限 ⇒ 派生壁几何恒为 `NaN` ⇒ 壁距恒为 `NaN`（**静默错数** ⇒
     * 下游按"无壁"处理 ⇒ 过切）⇒ 必须**只报错、绝不修正**，且失败时**出参逐字节
     * 未改写**（与 `Probe`/`TopZ`/`Thickness` 同一纪律，D-94 / 说明 ⑩）。 */
    {
        const XnVec3 saveBb = model->bbMin;
        model->bbMin.x = std::numeric_limits<double>::quiet_NaN();
        const double kDistSentinel = -7.5;
        double dBad = kDistSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_WallDist(model, &onWall, &dirPosX, &dBad),
                            XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&dBad, &kDistSentinel, sizeof(dBad)), 0);
        XnStockBoundary bndBad;
        memset(&bndBad, 0x5A, sizeof(bndBad));
        XnStockBoundary bndBadSnap;
        memset(&bndBadSnap, 0x5A, sizeof(bndBadSnap));
        XN_CHECK_STATUS_EQ(XnStockQuery_Boundary(model, &bndBad), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&bndBad, &bndBadSnap, sizeof(bndBad)), 0);
        model->bbMin = saveBb;
        /* 复原后**合法调用仍成功**（守卫不得把模型永久拒掉）。 */
        XN_CHECK_STATUS(XnStockQuery_WallDist(model, &onWall, &dirPosX, &wallDist));
        XN_CHECK_NEAR(wallDist, 0.0, 1e-12, "复原包围盒后贴壁点仍得 0");
    }
    XN_NOTE("派生壁（W141）：壁集与壁距由**相邻列的台阶**导出（零新增存储、"
            "不依赖 XK、零维护）⇒ 精度 **O(cellXY)**（0.25mm），**不是**精确曲面；"
            "⚠️ **零消费者**（仓内无生产调用方 ⇒ 为未来铺路，非已交付）。");

    /* ── ⑰ 自由空间半径下界（`minPocketR`）：**逐位**钉死（W223）────────────────
     *
     * 背景（W223）：`src/Setup/StockQuery.cpp` 的 `freeRadiusLowerBound`（残料模型
     * 的"最小口袋半径"下界）被重写——**"界判外提"**：① **出界步 `sOut`（射线第几步
     * 出模型）在进循环前一次算完**（它只取决于方向与起点，与列高无关）⇒ 循环内
     * **不再每步重判界**；② **列下标按常量步长推进** ⇒ 循环内**不再有乘法、不再
     * 逐步重算下标**。**算法工作量不变**（同 8 条射线、同 `kMaxRaySteps` 步上限）、
     * **对外数值必须逐位不变** ⇒ 本段把结果**钉成位型**。
     *
     * **为什么钉位型而不是容差**：`XN_CHECK_NEAR` 的容差会让"差一个 ULP"的语义
     * 漂移**蒙混过关** ⇒ 这里用 `memcpy` 取 double 的**位型**逐条比对 ⇒ **任何
     * 语义漂移都判红**。四条**语义不同**的收口路径各钉一条：
     *   ① **平坦高度场**（无更高邻列）⇒ 答案**只由模型边界决定**（命中收口不触发）；
     *   ② **模型边界列**（射线第 1 步即出界）⇒ 出界收口 `sOut·cellXY`；
     *   ③ **命中在第 1 步**（邻列恰好更高）⇒ `(1 − 0.5)·cellXY`；
     *   ④ **命中在第 2 步**（3×3 邻域被削平到与本列等高）⇒ `(2 − 0.5)·cellXY`。
     *
     * 数值推导（毛坯 10×20×30 ⇒ nx = 40、ny = 80、`cellXY` = 0.25、
     * `bbMin` = (−5,−10,0)）：列 (i,j) 的 8 条射线的**出界步**分别是
     * `nx−i` / `i+1` / `ny−j` / `j+1`（对角线取两轴较小者）：
     *   ① 列 (20,40)：出界步 = 20 / 21 / 40 / 41 ⇒ 最小 20 ⇒ `20×0.25` = **5.0**；
     *   ② 列 (20,0)：−Y 方向第 1 步即出界 ⇒ `1×0.25` = **0.25**；
     *   ③ 列 (20,40) 推进到 20（邻列仍 30）⇒ 8 个方向**第 1 步命中** ⇒
     *      `0.5×0.25` = **0.125**（位型 `0x3FC0000000000000` = 1.0×2⁻³）；
     *   ④ 再把它的 8 个邻列也推进到 20 ⇒ 第 1 步不再命中、**第 2 步命中** ⇒
     *      `1.5×0.25` = **0.375**。
     *
     * **分配足迹钉死（W223 的"零新增存储"是可回归判据）**：残料模型建出后的
     * **Arena 分配次数**（每模型 **2 笔**：模型本体 + 列数组）与**每列字节数**
     * 用**两个尺寸的模型之差**钉（机器无关、不依赖实现私有结构体的大小）⇒
     * 若日后有人给自由半径加缓存/表（代价 ＝ 每列 +8 B ⇒ 约 +2.9 MB），本段
     * **立即判红**。
     */
    {
        /* 取 double 的**位型**（逐位比较用；不是数值近似）。 */
        const auto bitsOf = [](double v) -> int64_t {
            int64_t b = 0;
            memcpy(&b, &v, sizeof(b));
            return b;
        };
        /* 列 (i,j) 的**列心**坐标（`bbMin` = (−5,−10,0)、`cellXY` = 0.25）。 */
        const auto colCenter = [](int32_t ci, int32_t cj, double* cx, double* cy) {
            *cx = -5.0 + 0.25 * (static_cast<double>(ci) + 0.5);
            *cy = -10.0 + 0.25 * (static_cast<double>(cj) + 0.5);
        };
        XnArena* arenaR = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arenaR, nullptr));
        const int64_t cnt0 = XnArena_Count(arenaR);
        XnStockModel* modelR = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arenaR, &modelR));
        /* 分配次数：模型本体 1 笔 + 列数组 1 笔 ⇒ **2 笔**（W223 前后同款）。 */
        XN_CHECK_EQ(XnArena_Count(arenaR) - cnt0, 2);
        const int64_t bytesR = XnArena_Bytes(arenaR);

        /* **每列字节数**：用**另一个尺寸的模型**做差（**机器无关**、不依赖实现
         * 私有结构体的大小）——10×20 ⇒ 40×80 = 3200 列；20×40 ⇒ 80×160 = 12800 列；
         * 差额 9600 列 ⇒ 9600 × 32 B = **307200 B**（**每列 32 字节**）。 */
        XnStock stockBig = BaseStock();
        stockBig.size = XnVec3{ 20.0, 40.0, 30.0 };
        XnArena* arenaBig = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arenaBig, nullptr));
        XnStockModel* modelBig = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stockBig, arenaBig, &modelBig));
        XN_CHECK_EQ(XnArena_Count(arenaBig), 2);             // 两个模型 ⇒ 各 2 笔
        XN_CHECK_EQ(XnArena_Bytes(arenaBig) - bytesR, 307200);
        XnArena_Destroy(arenaBig);

        XnStockProbe pr;
        double px = 0.0;
        double py = 0.0;
        /* ① 平坦高度场 ⇒ 答案只由**模型边界**决定。 */
        colCenter(20, 40, &px, &py);
        memset(&pr, 0, sizeof(pr));
        pr.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        XN_CHECK_STATUS(XnStockQuery_Probe(modelR, px, py, &pr));
        XN_CHECK_EQ(bitsOf(pr.minPocketR), 0x4014000000000000LL);   // 5.0
        /* ② 模型边界列（−Y 方向第 1 步即出界）。 */
        colCenter(20, 0, &px, &py);
        memset(&pr, 0, sizeof(pr));
        pr.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        XN_CHECK_STATUS(XnStockQuery_Probe(modelR, px, py, &pr));
        XN_CHECK_EQ(bitsOf(pr.minPocketR), 0x3FD0000000000000LL);   // 0.25
        /* ③ 命中在**第 1 步**（邻列恰好更高）。 */
        colCenter(20, 40, &px, &py);
        XN_CHECK_STATUS(XnStockModel_TrimColumn(modelR, px, py, 20.0));
        memset(&pr, 0, sizeof(pr));
        pr.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        XN_CHECK_STATUS(XnStockQuery_Probe(modelR, px, py, &pr));
        XN_CHECK_EQ(bitsOf(pr.minPocketR), 0x3FC0000000000000LL);   // 0.125
        /* ④ 命中在**第 2 步**（8 个邻列也被削平到 20 ⇒ 第 1 步不再命中）。 */
        {
            static const int32_t kNb[8][2] = {
                { 19, 39 }, { 20, 39 }, { 21, 39 },
                { 19, 40 }, { 21, 40 },
                { 19, 41 }, { 20, 41 }, { 21, 41 }
            };
            for (int32_t k = 0; k < 8; ++k) {
                double nx2 = 0.0;
                double ny2 = 0.0;
                colCenter(kNb[k][0], kNb[k][1], &nx2, &ny2);
                XN_CHECK_STATUS(XnStockModel_TrimColumn(modelR, nx2, ny2, 20.0));
            }
        }
        memset(&pr, 0, sizeof(pr));
        pr.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        XN_CHECK_STATUS(XnStockQuery_Probe(modelR, px, py, &pr));
        XN_CHECK_EQ(bitsOf(pr.minPocketR), 0x3FD8000000000000LL);   // 0.375
        XnArena_Destroy(arenaR);
    }
    XN_NOTE("自由半径下界（W223）：射线扫描的**界判外提**（出界步在循环外一次算完"
            "＋ 列下标按常量步长推进）⇒ **算法工作量不变**、**对外数值逐位不变**"
            "（位型已钉）；**零新增存储**（分配次数与每列字节数已钉）。");

    /* ── ⑨ D-94：**第三类浮点入参**（浮点字段藏在**结构体指针**里）──────────────
     *
     * 背景（D-88 的审计方法论补一条，D-94 记）：前两轮审计覆盖了"标量入参"与
     * "结构体字段入参"两类，唯独漏了"**入参本身是结构体指针**、浮点字段藏在结构体
     * 里"这一类——按**入口签名**枚举必然漏掉它。本组据此审计了本文件涉及的全部
     * 结构体入参：`XnStockCornerQuery`（4 个 double）、`XnStockReachQuery`（3 个）、
     * `XnStockRegion`（盒域两角 6 个）、`XnStock`（毛坯 `size` 3 个）。
     *
     * 危害是「**判据静默失效**」而非"值不准"：`NaN` 与任何值的比较**恒为 false**
     * ⇒ `NaN` 穿得过一切区间/阈值判据 ⇒ ① `Corner` 的窗口判据
     * `tMin <= capThk <= tMax` **恒假** ⇒ 落在窗口内的**角区残料被静默漏判**
     * ⇒ 漏料 ⇒ **过切**；② `Reach` 的"按本刀重算可达性"**静默失真** ⇒
     * **清根资格判定错误**；③ `Region` 的盒域过滤 `cy < bbMin.y || cy > bbMax.y`
     * **恒假** ⇒ **区域外的列被计入统计**（静默答错）。
     *
     * 判据（**加强不是放松**）：① 非有限 ⇒ `XN_BAD_PARAM`（不夹 0、不换缺省、
     * 不静默忽略）；② **失败路径不改写调用方出参**（哨兵 + `memcmp` 逐字节未变）；
     * ③ 合法入参的返回值与出参**逐位不变**。 */
    XnStockCorner cbuf[2];
    XnStockCorner cbufSnap[2];
    int32_t cn = kCountSentinel;
    memset(cbufSnap, 0x5A, sizeof(cbufSnap));

    /* ⑨-1 `XnStockQuery_Corner`：`prevToolR` / `tMin` / `tMax` / `minPocketR`
     * 任一为 NaN/±Inf ⇒ `XN_BAD_PARAM`；`*n` 与 `buf` 逐字节未改写。
     * @note 循环内的断言用**带标签**的框架直调（而非宏）⇒ 失败报告能指明
     *       **是哪个字段、哪种坏值**。 */
    {
        static const char* const kCornerBadLabel[4][3] = {
            { "Corner.prevToolR=NaN", "Corner.prevToolR=+Inf", "Corner.prevToolR=-Inf" },
            { "Corner.tMin=NaN", "Corner.tMin=+Inf", "Corner.tMin=-Inf" },
            { "Corner.tMax=NaN", "Corner.tMax=+Inf", "Corner.tMax=-Inf" },
            { "Corner.minPocketR=NaN", "Corner.minPocketR=+Inf", "Corner.minPocketR=-Inf" }
        };
        for (int32_t fld = 0; fld < 4; ++fld) {
            for (int32_t vi = 0; vi < 3; ++vi) {
                const double bad = (vi == 0) ? nanVal : ((vi == 1) ? pInfVal : nInfVal);
                XnStockCornerQuery cq;
                memset(&cq, 0, sizeof(cq));
                cq.structSize = static_cast<int32_t>(sizeof(XnStockCornerQuery));
                cq.face = -1;
                cq.geomSet = XN_HANDLE_NULL;
                cq.prevToolR = 1.0;
                cq.tMin = 0.0;
                cq.tMax = 10.0;
                cq.minPocketR = 1.0;
                if (fld == 0) { cq.prevToolR = bad; }
                else if (fld == 1) { cq.tMin = bad; }
                else if (fld == 2) { cq.tMax = bad; }
                else { cq.minPocketR = bad; }
                memset(cbuf, 0x5A, sizeof(cbuf));
                cn = kCountSentinel;
                ::xntest::CheckStatus(XnStockQuery_Corner(model, &cq, cbuf, 2, &cn),
                                      kCornerBadLabel[fld][vi], XN_BAD_PARAM,
                                      __FILE__, __LINE__);
                ::xntest::CheckEq(cn, kCountSentinel, "n", "kCountSentinel", __FILE__, __LINE__);
                ::xntest::CheckEq(memcmp(cbuf, cbufSnap, sizeof(cbuf)), 0,
                                  "memcmp(cbuf, cbufSnap)", "0", __FILE__, __LINE__);
            }
        }
    }

    /* ⑨-2 `XnStockQuery_Reach`：`toolR` / `tMin` / `tMax` 任一为 NaN/±Inf ⇒
     * `XN_BAD_PARAM`；`*n` 与 `buf` 逐字节未改写。 */
    {
        static const char* const kReachBadLabel[3][3] = {
            { "Reach.toolR=NaN", "Reach.toolR=+Inf", "Reach.toolR=-Inf" },
            { "Reach.tMin=NaN", "Reach.tMin=+Inf", "Reach.tMin=-Inf" },
            { "Reach.tMax=NaN", "Reach.tMax=+Inf", "Reach.tMax=-Inf" }
        };
        XnStockReach rbuf[2];
        XnStockReach rbufSnap[2];
        memset(rbufSnap, 0x5A, sizeof(rbufSnap));
        for (int32_t fld = 0; fld < 3; ++fld) {
            for (int32_t vi = 0; vi < 3; ++vi) {
                const double bad = (vi == 0) ? nanVal : ((vi == 1) ? pInfVal : nInfVal);
                XnStockReachQuery rq;
                memset(&rq, 0, sizeof(rq));
                rq.structSize = static_cast<int32_t>(sizeof(XnStockReachQuery));
                rq.nUnreach = 0;
                rq.unreach = nullptr;
                rq.toolR = 1.0;
                rq.tMin = 0.0;
                rq.tMax = 10.0;
                if (fld == 0) { rq.toolR = bad; }
                else if (fld == 1) { rq.tMin = bad; }
                else { rq.tMax = bad; }
                memset(rbuf, 0x5A, sizeof(rbuf));
                int32_t rn = kCountSentinel;
                ::xntest::CheckStatus(XnStockQuery_Reach(model, &rq, rbuf, 2, &rn),
                                      kReachBadLabel[fld][vi], XN_BAD_PARAM,
                                      __FILE__, __LINE__);
                ::xntest::CheckEq(rn, kCountSentinel, "n", "kCountSentinel", __FILE__, __LINE__);
                ::xntest::CheckEq(memcmp(rbuf, rbufSnap, sizeof(rbuf)), 0,
                                  "memcmp(rbuf, rbufSnap)", "0", __FILE__, __LINE__);
            }
        }
    }

    /* ⑨-3 `XnStockQuery_Region`：盒域两角任一分量非有限 ⇒ `XN_BAD_PARAM`；
     * `*stat` 逐字节未改写（**校验置于任何落笔之前**）。 */
    {
        static const char* const kRegionBadLabel[6][3] = {
            { "Region.bbMin.x=NaN", "Region.bbMin.x=+Inf", "Region.bbMin.x=-Inf" },
            { "Region.bbMin.y=NaN", "Region.bbMin.y=+Inf", "Region.bbMin.y=-Inf" },
            { "Region.bbMin.z=NaN", "Region.bbMin.z=+Inf", "Region.bbMin.z=-Inf" },
            { "Region.bbMax.x=NaN", "Region.bbMax.x=+Inf", "Region.bbMax.x=-Inf" },
            { "Region.bbMax.y=NaN", "Region.bbMax.y=+Inf", "Region.bbMax.y=-Inf" },
            { "Region.bbMax.z=NaN", "Region.bbMax.z=+Inf", "Region.bbMax.z=-Inf" }
        };
        for (int32_t comp = 0; comp < 6; ++comp) {
            for (int32_t vi = 0; vi < 3; ++vi) {
                const double bad = (vi == 0) ? nanVal : ((vi == 1) ? pInfVal : nInfVal);
                XnStockRegion rg;
                memset(&rg, 0, sizeof(rg));
                rg.structSize = static_cast<int32_t>(sizeof(XnStockRegion));
                rg.face = -1;
                rg.geomSet = XN_HANDLE_NULL;
                rg.bbMin = XnVec3{ -1.0, -1.0, 0.0 };
                rg.bbMax = XnVec3{ 1.0, 1.0, 30.0 };
                if (comp == 0) { rg.bbMin.x = bad; }
                else if (comp == 1) { rg.bbMin.y = bad; }
                else if (comp == 2) { rg.bbMin.z = bad; }
                else if (comp == 3) { rg.bbMax.x = bad; }
                else if (comp == 4) { rg.bbMax.y = bad; }
                else { rg.bbMax.z = bad; }
                XnStockRegionStat rstat;
                memset(&rstat, 0x5A, sizeof(rstat));
                rstat.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
                const XnStockRegionStat rstatSnap = rstat;
                ::xntest::CheckStatus(XnStockQuery_Region(model, &rg, &rstat),
                                      kRegionBadLabel[comp][vi], XN_BAD_PARAM,
                                      __FILE__, __LINE__);
                ::xntest::CheckEq(memcmp(&rstat, &rstatSnap, sizeof(rstat)), 0,
                                  "memcmp(&rstat, &rstatSnap)", "0", __FILE__, __LINE__);
            }
        }
    }

    /* ⑨-4 `XnStockModel_Create`：毛坯 `size` 非有限 ⇒ **一律被拒**。
     * 分两种拦截点（**都要钉住**，免得哪天把 L4 那道防线当成"已覆盖"）：
     * ① `+Inf` 尺寸**穿过** L4 的 `XnStock_Validate`（`Inf > 0` 成立）⇒ 落到
     *    Setup 层的显式有限性判据 ⇒ `XN_BAD_PARAM`（此前会走到
     *    `static_cast<int64_t>(ceil(Inf))` 的**未定义行为**，靠 UB 偶然兜住）；
     * ② `NaN` / `-Inf` 尺寸被 **L4** 的 `XnStock_Validate`（`!(size > 0)`）拦下
     *    ⇒ `XN_PREP_FAULT`（**L4 的判据，不在本组路权内**）。 */
    {
        XnStock infStock = BaseStock();
        infStock.size.x = pInfVal;
        XnStockModel* mInf = nullptr;
        XN_CHECK_STATUS_EQ(XnStockModel_Create(fx.id, &infStock, arena, &mInf),
                            XN_BAD_PARAM);
        XN_CHECK_TRUE(mInf == nullptr);            // 失败路径不改写 `*out`
        XnStock ninfStock = BaseStock();
        ninfStock.size.z = nInfVal;
        XnStockModel* mNInf = nullptr;
        XN_CHECK_STATUS_EQ(XnStockModel_Create(fx.id, &ninfStock, arena, &mNInf),
                            XN_PREP_FAULT);
        XN_CHECK_TRUE(mNInf == nullptr);
        XnStock nanStock = BaseStock();
        nanStock.size.y = nanVal;
        XnStockModel* mNan = nullptr;
        XN_CHECK_STATUS_EQ(XnStockModel_Create(fx.id, &nanStock, arena, &mNan),
                            XN_PREP_FAULT);
        XN_CHECK_TRUE(mNan == nullptr);
    }

    /* ⑨-5 **对照**：同一类"不可用的窗口"，**有限**时（`tMin` 倒置）被窗口判据
     * 当场拒（`XN_BAD_PARAM`），**非有限**时（`NaN`）此前**穿过**判据
     * （`NaN > x` 恒假 ⇒ 判据被架空）⇒ 两者现在返回**同一个码**，不再区分
     * "坏窗口"与"好窗口"。 */
    {
        XnStockCornerQuery cq;
        memset(&cq, 0, sizeof(cq));
        cq.structSize = static_cast<int32_t>(sizeof(XnStockCornerQuery));
        cq.face = -1;
        cq.geomSet = XN_HANDLE_NULL;
        cq.prevToolR = 1.0;
        cq.tMin = 5.0;                            // 有限但倒置的窗口
        cq.tMax = 3.0;
        cq.minPocketR = 1.0;
        cn = kCountSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_Corner(model, &cq, cbuf, 2, &cn), XN_BAD_PARAM);
        XN_CHECK_EQ(cn, kCountSentinel);
        cq.tMin = nanVal;                         // 同一个坏窗口，但 `tMin` 非有限
        cn = kCountSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_Corner(model, &cq, cbuf, 2, &cn), XN_BAD_PARAM);
        XN_CHECK_EQ(cn, kCountSentinel);
    }

    /* ⑨-6 **合法入参逐位不变**：坏值调用**前后**，合法查询的返回值与出参
     * **逐位相同**（`memcmp` 逐字节）。 */
    {
        XnStockRegion rg;
        memset(&rg, 0, sizeof(rg));
        rg.structSize = static_cast<int32_t>(sizeof(XnStockRegion));
        rg.face = -1;
        rg.geomSet = XN_HANDLE_NULL;
        rg.bbMin = XnVec3{ -1.0, -1.0, 0.0 };
        rg.bbMax = XnVec3{ 1.0, 1.0, 30.0 };
        XnStockRegionStat before;
        memset(&before, 0, sizeof(before));
        before.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
        XN_CHECK_STATUS(XnStockQuery_Region(model, &rg, &before));
        XN_CHECK_EQ(before.nSampled, 64);         // 盒域过滤**确实**在起作用
        const XnStockRegionStat beforeSnap = before;

        /* 坏值调用（`NaN` 盒域）⇒ 拒收且**不改写**出参（与调用前逐字节相同）。 */
        XnStockRegion rgBad = rg;
        rgBad.bbMin.y = nanVal;
        XnStockRegionStat after;
        memset(&after, 0, sizeof(after));
        after.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
        const XnStockRegionStat afterSnap = after;   // 调用**前**的出参位型
        XN_CHECK_STATUS_EQ(XnStockQuery_Region(model, &rgBad, &after), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&after, &afterSnap, sizeof(after)), 0);

        /* 合法查询再跑一次 ⇒ 与坏值调用**之前**逐位相同。 */
        XnStockRegionStat again;
        memset(&again, 0, sizeof(again));
        again.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
        XN_CHECK_STATUS(XnStockQuery_Region(model, &rg, &again));
        XN_CHECK_EQ(memcmp(&again, &beforeSnap, sizeof(again)), 0);
        XN_CHECK_EQ(again.nSampled, 64);
        XN_CHECK_NEAR(again.residualVol, 117.5, 1e-9, "合法区域残料体积与基线相同");

        /* 合法 `Corner`（W-5 起为**真实实现**）⇒ **成功路径才写 `*n`**：
         * 本模型无被切削过的列 ⇒ 角区列集合为空 ⇒ `XN_OK` + `*n == 0`
         * （**"无角区是正常结果"**——公共头承诺的语义**兑现**）；
         * `Reach` **已是真实现**（rev11 / W272）⇒ **成功路径才写 `*n`**，
         * **坏值路径仍不改写**（见 ⑨-2）。 */
        XnStockCornerQuery cq;
        memset(&cq, 0, sizeof(cq));
        cq.structSize = static_cast<int32_t>(sizeof(XnStockCornerQuery));
        cq.face = -1;
        cq.geomSet = XN_HANDLE_NULL;
        cq.prevToolR = 1.0;
        cq.tMin = 0.0;
        cq.tMax = 10.0;
        cq.minPocketR = 1.0;
        cn = kCountSentinel;
        XN_CHECK_STATUS(XnStockQuery_Corner(model, &cq, cbuf, 2, &cn));
        XN_CHECK_EQ(cn, 0);
        /* `Reach`（空输入）⇒ `XN_OK` + `*n == 0`：**空结果即正常结果**。 */
        XnStockReachQuery rq;
        memset(&rq, 0, sizeof(rq));
        rq.structSize = static_cast<int32_t>(sizeof(XnStockReachQuery));
        rq.nUnreach = 0;
        rq.unreach = nullptr;
        rq.toolR = 1.0;
        rq.tMin = 0.0;
        rq.tMax = 10.0;
        XnStockReach rbufOk[2];
        int32_t rn = kCountSentinel;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(model, &rq, rbufOk, 2, &rn), XN_OK);
        XN_CHECK_EQ(rn, 0);
    }
    XN_NOTE("D-94 第三类浮点入参（结构体指针承载）已补齐：`Corner` 4 字段 × "
            "{NaN,±Inf}、`Reach` 3 字段 × {NaN,±Inf}、`Region` 盒域 6 分量 × "
            "{NaN,±Inf}、`Create` 毛坯 `size` 的 ±Inf ⇒ 一律 `XN_BAD_PARAM` 且"
            "出参逐字节未改写；合法入参逐位不变。");

    /* ── W73：IR 的 Move `kind` **越界值注入**（D-109 ③：读枚举判越界即 UB）──────
     * 防的回归：`XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ `mv->kind` 属
     *   **引擎外**的值（**不是**引擎自己写的合法枚举）⇒ 引擎读它时编译器假定
     *   取值**必在枚举域内** ⇒ 越界值**一读即 UB**（UBSan：`load of value 99,
     *   which is not a valid value for type 'XnMoveKind'`）⇒ "先读再判"的守卫
     *   **自身**成了缺陷。
     * **注入手法**：**先按合法 kind 入库**（`XnToolpath_Push` 自身也读 `kind`，
     *   见 `src/Motion/Toolpath.cpp` ——**不在本组路权内**），**再**对**已入库的**
     *   那条 Move **按位**改写 `kind`（`memcpy`，**不写 `= 99`**——把越界的整数
     *   转成枚举**本身就是第二处 UB**）⇒ 越界值**只被材料模块读到**。
     * **注入位置**：**末条** Move ⇒ 它的 `kind` 只被 `sSegmentLength` 与
     *   `sIsCutKind` 读到；又因越界值**不参与判读** ⇒ 判读主循环在该条上
     *   `continue` ⇒ 后续的工时链（`src/Sim/Time.cpp`，**不在本组路权内**）
     *   **看不到**这个越界值 ⇒ 读点被**隔离**在材料模块内。
     * **判据**：越界值 ⇒ **不崩** + 与"落到 `default` 分支"**逐位同结果**
     *   （越界值不参与判读 ⇒ 与合法的非切削 Move 等价 ⇒ 状态码与出参逐字节相同）。 */
    {
        XnTool tool;
        memset(&tool, 0, sizeof(tool));
        tool.number = 1;
        tool.kind = XN_TOOL_MILL;
        tool.geom = XN_GEOM_FLAT;
        tool.dia = 6.0;
        tool.fluteLen = 30.0;
        tool.fluteZ = 3.0;
        tool.shankDia = 6.0;
        tool.wearR = 0.0;

        /* 三条 Move：快移 → 切削 → 非切削（**末条** ⇒ 注入点）。 */
        XnMove m0;
        memset(&m0, 0, sizeof(m0));
        m0.structSize = static_cast<int32_t>(sizeof(XnMove));
        m0.kind = XN_MOVE_RAPID;
        m0.pt = XnVec3{ 0.0, 0.0, 28.0 };
        m0.axis = XnVec3{ 0.0, 0.0, 1.0 };      // IR 写入门要求**单位刀轴**
        XnMove m1;
        memset(&m1, 0, sizeof(m1));
        m1.structSize = static_cast<int32_t>(sizeof(XnMove));
        m1.kind = XN_MOVE_FEED;
        m1.pt = XnVec3{ 0.0, 0.0, 20.0 };
        m1.axis = XnVec3{ 0.0, 0.0, 1.0 };
        m1.feed = 1000.0;
        m1.rpm = 3000.0;
        XnMove m2;
        memset(&m2, 0, sizeof(m2));
        m2.structSize = static_cast<int32_t>(sizeof(XnMove));
        m2.kind = XN_MOVE_RAPID;           // 非切削 Move（基线）
        m2.pt = XnVec3{ 0.0, 0.0, 28.0 };
        m2.axis = XnVec3{ 0.0, 0.0, 1.0 };

        XnToolpath* tpBase = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBase));
        XN_CHECK_STATUS(XnToolpath_Push(tpBase, &m0));
        XN_CHECK_STATUS(XnToolpath_Push(tpBase, &m1));
        XN_CHECK_STATUS(XnToolpath_Push(tpBase, &m2));

        XnToolpath* tpBad = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBad));
        XN_CHECK_STATUS(XnToolpath_Push(tpBad, &m0));
        XN_CHECK_STATUS(XnToolpath_Push(tpBad, &m1));
        XN_CHECK_STATUS(XnToolpath_Push(tpBad, &m2));

        /* 对**已入库**的末条 Move 按位改写 `kind`（`XnToolpath` 是不透明类型 ⇒
         * 只能经 `XnToolpath_At` 的只读视图拿到存放地址；`const_cast` 是**故意的**
         * ——本用例要的就是"宿主把一条**畸形** IR 塞进引擎"这一场景）。 */
        const XnMove* stored = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tpBad, 2, &stored));
        XN_REQUIRE_TRUE(stored != nullptr);
        const int32_t bad = 99;                        // 越界值（不在枚举值域内）
        memcpy(&const_cast<XnMove*>(stored)->kind, &bad, sizeof(bad));   // **按位**注入
        /* 确认注入到位：**按位**读回（**不读枚举值**——那本身就是第二处 UB）。 */
        int32_t kindRaw = 0;
        memcpy(&kindRaw, &stored->kind, sizeof(kindRaw));
        XN_CHECK_EQ(kindRaw, 99);

        XnMaterialRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnMaterialRequest));
        req.opts = nullptr;                 // 全部默认
        req.tool = &tool;
        req.stock = model;

        XnMaterialStat stBase;
        memset(&stBase, 0, sizeof(stBase));
        stBase.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));
        req.tp = tpBase;
        const XnStatus stBaseRc = XnMaterial_Account(fx.id, &req, &stBase);

        XnMaterialStat stBad;
        memset(&stBad, 0, sizeof(stBad));
        stBad.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));
        req.tp = tpBad;
        const XnStatus stBadRc = XnMaterial_Account(fx.id, &req, &stBad);

        /* 基线必须**真的算出账**（否则"逐位相同"是空断言）⇒ 状态码与出参都被
         * 实际写满；越界值那一次必须与之**逐位相同**（越界 ⇒ 落到 `default`
         * 分支 ⇒ 不参与判读 ⇒ 与合法的非切削 Move 等价）。 */
        XN_CHECK_STATUS_EQ(stBaseRc, XN_OK);
        XN_CHECK_EQ(static_cast<long long>(stBadRc), static_cast<long long>(stBaseRc));
        XN_CHECK_EQ(memcmp(&stBad, &stBase, sizeof(stBad)), 0);
        XN_CHECK_EQ(stBase.nCutMoves, 1);   // 只有那条 FEED 参与判读
    }

    /* ── W90：宿主递入的**非有限浮点** ⇒ 显式拒绝 + 出参哨兵未改写 ────────────
     *
     * 防的回归（**两个 P0**）：
     *   ① **野指针写 ⇒ SIGSEGV**：`tool->dia = NaN` ⇒ 既有判据 `dia <= 0.0` 对
     *      NaN **恒假**（NaN 与任何值的比较恒为假）⇒ `radius = NaN` ⇒ 列下标
     *      换算得 NaN ⇒ `(int32_t)NaN` 是 **UB**（**不是**"取 0"）⇒ 野指针写
     *      （实测改前：`SEGV in sProbeColumn /src/Sim/Material.cpp:289`）。
     *   ② **刀具寿命被静默清零**：`maxVc = NaN` ⇒ `maxVc > 0.0` 恒假 ⇒ 寿命
     *      **不可估算** ⇒ `toolLifeValid` **1 → 0**、`toolLifePct`
     *      **0.92916666666650605 → 0** ⇒ **漏报**（D-98：漏报 = 过切）。
     *
     * 判据：非有限 ⇒ **`XN_BAD_PARAM`**（**既有判据与错误码一字不动**，D-102 ①：
     * 本批只**新增**有限性判据）⇒ 失败时**出参逐字节未改写**（哨兵 + `memcmp`）。
     * **不读 ⇒ 不判**：本层**不读**的浮点（`XnTool` 的其余 9 个 double、
     * `XnMove` 的刀轴 / 关节角、残料包围盒上界…）**不拒**（避免过度校验）。
     */
    {
        /* 合法刀具：额定参数齐备 ⇒ 寿命**可估算**（`toolLifeValid == 1`）。 */
        XnTool tool;
        memset(&tool, 0, sizeof(tool));
        tool.number = 1;
        tool.kind = XN_TOOL_MILL;
        tool.geom = XN_GEOM_FLAT;
        tool.dia = 6.0;
        tool.fluteLen = 30.0;
        tool.fluteZ = 3.0;
        tool.shankDia = 6.0;
        tool.wearR = 0.0;
        tool.maxVc = 120.0;        // m/min
        tool.maxFz = 0.1;          // mm/z
        tool.maxAe = 2.0;
        tool.maxAp = 5.0;

        const double kBad[3] = {
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(),
        };

        /* 合法刀路：快移 → 切削 → 快移（**只有中间那条参与判读**）。 */
        XnMove m0;
        memset(&m0, 0, sizeof(m0));
        m0.structSize = static_cast<int32_t>(sizeof(XnMove));
        m0.kind = XN_MOVE_RAPID;
        m0.pt = XnVec3{ 0.0, 0.0, 28.0 };
        m0.axis = XnVec3{ 0.0, 0.0, 1.0 };
        XnMove m1;
        memset(&m1, 0, sizeof(m1));
        m1.structSize = static_cast<int32_t>(sizeof(XnMove));
        m1.kind = XN_MOVE_FEED;
        m1.pt = XnVec3{ 0.0, 0.0, 20.0 };
        m1.axis = XnVec3{ 0.0, 0.0, 1.0 };
        m1.feed = 1000.0;
        m1.rpm = 3000.0;
        XnMove m2;
        memset(&m2, 0, sizeof(m2));
        m2.structSize = static_cast<int32_t>(sizeof(XnMove));
        m2.kind = XN_MOVE_RAPID;
        m2.pt = XnVec3{ 0.0, 0.0, 28.0 };
        m2.axis = XnVec3{ 0.0, 0.0, 1.0 };

        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        XN_CHECK_STATUS(XnToolpath_Push(tp, &m0));
        XN_CHECK_STATUS(XnToolpath_Push(tp, &m1));
        XN_CHECK_STATUS(XnToolpath_Push(tp, &m2));

        XnMaterialOpts opts;
        XN_CHECK_STATUS(XnMaterial_DefaultOpts(&opts));

        XnMaterialRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnMaterialRequest));
        req.tp = tp;
        req.tool = &tool;
        req.stock = model;
        req.opts = &opts;

        /* ── 合法基线：**真的算出账**（否则"逐位不变"是空断言）────────────────
         * `toolLifePct` 是 **FK 派生量** ⇒ 用**容差 1e-9**（D-93）；`toolLifeValid`
         * / `nCutMoves` 是**精确可表示量** ⇒ 用**位模式硬判据**（0 容差）。 */
        XnMaterialStat base;
        memset(&base, 0, sizeof(base));
        base.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));
        XN_CHECK_STATUS(XnMaterial_Account(fx.id, &req, &base));
        XN_CHECK_EQ(base.nCutMoves, 1);          // 只有那条 FEED 参与判读
        XN_CHECK_EQ(base.toolLifeValid, 1);      // 额定参数齐备 ⇒ 可估算（硬判据）
        XN_CHECK_TRUE(base.toolLifePct > 0.0);
        XN_CHECK_TRUE(base.cutVolume > 0.0);
        XN_CHECK_TRUE(base.cutTimeSec > 0.0);
        /* `%.17g` 是 double 的**往返精确**表示 ⇒ 两棵树的这一行**逐字节相同**
         * 即证"合法入参逐位不变"（跨树 diff 的比对基准）。 */
        XN_NOTE("W90 合法基线：toolLifeValid=%d toolLifePct=%.17g cutVolume=%.17g "
                "cutTimeSec=%.17g mrr=%.17g utilization=%.17g",
                base.toolLifeValid, base.toolLifePct, base.cutVolume,
                base.cutTimeSec, base.mrr, base.utilization);

        /* 哨兵出参：**失败必须逐字节不改写**。⚠️ `structSize` 须**合法**，否则
         * 拒绝的理由会变成"结构体尺寸不符"⇒ 断言失真（测的就不是有限性了）。 */
        XnMaterialStat sentinel;
        memset(&sentinel, 0xA5, sizeof(sentinel));
        sentinel.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));

        /* 跑一次"坏值"请求 ⇒ 必须 `XN_BAD_PARAM` 且**出参逐字节未改写**。 */
        auto expectReject = [&](const char* what) {
            XnMaterialStat out;
            memcpy(&out, &sentinel, sizeof(out));
            XN_CHECK_STATUS_EQ(XnMaterial_Account(fx.id, &req, &out), XN_BAD_PARAM);
            XN_CHECK_EQ(memcmp(&out, &sentinel, sizeof(out)), 0);
            XN_NOTE("W90 拒绝：%s ⇒ XN_BAD_PARAM 且出参逐字节未改写", what);
        };

        /* ① **寿命域**（`maxVc` / `maxFz` / `fluteZ`）：改前 ⇒ 寿命判据恒假 ⇒
         *    `toolLifeValid` 1 → 0、`toolLifePct` → 0（**静默清零**）。 */
        for (int32_t k = 0; k < 3; ++k) {
            const double saveVc = tool.maxVc;
            const double saveFz = tool.maxFz;
            const double saveZ = tool.fluteZ;
            tool.maxVc = kBad[k];
            expectReject("tool->maxVc 非有限");
            tool.maxVc = saveVc;
            tool.maxFz = kBad[k];
            expectReject("tool->maxFz 非有限");
            tool.maxFz = saveFz;
            tool.fluteZ = kBad[k];
            expectReject("tool->fluteZ 非有限");
            tool.fluteZ = saveZ;
        }

        /* ② **寿命系数**（`wearFactor` / `matFactor`）：改前 ⇒ 寿命消耗被算坏。 */
        for (int32_t k = 0; k < 3; ++k) {
            const double save = opts.wearFactor;
            opts.wearFactor = kBad[k];
            expectReject("opts->wearFactor 非有限");
            opts.wearFactor = save;
            opts.matFactor = kBad[k];
            expectReject("opts->matFactor 非有限");
            opts.matFactor = 1.0;
        }

        /* ③ **`stockTotal`**：改前 ⇒ `> 0.0` 恒假 ⇒ 静默退回"由残料模型推导"
         *    ⇒ **换一个值**（静默换缺省 ⇒ 掩盖问题）。 */
        for (int32_t k = 0; k < 3; ++k) {
            const double save = opts.stockTotal;
            opts.stockTotal = kBad[k];
            expectReject("opts->stockTotal 非有限");
            opts.stockTotal = save;
        }

        /* ④ **残料体量**（`residualVol` / `removedVol`）：**公共头里的可写字段**
         *    ⇒ 调用方能改成 `NaN` ⇒ 剩余量 / 利用率 / 毛坯总量失真。 */
        for (int32_t k = 0; k < 3; ++k) {
            const double saveRes = model->residualVol;
            const double saveRem = model->removedVol;
            model->residualVol = kBad[k];
            expectReject("stock->residualVol 非有限");
            model->residualVol = saveRes;
            model->removedVol = kBad[k];
            expectReject("stock->removedVol 非有限");
            model->removedVol = saveRem;
        }

        /* ⑤ **残料包围盒下界角**（`model->bbMin`，可写字段）：改前 ⇒ 列下标换算
         *    得 `NaN` ⇒ `(int32_t)NaN`（UB）⇒ 野指针写（`XnStockQuery_Info`
         *    **不复检**它 ⇒ 本层必须自行守卫）。 */
        {
            const XnVec3 save = model->bbMin;
            model->bbMin.x = std::numeric_limits<double>::quiet_NaN();
            expectReject("stock->bbMin.x 非有限");
            model->bbMin = save;
        }

        /* ⑥ **圆弧场**（`mv->center` / `mv->radius`）：**只在圆弧类 kind 上被读**
         *    ⇒ 不读 ⇒ 不判（`center` / `radius` 只在 ARC / HELIX 上被读）。 */
        {
            XnMove a;
            memset(&a, 0, sizeof(a));
            a.structSize = static_cast<int32_t>(sizeof(XnMove));
            a.kind = XN_MOVE_FEED;
            a.pt = XnVec3{ -5.0, 0.0, 20.0 };
            a.axis = XnVec3{ 0.0, 0.0, 1.0 };
            a.feed = 1000.0;
            a.rpm = 3000.0;
            XnMove b;
            memset(&b, 0, sizeof(b));
            b.structSize = static_cast<int32_t>(sizeof(XnMove));
            b.kind = XN_MOVE_ARC;
            b.pt = XnVec3{ 5.0, 0.0, 20.0 };
            b.axis = XnVec3{ 0.0, 0.0, 1.0 };
            b.feed = 1000.0;
            b.rpm = 3000.0;
            b.arcPlane = XN_ARC_XY;
            b.arcSense = XN_ARC_CCW;
            b.center = XnVec3{ 0.0, 0.0, 20.0 };
            b.radius = 5.0;
            XnToolpath* tpArc = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpArc));
            XN_CHECK_STATUS(XnToolpath_Push(tpArc, &a));
            XN_CHECK_STATUS(XnToolpath_Push(tpArc, &b));
            const XnMove* stored = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tpArc, 1, &stored));
            XN_REQUIRE_TRUE(stored != nullptr);
            const double bad = std::numeric_limits<double>::quiet_NaN();
            req.tp = tpArc;
            /* **按位**注入（`memcpy` 不做类型转换 ⇒ 不引入第二处 UB）。 */
            memcpy(&const_cast<XnMove*>(stored)->center.x, &bad, sizeof(bad));
            expectReject("mv->center.x 非有限（圆弧类）");
            memcpy(&const_cast<XnMove*>(stored)->center.x, &b.center.x, sizeof(bad));
            memcpy(&const_cast<XnMove*>(stored)->radius, &bad, sizeof(bad));
            expectReject("mv->radius 非有限（圆弧类）");
            req.tp = tp;
        }

        /* ⑦ **刀尖位置**（`mv->pt`）：改前 ⇒ `NaN` 直达列下标换算 ⇒ 野指针写
         *    ⇒ **SIGSEGV**（本批最重的一条）。 */
        {
            XnToolpath* tpBad = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBad));
            XN_CHECK_STATUS(XnToolpath_Push(tpBad, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(tpBad, &m1));
            const XnMove* stored = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tpBad, 1, &stored));
            XN_REQUIRE_TRUE(stored != nullptr);
            const double bad = std::numeric_limits<double>::quiet_NaN();
            memcpy(&const_cast<XnMove*>(stored)->pt.x, &bad, sizeof(bad));
            req.tp = tpBad;
            expectReject("mv->pt.x 非有限");
            req.tp = tp;
        }

        /* ⑧ **刀具几何域**（`dia` / `wearR`）：改前 ⇒ `radius = NaN` ⇒ 野指针
         *    写 ⇒ **SIGSEGV**（实测改前：`SEGV in sProbeColumn`）。 */
        for (int32_t k = 0; k < 3; ++k) {
            const double save = tool.dia;
            tool.dia = kBad[k];
            expectReject("tool->dia 非有限");
            tool.dia = save;
            tool.wearR = kBad[k];
            expectReject("tool->wearR 非有限");
            tool.wearR = 0.0;
        }

        /* ⑨ **另一入口**（`XnMaterial_AskAirRuns`）：失败**不写** `*n` 与 `buf`
         *    （`Material.h` 的两段式失败契约）。 */
        {
            const double save = tool.dia;
            tool.dia = std::numeric_limits<double>::quiet_NaN();
            int32_t nRuns = -12345;
            XnMaterialAirRun runBuf[4];
            memset(runBuf, 0x5A, sizeof(runBuf));
            XnMaterialAirRun runSnap[4];
            memcpy(runSnap, runBuf, sizeof(runBuf));
            XN_CHECK_STATUS_EQ(XnMaterial_AskAirRuns(fx.id, &req, runBuf, 4, &nRuns),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(nRuns, -12345);
            XN_CHECK_EQ(memcmp(runBuf, runSnap, sizeof(runBuf)), 0);
            tool.dia = save;
        }

        /* ⑩ **坏值调用前后，合法结果逐位相同**（守卫不得留下任何痕迹）。 */
        {
            XnMaterialStat again;
            memset(&again, 0, sizeof(again));
            again.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));
            XN_CHECK_STATUS(XnMaterial_Account(fx.id, &req, &again));
            XN_CHECK_EQ(memcmp(&again, &base, sizeof(again)), 0);
            XN_CHECK_EQ(again.toolLifeValid, 1);
            XN_CHECK_NEAR(again.toolLifePct, base.toolLifePct, 1e-9,
                          "FK 派生量用容差 1e-9（D-93）");
        }
    }

    /* 可达性判定的用例体（rev11 / W272）：`XnStockQuery_Reach` 由诚实桩改为真
     * 实现 ⇒ 空输入即空结果、窗口参与判定、保守带内判不可达。见
     * `RunStockReachCases` 的 @note（为何并入本用例而不另立 `XN_TEST`）。 */
    RunStockReachCases(fx.id);

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}

/// 可达性判定的**用例体**（`XnStockQuery_Reach`，rev11 / W272：由诚实桩改为真实现）。
///
/// @note **为什么不是独立的 `XN_TEST`**：测试框架要求每个 `XN_TEST` 都登记在
///       `tests/Framework/TestMain.cpp` 的声明清单里（缺登记 ⇒ `xn_tests` 直接
///       判红"清单与注册表不一致"）⇒ 而该文件**不在本组的路权内**（本组只改
///       `src/Setup/StockQuery.cpp` 与本文件）⇒ 故把新增用例**并入**已登记的
///       `ProcessStockModelRuntime`（本函数由它调用）⇒ **零登记改动、零越界**。
///
/// **测什么**（逐条对应公共头 `XN/Setup/StockQuery.h:541-560` 的 @note 与验收项）：
///   ① **空输入即空结果** ⇒ `XN_OK` + `*n == 0`（**不是**"永远失败"）。
///   ② **正常输入** ⇒ `XN_OK` + 条数正确 + 字段值**符合构造的几何**。
///   ③ **确定性**：同输入连调两次 ⇒ 输出**逐位相同**。
///   ④ **`cap` 不足** ⇒ `XN_OVERFLOW` + `*n` = **需求条数**（两段式）。
///   ⑤ **非有限浮点入参** ⇒ `XN_BAD_PARAM` + 出参**逐字节未改写**。
///   ⑥ **保守方向阳性对照**（两条）：⑥-1 **F 场 vs T 场**、⑥-2 **保守带**。
///   ⑦ **残料帽厚度窗口真被读**（`tMin`/`tMax`，`:230-232`）。
///   ⑧ 特征点在毛坯外 ⇒ 判**不可达**且**不越界**。
///   ⑨ **半径估计的偏置方向 + 亚格位置 + 负 `toolR`**（rev12 / W283）：
///      ⑨-1 无台阶命中场景 ⇒ `r_est` **不大于**真值（1.9 的刀 ⇒ **不可达**）；
///      ⑨-2 **特征点的亚格位置**计入估计（同列不同位置 ⇒ 判定不同）；
///      ⑨-3 **负 `toolR`** ⇒ `XN_BAD_PARAM` ＋ 出参**逐字节未改写**。
/// ⑩ **已知偏差：残余过切**（W293）：墙只存在于**别的行/列** ⇒ 射线扫不到 ⇒
///      `r_est` **大于**真值 ⇒ 判「可达」而实际不可达 ⇒ **过切方向**；本用例
///      钉**方向 + 量级区间**（不钉逐位读数 ⇒ 回退态仍绿）。
static void RunStockReachCases(int32_t partId)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

    /* 毛坯 4 × 4 × 30 ⇒ `cellXY` = 0.25、`nx = ny = 16`、`bbMin` = (−2,−2,0)、
     * `bbMax` = (2,2,30)；列 (i,j) 的列心 = `bbMin + (i+0.5)·cellXY`。 */
    XnStock stock = BaseStock();
    stock.size = XnVec3{ 4.0, 4.0, 30.0 };

    /* 取 double 的**位型**（D-93：精确值不许用容差蒙混过关）。 */
    const auto bitsOf = [](double v) -> int64_t {
        int64_t b = 0;
        memcpy(&b, &v, sizeof(b));
        return b;
    };
    /* 列下标 → 列心坐标（工件系 mm）。 */
    const auto colCenter = [](int32_t ci, int32_t cj, double* cx, double* cy) {
        *cx = -2.0 + 0.25 * (static_cast<double>(ci) + 0.5);
        *cy = -2.0 + 0.25 * (static_cast<double>(cj) + 0.5);
    };
    /* 把列下标矩形 `[i0,i1) × [j0,j1)` 切到 `zFloor`（列遍历**按索引升序**）。 */
    const auto cutRegion = [](XnStockModel* m, int32_t i0, int32_t i1,
                              int32_t j0, int32_t j1, double zFloor) -> bool {
        for (int32_t cj = j0; cj < j1; ++cj) {
            for (int32_t ci = i0; ci < i1; ++ci) {
                const double cx = -2.0 + 0.25 * (static_cast<double>(ci) + 0.5);
                const double cy = -2.0 + 0.25 * (static_cast<double>(cj) + 0.5);
                if (XnStockModel_TrimColumn(m, cx, cy, zFloor) != XN_OK) {
                    return false;
                }
            }
        }
        return true;
    };
    /* 造一条不可达特征记录（本入口**只用到位置代表点 `at`**）。 */
    const auto mkFeature = [](double x, double y) {
        XnUnreach f;
        memset(&f, 0, sizeof(f));
        f.kind = XN_UNREACH_INFILLET;
        f.elem = 0;
        f.size = 2.0;
        f.reqREff = 5.0;
        f.at = XnVec3{ x, y, 10.0 };
        f.tolEff = 0.01;
        return f;
    };
    /* 造一条可达性查询。 */
    const auto mkQuery = [](const XnUnreach* unreach, int32_t nUnreach,
                            double toolR, double tMin, double tMax) {
        XnStockReachQuery q;
        memset(&q, 0, sizeof(q));
        q.structSize = static_cast<int32_t>(sizeof(XnStockReachQuery));
        q.nUnreach = nUnreach;
        q.unreach = unreach;
        q.toolR = toolR;
        q.tMin = tMin;
        q.tMax = tMax;
        return q;
    };

    /* ── ① 空输入即空结果（公共头 `:539-543` 承诺的兑现） ──────────────────── */
    {
        XnStockModel* mPlain = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mPlain));
        XN_REQUIRE_TRUE(mPlain != nullptr);
        XnStockReach buf[2];
        int32_t n = -12345;
        XnStockReachQuery q = mkQuery(nullptr, 0, 1.0, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPlain, &q, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 0);                        // 空结果：**条数 0**，不是失败
        /* `nUnreach == 0`（`unreach` 非空）⇒ 同为**空结果**。 */
        XnUnreach feat0 = mkFeature(0.0, 0.0);
        XnStockReachQuery q2 = mkQuery(&feat0, 0, 1.0, 0.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPlain, &q2, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 0);
    }

    /* ── ② 正常输入：3 × 3mm 的凹槽（底面 z = 10），特征落在槽心 ──────────── */
    XnStockModel* mPocket = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mPocket));
    XN_REQUIRE_TRUE(mPocket != nullptr);
    XN_REQUIRE_TRUE(cutRegion(mPocket, 2, 14, 2, 14, 10.0));
    {
        double px = 0.0;
        double py = 0.0;
        colCenter(8, 8, &px, &py);               // 槽心列 (8,8) 的列心
        XnUnreach feat = mkFeature(px, py);
        XnStockReachQuery q = mkQuery(&feat, 1, 1.0, 0.0, 0.0);
        XnStockReach buf[2];
        int32_t n = -12345;
        memset(buf, 0x5A, sizeof(buf));         // 两块缓冲**同样预置**（未写槽位也可比）
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);                       // 写入条数 ＝ 输入条数
        XN_CHECK_EQ(buf[0].index, 0);            // 原样回填输入下标
        XN_CHECK_EQ(buf[0].reachable, 1);        // F 场台阶距离 1.375 ≥ toolR 1.0
        XN_CHECK_EQ(buf[0].hasResidual, 1);      // 列顶 10 > 毛坯底面 0 ⇒ 仍有余料
        XN_CHECK_EQ(bitsOf(buf[0].maxThk), bitsOf(0.0));    // 帽厚 = T − F = 0
        XN_CHECK_EQ(bitsOf(buf[0].minPocketR), bitsOf(1.375));
        /* 刀太大 ⇒ 进不去（`r_ub` = 1.625 < 2.0 ⇒ **确定**进不去）。 */
        XnStockReachQuery qBig = mkQuery(&feat, 1, 2.0, 0.0, 0.0);
        XnStockReach bufBig[2];
        int32_t nBig = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &qBig, bufBig, 2, &nBig), XN_OK);
        XN_CHECK_EQ(nBig, 1);
        XN_CHECK_EQ(bufBig[0].reachable, 0);

        /* ── ③ 确定性：同输入连调两次 ⇒ 输出**逐位相同** ─────────────────── */
        XnStockReach buf2[2];
        int32_t n2 = -12345;
        memset(buf2, 0x5A, sizeof(buf2));
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, buf2, 2, &n2), XN_OK);
        XN_CHECK_EQ(n2, 1);
        XN_CHECK_EQ(memcmp(buf, buf2, sizeof(buf)), 0);
    }

    /* ── ④ `cap` 不足 ⇒ `XN_OVERFLOW` + `*n` = **需求条数**（两段式） ──────── */
    {
        double px = 0.0;
        double py = 0.0;
        colCenter(8, 8, &px, &py);
        XnUnreach feats[3] = { mkFeature(px, py), mkFeature(px, py),
                               mkFeature(px, py) };
        XnStockReachQuery q = mkQuery(feats, 3, 1.0, 0.0, 0.0);
        XnStockReach buf[2];
        memset(buf, 0x5A, sizeof(buf));
        XnStockReach snap[2];
        memcpy(snap, buf, sizeof(buf));
        int32_t n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, buf, 2, &n), XN_OVERFLOW);
        XN_CHECK_EQ(n, 3);                        // **需求条数**（不是已写条数）
        XN_CHECK_EQ(memcmp(buf, snap, sizeof(buf)), 0);   // `buf` 不得被写
        /* 两段式的"只数不填"：`buf == NULL` + `cap == 0` ⇒ 同样给出需求数。 */
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, nullptr, 0, &n),
                           XN_OVERFLOW);
        XN_CHECK_EQ(n, 3);
    }

    /* ── ⑤ 非有限浮点入参 ⇒ `XN_BAD_PARAM` + 出参**逐字节未改写** ──────────── */
    {
        double px = 0.0;
        double py = 0.0;
        colCenter(8, 8, &px, &py);
        XnUnreach feat = mkFeature(px, py);
        XnStockReach buf[2];
        XnStockReach snap[2];
        memset(snap, 0x5A, sizeof(snap));
        memcpy(buf, snap, sizeof(buf));
        int32_t n = -12345;
        const double bad[3] = { NAN, INFINITY, -INFINITY };
        for (int32_t vi = 0; vi < 3; ++vi) {
            XnStockReachQuery q = mkQuery(&feat, 1, 1.0, 0.0, 0.0);
            q.toolR = bad[vi];                   // 刀半径非有限
            n = -12345;
            XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, buf, 2, &n),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(n, -12345);               // `*n` 未改写
            XN_CHECK_EQ(memcmp(buf, snap, sizeof(buf)), 0);   // `buf` 未改写
            q = mkQuery(&feat, 1, 1.0, 0.0, 0.0);
            q.tMin = bad[vi];                    // 窗口下界非有限
            n = -12345;
            XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, buf, 2, &n),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(n, -12345);
            XN_CHECK_EQ(memcmp(buf, snap, sizeof(buf)), 0);
            q = mkQuery(&feat, 1, 1.0, 0.0, 0.0);
            q.tMax = bad[vi];                    // 窗口上界非有限
            n = -12345;
            XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &q, buf, 2, &n),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(n, -12345);
            XN_CHECK_EQ(memcmp(buf, snap, sizeof(buf)), 0);
        }
    }

    /* ── ⑥-1 保守方向阳性对照（**F 场 vs T 场**）：角区残料帽 ────────────────
     *
     * 几何（4 × 4 × 30 毛坯，`cellXY` = 0.25）：把列 `[7,12) × [5,12)` 与
     * `[5,7) × [7,12)` 切到 z = 10 ⇒ **凹槽底面**；剩下的 (5,5)/(5,6)/(6,5)
     * 三列是**角区残料帽**（`SetFloor` 抬到 z = 10 ⇒ `T` = 30、`F` = 10 ⇒
     * 帽厚 20mm ⇒ 前一刀够不到的那块残料）。
     * 判据（**列心** (−0.625,−0.625)）：
     *   - **F 场台阶估计器**：帽列的 −X / −Y 方向第 1 步就是台阶（槽壁就在
     *     隔壁）⇒ `r_est` = (1 − 0.5)·0.25 = **0.125**；
     *   - **T 场**（出参 `minPocketR`）：帽列的邻居**都比它低或相等** ⇒ 找不到
     *     "更高"的邻居 ⇒ 估计被抬到**模型边界** = **1.5**。
     * ⇒ 半径 1.0 的刀：`r_est`（0.125）判**进不去**；若误用 `minPocketR`
     * （1.5）则会误判"进得去"⇒ **本条断言钉死"判据走 F 场"**（公共头
     * `:526-530`：`minPocketR` 走 T 场 ⇒ 帽会把自己的角藏起来）。 */
    {
        XnStockModel* mHat = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mHat));
        XN_REQUIRE_TRUE(mHat != nullptr);
        XN_REQUIRE_TRUE(cutRegion(mHat, 7, 12, 5, 12, 10.0));
        XN_REQUIRE_TRUE(cutRegion(mHat, 5, 7, 7, 12, 10.0));
        double hx = 0.0;
        double hy = 0.0;
        colCenter(5, 5, &hx, &hy);               // 角区帽列 (5,5) 的列心
        XN_CHECK_STATUS(XnStockModel_SetFloor(mHat, hx, hy, 10.0));
        XN_CHECK_STATUS(XnStockModel_SetFloor(mHat, hx + 0.25, hy, 10.0));
        XN_CHECK_STATUS(XnStockModel_SetFloor(mHat, hx, hy + 0.25, 10.0));
        XnUnreach feat = mkFeature(hx, hy);
        XnStockReachQuery q = mkQuery(&feat, 1, 1.0, 0.0, 0.0);
        XnStockReach buf[2];
        int32_t n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mHat, &q, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 0);        // 角区太窄 ⇒ 1.0 的刀进不去
        XN_CHECK_EQ(buf[0].hasResidual, 1);
        XN_CHECK_EQ(bitsOf(buf[0].maxThk), bitsOf(20.0));   // 帽厚 = 30 − 10
        /* 出参 `minPocketR` 仍报 **T 场**的值（1.5）⇒ 与判据用的 F 场值
         * （0.125）**不是同一个数** ⇒ 两者**不许混用**。 */
        XN_CHECK_EQ(bitsOf(buf[0].minPocketR), bitsOf(1.5));
        /* 0.1 的刀**进得去**（`r_est` = 0.125 ≥ 0.1 ⇒ 半径条件满足）。 */
        XnStockReachQuery qTiny = mkQuery(&feat, 1, 0.1, 0.0, 0.0);
        XnStockReach bufTiny[2];
        int32_t nTiny = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mHat, &qTiny, bufTiny, 2, &nTiny), XN_OK);
        XN_CHECK_EQ(nTiny, 1);
        XN_CHECK_EQ(bufTiny[0].reachable, 1);    // 0.1 ≤ r_est = 0.125 ⇒ 进得去
    }

    /* ── ⑥-2 保守方向阳性对照（**保守带**）：窄槽（0.5mm 宽） ──────────────────
     *
     * 几何：把列 `[4,12) × [7,9)` 切到 z = 10 ⇒ 一条 **0.5mm 宽**的窄槽
     * （两壁在 y = ±0.25）。特征点取**槽心** (0,0) ⇒ 落在列 (8,8)。
     * 数值（**rev12 / W283 订正**）：特征点在列 (8,8) 的**下缘**（`uY = 0`）
     * ⇒ 半径估计**自特征点起算** ⇒ +Y 方向的台阶（第 1 步，墙在 y = 0.25）
     * 距特征点 **0.25** ⇒ `r_est` = **0.25** —— 该点的**真实自由半径**也是
     * **0.25**（槽心到两壁）⇒ `r_est` **不大于**真值（此处恰好**相等**）。
     * 旧实现恒按**列心**量 ⇒ 给 0.125（**偏小半格**）⇒ **亚格位置被丢弃**。
     * ⇒ 保守带 = **[0.25, 0.5]**：半径 0.2 的刀**物理塞得进**（0.2 < 0.25）
     * ⇒ 判**可达**（"塞得进"必须仍判可达 ⇒ 修复**不是**一律判不可达）；
     * 半径 0.3 的刀**塞不进**（0.3 > 0.25）但落在**保守带内** ⇒ 判**不可达**
     * ⇒ **宁可漏清不可过切**。 */
    {
        XnStockModel* mSlot = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mSlot));
        XN_REQUIRE_TRUE(mSlot != nullptr);
        XN_REQUIRE_TRUE(cutRegion(mSlot, 4, 12, 7, 9, 10.0));
        XnUnreach feat = mkFeature(0.0, 0.0);    // 槽心
        XnStockReach buf[2];
        int32_t n = -12345;
        /* 带下（0.2 ≤ r_est = 0.25）⇒ 判**可达**（0.2 的刀确实塞得进去）。 */
        XnStockReachQuery q = mkQuery(&feat, 1, 0.2, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mSlot, &q, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 1);
        /* 带下（0.1 ≤ r_est = 0.25）⇒ 判**可达**（0.1 的刀确实塞得进去）。 */
        XnStockReachQuery qIn = mkQuery(&feat, 1, 0.1, 0.0, 0.0);
        XnStockReach bufIn[2];
        int32_t nIn = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mSlot, &qIn, bufIn, 2, &nIn), XN_OK);
        XN_CHECK_EQ(nIn, 1);
        XN_CHECK_EQ(bufIn[0].reachable, 1);
        /* **保守带内**（0.25 < 0.3 ≤ 0.5）⇒ 判**不可达**（真实半径 0.25 在带内
         * ⇒ 两个方向的充分条件都不成立 ⇒ 宁可漏清不可过切）。 */
        XnStockReachQuery qBand = mkQuery(&feat, 1, 0.3, 0.0, 0.0);
        XnStockReach bufBand[2];
        int32_t nBand = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mSlot, &qBand, bufBand, 2, &nBand), XN_OK);
        XN_CHECK_EQ(nBand, 1);
        XN_CHECK_EQ(bufBand[0].reachable, 0);
        /* 刀半径 0.5 ≥ `r_ub` = 0.5 ⇒ 落在带内 ⇒ **确定**进不去 ⇒ 不可达。 */
        XnStockReachQuery qOut = mkQuery(&feat, 1, 0.5, 0.0, 0.0);
        XnStockReach bufOut[2];
        int32_t nOut = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mSlot, &qOut, bufOut, 2, &nOut), XN_OK);
        XN_CHECK_EQ(nOut, 1);
        XN_CHECK_EQ(bufOut[0].reachable, 0);
        XN_CHECK_EQ(bitsOf(bufOut[0].minPocketR), bitsOf(0.125));
    }

    /* ── ⑦ 残料帽厚度窗口**真被读**（`tMin`/`tMax`，公共头 `:230-232`）──────
     *
     * 几何：3 × 3mm 凹槽（底面 z = 10），特征在槽心 ⇒ 该列**帽厚 = 0**
     * （被切过的列 `T = F`）⇒ 窗口决定它**是否参与**可达性判定。
     * 两条查询**只差窗口**（同一条特征、同一个刀 1.0、`r_est` = 1.375 ⇒
     * 半径条件**都满足**）⇒ 判定**翻转** ⇒ 证明 `tMin`/`tMax` 真被读。 */
    {
        double px = 0.0;
        double py = 0.0;
        colCenter(8, 8, &px, &py);
        XnUnreach feat = mkFeature(px, py);
        XnStockReach buf[2];
        int32_t n = -12345;
        /* 窗口 (−∞, 0.5]（`tMin = 0` 不限、`tMax = 0.5` 有效）⇒ 帽厚 0 在
         * 窗口内 ⇒ 参与判定 ⇒ `r_est` 1.375 ≥ 1.0 ⇒ **可达**。 */
        XnStockReachQuery qIn = mkQuery(&feat, 1, 1.0, 0.0, 0.5);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &qIn, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 1);
        /* 窗口 [0.5, ∞)（`tMin = 0.5` 有效、`tMax = 0` 不限）⇒ 帽厚 0 **不**
         * 在窗口内 ⇒ **不参与**判定 ⇒ **不可达**（`hasResidual`/`maxThk`
         * 仍按实际值回填）。 */
        XnStockReachQuery qOut = mkQuery(&feat, 1, 1.0, 0.5, 0.0);
        XnStockReach bufOut[2];
        int32_t nOut = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &qOut, bufOut, 2, &nOut),
                           XN_OK);
        XN_CHECK_EQ(nOut, 1);
        XN_CHECK_EQ(bufOut[0].reachable, 0);
        XN_CHECK_EQ(bufOut[0].hasResidual, 1);   // 仍按实际值回填
        XN_CHECK_EQ(bitsOf(bufOut[0].maxThk), bitsOf(0.0));
        /* 窗口**倒置**（两个界都有效且 `tMin > tMax`）⇒ `XN_BAD_PARAM`。 */
        XnStockReachQuery qBad = mkQuery(&feat, 1, 1.0, 5.0, 3.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &qBad, buf, 2, &n),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(n, -12345);
        /* `tMax = 0` ＝ **不限**（公共头 `:232`）⇒ `tMin = 5` + `tMax = 0`
         * **不是倒置** ⇒ 合法（窗口 = [5, ∞)）。 */
        XnStockReachQuery qOneSided = mkQuery(&feat, 1, 1.0, 5.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPocket, &qOneSided, buf, 2, &n),
                           XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 0);        // 帽厚 0 ∉ [5, ∞) ⇒ 不参与
    }

    /* ── ⑧ 特征点在毛坯外 ⇒ 判**不可达**且**不越界** ───────────────────────── */
    {
        XnStockModel* mPlain = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mPlain));
        XN_REQUIRE_TRUE(mPlain != nullptr);
        XnUnreach feat = mkFeature(100.0, 100.0);   // 毛坯之外
        XnStockReachQuery q = mkQuery(&feat, 1, 0.1, 0.0, 0.0);
        XnStockReach buf[2];
        int32_t n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mPlain, &q, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].index, 0);
        XN_CHECK_EQ(buf[0].reachable, 0);        // 保守：判不可达
        XN_CHECK_EQ(buf[0].hasResidual, 0);
        XN_CHECK_EQ(bitsOf(buf[0].maxThk), bitsOf(0.0));
        XN_CHECK_EQ(bitsOf(buf[0].minPocketR), bitsOf(0.0));
    }

    /* ── ⑨ W283：可达性半径估计的**偏置方向**（过切方向）＋ 亚格位置 ──────────
     *
     * **背景（独立验收组 W278 用自建探针实测）**：旧实现的半径估计**两个分支
     * 偏置方向相反**——**命中分支**取 `(hit−0.5)·cellXY`（**偏小**，安全）、
     * **无命中分支**取 `sOut·cellXY`（到最后一格外沿 ⇒ **偏大**，不安全）⇒ 在
     * **无台阶命中**的场景里 `r_est` **比真值大** ⇒ 把**物理塞不进的刀**判成
     * 进得去 ⇒ **过切方向**（本仓铁律：漏报 = 过切侧）；叠加**特征点的亚格位置
     * 被丢弃**（旧实现恒按**列心**量 ⇒ 误差可达 **1 格**）。
     *
     * **几何**（4 × 4 × 30 毛坯、`cellXY` = 0.25、`nx = ny = 16、`bbMin` =
     * (−2,−2,0)、`bbMax` = (2,2,30)）：把**整块切平**（16 × 16 列全部切到
     * z = 10）⇒ **F 场处处相同**（F = 10）⇒ **任何方向都无台阶命中** ⇒ 走的
     * 正是旧实现的**无命中分支**。特征点取列 (8,8) 的**列心** (0.125, 0.125)。
     *
     * **真值怎么算**（自建，不复用实现方的断言）：整块切平 ⇒ 该处**没有台阶**
     * ⇒ 唯一约束是**毛坯外边界**（毛坯占 x ∈ [−2, 2]、y ∈ [−2, 2]）⇒
     *   - 到 +X 边界的距离 = 2.0 − 0.125 = **1.875**；
     *   - 到 −X 边界的距离 = 0.125 − (−2.0) = 2.125；
     *   ⇒ **真实自由半径 = 1.875**（取小者）。
     * ⇒ 半径 **1.9** 的刀**物理塞不进**（1.9 > 1.875）⇒ **必须判不可达**；
     * 旧实现给 `r_est` = 2.0（无命中分支从**列左边界**起算 ⇒ 多算半格）⇒
     * 1.9 ≤ 2.0 ⇒ **误判可达** ⇒ 本组断言在**回退时必红**。 */
    {
        XnStockModel* mFlat = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mFlat));
        XN_REQUIRE_TRUE(mFlat != nullptr);
        for (int32_t cj = 0; cj < 16; ++cj) {     // 整块切平 ⇒ F 场均匀
            for (int32_t ci = 0; ci < 16; ++ci) {
                const double cx = -2.0 + 0.25 * (static_cast<double>(ci) + 0.5);
                const double cy = -2.0 + 0.25 * (static_cast<double>(cj) + 0.5);
                XN_CHECK_STATUS(XnStockModel_TrimColumn(mFlat, cx, cy, 10.0));
            }
        }
        double px = 0.0;
        double py = 0.0;
        colCenter(8, 8, &px, &py);               // 列 (8,8) 的列心 = (0.125, 0.125)
        XnUnreach feat = mkFeature(px, py);
        XnStockReach buf[2];
        int32_t n = -12345;
        /* **反例**：半径 1.9 的刀**塞不进**（真值 1.875）⇒ **必须判不可达**。 */
        XnStockReachQuery qTooBig = mkQuery(&feat, 1, 1.9, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qTooBig, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 0);        // 1.9 > 1.875 ⇒ 物理塞不进
        /* **正向对照**：半径 1.8 的刀**塞得进**（1.8 < 1.875）⇒ 仍判**可达**
         * ⇒ 钉死"修复**不是**一律判不可达"。 */
        XnStockReachQuery qFit = mkQuery(&feat, 1, 1.8, 0.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qFit, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 1);
        /* **钉住 `r_est` 本身**：判据是 `r_est ≥ toolR` ⇒ 用一对阈值把 `r_est`
         * 夹进 [1.875, 1.875+1ULP) ⇒ **恰好等于真值 1.875** ⇒ 由此证明
         * "`r_est` **不大于**真值"（旧实现给 2.0 ⇒ 这两条**都红**）。 */
        XnStockReachQuery qExact = mkQuery(&feat, 1, 1.875, 0.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qExact, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 1);        // ⇒ `r_est ≥ 1.875`
        XnStockReachQuery qJustOver =
            mkQuery(&feat, 1, nextafter(1.875, 2.0), 0.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qJustOver, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 0);        // ⇒ `r_est ≤ 1.875`（= 真值）

        /* ── ⑨-2 **特征点的亚格位置**必须计入半径估计 ────────────────────────
         *
         * 同一列 (8,8)、同一 F 场，只把特征点从**列心** (0.125) 挪到**格内
         * 右缘附近** `at.x = 0.2499` ⇒ 到 +X 边界的真实距离 = 2.0 − 0.2499 =
         * **1.7501**（比列心处小 **0.1249**）⇒ **真实自由半径 = 1.7501**。
         * 旧实现**丢弃亚格位置**（恒按列心量）⇒ `r_est` 仍给 2.0 ⇒ **超真值
         * 0.2499mm = 1 格** ⇒ 半径 1.76 的刀（**塞不进**）被**误判可达**。
         * 修复后 `r_est` 随特征点在格内的位置变化 ⇒ 1.76 ⇒ **不可达**。 */
        XnUnreach featSub = mkFeature(0.2499, py);
        XnStockReach bufS[2];
        int32_t nS = -12345;
        XnStockReachQuery qSub = mkQuery(&featSub, 1, 1.76, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qSub, bufS, 2, &nS), XN_OK);
        XN_CHECK_EQ(nS, 1);
        XN_CHECK_EQ(bufS[0].reachable, 0);       // 真值 1.7501 ⇒ 1.76 塞不进
        /* **正向对照**：半径 1.7 的刀**塞得进**（1.7 < 1.7501）⇒ 仍判可达。 */
        XnStockReachQuery qSubFit = mkQuery(&featSub, 1, 1.7, 0.0, 0.0);
        nS = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qSubFit, bufS, 2, &nS), XN_OK);
        XN_CHECK_EQ(nS, 1);
        XN_CHECK_EQ(bufS[0].reachable, 1);
        /* **对照**：同一把 1.76 的刀放在**列心**（真值 1.875）⇒ **塞得进**
         * ⇒ 判可达 ⇒ 证明判定**确实随特征点在格内的位置变化**（不是常量）。 */
        XnStockReachQuery qCenter = mkQuery(&feat, 1, 1.76, 0.0, 0.0);
        nS = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qCenter, bufS, 2, &nS), XN_OK);
        XN_CHECK_EQ(nS, 1);
        XN_CHECK_EQ(bufS[0].reachable, 1);

        /* ── ⑨-3 **负 `toolR`** ⇒ `XN_BAD_PARAM`（**加严项**，非回归契约）──────
         *
         * 负半径让判据 `r_est ≥ toolR` **恒真** ⇒ **恒判可达** ⇒ 把**进不去**的
         * 刀判成进得去 ⇒ **过切方向** ⇒ 本波**加严**：**只报错**（不夹 0、不换
         * 缺省），失败时 `*n` 与 `buf` **逐字节未改写**（哨兵比对）。 */
        XnStockReach bufNeg[2];
        XnStockReach snapNeg[2];
        memset(snapNeg, 0x5A, sizeof(snapNeg));
        memcpy(bufNeg, snapNeg, sizeof(bufNeg));
        int32_t nNeg = -12345;
        XnStockReachQuery qNeg = mkQuery(&feat, 1, -0.1, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mFlat, &qNeg, bufNeg, 2, &nNeg),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(nNeg, -12345);               // `*n` 未改写
        XN_CHECK_EQ(memcmp(bufNeg, snapNeg, sizeof(bufNeg)), 0);   // `buf` 未改写
    }

    /* ── ⑩ W293：**已知偏差**——半径估计的**残余过切**（墙只存在于别的行/列）───
     *
     * **现象（过切方向）**：半径估计只沿 **8 条射线**扫 **本列所在行/列（＋对角）**
     * 的 F 场台阶 ⇒ **只存在于别的行/列上的墙扫不到** ⇒ 该处 `r_est` **大于**
     * 真值 ⇒ **物理塞不进的刀被判成进得去**（漏报 = 过切侧，D-98）。
     *
     * **几何**（4 × 4 × 30 毛坯、`cellXY` = 0.25、`nx = ny = 16`、`bbMin` =
     * (−2,−2,0)、`bbMax` = (2,2,30)）：只把 **列 [11,13) × 行 [6,8)** 切到
     * z = 10 ⇒ 墙占 x ∈ [0.75,1.25)、y ∈ [−0.5,0)；特征点取 **列 (10,10) 的
     * 列心** (0.625, 0.625) —— 其所在行（j = 10）、所在列（i = 10）与两条对角
     * （i−j = 0 / i+j = 20）**都没有台阶** ⇒ 8 条射线**全部落空**。
     *
     * **真值（本用例自算，不复用实现方的断言）**：最近的墙 = 切块的角点
     * (0.75, 0) ⇒ 距离 = √(0.125² + 0.625²) = **0.63737743919909806**；
     * 毛坯边界距离 1.375 更远 ⇒ 真值取 **0.63737743919909806**。
     * **实测（W293 自建探针 `build/_lead/w293/probe_w293.cpp`，公共 API 二分）**：
     * 修复后 `r_est` = **1.375** ⇒ 偏差 **+0.737622561mm（+2.95 格）**；
     * 回退态（W283 修复前的实现）`r_est` = **1.5** ⇒ 偏差 **+0.862622561mm**
     * ⇒ ★ **该局限非 W283 引入**（回退态同样存在，且偏差**更大**）。
     *
     * **为什么现在接受**：① 该入口在仓内**零生产消费者**（清根族本身仍是几何桩）
     * ⇒ 今天没有任何 NC 程序依赖这个判定 ⇒ 不会真的切出去；② 该局限已在
     * `src/Setup/StockQuery.cpp` 文件头 ⑭ **如实登记**；③ 彻底修需全局
     * 「**网格线活跃度**」扫描（口径变更 ＋ 工作量）⇒ 列为 **0.4.0 候选**、
     * **不阻塞 0.3.0**；④ 本用例把它**钉成可见事实**（而不是伪装成正确行为）。
     *
     * **为什么它不是正确行为**：估计器只看**本行/本列/本对角** ⇒ 别的行/列上的
     * 墙**根本不在采样面里** ⇒ 这不是"精度不够"，而是**采样面缺失** ⇒ 保守性
     * 必须**逐分支过**（D-264 纪律⑧）：本分支的偏置方向是**偏大** ⇒ **过切侧**
     * ⇒ 与铁律「宁可漏清不可过切」相反 ⇒ 它是**待修缺陷**，不是安全余量。
     *
     * **断言口径（方向 ＋ 量级，不是逐位锁定）**：本用例钉的是**现象**，不是某个
     * 实现的逐位读数 ⇒ 偏差量用**区间**钉（[0.5, 1.0) mm ＝ [2, 4) 格）：
     *   - **下界 0.5mm**：不足 2 格就不是本局限（亚格噪声另有其因）；
     *   - **上界 1.0mm**：区间必须同时容纳**修复态实测 0.7376mm** 与**回退态
     *     实测 0.8626mm** ⇒ 否则本用例会退化成对实现逐位值的锁定（在回退态
     *     转红）⇒ **那正是本用例不要做的事**（钉"过切"这个性质，不钉实现细节）。
     * ⇒ ⚠️ 0.4.0 的全局扫描落地后 `r_est` 会**掉到真值附近** ⇒ 本用例届时
     * **应当转红**（那是"缺陷已修"的信号，不是回归）。
     */
    {
        XnStockModel* mOff = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mOff));
        XN_REQUIRE_TRUE(mOff != nullptr);
        /* 墙只切**列 [11,13) × 行 [6,8)**（特征点的行/列/对角上**没有台阶**）。 */
        XN_REQUIRE_TRUE(cutRegion(mOff, 11, 13, 6, 8, 10.0));
        double px = 0.0;
        double py = 0.0;
        colCenter(10, 10, &px, &py);        // 列 (10,10) 的列心 = (0.625, 0.625)
        /* 真值（本用例自算）：最近的墙 = 切块角点 (0.75, 0) ⇒ √(0.125²+0.625²)。 */
        const double truth = sqrt(0.125 * 0.125 + 0.625 * 0.625);
        XnUnreach feat = mkFeature(px, py);
        XnStockReach buf[2];
        int32_t n = -12345;
        /* ① **方向**：半径刚过真值的刀**塞不进**（真值 0.6374）⇒ 本应判不可达，
         *    而实现判**可达** ⇒ 偏差方向（**过切侧**）被钉住。 */
        XnStockReachQuery qJust = mkQuery(&feat, 1, truth + 0.01, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mOff, &qJust, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 1);    // ⇒ `r_est` ≥ 真值 + 0.01（**过切**）
        /* ② **量级下界**：偏差 ≥ 0.5mm（2 格）。 */
        XnStockReachQuery qLo = mkQuery(&feat, 1, truth + 0.5, 0.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mOff, &qLo, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 1);    // ⇒ `r_est` ≥ 真值 + 0.5
        /* ③ **量级上界**：偏差 < 1.0mm（4 格）。 */
        XnStockReachQuery qHi = mkQuery(&feat, 1, truth + 1.0, 0.0, 0.0);
        n = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mOff, &qHi, buf, 2, &n), XN_OK);
        XN_CHECK_EQ(n, 1);
        XN_CHECK_EQ(buf[0].reachable, 0);    // ⇒ `r_est` < 真值 + 1.0
        /* ④ **对照（鉴别力）**：同一面墙、同一把刀，只把墙挪到特征点**所在行**
         *    ⇒ 射线看得见 ⇒ `r_est` **恰等于**真值 0.125 ⇒ 证明 ① 的偏差来自
         *    「只扫本行/列」这条**采样面缺失**，而不是估计器整体不准。 */
        XnStockModel* mOn = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stock, arena, &mOn));
        XN_REQUIRE_TRUE(mOn != nullptr);
        XN_REQUIRE_TRUE(cutRegion(mOn, 11, 13, 10, 11, 10.0));
        const double truthOn = 0.125;         // 墙面 x = 0.75 ⇒ 0.75 − 0.625
        XnStockReach bufOn[2];
        int32_t nOn = -12345;
        XnStockReachQuery qOn = mkQuery(&feat, 1, truthOn, 0.0, 0.0);
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mOn, &qOn, bufOn, 2, &nOn), XN_OK);
        XN_CHECK_EQ(nOn, 1);
        XN_CHECK_EQ(bufOn[0].reachable, 1);  // ⇒ `r_est` ≥ 0.125
        XnStockReachQuery qOnOver =
            mkQuery(&feat, 1, nextafter(truthOn, 2.0), 0.0, 0.0);
        nOn = -12345;
        XN_CHECK_STATUS_EQ(XnStockQuery_Reach(mOn, &qOnOver, bufOn, 2, &nOn), XN_OK);
        XN_CHECK_EQ(nOn, 1);
        XN_CHECK_EQ(bufOn[0].reachable, 0);  // ⇒ `r_est` ≤ 0.125 ⇒ **恰等于**真值
        XN_NOTE("已知偏差（W293）：墙只存在于别的行/列时 `r_est` 比真值大"
                "（修复态 +0.7376mm / 回退态 +0.8626mm）⇒ 判「可达」而实际"
                "不可达 ⇒ **过切方向**；已登记于实现文件头 ⑭，彻底修（全局"
                "「网格线活跃度」扫描）列 0.4.0 候选。");
    }

    XnArena_Destroy(arena);
    XN_NOTE("可达性判定（rev11 / W272）：空输入即空结果；判据 = 残料帽厚窗口 ∧ "
            "（F 场台阶估计器 r_est ≥ toolR）⇒ 保守带内判**不可达**（宁可漏清"
            "不可过切）；出参 minPocketR 仍报 T 场值（与判据**不同源**）。");
}

// ── 毛坯自洽：荒谬毛坯在**导入期**被拦下（含 NaN） ────────────────────────
XN_TEST(Unit, ProcessStockValidate)
{
    /* 合法毛坯 ⇒ 通过。 */
    XnStock stock = BaseStock();
    XnPrepFault fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS(XnStock_Validate(&stock, &fault));
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_OK));

    /* 无毛坯（钣金/增材/线切割）⇒ 恒通过（没有包围盒可校验）。 */
    XnStock none = stock;
    none.type = XN_STOCK_NONE;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS(XnStock_Validate(&none, &fault));
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_OK));

    /* 负尺寸 ⇒ 拒绝（**不代为修正**）。 */
    XnStock neg = stock;
    neg.size.x = -1.0;
    fault = XN_PREPFAULT_OK;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&neg, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_STOCK_SMALL));

    /* 零尺寸（零体积）⇒ 拒绝。 */
    XnStock zero = stock;
    zero.size.z = 0.0;
    fault = XN_PREPFAULT_OK;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&zero, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_STOCK_SMALL));

    /* **NaN 尺寸必须被拦下**：判据写成 `!(x > 0.0)` 正是为此
     * （写成 `x <= 0.0` 会对 NaN 判假 ⇒ 荒谬输入被漏放）。 */
    XnStock nanStock = stock;
    nanStock.size.y = nan("");
    fault = XN_PREPFAULT_OK;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&nanStock, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_STOCK_SMALL));

    /* 实体/网格毛坯：尺寸由几何决定，本层只校验句柄在位。 */
    XnStock solid = stock;
    solid.type = XN_STOCK_SOLID;
    solid.solid = XN_HANDLE_NULL;
    fault = XN_PREPFAULT_OK;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&solid, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_NO_BODY));

    /* 空指针 ⇒ 参数非法（不动原因出参）。 */
    fault = XN_PREPFAULT_OK;
    XN_CHECK_STATUS_EQ(XnStock_Validate(nullptr, &fault), XN_BAD_PARAM);
    XN_CHECK_EQ(static_cast<long long>(fault), static_cast<long long>(XN_PREPFAULT_OK));

    /* 残料模型入口同样受毛坯自洽约束（导入期拦下，不让荒谬毛坯进残料层）。 */
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XnStockModel* model = nullptr;
    XN_CHECK_STATUS_EQ(XnStockModel_Create(fx.id, &neg, arena, &model), XN_PREP_FAULT);
    XN_CHECK_TRUE(model == nullptr);
    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}

// ── 跳过原因（D-42）：落库 ⇒ 工序属性上读得回来（**持久化路径**） ──────────
XN_TEST(Unit, ProcessSkipReason)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnProcessChain chain;
    XN_REQUIRE_TRUE(BuildChain(fx.id, &chain));
    XnHandle strat = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
    XnOperation op = BaseOperation(strat, chain.tool);
    XnHandle oph = kHandleSentinel;
    XN_CHECK_STATUS(XnOperation_Create(fx.id, chain.group, &op, &oph));

    /* 新建工序：未跳过。 */
    XnOperation view;
    memset(&view, 0, sizeof(view));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.skipReason, static_cast<long long>(XN_SKIP_NONE));

    /* 落库 ⇒ **工序属性上读得回来**（D-42 的持久化载体）。 */
    XN_CHECK_STATUS(XnWorkflow_SetSkip(oph, XN_SKIP_CONDITION, "W33 条件不成立"));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.skipReason, static_cast<long long>(XN_SKIP_CONDITION));

    /* 跳过**不丢参数**（参数是工艺资产）。 */
    XN_CHECK_EQ(view.strategy, strat);
    XN_CHECK_EQ(view.tool, chain.tool);

    /* 取消跳过 ⇒ 回到 NONE。 */
    XN_CHECK_STATUS(XnWorkflow_SetSkip(oph, XN_SKIP_NONE, nullptr));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.skipReason, static_cast<long long>(XN_SKIP_NONE));

    /* 抑制路径同样留痕（`XnWorkflow_SetEnabled` ⇒ `XN_SKIP_DISABLED`）。 */
    XN_CHECK_STATUS(XnWorkflow_SetEnabled(oph, 0));
    XN_CHECK_STATUS(XnOperation_Ask(oph, &view));
    XN_CHECK_EQ(view.enabled, 0);
    XN_CHECK_EQ(view.skipReason, static_cast<long long>(XN_SKIP_DISABLED));

    /* 悬空句柄 ⇒ 报错，且不改写工序属性。 */
    const XnHandle stale = oph ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnWorkflow_SetSkip(stale, XN_SKIP_CONDITION, nullptr),
                        XN_STALE_HANDLE);

    /* ── W57（D-94 第三类浮点入参）：条件求值的浮点入参非有限 ⇒ `XN_BAD_PARAM` ──
     * 防的回归：`ctx->stockDim = NaN` ⇒ 判据 `stockDim >= 50` 因"NaN 与任何值
     * 的比较恒为 false"而**恒不成立** ⇒ **该工序被静默跳过**（漏报 ⇒ 过切侧：
     * 宿主以为工序会跑，实际被跳过）；`cond.num = NaN` 同理。守卫**落在
     * `XnWorkflow_Evaluate`**（不改共享助手 `XnPlan_CondHolds` 的签名：它返回
     * `int32_t`，承载不了错误码）⇒ 校验先于任何落笔 ⇒ 出参逐字节未改写。*/
    {
        XnOpCondition conds[1];
        memset(conds, 0, sizeof(conds));
        conds[0].op = oph;
        conds[0].cond.dim = XN_COND_STOCKDIM;
        conds[0].cond.cmp = XN_CONDOP_GE;
        conds[0].cond.num = 50.0;

        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XN_REQUIRE_TRUE(arena != nullptr);

        XnResolveCtx ctx;
        memset(&ctx, 0, sizeof(ctx));
        ctx.structSize = static_cast<int32_t>(sizeof(XnResolveCtx));
        ctx.stockType = -1;
        ctx.stockDim = 80.0;                       // 合法：条件成立 ⇒ 不跳过
        XnSkipSet* set = nullptr;
        XN_CHECK_STATUS(XnWorkflow_Evaluate(chain.setup, conds, 1, &ctx, arena, &set));
        XN_REQUIRE_TRUE(set != nullptr);
        XN_CHECK_EQ(set->nItems, 0);

        /* 上下文特征尺寸非有限 ⇒ 拒（不静默跳过）。 */
        XnSkipSet* const kSkipSentinel = reinterpret_cast<XnSkipSet*>(0x5A5A5A5A5A5A5A5AULL);
        ctx.stockDim = std::numeric_limits<double>::quiet_NaN();
        XnSkipSet* bad = kSkipSentinel;
        XN_CHECK_STATUS_EQ(XnWorkflow_Evaluate(chain.setup, conds, 1, &ctx, arena, &bad),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(bad == kSkipSentinel);

        /* 条件表里的数值阈值非有限 ⇒ 拒。 */
        ctx.stockDim = 80.0;
        conds[0].cond.num = std::numeric_limits<double>::quiet_NaN();
        XN_CHECK_STATUS_EQ(XnWorkflow_Evaluate(chain.setup, conds, 1, &ctx, arena, &bad),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(bad == kSkipSentinel);

        /* ── W210：条件维度枚举的值域守卫 ──
         * `conds[i].cond.dim` 是**公共结构 `XnCond` 的字段**、宿主**可写**
         * （条件表由**调用方**给出）⇒ 域外取值**一读即 UB**（D-109 ③）⇒ 入口
         * 必须**按位取值**并判域。**注入手法**：**按位**写 99 / -1（**不写**
         * `= 99`——把越界整数转成枚举**本身就是第二处 UB**）⇒ 域外 ⇒
         * `XN_BAD_PARAM` + `*out` **未被改写**（哨兵指针原样）。
         * ⚠️ `XN_COND_NONE`（= 0）**仍被接受**（既有语义"无条件 ⇒ 恒执行"，
         * 与 `Template.cpp` 那条路径拒 NONE **本就不同** ⇒ 本波不动）。 */
        {
            const int32_t kOutOfRange[2] = { 99, -1 };   // 不在 XnCondDim 值域内
            XnOpCondition badConds[1];
            memset(badConds, 0, sizeof(badConds));
            badConds[0].op = oph;
            badConds[0].cond.dim = XN_COND_STOCKDIM;
            badConds[0].cond.cmp = XN_CONDOP_GE;
            badConds[0].cond.num = 50.0;
            for (int oi = 0; oi < 2; ++oi) {
                memcpy(&badConds[0].cond.dim, &kOutOfRange[oi], sizeof(kOutOfRange[oi]));
                XnSkipSet* out = kSkipSentinel;
                const XnStatus st =
                    XnWorkflow_Evaluate(chain.setup, badConds, 1, &ctx, arena, &out);
                XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
                XN_CHECK_TRUE(out == kSkipSentinel);
                XN_NOTE("W210 XnWorkflow_Evaluate：cond.dim 域外(%d) ⇒ rc=%d"
                        "（XN_BAD_PARAM=%d）；*out 未被改写=%s",
                        kOutOfRange[oi], static_cast<int>(st),
                        static_cast<int>(XN_BAD_PARAM),
                        (out == kSkipSentinel) ? "是" : "否");
            }
            /* 反向判据（不误拒）：`XN_COND_NONE`（= 0）**仍被接受** ⇒ 恒执行。 */
            memset(badConds, 0, sizeof(badConds));
            badConds[0].op = oph;
            badConds[0].cond.dim = XN_COND_NONE;
            badConds[0].cond.cmp = XN_CONDOP_EQ;
            XnSkipSet* noneOut = nullptr;
            XN_CHECK_STATUS(XnWorkflow_Evaluate(chain.setup, badConds, 1, &ctx, arena,
                                                 &noneOut));
            XN_REQUIRE_TRUE(noneOut != nullptr);
            XN_CHECK_EQ(noneOut->nItems, 0);
        }

        XnArena_Destroy(arena);
    }

    TeardownPartition(&fx);
}
