/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSim.cpp
 *  模块:   tests / Unit（L2 单元层）/ sim（L9 仿真与验证）
 *  职责:   对 src/Sim/ 的体素分辨率单位语义、自动派生路径与失败契约做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **Sim 层此前没有任何单元测试**（`tests/Unit/` 下无 Sim 用例文件）⇒
 *      任何语义变更在此层都**不可验证**。D-63 裁决把 `XnSimOpts.voxel` 的单位
 *      由 mm 改为 µm，台账里有裁决、代码里**从未落地**（D-91 查实）⇒ 本文件
 *      的第一职责是把这条**单位语义**钉死。
 *
 *      **判别性设计（本文件的核心）**：旧语义（mm）与新语义（µm）在**同一数值**
 *      下网格规模差 10⁶ 倍 ⇒ 越过 `XN_SIM_MEMORY`（"体素分辨率过高"）这道守卫后，
 *      **返回码**即可区分两种语义。判别点取包围盒 = 100 mm 立方
 *      （每轴格数 = `ceil(100 / voxel_mm)`，三轴之积为总格数；守卫上限
 *      64 Mi = 67 108 864 格）：
 *        · `voxel = 1`    ⇒ 旧 1 mm（10⁶ 格，不超限）／新 1 µm（10¹⁵ 格，超限）；
 *        · `voxel = 100`  ⇒ 旧 100 mm（1 格，不超限）／新 100 µm（10⁹ 格，超限）；
 *        · `voxel = 1000` ⇒ 旧 1000 mm（1 格）／新 1 mm（10⁶ 格）——**两端都不
 *          超限**，故它**不参与判别**，只作量级锚点（防"换算系数写错 1000 倍"）。
 *      ⇒ 旧语义下整张表全是不超限；新语义下前两行超限 ⇒ **表本身就是判别器**：
 *      这两条断言在 pristine 树（mm 语义）上**必红**、在本树（µm 语义）**必绿**。
 *
 *      **判别点只在 `XnSim_Run` 上可观测**：`XnSim_CheckGouge` 在 XK 未接入时
 *      是**诚实桩**，恒返回 `XN_NOT_IMPLEMENTED`（不产出任何命中，也**不**产出
 *      "零命中即无过切"的结论）⇒ 它**进不到**网格核算那一段，**不能**作判别点。
 *      本文件对这一点有显式断言（见失败契约用例），以免后人误用它当判别点。
 *
 *      **自动派生路径（`voxel = 0`）必须逐位不变**：自动派生的量纲本就是 mm
 *      （内部量纲），单位变更**只**作用在用户值分支 ⇒ 本文件把自动派生的
 *      产出值与报告字段**钉成常量**：该组断言在 pristine 树与本树上**同绿**
 *      且产出**逐位相同** ⇒ 即"自动派生路径逐位不变"的可执行证据。
 *      **不变式**：自动派生令每轴格数 ≤ 256 ⇒ 总格数 ≤ 16 777 216 < 64 Mi
 *      ⇒ 自动派生**结构上永不可能**触发 `XN_SIM_MEMORY` ⇒ 自动路径对单位变更
 *      **天然免疫**。本组断言能发现自动派生被**误换算**（变细 ⇒ 超限），
 *      但**发现不了**被误放大 1000 倍（变粗 ⇒ 仍不超限，只精度下降）——后者
 *      由代码审查承担（自动分支逐字未动）。
 *
 *      **失败契约**：失败路径**不改写调用方出参**（`rep->fault` 作为**失败原因
 *      出参**除外）⇒ 本文件用哨兵值实测。
 *
 *      **L9-④ 进给倍率的有限性判据（D-89 ③）**：本文件并入了**工时层**的
 *      判别性核心（旧入口非有限 ⇒ NaN；新入口非有限 ⇒ `XN_BAD_PARAM` 且出参
 *      逐字节未改写；总工时 0 ⇒ NaN），**完整版**在
 *      `tests/Unit/sim/TestSimTime.cpp`（用例 `Unit.SimTimeFeedOverride`）。
 *      并入本文件的原因：新增用例名须经 `TestMain.cpp` 的声明清单（不在本组
 *      路权）⇒ 并入**已登记**用例可让判据**本轮即执行**。
 *
 *      **L9-⑤ 残料选项的浮点入参守卫（W70；D-94 / D-102 ①）**：`XnRemoveOpts`
 *      的 `cellXY` / `layerDZ` / `minThk` 三个 `double` **逐字段**判**非有限**
 *      ⇒ `XN_BAD_PARAM`（失败时出参 `cursor` / `stat` 逐字节未改写）。**`<= 0`
 *      合法**（"用残料模型自身分辨率 / 自身层厚"）⇒ 只判非有限。两条推进入口
 *      （`XnRemove_Predict` / `XnRemove_Apply`）**共用**同一校验 ⇒ 两路都测。
 *
 *      **L9-⑥ Sim 层第三类浮点入参守卫（W94；D-94 / D-102 ① / D-89 ③）**：本
 *      批把 Sim 层**逐条**判读后落地 6 处守卫，断言并入**已登记**的
 *      `Unit.SimFailureContract` 用例（新增用例名须经 `TestMain.cpp` 的声明
 *      清单，不在本组路权）。每条守卫含：① 非有限 ⇒ **拒绝**（`XN_BAD_PARAM`
 *      或本入口既有的"后端失败"路径）；② 出参**逐字节未改写**（哨兵实测）；
 *      ③ **合法路径逐位不变**（容差 0）；④ **反向判据**——**不被读**的浮点
 *      带非有限 ⇒ **不拒**（不误拒）。危害方向按 D-98 判：过切 / 过载 / 碰撞
 *      的**静默隐藏**属"漏报 = 过切"侧，是本批优先堵的方向。
 *
 *      **L9-⑦ 过切校核（D-145，W99）**：`XnSim_CheckGougeEx`（新入口，收残料
 *      模型 + 刀具）落地了"**高度场可判**"的两类：① 刀刃包络（以刀尖为中心、
 *      半径 = 刃径/2 的圆盘）**越出毛坯 XY 包络**；② 刀尖 **Z 低于毛坯底面**。
 *      断言并入**已登记**的 `Unit.SimFailureContract` 用例（新增用例名须经
 *      `TestMain.cpp` 的声明清单，**不在本组路权**）⇒ 判据**本轮即执行**。
 *      每条判据至少：① 坏值 ⇒ **命中**（`nGouge` / `nHits` 增、`maxGouge > 0`）
 *      且 **`moveIndex` 正确**；② **合法路径** ⇒ 零命中 **且** 覆盖位
 *      `XN_CLASHCOV_GOUGE_STOCK` **已置位**（"已检且干净" ≠ "根本没判"，D-18）；
 *      ③ **反向判据**——**贴边**（`pt.x + r == bbMax.x`）⇒ **不命中**；**快移 /
 *      停留 / 进退刀 / 刀轴渐变**类 Move 带越界坐标 ⇒ **不判**；④ **失败路径**
 *      ——`stock` / `tool` 为空、`tp` 为空、`structSize` 不符、**切削类** Move
 *      的刀尖非有限 ⇒ `XN_BAD_PARAM` **且** `rep` **逐字节未改写**、命中缓冲
 *      未被改写；⑤ `capHits` 截断 ⇒ 写满即止 + `rep->fault = XN_SIM_MEMORY`
 *      （**返回码仍是成功**）；⑥ `XnSim_Run` **接入同一内核** ⇒ 命中数 / 深度
 *      与 `XnSim_CheckGougeEx` **逐位相同**。
 *
 *      **L9-⑧ 逐工位的过切校核（W123；D-153 ③）**：`XnSim_CheckGougeStations`
 *      （**追加式**新入口：每工位**一份**毛坯包络 + **一把**刀）⇒ W112-A 收紧的
 *      "**全检语义**"（每个工位段都判过才置 `XN_CLASHCOV_GOUGE_STOCK`）**首次可
 *      兑现**。断言并入**已登记**的 `Unit.SimFailureContract` 用例（新增用例名
 *      须经 `TestMain.cpp` 的声明清单，不在本组路权）⇒ 判据**本轮即执行**。
 *      **判别数据**：**两个工位、两份不同的毛坯包络、两把不同的刀**（工位 0：
 *      包络 X ∈ [−10,10] + 刃径 4 mm ⇒ r = 2；工位 1：包络 X ∈ [10,30] + 刃径
 *      8 mm ⇒ r = 4）⇒ **"各判各的"可判别**：用**一份**包络判**同一条刀路**会得到
 *      **3** 条命中（工位 1 的 Move 2 也越界），**逐工位**判则是 **2** 条
 *      （各 1 条）⇒ 断言**对"是否真的各判各的"敏感**。每条判据含：① 各工位
 *      **只命中自己那段**（`out[i].nGouge` / `maxGouge` 逐字段钉死）；② 全部工位
 *      都判过 ⇒ 覆盖位**置位**、`out[i].judged == 1`；③ 某工位**缺包络** ⇒ 该
 *      工位 `judged = 0`、覆盖位**不置位**、`nSkipped` 递增、**其它工位照判**；
 *      ④ `stations[k].station` 与工位号不匹配 ⇒ `XN_BAD_PARAM` 且出参**逐字节
 *      未改写**；⑤ 命中 `moveIndex` = **整条 IR 里的下标**；⑥ **旧入口
 *      `XnSim_CheckGougeEx` 逐字段不变**（与 W112-A 基线**逐字节**相同）；⑦
 *      **确定性**（同一输入连跑两次 ⇒ 逐字节相同）。
 *
 *      **W134：族内口径订正 + R1~R7 回归护栏**：① **句柄悬空 ⇒ 原样传播
 *      `XN_STALE_HANDLE`**（`XnSim_RunStations` 此前把悬空**归一**为
 *      `XN_BAD_PARAM` ⇒ 与**同族**入口口径不一致 ⇒ 改回；**跨分区**仍是
 *      `XN_WRONG_PARTITION`——D-58 / D-69："**属别的分区**"与"**未登记**"是
 *      **两回事** ⇒ 不得归一）；② **空刀路 / 体素分辨率过高 ⇒ 写 `rep->fault`**
 *      （与 `XnSim_Run` **同款** ⇒ 失败**细分原因可得**；⚠️ **写 `rep->fault`
 *      不违反**失败契约——它**就是**失败原因出参，"失败路径不改写调用方出参"指的
 *      是**其它**出参）；③ **R1~R7 回归护栏**（**只加断言、零行为变更**）：R1/R2
 *      两条路径的 `cutTimeSec` / `totalTimeSec` **逐位相同**；R3 `nSpeedCapped`
 *      相等**当且仅当**刀路**不含** `ARC_MORPH`；R4/R5 **切片不变式**（切片后
 *      总工时**严格小于**整条工时，且**少算量严格等于被切那条段自身工时**）——
 *      **两条路径同时锁**；R6 **圆弧切片必须报 `XN_MATH_DEGENERATE`**（IR 写入门
 *      拒绝"首条即圆弧"⇒ 无起点）；R7 公共端 **`materialCutTimeSec +
 *      `airCutTimeSec == cutTimeSec`**。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status,Store,
 *           Thread}.h、XN/Machine/Machine.h、XN/Math/Pos.h、XN/Motion/Toolpath.h、
 *           XN/Setup/Setup.h、XN/Setup/StockQuery.h、XN/Sim/{Clash,Remove,Report,
 *           Sim,Time}.h、XN/Strategy/{Strategy,ZLevel}.h、XN/Tool/Tool.h
 *  导出:   用例 Unit.SimVoxelUnitSemantics、Unit.SimVoxelAutoDerive、
 *          Unit.SimFailureContract
 *  不变量: 用户体素值按 µm 解释；自动派生按内部 mm 口径；失败不改写调用方出参
 *          （`rep->fault` 作为**失败原因出参**除外）
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev7  W134 / D-167：并入 **族内口径订正**与 **R1~R7 回归
 *                     护栏**的断言——① `XnSim_RunStations` 的**句柄悬空**断言
 *                     改为期望 `XN_STALE_HANDLE`（**不再**归一为 `XN_BAD_PARAM`），
 *                     并**新增**"跨分区 ⇒ `XN_WRONG_PARTITION`"（两种病因**不混**）；
 *                     ② **新增**"空刀路 ⇒ `rep->fault = XN_SIM_INPUT`"与"体素分辨率
 *                     过高 ⇒ `rep->fault = XN_SIM_MEMORY`"（失败**原因出参**被写、
 *                     其余出参**未改写**）；③ **R1~R7** 护栏（**只加断言**）：R1/R2
 *                     两条路径工时**逐位相同**、R3 `nSpeedCapped` 的 `ARC_MORPH`
 *                     分歧点、R4/R5 **切片不变式**（少算量 **等于**被切那条段自身
 *                     工时；**不等长**折线 ⇒ 三个切点的少算量**各不相同** ⇒ 对"是不是
 *                     常数"敏感）、R6 **圆弧切片 ⇒ `XN_MATH_DEGENERATE`**、R7
 *                     **空切分列之和 == 切削工时**。另**并入**三个辅助件
 *                     （`FeedMoveSpec` / `MakeFeedToolpath` / `AirProbeMove1`）。
 *      2026-10-21  rev6  W123：并入 **逐工位过切校核**（`XnSim_CheckGougeStations`）
 *                     的判别性断言——**两个工位各判各的**（两份不同包络 + 两把不同
 *                     刃径 ⇒ 逐工位 **2** 条命中 vs 一份包络 **3** 条 ⇒ 对"是否真的
 *                     各判各的"敏感）、覆盖位**全检置位** / **缺资料不置位**、
 *                     `stations[k].station` 不匹配 ⇒ `XN_BAD_PARAM` 且出参**逐字节
 *                     未改写**、命中 `moveIndex` 正确、**旧入口逐字段不变**、
 *                     **确定性**（两次运行逐字节相同）。另**并入**一个辅助函数
 *                     `MakeMultiStationToolpath`（**多个**工位标记的刀路）。
 *      2026-10-20  rev5  W99：并入 **D-145 过切校核**（`XnSim_CheckGougeEx`）
 *                     的判别性断言——两类判据（刀刃包络越出毛坯 XY 包络 / 刀尖
 *                     穿出毛坯底面）、**贴边不命中**、**非切削类不判**、覆盖位
 *                     `XN_CLASHCOV_GOUGE_STOCK` 的**置位 / 不置位**语义、失败
 *                     路径**逐字节不改写**、`capHits` 截断口径，以及
 *                     `XnSim_Run` **接入同一内核**的**逐位一致**性。
 *      2026-10-20  rev4  W94：并入 **Sim 层第三类浮点入参守卫**（D-94 /
 *                     D-102 ① / D-89 ③）的断言——`XnSim_Run` 的
 *                     `feedOverride`、报告层的命中数组 / 空切记录数组 /
 *                     寿命消耗 / 门面投影 / 文本摘要量、碰撞层的主轴头包络与
 *                     **后端答案**；每条守卫含**合法路径逐位不变**与**反向
 *                     判据**（不被读的浮点带非有限 ⇒ 不拒）。
 *      2026-10-20  rev3  W70：并入 `XnRemoveOpts` 的**浮点入参守卫**断言
 *                     （`cellXY` / `layerDZ` / `minThk` 非有限 ⇒ XN_BAD_PARAM
 *                     且出参未改写；0 值 / 正常值 / 负值**不拒**；预测与权威
 *                     两条推进入口都测；D-94 / D-102 ①）
 *      2026-10-20  rev2  W55：并入 L9-④ 进给倍率有限性判据的判别性核心
 *                     （D-89 ③；完整版见 `Unit/sim/TestSimTime.cpp`）
 *      2026-10-20  rev1  初版（W52 测试组：L9 仿真首个单元测试文件；D-63 /
 *                     D-91 判别性测试 + 自动派生逐位不变 + 失败契约哨兵）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Machine/Machine.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Remove.h"
#include "XN/Sim/Report.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Tool/Tool.h"

#include <cmath>
#include <limits>
#include <stddef.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 造一条零填充的 Move（**逐字节确定**，便于逐位比对）。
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

/// 造一条"轴对齐阶梯"刀路：包围盒 = [0,0,0] ~ [span,span,span]（mm）。
///
/// @note 三段各 **100 mm** 的轴对齐直线 ⇒ 段长**逐位精确**（无开方误差）
///       ⇒ 切削工时可被**逐位**断言（3 × 100 mm ÷ 100 mm/min = 180 s）。
/// @note 无残料模型 ⇒ `XnSim_Run` 以**刀路扫掠包围盒**核算网格规模
///       （登记在 `src/Sim/Sim.cpp` 文件头，不冒充模型）。
/// @param arena 内存池（刀路归属之）
/// @param span  立方体边长（mm）
/// @param out   接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeBoxToolpath(XnArena* arena, double span, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    const XnMove m0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
    const XnMove m1 = MakeMove(XN_MOVE_FEED, span, 0.0, 0.0, 100.0);
    const XnMove m2 = MakeMove(XN_MOVE_FEED, span, span, 0.0, 100.0);
    const XnMove m3 = MakeMove(XN_MOVE_FEED, span, span, span, 100.0);
    st = XnToolpath_Push(tp, &m0);
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m1);
    }
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m2);
    }
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m3);
    }
    if (st != XN_OK) {
        return st;
    }
    *out = tp;
    return XN_OK;
}

/// 预置一份**带哨兵**的报告（`structSize` 合法，其余字段填哨兵值）。
///
/// @note 哨兵的作用：失败契约用例据此证明"失败路径**不改写**调用方出参"
///       （`rep->fault` 作为**失败原因出参**除外）。
/// @note `fault` 的哨兵取 `XN_SIM_BVH_FAIL`：它是本组用例涉及的任何路径都
///       **不可能**真实产出的分类 ⇒ 该值仍在 ⇒ 报告确实未被改写。
void PrepareReport(XnSimReport* rep)
{
    memset(rep, 0, sizeof(*rep));
    rep->structSize = static_cast<int32_t>(sizeof(XnSimReport));
    rep->fault = XN_SIM_BVH_FAIL;
    rep->nHits = 111;
    rep->nGouge = 222;
    rep->nClash = 333;
    rep->maxGouge = -7.5;
    rep->cutTimeSec = -11.0;
    rep->totalTimeSec = -12.0;
    rep->removedVol = -13.0;
    rep->stockLeft = -14.0;
    rep->toolLifePct = -15.0;
    rep->coverage = 0x5A5A5A5Au;
    rep->nSkipped = 444;
    rep->nAirMoves = 555;
    rep->airTimeSec = -16.0;
    rep->nSpeedCapped = 666;
}

/// 跑一次 `XnSim_Run`（无机床、无工序、无残料 ⇒ 只走时间轴与体素核算）。
///
/// @param tp    刀路（只读）
/// @param voxel 用户体素边长（**µm**；0 = 自动派生）
/// @param rep   报告（调用方预置 `structSize`；本辅助**不清零**它）
/// @return `XnSim_Run` 的返回码
XnStatus RunSim(const XnToolpath* tp, int32_t voxel, XnSimReport* rep)
{
    XnSimOpts opts;
    memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.voxel = voxel;
    opts.checkHolder = 0;   // 刀柄/主轴头检查**不在请求集内** ⇒ 不计入 nSkipped
    opts.parallel = 1;      // 本门面只有串行档
    return XnSim_Run(0, XN_HANDLE_NULL, tp, XN_HANDLE_NULL, &opts, nullptr, rep);
}

// ── W94 辅助：内部报告（`XnSimReportDetail`）与命中记录 ──────────────────────
//
// **"未提供"用 `structSize == 0` 表达**（报告层的既定约定）⇒ 未提供的子结果
// 段里那些字段**不被读** ⇒ 守卫**不判**它们（"不读不判"）。

/// 造一份**全有限**的内部报告（三路子结果一律"未提供" ⇒ `structSize` 留 0）。
void PrepareDetail(XnSimReportDetail* det)
{
    memset(det, 0, sizeof(*det));
    det->structSize = static_cast<int32_t>(sizeof(XnSimReportDetail));
    det->fault = XN_SIM_OK;
    det->part = 7;
    det->maxGouge = 0.25;
    det->maxClash = 0.5;
}

/// 造一条命中记录（`depth` / `pt` 可注入坏值）。
XnSimHit MakeHit(XnSimHitKind kind, double depth, double x, double y, double z)
{
    XnSimHit h;
    memset(&h, 0, sizeof(h));
    h.target = XN_SIM_WORKPIECE;
    h.kind = kind;
    h.moveIndex = 3;
    h.pt = XnVec3{x, y, z};
    h.depth = depth;
    return h;
}

// ── W99（D-145）辅助：过切校核的判别数据 ──────────────────────────────────
//
// **毛坯 = 盒 20 × 20 × 10 mm**（原点在**下底面中心** ⇒ 残料包围盒
// `bbMin = (-10,-10,0)`、`bbMax = (10,10,10)`；见 `src/Setup/StockQuery.cpp`
// 的 `stockGlobalBox`）；**刀具刃径 = 4 mm** ⇒ **刀刃包络半径 r = 2 mm**。
// ⇒ 判据的每一个数（贴边 / 越界 / 穿底）都能**手算** ⇒ 断言可**逐位**钉死。

/// 一条"待压入的 Move"（含圆弧的圆心 / 半径；其余字段留 0）。
struct MoveSpec
{
    XnMoveKind kind;    ///< Move 类型
    XnVec3     pt;      ///< 刀尖（工件系，mm）
    XnVec3     center;  ///< 圆心（**仅 `XN_MOVE_ARC` 用**）
    double     radius;  ///< 半径（**仅 `XN_MOVE_ARC` 用**；须 > 0）
};

/// 一条"待压入的 Move"（**进给 / 转速模式 / 转速可给**；W134）。
///
/// @note 与 `MoveSpec` 的差别：① 进给不固定（`MakeMoveList` 固定 100 mm/min）；
///       ② `speedMode` / `rpm` 可给（**恒线速封顶**场景需要：封顶判据只在
///       `XN_SPEED_SURFACE` 下生效）。
struct FeedMoveSpec
{
    XnMoveKind  kind;      ///< Move 类型
    XnVec3      pt;        ///< 刀尖（工件系，mm）
    double      feed;      ///< 进给（mm/min；须 > 0）
    XnSpeedMode speedMode; ///< 转速模式（`XN_SPEED_RPM` / `XN_SPEED_SURFACE`）
    double      rpm;       ///< 转速（rpm）
    XnVec3      center;    ///< 圆心（**仅圆弧类用**）
    double      radius;    ///< 半径（**仅圆弧类用**；须 > 0）
};

/// 造一条刀路（**进给 / 转速模式逐条可给**）。
///
/// @note 与 `MakeMoveList` 的差别只有"载荷可给"；**圆弧的自洽性仍由 IR 写入门
///       把关**（D-56）⇒ 圆弧规格必须给出自洽的圆心与半径。
/// @param arena 内存池（刀路归属之）
/// @param specs Move 规格列表
/// @param n     Move 条数
/// @param out   接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeFeedToolpath(XnArena* arena, const FeedMoveSpec* specs, int32_t n,
                          XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = MakeMove(specs[i].kind, specs[i].pt.x, specs[i].pt.y, specs[i].pt.z,
                              specs[i].feed);
        mv.speedMode = specs[i].speedMode;
        mv.rpm = specs[i].rpm;
        mv.center = specs[i].center;
        mv.radius = specs[i].radius;
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 空切判别回调（`XnSimTimeOpts.airCut`）：**只把 Move 序号 1 判为空切**。
///
/// @note 其余 Move 一律判为"切到材料"⇒ 该回调的**判别点唯一** ⇒ 断言可**手算**。
/// @param ctx       上下文（本回调**不解释**它）
/// @param moveIndex Move 序号
/// @return 非 0 = 空切；0 = 切到材料
int32_t AirProbeMove1(void* ctx, int32_t moveIndex)
{
    (void)ctx;
    return (moveIndex == 1) ? 1 : 0;
}

/// 造一条刀路（按给定的 Move 规格列表依次压入）。
///
/// @note **圆弧的自洽性由 IR 写入门把关**（D-56：起点 = 上一条的刀尖、终点 =
///       本条的刀尖，**两者都必须落在 `center` / `radius` 确定的圆上**）⇒ 圆弧
///       规格必须给出自洽的圆心与半径。
/// @param arena 内存池（刀路归属之）
/// @param specs Move 规格列表
/// @param n     Move 条数
/// @param out   接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeMoveList(XnArena* arena, const MoveSpec* specs, int32_t n, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = MakeMove(specs[i].kind, specs[i].pt.x, specs[i].pt.y, specs[i].pt.z, 100.0);
        mv.center = specs[i].center;
        mv.radius = specs[i].radius;
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 造一条**多工位**刀路（带 `XN_LINK_STATION` 工位/换面标记）。
///
/// @note **几何与给定的 Move 规格列表逐条相同** ⇒ 判据集合完全一致 ⇒ 命中集合
///       可与单工位刀路**逐条比对**；**只多**一条工位标记 ⇒ 变量只有"是不是
///       多工位"这一个。
/// @note 标记落在 `stationAt` 那条 Move 上（该 Move **自身照常参与**过切判定
///       ⇒ 标记不改变判据集合）。
/// @param arena     内存池（刀路归属之）
/// @param specs     Move 规格列表（几何）
/// @param n         Move 条数
/// @param stationAt 工位标记所在的 Move 序号（`[0, n)`）
/// @param out       接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeStationToolpath(XnArena* arena, const MoveSpec* specs, int32_t n,
                             int32_t stationAt, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = MakeMove(specs[i].kind, specs[i].pt.x, specs[i].pt.y, specs[i].pt.z, 100.0);
        mv.center = specs[i].center;
        mv.radius = specs[i].radius;
        if (i == stationAt) {
            mv.link = XN_LINK_STATION;   // 工位/换面段开始（D-149；W108 已放行进 IR）
        }
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 造一条**多工位**刀路（**多个** `XN_LINK_STATION` 工位/换面标记）。
///
/// @note 与 `MakeStationToolpath`（**单个**标记）同款，差别只在**标记的个数**：
///       `stationAt` 给出标记所在的 Move 序号（**升序**、互异）⇒ 工位号 = 标记的
///       出现序号（0 起）⇒ **n 个标记 = n 个工位**（D-149 的口径）。
/// @param arena     内存池（刀路归属之）
/// @param specs     Move 规格列表（几何）
/// @param n         Move 条数
/// @param stationAt 标记所在的 Move 序号列表
/// @param nMarks   标记个数
/// @param out       接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeMultiStationToolpath(XnArena* arena, const MoveSpec* specs, int32_t n,
                                  const int32_t* stationAt, int32_t nMarks, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = MakeMove(specs[i].kind, specs[i].pt.x, specs[i].pt.y, specs[i].pt.z, 100.0);
        mv.center = specs[i].center;
        mv.radius = specs[i].radius;
        for (int32_t k = 0; k < nMarks; ++k) {
            if (stationAt[k] == i) {
                mv.link = XN_LINK_STATION;   // 工位/换面段开始（D-149；W108 已放行进 IR）
            }
        }
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 造一份合法的**块料毛坯**（20 × 20 × 10 mm；原点在**下底面中心**）。
///
/// @note 残料模型的包围盒由它派生：`bbMin = (-10,-10,0)`、`bbMax = (10,10,10)`
///       ⇒ 判据的四个边界全部**可手算**（用例里另有断言自证这两个角点）。
XnStock MakeBlockStock()
{
    XnStock s;
    memset(&s, 0, sizeof(s));
    s.type = XN_STOCK_BLOCK;
    s.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    s.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
    s.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
    s.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    s.size = XnVec3{ 20.0, 20.0, 10.0 };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 填一份**合法的**多工位门面请求（`XnSim_RunStations`；W131）。
///
/// @note **逐字段**给出（不是零初始化后"补几个"）⇒ 用例改一个字段造非法入参时，
///       其它字段**必然**仍是合法值 ⇒ 判据**只**盯住那一个被改的字段。
/// @param req      接收请求
/// @param part     分区号
/// @param op       工序句柄
/// @param tp       刀路
/// @param opts     仿真选项
/// @param stations 逐工位输入
/// @param nStations 工位数
/// @param stock    整条刀路的毛坯模型
/// @param out      逐工位结果
/// @param outCap   `out` 的容量
/// @param rep      汇总报告
void MakeStationsReq(XnSimStationsReq* req, int32_t part, XnHandle op, const XnToolpath* tp,
                     const XnSimOpts* opts, const XnGougeStation* stations, int32_t nStations,
                     XnStockModel* stock, XnGougeStationResult* out, int32_t outCap,
                     XnSimReport* rep)
{
    memset(req, 0, sizeof(*req));
    req->structSize = static_cast<int32_t>(sizeof(XnSimStationsReq));
    req->part = part;
    req->op = op;
    req->tp = tp;
    req->mach = XN_HANDLE_NULL;
    req->opts = opts;
    req->stations = stations;
    req->nStations = nStations;
    req->stock = stock;
    req->out = out;
    req->outCap = outCap;
    req->rep = rep;
}

/// 造一份合法的**三轴机床**选项（工序链需要机床在位）。
///
/// @note `limit` / `wcs` 留 0（与 `tests/Unit/TestProcess.cpp` 的
///       `BaseMachineOpts` 同款：零值是合法缺省）。
XnMachineOpts MakeTestMachineOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W99_TEST_MACHINE";
    o.chain.nJoints = 3;
    o.chain.joints[0].type = XN_JOINT_LINEAR;
    o.chain.joints[0].dir = XnVec3{ 1.0, 0.0, 0.0 };
    o.chain.joints[0].origin = XnVec3{ 0.0, 0.0, 0.0 };
    o.chain.joints[0].minT = -500.0;
    o.chain.joints[0].maxT = 500.0;
    o.chain.joints[1].type = XN_JOINT_LINEAR;
    o.chain.joints[1].dir = XnVec3{ 0.0, 1.0, 0.0 };
    o.chain.joints[1].origin = XnVec3{ 0.0, 0.0, 0.0 };
    o.chain.joints[1].minT = -400.0;
    o.chain.joints[1].maxT = 400.0;
    o.chain.joints[2].type = XN_JOINT_LINEAR;
    o.chain.joints[2].dir = XnVec3{ 0.0, 0.0, 1.0 };
    o.chain.joints[2].origin = XnVec3{ 0.0, 0.0, 0.0 };
    o.chain.joints[2].minT = -300.0;
    o.chain.joints[2].maxT = 300.0;
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    o.chain.toolFrame.z = XnVec3{ 0.0, 0.0, 1.0 };
    o.chain.toolFrame.x = XnVec3{ 1.0, 0.0, 0.0 };
    o.chain.toolFrame.y = XnVec3{ 0.0, 1.0, 0.0 };
    o.chain.partFrame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    o.chain.partFrame.z = XnVec3{ 0.0, 0.0, 1.0 };
    o.chain.partFrame.x = XnVec3{ 1.0, 0.0, 0.0 };
    o.chain.partFrame.y = XnVec3{ 0.0, 1.0, 0.0 };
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

/// 碰撞后端回调：**恒**回答"相交"，深度与位置由 `ctx` 携带（可注入坏值）。
///
/// @note 回调契约见 `Sim/Clash.h` 的 `XnSimClashQueryFn`：返回 0 = 查询成功。
int32_t ClashQuery(void* ctx, const XnSimClashQuery* q, XnSimClashAnswer* ans)
{
    (void)q;
    const XnSimClashAnswer* src = static_cast<const XnSimClashAnswer*>(ctx);
    ans->structSize = static_cast<int32_t>(sizeof(XnSimClashAnswer));
    ans->hit = 1;
    ans->pt = src->pt;
    ans->depth = src->depth;
    return 0;
}

}  // namespace

// ── L9-① 体素分辨率的**单位语义**（µm）：判别性用例 ────────────────────────
//
// 判别点：`voxel = 1` 与 `voxel = 100` 在**新语义**（µm）下必然触发
// `XN_SIM_MEMORY`，在**旧语义**（mm）下必然不触发 ⇒ 同一组断言即可区分两者。
XN_TEST(Unit, SimVoxelUnitSemantics)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(MakeBoxToolpath(arena, 100.0, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_EQ(XnToolpath_Count(tp), 4);

    /* ── 判别点 ①：voxel = 1（1 µm）⇒ 网格必然超限 ───────────────────────── */
    {
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = RunSim(tp, 1, &rep);
        XN_CHECK_STATUS_EQ(st, XN_SIM_FAULT);
        XN_CHECK_EQ(rep.fault, XN_SIM_MEMORY);
        /* 失败路径不改写调用方出参：除 `fault`（失败原因出参）外一律不动 */
        XN_CHECK_EQ(rep.nGouge, 222);
        XN_CHECK_EQ(rep.nSkipped, 444);
        XN_CHECK_NEAR(rep.cutTimeSec, -11.0, 0.0, "失败路径不改写调用方出参（容差 0）");
        XN_CHECK_NEAR(rep.totalTimeSec, -12.0, 0.0, "失败路径不改写调用方出参（容差 0）");
        /* 判别点的**一行指纹**：旧语义（mm）⇒ status=0 且 fault=4（XN_SIM_OTHER，
         * 即"未超限、报告照常交付"）；新语义（µm）⇒ status=XN_SIM_FAULT 且
         * fault=2（XN_SIM_MEMORY，"体素分辨率过高"）。两树的这一行**必不同**。 */
        XN_NOTE("voxel=1 (1 um) => status=%d fault=%d (want XN_SIM_FAULT + XN_SIM_MEMORY)",
                static_cast<int>(st), static_cast<int>(rep.fault));
    }

    /* ── 判别点 ②：voxel = 100（100 µm）⇒ 网格必然超限（另一量级）────────── */
    {
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = RunSim(tp, 100, &rep);
        XN_CHECK_STATUS_EQ(st, XN_SIM_FAULT);
        XN_CHECK_EQ(rep.fault, XN_SIM_MEMORY);
        XN_CHECK_EQ(rep.nGouge, 222);
    }

    /* ── 量级锚点 ③：voxel = 1000（1 mm）⇒ **不**超限 ─────────────────────
     *    （旧语义 1000 mm 与新语义 1 mm **两端都不超限** ⇒ 本断言**不参与
     *    判别**，只防"换算系数写错 1000 倍"） */
    {
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = RunSim(tp, 1000, &rep);
        XN_CHECK_STATUS(st);
        XN_CHECK_EQ(rep.fault, XN_SIM_OTHER);
        XN_CHECK_EQ(rep.nSkipped, 2);
        XN_CHECK_EQ(rep.coverage, 0);
        XN_CHECK_NEAR(rep.cutTimeSec, 180.0, 0.0, "三段各 100 mm @ 100 mm/min（容差 0）");
    }

    /* ── 量级锚点 ④：voxel = 1000000（1 m）⇒ **不**超限 ─────────────────── */
    {
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = RunSim(tp, 1000000, &rep);
        XN_CHECK_STATUS(st);
        XN_CHECK_EQ(rep.fault, XN_SIM_OTHER);
        XN_CHECK_EQ(rep.nSkipped, 2);
    }

    XnArena_Destroy(arena);
}

// ── L9-② 自动派生路径（`voxel = 0`）：**逐位不变** ────────────────────────────
//
// 自动派生的量纲本就是 mm（内部量纲）⇒ 单位变更**只**作用于用户值分支
// ⇒ 本组断言在 pristine 树（mm 语义）与本树（µm 语义）上**同绿**且产出
// **逐位相同** ⇒ 即"自动派生路径逐位不变"的可执行证据。
XN_TEST(Unit, SimVoxelAutoDerive)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(MakeBoxToolpath(arena, 100.0, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);

    /* ── 自动派生：最长边 100 mm / 256 = 0.390625 mm ⇒ 每轴 256 格 ⇒
     *    总格数 16 777 216 < 64 Mi ⇒ 不超限 ⇒ 报告完整交付 ───────────────── */
    XnSimReport rep;
    PrepareReport(&rep);
    const XnStatus st = RunSim(tp, 0, &rep);
    XN_CHECK_STATUS(st);                   // 自动派生 ⇒ 网格不超限 ⇒ 成功
    XN_CHECK_EQ(rep.fault, XN_SIM_OTHER);   // 几何检查未执行 ⇒ 报告不完整
    XN_CHECK_EQ(rep.nSkipped, 2);          // 材料去除 + 过切检测（XK 未接入）
    XN_CHECK_EQ(rep.coverage, 0);          // 覆盖位全 0（"什么都没查"）
    XN_CHECK_EQ(rep.nHits, 0);
    XN_CHECK_EQ(rep.nGouge, 0);
    XN_CHECK_EQ(rep.nClash, 0);
    XN_CHECK_EQ(rep.nAirMoves, 0);
    XN_CHECK_EQ(rep.nSpeedCapped, 0);
    XN_CHECK_NEAR(rep.cutTimeSec, 180.0, 0.0, "自动派生路径的切削工时逐位不变（容差 0）");
    XN_CHECK_NEAR(rep.totalTimeSec, 180.0, 0.0, "自动派生路径的总工时逐位不变（容差 0）");

    /* **逐位指纹**：把自动派生路径的产出按**位**打印出来 ⇒ pristine 树（mm
     * 语义）与本树（µm 语义）的这一行**逐字节相同**，即"自动派生路径逐位
     * 不变"的直接证据（`%.17g` 对 double 是**往返精确**表示）。 */
    XN_NOTE("auto-derive fingerprint: fault=%d nSkipped=%d coverage=%u nHits=%d "
            "nGouge=%d nClash=%d nAirMoves=%d nSpeedCapped=%d "
            "cutTimeSec=%.17g totalTimeSec=%.17g",
            static_cast<int>(rep.fault), rep.nSkipped, rep.coverage, rep.nHits,
            rep.nGouge, rep.nClash, rep.nAirMoves, rep.nSpeedCapped,
            rep.cutTimeSec, rep.totalTimeSec);

    /* ── 退化的包围盒（单点）：分辨率**不可解** ⇒ 不猜、不报错，照旧交付 ──── */
    {
        XnToolpath* one = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &one));
        XN_REQUIRE_TRUE(one != nullptr);
        const XnMove m0 = MakeMove(XN_MOVE_FEED, 5.0, 5.0, 5.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(one, &m0));
        XN_CHECK_EQ(XnToolpath_Count(one), 1);

        XnSimReport rep2;
        PrepareReport(&rep2);
        const XnStatus st2 = RunSim(one, 0, &rep2);
        XN_CHECK_STATUS(st2);
        XN_CHECK_EQ(rep2.fault, XN_SIM_OTHER);
        XN_CHECK_NEAR(rep2.cutTimeSec, 0.0, 0.0, "单点刀路无段长 ⇒ 工时 0（容差 0）");
    }

    XnArena_Destroy(arena);
}

// ── L9-③ 失败契约：失败路径**不改写**调用方出参（哨兵实测）─────────────────
XN_TEST(Unit, SimFailureContract)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(MakeBoxToolpath(arena, 100.0, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);

    /* ── **W198（D-109 ③ / D-167 ③）**：IR 写入门把**全部 6 个**枚举字段收口在
     *     值域内 ⇒ 仿真层（`src/Sim/Sim.cpp`）读到的 Move 枚举字段**必在值域内**
     *     ⇒ 门面的读点改成"按位取值"是**移除 UB 面**、**不是新增行为**。
     *     **本断言钉住那条写入门**（它是"零行为变化"论证的**支点**）：
     *     值域外的 `kind` ⇒ 写入门**拒收**（`XN_BAD_PARAM`）⇒ 宿主**无法**把
     *     越界枚举塞进 IR ⇒ 仿真层的读点**取不到**越界值。
     *     **注入手法**：**按字节偏移 `memcpy`** 写原始整数——**不得**写
     *     `mv.kind = 99`（**把越界整数转成枚举本身就是第二处 UB**）。 */
    {
        XnMove badMove;
        memset(&badMove, 0, sizeof(badMove));
        badMove.structSize = static_cast<int32_t>(sizeof(XnMove));
        badMove.kind = XN_MOVE_FEED;
        badMove.pt.x = 0.0; badMove.pt.y = 0.0; badMove.pt.z = 0.0;
        badMove.axis.x = 0.0; badMove.axis.y = 0.0; badMove.axis.z = 1.0;
        badMove.feed = 100.0;
        badMove.speedMode = XN_SPEED_RPM;
        badMove.rpm = 1000.0;
        badMove.rpmMax = 0.0;
        badMove.arcPlane = XN_ARC_NONE;
        badMove.arcSense = XN_ARC_CCW;
        badMove.comp = XN_COMP_OFF;
        badMove.link = XN_LINK_NONE;
        const int32_t kBadRaw = 99;                 // 值域外的整数
        memcpy(reinterpret_cast<unsigned char*>(&badMove) + offsetof(XnMove, kind),
               &kBadRaw, sizeof(kBadRaw));
        XN_CHECK_STATUS_EQ(XnToolpath_Push(tp, &badMove), XN_BAD_PARAM);
        /* 拒收 ⇒ **流长不变**（失败路径不写入 IR）。 */
        XN_CHECK_TRUE(XnToolpath_Count(tp) > 0);
    }

    /* ── 负体素 ⇒ 参数非法（**在动手之前就拒**）：报告**一个字节都不动** ── */
    {
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = RunSim(tp, -1, &rep);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_EQ(rep.fault, XN_SIM_BVH_FAIL);  // 哨兵未被改写
        XN_CHECK_EQ(rep.nGouge, 222);
        XN_CHECK_NEAR(rep.cutTimeSec, -11.0, 0.0, "失败路径不改写调用方出参（容差 0）");
    }

    /* ── `structSize` 不符 ⇒ 参数非法：报告不动 ─────────────────────────── */
    {
        XnSimReport rep;
        PrepareReport(&rep);
        rep.structSize = static_cast<int32_t>(sizeof(XnSimReport)) + 1;
        const XnStatus st = RunSim(tp, 1000, &rep);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_EQ(rep.fault, XN_SIM_BVH_FAIL);
        XN_CHECK_EQ(rep.nGouge, 222);
    }

    /* ── 空刀路 ⇒ `XN_SIM_INPUT`：**失败原因出参**被写，其余字段不动 ─────── */
    {
        XnToolpath* empty = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &empty));
        XN_REQUIRE_TRUE(empty != nullptr);
        XN_CHECK_EQ(XnToolpath_Count(empty), 0);

        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = RunSim(empty, 1000, &rep);
        XN_CHECK_STATUS_EQ(st, XN_SIM_FAULT);
        XN_CHECK_EQ(rep.fault, XN_SIM_INPUT);
        XN_CHECK_EQ(rep.nGouge, 222);
        XN_CHECK_NEAR(rep.cutTimeSec, -11.0, 0.0, "失败路径不改写调用方出参（容差 0）");
    }

    /* ── 并行档 ⇒ 显式拒绝（**不留假开关**）：报告不动 ───────────────────── */
    {
        XnSimOpts opts;
        memset(&opts, 0, sizeof(opts));
        opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
        opts.voxel = 1000;
        opts.parallel = 2;
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st =
            XnSim_Run(0, XN_HANDLE_NULL, tp, XN_HANDLE_NULL, &opts, nullptr, &rep);
        XN_CHECK_STATUS_EQ(st, XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(rep.fault, XN_SIM_BVH_FAIL);
    }

    /* ── 命中缓冲自相矛盾（容量非零却无缓冲）⇒ 参数非法：报告不动 ───────── */
    {
        XnSimOpts opts;
        memset(&opts, 0, sizeof(opts));
        opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
        opts.voxel = 1000;
        opts.capHits = 4;
        opts.hits = nullptr;
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st =
            XnSim_Run(0, XN_HANDLE_NULL, tp, XN_HANDLE_NULL, &opts, nullptr, &rep);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_EQ(rep.fault, XN_SIM_BVH_FAIL);
    }

    /* ── **过切入口在本构建是诚实桩** ⇒ 恒 `XN_NOT_IMPLEMENTED`：
     *    它**进不到**网格核算那一段 ⇒ **不能**作体素单位语义的判别点。 ─── */
    {
        XnSimOpts opts;
        memset(&opts, 0, sizeof(opts));
        opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
        opts.voxel = 1;   // 即便给 1 µm，诚实桩也**不**产出任何结论
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus st = XnSim_CheckGouge(0, tp, &opts, nullptr, &rep);
        XN_CHECK_STATUS_EQ(st, XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(rep.fault, XN_SIM_BVH_FAIL);  // 诚实桩不改写调用方出参
    }

    /* ── L9-④ 进给倍率的**有限性判据**（D-89 ③）──────────────────────────
     *    **完整版**见 `tests/Unit/sim/TestSimTime.cpp`（用例
     *    `Unit.SimTimeFeedOverride`，待负责人登记）；此处把**判别性核心**
     *    并入**已登记**的失败契约用例 ⇒ 本轮即可执行、无需任何登记改动。
     *
     *    判别点：pristine 树（修复前）上本组断言**必红**——
     *      · 旧入口 `+Inf` ⇒ 返回 `inf`（非 NaN）⇒ 段长/inf = 0 ⇒ 工时 0；
     *      · 旧入口 `NaN` ⇒ 被**静默当作 1.0** ⇒ 返回 100.0；
     *      · 新入口 `XnSimTime_EffectiveFeedEx` **不存在**（链接期缺符号）。 */
    {
        XnMove mv;
        memset(&mv, 0, sizeof(mv));
        mv.structSize = static_cast<int32_t>(sizeof(XnMove));
        mv.kind = XN_MOVE_FEED;
        mv.pt = XnVec3{0.0, 0.0, 0.0};
        mv.axis = XnAxis{0.0, 0.0, 1.0};
        mv.feed = 100.0;
        mv.speedMode = XN_SPEED_RPM;
        mv.rpm = 3000.0;
        const double kInf = std::numeric_limits<double>::infinity();
        const double kNan = std::numeric_limits<double>::quiet_NaN();

        /* 旧入口：非有限倍率 ⇒ **NaN**（不再返回 inf，也不再静默当 1.0） */
        int32_t capped = 7;  // 哨兵：出参应被清零，不留调用方的旧值
        const double rInf = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, kInf, &capped);
        XN_CHECK_TRUE(std::isnan(rInf));
        XN_CHECK_EQ(capped, 0);
        int32_t cappedNan = 7;
        const double rNan = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, kNan, &cappedNan);
        XN_CHECK_TRUE(std::isnan(rNan));
        XN_CHECK_EQ(cappedNan, 0);

        /* 旧入口：**合法**倍率逐位不变（pristine 树的钉死值） */
        {
            int32_t c0 = 0;
            const double rZero = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, 0.0, &c0);
            XN_CHECK_NEAR(rZero, 100.0, 0.0, "倍率 0 = 不覆盖（容差 0）");
            int32_t c1 = 0;
            const double rHalf = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, 0.5, &c1);
            XN_CHECK_NEAR(rHalf, 50.0, 0.0, "合法倍率逐位不变（容差 0）");
            int32_t c2 = 0;
            const double rNeg = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, -1.0, &c2);
            XN_CHECK_NEAR(rNeg, 100.0, 0.0, "负倍率 = 不覆盖（容差 0）");
        }

        /* 新入口：非有限 ⇒ `XN_BAD_PARAM`，出参**逐字节未改写**（哨兵实测） */
        {
            double out = -12345.0;
            int32_t cappedEx = 7;
            const XnStatus stEx = XnSimTime_EffectiveFeedEx(&mv, nullptr, nullptr,
                                                            kInf, &cappedEx, &out);
            XN_CHECK_STATUS_EQ(stEx, XN_BAD_PARAM);
            XN_CHECK_NEAR(out, -12345.0, 0.0, "失败路径不改写调用方出参（容差 0）");
            XN_CHECK_EQ(cappedEx, 7);
        }

        /* 新入口：合法 ⇒ `XN_OK`，且 `*out` 与旧入口**逐位相同** */
        {
            double out = -1.0;
            int32_t cappedEx = 0;
            const XnStatus stEx = XnSimTime_EffectiveFeedEx(&mv, nullptr, nullptr,
                                                            0.5, &cappedEx, &out);
            XN_CHECK_STATUS(stEx);
            XN_CHECK_NEAR(out, 50.0, 0.0, "新旧入口逐位相同（容差 0）");
        }

        /* 总工时 before/after：倍率 `+Inf` ⇒ 0（静默低估）⇒ **NaN**（显式失真） */
        {
            XnSimTimeOpts topts;
            memset(&topts, 0, sizeof(topts));
            topts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
            topts.feedOverride = kInf;
            XnSimTimeBreakdown bd;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(0, &topts, tp, &bd));
            XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.cutTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.materialCutTimeSec));
            XN_NOTE("Compute(ov=+Inf) => totalTimeSec=%.17g cutTimeSec=%.17g "
                    "(pristine 树此处为 0：静默低估)", bd.totalTimeSec, bd.cutTimeSec);
        }
    }

    /* ── L9-⑤ `XnRemoveOpts` 的浮点入参守卫（W70；D-94 / D-102 ①）────────────
     *    `cellXY` / `layerDZ` / `minThk` 三个 `double` **逐字段**判**非有限**
     *    ⇒ `XN_BAD_PARAM`（**失败时出参 `cursor` / `stat` 逐字节未改写**）。
     *    **`<= 0` 是合法值**（`Remove.h` 明写"用残料模型自身分辨率 / 自身层
     *    厚"）⇒ 守卫**只判非有限**、**不判 0**。
     *    危害：残料模型被**非有限**阈值污染 ⇒ 网格边长 / 层厚失效 ⇒ 退化网格
     *    ⇒ "列被永久楔死"那类 P0；`minThk` 非有限 ⇒ 厚度判据恒假 ⇒ **判不出
     *    该停下的地方** ⇒ 必须在**入口**就拒（不是"推进时再看"）。
     *    ⚠️ 推进引擎在本构建是**诚实桩**（`XN_NOT_IMPLEMENTED`）⇒ 改前的可
     *    观测差异是**返回码**（`XN_NOT_IMPLEMENTED` ⇒ `XN_BAD_PARAM`）；深层
     *    后果（模型被永久污染）要等推进引擎落地才可复现。 */
    {
        /* 毛坯（盒 4×4×4 mm）与残料模型：预测模型走预测路径，权威模型走
         * 权威路径（两条路径**分路**，是 06 篇 §4.6 的核心纪律）。 */
        XnStock stock;
        memset(&stock, 0, sizeof(stock));
        stock.type = XN_STOCK_BLOCK;
        stock.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
        stock.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
        stock.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
        stock.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
        stock.size = XnVec3{ 4.0, 4.0, 4.0 };
        stock.solid = XN_HANDLE_NULL;
        XnStockModel* predModel = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &predModel));
        XN_REQUIRE_TRUE(predModel != nullptr);
        XN_CHECK_STATUS(XnStockModel_SetSource(predModel, XN_STOCKSRC_PREDICTED));
        XnStockModel* authModel = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &authModel));
        XN_REQUIRE_TRUE(authModel != nullptr);
        XN_CHECK_STATUS(XnStockModel_SetSource(authModel, XN_STOCKSRC_SIMULATED));

        XnTool tool;
        memset(&tool, 0, sizeof(tool));
        tool.number = 1;
        tool.geom = XN_GEOM_FLAT;
        tool.dia = 10.0;

        XnRemoveOpts opts;
        memset(&opts, 0, sizeof(opts));
        XN_CHECK_STATUS(XnRemove_DefaultOpts(&opts));
        /* 缺省 = 0 / 0 / 0 = **合法**的"用残料模型自身分辨率 / 自身层厚" */
        XN_CHECK_EQ(static_cast<long long>(opts.precision),
                    static_cast<long long>(XN_REMOVE_HYBRID));
        XN_CHECK_NEAR(opts.cellXY, 0.0, 0.0, "缺省 cellXY = 0（容差 0）");
        XN_CHECK_NEAR(opts.layerDZ, 0.0, 0.0, "缺省 layerDZ = 0（容差 0）");
        XN_CHECK_NEAR(opts.minThk, 0.0, 0.0, "缺省 minThk = 0（容差 0）");

        /* 出参哨兵：失败路径**不改写**调用方出参 */
        XnRemoveCursor cursor;
        memset(&cursor, 0, sizeof(cursor));
        cursor.structSize = static_cast<int32_t>(sizeof(XnRemoveCursor));
        cursor.lastMove = 4242;
        XnRemoveStat stat;
        memset(&stat, 0, sizeof(stat));
        stat.structSize = static_cast<int32_t>(sizeof(XnRemoveStat));
        stat.nMoves = 777;

        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &opts;
        req.cursor = &cursor;
        req.stat = &stat;

        /* ── 合法入参（0 值 + 正常值）⇒ 返回码与改前**一致** ────────────────
         *    推进引擎是诚实桩 ⇒ 合法路径恒 `XN_NOT_IMPLEMENTED`（**不是**
         *    `XN_BAD_PARAM`）⇒ 守卫**不误拒**合法入参。 */
        {
            const XnStatus stP = XnRemove_Predict(0, &req, predModel);
            XN_CHECK_STATUS_EQ(stP, XN_NOT_IMPLEMENTED);
            XN_CHECK_EQ(cursor.lastMove, 4242);
            XN_CHECK_EQ(stat.nMoves, 777);
            const XnStatus stA = XnRemove_Apply(0, &req, authModel);
            XN_CHECK_STATUS_EQ(stA, XN_NOT_IMPLEMENTED);
            XN_CHECK_EQ(cursor.lastMove, 4242);
            XN_CHECK_EQ(stat.nMoves, 777);

            XnRemoveOpts normal = opts;
            normal.cellXY = 0.25;
            normal.layerDZ = 0.1;
            normal.minThk = 0.05;
            XnRemoveRequest r2 = req;
            r2.opts = &normal;
            XN_CHECK_STATUS_EQ(XnRemove_Predict(0, &r2, predModel), XN_NOT_IMPLEMENTED);
            XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &r2, authModel), XN_NOT_IMPLEMENTED);
            XN_CHECK_EQ(cursor.lastMove, 4242);
            XN_CHECK_EQ(stat.nMoves, 777);
        }

        /* ── 非有限 ⇒ `XN_BAD_PARAM` + 出参**逐字节未改写**（哨兵实测）─────
         *    逐字段（cellXY / layerDZ / minThk）× 逐坏值（NaN / +Inf / −Inf）。 */
        const double bads[3] = { std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity(),
                                 -std::numeric_limits<double>::infinity() };
        for (int f = 0; f < 3; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnRemoveOpts bad = opts;
                if (f == 0) {
                    bad.cellXY = bads[b];
                } else if (f == 1) {
                    bad.layerDZ = bads[b];
                } else {
                    bad.minThk = bads[b];
                }
                XnRemoveRequest r3 = req;
                r3.opts = &bad;
                XN_CHECK_STATUS_EQ(XnRemove_Predict(0, &r3, predModel), XN_BAD_PARAM);
                XN_CHECK_EQ(cursor.lastMove, 4242);   // 出参哨兵未被改写
                XN_CHECK_EQ(stat.nMoves, 777);
                XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &r3, authModel), XN_BAD_PARAM);
                XN_CHECK_EQ(cursor.lastMove, 4242);
                XN_CHECK_EQ(stat.nMoves, 777);
            }
        }

        /* ── **负值仍是合法值**（不是"非有限"）⇒ 只判非有限，不判 0/负 ──── */
        {
            XnRemoveOpts neg = opts;
            neg.cellXY = -1.0;
            neg.layerDZ = -2.0;
            neg.minThk = -0.5;
            XnRemoveRequest r4 = req;
            r4.opts = &neg;
            XN_CHECK_STATUS_EQ(XnRemove_Predict(0, &r4, predModel), XN_NOT_IMPLEMENTED);
            XN_CHECK_EQ(cursor.lastMove, 4242);
            XN_CHECK_EQ(stat.nMoves, 777);
        }

        XN_NOTE("remove-opts guard: 9 组非有限（3 字段 × 3 坏值）⇒ XN_BAD_PARAM；"
                "合法 0 值 / 正常值 / 负值 ⇒ XN_NOT_IMPLEMENTED（未误拒）");
    }

    /* ── **W94：第三类浮点入参守卫（D-94 / D-102 ① / D-89 ③）**────────────
     *    Sim 层的浮点入参**逐条**判读后落地 6 处守卫。判据一律
     *    `!std::isfinite(x)`：**只判非有限**、不夹值、不换缺省；**置于任何
     *    落笔之前**；失败时出参**逐字节未改写**（哨兵实测）。
     *    逐条覆盖：
     *      ① `XnSim_Run` 的 `opts->feedOverride`；
     *      ② `XnSimReport_Build` 的**命中数组**（`XnSimHit.depth` / `pt`）；
     *      ③ `XnSimReport_Build` 的**空切记录数组**（`XnSimTimeIssue`）；
     *      ④ `XnSimReport_Build` 的材料段寿命消耗（`toolLifePct`）；
     *      ⑤ `XnSimReport_ToFacade` 的读点 / `XnSimReport_Serialize` 的摘要量；
     *      ⑥ `XnSimClash_Check` 的主轴头包络与**后端答案**。
     *    每条守卫至少一条断言 + 一条**合法路径逐位不变** + 一条**反向判据**
     *    （**不被读**的浮点带非有限 ⇒ **不拒**，不误拒）。 */
    {
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();
        const double bads[3] = { kNan, kInf, -kInf };

        /* ── ① `XnSim_Run` 的进给倍率（非有限 ⇒ XN_BAD_PARAM，报告不动）──
         *    危害（改前实测，见报告）：`+Inf` ⇒ `feed *= Inf` ⇒ 段长/Inf = 0
         *    ⇒ **切削工时被算成 0**（静默低估，报 XN_OK）；`NaN` ⇒
         *    `feedOverride > 0.0` **恒假** ⇒ 倍率被**静默丢弃** ⇒ 工时按名义
         *    进给算 ⇒ 调用方要的倍率**根本没生效**。 */
        for (int b = 0; b < 3; ++b) {
            XnSimOpts opts;
            memset(&opts, 0, sizeof(opts));
            opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
            opts.voxel = 1000;
            opts.parallel = 1;
            opts.feedOverride = bads[b];
            XnSimReport rep;
            PrepareReport(&rep);
            const XnStatus st =
                XnSim_Run(0, XN_HANDLE_NULL, tp, XN_HANDLE_NULL, &opts, nullptr, &rep);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_EQ(rep.fault, XN_SIM_BVH_FAIL);  // 哨兵未被改写
            XN_CHECK_EQ(rep.nGouge, 222);
            XN_CHECK_NEAR(rep.cutTimeSec, -11.0, 0.0, "失败路径不改写调用方出参（容差 0）");
        }
        /* **反向判据**：倍率 `0`（用机床默认）与负值（"不缩放"）都是**合法值**
         * ⇒ **不拒**，且与改前**逐位相同**（容差 0）。 */
        {
            XnSimOpts opts;
            memset(&opts, 0, sizeof(opts));
            opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
            opts.voxel = 1000;
            opts.parallel = 1;
            opts.feedOverride = 0.0;
            XnSimReport rep0;
            PrepareReport(&rep0);
            XN_CHECK_STATUS(
                XnSim_Run(0, XN_HANDLE_NULL, tp, XN_HANDLE_NULL, &opts, nullptr, &rep0));
            XN_CHECK_EQ(rep0.fault, XN_SIM_OTHER);  // 成功路径（几何检查未执行）
            opts.feedOverride = -1.0;
            XnSimReport repNeg;
            PrepareReport(&repNeg);
            XN_CHECK_STATUS(
                XnSim_Run(0, XN_HANDLE_NULL, tp, XN_HANDLE_NULL, &opts, nullptr, &repNeg));
            XN_CHECK_EQ(repNeg.fault, XN_SIM_OTHER);
            XN_CHECK_NEAR(repNeg.cutTimeSec, rep0.cutTimeSec, 0.0,
                          "合法倍率 0 与负值逐位相同（容差 0）");
            XN_CHECK_NEAR(rep0.cutTimeSec, 180.0, 0.0,
                          "3 段 × 100 mm ÷ 100 mm/min = 180 s（逐位钉死，容差 0）");
        }

        /* ── ②③④ `XnSimReport_Build` 的三处消费端守卫 ───────────────────── */
        XnSimIssue issueBuf[4];
        XnSimIssueList issueList;
        XnSimHit hitBuf[2];
        XnSimReportInput in;
        memset(&in, 0, sizeof(in));
        memset(issueBuf, 0, sizeof(issueBuf));
        memset(hitBuf, 0, sizeof(hitBuf));
        issueList.structSize = static_cast<int32_t>(sizeof(XnSimIssueList));
        issueList.capIssues = 4;
        issueList.issues = issueBuf;
        in.structSize = static_cast<int32_t>(sizeof(XnSimReportInput));
        in.part = 3;
        in.nHits = 2;
        in.hits = hitBuf;
        in.issues = &issueList;
        hitBuf[0] = MakeHit(XN_HIT_CUTTING_EDGE, 0.4, 1.0, 2.0, 3.0);
        hitBuf[1] = MakeHit(XN_HIT_HOLDER, 0.9, 4.0, 5.0, 6.0);

        /* 合法路径：**逐位不变**（改前 = 改后：maxGouge 0.4 / maxClash 0.9） */
        {
            XnSimReportDetail det;
            PrepareDetail(&det);
            XN_CHECK_STATUS(XnSimReport_Build(&in, &det));
            XN_CHECK_NEAR(det.maxGouge, 0.4, 0.0, "合法路径逐位不变（容差 0）");
            XN_CHECK_NEAR(det.maxClash, 0.9, 0.0, "合法路径逐位不变（容差 0）");
            XN_CHECK_EQ(det.nGouge, 1);
            XN_CHECK_EQ(det.nClash, 1);
            XN_CHECK_EQ(det.nIssues, 2);
        }
        /* ② 命中深度非有限 ⇒ XN_BAD_PARAM，出参与问题清单**逐字节未改写**
         *    危害（改前实测）：`sEmitIssue` 的 `issue.magnitude > w->maxGouge`
         *    对 NaN **恒假** ⇒ `maxGouge` 停在 **0.0** ⇒ 报告写"最大过切深度
         *    = 0" ⇒ **过切被静默隐藏**（D-98：漏报 = 过切）。 */
        for (int b = 0; b < 3; ++b) {
            XnSimHit bad[2];
            bad[0] = hitBuf[0];
            bad[1] = hitBuf[1];
            bad[1].depth = bads[b];
            XnSimReportInput inBad = in;
            inBad.hits = bad;
            XnSimReportDetail detBad;
            PrepareDetail(&detBad);
            detBad.maxGouge = -7.5;  // 出参哨兵
            issueBuf[0].moveIndex = 4242;
            const XnStatus st = XnSimReport_Build(&inBad, &detBad);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_NEAR(detBad.maxGouge, -7.5, 0.0, "失败路径不改写调用方出参（容差 0）");
            XN_CHECK_EQ(detBad.nGouge, 0);
            XN_CHECK_EQ(issueBuf[0].moveIndex, 4242);  // 问题清单缓冲未被改写
        }
        /* ② 命中位置非有限 ⇒ 同样拒（报告的**可定位性**是本层的硬要求） */
        {
            XnSimHit bad[2];
            bad[0] = hitBuf[0];
            bad[1] = hitBuf[1];
            bad[0].pt.x = kNan;
            XnSimReportInput inBad = in;
            inBad.hits = bad;
            XnSimReportDetail detBad;
            PrepareDetail(&detBad);
            XN_CHECK_STATUS_EQ(XnSimReport_Build(&inBad, &detBad), XN_BAD_PARAM);
            XN_CHECK_EQ(detBad.nIssues, 0);
        }
        /* ③ 空切记录数组（`XnSimTimeIssue`）的量值 / 位置非有限 ⇒ 拒 */
        {
            XnSimTimeBreakdown bd;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            bd.nTopAirCut = 1;
            bd.topAirCut[0].structSize = static_cast<int32_t>(sizeof(XnSimTimeIssue));
            bd.topAirCut[0].moveIndex = 2;
            bd.topAirCut[0].pt = XnVec3{1.0, 2.0, 3.0};
            bd.topAirCut[0].magnitude = 12.5;
            XnSimReportInput inT = in;
            inT.time = &bd;
            XnSimReportDetail detT;
            PrepareDetail(&detT);
            XN_CHECK_STATUS(XnSimReport_Build(&inT, &detT));  // 合法：12.5 mm 空切
            XN_CHECK_EQ(detT.nAirCut, 1);

            XnSimTimeBreakdown bdBad = bd;
            bdBad.topAirCut[0].magnitude = kNan;
            XnSimReportInput inTBad = inT;
            inTBad.time = &bdBad;
            XnSimReportDetail detBad;
            PrepareDetail(&detBad);
            detBad.nAirCut = -1;  // 出参哨兵
            XN_CHECK_STATUS_EQ(XnSimReport_Build(&inTBad, &detBad), XN_BAD_PARAM);
            XN_CHECK_EQ(detBad.nAirCut, -1);  // 出参未被改写
        }
        /* ④ 材料段寿命消耗非有限 ⇒ 拒（`toolLifePct > 1.0` 对 NaN 恒假 ⇒
         *    **刀具过载被静默漏报**）；`toolLifeValid == 0` ⇒ 该值不可估算、
         *    **不读** ⇒ **不判**（反向判据）。 */
        {
            XnMaterialStat mat;
            memset(&mat, 0, sizeof(mat));
            mat.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));
            mat.toolLifeValid = 1;
            mat.toolLifePct = 1.5;  // 有限 ⇒ 记一条过载问题
            XnSimReportInput inM = in;
            inM.material = &mat;
            XnSimReportDetail detM;
            PrepareDetail(&detM);
            XN_CHECK_STATUS(XnSimReport_Build(&inM, &detM));
            XN_CHECK_EQ(detM.nIssues, 3);  // 2 条命中 + 1 条过载

            XnMaterialStat matBad = mat;
            matBad.toolLifePct = kNan;
            XnSimReportInput inMBad = inM;
            inMBad.material = &matBad;
            XnSimReportDetail detBad;
            PrepareDetail(&detBad);
            XN_CHECK_STATUS_EQ(XnSimReport_Build(&inMBad, &detBad), XN_BAD_PARAM);
            XN_CHECK_EQ(detBad.nIssues, 0);

            XnMaterialStat matUnk = mat;
            matUnk.toolLifeValid = 0;   // 不可估算 ⇒ **不读**
            matUnk.toolLifePct = kNan;  // 仍是坏值 ⇒ 但**不判**
            XnSimReportInput inMUnk = inM;
            inMUnk.material = &matUnk;
            XnSimReportDetail detUnk;
            PrepareDetail(&detUnk);
            XN_CHECK_STATUS(XnSimReport_Build(&inMUnk, &detUnk));
            XN_CHECK_EQ(detUnk.nIssues, 2);  // 没有过载记录（不可估算）
        }

        /* ── ⑤ 门面投影与文本序列化 ───────────────────────────────────────
         *    **门面无"不可估算"通道** ⇒ NaN 进去就是**静默的 0**
         *    （`maxGouge > 0.0` 恒假 ⇒ **过切被隐藏**）⇒ 拒。
         *    **文本面是披露面** ⇒ 非有限被**显式**写成 `nan` ⇒ **不拒**
         *    （否则会毁掉工时模块既定的"工时不可用"披露契约）。 */
        {
            XnSimReport facade;
            PrepareReport(&facade);
            XnSimReportDetail det;
            PrepareDetail(&det);
            XN_CHECK_STATUS(XnSimReport_ToFacade(&det, &facade));
            XN_CHECK_NEAR(facade.maxGouge, 0.25, 0.0, "合法路径逐位不变（容差 0）");
            XN_CHECK_EQ(facade.nSkipped, 3);  // 三路"未提供"各计 1
            XN_CHECK_NEAR(facade.cutTimeSec, 0.0, 0.0, "未提供 ⇒ 投影 0（容差 0）");

            XnSimReportDetail bad = det;
            bad.maxGouge = kNan;
            XnSimReport facadeBad;
            PrepareReport(&facadeBad);
            XN_CHECK_STATUS_EQ(XnSimReport_ToFacade(&bad, &facadeBad), XN_BAD_PARAM);
            XN_CHECK_EQ(facadeBad.nGouge, 222);  // 门面哨兵未被改写
            XN_CHECK_NEAR(facadeBad.maxGouge, -7.5, 0.0, "门面未被改写（容差 0）");

            /* 反向判据：门面**不读**的字段带非有限 ⇒ **不拒** */
            XnSimReportDetail unread = det;
            unread.clash.maxHeadDepth = kNan;   // 门面不读（且碰撞段"未提供"）
            unread.material.mrr = kNan;          // 门面不读
            unread.time.minActualFeed = kNan;   // 门面不读
            unread.maxClash = kNan;              // 门面不读
            XnSimReport facadeUnread;
            PrepareReport(&facadeUnread);
            XN_CHECK_STATUS(XnSimReport_ToFacade(&unread, &facadeUnread));
            XN_CHECK_NEAR(facadeUnread.maxGouge, 0.25, 0.0, "合法路径逐位不变（容差 0）");

            /* 文本面：摘要量非有限 ⇒ 拒；子结果里的非有限 ⇒ **不拒**（显式
             * 写成 `nan` ⇒ 可见）。 */
            char buf[4096];
            int32_t need = 0;
            XN_CHECK_STATUS(XnSimReport_Serialize(&det, buf, sizeof(buf), &need));
            XN_CHECK_TRUE(need > 0);
            XN_CHECK_TRUE(strstr(buf, "max_gouge=0.250") != nullptr);
            XN_CHECK_TRUE(strstr(buf, "time_state=unprovided") != nullptr);

            XnSimReportDetail badSum = det;
            badSum.maxGouge = kInf;
            int32_t needBad = 4242;
            char bufBad[8];
            memset(bufBad, 0x5A, sizeof(bufBad));
            XN_CHECK_STATUS_EQ(XnSimReport_Serialize(&badSum, bufBad, sizeof(bufBad), &needBad),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(needBad, 4242);  // `*n` 未被改写
            XN_CHECK_EQ((int32_t)(unsigned char)bufBad[0], 0x5A);  // `buf` 未被改写

            XnSimReportDetail nanTime = det;
            nanTime.time.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            nanTime.time.cutTimeSec = kNan;   // 工时模块的"不可用"信号
            char bufNan[4096];
            int32_t needNan = 0;
            XN_CHECK_STATUS(XnSimReport_Serialize(&nanTime, bufNan, sizeof(bufNan), &needNan));
            XN_CHECK_TRUE(strstr(bufNan, "time_cut_sec=nan") != nullptr);
        }

        /* ── ⑥ `XnSimClash_Check`：主轴头包络 + 后端答案 ─────────────────── */
        {
            XnSimHeadEnv head;
            memset(&head, 0, sizeof(head));
            head.structSize = static_cast<int32_t>(sizeof(XnSimHeadEnv));
            head.valid = 1;
            head.radius = 40.0;
            head.height = 120.0;
            head.standoff = 50.0;

            XnSimClashOpts copts;
            memset(&copts, 0, sizeof(copts));
            copts.structSize = static_cast<int32_t>(sizeof(XnSimClashOpts));
            copts.components = XN_CLASHCMP_ALL;
            copts.targets = XN_CLASHTGT_ALL;
            copts.head = &head;

            XnSimClashResult cres;
            memset(&cres, 0, sizeof(cres));
            cres.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
            cres.fault = XN_SIM_BVH_FAIL;  // 哨兵
            XnSimHeadEnv headBad = head;
            headBad.radius = kNan;
            XnSimClashOpts coptsBad = copts;
            coptsBad.head = &headBad;
            XN_CHECK_STATUS_EQ(XnSimClash_Check(0, &coptsBad, tp, &cres), XN_BAD_PARAM);
            XN_CHECK_EQ(cres.fault, XN_SIM_BVH_FAIL);  // 结果未被改写

            /* 反向判据：`valid == 0`（外形未建模）⇒ 三个字段**不被读** ⇒ 不判 */
            XnSimHeadEnv headUnmodelled = headBad;
            headUnmodelled.valid = 0;
            XnSimClashOpts coptsUnmodelled = copts;
            coptsUnmodelled.head = &headUnmodelled;
            XnSimClashResult cres2;
            memset(&cres2, 0, sizeof(cres2));
            cres2.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
            /* 无几何后端 ⇒ 诚实桩路径（`XN_NOT_IMPLEMENTED`）⇒ 守卫**没**触发 */
            XN_CHECK_STATUS_EQ(XnSimClash_Check(0, &coptsUnmodelled, tp, &cres2),
                               XN_NOT_IMPLEMENTED);

            /* 后端答案的深度 / 位置非有限 ⇒ 走本入口既有的**"后端失败"**路径
             * （`res->fault = XN_SIM_OTHER` + `XN_SIM_FAULT`）⇒ 碰撞不被
             * **静默隐藏**（改前实测：NaN 深度让 `ans.depth > maxHolderDepth`
             * **恒假** ⇒ `maxHolderDepth` 停在 **0.0** ⇒ 结果写"最大侵入量
             * = 0"）。需一把真刀具（每个可检组件都以刀具为前提）。 */
            XnContext* ctx = nullptr;
            XN_REQUIRE_TRUE(XnContext_Create(nullptr, &ctx) == XN_OK);
            XnPartition* part = nullptr;
            XN_REQUIRE_TRUE(XnStore_CreatePartition(ctx, &part) == XN_OK);
            int32_t partId = 0;
            XN_REQUIRE_TRUE(XnThread_PartitionId(part, &partId) == XN_OK);
            XN_REQUIRE_TRUE(XnThread_Bind(part) == XN_OK);
            {
                XnToolOpts toolOpts;
                memset(&toolOpts, 0, sizeof(toolOpts));
                toolOpts.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
                toolOpts.number = 1;
                toolOpts.kind = XN_TOOL_MILL;
                toolOpts.geom = XN_GEOM_FLAT;
                toolOpts.dia = 10.0;
                toolOpts.cornerR = 0.0;
                toolOpts.fluteLen = 30;
                toolOpts.fluteZ = 3;
                XnHandle toolH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnTool_Create(partId, &toolOpts, &toolH));

                XnSimClashAnswer ans;
                memset(&ans, 0, sizeof(ans));
                ans.pt = XnVec3{1.0, 2.0, 3.0};
                ans.depth = 0.5;  // 有限 ⇒ 合法路径
                XnSimClashBackend backend;
                memset(&backend, 0, sizeof(backend));
                backend.structSize = static_cast<int32_t>(sizeof(XnSimClashBackend));
                backend.query = &ClashQuery;
                backend.ctx = &ans;

                XnSimClashOpts copt;
                memset(&copt, 0, sizeof(copt));
                copt.structSize = static_cast<int32_t>(sizeof(XnSimClashOpts));
                copt.components = XN_CLASHCMP_EDGE;
                copt.targets = XN_CLASHTGT_WORKPIECE;
                copt.tool = toolH;
                copt.backend = &backend;
                XnSimHit chits[8];
                XnSimClashResult cres3;
                memset(&cres3, 0, sizeof(cres3));
                cres3.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
                copt.hits = chits;
                copt.capHits = 8;
                /* 合法路径：4 条 Move × 1 组件 × 1 对象 = 4 次查询 ⇒ 4 条命中 */
                XN_CHECK_STATUS(XnSimClash_Check(partId, &copt, tp, &cres3));
                XN_CHECK_EQ(cres3.nHits, 4);
                XN_CHECK_EQ(cres3.nHitsTotal, 4);
                XN_CHECK_NEAR(chits[0].depth, 0.5, 0.0, "合法路径逐位不变（容差 0）");
                XN_CHECK_NEAR(chits[0].pt.x, 1.0, 0.0, "合法路径逐位不变（容差 0）");

                /* 非有限深度 ⇒ 后端失败路径（失败原因经 `res->fault` 披露） */
                ans.depth = kNan;
                XnSimClashResult cres4;
                memset(&cres4, 0, sizeof(cres4));
                cres4.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
                XN_CHECK_STATUS_EQ(XnSimClash_Check(partId, &copt, tp, &cres4), XN_SIM_FAULT);
                XN_CHECK_EQ(cres4.fault, XN_SIM_OTHER);
            }
            XnThread_Unbind();
            XnStore_DestroyPartition(part);
            XnContext_Destroy(ctx);
        }
    }

    /* ══════════════════════════════════════════════════════════════════════
     * **D-145（W99）：过切校核 `XnSim_CheckGougeEx` ——判据 / 覆盖位 / 失败契约**
     *
     * **为什么并入本用例**：新增用例名须经 `tests/Framework/TestMain.cpp` 的
     * **声明清单**（**不在本组路权**；该清单与 `XN_TEST` 注册表**双向校验**，
     * 不一致即红）⇒ 并入**已登记**用例可让判据**本轮即执行**（与 W70 / W94
     * 同款处置）。
     *
     * **判别数据**（毛坯 20×20×10 ⇒ `bbMin = (-10,-10,0)`、`bbMax = (10,10,10)`；
     * 刃径 4 mm ⇒ **刀刃包络半径 r = 2 mm**）：
     *   · **命中**：刀刃包络越出毛坯 XY 包络（+X 侧 4 mm、+Y 侧 3 mm）、
     *     刀尖穿出毛坯底面（1 mm）；
     *   · **贴边不命中**：`8 + 2 == 10`（+X 贴边）、`z == 0`（贴底）——判据用
     *     **严格不等号**；
     *   · **非切削类不判**：快移 / 停留 / 进刀 / 退刀 / 刀轴渐变（带越界坐标）。
     * ══════════════════════════════════════════════════════════════════════ */
    {
        // ── 分区与实体（刀具必须在**已绑定分区**里 ⇒ `XnTool_Ask` 才读得到）──
        XnContext* ctx = nullptr;
        XN_REQUIRE_TRUE(XnContext_Create(nullptr, &ctx) == XN_OK);
        XnPartition* part = nullptr;
        XN_REQUIRE_TRUE(XnStore_CreatePartition(ctx, &part) == XN_OK);
        int32_t partId = 0;
        XN_REQUIRE_TRUE(XnThread_PartitionId(part, &partId) == XN_OK);
        XN_REQUIRE_TRUE(XnThread_Bind(part) == XN_OK);

        // ── 毛坯与残料模型（**判据的取值来源**）──────────────────────────────
        const XnStock stockDef = MakeBlockStock();
        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(partId, &stockDef, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);
        XnStockModelInfo info = {};
        info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        XN_CHECK_STATUS(XnStockQuery_Info(model, &info));
        XN_CHECK_NEAR(info.bbMin.x, -10.0, 0.0, "毛坯包围盒 −X 界（容差 0）");
        XN_CHECK_NEAR(info.bbMax.x, 10.0, 0.0, "毛坯包围盒 +X 界（容差 0）");
        XN_CHECK_NEAR(info.bbMin.z, 0.0, 0.0, "毛坯底面（容差 0）");

        // ── 刀具（刃径 4 mm ⇒ 刀刃包络半径 r = 2 mm）──────────────────────────
        XnToolOpts toolOpts;
        memset(&toolOpts, 0, sizeof(toolOpts));
        toolOpts.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
        toolOpts.number = 1;
        toolOpts.kind = XN_TOOL_MILL;
        toolOpts.geom = XN_GEOM_FLAT;
        toolOpts.dia = 4.0;
        toolOpts.cornerR = 0.0;
        toolOpts.fluteLen = 30;
        toolOpts.fluteZ = 3;
        XnHandle toolH = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTool_Create(partId, &toolOpts, &toolH));

        // ── 刀路 ①：命中 + 贴边 + 非切削类混排（**11 条 Move**）─────────────
        const MoveSpec gSpecs[11] = {
            //  0  在毛坯内 ⇒ 不命中
            { XN_MOVE_FEED, XnVec3{ -5.0, -5.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  1  +X 侧越出 4 mm（12+2-10）⇒ **命中**
            { XN_MOVE_FEED, XnVec3{ 12.0,  0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  2  **贴边**（8+2 == 10 == bbMax.x）⇒ 不命中
            { XN_MOVE_FEED, XnVec3{  8.0,  0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  3  穿出毛坯底面 1 mm（0-(-1)）⇒ **命中**
            { XN_MOVE_FEED, XnVec3{  0.0,  0.0, -1.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  4  **贴底**（z == 0 == bbMin.z）⇒ 不命中
            { XN_MOVE_FEED, XnVec3{  0.0,  0.0, 0.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  5  **快移**带越界坐标 ⇒ 不判
            { XN_MOVE_RAPID, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  6  **停留**带越界坐标 ⇒ 不判
            { XN_MOVE_DWELL, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  7  **进刀**带越界坐标 ⇒ 不判
            { XN_MOVE_LEAD_IN, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  8  **进刀**：圆弧的**起点**（在圆上；进刀不判 ⇒ 不产生额外命中）
            { XN_MOVE_LEAD_IN, XnVec3{ 0.0, -9.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            //  9  **圆弧**（圆心 (0,0,5)、半径 9 ⇒ 起点/终点均在圆上）：+Y 侧
            //     越出 1 mm（9+2-10）⇒ **命中**
            { XN_MOVE_ARC, XnVec3{ 0.0, 9.0, 5.0 }, XnVec3{ 0.0, 0.0, 5.0 }, 9.0 },
            // 10  在毛坯内 ⇒ 不命中
            { XN_MOVE_FEED, XnVec3{  0.0,  0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
        };
        XnToolpath* tpGouge = nullptr;
        XN_CHECK_STATUS(MakeMoveList(arena, gSpecs, 11, &tpGouge));
        XN_REQUIRE_TRUE(tpGouge != nullptr);
        XN_CHECK_EQ(XnToolpath_Count(tpGouge), 11);

        // ── 刀路 ②：**反向判据**专用（全部不判 ⇒ 零命中，但**覆盖位已置位**）──
        const MoveSpec eSpecs[7] = {
            // 0  **贴边**（+X）⇒ 不命中
            { XN_MOVE_FEED, XnVec3{ 8.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            // 1  **贴底** ⇒ 不命中
            { XN_MOVE_FEED, XnVec3{ 0.0, 0.0, 0.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            // 2  **快移**带越界坐标 ⇒ 不判
            { XN_MOVE_RAPID, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            // 3  **停留**带越界坐标 ⇒ 不判
            { XN_MOVE_DWELL, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            // 4  **进刀**带越界坐标 ⇒ 不判
            { XN_MOVE_LEAD_IN, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            // 5  **退刀**带越界坐标 ⇒ 不判
            { XN_MOVE_LEAD_OUT, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
            // 6  **刀轴渐变**带越界坐标 ⇒ 不判
            { XN_MOVE_ARC_MORPH, XnVec3{ 50.0, 50.0, 50.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
        };
        XnToolpath* tpEdge = nullptr;
        XN_CHECK_STATUS(MakeMoveList(arena, eSpecs, 7, &tpEdge));
        XN_REQUIRE_TRUE(tpEdge != nullptr);

        XnSimOpts opts;
        memset(&opts, 0, sizeof(opts));
        opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
        opts.voxel = 1000;    // 1 mm：网格规模不超限（与本判据无关，但保持合法）
        opts.parallel = 1;   // 本门面只有串行档

        /* ── ① 坏值 ⇒ 命中：3 条命中、Move 序号可审计、深度非负 ─────────── */
        XnSimHit hits[8];
        memset(hits, 0, sizeof(hits));
        XnSimOpts optsHit = opts;
        optsHit.hits = hits;
        optsHit.capHits = 8;
        XnSimReport rep;
        PrepareReport(&rep);
        const XnStatus stHit =
            XnSim_CheckGougeEx(partId, tpGouge, model, toolH, &optsHit, hits, &rep);
        XN_CHECK_STATUS_EQ(stHit, XN_SIM_GOUGE_FOUND);   // **命中不是失败**
        XN_CHECK_EQ(rep.nGouge, 3);
        XN_CHECK_EQ(rep.nHits, 3);
        XN_CHECK_NEAR(rep.maxGouge, 4.0, 0.0, "最大越界深度 4 mm（容差 0）");
        XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
        XN_CHECK_EQ(rep.fault, XN_SIM_OK);
        /* **逐条可审计**：`moveIndex` 必填 ⇒ 命中可定位到具体 Move */
        XN_CHECK_EQ(hits[0].moveIndex, 1);
        XN_CHECK_EQ(hits[0].target, XN_SIM_STOCK);        // 命中对象：**毛坯**
        XN_CHECK_EQ(hits[0].kind, XN_HIT_CUTTING_EDGE);   // 命中部位：**切削刃口**
        XN_CHECK_NEAR(hits[0].depth, 4.0, 0.0, "+X 侧越界深度（容差 0）");
        XN_CHECK_NEAR(hits[0].pt.x, 14.0, 0.0, "命中位置 = 刀刃包络 +X 极值点（容差 0）");
        XN_CHECK_EQ(hits[1].moveIndex, 3);
        XN_CHECK_NEAR(hits[1].depth, 1.0, 0.0, "穿出毛坯底面的深度（容差 0）");
        XN_CHECK_NEAR(hits[1].pt.z, -1.0, 0.0, "命中位置 = 刀尖（容差 0）");
        XN_CHECK_EQ(hits[2].moveIndex, 9);
        XN_CHECK_NEAR(hits[2].depth, 1.0, 0.0, "+Y 侧越界深度（容差 0）");
        XN_CHECK_NEAR(hits[2].pt.y, 11.0, 0.0, "命中位置 = 刀刃包络 +Y 极值点（容差 0）");

        /* ── ② 合法路径 ⇒ 零命中 **且** 覆盖位**已置位**（"已检且干净"）───── */
        XnSimHit hitsEdge[4];
        memset(hitsEdge, 0, sizeof(hitsEdge));
        XnSimOpts optsEdge = opts;
        optsEdge.hits = hitsEdge;
        optsEdge.capHits = 4;
        XnSimReport repEdge;
        PrepareReport(&repEdge);
        const XnStatus stEdge =
            XnSim_CheckGougeEx(partId, tpEdge, model, toolH, &optsEdge, hitsEdge, &repEdge);
        XN_CHECK_STATUS(stEdge);                          // 零命中 ⇒ XN_OK
        XN_CHECK_EQ(repEdge.nGouge, 0);
        XN_CHECK_EQ(repEdge.nHits, 0);
        XN_CHECK_NEAR(repEdge.maxGouge, 0.0, 0.0, "零命中 ⇒ 最大深度 0（容差 0）");
        XN_CHECK_EQ(repEdge.fault, XN_SIM_OK);
        /* **覆盖位必须置位**：判过了 ⇒ 置位（D-18：被置位 ⟺ 确实执行过） */
        XN_CHECK_TRUE((repEdge.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
        /* **"工件成品面"那一类仍未判定** ⇒ 无对应覆盖位（调用方可区分） */
        XN_CHECK_EQ(repEdge.coverage & ~static_cast<uint32_t>(XN_CLASHCOV_GOUGE_STOCK), 0u);

        /* ── ③ 反向判据（**贴边** / **非切削类** ⇒ 不命中、不判）────────────
         * 刀路 ② 的 7 条 Move **全部**不判 ⇒ 零命中；但覆盖位**已置位**
         * ⇒ "判过了且干净" ≠ "根本没判"（D-18）。 */
        XN_CHECK_EQ(repEdge.nGouge, 0);

        /* ── ④ 失败路径：`stock` / `tool` 为空 ⇒ `XN_BAD_PARAM` 且 `rep`
         *    **逐字节未改写**、命中缓冲未被改写 ──────────────────────────── */
        XnSimHit failBuf[2];
        memset(failBuf, 0, sizeof(failBuf));
        failBuf[0].moveIndex = 4242;
        failBuf[0].depth = 3.5;
        XnSimOpts optsFail = opts;
        optsFail.hits = failBuf;
        optsFail.capHits = 2;
        {
            XnSimReport repBad;
            PrepareReport(&repBad);
            const XnStatus stBad =
                XnSim_CheckGougeEx(partId, tpGouge, nullptr, toolH, &optsFail, failBuf, &repBad);
            XN_CHECK_STATUS_EQ(stBad, XN_BAD_PARAM);
            XN_CHECK_EQ(repBad.fault, XN_SIM_BVH_FAIL);   // 哨兵未被改写
            XN_CHECK_EQ(repBad.nGouge, 222);
            XN_CHECK_NEAR(repBad.maxGouge, -7.5, 0.0, "失败路径不改写调用方出参（容差 0）");
            XN_CHECK_EQ(static_cast<long long>(repBad.coverage), 0x5A5A5A5AL);
        }
        {
            XnSimReport repBad;
            PrepareReport(&repBad);
            const XnStatus stBad =
                XnSim_CheckGougeEx(partId, tpGouge, model, XN_HANDLE_NULL, &optsFail,
                                   failBuf, &repBad);
            XN_CHECK_STATUS_EQ(stBad, XN_BAD_PARAM);
            XN_CHECK_EQ(repBad.nGouge, 222);
            XN_CHECK_EQ(static_cast<long long>(repBad.coverage), 0x5A5A5A5AL);
        }
        {
            // 空刀路 ⇒ 参数非法（`tp` 为空）
            XnSimReport repBad;
            PrepareReport(&repBad);
            const XnStatus stBad =
                XnSim_CheckGougeEx(partId, nullptr, model, toolH, &optsFail, failBuf, &repBad);
            XN_CHECK_STATUS_EQ(stBad, XN_BAD_PARAM);
            XN_CHECK_EQ(repBad.nGouge, 222);
        }
        {
            // `structSize` 不符 ⇒ 参数非法
            XnSimReport repBad;
            PrepareReport(&repBad);
            repBad.structSize = static_cast<int32_t>(sizeof(XnSimReport)) + 1;
            const XnStatus stBad =
                XnSim_CheckGougeEx(partId, tpGouge, model, toolH, &optsFail, failBuf, &repBad);
            XN_CHECK_STATUS_EQ(stBad, XN_BAD_PARAM);
            XN_CHECK_EQ(repBad.nGouge, 222);
        }
        {
            // 残料模型的包围盒是**公共头里的可写字段** ⇒ 调用方**能**在模型建出
            // 后把它改成 `NaN` ⇒ 比较式判据恒假 ⇒ **静默漏报**（D-98 的方向
            // 判据：漏报 = 过切）⇒ 必须报错（`XnStockQuery_Info` 已在**读出
            // 面**拒收，本入口再挡一层 ⇒ 出参逐字节未改写）。
            XnStockModel* poisoned = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(partId, &stockDef, arena, &poisoned));
            XN_REQUIRE_TRUE(poisoned != nullptr);
            poisoned->bbMin.x = std::numeric_limits<double>::quiet_NaN();
            XnSimReport repBad;
            PrepareReport(&repBad);
            const XnStatus stBad =
                XnSim_CheckGougeEx(partId, tpGouge, poisoned, toolH, &optsFail, failBuf, &repBad);
            XN_CHECK_STATUS_EQ(stBad, XN_BAD_PARAM);
            XN_CHECK_EQ(repBad.nGouge, 222);
        }
        {
            // **跨分区引用**：刀具句柄属其它分区 ⇒ `XN_WRONG_PARTITION`
            // （与本层 `XnSim_Run` / `XnSim_CheckClash` 同款纪律）
            XnSimReport repBad;
            PrepareReport(&repBad);
            const XnStatus stBad =
                XnSim_CheckGougeEx(partId + 1000, tpGouge, model, toolH, &optsFail, failBuf,
                                   &repBad);
            XN_CHECK_STATUS_EQ(stBad, XN_WRONG_PARTITION);
            XN_CHECK_EQ(repBad.nGouge, 222);
        }
        XN_CHECK_EQ(failBuf[0].moveIndex, 4242);   // 命中缓冲未被改写
        XN_CHECK_NEAR(failBuf[0].depth, 3.5, 0.0, "命中缓冲未被改写（容差 0）");

        /* ── ⑤ `capHits` 截断：写满即止 + `fault = XN_SIM_MEMORY`
         *    （**返回码仍是成功**；与 `Clash.cpp` / `Report.cpp` 同款口径）── */
        {
            XnSimHit truncBuf[1];
            memset(truncBuf, 0, sizeof(truncBuf));
            XnSimOpts optsTrunc = opts;
            optsTrunc.hits = truncBuf;
            optsTrunc.capHits = 1;
            XnSimReport repTrunc;
            PrepareReport(&repTrunc);
            const XnStatus stTrunc =
                XnSim_CheckGougeEx(partId, tpGouge, model, toolH, &optsTrunc, truncBuf, &repTrunc);
            XN_CHECK_STATUS_EQ(stTrunc, XN_SIM_GOUGE_FOUND);   // 返回码仍是成功
            XN_CHECK_EQ(repTrunc.nHits, 1);
            XN_CHECK_EQ(repTrunc.nGouge, 1);
            XN_CHECK_EQ(repTrunc.fault, XN_SIM_MEMORY);        // 截断留痕
            XN_CHECK_TRUE((repTrunc.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
            XN_CHECK_EQ(truncBuf[0].moveIndex, 1);
        }

        /* ── ⑥ `XnSim_Run` **接入同一内核**：残料 + 工序刀具 ⇒ 覆盖位置位，
         *    命中数 / 深度与 `XnSim_CheckGougeEx` **逐位相同** ───────────── */
        {
            XnHandle strat = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
            XnMachineOpts machOpts = MakeTestMachineOpts();
            XnHandle machH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnMachine_Create(partId, &machOpts, &machH));
            XnSetup setupOpts;
            memset(&setupOpts, 0, sizeof(setupOpts));
            setupOpts.machine = machH;
            setupOpts.part = XN_HANDLE_NULL;
            setupOpts.stock = stockDef;
            setupOpts.fixture.solid = XN_HANDLE_NULL;
            setupOpts.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
            setupOpts.fixture.clampPt = -1;
            setupOpts.fixture.active = 0;
            setupOpts.fixtureSetup = XN_HANDLE_NULL;
            setupOpts.seq = 0;
            setupOpts.name = "W99_SETUP";
            XnHandle setupH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnSetup_Create(partId, &setupOpts, &setupH));
            XnHandle groupH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnGroup_Create(partId, setupH, XN_HANDLE_NULL, &groupH));

            XnOperation opAttr;
            memset(&opAttr, 0, sizeof(opAttr));
            opAttr.number = 0;
            opAttr.strategy = strat;
            opAttr.tool = toolH;
            opAttr.group = XN_HANDLE_NULL;
            opAttr.seq = 0;
            opAttr.enabled = 1;
            opAttr.simulated = 0;
            opAttr.stockAllow = 0.0;
            opAttr.comment = nullptr;
            opAttr.skipReason = XN_SKIP_NONE;
            XnHandle opH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnOperation_Create(partId, groupH, &opAttr, &opH));

            XnSimHit runHits[8];
            memset(runHits, 0, sizeof(runHits));
            XnSimOpts optsRun = opts;
            optsRun.hits = runHits;
            optsRun.capHits = 8;
            optsRun.checkHolder = 0;   // 刀柄检查不在请求集内 ⇒ 不计入 nSkipped
            XnSimReport repRun;
            PrepareReport(&repRun);
            const XnStatus stRun =
                XnSim_Run(partId, opH, tpGouge, XN_HANDLE_NULL, &optsRun, model, &repRun);
            XN_CHECK_STATUS(stRun);
            XN_CHECK_TRUE((repRun.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
            XN_CHECK_EQ(repRun.nGouge, 3);
            XN_CHECK_EQ(repRun.nHits, 3);
            XN_CHECK_NEAR(repRun.maxGouge, 4.0, 0.0, "Run 与 CheckGougeEx 同内核（容差 0）");
            XN_CHECK_EQ(runHits[0].moveIndex, 1);
            XN_CHECK_NEAR(runHits[0].depth, 4.0, 0.0, "Run 与 CheckGougeEx 同内核（容差 0）");
            /* 其余两类仍未执行 ⇒ 计入 `nSkipped`、覆盖位**不置位**（D-18） */
            XN_CHECK_EQ(repRun.nSkipped, 2);
            XN_CHECK_EQ(repRun.coverage & ~static_cast<uint32_t>(XN_CLASHCOV_GOUGE_STOCK), 0u);

            /* **反向判据**：Run **不给**残料模型 ⇒ 该类**未执行** ⇒ 覆盖位
             * **不置位**（"没检查"绝不冒充"检查过且没问题"） */
            XnSimReport repNoStock;
            PrepareReport(&repNoStock);
            const XnStatus stNoStock =
                XnSim_Run(partId, opH, tpGouge, XN_HANDLE_NULL, &optsRun, nullptr, &repNoStock);
            XN_CHECK_STATUS(stNoStock);
            XN_CHECK_EQ(repNoStock.coverage, 0u);
            XN_CHECK_EQ(repNoStock.nGouge, 0);

            /* ── ★ W231：**热路径输出的逐位不变**契约（`XnSim_Run` 留在原 TU，
             *    但它的**代码生成形态**被 W231 的 TU 拆分改变 ⇒ 宿主可见量必须
             *    **逐位**不变）——用「同一输入再跑一次 ⇒ 三处 `memcmp` 全 0」
             *    把这条契约钉在**既有用例**里（不新增用例名）。
             *    ⚠️ 行为保持型优化的判别力**不是**"变异树变红"（改回去本就该
             *    行为不变）⇒ 它的判据是"输出逐字节不变 ＋ 确定性计数器回落"
             *    （23 篇 D-223 的正式条款）。本断言负责前半句。 ────────────── */
            {
                XnSimHit runHits2[8];
                memset(runHits2, 0, sizeof(runHits2));
                XnSimOpts optsRun2 = optsRun;
                optsRun2.hits = runHits2;
                optsRun2.capHits = 8;
                XnSimReport repRun2;
                PrepareReport(&repRun2);
                const XnStatus stRun2 =
                    XnSim_Run(partId, opH, tpGouge, XN_HANDLE_NULL, &optsRun2, model, &repRun2);
                XN_CHECK_STATUS(stRun2);
                XN_CHECK_EQ(memcmp(&repRun, &repRun2, sizeof(repRun)), 0);   // 报告逐字节相同
                XN_CHECK_EQ(memcmp(runHits, runHits2, sizeof(runHits)), 0);   // 命中逐字节相同
            }
        }

        /* ══════════════════════════════════════════════════════════════════════
         * **W112-A：多工位刀路的"全检语义"披露**（D-18 的收紧 / D-98 方向判据）
         *
         * **为什么并入本用例**：新增用例名须经 `tests/Framework/TestMain.cpp` 的
         * **声明清单**（**不在本组路权**；该清单与 `XN_TEST` 注册表**双向校验**，
         * 不一致即红）⇒ 并入**已登记**用例可让判据**本轮即执行**。
         *
         * **判别数据**：刀路与 ① 的 `tpGouge` **几何逐条相同**（11 条 Move），
         * **只多**一条 `XN_LINK_STATION` 标记（落在序号 1 那条**真越界**的切削
         * Move 上 ⇒ 标记所在 Move **自身照常参与**判定）⇒ **唯一的变量**是
         * "是不是多工位"。
         *
         * **三条硬判据**：
         *   ① **单工位（零标记）⇒ 逐字段与改动前基线相同**（覆盖位 / `nSkipped` /
         *      命中集合 / 错误码**一个都不许动**）；
         *   ② **多工位 ⇒ `XN_CLASHCOV_GOUGE_STOCK` 不置位**（"没判全"绝不读成
         *      "已检且干净"）且 **`nSkipped` 比单工位多 1**（能力缺失：缺每工位的
         *      包络与刃径；计数是**项**不是**工位数**）；
         *   ③ **命中照常产出**（保守方向 D-98：宁可多报不可漏报 ⇒ **不因不置
         *      覆盖位就连命中一起吞掉**）。
         * ══════════════════════════════════════════════════════════════════════ */
        {
            // ── ① 单工位（零标记）：**逐字段**钉死"改动前基线" ─────────────
            // 判据取 `rep`（上面 ① 那次单工位调用的产物）与**字面期望值**逐字段
            // 比对 ⇒ 覆盖位 / `nSkipped` / 命中集合 / 错误码**全部**与改动前相同。
            XN_CHECK_EQ(rep.fault, XN_SIM_OK);
            XN_CHECK_EQ(rep.nHits, 3);
            XN_CHECK_EQ(rep.nGouge, 3);
            XN_CHECK_EQ(rep.nClash, 0);
            XN_CHECK_NEAR(rep.maxGouge, 4.0, 0.0, "单工位基线：最大过切深度（容差 0）");
            XN_CHECK_NEAR(rep.cutTimeSec, 0.0, 0.0, "单工位基线：切削工时（容差 0）");
            XN_CHECK_NEAR(rep.totalTimeSec, 0.0, 0.0, "单工位基线：总工时（容差 0）");
            XN_CHECK_NEAR(rep.removedVol, 0.0, 0.0, "单工位基线：去除体积（容差 0）");
            XN_CHECK_NEAR(rep.stockLeft, 0.0, 0.0, "单工位基线：剩余体积（容差 0）");
            XN_CHECK_NEAR(rep.toolLifePct, 0.0, 0.0, "单工位基线：刀具寿命（容差 0）");
            XN_CHECK_EQ(static_cast<long long>(rep.coverage),
                        static_cast<long long>(XN_CLASHCOV_GOUGE_STOCK));
            XN_CHECK_EQ(rep.nSkipped, 1);   // 只因"工件成品面"那一类未执行
            XN_CHECK_EQ(rep.nAirMoves, 0);
            XN_CHECK_NEAR(rep.airTimeSec, 0.0, 0.0, "单工位基线：空切工时（容差 0）");
            XN_CHECK_EQ(rep.nSpeedCapped, 0);
            const int32_t baseSkipped = rep.nSkipped;   // 单工位基线计数（供 ② 比对）

            // ── ② 多工位（IR 含 `XN_LINK_STATION` 标记）────────────────────
            XnToolpath* tpStation = nullptr;
            XN_CHECK_STATUS(MakeStationToolpath(arena, gSpecs, 11, 1, &tpStation));
            XN_REQUIRE_TRUE(tpStation != nullptr);
            XN_CHECK_EQ(XnToolpath_Count(tpStation), 11);   // 几何与单工位**逐条相同**
            // 标记真的进了 IR（否则本段测的就不是"多工位"）
            {
                const XnMove* mvMark = nullptr;
                XN_CHECK_STATUS(XnToolpath_At(tpStation, 1, &mvMark));
                XN_REQUIRE_TRUE(mvMark != nullptr);
                XN_CHECK_EQ(static_cast<long long>(mvMark->link),
                            static_cast<long long>(XN_LINK_STATION));
            }

            XnSimHit hitsStation[8];
            memset(hitsStation, 0, sizeof(hitsStation));
            XnSimOpts optsStation = opts;
            optsStation.hits = hitsStation;
            optsStation.capHits = 8;
            XnSimReport repStation;
            PrepareReport(&repStation);
            const XnStatus stStation =
                XnSim_CheckGougeEx(partId, tpStation, model, toolH, &optsStation, hitsStation,
                                   &repStation);
            // **③ 命中照常产出**（保守方向 D-98）：多工位**不吞命中**
            XN_CHECK_STATUS_EQ(stStation, XN_SIM_GOUGE_FOUND);
            XN_CHECK_EQ(repStation.nGouge, 3);
            XN_CHECK_EQ(repStation.nHits, 3);
            XN_CHECK_NEAR(repStation.maxGouge, 4.0, 0.0, "多工位：最大过切深度（容差 0）");
            XN_CHECK_EQ(repStation.fault, XN_SIM_OK);
            // 命中集合与单工位**逐条相同**（同一几何 ⇒ 同一判据集合）
            XN_CHECK_EQ(hitsStation[0].moveIndex, hits[0].moveIndex);
            XN_CHECK_EQ(hitsStation[1].moveIndex, hits[1].moveIndex);
            XN_CHECK_EQ(hitsStation[2].moveIndex, hits[2].moveIndex);
            XN_CHECK_NEAR(hitsStation[0].depth, hits[0].depth, 0.0, "多工位：命中深度一致（容差 0）");
            XN_CHECK_NEAR(hitsStation[1].depth, hits[1].depth, 0.0, "多工位：命中深度一致（容差 0）");
            XN_CHECK_NEAR(hitsStation[2].depth, hits[2].depth, 0.0, "多工位：命中深度一致（容差 0）");
            XN_CHECK_NEAR(hitsStation[0].pt.x, hits[0].pt.x, 0.0, "多工位：命中位置一致（容差 0）");
            // **② 覆盖位不置位**（"没判全"绝不读成"已检且干净"，D-18）
            XN_CHECK_EQ(static_cast<long long>(repStation.coverage &
                                              static_cast<uint32_t>(XN_CLASHCOV_GOUGE_STOCK)),
                        0);
            XN_CHECK_EQ(static_cast<long long>(repStation.coverage), 0);
            // **② `nSkipped` 比单工位多 1**（能力缺失：缺每工位的包络与刃径）
            XN_CHECK_EQ(repStation.nSkipped, baseSkipped + 1);
            XN_CHECK_EQ(repStation.nSkipped, 2);   // 既有那 1 项（成品面）**仍在** ⇒ 合计 ≥ 2

            // ── ③ `XnSim_Run` **同一内核** ⇒ 同一口径（多工位也不置覆盖位）──
            {
                XnHandle strat = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
                XnMachineOpts machOpts = MakeTestMachineOpts();
                XnHandle machH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnMachine_Create(partId, &machOpts, &machH));
                XnSetup setupOpts;
                memset(&setupOpts, 0, sizeof(setupOpts));
                setupOpts.machine = machH;
                setupOpts.stock = stockDef;
                setupOpts.fixture.solid = XN_HANDLE_NULL;
                setupOpts.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
                setupOpts.fixture.clampPt = -1;
                setupOpts.fixture.active = 0;
                setupOpts.fixtureSetup = XN_HANDLE_NULL;
                setupOpts.seq = 0;
                setupOpts.name = "W112A_SETUP";
                XnHandle setupH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnSetup_Create(partId, &setupOpts, &setupH));
                XnHandle groupH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnGroup_Create(partId, setupH, XN_HANDLE_NULL, &groupH));
                XnOperation opAttr;
                memset(&opAttr, 0, sizeof(opAttr));
                opAttr.number = 0;
                opAttr.strategy = strat;
                opAttr.tool = toolH;
                opAttr.group = XN_HANDLE_NULL;
                opAttr.seq = 0;
                opAttr.enabled = 1;
                opAttr.simulated = 0;
                opAttr.stockAllow = 0.0;
                opAttr.comment = nullptr;
                opAttr.skipReason = XN_SKIP_NONE;
                XnHandle opH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnOperation_Create(partId, groupH, &opAttr, &opH));

                XnSimHit runHitsStation[8];
                memset(runHitsStation, 0, sizeof(runHitsStation));
                XnSimOpts optsRunStation = opts;
                optsRunStation.hits = runHitsStation;
                optsRunStation.capHits = 8;
                optsRunStation.checkHolder = 0;   // 刀柄检查不在请求集内 ⇒ 不计入 nSkipped
                XnSimReport repRunStation;
                PrepareReport(&repRunStation);
                const XnStatus stRunStation = XnSim_Run(partId, opH, tpStation, XN_HANDLE_NULL,
                                                         &optsRunStation, model, &repRunStation);
                XN_CHECK_STATUS(stRunStation);
                XN_CHECK_EQ(repRunStation.nGouge, 3);          // 命中**照常产出**
                XN_CHECK_EQ(repRunStation.nHits, 3);
                XN_CHECK_EQ(static_cast<long long>(repRunStation.coverage &
                                                  static_cast<uint32_t>(XN_CLASHCOV_GOUGE_STOCK)),
                            0);
                // 单工位 `Run` 的 `nSkipped` = 2（材料 + 成品面）⇒ 多工位 = 3
                XN_CHECK_EQ(repRunStation.nSkipped, 3);
                XN_CHECK_EQ(runHitsStation[0].moveIndex, 1);
            }
        }

        /* ══════════════════════════════════════════════════════════════════════
         * **W123：逐工位的过切校核**（`XnSim_CheckGougeStations`）
         *
         * **为什么并入本用例**：新增用例名须经 `tests/Framework/TestMain.cpp` 的
         * **声明清单**（**不在本组路权**）⇒ 并入**已登记**用例可让判据**本轮即执行**。
         *
         * **判别数据**（**两个工位、两份不同的包络、两把不同的刀**）：
         *   · 工位 0 的毛坯 = 块 20×20×10、原点 (0,0,0) ⇒ `bbMin = (-10,-10,0)`、
         *     `bbMax = (10,10,10)`；工位 0 的刀 = 刃径 4 mm ⇒ **r = 2 mm**；
         *   · 工位 1 的毛坯 = 块 20×20×10、原点 (20,0,0) ⇒ `bbMin = (10,-10,0)`、
         *     `bbMax = (30,10,10)`；工位 1 的刀 = 刃径 8 mm ⇒ **r = 4 mm**；
         *   · 刀路 4 条 Move，**工位标记落在序号 0 与 2** ⇒ 工位 0 = Move 0..1、
         *     工位 1 = Move 2..3（工位号 = 标记出现序，0 起）。
         *
         * **关键判别（"逐工位"的价值所在）**：**用一份包络**判**不可能**得到这个
         * 结果——若两个工位共用工位 0 的包络与刃径，工位 1 的 Move 2（x = 25）会
         * **也**越界 ⇒ 命中数会是 (1, 2) / 合计 3；**逐工位**判则是 **(1, 1) /
         * 合计 2**，命中的 `moveIndex` 是 {1, 3}（不是 {1, 2, 3}）⇒ 本组断言**对
         * "是否真的各判各的"敏感**。
         * ══════════════════════════════════════════════════════════════════════ */
        {
            // ── 两份**不同**的毛坯（包围盒不同 ⇒ 判别的前提）──────────────
            XnStock stockSt0 = MakeBlockStock();            // 原点 (0,0,0)
            XnStock stockSt1 = MakeBlockStock();            // 原点 (20,0,0) ⇒ 平移 20 mm
            stockSt1.frame.origin = XnVec3{ 20.0, 0.0, 0.0 };
            XnStockModel* modelSt0 = nullptr;
            XnStockModel* modelSt1 = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(partId, &stockSt0, arena, &modelSt0));
            XN_CHECK_STATUS(XnStockModel_Create(partId, &stockSt1, arena, &modelSt1));
            XN_REQUIRE_TRUE(modelSt0 != nullptr);
            XN_REQUIRE_TRUE(modelSt1 != nullptr);
            {
                // 自证两份包围盒**确实不同**（否则下面的判别是空的）
                XnStockModelInfo iSt0 = {};
                iSt0.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
                XnStockModelInfo iSt1 = {};
                iSt1.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
                XN_CHECK_STATUS(XnStockQuery_Info(modelSt0, &iSt0));
                XN_CHECK_STATUS(XnStockQuery_Info(modelSt1, &iSt1));
                XN_CHECK_NEAR(iSt0.bbMax.x, 10.0, 0.0, "工位 0 毛坯 +X 界（容差 0）");
                XN_CHECK_NEAR(iSt1.bbMin.x, 10.0, 0.0, "工位 1 毛坯 −X 界（容差 0）");
                XN_CHECK_NEAR(iSt1.bbMax.x, 30.0, 0.0, "工位 1 毛坯 +X 界（容差 0）");
            }
            // ── 工位 1 的刀（**刃径不同** ⇒ 8 mm ⇒ r = 4 mm）─────────────────
            XnToolOpts toolOptsSt1;
            memset(&toolOptsSt1, 0, sizeof(toolOptsSt1));
            toolOptsSt1.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
            toolOptsSt1.number = 2;
            toolOptsSt1.kind = XN_TOOL_MILL;
            toolOptsSt1.geom = XN_GEOM_FLAT;
            toolOptsSt1.dia = 8.0;
            toolOptsSt1.cornerR = 0.0;
            toolOptsSt1.fluteLen = 30;
            toolOptsSt1.fluteZ = 3;
            XnHandle toolHSt1 = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnTool_Create(partId, &toolOptsSt1, &toolHSt1));

            // ── 刀路：4 条 Move，**两个**工位标记（序号 0 与 2）──────────────
            const MoveSpec stSpecs[4] = {
                // 0  **工位 0 的标记** + 在工位 0 的毛坯内 ⇒ 不命中
                { XN_MOVE_FEED, XnVec3{ -5.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                // 1  工位 0 的刀位：+X 侧越出 4 mm（12+2−10）⇒ **命中**（工位 0）
                { XN_MOVE_FEED, XnVec3{ 12.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                // 2  **工位 1 的标记** + 在工位 1 的毛坯内（25+4 ≤ 30）⇒ 不命中
                { XN_MOVE_FEED, XnVec3{ 25.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                // 3  工位 1 的刀位：+X 侧越出 6 mm（32+4−30）⇒ **命中**（工位 1）
                { XN_MOVE_FEED, XnVec3{ 32.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            const int32_t stMarks[2] = { 0, 2 };
            XnToolpath* tpStations = nullptr;
            XN_CHECK_STATUS(MakeMultiStationToolpath(arena, stSpecs, 4, stMarks, 2, &tpStations));
            XN_REQUIRE_TRUE(tpStations != nullptr);
            XN_CHECK_EQ(XnToolpath_Count(tpStations), 4);
            {
                // 标记真的进了 IR（否则本段测的就不是"多工位"）
                const XnMove* mvMark0 = nullptr;
                const XnMove* mvMark2 = nullptr;
                XN_CHECK_STATUS(XnToolpath_At(tpStations, 0, &mvMark0));
                XN_CHECK_STATUS(XnToolpath_At(tpStations, 2, &mvMark2));
                XN_REQUIRE_TRUE(mvMark0 != nullptr);
                XN_REQUIRE_TRUE(mvMark2 != nullptr);
                XN_CHECK_EQ(static_cast<long long>(mvMark0->link),
                            static_cast<long long>(XN_LINK_STATION));
                XN_CHECK_EQ(static_cast<long long>(mvMark2->link),
                            static_cast<long long>(XN_LINK_STATION));
            }

            // ── 逐工位输入（**每工位一份**包络 + **一把**刀）─────────────────
            XnGougeStation stIn[2];
            memset(stIn, 0, sizeof(stIn));
            stIn[0].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
            stIn[0].station = 0;
            stIn[0].stock = modelSt0;
            stIn[0].tool = toolH;        // 刃径 4 mm ⇒ r = 2 mm
            stIn[1].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
            stIn[1].station = 1;
            stIn[1].stock = modelSt1;
            stIn[1].tool = toolHSt1;     // 刃径 8 mm ⇒ r = 4 mm

            // ── ① **各判各的**：两工位各自命中自己那段 ───────────────────────
            XnGougeStationResult stOut[2];
            memset(stOut, 0, sizeof(stOut));
            XnSimHit stHits[8];
            memset(stHits, 0, sizeof(stHits));
            XnSimReport stRep;
            PrepareReport(&stRep);
            const XnStatus stCall =
                XnSim_CheckGougeStations(partId, tpStations, stIn, 2, stOut, 2,
                                         stHits, 8, &stRep);
            XN_CHECK_STATUS_EQ(stCall, XN_SIM_GOUGE_FOUND);   // **命中不是失败**
            XN_CHECK_EQ(stOut[0].judged, 1);
            XN_CHECK_EQ(stOut[1].judged, 1);
            XN_CHECK_EQ(stOut[0].station, 0);
            XN_CHECK_EQ(stOut[1].station, 1);
            XN_CHECK_EQ(stOut[0].structSize,
                        static_cast<int32_t>(sizeof(XnGougeStationResult)));
            XN_CHECK_EQ(stOut[1].structSize,
                        static_cast<int32_t>(sizeof(XnGougeStationResult)));
            XN_CHECK_EQ(stOut[0].nGouge, 1);      // 工位 0 只命中**自己那段**的 Move 1
            XN_CHECK_EQ(stOut[1].nGouge, 1);      // 工位 1 只命中**自己那段**的 Move 3
            XN_CHECK_NEAR(stOut[0].maxGouge, 4.0, 0.0, "工位 0 的最大过切深度（容差 0）");
            XN_CHECK_NEAR(stOut[1].maxGouge, 6.0, 0.0, "工位 1 的最大过切深度（容差 0）");
            // ── ② **全部工位都判过** ⇒ 覆盖位**置位**（"全检语义"兑现）──────
            XN_CHECK_TRUE((stRep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
            XN_CHECK_EQ(static_cast<long long>(stRep.coverage),
                        static_cast<long long>(XN_CLASHCOV_GOUGE_STOCK));
            // ── ⑤ 命中照常产出：`moveIndex` = **整条 IR 里的下标** ────────────
            XN_CHECK_EQ(stRep.nGouge, 2);
            XN_CHECK_EQ(stRep.nHits, 2);
            XN_CHECK_NEAR(stRep.maxGouge, 6.0, 0.0, "汇总最大过切深度（容差 0）");
            XN_CHECK_EQ(stHits[0].moveIndex, 1);
            XN_CHECK_EQ(stHits[1].moveIndex, 3);
            XN_CHECK_EQ(stHits[0].target, XN_SIM_STOCK);        // 命中对象：**毛坯**
            XN_CHECK_EQ(stHits[1].kind, XN_HIT_CUTTING_EDGE);   // 命中部位：**切削刃口**
            XN_CHECK_NEAR(stHits[0].depth, 4.0, 0.0, "工位 0 命中的深度（容差 0）");
            XN_CHECK_NEAR(stHits[1].depth, 6.0, 0.0, "工位 1 命中的深度（容差 0）");
            XN_CHECK_NEAR(stHits[0].pt.x, 14.0, 0.0, "工位 0 命中位置 = 刀刃包络 +X 极值（容差 0）");
            XN_CHECK_NEAR(stHits[1].pt.x, 36.0, 0.0, "工位 1 命中位置 = 刀刃包络 +X 极值（容差 0）");
            XN_CHECK_EQ(stRep.fault, XN_SIM_OK);
            // `nSkipped` = 1（"工件成品面"那一类）+ 0（全部工位都判过）
            XN_CHECK_EQ(stRep.nSkipped, 1);

            /* **反向判据（判别性）**：用**一份**包络判**同一条刀路** ⇒ 结果**不同**
             *（工位 1 的 Move 2 也会越界 ⇒ 3 条命中、覆盖位**不置位**）⇒ 证明
             * "逐工位"确实**各判各的**（一份包络时**不可能**得到上面的结果）。 */
            {
                XnSimHit oneHits[8];
                memset(oneHits, 0, sizeof(oneHits));
                XnSimOpts oneOpts = opts;
                oneOpts.hits = oneHits;
                oneOpts.capHits = 8;
                XnSimReport oneRep;
                PrepareReport(&oneRep);
                const XnStatus stOne =
                    XnSim_CheckGougeEx(partId, tpStations, modelSt0, toolH, &oneOpts, oneHits,
                                       &oneRep);
                XN_CHECK_STATUS_EQ(stOne, XN_SIM_GOUGE_FOUND);
                XN_CHECK_EQ(oneRep.nGouge, 3);            // 一份包络 ⇒ 3 条命中
                XN_CHECK_EQ(oneRep.nGouge, stRep.nGouge + 1);   // **逐工位**少 1 条
                XN_CHECK_EQ(static_cast<long long>(oneRep.coverage &
                                                   static_cast<uint32_t>(XN_CLASHCOV_GOUGE_STOCK)),
                            0);                          // 一份包络 ⇒ 覆盖位**不置位**
            }

            // ── ③ **某工位缺包络** ⇒ 该工位未判、覆盖位**不置位**、其它工位照判 ──
            {
                XnGougeStation miss[2];
                memcpy(miss, stIn, sizeof(miss));
                miss[0].stock = nullptr;      // 工位 0 缺毛坯包络 ⇒ 该工位**不判**
                XnGougeStationResult missOut[2];
                memset(missOut, 0, sizeof(missOut));
                XnSimHit missHits[8];
                memset(missHits, 0, sizeof(missHits));
                XnSimReport missRep;
                PrepareReport(&missRep);
                const XnStatus stMiss =
                    XnSim_CheckGougeStations(partId, tpStations, miss, 2, missOut, 2,
                                             missHits, 8, &missRep);
                XN_CHECK_STATUS_EQ(stMiss, XN_SIM_GOUGE_FOUND);
                // 工位 0 **未判** ⇒ 它的刀位**不判**（**不得**读成"干净"）
                XN_CHECK_EQ(missOut[0].judged, 0);
                XN_CHECK_EQ(missOut[0].nGouge, 0);
                XN_CHECK_NEAR(missOut[0].maxGouge, 0.0, 0.0, "未判工位 ⇒ 深度 0（容差 0）");
                // 工位 1 **照判**（不因一个工位缺资料就整体不判）
                XN_CHECK_EQ(missOut[1].judged, 1);
                XN_CHECK_EQ(missOut[1].nGouge, 1);
                XN_CHECK_NEAR(missOut[1].maxGouge, 6.0, 0.0, "其它工位照判（容差 0）");
                // 汇总覆盖位**不置位**（"没判全"绝不读成"已检且干净"，D-18）
                XN_CHECK_EQ(static_cast<long long>(missRep.coverage &
                                                   static_cast<uint32_t>(XN_CLASHCOV_GOUGE_STOCK)),
                            0);
                XN_CHECK_EQ(static_cast<long long>(missRep.coverage), 0);
                XN_CHECK_TRUE(missRep.nSkipped >= 1);
                XN_CHECK_EQ(missRep.nSkipped, 2);   // 1（成品面）+ 1（未判工位）
                // 命中**照常产出**（保守方向 D-98）：工位 1 的命中**仍在**
                XN_CHECK_EQ(missRep.nGouge, 1);
                XN_CHECK_EQ(missHits[0].moveIndex, 3);
            }

            // ── ④ `stations[k].station` 与工位号不匹配 ⇒ `XN_BAD_PARAM`，
            //    出参（`rep` / `out` / 命中缓冲）**逐字节未改写** ──────────────
            {
                XnGougeStation bad[2];
                memcpy(bad, stIn, sizeof(bad));
                bad[1].station = 5;          // ≠ 工位号 1 ⇒ 不一致
                XnGougeStationResult badOut[2];
                memset(badOut, 0, sizeof(badOut));
                badOut[0].station = 777;     // 哨兵
                XnSimHit badHits[2];
                memset(badHits, 0, sizeof(badHits));
                badHits[0].moveIndex = 4242;
                XnSimReport badRep;
                PrepareReport(&badRep);
                const XnStatus stBad =
                    XnSim_CheckGougeStations(partId, tpStations, bad, 2, badOut, 2,
                                             badHits, 2, &badRep);
                XN_CHECK_STATUS_EQ(stBad, XN_BAD_PARAM);
                XN_CHECK_EQ(badRep.nGouge, 222);                        // 哨兵未被改写
                XN_CHECK_NEAR(badRep.maxGouge, -7.5, 0.0, "失败路径不改写调用方出参（容差 0）");
                XN_CHECK_EQ(static_cast<long long>(badRep.coverage), 0x5A5A5A5AL);
                XN_CHECK_EQ(badOut[0].station, 777);                    // 哨兵未被改写
                XN_CHECK_EQ(badHits[0].moveIndex, 4242);                // 命中缓冲未被改写
            }

            // ── ⑦ **确定性**（P6）：同一输入连跑两次 ⇒ **逐字节**相同 ─────────
            {
                XnGougeStationResult out2[2];
                memset(out2, 0, sizeof(out2));
                XnSimHit hits2[8];
                memset(hits2, 0, sizeof(hits2));
                XnSimReport rep2;
                PrepareReport(&rep2);
                const XnStatus st2 =
                    XnSim_CheckGougeStations(partId, tpStations, stIn, 2, out2, 2,
                                             hits2, 8, &rep2);
                XN_CHECK_STATUS_EQ(st2, XN_SIM_GOUGE_FOUND);
                XN_CHECK_EQ(memcmp(stOut, out2, sizeof(stOut)), 0);      // 逐工位结果逐字节相同
                XN_CHECK_EQ(memcmp(stHits, hits2, sizeof(stHits)), 0);  // 命中集合逐字节相同
                XN_CHECK_EQ(memcmp(&stRep, &rep2, sizeof(stRep)), 0);   // 汇总报告逐字节相同
            }

            // ── ⑥ **旧入口 `XnSim_CheckGougeEx` 行为逐字段不变**：再跑一次单工位
            //    调用 ⇒ 与本用例上半段（W112-A 记录的基线）**逐字节**相同
            //    （本波**未改**旧入口，也**未改**它共用的内核）────────────────
            {
                XnSimHit oldHits2[8];
                memset(oldHits2, 0, sizeof(oldHits2));
                XnSimOpts oldOpts = opts;
                oldOpts.hits = oldHits2;
                oldOpts.capHits = 8;
                XnSimReport oldRep2;
                PrepareReport(&oldRep2);
                const XnStatus stOld =
                    XnSim_CheckGougeEx(partId, tpGouge, model, toolH, &oldOpts, oldHits2, &oldRep2);
                XN_CHECK_STATUS_EQ(stOld, XN_SIM_GOUGE_FOUND);
                XN_CHECK_EQ(memcmp(&rep, &oldRep2, sizeof(rep)), 0);     // 基线逐字节相同
                XN_CHECK_EQ(memcmp(hits, oldHits2, sizeof(hits)), 0);   // 命中集合逐字节相同
                XN_CHECK_EQ(rep.nSkipped, 1);                            // 基线计数不变
                XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
            }
        }

        /* ══════════════════════════════════════════════════════════════════════
         * **W131：门面级的多工位过切校核**（`XnSim_RunStations`）
         *
         * **为什么并入本用例**：新增用例名须经 `tests/Framework/TestMain.cpp` 的
         * **声明清单**（**不在本组路权**）⇒ 并入**已登记**用例可让判据**本轮即执行**。
         *
         * **判别数据**（与 W123 **同一套**：两个工位、两份不同的毛坯包络、两把不
         * 同刃径的刀）：工位 0 = 块 20×20×10、原点 (0,0,0) ⇒ `bbMin = (-10,-10,0)`、
         * `bbMax = (10,10,10)`，刀刃径 4 mm ⇒ **r = 2**；工位 1 = 同尺寸、原点
         * (20,0,0) ⇒ `bbMin = (10,-10,0)`、`bbMax = (30,10,10)`，刀刃径 8 mm ⇒
         * **r = 4**；刀路 4 条 Move、**工位标记落在序号 0 与 2** ⇒ 工位 0 =
         * Move 0..1、工位 1 = Move 2..3。
         *
         * **关键判别**：用**一份**包络判**同一条刀路**会得到 **3** 条命中（工位 1
         * 的 Move 2 也越界）⇒ **逐工位**判是 **2** 条（各 1 条）⇒ 断言**对"是否
         * 真的各判各的"敏感**。
         * ══════════════════════════════════════════════════════════════════════ */
        {
            // ── 两份**不同**的毛坯（包围盒不同 ⇒ 判别的前提）──────────────
            XnStock stockSt0 = MakeBlockStock();            // 原点 (0,0,0)
            XnStock stockSt1 = MakeBlockStock();            // 原点 (20,0,0) ⇒ 平移 20 mm
            stockSt1.frame.origin = XnVec3{ 20.0, 0.0, 0.0 };
            XnStockModel* modelSt0 = nullptr;
            XnStockModel* modelSt1 = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(partId, &stockSt0, arena, &modelSt0));
            XN_CHECK_STATUS(XnStockModel_Create(partId, &stockSt1, arena, &modelSt1));
            XN_REQUIRE_TRUE(modelSt0 != nullptr);
            XN_REQUIRE_TRUE(modelSt1 != nullptr);

            // ── 工位 1 的刀（**刃径不同** ⇒ 8 mm ⇒ r = 4 mm；刀号 3 避开他组）──
            XnToolOpts toolOptsSt1;
            memset(&toolOptsSt1, 0, sizeof(toolOptsSt1));
            toolOptsSt1.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
            toolOptsSt1.number = 3;
            toolOptsSt1.kind = XN_TOOL_MILL;
            toolOptsSt1.geom = XN_GEOM_FLAT;
            toolOptsSt1.dia = 8.0;
            toolOptsSt1.cornerR = 0.0;
            toolOptsSt1.fluteLen = 30;
            toolOptsSt1.fluteZ = 3;
            XnHandle toolHSt1 = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnTool_Create(partId, &toolOptsSt1, &toolHSt1));

            // ── 刀路：4 条 Move，**两个**工位标记（序号 0 与 2）──────────────
            const MoveSpec wSpecs[4] = {
                // 0  **工位 0 的标记** + 在工位 0 的毛坯内 ⇒ 不命中
                { XN_MOVE_FEED, XnVec3{ -5.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                // 1  工位 0 的刀位：+X 侧越出 4 mm（12+2−10）⇒ **命中**（工位 0）
                { XN_MOVE_FEED, XnVec3{ 12.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                // 2  **工位 1 的标记** + 在工位 1 的毛坯内（25+4 ≤ 30）⇒ 不命中
                { XN_MOVE_FEED, XnVec3{ 25.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                // 3  工位 1 的刀位：+X 侧越出 6 mm（32+4−30）⇒ **命中**（工位 1）
                { XN_MOVE_FEED, XnVec3{ 32.0, 0.0, 5.0 }, XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            const int32_t wMarks[2] = { 0, 2 };
            XnToolpath* tpW = nullptr;
            XN_CHECK_STATUS(MakeMultiStationToolpath(arena, wSpecs, 4, wMarks, 2, &tpW));
            XN_REQUIRE_TRUE(tpW != nullptr);
            XN_CHECK_EQ(XnToolpath_Count(tpW), 4);

            // ── 逐工位输入（**每工位一份**包络 + **一把**刀）─────────────────
            XnGougeStation wIn[2];
            memset(wIn, 0, sizeof(wIn));
            wIn[0].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
            wIn[0].station = 0;
            wIn[0].stock = modelSt0;
            wIn[0].tool = toolH;        // 刃径 4 mm ⇒ r = 2 mm
            wIn[1].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
            wIn[1].station = 1;
            wIn[1].stock = modelSt1;
            wIn[1].tool = toolHSt1;     // 刃径 8 mm ⇒ r = 4 mm

            // ── ① **各判各的**（门面级）+ ② **覆盖位兑现** ──────────────────
            XnGougeStationResult wOut[2];
            memset(wOut, 0, sizeof(wOut));
            XnSimHit wHits[8];
            memset(wHits, 0, sizeof(wHits));
            XnSimReport wRep;
            PrepareReport(&wRep);
            XnSimOpts wOpts = opts;      // `voxel` 合法 / `parallel = 1` / `checkHolder = 0`
            wOpts.hits = wHits;
            wOpts.capHits = 8;
            XnSimStationsReq wReq;
            MakeStationsReq(&wReq, partId, XN_HANDLE_NULL, tpW, &wOpts, wIn, 2, nullptr,
                            wOut, 2, &wRep);
            const XnStatus stW = XnSim_RunStations(&wReq);
            XN_CHECK_STATUS(stW);   // **命中不是失败**（门面口径：走 `rep->nGouge`）
            XN_CHECK_EQ(wOut[0].judged, 1);
            XN_CHECK_EQ(wOut[1].judged, 1);
            XN_CHECK_EQ(wOut[0].station, 0);
            XN_CHECK_EQ(wOut[1].station, 1);
            XN_CHECK_EQ(wOut[0].nGouge, 1);   // 工位 0 只命中**自己那段**的 Move 1
            XN_CHECK_EQ(wOut[1].nGouge, 1);   // 工位 1 只命中**自己那段**的 Move 3
            XN_CHECK_NEAR(wOut[0].maxGouge, 4.0, 0.0, "工位 0 的最大过切深度（容差 0）");
            XN_CHECK_NEAR(wOut[1].maxGouge, 6.0, 0.0, "工位 1 的最大过切深度（容差 0）");
            // ── ② **覆盖位兑现**（"全检语义"在**门面级**首次**可兑现**）──────
            XN_CHECK_TRUE((wRep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);
            XN_CHECK_EQ(static_cast<long long>(wRep.coverage),
                        static_cast<long long>(XN_CLASHCOV_GOUGE_STOCK));
            XN_CHECK_EQ(wRep.nGouge, 2);
            XN_CHECK_EQ(wRep.nHits, 2);
            XN_CHECK_NEAR(wRep.maxGouge, 6.0, 0.0, "汇总最大过切深度（容差 0）");
            XN_CHECK_EQ(wHits[0].moveIndex, 1);
            XN_CHECK_EQ(wHits[1].moveIndex, 3);
            XN_CHECK_EQ(wHits[0].target, XN_SIM_STOCK);        // 命中对象：**毛坯**
            XN_CHECK_EQ(wHits[1].kind, XN_HIT_CUTTING_EDGE);   // 命中部位：**切削刃口**
            XN_CHECK_NEAR(wHits[0].depth, 4.0, 0.0, "工位 0 命中的深度（容差 0）");
            XN_CHECK_NEAR(wHits[1].depth, 6.0, 0.0, "工位 1 命中的深度（容差 0）");
            // `nSkipped` = 2（材料 + "工件成品面"；`checkHolder = 0` ⇒ 碰撞不在请求集内）
            XN_CHECK_EQ(wRep.nSkipped, 2);
            XN_CHECK_EQ(wRep.fault, XN_SIM_OTHER);   // 部分未执行 ⇒ 报告不完整

            /* ── ★ W231：**被搬走的那个入口**的输出逐位不变契约 ────────────────
             *  W231 把 `XnSim_RunStations` 从 `src/Sim/Sim.cpp` 搬到独立 TU
             *  （`src/Sim/SimStations.cpp`）⇒ **搬的是实现，不是语义**
             *  ⇒ 宿主可见的每一个量必须**逐位**不变。本组断言分三层：
             *   ① **IEEE-754 位模式钉死**（不只是"数值相等"，而是**位**相等）：
             *      `maxGouge` 的 4.0 / 6.0 都可精确表示 ⇒ 位模式是确定的；
             *   ② **二次运行逐字节相同**：同一输入再跑一次 ⇒ `out[]` / `rep` /
             *      命中缓冲三处 `memcmp` 全 0（确定性 P6 ＋ 逐位不变）；
             *   ③ **逐工位结果数组逐字节相同**：连**填充字节**一起比对 ⇒ 任何
             *      字段增删 / 顺序变化都判红。
             *  ⚠️ 本组断言的判别力**不是**"变异树变红"（把实现搬回去本就该行为
             *    不变）⇒ 判据是"输出逐字节不变 ＋ 确定性计数器回落"（23 篇
             *    D-223 的正式条款）。本断言负责前半句。 ────────────────────────── */
            {
                // ① 位模式钉死（4.0 = 0x4010000000000000；6.0 = 0x4018000000000000）
                uint64_t bits = 0;
                memcpy(&bits, &wOut[0].maxGouge, sizeof(bits));
                XN_CHECK_EQ(static_cast<long long>(bits), 0x4010000000000000LL);
                memcpy(&bits, &wOut[1].maxGouge, sizeof(bits));
                XN_CHECK_EQ(static_cast<long long>(bits), 0x4018000000000000LL);
                memcpy(&bits, &wRep.maxGouge, sizeof(bits));
                XN_CHECK_EQ(static_cast<long long>(bits), 0x4018000000000000LL);

                // ② 二次运行 ⇒ 逐字节相同
                XnGougeStationResult wOut2[2];
                memset(wOut2, 0, sizeof(wOut2));
                XnSimHit wHits2[8];
                memset(wHits2, 0, sizeof(wHits2));
                XnSimReport wRep2;
                PrepareReport(&wRep2);
                XnSimStationsReq wReq2;
                XnSimOpts wOpts2 = wOpts;      // ★ 第二次运行必须**另配**命中缓冲
                wOpts2.hits = wHits2;           // （否则第二次写回 wHits ⇒ 比的是同一块）
                wOpts2.capHits = 8;
                MakeStationsReq(&wReq2, partId, XN_HANDLE_NULL, tpW, &wOpts2, wIn, 2, nullptr,
                                wOut2, 2, &wRep2);
                const XnStatus stW2 = XnSim_RunStations(&wReq2);
                XN_CHECK_STATUS(stW2);
                XN_CHECK_EQ(memcmp(wOut, wOut2, sizeof(wOut)), 0);      // 逐工位结果逐字节相同
                XN_CHECK_EQ(memcmp(wHits, wHits2, sizeof(wHits)), 0);    // 命中集合逐字节相同
                XN_CHECK_EQ(memcmp(&wRep, &wRep2, sizeof(wRep)), 0);     // 汇总报告逐字节相同
            }

            // ── **与 `XnSim_CheckGougeStations` 同结果**（**同一套内核** ⇒ 逐位一致）──
            {
                XnGougeStationResult rOut[2];
                memset(rOut, 0, sizeof(rOut));
                XnSimHit rHits[8];
                memset(rHits, 0, sizeof(rHits));
                XnSimReport rRep;
                PrepareReport(&rRep);
                const XnStatus stRef =
                    XnSim_CheckGougeStations(partId, tpW, wIn, 2, rOut, 2, rHits, 8, &rRep);
                XN_CHECK_STATUS_EQ(stRef, XN_SIM_GOUGE_FOUND);
                XN_CHECK_EQ(memcmp(wOut, rOut, sizeof(wOut)), 0);      // 逐工位结果逐字节相同
                XN_CHECK_EQ(memcmp(wHits, rHits, sizeof(wHits)), 0);  // 命中集合逐字节相同
                XN_CHECK_EQ(wRep.nGouge, rRep.nGouge);
                XN_CHECK_NEAR(wRep.maxGouge, rRep.maxGouge, 0.0, "汇总最大过切深度一致（容差 0）");
                XN_CHECK_EQ(static_cast<long long>(wRep.coverage),
                            static_cast<long long>(rRep.coverage));
            }

            // ── ③ **某工位缺包络** ⇒ 该工位未判、覆盖位**不置位**、其它工位照判 ──
            {
                XnGougeStation miss[2];
                memcpy(miss, wIn, sizeof(miss));
                miss[0].stock = nullptr;      // 工位 0 缺毛坯包络 ⇒ 该工位**不判**
                XnGougeStationResult mOut[2];
                memset(mOut, 0, sizeof(mOut));
                XnSimHit mHits[8];
                memset(mHits, 0, sizeof(mHits));
                XnSimReport mRep;
                PrepareReport(&mRep);
                XnSimOpts mOpts = opts;
                mOpts.hits = mHits;
                mOpts.capHits = 8;
                XnSimStationsReq mReq;
                MakeStationsReq(&mReq, partId, XN_HANDLE_NULL, tpW, &mOpts, miss, 2, nullptr,
                                mOut, 2, &mRep);
                const XnStatus stM = XnSim_RunStations(&mReq);
                XN_CHECK_STATUS(stM);
                // 工位 0 **未判** ⇒ 它的刀位**不判**（**不得**读成"干净"）
                XN_CHECK_EQ(mOut[0].judged, 0);
                XN_CHECK_EQ(mOut[0].nGouge, 0);
                XN_CHECK_NEAR(mOut[0].maxGouge, 0.0, 0.0, "未判工位 ⇒ 深度 0（容差 0）");
                // 工位 1 **照判**（不因一个工位缺资料就整体不判）
                XN_CHECK_EQ(mOut[1].judged, 1);
                XN_CHECK_EQ(mOut[1].nGouge, 1);
                XN_CHECK_NEAR(mOut[1].maxGouge, 6.0, 0.0, "其它工位照判（容差 0）");
                // 汇总覆盖位**不置位**（"没判全"绝不读成"已检且干净"，D-18）
                XN_CHECK_EQ(static_cast<long long>(mRep.coverage), 0);
                XN_CHECK_EQ(mRep.nSkipped, 3);   // 2（基线）+ 1（未判工位）
                // 命中**照常产出**（保守方向 D-98）：工位 1 的命中**仍在**
                XN_CHECK_EQ(mRep.nGouge, 1);
                XN_CHECK_EQ(mHits[0].moveIndex, 3);
            }

            // ── ④ `stations[k].station` 与工位号不匹配 ⇒ `XN_BAD_PARAM`，
            //    出参（`rep` / `out` / 命中缓冲）**逐字节未改写** ──────────────
            {
                XnGougeStation bad[2];
                memcpy(bad, wIn, sizeof(bad));
                bad[1].station = 5;            // ≠ 工位号 1 ⇒ 不一致
                XnGougeStationResult bOut[2];
                memset(bOut, 0, sizeof(bOut));
                bOut[0].station = 777;         // 哨兵
                bOut[0].structSize = 999;      // 哨兵
                XnSimHit bHits[2];
                memset(bHits, 0, sizeof(bHits));
                bHits[0].moveIndex = 4242;     // 哨兵
                XnSimReport bRep;
                PrepareReport(&bRep);
                XnSimOpts bOpts = opts;
                bOpts.hits = bHits;
                bOpts.capHits = 2;
                XnSimStationsReq bReq;
                MakeStationsReq(&bReq, partId, XN_HANDLE_NULL, tpW, &bOpts, bad, 2, nullptr,
                                bOut, 2, &bRep);
                const XnStatus stB = XnSim_RunStations(&bReq);
                XN_CHECK_STATUS_EQ(stB, XN_BAD_PARAM);
                XN_CHECK_EQ(bRep.nGouge, 222);                        // 哨兵未被改写
                XN_CHECK_NEAR(bRep.maxGouge, -7.5, 0.0, "失败路径不改写调用方出参（容差 0）");
                XN_CHECK_EQ(static_cast<long long>(bRep.coverage), 0x5A5A5A5AL);
                XN_CHECK_EQ(bOut[0].station, 777);                    // 哨兵未被改写
                XN_CHECK_EQ(bOut[0].structSize, 999);
                XN_CHECK_EQ(bHits[0].moveIndex, 4242);                // 命中缓冲未被改写
            }

            // ── ⑦ **失败路径**（参数非法 ⇒ `XN_BAD_PARAM`；出参**逐字节未改写**）─
            {
                // (a) `structSize` 不符
                XnGougeStationResult fOut[2];
                memset(fOut, 0, sizeof(fOut));
                fOut[0].station = 777;         // 哨兵
                XnSimHit fHits[2];
                memset(fHits, 0, sizeof(fHits));
                fHits[0].moveIndex = 4242;     // 哨兵
                XnSimReport fRep;
                PrepareReport(&fRep);
                XnSimOpts fOpts = opts;
                fOpts.hits = fHits;
                fOpts.capHits = 2;
                XnSimStationsReq fReq;
                MakeStationsReq(&fReq, partId, XN_HANDLE_NULL, tpW, &fOpts, wIn, 2, nullptr,
                                fOut, 2, &fRep);
                fReq.structSize = static_cast<int32_t>(sizeof(XnSimStationsReq)) + 1;
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);
                XN_CHECK_EQ(fOut[0].station, 777);
                XN_CHECK_EQ(fHits[0].moveIndex, 4242);

                // (b) `part < 0`
                PrepareReport(&fRep);
                MakeStationsReq(&fReq, -1, XN_HANDLE_NULL, tpW, &fOpts, wIn, 2, nullptr,
                                fOut, 2, &fRep);
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);
                XN_CHECK_EQ(fOut[0].station, 777);

                // (c) `nStations < 0`
                PrepareReport(&fRep);
                MakeStationsReq(&fReq, partId, XN_HANDLE_NULL, tpW, &fOpts, wIn, -1, nullptr,
                                fOut, 2, &fRep);
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);

                // (d) `out == NULL` 而 `outCap > 0`（自相矛盾）
                PrepareReport(&fRep);
                MakeStationsReq(&fReq, partId, XN_HANDLE_NULL, tpW, &fOpts, wIn, 2, nullptr,
                                nullptr, 2, &fRep);
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);

                // (e) `outCap < nStations`（**不截断** ⇒ 参数非法）
                PrepareReport(&fRep);
                MakeStationsReq(&fReq, partId, XN_HANDLE_NULL, tpW, &fOpts, wIn, 2, nullptr,
                                fOut, 1, &fRep);
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);
                XN_CHECK_EQ(fOut[0].station, 777);   // 哨兵未被改写

                // (f) **句柄悬空**（世代/槽位不匹配 ⇒ 该实体查不到）
                //     ⚠️ **W134 / D-167：族内口径订正**——悬空**原样传播**
                //     `XN_STALE_HANDLE`（**不再**归一为 `XN_BAD_PARAM`）：与
                //     `XnSim_Run` / `XnSim_CheckGougeEx` / `XnSim_CheckGougeStations`
                //     **同款口径**（D-58 / D-69："**属别的分区**"
                //     （`XN_WRONG_PARTITION`）与"**未登记**"（`XN_STALE_HANDLE`）是
                //     **两回事** ⇒ 归一会把两种病因混成一种 ⇒ 定位信息丢失）。
                {
                    XnGougeStation stale[2];
                    memcpy(stale, wIn, sizeof(stale));
                    stale[0].tool = toolH ^ static_cast<XnHandle>(0x1000000);
                    PrepareReport(&fRep);
                    MakeStationsReq(&fReq, partId, XN_HANDLE_NULL, tpW, &fOpts, stale, 2,
                                    nullptr, fOut, 2, &fRep);
                    XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_STALE_HANDLE);
                    XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);
                    XN_CHECK_EQ(fOut[0].station, 777);
                }

                // (f2) **跨分区引用**（工位的刀属别的分区）⇒ `XN_WRONG_PARTITION`
                //      （**不动**：与"未登记"是**两回事**，见上）
                {
                    XnGougeStation xPart[2];
                    memcpy(xPart, wIn, sizeof(xPart));
                    PrepareReport(&fRep);
                    MakeStationsReq(&fReq, partId + 1000, XN_HANDLE_NULL, tpW, &fOpts, xPart,
                                    2, nullptr, fOut, 2, &fRep);
                    XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_WRONG_PARTITION);
                    XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);
                    XN_CHECK_EQ(fOut[0].station, 777);
                }

                // (f3) **空刀路** ⇒ `XN_SIM_FAULT` + **写 `rep->fault`**（W134 / D-167
                //      ①-B）：与 `XnSim_Run` **同款** ⇒ 失败**细分原因可得**。
                //      ⚠️ **写 `rep->fault` 不违反**失败契约：它**就是**失败原因出参
                //      （契约的一部分）⇒ "失败路径不改写调用方出参"指的是**其它**出参。
                {
                    XnToolpath* emptyTp = nullptr;
                    XN_CHECK_STATUS(XnToolpath_Create(arena, &emptyTp));
                    XN_REQUIRE_TRUE(emptyTp != nullptr);
                    XN_CHECK_EQ(XnToolpath_Count(emptyTp), 0);
                    XnSimReport eRep;
                    PrepareReport(&eRep);
                    XnSimStationsReq eReq;
                    MakeStationsReq(&eReq, partId, XN_HANDLE_NULL, emptyTp, &fOpts, wIn, 2,
                                    nullptr, fOut, 2, &eRep);
                    XN_CHECK_STATUS_EQ(XnSim_RunStations(&eReq), XN_SIM_FAULT);
                    XN_CHECK_EQ(eRep.fault, XN_SIM_INPUT);       // 失败**原因出参**被写
                    XN_CHECK_EQ(eRep.nGouge, 222);               // 其余字段**未改写**
                    XN_CHECK_NEAR(eRep.cutTimeSec, -11.0, 0.0,
                                  "失败路径不改写其它出参（容差 0）");
                    XN_CHECK_EQ(static_cast<long long>(eRep.coverage), 0x5A5A5A5AL);
                }

                // (f4) **体素分辨率过高** ⇒ `XN_SIM_FAULT` + **写 `rep->fault`**
                //      （W134 / D-167 ①-B；与 `XnSim_Run` **同款**）
                {
                    XnToolpath* bigTp = nullptr;
                    XN_CHECK_STATUS(MakeBoxToolpath(arena, 100.0, &bigTp));
                    XN_REQUIRE_TRUE(bigTp != nullptr);
                    XnSimOpts vOpts = opts;
                    vOpts.voxel = 1;      // 1 µm ⇒ 网格 10¹⁵ 格 ⇒ 远超 64 Mi 上限
                    XnSimReport vRep;
                    PrepareReport(&vRep);
                    // 零标记 ⇒ 工位数 = 1（门面口径）⇒ `nStations` 必须是 1
                    XnGougeStation vIn[1];
                    memset(vIn, 0, sizeof(vIn));
                    vIn[0].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
                    vIn[0].station = 0;
                    vIn[0].stock = nullptr;      // 缺包络 ⇒ 该工位**不判**（不是错）
                    vIn[0].tool = XN_HANDLE_NULL;
                    XnGougeStationResult vOut[1];
                    memset(vOut, 0, sizeof(vOut));
                    XnSimStationsReq vReq;
                    MakeStationsReq(&vReq, partId, XN_HANDLE_NULL, bigTp, &vOpts, vIn, 1,
                                    nullptr, vOut, 1, &vRep);
                    XN_CHECK_STATUS_EQ(XnSim_RunStations(&vReq), XN_SIM_FAULT);
                    XN_CHECK_EQ(vRep.fault, XN_SIM_MEMORY);      // 失败**原因出参**被写
                    XN_CHECK_EQ(vRep.nGouge, 222);               // 其余字段**未改写**
                    XN_CHECK_EQ(static_cast<long long>(vRep.coverage), 0x5A5A5A5AL);
                }

                // (g) 工位数与刀路里的工位标记数不符 ⇒ `XN_BAD_PARAM`
                //     （**不裁剪、不投影**；否则有工位段**无人判**而覆盖位仍置位）
                PrepareReport(&fRep);
                MakeStationsReq(&fReq, partId, XN_HANDLE_NULL, tpW, &fOpts, wIn, 1, nullptr,
                                fOut, 2, &fRep);
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&fReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(fRep.coverage), 0x5A5A5A5AL);
                XN_CHECK_EQ(fOut[0].station, 777);
            }

            // ── ⑤ **单工位**（零标记）⇒ 归**工位 0**；与旧入口 `XnSim_Run`
            //    **同输入同结果**（**报告逐字节**对照 ⇒ 旧入口行为逐位不变）──
            {
                // 工序链（工序提供**刀具** ⇒ 旧门面的过切判据来源）
                XnHandle strat = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
                XnMachineOpts machOpts = MakeTestMachineOpts();
                machOpts.name = "W131_TEST_MACHINE";   // 避开他组用的同名机床
                XnHandle machH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnMachine_Create(partId, &machOpts, &machH));
                XnSetup setupOpts;
                memset(&setupOpts, 0, sizeof(setupOpts));
                setupOpts.machine = machH;
                setupOpts.stock = stockDef;
                setupOpts.fixture.solid = XN_HANDLE_NULL;
                setupOpts.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
                setupOpts.fixture.clampPt = -1;
                setupOpts.fixture.active = 0;
                setupOpts.fixtureSetup = XN_HANDLE_NULL;
                setupOpts.seq = 0;
                setupOpts.name = "W131_SETUP";
                XnHandle setupH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnSetup_Create(partId, &setupOpts, &setupH));
                XnHandle groupH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnGroup_Create(partId, setupH, XN_HANDLE_NULL, &groupH));
                XnOperation opAttr;
                memset(&opAttr, 0, sizeof(opAttr));
                opAttr.number = 0;
                opAttr.strategy = strat;
                opAttr.tool = toolH;
                opAttr.group = XN_HANDLE_NULL;
                opAttr.seq = 0;
                opAttr.enabled = 1;
                opAttr.simulated = 0;
                opAttr.stockAllow = 0.0;
                opAttr.comment = nullptr;
                opAttr.skipReason = XN_SKIP_NONE;
                XnHandle opH = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnOperation_Create(partId, groupH, &opAttr, &opH));

                // 旧入口（`tpGouge` **零标记** ⇒ 单工位；`model` = 工位 0 的包络）
                XnSimHit oldHits[8];
                memset(oldHits, 0, sizeof(oldHits));
                XnSimOpts oldOpts = opts;
                oldOpts.hits = oldHits;
                oldOpts.capHits = 8;
                XnSimReport oldRep;
                PrepareReport(&oldRep);
                const XnStatus stOld =
                    XnSim_Run(partId, opH, tpGouge, XN_HANDLE_NULL, &oldOpts, model, &oldRep);
                XN_CHECK_STATUS(stOld);
                XN_CHECK_EQ(oldRep.nGouge, 3);
                XN_CHECK_TRUE((oldRep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);

                // 新入口（**同一输入**：单工位 ⇒ 归**工位 0**）
                XnGougeStation oneIn[1];
                memset(oneIn, 0, sizeof(oneIn));
                oneIn[0].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
                oneIn[0].station = 0;
                oneIn[0].stock = model;
                oneIn[0].tool = toolH;
                XnGougeStationResult oneOut[1];
                memset(oneOut, 0, sizeof(oneOut));
                XnSimHit oneHits[8];
                memset(oneHits, 0, sizeof(oneHits));
                XnSimReport oneRep;
                PrepareReport(&oneRep);
                XnSimOpts oneOpts = opts;
                oneOpts.hits = oneHits;
                oneOpts.capHits = 8;
                XnSimStationsReq oneReq;
                MakeStationsReq(&oneReq, partId, opH, tpGouge, &oneOpts, oneIn, 1, model,
                                oneOut, 1, &oneRep);
                const XnStatus stOne = XnSim_RunStations(&oneReq);
                XN_CHECK_STATUS(stOne);
                // **逐字段对照**：报告**逐字节**相同（⇒ 旧入口行为逐位不变）
                XN_CHECK_EQ(memcmp(&oldRep, &oneRep, sizeof(oldRep)), 0);
                // 命中集合**逐字节**相同
                XN_CHECK_EQ(memcmp(oldHits, oneHits, sizeof(oldHits)), 0);
                // 逐工位结果：**工位 0** 已判、命中数与旧入口一致
                XN_CHECK_EQ(oneOut[0].judged, 1);
                XN_CHECK_EQ(oneOut[0].station, 0);
                XN_CHECK_EQ(oneOut[0].nGouge, oldRep.nGouge);
                XN_CHECK_NEAR(oneOut[0].maxGouge, oldRep.maxGouge, 0.0, "单工位深度一致（容差 0）");
                XN_CHECK_TRUE((oneRep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u);

                // 零标记刀路**只能**给 1 个工位（多给 ⇒ 参数非法，**不裁剪**）
                XnSimReport twoRep;
                PrepareReport(&twoRep);
                XnGougeStationResult twoOut[2];
                memset(twoOut, 0, sizeof(twoOut));
                XnSimStationsReq twoReq;
                MakeStationsReq(&twoReq, partId, opH, tpGouge, &oneOpts, oneIn, 2, model,
                                twoOut, 2, &twoRep);
                XN_CHECK_STATUS_EQ(XnSim_RunStations(&twoReq), XN_BAD_PARAM);
                XN_CHECK_EQ(static_cast<long long>(twoRep.coverage), 0x5A5A5A5AL);
            }

            // ── ⑧ **确定性**（P6）：同一输入连跑两次 ⇒ **逐字节**相同 ─────────
            {
                XnGougeStationResult out2[2];
                memset(out2, 0, sizeof(out2));
                XnSimHit hits2[8];
                memset(hits2, 0, sizeof(hits2));
                XnSimReport rep2;
                PrepareReport(&rep2);
                XnSimOpts opts2 = opts;
                opts2.hits = hits2;
                opts2.capHits = 8;
                XnSimStationsReq req2;
                MakeStationsReq(&req2, partId, XN_HANDLE_NULL, tpW, &opts2, wIn, 2, nullptr,
                                out2, 2, &rep2);
                XN_CHECK_STATUS(XnSim_RunStations(&req2));
                XN_CHECK_EQ(memcmp(wOut, out2, sizeof(wOut)), 0);      // 逐工位结果逐字节相同
                XN_CHECK_EQ(memcmp(wHits, hits2, sizeof(wHits)), 0);  // 命中集合逐字节相同
                XN_CHECK_EQ(memcmp(&wRep, &rep2, sizeof(wRep)), 0);   // 汇总报告逐字节相同
            }
        }

        /* ══════════════════════════════════════════════════════════════════════
         * **W134：R1~R7 回归护栏**（**只加断言、零行为变更**）
         *
         * **依据**：W130 的**只读差分实测**（`build/wave/w130_timeline_diff.md`）：
         * 门面私有 `sRunTimeline` 与公共 `XnSimTime_Compute` **不是两套算法，而是
         * "一个算法 + 两套输入面"** ⇒ 同输入下 `cutTimeSec` / `totalTimeSec`
         * **逐位相同**（Δ 恒为 `+0.000000000000e+00 s`，8 组实测）；唯一的**算法
         * 级分歧**是 `nSpeedCapped` 对 `XN_MOVE_ARC_MORPH` 的计数（门面把它当
         * 切削类、公共端不当）；另有"**切片式分段首条长度恒 0 ⇒ 工时少算**"这条
         * **两条路径共有**的缺陷（缺陷 ⇒ 公开化 ⇒ 将来统一工时口径时必须知道）。
         *
         * **两条路径的公共可观测面（**先核实字段名，不凭描述猜**）**：
         *   · 门面 `XnSim_Run` ⇒ `XnSimReport.cutTimeSec` / `.totalTimeSec` /
         *     `.nSpeedCapped`（`include/XN/Sim/Sim.h` 的 `XnSimReport`）；
         *   · 公共端 `XnSimTime_Compute` ⇒ `XnSimTimeBreakdown.cutTimeSec` /
         *     `.totalTimeSec` / `.nSpeedCapped` / `.materialCutTimeSec` /
         *     `.airCutTimeSec` / `.nAirCutMoves`（`include/XN/Sim/Time.h`）。
         *
         * **"同输入"怎么给**：两条路径的**旋钮面不同**（门面缺换刀 / 定向时长、
         * 只能由机床推导快移速率）⇒ 本块让**公共端**显式取**与门面同语义**的值：
         * 同一台机床（⇒ 快移速率同源）、同一把刀（⇒ 刃径同源）、换刀 / 定向时长
         * 取 0（门面**无此两段**）、倍率取 0（⇒ 1.0）、钻孔口径取"计入切削"
         * （门面**恒**计入）。
         * ==================================================================== */
        {
            // ── 机床（**两条路径的快移速率来源** ⇒ 必须**同一台**）────────────
            XnMachineOpts mOpts = MakeTestMachineOpts();
            mOpts.name = "W134_TEST_MACHINE";     // 避开他组用的同名机床
            mOpts.limit.rapidMax[0] = 15000.0;
            mOpts.limit.rapidMax[1] = 15000.0;
            mOpts.limit.rapidMax[2] = 12000.0;    // ⇒ 保守快移速率 = 12000 mm/min
            XnHandle machH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnMachine_Create(partId, &mOpts, &machH));

            // ── 工序（**门面侧的刀具来源**：`op->tool` ⇒ 刃径）────────────────
            XnHandle strat = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
            XnSetup setupOpts;
            memset(&setupOpts, 0, sizeof(setupOpts));
            setupOpts.machine = machH;
            setupOpts.stock = stockDef;
            setupOpts.fixture.solid = XN_HANDLE_NULL;
            setupOpts.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
            setupOpts.fixture.clampPt = -1;
            setupOpts.fixture.active = 0;
            setupOpts.fixtureSetup = XN_HANDLE_NULL;
            setupOpts.seq = 0;
            setupOpts.name = "W134_SETUP";
            XnHandle setupH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnSetup_Create(partId, &setupOpts, &setupH));
            XnHandle groupH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnGroup_Create(partId, setupH, XN_HANDLE_NULL, &groupH));
            XnOperation opAttr;
            memset(&opAttr, 0, sizeof(opAttr));
            opAttr.number = 0;
            opAttr.strategy = strat;
            opAttr.tool = toolH;              // 与公共端 `tOpts.tool` **同一把**
            opAttr.group = XN_HANDLE_NULL;
            opAttr.seq = 0;
            opAttr.enabled = 1;
            opAttr.simulated = 0;
            opAttr.stockAllow = 0.0;
            opAttr.comment = nullptr;
            opAttr.skipReason = XN_SKIP_NONE;
            XnHandle opH = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnOperation_Create(partId, groupH, &opAttr, &opH));

            // ── 门面侧选项（`XnSimOpts`）─────────────────────────────────────
            XnSimOpts fOpts2;
            memset(&fOpts2, 0, sizeof(fOpts2));
            fOpts2.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
            fOpts2.voxel = 1000;    // 1 mm（网格不超限；与工时无关）
            fOpts2.parallel = 1;    // 本门面只有串行档
            fOpts2.checkHolder = 0; // 碰撞不在请求集内

            // ── 公共侧选项（`XnSimTimeOpts`）——**旋钮面与门面同语义** ───────
            XnSimTimeOpts tOpts;
            memset(&tOpts, 0, sizeof(tOpts));
            tOpts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
            tOpts.mach = machH;         // 与门面同一台 ⇒ 快移速率**同源**
            tOpts.tool = toolH;         // 与门面同一把 ⇒ 刃径**同源**
            tOpts.settleOnRapid = 1;
            tOpts.settleOnLead = 1;
            tOpts.settleOnToolChange = 0;
            tOpts.countDrillAsCut = 1;  // 门面**恒**把钻孔计入切削 ⇒ 同口径
            // 换刀 / 定向时长 = 0（门面**无此两段** ⇒ 公共端也须为 0，否则
            //   总工时结构性地多两段 ⇒ 不可比）；倍率 = 0（⇒ 1.0）；快移速率 = 0
            //   （⇒ 由**同一台机床**推导）；空切回调 = 空（⇒ 不分列；R7 另测）。

            /* ── **R1 / R2：同输入 ⇒ 两条路径的工时**逐位相同** ───────────────
             * 刀路：FEED(0,0,0) → FEED(10,0,0) → RAPID(10,10,0) → FEED(10,10,10)
             *   ⇒ 切削 20 mm（1000 mm/min ⇒ 1.2 s）+ 快移 10 mm（12000 mm/min
             *   ⇒ 0.05 s）⇒ 切削工时 1.2 s、总工时 1.25 s（**手算**）。
             * ⚠️ **判据是"逐位相同"**（容差 **0** ⇒ 差必须恒为 0.0）：W130 的 8 组
             *   实测证明**可达**（不是"接近"）。 */
            const FeedMoveSpec rSpecs[4] = {
                { XN_MOVE_FEED,  XnVec3{  0.0,  0.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED,  XnVec3{ 10.0,  0.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_RAPID, XnVec3{ 10.0, 10.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED,  XnVec3{ 10.0, 10.0, 10.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            XnToolpath* tpR = nullptr;
            XN_CHECK_STATUS(MakeFeedToolpath(arena, rSpecs, 4, &tpR));
            XN_REQUIRE_TRUE(tpR != nullptr);
            XnSimReport rRep;
            PrepareReport(&rRep);
            XN_CHECK_STATUS(XnSim_Run(partId, opH, tpR, machH, &fOpts2, nullptr, &rRep));
            XnSimTimeBreakdown rBd;
            memset(&rBd, 0, sizeof(rBd));
            rBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpR, &rBd));
            // **R1 / R2**：逐位相同（容差 0）
            XN_CHECK_NEAR(rRep.cutTimeSec, rBd.cutTimeSec, 0.0,
                          "R1 切削工时逐位相同（容差 0）");
            XN_CHECK_NEAR(rRep.totalTimeSec, rBd.totalTimeSec, 0.0,
                          "R2 总工时逐位相同（容差 0）");
            // **绝对锚点**（防"两边同时变成 0"那种假绿）
            XN_CHECK_NEAR(rRep.cutTimeSec, 1.2, 1e-12,
                          "切削工时 = 20 mm ÷ 1000 mm/min（容差 1e-12）");
            XN_CHECK_NEAR(rRep.totalTimeSec, 1.25, 1e-12,
                          "总工时 = 切削 1.2 s + 快移 10 mm ÷ 12000 mm/min（容差 1e-12）");

            /* ── **R3：两侧 `nSpeedCapped` 相等（**含 `ARC_MORPH` 时也相等**）** ────
             * **恒线速封顶场景**：刀 Ø4（`toolH`）⇒ 封顶后实际进给
             * `π × 4 × 10000 / 1000 ≈ 125.66 mm/min` < 名义 1000 ⇒ **每条**恒线速
             * **切削类** Move 都被封顶。**W168（D-197 ③ 裁定 / 行为变更批）**：门面的
             * `sIsCutting` 已由**排除法**改为**白名单**（case 集合与公共端
             * `sIsCutKind` **逐字相同**）⇒ `ARC_MORPH`（**只动 axis 不动 pt** ⇒
             * **不参与材料去除**）**两侧都不计入** ⇒ **两端口径统一**
             * （此前此处钉死的是"门面比公共端多 1"的**分歧** ⇒ 现改为钉死**统一**）。 */
            const FeedMoveSpec capSpecs[3] = {
                { XN_MOVE_FEED, XnVec3{ 0.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 5.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 10.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            XnToolpath* tpCap = nullptr;
            XN_CHECK_STATUS(MakeFeedToolpath(arena, capSpecs, 3, &tpCap));
            XN_REQUIRE_TRUE(tpCap != nullptr);
            XnSimReport cRep;
            PrepareReport(&cRep);
            XN_CHECK_STATUS(XnSim_Run(partId, opH, tpCap, machH, &fOpts2, nullptr, &cRep));
            XnSimTimeBreakdown cBd;
            memset(&cBd, 0, sizeof(cBd));
            cBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpCap, &cBd));
            XN_CHECK_EQ(cRep.nSpeedCapped, 3);      // 三条恒线速 Move 全被封顶
            XN_CHECK_EQ(cBd.nSpeedCapped, 3);
            XN_CHECK_EQ(cRep.nSpeedCapped, cBd.nSpeedCapped);   // **无 ARC_MORPH ⇒ 相等**

            // **含 `ARC_MORPH`** ⇒ 两侧**相等**（`ARC_MORPH` **不计入**封顶计数；
            //   `ARC_MORPH` 段长恒 0 ⇒ **工时不受影响**）
            const FeedMoveSpec morphSpecs[4] = {
                { XN_MOVE_FEED, XnVec3{ 0.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 5.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_ARC_MORPH, XnVec3{ 5.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 10.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            XnToolpath* tpMorph = nullptr;
            XN_CHECK_STATUS(MakeFeedToolpath(arena, morphSpecs, 4, &tpMorph));
            XN_REQUIRE_TRUE(tpMorph != nullptr);
            XnSimReport mRep2;
            PrepareReport(&mRep2);
            XN_CHECK_STATUS(XnSim_Run(partId, opH, tpMorph, machH, &fOpts2, nullptr, &mRep2));
            XnSimTimeBreakdown mBd2;
            memset(&mBd2, 0, sizeof(mBd2));
            mBd2.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpMorph, &mBd2));
            XN_CHECK_EQ(mRep2.nSpeedCapped, 3);     // 门面：**只** 3 条 FEED（`ARC_MORPH` **不计入**）
            XN_CHECK_EQ(mBd2.nSpeedCapped, 3);      // 公共端：3 条 FEED（`ARC_MORPH` **不计入**）
            XN_CHECK_EQ(mRep2.nSpeedCapped, mBd2.nSpeedCapped);   // **两侧相等**（口径统一）
            // `ARC_MORPH` 段长恒 0 ⇒ **工时不受影响** ⇒ R1 / R2 仍成立
            XN_CHECK_NEAR(mRep2.cutTimeSec, mBd2.cutTimeSec, 0.0,
                          "含 ARC_MORPH 时切削工时仍逐位相同（容差 0）");
            XN_CHECK_NEAR(mRep2.totalTimeSec, mBd2.totalTimeSec, 0.0,
                          "含 ARC_MORPH 时总工时仍逐位相同（容差 0）");

            /* ── **R3 续：刀路**只有** `ARC_MORPH` ⇒ 两侧**都不计**封顶** ─────────
             * **为什么这条比上面两条更硬**：上面两条是"**有**切削类 Move 时两侧
             * 相等"⇒ 它们**无法**区分"门面把 `ARC_MORPH` 当切削"与"门面把它当
             * **其它**"（只要公共端也不计，两侧就相等）⇒ 旧版断言（钉死"差 1"）
             * **恰恰是弱的那一条**。本条把 `ARC_MORPH` **单独**放进刀路 ⇒ 门面若
             * 仍按切削类判，**必然**多计 1 ⇒ **判别力最强**。
             * 同时钉死"**非切削 ≠ 快移**"的**可观测**后果：`ARC_MORPH` 段长恒 0
             * ⇒ 归哪一类都贡献 0 工时 ⇒ 此处只钉"**两侧都恒 0**"。
             */
            const FeedMoveSpec morphOnlySpecs[2] = {
                { XN_MOVE_ARC_MORPH, XnVec3{ 0.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_ARC_MORPH, XnVec3{ 0.0, 0.0, 0.0}, 1000.0, XN_SPEED_SURFACE, 12000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            XnToolpath* tpMorphOnly = nullptr;
            XN_CHECK_STATUS(MakeFeedToolpath(arena, morphOnlySpecs, 2, &tpMorphOnly));
            XN_REQUIRE_TRUE(tpMorphOnly != nullptr);
            XnSimReport oRep2;
            PrepareReport(&oRep2);
            XN_CHECK_STATUS(XnSim_Run(partId, opH, tpMorphOnly, machH, &fOpts2, nullptr, &oRep2));
            XnSimTimeBreakdown oBd2;
            memset(&oBd2, 0, sizeof(oBd2));
            oBd2.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpMorphOnly, &oBd2));
            XN_CHECK_EQ(oRep2.nSpeedCapped, 0);     // 门面：恒线速的 `ARC_MORPH` **不计入**
            XN_CHECK_EQ(oBd2.nSpeedCapped, 0);      // 公共端：同样**不计入**
            XN_CHECK_EQ(oRep2.nSpeedCapped, oBd2.nSpeedCapped);   // **两侧相等**
            // `ARC_MORPH` 段长恒 0 ⇒ 两侧工时**恒 0**（逐位）
            XN_CHECK_NEAR(oRep2.cutTimeSec, 0.0, 0.0,
                          "纯 ARC_MORPH 刀路的门面切削工时恒 0（容差 0）");
            XN_CHECK_NEAR(oRep2.totalTimeSec, 0.0, 0.0,
                          "纯 ARC_MORPH 刀路的门面总工时恒 0（容差 0）");
            XN_CHECK_NEAR(oRep2.cutTimeSec, oBd2.cutTimeSec, 0.0,
                          "纯 ARC_MORPH 刀路：两侧切削工时逐位相同（容差 0）");
            XN_CHECK_NEAR(oRep2.totalTimeSec, oBd2.totalTimeSec, 0.0,
                          "纯 ARC_MORPH 刀路：两侧总工时逐位相同（容差 0）");

            /* ── **R4 / R5：切片不变式**（**两条路径同时锁**）───────────────────
             * **成因**：`sSegmentLength(prev == nullptr) ⇒ 0` ⇒ 被切片后**后一段的
             * 首条 Move 段长恒为 0** ⇒ 那一条 Move 的工时**整条丢掉**。
             * **不变式**：切片后总工时 **严格小于** 整条工时，且**少算量严格等于
             * "被切那条段自身的工时"**（**不是常数**：随该段长变化）。
             * **判别数据**（**不等长**折线 ⇒ 三个切点的少算量**各不相同**）：
             * 点位 0 → 10 → 30 → 31（mm）⇒ 段长 10 / 20 / 1 mm ⇒ 段工时
             * 0.6 / 1.2 / 0.06 s ⇒ 整条 1.86 s。
             * 切点 k（后一段从 Move 序号 k 起）⇒ 被切那条段 = 第 k 段（1 起）。 */
            const FeedMoveSpec polySpecs[4] = {
                { XN_MOVE_FEED, XnVec3{ 0.0, 0.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 10.0, 0.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 30.0, 0.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                { XN_MOVE_FEED, XnVec3{ 31.0, 0.0, 0.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                  XnVec3{ 0.0, 0.0, 0.0 }, 0.0 }
            };
            XnToolpath* tpPoly = nullptr;
            XN_CHECK_STATUS(MakeFeedToolpath(arena, polySpecs, 4, &tpPoly));
            XN_REQUIRE_TRUE(tpPoly != nullptr);
            XnSimReport pRep;
            PrepareReport(&pRep);
            XN_CHECK_STATUS(XnSim_Run(partId, opH, tpPoly, machH, &fOpts2, nullptr, &pRep));
            XnSimTimeBreakdown pBd;
            memset(&pBd, 0, sizeof(pBd));
            pBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpPoly, &pBd));
            XN_CHECK_NEAR(pRep.cutTimeSec, 1.86, 1e-12,
                          "整条折线切削工时 = 31 mm ÷ 1000 mm/min（容差 1e-12）");
            XN_CHECK_NEAR(pBd.cutTimeSec, pRep.cutTimeSec, 0.0,
                          "整条折线：两条路径逐位相同（容差 0）");
            // 三个切点：少算量分别 = 0.6 / 1.2 / 0.06 s（**各不相同** ⇒ 对"少算量
            // 是不是常数"敏感）
            const double kSegTime[3] = { 0.6, 1.2, 0.06 };
            for (int32_t k = 1; k <= 3; ++k) {
                XnToolpath* tpA = nullptr;
                XnToolpath* tpB = nullptr;
                XN_CHECK_STATUS(MakeFeedToolpath(arena, &polySpecs[0], k, &tpA));
                XN_CHECK_STATUS(MakeFeedToolpath(arena, &polySpecs[k], 4 - k, &tpB));
                XN_REQUIRE_TRUE(tpA != nullptr);
                XN_REQUIRE_TRUE(tpB != nullptr);
                // **门面路径（R4）**
                XnSimReport aRep;
                PrepareReport(&aRep);
                XN_CHECK_STATUS(XnSim_Run(partId, opH, tpA, machH, &fOpts2, nullptr, &aRep));
                XnSimReport bRep;
                PrepareReport(&bRep);
                XN_CHECK_STATUS(XnSim_Run(partId, opH, tpB, machH, &fOpts2, nullptr, &bRep));
                // **公共路径（R5）**
                XnSimTimeBreakdown aBd;
                memset(&aBd, 0, sizeof(aBd));
                aBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpA, &aBd));
                XnSimTimeBreakdown bBd;
                memset(&bBd, 0, sizeof(bBd));
                bBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpB, &bBd));

                // ① **方向性事实**：切片后总工时 **严格小于** 整条工时
                XN_CHECK_TRUE((aRep.cutTimeSec + bRep.cutTimeSec) < pRep.cutTimeSec);
                XN_CHECK_TRUE((aBd.cutTimeSec + bBd.cutTimeSec) < pBd.cutTimeSec);
                // ② **少算量 == 被切那条段自身工时**（两条路径**同时**锁）
                XN_CHECK_NEAR(pRep.cutTimeSec - (aRep.cutTimeSec + bRep.cutTimeSec),
                              kSegTime[k - 1], 1e-12,
                              "R4 少算量 = 被切那条段自身工时（容差 1e-12）");
                XN_CHECK_NEAR(pBd.cutTimeSec - (aBd.cutTimeSec + bBd.cutTimeSec),
                              kSegTime[k - 1], 1e-12,
                              "R5 少算量 = 被切那条段自身工时（容差 1e-12）");
                // ③ 两条路径在切片后**仍逐位相同**（同一算法 + 同一输入面）
                XN_CHECK_NEAR(aRep.cutTimeSec, aBd.cutTimeSec, 0.0,
                              "切片后门面与公共端逐位相同（容差 0）");
                XN_CHECK_NEAR(bRep.cutTimeSec, bBd.cutTimeSec, 0.0,
                              "切片后门面与公共端逐位相同（容差 0）");
            }

            /* ── **R8：切片式分段的「正确喂法」⇒ 总工时 == 整条工时** ────────────
             * **R4 / R5 锁的是「现状」（少算）**；本块锁的是**想要**的性质：
             * 切片时若把**上一段的末点**喂进去，切片总工时必须与整条相同。
             *
             * ⚠️ **适用范围（负责人 D-176 裁定）**：**正确做法是把整条刀路一次交给
             *    仿真入口**；**分段 / 逐工位工时当前没有公共入口** ⇒ 需要分段工时
             *    的宿主**不要**自造切片。本块锁的是**仿真侧权宜法**的边界，不是
             *    对"宿主应当切片"的背书。权宜法的**三项限制**（见
             *    `include/XN/Sim/Time.h` rev6 的 @warning）：
             *    ① **出不了 NC**：写出器对 `XN_MOVE_DWELL` 判
             *       `XN_POST_UNREPRESENTABLE`（`src/Post/Emitter.cpp:1715-1717`
             *       ⇒ IR 无停留时长字段）⇒ 该法**只适用于**"只算工时 / 材料、
             *       **不出 NC**"的刀路；
             *    ② 该记录**计入** `out->nMoves` ⇒ 分段各算的 `nMoves` 之和比整条
             *       **多 1**（**宿主自行扣减**）；
             *    ③ **修不好材料口径**（材料侧"不可按段核算"，见
             *       `include/XN/Sim/Material.h`）。
             *
             * **「上一刀位」从哪来（W139 查实）**：三个模块的 `prev` 都是**文件内
             * 局部循环变量**，恒从 `nullptr` 起（`src/Sim/Sim.cpp:559` /
             * `src/Sim/Time.cpp:839` / `src/Sim/Material.cpp:500`）⇒ **公共面上
             * 没有任何「上一刀位」入参**（`XnSimOpts` / `XnSimTimeOpts` /
             * `XnMaterialRequest` **均无**该字段）⇒ 宿主**无法**直接把它喂进去。
             *
             * **零公共面改动的「喂法」**：宿主在**后一段的头部前置一条零位移
             * 记录**（`XN_MOVE_DWELL`，刀尖 = **上一段的末点**）⇒ 后一段的首条
             * Move 有了「上一 Move」⇒ 被切那条段的段长恢复 ⇒ 工时不再丢。
             * `DWELL` 的三条「零贡献」性质（**三个模块都成立**）：
             *   ① 段长恒 0（`sSegmentLength` 的 `DWELL` 分支）⇒ 自身不贡献工时；
             *   ② 非切削类（`sIsCutting` / `sIsCutKind` 都排除 `DWELL`）⇒ 不进
             *      切削计数、不进进给加权；
             *   ③ 不触发定位稳定事件（只有 RAPID / LEAD_IN / LEAD_OUT 触发）
             *      ⇒ **总工时**也逐位相等（不只是切削工时）。
             * ⚠️ 本块**不修引擎** ⇒ R4 / R5 的「少算」断言**保持原样**（继续锁住
             *   现状）；两者并存才是完整画像：**现状少算 + 权宜法可复原**。
             */
            {
                for (int32_t k = 1; k <= 3; ++k) {
                    // ── 前一段（它的首条本就是整条的首条 ⇒ 无前驱可喂）──────────
                    XnToolpath* tpR8A = nullptr;
                    XN_CHECK_STATUS(MakeFeedToolpath(arena, &polySpecs[0], k, &tpR8A));
                    XN_REQUIRE_TRUE(tpR8A != nullptr);
                    // ── 后一段（**不喂**）：直接取第 k 条起 ⇒ 首条段长恒 0 ───────
                    XnToolpath* tpR8U = nullptr;
                    XN_CHECK_STATUS(MakeFeedToolpath(arena, &polySpecs[k], 4 - k, &tpR8U));
                    XN_REQUIRE_TRUE(tpR8U != nullptr);
                    // ── 后一段（**喂**）：头部前置一条零位移记录（刀尖 = 上一段末点）
                    XnToolpath* tpR8F = nullptr;
                    XN_CHECK_STATUS(XnToolpath_Create(arena, &tpR8F));
                    XN_REQUIRE_TRUE(tpR8F != nullptr);
                    {
                        XnMove pre = MakeMove(XN_MOVE_DWELL, polySpecs[k - 1].pt.x,
                                              polySpecs[k - 1].pt.y, polySpecs[k - 1].pt.z,
                                              0.0);
                        pre.tool = 0;
                        XN_CHECK_STATUS(XnToolpath_Push(tpR8F, &pre));
                    }
                    for (int32_t i = k; i < 4; ++i) {
                        XnMove mv = MakeMove(polySpecs[i].kind, polySpecs[i].pt.x,
                                             polySpecs[i].pt.y, polySpecs[i].pt.z,
                                             polySpecs[i].feed);
                        mv.speedMode = polySpecs[i].speedMode;
                        mv.rpm = polySpecs[i].rpm;
                        XN_CHECK_STATUS(XnToolpath_Push(tpR8F, &mv));
                    }

                    XnSimReport r8aRep;
                    PrepareReport(&r8aRep);
                    XN_CHECK_STATUS(XnSim_Run(partId, opH, tpR8A, machH, &fOpts2, nullptr, &r8aRep));
                    XnSimTimeBreakdown r8aBd;
                    memset(&r8aBd, 0, sizeof(r8aBd));
                    r8aBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                    XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpR8A, &r8aBd));

                    XnSimReport r8uRep;
                    PrepareReport(&r8uRep);
                    XN_CHECK_STATUS(XnSim_Run(partId, opH, tpR8U, machH, &fOpts2, nullptr, &r8uRep));
                    XnSimTimeBreakdown r8uBd;
                    memset(&r8uBd, 0, sizeof(r8uBd));
                    r8uBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                    XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpR8U, &r8uBd));

                    XnSimReport r8fRep;
                    PrepareReport(&r8fRep);
                    XN_CHECK_STATUS(XnSim_Run(partId, opH, tpR8F, machH, &fOpts2, nullptr, &r8fRep));
                    XnSimTimeBreakdown r8fBd;
                    memset(&r8fBd, 0, sizeof(r8fBd));
                    r8fBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                    XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpR8F, &r8fBd));

                    // ① **现状（不喂）**：切片总工时**严格小于**整条（与 R4/R5 同向）
                    XN_CHECK_TRUE((r8aRep.cutTimeSec + r8uRep.cutTimeSec) < pRep.cutTimeSec);
                    XN_CHECK_TRUE((r8aBd.cutTimeSec + r8uBd.cutTimeSec) < pBd.cutTimeSec);
                    // ② **喂对之后**：切片总工时 == 整条总工时
                    //    ——门面与公共端**同时**锁（两条路径同源 ⇒ 判据强度一致）。
                    //    ⚠️ **容差 1e-12（不是 0）**：整条的工时是**运行累加器**
                    //    （`src/Sim/Time.cpp:910` 的 `cutTimeSec += segTime;`；门面侧
                    //    `src/Sim/Sim.cpp:609` 同构）⇒ 切在**中间**时，切片的累加序列
                    //    是 `((c1+c2)+…) + ((ck+ck+1)+…)`，与整条的 `((c1+c2)+c3)+…`
                    //    **结合律不同** ⇒ **逐位相等只对特定数值成立，是巧合**。
                    //    实测（`build/wave/w139_assoc3.py`，随机 200000 组、n ∈ 3..6）：
                    //      k=1（首段）违例 **0** / 200000  ⇒ 结构性；
                    //      k=n−1（末段）违例 **0** / 49694  ⇒ 结构性；
                    //      中间切点违例 **11.6% ~ 23.2%** ⇒ **数据依赖**。
                    //    ⇒ 容差 0 会在任何人改喂给 / 改折线时变成一条**与被测行为
                    //    无关**的红（埋雷）⇒ 这里用 **1e-12**（与 R4 / R5 同口径）；
                    //    信号量级 0.06 s ≫ 容差 1e-12 s ⇒ **判别力不变**。
                    XN_CHECK_NEAR(r8aRep.cutTimeSec + r8fRep.cutTimeSec, pRep.cutTimeSec, 1e-12,
                                  "R8 喂对后切片切削工时之和 == 整条（门面；容差 1e-12）");
                    XN_CHECK_NEAR(r8aBd.cutTimeSec + r8fBd.cutTimeSec, pBd.cutTimeSec, 1e-12,
                                  "R8 喂对后切片切削工时之和 == 整条（公共端；容差 1e-12）");
                    XN_CHECK_NEAR(r8aRep.totalTimeSec + r8fRep.totalTimeSec, pRep.totalTimeSec, 1e-12,
                                  "R8 喂对后切片总工时之和 == 整条（门面；容差 1e-12）");
                    XN_CHECK_NEAR(r8aBd.totalTimeSec + r8fBd.totalTimeSec, pBd.totalTimeSec, 1e-12,
                                  "R8 喂对后切片总工时之和 == 整条（公共端；容差 1e-12）");
                    // ②' **结构性逐位硬判据**（容差 **0**）：**首段切点（k=1）**与
                    //     **末段切点（k=n−1）**的累加序列与整条**同序同结合** ⇒
                    //     逐位相等是**结构性成立**的（穷举 0 违例，见上）：
                    //       · k=1：前一段只含 move0（len=0 ⇒ 引擎**不累加** ⇒ 贡献
                    //         恒 0.0）；后一段 = `(0+c1)+c2+…` 与整条**完全同序**
                    //         ⇒ 加 0.0 精确 ⇒ **逐位相等**；
                    //       · k=n−1：前一段 = `((0+c1)+c2)+…+c_{n−2}`；后一段 =
                    //         `0+c_{n−1}` ⇒ 和 = `A + c_{n−1}` ⇒ **与整条同序**。
                    //     ⚠️ **中间切点不满足**（结合律不同 ⇒ 可能差 1 ULP）⇒ 这里
                    //     **只对首/末段切点**下容差 0 的断言。
                    if (k == 1 || k == 3) {
                        XN_CHECK_NEAR(r8aRep.cutTimeSec + r8fRep.cutTimeSec, pRep.cutTimeSec, 0.0,
                                      "R8 首/末段切点：切片切削工时之和 == 整条（门面；**结构性逐位**；容差 0）");
                        XN_CHECK_NEAR(r8aBd.cutTimeSec + r8fBd.cutTimeSec, pBd.cutTimeSec, 0.0,
                                      "R8 首/末段切点：切片切削工时之和 == 整条（公共端；**结构性逐位**；容差 0）");
                    }
                    // ③ **喂与不喂的差额 == 被切那条段自身工时**（喂对 ⇒ 少算量归零）
                    XN_CHECK_NEAR(r8fRep.cutTimeSec - r8uRep.cutTimeSec, kSegTime[k - 1], 1e-12,
                                  "R8 喂对补回的恰是被切那条段自身工时（容差 1e-12）");
                    XN_CHECK_NEAR(r8fBd.cutTimeSec - r8uBd.cutTimeSec, kSegTime[k - 1], 1e-12,
                                  "R8 喂对补回的恰是被切那条段自身工时（公共端；容差 1e-12）");
                    // ④ **确定性**：同一份「喂过」的刀路算两次 ⇒ 逐位相同
                    //    ⚠️ 这里容差 **0** 是**结构性成立**的（与 ② 不同）：同一路径、
                    //    同一输入、同一累加顺序 ⇒ IEEE-754 逐位可复现（P6 确定性优先
                    //    于速度）⇒ 不受结合律影响。
                    XnSimReport r8fRep2;
                    PrepareReport(&r8fRep2);
                    XN_CHECK_STATUS(XnSim_Run(partId, opH, tpR8F, machH, &fOpts2, nullptr, &r8fRep2));
                    XnSimTimeBreakdown r8fBd2;
                    memset(&r8fBd2, 0, sizeof(r8fBd2));
                    r8fBd2.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                    XN_CHECK_STATUS(XnSimTime_Compute(partId, &tOpts, tpR8F, &r8fBd2));
                    XN_CHECK_NEAR(r8fRep2.cutTimeSec, r8fRep.cutTimeSec, 0.0,
                                  "R8 同输入两次求解逐位相同（门面；容差 0）");
                    XN_CHECK_NEAR(r8fBd2.cutTimeSec, r8fBd.cutTimeSec, 0.0,
                                  "R8 同输入两次求解逐位相同（公共端；容差 0）");
                }
            }

            /* ── **R6：圆弧切片 ⇒ 不可构造**（`XN_MATH_DEGENERATE`）────────────
             * 圆弧的**起点 = 上一条 Move 的刀尖**（IR 不携带起点）⇒ 切片后圆弧成了
             * **首条** ⇒ **无起点** ⇒ IR 写入门**拒绝**（D-56）⇒ 该陷阱在圆弧场景
             * **先以"构造失败"的形式暴露**，而不是"算少了"（W130 §3.4 实测）。 */
            {
                const FeedMoveSpec arcSpecs[2] = {
                    { XN_MOVE_FEED, XnVec3{ 9.0, 0.0, 5.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                      XnVec3{ 0.0, 0.0, 0.0 }, 0.0 },
                    { XN_MOVE_ARC,  XnVec3{ 0.0, 9.0, 5.0}, 1000.0, XN_SPEED_RPM, 3000.0,
                      XnVec3{ 0.0, 0.0, 5.0 }, 9.0 }
                };
                XnToolpath* tpArc = nullptr;
                XN_CHECK_STATUS(MakeFeedToolpath(arena, arcSpecs, 2, &tpArc));
                XN_REQUIRE_TRUE(tpArc != nullptr);
                // 把**圆弧**切成"新刀路的首条" ⇒ 无起点 ⇒ 写入门拒绝
                XnToolpath* tpArcSlice = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &tpArcSlice));
                XN_REQUIRE_TRUE(tpArcSlice != nullptr);
                XnMove arcMv;
                memset(&arcMv, 0, sizeof(arcMv));
                arcMv.structSize = static_cast<int32_t>(sizeof(XnMove));
                arcMv.kind = XN_MOVE_ARC;
                arcMv.pt = XnVec3{ 0.0, 9.0, 5.0 };
                arcMv.axis = XnAxis{ 0.0, 0.0, 1.0 };
                arcMv.feed = 1000.0;
                arcMv.speedMode = XN_SPEED_RPM;
                arcMv.rpm = 3000.0;
                arcMv.center = XnVec3{ 0.0, 0.0, 5.0 };
                arcMv.radius = 9.0;
                XN_CHECK_STATUS_EQ(XnToolpath_Push(tpArcSlice, &arcMv), XN_MATH_DEGENERATE);
                XN_CHECK_EQ(XnToolpath_Count(tpArcSlice), 0);   // **流长不变**（未写入）
            }

            /* ── **R7：公共端的空切分列不变式** ────────────────────────────────
             * `materialCutTimeSec + airCutTimeSec == cutTimeSec`（`Time.h` 的
             * **不变量**段明文）⇒ 回调只把 Move 序号 1 判为空切 ⇒ 该 Move 的
             * 10 mm（0.6 s）归空切，其余归材料 ⇒ 两边各 0.6 s。 */
            {
                XnSimTimeOpts aOpts = tOpts;
                aOpts.airCut = AirProbeMove1;
                aOpts.airCutCtx = nullptr;
                XnSimTimeBreakdown aBd;
                memset(&aBd, 0, sizeof(aBd));
                aBd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
                XN_CHECK_STATUS(XnSimTime_Compute(partId, &aOpts, tpR, &aBd));
                XN_CHECK_NEAR(aBd.materialCutTimeSec + aBd.airCutTimeSec, aBd.cutTimeSec,
                              0.0, "R7 空切分列之和 == 切削工时（容差 0）");
                XN_CHECK_EQ(aBd.nAirCutMoves, 1);
                XN_CHECK_NEAR(aBd.airCutTimeSec, 0.6, 1e-12,
                              "空切工时 = 10 mm ÷ 1000 mm/min（容差 1e-12）");
                XN_CHECK_NEAR(aBd.materialCutTimeSec, 0.6, 1e-12,
                              "材料切削工时 = 10 mm ÷ 1000 mm/min（容差 1e-12）");
                XN_CHECK_NEAR(aBd.cutTimeSec, 1.2, 1e-12,
                              "切削工时（含空切）= 20 mm ÷ 1000 mm/min（容差 1e-12）");
            }
        }

        XnThread_Unbind();
        XnStore_DestroyPartition(part);
        XnContext_Destroy(ctx);
    }

    XnArena_Destroy(arena);
}
