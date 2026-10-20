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
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status}.h、
 *           XN/Math/Pos.h、XN/Motion/Toolpath.h、XN/Setup/Setup.h、
 *           XN/Setup/StockQuery.h、XN/Sim/{Remove,Sim,Time}.h、XN/Tool/Tool.h
 *  导出:   用例 Unit.SimVoxelUnitSemantics、Unit.SimVoxelAutoDerive、
 *          Unit.SimFailureContract
 *  不变量: 用户体素值按 µm 解释；自动派生按内部 mm 口径；失败不改写调用方出参
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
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
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Remove.h"
#include "XN/Sim/Report.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Tool/Tool.h"

#include <cmath>
#include <limits>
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

    XnArena_Destroy(arena);
}
