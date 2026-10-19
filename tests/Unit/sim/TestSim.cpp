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
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status}.h、
 *           XN/Math/Pos.h、XN/Motion/Toolpath.h、XN/Setup/Setup.h、XN/Sim/Sim.h
 *  导出:   用例 Unit.SimVoxelUnitSemantics、Unit.SimVoxelAutoDerive、
 *          Unit.SimFailureContract
 *  不变量: 用户体素值按 µm 解释；自动派生按内部 mm 口径；失败不改写调用方出参
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W52 测试组：L9 仿真首个单元测试文件；D-63 /
 *                     D-91 判别性测试 + 自动派生逐位不变 + 失败契约哨兵）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"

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

    XnArena_Destroy(arena);
}
