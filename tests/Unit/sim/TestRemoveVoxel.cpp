/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestRemoveVoxel.cpp
 *  模块:   tests / Unit（L2 单元层）/ sim（L9 仿真与验证）/ 残料推进
 *  职责:   对残料推进的体素精度路径（`XnRemove_Predict` / `XnRemove_Apply`）做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 0.7.0 第 5 波（W-5）组员 A2 的交付落点**，由负责人预置空壳，
 *      组员 A2 **整体替换**本文件内容（空壳断言的是"桩如实返未实现"，落地后改为
 *      断言**真实行为**）。
 *
 *      **被测对象**：L9 的残料推进**体素精度路径**（`XN_REMOVE_VOXEL`）。该路径
 *      **纯算术、不依赖 XK** ⇒ 本文件在 `XN_WITH_XK=OFF`（默认构型）与 `ON`
 *      两个构型下**逐字相同**地通过 ⇒ 这本身就是"两个入口在无几何内核下真实
 *      可用"的证据（构型差异只在 `XN_NOTE` 的文案上）。
 *
 *      **断言口径**（覆盖验收清单的每一条）：
 *      ① **预测路径**：`XN_OK`；推进后 `predicted != 0` 且来源为
 *         `XN_STOCKSRC_PREDICTED`；**已加工面标记不被写**（`markFaces` 被忽略）。
 *      ② **权威路径**：`XN_OK`；推进后 `predicted == 0` 且来源为
 *         `XN_STOCKSRC_SIMULATED`；**写**已加工面标记（受 `markFaces` 控制）。
 *      ③ **权威路径拒绝预测残料**：预测来源的模型 ⇒ `XN_BAD_PARAM` 且模型
 *         **逐字节未改写**。
 *      ④ **非有限浮点被拒**：`cellXY` / `layerDZ` / `minThk` **逐字段**判
 *         非有限 ⇒ `XN_BAD_PARAM`（3 字段 × 3 坏值）。
 *      ⑤ **`<= 0` 浮点仍合法**：0 值与负值**不拒**（"用残料模型自身分辨率 /
 *         自身层厚 / 不设门槛"）。
 *      ⑥ **增量游标语义**：`lastMove` / `nApplied` / `volRemoved` 累计，游标与
 *         **残料来源**绑定（来源一变 ⇒ 游标作废并全量重推）。
 *      ⑦ **精度分级的诚实桩**：`XN_REMOVE_BREP` / `XN_REMOVE_HYBRID` ⇒
 *         `XN_NOT_IMPLEMENTED`（B-Rep 精化那半边依赖 XK）；哨兵
 *         `XN_REMOVE_NONE` ⇒ `XN_BAD_PARAM`。
 *      ⑧ **最小可加工厚度**（`minThk`）：推进后残留的薄片薄于门槛 ⇒ 该列
 *         **不推进**（薄片保留）。
 *      ⑨ **写入面的列冻结**（L5 现状）：已推进过的列**切不到更深** ⇒ 本层
 *         **如实上报**且模型**未被改写**（失败路径不改写调用方出参）。
 *
 *      ★ **⑨ 钉住的是 L5 写入面的**当前**行为**（`XnStockModel_TrimColumn` 把
 *      该列自身切到的最低面写成切深 ⇒ 列被冻结）⇒ 若 L5 侧修正该语义（更深的
 *      推进应当合法），**本组断言须同步改写**为"更深的推进被接受"。
 *
 *      **几何基准（全部可手算）**：毛坯 10×20×30、原点在底面中心 ⇒ 包围盒
 *      `(-5,-10,0) .. (5,10,30)`；残料网格 `cellXY = 0.25` ⇒ `nx = 40`、
 *      `ny = 80`（3200 列）；列心 `x = -5 + (i+0.5)·0.25`、`y = -10 + (j+0.5)·0.25`
 *      ⇒ 例如列心 `(0.125, 0.125)` ⇔ 列 `(i=20, j=40)`（跨 `x∈[0,0.25)`、
 *      `y∈[0,0.25)`）。刀具 `dia = 4` ⇒ 扫掠半径 2.0 ⇒ 刀盘覆盖判据 = 列心到
 *      刀尖轨迹的距离 `<= 2.0`（体素口径）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Mem.h、XN/Core/Status.h、
 *           XN/GeomPrep/Stock.h、XN/Motion/Toolpath.h、XN/Setup/Setup.h、
 *           XN/Setup/StockQuery.h、XN/Sim/Remove.h、XN/Tool/Tool.h
 *  导出:   用例 Unit.RemoveVoxelAdvance
 *  不变量: 失败路径不改写调用方出参（`cursor` / `stat`）；权威路径不覆盖预测
 *          残料；预测路径不写已加工面标记
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev2  W-5 组员 A2：整体替换空壳 —— 断言**真实行为**
 *                    （体素路径真实现；覆盖验收清单 ①–⑨）
 *      2026-10-25  rev1  W-5 负责人预置：空壳占位（待组员 A2 整体替换）
 *============================================================================*/
#include "Framework/Assert.h"
#include "Framework/Runner.h"

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Remove.h"
#include "XN/Tool/Tool.h"

#include <cmath>
#include <limits>
#include <stddef.h>
#include <string.h>

namespace {

/// 盒状毛坯（10 × 20 × 30；恒等右手系，原点在**底面中心** ⇒ 包围盒 z ∈ [0, 30]）。
///
/// @note 坐标约定见 `src/Setup/StockQuery.cpp` 的文件头缺口 ④：原点在底面中心、
///       局部 Z 取 [0, h] ⇒ 包围盒 `(-5,-10,0) .. (5,10,30)`。
XnStock BaseStock()
{
    XnStock s;
    memset(&s, 0, sizeof(s));
    s.type = XN_STOCK_BLOCK;
    s.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    s.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
    s.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
    s.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    s.size = XnVec3{ 10.0, 20.0, 30.0 };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 造一把平底铣刀（直径 `dia`；无磨损 ⇒ 扫掠半径 = `dia/2`）。
XnTool MakeTool(double dia)
{
    XnTool t;
    memset(&t, 0, sizeof(t));
    t.number = 1;
    t.kind = XN_TOOL_MILL;
    t.geom = XN_GEOM_FLAT;
    t.dia = dia;
    t.fluteLen = 30.0;
    t.fluteZ = 3.0;
    return t;
}

/// 造一条零填充的 Move（**逐字节确定**，便于逐位比对）。
XnMove MakeMove(XnMoveKind kind, double x, double y, double z)
{
    XnMove mv;
    memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind = kind;
    mv.pt = XnVec3{ x, y, z };
    mv.axis = XnAxis{ 0.0, 0.0, 1.0 };
    mv.feed = 100.0;
    mv.speedMode = XN_SPEED_RPM;
    mv.rpm = 3000.0;
    mv.comp = XN_COMP_OFF;
    mv.link = XN_LINK_NONE;
    return mv;
}

/// 体素路径的推进选项（`cellXY` / `layerDZ` / `minThk` 全部取"用缺省"语义）。
XnRemoveOpts MakeVoxelOpts()
{
    XnRemoveOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnRemoveOpts));
    o.precision = XN_REMOVE_VOXEL;
    o.markFaces = 1;
    o.incremental = 0;
    o.cellXY = 0.0;   // <= 0 = 用残料模型自身分辨率
    o.layerDZ = 0.0;  // <= 0 = 用残料模型自身层厚
    o.minThk = 0.0;   // 不设最小可加工厚度门槛
    return o;
}

/// 读某列的残料柱顶（工件系 Z，mm）；查询失败返 NaN（调用方据此判失败）。
double ProbeTop(const XnStockModel* model, double x, double y)
{
    XnStockProbe probe = {};
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    if (XnStockQuery_Probe(model, x, y, &probe) != XN_OK) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return probe.topZ;
}

/// 读残料模型的来源三态（读失败返 `XN_STOCKSRC_NONE`）。
XnStockSource ReadSource(const XnStockModel* model)
{
    XnStockSource src = XN_STOCKSRC_NONE;
    if (XnStockQuery_Source(model, &src) != XN_OK) {
        return XN_STOCKSRC_NONE;
    }
    return src;
}

/// 残料模型的"内容快照"（用于失败路径的"逐字节未改写"核对）。
///
/// @note 只取**公共可观测**的量（`predicted` / `source` / 两个体量字段）⇒
///       足以证明"失败路径没有改动模型"（失败路径若改了模型，这四项必有一变）。
struct ModelSnapshot
{
    int32_t predicted;    ///< `predicted` 派生量
    int32_t source;       ///< 来源三态（按整数值取，避免读枚举越界）
    double  residualVol;  ///< 剩余材料体积（mm³）
    double  removedVol;   ///< 已去除材料体积（mm³）
};

ModelSnapshot Snapshot(const XnStockModel* model)
{
    ModelSnapshot s = {};
    s.predicted = model->predicted;
    s.source = model->source;
    s.residualVol = model->residualVol;
    s.removedVol = model->removedVol;
    return s;
}

/// 两个快照逐字段相同？（体量字段按**位模式**比 ⇒ `0.0` 与 `-0.0` 不被混同）。
bool SameSnapshot(const ModelSnapshot& a, const ModelSnapshot& b)
{
    return a.predicted == b.predicted && a.source == b.source &&
           memcmp(&a.residualVol, &b.residualVol, sizeof(double)) == 0 &&
           memcmp(&a.removedVol, &b.removedVol, sizeof(double)) == 0;
}

}  // namespace

XN_TEST(Unit, RemoveVoxelAdvance)
{
    XnArena* arena = nullptr;
    XN_REQUIRE_TRUE(XnArena_Create(&arena, nullptr) == XN_OK);
    XN_REQUIRE_TRUE(arena != nullptr);

    const XnStock stock = BaseStock();
    const XnTool tool = MakeTool(4.0);   // 扫掠半径 2.0

    /* ══ ① 预测路径：真实推进 + 来源标签 + 不写已加工面标记 ═════════════════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        XnRemoveOpts opts = MakeVoxelOpts();
        opts.markFaces = 1;   // ★ 预测路径**必须忽略**它（补标记等于伪造权威）
        XnRemoveStat stat;
        memset(&stat, 0, sizeof(stat));
        stat.structSize = static_cast<int32_t>(sizeof(XnRemoveStat));

        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &opts;
        req.stat = &stat;

        XN_CHECK_STATUS(XnRemove_Predict(0, &req, model));

        /* 来源三态：预测 ⇒ `predicted != 0` 且来源为 `XN_STOCKSRC_PREDICTED`。 */
        XN_CHECK_EQ(static_cast<long long>(model->predicted), 1LL);
        XN_CHECK_EQ(static_cast<long long>(ReadSource(model)),
                    static_cast<long long>(XN_STOCKSRC_PREDICTED));

        /* 推进结果：刀盘（半径 2.0）覆盖的列被切到 **z = 10**；未覆盖的列不动。
         * 列心 `(0.125, 0.125)` 到刀尖 (0,0) 的距离 0.177 ⇒ 覆盖；
         * 列心 `(1.875, 0.125)` 的距离 1.875 ⇒ 覆盖（边界内）；
         * 列心 `(2.125, 0.125)` 的距离 2.125 ⇒ **不**覆盖（边界外）。 */
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 10.0, 1e-12,
                      "刀盘覆盖的列被切到刀尖深度 10mm（体素口径）");
        XN_CHECK_NEAR(ProbeTop(model, 1.875, 0.125), 10.0, 1e-12,
                      "距刀尖 1.875mm 的列（半径 2.0 内）同样被推进");
        XN_CHECK_NEAR(ProbeTop(model, 2.125, 0.125), 30.0, 1e-12,
                      "距刀尖 2.125mm 的列（半径 2.0 外）不被推进");
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 2.125), 30.0, 1e-12,
                      "刀盘外的列（Y 向）不被推进");
        XN_CHECK_NEAR(ProbeTop(model, 4.875, 9.875), 30.0, 1e-12,
                      "远端列保持毛坯顶（推进不越界）");

        /* 统计：覆盖 Move 数、触及列数、去除体积、最大切深。 */
        XN_CHECK_EQ(stat.nMoves, 1);
        XN_CHECK_TRUE(stat.nColumns > 0);
        XN_CHECK_NEAR(stat.maxDepth, 20.0, 1e-12, "最大切深 = 毛坯顶 30 − 刀尖 10");
        XN_CHECK_TRUE(stat.volRemoved > 0.0);

        /* 体量账守恒：残料 + 已去除 = 初始材料体积（10×20×30 = 6000 mm³）。 */
        XN_CHECK_NEAR(model->residualVol + model->removedVol, 6000.0, 1e-9,
                      "体量账守恒（残料 + 已去除 = 初始体积）");
        XN_CHECK_NEAR(stat.volRemoved, model->removedVol, 1e-9,
                      "统计的去除体积与模型体量账一致（同一口径）");

        /* **预测路径不写已加工面标记**：`machined` 报 `NA`（来源不携带该信息）
         * ⇒ 上层据"不可得"拒绝把它当作"已加工"。 */
        XnMachinedState machined = XN_MACHINED_NO;
        XN_CHECK_STATUS(XnStockQuery_Machined(model, 0.125, 0.125, &machined));
        XN_CHECK_EQ(static_cast<long long>(machined), static_cast<long long>(XN_MACHINED_NA));
        XN_NOTE("预测路径：来源 = 预测、`predicted = 1`、`machined = NA`（未携带"
                "已加工信息）⇒ 上层可显示『未经仿真验证』");
    }

    /* ══ ② 权威路径：真实推进 + 来源标签 + 写已加工面标记 ═════════════════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        XnRemoveOpts opts = MakeVoxelOpts();
        opts.markFaces = 1;
        XnRemoveStat stat;
        memset(&stat, 0, sizeof(stat));
        stat.structSize = static_cast<int32_t>(sizeof(XnRemoveStat));

        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &opts;
        req.stat = &stat;

        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));

        /* 来源三态：权威 ⇒ `predicted == 0` 且来源为 `XN_STOCKSRC_SIMULATED`。 */
        XN_CHECK_EQ(static_cast<long long>(model->predicted), 0LL);
        XN_CHECK_EQ(static_cast<long long>(ReadSource(model)),
                    static_cast<long long>(XN_STOCKSRC_SIMULATED));

        /* 残料内容与预测路径同源（体素路径共用同一套推进算子）。 */
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 10.0, 1e-12,
                      "权威路径同样把覆盖的列切到 10mm");
        XN_CHECK_TRUE(model->removedVol > 0.0);

        /* **权威路径写已加工面标记**（`markFaces` 为开）⇒ `machined = YES`。 */
        XnMachinedState machined = XN_MACHINED_NO;
        XN_CHECK_STATUS(XnStockQuery_Machined(model, 0.125, 0.125, &machined));
        XN_CHECK_EQ(static_cast<long long>(machined), static_cast<long long>(XN_MACHINED_YES));
        XN_CHECK_TRUE(stat.nColumns > 0);
    }

    /* ══ ②-2 `markFaces` 为关 ⇒ 不写已加工面标记（清根资格判据的开关）════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        XnRemoveOpts opts = MakeVoxelOpts();
        opts.markFaces = 0;
        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &opts;

        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));
        XnMachinedState machined = XN_MACHINED_YES;
        XN_CHECK_STATUS(XnStockQuery_Machined(model, 0.125, 0.125, &machined));
        XN_CHECK_EQ(static_cast<long long>(machined), static_cast<long long>(XN_MACHINED_NO));
    }

    /* ══ ③ 权威路径**拒绝**预测残料 ⇒ 模型逐字节未改写 ═══════════════════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);
        XN_CHECK_STATUS(XnStockModel_SetSource(model, XN_STOCKSRC_PREDICTED));

        XnRemoveOpts opts = MakeVoxelOpts();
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

        const ModelSnapshot before = Snapshot(model);
        XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &req, model), XN_BAD_PARAM);
        /* 模型逐字节未改写（来源标签未被清零 ⇒ 上层仍能显示"未经仿真验证"）。 */
        const ModelSnapshot after = Snapshot(model);
        XN_CHECK_TRUE(SameSnapshot(before, after));
        XN_CHECK_EQ(static_cast<long long>(ReadSource(model)),
                    static_cast<long long>(XN_STOCKSRC_PREDICTED));
        /* 出参哨兵未被改写（失败路径不改写调用方出参）。 */
        XN_CHECK_EQ(cursor.lastMove, 4242);
        XN_CHECK_EQ(stat.nMoves, 777);
    }

    /* ══ ④ 非有限浮点被拒（3 字段 × 3 坏值）；出参逐字节未改写 ═════════════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        const double bads[3] = { std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity(),
                                 -std::numeric_limits<double>::infinity() };
        for (int f = 0; f < 3; ++f) {
            for (int b = 0; b < 3; ++b) {
                XnRemoveOpts bad = MakeVoxelOpts();
                if (f == 0) {
                    bad.cellXY = bads[b];
                } else if (f == 1) {
                    bad.layerDZ = bads[b];
                } else {
                    bad.minThk = bads[b];
                }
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
                req.opts = &bad;
                req.cursor = &cursor;
                req.stat = &stat;

                XN_CHECK_STATUS_EQ(XnRemove_Predict(0, &req, model), XN_BAD_PARAM);
                XN_CHECK_EQ(cursor.lastMove, 4242);
                XN_CHECK_EQ(stat.nMoves, 777);
                XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &req, model), XN_BAD_PARAM);
                XN_CHECK_EQ(cursor.lastMove, 4242);
                XN_CHECK_EQ(stat.nMoves, 777);
            }
        }
        XN_NOTE("remove-opts 守卫：9 组非有限（3 字段 × 3 坏值）⇒ XN_BAD_PARAM 且"
                "出参逐字节未改写");
    }

    /* ══ ⑤ `<= 0` 的浮点**仍合法**（用模型自身分辨率 / 层厚 / 不设门槛）════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        /* 5-1：全 0（"用缺省"语义）⇒ 真实现可用。 */
        XnStockModel* modelZero = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &modelZero));
        XN_REQUIRE_TRUE(modelZero != nullptr);
        XnRemoveOpts zero = MakeVoxelOpts();
        XnRemoveRequest reqZero;
        memset(&reqZero, 0, sizeof(reqZero));
        reqZero.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        reqZero.tp = tp;
        reqZero.tool = &tool;
        reqZero.opts = &zero;
        XN_CHECK_STATUS(XnRemove_Predict(0, &reqZero, modelZero));
        XN_CHECK_NEAR(ProbeTop(modelZero, 0.125, 0.125), 10.0, 1e-12,
                      "全 0 选项下推进真实发生（未误拒合法的『用缺省』语义）");

        /* 5-2：负值**也是合法值**（只判非有限，不判 0 / 负）⇒ 同样真推进。 */
        XnStockModel* modelNeg = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &modelNeg));
        XN_REQUIRE_TRUE(modelNeg != nullptr);
        XnRemoveOpts neg = MakeVoxelOpts();
        neg.cellXY = -1.0;
        neg.layerDZ = -2.0;
        neg.minThk = -0.5;
        XnRemoveRequest reqNeg;
        memset(&reqNeg, 0, sizeof(reqNeg));
        reqNeg.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        reqNeg.tp = tp;
        reqNeg.tool = &tool;
        reqNeg.opts = &neg;
        XN_CHECK_STATUS(XnRemove_Predict(0, &reqNeg, modelNeg));
        XN_CHECK_NEAR(ProbeTop(modelNeg, 0.125, 0.125), 10.0, 1e-12,
                      "负值选项未误拒（只判非有限）⇒ 推进照常发生");
        XN_NOTE("remove-opts 守卫：0 值 / 负值**不拒**（合法值）⇒ 未误拒");
    }

    /* ══ ⑥ 增量游标语义：lastMove / nApplied / volRemoved 累计 + 来源绑定 ══ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        const XnMove mv1 = MakeMove(XN_MOVE_FEED, 0.0, 5.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv0));
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv1));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        XnRemoveOpts opts = MakeVoxelOpts();
        opts.incremental = 1;
        XnRemoveCursor cursor;
        memset(&cursor, 0, sizeof(cursor));
        cursor.structSize = static_cast<int32_t>(sizeof(XnRemoveCursor));
        cursor.lastMove = -1;
        XnRemoveStat stat;
        memset(&stat, 0, sizeof(stat));
        stat.structSize = static_cast<int32_t>(sizeof(XnRemoveStat));

        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &opts;
        req.cursor = &cursor;
        req.stat = &stat;

        /* 第一次：全条推进（游标从 -1 起）⇒ lastMove = 1、nApplied = 2。 */
        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));
        XN_CHECK_EQ(cursor.lastMove, 1);
        XN_CHECK_EQ(cursor.nApplied, 2);
        XN_CHECK_TRUE(cursor.volRemoved > 0.0);
        XN_CHECK_EQ(static_cast<long long>(cursor.source),
                    static_cast<long long>(XN_STOCKSRC_SIMULATED));
        const double volAfterFirst = cursor.volRemoved;
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 10.0, 1e-12,
                      "第一次推进切到 10mm");
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 8.125), 30.0, 1e-12,
                      "第一次推进**够不到** y = 8.125 的列（刀路只到 y = 5）");

        /* 第二次：**续推**（刀路增长一条 Move）⇒ 游标接着上次的序号往下走。 */
        const XnMove mv2 = MakeMove(XN_MOVE_FEED, 0.0, 8.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv2));
        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));
        XN_CHECK_EQ(cursor.lastMove, 2);
        XN_CHECK_EQ(cursor.nApplied, 3);   // 累计（不是覆盖）
        XN_CHECK_TRUE(cursor.volRemoved > volAfterFirst);   // 累计
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 8.125), 10.0, 1e-12,
                      "续推只处理新加入的 Move（新区域被推进到 10mm）");
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 10.0, 1e-12,
                      "续推不动已推进过的区域（残料不被回填）");
        XN_NOTE("增量游标：lastMove / nApplied / volRemoved 累计；游标与残料来源绑定");
    }

    /* ══ ⑥-2 游标与来源绑定：来源一变 ⇒ 游标作废并**全量重推** ════════════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        const XnMove mv1 = MakeMove(XN_MOVE_FEED, 0.0, 5.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv0));
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv1));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);
        XN_CHECK_STATUS(XnStockModel_SetSource(model, XN_STOCKSRC_SIMULATED));

        XnRemoveOpts opts = MakeVoxelOpts();
        opts.incremental = 1;
        XnRemoveCursor cursor;
        memset(&cursor, 0, sizeof(cursor));
        cursor.structSize = static_cast<int32_t>(sizeof(XnRemoveCursor));
        cursor.lastMove = 1;      // 假装已推进过前两条
        cursor.nApplied = 2;
        cursor.volRemoved = 123.0;
        cursor.source = XN_STOCKSRC_PREDICTED;   // ★ 与模型来源**不一致** ⇒ 游标作废

        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &opts;
        req.cursor = &cursor;

        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));
        /* 来源变了 ⇒ 游标作废 ⇒ **重置并全量重推**（不是静默跳过已推进段）：
         * `nApplied` 被**重置**为本次全量重推的 Move 数（若沿用"累计"，
         * 它会是 2 + 2 = 4）⇒ 这条断言即是"重置"的判别点。 */
        XN_CHECK_EQ(cursor.nApplied, 2);
        XN_CHECK_TRUE(cursor.volRemoved > 0.0);
        XN_CHECK_EQ(static_cast<long long>(cursor.source),
                    static_cast<long long>(XN_STOCKSRC_SIMULATED));
    }

    /* ══ ⑦ 精度分级：B-Rep / 混合档 = **诚实桩**；哨兵值 = 参数非法 ═══════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        const int32_t tiers[2] = { XN_REMOVE_BREP, XN_REMOVE_HYBRID };
        for (int t = 0; t < 2; ++t) {
            XnRemoveOpts o = MakeVoxelOpts();
            o.precision = tiers[t];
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
            req.opts = &o;
            req.cursor = &cursor;
            req.stat = &stat;

            XN_CHECK_STATUS_EQ(XnRemove_Predict(0, &req, model), XN_NOT_IMPLEMENTED);
            XN_CHECK_EQ(cursor.lastMove, 4242);
            XN_CHECK_EQ(stat.nMoves, 777);
            XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &req, model), XN_NOT_IMPLEMENTED);
            XN_CHECK_EQ(cursor.lastMove, 4242);
            XN_CHECK_EQ(stat.nMoves, 777);
        }

        /* 哨兵精度（`XN_REMOVE_NONE`）⇒ 参数非法（实现须拒绝）。 */
        XnRemoveOpts none = MakeVoxelOpts();
        none.precision = XN_REMOVE_NONE;
        XnRemoveRequest reqNone;
        memset(&reqNone, 0, sizeof(reqNone));
        reqNone.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        reqNone.tp = tp;
        reqNone.tool = &tool;
        reqNone.opts = &none;
        XN_CHECK_STATUS_EQ(XnRemove_Predict(0, &reqNone, model), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &reqNone, model), XN_BAD_PARAM);
        XN_NOTE("精度分级：体素档真实现；B-Rep / 混合档 = 诚实桩（XN_NOT_IMPLEMENTED）");
    }

    /* ══ ⑧ `minThk`：推进后残留的薄片薄于门槛 ⇒ 该列**不推进** ═══════════ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove mv = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        XnRemoveOpts o = MakeVoxelOpts();
        o.minThk = 25.0;   // 切到 10mm ⇒ 残留薄片 10mm < 25mm ⇒ 不得推进
        XnRemoveStat stat;
        memset(&stat, 0, sizeof(stat));
        stat.structSize = static_cast<int32_t>(sizeof(XnRemoveStat));
        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &o;
        req.stat = &stat;

        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 30.0, 1e-12,
                      "薄片薄于 minThk ⇒ 该列不推进（薄片保留）");
        XN_CHECK_EQ(stat.nColumns, 0);
        XN_CHECK_NEAR(stat.volRemoved, 0.0, 1e-12, "未推进 ⇒ 无材料被去除");
        XN_NOTE("minThk：推进后残留薄片薄于门槛 ⇒ 该列不推进（口径待负责人确认）");
    }

    /* ══ ⑨ 写入面的**列冻结**（L5 现状）：更深的推进被拒 ⇒ 模型未被改写 ══ */
    {
        XnToolpath* tp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &tp) == XN_OK);
        XN_REQUIRE_TRUE(tp != nullptr);
        const XnMove shallow = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 10.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &shallow));

        XnStockModel* model = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(0, &stock, arena, &model));
        XN_REQUIRE_TRUE(model != nullptr);

        XnRemoveOpts o = MakeVoxelOpts();
        XnRemoveRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.tool = &tool;
        req.opts = &o;

        XN_CHECK_STATUS(XnRemove_Apply(0, &req, model));
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 10.0, 1e-12, "第一次推进切到 10mm");

        /* 同一列再切更深 ⇒ L5 写入面拒绝（该列自身切到的最低面已被写成 10mm）
         * ⇒ 本层**如实上报**（沿用写入面口径 `XN_BAD_PARAM`）且**模型未被改写**
         * ⇒ **不静默少推进**（少推进 = 残料被高估 = 清根多切 ⇒ 过切方向）。 */
        const XnMove deeper = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 5.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &deeper));
        const ModelSnapshot before = Snapshot(model);
        XN_CHECK_STATUS_EQ(XnRemove_Apply(0, &req, model), XN_BAD_PARAM);
        const ModelSnapshot after = Snapshot(model);
        XN_CHECK_TRUE(SameSnapshot(before, after));
        XN_CHECK_NEAR(ProbeTop(model, 0.125, 0.125), 10.0, 1e-12,
                      "被拒绝的更深推进没有改动模型（列仍停在 10mm）");
        XN_NOTE("列冻结（L5 写入面现状）：更深的推进被拒并如实上报 ⇒ 待 L5 侧裁决");
    }

    /* ══ ⑩ 无 XK 构型可用（本路径**纯算术** ⇒ 不依赖几何内核）═════════════ */
#ifdef XN_HAVE_XK
    XN_NOTE("XK 构型：体素路径同样真实可用（推进算子与几何内核无关）");
#else
    XN_NOTE("无 XK 构型（默认）：体素路径真实可用 ⇒ 两个入口不依赖几何内核");
#endif

    XnArena_Destroy(arena);
}
