/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSimFacade.cpp
 *  模块:   tests / Unit（L2 单元层）/ sim（L9 仿真与验证）/ clash（碰撞检测）
 *  职责:   公共碰撞入口 `XnSimClash_Check` 的行为断言（诚实桩 / 覆盖披露 / 漏检边界 /
 *          命中集合）＋ 门面 `XnSim_CheckClash` 仍是诚实桩的守卫
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件把「早已公共、早已实现」的碰撞检测第一次钉成常驻断言**
 *      （0.5.0 W-1 · G-05′）。`XnSimClash_Check`（`include/XN/Sim/Clash.h`）本身是
 *      **完整实现**（逐 Move 组件求交 ＋ 覆盖披露 ＋ 漏检边界计数 ＋ 命中截断 ＋
 *      非有限守卫），它的几何能力是**注入点**（`XnSimClashBackend` ＋
 *      `XnSimClashQueryFn`）⇒ ⇒ **不需要 XK 就能真跑一遍** ⇒ ⇒ 本文件注入一个
 *      **仓内自造的解析式假后端**（只用查询携带的**解析量**：刀尖 / 刀轴 / 组件长度 /
 *      组件半径 / 组件近端距离）⇒ ⇒ **本层 XK-free**，且**不引入任何几何依赖**。
 *
 *      **假后端必须保守**（`Clash.h` 的后端契约：「宁可假阳性不可漏检」）⇒ ⇒ 本文件
 *      的假后端**只在能证明分离时**回答「不相交」（① 轴向可证分离 ② 径向可证分离），
 *      **其余一律回答「相交」** ⇒ ⇒ 「算不出就说不相交」在本实现里**不可能发生**。
 *
 *      **判据 ②（假绿防线）**：**不注入后端 ⇒ 入口必须诚实返回 `XN_NOT_IMPLEMENTED`
 *      且结果结构逐字节未改写** —— 返回 `XN_OK` 等于宣告「检过了、干净」⇒ 那是假绿。
 *
 *      **判据 ③（三项断言）**：① 覆盖位「**置位 ⟺ 确实执行过**」，没检的那类**不得**
 *      置位；② 刀柄只检非切削段时**漏检边界必须披露**（`nHolderSkipMoves > 0` ＋
 *      `XN_CLASHCOV_HOLDER_NONCUT` 置位）；③ 命中集合的 `moveIndex` 落在刀路 Move
 *      序号范围内，且命中数与后端回答**逐条一致**（位置 / 深度 / 部位 / 对象）。
 *
 *      **门面 `XnSim_CheckClash` 仍是诚实桩**（公共头写明「本入口的可用形态是
 *      `XnSimClash_Check`」）⇒ 本文件钉住它**不得**变成假绿（门面级拿不到几何后端）。
 *
 *      **与 bench 侧那份假后端的关系**：bench（`bench/BenchMain.cpp`）另有一份**最小
 *      解析式**的同名物；两处**不合并**（`bench/` 不在 `tests/` 的 include 路径上，
 *      反之亦然 ⇒ 无共享夹具通道）⇒ ⇒ 但**语义必须一致** ⇒ ⇒ 两边的回答判据写成
 *      **同一句话**（对照表见交卷报告）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Handle,Mem,Status,Store,
 *           Thread}.h、XN/Math/Pos.h、XN/Tool/Tool.h、XN/Machine/Machine.h、
 *           XN/Motion/Toolpath.h、XN/Setup/Setup.h、XN/Sim/Sim.h、XN/Sim/Clash.h
 *  导出:   用例 Unit.SimClashNoBackendHonestStub、Unit.SimClashCoverageSemantics、
 *           Unit.SimClashHolderNonCutBoundary、Unit.SimClashHitSetAudit、
 *           Unit.SimClashBackendFailureContract、Unit.SimFacadeCheckClashHonestStub
 *  不变量: ① 无后端 ⇒ `XN_NOT_IMPLEMENTED` 且结果逐字节未改写；② 覆盖位被置位 ⟺
 *          对应检查确实执行过（未检者不置位）；③ 命中记录的 `moveIndex` 落在
 *          `[0, XnToolpath_Count)` 且与后端回答逐条一致；④ 刀柄只检非切削段时
 *          `nHolderSkipMoves` 等于**切削段 Move 数**且 `XN_CLASHCOV_HOLDER_NONCUT` 置位
 *  线程:   单线程（测试工具；实体表与分区为用例私有）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev2  ★ **夹具类目标从「永远检不到」变成「真被查询过」**
 *                     （**零公共头改动**；断言**成对**翻转）：
 *                     ① **根因**：夹具类目标检不到**不是**契约缺字段、**也不是**判定缺
 *                        分支，而是**仓内没有可绑定的夹具实体** ⇒ `opts->fixture` 恒为
 *                        0 ⇒ 引擎在目标循环里 `continue` 掉整个夹具对象 ⇒ 覆盖位
 *                        `XN_CLASHCOV_FIXTURE` **永不置位**。
 *                     ② **处置**：以**同分区的 `XnSetup` 实体句柄**作「**夹具在场令牌**」
 *                        （`Clash.h` 的该槽位**本层从不解引用**，只判非空 ＋ 判分区 ⇒ ⇒
 *                        **零公共头改动、零 ABI 重拍**；几何仍由**解析式假后端**提供）。
 *                     ③ **断言成对**：`SimClashCoverageSemantics` 的**正向**（令牌在 ⇒
 *                        覆盖位**置位** ＋ `nFixtureHits > 0`）与**反向**（令牌空 ⇒
 *                        覆盖位**不置位**）**同处一案**（情形 ④）⇒ ⇒ **判据能红**
 *                        （令牌置空 ⇒ 覆盖位回落 ＋ 查询数回落到 12 次/Move）。
 *                        ★ **不另立新用例** ⇒ ⇒ 零改动 `tests/Framework/TestMain.cpp`
 *                        的**声明清单**（该清单是框架的交叉校验面 ⇒ 增删用例必须
 *                        同步它 ⇒ 本轮**不越路权**改它）。
 *      2026-10-24  rev1  初版（0.5.0 W-1 · G-05′：碰撞能力实测化 ＋ 常驻单测）——
 *                     假后端 ＋ 六个用例（诚实桩 / 覆盖披露 / 漏检边界 / 命中集合 /
 *                     后端故障契约 / 门面诚实桩守卫）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"

#include <cmath>
#include <stdint.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

// ── 合成场景（假后端自带的解析"世界模型"）──────────────────────────────────
//
// 每个检测对象被建模成「**轴向区间 × 以 z 轴为心的 XY 圆盘**」；刀具组件被建模成
// 「**胶囊**（轴线段 ＋ 半径）」⇒ 两者是否相交**可解析判定**，且只需查询携带的解析量
// ⇒ ⇒ **本层 XK-free**。
//
// ★ **保守契约**：本模型**只在能证明分离时**回答「不相交」——
//   ① **轴向可证分离**：胶囊的 z 区间与目标的 z 区间不相交；
//   ② **径向可证分离**：胶囊到 z 轴的最小水平距离 > 目标半径 ＋ 组件半径。
//   **其余一律回答「相交」**（宁可假阳性不可漏检）。
struct XnTestClashScene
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

/// 假后端记下的一条「相交」回答（供断言与引擎写出的命中记录逐条对账）。
struct XnTestClashHitLog
{
    int32_t     moveIndex; ///< 触发该回答的 Move 序号
    XnSimHitKind kind;     ///< 被查询的组件
    XnSimTarget target;    ///< 被查询的检测对象
    XnVec3      pt;        ///< 回答给出的命中位置
    double      depth;     ///< 回答给出的侵入深度
};

/// 假后端的运行期台账（测试专用：统计回答类别，供断言对账）。
struct XnTestClashBackend
{
    XnTestClashScene   scene;       ///< 合成场景
    int32_t            nQueries;    ///< 收到的查询数
    int32_t            nHitAnswers; ///< 回答「相交」的次数
    int32_t            nMissAnswers;///< 回答「不相交」的次数
    int32_t            nAxialMiss;  ///< 因轴向可证分离而回答「不相交」的次数
    int32_t            nRadialMiss; ///< 因径向可证分离而回答「不相交」的次数
    int32_t            forceFail;   ///< 非 0 = 每次查询都报失败（**测试专用故障注入**）
    int32_t            nHitLog;     ///< 已记下的「相交」回答条数
    XnTestClashHitLog  hits[64];    ///< 「相交」回答台账（上限 64；超出不再记）
};

/// 取目标对象的解析区域（轴向区间 ＋ XY 半径）。
///
/// @param scene  合成场景
/// @param target 检测对象
/// @param z0     接收轴向下沿（mm）
/// @param z1     接收轴向上沿（mm）
/// @param r      接收 XY 半径（mm）
/// @return 恒返回 true（四个检测对象都有解析区域；未知对象走保守分支）
bool SceneRegion(const XnTestClashScene& scene, XnSimTarget target,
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
double ClosestParam(double x0, double y0, double x1, double y1)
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
double ClampTo(double v, double lo, double hi)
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
/// @param[in]  ctx 调用方上下文（本文件的台账）
/// @param[in]  q   求交请求（只读）
/// @param[out] ans 接收求交结论
/// @return 0 表示查询成功；非 0 表示查询本身失败
/// @note **只用解析量**（`tip` / `axis` / `compLength` / `compRadius` / `compOffset`）
///       ⇒ **不引入 XK**（本层 XK-free 判据）。
/// @note ★ **保守**：**只在能证明分离时**回答「不相交」（轴向可证分离 / 径向可证分离）；
///       **其余一律回答「相交」** ⇒ 「算不出就说不相交」在本实现里不可能发生。
int32_t FakeClashQuery(void* ctx, const XnSimClashQuery* q, XnSimClashAnswer* ans)
{
    XnTestClashBackend* be = static_cast<XnTestClashBackend*>(ctx);
    if (be == nullptr || q == nullptr || ans == nullptr) {
        return 1;
    }
    be->nQueries += 1;
    if (be->forceFail != 0) {
        return 1;  // 故障注入（测试专用；非「回答」类别）
    }
    /* 守卫：查询量非有限 ⇒ **查询失败**（不猜、不夹值）——与引擎对答案的非有限
       守卫同向：宁可报失败，也不要用一个猜出来的结论冒充判定。 */
    if (!std::isfinite(q->tip.x) || !std::isfinite(q->tip.y) || !std::isfinite(q->tip.z) ||
        !std::isfinite(q->axis.x) || !std::isfinite(q->axis.y) || !std::isfinite(q->axis.z) ||
        !std::isfinite(q->compLength) || !std::isfinite(q->compRadius) ||
        !std::isfinite(q->compOffset)) {
        return 1;
    }

    double z0 = 0.0;
    double z1 = 0.0;
    double r = 0.0;
    const bool known = SceneRegion(be->scene, q->target, &z0, &z1, &r);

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
        be->nHitAnswers += 1;
        return 0;
    }

    // ① **轴向可证分离** ⇒ 不相交
    const double zLo = (p0z < p1z ? p0z : p1z) - rad;
    const double zHi = (p0z > p1z ? p0z : p1z) + rad;
    if (zHi < z0 || zLo > z1) {
        ans->hit = 0;
        ans->pt = q->tip;
        ans->depth = 0.0;
        be->nMissAnswers += 1;
        be->nAxialMiss += 1;
        return 0;
    }

    // ② **径向可证分离** ⇒ 不相交
    const double t = ClosestParam(p0x, p0y, p1x, p1y);
    const double cx = p0x + (t * (p1x - p0x));
    const double cy = p0y + (t * (p1y - p0y));
    const double d = std::sqrt((cx * cx) + (cy * cy));
    if (d > (r + rad)) {
        ans->hit = 0;
        ans->pt = q->tip;
        ans->depth = 0.0;
        be->nMissAnswers += 1;
        be->nRadialMiss += 1;
        return 0;
    }

    // ③ **其余 ⇒ 相交**（保守默认）
    ans->hit = 1;
    ans->pt = XnVec3{cx, cy, ClampTo(p0z + (t * (p1z - p0z)), z0, z1)};
    ans->depth = rad + ((r > d) ? (r - d) : 0.0);
    be->nHitAnswers += 1;
    if (be->nHitLog < static_cast<int32_t>(sizeof(be->hits) / sizeof(be->hits[0]))) {
        XnTestClashHitLog* rec = &be->hits[be->nHitLog];
        rec->moveIndex = q->moveIndex;
        rec->kind = q->comp;
        rec->target = q->target;
        rec->pt = ans->pt;
        rec->depth = ans->depth;
        be->nHitLog += 1;
    }
    return 0;
}

/// 本文件使用的合成场景（解析式；数值取整 ⇒ 判定无浮点抖动）。
///
/// @note 材料（工件 / 毛坯）放在**切削面之下**（z ∈ [-60,-20]）⇒ 刃部胶囊与材料
///       **轴向可证分离**；刀柄 / 夹头区段是一根**极细**的圆柱（半径 1 mm，位于
///       z ∈ [0,200]）⇒ 只有**刀路起点附近**（z 轴上）会命中 ⇒ ⇒ 命中集合**小而有界**，
///       断言可逐条对账。
XnTestClashScene TestScene()
{
    XnTestClashScene s;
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

/// **夹具命中场景**（供「夹具类目标真被查询过」的用例用）。
///
/// @note 与 `TestScene()` 的**唯一差别**：夹具的解析区域从「切削面之下」
///       （z ∈ [-80,-45] ⇒ 与刃部胶囊**轴向可证分离** ⇒ 永不命中）挪到
///       **切削面附近**（z ∈ [-10,25] ⇒ 刃部 / 刀柄胶囊**确实穿过**它）⇒ ⇒
///       夹具类目标的**命中计数可驱动**（`nFixtureHits > 0`）。
/// @note 材料 / 刀柄两个区域与 `TestScene()` **逐字相同** ⇒ ⇒ 既有用例的命中读数
///       **不受影响**（本文件既有断言**逐条不变**）。
XnTestClashScene FixtureHitScene()
{
    XnTestClashScene s = TestScene();
    s.fixBotZ = -10.0;
    s.fixTopZ = 25.0;
    s.fixRadius = 300.0;
    return s;
}

/// 造一条零填充的 Move（**逐字节确定**，便于逐位比对）。
///
/// @param kind Move 类型
/// @param x    刀尖 x
/// @param y    刀尖 y
/// @param z    刀尖 z
/// @return 合规的 Move 记录
XnMove MakeClashMove(XnMoveKind kind, double x, double y, double z)
{
    XnMove mv;
    memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind = kind;
    mv.tool = 1;
    mv.pt = XnVec3{x, y, z};
    mv.axis = XnAxis{0.0, 0.0, 1.0};
    mv.feed = (kind == XN_MOVE_FEED) ? 100.0 : 0.0;
    mv.speedMode = XN_SPEED_RPM;
    mv.rpm = 3000.0;
    mv.rpmMax = 3000.0;
    mv.arcPlane = XN_ARC_NONE;
    mv.arcSense = XN_ARC_CCW;
    mv.comp = XN_COMP_OFF;
    mv.link = XN_LINK_NONE;
    return mv;
}

/// 造一条 **6 条 Move** 的刀路：**4 条切削段 ＋ 2 条非切削段**。
///
/// @note 序号 0 / 1 / 3 / 5 ＝ `XN_MOVE_FEED`（切削段）；序号 2 / 4 ＝ `XN_MOVE_RAPID`
///       （非切削段）⇒ ⇒ 默认段范围（只检非切削段）下**漏检边界规模 = 4**。
/// @param arena 内存池（刀路归属之）
/// @param out   接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeClashToolpath(XnArena* arena, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    const XnMove m0 = MakeClashMove(XN_MOVE_FEED, 0.0, 0.0, -5.0);
    const XnMove m1 = MakeClashMove(XN_MOVE_FEED, 0.0, 0.0, -5.0);
    const XnMove m2 = MakeClashMove(XN_MOVE_RAPID, 0.0, 0.0, 50.0);
    const XnMove m3 = MakeClashMove(XN_MOVE_FEED, 0.0, 0.0, -5.0);
    const XnMove m4 = MakeClashMove(XN_MOVE_RAPID, 200.0, 0.0, 50.0);
    const XnMove m5 = MakeClashMove(XN_MOVE_FEED, 200.0, 0.0, -5.0);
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
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m4);
    }
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m5);
    }
    if (st != XN_OK) {
        return st;
    }
    *out = tp;
    return XN_OK;
}

/// 构造合法的刀具选项（直径 10 mm 的平底铣刀）。
///
/// @note `shankDia = 0` ⇒ 默认取刃径 10 mm（⇒ 刀柄半径 5 mm）；`fluteToHolder = 0`
///       ⇒ 默认取刃长 30 mm（⇒ 刀柄近端距刀尖 30 mm）⇒ ⇒ 组件包络完全确定。
XnToolOpts BaseClashToolOpts()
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
    o.name = "G05_TEST_TOOL";
    return o;
}

/// 构造合法的机床选项（三轴机；关节全为平移 ⇒ **不需要关节角**）。
///
/// @note `spindle.taper = 0` ⇒ 夹头锥度不可得 ⇒ 刀柄半径取刀柄半径本身（见
///       `src/Sim/Clash.cpp` 的缺口 ①）⇒ ⇒ 包络完全确定。
XnMachineOpts BaseClashMachineOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "G05_TEST_MACHINE";
    o.chain.nJoints = 3;
    for (int32_t i = 0; i < 3; ++i) {   // 遍历按索引升序（确定性）
        XnJoint j;
        memset(&j, 0, sizeof(j));
        j.type = XN_JOINT_LINEAR;
        j.dir = XnVec3{0.0, 0.0, 0.0};
        j.dir.x = (i == 0) ? 1.0 : 0.0;
        j.dir.y = (i == 1) ? 1.0 : 0.0;
        j.dir.z = (i == 2) ? 1.0 : 0.0;
        j.origin = XnVec3{0.0, 0.0, 0.0};
        j.minT = -500.0;
        j.maxT = 500.0;
        o.chain.joints[i] = j;
    }
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame.origin = XnVec3{0.0, 0.0, 0.0};
    o.chain.toolFrame.z = XnAxis{0.0, 0.0, 1.0};
    o.chain.toolFrame.x = XnVec3{1.0, 0.0, 0.0};
    o.chain.toolFrame.y = XnVec3{0.0, 1.0, 0.0};
    o.chain.partFrame.origin = XnVec3{0.0, 0.0, 0.0};
    o.chain.partFrame.z = XnAxis{0.0, 0.0, 1.0};
    o.chain.partFrame.x = XnVec3{1.0, 0.0, 0.0};
    o.chain.partFrame.y = XnVec3{0.0, 1.0, 0.0};
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.spindle.orientable = 1;
    o.spindle.taper = 0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    o.atc.random = 0;
    return o;
}

/// 实体表夹具（上下文 + 分区 + 刀具 + 机床 + 刀路 ＋ **设置实体**）。
struct XnTestClashFixture
{
    XnContext*   ctx = nullptr;  ///< 引擎上下文
    XnPartition* part = nullptr; ///< 分区
    int32_t      id = 0;         ///< 分区号
    XnHandle     tool = XN_HANDLE_NULL;  ///< 刀具句柄
    XnHandle     mach = XN_HANDLE_NULL;  ///< 机床句柄
    XnHandle     setup = XN_HANDLE_NULL; ///< 设置实体句柄（**夹具在场令牌**的来源）
    XnArena*     arena = nullptr; ///< 内存池（刀路归属之）
    XnToolpath*  tp = nullptr;    ///< 刀路（6 条 Move：4 切削 ＋ 2 非切削）
};

/// 建立夹具：上下文 / 分区 / 刀具 / 机床 / 刀路 ＋ 设置实体。
///
/// @param f 接收夹具
/// @return 全部就绪返回 true
bool SetupClashFixture(XnTestClashFixture* f)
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
    if (XnThread_Bind(f->part) != XN_OK) {
        return false;
    }
    const XnToolOpts to = BaseClashToolOpts();
    if (XnTool_Create(f->id, &to, &f->tool) != XN_OK) {
        return false;
    }
    const XnMachineOpts mo = BaseClashMachineOpts();
    if (XnMachine_Create(f->id, &mo, &f->mach) != XN_OK) {
        return false;
    }
    /* ── 设置实体（**仓内既有实体**；零新 API）─────────────────────────────────
     * @note **为什么用 `XnSetup` 句柄当「夹具在场令牌」**：仓内**没有独立的夹具
     *       实体**（`XnFixture.solid` 恒为空 ⇒ 夹具几何**不在仓内**）⇒ ⇒ 夹具类
     *       目标此前**永远检不到**。而 `Clash.h` 的 `opts->fixture` 槽位**本层从不
     *       解引用**（只判非空 ＋ 判分区）⇒ ⇒ 以**同分区**的 `XnSetup` 句柄顶这个
     *       槽位即可 ⇒ ⇒ **零公共头改动、零 ABI 重拍**（几何仍由**解析式假后端**
     *       提供 ⇒ **不塞进公共头**）。
     * @note `fixture.active = 1` 是「夹具在场」的**语义来源**（该字段**当前无消费
     *       方**）；`fixture.solid` 仍为空 ⇒ ⇒ **不得**据此认为真实装夹已被建模。 */
    XnSetup su;
    memset(&su, 0, sizeof(su));
    su.machine = f->mach;
    su.part    = XN_HANDLE_NULL;
    su.stock.type  = XN_STOCK_BLOCK;
    su.stock.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    su.stock.frame.z      = XnAxis{ 0.0, 0.0, 1.0 };
    su.stock.frame.x      = XnVec3{ 1.0, 0.0, 0.0 };
    su.stock.frame.y      = XnVec3{ 0.0, 1.0, 0.0 };
    su.stock.size  = XnVec3{ 200.0, 200.0, 50.0 };
    su.stock.solid = XN_HANDLE_NULL;
    su.fixture.solid = XN_HANDLE_NULL;
    su.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
    su.fixture.clampPt = -1;
    su.fixture.active  = 1;
    su.fixtureSetup = XN_HANDLE_NULL;
    su.seq  = 0;
    su.name = "G05_TEST_SETUP";
    if (XnSetup_Create(f->id, &su, &f->setup) != XN_OK) {
        return false;
    }
    XnArenaQuota q;
    memset(&q, 0, sizeof(q));
    q.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    q.maxBytes = 1024 * 1024;
    if (XnArena_Create(&f->arena, &q) != XN_OK) {
        return false;
    }
    if (MakeClashToolpath(f->arena, &f->tp) != XN_OK) {
        return false;
    }
    return true;
}

/// 拆夹具：销毁内存池、解绑线程、销毁分区与上下文。
///
/// @param f 夹具
void TeardownClashFixture(XnTestClashFixture* f)
{
    if (f->arena != nullptr) {
        XnArena_Destroy(f->arena);
        f->arena = nullptr;
    }
    XnThread_Unbind();
    if (f->part != nullptr) {
        XnStore_DestroyPartition(f->part);
        f->part = nullptr;
    }
    if (f->ctx != nullptr) {
        XnContext_Destroy(f->ctx);
        f->ctx = nullptr;
    }
}

/// 由台账装配一个**几何后端**（把假后端的回调与上下文挂上去）。
///
/// @param be 台账（其地址作为回调上下文；**由调用方持有**）
/// @return 可注入 `XnSimClashOpts::backend` 的后端
XnSimClashBackend MakeBackend(XnTestClashBackend* be)
{
    XnSimClashBackend b;
    memset(&b, 0, sizeof(b));
    b.structSize = static_cast<int32_t>(sizeof(XnSimClashBackend));
    b.query = FakeClashQuery;
    b.ctx = be;
    return b;
}

/// 造一份**选项**（各用例只改自己关心的字段）。
///
/// @param f        夹具
/// @param backend  几何后端（可空 = 无后端）
/// @param head     主轴头包络（可空 = 未建模）
/// @param hits     命中数组
/// @param capHits  命中数组容量
/// @return 选项（`structSize` 已填）
XnSimClashOpts MakeClashOpts(const XnTestClashFixture& f, const XnSimClashBackend* backend,
                              const XnSimHeadEnv* head, XnSimHit* hits, int32_t capHits)
{
    XnSimClashOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnSimClashOpts));
    o.components = XN_CLASHCMP_ALL;
    o.targets = XN_CLASHTGT_ALL;
    o.segScope = XN_CLASHSEG_ALL;
    o.skipNoJoint = 1;
    o.clearance = 0.0;
    o.mach = f.mach;
    /* ★ **默认无「夹具在场令牌」** ⇒ 夹具对象**整体不参与**（如实不检）—— 这是
       **反向判据**的基线；**正向**用例另行注入**同分区的设置实体句柄**（`f.setup`）
       ⇒ ⇒ 夹具类目标**真被查询过**（`XN_CLASHCOV_FIXTURE` 置位）。 */
    o.fixture = XN_HANDLE_NULL;
    o.tool = f.tool;
    o.backend = backend;
    o.head = head;
    o.hits = hits;
    o.capHits = capHits;
    return o;
}

/// 造一份**结果**（`structSize` 已填；其余为哨兵值 ⇒ 可检测"是否被改写"）。
///
/// @return 结果结构
XnSimClashResult MakeClashResult()
{
    XnSimClashResult r;
    memset(&r, 0xA5, sizeof(r));
    r.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
    return r;
}

}  // namespace

// ── 判据 ②：无后端 ⇒ 诚实桩（不写结果）─────────────────────────────────────
XN_TEST(Unit, SimClashNoBackendHonestStub)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[16];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);

    /* 情形 ①：**后端指针为空** ⇒ 入口一项都检不了 ⇒ 必须诚实返回
       `XN_NOT_IMPLEMENTED`（返回 `XN_OK` 等于宣告"检过且干净"⇒ 假绿）。 */
    XnSimClashOpts o1 = MakeClashOpts(f, nullptr, nullptr, hits, 16);
    XnSimClashResult r1 = MakeClashResult();
    XnSimClashResult before1 = r1;
    const XnStatus st1 = XnSimClash_Check(f.id, &o1, f.tp, &r1);
    XN_CHECK_STATUS_EQ(st1, XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(memcmp(&r1, &before1, sizeof(r1)), 0);

    /* 情形 ②：**后端存在但回调为空** ⇒ 同上（`opts->backend->query` 为空即"无后端"）。 */
    XnSimClashBackend emptyBackend = backend;
    emptyBackend.query = nullptr;
    XnSimClashOpts o2 = MakeClashOpts(f, &emptyBackend, nullptr, hits, 16);
    XnSimClashResult r2 = MakeClashResult();
    XnSimClashResult before2 = r2;
    const XnStatus st2 = XnSimClash_Check(f.id, &o2, f.tp, &r2);
    XN_CHECK_STATUS_EQ(st2, XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(memcmp(&r2, &before2, sizeof(r2)), 0);

    /* 两条路径都**一个查询都没发出去** ⇒ 假后端的台账必须为空。 */
    XN_CHECK_EQ(be.nQueries, 0);

    TeardownClashFixture(&f);
}

// ── 判据 ③①：覆盖位「置位 ⟺ 确实执行过」───────────────────────────────────
XN_TEST(Unit, SimClashCoverageSemantics)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    XnTestClashBackend be2;
    memset(&be2, 0, sizeof(be2));
    be2.scene = TestScene();
    XnSimClashBackend backend2 = MakeBackend(&be2);

    /* 情形 ①：**全部组件 ＋ 全部对象 ＋ 注入主轴头外形 ＋ 夹具在场令牌**
       ⇒ 刃口 / 刃侧 / 刀柄 / 主轴头 **＋ 夹具**五类覆盖位**必须**置位
       （★ 本条即**正向**判据：令牌在场 ⇒ 夹具类目标**真被查询过**）。 */
    XnSimHeadEnv head;
    head.structSize = static_cast<int32_t>(sizeof(XnSimHeadEnv));
    head.valid = 1;
    head.radius = 10.0;
    head.height = 50.0;
    head.standoff = 100.0;

    XnSimClashOpts o1 = MakeClashOpts(f, &backend, &head, hits, 64);
    o1.fixture = f.setup;  // ★ 同分区的设置实体句柄＝「夹具在场令牌」
    XnSimClashResult r1 = MakeClashResult();
    const XnStatus st1 = XnSimClash_Check(f.id, &o1, f.tp, &r1);
    XN_CHECK_TRUE(st1 == XN_OK || st1 == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE((r1.coverage & XN_CLASHCOV_EDGE) != 0u);
    XN_CHECK_TRUE((r1.coverage & XN_CLASHCOV_HOLDER) != 0u);
    XN_CHECK_TRUE((r1.coverage & XN_CLASHCOV_HEAD) != 0u);
    /* ★ **正向**（rev2 翻转）：**夹具在场令牌** ⇒ 夹具类目标**确实执行过** ⇒
       覆盖位**必须置位**（"置位 ⟺ 确实执行过"这条不变量对夹具同样成立）。 */
    XN_CHECK_TRUE((r1.coverage & XN_CLASHCOV_FIXTURE) != 0u);
    XN_CHECK_TRUE(r1.nQueries > 0);

    /* 情形 ②：**不注入主轴头外形** ⇒ 主轴头**未执行** ⇒ 覆盖位**不得**置位，
       且必须**如实写明跳过原因**（"未检"≠"没碰撞"）。 */
    XnSimClashOpts o2 = MakeClashOpts(f, &backend2, nullptr, hits, 64);
    XnSimClashResult r2 = MakeClashResult();
    const XnStatus st2 = XnSimClash_Check(f.id, &o2, f.tp, &r2);
    XN_CHECK_TRUE(st2 == XN_OK || st2 == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE((r2.coverage & XN_CLASHCOV_HEAD) == 0u);
    XN_CHECK_EQ(r2.skips[XN_HIT_SPINDLE_HEAD], XN_CLASHSKIP_HEAD_UNMODELED);
    XN_CHECK_TRUE((r2.coverage & XN_CLASHCOV_EDGE) != 0u);
    /* ★ **反向**（rev2 新增）：**令牌为空** ⇒ 夹具对象**整体不参与** ⇒ 覆盖位
       **不得置位**（"未检 ≠ 通过"；与情形 ① 的正向断言**成对** ⇒ 判据能红）。 */
    XN_CHECK_TRUE((r2.coverage & XN_CLASHCOV_FIXTURE) == 0u);
    XN_CHECK_EQ(r2.nFixtureHits, 0);

    /* 情形 ③：**只请求刃口 / 刃侧** ⇒ 刀柄与主轴头**没检** ⇒ 两个覆盖位**都不得**
       置位（**未检 ≠ 通过**）。 */
    XnTestClashBackend be3;
    memset(&be3, 0, sizeof(be3));
    be3.scene = TestScene();
    XnSimClashBackend backend3 = MakeBackend(&be3);
    XnSimClashOpts o3 = MakeClashOpts(f, &backend3, &head, hits, 64);
    o3.components = XN_CLASHCMP_EDGE | XN_CLASHCMP_FLANK;
    XnSimClashResult r3 = MakeClashResult();
    const XnStatus st3 = XnSimClash_Check(f.id, &o3, f.tp, &r3);
    XN_CHECK_TRUE(st3 == XN_OK || st3 == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE((r3.coverage & XN_CLASHCOV_EDGE) != 0u);
    XN_CHECK_TRUE((r3.coverage & XN_CLASHCOV_HOLDER) == 0u);
    XN_CHECK_TRUE((r3.coverage & XN_CLASHCOV_HEAD) == 0u);

    /* ★ **情形 ④（rev2 新增）· 夹具类目标「真被查询过」**：
       同一夹具、同一刀路、同一场景，**只差一个「夹具在场令牌」**跑两次
       ⇒ ⇒ **正向**（令牌在 ⇒ 覆盖位**置位** ＋ 夹具**命中数可驱动**）与
       **反向**（令牌空 ⇒ 覆盖位**不置位**）**同处一案** ⇒ ⇒ **判据能红**
       （令牌置空 ⇒ 覆盖位必须回落 ⇒ 任何"覆盖位自己亮起来"的退化实现都会被抓到）。
       @note 场景用 `FixtureHitScene()`（夹具区域挪到**切削面附近** ⇒ 刃部 / 刀柄
             胶囊**确实穿过**它 ⇒ ⇒ 夹具命中**可驱动**）。 */
    XnTestClashBackend be4a;
    memset(&be4a, 0, sizeof(be4a));
    be4a.scene = FixtureHitScene();
    XnSimClashBackend backend4a = MakeBackend(&be4a);
    XnTestClashBackend be4b;
    memset(&be4b, 0, sizeof(be4b));
    be4b.scene = FixtureHitScene();
    XnSimClashBackend backend4b = MakeBackend(&be4b);

    /* ④甲（**反向**）：**令牌为空** ⇒ 夹具对象**整体不参与** ⇒ 覆盖位**不得**
       置位、夹具命中数**必为 0**、查询数只覆盖其余三个对象（4 × 3 × 6 Move）。 */
    XnSimClashOpts o4a = MakeClashOpts(f, &backend4a, &head, hits, 64);
    XN_CHECK_EQ(o4a.fixture, XN_HANDLE_NULL);
    XnSimClashResult r4a = MakeClashResult();
    const XnStatus st4a = XnSimClash_Check(f.id, &o4a, f.tp, &r4a);
    XN_CHECK_TRUE(st4a == XN_OK || st4a == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE((r4a.coverage & XN_CLASHCOV_FIXTURE) == 0u);
    XN_CHECK_EQ(r4a.nFixtureHits, 0);
    XN_CHECK_EQ(r4a.nQueries, 72);   // 4 组件 × 3 对象 × 6 Move
    XN_CHECK_EQ(r4a.nHitsTotal, 16); // 夹具对象未参与 ⇒ 命中集合与既有场景一致

    /* ④乙（**正向**）：**令牌在场**（**同分区**的设置实体句柄）⇒ 夹具类目标
       **真被查询过** ⇒ 覆盖位**置位** ＋ 夹具**命中数可驱动**。 */
    XnSimClashOpts o4b = MakeClashOpts(f, &backend4b, &head, hits, 64);
    o4b.fixture = f.setup;
    XN_CHECK_TRUE(o4b.fixture != XN_HANDLE_NULL);
    XnSimClashResult r4b = MakeClashResult();
    const XnStatus st4b = XnSimClash_Check(f.id, &o4b, f.tp, &r4b);
    XN_CHECK_TRUE(st4b == XN_OK || st4b == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE((r4b.coverage & XN_CLASHCOV_FIXTURE) != 0u);
    XN_CHECK_TRUE(r4b.nFixtureHits > 0);
    XN_CHECK_EQ(r4b.nFixtureHits, 12);
    XN_CHECK_EQ(r4b.nQueries, 96);   // 4 组件 × 4 对象 × 6 Move
    /* ★ **鉴别力**：两次跑**只差一个令牌** ⇒ 查询数**恰好多出**夹具目标的
       4 组件 × 6 Move ＝ **24** 次 ⇒ ⇒ 夹具类目标**确实被查询过**
       （不是"覆盖位自己亮起来"）。 */
    XN_CHECK_EQ(r4b.nQueries - r4a.nQueries, 24);
    /* 分类计数自洽：按**部位**的三项之和 ＝ 命中总数（`nFixtureHits` 是按**对象**
       的**旁路**计数，**不**参与该和——每条命中仍**恰有一个**部位）。 */
    XN_CHECK_EQ(r4b.nEdgeHits + r4b.nHolderHits + r4b.nHeadHits, r4b.nHitsTotal);
    XN_CHECK_EQ(r4b.nHitsTotal, 28);  // 16（其余三个对象）＋ 12（夹具对象）
    /* 命中记录**未被截断** ⇒ 写出的条数 ＝ 总数（容量 64 ≥ 28）。 */
    XN_CHECK_EQ(r4b.nHits, r4b.nHitsTotal);
    XN_CHECK_EQ(r4b.truncated, 0);

    TeardownClashFixture(&f);
}

// ── 判据 ③②：刀柄只检非切削段 ⇒ 漏检边界必须披露 ────────────────────────────
XN_TEST(Unit, SimClashHolderNonCutBoundary)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);

    /* 情形 ①：**默认段范围**（只检非切削段）⇒ 4 条切削 Move 的刀柄**没检**
       ⇒ 漏检边界规模 = 4，且覆盖位 `XN_CLASHCOV_HOLDER_NONCUT` **必须**置位。 */
    XnSimClashOpts o1 = MakeClashOpts(f, &backend, nullptr, hits, 64);
    o1.segScope = XN_CLASHSEG_NONCUT;
    XnSimClashResult r1 = MakeClashResult();
    const XnStatus st1 = XnSimClash_Check(f.id, &o1, f.tp, &r1);
    XN_CHECK_TRUE(st1 == XN_OK || st1 == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE(r1.nHolderSkipMoves > 0);
    XN_CHECK_EQ(r1.nHolderSkipMoves, 4);  // 刀路里恰有 4 条切削段 Move
    XN_CHECK_TRUE((r1.coverage & XN_CLASHCOV_HOLDER_NONCUT) != 0u);
    XN_CHECK_TRUE((r1.coverage & XN_CLASHCOV_HOLDER_ALLSEG) == 0u);

    /* 情形 ②：**全程检测**（`XN_CLASHSEG_ALL`）⇒ 漏检边界**消失**
       ⇒ 跳过数 = 0，覆盖位换成 `XN_CLASHCOV_HOLDER_ALLSEG`。 */
    XnTestClashBackend be2;
    memset(&be2, 0, sizeof(be2));
    be2.scene = TestScene();
    XnSimClashBackend backend2 = MakeBackend(&be2);
    XnSimClashOpts o2 = MakeClashOpts(f, &backend2, nullptr, hits, 64);
    o2.segScope = XN_CLASHSEG_ALL;
    XnSimClashResult r2 = MakeClashResult();
    const XnStatus st2 = XnSimClash_Check(f.id, &o2, f.tp, &r2);
    XN_CHECK_TRUE(st2 == XN_OK || st2 == XN_SIM_CLASH_FOUND);
    XN_CHECK_EQ(r2.nHolderSkipMoves, 0);
    XN_CHECK_TRUE((r2.coverage & XN_CLASHCOV_HOLDER_ALLSEG) != 0u);
    XN_CHECK_TRUE((r2.coverage & XN_CLASHCOV_HOLDER_NONCUT) == 0u);

    TeardownClashFixture(&f);
}

// ── 判据 ③③：命中集合（序号在范围内 ＋ 与后端回答逐条一致）───────────────────
XN_TEST(Unit, SimClashHitSetAudit)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);

    XnSimClashOpts o = MakeClashOpts(f, &backend, nullptr, hits, 64);
    XnSimClashResult r = MakeClashResult();
    const XnStatus st = XnSimClash_Check(f.id, &o, f.tp, &r);
    XN_CHECK_TRUE(st == XN_OK || st == XN_SIM_CLASH_FOUND);

    const int32_t nMoves = XnToolpath_Count(f.tp);
    XN_CHECK_EQ(nMoves, 6);

    /* ① **命中总数与后端的"相交"回答数一致**（引擎不得凭空多报或少报）。 */
    XN_CHECK_EQ(r.nHitsTotal, be.nHitAnswers);
    XN_CHECK_TRUE(r.nHitsTotal > 0);
    /* ② **逐部位计数之和 == 命中总数**（引擎的分类计数自洽）。 */
    XN_CHECK_EQ(r.nEdgeHits + r.nHolderHits + r.nHeadHits, r.nHitsTotal);
    /* ③ **写出的命中数 == min(总数, 容量)**（未截断时两者相等）。 */
    XN_CHECK_EQ(r.nHits, r.nHitsTotal);
    XN_CHECK_EQ(r.truncated, 0);
    /* ④ **每个命中的 `moveIndex` 都落在刀路 Move 序号范围内**。 */
    for (int32_t i = 0; i < r.nHits; ++i) {
        XN_CHECK_TRUE(hits[i].moveIndex >= 0);
        XN_CHECK_TRUE(hits[i].moveIndex < nMoves);
    }
    /* ⑤ **命中记录与后端回答逐条一致**（部位 / 对象 / 位置 / 深度）。 */
    XN_CHECK_EQ(be.nHitLog, r.nHitsTotal);
    for (int32_t i = 0; i < r.nHits && i < be.nHitLog; ++i) {
        XN_CHECK_EQ(hits[i].moveIndex, be.hits[i].moveIndex);
        XN_CHECK_EQ(hits[i].kind, be.hits[i].kind);
        XN_CHECK_EQ(hits[i].target, be.hits[i].target);
        XN_CHECK_NEAR(hits[i].pt.x, be.hits[i].pt.x, 1e-12, "解析式后端逐位相同");
        XN_CHECK_NEAR(hits[i].depth, be.hits[i].depth, 1e-12, "解析式后端逐位相同");
    }
    /* ⑥ **假后端确实分了三类回答**（轴向可证分离 / 径向可证分离 / 相交）
       ⇒ ⇒ 命中路径与两条否定路径**都被真实驱动过**。 */
    XN_CHECK_TRUE(be.nAxialMiss > 0);
    XN_CHECK_TRUE(be.nRadialMiss > 0);
    XN_CHECK_TRUE(be.nHitAnswers > 0);

    /* ⑦ **截断路径**：容量不足 ⇒ 写出的条数封顶，但**命中总数如实给出**
       （两段式：调用方能知道"还有多少没写下来"）。 */
    XnTestClashBackend be2;
    memset(&be2, 0, sizeof(be2));
    be2.scene = TestScene();
    XnSimClashBackend backend2 = MakeBackend(&be2);
    XnSimHit few[2];
    XnSimClashOpts o2 = MakeClashOpts(f, &backend2, nullptr, few, 2);
    XnSimClashResult r2 = MakeClashResult();
    const XnStatus st2 = XnSimClash_Check(f.id, &o2, f.tp, &r2);
    XN_CHECK_TRUE(st2 == XN_OK || st2 == XN_SIM_CLASH_FOUND);
    XN_CHECK_EQ(r2.nHits, 2);
    XN_CHECK_TRUE(r2.nHitsTotal > r2.nHits);
    XN_CHECK_EQ(r2.truncated, 1);

    TeardownClashFixture(&f);
}

// ── 判据（补充）：后端故障 ⇒ 失败原因出参（两段式失败契约）─────────────────────
XN_TEST(Unit, SimClashBackendFailureContract)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[16];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    be.forceFail = 1;  // 故障注入：每次查询都报失败

    XnSimClashOpts o = MakeClashOpts(f, &backend, nullptr, hits, 16);
    XnSimClashResult r = MakeClashResult();
    const XnStatus st = XnSimClash_Check(f.id, &o, f.tp, &r);
    /* 后端违约 ⇒ 报**执行失败**（不是"参数非法"——调用方的参数没问题）。 */
    XN_CHECK_STATUS_EQ(st, XN_SIM_FAULT);
    XN_CHECK_EQ(r.fault, XN_SIM_OTHER);
    /* **失败不是"检过且干净"** ⇒ 命中数必须是 0（不能拿一个空结果冒充通过）。 */
    XN_CHECK_EQ(r.nHits, 0);
    XN_CHECK_EQ(r.nHitsTotal, 0);

    TeardownClashFixture(&f);
}

// ── 门面 `XnSim_CheckClash` 仍是诚实桩（不得变成假绿）────────────────────────
XN_TEST(Unit, SimFacadeCheckClashHonestStub)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    /* 门面级入口**拿不到几何后端** ⇒ 必须诚实返回 `XN_NOT_IMPLEMENTED`
       （公共头写明：「本入口的可用形态是 `XnSimClash_Check`」）。 */
    XnSimHit hits[16];
    XnSimOpts opts;
    memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.hits = hits;
    opts.capHits = 16;
    int32_t nHits = 0;
    const XnStatus st = XnSim_CheckClash(f.id, f.mach, f.tp, XN_HANDLE_NULL, &opts, hits, &nHits);
    XN_CHECK_STATUS_EQ(st, XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(nHits, 0);

    TeardownClashFixture(&f);
}
