/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSimClashFacade.cpp
 *  模块:   tests / Unit（L2 单元层）/ sim（L9 仿真与验证）/ clash（门面级碰撞接线）
 *  职责:   门面级碰撞入口 `XnSim_RunClash` 的行为断言（鉴别力 / nSkipped 账 /
 *          诚实桩 / 失败零写出 / 覆盖披露 / 既有行为不漂移）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件钉的是「门面级碰撞接线」这条新增能力**（Q-04b）：公共头
 *      `include/XN/Sim/Clash.h` 追加了请求结构体 `XnSimClashReq` ＋ 入口
 *      `XnSim_RunClash` ⇒ 门面**第一次能注入几何后端**⇒ ⇒ 碰撞判定在门面上
 *      **真跑**（此前门面级只有诚实桩：拿不到后端 ⇒ 一项都检不了）。
 *
 *      **夹具来源说明（诚实登记）**：本文件的**解析式假后端**（`FakeClashQuery` ＋
 *      场景模型）是 `tests/Unit/sim/TestSimFacade.cpp` 的**逐字副本**。原因：该文件
 *      的夹具在**匿名命名空间**内 ⇒ **跨 TU 不可见** ⇒ 而
 *      `tests/Unit/sim/TestSimFacade.cpp` **不在本组路权内** ⇒ ⇒ 只能复制。
 *      ⇒ ★ **两份夹具必须保持同步**（改判据时两处同改）—— 这是**已登记的重复**
 *      （共享夹具需要抽到 `tests/` 的公共头，该动作属负责人路权）。
 *
 *      **鉴别力（判据能红）**：本文件的核心用例断言的是「**接线后**才有」的读数
 *      （`rep.nClash == 1` / 覆盖位 `XN_CLASHCOV_HOLDER` 置位 / `nQueries > 0` /
 *      `nHolderHits == 1`）⇒ ⇒ 同一组断言在**未接线**实现下**必红**。为了让这件事
 *      **可自证**，用例里**同处一案**再跑一遍**旧入口** `XnSim_Run`（＝ 碰撞段
 *      "如实跳过"）⇒ 断言那三项读数**全部为 0** ⇒ ⇒ 未接线态下判据**判红**。
 *
 *      **覆盖披露的判据方向**（D-18）：覆盖位**被置位 ⟺ 该检查确实执行过**。
 *      未注入主轴头外形 ⇒ 主轴头**未检** ⇒ `XN_CLASHCOV_HEAD` **不置位** ＋
 *      `clashRes->skips[XN_HIT_SPINDLE_HEAD] == XN_CLASHSKIP_HEAD_UNMODELED`
 *      （**下标 3** = `XnSimHitKind` 的 `XN_HIT_SPINDLE_HEAD`，**核对过真实枚举序**）。
 *
 *      **主轴头包络的取值是刻意选的**：`standoff = 250 mm` ⇒ 主轴头胶囊落在
 *      z ∈ [300,350] ⇒ 与本场景的三个轴向区间（材料 [-60,-20] / 夹具 [-80,-45] /
 *      刀柄 [0,200]）**全部轴向可证分离** ⇒ ⇒ 主轴头**一条都不命中** ⇒ ⇒ 碰撞
 *      命中数**只**来自刀柄 ⇒ 断言可**逐条**对账（否则主轴头会多出一条命中，
 *      把"刀柄命中 1 条"淹没）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Handle,Mem,Status,Store,
 *           Thread}.h、XN/Math/Pos.h、XN/Tool/Tool.h、XN/Machine/Machine.h、
 *           XN/Motion/Toolpath.h、XN/Setup/Setup.h、XN/Strategy/Strategy.h、
 *           XN/Strategy/ZLevel.h、XN/Sim/Sim.h、XN/Sim/Clash.h
 *  导出:   用例 Unit.SimClashFacadeDiscriminating、Unit.SimClashFacadeSkippedAccounting、
 *           Unit.SimClashFacadeHonestStubNoBackend、Unit.SimClashFacadeFailureZeroWrite、
 *           Unit.SimClashFacadeCoverageDisclosure、Unit.SimClashFacadeNoDrift、
 *           Unit.SimClashFacadeFixtureSource、Unit.SimClashFacadeFixtureInactive、
 *           Unit.SimClashFacadeFixtureNoEntity
 *  不变量: ① 接入后端 ⇒ 碰撞**真跑**（命中数 / 覆盖位 / 查询数**非零**），且同一组
 *             断言在**旧入口**下**必红**（鉴别力）；② 无后端 ⇒ `XN_NOT_IMPLEMENTED`
 *             且 `rep` **逐字节未改写**；③ 前置检查失败 ⇒ `rep` **逐字节未改写**；
 *             ④ 碰撞**已执行** ⇒ `rep.nSkipped` 比**未执行**时**恰少 1**；⑤ 覆盖位
 *             **被置位 ⟺ 该检查确实执行过**（未注入主轴头 ⇒ 该位不置位）；
 *             ⑥ **夹具三态可分**：在场 ⇒ 覆盖位置位 ＋ 查询数恰多 16；未请求 ⇒
 *             覆盖位不置位 ＋ `nSkipped` **不因夹具 +1**；被请求但无实体 ⇒ 覆盖位
 *             不置位 ＋ `nSkipped` **恰比未请求多 1**（方案 D2 的牙齿）
 *  线程:   单线程（测试工具；实体表与分区为用例私有）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev2  **A2（方案 D2 · 夹具三态）**：① **既有夹具数据订正**
 *                     （`SetupClashFixture` 原为 `active = 1` 且 `solid = 0`
 *                     ＝ "被请求但无实体" ⇒ 与"本用例并没有夹具实体"**自相矛盾**
 *                     ⇒ 订正为 `active = 0` ⇒ **既有断言逐条不动**（零漂移）；
 *                     ② 新增**夹具三态**夹具（`SetupClashFixtureState` ＋
 *                     `XnTestFixtureState` ＋ `RunFacadeClash` 读数助手）与**三条
 *                     专用用例**（`SimClashFacadeFixtureSource` /
 *                     `SimClashFacadeFixtureInactive` /
 *                     `SimClashFacadeFixtureNoEntity`）；③ 既有夹具数据与新增
 *                     夹具实体都**零新公共 API**（夹具实体走**既有**的
 *                     `XnBody_Attach` 外部引用桥）。
 *      2026-10-25  rev1  初版（Q-04b：门面级碰撞接线 `XnSim_RunClash` 的常驻断言
 *                     —— 鉴别力 / nSkipped 账 / 诚实桩 / 失败零写出 / 覆盖披露 /
 *                     既有行为不漂移）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"

#include <cmath>
#include <stdint.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

// ═══════════════════════════════════════════════════════════════════════════
// 合成场景（假后端自带的解析"世界模型"）—— **逐字副本**：
// `tests/Unit/sim/TestSimFacade.cpp` 的同名夹具（该文件不在本组路权内 ⇒
// 匿名命名空间里的夹具**跨 TU 不可见** ⇒ 只能复制；★ 两处必须同步）
// ═══════════════════════════════════════════════════════════════════════════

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

/// 假后端的运行期台账（测试专用：统计回答类别，供断言对账）。
struct XnTestClashBackend
{
    XnTestClashScene scene;       ///< 合成场景
    int32_t     nQueries;         ///< 收到的查询数
    int32_t     nHitAnswers;      ///< 回答「相交」的次数
    int32_t     nMissAnswers;     ///< 回答「不相交」的次数
    int32_t     nAxialMiss;       ///< 因轴向可证分离而回答「不相交」的次数
    int32_t     nRadialMiss;      ///< 因径向可证分离而回答「不相交」的次数
    int32_t     forceFail;        ///< 非 0 = 每次查询都报失败（**测试专用故障注入**）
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
///       **其余一律回答「相交」** ⇒ 「算不出就说不相交」在本实现里**不可能发生**。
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
    o.name = "Q04B_TEST_TOOL";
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
    o.name = "Q04B_TEST_MACHINE";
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

/// 实体表夹具（上下文 + 分区 + 刀具 + 机床 + 工序 + 刀路）。
///
/// @note **工序（`op`）是必需的**：门面级碰撞的**刀具来源**＝ 工序上下文里的
///       刀具（`XnSimClashReq.op` 的字段契约）⇒ 没有工序 ⇒ 碰撞模块**拿不到刀**
///       ⇒ 刃口 / 刀柄 / 主轴头**一个都检不了** ⇒ 覆盖位全 0。
struct XnTestClashFixture
{
    XnContext*   ctx = nullptr;   ///< 引擎上下文
    XnPartition* part = nullptr;  ///< 分区
    int32_t      id = 0;          ///< 分区号
    XnHandle     tool = XN_HANDLE_NULL;   ///< 刀具句柄
    XnHandle     mach = XN_HANDLE_NULL;   ///< 机床句柄
    XnHandle     setup = XN_HANDLE_NULL;  ///< 设置实体句柄
    XnHandle     group = XN_HANDLE_NULL;  ///< 组句柄
    XnHandle     op = XN_HANDLE_NULL;     ///< 工序句柄（**刀具来源**）
    XnHandle     fixtureSolid = XN_HANDLE_NULL;  ///< 夹具实体句柄（`XN_STORE_BODY`）
    XnArena*     arena = nullptr;  ///< 内存池（刀路归属之）
    XnToolpath*  tp = nullptr;     ///< 刀路（6 条 Move：4 切削 ＋ 2 非切削）
};

/// **夹具三态**（本文件专用的场景枚举）。
///
/// ★ 对应 `XnFixture` 的两个字段（`active` ＋ `solid`）⇒ 三态两两可分：
/// | 态 | `active` | `solid` | 语义 |
/// |---|---|---|---|
/// | `INACTIVE` | 0 | 0 | **未请求**（用户关了夹具检查 ⇒ 夹具不在请求集内） |
/// | `SOURCE`   | 1 | 非 0 | **在场**（夹具实体到位 ⇒ 夹具目标参与检测） |
/// | `NO_ENTITY` | 1 | 0 | **被请求但无实体**（配了夹具但几何没建模） |
enum XnTestFixtureState
{
    XN_TEST_FIXTURE_INACTIVE = 0,  ///< **未请求**（`active = 0`）
    XN_TEST_FIXTURE_SOURCE = 1,    ///< **在场**（`active = 1` 且 `solid` 非 0）
    XN_TEST_FIXTURE_NO_ENTITY = 2  ///< **被请求但无实体**（`active = 1` 且 `solid = 0`）
};

/// 建立夹具（**夹具三态可选**）——**前置声明**（`SetupClashFixture` 要用它）。
bool SetupClashFixtureState(XnTestClashFixture* f, XnTestFixtureState st);

/// 建立夹具：上下文 / 分区 / 刀具 / 机床 / 设置 / 组 / 工序 / 刀路。
///
/// @note **默认态 = 夹具不在场**（`active = 0`）⇒ 与既有用例**逐字同款**。
/// @param f 接收夹具
/// @return 全部就绪返回 true
bool SetupClashFixture(XnTestClashFixture* f)
{
    return SetupClashFixtureState(f, XN_TEST_FIXTURE_INACTIVE);
}

/// 建立夹具（**夹具三态可选**）。
///
/// @param f  接收夹具
/// @param st 夹具三态（决定 `XnFixture.active` ＋ `XnFixture.solid`）
/// @return 全部就绪返回 true
bool SetupClashFixtureState(XnTestClashFixture* f, XnTestFixtureState st)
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
    /* ★ **夹具实体**（仅"在场"态需要）：`XnFixture.solid` 是**外部几何实体**的
       句柄（`XN/Core/XRef.h`：载荷落在**既有**的 `XN_STORE_BODY` 槽位上 ⇒
       语义即"毛坯 / 夹具 / 零件体"）⇒ 这里用 `XnBody_Attach` 登记一条**真实体**
       （属本分区 ⇒ 门面的跨区检查能真跑）⇒ 不是凭空捏的句柄。
       ⚠️ `xkHandle` 是**外部几何内核实体的不透明句柄**，本仓未接入几何内核
       ⇒ 测试里填**占位数值**；本文件的解析式假后端**不解引用**它（夹具目标由
       假后端的解析场景建模）⇒ 本用例证明的是"夹具实体句柄**非空且属本分区**
       ⇒ 夹具目标**真的被查了**"，不是"外部几何真的存在"。 */
    if (st == XN_TEST_FIXTURE_SOURCE) {
        XnXRef ref;
        memset(&ref, 0, sizeof(ref));
        ref.structSize = static_cast<int32_t>(sizeof(XnXRef));
        ref.kind = XN_XREF_BODY;
        ref.xkHandle = 0x5EED1234ULL;   // 外部几何句柄占位值（非 0 即可）
        ref.xkSession = 1;
        ref.xkPartition = static_cast<uint32_t>(f->id);
        if (XnBody_Attach(f->part, &ref, &f->fixtureSolid) != XN_OK) {
            return false;
        }
    }
    /* 设置实体（**仓内既有实体**；零新 API）——机床归属与夹具三态。 */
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
    /* ★ **夹具三态**（`active` ＋ `solid` 两条字段 ⇒ 三态两两可分）：
       · `INACTIVE`：`active = 0` ⇒ **未请求**（夹具不在请求集内 ⇒ 不计入
         `nSkipped`——用户关了检查不该被告知"报告不完整"）；
       · `SOURCE`：`active = 1` 且 `solid` 非 0 ⇒ **在场**（夹具目标参与检测）；
       · `NO_ENTITY`：`active = 1` 且 `solid = 0` ⇒ **被请求但无实体**
         ⇒ 夹具这一项**未执行** ⇒ **如实计入 `rep.nSkipped`**（方案 D2）。
       ★ **既有夹具数据订正**：本夹具原先是 `active = 1` 且 `solid = 0`
       （＝ "被请求但无实体"）⇒ 与"本用例并没有夹具实体"的声明**自相矛盾**
       ⇒ 订正为 `INACTIVE`（`active = 0`）⇒ 既有断言**逐条不动**（零漂移）
       ⇒ 三个夹具状态改由**新增专用用例**覆盖。 */
    su.fixture.solid = (st == XN_TEST_FIXTURE_SOURCE) ? f->fixtureSolid : XN_HANDLE_NULL;
    su.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
    su.fixture.clampPt = -1;
    su.fixture.active  = (st == XN_TEST_FIXTURE_INACTIVE) ? 0 : 1;
    su.fixtureSetup = XN_HANDLE_NULL;
    su.seq  = 0;
    su.name = "Q04B_TEST_SETUP";
    if (XnSetup_Create(f->id, &su, &f->setup) != XN_OK) {
        return false;
    }
    if (XnGroup_Create(f->id, f->setup, XN_HANDLE_NULL, &f->group) != XN_OK) {
        return false;
    }
    /* 工序（**刀具来源**）：策略取引擎级静态表（分区已绑定 ⇒ 返回分区实体句柄）。 */
    XnHandle strat = XN_HANDLE_NULL;
    if (XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat) != XN_OK) {
        return false;
    }
    XnOperation opAttr;
    memset(&opAttr, 0, sizeof(opAttr));
    opAttr.number = 1;
    opAttr.strategy = strat;
    opAttr.tool = f->tool;
    opAttr.group = f->group;
    opAttr.seq = 0;
    opAttr.enabled = 1;
    opAttr.simulated = 0;
    opAttr.stockAllow = 0.0;
    opAttr.comment = nullptr;
    opAttr.skipReason = XN_SKIP_NONE;
    if (XnOperation_Create(f->id, f->group, &opAttr, &f->op) != XN_OK) {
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
/// @return 可注入 `XnSimClashBackend::backend` 的后端
XnSimClashBackend MakeBackend(XnTestClashBackend* be)
{
    XnSimClashBackend b;
    memset(&b, 0, sizeof(b));
    b.structSize = static_cast<int32_t>(sizeof(XnSimClashBackend));
    b.query = FakeClashQuery;
    b.ctx = be;
    return b;
}

/// 造一份**门面报告**（哨兵值 ⇒ 可检测"是否被改写"）。
///
/// @return 报告结构（`structSize` 已填；其余为哨兵）
XnSimReport MakeFacadeReport()
{
    XnSimReport r;
    memset(&r, 0xA5, sizeof(r));
    r.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    return r;
}

/// 造一份**碰撞段结果**（哨兵值 ⇒ 可检测"是否被改写"）。
///
/// @return 结果结构（`structSize` 已填；其余为哨兵）
XnSimClashResult MakeClashResult()
{
    XnSimClashResult r;
    memset(&r, 0xA5, sizeof(r));
    r.structSize = static_cast<int32_t>(sizeof(XnSimClashResult));
    return r;
}

/// 造一份**主轴头包络**（`standoff = 250 mm` ⇒ 与本场景三个轴向区间全部分离）。
///
/// @return 主轴头包络
XnSimHeadEnv MakeHeadEnv()
{
    XnSimHeadEnv h;
    memset(&h, 0, sizeof(h));
    h.structSize = static_cast<int32_t>(sizeof(XnSimHeadEnv));
    h.valid = 1;
    h.radius = 10.0;
    h.height = 50.0;
    h.standoff = 250.0;   // 沿刀轴外推 ⇒ 主轴头胶囊落在 z ∈ [300,350] ⇒ 一条不命中
    return h;
}

/// 造一份**门面级碰撞请求**（各用例只改自己关心的字段）。
///
/// @param f        夹具
/// @param backend  几何后端（可空 = 无后端 ⇒ 诚实桩）
/// @param head     主轴头包络（可空 = 未建模）
/// @param hits     碰撞命中缓冲
/// @param capHits  碰撞命中缓冲容量
/// @param rep      门面报告
/// @param res      碰撞段结果（可空 = 只取汇总）
/// @return 请求结构（`structSize` 已填）
XnSimClashReq MakeFacadeReq(const XnTestClashFixture& f, const XnSimClashBackend* backend,
                             const XnSimHeadEnv* head, XnSimHit* hits, int32_t capHits,
                             XnSimReport* rep, XnSimClashResult* res)
{
    XnSimClashReq r;
    memset(&r, 0, sizeof(r));
    r.structSize = static_cast<int32_t>(sizeof(XnSimClashReq));
    r.part = f.id;
    r.op = f.op;
    r.tp = f.tp;
    r.mach = f.mach;
    r.opts = nullptr;
    r.stock = nullptr;
    r.rep = rep;
    r.backend = backend;
    r.head = head;
    r.clashHits = hits;
    r.clashRes = res;
    r.clashCapHits = capHits;
    r.pad0 = 0;
    return r;
}

/// 夹具三态的**实测读数**（门面级碰撞跑一趟的结果）。
///
/// @note 读数**逐项**取自门面报告 ＋ 碰撞段结果 ⇒ 可在三个夹具态之间**逐条对账**。
struct XnTestClashReadout
{
    XnStatus status = XN_OK;      ///< 门面级碰撞入口的返回码
    uint32_t coverage = 0;        ///< 门面报告的覆盖位（含碰撞段）
    int32_t  nSkipped = 0;        ///< 门面报告的 `nSkipped`
    int32_t  nQueries = 0;        ///< 碰撞段发出的求交查询数
    int32_t  nFixtureHits = 0;    ///< 夹具命中数（碰撞段如实给出）
    int32_t  nClash = 0;          ///< 门面报告的碰撞命中数（刀柄 ＋ 主轴头）
};

/// 跑一趟**门面级碰撞**（注入解析式假后端 ＋ 主轴头包络）并取回读数。
///
/// @param st  夹具三态（决定 `XnFixture.active` ＋ `XnFixture.solid`）
/// @param out 接收读数（**先清零** ⇒ 建立失败时也不会读到脏值）
/// @return true = 夹具建立成功 ＋ 碰撞入口被调用（**无论返回码**）
/// @note **串行**：每次只建**一个**分区夹具并在跑完后立即拆掉（分区绑定不可叠加）。
bool RunFacadeClash(XnTestFixtureState st, XnTestClashReadout* out)
{
    *out = XnTestClashReadout{};   // 值初始化（**非平凡类型 ⇒ 不用 memset**）
    XnTestClashFixture f;
    if (!SetupClashFixtureState(&f, st)) {
        return false;
    }
    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    const XnSimHeadEnv head = MakeHeadEnv();

    XnSimReport rep = MakeFacadeReport();
    XnSimClashResult res = MakeClashResult();
    XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
    const XnStatus stRun = XnSim_RunClash(&req);

    out->status = stRun;
    out->coverage = rep.coverage;
    out->nSkipped = rep.nSkipped;
    out->nQueries = res.nQueries;
    out->nFixtureHits = res.nFixtureHits;
    out->nClash = rep.nClash;

    TeardownClashFixture(&f);
    return true;
}

}  // namespace

// ── 判据 ①：鉴别力——门面级碰撞**真跑**（接线前必红）─────────────────────────
XN_TEST(Unit, SimClashFacadeDiscriminating)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    const XnSimHeadEnv head = MakeHeadEnv();

    XnSimReport rep = MakeFacadeReport();
    XnSimClashResult res = MakeClashResult();

    XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
    const XnStatus st = XnSim_RunClash(&req);
    XN_CHECK_TRUE(st == XN_OK || st == XN_SIM_CLASH_FOUND);

    /* ★ **鉴别力断言**（接线前**必红**）：下列读数在"未接线"态下**全部为 0**
       ⇒ ⇒ 同一组断言在未接线实现下**判红**（本用例末尾有**同处一案**的旧入口
       对照，把"未接线态"的读数**实测**出来）。 */
    XN_CHECK_EQ(rep.nClash, 1);                             // 碰撞命中数（刀柄 + 主轴头）
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_HOLDER) != 0u);  // 刀柄**确实检过**
    XN_CHECK_TRUE(res.nQueries > 0);                        // 求交查询**真发出去了**
    XN_CHECK_EQ(res.nHolderHits, 1);                        // 刀柄命中恰 1 条
    /* 查询数可**推导**（默认段范围 `XN_CLASHSEG_NONCUT` ⇒ 刀柄 / 主轴头只参与
       非切削段；夹具对象无令牌 ⇒ 整体不参与 ⇒ 目标只剩 3 个）：
       4 条切削 Move × （刃口 + 刃侧）× 3 目标 ＋ 2 条快移 Move × 4 组件 × 3 目标
       ＝ 24 ＋ 24 ＝ **48**。 */
    XN_CHECK_EQ(res.nQueries, 48);
    /* 主轴头包络外推 ⇒ 主轴头**一条不命中** ⇒ 命中数只来自刀柄。 */
    XN_CHECK_EQ(res.nHeadHits, 0);
    XN_CHECK_EQ(res.nEdgeHits + res.nHolderHits + res.nHeadHits, res.nHitsTotal);
    XN_CHECK_EQ(res.nHits, res.nHitsTotal);      // 容量 64 ≥ 命中数 ⇒ 未截断
    XN_CHECK_EQ(res.truncated, 0);

    /* 命中记录的 Move 序号落在刀路范围内，且**部位为刀柄**的那条落在快移段。 */
    const int32_t nMoves = XnToolpath_Count(f.tp);
    XN_CHECK_EQ(nMoves, 6);
    int32_t nHolderRecords = 0;
    for (int32_t i = 0; i < res.nHits; ++i) {
        XN_CHECK_TRUE(hits[i].moveIndex >= 0);
        XN_CHECK_TRUE(hits[i].moveIndex < nMoves);
        if (hits[i].kind == XN_HIT_HOLDER) {
            ++nHolderRecords;
            XN_CHECK_EQ(hits[i].moveIndex, 2);   // 序号 2 = 唯一命中刀柄的快移 Move
        }
    }
    XN_CHECK_EQ(nHolderRecords, 1);

    /* ★ **鉴别力证据（未接线态实测）**：同一条刀路走**旧入口** `XnSim_Run`
       （＝ 碰撞段"如实跳过"）⇒ 上述三项读数**全部为 0** ⇒ ⇒ 未接线实现下
       **本用例必红**（判据有牙齿，不是恒真断言）。 */
    XnSimReport repOld = MakeFacadeReport();
    const XnStatus stOld = XnSim_Run(f.id, f.op, f.tp, f.mach, nullptr, nullptr, &repOld);
    XN_CHECK_STATUS(stOld);
    XN_CHECK_EQ(repOld.nClash, 0);
    XN_CHECK_TRUE((repOld.coverage & XN_CLASHCOV_HOLDER) == 0u);
    XN_CHECK_TRUE((repOld.coverage & XN_CLASHCOV_EDGE) == 0u);
    XN_CHECK_TRUE((repOld.coverage & XN_CLASHCOV_HEAD) == 0u);

    TeardownClashFixture(&f);
}

// ── 判据 ②：`nSkipped` 账——碰撞**已执行** ⇒ 恰少 1（那条"未执行"不再计）──────
XN_TEST(Unit, SimClashFacadeSkippedAccounting)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    const XnSimHeadEnv head = MakeHeadEnv();

    /* 基线：**旧入口**（碰撞段"未执行" ⇒ 多计一条"碰撞检测（几何后端）"）。 */
    XnSimReport repOld = MakeFacadeReport();
    const XnStatus stOld = XnSim_Run(f.id, f.op, f.tp, f.mach, nullptr, nullptr, &repOld);
    XN_CHECK_STATUS(stOld);

    /* 接线后：碰撞段**确实执行过** ⇒ 那条"未执行"**不再计**；主轴头已注入 ⇒
       碰撞段**自己**没有跳过项 ⇒ ⇒ 净**恰少 1**。 */
    XnSimReport rep = MakeFacadeReport();
    XnSimClashResult res = MakeClashResult();
    XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
    const XnStatus st = XnSim_RunClash(&req);
    XN_CHECK_TRUE(st == XN_OK || st == XN_SIM_CLASH_FOUND);

    XN_CHECK_EQ(repOld.nSkipped, 3);        // 材料 + 过切成品面 + 碰撞未执行
    XN_CHECK_EQ(rep.nSkipped, 2);           // 材料 + 过切成品面（碰撞已执行）
    XN_CHECK_EQ(repOld.nSkipped - rep.nSkipped, 1);
    /* 碰撞段**没有跳过项** ⇒ `skips[]` 全为 `XN_CLASHSKIP_NONE`。 */
    for (int32_t k = 0; k < 4; ++k) {
        XN_CHECK_EQ(res.skips[k], XN_CLASHSKIP_NONE);
    }

    TeardownClashFixture(&f);
}

// ── 判据 ③：诚实桩——不注入后端 ⇒ `XN_NOT_IMPLEMENTED` 且 `rep` 逐字节未改写 ──
XN_TEST(Unit, SimClashFacadeHonestStubNoBackend)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    const XnSimHeadEnv head = MakeHeadEnv();

    /* 情形 ①：**后端指针为空** ⇒ 一项都检不了 ⇒ 必须诚实返回
       `XN_NOT_IMPLEMENTED`（返回 `XN_OK` 等于宣告"检过且干净"⇒ **假绿**）。 */
    XnSimReport rep = MakeFacadeReport();
    XnSimReport repBefore = rep;
    XnSimClashResult res = MakeClashResult();
    XnSimClashResult resBefore = res;
    XnSimClashReq req = MakeFacadeReq(f, nullptr, &head, hits, 64, &rep, &res);
    const XnStatus st = XnSim_RunClash(&req);
    XN_CHECK_STATUS_EQ(st, XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(memcmp(&rep, &repBefore, sizeof(rep)), 0);
    XN_CHECK_EQ(memcmp(&res, &resBefore, sizeof(res)), 0);

    /* 情形 ②：**后端存在但回调为空** ⇒ 同款（`backend->query` 为空即"无后端"）。 */
    XnSimClashBackend emptyBackend = backend;
    emptyBackend.query = nullptr;
    XnSimReport rep2 = MakeFacadeReport();
    XnSimReport rep2Before = rep2;
    XnSimClashResult res2 = MakeClashResult();
    XnSimClashResult res2Before = res2;
    XnSimClashReq req2 = MakeFacadeReq(f, &emptyBackend, &head, hits, 64, &rep2, &res2);
    const XnStatus st2 = XnSim_RunClash(&req2);
    XN_CHECK_STATUS_EQ(st2, XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(memcmp(&rep2, &rep2Before, sizeof(rep2)), 0);
    XN_CHECK_EQ(memcmp(&res2, &res2Before, sizeof(res2)), 0);

    /* 两条路径都**一个查询都没发出去** ⇒ 假后端的台账必须为空。 */
    XN_CHECK_EQ(be.nQueries, 0);

    TeardownClashFixture(&f);
}

// ── 判据 ④：失败路径**零写出**（`rep` 逐字节未改写）───────────────────────────
XN_TEST(Unit, SimClashFacadeFailureZeroWrite)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);
    const XnSimHeadEnv head = MakeHeadEnv();

    /* 情形 ①：`structSize` 不符 ⇒ `XN_BAD_PARAM`，`rep` 逐字节未改写。 */
    {
        XnSimReport rep = MakeFacadeReport();
        XnSimReport before = rep;
        XnSimClashResult res = MakeClashResult();
        XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
        req.structSize = static_cast<int32_t>(sizeof(XnSimClashReq)) + 1;
        const XnStatus st = XnSim_RunClash(&req);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&rep, &before, sizeof(rep)), 0);
    }

    /* 情形 ②：**跨分区**引用（工序属别的分区）⇒ `XN_WRONG_PARTITION`。 */
    {
        XnSimReport rep = MakeFacadeReport();
        XnSimReport before = rep;
        XnSimClashResult res = MakeClashResult();
        XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
        req.part = f.id + 1000;
        const XnStatus st = XnSim_RunClash(&req);
        XN_CHECK_STATUS_EQ(st, XN_WRONG_PARTITION);
        XN_CHECK_EQ(memcmp(&rep, &before, sizeof(rep)), 0);
    }

    /* 情形 ③：**空刀路**（未给刀路）⇒ `XN_BAD_PARAM`，`rep` 逐字节未改写。 */
    {
        XnSimReport rep = MakeFacadeReport();
        XnSimReport before = rep;
        XnSimClashResult res = MakeClashResult();
        XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
        req.tp = nullptr;
        const XnStatus st = XnSim_RunClash(&req);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&rep, &before, sizeof(rep)), 0);
    }

    /* 情形 ④：**零条 Move 的刀路** ⇒ 执行失败，`rep->fault` 是**失败原因出参**
       （契约的一部分）⇒ 写它**不违反**"失败路径不改写调用方出参"；`rep` 的**其它**
       字段仍**逐字节未改写**。 */
    {
        XnToolpath* emptyTp = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(f.arena, &emptyTp) == XN_OK);
        XN_CHECK_EQ(XnToolpath_Count(emptyTp), 0);
        XnSimReport rep = MakeFacadeReport();
        XnSimReport before = rep;
        XnSimClashResult res = MakeClashResult();
        XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
        req.tp = emptyTp;
        const XnStatus st = XnSim_RunClash(&req);
        XN_CHECK_STATUS_EQ(st, XN_SIM_FAULT);
        XN_CHECK_EQ(rep.fault, XN_SIM_INPUT);
        XN_CHECK_EQ(rep.nHits, before.nHits);       // 其它字段未被改写
        XN_CHECK_EQ(rep.nGouge, before.nGouge);
        XN_CHECK_EQ(rep.nClash, before.nClash);
        XN_CHECK_EQ(rep.nSkipped, before.nSkipped);
        XN_CHECK_EQ(rep.coverage, before.coverage);
    }

    /* 情形 ⑤：**命中缓冲与容量不自洽**（有缓冲却无容量）⇒ `XN_BAD_PARAM`。 */
    {
        XnSimReport rep = MakeFacadeReport();
        XnSimReport before = rep;
        XnSimClashResult res = MakeClashResult();
        XnSimClashReq req = MakeFacadeReq(f, &backend, &head, hits, 64, &rep, &res);
        req.clashCapHits = 0;
        const XnStatus st = XnSim_RunClash(&req);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&rep, &before, sizeof(rep)), 0);
    }

    TeardownClashFixture(&f);
}

// ── 判据 ⑤：覆盖披露——未注入主轴头 ⇒ 该位**不置位** ＋ 如实写明跳过原因 ───────
XN_TEST(Unit, SimClashFacadeCoverageDisclosure)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    XnSimHit hits[64];
    XnTestClashBackend be;
    memset(&be, 0, sizeof(be));
    be.scene = TestScene();
    XnSimClashBackend backend = MakeBackend(&be);

    /* **不注入**主轴头外形 ⇒ 主轴头**未检** ⇒ 覆盖位**不得**置位，且必须**如实
       写明跳过原因**（"未检" ≠ "没碰撞"）。 */
    XnSimReport rep = MakeFacadeReport();
    XnSimClashResult res = MakeClashResult();
    XnSimClashReq req = MakeFacadeReq(f, &backend, nullptr, hits, 64, &rep, &res);
    const XnStatus st = XnSim_RunClash(&req);
    XN_CHECK_TRUE(st == XN_OK || st == XN_SIM_CLASH_FOUND);
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_HEAD) == 0u);
    /* ★ **下标 3** = `XnSimHitKind` 的 `XN_HIT_SPINDLE_HEAD`（**核对过真实枚举序**）*/
    XN_CHECK_EQ(res.skips[XN_HIT_SPINDLE_HEAD], XN_CLASHSKIP_HEAD_UNMODELED);
    XN_CHECK_EQ(res.skips[3], XN_CLASHSKIP_HEAD_UNMODELED);
    /* 刀柄**检过** ⇒ 它的跳过原因必须是"未跳过"。 */
    XN_CHECK_EQ(res.skips[XN_HIT_HOLDER], XN_CLASHSKIP_NONE);
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_HOLDER) != 0u);
    /* 碰撞段的跳过项**如实计入** `rep.nSkipped`（旧入口那条"碰撞未执行"不再计）。 */
    XN_CHECK_EQ(rep.nSkipped, 3);   // 材料 + 过切成品面 + 主轴头未建模

    TeardownClashFixture(&f);
}

// ── 判据 ⑥：既有行为**不漂移**——旧入口的报告逐字段不变 ＋ 诚实桩仍在 ──────────
XN_TEST(Unit, SimClashFacadeNoDrift)
{
    XnTestClashFixture f;
    XN_REQUIRE_TRUE(SetupClashFixture(&f));

    /* 旧入口 `XnSim_Run`：**碰撞段"如实跳过"** ⇒ 碰撞类读数**恒为 0**，
       覆盖位**不得**出现任何碰撞类位（D-18："没检"绝不读成"检过且干净"）。 */
    XnSimReport rep = MakeFacadeReport();
    const XnStatus st = XnSim_Run(f.id, f.op, f.tp, f.mach, nullptr, nullptr, &rep);
    XN_CHECK_STATUS(st);
    XN_CHECK_EQ(rep.nClash, 0);
    XN_CHECK_EQ(rep.nGouge, 0);       // 未给残料模型 ⇒ 该类未执行 ⇒ 命中 0
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_GOUGE_STOCK) == 0u);
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_EDGE) == 0u);
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_HOLDER) == 0u);
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_HEAD) == 0u);
    XN_CHECK_TRUE((rep.coverage & XN_CLASHCOV_FIXTURE) == 0u);
    XN_CHECK_EQ(rep.nSkipped, 3);    // 材料 + 过切成品面 + 碰撞未执行
    XN_CHECK_EQ(rep.fault, XN_SIM_OTHER);

    /* 同一刀路跑两遍 ⇒ 报告**逐字节相同**（确定性；P6）。 */
    XnSimReport rep2 = MakeFacadeReport();
    const XnStatus st2 = XnSim_Run(f.id, f.op, f.tp, f.mach, nullptr, nullptr, &rep2);
    XN_CHECK_STATUS(st2);
    XN_CHECK_EQ(memcmp(&rep, &rep2, sizeof(rep)), 0);

    /* 门面级旧入口 `XnSim_CheckClash` **仍是诚实桩**（公共头写明：「本入口的可用
       形态是 `XnSimClash_Check`」）——**不得**变成假绿。 */
    XnSimHit hits[16];
    XnSimOpts opts;
    memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.hits = hits;
    opts.capHits = 16;
    int32_t nHits = 0;
    const XnStatus stClash = XnSim_CheckClash(f.id, f.mach, f.tp, XN_HANDLE_NULL, &opts,
                                               hits, &nHits);
    XN_CHECK_STATUS_EQ(stClash, XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(nHits, 0);

    TeardownClashFixture(&f);
}

// ── 判据 ⑦（0.7.0 · 方案 D2）：夹具**在场**——覆盖位置位 ＋ 查询数恰多 16 ────────
//
// ★ **鉴别力**：`nQueries` 比「不在场」**恰多 16**（夹具目标那份查询）⇒ 证明夹具
//   **真的被查过**，而不是"覆盖位自己亮起来"（只断言覆盖位会被"位被误置"骗过）。
XN_TEST(Unit, SimClashFacadeFixtureSource)
{
    /* ① 夹具**在场**：`active = 1` 且 `solid` 非 0 ⇒ 夹具目标**参与**检测。 */
    XnTestClashReadout on;
    const bool okOn = RunFacadeClash(XN_TEST_FIXTURE_SOURCE, &on);
    XN_CHECK_TRUE(okOn);
    XN_CHECK_TRUE(on.status == XN_OK || on.status == XN_SIM_CLASH_FOUND);

    /* ② 对照组：夹具**不在场**（`active = 0` ⇒ 夹具不在请求集内 ⇒ 一条夹具查询
       都不发）。 */
    XnTestClashReadout off;
    const bool okOff = RunFacadeClash(XN_TEST_FIXTURE_INACTIVE, &off);
    XN_CHECK_TRUE(okOff);
    XN_CHECK_TRUE(off.status == XN_OK || off.status == XN_SIM_CLASH_FOUND);

    /* ★ **覆盖位 `XN_CLASHCOV_FIXTURE` 置位**（D-18：置位 ⟺ 该检查**确实执行过**）。 */
    XN_CHECK_TRUE((on.coverage & XN_CLASHCOV_FIXTURE) != 0u);
    XN_CHECK_TRUE((off.coverage & XN_CLASHCOV_FIXTURE) == 0u);

    /* ★ **鉴别力主断言**：查询数**恰多 16**。
       推导：刀路 = 4 条切削 ＋ 2 条快移；默认段范围（只检非切削段）⇒
       切削 Move 只有（刃口 ＋ 刃侧）参与 ⇒ 4 × 2 × 目标数 ＋ 2 × 4 × 目标数。
       夹具**在场** ⇒ 目标数 4（工件 / 毛坯 / 夹具 / 刀柄）⇒ 32 ＋ 32 = 64；
       夹具**不在场** ⇒ 目标数 3 ⇒ 24 ＋ 24 = 48 ⇒ **差恰 16**。 */
    XN_CHECK_EQ(on.nQueries, 64);
    XN_CHECK_EQ(off.nQueries, 48);
    XN_CHECK_EQ(on.nQueries - off.nQueries, 16);

    /* 本场景的夹具区（z ∈ [-80,-45]）与所有组件包络**轴向可证分离** ⇒ 夹具
       **查过了**（覆盖位置位 ＋ 查询数 +16）但**一条不命中** ⇒ 不是假阳性。 */
    XN_CHECK_EQ(on.nFixtureHits, 0);
    XN_CHECK_EQ(off.nFixtureHits, 0);

    /* ★ **"已检"路径逐字不变**：夹具在场**不额外**计 `nSkipped`（只有"被请求但
       无实体"才计 ⇒ 方案 D2）。 */
    XN_CHECK_EQ(on.nSkipped, 2);    // 材料去除 + 过切成品面（碰撞段无跳过项）
    XN_CHECK_EQ(off.nSkipped, 2);   // 同上（夹具不在请求集内 ⇒ 不计）
}

// ── 判据 ⑧（0.7.0 · 方案 D2）：夹具**未请求**（`active = 0`）⇒ 覆盖位不置位 ─────
//
// ★ **反向对照**：本用例是 D2 的**阴性对照**——"用户关了检查"**不得**被误报成
//   "报告不完整"（那会误报 `nSkipped`）。
XN_TEST(Unit, SimClashFacadeFixtureInactive)
{
    XnTestClashReadout off;
    const bool okOff = RunFacadeClash(XN_TEST_FIXTURE_INACTIVE, &off);
    XN_CHECK_TRUE(okOff);
    XN_CHECK_TRUE(off.status == XN_OK || off.status == XN_SIM_CLASH_FOUND);

    /* 覆盖位 `XN_CLASHCOV_FIXTURE` **不置位**（夹具没检 ⇒ 不得读成"检过且干净"）。 */
    XN_CHECK_TRUE((off.coverage & XN_CLASHCOV_FIXTURE) == 0u);
    /* 夹具**不在请求集内** ⇒ 一条夹具查询都不发 ⇒ 查询数与"在场"态**不同**。 */
    XN_CHECK_EQ(off.nQueries, 48);
    XN_CHECK_EQ(off.nFixtureHits, 0);

    /* ★ **本用例的牙齿**：`nSkipped` **不因夹具 +1** ⇒ 恰为"材料去除 + 过切成品面"
       两项。若 D2 的判据**漏掉 `requested` 条件**（把"未请求"也当成"未检"）
       ⇒ 此处变 3 ⇒ **判红**。 */
    XN_CHECK_EQ(off.nSkipped, 2);
}

// ── 判据 ⑨（0.7.0 · 方案 D2）：夹具**被请求但无实体** ⇒ `nSkipped` 恰多 1 ─────
//
// ★ **这条是 D2 的牙齿**：`nSkipped` 恰比「未请求」态**多 1** ⇒ 旧行为（不计）下
//   两者**同值** ⇒ 变异体必被咬住。
XN_TEST(Unit, SimClashFacadeFixtureNoEntity)
{
    /* ① 「被请求但无实体」：`active = 1` 且 `solid = 0`。 */
    XnTestClashReadout noEntity;
    const bool okNo = RunFacadeClash(XN_TEST_FIXTURE_NO_ENTITY, &noEntity);
    XN_CHECK_TRUE(okNo);
    XN_CHECK_TRUE(noEntity.status == XN_OK || noEntity.status == XN_SIM_CLASH_FOUND);

    /* ② 对照组：「未请求」（`active = 0`）。 */
    XnTestClashReadout inactive;
    const bool okOff = RunFacadeClash(XN_TEST_FIXTURE_INACTIVE, &inactive);
    XN_CHECK_TRUE(okOff);
    XN_CHECK_TRUE(inactive.status == XN_OK || inactive.status == XN_SIM_CLASH_FOUND);

    /* 覆盖位 `XN_CLASHCOV_FIXTURE` **不置位**（夹具**没检** ⇒ 不得读成"检过且干净"）。 */
    XN_CHECK_TRUE((noEntity.coverage & XN_CLASHCOV_FIXTURE) == 0u);

    /* ★ **D2 的牙齿**：`nSkipped` **恰比「未请求」多 1**（夹具这一项**未执行**
       ⇒ 如实计入 ⇒ 报告被标注为"不完整"）。 */
    XN_CHECK_EQ(noEntity.nSkipped, inactive.nSkipped + 1);
    XN_CHECK_EQ(noEntity.nSkipped, 3);       // 材料去除 + 过切成品面 + 夹具未执行
    XN_CHECK_EQ(inactive.nSkipped, 2);       // 材料去除 + 过切成品面

    /* 夹具**被请求但无实体** ⇒ 夹具目标**一条查询都不发** ⇒ 查询数与「未请求」
       **同值**（"没检"≠"查了但没撞"⇒ 两者查询数相同 ⇒ 只有 `nSkipped` 能区分）。 */
    XN_CHECK_EQ(noEntity.nQueries, inactive.nQueries);
    XN_CHECK_EQ(noEntity.nQueries, 48);
    XN_CHECK_EQ(noEntity.nFixtureHits, 0);
}
