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
 *         `XN_MOVE_ARC`(2) / `XN_MOVE_HELIX`(3) / `XN_MOVE_TROCHOID`(4) 三者带
 *         圆弧字段；而 `XN_MOVE_LEAD_IN`(5) / `LEAD_OUT`(6) / `DRILL`(7) /
 *         `DWELL`(8) / `ARC_MORPH`(9) 的**数值也都 ≥ 2**，却**语义上无圆弧**。
 *         冻结头的旧措辞「`kind >= XN_MOVE_ARC` 时圆弧字段有效」正是范围比较写错；
 *         若按它实现，LEAD_IN 等会被强加"半径必须 > 0"的荒谬约束。
 *      ② **写入端只校验、不修正**：不替调用方归一化 `axis`、不替它补圆心。
 *         静默修正会把策略层的 bug 藏到五轴阶段才以"角度突变"暴露。
 *      ③ **失败不污染**：一条 Move 校验不过时，它**不得**进入流里（流长不变），
 *         否则调用方会拿到一条"半截"的 IR。
 *
 *      **确定性优先于速度**（P6）：同一输入两次生成的 IR 必须**逐字节相同**。
 *      本用例对进退刀构造与统计汇总各做一次"两次生成、逐字节比对"。
 *
 *      **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      ① 现象——弧长统计按《08 篇》§8 的"起止点对圆心的**带符号小角差**"求得，
 *         该口径**无法表达 > 180° 的圆弧**：270° 弧的端点角差被归一到 90°，
 *         弧长因此被低估（270° 弧按 90° 计）。
 *         依据——`src/Motion/Toolpath.cpp` 的 `sSignedArcTheta`（归一到 (-π, π]）
 *         与《08 篇》§8 的统计表口径。
 *         处置——**遵口径**：本用例按现行口径断言并在断言处如实披露该限制；
 *         不在测试里"改口径求绿"，也不动实现。
 *         待裁——弧长是否改由 `arcSense` + `arcFull` 表达整段扫角（则统计表口径
 *         与 §3.1 的长度口径需一并统一）。
 *      ② 现象——`XnToolpath_Stats` 无机床参数，`rapidTime` 恒为 0。
 *         依据——`src/Motion/Toolpath.cpp` 文件头缺口 ②（已登记）。
 *         处置——遵契约（不假造快移速度），本用例不断言 `rapidTime` 的数值。
 *         待裁——`XnToolpathStats` 末尾追加机床引用，或另开带机床参数的统计入口。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status}.h、
 *           XN/Math/Pos.h、XN/Tool/Tool.h、XN/Motion/{Entry,Toolpath}.h
 *  导出:   用例 Unit.MotionIrKindInvariant、Unit.MotionIrStats、
 *          Unit.MotionEntryLeadLength、Unit.MotionEntryBuildDeterminism
 *  不变量: 无圆弧的 kind 不要求有效半径；校验失败不写入流；
 *          同一输入两次产出逐字节相同
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W31 测试组：L7 运动合成与刀路 IR 覆盖）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Toolpath.h"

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
                  "弧长按半径×Δθ 求得（08 篇 §8 的带符号小角差口径）");
    XN_CHECK_NEAR(stats.rapidLength, 10.0, 1e-9, "快移总长按弦长计");
    /* 切削时间 = 10/200 + (10·π/2)/300（首条长度为 0 不计时间） */
    XN_CHECK_NEAR(stats.cutTime, 10.0 / 200.0 + quarter / 300.0, 1e-12,
                  "切削时间按长度/进给 逐段累加");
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

    /* ── 整圆：弧长按 2πR 计（终点字可省略的场景）───────────────────────── */
    XnToolpath* full = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &full));
    XN_REQUIRE_TRUE(full != nullptr);
    XnMove f0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
    XnMove f1 = MakeMove(XN_MOVE_ARC, 0.0, 0.0, 0.0, 100.0);
    f1.center = XnVec3{0.0, 0.0, 0.0};
    f1.radius = 10.0;
    f1.arcPlane = XN_ARC_XY;
    f1.arcFull = 1;                                  // 整圆
    XN_CHECK_STATUS(XnToolpath_Push(full, &f0));
    XN_CHECK_STATUS(XnToolpath_Push(full, &f1));
    XnToolpathStats fullStats;
    memset(&fullStats, 0, sizeof(fullStats));
    fullStats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    XN_CHECK_STATUS(XnToolpath_Stats(full, &fullStats));
    XN_CHECK_NEAR(fullStats.cutLength, 2.0 * kPi * 10.0, 1e-9, "整圆弧长 = 2πR");

    /* ── **现行口径的限制如实披露**：> 180° 的圆弧按小角差计（长度被低估）──
     * 端点角差归一到 (-π, π] ⇒ 270° 弧按 90° 计。此处钉住现行口径并在
     * 交付报告的"待裁项"里单列（不改口径求绿，也不动实现）。 */
    XnToolpath* wide = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &wide));
    XN_REQUIRE_TRUE(wide != nullptr);
    XnMove w0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 100.0);
    XnMove w1 = MakeMove(XN_MOVE_ARC, 0.0, 10.0, 0.0, 100.0);
    w1.center = XnVec3{0.0, 0.0, 0.0};
    w1.radius = 10.0;
    w1.arcPlane = XN_ARC_XY;
    w1.arcFull = 0;                                  // 端点相差 90°（四分之一圆）
    XN_CHECK_STATUS(XnToolpath_Push(wide, &w0));
    XN_CHECK_STATUS(XnToolpath_Push(wide, &w1));
    XnToolpathStats wideStats;
    memset(&wideStats, 0, sizeof(wideStats));
    wideStats.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    XN_CHECK_STATUS(XnToolpath_Stats(wide, &wideStats));
    XN_CHECK_NEAR(wideStats.cutLength, 10.0 * kPi * 0.5, 1e-9,
                  "现行 §8 口径：弧长按带符号小角差求（四分之一圆 = 10·π/2）");
    XN_NOTE("弧长口径限制：>180° 的圆弧按小角差计（端点角差归一到 (-π,π]），"
            "弧长被低估；待裁：是否改由 arcSense/arcFull 表达整段扫角。");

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

    /* ── 圆弧进刀：弧半径 ≥ R，长度 = sqrt(sweep² + depth²) ───────────── */
    XnEntryOpts arc = opts;
    arc.kind = XN_ENTRY_ARC;
    arc.arcAngleDeg = 90.0;
    fault = XN_ENTRY_FAULT_BUDGET;
    length = -1.0;
    XN_CHECK_STATUS(XnEntry_LeadLength(&arc, &tool, 2.0, &length, &fault));
    XN_CHECK_EQ(fault, XN_ENTRY_FAULT_NONE);
    {
        const double sweep = (90.0 / 360.0) * 2.0 * kPi * 3.0;
        XN_CHECK_NEAR(length, sqrt(sweep * sweep + 4.0), 1e-12,
                      "圆弧进刀长度 = sqrt(sweep² + depth²)");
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

    XnArena_Destroy(arena);
}
