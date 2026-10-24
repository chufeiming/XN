/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestGeomOpsCriteria.cpp
 *  模块:   tests / Unit（L2 单元层）/ geomprep（L4 几何准备）/ 判据层
 *  职责:   对 L4 几何运算面四条待裁口径（P4/P5/P6/P7）的**机器判据**做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本用例测的是「判据」，不是「几何」**：D-275 已把 P4/P5/P6/P7 的口径
 *      裁定下来，GC-01 的产物是**可单测的机器判据**（判据规格 ＋ 单测），
 *      **不是**把 P2–P8 变成可执行入口 ⇒ 几何侧仍被 B-04（XK 侧算子）阻塞。
 *      ⇒ 因此本用例**只断言判据结论**（是否自交 / 环孔归属 / 胶囊参数 /
 *      `ON` 判定），**不**断言任何几何入口返回 `XN_OK`。
 *
 *      **XK-free 是本用例能成立的前提**（D-275 ② 取值原则②）：判据只依赖点列 /
 *      长度 / 容差 ⇒ 无论几何内核是否在场，本用例的结论**逐位相同**。
 *
 *      **每条判据都覆盖三类样例**（正例 / 反例 / 边界例），其中：
 *      ① P4 的边界例是**阈值两侧**：`r` 恰为 `1e-3` ⇒ **不判**（判据是**严格
 *         大于**），`r = 1.0001e-3` ⇒ **判** ⇒ 这两条把阈值语义钉死；
 *      ② P7 的边界例是**零容差的两种理解**：`tol == 0` 且 `dist == 1e-15`
 *         ⇒ **判 `ON`**（订正后的「零阈」口径；旧口径「严格相等」下这条会
 *         **判红** ⇒ 它就是 P7 订正的**鉴别力自证**）。
 *
 *      **P4 判据是析取（★ 负责人裁定 2026-10-24 订正）**：判自交 ＝
 *      **支 A**（共线重叠长度占比 `r > ratioMax`）**∨** **支 B**（真交叉数 > 0）。
 *      ⇒ 本用例**同时**覆盖两支：**共线重叠型**样例（`kPolyRetrace`，支 A 命中、
 *      支 B 为 0）与**横向穿过型**样例（`kPolyCrossOnly`，支 B 命中、支 A 的 `r`
 *      恒 0）⇒ 两支**互不覆盖、必须并存**；另用**简单多边形**（矩形 / 凹 L 形 /
 *      相邻边只交于一点）钉死**无假阳性**。
 *
 *      **鉴别力自证**：正例（真自交 ⇒ 判）与反例（干净轮廓 ⇒ 不判）成对出现；
 *      若判据退化成"恒真"或"恒假"，这两条会立刻转红。
 *
 *      **口径边界的如实披露**：P4 的两支**互不覆盖**（共线重叠不产生真交叉，
 *      真交叉不产生正的重叠长度）⇒ 单测**分别**给出只命中一支的样例
 *      （`kPolyRetrace` 只命中支 A；`kPolyCrossOnly` 只命中支 B）⇒ 把「必须并存」
 *      这件事**钉成可测事实**。
 *
 *      **原型声明方式**：判据是**层内内部件**（不进公共头 ⇒ 不进 ABI 面），
 *      仓内没有可引用的公共头 ⇒ 本文件按 `src/GeomPrep/GeomOps.cpp` 的
 *      「跨 TU 胶水」写法**自行声明原型** ⇒ 签名漂移由编译期 / 链接期兜住。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h、XN/Math/Pos.h
 *  导出:   用例 Unit.GeomOpsCriteriaSelfIntersect、Unit.GeomOpsCriteriaRingDepth、
 *          Unit.GeomOpsCriteriaSweepCapsule、Unit.GeomOpsCriteriaOnTolerance
 *  不变量: 判据结论与输入一一对应；P4 判据在 `r` 恰为阈值时**不判**（支 A），
 *          且真交叉数 > 0 即判（支 B）；P5 归属只看嵌套深度；P6 体积走解析式；
 *          P7 容差只看调用方入参，且 `tol == 0` 时用**零阈**（默认 `1e-9` mm）
 *          而非严格相等
 *  线程:   单线程（测试工具；纯函数用例，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev3  **P4 判据由单支改为析取**（负责人裁定 2026-10-24）：
 *                    ① 横向穿过型自交（`kPolyCrossOnly`）⇒ **判自交**（旧单支
 *                    口径下这条必判红 ⇒ 它就是本次修订的**鉴别力自证**）；
 *                    ② 共线重叠型自交（`kPolyRetrace`）⇒ 仍判自交（回归保护）；
 *                    ③ 干净简单多边形（凹 L 形）⇒ 不判（无假阳性）；
 *                    ④ 相邻边只交于一点 ⇒ 不判（钉死「相邻边不误判」）；
 *                    ⑤ 简单多边形的真交叉数 == 0（钉死支 B 的量化出口）。
 *      2026-10-24  rev2  **P7 订正的鉴别力自证**：`tol == 0` 且 `dist = 1e-15`
 *                    ⇒ 判 `ON`（零阈口径）；补「零阈另一侧」与「零阈可配」
 *                    两条边界断言；原型声明随 `XnGeomCritIsOnSurface` 的
 *                    `zeroTol` 入参同步。
 *      2026-10-24  rev1  初版（GC-01 / D-275）：四条判据的正例 / 反例 / 边界例
 *                    逐条断言（含 P4 阈值两侧的边界自证）。
 *============================================================================*/
#include "Framework/Assert.h"
#include "Framework/Runner.h"

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#include <math.h>

// ── 层内内部件的原型声明（**与 `src/GeomPrep/Criteria.cpp` 逐字对应**）──────
//
// ★ 这些判据是**层内内部件**（不进公共头 ⇒ 不进 ABI 快照、不承诺对外符号），
//   仓内既没有可引用的公共头，也没有"src/ 私有头"的登记通道（私有头须登记进
//   `tools/depscan.py` 的私有头台账 ⇒ **门禁脚本不可改**）⇒ 沿用
//   `src/GeomPrep/GeomOps.cpp` 的「跨 TU 胶水」写法：**消费方声明原型**。
// ★ 漂移由编译期 / 链接期兜住：原型与定义不一致 ⇒ 编译报错或链接报错，
//   不会静默通过（不靠"注释里记得同步"这种约定）。
double XnGeomCritDefaultSelfIntersectRatio(void);
double XnGeomCritDefaultZeroTol(void);
XnStatus XnGeomCritSelfIntersectCode(void);
bool XnGeomCritSelfIntersect(const XnVec2* pts, int32_t nPt, double ratioMax);
double XnGeomCritMaxOverlapRatio(const XnVec2* pts, int32_t nPt, int32_t* edgeA, int32_t* edgeB);
int32_t XnGeomCritCountProperCrossings(const XnVec2* pts, int32_t nPt);
int32_t XnGeomCritRingDepths(const XnVec2* pts, const int32_t* ringStart, const int32_t* ringCount,
                              int32_t nRing, int32_t* depthOut);
int32_t XnGeomCritRingIsHole(int32_t depth);
int32_t XnGeomCritCapsuleCount(int32_t nPath);
double XnGeomCritCapsuleRadius(double toolR, double wearBand);
bool XnGeomCritCapsuleAxis(const XnVec3* path, int32_t nPath, int32_t idx, XnVec3* axisOut,
                           double* lenOut);
double XnGeomCritCapsuleVolume(double radius, double segLen);
double XnGeomCritSweptVolume(const XnVec3* path, int32_t nPath, double toolR, double wearBand);
bool XnGeomCritIsOnSurface(double dist, double tol, double zeroTol);
double XnGeomCritPlaneDistance(const XnVec3* p, const XnVec3* planeOrigin,
                               const XnVec3* planeNormal);

namespace {

constexpr double kPi = 3.14159265358979323846;

// ── P4 样例 ────────────────────────────────────────────────────────────────
//
// 四条样例都是**轴对齐**的 ⇒ 长度与重叠长度都是**精确值**（无舍入噪声），
// 边界例的阈值语义因此可被逐位断言。

/// 真自交（重叠占比 0.5）：e0（x=0，y∈[0,1000]）与 e4（x=0，y∈[500,1999]）共线重叠 500。
const XnVec2 kPolySelfCross[] = {
    {0.0, 0.0},      {0.0, 1000.0},   {10.0, 1000.0},  {10.0, 1999.0},
    {0.0, 1999.0},   {0.0, 500.0},    {-10.0, 500.0},  {-10.0, 0.0}};

/// 边界例（下侧）：重叠恰为 1.0，边长 1000 ⇒ `r` 恰为 `1e-3` ⇒ **不判**。
const XnVec2 kPolyEdgeExact[] = {
    {0.0, 0.0},      {0.0, 1000.0},   {10.0, 1000.0},  {10.0, 1999.0},
    {0.0, 1999.0},   {0.0, 999.0},    {-10.0, 999.0},  {-10.0, 0.0}};

/// 边界例（上侧）：重叠 1.0001，边长 1000 ⇒ `r = 1.0001e-3` ⇒ **判**。
const XnVec2 kPolyEdgeOver[] = {
    {0.0, 0.0},      {0.0, 1000.0},     {10.0, 1000.0},    {10.0, 1999.0},
    {0.0, 1999.0},   {0.0, 998.9999},   {-10.0, 998.9999}, {-10.0, 0.0}};

/// 1% 重叠：`r = 0.01`（用于阈值可配性断言）。
const XnVec2 kPolyOnePercent[] = {
    {0.0, 0.0},      {0.0, 1000.0},   {10.0, 1000.0},  {10.0, 1999.0},
    {0.0, 1999.0},   {0.0, 990.0},    {-10.0, 990.0},  {-10.0, 0.0}};

/// 干净轮廓（矩形）⇒ 任何边对都无重叠 ⇒ `r = 0` ⇒ **不判**。
const XnVec2 kPolyClean[] = {
    {0.0, 0.0},      {1000.0, 0.0},   {1000.0, 1000.0},  {0.0, 1000.0}};

/// 只横向穿过的"蝴蝶结"（**重叠长度 0** ⇒ 只命中**支 B**；旧单支口径漏检它）。
const XnVec2 kPolyCrossOnly[] = {
    {0.0, 0.0},      {100.0, 100.0},  {100.0, 0.0},  {0.0, 100.0}};

/// **共线重叠型**自交（边界沿 y=0 回退 40 ⇒ 只命中**支 A**；支 B 为 0）。
/// ★ 出口 `r` 取**有序边对**最大值 ⇒ e1（长 40）被 e0 完全覆盖 ⇒ `r = 1`。
const XnVec2 kPolyRetrace[] = {
    {0.0, 0.0},      {100.0, 0.0},    {60.0, 0.0},   {60.0, 40.0},   {0.0, 40.0}};

/// 干净的**简单凹**多边形（L 形：无真交叉、无共线重叠 ⇒ 不得误判）。
const XnVec2 kPolyLShape[] = {
    {0.0, 0.0},      {100.0, 0.0},    {100.0, 40.0}, {40.0, 40.0},
    {40.0, 100.0},   {0.0, 100.0}};

/// **相邻边只交于一点**（e0 与 e1 共线相接于 (50,0)）⇒ 不得误判。
const XnVec2 kPolyCollinearTouch[] = {
    {0.0, 0.0},      {50.0, 0.0},     {100.0, 0.0},  {100.0, 50.0},  {0.0, 50.0}};

// ── P5 样例 ────────────────────────────────────────────────────────────────

/// 外环 + 孔 + 孔内孤岛（三个环，点列拼接；深度应为 0 / 1 / 2）。
const XnVec2 kRingPts[] = {
    {0.0, 0.0},      {100.0, 0.0},    {100.0, 100.0},  {0.0, 100.0},    // 外环
    {20.0, 20.0},    {80.0, 20.0},    {80.0, 80.0},   {20.0, 80.0},    // 孔
    {40.0, 40.0},    {60.0, 40.0},    {60.0, 60.0},   {40.0, 60.0}};   // 孤岛

/// 同上，但**外环走向反转**（⇒ 证明判据不看有向面积符号）。
const XnVec2 kRingPtsRev[] = {
    {0.0, 0.0},      {0.0, 100.0},    {100.0, 100.0},  {100.0, 0.0},    // 外环（反向）
    {20.0, 20.0},    {80.0, 20.0},    {80.0, 80.0},   {20.0, 80.0},    // 孔
    {40.0, 40.0},    {60.0, 40.0},    {60.0, 60.0},   {40.0, 60.0}};   // 孤岛

const int32_t kRingStart[] = {0, 4, 8};
const int32_t kRingCount[] = {4, 4, 4};

// ── P6 样例 ────────────────────────────────────────────────────────────────

/// 两点直刀路（长度 10）。
const XnVec3 kPathTwo[] = {
    {0.0, 0.0, 0.0},   {10.0, 0.0, 0.0}};

/// 重复点刀路（首两点重合 ⇒ 折叠后仍是一段）。
const XnVec3 kPathDup[] = {
    {0.0, 0.0, 0.0},   {0.0, 0.0, 0.0},   {10.0, 0.0, 0.0}};

// ── P7 样例 ────────────────────────────────────────────────────────────────

const XnVec3 kPlaneOrigin = {0.0, 0.0, 0.0};
const XnVec3 kPlaneNormal = {0.0, 0.0, 1.0};

}  // namespace

// ═══════════════════════════════════════════════════════════════════════════
//  P4 · 自交判据
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, GeomOpsCriteriaSelfIntersect)
{
    const double thr = XnGeomCritDefaultSelfIntersectRatio();

    // ── 默认阈值就是 D-275 取的 1e-3（无量纲比值，不是 mm）────────────────
    XN_CHECK_NEAR(thr, 1e-3, 0.0, "D-275 ② 取值：重叠长度占比阈值 1e-3（字面相等）");

    // ── 正例：真自交（重叠占比 0.5）⇒ 判自交 ──────────────────────────────
    XN_CHECK_TRUE(XnGeomCritSelfIntersect(kPolySelfCross, 8, thr));
    XN_CHECK_NEAR(XnGeomCritMaxOverlapRatio(kPolySelfCross, 8, nullptr, nullptr), 0.5, 1e-12,
                  "轴对齐样例 ⇒ 重叠长度 500 / 边长 1000（精确值）");

    // ── 反例：干净轮廓 ⇒ 不判自交（鉴别力：判据不得恒真）──────────────────
    XN_CHECK_FALSE(XnGeomCritSelfIntersect(kPolyClean, 4, thr));
    XN_CHECK_NEAR(XnGeomCritMaxOverlapRatio(kPolyClean, 4, nullptr, nullptr), 0.0, 0.0,
                  "矩形无边重叠 ⇒ 实测占比恒为 0（字面相等）");

    // ── 边界例（下侧）：r 恰为 1e-3 ⇒ **不判**（判据是严格大于）──────────
    XN_CHECK_NEAR(XnGeomCritMaxOverlapRatio(kPolyEdgeExact, 8, nullptr, nullptr), 1e-3, 0.0,
                  "1.0 / 1000.0 与字面量 1e-3 是同一个双精度值（IEEE 正确舍入）");
    XN_CHECK_FALSE(XnGeomCritSelfIntersect(kPolyEdgeExact, 8, thr));

    // ── 边界例（上侧）：r = 1.0001e-3 ⇒ **判**（阈值两侧行为相反）──────────
    XN_CHECK_TRUE(XnGeomCritSelfIntersect(kPolyEdgeOver, 8, thr));
    XN_CHECK_NEAR(XnGeomCritMaxOverlapRatio(kPolyEdgeOver, 8, nullptr, nullptr), 1.0001e-3, 1e-12,
                  "重叠 1.0001 / 边长 1000（容差取相对量级 1e-12）");

    // ── 阈值可配：同一输入、阈值放大到 0.05 ⇒ 不判（阈值不是写死的常量）──
    XN_CHECK_TRUE(XnGeomCritSelfIntersect(kPolyOnePercent, 8, thr));
    XN_CHECK_FALSE(XnGeomCritSelfIntersect(kPolyOnePercent, 8, 0.05));

    // ── 支 B（真交叉）：横向穿过型自交 ⇒ **判自交** ─────────────────────────
    // ★ **本次修订的鉴别力自证**：旧单支口径下 `r` 恒为 0 ⇒ 这条**必判红**。
    XN_CHECK_EQ(XnGeomCritCountProperCrossings(kPolyCrossOnly, 4), 1);
    XN_CHECK_TRUE(XnGeomCritSelfIntersect(kPolyCrossOnly, 4, thr));

    // ── 支 A（共线重叠）：重叠型自交 ⇒ **仍判自交**（回归保护）────────────
    XN_CHECK_TRUE(XnGeomCritSelfIntersect(kPolyRetrace, 5, thr));
    // ★ `r` 取**有序边对**的最大值：e1（长 40）被 e0 **完全覆盖** ⇒ r_{e1,e0}
    //   = 40/40 = **1**（而 r_{e0,e1} = 40/100 = 0.4）⇒ 出口报 1（精确值）。
    XN_CHECK_NEAR(XnGeomCritMaxOverlapRatio(kPolyRetrace, 5, nullptr, nullptr), 1.0, 0.0,
                  "e1（长 40）被 e0（长 100）完全覆盖 ⇒ r = 40/40 = 1（字面相等）");
    // ★ 该样例**只命中支 A**（真交叉数 = 0）⇒ 两支互不覆盖、必须并存。
    XN_CHECK_EQ(XnGeomCritCountProperCrossings(kPolyRetrace, 5), 0);

    // ── 无假阳性：干净的**简单凹**多边形 ⇒ 不判自交 ───────────────────────
    XN_CHECK_FALSE(XnGeomCritSelfIntersect(kPolyLShape, 6, thr));

    // ── 无假阳性：相邻边**只交于一点**（共线相接）⇒ 不判自交 ─────────────
    XN_CHECK_FALSE(XnGeomCritSelfIntersect(kPolyCollinearTouch, 5, thr));

    // ── 支 B 的量化出口：简单多边形的真交叉数恒为 0 ───────────────────────
    XN_CHECK_EQ(XnGeomCritCountProperCrossings(kPolyClean, 4), 0);
    XN_CHECK_EQ(XnGeomCritCountProperCrossings(kPolyLShape, 6), 0);
    XN_CHECK_EQ(XnGeomCritCountProperCrossings(kPolyCollinearTouch, 5), 0);

    // ── 判据成立的映射码：入口应当返回 XN_MATH_SELF_INTERSECT ─────────────
    XN_CHECK_STATUS_EQ(XnGeomCritSelfIntersectCode(), XN_MATH_SELF_INTERSECT);
}

// ═══════════════════════════════════════════════════════════════════════════
//  P5 · 环/孔归属判据（嵌套深度）
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, GeomOpsCriteriaRingDepth)
{
    int32_t depth[3] = {-1, -1, -1};

    // ── 正例：外环 + 孔 + 孔内孤岛 ⇒ 深度 0 / 1 / 2 ────────────────────────
    XN_REQUIRE_EQ(XnGeomCritRingDepths(kRingPts, kRingStart, kRingCount, 3, depth), 3);
    XN_CHECK_EQ(depth[0], 0);
    XN_CHECK_EQ(depth[1], 1);
    XN_CHECK_EQ(depth[2], 2);

    // ── 归属映射：深度 0 = 外环（isHole = 0）；深度 ≥ 1 = 孔（isHole ≠ 0）───
    XN_CHECK_EQ(XnGeomCritRingIsHole(depth[0]), 0);
    XN_CHECK_EQ(XnGeomCritRingIsHole(depth[1]), 1);
    XN_CHECK_EQ(XnGeomCritRingIsHole(depth[2]), 1);

    // ── 反向自证：外环走向反转 ⇒ 深度不变（判据不看有向面积符号）──────────
    int32_t depthRev[3] = {-1, -1, -1};
    XN_REQUIRE_EQ(XnGeomCritRingDepths(kRingPtsRev, kRingStart, kRingCount, 3, depthRev), 3);
    XN_CHECK_EQ(depthRev[0], 0);
    XN_CHECK_EQ(depthRev[1], 1);
    XN_CHECK_EQ(depthRev[2], 2);

    // ── 反例：单个环（无包含关系）⇒ 深度 0 ⇒ 外环 ─────────────────────────
    const int32_t oneStart[1] = {0};
    const int32_t oneCount[1] = {4};
    int32_t depthOne[1] = {-1};
    XN_REQUIRE_EQ(XnGeomCritRingDepths(kPolyClean, oneStart, oneCount, 1, depthOne), 1);
    XN_CHECK_EQ(depthOne[0], 0);
    XN_CHECK_EQ(XnGeomCritRingIsHole(depthOne[0]), 0);

    // ── 边界例：深度 2（孔内孤岛）仍判为孔 ⇒ 不按面积大小判 ───────────────
    XN_CHECK_TRUE(XnGeomCritRingIsHole(depth[2]) != 0);
    XN_CHECK_TRUE(XnGeomCritRingIsHole(depth[0]) == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
//  P6 · 扫掠体判据（解析胶囊）
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, GeomOpsCriteriaSweepCapsule)
{
    const double toolR = 5.0;
    const double wear = 0.5;
    const double radius = XnGeomCritCapsuleRadius(toolR, wear);

    // ── 半径 = 刀具半径 + 磨损带（参数可配）────────────────────────────────
    XN_CHECK_NEAR(radius, 5.5, 0.0, "5.0 + 0.5（字面相等）");

    // ── 正例：两点直刀路 ⇒ 一个胶囊（每段刀路一个胶囊）────────────────────
    XN_CHECK_EQ(XnGeomCritCapsuleCount(2), 1);

    // ── 轴 = 该段方向；段长 = 10 ───────────────────────────────────────────
    XnVec3 axis = {0.0, 0.0, 0.0};
    double len = 0.0;
    XN_REQUIRE_TRUE(XnGeomCritCapsuleAxis(kPathTwo, 2, 0, &axis, &len));
    XN_CHECK_NEAR(axis.x, 1.0, 0.0, "单位轴的 x 分量（字面相等）");
    XN_CHECK_NEAR(axis.y, 0.0, 0.0, "单位轴的 y 分量（字面相等）");
    XN_CHECK_NEAR(len, 10.0, 0.0, "两点间距（字面相等）");

    // ── 解析体积：π r² L + (4/3) π r³（**不用网格** ⇒ 无分辨率误差）──────
    const double expect2 = kPi * radius * radius * 10.0 + (4.0 / 3.0) * kPi * radius * radius *
                                                                  radius;
    XN_CHECK_NEAR(XnGeomCritCapsuleVolume(radius, 10.0), expect2, 1e-12,
                  "解析闭式与判据同式（相对量级 1e-12）");
    XN_CHECK_NEAR(XnGeomCritSweptVolume(kPathTwo, 2, toolR, wear), expect2, 1e-12,
                  "两点刀路的扫掠体 = 单胶囊解析体积（相对量级 1e-12）");

    // ── 边界例：单点刀路 ⇒ 一个退化胶囊（球）─────────────────────────────
    XN_CHECK_EQ(XnGeomCritCapsuleCount(1), 1);
    XN_CHECK_NEAR(XnGeomCritSweptVolume(kPathTwo, 1, toolR, wear),
                  (4.0 / 3.0) * kPi * radius * radius * radius, 1e-12,
                  "单点刀路 = 一个整球（相对量级 1e-12）");

    // ── 边界例：空刀路 ⇒ 无胶囊、体积 0 ───────────────────────────────────
    XN_CHECK_EQ(XnGeomCritCapsuleCount(0), 0);
    XN_CHECK_NEAR(XnGeomCritSweptVolume(kPathTwo, 0, toolR, wear), 0.0, 0.0,
                  "空刀路体积为 0（字面相等）");

    // ── 边界例：连续重复点折叠 ⇒ 胶囊数与体积都按折叠后计 ─────────────────
    XN_CHECK_EQ(XnGeomCritCapsuleCount(3), 2);
    XN_CHECK_NEAR(XnGeomCritSweptVolume(kPathDup, 3, toolR, wear), expect2, 1e-12,
                  "重复点折叠后 = 两点直刀路（相对量级 1e-12）");
}

// ═══════════════════════════════════════════════════════════════════════════
//  P7 · `ON` 容差判据（调用方入参；`tol == 0` 用零阈）
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, GeomOpsCriteriaOnTolerance)
{
    const double tol = 0.1;
    const double zeroTol = XnGeomCritDefaultZeroTol();

    // ── 默认零阈 = 1e-9 mm（与仓内 kLenEps 同族同值）──────────────────────
    XN_CHECK_NEAR(zeroTol, 1e-9, 0.0, "P7 零阈默认值 1e-9 mm（字面相等）");

    // ── 正例：距面 0.5×tol ⇒ 判 ON ────────────────────────────────────────
    XN_CHECK_TRUE(XnGeomCritIsOnSurface(0.5 * tol, tol, zeroTol));

    // ── 反例：距面 2×tol ⇒ 不判 ON ────────────────────────────────────────
    XN_CHECK_FALSE(XnGeomCritIsOnSurface(2.0 * tol, tol, zeroTol));

    // ── 边界例：距面恰为 tol ⇒ 判 ON（判据是"距离 <= tol"）────────────────
    XN_CHECK_TRUE(XnGeomCritIsOnSurface(tol, tol, zeroTol));

    // ── 边界例：tol == 0 ⇒ **零阈**口径（★ 不是严格相等）──────────────────
    XN_CHECK_TRUE(XnGeomCritIsOnSurface(0.0, 0.0, zeroTol));
    // ★ **鉴别力自证**：极小非零距离在**订正后**的口径下判 ON。
    //   旧口径（「dist == 0」严格相等）下这条会**判红** ⇒ 它钉死了本次订正。
    XN_CHECK_TRUE(XnGeomCritIsOnSurface(1e-15, 0.0, zeroTol));
    // 零阈的另一侧：超出零阈 ⇒ 不判 ON。
    XN_CHECK_FALSE(XnGeomCritIsOnSurface(1e-8, 0.0, zeroTol));

    // ── 零阈可配：把零阈收紧到 1e-12 ⇒ 1e-13 判 ON、1e-11 不判 ────────────
    XN_CHECK_TRUE(XnGeomCritIsOnSurface(1e-13, 0.0, 1e-12));
    XN_CHECK_FALSE(XnGeomCritIsOnSurface(1e-11, 0.0, 1e-12));

    // ── 距离来源也是解析的（平面）⇒ 判据不依赖几何内核 ───────────────────
    XnVec3 p = {1.0, 2.0, 0.05};
    XN_CHECK_NEAR(XnGeomCritPlaneDistance(&p, &kPlaneOrigin, &kPlaneNormal), 0.05, 1e-15,
                  "点到 z=0 平面的解析距离（相对量级 1e-15）");

    // ── 解析距离 + 调用方容差 ⇒ 组合结论 ─────────────────────────────────
    XnVec3 pFar = {1.0, 2.0, 0.2};
    const double dNear = XnGeomCritPlaneDistance(&p, &kPlaneOrigin, &kPlaneNormal);
    const double dFar = XnGeomCritPlaneDistance(&pFar, &kPlaneOrigin, &kPlaneNormal);
    XN_CHECK_TRUE(XnGeomCritIsOnSurface(dNear, tol, zeroTol));
    XN_CHECK_FALSE(XnGeomCritIsOnSurface(dFar, tol, zeroTol));
}
