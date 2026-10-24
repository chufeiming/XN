/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Criteria.cpp
 *  模块:   geomprep（L4 几何准备） / geomops（几何运算面 · 判据层）
 *  职责:   L4 几何运算面四条待裁口径（P4/P5/P6/P7）的**可单测机器判据**
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本 TU 只写「判据」，不写「几何」**：四条判据都是**纯函数**，输入只有
 *      点列 / 长度 / 容差 ⇒ **不依赖几何内核（XK）** ⇒ XK 缺席时仍可单测
 *      （D-275 ② 取值原则②「XK-free 优先」）。
 *
 *      **取值来自 D-275（台账 23 篇）**，本 TU 一字不改地实现之：
 *      ① P4 自交 = **析取**（★ 负责人裁定 2026-10-24 订正）：
 *        **支 A**（共线重叠长度占比 `r > ratioMax`，默认 `1e-3`）**OR**
 *        **支 B**（真交叉数 > 0）⇒ 判自交 ⇒ 入口须返回 `XN_MATH_SELF_INTERSECT`
 *        且**不裁剪、不修正**（尖角圆弧处理 = 不做圆弧、如实拒绝）。
 *        ★ **两支互不覆盖，必须并存**：共线重叠**不产生**真交叉（平行 ⇒
 *          判否），真交叉**不产生**正的重叠长度（只交于一点 ⇒ 长度为 0）
 *          ⇒ 只留一支就会**漏检**另一类形态（原单支口径漏检「横向穿过」型自交
 *          ⇒ 放行真自交轮廓 ⇒ 与公共头「自交偏置会**静默产出坏刀路**」冲突）。
 *        ★ **支 B 不设阈值**（真交叉是**拓扑**性质，无量纲）；**支 A 的阈值可配**。
 *      ② P5 环/孔归属 = **嵌套深度**：深度 0 = 外环（`isHole = 0`），
 *        深度 ≥ 1 = 孔（`isHole ≠ 0`）⇒ **不按有向面积符号判、不按面积大小判**；
 *      ③ P6 扫掠体 = **解析胶囊**（每段刀路一个胶囊，半径 = 刀具半径 + 磨损带，
 *        轴 = 该段方向）⇒ **不用网格**；
 *      ④ P7 `ON` 容差 = **调用方传入的 `tol`**（`tol > 0` 用 `tol`；
 *        `tol == 0` 用**零阈**：`dist <= zeroTol`，零阈**可配**、
 *        默认 `1e-9`（mm））⇒ **不与全局生效容差混用**。
 *
 *      ★ **P7 的 `tol == 0` 语义已由负责人订正**（D-275 原取值是「到表面的距离
 *        == 0」的**严格相等**）⇒ 理由：**严格相等会被浮点噪声击穿**
 *        （落在面上但距离是 `1e-15` 的点会被判成「不在面上」）⇒ 违反仓内既有
 *        纪律「**不得**用零容差」（`include/XN/Sim/Time.h` 说明段：「任何『分段
 *        之和 == 整条』的断言**不得**对中间切点用零容差」/「调用方比较时
 *        **不得**用零容差（用 `1e-12` 之类的绝对容差即可）」）⇒ ⇒ 现取
 *        **零阈**口径，零阈与 `src/Sim/Time.cpp` / `src/Sim/SimFacade.h` /
 *        `src/Sim/Material.cpp` 的 `kLenEps = 1.0e-9`（mm）**同族同值**
 *        ⇒ 仓内一致。**零阈可配**（入参 `zeroTol` ＋ 默认函数），不写死。
 *
 *      **反向纪律（本 TU 的硬约束）**：判据函数**只输出判据结论**
 *      （是否自交 / 环孔归属 / 胶囊参数 / `ON` 判定）⇒ **绝不返回 `XN_OK`**
 *      冒充「几何已实现」⇒ 入口接线之前，调用方拿到的永远是**判据结论**，
 *      而不是「几何成功」。
 *
 *      **阈值可配**：P4 的重叠长度占比阈值是**入参**（`ratioMax`），默认值由
 *      `XnGeomCritDefaultSelfIntersectRatio()` 给出（D-275 取 `1e-3`，
 *      **无量纲比值**而非 mm）⇒ 不可写死成不可配置的常量。
 *
 *      **层内实现（不进 ABI 面）**：本 TU 的符号是**层内内部件**，不进公共头、
 *      不进 ABI 快照、不承诺对外 ⇒ 与 `src/Sim/CutKind.h` 同款纪律。
 *      引用方（单测）在本 TU 之外**自行声明原型**（同 `src/GeomPrep/GeomOps.cpp`
 *      的「跨 TU 胶水」写法）⇒ 签名漂移由**编译期 / 链接期**兜住。
 *
 *      **P8 不在本 TU 范围内**（D-275 ③：超差语义属错误码段 ⇒ 进版本批）
 *      ⇒ 本 TU **不实现** P8 判据，也不写死任何新增错误码名。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Core/Status.h、XN/Math/Pos.h、XN/GeomPrep/GeomOps.h
 *  导出:   XnGeomCritDefaultSelfIntersectRatio / XnGeomCritDefaultZeroTol /
 *          XnGeomCritSelfIntersectCode /
 *          XnGeomCritSelfIntersect / XnGeomCritMaxOverlapRatio /
 *          XnGeomCritCountProperCrossings / XnGeomCritRingDepths /
 *          XnGeomCritRingIsHole / XnGeomCritCapsuleCount /
 *          XnGeomCritCapsuleRadius / XnGeomCritCapsuleAxis /
 *          XnGeomCritCapsuleVolume / XnGeomCritSweptVolume /
 *          XnGeomCritIsOnSurface / XnGeomCritPlaneDistance
 *  不变量: ① 判据结论与输入一一对应（同一输入 ⇒ 同一结论，逐位可复现）；
 *          ② 不返回 `XN_OK`（不冒充几何已实现）；③ 不触碰分区 / 句柄 / 实体表；
 *          ④ 无状态 ⇒ 可重入
 *  线程:   无状态纯函数（可重入；不依赖分区绑定）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev3  **P4 判据由单支改为析取**（负责人裁定 2026-10-24）：
 *                    判据 ＝ **支 A**（共线重叠长度占比 `r > ratioMax`）**∨**
 *                    **支 B**（真交叉数 > 0）⇒ 补上原单支口径的**漏检形态**
 *                    （横向穿过型自交 ⇒ `r` 恒 0 ⇒ 被放行）；支 B **不设阈值**
 *                    （拓扑量）；两支**都算完再返回**（不短路）。
 *      2026-10-24  rev2  **P7 的 `tol == 0` 语义按负责人订正改写**：由「严格
 *                    相等」改为「**零阈** `dist <= zeroTol`」（零阈可配，默认
 *                    `1e-9` mm，与仓内 `kLenEps` 同族同值）⇒ 文件头取值说明
 *                    同步改写（说明与实现必须一致）。
 *      2026-10-24  rev1  初版（GC-01 / D-275）：四条待裁口径落成可单测判据
 *                    （P4 重叠长度占比 / P5 嵌套深度 / P6 解析胶囊 /
 *                    P7 调用方入参容差）。
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#include "XN/GeomPrep/GeomOps.h"

#include <math.h>

namespace {

// ── 判据内部常量（**无量纲**；D-275 ② 取值原则①「相对优先」）────────────────

/// 共线判据的**相对**容差：`|sin θ| <= kRelEps` 视为平行，垂距相对容差同值。
/// ⚠️ **不用绝对 mm 阈值**（工件尺度不同 ⇒ 绝对阈值必然要么过松要么过紧）。
constexpr double kRelEps = 1e-9;

/// D-275 取定的 P4 默认阈值（重叠长度占比，无量纲比值）。
constexpr double kDefaultSelfIntersectRatio = 1e-3;

/// P7 的默认**零阈**（mm；`tol == 0` 时用）：与仓内 `kLenEps = 1.0e-9` 同族同值。
/// ⚠️ **可配**（入参 `zeroTol` ＋ 默认函数）⇒ 不写死成不可配置的常量。
constexpr double kDefaultZeroTol = 1e-9;

/// 两点间的欧氏距离（二维）。
double Dist2(const XnVec2& a, const XnVec2& b)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    return sqrt(dx * dx + dy * dy);
}

/// 两线段是否**共线**（平行且同一直线）。
bool Collinear(const XnVec2& a0, const XnVec2& a1, const XnVec2& b0, const XnVec2& b1,
               double la, double lb)
{
    const double adx = a1.x - a0.x;
    const double ady = a1.y - a0.y;
    const double bdx = b1.x - b0.x;
    const double bdy = b1.y - b0.y;
    const double cross = adx * bdy - ady * bdx;
    if (fabs(cross) > kRelEps * la * lb)
        return false;                               // 不平行 ⇒ 不共线
    // 平行：判 b0 到 a 所在直线的垂距（相对长度容差）。
    const double perp = fabs(adx * (b0.y - a0.y) - ady * (b0.x - a0.x)) / la;
    return perp <= kRelEps * (la + lb);
}

/// 两条线段的**重叠长度**（沿 `a` 边度量）。
///
/// 口径（D-275 P4）：只有**共线且投影区间相交**时才有正的重叠长度；
/// **横向穿过（交于一点）**不产生长度 ⇒ 重叠长度为 0（见文件头说明①）。
double OverlapLength(const XnVec2& a0, const XnVec2& a1, const XnVec2& b0, const XnVec2& b1)
{
    const double adx = a1.x - a0.x;
    const double ady = a1.y - a0.y;
    const double bdx = b1.x - b0.x;
    const double bdy = b1.y - b0.y;
    const double la = sqrt(adx * adx + ady * ady);
    const double lb = sqrt(bdx * bdx + bdy * bdy);
    if (!(la > 0.0) || !(lb > 0.0))
        return 0.0;                                 // 退化边：无长度可言
    if (!Collinear(a0, a1, b0, b1, la, lb))
        return 0.0;                                 // 不共线 ⇒ 无重叠
    // 共线：投影到 a 的**主轴**（轴对齐边的结果是精确值，无额外舍入）。
    const bool useX = fabs(adx) >= fabs(ady);
    const double aLo = useX ? ((a0.x < a1.x) ? a0.x : a1.x) : ((a0.y < a1.y) ? a0.y : a1.y);
    const double aHi = useX ? ((a0.x < a1.x) ? a1.x : a0.x) : ((a0.y < a1.y) ? a1.y : a0.y);
    const double bLo = useX ? ((b0.x < b1.x) ? b0.x : b1.x) : ((b0.y < b1.y) ? b0.y : b1.y);
    const double bHi = useX ? ((b0.x < b1.x) ? b1.x : b0.x) : ((b0.y < b1.y) ? b1.y : b0.y);
    const double lo = (aLo > bLo) ? aLo : bLo;
    const double hi = (aHi < bHi) ? aHi : bHi;
    if (!(hi > lo))
        return 0.0;                                 // 仅交于一点（或不相交）⇒ 长度 0
    const double axis = useX ? fabs(adx) : fabs(ady);
    if (!(axis > 0.0))
        return 0.0;
    return (hi - lo) * (la / axis);                  // 投影长度 → 沿边长度
}

/// 两条线段是否**真交叉**（交于两者内部；端点相接不算）。
bool ProperlyCross(const XnVec2& a0, const XnVec2& a1, const XnVec2& b0, const XnVec2& b1)
{
    const double adx = a1.x - a0.x;
    const double ady = a1.y - a0.y;
    const double bdx = b1.x - b0.x;
    const double bdy = b1.y - b0.y;
    const double denom = adx * bdy - ady * bdx;
    const double la = sqrt(adx * adx + ady * ady);
    const double lb = sqrt(bdx * bdx + bdy * bdy);
    if (!(la > 0.0) || !(lb > 0.0))
        return false;
    if (fabs(denom) <= kRelEps * la * lb)
        return false;                               // 平行 / 共线 ⇒ 不是"真交叉"
    const double qpx = b0.x - a0.x;
    const double qpy = b0.y - a0.y;
    const double t = (qpx * bdy - qpy * bdx) / denom;
    const double u = (qpx * ady - qpy * adx) / denom;
    return t > 0.0 && t < 1.0 && u > 0.0 && u < 1.0;
}

/// 轮廓内**真交叉**（横向穿过）的次数（**支 B 的量化量**；内部唯一实现）。
///
/// ★ 相邻边（含首尾闭合的那一对）**天然被排除**：`ProperlyCross` 要求
///   `t > 0 && t < 1 && u > 0 && u < 1` ⇒ 共享端点（含共线相接）不算真交叉
///   ⇒ 简单多边形（本项恒为 0）不会产生假阳性。
int32_t sCountProperCrossings(const XnVec2* pts, int32_t nPt)
{
    if (pts == nullptr || nPt < 3)
        return 0;
    int32_t n = 0;
    for (int32_t i = 0; i < nPt; ++i) {
        const XnVec2& a0 = pts[i];
        const XnVec2& a1 = pts[(i + 1) % nPt];
        for (int32_t j = i + 1; j < nPt; ++j) {
            const XnVec2& b0 = pts[j];
            const XnVec2& b1 = pts[(j + 1) % nPt];
            if (ProperlyCross(a0, a1, b0, b1))
                ++n;
        }
    }
    return n;
}

/// 点是否在**闭合环**内（射线法；与环的取向无关 ⇒ 不依赖有向面积符号）。
bool PointInRing(const XnVec2* pts, int32_t start, int32_t count, const XnVec2& p)
{
    bool inside = false;
    for (int32_t i = 0, j = count - 1; i < count; j = i, ++i) {
        const XnVec2& a = pts[start + i];
        const XnVec2& b = pts[start + j];
        if ((a.y > p.y) != (b.y > p.y)) {
            const double xCross = (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
            if (p.x < xCross)
                inside = !inside;
        }
    }
    return inside;
}

/// 环 `inner` 是否被环 `outer` **包含**（含关系判据，与取向无关）。
bool RingContains(const XnVec2* pts, int32_t outerStart, int32_t outerCount, int32_t innerStart,
                  int32_t innerCount)
{
    if (outerCount < 3 || innerCount < 3)
        return false;                               // 退化环：无内外可言
    // ① 包围盒预筛：内环的包围盒须落在外环包围盒内。
    double oMinX = 0.0, oMaxX = 0.0, oMinY = 0.0, oMaxY = 0.0;
    double iMinX = 0.0, iMaxX = 0.0, iMinY = 0.0, iMaxY = 0.0;
    for (int32_t k = 0; k < outerCount; ++k) {
        const XnVec2& p = pts[outerStart + k];
        oMinX = (k == 0 || p.x < oMinX) ? p.x : oMinX;
        oMaxX = (k == 0 || p.x > oMaxX) ? p.x : oMaxX;
        oMinY = (k == 0 || p.y < oMinY) ? p.y : oMinY;
        oMaxY = (k == 0 || p.y > oMaxY) ? p.y : oMaxY;
    }
    for (int32_t k = 0; k < innerCount; ++k) {
        const XnVec2& p = pts[innerStart + k];
        iMinX = (k == 0 || p.x < iMinX) ? p.x : iMinX;
        iMaxX = (k == 0 || p.x > iMaxX) ? p.x : iMaxX;
        iMinY = (k == 0 || p.y < iMinY) ? p.y : iMinY;
        iMaxY = (k == 0 || p.y > iMaxY) ? p.y : iMaxY;
    }
    if (iMinX < oMinX || iMaxX > oMaxX || iMinY < oMinY || iMaxY > oMaxY)
        return false;
    // ② 真交叉 ⇒ 两环交错 ⇒ 不存在包含关系。
    for (int32_t i = 0; i < innerCount; ++i) {
        const XnVec2& a0 = pts[innerStart + i];
        const XnVec2& a1 = pts[innerStart + ((i + 1) % innerCount)];
        for (int32_t j = 0; j < outerCount; ++j) {
            const XnVec2& b0 = pts[outerStart + j];
            const XnVec2& b1 = pts[outerStart + ((j + 1) % outerCount)];
            if (ProperlyCross(a0, a1, b0, b1))
                return false;
        }
    }
    // ③ 内外判定：内环首点在外环内 ⇒ 内环被包含。
    return PointInRing(pts, outerStart, outerCount, pts[innerStart]);
}

}  // namespace

// ═══════════════════════════════════════════════════════════════════════════
//  P4 · 自交判据（重叠长度占比；D-275 ①）
// ═══════════════════════════════════════════════════════════════════════════

/**
 * @brief P4 默认阈值：重叠长度占比 `1e-3`（**无量纲比值**，非 mm）。[INTERNAL]
 * @return D-275 取定的默认 `ratioMax`。
 * @note 判定用 `r > ratioMax`（**严格大于**）⇒ `r` 恰为 `1e-3` 时**不判自交**。
 */
double XnGeomCritDefaultSelfIntersectRatio(void)
{
    return kDefaultSelfIntersectRatio;
}

/**
 * @brief 判自交时入口**应当返回**的状态码（`XN_MATH_SELF_INTERSECT`）。[INTERNAL]
 * @return 恒为 `XN_MATH_SELF_INTERSECT`。
 * @note ★ 本函数**不返回 `XN_OK`**：它是"判据成立 ⇒ 入口该报什么"的**映射**，
 *       不是"几何已实现"的信号（反向纪律，见文件头）。
 */
XnStatus XnGeomCritSelfIntersectCode(void)
{
    return XN_MATH_SELF_INTERSECT;
}

/**
 * @brief 偏置结果是否**自交**（P4 判据：析取 = 支 A ∨ 支 B）。[INTERNAL]
 * @param[in]  pts      闭合轮廓的点列（**有序**；末点不必与首点重合）。
 * @param[in]  nPt      点数（须 ≥ 3）。
 * @param[in]  ratioMax **支 A** 的重叠长度占比阈值（**无量纲**；须为有限非负）。
 * @return **支 A**（共线重叠占比 `r > ratioMax`）**或** **支 B**（真交叉数 > 0）
 *         ⇒ `true`（⇒ 入口返回 `XN_MATH_SELF_INTERSECT` 且**不裁剪、不修正**）；
 *         否则 `false`。
 * @note **判据口径（★ 负责人裁定：D-275 ① 订正）**：判据是**析取**，两支**互不覆盖**：
 *       ① **支 A**（重叠长度占比）：`r` = 边 `i` 被边 `j` **共线重叠覆盖**的长度占
 *          边 `i` 总长的比例；`∃ (i,j) : r > ratioMax` ⇒ 判自交。
 *       ② **支 B**（真交叉）：轮廓内**真交叉**（两边内点相交）数 > 0 ⇒ 判自交。
 * @note ★ **为什么必须并存**：共线重叠**不产生**真交叉（平行 ⇒ `ProperlyCross` 判否），
 *       真交叉**不产生**正的重叠长度（只交于一点 ⇒ 重叠长度 0）⇒ 只留一支就会
 *       **漏检**另一类形态（原单支口径漏检「横向穿过」型自交 ⇒ 放行真自交轮廓
 *       ⇒ 与公共头「自交偏置会**静默产出坏刀路**」冲突）。
 * @note ★ **支 B 不设阈值**：真交叉是**拓扑**性质（无量纲）⇒ 不引入多余自由度；
 *       **只有支 A 的阈值可配**（`ratioMax`，默认 `1e-3`）。
 * @note ★ **两支都算完再返回**（不短路）⇒ 量化出口与判定口径一致。
 * @note **尖角圆弧处理 = 不做圆弧、如实拒绝**：本函数**只判不修**，
 *       不做任何裁剪或圆角化（尖角导致的自交如实判红）。
 */
bool XnGeomCritSelfIntersect(const XnVec2* pts, int32_t nPt, double ratioMax)
{
    if (pts == nullptr || nPt < 3)
        return false;                               // 不是闭合轮廓 ⇒ 无从判起
    if (!(ratioMax >= 0.0))
        return false;                               // 非法阈值 ⇒ 不判（不静默放宽）
    // ── 支 A：共线重叠长度占比（量化出口 = 最大占比 `best`）─────────────────
    double best = 0.0;
    for (int32_t i = 0; i < nPt; ++i) {
        const XnVec2& a0 = pts[i];
        const XnVec2& a1 = pts[(i + 1) % nPt];
        const double la = Dist2(a0, a1);
        if (!(la > 0.0))
            continue;                               // 退化边：无长度可言
        for (int32_t j = 0; j < nPt; ++j) {
            if (j == i)
                continue;
            const XnVec2& b0 = pts[j];
            const XnVec2& b1 = pts[(j + 1) % nPt];
            const double ov = OverlapLength(a0, a1, b0, b1);
            if (!(ov > 0.0))
                continue;
            const double r = ov / la;
            if (r > best)
                best = r;
        }
    }
    // ── 支 B：真交叉数（量化出口 = 交叉数）★ 与支 A **不短路** ───────────────
    const int32_t crossings = sCountProperCrossings(pts, nPt);
    return (best > ratioMax) || (crossings > 0);
}

/**
 * @brief 实测的**最大重叠长度占比** `r`（P4 判据的量化出口）。[INTERNAL]
 * @param[in]  pts     闭合轮廓的点列（有序）。
 * @param[in]  nPt     点数（须 ≥ 3）。
 * @param[out] edgeA   接收"被覆盖边"下标（无则 `-1`）；可为空。
 * @param[out] edgeB   接收"覆盖边"下标（无则 `-1`）；可为空。
 * @return 实测最大 `r`（无量纲；无重叠时为 0）。
 * @note 供入口做诊断上报与单测做**鉴别力自证**（判据结论之外的量化证据）。
 */
double XnGeomCritMaxOverlapRatio(const XnVec2* pts, int32_t nPt, int32_t* edgeA, int32_t* edgeB)
{
    if (edgeA != nullptr)
        *edgeA = -1;
    if (edgeB != nullptr)
        *edgeB = -1;
    if (pts == nullptr || nPt < 3)
        return 0.0;
    double best = 0.0;
    int32_t bestA = -1;
    int32_t bestB = -1;
    for (int32_t i = 0; i < nPt; ++i) {
        const XnVec2& a0 = pts[i];
        const XnVec2& a1 = pts[(i + 1) % nPt];
        const double la = Dist2(a0, a1);
        if (!(la > 0.0))
            continue;
        for (int32_t j = 0; j < nPt; ++j) {
            if (j == i)
                continue;
            const XnVec2& b0 = pts[j];
            const XnVec2& b1 = pts[(j + 1) % nPt];
            const double ov = OverlapLength(a0, a1, b0, b1);
            if (!(ov > 0.0))
                continue;
            const double r = ov / la;
            if (r > best) {
                best = r;
                bestA = i;
                bestB = j;
            }
        }
    }
    if (edgeA != nullptr)
        *edgeA = bestA;
    if (edgeB != nullptr)
        *edgeB = bestB;
    return best;
}

/**
 * @brief 轮廓内**真交叉**（横向穿过）的次数（**支 B 的量化出口**）。[INTERNAL]
 * @param[in] pts 闭合轮廓的点列（有序）。
 * @param[in] nPt 点数（须 ≥ 3）。
 * @return 真交叉的边对数（简单多边形恒为 0）。
 * @note ★ **本量参与自交判据的支 B**：`> 0` ⇒ 判自交（拓扑量 ⇒ **不设阈值**）。
 * @note ★ **相邻边不会误判**：真交叉要求两边的**内点**相交
 *       （`t > 0 && t < 1 && u > 0 && u < 1`）⇒ 共享端点的相邻边（含首尾闭合的
 *       那一对、含**共线相接**）天然被排除 ⇒ 简单多边形本项恒为 0。
 */
int32_t XnGeomCritCountProperCrossings(const XnVec2* pts, int32_t nPt)
{
    return sCountProperCrossings(pts, nPt);
}

// ═══════════════════════════════════════════════════════════════════════════
//  P5 · 环/孔归属判据（嵌套深度；D-275 ②）
// ═══════════════════════════════════════════════════════════════════════════

/**
 * @brief 环集合的**嵌套深度**（P5 判据的量化出口）。[INTERNAL]
 * @param[in]  pts       全部环的**拼接**点列（各环点列首尾相接）。
 * @param[in]  ringStart 第 `i` 环在 `pts` 中的起点（元素数 = `nRing`）。
 * @param[in]  ringCount 第 `i` 环的点数（元素数 = `nRing`）。
 * @param[in]  nRing     环数（须 ≥ 0）。
 * @param[out] depthOut  接收各环深度（元素数 = `nRing`）。
 * @return 成功返回 `nRing`；入参非法返回 `-1` 且**不改写** `depthOut`。
 * @note **深度定义**：`depth_i` = **包含**环 `i` 的其它环的个数 ⇒ 深度 0 = 外环，
 *       深度 ≥ 1 = 孔（D-275 ②）。
 * @note **不按有向面积符号判、不按面积大小判**：判据只用**包含关系**。
 */
int32_t XnGeomCritRingDepths(const XnVec2* pts, const int32_t* ringStart, const int32_t* ringCount,
                              int32_t nRing, int32_t* depthOut)
{
    if (nRing < 0 || pts == nullptr || ringStart == nullptr || ringCount == nullptr ||
        depthOut == nullptr)
        return -1;
    for (int32_t i = 0; i < nRing; ++i) {
        int32_t depth = 0;
        for (int32_t j = 0; j < nRing; ++j) {
            if (j == i)
                continue;
            if (RingContains(pts, ringStart[j], ringCount[j], ringStart[i], ringCount[i]))
                ++depth;
        }
        depthOut[i] = depth;
    }
    return nRing;
}

/**
 * @brief 由**嵌套深度**得环的孔标记（P5 判据的落地形式）。[INTERNAL]
 * @param[in] depth 嵌套深度（≥ 0）。
 * @return 深度 0 ⇒ `0`（外环，`isHole = 0`）；深度 ≥ 1 ⇒ `1`（孔，`isHole ≠ 0`）。
 * @note 深度为负（非法）⇒ 返回 `0`（外环）：不把非法输入猜成孔。
 */
int32_t XnGeomCritRingIsHole(int32_t depth)
{
    if (depth < 0)
        return 0;
    return (depth >= 1) ? 1 : 0;
}

// ═══════════════════════════════════════════════════════════════════════════
//  P6 · 扫掠体判据（解析胶囊；D-275 ③）
// ═══════════════════════════════════════════════════════════════════════════

/**
 * @brief 扫掠体的**胶囊个数**（每段刀路一个胶囊）。[INTERNAL]
 * @param[in] nPath 刀路点数。
 * @return 点数 ≥ 2 ⇒ 段数（`nPath - 1`）；点数 = 1 ⇒ `1`（退化胶囊 = 球）；
 *         点数 ≤ 0 ⇒ `0`。
 * @note **连续重复点被折叠** ⇒ 胶囊数按**折叠后**的段数计（零长段不产生胶囊）。
 */
int32_t XnGeomCritCapsuleCount(int32_t nPath)
{
    if (nPath <= 0)
        return 0;
    if (nPath == 1)
        return 1;
    return nPath - 1;
}

/**
 * @brief 胶囊半径 = **刀具半径 + 磨损带**。 [INTERNAL]
 * @param[in] toolR    刀具半径（mm；须为有限正数）。
 * @param[in] wearBand 磨损带（mm；须为有限非负）。
 * @return 胶囊半径（mm）；入参非法返回 `0.0`。
 */
double XnGeomCritCapsuleRadius(double toolR, double wearBand)
{
    if (!(toolR > 0.0) || !(wearBand >= 0.0))
        return 0.0;
    return toolR + wearBand;
}

/**
 * @brief 第 `idx` 个胶囊的**轴**（该段方向）与长度。[INTERNAL]
 * @param[in]  path   刀路点列（零件系，mm）。
 * @param[in]  nPath  点数（须 ≥ 2）。
 * @param[in]  idx    胶囊下标（0 起）。
 * @param[out] axisOut 接收单位轴向量；可为空。
 * @param[out] lenOut  接收该段长度（mm）；可为空。
 * @return 存在该胶囊 ⇒ `true`；否则 `false`。
 * @note 轴 = 该段方向（**单位向量**）；零长段 ⇒ 轴为全零、长度为 0。
 */
bool XnGeomCritCapsuleAxis(const XnVec3* path, int32_t nPath, int32_t idx, XnVec3* axisOut,
                           double* lenOut)
{
    if (axisOut != nullptr) {
        axisOut->x = 0.0;
        axisOut->y = 0.0;
        axisOut->z = 0.0;
    }
    if (lenOut != nullptr)
        *lenOut = 0.0;
    if (path == nullptr || nPath < 2 || idx < 0)
        return false;
    XnVec3 prev = path[0];
    int32_t seg = 0;
    for (int32_t k = 1; k < nPath; ++k) {
        if (path[k].x == prev.x && path[k].y == prev.y && path[k].z == prev.z)
            continue;                               // 与上一个保留点重合 ⇒ 折叠
        if (seg == idx) {
            const double dx = path[k].x - prev.x;
            const double dy = path[k].y - prev.y;
            const double dz = path[k].z - prev.z;
            const double len = sqrt(dx * dx + dy * dy + dz * dz);
            if (lenOut != nullptr)
                *lenOut = len;
            if (axisOut != nullptr && len > 0.0) {
                axisOut->x = dx / len;
                axisOut->y = dy / len;
                axisOut->z = dz / len;
            }
            return true;
        }
        ++seg;
        prev = path[k];
    }
    return false;
}

/**
 * @brief 单个胶囊的**解析体积**（端点球 ∪ 圆柱体）。[INTERNAL]
 * @param[in] radius 胶囊半径（mm；须为有限正数）。
 * @param[in] segLen 圆柱段长度（mm；须为有限非负）。
 * @return `π r² L + (4/3) π r³`（mm³）；入参非法返回 `0.0`。
 * @note **解析**口径 ⇒ 无网格分辨率误差（与扫掠体积判据同族）。
 */
double XnGeomCritCapsuleVolume(double radius, double segLen)
{
    if (!(radius > 0.0) || !(segLen >= 0.0))
        return 0.0;
    const double r3 = radius * radius * radius;
    return 3.14159265358979323846 * radius * radius * segLen +
           (4.0 / 3.0) * 3.14159265358979323846 * r3;
}

/**
 * @brief 刀路扫掠体的**解析体积**（胶囊链的并；**不用网格**）。[INTERNAL]
 * @param[in] path     刀路点列（零件系，mm）。
 * @param[in] nPath    点数（须 ≥ 0）。
 * @param[in] toolR    刀具半径（mm；须为有限正数）。
 * @param[in] wearBand 磨损带（mm；须为有限非负）。
 * @return 扫掠体体积（mm³）；入参非法返回 `0.0`。
 * @note **口径**：半径 = `toolR + wearBand`；体积 = `π r² Σ L_i` ＋ 每个关节
 *       一个整球 `(4/3) π r³`（连续重复点折叠 ⇒ 关节按**不同位置**计）。
 * @note **解析** ⇒ 与网格体积不同（网格体积还须定义"体素计数口径"）。
 */
double XnGeomCritSweptVolume(const XnVec3* path, int32_t nPath, double toolR, double wearBand)
{
    if (path == nullptr || nPath <= 0)
        return 0.0;
    const double radius = XnGeomCritCapsuleRadius(toolR, wearBand);
    if (!(radius > 0.0))
        return 0.0;
    // 折叠连续重复点 ⇒ 得到 m 个不同位置。
    int32_t m = 1;
    double sumLen = 0.0;
    XnVec3 prev = path[0];
    for (int32_t k = 1; k < nPath; ++k) {
        if (path[k].x == prev.x && path[k].y == prev.y && path[k].z == prev.z)
            continue;
        const double dx = path[k].x - prev.x;
        const double dy = path[k].y - prev.y;
        const double dz = path[k].z - prev.z;
        sumLen += sqrt(dx * dx + dy * dy + dz * dz);
        prev = path[k];
        ++m;
    }
    const double pi = 3.14159265358979323846;
    const double r3 = radius * radius * radius;
    if (m == 1)
        return (4.0 / 3.0) * pi * r3;                // 单点刀路 ⇒ 一个整球
    return pi * radius * radius * sumLen + (4.0 / 3.0) * pi * r3 * (m - 1);
}

// ═══════════════════════════════════════════════════════════════════════════
//  P7 · `ON` 容差判据（调用方入参；D-275 ④）
// ═══════════════════════════════════════════════════════════════════════════

/**
 * @brief P7 的默认**零阈**（mm）：`tol == 0` 时点判 `ON` 的距离上界。[INTERNAL]
 * @return 默认零阈 `1e-9`（mm；与仓内 `kLenEps` 同族同值）。
 * @note **可配**：`ON` 判据函数的 `zeroTol` 入参可逐次覆盖本默认值。
 */
double XnGeomCritDefaultZeroTol(void)
{
    return kDefaultZeroTol;
}

/**
 * @brief 点是否**落在面上**（`ON`；容差取**调用方入参**）。[INTERNAL]
 * @param[in] dist    点到表面的距离（mm）。
 * @param[in] tol     调用方传入的容差（mm；须为有限非负）。
 * @param[in] zeroTol **零阈**（mm；`tol == 0` 时用；须为有限非负）。
 * @return `tol > 0` ⇒ `dist <= tol`；`tol == 0` ⇒ `dist <= zeroTol`。
 * @note ★ **`tol == 0` 不是「严格相等」**（**已订正**的取值）：严格相等会被
 *       浮点噪声击穿（落在面上而距离是 `1e-15` 的点会被判成「不在面上」）
 *       ⇒ 违反仓内既有纪律「**不得**用零容差」（`include/XN/Sim/Time.h`
 *       说明段）⇒ 现取**零阈**口径，零阈与 `src/Sim/Time.cpp` /
 *       `src/Sim/SimFacade.h` / `src/Sim/Material.cpp` 的
 *       `kLenEps = 1.0e-9`（mm）**同族同值**，且**可配**。
 * @note ★ **不与仓内其它容差口径混用**（不与全局生效容差取大）⇒ 同一入口在
 *       不同全局容差下给出**同一个**分类结果（可复现，D-275 ④）。
 * @note 非法容差（负 / 非有限，含零阈）⇒ 一律**不判 `ON`**（不静默放宽）。
 */
bool XnGeomCritIsOnSurface(double dist, double tol, double zeroTol)
{
    if (!(tol >= 0.0))
        return false;                               // 非法容差 ⇒ 不判 ON
    if (!(zeroTol >= 0.0))
        return false;                               // 非法零阈 ⇒ 不判 ON
    if (tol == 0.0)
        return (dist <= zeroTol);                  // 零阈：点须**落在零阈带内**
    return (dist <= tol);
}

/**
 * @brief 点到**平面**的解析距离（`ON` 判据的距离来源之一）。[INTERNAL]
 * @param[in] p           点（零件系，mm）。
 * @param[in] planeOrigin 平面上的参考点（mm）。
 * @param[in] planeNormal 平面法向（**不要求单位长**）。
 * @return 点到平面的距离（mm）；入参非法（法向退化）返回 `0.0`。
 * @note **解析**口径 ⇒ 不依赖几何内核 ⇒ XK 缺席时判据仍可测。
 */
double XnGeomCritPlaneDistance(const XnVec3* p, const XnVec3* planeOrigin,
                               const XnVec3* planeNormal)
{
    if (p == nullptr || planeOrigin == nullptr || planeNormal == nullptr)
        return 0.0;
    const double nx = planeNormal->x;
    const double ny = planeNormal->y;
    const double nz = planeNormal->z;
    const double nlen = sqrt(nx * nx + ny * ny + nz * nz);
    if (!(nlen > 0.0))
        return 0.0;                                 // 法向退化
    const double dx = p->x - planeOrigin->x;
    const double dy = p->y - planeOrigin->y;
    const double dz = p->z - planeOrigin->z;
    const double signedDist = (dx * nx + dy * ny + dz * nz) / nlen;
    return fabs(signedDist);
}
