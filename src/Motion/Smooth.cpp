/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Smooth.cpp
 *  模块:   motion（L7 运动合成） / smooth（刀路光顺）
 *  职责:   位置域与刀轴域**分离**光顺的实现：角点松弛、morph 链插入与短段合并
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层最重要的决定是位置与刀轴分开光顺**（《08 篇》§4.3）。这不是代码
 *      组织上的偏好，而是四条物理理由的合力：① 量纲不同（毫米位置 vs 方向）；
 *      ② 约束来源不同（表面质量 vs 机床平稳性）；③ 耦合方向不对称（改 axis
 *      不改 pt，改 pt 不影响 axis 的合法性）；④ 物理意义相反（球面曲率峰处
 *      位置要**加密**而刀轴要**减速转**）。
 *      ⇒ 契约上的落实是**结构性的**：`XnSmooth_Positions` 只读 `opts->pos`、
 *      `XnSmooth_Axes` 只读 `opts->axis`，两个入口各改一个量，**没有任何入口
 *      能同时改写两者**——所谓"联合滤波"在本契约下无法表达。
 *
 *      **禁止的写法**（《08 篇》§4.2）：① 分量线性插值再归一化；② 对
 *      `(pt, axis)` 用同一个低通滤波器；③ 按"到邻居的平均"做加权滑动平均。
 *      刀轴插值只允许 **Slerp**（本文件的 sSlerp），位置改写只允许**沿角平分
 *      线的单调松弛**（本文件的 sRelaxCorner）。
 *
 *      **确定性（P6）**：位置光顺是单趟前向扫描；刀轴光顺的插入步数由转角与
 *      步长唯一确定（n = ceil(θ / morphStepDeg)），不存在遍历序依赖；短段合并
 *      **删除后不回溯**（《08 篇》§5.1）。浮点运算顺序固定，禁 FMA 重排。
 *
 *      **失败语义**：本层只读输入流、只写输出流，从不改写输入流。失败时返回
 *      非 `XN_OK` 状态并通过可空的 `XnSmoothFault` 出参给出分类；输出流可能已
 *      含部分 Move，调用方按引擎的 Arena 整体回滚纪律丢弃该流。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **"角点松弛"的判据自相矛盾**：`Smooth.h` 既说「转角超过 `maxTurnDeg`
 *         的拐角」**不得光顺**，又说「移动量 δ 取'使转角首次降到 `maxTurnDeg`'
 *         的值」——后者只在转角**大于**阈值时才有非零解，而那正是前者禁止处理的
 *         点。两条并存 ⇒ 该入口要么恒为空操作、要么越权改写拐角。本实现取
 *         **"软弯松弛"口径**：只处理转角 ≤ `maxTurnDeg` 的**软弯**，沿角平分线
 *         朝弦侧单调移动，移动量 ≤ `min(relaxFactor, 1)·tolChord`；转角超过
 *         阈值的**真拐角原样保留**（归 `Corner.h` 的圆角过渡管）。该口径同时
 *         满足"偏差恒 ≤ tolChord"这条**硬**约束与"不越权改写拐角"的禁令。
 *         待裁：二选一——或删掉排除清单里的"拐角"一项，或删掉松弛句的
 *         "降到 maxTurnDeg"字样，二者必须留一个。
 *      ② **进退刀段邻接点的归属**：`Smooth.h` 的排除清单写「进退刀段的点」
 *         不得光顺，但未说明**与进退刀段相邻的切削点**算不算。本实现按
 *         "进退刀的形状是刻意构造出来的"取**算**（相邻即不松弛），宁可少改
 *         不可改坏进刀形状。
 *      ③ **钉住点在刀轴域的作用**：钉住的是"该点的 axis 不得被改写"。插入
 *         morph **不改写**两端点的 axis（两端逐位保留），故严格说钉住并不阻止
 *         插入；但 morph 链正是"跨过该点做姿态过渡"，与钉住的意图相悖。本实现
 *         取**保守口径**：任一端点被 `XN_SMOOTH_SCOPE_AXIS` 钉住即不插入。
 *      ④ **相邻点重合不判失败**：`Smooth.h` 把"相邻点重合或方向退化"列为
 *         `XN_SMOOTH_FAULT_TURN`，但未说明是"跳过该点"还是"整条流失败"。本
 *         实现取**跳过**（该点逐位保留、不报错）：重复点在真实刀路中常见
 *         （曲面离散残差），整条流失败会让本层在常见输入上不可用；跳过不改
 *         几何，故不违反"不自动修正运动"。若裁定方要求硬失败，改动点集中在
 *         sCanSmoothPos 与 sMergeDeviation 两处。
 *      ⑤ **收缩预算的"写出需求数"无处落地**：工程纪律要求 `XN_OVERFLOW`
 *         必须写出需求数，但本层的产出型入口没有任何承载"需求条数"的出参
 *         （`fault` 是分类枚举）。本实现只能以状态码 + `XN_SMOOTH_FAULT_BUDGET`
 *         表达预算超限；待裁：在 `XnSmoothOpts` 末尾追加出参，或明确该纪律
 *         只适用于计数型入口。
 *      ⑥ **第三类浮点入参（结构体指针承载）**（D-94）：现象与依据 → 处置 → 待裁
 *         的**四段全文**落在 `sSmoothFieldsFinite` 的函数头注释里。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、motion/toolpath、motion/smooth
 *  导出:   XnSmooth_Default / _Positions / _Axes / _MergeShort
 *  不变量: 位置入口不改写 `axis`、刀轴入口不改写 `pt`；被钉住的点其对应量
 *          逐位不变；产出 Move 的 `jointValid` 恒为 0；产出流与输入流等长
 *          （位置入口）或仅多出 morph 链（刀轴入口）
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev4  **W189（D-a）：`XnSmooth_MergeShort` 恒丢输入的**首条** Move**
 *                     ——契约（`Smooth.h` 的「删除判据」）明写本入口**只删中间点**
 *                     ⇒ 首条 Move 永远不是中间点 ⇒ 它必须出现在产出里；修前首条只被
 *                     赋给 `kept` 却**从未 push** ⇒ **每次调用恒丢第 1 条**（1 条
 *                     输入 ⇒ 产出 **0** 条）。处置：**只补首条的写出**
 *                     （`XnToolpath_Push`，失败时流长不变 ⇒ `out` 不含半条/多余条）；
 *                     删除判据 / 单趟前向扫描 / 删除后不回溯 / P6 / "不改任何点坐标"
 *                     **一律不动**；公共头**一字未改**（**零 ABI**）
 *      2026-10-20  rev3  **清掉「读枚举判越界」UB（IR 载荷侧）**：本文件读 `XnMove`
 *                     的枚举字段（`kind` / `link`）一律改**按位取值**（`sEnumRaw`）
 *                     + **按整数值**判；按值枚举形参（`sIsArcKind` / `sIsLeadKind` /
 *                     `sIsHoldKind` / `sIsCutting`）改取 `const XnMoveKind&` ⇒ 调用点
 *                     不再触发 lvalue-to-rvalue 转换。**判据与错误码一字不动**。
 *      2026-10-20  rev2  W56：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）
 *      2026-10-19  rev1  初版（L7 运动合成实现组：位置/刀轴分离光顺与短段合并）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Motion/Smooth.h"

#include <math.h>
#include <string.h>

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 常量 ──────────────────────────────────────────────────────────────────
constexpr double kPi      = 3.14159265358979323846;  ///< 圆周率
constexpr double kDegPerRad = 57.29577951308232087680;  ///< 弧度转度
constexpr double kTinyEps = 1e-12;  ///< 方向退化判据
constexpr double kFeedFloor = 1e-6;  ///< 切削进给的下限（IR 不变量要求 feed > 0）

// ── kind 判别 ────────────────────────────────────────────────────────────
/// 圆弧类 kind（`XN_MOVE_ARC` 到 `XN_MOVE_TROCHOID` 的连续区间）
bool sIsArcKind(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k == XN_MOVE_ARC || k == XN_MOVE_HELIX || k == XN_MOVE_TROCHOID;
}

/// 进退刀段 kind
bool sIsLeadKind(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k == XN_MOVE_LEAD_IN || k == XN_MOVE_LEAD_OUT;
}

/// 快移/停留类 kind（期间刀轴必须保持不变，《08 篇》§2.2 R5）
bool sIsHoldKind(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k == XN_MOVE_RAPID || k == XN_MOVE_DWELL;
}

/// 参与切削的 kind（`nCut` 口径）
bool sIsCutting(const XnMoveKind& kind)
{
    return !sIsHoldKind(kind);
}

// ── 向量工具 ──────────────────────────────────────────────────────────────
/// 三维向量长度
double sLen(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

/// 两点距离
double sDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 叉积
XnVec3 sCross(const XnVec3& a, const XnVec3& b)
{
    XnVec3 r = {a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x};
    return r;
}

/// 单位化（长度过小 ⇒ 置零并返回 false）
bool sUnit(const XnVec3& v, XnVec3* out)
{
    const double l = sLen(v);
    if (!(l > kTinyEps)) {
        out->x = 0.0;
        out->y = 0.0;
        out->z = 0.0;
        return false;
    }
    out->x = v.x / l;
    out->y = v.y / l;
    out->z = v.z / l;
    return true;
}

/// 两个向量的夹角（度）：atan2(|a×b|, a·b)，**不用 acos**（后者近 0 时病态）
double sAngleDeg(const XnVec3& a, const XnVec3& b)
{
    const XnVec3 c = sCross(a, b);
    const double crossLen = sLen(c);
    const double dot = a.x * b.x + a.y * b.y + a.z * b.z;
    return atan2(crossLen, dot) * kDegPerRad;
}

/// 单位球面插值（Slerp）：sin((1-t)Ω)/sinΩ·V0 + sin(tΩ)/sinΩ·V1
///
/// @param[out] out 插值结果（单位向量；调用方不得假设输入已是单位向量）
///
/// @note **反平行的退化**（Ω = π）：Slerp 在该点不唯一（任一大圆皆可）。
///       本实现取**确定性**的大圆：过 V0 且垂直于"与 V0 最不平行的坐标轴"
///       的大圆——同样的输入必得同样的输出（P6）。
void sSlerp(const XnVec3& v0, const XnVec3& v1, double t, XnVec3* out)
{
    const double dot = v0.x * v1.x + v0.y * v1.y + v0.z * v1.z;
    if (dot > 1.0 - kTinyEps) {
        // 近乎同向：Slerp 退化为恒等（无插值可言）
        *out = v0;
        return;
    }
    if (dot < -1.0 + kTinyEps) {
        // 反平行：取确定性大圆（见 @note）
        XnVec3 helper = {0.0, 0.0, 1.0};
        const double ax = fabs(v0.x);
        const double ay = fabs(v0.y);
        const double az = fabs(v0.z);
        if (ax <= ay && ax <= az) {
            helper.x = 1.0;
        } else if (ay <= az) {
            helper.y = 1.0;
        } else {
            helper.z = 1.0;
        }
        XnVec3 u = {0.0, 0.0, 0.0};
        (void)sUnit(sCross(v0, helper), &u);
        const double ang = kPi * t;
        out->x = cos(ang) * v0.x + sin(ang) * u.x;
        out->y = cos(ang) * v0.y + sin(ang) * u.y;
        out->z = cos(ang) * v0.z + sin(ang) * u.z;
        (void)sUnit(*out, out);
        return;
    }
    const double omega = acos(dot);
    const double so = sin(omega);
    const double w0 = sin((1.0 - t) * omega) / so;
    const double w1 = sin(t * omega) / so;
    out->x = w0 * v0.x + w1 * v1.x;
    out->y = w0 * v0.y + w1 * v1.y;
    out->z = w0 * v0.z + w1 * v1.z;
    (void)sUnit(*out, out);
}

// ── 流访问助手 ────────────────────────────────────────────────────────────
/// 取第 i 条 Move（失败即 false）
bool sGet(const XnToolpath* tp, int32_t i, XnMove* out)
{
    const XnMove* mv = nullptr;
    if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
        return false;
    }
    *out = *mv;
    return true;
}

/// 该点是否为所在切块的首点（切块由 `XN_LINK_CUT` 标记划分）
bool sIsBlockFirst(const XnMove& mv, bool seenMarkerBefore)
{
    return (sEnumRaw(mv.link) == XN_LINK_CUT) || !seenMarkerBefore;  // **按位取值**
}

/// 该点是否为所在切块的末点（下一个 Move 带切块标记 ⇒ 本点是末点）
bool sIsBlockLast(const XnMove& next, bool isLastMove)
{
    return isLastMove || (sEnumRaw(next.link) == XN_LINK_CUT);         // **按位取值**
}

/// 该点是否被钉住（`scope` 含 `XN_SMOOTH_SCOPE_POS`）
bool sPinnedPos(const XnSmoothOpts* opts, int32_t index)
{
    for (int32_t i = 0; i < opts->nPins; ++i) {
        const XnSmoothPin& pin = opts->pins[i];
        if (pin.index == index && (pin.scope & XN_SMOOTH_SCOPE_POS) != 0) {
            return true;
        }
    }
    return false;
}

/// 该点是否被钉住（`scope` 含 `XN_SMOOTH_SCOPE_AXIS`）
bool sPinnedAxis(const XnSmoothOpts* opts, int32_t index)
{
    for (int32_t i = 0; i < opts->nPins; ++i) {
        const XnSmoothPin& pin = opts->pins[i];
        if (pin.index == index && (pin.scope & XN_SMOOTH_SCOPE_AXIS) != 0) {
            return true;
        }
    }
    return false;
}

/// 判定光顺选项**被本入口读取**的浮点字段是否有限（**第三类浮点入参**，D-94）
///
/// @param[in] o     光顺选项
/// @param[in] pos   非 0 = 校验位置域字段（`pos` 子结构体）；0 = 校验刀轴域字段
/// @param[in] all   非 0 = 两域都校验（供"读全域"的入口用）
///
/// @note 入参本身是**结构体指针** ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名
///       枚举**必然漏掉**这一类（D-94 的审计方法论补一条）。本层**按入口实际
///       读取的子集**校验（位置入口不读刀轴域、刀轴入口不读位置域）——两套参数
///       契约明写"互不引用"，跨域校验就是**过度校验**。
///
/// @note **契约缺口 ⑥（第三类浮点入参，D-94）——四段全文**：
///       **现象**——`XnSmoothOpts` 的 `maxGrowFactor` 与两个子结构体的
///       `tolChord` / `maxTurnDeg` / `relaxFactor` / `maxStepDeg` /
///       `morphStepDeg` **全部**无有限性校验：`maxTurnDeg` 非有限时
///       `turnDeg > maxTurnDeg` **恒为 false** ⇒ 拐角**永不被识别** ⇒ 拐角被
///       当作软弯**改写**（材料集合被改变）；`relaxFactor` 非有限时被
///       `!(relaxFactor > 0.0)` 判成"不松弛" ⇒ **静默降级**；`maxStepDeg` /
///       `morphStepDeg` 的 `±Inf` 让 morph 链的条数与步长退化为无意义的界；
///       `maxGrowFactor` 非有限时预算上限退化为 `NaN`（恒判超限）或 `+Inf`
///       （恒判不超限）⇒ **预算判据静默失效**。
///       **依据**——《23 篇》**D-94**（按入口签名枚举 ⇒ 必然漏掉这一类）、
///       **D-88**（"探针优先于读码"；`NaN` 让比较判据恒为 false）。
///       **处置**——逐字段 `isfinite` 校验，置于**任何落笔之前**（失败时输出流
///       仍为空流、调用方原值未改写；`fault` 按契约"总是写入"）；**不自动修正**：
///       不夹值、不换缺省、不静默忽略。既有守卫（`tolChord > 0`、
///       `maxStepDeg > 0` / `morphStepDeg > 0`）的判据与错误码**原样保留**。
///       **待裁**——全树同类入口由门禁 `tools/structfloat.py` 驱动清零（台账
///       `tools/structfloat-audit.txt`）。
bool sSmoothFieldsFinite(const XnSmoothOpts* o, bool pos, bool all)
{
    if (!isfinite(o->maxGrowFactor)) {
        return false;
    }
    if (pos || all) {
        if (!isfinite(o->pos.tolChord) || !isfinite(o->pos.maxTurnDeg) ||
            !isfinite(o->pos.relaxFactor)) {
            return false;
        }
    }
    if (!pos || all) {
        if (!isfinite(o->axis.maxStepDeg) || !isfinite(o->axis.morphStepDeg)) {
            return false;
        }
    }
    return true;
}

/// 公共入参校验（三个产出型入口共用）
///
/// @param[out] fault 失败分类（可空）
///
/// @note 失败时**不改写**出参（除 `fault` —— 契约明写"总是写入它"）。
XnStatus sValidateCommon(const XnSmoothOpts* opts, const XnToolpath* in,
                          XnToolpath* out, XnSmoothFault* fault)
{
    if (opts == nullptr || in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnSmoothOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    if (opts->pos.structSize != static_cast<int32_t>(sizeof(XnSmoothPosOpts)) ||
        opts->axis.structSize != static_cast<int32_t>(sizeof(XnSmoothAxisOpts))) {
        return XN_BAD_PARAM;
    }
    if (out == in) {
        return XN_BAD_PARAM;                        // 输出流不得与输入流同一指针
    }
    if (XnToolpath_Count(out) != 0) {
        return XN_BAD_PARAM;                        // 输出流必须为空流
    }
    if (opts->nPins < 0 || (opts->nPins > 0 && opts->pins == nullptr)) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(in);
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(in, i, &mv) != XN_OK || mv == nullptr) {
            return XN_BAD_PARAM;
        }
        if (mv->jointValid != 0) {
            return XN_BAD_PARAM;                    // L6/L7 一律写 jointValid = 0
        }
    }
    for (int32_t i = 0; i < opts->nPins; ++i) {
        const XnSmoothPin& pin = opts->pins[i];
        if (pin.index < 0 || pin.index >= n || pin.scope <= 0 ||
            pin.scope > static_cast<int32_t>(XN_SMOOTH_SCOPE_ALL)) {
            if (fault != nullptr) {
                *fault = XN_SMOOTH_FAULT_PIN;
            }
            return XN_MOTION_SMOOTH_DEGENERATE;
        }
    }
    return XN_OK;
}

/// 产出膨胀预算校验（超预算 ⇒ XN_OVERFLOW；见文件头缺口 ⑤）
bool sWithinBudget(const XnSmoothOpts* opts, int32_t inCount, int32_t outCount)
{
    if (opts->maxGrowFactor <= 0.0) {
        return true;                                // <= 0 表示不限
    }
    const double limit = static_cast<double>(inCount) * opts->maxGrowFactor;
    return static_cast<double>(outCount) <= limit;
}

/// 角点松弛：把点沿角平分线朝弦侧单调移动（见文件头缺口 ①）
///
/// @param[in]  a 前点
/// @param[in]  b 待松弛点（就地改写）
/// @param[in]  c 后点
/// @param[in]  tolChord  弦高公差（偏差硬上限）
/// @param[in]  relaxFactor 松弛比例（× tolChord；<= 0 表示不松弛）
///
/// @return true = 该点被改写；false = 原样保留（几何不满足松弛前提）
///
/// @note 沿角平分线的**单调**移动使转角单调不增 ⇒ 结果逐位可复现（P6）。
bool sRelaxCorner(const XnVec3& a, XnVec3* b, const XnVec3& c,
                   double tolChord, double relaxFactor)
{
    if (!(tolChord > 0.0) || !(relaxFactor > 0.0)) {
        return false;                               // 不做松弛（只做限幅）
    }
    XnVec3 u1 = {0.0, 0.0, 0.0};
    XnVec3 u2 = {0.0, 0.0, 0.0};
    if (!sUnit(XnVec3{a.x - b->x, a.y - b->y, a.z - b->z}, &u1)) {
        return false;                               // 与前点重合 ⇒ 跳过（不报错）
    }
    if (!sUnit(XnVec3{c.x - b->x, c.y - b->y, c.z - b->z}, &u2)) {
        return false;                               // 与后点重合 ⇒ 跳过（不报错）
    }
    XnVec3 bis = {u1.x + u2.x, u1.y + u2.y, u1.z + u2.z};
    XnVec3 w = {0.0, 0.0, 0.0};
    if (!sUnit(bis, &w)) {
        return false;                               // 三点共线（直段）⇒ 无可松弛
    }
    // 点到弦 AC 的距离：移动量不得越过弦（越过即改写了折线的形状）
    const XnVec3 ac = {c.x - a.x, c.y - a.y, c.z - a.z};
    const double acLen = sLen(ac);
    if (!(acLen > kTinyEps)) {
        return false;                               // 与前后点共点 ⇒ 跳过
    }
    const XnVec3 ab = {b->x - a.x, b->y - a.y, b->z - a.z};
    const double h = sLen(sCross(ab, ac)) / acLen;
    // 偏差硬上限：恒 ≤ tolChord（relaxFactor 只在 <= 1 时收紧）
    const double factor = (relaxFactor < 1.0) ? relaxFactor : 1.0;
    double delta = factor * tolChord;
    if (delta > h) {
        delta = h;
    }
    if (!(delta > 0.0)) {
        return false;
    }
    b->x += delta * w.x;
    b->y += delta * w.y;
    b->z += delta * w.z;
    return true;
}

}  // namespace

// ── 填入光顺选项的默认值 ─────────────────────────────────────────────────
extern "C" XnStatus XnSmooth_Default(XnSmoothOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    XnSmoothOpts o = {};
    o.structSize       = static_cast<int32_t>(sizeof(XnSmoothOpts));
    o.pad0             = 0;
    o.pos.structSize   = static_cast<int32_t>(sizeof(XnSmoothPosOpts));
    o.pos.pad0         = 0;
    o.pos.tolChord     = 0.01;                     // 弦高公差 0.01 mm
    o.pos.maxTurnDeg   = 30.0;                     // 可光顺最大转角 30°
    o.pos.relaxFactor  = 1.0;                      // 角点松弛比例 1.0
    o.axis.structSize  = static_cast<int32_t>(sizeof(XnSmoothAxisOpts));
    o.axis.pad0        = 0;
    o.axis.maxStepDeg  = 1.5;                      // 刀轴最大步长 1.5°
    o.axis.morphStepDeg = 1.0;                     // morph 单步 1.0°
    o.axis.maxMorphPerSite = 64;                   // 单处 morph 上限 64 条
    o.axis.pad1        = 0;
    o.pins             = nullptr;
    o.nPins            = 0;
    o.maxGrowFactor    = 1.5;                      // 膨胀预算 1.5×
    o.pad1             = 0;
    *opts = o;
    return XN_OK;
}

// ── 位置域光顺：改写 `pt`，**绝不改写 `axis`** ───────────────────────────
extern "C" XnStatus XnSmooth_Positions(const XnSmoothOpts* opts, const XnToolpath* in,
                                       XnToolpath* out, XnSmoothFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_SMOOTH_FAULT_NONE;             // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, in, out, fault);
    if (st != XN_OK) {
        return st;
    }
    const XnSmoothOpts* o = opts;
    if (!(o->pos.tolChord > 0.0)) {
        return XN_BAD_PARAM;                        // 弦高公差必须 > 0
    }
    /* **第三类浮点入参（D-94）**：位置域字段与膨胀预算非有限 ⇒ 显式报错。
       校验置于**任何落笔之前** ⇒ 失败时输出流仍为空流。 */
    if (!sSmoothFieldsFinite(o, true, false)) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(in);
    bool seenMarker = false;
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        // 下一个 Move（判定切块末点用）
        XnMove nxt = {};
        const bool hasNext = (i + 1 < n) && sGet(in, i + 1, &nxt);
        // 前一个 Move（切向与禁光顺判据用）
        XnMove prev = {};
        const bool hasPrev = (i > 0) && sGet(in, i - 1, &prev);

        const bool blockFirst = sIsBlockFirst(mv, seenMarker);
        const bool blockLast  = sIsBlockLast(nxt, !hasNext);
        bool canSmooth = hasPrev && hasNext && !blockFirst && !blockLast;
        // 禁光顺的 kind：快移/停留/进退刀/圆弧类（含相邻者，见文件头缺口 ②）
        if (canSmooth) {
            canSmooth = (sEnumRaw(mv.kind) == XN_MOVE_FEED) && !sIsHoldKind(nxt.kind) &&
                        !sIsLeadKind(mv.kind) && !sIsLeadKind(nxt.kind) &&
                        !sIsArcKind(mv.kind);        // **按位取值**（不读枚举值）
        }
        if (canSmooth) {
            if (sIsHoldKind(prev.kind) || sIsLeadKind(prev.kind) ||
                sIsArcKind(prev.kind)) {
                canSmooth = false;
            }
        }
        if (canSmooth) {
            canSmooth = !sPinnedPos(o, i);
        }
        if (canSmooth) {
            // 拐角（转角超阈）不属本层处理范围 ⇒ 原样保留（见文件头缺口 ①）
            XnVec3 dIn = {0.0, 0.0, 0.0};
            XnVec3 dOut = {0.0, 0.0, 0.0};
            const XnVec3& p = mv.pt;
            const XnVec3& q = prev.pt;
            const XnVec3& r = nxt.pt;
            const bool okIn  = sUnit(XnVec3{p.x - q.x, p.y - q.y, p.z - q.z}, &dIn);
            const bool okOut = sUnit(XnVec3{r.x - p.x, r.y - p.y, r.z - p.z}, &dOut);
            if (!okIn || !okOut) {
                canSmooth = false;                  // 方向退化 ⇒ 跳过（不报错）
            } else if (sAngleDeg(dIn, dOut) > o->pos.maxTurnDeg) {
                canSmooth = false;                  // 真拐角 ⇒ 归 Corner.h
            }
        }
        if (canSmooth) {
            XnVec3 relaxed = mv.pt;
            (void)sRelaxCorner(prev.pt, &relaxed, nxt.pt,
                               o->pos.tolChord, o->pos.relaxFactor);
            mv.pt = relaxed;                        // 其余字段逐位保留
        }
        st = XnToolpath_Push(out, &mv);
        if (st != XN_OK) {
            return st;
        }
        if (sEnumRaw(mv.link) == XN_LINK_CUT) {        // **按位取值**（不读枚举值）
            seenMarker = true;
        }
    }
    return XN_OK;
}

/// morph 的进给：沿用该处切削段的进给（IR 不变量要求非 RAPID/DWELL 的 feed > 0）
double sMorphFeed(const XnToolpath* in, int32_t index)
{
    for (int32_t k = index; k >= 0; --k) {
        XnMove m = {};
        if (!sGet(in, k, &m)) {
            break;
        }
        if (sIsCutting(m.kind) && m.feed > 0.0) {
            return m.feed;
        }
    }
    return kFeedFloor;                             // 兜底：IR 不变量要求 feed > 0
}

// ── 刀轴域光顺：插入 `XN_MOVE_ARC_MORPH` 以压低 `maxAxisTurn` ───────────
extern "C" XnStatus XnSmooth_Axes(const XnSmoothOpts* opts, const XnToolpath* in,
                                  XnToolpath* out, XnSmoothFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_SMOOTH_FAULT_NONE;             // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, in, out, fault);
    if (st != XN_OK) {
        return st;
    }
    const XnSmoothOpts* o = opts;
    if (!(o->axis.maxStepDeg > 0.0) || !(o->axis.morphStepDeg > 0.0)) {
        return XN_BAD_PARAM;                        // 步长必须 > 0
    }
    /* **第三类浮点入参（D-94）**：刀轴域字段与膨胀预算非有限 ⇒ 显式报错。
       校验置于**任何落笔之前** ⇒ 失败时输出流仍为空流。 */
    if (!sSmoothFieldsFinite(o, false, false)) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(in);
    int32_t outCount = 0;
    bool seenMarker = false;
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        if (i > 0) {
            XnMove prev = {};
            (void)sGet(in, i - 1, &prev);
            const double theta = sAngleDeg(prev.axis, mv.axis);
            if (theta > o->axis.maxStepDeg) {
                // 快移/停留邻接：快移期间刀轴必须保持不变 ⇒ 该处不得插 morph
                bool hold = false;
                for (int32_t k = i - 2; k <= i + 1; ++k) {
                    if (k < 0 || k >= n) {
                        continue;
                    }
                    XnMove m = {};
                    (void)sGet(in, k, &m);
                    if (sIsHoldKind(m.kind)) {
                        hold = true;
                    }
                }
                if (hold) {
                    // 跨快移段的刀轴跳变：只报告，交调用方决策（快移中转刀轴 = 撞机）
                    if (fault != nullptr) {
                        *fault = XN_SMOOTH_FAULT_AXIS;
                    }
                    return XN_MOTION_SMOOTH_DEGENERATE;
                }
                XnMove nxt = {};
                const bool hasNext = (i + 1 < n) && sGet(in, i + 1, &nxt);
                const bool blockFirst = sIsBlockFirst(mv, seenMarker);
                const bool blockLast  = sIsBlockLast(nxt, !hasNext);
                // 切块首末点的刀轴是锚点；端点被钉住亦不插（见文件头缺口 ③）
                const bool blocked = blockFirst || blockLast ||
                                     sPinnedAxis(o, i) || sPinnedAxis(o, i - 1);
                if (!blocked) {
                    int32_t count = static_cast<int32_t>(
                        ceil(theta / o->axis.morphStepDeg));
                    if (count < 1) {
                        count = 1;
                    }
                    if (o->axis.maxMorphPerSite > 0 && count > o->axis.maxMorphPerSite) {
                        if (fault != nullptr) {
                            *fault = XN_SMOOTH_FAULT_BUDGET;
                        }
                        return XN_MOTION_SMOOTH_DEGENERATE;
                    }
                    for (int32_t k = 1; k <= count; ++k) {
                        XnMove morph = mv;          // 继承刀号/补偿/转速模式
                        morph.kind       = XN_MOVE_ARC_MORPH;
                        morph.pt         = prev.pt; // 锚点：与前一条 Move 逐位相同
                        morph.link       = XN_LINK_NONE;
                        morph.jointValid = 0;
                        morph.a = 0.0;
                        morph.b = 0.0;
                        morph.c = 0.0;
                        morph.arcPlane  = XN_ARC_NONE;
                        morph.arcSense  = XN_ARC_CCW;
                        morph.arcFull   = 0;
                        morph.center    = XnVec3{0.0, 0.0, 0.0};
                        morph.radius    = 0.0;
                        morph.feed      = sMorphFeed(in, i);
                        XnVec3 axis = {0.0, 0.0, 0.0};
                        const double t = static_cast<double>(k) /
                                         static_cast<double>(count + 1);
                        sSlerp(prev.axis, mv.axis, t, &axis);
                        morph.axis = axis;
                        st = XnToolpath_Push(out, &morph);
                        if (st != XN_OK) {
                            return st;
                        }
                        outCount += 1;
                    }
                }
            }
        }
        st = XnToolpath_Push(out, &mv);
        if (st != XN_OK) {
            return st;
        }
        outCount += 1;
        if (!sWithinBudget(o, n, outCount)) {
            return XN_OVERFLOW;                     // 预算超限（见文件头缺口 ⑤）
        }
        if (sEnumRaw(mv.link) == XN_LINK_CUT) {        // **按位取值**（不读枚举值）
            seenMarker = true;
        }
    }
    return XN_OK;
}

/// 短段合并的偏差判据：删除中间点的最大几何偏差 d = a·b·|sinφ| / c
///
/// @return true = 可删除（d ≤ tolChord）
///
/// @note `φ` 为中间点的内角，`|sinφ| = |sinα|`（α 为该点的转角）。
///       合并后弦长 c 为 0 时判据无定义 ⇒ 保留该点（不报错，见文件头缺口 ④）。
bool sMergeDeviation(const XnMove& kept, const XnMove& cand, const XnMove& next,
                     double tolChord)
{
    const double a = sDist(kept.pt, cand.pt);
    const double b = sDist(cand.pt, next.pt);
    const double c = sDist(kept.pt, next.pt);
    if (!(a > kTinyEps) || !(b > kTinyEps) || !(c > kTinyEps)) {
        return false;                               // 退化 ⇒ 不删
    }
    XnVec3 u1 = {0.0, 0.0, 0.0};
    XnVec3 u2 = {0.0, 0.0, 0.0};
    if (!sUnit(XnVec3{cand.pt.x - kept.pt.x, cand.pt.y - kept.pt.y,
                      cand.pt.z - kept.pt.z}, &u1)) {
        return false;
    }
    if (!sUnit(XnVec3{next.pt.x - cand.pt.x, next.pt.y - cand.pt.y,
                      next.pt.z - cand.pt.z}, &u2)) {
        return false;
    }
    const double sinTurn = sLen(sCross(u1, u2));
    const double d = a * b * sinTurn / c;
    return d <= tolChord;
}

/// 该中间点是否允许被删除（两段方向均为切削，且不跨切块边界）
bool sCanDelete(const XnMove& kept, const XnMove& cand, const XnMove& next,
                double tolChord)
{
    // 不得跨越快移/停留/进退刀/圆弧类（合并会把非直线段拉直 ⇒ 改几何）
    if (!sIsCutting(kept.kind) || !sIsCutting(cand.kind) || !sIsCutting(next.kind)) {
        return false;
    }
    if (sIsLeadKind(kept.kind) || sIsLeadKind(cand.kind) || sIsLeadKind(next.kind)) {
        return false;
    }
    if (sIsArcKind(kept.kind) || sIsArcKind(cand.kind) || sIsArcKind(next.kind)) {
        return false;
    }
    // 切块边界：带切块标记的点是切块首点，不可删；其后继带标记 ⇒ 本点是末点
    if (sEnumRaw(cand.link) == XN_LINK_CUT ||          // **按位取值**（不读枚举值）
        sEnumRaw(next.link) == XN_LINK_CUT) {
        return false;
    }
    return sMergeDeviation(kept, cand, next, tolChord);
}

// ── 短段合并：删除纯噪声的中间点（单趟前向扫描，删除后不回溯）───────────
extern "C" XnStatus XnSmooth_MergeShort(const XnSmoothOpts* opts, const XnToolpath* in,
                                        XnToolpath* out, XnSmoothFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_SMOOTH_FAULT_NONE;             // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, in, out, fault);
    if (st != XN_OK) {
        return st;
    }
    const XnSmoothOpts* o = opts;
    if (!(o->pos.tolChord > 0.0)) {
        return XN_BAD_PARAM;                        // 弦高公差必须 > 0
    }
    /* **第三类浮点入参（D-94）**：本入口只读 `opts->pos.tolChord`（契约明载），
       故只校验它与膨胀预算；`±Inf` 的弦高公差会让"偏差 ≤ 公差"恒真 ⇒ 删除判据
       恒成立 ⇒ 整条流被删平。校验置于**任何落笔之前**。 */
    if (!isfinite(o->pos.tolChord) || !isfinite(o->maxGrowFactor)) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(in);
    XnMove kept = {};                              // 上一个已保留的点
    XnMove cand = {};                              // 待判定的中间点
    bool haveKept = false;
    bool haveCand = false;
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        if (!haveKept) {
            kept = mv;
            haveKept = true;
            /* **W189（D-a）：首条 Move 必须写出**——契约（`include/XN/Motion/Smooth.h`
             * 的「删除判据」）明写本入口**只删中间点** ⇒ 首条 Move **永远不是中间
             * 点** ⇒ 它必须出现在产出里。修前首条只被赋给 `kept` 却**从未 push**
             * ⇒ **每次调用恒丢输入的第 1 条 Move**（1 条输入 ⇒ 产出 **0** 条）。
             * 处置：**只补这一条写出**（`XnToolpath_Push`），删除判据、单趟前向扫描、
             * 删除后不回溯、P6 与"不改任何点坐标"**一律不动**。
             * 失败路径：`XnToolpath_Push` 是**原子**的（先校验、再扩容、最后写）⇒
             * 失败时流长不变 ⇒ `out` **不含半条 / 多余条**。 */
            st = XnToolpath_Push(out, &mv);
            if (st != XN_OK) {
                return st;
            }
            continue;                               // 首点必保留
        }
        if (!haveCand) {
            cand = mv;
            haveCand = true;
            continue;
        }
        if (sCanDelete(kept, cand, mv, o->pos.tolChord)) {
            cand = mv;                              // 删除 cand，不回溯
            haveCand = true;
            continue;
        }
        st = XnToolpath_Push(out, &cand);          // 保留 cand
        if (st != XN_OK) {
            return st;
        }
        kept = cand;
        cand = mv;
    }
    if (haveCand) {
        st = XnToolpath_Push(out, &cand);          // 末点必保留
        if (st != XN_OK) {
            return st;
        }
    }
    return XN_OK;
}
