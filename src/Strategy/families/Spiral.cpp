/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Spiral.cpp
 *  模块:   strategy（L6 刀路策略） / spiral（螺旋加工策略族）
 *  职责:   螺旋加工的族实现：参数表与默认值、螺距与层高派生、圈数规划与失败分类判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **螺旋的三个长度量分属两个方向，混用是最常见的参数误用**：`radialPitch` 是
 *      **径向**螺距（相邻两圈刀心轨迹之间的距离，在投影平面内量取），`stepDown` 是
 *      **Z 向**层高。沿螺旋边下刀时刀具每转下降**一个层高**，故螺旋进刀的有效螺距
 *      等于 `stepDown` 而不是 `radialPitch`——本族在参数说明里逐个写明其量取方向。
 *
 *      **三条硬判据共同决定"这条螺旋能不能切干净"**（`Spiral.h` 明文）：
 *        ① 首圈贴壁：刀心轨迹恒等于轮廓内偏 R（R 为刀具有效半径，含磨损量）⇒ 本族
 *           **不提供偏置量参数**（提供它会让"贴壁"变得可调且不可验证）。
 *        ② 圈间覆盖：刀具一圈扫过的环带宽度是 2R，故径向螺距须**不大于刀径 2R**，
 *           否则相邻两圈之间会留下一圈未切的残料环带（判为 MILD 级过切预判）。
 *        ③ 末圈可达：末圈刀心到螺旋中心的距离不得为负；内圈刀心轨迹的最小曲率半径
 *           若小于 R，刀具在该圈切不到底——该圈不应生成，残区交清根族。
 *
 *      **圈数由规划给出，不由用户填**：`nTurns = floor((r0 - R) / pitch) + 1`，
 *      其中 `r0 = 腔体半径 - R` 为首圈刀心轨迹半径（判据①）。规划是**整数乘法比较**
 *      递推的，不靠浮点累减，故同一输入永远得到同一圈数（确定性要求 P6）。
 *
 *      **圆腔效率优势有前提，缺一不可**：腔形不是圆形时相邻圈的切宽随方位变化；
 *      腔内有障碍物时螺旋无处绕行（这是螺旋相对 Voronoi 的结构性劣势）。这两条都
 *      依赖几何，未接入时只能诚实桩。
 *
 *      **族归属**：本族按负责人裁定归入粗加工族（`XN_FAM_ROUGH`，策略键
 *      `rough_spiral`），与 07 篇 §2 的表存在差异，差异待 07 篇同步（见
 *      `Spiral.h` 说明段）。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，轮廓内偏、障碍
 *      物检测、圈间扫掠体求交等几何能力均不在链接里。凡必须做真实几何运算才能出
 *      刀路的路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写出参**——绝不产出
 *      假坐标刀路。**缺的四块 XK 能力**（接上后本族要做的四件事）：
 *        ① 轮廓内偏：目标轮廓按刀具有效半径内偏 ⇒ 首圈刀心轨迹；
 *        ② 螺旋中心求解：按 `centerMode` 求形心 / 最大内切圆圆心 / 包围盒中心；
 *        ③ 障碍物检测：腔内立柱与夹具的占位判定（挡住向心收缩的路径即失败）；
 *        ④ 圈间扫掠体求交：残料预测的体积扣减（预测更新，predicted = 1）。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      螺距与层高的刀径派生、圈数规划、刀路骨架的 Move 编排。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/common、strategy/strategy、strategy/spiral
 *  导出:   XnSpiral_DefaultOpts、XnSpiral_AskParams
 *           （族内符号 XnSpiral_DerivePitch、XnSpiral_DeriveStepDown、
 *             XnSpiral_PlanTurns、XnSpiral_ClassifyEmpty、XnSpiral_ClassifyReach、
 *             XnSpiral_ClassifyCoverage、XnSpiral_ClassifyTolerance、
 *             XnSpiral_PlanMoves、XnSpiral_StrategyDesc、XnSpiral_Generate
 *             属 L6 内部接口，不进公共头）
 *           （族登记锚点 XnStratFamily_Spiral 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnSpiralOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 RAPID / FEED / ARC / HELIX / LEAD_IN / LEAD_OUT
 *          （07 篇 §2 硬约束 + 圈由圆弧段构成）；
 *          失败路径不改写任何出参（XN_OVERFLOW 除外：它写出需求数）
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 5
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W73：清掉"读枚举判越界"这一类 UB（D-109 ③）——`turnSense` /
 *                      `centerMode` / `entryMode` 先**按位**取整数值再判范围
 *                      （`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界值不触发 UB）；
 *                      本族**刀路骨架**入口的**按值枚举形参** `entry` 同样改按位
 *                      读取（签名不变 ⇒ 零 ABI）。判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W63：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-20  rev1  初版（L6 策略实现组 B：螺旋族实现；几何段为诚实桩）
 *============================================================================*/

#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Spiral.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 参数表（借用视图；与 XnSpiralOpts 的字段一一对应） ──────────────────────────
// **键名带族前缀 sp_**：参数键会出现在模板、存档与批处理变量的同一作用域里，不加
//   前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布不得改名。
// **0 是被定义过的合法值**（含义是"按刀径派生"），故 minVal 取 0.0，defVal 亦取 0.0
//   （07 篇 §14.1 的参数表纪律）。
static const XnParamDesc s_params[] = {
    { "sp_pitch", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnSpiralOpts, radialPitch)),
      0.0, 100.0, 0.0, 1, "mm", "径向螺距（相邻圈刀心间距；0 = 按刀径派生 0.5·D）" },
    { "sp_stepdown", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnSpiralOpts, stepDown)),
      0.0, 50.0, 0.0, 1, "mm", "层高（Z 向；0 = 按刀径派生 0.25·D）" },
    { "sp_turn", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnSpiralOpts, turnSense)),
      1.0, 2.0, 1.0, 0, nullptr, "螺旋旋向" },
    { "sp_center", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnSpiralOpts, centerMode)),
      1.0, 3.0, 1.0, 0, nullptr, "螺旋中心来源" },
    { "sp_entry", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnSpiralOpts, entryMode)),
      1.0, 3.0, 1.0, 0, nullptr, "进刀方式" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入螺旋加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnSpiral_DefaultOpts(XnSpiralOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnSpiralOpts));
    opts->pad0 = 0;
    opts->radialPitch = 0.0;                 // 0 = 按刀径派生 0.5·D
    opts->stepDown = 0.0;                    // 0 = 按刀径派生 0.25·D
    opts->turnSense = XN_SPIRAL_TURN_CCW;    // 逆时针
    opts->centerMode = XN_SPIRAL_CENTER_CENTROID;   // 区域形心
    opts->entryMode = XN_SPIRAL_ENTRY_HELIX;         // 沿螺旋边下刀（切宽恒定）
}

/// 查询螺旋加工的参数描述表（借用视图）。
extern "C" XnStatus XnSpiral_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 刀径派生：径向螺距与层高的缺省值 ──────────────────────────────────────────
extern "C" XnStatus XnSpiral_DerivePitch(double radialPitch, double toolDia, double* pitchOut)
{
    if (pitchOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(radialPitch) || radialPitch < 0.0) {
        return XN_BAD_PARAM;              // 负值非法；0 = 由刀径派生
    }
    if (radialPitch > 0.0) {
        *pitchOut = radialPitch;
        return XN_OK;
    }
    if (!isfinite(toolDia) || !(toolDia > 0.0)) {
        return XN_BAD_PARAM;              // 派生需要刀径
    }
    *pitchOut = 0.5 * toolDia;            // 派生缺省：0.5·D
    return XN_OK;
}

extern "C" XnStatus XnSpiral_DeriveStepDown(double stepDown, double toolDia, double* dzOut)
{
    if (dzOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(stepDown) || stepDown < 0.0) {
        return XN_BAD_PARAM;              // 负值非法；0 = 由刀径派生
    }
    if (stepDown > 0.0) {
        *dzOut = stepDown;
        return XN_OK;
    }
    if (!isfinite(toolDia) || !(toolDia > 0.0)) {
        return XN_BAD_PARAM;              // 派生需要刀径
    }
    *dzOut = 0.25 * toolDia;              // 派生缺省：0.25·D
    return XN_OK;
}

// ── 圈数规划：nTurns = floor((r0 - R) / pitch) + 1（整数比较递推 ⇒ 不漂移） ────
extern "C" XnStatus XnSpiral_PlanTurns(double cavityRadius, double rToolEff, double pitch,
                                       int32_t* nTurnsOut)
{
    if (nTurnsOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(cavityRadius) || !isfinite(rToolEff) || !isfinite(pitch)) {
        return XN_BAD_PARAM;
    }
    if (!(cavityRadius > 0.0) || !(rToolEff > 0.0) || !(pitch > 0.0)) {
        return XN_BAD_PARAM;
    }
    const double r0 = cavityRadius - rToolEff;      // 首圈刀心轨迹半径（判据①：贴壁）
    if (r0 < rToolEff) {
        return XN_STRAT_EMPTY_REGION;                // 腔体容不下完整一圈刀
    }
    const double span = r0 - rToolEff;               // 可向心收缩的径向行程
    const double ratio = span / pitch;
    if (!isfinite(ratio) || ratio > 1.0e6) {
        return XN_BAD_PARAM;                         // 圈数失控（螺距过小 / 腔体过大）
    }
    int32_t n = static_cast<int32_t>(floor(ratio));
    if (static_cast<double>(n) * pitch < span) {
        n += 1;                                      // 补足最后一圈（乘法比较，不累加）
    }
    *nTurnsOut = n + 1;
    return XN_OK;
}

// ── 失败分类判据 ①：区域为空（腔体容不下完整一圈刀） ──────────────────────────
extern "C" XnStatus XnSpiral_ClassifyEmpty(double cavityRadius, double rToolEff)
{
    if (!isfinite(cavityRadius) || !isfinite(rToolEff)) {
        return XN_BAD_PARAM;
    }
    if (!(cavityRadius > 0.0) || !(rToolEff > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (cavityRadius - rToolEff < rToolEff) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 失败分类判据 ②：末圈不可达（刀心越过中心 / 该圈切不到底） ──────────────────
extern "C" XnStatus XnSpiral_ClassifyReach(double lastPathRadius, double rToolEff)
{
    if (!isfinite(lastPathRadius) || !isfinite(rToolEff)) {
        return XN_BAD_PARAM;
    }
    if (rToolEff <= 0.0) {
        return XN_BAD_PARAM;
    }
    if (lastPathRadius < 0.0) {
        return XN_STRAT_UNREACHABLE;      // 刀心越过螺旋中心
    }
    if (lastPathRadius < rToolEff) {
        return XN_STRAT_UNREACHABLE;      // 该圈刀心轨迹的曲率半径小于刀具有效半径
    }
    return XN_OK;
}

// ── 失败分类判据 ③：圈间覆盖不足（MILD：螺距大于刀径 ⇒ 残料环带） ─────────────
extern "C" XnStatus XnSpiral_ClassifyCoverage(double pitch, double toolDia)
{
    if (!isfinite(pitch) || !isfinite(toolDia)) {
        return XN_BAD_PARAM;
    }
    if (!(pitch > 0.0) || !(toolDia > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (pitch > toolDia) {
        return XN_STRAT_GOUGE_PREDICT;    // 刀具一圈扫过的环带宽度 2R = 刀径 < 螺距
    }
    return XN_OK;
}

// ── 失败分类判据 ④：离散公差严于几何能力 ─────────────────────────────────────
extern "C" XnStatus XnSpiral_ClassifyTolerance(double chordTol, double geomMinTol)
{
    if (!isfinite(chordTol) || !isfinite(geomMinTol)) {
        return XN_BAD_PARAM;
    }
    if (geomMinTol > 0.0 && chordTol < geomMinTol) {
        return XN_STRAT_TOL_NOT_MET;
    }
    return XN_OK;
}

/// 刀路骨架的 Move 条数上限（固定容量；圈数由腔体尺寸与螺距决定）。
constexpr int32_t kSpiralMovesMax = 256;

/// 刀路骨架：螺旋的 Move 序列编排（**只定结构，不定坐标**）。
typedef struct XnSpiralMovePlan {
    int32_t    nMoves;                    ///< 骨架内的 Move 条数
    XnMoveKind kinds[kSpiralMovesMax];    ///< 每条 Move 的种类
    XnLinkKind links[kSpiralMovesMax];    ///< 每条 Move 的连接标记
} XnSpiralMovePlan;

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnSpiralEntry'`）。`memcpy` 只拷**对象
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

// ── 刀路骨架：RAPID → 进刀 → 逐圈圆弧 → LEAD_OUT → RAPID ──────────────────────
extern "C" XnStatus XnSpiral_PlanMoves(int32_t nTurns, XnSpiralEntry entry,
                                       XnSpiralMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    /* `entry` 是**按值的枚举形参**（公共头冻结 ⇒ 签名不可改，ABI 零变化）：
       调用点的 lvalue-to-rvalue 转换在**调用方 TU** 内完成，引擎内消不掉；
       此处把**被调方**的读取改成按位（D-109 ③）。判据与错误码**一律不动**。*/
    const int32_t entryRaw = sEnumRaw(entry);
    if (entryRaw != XN_SPIRAL_ENTRY_HELIX && entryRaw != XN_SPIRAL_ENTRY_RAMP &&
        entryRaw != XN_SPIRAL_ENTRY_PLUNGE) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (nTurns <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 无圈 ⇒ 腔内无材料可去
    }
    const int32_t nMoves = nTurns + 4;    // 快移 + 进刀 + 逐圈 + 切出 + 抬刀
    if (nMoves > kSpiralMovesMax) {
        out->nMoves = nMoves;             // XN_OVERFLOW 必须写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;        // 快移到起点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    if (entryRaw == XN_SPIRAL_ENTRY_HELIX) {
        out->kinds[i] = XN_MOVE_HELIX;    // 沿螺旋边下刀（进刀段即螺旋段）
        out->links[i] = XN_LINK_NONE;
        ++i;
    } else if (entryRaw == XN_SPIRAL_ENTRY_RAMP) {
        out->kinds[i] = XN_MOVE_LEAD_IN;  // 直线斜坡下刀
        out->links[i] = XN_LINK_NONE;
        ++i;
    } else {
        out->kinds[i] = XN_MOVE_FEED;     // 直插（单点进给；仅平底刀带中心刃可用）
        out->links[i] = XN_LINK_NONE;
        ++i;
    }
    for (int32_t t = 0; t < nTurns; ++t) {
        out->kinds[i] = XN_MOVE_ARC;      // 一圈由圆弧段构成（07 篇 §2 的表已补 ARC）
        out->links[i] = (t == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_LEAD_OUT;     // 切出
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;        // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ───────────────────────────────────────
static XnStatus sValidateOpts(const XnSpiralOpts* o, const XnStratCommon* c)
{
    /* **通用参数也是本族入口的入参**（`const XnStratCommon*`）⇒ 按 D-94 第三类
       浮点入参的规约，本族入口必须审它的**全部**浮点字段：`chordTol` / `stepover`
       / `safeZ`。`XnStrategy_Run` 在分派前已审过一遍（`Strategy.cpp` 的
       `sValidateCommon`），此处**再审一遍**是因为族入口本身是**导出的 C 符号**、
       可被直接链接调用——统一入口不是它唯一的调用者。
       NaN 穿过 `> 0` 类判据（比较恒假）⇒ 离散步长判据静默失效；`safeZ` 决定
       抬刀/快移参考高度，非有限 ⇒ 抬刀判据失效（抬不过腔口 ⇒ 快移穿工件）。*/
    if (!isfinite(c->chordTol) || !(c->chordTol > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(c->stepover) || !(c->stepover > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (c->passes < 1) {
        return XN_BAD_PARAM;                // 走刀次数至少 1
    }
    if (!isfinite(c->safeZ)) {
        return XN_BAD_PARAM;                // 安全面高度必须有限（负值 = 毛坯顶面）
    }
    if (!isfinite(o->radialPitch) || o->radialPitch < 0.0) {
        return XN_BAD_PARAM;              // 0 = 按刀径派生；负值非法
    }
    if (!isfinite(o->stepDown) || o->stepDown < 0.0) {
        return XN_BAD_PARAM;
    }
    /* `turnSense` / `centerMode` / `entryMode` 是**公共头里的枚举字段**（宿主可写）
       ⇒ 按位取值再判（读越界的枚举对象本身即 UB，D-109 ③）。判据与错误码**一律
       不动**（D-102 ①）。*/
    const int32_t turnRaw = sEnumRaw(o->turnSense);
    const int32_t centerRaw = sEnumRaw(o->centerMode);
    const int32_t entryRaw = sEnumRaw(o->entryMode);
    if (turnRaw != XN_SPIRAL_TURN_CCW && turnRaw != XN_SPIRAL_TURN_CW) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (centerRaw != XN_SPIRAL_CENTER_CENTROID &&
        centerRaw != XN_SPIRAL_CENTER_INSCIRCLE &&
        centerRaw != XN_SPIRAL_CENTER_BBOX) {
        return XN_BAD_PARAM;
    }
    if (entryRaw != XN_SPIRAL_ENTRY_HELIX && entryRaw != XN_SPIRAL_ENTRY_RAMP &&
        entryRaw != XN_SPIRAL_ENTRY_PLUNGE) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_SPIRAL,
    "螺旋加工",
    XN_STRAT_FAMILY_SPIRAL,
    1u,                                         // 参数布局版本
    static_cast<int32_t>(sizeof(XnSpiralOpts)),  // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "螺旋不适用于腔内有障碍物的区域（无处绕行）；非圆腔切宽不均"
};

extern "C" const XnStrategyDesc* XnSpiral_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：螺旋刀路生成（几何未接入 ⇒ 诚实桩） ────────────────────────────
extern "C" XnStatus XnSpiral_Generate(const void* opts, const XnStratCommon* common,
                                       XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnSpiralOpts* o = static_cast<const XnSpiralOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnSpiralOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 轮廓内偏：目标轮廓按刀具有效半径内偏 ⇒ 首圈刀心轨迹（判据①：贴壁）；
         ② 螺旋中心求解：按 centerMode 求形心 / 最大内切圆圆心 / 包围盒中心；
         ③ 障碍物检测：腔内立柱与夹具占位判定（挡住向心收缩的路径 ⇒ 不可达）；
         ④ 圈间扫掠体求交：残料预测的体积扣减（预测更新，predicted = 1）。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：参数校验 → 螺距/层高派生 → 圈数规划 → 中心求解 →
       逐圈构造（ARC 段）→ 进刀段（螺旋/斜坡/直插）→ 发射 IR → 残料预测更新。
       注：圈数规划、圈间覆盖核对与末圈可达核对在几何接入前即可执行，届时由族
       生成入口取腔体半径与刀具有效半径后调用。
    */
    return XN_NOT_IMPLEMENTED;
}

// ── 族登记锚点（**新增族不改核心**的接线点） ───────────────────────────────────
//
// @note 本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"**自报**给注册表核心。
//       锚点函数名按**文件名字母序**约定（XnStratFamily_<文件名>）⇒ 构建期的族
//       清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加一个 .cpp**：既不改核心
//       （src/Strategy/Strategy.cpp），也不改构建脚本。
// @note 登记顺序号（ordinal）决定本族在注册表里的**登记次序**（同号则按键名
//       升序）⇒ 既存族的槽位与登记顺序逐位不变；**新增族请取大于既有最大值**
//       的值（当前最大 10），以免既有族槽位位移。
extern "C" XnStatus XnStrategyInternal_RegisterFamily(
    int32_t ordinal,
    XnStatus (*gen)(const void* opts, const XnStratCommon* common, XnHandle op,
                    XnArena* arena, XnToolpath** out),
    const XnStrategyDesc* (*desc)(void),
    XnStatus (*check)(const void* opts, int32_t hasStock));

/// 本族在注册表中的**登记顺序号**（0 起；同号则按键名升序）。
constexpr int32_t kStratRegOrdinal = 5;

extern "C" XnStatus XnStratFamily_Spiral(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnSpiral_Generate,
                                              &XnSpiral_StrategyDesc,
                                              nullptr);
}
