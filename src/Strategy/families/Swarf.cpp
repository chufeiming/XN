/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Swarf.cpp
 *  模块:   strategy（L6 刀路策略） / swarf（侧铣策略族）
 *  职责:   侧铣的族实现：参数表与默认值、偏置模式与刀轴角、残留反推步距与失败分类判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **侧铣的核心取舍是"恒定偏置"还是"恒定刀轴角"**（07 篇 §10.1）：二者在非零
 *      倾角下**不等价、也不能同时满足**，故本族让用户显式二选一（`mode`），不给
 *      折中参数——折中值在两种工况下都不是最优，却让"我选了什么"变得不可验证。
 *      两模式的几何量**互斥**：`XN_SWARF_MODE_OFFSET` 只用 `offset`，
 *      `XN_SWARF_MODE_AXIS` 只用 `leadAngle - trailAngle`；**被忽略的那一项不得
 *      参与任何计算**。本族用两个分开的入口（族内的 XnSwarf_OffsetMm 与
 *      XnSwarf_AxisTiltDeg）从结构上保证这条互斥：取错模式的量直接失败，
 *      而不是悄悄取一个默认。
 *
 *      **叶片/整体叶盘要求恒定刀轴角**（07 篇 §10.2）：叶身厚度沿展向均匀是硬要
 *      求，切宽随曲率波动会直接变成叶身厚度波动。故本族默认 `XN_SWARF_MODE_AXIS`。
 *
 *      **残留厚度是本族的第二个硬约束**：`resThk` 是相邻刀轨之间的残留上限，据此
 *      反推刀轨排布步距。**残留 → 步距的换算沿用 07 篇 §6.2 的扇贝高公式形状**
 *      （Δ = 2·sqrt(2Rh - h²)），把其中的曲面半径取型面在该处的局部半径 ρ：
 *          s_max = 2·sqrt(2·ρ·resThk - resThk²)
 *      **口径登记**：该式按"刀具尺寸相对型面半径可忽略"的口径给出（07 篇未给侧铣
 *      专用的 Δ(h) 式）；刀具有效半径进入该式的方式（球头/角半径分别如何算）待裁。
 *      当 `resThk >= ρ` 时该处残留**在几何上不可达** ⇒ 报公差不满足（`③`）。
 *
 *      **`resThk` 与流线族的 `scallop` 物理量同源但方向不同**（本族沿刀轨排布方
 *      向、流线沿横向刀距），故各自独立定义，不得合并成一个字段（`Swarf.h` 明文）。
 *
 *      **族归属**：本族按负责人裁定归入轮廓/型腔侧铣族（`XN_FAM_CONTOUR`），与
 *      07 篇 §2 的表存在差异，差异待 07 篇同步（见 `Swarf.h` 说明段）。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，型面法向场、
 *      扫掠包络求交、等距线提取等几何能力均不在链接里。凡必须做真实几何运算才能
 *      出刀路的路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写出参**——绝不
 *      产出假坐标刀路。**缺的四块 XK 能力**（接上后本族要做的四件事）：
 *        ① 型面法向场：沿参数线取每点的曲面法向 n(u,v)；
 *        ② 刀轨求交：刀具包络与型面等距线求交（恒定偏置口径）；
 *        ③ 扫掠包络：恒定刀轴角口径下，刀具圆柱面与型面的扫掠包络；
 *        ④ 刀身干涉检出：刀身后跟与相邻型面的 clearance 核算。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      偏置模式与刀轴角的互斥取值、残留反推步距、刀路骨架的 Move 编排。
 *------------------------------------------------------------------------------
 *  依赖:   tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/common、strategy/strategy、strategy/swarf
 *  导出:   XnSwarf_DefaultOpts、XnSwarf_AskParams
 *           （族内符号 XnSwarf_OffsetMm、XnSwarf_AxisTiltDeg、
 *             XnSwarf_BandSpacing、XnSwarf_ClassifyEmpty、
 *             XnSwarf_ClassifyReach、XnSwarf_ClassifyTolerance、
 *             XnSwarf_ClassifyGouge、XnSwarf_PlanMoves、XnSwarf_StrategyDesc、
 *             XnSwarf_Generate 属 L6 内部接口，不进公共头）
 *           （族登记锚点 XnStratFamily_Swarf 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnSwarfOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 RAPID / FEED / ARC / ARC_MORPH（07 篇 §2 硬约束）；
 *          失败路径不改写任何出参（XN_OVERFLOW 除外：它写出需求数）
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 4
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W58：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                    入参）——`XnStratCommon` 的 `chordTol` / `stepover` / `safeZ`
 *                    非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过 ⇒ 离散步长
 *                    与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                    零 ABI（公共头只加注释）。
 *      2026-10-20  rev1  初版（L6 策略实现组 B：侧铣族实现；几何段为诚实桩）
 *============================================================================*/

#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Swarf.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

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

// ── 参数表（借用视图；与 XnSwarfOpts 的字段一一对应） ──────────────────────────
// **键名带族前缀 sw_**：参数键会出现在模板、存档与批处理变量的同一作用域里，不加
//   前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布不得改名。
static const XnParamDesc s_params[] = {
    { "sw_leadangle", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnSwarfOpts, leadAngle)),
      -89.0, 89.0, 15.0, 0, "deg", "刀轴前角 λ（相对曲面法向）" },
    { "sw_trailangle", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnSwarfOpts, trailAngle)),
      -89.0, 89.0, 0.0, 0, "deg", "刀轴后角 τ（相对曲面法向）" },
    { "sw_offset", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnSwarfOpts, offset)),
      0.0, 50.0, 0.0, 1, "mm", "法向偏置量（<= 0 = 由刀具角半径导出）" },
    { "sw_resthk", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnSwarfOpts, resThk)),
      0.001, 1.0, 0.02, 1, "mm", "允许的侧壁残留厚度（据此反推刀轨步距）" },
    { "sw_mode", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnSwarfOpts, mode)),
      1.0, 2.0, 2.0, 0, nullptr, "偏置模式（恒定偏置 / 恒定刀轴角）" },
    { "sw_sweep", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnSwarfOpts, sweep)),
      1.0, 3.0, 3.0, 1, nullptr, "刀轨阵列的排布方向" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入侧铣加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnSwarf_DefaultOpts(XnSwarfOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnSwarfOpts));
    opts->pad0 = 0;
    opts->leadAngle = 15.0;               // 前角（07 篇 §11.1 的工程默认）
    opts->trailAngle = 0.0;               // 后角缺省 0 ⇒ 总倾角 = 前角
    opts->offset = 0.0;                   // <= 0 = 由刀具角半径导出
    opts->resThk = 0.02;                  // 允许的侧壁残留厚度
    opts->mode = XN_SWARF_MODE_AXIS;      // 叶片/叶盘要求切宽恒定
    opts->sweep = XN_SWARF_SWEEP_ISO;     // 等距线排布
}

/// 查询侧铣加工的参数描述表（借用视图）。
extern "C" XnStatus XnSwarf_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 偏置模式的几何量（互斥：取错模式直接失败，不取默认） ───────────────────────
extern "C" XnStatus XnSwarf_OffsetMm(const XnSwarfOpts* o, double* offsetOut)
{
    if (o == nullptr || offsetOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (o->structSize != static_cast<int32_t>(sizeof(XnSwarfOpts))) {
        return XN_BAD_PARAM;
    }
    if (sEnumRaw(o->mode) != XN_SWARF_MODE_OFFSET) {
        return XN_BAD_PARAM;              // 恒定刀轴角模式下偏置量不参与任何计算
    }
    if (!isfinite(o->offset)) {
        return XN_BAD_PARAM;
    }
    *offsetOut = o->offset;               // <= 0 = 由刀具角半径导出（由调用方解析）
    return XN_OK;
}

extern "C" XnStatus XnSwarf_AxisTiltDeg(const XnSwarfOpts* o, double* tiltOut)
{
    if (o == nullptr || tiltOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (o->structSize != static_cast<int32_t>(sizeof(XnSwarfOpts))) {
        return XN_BAD_PARAM;
    }
    if (sEnumRaw(o->mode) != XN_SWARF_MODE_AXIS) {
        return XN_BAD_PARAM;              // 恒定偏置模式下刀轴角不参与任何计算
    }
    if (!isfinite(o->leadAngle) || !isfinite(o->trailAngle)) {
        return XN_BAD_PARAM;
    }
    const double tilt = o->leadAngle - o->trailAngle;   // 刀轴总倾角
    if (tilt <= -90.0 || tilt >= 90.0) {
        return XN_STRAT_UNREACHABLE;     // 刀轴总倾角超出刀具刚性允许范围
    }
    *tiltOut = tilt;
    return XN_OK;
}

// ── 残留 → 刀轨排布步距（07 篇 §6.2 的扇贝高公式形状） ────────────────────────
extern "C" XnStatus XnSwarf_BandSpacing(double surfRadius, double resThk, double* spacingOut)
{
    if (spacingOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(surfRadius) || !isfinite(resThk)) {
        return XN_BAD_PARAM;
    }
    if (!(surfRadius > 0.0) || !(resThk > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (resThk >= surfRadius) {
        return XN_STRAT_TOL_NOT_MET;     // 该处残留在几何上不可达
    }
    const double disc = 2.0 * surfRadius * resThk - resThk * resThk;
    if (!(disc > 0.0)) {
        return XN_STRAT_TOL_NOT_MET;
    }
    *spacingOut = 2.0 * sqrt(disc);
    return XN_OK;
}

// ── 失败分类判据 ①：区域为空（无材料可去） ────────────────────────────────────
extern "C" XnStatus XnSwarf_ClassifyEmpty(double areaMm2)
{
    if (!isfinite(areaMm2)) {
        return XN_BAD_PARAM;
    }
    if (!(areaMm2 > 0.0)) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 失败分类判据 ②：刀具够不着（型面半径小于刀具有效半径） ────────────────────
extern "C" XnStatus XnSwarf_ClassifyReach(double surfRadius, double rToolEff)
{
    if (!isfinite(surfRadius) || !isfinite(rToolEff)) {
        return XN_BAD_PARAM;
    }
    if (rToolEff > 0.0 && surfRadius < rToolEff) {
        return XN_STRAT_UNREACHABLE;      // 刀具进不去该型面区段
    }
    return XN_OK;
}

// ── 失败分类判据 ③：残留要求严于几何能力 ─────────────────────────────────────
extern "C" XnStatus XnSwarf_ClassifyTolerance(double resThk, double geomMinThk)
{
    if (!isfinite(resThk) || !isfinite(geomMinThk)) {
        return XN_BAD_PARAM;
    }
    if (geomMinThk > 0.0 && resThk < geomMinThk) {
        return XN_STRAT_TOL_NOT_MET;
    }
    return XN_OK;
}

// ── 失败分类判据 ④：自检预判过切（MILD：刀身与型面干涉） ───────────────────────
extern "C" XnStatus XnSwarf_ClassifyGouge(double clearanceGap)
{
    if (!isfinite(clearanceGap)) {
        return XN_BAD_PARAM;
    }
    if (clearanceGap < 0.0) {
        return XN_STRAT_GOUGE_PREDICT;     // 刀身/刀后跟切入保留面（带告警，可继续）
    }
    return XN_OK;
}

/// 刀路骨架的 Move 条数上限（固定容量；刀轨条数由型面宽度决定）。
constexpr int32_t kSwarfMovesMax = 256;

/// 刀路骨架：侧铣的 Move 序列编排（**只定结构，不定坐标**）。
typedef struct XnSwarfMovePlan {
    int32_t    nMoves;                    ///< 骨架内的 Move 条数
    XnMoveKind kinds[kSwarfMovesMax];     ///< 每条 Move 的种类
    XnLinkKind links[kSwarfMovesMax];     ///< 每条 Move 的连接标记
} XnSwarfMovePlan;

// ── 刀路骨架：RAPID → FEED → 刀轨段（ARC / ARC_MORPH）→ FEED → RAPID ───────────
extern "C" XnStatus XnSwarf_PlanMoves(int32_t nBands, int32_t nMorph, XnSwarfMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nBands <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 无刀轨 ⇒ 该型面无材料可去
    }
    if (nMorph < 0 || nMorph > nBands - 1) {
        return XN_BAD_PARAM;              // 过渡段数只能是带间相邻对
    }
    const int32_t nMoves = 2 * nBands + nMorph + 2;   // 快移 + 引入 + 刀轨 + 过渡 + 引出 + 抬刀
    if (nMoves > kSwarfMovesMax) {
        out->nMoves = nMoves;             // XN_OVERFLOW 必须写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;        // 快移到起点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_FEED;         // 引入段（沿型面切进）
    out->links[i] = XN_LINK_CUT;
    ++i;
    int32_t morphLeft = nMorph;
    for (int32_t b = 0; b < nBands; ++b) {
        out->kinds[i] = XN_MOVE_ARC;      // 本带刀轨（恒定偏置口径下的等距线段）
        out->links[i] = XN_LINK_NONE;
        ++i;
        if (morphLeft > 0) {
            out->kinds[i] = XN_MOVE_ARC_MORPH;   // 带间刀轴渐变过渡
            out->links[i] = XN_LINK_NONE;
            ++i;
            --morphLeft;
        }
    }
    out->kinds[i] = XN_MOVE_FEED;         // 引出段
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;        // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ───────────────────────────────────────
static XnStatus sValidateOpts(const XnSwarfOpts* o, const XnStratCommon* c)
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
    if (!isfinite(o->leadAngle) || o->leadAngle <= -90.0 || o->leadAngle >= 90.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->trailAngle) || o->trailAngle <= -90.0 || o->trailAngle >= 90.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->offset)) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->resThk) || !(o->resThk > 0.0)) {
        return XN_BAD_PARAM;
    }
    const int32_t modeRaw = sEnumRaw(o->mode);        // **按位取值**（不读枚举值）
    const int32_t sweepRaw = sEnumRaw(o->sweep);
    if (modeRaw != XN_SWARF_MODE_OFFSET && modeRaw != XN_SWARF_MODE_AXIS) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (sweepRaw != XN_SWARF_SWEEP_SPAN && sweepRaw != XN_SWARF_SWEEP_CHORD &&
        sweepRaw != XN_SWARF_SWEEP_ISO) {
        return XN_BAD_PARAM;
    }
    if (modeRaw == XN_SWARF_MODE_AXIS) {
        const double tilt = o->leadAngle - o->trailAngle;
        if (tilt <= -90.0 || tilt >= 90.0) {
            return XN_STRAT_UNREACHABLE;  // 刀轴总倾角超出刀具刚性允许范围
        }
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_SWARF,
    "侧铣",
    XN_STRAT_FAMILY_SWARF,
    1u,                                          // 参数布局版本
    static_cast<int32_t>(sizeof(XnSwarfOpts)),   // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "侧铣需型面法向场与刀具包络；叶片/叶盘建议恒定刀轴角"
};

extern "C" const XnStrategyDesc* XnSwarf_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：侧铣刀路生成（几何未接入 ⇒ 诚实桩） ────────────────────────────
extern "C" XnStatus XnSwarf_Generate(const void* opts, const XnStratCommon* common,
                                     XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnSwarfOpts* o = static_cast<const XnSwarfOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnSwarfOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 型面法向场：沿参数线取每点的曲面法向 n(u,v)，并定出刀轴姿态；
         ② 刀轨求交：刀具包络与型面等距线求交（恒定偏置口径，偏移量 = R_tool）；
         ③ 扫掠包络：恒定刀轴角口径下，刀具圆柱面与型面的扫掠包络（ARC_MORPH）；
         ④ 刀身干涉检出：刀身后跟与相邻型面的 clearance 核算（MILD，可继续）。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：参数校验 → 取型面法向场 → 按排布方向铺刀轨 →
       逐带求交/扫掠 → 残留约束处收步距 → 发射 IR → 残料预测更新。
       注：残留反推步距与刀具上限核对（ClassifyReach）在几何接入前即可执行，
       届时由族生成入口取工序刀具与型面局部半径后调用。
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
constexpr int32_t kStratRegOrdinal = 4;

extern "C" XnStatus XnStratFamily_Swarf(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnSwarf_Generate,
                                              &XnSwarf_StrategyDesc,
                                              nullptr);
}
