/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Pocket.cpp
 *  模块:   strategy（L6 刀路策略） / pocket（区域清除策略族）
 *  职责:   区域清除的族实现：填充方式族、逐胞切换判据、陡浅分流、刀路骨架
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **填充方式是"区域属性"而不是"策略属性"**：同一块区域里宽处与窄处需要
 *      不同的填充算法——统一用平行带则窄区必然产生大量"半刀宽"短段与重叠切削
 *      （薄刃崩刀的主因），统一用 Voronoi 则宽区退化成稀疏切削。故本族把填充
 *      方式表达成族内枚举（正交维度），由实现**按胞**切换（07 篇 §5.2）：
 *      胞内最大内接圆直径 >= 3·步距 ⇒ 平行带；两端张角 >= 150° ⇒ Voronoi；
 *      边数 4..8 ⇒ 四边形元；其余 ⇒ 三角元。切换判据是纯算术，已完整实现。
 *
 *      **陡面组与浅面组是"一次生成内的两段"，不是二选一**：面倾角超过阈值的
 *      陡面组用等高类算法清除（高效去料、允许重切削），浅面组用留角类算法清除
 *      （不重复切削），**两段必须在同一次生成中都跑完并各自更新残料预测**——
 *      否则残料模型漏算陡面段切掉的量，清根阶段会在同一块材料上重复下刀。
 *
 *      **留角残料显式交给清根族**：角区（胞腔内切半径小于刀具半径）刀根本进
 *      不去，强行清的结果是薄刃切削与过切。本族默认**不**在角区重复下刀，角区
 *      残料保留在残料模型里，交 `XN_FAM_REST` 族用更小的刀清。本族因此**不**
 *      承担清角责任，只负责"把角区识别出来并交出去"（判据已实现）。
 *
 *      **底面基准属本族**：零件底面（切到即止，不切穿）、区域包围盒底面、
 *      毛坯底面是三种不同终点。猜错的后果是**切穿零件底面**，且底面基准同时
 *      是残料预测扣减的边界，猜错还会让清根阶段无料可清。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，区域构造、
 *      胞腔识别、留角区定位与扫掠体求交均不在链接里。凡必须做真实几何运算
 *      才能出刀路的路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写出参**
 *      ——绝不产出假坐标刀路。
 *      **缺的四块 XK 能力**（接上后本族要做的四件事）：
 *        ① 区域构造：残料体与壁面求交 ⇒ 加工区域轮廓；
 *        ② 胞腔识别：区域的 medial-axis cell 划分 ⇒ 逐胞切换判据的输入；
 *        ③ 留角区定位：胞腔内切半径 ⇒ 角区（交清根族）与可清区的划分；
 *        ④ 扫掠体求交：残料预测的体积扣减。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      逐胞填充切换判据、陡浅分流判据、角区判据、底面映射、刀路骨架编排。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、math/step、math/speed、geomprep/geomset、motion/toolpath、
 *           setup/setup、strategy/common、strategy/strategy、strategy/pocket
 *  导出:   XnPocket_DefaultOpts、XnPocket_AskParams
 *           （族登记锚点 XnStratFamily_Pocket 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnPocketOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 RAPID / FEED / LEAD_IN / LEAD_OUT；
 *          失败路径不改写任何出参
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 2
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W73：清掉"读枚举判越界"这一类 UB（D-109 ③）——`fillMode` /
 *                      `baseRef` 先**按位**取整数值再判范围（`memcpy` 只拷对象表示、
 *                      不做枚举转换 ⇒ 越界值不触发 UB）；**底面基准映射**入口的
 *                      `switch` 同样改按位。判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W63：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-19  rev1  初版（L6 策略实现组：区域清除族实现；几何段为诚实桩）
 *============================================================================*/

#include "XN/Math/Pos.h"
#include "XN/Math/Step.h"
#include "XN/Math/Speed.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Pocket.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 参数表（借用视图；与 XnPocketOpts 的字段一一对应） ────────────────────────
// **键名带族前缀 pk_**：参数键会出现在模板、存档与批处理变量的同一作用域里，
//   不加前缀会让两个策略族的同名键互相遮蔽。
static const XnParamDesc s_params[] = {
    { "pk_stepover", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnPocketOpts, stepOver)),
      0.005, 1000.0, 0.0, 0, "mm", "带间距/胞腔目标尺度（0 = 按刀径派生 0.6·D）" },
    { "pk_cutangle", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnPocketOpts, cutAngle)),
      0.0, 360.0, 0.0, 0, "deg", "平行带方向角" },
    { "pk_steepangle", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnPocketOpts, steepAngle)),
      30.0, 89.0, 65.0, 1, "deg", "陡/浅分流阈值" },
    { "pk_mincellw", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnPocketOpts, minCellW)),
      0.001, 1000.0, 0.0, 1, "mm", "最小胞腔宽度（0 = 按刀具有效半径派生）" },
    { "pk_fillmode", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnPocketOpts, fillMode)),
      1.0, 6.0, 1.0, 0, nullptr, "填充方式" },
    { "pk_baseref", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnPocketOpts, baseRef)),
      1.0, 3.0, 1.0, 1, nullptr, "底面基准" },
    { "pk_steepdespill", XN_PARAM_INT,
      static_cast<int32_t>(offsetof(XnPocketOpts, steepDespill)),
      0.0, 1.0, 0.0, 1, nullptr, "本次生成跑陡面组 + 浅面组两段" },
    { "pk_cornerresidual", XN_PARAM_INT,
      static_cast<int32_t>(offsetof(XnPocketOpts, cornerResidual)),
      0.0, 1.0, 1.0, 1, nullptr, "角区残料保留（交清根族清）" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入区域清除的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnPocket_DefaultOpts(XnPocketOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnPocketOpts));
    opts->pad0 = 0;
    opts->stepOver = 0.0;            // 0 = 按刀径自动派生 0.6·D
    opts->cutAngle = 0.0;
    opts->steepAngle = 65.0;
    opts->minCellW = 0.0;            // 0 = 按刀具有效半径派生
    opts->fillMode = XN_POCKET_FILL_ZIGZAG;     // 默认平行带往复
    opts->baseRef = XN_POCKET_BASE_FACE;       // 默认零件底面（切到即止）
    opts->steepDespill = 0;          // 默认单段运行
    opts->cornerResidual = 1;        // 默认角区残料保留（交清根族）
}

// ── 查询区域清除的参数描述表（借用视图） ─────────────────────────────────────
extern "C" XnStatus XnPocket_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

/// 刀路骨架的 Move 条数上限（固定容量；陡浅两段各占一段）。
constexpr int32_t kPocketMovesMax = 128;

/// 刀路骨架：段内 Move 序列的编排（**只定结构，不定坐标**）。
typedef struct XnPocketMovePlan {
    int32_t    nMoves;                   ///< 骨架内的 Move 条数
    XnMoveKind kinds[kPocketMovesMax];   ///< 每条 Move 的种类
    XnLinkKind links[kPocketMovesMax];   ///< 每条 Move 的连接标记
} XnPocketMovePlan;

// ── 逐胞填充切换判据（07 篇 §5.2：纯算术，不依赖几何） ───────────────────────
extern "C" XnStatus XnPocket_ClassifyCell(double cellWidth, double cellAngleDeg,
                                          int32_t nEdges, double stepOver,
                                          XnPocketFill* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(cellWidth) || !isfinite(cellAngleDeg) || !isfinite(stepOver)) {
        return XN_BAD_PARAM;
    }
    if (nEdges < 3) {
        return XN_BAD_PARAM;              // 边数不足 ⇒ 不是一个胞
    }
    if (stepOver > 0.0 && cellWidth >= 3.0 * stepOver) {
        *out = XN_POCKET_FILL_ZIGZAG;     // 宽胞：一条平行带即可覆盖
    } else if (cellAngleDeg >= 150.0) {
        *out = XN_POCKET_FILL_VORONOI;    // 张角大的胞：留角区用 Voronoi 更优
    } else if (nEdges >= 4 && nEdges <= 8) {
        *out = XN_POCKET_FILL_PENTA;      // 4..8 边胞：四边形元
    } else {
        *out = XN_POCKET_FILL_TETRA;      // 其余：三角元（约束 Delaunay 剖分）
    }
    return XN_OK;
}

// ── 陡/浅分流判据（面法向与刀轴夹角 > 阈值 ⇒ 陡面组） ───────────────────────
extern "C" XnStatus XnPocket_ClassifyFace(double normalDotAxis, double steepAngle,
                                          int32_t* outIsSteep)
{
    if (outIsSteep == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(normalDotAxis) || !isfinite(steepAngle)) {
        return XN_BAD_PARAM;
    }
    if (steepAngle < 0.0 || steepAngle > 180.0) {
        return XN_BAD_PARAM;
    }
    double c = normalDotAxis;
    if (c < 0.0) {
        c = -c;                          // 取绝对值：只关心夹角，不关心法向朝向
    }
    if (c > 1.0) {
        c = 1.0;
    }
    const double angle = acos(c) * 180.0 / 3.14159265358979323846;
    *outIsSteep = (angle > steepAngle) ? 1 : 0;
    return XN_OK;
}

// ── 角区判据（胞腔内切半径 < 刀具有效半径 ⇒ 角区，交清根族） ─────────────────
extern "C" XnStatus XnPocket_ClassifyCorner(double inRadius, double rTool, int32_t* outIsCorner)
{
    if (outIsCorner == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(inRadius) || !isfinite(rTool)) {
        return XN_BAD_PARAM;
    }
    *outIsCorner = (rTool > 0.0 && inRadius < rTool) ? 1 : 0;
    return XN_OK;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnPocketFill'`）。`memcpy` 只拷**对象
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

// ── 底面基准 → 语义面组（零件底面对应底面组；其余无对应面组） ────────────────
extern "C" XnFaceGroup XnPocket_BaseFaceGroup(XnPocketBase base)
{
    switch (sEnumRaw(base)) {        // **按位取值**（不读枚举值）
    case XN_POCKET_BASE_FACE:
        return XN_FACEGRP_BASE;          // 零件底面（切到即止，不切穿）
    case XN_POCKET_BASE_REGION:
    case XN_POCKET_BASE_STOCK:
    case XN_POCKET_BASE_NONE:
    default:
        return XN_FACEGRP_NONE;
    }
}

// ── 失败分类判据 ①：区域为空（区域体积 ≈ 0 / 底面基准之下无材料） ─────────────
extern "C" XnStatus XnPocket_ClassifyEmpty(double regionVolume, int32_t nCells)
{
    if (!isfinite(regionVolume)) {
        return XN_BAD_PARAM;
    }
    if (nCells <= 0 || regionVolume <= 0.0) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 失败分类判据 ②：刀具够不着（经 L1 自适应步长判据：凹面 ρ < 刀具有效半径）─
extern "C" XnStatus XnPocket_ClassifyReach(double rho, double rTool, double chordTol)
{
    XnStepOpts so;
    so.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
    so.rho = rho;
    so.rEff = rTool;
    so.chordTol = chordTol;
    so.convex = 0;                       // 凹面内偏：ρ_c = |ρ - rEff|
    double step = 0.0;
    const XnStatus st = XnStep_Adaptive(&so, &step, nullptr);
    if (st == XN_STRAT_UNREACHABLE) {
        return XN_STRAT_UNREACHABLE;
    }
    return st;
}

// ── 失败分类判据 ③：离散公差严于几何能力 ───────────────────────────────────
extern "C" XnStatus XnPocket_ClassifyTolerance(double chordTol, double geomMinTol)
{
    if (!isfinite(chordTol) || !isfinite(geomMinTol)) {
        return XN_BAD_PARAM;
    }
    if (geomMinTol > 0.0 && chordTol < geomMinTol) {
        return XN_STRAT_TOL_NOT_MET;
    }
    return XN_OK;
}

// ── 失败分类判据 ④：自检预判过切（MILD：带告警，可继续出刀路） ───────────────
extern "C" XnStatus XnPocket_ClassifyGouge(double normalDotAxis, double steepAngle,
                                           int32_t nDroppedCells, int32_t nCells)
{
    if (!isfinite(normalDotAxis) || !isfinite(steepAngle)) {
        return XN_BAD_PARAM;
    }
    int32_t isSteep = 0;
    const XnStatus st = XnPocket_ClassifyFace(normalDotAxis, steepAngle, &isSteep);
    if (st != XN_OK) {
        return st;
    }
    if (isSteep != 0) {
        return XN_STRAT_GOUGE_PREDICT;    // 陡浅分流阈值设置不当 ⇒ 切深失控
    }
    if (nCells > 0 && nDroppedCells * 2 > nCells) {
        return XN_STRAT_GOUGE_PREDICT;    // 胞腔被剔除过多 ⇒ 残料超出留量
    }
    return XN_OK;
}

// ── 切削参数求解：把本族的切宽与切深喂进 L1 速度链 ────────────────────────────
extern "C" XnStatus XnPocket_ResolveSpeed(const XnSpeedIn* base, double stepOver,
                                           double stepDown, XnSpeedOut* out)
{
    if (base == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (base->structSize != static_cast<int32_t>(sizeof(XnSpeedIn))) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(stepOver) || !isfinite(stepDown) || stepOver <= 0.0 || stepDown <= 0.0) {
        return XN_BAD_PARAM;
    }
    XnSpeedIn in = *base;                 // 机床侧的切削数据（线速/单齿进给/限值）
    in.structSize = static_cast<int32_t>(sizeof(XnSpeedIn));
    in.ae = stepOver;                    // 切宽 = 带间距
    in.ap = stepDown;                    // 切深 = 本次清除的深度
    return XnSpeed_Resolve(&in, out);
}

// ── 刀路骨架：段内 RAPID → [进刀] → 切削 → 退刀 → RAPID ─────────────────────
extern "C" XnStatus XnPocket_PlanMoves(int32_t nSteepSegs, int32_t nShallowSegs,
                                       int32_t twoStage, XnPocketMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nSteepSegs < 0 || nShallowSegs < 0) {
        return XN_BAD_PARAM;
    }
    if (nSteepSegs <= 0 && nShallowSegs <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 两段都无料可去
    }
    const int32_t nSegs = (twoStage != 0) ? (nSteepSegs + nShallowSegs) : nShallowSegs;
    const int32_t nMoves = nSegs * 4 + (twoStage != 0 ? 5 : 0);
    if (nMoves > kPocketMovesMax) {
        return XN_OVERFLOW;
    }

    int32_t i = 0;
    int32_t emitted = 0;
    const int32_t stageCount = (twoStage != 0) ? 2 : 1;
    for (int32_t s = 0; s < stageCount; ++s) {
        const int32_t n = (s == 0) ? ((twoStage != 0) ? nSteepSegs : nShallowSegs) : nShallowSegs;
        if (n <= 0) {
            continue;
        }
        out->kinds[i] = XN_MOVE_RAPID;    // 快移到本段起点
        out->links[i] = XN_LINK_NONE;
        ++i;
        out->kinds[i] = XN_MOVE_LEAD_IN;  // 进刀段
        out->links[i] = XN_LINK_NONE;
        ++i;
        for (int32_t k = 0; k < n; ++k) {
            out->kinds[i] = XN_MOVE_FEED; // 切削段
            out->links[i] = (k == 0) ? XN_LINK_CUT : XN_LINK_NONE;
            ++i;
        }
        out->kinds[i] = XN_MOVE_LEAD_OUT; // 切出
        out->links[i] = XN_LINK_NONE;
        ++i;
        out->kinds[i] = XN_MOVE_RAPID;    // 抬到安全高度
        out->links[i] = XN_LINK_RETRACT;
        ++i;
        emitted += n;
    }
    if (emitted <= 0) {
        return XN_STRAT_EMPTY_REGION;
    }
    out->nMoves = i;
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ─────────────────────────────────────
static XnStatus sValidateOpts(const XnPocketOpts* o, const XnStratCommon* c)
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
    if (!isfinite(o->stepOver) || o->stepOver < 0.0) {
        return XN_BAD_PARAM;              // 0 = 按刀径派生；负值非法
    }
    if (!isfinite(o->cutAngle) || o->cutAngle < 0.0 || o->cutAngle > 360.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->steepAngle) || o->steepAngle < 30.0 || o->steepAngle > 89.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->minCellW) || o->minCellW < 0.0) {
        return XN_BAD_PARAM;              // 0 = 按刀具有效半径派生
    }
    /* `fillMode` / `baseRef` 是**公共头里的枚举字段**（宿主可写）⇒ 按位取值再判
       （读越界的枚举对象本身即 UB，D-109 ③）。判据与错误码**一律不动**（D-102 ①）。*/
    const int32_t fillRaw = sEnumRaw(o->fillMode);
    const int32_t baseRaw = sEnumRaw(o->baseRef);
    if (fillRaw != XN_POCKET_FILL_ZIGZAG && fillRaw != XN_POCKET_FILL_VORONOI &&
        fillRaw != XN_POCKET_FILL_PENTA && fillRaw != XN_POCKET_FILL_TETRA &&
        fillRaw != XN_POCKET_FILL_STEEPLE && fillRaw != XN_POCKET_FILL_DESPILL) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (baseRaw != XN_POCKET_BASE_FACE && baseRaw != XN_POCKET_BASE_REGION &&
        baseRaw != XN_POCKET_BASE_STOCK) {
        return XN_BAD_PARAM;
    }
    if (o->steepDespill != 0 && o->steepDespill != 1) {
        return XN_BAD_PARAM;
    }
    if (o->cornerResidual != 0 && o->cornerResidual != 1) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_POCKET,
    "区域清除",
    XN_STRAT_FAMILY_POCKET,
    1u,                                         // 参数布局版本
    static_cast<int32_t>(sizeof(XnPocketOpts)), // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "区域清除需可换刀的工艺；角区残料交清根族清"
};

extern "C" const XnStrategyDesc* XnPocket_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：区域清除刀路生成（几何未接入 ⇒ 诚实桩） ──────────────────────
extern "C" XnStatus XnPocket_Generate(const void* opts, const XnStratCommon* common,
                                      XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnPocketOpts* o = static_cast<const XnPocketOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnPocketOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 区域构造：残料体与壁面求交 ⇒ 加工区域轮廓；
         ② 胞腔识别：区域的 medial-axis cell 划分 ⇒ 逐胞切换判据的输入；
         ③ 留角区定位：胞腔内切半径 ⇒ 角区（交清根族）与可清区的划分；
         ④ 扫掠体求交：残料预测的体积扣减。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：区域构造 → 胞腔识别 → 逐胞择算法 → 陡浅两段
       （同一次生成内都跑完并各自更新残料预测）→ 角区交清根族 → 发射 IR。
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
constexpr int32_t kStratRegOrdinal = 2;

extern "C" XnStatus XnStratFamily_Pocket(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnPocket_Generate,
                                              &XnPocket_StrategyDesc,
                                              nullptr);
}
