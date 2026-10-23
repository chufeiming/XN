/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ZLevel.cpp
 *  模块:   strategy（L6 刀路策略） / zlevel（等高铣策略族）
 *  职责:   等高铣的族实现：参数表与默认值、层序列规划、刀路骨架与失败分类判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **层高（dz）是本族的语义主干，不属通用层**：等高铣的定义就是"由 zTop
 *      按 dz 递推的层序列 Z_k = zTop - k·dz"（07 篇 §4.2 Step 1）——层数、层间
 *      连接、陡面分流的判据全部以 dz 为自变量。dz 一旦移出本族，算法骨架便无处
 *      安放。且"层高"在轮廓族是沿壁法向、在平行族是沿投影法向，**同名不同义**，
 *      放进通用层就是"一个字段三种含义"的静默错用（不报错、只表现为切深超限）。
 *      故：层高留族内，**层内步距**同样留族内（XY 平面内、与刀半径耦合的量，
 *      见 `ZLevel.h` 说明段）。
 *
 *      **抬刀参考面显式，且默认取工件顶面**：型腔顶面低于毛坯顶面，若隐含取
 *      加工区包围盒顶面，抬刀高度会**够不到腔口**，换刀与快移将穿过工件。
 *      故本族只表达"参考面取哪一面组"（`XN_FACEGRP_TOP` / 区域包围盒顶 / 毛坯
 *      顶），"抬多高"属通用层；默认取工件顶面（`XN_ZLEVEL_REF_TOP`）。
 *
 *      **层序列用整数递推，层数不随浮点累积漂移**（07 篇 §4.2 Step 1）：层高由
 *      `zTop - k·dz` **乘法**求得（不是逐层累减），层数由整数比较补足，故同一
 *      输入永远得到同一层数与同一层高序列（确定性要求：同输入 ⇒ 逐位相同的
 *      刀路）。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，截面提取、
 *      环偏置、面识别与扫掠体求交四项几何能力均不在链接里。凡必须做真实几何
 *      运算才能出刀路的路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写
 *      出参**——绝不产出假坐标刀路（那会让上层误以为策略已实现）。
 *      **缺的四块 XK 能力**（接上后本族要做的四件事）：
 *        ① 截面提取：`mat ∩ plane(Z_k)` ⇒ 每层闭合环集 C_k；
 *        ② 环偏置：C'_k = Offset(C_k, se - R_tool)（刀心区域）；
 *        ③ 面识别与陡面分流：面法向与刀轴夹角 > steepAngle ⇒ 移出等高面集；
 *        ④ 扫掠体求交：残料预测的体积扣减。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      层序列规划、刀路骨架的 Move 编排。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、motion/toolpath、setup/setup、strategy/common、
 *           strategy/strategy、strategy/zlevel
 *  导出:   XnZLevel_DefaultOpts、XnZLevel_AskParams
 *           （族登记锚点 XnStratFamily_ZLevel 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnZLevelOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 RAPID / FEED / LEAD_IN / LEAD_OUT / HELIX；
 *          失败路径不改写任何出参
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 0
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W58：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                    入参）——`XnStratCommon` 的 `chordTol` / `stepover` / `safeZ`
 *                    非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过 ⇒ 离散步长
 *                    与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                    零 ABI（公共头只加注释）。
 *      2026-10-19  rev1  初版（L6 策略实现组：等高铣族实现；几何段为诚实桩）
 *============================================================================*/

#include "XN/Math/Pos.h"
#include "XN/Math/Step.h"
#include "XN/Math/Speed.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"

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

// ── 参数表（借用视图；与 XnZLevelOpts 的字段一一对应） ────────────────────────
// **键名带族前缀 zl_**：参数键会出现在模板、存档与批处理变量的同一作用域里，
//   不加前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布
//   不得改名——改名等于让已存档的工艺模板静默丢参数。
// **步距与层高的绝对上界**：0.95·D 这类相对刀径的边界依赖刀具实体，而本表是
//   静态常量、拿不到刀具，故取绝对上界；相对刀径的边界在实现期按刀具校验。
static const XnParamDesc s_params[] = {
    { "zl_stepdown", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnZLevelOpts, stepDown)),
      0.001, 50.0, 0.0, 0, "mm", "层高 dz（0 = 按刀径自动派生 0.25·D）" },
    { "zl_stepover", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnZLevelOpts, stepOver)),
      0.005, 1000.0, 0.0, 0, "mm", "层内步距 se（0 = 按刀径自动派生 0.6·D）" },
    { "zl_cutangle", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnZLevelOpts, cutAngle)),
      0.0, 360.0, 0.0, 0, "deg", "扫描方向角" },
    { "zl_rampangle", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnZLevelOpts, rampAngle)),
      0.5, 15.0, 5.0, 0, "deg", "斜坡角（仅斜坡连接方式有效）" },
    { "zl_helixdiafactor",
      XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnZLevelOpts, helixDiaFactor)),
      1.2, 3.0, 1.5, 0, "×D", "螺旋下刀直径系数" },
    { "zl_steepangle", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnZLevelOpts, steepAngle)),
      30.0, 89.0, 65.0, 1, "deg", "陡面分流阈值" },
    { "zl_fillmode", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnZLevelOpts, fillMode)),
      1.0, 3.0, 1.0, 0, nullptr, "层内填充方式" },
    { "zl_linkmode", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnZLevelOpts, linkMode)),
      1.0, 3.0, 2.0, 0, nullptr, "层间连接方式" },
    { "zl_refface", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnZLevelOpts, refFace)),
      1.0, 3.0, 1.0, 1, nullptr, "抬刀/快移参考面" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入等高铣的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnZLevel_DefaultOpts(XnZLevelOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnZLevelOpts));
    opts->pad0 = 0;
    opts->stepDown = 0.0;         // 0 = 按刀径自动派生 0.25·D
    opts->stepOver = 0.0;         // 0 = 按刀径自动派生 0.6·D
    opts->cutAngle = 0.0;
    opts->rampAngle = 5.0;
    opts->helixDiaFactor = 1.5;
    opts->steepAngle = 65.0;
    opts->fillMode = XN_ZLEVEL_FILL_ZIGZAG;
    opts->linkMode = XN_ZLEVEL_LINK_HELIX;
    opts->refFace = XN_ZLEVEL_REF_TOP;      // 抬到工件顶面之上（腔口不会被越过）
}

// ── 查询等高铣的参数描述表（借用视图） ───────────────────────────────────────
extern "C" XnStatus XnZLevel_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 层序列的输入（层数与层高由它唯一决定） ───────────────────────────────────
typedef struct XnZLevelLayerInput {
    double zTop;    ///< 区域顶面 Z（mm）
    double zFloor;  ///< 区域底面 Z（mm）
    double dz;      ///< 层高（mm；> 0）
} XnZLevelLayerInput;

/// 单层刀路骨架的 Move 条数上限（固定容量；层内刀轨条数由区域宽度决定）。
constexpr int32_t kZLevelMovesMax = 64;

/// 刀路骨架：单层的 Move 序列编排（**只定结构，不定坐标**）。
typedef struct XnZLevelMovePlan {
    int32_t    nMoves;                    ///< 骨架内的 Move 条数
    XnMoveKind kinds[kZLevelMovesMax];    ///< 每条 Move 的种类
    XnLinkKind links[kZLevelMovesMax];    ///< 每条 Move 的连接标记
} XnZLevelMovePlan;

// ── 层序列规划：Z_k = zTop - k·dz（乘法递推 ⇒ 无浮点累积漂移） ────────────────
extern "C" XnStatus XnZLevel_PlanLayers(const XnZLevelLayerInput* in, double* zOut,
                                        int32_t cap, int32_t* n)
{
    if (in == nullptr || zOut == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(in->zTop) || !isfinite(in->zFloor) || !isfinite(in->dz)) {
        return XN_BAD_PARAM;
    }
    if (!(in->dz > 0.0)) {
        return XN_BAD_PARAM;              // 层高必须为正
    }
    const double h = in->zTop - in->zFloor;
    if (!(h > 0.0)) {
        return XN_STRAT_EMPTY_REGION;     // 顶面不高于底面 ⇒ 无层可去
    }
    /* 层数：先取整除，再用乘法比较补足最后一层（不靠累加，故不漂移）。 */
    const double ratio = h / in->dz;
    if (!isfinite(ratio) || ratio > 1.0e6) {
        return XN_BAD_PARAM;              // 层数失控（层高过小 / 区域过高）
    }
    int32_t kMax = static_cast<int32_t>(floor(ratio));
    if (kMax < 0) {
        kMax = 0;
    }
    if (static_cast<double>(kMax) * in->dz < h) {
        kMax += 1;
    }
    const int32_t nLayers = kMax + 1;     // k = 0..K
    if (cap < nLayers) {
        return XN_OVERFLOW;               // 容量不足：调用方按失败码处理
    }
    for (int32_t k = 0; k < nLayers; ++k) {
        zOut[k] = in->zTop - static_cast<double>(k) * in->dz;
    }
    *n = nLayers;
    return XN_OK;
}

// ── 单层刀路骨架：RAPID → [进刀] → 切削段 → 退刀 → RAPID ─────────────────────
extern "C" XnStatus XnZLevel_PlanLayerMoves(int32_t nBands, XnZLevelLink linkMode,
                                            XnZLevelMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nBands <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 层内无刀轨 ⇒ 该层无材料可去
    }
    if (linkMode != XN_ZLEVEL_LINK_RAMP && linkMode != XN_ZLEVEL_LINK_HELIX &&
        linkMode != XN_ZLEVEL_LINK_PLUNGE) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    const int32_t nMoves = nBands + 4;    // 快移 + 进刀 + 切削 + 退刀 + 抬刀
    if (nMoves > kZLevelMovesMax) {
        return XN_OVERFLOW;
    }

    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;        // 快移到本层起点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    if (linkMode == XN_ZLEVEL_LINK_HELIX) {
        out->kinds[i] = XN_MOVE_HELIX;    // 螺旋下刀（进刀段即螺旋段）
        out->links[i] = XN_LINK_NONE;
        ++i;
    } else if (linkMode == XN_ZLEVEL_LINK_RAMP) {
        out->kinds[i] = XN_MOVE_LEAD_IN;  // 斜坡进刀
        out->links[i] = XN_LINK_NONE;
        ++i;
    } else {
        out->kinds[i] = XN_MOVE_FEED;     // 直插（单点进给；仅平底刀带中心刃可用）
        out->links[i] = XN_LINK_NONE;
        ++i;
    }
    for (int32_t b = 0; b < nBands; ++b) {
        out->kinds[i] = XN_MOVE_FEED;     // 层内切削段
        out->links[i] = (b == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_LEAD_OUT;     // 切出
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;        // 抬到层间安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;

    out->nMoves = i;
    return XN_OK;
}

// ── 失败分类判据 ①：区域为空（层高序列为空 / 区域高差 <= 0） ─────────────────
extern "C" XnStatus XnZLevel_ClassifyEmpty(double zTop, double zFloor, int32_t nLayers)
{
    if (!isfinite(zTop) || !isfinite(zFloor)) {
        return XN_BAD_PARAM;
    }
    if (!(zTop - zFloor > 0.0) || nLayers <= 0) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 失败分类判据 ②：刀具够不着（经 L1 自适应步长判据：凹面 ρ < 刀具有效半径）─
extern "C" XnStatus XnZLevel_ClassifyReach(double rho, double rTool, double chordTol)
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
        return XN_STRAT_UNREACHABLE;      // 换更小的刀，或把该角区交清根族
    }
    return st;                            // 退化等其余情形按 L1 的判定原样返回
}

// ── 失败分类判据 ③：离散公差严于几何能力 ───────────────────────────────────
extern "C" XnStatus XnZLevel_ClassifyTolerance(double chordTol, double geomMinTol)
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
extern "C" XnStatus XnZLevel_ClassifyGouge(double stepDown, double toolApMax,
                                           double rampAngle)
{
    if (!isfinite(stepDown) || !isfinite(toolApMax) || !isfinite(rampAngle)) {
        return XN_BAD_PARAM;
    }
    if (toolApMax > 0.0 && stepDown > toolApMax) {
        return XN_STRAT_GOUGE_PREDICT;    // 层高超出刀具额定切深
    }
    if (rampAngle > 0.0 && rampAngle < 1.0) {
        return XN_STRAT_GOUGE_PREDICT;    // 斜坡角过小 ⇒ 侧滑
    }
    return XN_OK;
}

// ── 抬刀参考面 → 语义面组（显式映射；型腔顶面低于毛坯顶面） ──────────────────
extern "C" XnFaceGroup XnZLevel_RefFaceGroup(XnZLevelRef refFace)
{
    switch (refFace) {
    case XN_ZLEVEL_REF_TOP:
        return XN_FACEGRP_TOP;           // 工件顶面（推荐）
    case XN_ZLEVEL_REF_REGION:
        return XN_FACEGRP_NONE;          // 区域包围盒顶面（无对应面组）
    case XN_ZLEVEL_REF_STOCK:
        return XN_FACEGRP_NONE;          // 毛坯顶面（无对应面组）
    case XN_ZLEVEL_REF_NONE:
    default:
        return XN_FACEGRP_NONE;
    }
}

// ── 切削参数求解：把本族的切宽与切深喂进 L1 速度链 ────────────────────────────
extern "C" XnStatus XnZLevel_ResolveSpeed(const XnSpeedIn* base, double stepOver,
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
    in.ae = stepOver;                    // 切宽 = 层内步距
    in.ap = stepDown;                    // 切深 = 层高
    return XnSpeed_Resolve(&in, out);
}

// ── 参数校验（纯算术：不依赖任何几何量） ─────────────────────────────────────
static XnStatus sValidateOpts(const XnZLevelOpts* o, const XnStratCommon* c)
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
    if (!isfinite(o->stepDown) || o->stepDown < 0.0) {
        return XN_BAD_PARAM;              // 0 = 按刀径派生；负值非法
    }
    if (!isfinite(o->stepOver) || o->stepOver < 0.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->cutAngle) || o->cutAngle < 0.0 || o->cutAngle > 360.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->rampAngle) || o->rampAngle < 0.5 || o->rampAngle > 15.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->helixDiaFactor) || o->helixDiaFactor < 1.2 || o->helixDiaFactor > 3.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->steepAngle) || o->steepAngle < 30.0 || o->steepAngle > 89.0) {
        return XN_BAD_PARAM;
    }
    const int32_t fillRaw = sEnumRaw(o->fillMode);      // **按位取值**（不读枚举值）
    const int32_t linkRaw = sEnumRaw(o->linkMode);
    const int32_t refRaw = sEnumRaw(o->refFace);
    if (fillRaw != XN_ZLEVEL_FILL_ZIGZAG && fillRaw != XN_ZLEVEL_FILL_SPIRAL &&
        fillRaw != XN_ZLEVEL_FILL_PARALLEL) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (linkRaw != XN_ZLEVEL_LINK_RAMP && linkRaw != XN_ZLEVEL_LINK_HELIX &&
        linkRaw != XN_ZLEVEL_LINK_PLUNGE) {
        return XN_BAD_PARAM;
    }
    if (refRaw != XN_ZLEVEL_REF_TOP && refRaw != XN_ZLEVEL_REF_REGION &&
        refRaw != XN_ZLEVEL_REF_STOCK) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_ZLEVEL,
    "等高铣",
    XN_STRAT_FAMILY_ZLEVEL,
    1u,                                              // 参数布局版本
    static_cast<int32_t>(sizeof(XnZLevelOpts)),      // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "等高铣需平底或圆角铣刀；螺旋下刀需刀具带中心刃"
};

extern "C" const XnStrategyDesc* XnZLevel_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：等高铣刀路生成（几何未接入 ⇒ 诚实桩） ────────────────────────
extern "C" XnStatus XnZLevel_Generate(const void* opts, const XnStratCommon* common,
                                      XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnZLevelOpts* o = static_cast<const XnZLevelOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnZLevelOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 截面提取：mat ∩ plane(Z_k) ⇒ 每层闭合环集 C_k；
         ② 环偏置：C'_k = Offset(C_k, se - R_tool)（刀心区域，se < R 时内缩）；
         ③ 面识别与陡面分流：面法向与刀轴夹角 > steepAngle ⇒ 移出等高面集；
         ④ 扫掠体求交：残料预测的体积扣减（预测更新，predicted = 1）。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：层序列规划 → 逐层截面与偏置 → 层内填充 →
       层间连接（螺旋 / 斜坡 / 插入）→ 发射 IR → 残料预测更新。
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
constexpr int32_t kStratRegOrdinal = 0;

extern "C" XnStatus XnStratFamily_ZLevel(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnZLevel_Generate,
                                              &XnZLevel_StrategyDesc,
                                              nullptr);
}
