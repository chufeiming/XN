/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Parallel.cpp
 *  模块:   strategy（L6 刀路策略） / parallel（平行加工策略族）
 *  职责:   平行加工的族实现：投影平面、带方向、刀路骨架、失败分类与前置判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **"平行"只在某个平面内成立，故投影平面必须显式**。隐含取 XY 平面的
 *      做法在斜面加工里会**静默产出方向错误的刀路**：带的走向贴着零件的等高
 *      线走而不是贴着投影平面的等距线走，切宽随之沿面变化，工件上留下一条
 *      宽窄不匀的刀痕——而这一切不产生任何错误码。故本族强制给出两个向量：
 *      平面法向（投影平面的姿态）与平面内参考方向（带方向角的角度零点载体），
 *      二者必须正交，非法即 `XN_BAD_PARAM`。
 *      给参考方向而不是只给法向，是为了让角度零点**没有退化情形**：若改用
 *      "全局 +X 在平面内的投影"作零点，+X 与法向近乎平行时零点会跳变，同一
 *      批零件的刀路方向会随姿态微调而翻转。
 *
 *      **切削方向必须相对残料判定**：平行粗加工里残料是加工过程中不断变化的
 *      量，先前刀路切掉的部分使残料边界与零件外形不再重合。若按外形定向，
 *      刀具会在某一段"切离"残料（朝着残料的反方向推进），在残料边缘留下一圈
 *      立壁。故本族用取向枚举表达三种选择：自动（按残料梯度定向）、强制顺铣、
 *      强制逆铣。**自动定向依赖残料模型处于可用状态；残料不可用时必须显式
 *      降级为顺铣或逆铣，不得静默取常量**——该判据由统一入口在分派前核对。
 *
 *      **步距与层高在本族是"投影平面内"与"沿投影法向"两个方向的量**：与等高族
 *      （XY 平面内的步距、Z 向层高）**同名不同义**，故各自族内定义。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，投影交集求取、
 *      面的投影与残料梯度查询均不在链接里。凡必须做真实几何运算才能出刀路的
 *      路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写出参**——绝不产出假
 *      坐标刀路。
 *      **缺的三块 XK 能力**（接上后本族要做的三件事）：
 *        ① 目标面组的投影：面 → 投影平面内的二维轮廓与投影法向；
 *        ② 投影交集求取：轮廓 ∩ 轮廓 ⇒ 可投影区域（空 ⇒ 区域不可达/为空）；
 *        ③ 残料梯度查询：按残料模型的主方向定向（自动取向的数据来源）。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      带方向求解、刀路骨架的 Move 编排、前置条件核对。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、math/step、math/speed、motion/toolpath、setup/setup、
 *           strategy/common、strategy/strategy、strategy/parallel
 *  导出:   XnParallelStrat_DefaultOpts、XnParallelStrat_AskParams
 *           （族登记锚点 XnStratFamily_Parallel 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnParallelStratOpts)；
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
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 1
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W60：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-19  rev1  初版（L6 策略实现组：平行加工族实现；几何段为诚实桩）
 *============================================================================*/

#include "XN/Math/Pos.h"
#include "XN/Math/Step.h"
#include "XN/Math/Speed.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Parallel.h"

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

// ── 参数表（借用视图；与 XnParallelStratOpts 的字段一一对应） ──────────────────
// **键名带族前缀 pl_**：参数键会出现在模板、存档与批处理变量的同一作用域里，
//   不加前缀会让两个策略族的同名键互相遮蔽。
//   （07 篇 §14.1 的参数表纪律）。
static const XnParamDesc s_params[] = {
    { "pl_planenormal", XN_PARAM_VEC3,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, planeNormal)),
      0.0, 0.0, 0.0, 0, nullptr, "投影平面法向（单位向量）" },
    { "pl_planeref", XN_PARAM_VEC3,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, planeRef)),
      0.0, 0.0, 0.0, 0, nullptr, "平面内参考方向（单位向量，带方向角的零点）" },
    { "pl_cutangle", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, cutAngle)),
      0.0, 360.0, 0.0, 0, "deg", "带方向角" },
    { "pl_stepover", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, stepOver)),
      0.005, 1000.0, 0.0, 0, "mm", "带间距（投影平面内；0 = 按刀径派生 0.6·D）" },
    { "pl_stepdown", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, stepDown)),
      0.001, 50.0, 0.0, 0, "mm", "层高（沿投影法向；0 = 按刀径派生 0.25·D）" },
    { "pl_bidirectional", XN_PARAM_INT,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, bidirectional)),
      0.0, 1.0, 1.0, 0, nullptr, "双向往复（0 = 单向，每刀退回）" },
    { "pl_dirmode", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, dirMode)),
      1.0, 3.0, 1.0, 2, nullptr, "切削方向相对残料的取向" },
    { "pl_faceset", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnParallelStratOpts, faceSet)),
      1.0, 3.0, 1.0, 1, nullptr, "目标面组" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入平行加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnParallelStrat_DefaultOpts(XnParallelStratOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnParallelStratOpts));
    opts->pad0 = 0;
    opts->planeNormal.x = 0.0;         // 默认投影平面 = XY
    opts->planeNormal.y = 0.0;
    opts->planeNormal.z = 1.0;
    opts->planeRef.x = 1.0;            // 平面内参考方向 = +X（角度零点载体）
    opts->planeRef.y = 0.0;
    opts->planeRef.z = 0.0;
    opts->cutAngle = 0.0;
    opts->stepOver = 0.0;              // 0 = 按刀径自动派生 0.6·D
    opts->stepDown = 0.0;              // 0 = 按刀径自动派生 0.25·D
    opts->bidirectional = 1;           // 默认双向往复（无空行程）
    opts->dirMode = XN_PARALLEL_DIR_AUTO;
    opts->faceSet = XN_PARALLEL_FACE_AUTO;
}

// ── 查询平行加工的参数描述表（借用视图） ─────────────────────────────────────
extern "C" XnStatus XnParallelStrat_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 带方向求解的输入（投影平面姿态 + 角度零点） ───────────────────────────────
typedef struct XnParallelBandInput {
    XnVec3 planeNormal;  ///< 投影平面法向（单位向量）
    XnVec3 planeRef;     ///< 平面内参考方向（单位向量）
    double cutAngle;     ///< 带方向角（deg；绕平面法向，自参考方向起算）
} XnParallelBandInput;

/// 单层（单投影平面内）刀路骨架的 Move 条数上限（固定容量）。
constexpr int32_t kParallelMovesMax = 64;

/// 刀路骨架：带序列的 Move 编排（**只定结构，不定坐标**）。
typedef struct XnParallelMovePlan {
    int32_t    nMoves;                    ///< 骨架内的 Move 条数
    XnMoveKind kinds[kParallelMovesMax];  ///< 每条 Move 的种类
    XnLinkKind links[kParallelMovesMax];  ///< 每条 Move 的连接标记
} XnParallelMovePlan;

// ── 带方向与带法向求解（纯向量运算；不依赖任何几何数据） ─────────────────────
extern "C" XnStatus XnParallelStrat_BandDir(const XnParallelBandInput* in,
                                             XnVec3* outDir, XnVec3* outBandNormal)
{
    if (in == nullptr || outDir == nullptr || outBandNormal == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(in->cutAngle) || !isfinite(in->planeNormal.x) ||
        !isfinite(in->planeNormal.y) || !isfinite(in->planeNormal.z) ||
        !isfinite(in->planeRef.x) || !isfinite(in->planeRef.y) || !isfinite(in->planeRef.z)) {
        return XN_BAD_PARAM;
    }
    XnAxis n = in->planeNormal;
    const XnStatus stN = XnAxis_Normalize(&n);
    if (stN != XN_OK) {
        return XN_BAD_PARAM;              // 零长法向 ⇒ 投影平面无定义
    }
    XnAxis r = in->planeRef;
    const XnStatus stR = XnAxis_Normalize(&r);
    if (stR != XN_OK) {
        return XN_BAD_PARAM;              // 零长参考方向 ⇒ 角度零点无定义
    }
    const double dot = n.x * r.x + n.y * r.y + n.z * r.z;
    if (fabs(dot) > 1.0e-9) {
        return XN_BAD_PARAM;              // 法向与参考方向必须正交（契约要求显式）
    }
    /* 带方向 = 参考方向绕法向旋转 cutAngle；带法向 = 法向 × 带方向。 */
    const double ca = cos(in->cutAngle * 3.14159265358979323846 / 180.0);
    const double sa = sin(in->cutAngle * 3.14159265358979323846 / 180.0);
    const double nx = n.y * r.z - n.z * r.y;
    const double ny = n.z * r.x - n.x * r.z;
    const double nz = n.x * r.y - n.y * r.x;
    outDir->x = r.x * ca + nx * sa;
    outDir->y = r.y * ca + ny * sa;
    outDir->z = r.z * ca + nz * sa;
    outBandNormal->x = n.y * outDir->z - n.z * outDir->y;
    outBandNormal->y = n.z * outDir->x - n.x * outDir->z;
    outBandNormal->z = n.x * outDir->y - n.y * outDir->x;
    return XN_OK;
}

// ── 刀路骨架：RAPID → [进刀] → 带切削 → 退刀 → RAPID ─────────────────────────
extern "C" XnStatus XnParallelStrat_PlanBandMoves(int32_t nBands, int32_t bidirectional,
                                                   XnParallelMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nBands <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 投影交集为空 ⇒ 无带可排
    }
    const int32_t nMoves = bidirectional != 0 ? (nBands + 4) : (2 * nBands + 4);
    if (nMoves > kParallelMovesMax) {
        return XN_OVERFLOW;
    }

    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;        // 快移到本带起点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_LEAD_IN;      // 进刀段（切入材料前的过渡）
    out->links[i] = XN_LINK_NONE;
    ++i;
    for (int32_t b = 0; b < nBands; ++b) {
        out->kinds[i] = XN_MOVE_FEED;     // 带的切削段
        out->links[i] = (b == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
        if (bidirectional == 0) {
            /* 单向：每刀必须抬刀退回空程（工时近乎翻半，换取切深一致、换向无冲击）。 */
            out->kinds[i] = XN_MOVE_RAPID;
            out->links[i] = XN_LINK_RETRACT;
            ++i;
        }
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

// ── 失败分类判据 ①：区域为空（投影交集为空 / 一条带都排不下） ─────────────────
extern "C" XnStatus XnParallelStrat_ClassifyEmpty(int32_t nBands, double regionWidth,
                                                   double stepOver)
{
    if (!isfinite(regionWidth) || !isfinite(stepOver)) {
        return XN_BAD_PARAM;
    }
    if (nBands <= 0) {
        return XN_STRAT_EMPTY_REGION;
    }
    if (stepOver > 0.0 && regionWidth < stepOver) {
        return XN_STRAT_EMPTY_REGION;     // 步距大于区域宽度 ⇒ 无带可排
    }
    return XN_OK;
}

// ── 失败分类判据 ②：刀具够不着（经 L1 自适应步长判据：凹面 ρ < 刀具有效半径）─
extern "C" XnStatus XnParallelStrat_ClassifyReach(double rho, double rTool, double chordTol)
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
        return XN_STRAT_UNREACHABLE;      // 刀尖过不去 ⇒ 换更小的刀
    }
    return st;                            // 退化等其余情形按 L1 的判定原样返回
}

// ── 失败分类判据 ③：离散公差严于几何能力 ───────────────────────────────────
extern "C" XnStatus XnParallelStrat_ClassifyTolerance(double chordTol, double geomMinTol)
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
extern "C" XnStatus XnParallelStrat_ClassifyGouge(double projNormalDotFaceNormal)
{
    if (!isfinite(projNormalDotFaceNormal)) {
        return XN_BAD_PARAM;
    }
    /* 投影法向与实际面法向夹角过大 ⇒ 切深失控（与等高族的陡面判据同源）。 */
    if (fabs(projNormalDotFaceNormal) < 0.4226) {   // cos 65°
        return XN_STRAT_GOUGE_PREDICT;
    }
    return XN_OK;
}

// ── 切削参数求解：把本族的切宽与切深喂进 L1 速度链 ────────────────────────────
extern "C" XnStatus XnParallelStrat_ResolveSpeed(const XnSpeedIn* base, double stepOver,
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
    in.ap = stepDown;                    // 切深 = 沿投影法向的层高
    return XnSpeed_Resolve(&in, out);
}

// ── 参数校验（纯算术：不依赖任何几何量） ─────────────────────────────────────
static XnStatus sValidateOpts(const XnParallelStratOpts* o, const XnStratCommon* c)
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
    if (!isfinite(o->cutAngle) || o->cutAngle < 0.0 || o->cutAngle > 360.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->stepOver) || o->stepOver < 0.0) {
        return XN_BAD_PARAM;              // 0 = 按刀径派生；负值非法
    }
    if (!isfinite(o->stepDown) || o->stepDown < 0.0) {
        return XN_BAD_PARAM;
    }
    if (o->bidirectional != 0 && o->bidirectional != 1) {
        return XN_BAD_PARAM;
    }
    const int32_t dirModeRaw = sEnumRaw(o->dirMode);    // **按位取值**（不读枚举值）
    const int32_t faceSetRaw = sEnumRaw(o->faceSet);
    if (dirModeRaw != XN_PARALLEL_DIR_AUTO && dirModeRaw != XN_PARALLEL_DIR_CLIMB &&
        dirModeRaw != XN_PARALLEL_DIR_CONVENTIONAL) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (faceSetRaw != XN_PARALLEL_FACE_AUTO && faceSetRaw != XN_PARALLEL_FACE_MACH &&
        faceSetRaw != XN_PARALLEL_FACE_WALL) {
        return XN_BAD_PARAM;
    }
    /* 投影平面必须显式且自洽：法向与参考方向均为单位向量且互相正交。 */
    XnParallelBandInput bi;
    bi.planeNormal = o->planeNormal;
    bi.planeRef = o->planeRef;
    bi.cutAngle = o->cutAngle;
    XnVec3 dir;
    XnVec3 bandNormal;
    const XnStatus stBand = XnParallelStrat_BandDir(&bi, &dir, &bandNormal);
    if (stBand != XN_OK) {
        return stBand;                    // 平面姿态非法（退化或不正交）
    }
    return XN_OK;
}

// ── 前置条件核对（由统一入口在分派前调用） ───────────────────────────────────
// **自动取向依赖残料模型**：残料不可用时不得静默取常量方向，必须显式降级为
//   顺铣或逆铣，故此处直接判为参数非法。
extern "C" XnStatus XnParallelStrat_CheckPre(const void* opts, int32_t hasStock)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnParallelStratOpts* o = static_cast<const XnParallelStratOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnParallelStratOpts))) {
        return XN_BAD_PARAM;
    }
    if (sEnumRaw(o->dirMode) == XN_PARALLEL_DIR_AUTO && hasStock == 0) {
        return XN_BAD_PARAM;              // 残料不可用 ⇒ 须显式指定顺铣或逆铣
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_PARALLEL,
    "平行加工",
    XN_STRAT_FAMILY_PARALLEL,
    1u,                                                  // 参数布局版本
    static_cast<int32_t>(sizeof(XnParallelStratOpts)),  // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "平行加工需显式给出投影平面法向与平面内参考方向"
};

extern "C" const XnStrategyDesc* XnParallelStrat_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：平行加工刀路生成（几何未接入 ⇒ 诚实桩） ──────────────────────
extern "C" XnStatus XnParallelStrat_Generate(const void* opts, const XnStratCommon* common,
                                             XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnParallelStratOpts* o = static_cast<const XnParallelStratOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnParallelStratOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下三步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 目标面组的投影：面 ⇒ 投影平面内的二维轮廓与投影法向；
         ② 投影交集求取：轮廓 ∩ 轮廓 ⇒ 可投影区域（空 ⇒ 区域为空/不可达）；
         ③ 残料梯度查询：按残料模型主方向定向（自动取向的数据来源）。
       三者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：带方向求解 → 投影区域求交 → 逐带排布 →
       单向/双向编排 → 发射 IR → 残料预测更新。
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
constexpr int32_t kStratRegOrdinal = 1;

extern "C" XnStatus XnStratFamily_Parallel(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnParallelStrat_Generate,
                                              &XnParallelStrat_StrategyDesc,
                                              &XnParallelStrat_CheckPre);
}
