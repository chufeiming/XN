/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Entry.cpp
 *  模块:   motion（L7 运动合成） / entry（进退刀构造）
 *  职责:   进刀与退刀段的构造实现：四法几何构造、刀具半径约束与可失败语义
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **进退刀是崩刀率的第一因子**（《08 篇》§1）：同一个型腔，进刀构造得好
 *      刀具受力均匀，构造得差刀具在切入瞬间就折。策略层（L6）只决定"从哪里进、
 *      往哪里出"，**怎么进**属刀轨工程，归本层。
 *
 *      **四种构造**（§3.1）：① 插入（沿负刀轴直插）；② 斜坡（直线下降，倾角
 *      α）；③ 螺旋（圆弧 + 轴向同步推进，半径 ρ ≥ 1.2R）；④ 圆弧（平面圆弧 +
 *      轴向下降，弧角 ψ）。退刀沿用同一构造，按镜像位移执行。
 *
 *      **"装不下"必须显式失败**：螺旋半径小于 1.2R 时外圈先切到硬料；斜坡角
 *      超过刀具的犁削能力上限时刀刃被"犁"而不是"切"。这些**不能悄悄降级**——
 *      悄悄降级会让崩刀率在事后统计里表现为"策略问题"，而根因在合成层。故本
 *      层给出 `XN_MOTION_LEAD_INFEASIBLE`（状态）+ `XnEntryFault`（分类）两级
 *      定位；调用方显式打开 `allowFallback` 时才降级为直线插入，且**降级事实写
 *      入 `fault`**（不静默）。
 *
 *      **只读输入、只写输出**：本层从不改写输入流，故失败不会留下半改的 IR；
 *      但输出流可能已含部分 Move，调用方须按 Arena 整体回滚纪律丢弃它。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **螺旋/圆弧进刀的终点几何不自洽**：`XnMove` 的圆弧字段（center /
 *         radius / arcPlane / arcFull）只能表达**等半径的圆柱面螺旋**——其终点
 *         位于半径 ρ 处而**不在刀轴上**；而冻结头要求进刀 Move 的 `pt` 是
 *         "切削主体的首点"（在刀轴上）。二者不可同时满足。本实现按**冻结头**
 *         写 `pt`（轴上的主体首点），圆弧字段按"以刀轴为轴的圆柱螺旋"填写，
 *         并把该不自洽登记在此：IR 缺"螺旋起止方位角/螺距"字段。待裁：给 IR
 *         追加螺距与起始方位角字段，或改约定（`pt` 写螺旋终点）。
 *      ② **斜坡角上限公式与默认角不自洽**：《08 篇》§3.2 与 `Entry.h` 的
 *         @note 给出 α ≤ 2·arctan(fz_max / 2R)，而 `XnEntry_Default` 的默认
 *         `rampAngleDeg` 是 5°。对常见刀具（fz_max ≈ 0.05 mm/z、R ≈ 5 mm）
 *         该上限仅约 0.57°，故**默认选项下的斜坡进刀几乎必然被判 ANGLE 不
 *         可行**。本实现按公式**字面执行**（不擅自放宽——放宽会让"犁削"这一
 *         崩刀机理失去拦截），并把冲突登记待裁：公式的量纲/口径有误（如应为
 *         fz_max·n/R），还是默认值应下调。
 *      ③ **切深比例校验的"名义切深"来源**：`Entry.h` 要求"进刀在材料中的瞬时
 *         切深 ≤ 名义切深的 50%"，而名义切深只能由调用方经 `opts->stepDown`
 *         给出（<= 0 表示未知、跳过校验）。本实现按此执行：未知即跳过（不
 *         代为猜测切深）。
 *      ④ **退刀段的镜像口径**：冻结头只说"与进刀段同构"，未定义退刀的几何。
 *         本实现取**位移镜像**：退刀的位移向量 = 进刀的位移向量（A − P0），
 *         施于切削主体的末点 Pc 上（E = Pc + (A − P0)）——对插入进刀即纯轴向
 *         抬刀，对斜坡即"上抬 + 反向退出"。待裁：明确退刀是否应沿切削方向的
 *         延长线（切出）而非镜像。
 *      ⑤ **收缩预算的"写出需求数"无处落地**：工程纪律要求 `XN_OVERFLOW` 必须
 *         写出需求数，但本入口无承载该数的出参。待裁同 `Smooth.cpp` 缺口 ⑤。
 *      ⑥ **刀轴夹角约束在本构造下恒为 0**：`Entry.h` 要求"进刀段内的刀轴夹角
 *         不得超过 `maxAxisTiltDeg`"，但本层构造的进刀段**整体沿用切削主体的
 *         刀轴**（单一姿态），段内夹角恒为 0 ⇒ 该约束在本构造下**不产生约束
 *         作用**。本实现仍显式计算并校验（值恒为 0），把"约束空转"登记待裁。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、tool/tool、motion/toolpath、motion/entry
 *  导出:   XnEntry_Default / _Build / _LeadLength
 *  不变量: 产出流满足《08 篇》§2.2 的 R1/R2/R3；进退刀段与切削主体邻接；
 *          `jointValid` 恒为 0；`tool`/`comp`/`rpm` 沿用切削主体
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L7 运动合成实现组：进退刀四法构造与失败语义）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Motion/Entry.h"

#include <math.h>

namespace {

// ── 常量 ──────────────────────────────────────────────────────────────────
constexpr double kPi        = 3.14159265358979323846;  ///< 圆周率
constexpr double kDegPerRad = 57.29577951308232087680;  ///< 弧度转度
constexpr double kTinyEps   = 1e-12;  ///< 方向退化判据
constexpr double kPlaneEps  = 1e-6;   ///< 平面判别（刀轴与机床轴的平行度）
constexpr double kHelixMin  = 1.2;    ///< 螺旋半径下限系数（ρ ≥ 1.2R）

// ── 向量工具 ──────────────────────────────────────────────────────────────
/// 三维向量长度
double sLen(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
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

// ── kind 判别 ────────────────────────────────────────────────────────────
/// 快移/停留类 kind
bool sIsHoldKind(XnMoveKind kind)
{
    return kind == XN_MOVE_RAPID || kind == XN_MOVE_DWELL;
}

/// 参与切削的 kind
bool sIsCutting(XnMoveKind kind)
{
    return !sIsHoldKind(kind);
}

// ── 刀具的有效角半径（与 L2 刀具库同口径）────────────────────────────────
double sToolRadius(const XnTool& tool)
{
    double r = tool.dia * 0.5;
    if (tool.geom == XN_GEOM_BULL || tool.geom == XN_GEOM_BALL ||
        tool.geom == XN_GEOM_SPHERE) {
        r = tool.cornerR;
    }
    return r + tool.wearR;
}

/// 该刀具是否带中心刃（可做插入进刀）
///
/// @note 盘铣刀（`XN_GEOM_DISC`）与圆环面成形刀（`XN_GEOM_TORUS`）的中心是空的
///       （或非切削刃），沿刀轴直插会"啃"工件边沿 ⇒ 插入进刀不适用。
bool sHasCenterEdge(const XnTool& tool)
{
    return tool.geom != XN_GEOM_DISC && tool.geom != XN_GEOM_TORUS;
}

// ── 刀轴所在平面对应的机床基准面（螺旋/圆弧进刀要求可表达）──────────────
///
/// @return true = 刀轴平行于某机床基准轴（弧平面可由基准面表达）
bool sMachinePlaneForAxis(const XnAxis& z, XnArcPlane* plane)
{
    const double ax = fabs(z.x);
    const double ay = fabs(z.y);
    const double az = fabs(z.z);
    if (az >= 1.0 - kPlaneEps) {
        *plane = XN_ARC_XY;
        return true;
    }
    if (ay >= 1.0 - kPlaneEps) {
        *plane = XN_ARC_XZ;
        return true;
    }
    if (ax >= 1.0 - kPlaneEps) {
        *plane = XN_ARC_YZ;
        return true;
    }
    return false;
}

/// 与刀轴垂直的确定性单位向量（用于在无进刀方向时取默认方向）
///
/// @note 取"与刀轴最不平行的坐标轴"与刀轴的叉积 ⇒ 结果**只依赖刀轴**，故
///       同一输入必得同一输出（P6）。
bool sPerpDir(const XnAxis& z, XnVec3* out)
{
    XnVec3 helper = {0.0, 0.0, 1.0};
    const double ax = fabs(z.x);
    const double ay = fabs(z.y);
    const double az = fabs(z.z);
    if (ax <= ay && ax <= az) {
        helper.x = 1.0;
    } else if (ay <= az) {
        helper.y = 1.0;
    } else {
        helper.z = 1.0;
    }
    return sUnit(sCross(z, helper), out);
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

/// 进刀的水平方向（垂直于刀轴）
///
/// @param[in]  opts   进退刀选项
/// @param[in]  z      刀轴（单位向量）
/// @param[in]  travel 切削主体的行进方向（可为零向量 ⇒ 退回确定性垂线）
/// @param[out] h      接收水平方向（单位向量）
///
/// @return true = 取得方向
bool sEntryHorizDir(const XnEntryOpts* opts, const XnAxis& z, const XnVec3& travel,
                    XnVec3* h)
{
    if (opts->hasEntryDir != 0) {
        // 调用方给定的方向须投影到与刀轴垂直的平面内
        const double d = opts->entryDir.x * z.x + opts->entryDir.y * z.y +
                         opts->entryDir.z * z.z;
        const XnVec3 proj = {opts->entryDir.x - d * z.x,
                             opts->entryDir.y - d * z.y,
                             opts->entryDir.z - d * z.z};
        return sUnit(proj, h);
    }
    // 默认取切削主体的行进方向在水平面内的投影
    const double d = travel.x * z.x + travel.y * z.y + travel.z * z.z;
    const XnVec3 proj = {travel.x - d * z.x, travel.y - d * z.y, travel.z - d * z.z};
    if (sUnit(proj, h)) {
        return true;
    }
    return sPerpDir(z, h);
}

/// 螺旋/圆弧进刀的螺距（按整数圈数调整，避免尾圈碎弧）
///
/// @note 《08 篇》§3.1：螺距 p = stepDown / ceil(stepDown / dzPerTurn)——整数圈
///       数使末圈不下沉半圈（"不得产生 < 5° 的碎弧"）。
double sAdjustedPitch(double depth, double pitchTarget, int32_t* turns)
{
    int32_t n = static_cast<int32_t>(ceil(depth / pitchTarget));
    if (n < 1) {
        n = 1;
    }
    *turns = n;
    return depth / static_cast<double>(n);
}

/// 螺旋/圆弧进刀的路径长（与 `XnEntry_LeadLength` 的口径一致）
double sHelixLength(int32_t turns, double rho, double pitch)
{
    const double circ = 2.0 * kPi * rho;
    return static_cast<double>(turns) * sqrt(circ * circ + pitch * pitch);
}

/// 公共入参校验
XnStatus sValidateCommon(const XnEntryOpts* opts, const XnTool* tool,
                         const XnToolpath* in, XnToolpath* out)
{
    if (opts == nullptr || tool == nullptr || in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    if (out == in) {
        return XN_BAD_PARAM;                        // 输出流不得与输入流同一指针
    }
    if (XnToolpath_Count(out) != 0) {
        return XN_BAD_PARAM;                        // 输出流必须为空流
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
    return XN_OK;
}

/// 产出膨胀预算校验（超预算 ⇒ XN_OVERFLOW；见文件头缺口 ⑤）
bool sWithinBudget(const XnEntryOpts* opts, int32_t inCount, int32_t outCount)
{
    if (opts->maxGrowFactor <= 0.0) {
        return true;                                // <= 0 表示不限
    }
    const double limit = static_cast<double>(inCount) * opts->maxGrowFactor;
    return static_cast<double>(outCount) <= limit;
}

}  // namespace

// ── 填入进退刀选项的默认值 ───────────────────────────────────────────────
extern "C" XnStatus XnEntry_Default(XnEntryOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    XnEntryOpts o = {};
    o.structSize     = static_cast<int32_t>(sizeof(XnEntryOpts));
    o.kind           = XN_ENTRY_RAMP;              // 默认斜坡
    o.allowFallback  = 0;                          // 默认不允许降级
    o.hasEntryDir    = 0;                          // 默认不给进刀方向
    o.length         = 0.0;                        // <= 0 表示按 lengthFactor·R 取
    o.lengthFactor   = 2.0;                        // 自动长度系数 2.0
    o.rampAngleDeg   = 5.0;                        // 斜坡倾角 5°
    o.helixFactor    = 1.5;                        // 螺旋半径系数 1.5
    o.helixPitch     = 0.0;                        // <= 0 表示按 stepDown 自动取
    o.stepDown       = 0.0;                        // <= 0 表示未知（跳过切深校验）
    o.arcAngleDeg    = 90.0;                       // 圆弧弧角 90°
    o.arcRadius      = 0.0;                        // <= 0 表示按刀具半径取
    o.maxAxisTiltDeg = 30.0;                       // 刀轴夹角上限 30°
    o.maxGrowFactor  = 1.5;                        // 膨胀预算 1.5×
    o.entryDir       = XnVec3{0.0, 0.0, 0.0};
    *opts = o;
    return XN_OK;
}

// ── 计算进退刀段的路径长度 ───────────────────────────────────────────────
extern "C" XnStatus XnEntry_LeadLength(const XnEntryOpts* opts, const XnTool* tool,
                                       double depth, double* length, XnEntryFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_ENTRY_FAULT_NONE;              // 本入口总是写入 fault
    }
    if (opts == nullptr || tool == nullptr || length == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryOpts))) {
        return XN_BAD_PARAM;
    }
    if (!(depth > 0.0)) {
        return XN_BAD_PARAM;                        // 深度必须 > 0
    }
    const double radius = sToolRadius(*tool);
    double result = 0.0;
    XnEntryFault local = XN_ENTRY_FAULT_NONE;
    switch (opts->kind) {
    case XN_ENTRY_NONE:
        result = 0.0;                              // 不构造进退刀
        break;
    case XN_ENTRY_PLUNGE:
        if (!sHasCenterEdge(*tool)) {
            local = XN_ENTRY_FAULT_TOOL;           // 无中心刃刀具不可插入进刀
        } else {
            result = depth;
        }
        break;
    case XN_ENTRY_RAMP: {
        const double alpha = opts->rampAngleDeg;
        if (!(alpha > 0.0) || !(alpha < 90.0)) {
            local = XN_ENTRY_FAULT_ANGLE;
            break;
        }
        // 倾角上限 2·arctan(fz_max / 2R)（刀刃被"犁"而非"切"）；见文件头缺口 ②
        if (tool->maxFz > 0.0 && radius > 0.0) {
            const double alphaMax =
                2.0 * atan(tool->maxFz / (2.0 * radius)) * kDegPerRad;
            if (alpha > alphaMax) {
                local = XN_ENTRY_FAULT_ANGLE;
                break;
            }
        }
        const double sinA = sin(alpha / kDegPerRad);
        if (!(sinA > kTinyEps)) {
            local = XN_ENTRY_FAULT_ANGLE;
            break;
        }
        result = depth / sinA;
        break;
    }
    case XN_ENTRY_HELIX: {
        const double rho = opts->helixFactor * radius;
        if (!(rho > 0.0) || rho < kHelixMin * radius) {
            local = XN_ENTRY_FAULT_RADIUS;          // 外圈先切硬料
            break;
        }
        const double pitchTarget = (opts->helixPitch > 0.0) ? opts->helixPitch
                                                            : opts->stepDown;
        if (!(pitchTarget > 0.0)) {
            local = XN_ENTRY_FAULT_LENGTH;          // 螺距不可确定
            break;
        }
        int32_t turns = 0;
        const double pitch = sAdjustedPitch(depth, pitchTarget, &turns);
        result = sHelixLength(turns, rho, pitch);
        break;
    }
    case XN_ENTRY_ARC: {
        const double arcR = (opts->arcRadius > 0.0) ? opts->arcRadius : radius;
        if (!(arcR > 0.0) || arcR < radius) {
            local = XN_ENTRY_FAULT_RADIUS;          // 弧半径不得小于刀具半径
            break;
        }
        if (!(opts->arcAngleDeg > 0.0) || !(opts->arcAngleDeg <= 360.0)) {
            local = XN_ENTRY_FAULT_ANGLE;
            break;
        }
        const double sweep = (opts->arcAngleDeg / 360.0) * 2.0 * kPi * arcR;
        result = sqrt(sweep * sweep + depth * depth);
        break;
    }
    default:
        local = XN_ENTRY_FAULT_PLANE;               // 未登记的进刀方式
        break;
    }
    if (local != XN_ENTRY_FAULT_NONE) {
        if (fault != nullptr) {
            *fault = local;
        }
        return XN_MOTION_LEAD_INFEASIBLE;           // 失败路径不写出参
    }
    *length = result;
    return XN_OK;
}

/// 进刀构造的中间结果（接近点 A + 进刀 Move + 失败分类）
struct XnEntryPlan {
    XnVec3     approach;  ///< 接近点 A（进刀段的起点）
    XnMove     move;      ///< 进刀 Move（LEAD_IN / HELIX / ARC）
    XnEntryFault fault;    ///< 失败分类（XN_ENTRY_FAULT_NONE = 构造成功）
};

/// 两个向量的夹角（度）：atan2(|a×b|, a·b)，**不用 acos**
double sAngleDeg(const XnVec3& a, const XnVec3& b)
{
    const XnVec3 c = sCross(a, b);
    return atan2(sLen(c), a.x * b.x + a.y * b.y + a.z * b.z) * kDegPerRad;
}

/// 构造进刀段（几何 + 约束校验）
///
/// @param[out] plan 接收接近点、进刀 Move 与失败分类
///
/// @return true = 构造成功
///
/// @note 失败时 `plan->fault` 给出分类；调用方据此决定失败还是降级。
bool sPlanEntry(const XnEntryOpts* o, const XnTool* tool, double radius,
                const XnMove& body0, const XnVec3& travel, XnEntryPlan* plan)
{
    plan->fault  = XN_ENTRY_FAULT_NONE;
    plan->move   = body0;
    plan->approach = body0.pt;
    const XnAxis& z = body0.axis;
    const XnVec3& p0 = body0.pt;
    const double len = (o->length > 0.0) ? o->length : o->lengthFactor * radius;
    if (!(len > 0.0)) {
        plan->fault = XN_ENTRY_FAULT_LENGTH;
        return false;
    }
    // 进刀的水平方向（垂直于刀轴）
    XnVec3 h = {0.0, 0.0, 0.0};
    if (!sEntryHorizDir(o, z, travel, &h)) {
        plan->fault = XN_ENTRY_FAULT_ANGLE;
        return false;
    }
    // 进刀 Move 的公共字段：沿用切削主体（刀号/补偿/转速/进给）
    XnMove mv = body0;
    mv.jointValid = 0;
    mv.a = 0.0;
    mv.b = 0.0;
    mv.c = 0.0;
    mv.link = XN_LINK_NONE;
    mv.arcPlane = XN_ARC_NONE;
    mv.arcSense = XN_ARC_CCW;
    mv.arcFull = 0;
    mv.center = XnVec3{0.0, 0.0, 0.0};
    mv.radius = 0.0;

    switch (o->kind) {
    case XN_ENTRY_PLUNGE: {
        if (!sHasCenterEdge(*tool)) {
            plan->fault = XN_ENTRY_FAULT_TOOL;       // 无中心刃刀具不可插入进刀
            return false;
        }
        const double depth = len;
        if (o->stepDown > 0.0 && depth > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;      // 瞬时切深 > 名义切深的 50%
            return false;
        }
        plan->approach = XnVec3{p0.x + depth * z.x, p0.y + depth * z.y,
                                 p0.z + depth * z.z};
        mv.kind = XN_MOVE_LEAD_IN;
        mv.pt = p0;
        break;
    }
    case XN_ENTRY_RAMP: {
        const double alpha = o->rampAngleDeg;
        if (!(alpha > 0.0) || !(alpha < 90.0)) {
            plan->fault = XN_ENTRY_FAULT_ANGLE;
            return false;
        }
        if (tool->maxFz > 0.0 && radius > 0.0) {
            // 倾角上限 2·arctan(fz_max / 2R)；见文件头缺口 ②
            const double alphaMax = 2.0 * atan(tool->maxFz / (2.0 * radius)) * kDegPerRad;
            if (alpha > alphaMax) {
                plan->fault = XN_ENTRY_FAULT_ANGLE;
                return false;
            }
        }
        const double sinA = sin(alpha / kDegPerRad);
        const double cosA = cos(alpha / kDegPerRad);
        const double depth = len * sinA;
        if (o->stepDown > 0.0 && depth > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;
            return false;
        }
        plan->approach = XnVec3{p0.x + depth * z.x - len * cosA * h.x,
                                 p0.y + depth * z.y - len * cosA * h.y,
                                 p0.z + depth * z.z - len * cosA * h.z};
        mv.kind = XN_MOVE_LEAD_IN;
        mv.pt = p0;
        break;
    }
    case XN_ENTRY_HELIX: {
        const double rho = o->helixFactor * radius;
        if (!(rho > 0.0) || rho < kHelixMin * radius) {
            plan->fault = XN_ENTRY_FAULT_RADIUS;      // 外圈先切硬料
            return false;
        }
        const double pitchTarget = (o->helixPitch > 0.0) ? o->helixPitch : o->stepDown;
        if (!(pitchTarget > 0.0)) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;      // 螺距不可确定
            return false;
        }
        XnArcPlane plane = XN_ARC_NONE;
        if (!sMachinePlaneForAxis(z, &plane)) {
            plan->fault = XN_ENTRY_FAULT_PLANE;       // 弧平面不可由基准面表达
            return false;
        }
        const double depth = len;
        int32_t turns = 0;
        const double pitch = sAdjustedPitch(depth, pitchTarget, &turns);
        if (o->stepDown > 0.0 && pitch > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;      // 每圈下沉量即瞬时切深
            return false;
        }
        // 螺旋圆心在刀轴上（起始高度）；见文件头缺口 ①（终点几何不自洽）
        const XnVec3 c = {p0.x + depth * z.x, p0.y + depth * z.y, p0.z + depth * z.z};
        plan->approach = XnVec3{c.x + rho * h.x, c.y + rho * h.y, c.z + rho * h.z};
        mv.kind = XN_MOVE_HELIX;
        mv.pt = p0;
        mv.center = c;
        mv.radius = rho;
        mv.arcPlane = plane;
        mv.arcSense = XN_ARC_CCW;
        mv.arcFull = 1;                              // 整圈推进（螺距按整数圈调整）
        break;
    }
    case XN_ENTRY_ARC: {
        const double arcR = (o->arcRadius > 0.0) ? o->arcRadius : radius;
        if (!(arcR > 0.0) || arcR < radius) {
            plan->fault = XN_ENTRY_FAULT_RADIUS;      // 弧半径不得小于刀具半径
            return false;
        }
        if (!(o->arcAngleDeg > 0.0) || !(o->arcAngleDeg <= 360.0)) {
            plan->fault = XN_ENTRY_FAULT_ANGLE;
            return false;
        }
        XnArcPlane plane = XN_ARC_NONE;
        if (!sMachinePlaneForAxis(z, &plane)) {
            plan->fault = XN_ENTRY_FAULT_PLANE;
            return false;
        }
        const double depth = len;
        if (o->stepDown > 0.0 && depth > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;
            return false;
        }
        const XnVec3 c = {p0.x + depth * z.x, p0.y + depth * z.y, p0.z + depth * z.z};
        plan->approach = XnVec3{c.x + arcR * h.x, c.y + arcR * h.y, c.z + arcR * h.z};
        mv.kind = XN_MOVE_ARC;
        mv.pt = p0;
        mv.center = c;
        mv.radius = arcR;
        mv.arcPlane = plane;
        mv.arcSense = XN_ARC_CCW;
        mv.arcFull = 0;
        break;
    }
    default:
        plan->fault = XN_ENTRY_FAULT_PLANE;           // 未登记的进刀方式
        return false;
    }
    // 刀轴夹角约束（本构造下进刀段整体沿用主体刀轴 ⇒ 恒为 0；见文件头缺口 ⑥）
    const double tilt = sAngleDeg(z, body0.axis);
    if (o->maxAxisTiltDeg > 0.0 && tilt > o->maxAxisTiltDeg) {
        plan->fault = XN_ENTRY_FAULT_ANGLE;
        return false;
    }
    plan->move = mv;
    return true;
}

// ── 构造进刀段与退刀段并写出新流 ─────────────────────────────────────────
extern "C" XnStatus XnEntry_Build(const XnEntryOpts* opts, const XnTool* tool,
                                  const XnToolpath* in, XnToolpath* out,
                                  XnEntryFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_ENTRY_FAULT_NONE;                // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, tool, in, out);
    if (st != XN_OK) {
        return st;
    }
    const XnEntryOpts* o = opts;
    const int32_t n = XnToolpath_Count(in);
    const double radius = sToolRadius(*tool);

    // ── 不构造进退刀：逐位复制输入流 ─────────────────────────────────────
    if (o->kind == XN_ENTRY_NONE) {
        for (int32_t i = 0; i < n; ++i) {
            XnMove mv = {};
            if (!sGet(in, i, &mv)) {
                return XN_BAD_PARAM;
            }
            st = XnToolpath_Push(out, &mv);
            if (st != XN_OK) {
                return st;
            }
        }
        return XN_OK;
    }

    int32_t outCount = 0;
    bool blockFirst = true;                         // 本块首条 Move 待打 CUT 标记
    int32_t state = 0;                              // 0=块首待进刀 1=主体中 2=主体毕
    XnVec3 bodyStart = {0.0, 0.0, 0.0};             // 主体首点（进刀终点）
    XnVec3 bodyEnd = {0.0, 0.0, 0.0};               // 主体末点（退刀起点）
    XnVec3 approach = {0.0, 0.0, 0.0};              // 接近点 A
    XnMove bodyLast = {};                           // 主体末条 Move（退刀沿用其字段）
    XnEntryFault degraded = XN_ENTRY_FAULT_NONE;    // 首个降级事实

    // 产出一条 Move（首条按需打上 XN_LINK_CUT；并校验膨胀预算）
    auto emit = [&](XnMove& m) -> XnStatus {
        if (blockFirst) {
            m.link = XN_LINK_CUT;                   // 切块首条 Move 打 CUT（R3）
            blockFirst = false;
        }
        const XnStatus pushSt = XnToolpath_Push(out, &m);
        if (pushSt != XN_OK) {
            return pushSt;
        }
        outCount += 1;
        if (!sWithinBudget(o, n, outCount)) {
            return XN_OVERFLOW;                     // 预算超限（见文件头缺口 ⑤）
        }
        return XN_OK;
    };

    // 收束当前切块：主体仍在进行 ⇒ 补退刀段
    auto closeBody = [&]() -> XnStatus {
        if (state != 1) {
            return XN_OK;
        }
        XnMove out2 = bodyLast;
        out2.kind = XN_MOVE_LEAD_OUT;
        // 退刀位移 = 进刀位移（镜像口径，见文件头缺口 ④）
        out2.pt = XnVec3{bodyEnd.x + (approach.x - bodyStart.x),
                         bodyEnd.y + (approach.y - bodyStart.y),
                         bodyEnd.z + (approach.z - bodyStart.z)};
        out2.jointValid = 0;
        out2.a = 0.0;
        out2.b = 0.0;
        out2.c = 0.0;
        out2.arcPlane = XN_ARC_NONE;
        out2.arcSense = XN_ARC_CCW;
        out2.arcFull = 0;
        out2.center = XnVec3{0.0, 0.0, 0.0};
        out2.radius = 0.0;
        state = 2;
        return emit(out2);
    };

    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        const bool cutting = sIsCutting(mv.kind);
        if (mv.link == XN_LINK_CUT) {
            // 切块边界：收束上一块，进入新块
            st = closeBody();
            if (st != XN_OK) {
                return st;
            }
            state = 0;
            blockFirst = true;
        } else if (state == 1 && !cutting) {
            // 切削主体结束（遇到快移/停留）⇒ 补退刀段
            st = closeBody();
            if (st != XN_OK) {
                return st;
            }
        }
        if (state == 0 && cutting) {
            // ── 切削主体开始 ⇒ 插入进刀段（接近快移 + 进刀 Move）─────────
            XnMove nxt = {};
            XnVec3 travel = {0.0, 0.0, 0.0};
            if (i + 1 < n && sGet(in, i + 1, &nxt) && sIsCutting(nxt.kind)) {
                travel = XnVec3{nxt.pt.x - mv.pt.x, nxt.pt.y - mv.pt.y,
                                nxt.pt.z - mv.pt.z};
            }
            XnEntryPlan plan;
            if (!sPlanEntry(o, tool, radius, mv, travel, &plan)) {
                if (o->allowFallback == 0) {
                    if (fault != nullptr) {
                        *fault = plan.fault;
                    }
                    return XN_MOTION_LEAD_INFEASIBLE; // 失败路径不写出参
                }
                // 降级为直线插入（降级事实进诊断，不静默）
                if (degraded == XN_ENTRY_FAULT_NONE) {
                    degraded = plan.fault;
                }
                XnEntryOpts fbOpts = *o;
                fbOpts.kind = XN_ENTRY_PLUNGE;
                if (!sPlanEntry(&fbOpts, tool, radius, mv, travel, &plan)) {
                    // 降级亦不可行 ⇒ 本块不加进退刀（原样保留）
                    state = 1;                      // 仍视为主体（不重复插退刀）
                    bodyStart = mv.pt;
                    bodyEnd = mv.pt;
                    bodyLast = mv;
                    st = emit(mv);
                    if (st != XN_OK) {
                        return st;
                    }
                    continue;
                }
            }
            // 接近快移（连刀层负责把它改写为安全三段式）
            XnMove rap = mv;
            rap.kind = XN_MOVE_RAPID;
            rap.pt = plan.approach;
            rap.feed = 0.0;                         // 快移不参与进给
            rap.jointValid = 0;
            rap.a = 0.0;
            rap.b = 0.0;
            rap.c = 0.0;
            rap.arcPlane = XN_ARC_NONE;
            rap.arcSense = XN_ARC_CCW;
            rap.arcFull = 0;
            rap.center = XnVec3{0.0, 0.0, 0.0};
            rap.radius = 0.0;
            st = emit(rap);
            if (st != XN_OK) {
                return st;
            }
            // 进刀 Move（与切削主体紧邻 ⇒ 满足 R1）
            XnMove entry = plan.move;
            st = emit(entry);
            if (st != XN_OK) {
                return st;
            }
            approach = plan.approach;
            bodyStart = mv.pt;
            state = 1;
        }
        if (cutting) {
            bodyEnd = mv.pt;
            bodyLast = mv;
        }
        st = emit(mv);
        if (st != XN_OK) {
            return st;
        }
    }
    // 流末收束（末块的主体同样补退刀段）
    st = closeBody();
    if (st != XN_OK) {
        return st;
    }
    if (fault != nullptr && degraded != XN_ENTRY_FAULT_NONE) {
        *fault = degraded;                          // 降级事实不静默
    }
    return XN_OK;
}
