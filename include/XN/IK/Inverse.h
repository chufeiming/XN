/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Inverse.h
 *  模块:   ik（L8 机床运动学） / ik（逆运动学求解器）
 *  职责:   七种构型的旋转闭式解、平移线性解、分支选择与逐位/增量解的边界
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **两步法是本层的骨架**：① 旋转先行——由目标刀轴解出全部旋转角；
 *      ② 平移随后——把旋转结果代入，解一个 3×3 线性方程组出 XYZ。
 *      理由是**刀轴只由旋转关节决定**（平移不改变方向），于是旋转求解是
 *      与位置无关的二维闭式问题，位置则退化为线性系统。这个分解把一般
 *      6-DOF 非线性 IK 变成"闭式 + 三角解"，是本层性能与精度的主要来源。
 *
 *      **七种构型分派在 Step 1 内部，不在 Step 2**：T-H / H-T / T-T / H-H
 *      四族是**两轴反三角闭式**（各带 ≤2 个分支），MIXED 因三个旋转轴约束
 *      两维而**冗余一维、无唯一闭式解**，改用「**冗余参数 ＋ 两轴闭式**」的
 *      确定性分解；3AXIS 无旋转轴，
 *      退化为恒等映射（刀轴是**机床属性**不是刀路属性，不匹配即无解）；
 *      MILLTURN 先把车削主轴的索引角折叠进工件系，再退化为两旋转闭式。
 *      ② 的 3×3 线性解对七族**共享**——变的只是旋转连乘与基点偏置，而那
 *      两者都从链本身算出，不从构型公式算出。
 *
 *      **确定性是硬指标，不是"尽量"**：同一输入必须给出**逐位一致**的解。
 *      手段有三，且都写进了本头：① 三角函数**调用次序固定**且禁用
 *      `sincos`（融合与舍入行为随平台与优化级别而变）；② 分支**枚举顺序
 *      固定**（主支在前、补支在后）；③ 分支**选择规则固定**且**禁用
 *      epsilon 判等**——并列时取下标最小者，判据是严格小于，不容许"差不多
 *      就算相等"。用浮点容差判并列，会让判据随噪声漂移，逐位一致随之失效。
 *
 *      **增量解与逐位解不是一回事**：伪逆投影是**近似**的，增量解只配做
 *      交互预览；G6 黄金快照门禁**必须**走逐位直接解。把增量结果拿去做
 *      基线，等于让"确定性"名存实亡——这是 P6 不可让步的部分。
 *
 *      **超限不裁剪**：超限必须报错。把超限解裁到边界会让刀尖偏离目标
 *      位置，刀具扫过的材料集合与设计不符，是**实际过切**；且裁剪后刀路
 *      文件"看起来正确"，错误只在上机时暴露。正确处置是让上层改刀路。
 *
 *      **非有限浮点入参一律拒**（D-94 结构体承载浮点审计；D-123 ⑦ 补记）：
 *      本头各入口**按自己实际读取的字段**划定口径（⇒ 不漏拒，也不误拒）：
 *      ① `XnIk_LinSolve`（本层**唯一直接消费调用方 `ctx` 与链**的入口）读
 *      `ctx->rotAngle[0..2]`、`ctx->target` 三分量、链的 `joints[].dir` 与
 *      `joints[].origin` 各三分量、`toolFrame.origin` 三分量 ⇒ 非有限 ⇒
 *      `XN_BAD_PARAM`，**失败路径不改写 `ctx->value[]`**；
 *      ② 七个 `XnIk_Rot*` 旋转核只读 `ctx->target` 与 `ctx->rot[i].dir`
 *      （**不读** `prev[]` / `tolDeg` / `rot[i].origin`）⇒ **自带**非有限守卫
 *      （共用前置**一处**覆盖七核；非有限 ⇒ `XN_BAD_PARAM`，见共同契约 ⑥）；
 *      ③ `XnIk_SolveDetail` / `XnIk_SolvePathDetail` / `XnIk_SolveIncremental`
 *      拒 `XnIkOpts` 的 `tolDeg`、`work` 十二分量、`prev[]` 被读槽位与
 *      `tip` / `axis` 三分量；
 *      ④ `XnIk_VerifyFk` 的 `joints[0..nJoints-1]` / `tip` / `axis` 的有限性
 *      **自带守卫**（非有限 ⇒ `XN_BAD_PARAM`，**失败不改写 `axisErr` /
 *      `posErr`**）。
 *      **只报错、绝不修正**（不夹 0、不换缺省）；**`<= 0` 与全零仍是合法值**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine、
 *           motion/toolpath、ik/ik、ik/singular
 *  导出:   XN_IK_MAX_BRANCHES、XnIkRotCtx、XnIkRotBranches、XnIkLinCtx、
 *          XnIkSolveDetail、XnIkPathStat、XnIkVerify、XnIk_RotTableTable、
 *          XnIk_RotTableHead、XnIk_RotHeadTable、XnIk_RotHeadHead、
 *          XnIk_RotMixed、XnIk_RotMillTurn、XnIk_Rot3Axis、XnIk_LinSolve、
 *          XnIk_SolveDetail、XnIk_SolvePathDetail、XnIk_SolveIncremental、
 *          XnIk_VerifyFk
 *  不变量: 输出的关节向量长度恒 == 链内关节数且**按物理串联序**（旋转轴在
 *          链中的位置由构型决定，不得假设"线性在前"）；非 `AXIS_LOCKED` 时
 *          刀轴与目标刀轴的夹角 <= 容差；每个解都过 FK 往返校核；超限解
 *          一律报错而不裁剪；掩码的位号是**链内关节号**
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev7  **D-213 ②：补 `XnIk_SolveIncremental` 的"不承诺/保证"清单**
 *                    （W205 落地后由负责人补；**只改注释**，零 ABI）：
 *                    ① **不承诺**四项（逐条）：**位置精度**（只校刀轴、不校位置；
 *                    平移步是精确线性解 ⇒ 实测误差恒 0，但那是"**恰好为零**"而非
 *                    "**已校核**"）／**分支最优**（`turnCost` 恒 0、`mode` 与
 *                    `lockAxis` 不被读取）／**轴锁死与奇异信息**（`lockedMask` 恒 0、
 *                    `cause` 恒 `XN_SING_NONE`）／**增量解的精度等级**（自有解是近似
 *                    投影 ⇒ 刀轴误差可达 `tolDeg`）。
 *                    ② **保证**三项：姿态残差超差 ⇒ **回退逐位直接解**；**超行程解
 *                    一律报错、不裁剪**（不可达 ⇒ `XN_MACH_LIMIT`，**与主路径同码**）；
 *                    输出关节向量的长度与物理串联序与直接解一致。
 *                    ③ **算法纪律**：`A⁺ = (AᵀA + λI)⁻¹·Aᵀ`（**Aᵀ 不可省**）＋
 *                    `LogMap` 的 ω 是**弧度**、关节角是**度** ⇒ 增量须转度
 *                    （否则小 57.2958 倍）⇒ 与本层曾有的 MIXED D1 **同型**。
 *      2026-10-21  rev6  **D-207 ①：平移解契约补「逐关节 `R_{<i}`」规则**——原
 *                    文本只写「单个 `R_rot`」，而那**只在 FRONT 布局成立**
 *                    （旋转轴**全部**排在平移块之前）；STRADDLE / BACK 下每个
 *                    平移关节的 `R_{<i}` **各不同** ⇒ 原文本**欠定** ⇒ 实现
 *                    （W192 前）按"再转一次"外推 ⇒ **D5 线性段双计**
 *                    （实测位置错 2.025068341 / 4.747624082 mm）。⇒ 补
 *                    「`p_tip = t_base + Σ_i R_{<i}·(q_i·dir_i)`、**A 的第 i 列 =
 *                    `R_{<i}·dir_i`**」＋「下游旋转**不参与**（位移随刚体带走）」
 *                    ⇒ 并连带订正两处随之失准的旧句（`dir` 非正交**时**才解
 *                    3×3 ⇒ **恒**解；「关节方向两两正交时直接取第 `i` 分量」⇒
 *                    须再加「**且 `R_{<i}` 全同（FRONT）**」的前置条件）。
 *                    ——**只改注释，零 ABI 变化**（未动任何字段 / 类型 / 签名）。
 *      2026-10-21  rev5  **D-205 ①：MIXED 的算法契约随 W184 的实现同步修订**——
 *                    原文本把"固定 3 次迭代分解 / 无闭式解 / 固定 3 次不早退"
 *                    **逐字写死**在公共头，而 09 篇 §4.6 的伪码**逐字包含**
 *                    三处缺陷（`θ` 是**弧度**却按**度**用、`dq` 把**绝对量**
 *                    改成增量而 `θ -= dq` 减的却是增量、退化恒判 `AXIS_LOCKED`）
 *                    ⇒ ⇒ **实现是忠实照抄规范**，故本次**同源修订规范与公共头**
 *                    改为「**冗余参数 ＋ 两轴闭式**」的确定性分解（内部**一律
 *                    用度**、只出**绝对角**、**不读** `minT/maxT` ⇒ 与本头
 *                    "旋转核只读 `target` 与 `rot[i].dir`"的既有条款**终于一致**）。
 *                    ——**只改注释，零 ABI 变化**（未动任何字段 / 类型 / 签名）。
 *      2026-10-21  rev4  **D-186 ②：补 `XnIk_SolveIncremental` 的「可能发**两条**同内容
 *                    取代告警」说明**（W155 实测：本函数与它委托的 `XnIk_SolveDetail`
 *                    **各调一次** `EffectiveWcs` ⇒ 取代判定两次 ⇒ 两条 `XN_DIAG_WARN`；
 *                    **刻意不去重**——去重需全局状态 ⇒ 禁；宿主须按「一次调用可能产生
 *                    多条告警」读）——**只补注释，零 ABI 变化**。
 *      2026-10-20  rev3  W89：补两处"直调路径"的**非有限浮点入参** `@note`
 *                    （七个 `XnIk_Rot*` 旋转核：共用前置**一处**覆盖七核；
 *                    `XnIk_VerifyFk`：`joints[0..nJoints-1]` / `tip` /
 *                    `axis`）——**只补注释**，零 ABI 变化（未动任何字段 / 类型 /
 *                    签名）。
 *      2026-10-20  rev2  D-123 ⑦：补**非有限浮点入参**的 `@note`（本层各入口
 *                    按自己实际读取的字段划定口径；字段清单与实现一致）——
 *                    **只补注释**，零 ABI 变化（未动任何字段 / 类型 / 签名）。
 *      2026-10-19  rev1  初版（阶段一：L8 逆运动学子契约冻结）
 *============================================================================*/
#ifndef XN_IK_INVERSE_H
#define XN_IK_INVERSE_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Core/Handle.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Singular.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 分支候选数上界（两轴 × 两支 = 4；见 09 篇 §6.1）[STABLE]
#define XN_IK_MAX_BRANCHES          4

/// 旋转闭式求解上下文（版本化；Step 1 的输入）[INTERNAL]
typedef struct XnIkRotCtx {
    int32_t       structSize; ///< 必须为 `sizeof(XnIkRotCtx)`
    int32_t       nRot;       ///< 旋转关节数（0..3；由构型决定）
    XnIkSolveMode mode;       ///< 多解选择策略（决定分支筛选与选择规则）
    int32_t       lockAxis;   ///< 被锁定的**链内关节号**（>=0 有效；-1 = 无）
    int32_t       idx[3];     ///< 各旋转关节的**链内关节号**（与 `rot` 同序）
    int32_t       pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnAxis        target;     ///< 目标刀轴（机床系；单位向量）
    double        prev[3];    ///< 上一刀位的旋转角（度；与 `rot` 同序）
    double        tolDeg;     ///< 刀轴角容差（度；<=0 取默认 0.01）
    XnJoint       rot[3];     ///< 旋转关节定义（物理串联序；`dir` = 零位轴向）
} XnIkRotCtx;

/// 旋转分支候选集（版本化；Step 1 的输出）[INTERNAL]
typedef struct XnIkRotBranches {
    int32_t        structSize; ///< 必须为 `sizeof(XnIkRotBranches)`
    int32_t        n;          ///< 有效候选数（0..`XN_IK_MAX_BRANCHES`）
    XnIkLockedMask lockedMask; ///< 候选共享的锁死轴位掩码（bit j = 链内关节 j）
    XnIkStatus     status;     ///< 旋转步的分类（OK / AXIS_LOCKED / NO_SOLUTION）
    double         angle[XN_IK_MAX_BRANCHES][3]; ///< 各候选的旋转角（度；与 `rot` 同序）
} XnIkRotBranches;

/// 平移关节线性求解上下文（版本化；Step 2）[INTERNAL]
typedef struct XnIkLinCtx {
    int32_t           structSize; ///< 必须为 `sizeof(XnIkLinCtx)`
    int32_t           nLin;       ///< 平移关节数（0..3）
    int32_t           nRot;       ///< 旋转关节数（0..3；与 `rotAngle` 同序）
    int32_t           pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnKinChain* chain;      ///< 运动链（只读借用；提供关节序与偏置）
    double            rotAngle[3];///< 已解出的旋转角（度；与链中旋转关节同序）
    XnVec3            target;     ///< 目标刀尖（机床系；mm）
    double            value[3];   ///< 输出：平移关节位移（mm；与链中平移关节同序）
} XnIkLinCtx;

/// 逆解明细结果（版本化；`XnIkResult` 的超集）[INTERNAL]
typedef struct XnIkSolveDetail {
    int32_t        structSize;  ///< 必须为 `sizeof(XnIkSolveDetail)`
    XnIkStatus     status;      ///< 求解分类（与 `XnIkResult.status` 同义）
    XnSingularCause cause;      ///< 奇异成因（无奇异时为 `XN_SING_NONE`）
    int32_t        nJoints;     ///< 有效关节数（== 链内关节数）
    int32_t        nCandidates; ///< 枚举出的候选分支数（0..`XN_IK_MAX_BRANCHES`）
    int32_t        branchSel;   ///< 选中的候选下标（-1 = 无有效分支）
    XnIkLockedMask lockedMask;  ///< 锁死轴位掩码（bit j = 链内关节 j 锁死）
    int32_t        pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double         joints[6];   ///< 关节角（平移 mm、旋转 度；按物理串联序）
    double         axisErr;     ///< 刀轴夹角误差（度）
    double         singDist;    ///< 奇异距离（度；`XN_IK_SINGULAR_DIST_NA` = 不适用）
    double         turnCost;    ///< 选中分支相对 `opts->prev` 的距离度量（度²）
    double         swapRot;     ///< 等效替换的预旋转角（度；0 = 未发生替换）
} XnIkSolveDetail;

/// 批量解算统计（版本化）[INTERNAL]
typedef struct XnIkPathStat {
    int32_t        structSize; ///< 必须为 `sizeof(XnIkPathStat)`
    int32_t        nOk;        ///< 解出（含轴锁死保持）的 Move 数
    int32_t        nBad;       ///< 无解 / 超限的 Move 数
    int32_t        nLocked;    ///< 发生轴锁死（保持上一刀位值）的 Move 数
    XnIkLockedMask lockedMask; ///< 全部 Move 的锁死掩码之**并**（bit j = 链内关节 j）
    int32_t        nSwapped;   ///< 发生等效替换（swapped）的 Move 数
    int32_t        pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t        pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double         turnTotal;  ///< 全程总转角（度；`XN_IK_MIN_TURN` 的优化目标）
} XnIkPathStat;

/// FK 往返校核的输入/输出（版本化）[INTERNAL]
typedef struct XnIkVerify {
    int32_t structSize; ///< 必须为 `sizeof(XnIkVerify)`
    int32_t nJoints;    ///< 关节数（== 链内关节数）
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnVec3  tip;        ///< 目标刀尖（机床系；mm）
    XnAxis  axis;       ///< 目标刀轴（机床系；单位向量）
    double  joints[6];  ///< 待校核的关节角（平移 mm、旋转 度；物理串联序）
    double  axisErr;    ///< 输出：刀轴夹角误差（度）
    double  posErr;     ///< 输出：刀尖位置误差（mm）
} XnIkVerify;

/* ───────────────────────────────────────────────────────────────────────────
 *  七种 `XnKinType` 的 Step 1（旋转闭式）内核
 *
 *  **共同的确定性契约**（对下列七个内核一律适用，不逐个重复）：
 *
 *  ① **三角函数调用纪律**：每个角度按**固定次序**求值，**禁用 `sincos`**
 *     及任何把正余弦合并计算的扩展。理由：`sincos` 的融合与舍入行为随平台
 *     与优化级别而变，会让"同一输入逐位一致"失效。
 *  ② **分支枚举顺序固定**：反三角函数的**主支在下标 0、补支在下标 1**
 *     （`asin` 补支 = `180° − θ`；`acos` 补支 = `−θ`；`atan2` 唯一解）。
 *     下标含义在所有调用中不变。
 *  ③ **不逐轴环绕**：环绕（把角度挪到离上一刀位最近的等价表示）**只用于
 *     比较**，绝不用于改写输出值。逐轴环绕会破坏闭式约束——改动了一个轴
 *     而没改动另一个，得到的角度组**不满足目标刀轴**。
 *  ④ **输出恒取原始分支值**：不加减 360°。多数控制器的轴行程表按
 *     `[minT, maxT]` 记，写 360 会撞软限位报警。
 *  ⑤ **只报告不修正**：闭式解越界（`asin` 定义域外）⇒ 该分支不存在，
 *     而不是"夹到边界"。
 *  ⑥ **浮点入参的有限性**：七个核**只读** `ctx->target`（目标刀轴三分量）
 *     与 `ctx->rot[i].dir`（旋转轴零位轴向三分量）；`prev[]` / `tolDeg` /
 *     `rot[i].origin` / `rot[i].minT` / `rot[i].maxT` **一个字节都不读**。
 *     ⇒ **只判这两个字段**（**不读 ⇒ 不判**），非有限 ⇒ `XN_BAD_PARAM`
 *     （共用前置**一处**覆盖七核；**置于任何落笔之前** ⇒ `out` 逐字节未改写）。
 *     **只判被读的槽位**：`nRot >= 2` 时两字段被读（`nRot = 2` ⇒ 读
 *     `rot[0..1].dir`；`nRot = 3` ⇒ 读 `rot[0..2].dir`）；`nRot < 2` 时
 *     （3AXIS 的 0、构型不符的 1）两字段**一个都不读** ⇒ **不判**。
 *     **为什么必须自己守**：`NaN` 与任何值的比较恒为 false ⇒ 锁死判据恒不
 *     成立 ⇒ 掩码恒为 0 ⇒ `out->status` 报 `XN_IK_OK`（**假安全**：D-98
 *     漏报 = 过切），而候选角同时变 NaN ⇒ **NaN 进刀路 ⇒ NaN 进 NC**。
 * ──────────────────────────────────────────────────────────────────────── */

/**
 * @brief T-T（双摆台）旋转闭式解：候选分支枚举。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @note 闭式：`V = Ry(C)·Rx(B)·V0` ⇒ `B = −asin(Vy)`、`C = atan2(Vx, Vz)`。
 * @note **奇异**：`|Vy| → 1`（`B → ±90°`）时 `Vx, Vz → 0` 同时为零，
 *       `atan2(0, 0)` 未定义 ⇒ `C` 轴锁死（`XN_IK_AXIS_LOCKED`），角由上游固定。
 * @note 分支顺序：`B` 主支为下标 0、补支为下标 1；`C` 唯一。
 */
XnStatus XnIk_RotTableTable(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief T-H（台转 + 头摆）旋转闭式解：候选分支枚举。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @note 闭式：`V = Rx(C)·Ry(A)·V0` ⇒ `A = asin(Vx)`、`C = atan2(−Vy, Vz)`。
 * @note **两个关键性质**：① `A = asin(Vx)` 把台摆限死在 ±90°——**台摆超
 *       90° 无解**，这是 T-H 的硬约束，也正是需要 H-T / 混合 / 等效替换的
 *       根本原因；② 判别式 `cos A` 在 `|Vx| → 1` 时使 `Vy, Vz → 0`，
 *       `C` 未定义 ⇒ `C` 锁死。
 * @note 分支顺序：`A` 主支为下标 0、补支（`180° − A`）为下标 1；`C` 唯一。
 *       补支是否可行由**关节空间限位校核**裁定，不由本函数裁定。
 */
XnStatus XnIk_RotTableHead(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief H-T（头摆 + 台转）旋转闭式解：候选分支枚举。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @note 闭式：`V = Ry(B)·Rx(C)·V0` ⇒ `B = atan2(Vx, Vz)`、`C = −asin(Vy)`。
 * @note **奇异**：`|Vy| → 1`（`B → ±90°`）时 `Vx, Vz → 0` 同时为零，
 *       `atan2(0, 0)` 未定义 ⇒ `B` 轴锁死，角由上游固定。
 * @note 分支顺序：`C` 主支为下标 0、补支为下标 1；`B` 唯一。
 */
XnStatus XnIk_RotHeadTable(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief H-H（双摆动主轴头）旋转闭式解：候选分支枚举。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @note 闭式：`V = Rz(D)·Rx(E)·V0` ⇒ `E = ±acos(Vz)`、`D = atan2(Vx, −Vy)`。
 * @note **H-H 独有的两件事**：① `E` 有**两个合法分支**（抬头 / 低头），
 *       工业惯例是锁 `E` 只摆 `D`（对应 `XN_IK_FIXED`）；② `sin E → 0`
 *       （`E → 0`，刀轴回到主轴轴线）时 `D` 未定义 ⇒ **`D` 锁死**，
 *       这是最典型的万向节死锁，**必须**报 `AXIS_LOCKED` 而不是报错。
 * @note 分支顺序：`E` 的正支为下标 0、负支为下标 1；`D` 唯一。
 */
XnStatus XnIk_RotHeadHead(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief MIXED（头 + 台 + 附加轴）旋转解：冗余参数 ＋ 两轴闭式的**确定性分解**。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @note **无唯一闭式解**：三个旋转轴约束两维 ⇒ 冗余一维。本核取**链连乘最内层**
 *       的第三根轴作**冗余参数** `q2`，余下两轴交给**两轴反三角闭式**
 *       （球面求交 ⇒ ≤2 支，**绝对角、度**）；`q2` 优先取 **0**（附加轴留零位
 *       ⇒ 解离零位最近），两轴子链不可达时取**可行区间**的边界（离零位最近者）
 *       ⇒ 候选数**恒 ≤ 5**、次序固定（`|q2|` 升序、同值取小者）⇒ **代价恒定、
 *       无随机初值、不依赖收敛** ⇒ 耗时可预测（并行分段的前提），
 *       且结果与输入严格对应。
 * @note **单位一律用度**（`q[]` 与行程、容差同域）；只在旋转轴向量时换算一次。
 * @note **不裁剪超限解**：超限交上层判（`XnMachine_CheckJoint` ⇒ **剔候选**）
 *       ⇒ 本核**不读** `minT/maxT`（与「旋转核只读 `target` 与 `rot[i].dir`」一致）。
 * @note **退化**（`V0 ∥ V`）：同向 ⇒ **零位候选**（三轴全 0 ⇒ 零位刀轴即目标）；
 *       反向 ⇒ 零位候选不成立 ⇒ 交给通用路径（行程允许时给出 180° 翻转解）。
 * @note **否决通用非线性 IK**（牛顿 / 莱文伯格）：理由不变（收敛依赖初值、
 *       返回码不稳定、迭代次数不可控）。
 * @note 本族只产出**一个**候选（`out->n` 恒为 1）：冗余参数已取定。
 */
XnStatus XnIk_RotMixed(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief MILLTURN（车铣复合）旋转解：折叠索引角后的两旋转闭式。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @note **折叠前提**：车削主轴锁死在索引角 `C_lock`，该角**必须**先折叠进
 *       工件系（成为 `XnWcs.rotary` 的一部分），折叠后的坐标系才当作零件系
 *       参与求解。**未折叠就求解是错的**——等价于把主轴的转角凭空丢掉。
 * @note 折叠后铣削侧只剩两轴（台摆 + 头摆），闭式形式与 T-H / H-T 同族。
 *       本核心里 `ctx->rot[0]` 为台摆轴、`ctx->rot[1]` 为主轴摆轴。
 * @note **换面处工件系重定向不可见**：C 轴只在换刀 / 换面时动作，而现有
 *       刀路链接标记无法表达"此处工件系变了"。故换面必须由上层显式标记
 *       （见 09 篇 D-02），否则仿真与后处理都会把坐标跳变当成连续运动。
 */
XnStatus XnIk_RotMillTurn(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief 3AXIS 旋转步：恒等退化与刀轴一致性前置检查。[INTERNAL]
 * @param[in]  ctx 旋转求解上下文（`ctx->structSize` 须为 `sizeof(XnIkRotCtx)`）。
 * @param[out] out 接收候选分支集（`out->structSize` 须为 `sizeof(XnIkRotBranches)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **三轴机的刀轴是机床属性，不是刀路属性**。本核函数校验目标刀轴与
 *       链上刀轴的夹角是否 <= 容差：不满足即 `XN_IK_NO_SOLUTION`。
 *       **不能"求解"出一个不存在的姿态**——这是 ADR-5 的直接体现（刀轴存
 *       IJK，但机床解不出就是解不出）。
 * @note 候选集恒为空（`out->n` 恒为 0）：三轴机没有旋转关节，也就没有分支。
 *       位置由 `XnIk_LinSolve` 恒等映射给出。
 */
XnStatus XnIk_Rot3Axis(const XnIkRotCtx* ctx, XnIkRotBranches* out);

/**
 * @brief 平移关节线性求解（Step 2；旋转解已知时的 3×3 线性系统）。[INTERNAL]
 * @param[in,out] ctx 线性求解上下文（就地写回 `ctx->value`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_TOPO_BAD 平移方向矩阵退化（`|det| <= 1e-9`；建机期应已拦截）。
 * @note 已知旋转后，链的 FK 对平移关节是**线性**的。平移关节 `i` 的变换是
 *       `Trans(origin_i)·Trans(q_i·dir_i)` ⇒ 它对刀尖的贡献恒为
 *       `R_{<i}·(q_i·dir_i)`（`R_{<i}` = 该关节**之前**的旋转连乘；**下游旋转
 *       不参与**——位移随刚体带走，不会再被下游旋转转一次）：
 *       `p_tip = t_base + Σ_i R_{<i}·(q_i·dir_i)`
 *       ⇒ 解 3×3 线性系统 `A·q_lin = p_tip − t_base`，**第 `i` 列 = `R_{<i}·dir_i`**。
 * @note **`R_{<i}` 逐关节不同** ⇒ 不可写成单个 `R_rot`：只有「旋转轴**全部**排在
 *       平移块**之前**」（FRONT 布局）时才有 `R_{<i} ≡ R_rot`（此时
 *       `A = R_rot·[dir_x dir_y dir_z]`）。「旋转轴夹在平移块中间」（STRADDLE）
 *       与「旋转轴排在平移块之后」（BACK）时**逐列不同** ⇒ 多乘或少乘
 *       `R_{<i}` 即为**系统性位置误差**。
 * @note 各 `R_{<i}` 均正交 ⇒ 无需求逆。
 * @note 解 3×3 方程 `A·q = r`，**固定使用带部分主元的高斯消元**
 *       （固定主元策略 + 固定扫描次序）⇒ 同一输入逐位一致。
 * @note 关节方向两两正交（标准机床）**且** `R_{<i}` 全同（FRONT）时，
 *       直接取解的第 `i` 分量。
 * @note **非有限浮点入参一律拒**（D-94 / D-123）：本入口**读取**的浮点字段
 *       ——`ctx->rotAngle[0..2]`、`ctx->target` 的三分量、链的 `joints[].dir`
 *       与 `joints[].origin` 各三分量、`chain->toolFrame.origin` 三分量——
 *       出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `ctx->value[]`**
 *       （校验在**任何落笔之前** ⇒ `nLin == 0` 的 `value[] = 0` 早退分支也在
 *       其后）。**为什么**——NaN 会穿进基点 FK 与 3×3 右端项 ⇒ 解出 NaN 平移量
 *       ⇒ **NaN 进刀路 ⇒ NaN 进 NC**（NC 只写数值 ⇒ 该跳变在程序里**不可见**）。
 *       **只报错、绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动修正"）。
 * @note **不读 ⇒ 不判**：`joints[].minT` / `maxT`（行程，本入口不校核）、
 *       `toolFrame.z` / `x` / `y`（刀轴向，本入口只取原点）、`partFrame.*`
 *       （工件安装系）——对不读的字段做非有限校验属**过度校验**。
 */
XnStatus XnIk_LinSolve(XnIkLinCtx* ctx);

/**
 * @brief 逆运动学求解（含明细：锁死掩码、奇异距离、分支与等效替换）。[INTERNAL]
 * @param[in]  mach 机床句柄。
 * @param[in]  tip  刀尖位置（工件坐标系，mm）。
 * @param[in]  axis 刀轴单位向量（工件坐标系）。
 * @param[in]  opts IK 选项（可空 ⇒ 取默认 `XN_IK_NEAREST` + 机床默认坐标系）。
 * @param[out] res  接收明细结果（`res->structSize` 必须为 `sizeof(XnIkSolveDetail)`）。
 * @return XnStatus 成功返回 `XN_OK`（**含 `AXIS_LOCKED`**：奇异是可解的）。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动；**结构性 no-op 轴
 *       不计入**——见 `XnSingularCause` 的 @note）。
 * @retval XN_MACH_LIMIT 解超出全部行程（须由上层改策略，本层**不裁剪**）。
 * @note **求解流程**（与 09 篇 §6.1 一致）：① 枚举候选分支（≤4 个）；
 *       ② 逐候选**定锁死轴值**（锁死轴沿用上一刀位的值；**≥2 根非结构性 no-op
 *       轴**同时锁死 ⇒ 该候选作废并报 `XN_MACH_AXIS_LOCK`）；
 *       ③ 逐候选解平移（**用②之后的最终旋转角**）；
 *       ④ 逐候选做**关节空间**限位校核（越界者剔除）；
 *       ⑤ 逐候选做 **FK 往返校核**（误差 > 容差者剔除）；⑥ 按度量选一个。
 * @note **② 在 ③ 之前（0.3.0 A18 修订）**：改前是「先解平移、后沿用上一刀位的
 *       锁死轴值」⇒ 换值改变刚体位姿 ⇒ 刀尖与已解出的平移值不再自洽 ⇒ ⑤ 把
 *       候选作废 ⇒ 表现为「**解不出**」。⇒ 现改为**先定锁死轴值、再解平移**。
 * @note **掩码与 `lockedMask` 的含义不变**：② 报出的 `lockedMask` 仍是
 *       **全部**锁死轴（含结构性 no-op 轴）⇒ 上游据此沿用上一刀位的这些轴值。
 * @note **分支选择度量**：`Σ_k wrap180(θ_k − prev_k)²`，**只对旋转关节求和**。
 *       取**严格最小**者；**并列时取下标最小者**。**禁用 epsilon 容差判
 *       "相等"**——那会让判据随浮点噪声漂移，逐位一致随之失效。
 * @note **度量为何只对旋转关节求和**（对 09 篇 §6.2 的 `Σ_j` 的口径细化）：
 *       ① 平移关节的位移是**毫米**、旋转角是**度**，同权相加是量纲错误；
 *       ② 平移值随分支变化，把它计入会让"最近"偏向某根轴的行程末端，
 *       而不是姿态连续——而姿态连续才是 `NEAREST` 的工业目的。
 * @note `XN_IK_FIXED` 锁定指定轴（该轴不计距离、其值由上游给定）；候选集
 *       受锁定约束筛选后为空 ⇒ `XN_IK_NO_SOLUTION`。`XN_IK_FIXED_AXIS` 与
 *       `XN_IK_FIXED` 的差别是：前者被锁轴**不参与求解**、其余就近。
 * @note **契约缺口（已登记待裁决）**：冻结的 `XnIkOpts.lockAxis` 注释写的是
 *       "**FIXED_AXIS 模式**下要锁定的轴号"，故 `XN_IK_FIXED` 模式**没有**
 *       指定锁哪根轴的字段——按现有契约它不可用。本层按"被锁轴取
 *       `opts->lockAxis`（-1 表示无锁定）"实现，待上层补齐字段或明确
 *       `XN_IK_FIXED` 的锁轴来源。
 * @note **等效替换（swapped）**：`res->status` 为 `XN_IK_SWAPPED` 时
 *       `res->swapRot` 给出预旋转角（度）。调用方**必须**把它落到工件系
 *       旋转上（否则后处理写出的 G54 轴向是错的，表现为"工件转了但程序
 *       没转"——极难排查）。
 * @warning **不裁剪超限解**：把超限解裁到边界会让刀尖偏离目标位置，产生
 *          **实际过切**；且刀路文件"看起来正确"，错误只在上机时暴露。
 * @warning 本函数是**逐位解**，与 `XnIk_SolveIncremental` 不同源、不可混用。
 * @note **非有限浮点入参一律拒**（D-94）：`opts` 的 `tolDeg` 与 `work` 帧的
 *       **十二个**分量、`prev[]` 的**被读槽位**（`nPrev == 链关节数` 时才读）、
 *       `tip` 与 `axis` 的三分量出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且**失败
 *       路径不改写 `res`**。**`<= 0` 仍是合法值**：`tolDeg <= 0` 用默认 0.01、
 *       `work` 全零是"未给工件系"。
 */
XnStatus XnIk_SolveDetail(XnHandle mach, const XnVec3* tip, const XnAxis* axis,
                          const XnIkOpts* opts, XnIkSolveDetail* res);

/**
 * @brief 批量求解整条刀路（含明细统计；就地回填 Move 的 A/B/C）。[INTERNAL]
 * @param[in]     mach 机床句柄。
 * @param[in,out] tp   刀路（**可写**；就地修改 `jointValid` 与 A/B/C 字段）。
 * @param[in]     opts IK 选项（可空）。
 * @param[out]    stat 接收统计（`stat->structSize` 须为 `sizeof(XnIkPathStat)`；可空）。
 * @return XnStatus 成功返回 `XN_OK`；`stat` 非空且 `stat->nBad > 0` 时返回
 *         `XN_MACH_LIMIT`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **`XnMove` 的 A/B/C 映射规则**：A/B/C 依次对应**链中按物理串联序
 *       排列的旋转关节**（最多 3 个），**不是**链的末三个槽位。T-T 双摆台
 *       的物理序是 `[旋1][旋2][X][Y][Z]`——旋转轴在链首，若按"末三槽"取就会把
 *       平移轴的值写进 A/B/C。旋转关节超过 3 个的构型**无法**由 `XnMove`
 *       表达（契约缺口，已登记待裁决）。
 *       ⚠️ 例子里的 `旋1`/`旋2` 是**该机的旋转轴名**（运动学举例），**不是** NC 的
 *       `A`/`B`/`C` 字（NC 的旋转字按**位置序**落位 ⇒ 见 23 篇 D-196 ⑤）。
 * @note `jointValid = 0` 的 Move 表示该刀位未解出：下游**不得**沿用上一组
 *       角度（那会造成旋转轴瞬时跳变，正是机床事故的成因）。
 * @note `XN_IK_MIN_TURN` 走**两遍算法**：第一遍算出每个刀位的全部候选，
 *       第二遍在（刀位, 分支）上做动态规划求全局最小总转角。**逐点贪心
 *       不作数**——它只得到局部最优，且与 `NEAREST` 在多数路径上结果相同
 *       （无收益却多一个模式）。
 * @note **并行边界**：`NEAREST` 的 `prev` 依赖前一刀的**选定分支** ⇒ 选解
 *       严格串行；但"枚举候选"与"逐候选求解 + 校核"是纯函数、可并行，
 *       且**块内并行的结果与串行逐位一致**。块划分固定 ⇒ 与逐位解一致。
 * @note **非有限浮点入参一律拒**（D-94）：`opts` 的 `tolDeg` 与 `work` 帧的
 *       **十二个**分量、`prev[]` 的**被读槽位**出现 NaN 或 ±Inf ⇒
 *       `XN_BAD_PARAM`；校验在**就地回填之前** ⇒ 失败时**刀路不被回填**
 *       （任何 Move 的 `jointValid` 仍为 0）且 `stat` 未被改写。
 */
XnStatus XnIk_SolvePathDetail(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                              XnIkPathStat* stat);

/**
 * @brief 增量求解（伪逆投影）：**仅供交互预览**，不得用于门禁基线。[INTERNAL]
 * @param[in]  mach 机床句柄。
 * @param[in]  tip  刀尖位置（工件坐标系，mm）。
 * @param[in]  axis 刀轴单位向量（工件坐标系）。
 * @param[in]  opts IK 选项（**其 `prev` 字段承载上一刀位的关节角**）。
 * @param[out] res  接收解（`res->structSize` 必须为 `sizeof(XnIkSolveDetail)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MATH_NO_CONVERGE 增量残差超差且直接解兜底失败。
 * @warning **增量解与逐位解不会逐位一致**：伪逆是**近似投影**，它的结果
 *          与 `XnIk_SolveDetail` 的直接闭式解在末位及更低位上不同。因此：
 *          · **G6 黄金快照 / 回归门禁必须走 `XnIk_SolveDetail`（逐位解）**；
 *          · 本函数只配用于交互式预览与参数扫描。
 *          把增量结果拿去做基线，等于让"确定性"名存实亡——这是 P6 不可
 *          让步的部分。
 * @note 增量步：取残余旋转 `R_rem = R_prevᵀ·R_target`，用 LogMap 得旋转向量，
 *       再由伪逆 `A⁺`（旋转轴矩阵的伪逆，**建机时算一次并缓存**）投影成
 *       关节增量。残差超差时**回退到直接解**兜底。
 * @note 本函数**不修改** `opts`：连续调用时由调用方把 `res->joints` 写回
 *       `opts->prev`（并令 `opts->nPrev` 等于链内关节数）。
 * @note **本入口不承诺**（"仅供交互预览"的可判定口径，**逐条**）：
 *       ① **位置精度** —— 残差判据**只校刀轴**、**不校刀尖位置**（⚠️ 平移步是
 *          **精确线性解** ⇒ 实测位置误差恒 0.000000000 mm，但**这是"恰好为零"
 *          而非"已校核"** ⇒ 调用方**不得**据此认为本入口承诺位置精度）；
 *       ② **分支最优** —— 不枚举分支，`res->turnCost` 恒 0，`opts->mode` 与
 *          `opts->lockAxis` **不被本入口读取**；
 *       ③ **轴锁死 / 奇异信息** —— `res->lockedMask` 恒 0、`res->cause` 恒
 *          `XN_SING_NONE`；
 *       ④ **增量解的精度等级** —— 自有解是**伪逆近似投影** ⇒ 其**刀轴误差可达
 *          `tolDeg`**（⚠️ **该实测数的场景边界**（D-272 实测补注）：
 *          **0.009648358 度**是在「**零位起 ＋ 两轴一般残差**」族上测到的
 *          （默认容差 0.01 度）；在**任意构型的一般残差**负载上
 *          （如 bench 的 K-02 形状）**强制**走自有解时，实测刀轴误差可达
 *          **0.30078327285897732 度**（≈ 默认容差的 **30 倍**）⇒ ⇒
 *          **本入口在一般构型下几乎总是回退到 `XnIk_SolveDetail`**
 *          （实测自有解命中率 **1/250000**；而把容差放宽到 0.1 度时，
 *          命中率跳到 **82054/250000** ⇒ ⇒ **行为对容差高度敏感**，
 *          **不是一个稳定的门禁对象**）⇒ ⇒ 它**不是**逐位解，
 *          **不得**用于门禁基线。
 * @note **本入口保证**：① 姿态（刀轴）残差超容差 ⇒ **回退** `XnIk_SolveDetail`
 *       （逐位直接解）；② **超行程解一律报错、不裁剪**（同 `XnMachine_CheckJoint`
 *       判据 ⇒ 不可达时返回 `XN_MACH_LIMIT`，**与主路径同输入同错误码**）；
 *       ③ 输出关节向量的**长度与物理串联序**与直接解一致。
 * @note **增量步的算法纪律**（D-212 ④）：伪逆取 `A⁺ = (AᵀA + λI)⁻¹·Aᵀ` —— **Aᵀ 不可省**
 *       （少了它 ⇒ 增量被投到**错误的关节**）；`LogMap` 得出的旋转向量 ω 是**弧度**，
 *       关节角是**度** ⇒ 增量必须**转度**再累加（否则增量小了 **57.2958 倍**）。
 *       二者与本层曾有的 MIXED 闭式解缺陷（D1）**同型**。
 * @note **非有限浮点入参一律拒**（D-94）：`opts` 的 `tolDeg` 与 `work` 帧的
 *       **十二个**分量、`prev[]` 的**被读槽位**、`tip` 与 `axis` 的三分量出现
 *       NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `res`**。
 * @note ⚠️ **本入口可能发**两条**同内容的取代告警**（W155 实测）：本函数自己调一次
 *       `EffectiveWcs`，其委托的 `XnIk_SolveDetail` **又调一次** ⇒ 取代判定发生两次
 *       ⇒ **两条** `XN_DIAG_WARN`（内容相同，status 均为 `XN_OK`）。**这是既有控制流**
 *       （双重调用先于 W155 就存在，只是那时没有诊断）⇒ **刻意不去重**（去重需全局
 *       状态 ⇒ 禁）⇒ ⇒ 宿主**须按「一次调用可能产生多条告警」读**（若按条数计告警
 *       数目，须按入口归并）。判定与告警的语义见 `IK/IK.h` 的 `XnIkOpts.work`。
 */
XnStatus XnIk_SolveIncremental(XnHandle mach, const XnVec3* tip, const XnAxis* axis,
                               const XnIkOpts* opts, XnIkSolveDetail* res);

/**
 * @brief FK 往返校核：把关节角正解回刀尖 + 刀轴并与目标比对。[INTERNAL]
 * @param[in]     mach 机床句柄。
 * @param[in,out] vf   校核上下文（`vf->joints` 为输入；`axisErr`/`posErr` 为输出）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **这是本层唯一的自检**：每个 IK 解都必须过它
 *       （`|FK(IK(tip, axis)) − (tip, axis)| <= opts.tolDeg`）。不满足 ⇒
 *       不得把结果写进刀路——静默输出未校核的解会产生上机才暴露的错位。
 * @note 校核不通过**不是**"误差可接受"：它就是求解失败。
 * @note **非有限浮点入参一律拒**（D-94 / D-98）：`vf->joints[0..nJoints-1]`、
 *       `vf->tip` 与 `vf->axis` 的三分量出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，
 *       且**失败路径不改写** `axisErr` / `posErr`。
 * @note **为什么必须自己守**：非有限时 `axisErr` / `posErr` 会是 NaN，而
 *       "NaN 与任何值的比较恒为 false"会让**调用方**的"误差 <= 容差"判据
 *       **恒不成立**（既不报错也不通过）⇒ FK 往返校核被架空 ⇒ 未校核的解被
 *       写进刀路（过切 / 撞刀风险；D-98：**漏报 = 过切**）。
 * @note **口径：不读 ⇒ 不判**——只判 `joints[0..nJoints-1]`（`FkChain` 只读
 *       `chain.nJoints` 个）；`joints[nJoints..5]` **不被读** ⇒ 不判。
 */
XnStatus XnIk_VerifyFk(XnHandle mach, XnIkVerify* vf);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IK_INVERSE_H */
