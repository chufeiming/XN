/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   IK.cpp
 *  模块:   ik（L8 机床运动学） / ik（正逆运动学与解选择）
 *  职责:   FK/IK 求解、奇异处理、多解选择与机床坐标变换
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **IK 是 ADR-5 的落点**：刀路里存的是刀尖位置 + 刀轴向量（工件系），
 *      关节角 A/B/C 是**在选定机床后**才解出来的。因此一条刀轨可以先算好、
 *      存档、再按不同机床分别出程序——这是复用工装、多机床生产的刚需。
 *
 *      **奇异不是异常，是需要建模的状态**。当刀轴与某旋转关节轴共线时，该
 *      旋转轴的角不唯一（可绕自身任意转），此时正确行为是**固定该轴取上一
 *      刀位的值**并保持连续，而不是报错。
 *
 *      **本文件是"对外门面"**：真正的求解内核在 `Inverse.cpp`（旋转闭式解、
 *      平移线性解、分支选择、FK 往返校核），奇异性判别在 `Singular.cpp`，
 *      坐标变换在 `PostXf.cpp`。本文件只做三件事：① 把冻结头的入口接到内
 *      核上；② 把内核的层内记录翻译成冻结头的结构体；③ 保证**失败路径不
 *      改写调用方出参**（两段式失败契约）。
 *
 *      **A/B/C 的语义（D-14，2026-10-19 修正）**：`XnMove` 的 `a`/`b`/`c`
 *      取的是「**链中按物理串联序排列的旋转关节**」（≤3 个），**不是**
 *      `joints[3..5]`。后者在 T-T 构型下会把**平移的毫米值**写进 A 角（度）
 *      ——数值范围看着"像角度"，直到上机才炸。本层在 `Inverse.cpp` 的回填
 *      处按**物理串联序**取轴（`BackfillAbc`），并在此复核一遍。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 冻结头把"无解"与"超限"都归到 `XN_MACH_LIMIT`（L8 段无自有错误码），
 *         二者只能靠 `XnIkResult.status` 区分；而**失败路径不改写出参**，
 *         故失败时调用方拿不到该 status——只能从返回码知道"这一刀位没解出"。
 *      ② `XnIkResult` 只有单个 `lockedAxis`（rev2 追加的掩码）与本层的
 *         `XnIkLockedMask` 掩码并存；`XnIkResult.lockedAxis` 按冻结头的注释
 *         语义填**首个**被锁死的链内关节号。
 *      ③ `XnToolpath_At` 只给出**只读**借用视图，而本层契约要求就地回填
 *         A/B/C 与 `jointValid`；冲突与处置见 `Inverse.cpp` 的缺口 ③。
 *
 *      **非有限浮点入参（D-88 / D-64 全树审计；rev2 已兑现）**：`XnIk_Forward`
 *      的 `joints[]` **逐元素**须有限（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。**为什么**
 *      ——NaN 与任何值的比较恒为 false ⇒ NaN 关节角能**穿过**任何范围判据直入
 *      FK 的链连乘 ⇒ **位姿失真**（`tip` / `axis` 变成 NaN，而后续所有判据恒
 *      假 ⇒ 缺陷静默传播）。**实测**（W48 离屏探针，修复前）：`joints[0] = NaN`
 *      ⇒ 返回 `XN_OK` 且 `tip` / `axis` 被写成 NaN。**处置**——只补校验、只报错，
 *      **绝不修正**（不夹 0、不换缺省：那属"自动修正"，`00 篇` §3.3 禁）；校验
 *      在 FK 之前 ⇒ **失败路径不改写调用方出参**（哨兵 0x5A5A5A5A 实测未被改
 *      写）；**合法入参逐位不变**（修复前后出参位模式相同）。**校验口径**见本
 *      文件 `XnIk_Forward` 处的注释。
 *
 *      **非有限浮点入参（D-94 结构体承载浮点审计；rev3 已兑现）**：
 *      `XnIkOpts` 的**全部浮点字段**（`tolDeg` + `work` 帧的十二个分量）须有限；
 *      非有限 ⇒ `XN_BAD_PARAM`，**失败路径不改写调用方出参**（实测哨兵
 *      0x5A5A5A5A 未被改写），**合法入参逐位不变**。**为什么**——`tolDeg` 是
 *      **校核容差**：`+Inf` 让"刀轴夹角 <= 容差"恒成立 ⇒ **FK 往返校核被
 *      架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀风险）；`NaN` 与任何值的
 *      比较恒为 false ⇒ 容差被**静默换成默认 0.01** ⇒ 调用方要求的容差根本没
 *      生效；`work` 帧的 NaN ⇒ 调用方的工件系被**静默丢弃**、改用机床默认系
 *      ⇒ 刀位整体错位。**处置**——只补校验、只报错，**绝不修正**（不夹 0、
 *      不换缺省：`00 篇` §3.3 禁"自动修正"）；校验在**任何落笔之前** ⇒ 失败
 *      不改写出参。**判据只管非有限**：`tolDeg <= 0` 是合法值（头注：`<= 0`
 *      用默认 0.01）⇒ 不得把 0 判成非法。**本文件的两处守卫**：`XnIk_SolvePath`
 *      的入口（批量解算前 ⇒ 刀路**不就地回填**、计数出参不改写）与
 *      `XnIk_Solve` 的内核 `XnIk_SolveDetail`（`Inverse.cpp`）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine、
 *           motion/toolpath、ik/ik
 *  导出:   XnIk_Solve、XnIk_Forward、XnIk_SolvePath
 *           （`XnIkStatus`、`XnIkSolveMode`、`XnIkResult`、`XnIkOpts` 为
 *             冻结头中的类型，实现在头里）
 *  不变量: 输出关节角数 == chain.nJoints；非 AXIS_LOCKED 时刀轴方向与目标
 *          的夹角 <= opts.tolDeg；A/B/C 恒取物理串联序的旋转关节
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L8 运动学实现组：对外门面 / FK / 批量回填）
 *      2026-10-20  rev3  D-94：补 `XnIkOpts` 的浮点入参守卫（非有限 ⇒
 *                    `XN_BAD_PARAM`；失败不改写出参；合法入参逐位不变）。
 *                    另修 `XnIk_SolvePath` 的**未初始化读**：失败路径下
 *                    `stat` 未被写却被读出（UB）并把垃圾值写进调用方出参
 *                    ⇒ 改为零初始化 + 只在统计已产出时照写。
 *      2026-10-20  rev2  D-88：正运动学拒非有限关节角（`XN_BAD_PARAM`；失败
 *                    不改写出参；合法入参逐位不变）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"

#include <cmath>

namespace xn_ik {

// ── 层内共享内核（定义在 `Inverse.cpp`）────────────────────────────────────
void FkChain(const XnKinChain& chain, const double* joints, XnVec3* tip, XnAxis* axis);
bool OptsFinite(const XnIkOpts* opts);   ///< `XnIkOpts` 的浮点字段是否全有限

}  // namespace xn_ik

// ── 逆运动学求解（刀尖 + 刀轴 → 关节角）───────────────────────────────────
extern "C" XnStatus XnIk_Solve(XnHandle mach, const XnVec3* tip, const XnAxis* axis,
                              const XnIkOpts* opts, XnIkResult* res)
{
    if (tip == nullptr || axis == nullptr || res == nullptr) {
        return XN_BAD_PARAM;
    }
    if (res->structSize != static_cast<int32_t>(sizeof(XnIkResult))) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }

    XnIkSolveDetail det;
    det.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    const XnStatus st = XnIk_SolveDetail(mach, tip, axis, opts, &det);
    if (st != XN_OK) {
        return st;                                     // 失败路径不改写调用方出参
    }

    res->status = det.status;
    res->nJoints = det.nJoints;
    for (int32_t j = 0; j < 6; ++j) {
        res->joints[j] = det.joints[j];
    }
    res->axisErr = det.axisErr;
    res->lockedAxis = -1;
    for (int32_t j = 0; j < 32; ++j) {
        if ((det.lockedMask & (XN_CAST(int32_t, 1) << j)) != 0) {
            res->lockedAxis = j;                       // 首个被锁死的链内关节号
            break;
        }
    }
    res->singDist = det.singDist;
    return XN_OK;
}

// ── 正运动学求解（关节角 → 刀尖 + 刀轴）───────────────────────────────────
extern "C" XnStatus XnIk_Forward(XnHandle mach, const double* joints, int32_t n,
                                XnVec3* tip, XnAxis* axis)
{
    if (joints == nullptr || tip == nullptr || axis == nullptr) {
        return XN_BAD_PARAM;
    }
    XnMachine machInfo;
    const XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;
    }
    if (n != machInfo.chain.nJoints) {
        return XN_BAD_PARAM;                            // 关节数须与链一致
    }
    // **D-88：关节角逐元素须有限**（NaN / ±Inf ⇒ 参数值非法 ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么在这里、这个顺序**：
    // ① 放在**关节数校核之后**——此刻 `n` 已等于链关节数（3..6）⇒ 遍历上界受
    //    控，**绝不越界**读取调用方数组（若先遍历而 `n` 与链不符，遍历上界就是
    //    调用方自己声明的长度，声明与实际不符时读越界）。
    // ② 放在 **FK 之前** ⇒ 失败路径**不改写调用方出参**（`tip` / `axis` 保持调用
    //    方原值；哨兵 0x5A5A5A5A 实测未被改写）。
    // ③ **只报错、绝不修正**：不把 NaN 夹到 0、不替换成缺省——那属"自动修正"
    //    （`00 篇` §3.3 禁），且会把"非法输入"伪装成"合法姿态"。
    // ④ 合法入参的返回值与出参**逐位不变**（修复前后位模式相同）。
    for (int32_t j = 0; j < n; ++j) {
        if (!std::isfinite(joints[j])) {
            return XN_BAD_PARAM;
        }
    }
    xn_ik::FkChain(machInfo.chain, joints, tip, axis);
    return XN_OK;
}

// ── 批量求解整条刀路（就地回填 Move 的 A/B/C 与 jointValid）────────────────
extern "C" XnStatus XnIk_SolvePath(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                                  int32_t* nOk, int32_t* nBad, int32_t* nLocked)
{
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }
    // **D-94 / D-88：浮点入参须有限**（理由见 `Inverse.cpp` 的 `OptsFinite`）。
    // 校验在 `XnIk_SolvePathDetail` **之前** ⇒ 批量解算不就地回填任何 Move，
    // 且**失败路径不改写调用方出参**（`nOk` / `nBad` / `nLocked` 保持原值）。
    if (!xn_ik::OptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    // **统计量先零初始化**：失败路径（如 `tp == nullptr`、版本头不符）下
    // `XnIk_SolvePathDetail` **不写** `stat` ⇒ 此前 `stat.nOk` 等是**未初始化
    // 读**（UB），且会把垃圾值写进调用方出参（违反"失败不改写出参"）。
    XnIkPathStat stat = {};
    stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    const XnStatus st = XnIk_SolvePathDetail(mach, tp, opts, &stat);
    // **只在统计已产出时照写**：`XN_MACH_LIMIT`（有坏刀位）时统计正是交付物
    // （"哪些刀位坏了"）⇒ 照写；其余失败（`XN_BAD_PARAM` / `XN_STALE_HANDLE` /
    // `XN_MACH_TOPO_BAD`）**不改写调用方出参**。
    if (st == XN_OK || st == XN_MACH_LIMIT) {
        if (nOk != nullptr) {
            *nOk = stat.nOk;
        }
        if (nBad != nullptr) {
            *nBad = stat.nBad;
        }
        if (nLocked != nullptr) {
            *nLocked = stat.nLocked;
        }
    }
    return st;
}
