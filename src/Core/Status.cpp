/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Status.cpp
 *  模块:   core（L0 底座） / status（错误码）
 *  职责:   错误码的文本化、严重级判定与段号提取——纯查表，无状态
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **文本恒非 NULL，且未登记码要"响"地失败**（Status.h 的 @return 契约）。
 *      诊断路径上不得再失败：若这里返回 NULL，宿主会把它当成"没有错误"，
 *      于是漏登记的新码在日志里静默消失——那比没有错误码更糟。故未登记码
 *      返回哨兵串 XN_UNKNOWN（同族母版 XK 的 XK_UNKNOWN 做法），把"漏登记"
 *      暴露成**可 grep 的字符串**而不是一个空指针。
 *
 *      **未登记码的严重级取 SERIOUS 而非 NONE**（01 篇 §6.3）：漏登记是人为
 *      失误，其后果应当表现为"可诊断的严重错误"，而不是被静默忽略。取 NONE
 *      会让调用方把未知码当成功处理——那正是本规则要防的失败模式。
 *
 *      **fatal 码集固定为 { XN_OOM }**（Status.h 不变量）。fatal 在 CAM 里的
 *      语义比几何内核更重：残料模型与刀路状态**均不可信**，处置方式是丢弃
 *      该 Arena 并重建上下文（Status.h 说明段）。除内存耗尽外，本仓的失败
 *      都是**可回滚**的——操作失败但残料模型与刀路已回到操作前状态，故一律
 *      SERIOUS。CAM 特有的"检出过切/碰撞"与"刀具过载/崩刀风险"是**已成功
 *      执行但带安全告警**（01 篇 §6.4），归 MILD/SERIOUS，刻意不判 FATAL。
 *
 *      **跨层错误码的文本表只能落在 L0**（依赖只向下，depscan D 规则）：
 *      `XnStatus_Text` 是单一入口，而 MOTION/PLAN 段的码定义在 L7/L11 的头里。
 *      L0 不得 include 上层头（那是向上依赖，门禁直接判红），故这两段的码在
 *      本表按 `XN_MAKE_STATUS(XN_SEG_*, 段内序号)` 写出——段号取自 Status.h 的
 *      段宏，段内序号由契约测试（Macros.StatusNumbering）钉死为稠密 1..n。
 *      **代价（须如实登记）**：上层新增码时必须同步本表，否则新码落入未登记
 *      路径、只得到哨兵文本。冻结的 API 未留"注册文本"的口子，故只能靠纪律。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnStatus_Text、XnStatus_Severity、XnStatus_Layer、
 *          XnPrep_FaultText、XnStrat_FaultText
 *  不变量: 文本入口恒返回非 NULL 的静态串；未登记码 ⇒ 哨兵串 XN_UNKNOWN + SERIOUS；
 *          段号恒取自错误码高 16 位；fatal 码集恒为 { XN_OOM }
 *  线程:   immutable（纯查表，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  `kPrepTexts` **加一行** `XN_PREPFAULT_NONFINITE`
 *                    （0.2.0 清单第 9 项"去特征失败分类带出"的配套登记）——
 *                    **既有 8 行的文本一个未改**（查表按**值**逐行比对、**不按
 *                    序号** ⇒ 追加行零破坏）；表长注释 8 ⇒ 9 条。**为什么必须
 *                    同步**：本文件说明段已登记"上层新增码时必须同步本表，否则
 *                    新码落入未登记路径、只得到哨兵文本"⇒ `XN_PREPFAULT_NONFINITE`
 *                    若不登记，`XnPrep_FaultText` 返回哨兵串 XN_PREPFAULT_UNKNOWN
 *                    （**可 grep 但不可区分**）⇒ 登记短名才是可用的诊断串。
 *      2026-10-19  rev1  初版（阶段二：L0 三块基础实现落地之第一块）
 *============================================================================*/

#include "XN/Core/Status.h"

#include <stdint.h>

namespace {

/// 错误码 → 文本的登记表项（文本取**登记短名**，可与源码 grep 对齐）。
struct XnStatusTextRow
{
    XnStatus   code;  ///< 错误码
    const char* text; ///< 文本常量（静态存储期）
};

/// 全部已登记错误码的文本表（XN_OK 在内，共 47 条）。
///
/// 顺序按段号升序，与 Status.h 的段表一一对应；**新增码必须同步本表**
/// （见文件头"跨层错误码的文本表只能落在 L0"一段的代价登记）。
const XnStatusTextRow kStatusTexts[] = {
    /* ── Core 段（L0）：通用码，含唯一的成功码 XN_OK ────────────────────── */
    {XN_OK, "XN_OK"},
    {XN_BAD_PARAM, "XN_BAD_PARAM"},
    {XN_OOM, "XN_OOM"},
    {XN_STALE_HANDLE, "XN_STALE_HANDLE"},
    {XN_WRONG_PARTITION, "XN_WRONG_PARTITION"},
    {XN_NOT_IMPLEMENTED, "XN_NOT_IMPLEMENTED"},
    {XN_OVERFLOW, "XN_OVERFLOW"},
    {XN_LICENSE, "XN_LICENSE"},
    {XN_CANCELLED, "XN_CANCELLED"},
    /* ── MATH 段（L1）──────────────────────────────────────────────────── */
    {XN_MATH_SINGULAR, "XN_MATH_SINGULAR"},
    {XN_MATH_NO_CONVERGE, "XN_MATH_NO_CONVERGE"},
    {XN_MATH_SELF_INTERSECT, "XN_MATH_SELF_INTERSECT"},
    {XN_MATH_DEGENERATE, "XN_MATH_DEGENERATE"},
    /* ── TOOL 段（L2）：兼作工艺安全告警通道 ───────────────────────────── */
    {XN_TOOL_FAULT, "XN_TOOL_FAULT"},
    {XN_TOOL_OVERLOAD, "XN_TOOL_OVERLOAD"},
    {XN_TOOL_FRACTURE_RISK, "XN_TOOL_FRACTURE_RISK"},
    /* ── MACHINE 段（L3）───────────────────────────────────────────────── */
    {XN_MACH_UNKNOWN, "XN_MACH_UNKNOWN"},
    {XN_MACH_TOPO_BAD, "XN_MACH_TOPO_BAD"},
    {XN_MACH_LIMIT, "XN_MACH_LIMIT"},
    {XN_MACH_NO_TOOL, "XN_MACH_NO_TOOL"},
    {XN_MACH_AXIS_LOCK, "XN_MACH_AXIS_LOCK"},
    /* ── PREP 段（L4）──────────────────────────────────────────────────── */
    {XN_PREP_FAULT, "XN_PREP_FAULT"},
    {XN_PREP_UNSEWN, "XN_PREP_UNSEWN"},
    {XN_PREP_TOO_FINE, "XN_PREP_TOO_FINE"},
    /* ── STRATEGY 段（L6）──────────────────────────────────────────────── */
    {XN_STRAT_FAULT, "XN_STRAT_FAULT"},
    {XN_STRAT_EMPTY_REGION, "XN_STRAT_EMPTY_REGION"},
    {XN_STRAT_GOUGE_PREDICT, "XN_STRAT_GOUGE_PREDICT"},
    {XN_STRAT_UNREACHABLE, "XN_STRAT_UNREACHABLE"},
    {XN_STRAT_TOL_NOT_MET, "XN_STRAT_TOL_NOT_MET"},
    /* ── MOTION 段（L7）：码定义在 Motion 层各头，L0 不得向上 include ───── */
    {XN_MAKE_STATUS(XN_SEG_MOTION, 1), "XN_MOTION_LEAD_INFEASIBLE"},
    {XN_MAKE_STATUS(XN_SEG_MOTION, 2), "XN_MOTION_SMOOTH_DEGENERATE"},
    {XN_MAKE_STATUS(XN_SEG_MOTION, 3), "XN_MOTION_LINK_FAULT"},
    {XN_MAKE_STATUS(XN_SEG_MOTION, 4), "XN_MOTION_CORNER_DEGENERATE"},
    /* ── SIM 段（L9）：GOUGE/CLASH 是"成功执行并告警"，非失败 ──────────── */
    {XN_SIM_FAULT, "XN_SIM_FAULT"},
    {XN_SIM_GOUGE_FOUND, "XN_SIM_GOUGE_FOUND"},
    {XN_SIM_CLASH_FOUND, "XN_SIM_CLASH_FOUND"},
    {XN_SIM_STOCK_EXHAUSTED, "XN_SIM_STOCK_EXHAUSTED"},
    /* ── POST 段（L10）─────────────────────────────────────────────────── */
    {XN_POST_FAULT, "XN_POST_FAULT"},
    {XN_POST_DIALECT_UNKNOWN, "XN_POST_DIALECT_UNKNOWN"},
    {XN_POST_MACRO_ERROR, "XN_POST_MACRO_ERROR"},
    {XN_POST_UNREPRESENTABLE, "XN_POST_UNREPRESENTABLE"},
    /* ── PLAN 段（L11）：码定义在 Plan/Template.h，同 MOTION 段的写法 ──── */
    {XN_MAKE_STATUS(XN_SEG_PLAN, 1), "XN_PLAN_FAULT"},
    /* ── IO 段（L12）───────────────────────────────────────────────────── */
    {XN_IO_FAULT, "XN_IO_FAULT"},
    {XN_IO_VERSION, "XN_IO_VERSION"},
    {XN_IO_CRC, "XN_IO_CRC"},
    {XN_IO_LIMIT, "XN_IO_LIMIT"},
    {XN_IO_MALFORMED, "XN_IO_MALFORMED"},
};

/// 几何准备段失败的文本表项。
struct XnPrepTextRow
{
    XnPrepFault fault; ///< 失败种类
    const char* text;  ///< 文本常量（静态存储期）
};

/// 几何准备段失败的文本表（9 条）。
///
/// **登记纪律**：公共枚举 `XnPrepFault` **只追加**，故每追加一个枚举项，本表
/// **必须**同步登记一行 ⇒ 否则 `XnPrep_FaultText` 落到**未登记哨兵串**
/// XN_PREPFAULT_UNKNOWN（诊断上无法区分"未登记"与"本族其它值"）。
/// 本表的**长度**不是契约的一部分（查表按值逐行比对，**不按序号**）⇒ 追加行
/// **不改变**任何既有值的文本（**既有值一个不动**）。
const XnPrepTextRow kPrepTexts[] = {
    {XN_PREPFAULT_OK, "XN_PREPFAULT_OK"},
    {XN_PREPFAULT_NO_BODY, "XN_PREPFAULT_NO_BODY"},
    {XN_PREPFAULT_TOL_BAD, "XN_PREPFAULT_TOL_BAD"},
    {XN_PREPFAULT_NONMANIFOLD, "XN_PREPFAULT_NONMANIFOLD"},
    {XN_PREPFAULT_STOCK_SMALL, "XN_PREPFAULT_STOCK_SMALL"},
    {XN_PREPFAULT_MERGE_REJECTED, "XN_PREPFAULT_MERGE_REJECTED"},
    {XN_PREPFAULT_UNREACHABLE, "XN_PREPFAULT_UNREACHABLE"},
    {XN_PREPFAULT_OTHER, "XN_PREPFAULT_OTHER"},
    {XN_PREPFAULT_NONFINITE, "XN_PREPFAULT_NONFINITE"},
};

/// 刀路策略段失败的文本表项。
struct XnStratTextRow
{
    XnStratFault fault; ///< 失败种类
    const char* text;   ///< 文本常量（静态存储期）
};

/// 刀路策略段失败的文本表（9 条）。
const XnStratTextRow kStratTexts[] = {
    {XN_STRATFAULT_OK, "XN_STRATFAULT_OK"},
    {XN_STRATFAULT_NO_GEOM, "XN_STRATFAULT_NO_GEOM"},
    {XN_STRATFAULT_EMPTY, "XN_STRATFAULT_EMPTY"},
    {XN_STRATFAULT_UNREACHABLE, "XN_STRATFAULT_UNREACHABLE"},
    {XN_STRATFAULT_TOL, "XN_STRATFAULT_TOL"},
    {XN_STRATFAULT_STOCK, "XN_STRATFAULT_STOCK"},
    {XN_STRATFAULT_PARAM, "XN_STRATFAULT_PARAM"},
    {XN_STRATFAULT_MACHINE, "XN_STRATFAULT_MACHINE"},
    {XN_STRATFAULT_OTHER, "XN_STRATFAULT_OTHER"},
};

} // namespace

// ── 错误码文本：登记短名 + 未登记码哨兵 ────────────────────────────────────
// 线性扫描登记表：条目数是常量级（47），且诊断路径不属热路径；
// 换来的是"文本表一处可审计"——漏登记一眼可见，不藏在 switch 的分支里。
const char* XnStatus_Text(XnStatus st)
{
    const int nRows = static_cast<int>(sizeof(kStatusTexts) / sizeof(kStatusTexts[0]));
    for (int i = 0; i < nRows; ++i) {
        if (kStatusTexts[i].code == st) {
            return kStatusTexts[i].text;
        }
    }
    // 未登记码：返回哨兵串而非 NULL（诊断路径上不得再失败，见文件头）
    return "XN_UNKNOWN";
}

// ── 严重级：MILD 是"可忽略的降级"，FATAL 恒为内存耗尽 ──────────────────────
// 未登记码落 default ⇒ SERIOUS（保守默认，宁可回滚；01 篇 §6.3）。
XnSeverity XnStatus_Severity(XnStatus st)
{
    switch (st) {
    case XN_OK:
        return XN_SEV_NONE;
    /* MILD 族：已成功执行但带告警，或显式声明的未实现（可继续） */
    case XN_NOT_IMPLEMENTED:
    case XN_TOOL_OVERLOAD:
    case XN_TOOL_FRACTURE_RISK:
    case XN_STRAT_GOUGE_PREDICT:
        return XN_SEV_MILD;
    /* FATAL 族：引擎状态不可信，处置方式是丢弃 Arena 并重建上下文 */
    case XN_OOM:
        return XN_SEV_FATAL;
    default:
        return XN_SEV_SERIOUS;
    }
}

// ── 段号：错误码高 16 位，供诊断按层路由 ────────────────────────────────────
// 取 16 位掩码：未登记码（含负数形态）也返回确定的段号，不越界。
int32_t XnStatus_Layer(XnStatus st)
{
    const uint32_t bits = static_cast<uint32_t>(st);
    return static_cast<int32_t>((bits >> 16) & 0xFFFFu);
}

// ── 几何准备段失败的文本：登记短名 + 族名哨兵 ──────────────────────────────
const char* XnPrep_FaultText(XnPrepFault fault)
{
    const int nRows = static_cast<int>(sizeof(kPrepTexts) / sizeof(kPrepTexts[0]));
    for (int i = 0; i < nRows; ++i) {
        if (kPrepTexts[i].fault == fault) {
            return kPrepTexts[i].text;
        }
    }
    return "XN_PREPFAULT_UNKNOWN";
}

// ── 刀路策略段失败的文本：登记短名 + 族名哨兵 ──────────────────────────────
const char* XnStrat_FaultText(XnStratFault fault)
{
    const int nRows = static_cast<int>(sizeof(kStratTexts) / sizeof(kStratTexts[0]));
    for (int i = 0; i < nRows; ++i) {
        if (kStratTexts[i].fault == fault) {
            return kStratTexts[i].text;
        }
    }
    return "XN_STRATFAULT_UNKNOWN";
}
