/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestCore.cpp
 *  模块:   tests / Unit（L2 单元层）/ core（错误码文本化、严重级与段归属）
 *  职责:   对 src/Core/Status.cpp 的三个查表入口做**行为**断言（非契约常量）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件替代骨架期的 `Unit.CoreStatusPending` 占位**。该占位写于
 *      实现落地之前，其判据是"查表实现尚未落地"这一当时为真的事实；待
 *      `src/Core/Status.cpp` 落地后判据转真 ⇒ XPASS ⇒ 门禁红 ⇒ 强制改写。
 *      实现既已落地，占位即告失效，故此处改为对**真实实现**的直接断言。
 *
 *      **断言的是"实现的行为"而不是"头的常量"**：`XN_SEG_*` 之类的宏由
 *      `tests/Contract/` 覆盖（那是编译期常量，天然可断言）；本文件覆盖的是
 *      **查表逻辑**——文本是否登记、严重级是否分族、未登记码是否响亮地失败。
 *      这两件事是不同的失效面：常量对了而查表漏登记，错误码在日志里仍然
 *      静默消失（`Status.cpp` 文件头所述的失败模式）。
 *
 *      **与 `tests/Contract/TestSegMap.cpp` 的口径必须一致**：两处都断言
 *      "错误码落在其定义层的段里"，但契约层用**位移**自证（`st >> 16`），
 *      本层用**实现入口** `XnStatus_Layer` 自证。两者独立得出同一结论，
 *      才是真正的交叉校验——若实现把高 16 位取错，位移法仍绿而本层会红。
 *      故本文件的层表与 `TestSegMap.cpp` 的 `kLayers` 同源同序。
 *
 *      **未登记码必须"响"地失败**（`Status.h` 的 @return 契约）：返回 NULL 会
 *      让宿主把"漏登记"当成"没有错误"，于是新码在日志里静默消失。正确行为是
 *      返回可 grep 的哨兵串 `XN_UNKNOWN` + 保守的 SERIOUS 严重级。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h
 *           及 MOTION/PLAN 段的错误码宏所在头
 *  导出:   用例 Unit.CoreStatusText / Unit.CoreStatusSeverity /
 *          Unit.CoreStatusLayer
 *  不变量: 每个已登记码的文本恒等于其登记短名；未登记码恒返回
 *          "XN_UNKNOWN" 且严重级为 SERIOUS；段号恒等于其定义层层序
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W27 测试组：把 `Unit.CoreStatusPending`
 *                    占位用例改写为对 src/Core/Status.cpp 的真实断言）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Smooth.h"
#include "XN/Plan/Template.h"

#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 一条错误码的**登记事实**：码 / 登记短名 / 严重级 / 所属层序。
/// @note 表内容与 `src/Core/Status.cpp` 的 `kStatusTexts` 一一对应；
///       本表是"外部观察到的应然"，实现表是"内部实际登记的实然"，
///       两者逐条比对即构成对查表逻辑的断言。
struct XnCodeRow
{
    XnStatus   code;      ///< 错误码
    const char* text;     ///< 登记短名（须与 XnStatus_Text 的返回值逐字相同）
    XnSeverity severity;  ///< 严重级
    int32_t    layer;     ///< 00 篇 §3 的层序（0 = L0 Core）
};

/// 全部已登记错误码（47 条；与 `Status.cpp` 文件头所述的条数一致）。
const XnCodeRow kCodes[] = {
    /* ── Core 段（L0）：通用码，含唯一的成功码 XN_OK ────────────────────── */
    {XN_OK,                   "XN_OK",                   XN_SEV_NONE,    0},
    {XN_BAD_PARAM,            "XN_BAD_PARAM",            XN_SEV_SERIOUS, 0},
    {XN_OOM,                  "XN_OOM",                  XN_SEV_FATAL,   0},
    {XN_STALE_HANDLE,         "XN_STALE_HANDLE",         XN_SEV_SERIOUS, 0},
    {XN_WRONG_PARTITION,      "XN_WRONG_PARTITION",      XN_SEV_SERIOUS, 0},
    {XN_NOT_IMPLEMENTED,      "XN_NOT_IMPLEMENTED",      XN_SEV_MILD,    0},
    {XN_OVERFLOW,             "XN_OVERFLOW",             XN_SEV_SERIOUS, 0},
    {XN_LICENSE,              "XN_LICENSE",              XN_SEV_SERIOUS, 0},
    {XN_CANCELLED,            "XN_CANCELLED",            XN_SEV_SERIOUS, 0},
    /* ── MATH 段（L1）──────────────────────────────────────────────────── */
    {XN_MATH_SINGULAR,        "XN_MATH_SINGULAR",        XN_SEV_SERIOUS, 1},
    {XN_MATH_NO_CONVERGE,     "XN_MATH_NO_CONVERGE",     XN_SEV_SERIOUS, 1},
    {XN_MATH_SELF_INTERSECT,  "XN_MATH_SELF_INTERSECT",  XN_SEV_SERIOUS, 1},
    {XN_MATH_DEGENERATE,      "XN_MATH_DEGENERATE",      XN_SEV_SERIOUS, 1},
    /* ── TOOL 段（L2）：兼作工艺安全告警通道 ───────────────────────────── */
    {XN_TOOL_FAULT,           "XN_TOOL_FAULT",           XN_SEV_SERIOUS, 2},
    {XN_TOOL_OVERLOAD,        "XN_TOOL_OVERLOAD",        XN_SEV_MILD,    2},
    {XN_TOOL_FRACTURE_RISK,   "XN_TOOL_FRACTURE_RISK",   XN_SEV_MILD,    2},
    /* ── MACHINE 段（L3）───────────────────────────────────────────────── */
    {XN_MACH_UNKNOWN,         "XN_MACH_UNKNOWN",         XN_SEV_SERIOUS, 3},
    {XN_MACH_TOPO_BAD,        "XN_MACH_TOPO_BAD",        XN_SEV_SERIOUS, 3},
    {XN_MACH_LIMIT,           "XN_MACH_LIMIT",           XN_SEV_SERIOUS, 3},
    {XN_MACH_NO_TOOL,         "XN_MACH_NO_TOOL",         XN_SEV_SERIOUS, 3},
    {XN_MACH_AXIS_LOCK,       "XN_MACH_AXIS_LOCK",       XN_SEV_SERIOUS, 3},
    /* ── PREP 段（L4）──────────────────────────────────────────────────── */
    {XN_PREP_FAULT,           "XN_PREP_FAULT",           XN_SEV_SERIOUS, 4},
    {XN_PREP_UNSEWN,          "XN_PREP_UNSEWN",          XN_SEV_SERIOUS, 4},
    {XN_PREP_TOO_FINE,        "XN_PREP_TOO_FINE",        XN_SEV_SERIOUS, 4},
    /* ── STRATEGY 段（L6）──────────────────────────────────────────────── */
    {XN_STRAT_FAULT,          "XN_STRAT_FAULT",          XN_SEV_SERIOUS, 6},
    {XN_STRAT_EMPTY_REGION,   "XN_STRAT_EMPTY_REGION",   XN_SEV_SERIOUS, 6},
    {XN_STRAT_GOUGE_PREDICT,  "XN_STRAT_GOUGE_PREDICT",  XN_SEV_MILD,    6},
    {XN_STRAT_UNREACHABLE,    "XN_STRAT_UNREACHABLE",    XN_SEV_SERIOUS, 6},
    {XN_STRAT_TOL_NOT_MET,    "XN_STRAT_TOL_NOT_MET",    XN_SEV_SERIOUS, 6},
    /* ── MOTION 段（L7）：码定义在 Motion 层各头，L0 不得向上 include ───── */
    {XN_MOTION_LEAD_INFEASIBLE,   "XN_MOTION_LEAD_INFEASIBLE",   XN_SEV_SERIOUS, 7},
    {XN_MOTION_SMOOTH_DEGENERATE, "XN_MOTION_SMOOTH_DEGENERATE", XN_SEV_SERIOUS, 7},
    {XN_MOTION_LINK_FAULT,        "XN_MOTION_LINK_FAULT",        XN_SEV_SERIOUS, 7},
    {XN_MOTION_CORNER_DEGENERATE, "XN_MOTION_CORNER_DEGENERATE", XN_SEV_SERIOUS, 7},
    /* ── SIM 段（L9）：GOUGE/CLASH 是"成功执行并告警"，非失败 ──────────── */
    {XN_SIM_FAULT,             "XN_SIM_FAULT",             XN_SEV_SERIOUS, 9},
    {XN_SIM_GOUGE_FOUND,       "XN_SIM_GOUGE_FOUND",       XN_SEV_SERIOUS, 9},
    {XN_SIM_CLASH_FOUND,       "XN_SIM_CLASH_FOUND",       XN_SEV_SERIOUS, 9},
    {XN_SIM_STOCK_EXHAUSTED,   "XN_SIM_STOCK_EXHAUSTED",   XN_SEV_SERIOUS, 9},
    /* ── POST 段（L10）─────────────────────────────────────────────────── */
    {XN_POST_FAULT,            "XN_POST_FAULT",            XN_SEV_SERIOUS, 10},
    {XN_POST_DIALECT_UNKNOWN,  "XN_POST_DIALECT_UNKNOWN",  XN_SEV_SERIOUS, 10},
    {XN_POST_MACRO_ERROR,      "XN_POST_MACRO_ERROR",      XN_SEV_SERIOUS, 10},
    {XN_POST_UNREPRESENTABLE,  "XN_POST_UNREPRESENTABLE",  XN_SEV_SERIOUS, 10},
    /* ── PLAN 段（L11）：码定义在 Plan/Template.h，同 MOTION 段的写法 ──── */
    {XN_PLAN_FAULT,            "XN_PLAN_FAULT",            XN_SEV_SERIOUS, 11},
    /* ── IO 段（L12）───────────────────────────────────────────────────── */
    {XN_IO_FAULT,              "XN_IO_FAULT",              XN_SEV_SERIOUS, 12},
    {XN_IO_VERSION,            "XN_IO_VERSION",            XN_SEV_SERIOUS, 12},
    {XN_IO_CRC,                "XN_IO_CRC",                XN_SEV_SERIOUS, 12},
    {XN_IO_LIMIT,              "XN_IO_LIMIT",              XN_SEV_SERIOUS, 12},
    {XN_IO_MALFORMED,          "XN_IO_MALFORMED",          XN_SEV_SERIOUS, 12},
};

/// 码表条目数（常量，用于把"表被截断/扩容"变成可断言的事实）。
constexpr long long kCodeCount = static_cast<long long>(sizeof(kCodes) / sizeof(kCodes[0]));

/// 层序 → 段号对照（与 `tests/Contract/TestSegMap.cpp` 的 `kLayers` 同源同序）。
struct XnLayerRow
{
    int32_t layerIndex;  ///< 00 篇 §3 的层序（0 = L0 Core）
    int32_t seg;         ///< 对应的 XN_SEG_* 取值
};

/// 13 个层段（L0 Core … L12 数据交换）。
const XnLayerRow kLayers[] = {
    {0,  XN_SEG_CORE},
    {1,  XN_SEG_MATH},
    {2,  XN_SEG_TOOL},
    {3,  XN_SEG_MACHINE},
    {4,  XN_SEG_PREP},
    {5,  XN_SEG_SETUP},
    {6,  XN_SEG_STRATEGY},
    {7,  XN_SEG_MOTION},
    {8,  XN_SEG_IK},
    {9,  XN_SEG_SIM},
    {10, XN_SEG_POST},
    {11, XN_SEG_PLAN},
    {12, XN_SEG_IO},
};

/// 层表条目数。
constexpr long long kLayerCount = static_cast<long long>(sizeof(kLayers) / sizeof(kLayers[0]));

} // namespace

// ── 文本化：已登记码必须逐字命中；未登记码必须"响"地失败 ───────────────────
XN_TEST(Unit, CoreStatusText)
{
    /* 表的条数是冻结事实：47 条（`Status.cpp` 文件头所述）。 */
    XN_CHECK_EQ(kCodeCount, 47);

    /* 逐码：文本恒非 NULL、恒非空、且逐字等于登记短名。
     * 防的回归：查表里把某个码漏登记（→ 哨兵串）或写错短名（→ 日志里
     * 出现一个不存在的名字，运维照着 grep 不到）。 */
    for (long long i = 0; i < kCodeCount; ++i) {
        const char* got = XnStatus_Text(kCodes[i].code);
        XN_CHECK_TRUE(got != nullptr);
        XN_CHECK_TRUE(got[0] != '\0');
        XN_CHECK_EQ(strcmp(got, kCodes[i].text), 0);
    }

    /* 短名两两互异：两个码共用一个短名 ⇒ 日志里分不清是哪一条失败。
     * 防的回归：登记表里复制粘贴导致的短名撞车。 */
    for (long long i = 0; i < kCodeCount; ++i) {
        for (long long j = i + 1; j < kCodeCount; ++j) {
            XN_CHECK_TRUE(strcmp(kCodes[i].text, kCodes[j].text) != 0);
        }
    }

    /* 未登记码：哨兵串而非 NULL（诊断路径上不得再失败）。
     * 防的回归：新增错误码时忘记同步查表 ⇒ 错误在日志里静默消失。 */
    XN_CHECK_EQ(strcmp(XnStatus_Text(XN_MAKE_STATUS(XN_SEG_EXT, 1)), "XN_UNKNOWN"), 0);
    XN_CHECK_EQ(strcmp(XnStatus_Text(XN_MAKE_STATUS(XN_SEG_MATH, 99)), "XN_UNKNOWN"), 0);
    XN_CHECK_EQ(strcmp(XnStatus_Text(XN_MAKE_STATUS(XN_SEG_CORE, 99)), "XN_UNKNOWN"), 0);

    /* 成功码的文本必须可区分于任何错误码（"成功"与"失败"在日志里不能同形）。 */
    XN_CHECK_EQ(strcmp(XnStatus_Text(XN_OK), "XN_OK"), 0);
    XN_CHECK_TRUE(strcmp(XnStatus_Text(XN_OK), "XN_UNKNOWN") != 0);
}

// ── 严重级：四族分派 + fatal 码集固定 + 未登记码取保守默认 ──────────────────
XN_TEST(Unit, CoreStatusSeverity)
{
    /* 逐码：严重级与登记事实一致。 */
    for (long long i = 0; i < kCodeCount; ++i) {
        XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(kCodes[i].code)),
                    static_cast<long long>(kCodes[i].severity));
    }

    /* 成功码恒为 NONE（若为其它级，调用方会把成功当失败处理）。 */
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_OK)),
                static_cast<long long>(XN_SEV_NONE));

    /* fatal 码集固定为 { XN_OOM }（`Status.h` 不变量段）。
     * 防的回归：把某个可回滚的失败码误判为 fatal ⇒ 调用方丢弃整个 Arena，
     * 一条普通参数错误就会把会话里的全部刀路作废。 */
    long long nFatal = 0;
    for (long long i = 0; i < kCodeCount; ++i) {
        if (kCodes[i].severity == XN_SEV_FATAL) {
            ++nFatal;
            XN_CHECK_EQ(kCodes[i].code, XN_OOM);
        }
    }
    XN_CHECK_EQ(nFatal, 1);

    /* MILD 族是"已成功执行但带告警"或"显式声明的未实现"，**不是**失败。
     * 防的回归：过切/过载被误判为 SERIOUS/FATAL ⇒ 上层误判为执行失败。 */
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_NOT_IMPLEMENTED)),
                static_cast<long long>(XN_SEV_MILD));
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_TOOL_OVERLOAD)),
                static_cast<long long>(XN_SEV_MILD));
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_TOOL_FRACTURE_RISK)),
                static_cast<long long>(XN_SEV_MILD));
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_STRAT_GOUGE_PREDICT)),
                static_cast<long long>(XN_SEV_MILD));

    /* 过切（SIM 段）是 SERIOUS 而非 NONE/FATAL：不是失败，但必须可见。 */
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_SIM_GOUGE_FOUND)),
                static_cast<long long>(XN_SEV_SERIOUS));
    XN_CHECK_TRUE(XnStatus_Severity(XN_SIM_GOUGE_FOUND) != XN_SEV_NONE);
    XN_CHECK_TRUE(XnStatus_Severity(XN_SIM_GOUGE_FOUND) != XN_SEV_FATAL);

    /* 未登记码取 SERIOUS（保守默认，宁可回滚）。防的回归：取 NONE 会让
     * 调用方把未知码当成功处理——那正是这条规则要防的失败模式。 */
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_MAKE_STATUS(XN_SEG_EXT, 1))),
                static_cast<long long>(XN_SEV_SERIOUS));
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Severity(XN_MAKE_STATUS(XN_SEG_MATH, 99))),
                static_cast<long long>(XN_SEV_SERIOUS));
}

// ── 段归属：实现入口必须与层序一致（与契约层的位移法互为交叉校验）────────
XN_TEST(Unit, CoreStatusLayer)
{
    /* 逐码：段号恒等于其定义层的层序。 */
    for (long long i = 0; i < kCodeCount; ++i) {
        XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(kCodes[i].code)),
                    kCodes[i].layer);
    }

    /* 逐段：段号 == 层号（00 篇 §3 的"三者同源"纪律）。
     * ⚠️ 契约层 `TestSegMap.cpp` 用位移自证，本层用**实现入口**自证——
     *    两者独立得出同一结论，才是真交叉校验。 */
    XN_CHECK_EQ(kLayerCount, 13);
    for (long long i = 0; i < kLayerCount; ++i) {
        XN_CHECK_EQ(kLayers[i].seg, kLayers[i].layerIndex);
        XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(XN_MAKE_STATUS(kLayers[i].seg, 1))),
                    kLayers[i].layerIndex);
    }

    /* 稠密覆盖 0..12（无跳号、无重号）：跳号会让"按段号路由"的查表漏层。 */
    int seen[13] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    for (long long i = 0; i < kLayerCount; ++i) {
        XN_CHECK_TRUE(kLayers[i].seg >= 0 && kLayers[i].seg <= 12);
        if (kLayers[i].seg >= 0 && kLayers[i].seg <= 12)
            ++seen[kLayers[i].seg];
    }
    for (int i = 0; i < 13; ++i)
        XN_CHECK_EQ(seen[i], 1);

    /* XN_OK 归 CORE 段（`Status.h` 对 XnStatus_Layer 的明文约定）。 */
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(XN_OK)),
                static_cast<long long>(XN_SEG_CORE));

    /* 扩展段落在层区间之外：插件码不得与某个层抢诊断路由。 */
    XN_CHECK_TRUE(XN_SEG_EXT > XN_SEG_IO);
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(XN_MAKE_STATUS(XN_SEG_EXT, 1))),
                static_cast<long long>(XN_SEG_EXT));

    /* 未登记码的段号仍确定（取高 16 位），不得越界或返回垃圾。 */
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(XN_MAKE_STATUS(XN_SEG_MATH, 99))),
                static_cast<long long>(XN_SEG_MATH));
}
