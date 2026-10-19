/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSegMap.cpp
 *  模块:   tests / Contract（L3 契约层）/ segmap（错误码段号与分层顺序的一致性）
 *  职责:   XN_SEG_* 与 00 篇 §3 分层顺序的一一对应断言 + 逐码段归属核对
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **段号与层号同源是排障效率的前提**（01 篇 §1.1 原文："静态库名 = 层名 =
 *      错误码段名，三者同源"，理由是 `XnStatus_Layer(st)` 的返回值可直接当作
 *      链接单元筛选键）。一旦某个 `XN_SEG_*` 的值与其层号错位，这个捷径就会把
 *      排障引向错误的模块——而且**没有任何编译或运行期信号**：错误码仍然自洽，
 *      只是归属错了层。
 *
 *      本用例把 13 个层段逐一钉到其层号上，并断言它们**稠密覆盖 0..12**
 *      （0–L11 对应 13 个段；L12 数据交换亦占一段）。段号一旦发布即固定、不得
 *      重排（Status.h 说明段），所以这里的断言是冻结值而非推导值。
 *
 *      **一段如实披露的命名不一致**（见 `SegMap.LayerNames` 的注释）：01 篇 §1.1
 *      的静态库名清单写作 `xn_prep`，而根 `CMakeLists.txt` 实际建的是
 *      `xn_geomprep`（错误码段宏则叫 `XN_SEG_PREP`）。三者同源的纪律在 L4 这一层
 *      尚未落实。本组**不改**任何一方（公共头与根构建文件都不在本组所有权内），
 *      故用 `XN_NOTE` 登记事实，并断言**当前**的实际名以免它被无声改掉。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h 及各层头
 *  导出:   用例 SegMap.LayerSegments / SegMap.LayerNames / SegMap.CodeOwnership
 *  不变量: XN_SEG_{CORE..IO} 的值恰为 0..12 且稠密；XN_SEG_EXT 不落在层区间内
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：13 段 ↔ L0–L12 顺序断言）
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IK/IK.h"
#include "XN/Machine/Machine.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Smooth.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Batch.h"
#include "XN/Plan/Template.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Tool/Tool.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 段号 → 层序对照（00 篇 §3；`seg` 取宏值本身，故本用例不重复定义任何段号）。
struct LayerRow
{
    long long   layerIndex;  ///< 00 篇 §3 的层序（0 = L0 Core）
    const char* layer;       ///< 层名（与静态库名同源，01 篇 §1.1）
    long long   seg;         ///< 对应的 XN_SEG_* 取值
};

/// 13 个层段（L0 Core … L12 数据交换）。
const LayerRow kLayers[] = {
    {0,  "core",     XN_SEG_CORE},
    {1,  "math",     XN_SEG_MATH},
    {2,  "tool",     XN_SEG_TOOL},
    {3,  "machine",  XN_SEG_MACHINE},
    {4,  "geomprep", XN_SEG_PREP},
    {5,  "setup",    XN_SEG_SETUP},
    {6,  "strategy", XN_SEG_STRATEGY},
    {7,  "motion",   XN_SEG_MOTION},
    {8,  "ik",       XN_SEG_IK},
    {9,  "sim",      XN_SEG_SIM},
    {10, "post",     XN_SEG_POST},
    {11, "plan",     XN_SEG_PLAN},
    {12, "io",       XN_SEG_IO},
};

/// 取错误码的段号（语义等价于 `XnStatus_Layer`，但**不调用**该未实现入口）。
long long SegOf(long long status)
{
    return (status >> 16) & 0xFFFF;
}

/// 字符串长度（不引 `<string>`：测试层只用得上这两个字符级助手）。
long long NameLen(const char* s)
{
    long long n = 0;
    while (s[n] != '\0')
        ++n;
    return n;
}

/// 层名是否全为小写字母（01 篇 §4：库名 = 小写层名）。
bool IsLowerName(const char* s)
{
    for (long long i = 0; s[i] != '\0'; ++i) {
        const char c = s[i];
        if (c >= 'A' && c <= 'Z')
            return false;
    }
    return true;
}

} // namespace

// ── 段号 ≡ 层号 ────────────────────────────────────────────────────────────
XN_TEST(SegMap, LayerSegments)
{
    const long long n = static_cast<long long>(sizeof(kLayers) / sizeof(kLayers[0]));
    XN_CHECK_EQ(n, 13);

    /* 逐段：段号 == 层号。这是"三者同源"纪律的字面形态。 */
    for (long long i = 0; i < n; ++i) {
        XN_CHECK_EQ(kLayers[i].seg, kLayers[i].layerIndex);
    }

    /* 稠密：13 个段的取值集合恰为 0..12，无跳号、无重号（重号由 TestMacros 兜底）。 */
    int seen[13] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    for (long long i = 0; i < n; ++i) {
        XN_CHECK_TRUE(kLayers[i].seg >= 0 && kLayers[i].seg <= 12);
        if (kLayers[i].seg >= 0 && kLayers[i].seg <= 12)
            ++seen[kLayers[i].seg];
    }
    for (int i = 0; i < 13; ++i)
        XN_CHECK_EQ(seen[i], 1);

    /* 扩展段必须落在层区间之外（否则插件码会与某个层抢路由）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_SEG_EXT), 0x0FFF);
    XN_CHECK_TRUE(XN_SEG_EXT > XN_SEG_IO);

    /* XN_OK 归属 CORE 段（Status.h 对 XnStatus_Layer 的明文约定）。 */
    XN_CHECK_EQ(SegOf(XN_OK), static_cast<long long>(XN_SEG_CORE));
}

// ── 层名 / 静态库名 ─────────────────────────────────────────────────────────
XN_TEST(SegMap, LayerNames)
{
    XN_NOTE("命名不一致（已登记，未擅改）：01 篇 §1.1 的静态库名清单写作 xn_prep，"
            "而根 CMakeLists.txt 实际建的是 xn_geomprep，错误码段宏为 XN_SEG_PREP。"
            "三者同源纪律在 L4 一层尚未落实；统一它涉及公共头与根构建文件，"
            "不属本组所有权。下方断言钉住**当前**实际名，以防被无声改动。");

    /* 当前实际静态库名（与根 CMakeLists.txt 的 xn_add_layer 调用一致）。 */
    XN_CHECK_EQ(kLayers[0].layer[0], 'c');   /* xn_core */
    XN_CHECK_EQ(kLayers[4].layer[0], 'g');   /* xn_geomprep（注意：非 xn_prep） */
    XN_CHECK_EQ(static_cast<long long>(NameLen(kLayers[4].layer)), 8);

    /* 层名非空且全小写（01 篇 §4 命名规范：库名为小写层名）。 */
    const long long nLayers = static_cast<long long>(sizeof(kLayers) / sizeof(kLayers[0]));
    for (long long i = 0; i < nLayers; ++i) {
        XN_CHECK_TRUE(NameLen(kLayers[i].layer) > 0);
        XN_CHECK_TRUE(IsLowerName(kLayers[i].layer));
    }
}

// ── 逐码段归属 ─────────────────────────────────────────────────────────────
XN_TEST(SegMap, CodeOwnership)
{
    /* 每个错误码必须落在**其定义层**的段里：段归属错 ⇒ 诊断路由把锅甩给错层。
     * 注：TestMacros 的编号判据只能证明"这些码在段内稠密"（即段与序号的
     * **组合**没变），**证明不了"这个码属于哪个段"**——把 `XN_BAD_PARAM`
     * 从 CORE 挪到 MATH 段，两侧的密度判据都会红，但"为什么红"要靠本用例
     * 讲清楚。 */

    /* CORE 段：8 个无层前缀的通用码（段号 0 是全仓的兜底段）。 */
    XN_CHECK_EQ(SegOf(XN_BAD_PARAM), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_OOM), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_STALE_HANDLE), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_WRONG_PARTITION), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_NOT_IMPLEMENTED), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_OVERFLOW), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_LICENSE), static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(SegOf(XN_CANCELLED), static_cast<long long>(XN_SEG_CORE));

    XN_CHECK_EQ(SegOf(XN_MATH_SINGULAR), static_cast<long long>(XN_SEG_MATH));
    XN_CHECK_EQ(SegOf(XN_MATH_DEGENERATE), static_cast<long long>(XN_SEG_MATH));

    XN_CHECK_EQ(SegOf(XN_TOOL_FAULT), static_cast<long long>(XN_SEG_TOOL));
    XN_CHECK_EQ(SegOf(XN_TOOL_OVERLOAD), static_cast<long long>(XN_SEG_TOOL));

    XN_CHECK_EQ(SegOf(XN_MACH_LIMIT), static_cast<long long>(XN_SEG_MACHINE));
    XN_CHECK_EQ(SegOf(XN_MACH_AXIS_LOCK), static_cast<long long>(XN_SEG_MACHINE));

    XN_CHECK_EQ(SegOf(XN_PREP_UNSEWN), static_cast<long long>(XN_SEG_PREP));
    XN_CHECK_EQ(SegOf(XN_PREP_TOO_FINE), static_cast<long long>(XN_SEG_PREP));

    XN_CHECK_EQ(SegOf(XN_STRAT_GOUGE_PREDICT), static_cast<long long>(XN_SEG_STRATEGY));
    XN_CHECK_EQ(SegOf(XN_STRAT_UNREACHABLE), static_cast<long long>(XN_SEG_STRATEGY));

    /* MOTION 段（L7 运动合成）：切入/光顺/跳转/圆角四类失败码。 */
    XN_CHECK_EQ(SegOf(XN_MOTION_LEAD_INFEASIBLE), static_cast<long long>(XN_SEG_MOTION));
    XN_CHECK_EQ(SegOf(XN_MOTION_SMOOTH_DEGENERATE), static_cast<long long>(XN_SEG_MOTION));
    XN_CHECK_EQ(SegOf(XN_MOTION_LINK_FAULT), static_cast<long long>(XN_SEG_MOTION));
    XN_CHECK_EQ(SegOf(XN_MOTION_CORNER_DEGENERATE), static_cast<long long>(XN_SEG_MOTION));

    XN_CHECK_EQ(SegOf(XN_SIM_GOUGE_FOUND), static_cast<long long>(XN_SEG_SIM));
    XN_CHECK_EQ(SegOf(XN_SIM_CLASH_FOUND), static_cast<long long>(XN_SEG_SIM));

    XN_CHECK_EQ(SegOf(XN_POST_DIALECT_UNKNOWN), static_cast<long long>(XN_SEG_POST));
    XN_CHECK_EQ(SegOf(XN_POST_UNREPRESENTABLE), static_cast<long long>(XN_SEG_POST));

    /* PLAN 段（L11 工艺规划）：模板/批次/排程的段失败码。 */
    XN_CHECK_EQ(SegOf(XN_PLAN_FAULT), static_cast<long long>(XN_SEG_PLAN));

    /* IO 段（L12 数据交换）：容器读写失败码。 */
    XN_CHECK_EQ(SegOf(XN_IO_FAULT), static_cast<long long>(XN_SEG_IO));
    XN_CHECK_EQ(SegOf(XN_IO_VERSION), static_cast<long long>(XN_SEG_IO));
    XN_CHECK_EQ(SegOf(XN_IO_CRC), static_cast<long long>(XN_SEG_IO));
    XN_CHECK_EQ(SegOf(XN_IO_LIMIT), static_cast<long long>(XN_SEG_IO));
    XN_CHECK_EQ(SegOf(XN_IO_MALFORMED), static_cast<long long>(XN_SEG_IO));

    /* 跨段语义钉住两条最容易被"顺手挪一下"的码：
     * ① `XN_PREP_TOO_FINE` 归 PREP 段（Tool.h 明文：几何准备阶段的判据，段归属
     *    必须与实际发出阶段一致，否则诊断路由把锅甩给刀具库）；
     * ② 过切族是**成功执行并报告**（MILD/SERIOUS），不是失败路径。 */
    XN_CHECK_TRUE(static_cast<long long>(XN_PREP_TOO_FINE) > static_cast<long long>(XN_OK));
    XN_CHECK_TRUE(static_cast<long long>(XN_SIM_GOUGE_FOUND) >
                  static_cast<long long>(XN_SIM_FAULT));
}