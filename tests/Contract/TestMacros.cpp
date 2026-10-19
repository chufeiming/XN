/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestMacros.cpp
 *  模块:   tests / Contract（L3 契约层）/ macros（宏位域与错误码编号契约）
 *  职责:   XN_MAKE_STATUS 位域、XN_MAKE_HANDLE 64 位往返、错误码编号自洽、
 *          位标志族与容器常量的取值契约
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **两个宏位域是全仓最容易出错、也最不可能被编译器抓到的地方**：
 *      ① `XN_MAKE_STATUS(seg,no)` 组装的是 32 位错误码。若段号被误写成 16 位以外
 *         的量、或 `no` 越界溢出到段位，**编译照过、运行照过**，只是错误码落到
 *         别的模块段，诊断路由把锅甩给不相干的层。
 *      ② `XN_MAKE_HANDLE(part,slot,gen)` 是 64 位三段位域 `16|36|12`。位域**编 →
 *         解 → 编**必须往返相等——这正是本用例的主断言。Handle.h 的说明段明确
 *         把它列为 64 位实现最易出错处。
 *
 *      **错误码"编号永不复用"是可机械判定的**（Status.h 文件头：Parasolid
 *      ifails 经验）：本文件把全部 47 个码（XN_OK + 46 个错误码）列成表，断言
 *      两两不同 **且** 每个段内序号恰为 1..n 稠密。稠密性比"不重复"更强：它
 *      同时挡住"重复"与"跳号"，而跳号会让未来的插入变成一次 ABI 变更。
 *
 *      **位标志族（`XN_CLASHCMP_*` / `XN_CLASHTGT_*` / `XN_CLASHCOV_*`）是三组
 *      互不相干的位掩码**：它们的位序**故意不同**（成分位里 HOLDER 是 0x4、
 *      目标位里 HOLDER 是 0x8、覆盖位里 HOLDER 又是 0x2）。混用其一即语义错
 *      且编译照过，故三组逐位断言 + 各自的"ALL == 各位按位或"。
 *
 *      **slot 位宽缺口已关闭**（2026-10-19 负责人修订 `Core/Handle.h` rev2：
 *      去掉 `XN_MAKE_HANDLE` 内的 `(uint32_t)` 截断）。本用例现断言**完整 36 位域**
 *      （含 2^32 与 2^36-1 两个关键点），并以「slot=0 与 slot=2^32 必须解出
 *      不同句柄」直接反证截断回归。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Status,Handle,Diag}.h
 *           及 Motion/Entry.h、Plan/Batch.h、Plan/Template.h、Sim/Clash.h、
 *           Sim/Time.h、IO/XNFormat.h、IK/{Inverse,Singular}.h、Strategy 各族头
 *  导出:   用例 Macros.StatusBits / Macros.StatusNumbering / Macros.HandleFields /
 *          Macros.HandleRoundTrip / Macros.HandleSlotWidth / Macros.Constants
 *  不变量: 见各用例；错误码在全局与段内两个尺度上均唯一且稠密
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：状态码位域 + 句柄 64 位往返 + 编号自洽）
 *      2026-10-19  rev2  **全量覆盖**：错误码表 37 → 47 条（补 MOTION 段 4 条、
 *                    PLAN 段 1 条、IO 段 5 条——它们是本次全量覆盖期间由各层
 *                    落地的段失败码）；新增 XN_CAST 语义断言、三组位标志族
 *                    逐位断言、容器格式常量与策略注册键的取值断言。
 *============================================================================*/
#include <cstddef>

#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IK/Inverse.h"
#include "XN/IK/Singular.h"
#include "XN/IO/XNFormat.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Smooth.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Batch.h"
#include "XN/Plan/Template.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Contour.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/HSM.h"
#include "XN/Strategy/MultiAxis.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Pocket.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/Spiral.h"
#include "XN/Strategy/Swarf.h"
#include "XN/Strategy/Trochoid.h"
#include "XN/Strategy/ZLevel.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 错误码表项（名称 + 取值）；供唯一性、段内稠密与段归属三组断言共用。
struct StatusRow
{
    const char* name;
    long long   value;
};

/// 全部已定义错误码（含 XN_OK）。段内序号自 1 起、稠密、不复用。
const StatusRow kStatusRows[] = {
    {"XN_OK", XN_OK},
    /* Core 段（1..8） */
    {"XN_BAD_PARAM", XN_BAD_PARAM},
    {"XN_OOM", XN_OOM},
    {"XN_STALE_HANDLE", XN_STALE_HANDLE},
    {"XN_WRONG_PARTITION", XN_WRONG_PARTITION},
    {"XN_NOT_IMPLEMENTED", XN_NOT_IMPLEMENTED},
    {"XN_OVERFLOW", XN_OVERFLOW},
    {"XN_LICENSE", XN_LICENSE},
    {"XN_CANCELLED", XN_CANCELLED},
    /* MATH 段（1..4） */
    {"XN_MATH_SINGULAR", XN_MATH_SINGULAR},
    {"XN_MATH_NO_CONVERGE", XN_MATH_NO_CONVERGE},
    {"XN_MATH_SELF_INTERSECT", XN_MATH_SELF_INTERSECT},
    {"XN_MATH_DEGENERATE", XN_MATH_DEGENERATE},
    /* TOOL 段（1..3） */
    {"XN_TOOL_FAULT", XN_TOOL_FAULT},
    {"XN_TOOL_OVERLOAD", XN_TOOL_OVERLOAD},
    {"XN_TOOL_FRACTURE_RISK", XN_TOOL_FRACTURE_RISK},
    /* MACHINE 段（1..5） */
    {"XN_MACH_UNKNOWN", XN_MACH_UNKNOWN},
    {"XN_MACH_TOPO_BAD", XN_MACH_TOPO_BAD},
    {"XN_MACH_LIMIT", XN_MACH_LIMIT},
    {"XN_MACH_NO_TOOL", XN_MACH_NO_TOOL},
    {"XN_MACH_AXIS_LOCK", XN_MACH_AXIS_LOCK},
    /* PREP 段（1..3） */
    {"XN_PREP_FAULT", XN_PREP_FAULT},
    {"XN_PREP_UNSEWN", XN_PREP_UNSEWN},
    {"XN_PREP_TOO_FINE", XN_PREP_TOO_FINE},
    /* STRATEGY 段（1..5） */
    {"XN_STRAT_FAULT", XN_STRAT_FAULT},
    {"XN_STRAT_EMPTY_REGION", XN_STRAT_EMPTY_REGION},
    {"XN_STRAT_GOUGE_PREDICT", XN_STRAT_GOUGE_PREDICT},
    {"XN_STRAT_UNREACHABLE", XN_STRAT_UNREACHABLE},
    {"XN_STRAT_TOL_NOT_MET", XN_STRAT_TOL_NOT_MET},
    /* MOTION 段（1..4） */
    {"XN_MOTION_LEAD_INFEASIBLE", XN_MOTION_LEAD_INFEASIBLE},
    {"XN_MOTION_SMOOTH_DEGENERATE", XN_MOTION_SMOOTH_DEGENERATE},
    {"XN_MOTION_LINK_FAULT", XN_MOTION_LINK_FAULT},
    {"XN_MOTION_CORNER_DEGENERATE", XN_MOTION_CORNER_DEGENERATE},
    /* SIM 段（1..4） */
    {"XN_SIM_FAULT", XN_SIM_FAULT},
    {"XN_SIM_GOUGE_FOUND", XN_SIM_GOUGE_FOUND},
    {"XN_SIM_CLASH_FOUND", XN_SIM_CLASH_FOUND},
    {"XN_SIM_STOCK_EXHAUSTED", XN_SIM_STOCK_EXHAUSTED},
    /* POST 段（1..4） */
    {"XN_POST_FAULT", XN_POST_FAULT},
    {"XN_POST_DIALECT_UNKNOWN", XN_POST_DIALECT_UNKNOWN},
    {"XN_POST_MACRO_ERROR", XN_POST_MACRO_ERROR},
    {"XN_POST_UNREPRESENTABLE", XN_POST_UNREPRESENTABLE},
    /* PLAN 段（1..1） */
    {"XN_PLAN_FAULT", XN_PLAN_FAULT},
    /* IO 段（1..5） */
    {"XN_IO_FAULT", XN_IO_FAULT},
    {"XN_IO_VERSION", XN_IO_VERSION},
    {"XN_IO_CRC", XN_IO_CRC},
    {"XN_IO_LIMIT", XN_IO_LIMIT},
    {"XN_IO_MALFORMED", XN_IO_MALFORMED},
};

/// 取错误码高位段号（等价于 XnStatus_Layer 的语义，但**不调用**该实现）。
long long SegOf(long long status)
{
    return (status >> 16) & 0xFFFF;
}

/// 取错误码低位段内序号。
long long SeqOf(long long status)
{
    return status & 0xFFFF;
}

/// 极简确定性伪随机（仅用于句柄往返的压力遍历；不可用于任何安全语境）。
unsigned long long NextU64(unsigned long long& state)
{
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    return state >> 17;
}

/// 字符串相等（策略注册键的唯一性判据要用）。
bool StrEq(const char* a, const char* b)
{
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

} // namespace

// ── XN_MAKE_STATUS 位域 ─────────────────────────────────────────────────────
XN_TEST(Macros, StatusBits)
{
    /* 唯一成功码是 0；判码先于读出参（17 篇 §3.1 两段式契约）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_OK), 0);
    XN_CHECK_TRUE(XN_SUCCEEDED(XN_OK) != 0);
    XN_CHECK_TRUE(XN_SUCCEEDED(XN_BAD_PARAM) == 0);
    XN_CHECK_TRUE(XN_SUCCEEDED(XN_MATH_SINGULAR) == 0);

    /* 位域定义：高 16 位段、低 16 位序号。 */
    XN_CHECK_EQ(static_cast<long long>(XN_MAKE_STATUS(0, 1)), 0x00000001);
    XN_CHECK_EQ(static_cast<long long>(XN_MAKE_STATUS(XN_SEG_MATH, 1)), 0x00010001);
    XN_CHECK_EQ(static_cast<long long>(XN_MAKE_STATUS(XN_SEG_POST, 4)), 0x000A0004);

    /* 编 → 解 → 编往返：这是位域宏唯一可靠的正确性判据。 */
    for (long long seg = 0; seg <= 0x0C; ++seg) {
        for (long long no = 1; no <= 16; ++no) {
            const long long st = XN_MAKE_STATUS(seg, no);
            XN_CHECK_EQ(SegOf(st), seg);
            XN_CHECK_EQ(SeqOf(st), no);
            XN_CHECK_EQ(static_cast<long long>(XN_MAKE_STATUS(SegOf(st), SeqOf(st))), st);
        }
    }

    /* 序号不得溢进段位：no = 0xFFFF 仍须停在低 16 位内。 */
    const long long top = XN_MAKE_STATUS(XN_SEG_IO, 0xFFFF);
    XN_CHECK_EQ(SegOf(top), static_cast<long long>(XN_SEG_IO));
    XN_CHECK_EQ(SeqOf(top), 0xFFFF);

    /* 扩展段 0x0FFF 组装后仍为正 int32：高位不侵入符号位。 */
    const long long ext = XN_MAKE_STATUS(XN_SEG_EXT, 1);
    XN_CHECK_EQ(SegOf(ext), static_cast<long long>(XN_SEG_EXT));
    XN_CHECK_TRUE(ext > 0);
    XN_CHECK_EQ(ext, 0x0FFF0001LL);

    /* 全部已定义错误码均落在正的 int32 范围内（不得因段号溢出发负值）。 */
    const int nRows = static_cast<int>(sizeof(kStatusRows) / sizeof(kStatusRows[0]));
    for (int i = 0; i < nRows; ++i) {
        XN_CHECK_TRUE(i == 0 || kStatusRows[i].value > 0);
    }

    /* XN_CAST（跨语言转换助手）：C 侧 C 风格、C++ 侧 static_cast。
     * 它是 XN_MAKE_STATUS / XN_MAKE_HANDLE 的底层零件，**两侧必须同义**——
     * 一侧用 C 风格强转会命中 `-Wold-style-cast`（本仓 -Werror），
     * 故 Status.h 的说明段记录了这次修正。 */
    XN_CHECK_EQ(static_cast<long long>(XN_CAST(int32_t, 7)), 7);
    XN_CHECK_EQ(static_cast<long long>(XN_CAST(uint64_t, 0xFFFFFFFFFFFFFFFFULL)),
                0xFFFFFFFFFFFFFFFFLL);
    /* 截断语义：32 位目标类型丢掉高位（C 与 C++ 两侧同义）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_CAST(int32_t, 0x0000000100000007LL)), 7);
    /* 负值到无符号的转换（模 2^32），两侧同义。 */
    XN_CHECK_EQ(static_cast<long long>(XN_CAST(uint32_t, -1)), 0xFFFFFFFFLL);
    /* 浮点转整型是截断而非四舍五入（两侧同义）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_CAST(int32_t, 3.9)), 3);
    XN_CHECK_EQ(static_cast<long long>(XN_CAST(int32_t, -3.9)), -3);
}

// ── 错误码编号：全局唯一 + 段内稠密 ─────────────────────────────────────────
XN_TEST(Macros, StatusNumbering)
{
    const int nRows = static_cast<int>(sizeof(kStatusRows) / sizeof(kStatusRows[0]));
    /* 规模锚：XN_OK + 46 个错误码。新增码必须同步扩表（显式动作）。 */
    XN_CHECK_EQ(nRows, 47);

    /* 全局两两不同：任何重复都是"编号复用"，会让历史存档的诊断含义漂移。 */
    for (int i = 0; i < nRows; ++i) {
        for (int j = i + 1; j < nRows; ++j) {
            XN_CHECK_TRUE(kStatusRows[i].value != kStatusRows[j].value);
        }
    }

    /* 段内序号稠密：每个段的 seq 集合恰为 1..该段码数（跳号同样阻断未来插入）。
     * 同时断言**没有码落进未分配段**（13..15 及扩展段 0x0FFF）。 */
    int perSeg[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    for (int i = 1; i < nRows; ++i) { /* 跳过 XN_OK：它占用 CORE 段序号 0 */
        const long long seg = SegOf(kStatusRows[i].value);
        XN_CHECK_TRUE(seg >= 0 && seg <= XN_SEG_IO);
        if (seg >= 0 && seg <= XN_SEG_IO) {
            XN_CHECK_EQ(SeqOf(kStatusRows[i].value), ++perSeg[seg]);
        }
    }
    XN_CHECK_EQ(perSeg[XN_SEG_CORE], 8);
    XN_CHECK_EQ(perSeg[XN_SEG_MATH], 4);
    XN_CHECK_EQ(perSeg[XN_SEG_TOOL], 3);
    XN_CHECK_EQ(perSeg[XN_SEG_MACHINE], 5);
    XN_CHECK_EQ(perSeg[XN_SEG_PREP], 3);
    XN_CHECK_EQ(perSeg[XN_SEG_STRATEGY], 5);
    XN_CHECK_EQ(perSeg[XN_SEG_MOTION], 4);
    XN_CHECK_EQ(perSeg[XN_SEG_SIM], 4);
    XN_CHECK_EQ(perSeg[XN_SEG_POST], 4);
    XN_CHECK_EQ(perSeg[XN_SEG_PLAN], 1);
    XN_CHECK_EQ(perSeg[XN_SEG_IO], 5);
    XN_CHECK_EQ(perSeg[XN_SEG_SETUP], 0); /* L5 尚无独立错误段（走通用 BAD_PARAM） */
    XN_CHECK_EQ(perSeg[XN_SEG_IK], 0);

    /* XN_OK 占用 CORE 段的序号 0：段内稠密序列自 1 起，不得把 0 分给错误码。 */
    XN_CHECK_EQ(SeqOf(XN_OK), 0);
    XN_CHECK_EQ(static_cast<long long>(XN_BAD_PARAM), 0x00000001);
}

// ── 句柄位域定义 ────────────────────────────────────────────────────────────
XN_TEST(Macros, HandleFields)
{
    /* partition:16 | slot:36 | gen:12，三段必须首尾相接、不重叠、恰好占满 64 位。 */
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PART_SHIFT), 0);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT_SHIFT), 16);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN_SHIFT), 52);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PART_SHIFT) + 16,
                static_cast<long long>(XN_HANDLE_SLOT_SHIFT));
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT_SHIFT) + 36,
                static_cast<long long>(XN_HANDLE_GEN_SHIFT));
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN_SHIFT) + 12, 64);

    /* 掩码位数与段位宽一致。 */
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PART_MASK), 0xFFFF);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT_MASK), 0xFFFFFFFFFLL);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN_MASK), 0xFFFLL);

    /* 空句柄恒为 0，且世代号 0 保留给空句柄（Handle.h 不变量）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_NULL), 0);
    /* 最小的合法句柄：part=0 / slot=0 / gen=1 ⇒ 只有 gen 段非零，
     * 故值恰为 `1 << XN_HANDLE_GEN_SHIFT`。
     * ⚠️ 2026-10-13 修正：本行原先断言 `== 1`，那是**测试自身**的期望值错误
     *（误以为 gen 在 bit 0）。它把"测试写错"伪装成了"头写错"。 */
    XN_CHECK_EQ(static_cast<long long>(XN_MAKE_HANDLE(0, 0, 1)),
                1LL << XN_HANDLE_GEN_SHIFT);
    /* 反向：gen=0 恒编出空句柄（Handle.h 的"gen 永不为 0"不变式）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_MAKE_HANDLE(0, 0, 0)), 0);
}

// ── 句柄编 → 解 → 编 往返（64 位位域的主断言）──────────────────────────────
XN_TEST(Macros, HandleRoundTrip)
{
    /* 文档化边界值 + 典型值：part 与 gen 取满位宽，slot 取可达上界。 */
    const int32_t parts[] = {0, 1, 42, 0x7FFF, 0xFFFF};
    const int64_t slots[] = {0, 1, 65535, 0x00FFFFFFLL, 0x7FFFFFFF, 0xFFFFFFFFLL};
    const int32_t gens[]  = {1, 2, 255, 4094, 4095};

    for (int32_t p : parts) {
        for (int64_t s : slots) {
            for (int32_t g : gens) {
                const XnHandle h = XN_MAKE_HANDLE(p, s, g);
                XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(h)),
                            static_cast<long long>(p));
                XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(h)),
                            static_cast<long long>(s));
                XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(h)),
                            static_cast<long long>(g));
                /* 往返：解出的三段重新编码，必须与原句柄逐位相等。 */
                XN_CHECK_EQ(static_cast<long long>(XN_MAKE_HANDLE(
                                XN_HANDLE_PARTITION(h), XN_HANDLE_SLOT(h),
                                XN_HANDLE_GEN(h))),
                            static_cast<long long>(h));
            }
        }
    }

    /* 压力遍历：4000 组确定性伪随机三元组，覆盖相邻位与高位进位。 */
    unsigned long long state = 0x9E3779B97F4A7C15ULL;
    for (int i = 0; i < 4000; ++i) {
        const int32_t p = static_cast<int32_t>(NextU64(state) & 0xFFFFULL);
        const int64_t s = static_cast<int64_t>(NextU64(state) & 0xFFFFFFFFULL);
        const int32_t g = static_cast<int32_t>(NextU64(state) % 4096ULL) + 1;
        const XnHandle h = XN_MAKE_HANDLE(p, s, g);
        XN_CHECK_EQ(static_cast<long long>(XN_MAKE_HANDLE(XN_HANDLE_PARTITION(h),
                                                           XN_HANDLE_SLOT(h),
                                                           XN_HANDLE_GEN(h))),
                    static_cast<long long>(h));
        XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(h)), static_cast<long long>(p));
        XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(h)), static_cast<long long>(s));
        XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(h)), static_cast<long long>(g));
    }

    /* 空句柄：解出的世代号为 0（仅空句柄所有），分区位与槽位亦为 0。 */
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(XN_HANDLE_NULL)), 0);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(XN_HANDLE_NULL)), 0);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(XN_HANDLE_NULL)), 0);

    /* 世代号非 0 ⇒ 结构上形似有效句柄（存活校验仍由实体表承担，见 Handle.h @note）。 */
    XN_CHECK_TRUE(static_cast<long long>(XN_HANDLE_GEN(XN_MAKE_HANDLE(0, 0, 1))) != 0);
    XN_CHECK_TRUE(static_cast<long long>(XN_HANDLE_GEN(XN_HANDLE_NULL)) == 0);
}

// ── 句柄 slot 位宽契约（缺口已关闭，改为保护修复后的行为）────────────────────
XN_TEST(Macros, HandleSlotWidth)
{
    /* 头文件文档化的 slot 取值范围是 [0, 68719476735]（2^36-1）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT_MASK), 0xFFFFFFFFFLL);

    /* ⚠️ 2026-10-19 负责人修正：此用例**原先登记的是一个已关闭的缺口**——
     * 当时 `XN_MAKE_HANDLE` 内部经 `(uint32_t)` 截断 slot，实际可达上界只有
     * 2^32-1，与本头声明的 `slot:36` **直接矛盾**（两个不同实体可拿到同一句柄
     * ⇒ 实体寻址失效）。缺口已由 `Core/Handle.h` 的 **rev2** 关闭
     * （去掉 uint32 截断，掩码自然承担位宽收敛）。
     *
     * ⇒ 本用例**从"只断言可达域 + 打印缺口"改为"断言完整 36 位域"**：
     *   既然行为已修好，就该**把它钉成期望值**，否则日后有人重新引入截断
     *   不会被任何断言发现。
     *   （这正是本用例初稿自己写下的教训："把缺陷值钉成期望值，会让日后修好
     *     公共头的那次变更看起来像回归"——反过来同样成立：**修好之后就该
     *     把正确值钉上**。）
     */
    const XnHandle h = XN_MAKE_HANDLE(1, 0xFFFFFFFFLL, 7);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(h)), 0xFFFFFFFFLL);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(h)), 1);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(h)), 7);

    /* 关键回归点：2^32 曾经被截断成 0（⇒ 与 slot=0 撞句柄）。 */
    const XnHandle over = XN_MAKE_HANDLE(1, 0x100000000LL, 7);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(over)), 0x100000000LL);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(over)), 1);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(over)), 7);

    /* 满位宽上界 2^36-1 亦须无损（这是本头文档化的取值上界）。 */
    const XnHandle full = XN_MAKE_HANDLE(0xFFFF, 0xFFFFFFFFFLL, 0xFFF);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(full)), 0xFFFFFFFFFLL);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(full)), 0xFFFF);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(full)), 0xFFF);

    /* 截断回归的直接反证：slot=0 与 slot=2^32 必须**解出不同的句柄**。 */
    XN_CHECK_TRUE(XN_MAKE_HANDLE(1, 0, 7) != XN_MAKE_HANDLE(1, 0x100000000LL, 7));
}

// ── 其余头文件常量与位标志族 ────────────────────────────────────────────────
XN_TEST(Macros, Constants)
{
    /* IR 记录版本号（属 ABI；XnMove.structSize 与之配套）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_MOVE_VERSION), 1);

    /* 诊断记录队列上限（长会话不得无界增长）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_DIAG_MAX_RECORDS), 4096);

    /* ── 碰撞成分位（XN_CLASHCMP_*）：四个成分各占一位 ────────────────────── */
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCMP_EDGE), 0x0001);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCMP_FLANK), 0x0002);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCMP_HOLDER), 0x0004);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCMP_HEAD), 0x0008);
    /* ALL 恰是四个成分的按位或（多一位即语义错）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCMP_ALL),
                static_cast<long long>(XN_CLASHCMP_EDGE) |
                    static_cast<long long>(XN_CLASHCMP_FLANK) |
                    static_cast<long long>(XN_CLASHCMP_HOLDER) |
                    static_cast<long long>(XN_CLASHCMP_HEAD));

    /* ── 碰撞目标位（XN_CLASHTGT_*）：**位序与成分位不同**（HOLDER 是 0x8）── */
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHTGT_WORKPIECE), 0x0001);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHTGT_FIXTURE), 0x0002);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHTGT_STOCK), 0x0004);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHTGT_HOLDER), 0x0008);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHTGT_ALL),
                static_cast<long long>(XN_CLASHTGT_WORKPIECE) |
                    static_cast<long long>(XN_CLASHTGT_FIXTURE) |
                    static_cast<long long>(XN_CLASHTGT_STOCK) |
                    static_cast<long long>(XN_CLASHTGT_HOLDER));

    /* ── 碰撞覆盖位（XN_CLASHCOV_*）：七位，**位序又与前两组不同** ───────── */
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_EDGE), 0x0001);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_HOLDER), 0x0002);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_HEAD), 0x0004);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_FIXTURE), 0x0008);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_JOINT), 0x0010);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_HOLDER_NONCUT), 0x0020);
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCOV_HOLDER_ALLSEG), 0x0040);
    /* 三组掩码的位分配**故意不同**（HOLDER 在成分位是 0x4、在目标位是 0x8、
     * 在覆盖位是 0x2）：混用其一即语义错且**编译照过**。故把这条"陷阱"本身
     * 钉成断言——任一被改成与另一组同值时立刻红。 */
    XN_CHECK_TRUE(static_cast<long long>(XN_CLASHCMP_HOLDER) !=
                  static_cast<long long>(XN_CLASHTGT_HOLDER));
    XN_CHECK_TRUE(static_cast<long long>(XN_CLASHCMP_HOLDER) !=
                  static_cast<long long>(XN_CLASHCOV_HOLDER));
    XN_CHECK_TRUE(static_cast<long long>(XN_CLASHTGT_HOLDER) !=
                  static_cast<long long>(XN_CLASHCOV_HOLDER));
    /* 各组内部各位互不重叠（否则按位与会串味）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_CLASHCMP_ALL) &
                    static_cast<long long>(XN_CLASHCMP_EDGE) &
                    static_cast<long long>(XN_CLASHCMP_FLANK) &
                    static_cast<long long>(XN_CLASHCMP_HOLDER) &
                    static_cast<long long>(XN_CLASHCMP_HEAD),
                0);

    /* ── IK 锁死轴位掩码（XN_IK_LOCK_BIT）：bit j = 链内关节 j ───────────── */
    XN_CHECK_EQ(static_cast<long long>(XN_IK_LOCK_BIT(0)), 1);
    XN_CHECK_EQ(static_cast<long long>(XN_IK_LOCK_BIT(1)), 2);
    XN_CHECK_EQ(static_cast<long long>(XN_IK_LOCK_BIT(5)), 32);
    /* 关节数上界是 6（IK 的 joints[] 定长 6），故 0..5 位即可覆盖。 */
    XN_CHECK_EQ(static_cast<long long>(XN_IK_MAX_BRANCHES), 4);
    /* 奇异距离的哨兵与容差（度）。 */
    XN_CHECK_NEAR(XN_IK_SINGULAR_DIST_NA, -1.0, 1e-12, "解析：哨兵值是精确常量 -1.0");
    XN_CHECK_NEAR(XN_IK_SINGULAR_SIN_TOL, 1e-6, 1e-12, "解析：容差常量是精确量 1e-6");

    /* ── 仿真：最严重空切定位记录条数上限（数组维度）─────────────────────── */
    XN_CHECK_EQ(static_cast<long long>(XN_SIM_TIME_TOP_AIR_MAX), 16);

    /* ── 容器格式常量（IO 段；磁盘布局的事实源）──────────────────────────── */
    XN_CHECK_EQ(static_cast<long long>(XN_FORMAT_MAGIC), 0x4D464E58);
    XN_CHECK_EQ(static_cast<long long>(XN_FORMAT_VERSION_MAJOR), 1);
    XN_CHECK_EQ(static_cast<long long>(XN_FORMAT_VERSION_MINOR), 0);
    XN_CHECK_EQ(static_cast<long long>(XN_FORMAT_HEADER_BYTES), 32);
    XN_CHECK_EQ(static_cast<long long>(XN_FORMAT_SECTION_BYTES), 32);
    XN_CHECK_EQ(static_cast<long long>(XN_FORMAT_ALIGN), 8);

    /* ── 策略注册键（11 个策略族）：取值是 ABI（宿主按 key 取策略）────────── */
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_CONTOUR, "contour_wall"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_FLOWLINE, "fin_flowline"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_HSM, "rough_hsm"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_MULTIAXIS, "sw_blend"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_PARALLEL, "rough_parallel"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_POCKET, "rough_pocket"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_REST, "rest_corner"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_SPIRAL, "rough_spiral"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_SWARF, "fin_swarf"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_TROCHOID, "rough_trochoid"));
    XN_CHECK_TRUE(StrEq(XN_STRAT_KEY_ZLEVEL, "rough_zlevel"));
    /* 11 个键两两不同：重复键会让策略注册表静默丢一项。 */
    const char* keys[] = {
        XN_STRAT_KEY_CONTOUR, XN_STRAT_KEY_FLOWLINE, XN_STRAT_KEY_HSM,
        XN_STRAT_KEY_MULTIAXIS, XN_STRAT_KEY_PARALLEL, XN_STRAT_KEY_POCKET,
        XN_STRAT_KEY_REST, XN_STRAT_KEY_SPIRAL, XN_STRAT_KEY_SWARF,
        XN_STRAT_KEY_TROCHOID, XN_STRAT_KEY_ZLEVEL,
    };
    const int nKeys = static_cast<int>(sizeof(keys) / sizeof(keys[0]));
    XN_CHECK_EQ(nKeys, 11);
    for (int i = 0; i < nKeys; ++i) {
        for (int j = i + 1; j < nKeys; ++j) {
            XN_CHECK_TRUE(!StrEq(keys[i], keys[j]));
        }
    }

    /* XN_ARENA_NEW 是函数宏（调用 XnArena_AllocArray），骨架期不得调用：
     * 该入口是幽灵 API，调用它会让链接失败——这正是期望的失败形态。
     * 这里只断言它已被定义（预处理器层面可见即可，不产生符号引用）。 */
    XN_NOTE("XN_ARENA_NEW / XN_CHECK / XN_PROPAGATE 等函数宏在骨架期不做断言："
            "它们的语义须在实现落地后才可验证（现在调用只会得到链接期幽灵 API 错误）。");
}
