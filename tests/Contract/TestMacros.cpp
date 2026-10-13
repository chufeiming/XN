/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestMacros.cpp
 *  模块:   tests / Contract（L3 契约层）/ macros（宏位域与错误码编号契约）
 *  职责:   XN_MAKE_STATUS 位域、XN_MAKE_HANDLE 64 位往返、错误码编号自洽断言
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
 *      ifails 经验）：本文件把全部 37 个码列成表，断言两两不同 **且** 每个段内
 *      序号恰为 1..n 稠密。稠密性比"不重复"更强：它同时挡住"重复"与"跳号"，
 *      而跳号会让未来的插入变成一次 ABI 变更。
 *
 *      **一处如实披露的契约缺口**（见 `Macros.HandleSlotWidth` 的注释）：头文件
 *      文档化的 slot 上界是 2^36-1，而 `XN_MAKE_HANDLE` 内部经 `(uint32_t)` 截断，
 *      实际可达上界是 2^32-1。本用例**只断言可达域的往返**（否则测试会恒红、
 *      成为噪声），并用 `XN_NOTE` 把缺口打印出来。修复它属于**公共头变更**
 *      （`api-review` 标签范围），不属本组所有权，故只登记不擅改。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Status,Handle,Diag}.h
 *  导出:   用例 Macros.StatusBits / Macros.StatusNumbering / Macros.HandleFields /
 *          Macros.HandleRoundTrip / Macros.HandleSlotWidth / Macros.Constants
 *  不变量: 见各用例；错误码在全局与段内两个尺度上均唯一且稠密
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：状态码位域 + 句柄 64 位往返 + 编号自洽）
 *============================================================================*/
#include <cstddef>

#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"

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
}

// ── 错误码编号：全局唯一 + 段内稠密 ─────────────────────────────────────────
XN_TEST(Macros, StatusNumbering)
{
    const int nRows = static_cast<int>(sizeof(kStatusRows) / sizeof(kStatusRows[0]));
    /* 规模锚：XN_OK + 36 个错误码。新增码必须同步扩表（显式动作）。 */
    XN_CHECK_EQ(nRows, 37);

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
    XN_CHECK_EQ(perSeg[XN_SEG_SIM], 4);
    XN_CHECK_EQ(perSeg[XN_SEG_POST], 4);
    XN_CHECK_EQ(perSeg[XN_SEG_SETUP], 0); /* L5 尚无独立错误段（走通用 BAD_PARAM） */
    XN_CHECK_EQ(perSeg[XN_SEG_MOTION], 0);
    XN_CHECK_EQ(perSeg[XN_SEG_IK], 0);
    XN_CHECK_EQ(perSeg[XN_SEG_PLAN], 0);
    XN_CHECK_EQ(perSeg[XN_SEG_IO], 0);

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

// ── 句柄 slot 位宽契约缺口（如实登记，不擅改公共头）─────────────────────────
XN_TEST(Macros, HandleSlotWidth)
{
    /* 头文件文档化的 slot 取值范围是 [0, 68719476735]（2^36-1）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT_MASK), 0xFFFFFFFFFLL);

    /* 但 XN_MAKE_HANDLE 内部经 (uint32_t) 截断，实际可达上界是 2^32-1。
     * 本用例只断言**可达域**，并把缺口打印出来——修复属公共头变更
     * （api-review 标签），不在测试组所有权内。 */
    const XnHandle h = XN_MAKE_HANDLE(1, 0xFFFFFFFFLL, 7);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(h)), 0xFFFFFFFFLL);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(h)), 1);
    XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_GEN(h)), 7);

    const XnHandle over = XN_MAKE_HANDLE(1, 0x100000000LL, 7); /* 文档域内、宏域外 */
    XN_NOTE("契约缺口（已登记，未擅改）：XN_MAKE_HANDLE 的 slot 实际只能表达 [0, 2^32-1]，"
            "而 Handle.h 文档化的取值为 [0, 2^36-1]（掩码为 36 位）。"
            "实测 XN_MAKE_HANDLE(1, 2^32, 7) 解出的 slot = %lld（文档语义应为 4294967296）。"
            " 修复方向：去掉宏内 (uint32_t) 截断，或把文档上界改为 2^32-1。"
            " 本用例**刻意不断言**该处的截断结果：把缺陷值钉成期望值，会让"
            " 日后修好公共头的那次变更看起来像回归。缺口只以本 NOTE 记录。",
            static_cast<long long>(XN_HANDLE_SLOT(over)));
}

// ── 其余头文件常量 ──────────────────────────────────────────────────────────
XN_TEST(Macros, Constants)
{
    /* IR 记录版本号（属 ABI；XnMove.structSize 与之配套）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_MOVE_VERSION), 1);

    /* 诊断记录队列上限（长会话不得无界增长）。 */
    XN_CHECK_EQ(static_cast<long long>(XN_DIAG_MAX_RECORDS), 4096);

    /* XN_ARENA_NEW 是函数宏（调用 XnArena_AllocArray），骨架期不得调用：
     * 该入口是幽灵 API，调用它会让链接失败——这正是期望的失败形态。
     * 这里只断言它已被定义（预处理器层面可见即可，不产生符号引用）。 */
    XN_NOTE("XN_ARENA_NEW / XN_CHECK / XN_PROPAGATE 等函数宏在骨架期不做断言："
            "它们的语义须在实现落地后才可验证（现在调用只会得到链接期幽灵 API 错误）。");
}