/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestCore.cpp
 *  模块:   tests / Unit（L2 单元层）/ core（错误码文本化、严重级、段归属、
 *          以及 L0 并行槽位数据通道）
 *  职责:   对 src/Core/Status.cpp 的三个查表入口与 src/Core/Thread.cpp 的
 *          带槽并行入口做**行为**断言（非契约常量）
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
 *
 *      **带槽并行（`XnThread_RunChunksInto`，D-89 ①）**：L0 的"槽位数据通道"
 *      ——任务体拿到**本块专属**的输出槽。四组断言：① 每块拿到的槽恰是
 *      `slots + i * slotBytes` 且两两不同（专属 ⇒ 块间不覆盖 ⇒ 并行写不同块
 *      不构成竞态）；② 并行度 1 与并行度 N 的槽内容**逐位一致**（P6 的落点，
 *      也是本组的核心判据）；③ `XN_OVERFLOW` 的三条要求（写出需求数 / 不调用
 *      任何任务体 / 不写任何槽，以哨兵实测）；④ 其余失败**不改写**调用方出参
 *      （`nUsed` 哨兵 + 槽哨兵）。
 *
 *      **为何带槽断言并入既有用例而非新用例**：Runner 的清单交叉校验是**双向**
 *      的（`Runner.cpp` 的 `CrossCheck`：已注册但未写进 `TestMain.cpp` 的声明
 *      清单 ⇒ 判红）。新增 `XN_TEST` 必须同时改 `tests/Framework/TestMain.cpp`，
 *      而该文件**不在本组路权内** ⇒ 断言体并入本文件里已登记的既有用例。
 *      **建议**：负责人在 `TestMain.cpp` 登记专用用例名
 *      `Unit.CoreThreadSlotChannel` 后，把 `sThreadSlotChannel()` 的调用搬进去
 *      （纯搬迁，断言内容一字不改）。
 *
 *      **宿主进度转发面（W97 第三类浮点入参审计）**：`XnHost_ReportProgress`
 *      **不读** `XnHostProgress.fraction`（只查 `NULL` 与 `structSize`，随后把
 *      **整个结构体指针**原样透传给宿主回调）⇒ 引擎侧对该字段**零读点** ⇒ 按
 *      台账的 `NA` 口径（"该入口**不读**该字段 ⇒ 不适用"）**不拒**非有限
 *      （D-131 ③ 不扩大覆盖；D-94 的 `NA` 口径：不做过度校验 ⇒ 会误拒合法调用
 *      方）。本组断言把它**钉住**：① `fraction = NaN` **不被拒**；② 载荷**原样
 *      透传**（位模式逐位不变 ⇒ 引擎既不读、也不改写它）；③ 该入口的两个可能
 *      返回码**恒属 CORE 段**（与本用例主题"实现入口 → 层序"同口径）。
 *      ⚠️ **若将来该字段被接上读点**（例如按 D-131 改为拒非有限）⇒ 本组断言
 *      会**红** ⇒ 那时必须同步改台账处置与 `tools/deadopts-bless.txt` 的豁免
 *      条目（其前提正是"引擎不读该字段"）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Diag.h、
 *           XN/Core/Host.h、XN/Core/Status.h、XN/Core/Thread.h 及 MOTION/PLAN
 *           段的错误码宏所在头
 *  导出:   用例 Unit.CoreStatusText / Unit.CoreStatusSeverity /
 *          Unit.CoreStatusLayer（后者附带 L0 带槽并行断言与宿主进度转发断言）
 *          Unit.CoreThreadSlotChannel / Unit.CoreDiagMsgOwnership
 *  不变量: 每个已登记码的文本恒等于其登记短名；未登记码恒返回
 *          "XN_UNKNOWN" 且严重级为 SERIOUS；段号恒等于其定义层层序；
 *          带槽并行中每块只写自己的槽，并行度 1 与 N 的槽内容逐位一致
 *  线程:   单线程（测试工具；带槽用例内部由被测实现起并行工作线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W27 测试组：把 `Unit.CoreStatusPending`
 *                    占位用例改写为对 src/Core/Status.cpp 的真实断言）
 *      2026-10-20  rev2  增补 L0 带槽并行断言（`XnThread_RunChunksInto`，
 *                    D-89 ①）：专属槽不互相覆盖 / 并行度 1 vs N 逐位一致 /
 *                    `XN_OVERFLOW` 三条要求 / 失败不改写出参
 *      2026-10-21  rev4  **W164 / D-196 ④**：新增独立用例
 *                    `Unit.CoreDiagMsgOwnership`（诊断文本所有权）：① **栈缓冲**
 *                    发布 ⇒ 回读**仍是原文**（修**悬垂指针**：旧实现把调用方的
 *                    指针原样存进环形缓冲）；② 回调里文本**当场可读**；③ **超容**
 *                    ⇒ 截断 + **显式标记**（不静默丢）；④ **并发**写入 ⇒ 文本
 *                    **互不踩踏**。**独立成用例而非并入 `Unit.CoreStatusLayer`**：
 *                    那个用例讲的是**段号与层序** ⇒ 用例名不副实比没有测试更危险。
 *      2026-10-20  rev3  W97（第三类浮点入参审计）：并入**宿主进度转发面**的
 *                    `NA` 钉桩（说明段）——在既有用例 `Unit.CoreStatusLayer` 内
 *                    断言：`XnHost_ReportProgress` **不读** `XnHostProgress.fraction`
 *                    ⇒ 非有限**不被拒**、载荷**原样透传**（位模式逐位不变）、该
 *                    入口的返回码**恒属 CORE 段**。**未新增用例名**（用例声明
 *                    清单在 `tests/Framework/TestMain.cpp`，不在本组独占范围）。
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Host.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Smooth.h"
#include "XN/Plan/Template.h"

#include <limits>
#include <stdio.h>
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

// ── 带槽并行（`XnThread_RunChunksInto`）的断言体 ────────────────────────────
//
// **主题**：L0 Core 的"槽位数据通道"（D-89 ①）——① 每块任务体拿到**本块专属**
// 的输出槽（块间不重叠）；② 并行度 1 与并行度 N 的槽内容**逐位一致**（P6 的
// 落点）；③ `XN_OVERFLOW` **不做部分执行**（不执行任务体、不写槽、只报需求数）；
// ④ 其余失败**不改写**调用方出参（哨兵实测）。
//
// **为何并入既有用例**：Runner 的清单交叉校验是**双向**的（`Runner.cpp` 的
// `CrossCheck`：已注册但未写进声明清单 ⇒ 判红）。新增 `XN_TEST` 必须同时改
// `tests/Framework/TestMain.cpp`，而该文件**不在本组路权内** ⇒ 断言体并入本
// 文件里已登记的既有用例。**建议**：负责人在 `TestMain.cpp` 登记专用用例名
// `Unit.CoreThreadSlotChannel` 后，把 `sThreadSlotChannel()` 的调用搬进去
// （纯搬迁，断言内容一字不改）。

/// 每块槽字节数（64：探针 32 字节 + 32 字节"块专属图案"尾部）。
constexpr int32_t kSlotBytes = 64;

/// 夹具的块数上限（夹具固定 4 块；留余量防"块数写死"的隐含假设）。
constexpr int32_t kMaxChunks = 8;

/// 带槽任务体写入的槽内容（每块一份）。
/// @note 比较面是**整块槽的字节**（`memcmp`）⇒ padding 与全部字段都在比较面内，
///       杜绝"只比首字段"的弱断言。
struct XnSlotProbe
{
    int32_t  chunkIndex;  ///< 任务体写回的块号（须恒等于自己的块号）
    int32_t  begin;       ///< 任务体收到的块起点（含）
    int32_t  end;         ///< 任务体收到的块终点（不含）
    uint64_t sum;         ///< 块内元素摘要（只依赖块边界 ⇒ 与并行度无关）
    uint64_t tail;        ///< 块专属图案（字节全 = 块号 + 1 ⇒ 重叠写立刻显形）
};

/// 带槽任务体的共享上下文。
/// @note "按块分格"的数组里**不同元素是不同对象** ⇒ 并行写不同格不构成数据
///       竞争（C++ 内存模型：race 只发生在同一对象上）。
struct XnSlotCtx
{
    int32_t calls[kMaxChunks];    ///< 每块被调用次数（须恒为 1）
    void*   slotPtr[kMaxChunks];  ///< 每块拿到的槽指针（须两两不同且各归其位）
    char*   slotBase;             ///< 槽数组基址（供**旧**任务体自带基址用）
    int32_t slotBytes;            ///< 每块槽字节数（只读）
};

/// 带槽任务体：把块号、区间与摘要写进**本块专属**的槽。
/// @note 槽尾部再写一段"块专属图案"（字节 = 块号 + 1）：任何越界写或重叠写
///       都会立刻在图案上显形（"各写各的首字段"挡不住这类缺陷）。
void sSlotTask(int32_t chunkIndex, int32_t begin, int32_t end, void* slot, void* user)
{
    XnSlotCtx* ctx = static_cast<XnSlotCtx*>(user);
    XnSlotProbe* probe = static_cast<XnSlotProbe*>(slot);
    char* bytes = static_cast<char*>(slot);

    probe->chunkIndex = chunkIndex;
    probe->begin      = begin;
    probe->end        = end;
    uint64_t sum = 0;
    for (int32_t i = begin; i < end; ++i) {
        sum += static_cast<uint64_t>(i) * 2654435761u;   // 只依赖块边界的摘要
    }
    probe->sum  = sum;
    probe->tail = 0x0101010101010101ull * static_cast<uint64_t>(chunkIndex + 1);

    for (int32_t k = static_cast<int32_t>(sizeof(XnSlotProbe)); k < ctx->slotBytes; ++k) {
        bytes[k] = static_cast<char>(chunkIndex + 1);
    }

    ctx->calls[chunkIndex] += 1;
    ctx->slotPtr[chunkIndex] = slot;
}

/// 无槽任务体：只记录槽指针（用于 `opts == NULL` 的"无输出槽"形态）。
void sNoSlotTask(int32_t chunkIndex, int32_t /*begin*/, int32_t /*end*/, void* slot,
                 void* user)
{
    XnSlotCtx* ctx = static_cast<XnSlotCtx*>(user);
    ctx->calls[chunkIndex] += 1;
    ctx->slotPtr[chunkIndex] = slot;                 // 期望恒为 NULL
}

/// 旧任务体（`XnChunkTask`）：**签名里没有槽参数** ⇒ 只能自带基址（bench 的做法）。
/// @note 它与 `sSlotTask` 写**完全相同**的内容 ⇒ 两条路径的槽内容可直接对拍，
///       这就是"旧入口行为未被本轮改动波及"的**在测证据**。
void sLegacyTask(int32_t chunkIndex, int32_t begin, int32_t end, void* user)
{
    XnSlotCtx* ctx = static_cast<XnSlotCtx*>(user);
    char* bytes = ctx->slotBase + static_cast<int32_t>(chunkIndex) * ctx->slotBytes;
    XnSlotProbe* probe = reinterpret_cast<XnSlotProbe*>(bytes);

    probe->chunkIndex = chunkIndex;
    probe->begin      = begin;
    probe->end        = end;
    uint64_t sum = 0;
    for (int32_t i = begin; i < end; ++i) {
        sum += static_cast<uint64_t>(i) * 2654435761u;
    }
    probe->sum  = sum;
    probe->tail = 0x0101010101010101ull * static_cast<uint64_t>(chunkIndex + 1);

    for (int32_t k = static_cast<int32_t>(sizeof(XnSlotProbe)); k < ctx->slotBytes; ++k) {
        bytes[k] = static_cast<char>(chunkIndex + 1);
    }

    ctx->calls[chunkIndex] += 1;
    ctx->slotPtr[chunkIndex] = bytes;
}

// ── 宿主进度回调的**记录器**（W97：钉住"引擎不读 `fraction`"这一事实）────────
uint64_t g_progressFractionBits = 0;  ///< 宿主回调收到的 `fraction` 的位模式
int32_t  g_progressCalls = 0;         ///< 宿主进度回调被调次数

void sProgressRecorder(const XnHostProgress* progress, void* user)
{
    (void)user;
    g_progressCalls += 1;
    if (progress != nullptr) {
        memcpy(&g_progressFractionBits, &progress->fraction, sizeof(g_progressFractionBits));
    }
}

// ── 诊断通道的文本所有权（W164）──────────────────────────────────────────
//
// **主题**：`XnDiagRecord.msg` 的**所有权**——文本必须由**记录槽自有**
// （W164 的缺陷：旧实现把 `msg` **当指针**存进环形缓冲 ⇒ 调用方用**栈缓冲**
// 发诊断 ⇒ 函数一返回那块栈即失效 ⇒ 宿主回读得到**已被复用的栈内存**）。
//
// **为什么并入既有用例**：用例声明清单在 `tests/Framework/TestMain.cpp`
// （**不在本组路权**）⇒ 禁新增用例名 ⇒ 并入**已登记**的既有用例
// （本文件既有先例：宿主进度转发面亦并入 `Unit.CoreStatusLayer`）。

/// 诊断回调的**记录器**：把收到的文本**当场**拷进观察缓冲（不留指针）。
char    g_diagSinkText[512] = {0};  ///< 回调当场看到的文本
int32_t g_diagSinkCalls = 0;        ///< 诊断回调被调次数
int32_t g_diagSinkLevel = -1;       ///< 诊断回调收到的级别

void sDiagSinkRecorder(const XnDiagRecord* rec, void* user)
{
    (void)user;
    g_diagSinkCalls += 1;
    if (rec == nullptr) {
        return;
    }
    g_diagSinkLevel = static_cast<int32_t>(rec->level);
    if (rec->msg == nullptr) {
        g_diagSinkText[0] = '\0';
        return;
    }
    const size_t n = strlen(rec->msg);
    if (n < sizeof(g_diagSinkText) - 1) {
        memcpy(g_diagSinkText, rec->msg, n + 1);
    } else {
        memcpy(g_diagSinkText, rec->msg, sizeof(g_diagSinkText) - 1);
        g_diagSinkText[sizeof(g_diagSinkText) - 1] = '\0';
    }
}

/// 并发诊断发布的任务体：每块发布 `kDiagPerChunk` 条**互不相同**的文本。
///
/// @note 文本含**块号 + 序号** ⇒ 回读时可逐条核对归属 ⇒ 任何"共用一块可写
///       缓冲"的实现都会让文本互相踩踏（本断言即为此设）。
const int32_t kDiagChunks = 8;       ///< 并发块数
const int32_t kDiagPerChunk = 16;    ///< 每块发布的诊断条数

void sDiagPublishTask(int32_t chunkIndex, int32_t begin, int32_t end, void* slot, void* user)
{
    (void)begin;
    (void)end;
    (void)slot;
    (void)user;
    for (int32_t i = 0; i < kDiagPerChunk; ++i) {
        char text[64];
        const int n = snprintf(text, sizeof(text), "W164-CONC-%d-%d", chunkIndex, i);
        if (n > 0 && static_cast<size_t>(n) < sizeof(text)) {
            XnDiag_Record(XN_DIAG_INFO, XN_OK, text);
        }
    }
}

/// 用**栈缓冲**发布一条诊断（复现 W164 的真缺陷场景）。
///
/// @note 该函数**返回后**那块栈即失效 ⇒ 若实现把调用方的指针**原样**存进
///       环形缓冲 ⇒ 宿主回读得到的是**已被复用的栈内存**（悬垂指针）。
void sDiagPublishFromStack()
{
    char text[96];
    const int n = snprintf(text, sizeof(text), "W164-STACK-AFTER-RETURN");
    if (n > 0 && static_cast<size_t>(n) < sizeof(text)) {
        XnDiag_Record(XN_DIAG_INFO, XN_OK, text);
    }
}

/// 用**大块栈**覆盖刚失效的那片栈内存（把悬垂指针的内容变成可辨识的垃圾）。
void sScrubStack()
{
    char scrub[4096];
    memset(scrub, 'Z', sizeof(scrub));
    XN_CHECK_TRUE(scrub[0] == 'Z');
    XN_CHECK_TRUE(scrub[sizeof(scrub) - 1] == 'Z');
}

} // namespace

// ── 诊断通道"文本所有权"的断言体（W164）──────────────────────────────────
//
// 四组断言：① **栈缓冲**发布 ⇒ 回读**仍是原文**（W164 的真缺陷场景）；
// ② **回调**里文本**当场可读**；③ **超容**消息按既定处置**可观测**
// （截断 + **显式标记** ⇒ 不静默丢）；④ **并发**写入 ⇒ 各条文本**互不踩踏**。
static void sDiagMsgOwnership()
{
    /* ── ① 栈缓冲发布 ⇒ 回读**必须仍是原文**（旧实现存的是**调用方的指针**）──
     *    ①a **同作用域覆写**：缓冲仍在作用域内、内容被涂改 ⇒ 旧实现回读到涂改
     *        后的垃圾（**确定性**红）；新实现回读到**发布时的那份副本**（绿）。
     *    ①b **返回后复用**：函数返回后那块栈即失效，再由另一函数复用同一片栈
     *        ⇒ 旧实现回读的是**已被复用的栈内存**（悬垂指针的真实场景）。 */
    {
        XnDiag_Clear();
        {
            char text[96];
            const int n = snprintf(text, sizeof(text), "W164-STACK-ORIGINAL");
            if (n > 0 && static_cast<size_t>(n) < sizeof(text)) {
                XnDiag_Record(XN_DIAG_INFO, XN_OK, text);
            }
            /* 同一块缓冲被涂改：环形缓冲若只存**指针**，回读就会看到涂改后的内容 */
            memset(text, 'Z', sizeof(text) - 1);
            text[sizeof(text) - 1] = '\0';
        }
        XnDiagRecord recs[2];
        int32_t n = 0;
        int32_t dropped = 0;
        XN_CHECK_STATUS(XnDiag_Read(recs, 2, &n, &dropped));
        XN_CHECK_EQ(n, 1);
        XN_REQUIRE_TRUE(recs[0].msg != nullptr);
        /* ⚠️ 用 **REQUIRE**（失败即中止本用例）而非 CHECK：① 是本组的**根判据**
         *    —— 文本被篡改 ⇒ 后续 ④ 的并发子测在**未修复**的实现上会读到
         *    **已释放的线程栈**（跨线程 use-after-free ⇒ SIGSEGV）⇒ 让进程崩掉
         *    会**掩盖**本用例真正要报的东西 ⇒ 先在此**响地**中止。 */
        XN_REQUIRE_TRUE(strcmp(recs[0].msg, "W164-STACK-ORIGINAL") == 0);
    }
    {
        XnDiag_Clear();
        sDiagPublishFromStack();     // 返回后那块栈即失效
        sScrubStack();               // 复用同一片栈 ⇒ 旧实现会读到涂脏后的垃圾
        XnDiagRecord recs[2];
        int32_t n = 0;
        int32_t dropped = 0;
        XN_CHECK_STATUS(XnDiag_Read(recs, 2, &n, &dropped));
        XN_CHECK_EQ(n, 1);
        XN_REQUIRE_TRUE(recs[0].msg != nullptr);
        XN_REQUIRE_TRUE(strcmp(recs[0].msg, "W164-STACK-AFTER-RETURN") == 0);
    }

    /* ── ② 回调里文本**当场正确**（sink 收到的就是刚发的那条）────────────── */
    {
        XnDiag_SetSink(sDiagSinkRecorder, nullptr);
        g_diagSinkCalls = 0;
        g_diagSinkText[0] = '\0';
        XnDiag_Record(XN_DIAG_INFO, XN_OK, "W164-SINK-TEXT-OK");
        XnDiag_SetSink(nullptr, nullptr);          // 复原（sink 是进程级全局）
        XN_CHECK_EQ(g_diagSinkCalls, 1);
        XN_CHECK_EQ(g_diagSinkLevel, static_cast<int32_t>(XN_DIAG_INFO));
        XN_CHECK_TRUE(strcmp(g_diagSinkText, "W164-SINK-TEXT-OK") == 0);
    }

    /* ── ③ 超容 ⇒ **截断 + 显式标记**：记录**仍在**缓冲里（**不静默丢**）── */
    {
        char big[1024];
        memset(big, 'X', sizeof(big) - 1);
        big[sizeof(big) - 1] = '\0';
        XnDiag_Clear();
        XnDiag_Record(XN_DIAG_INFO, XN_OK, big);
        XnDiagRecord recs[4];
        int32_t n = 0;
        int32_t dropped = 0;
        XN_CHECK_STATUS(XnDiag_Read(recs, 4, &n, &dropped));
        XN_CHECK_EQ(n, 1);                                   // **没被静默丢**
        XN_CHECK_TRUE(recs[0].msg != nullptr);
        XN_CHECK_TRUE(strstr(recs[0].msg, "...[TRUNCATED]") != nullptr);  // 显式标记
        XN_CHECK_TRUE(strlen(recs[0].msg) < 1023);           // 确被截断
        XN_CHECK_TRUE(strncmp(recs[0].msg, "XXXXXXXX", 8) == 0);  // 正文前缀保留
    }

    /* ── ④ 并发写入 ⇒ 各条文本**互不踩踏**（每槽一份 ⇒ 线程安全）──────────
     *    判据：回读到的每条文本都必须是"本块本序号"的那一条，且**恰好一次**
     *    （双射）⇒ 任何共用缓冲的实现都会在这里露馅（文本重复或串味）。 */
    {
        XnChunkPlan plan;
        plan.structSize = static_cast<int32_t>(sizeof(XnChunkPlan));
        XN_CHECK_STATUS(XnThread_PlanChunks(kDiagChunks * kDiagPerChunk, kDiagPerChunk, &plan));
        XN_CHECK_EQ(plan.nChunks, kDiagChunks);

        alignas(XnSlotProbe) char buf[kDiagChunks * kSlotBytes];
        memset(buf, 0, sizeof(buf));
        int32_t nUsed = -1;
        XnParallelOpts opts;
        opts.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
        opts.nThreads   = 8;                    // 真并行
        opts.slotBytes  = kSlotBytes;
        opts.capSlots   = plan.nChunks;
        opts.partition  = -1;                   // 不做取消检查
        opts.reserved0  = 0;
        opts.slots      = buf;
        opts.nUsed      = &nUsed;
        opts.reserved1  = 0;

        XnDiag_Clear();
        XN_CHECK_STATUS(XnThread_RunChunksInto(&plan, &opts, sDiagPublishTask, nullptr));
        XN_CHECK_EQ(nUsed, plan.nChunks);

        const int32_t total = kDiagChunks * kDiagPerChunk;
        XnDiagRecord recs[kDiagChunks * kDiagPerChunk];
        int32_t n = 0;
        int32_t dropped = 0;
        XN_CHECK_STATUS(XnDiag_Read(recs, total, &n, &dropped));
        XN_CHECK_EQ(n, total);                  // 一条不丢
        XN_CHECK_EQ(dropped, 0);

        bool seen[kDiagChunks][kDiagPerChunk];
        memset(seen, 0, sizeof(seen));
        for (int32_t i = 0; i < n; ++i) {       // 遍历按索引升序（确定性）
            XN_REQUIRE_TRUE(recs[i].msg != nullptr);
            int chunk = -1;
            int idx = -1;
            const int got = sscanf(recs[i].msg, "W164-CONC-%d-%d", &chunk, &idx);
            XN_CHECK_EQ(got, 2);
            XN_REQUIRE_TRUE(chunk >= 0 && chunk < kDiagChunks);
            XN_REQUIRE_TRUE(idx >= 0 && idx < kDiagPerChunk);
            XN_CHECK_FALSE(seen[chunk][idx]);   // **恰好一次**（双射）
            seen[chunk][idx] = true;
        }
        for (int32_t c = 0; c < kDiagChunks; ++c) {
            for (int32_t k = 0; k < kDiagPerChunk; ++k) {
                XN_CHECK_TRUE(seen[c][k]);      // 一条不缺
            }
        }
    }
}

// ── 槽位数据通道的断言体（详见文件内"带槽并行"说明块）──────────────────────
static void sThreadSlotChannel()
{
    /* ── 夹具：40 个元素、块长 10 ⇒ 4 块（块边界只由 (total, chunkSize) 决定）── */
    XnChunkPlan plan;
    plan.structSize = static_cast<int32_t>(sizeof(XnChunkPlan));
    XN_CHECK_STATUS(XnThread_PlanChunks(40, 10, &plan));
    XN_CHECK_EQ(plan.nChunks, 4);
    XN_CHECK_EQ(plan.chunkSize, 10);
    XN_CHECK_EQ(plan.total, 40);

    const int32_t nChunks  = plan.nChunks;
    const int32_t usedBytes = nChunks * kSlotBytes;

    alignas(XnSlotProbe) char bufSerial[kMaxChunks * kSlotBytes];
    alignas(XnSlotProbe) char bufParallel[kMaxChunks * kSlotBytes];
    alignas(XnSlotProbe) char bufLegacy[kMaxChunks * kSlotBytes];
    memset(bufSerial, 0, sizeof(bufSerial));
    memset(bufParallel, 0, sizeof(bufParallel));
    memset(bufLegacy, 0, sizeof(bufLegacy));

    XnSlotCtx ctxSerial;
    XnSlotCtx ctxParallel;
    XnSlotCtx ctxLegacy;
    memset(&ctxSerial, 0, sizeof(ctxSerial));
    memset(&ctxParallel, 0, sizeof(ctxParallel));
    memset(&ctxLegacy, 0, sizeof(ctxLegacy));
    ctxSerial.slotBytes   = kSlotBytes;
    ctxParallel.slotBytes = kSlotBytes;
    ctxLegacy.slotBytes   = kSlotBytes;
    ctxLegacy.slotBase    = bufLegacy;

    int32_t nUsedSerial   = -1;
    int32_t nUsedParallel = -1;
    int32_t nUsedLegacy   = -1;

    XnParallelOpts optsSerial;
    optsSerial.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    optsSerial.nThreads   = 1;                     // 串行
    optsSerial.slotBytes  = kSlotBytes;
    optsSerial.capSlots   = nChunks;
    optsSerial.partition  = -1;                    // 不做取消检查
    optsSerial.reserved0  = 0;
    optsSerial.slots      = bufSerial;
    optsSerial.nUsed      = &nUsedSerial;
    optsSerial.reserved1  = 0;

    XnParallelOpts optsParallel;
    optsParallel.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    optsParallel.nThreads   = 8;                   // 真并行（4 块 ⇒ 3 工作线程 + 调用线程）
    optsParallel.slotBytes  = kSlotBytes;
    optsParallel.capSlots   = nChunks;
    optsParallel.partition  = -1;
    optsParallel.reserved0  = 0;
    optsParallel.slots      = bufParallel;
    optsParallel.nUsed      = &nUsedParallel;
    optsParallel.reserved1  = 0;

    XN_CHECK_STATUS(XnThread_RunChunksInto(&plan, &optsSerial, sSlotTask, &ctxSerial));
    XN_CHECK_STATUS(XnThread_RunChunksInto(&plan, &optsParallel, sSlotTask, &ctxParallel));
    XN_CHECK_EQ(nUsedSerial, nChunks);
    XN_CHECK_EQ(nUsedParallel, nChunks);

    /* ── ① 每块拿到的是**本块专属**的槽（块 i 的槽不被块 j 覆盖）──────────── */
    for (int32_t i = 0; i < nChunks; ++i) {
        /* 引擎交给任务体的槽地址必须**恰是** `slots + i * slotBytes` */
        XN_CHECK_TRUE(ctxParallel.slotPtr[i] ==
                      static_cast<void*>(bufParallel + i * kSlotBytes));
        /* 各块槽地址两两不同（共享一个指针 ⇒ 并行写同一块 ⇒ 竞态） */
        for (int32_t j = i + 1; j < nChunks; ++j) {
            XN_CHECK_TRUE(ctxParallel.slotPtr[i] != ctxParallel.slotPtr[j]);
        }
        /* 每块恰好被调用一次（无重跑、无漏跑） */
        XN_CHECK_EQ(ctxParallel.calls[i], 1);
        XN_CHECK_EQ(ctxSerial.calls[i], 1);
    }

    /* 期望槽内容：**独立构造**（不依赖被测实现写出的结果）⇒ 逐字节对拍 */
    alignas(XnSlotProbe) char bufExpect[kMaxChunks * kSlotBytes];
    memset(bufExpect, 0, sizeof(bufExpect));
    for (int32_t i = 0; i < nChunks; ++i) {
        XnSlotProbe* probe = reinterpret_cast<XnSlotProbe*>(bufExpect + i * kSlotBytes);
        probe->chunkIndex = i;
        probe->begin      = i * 10;
        probe->end        = (i + 1) * 10;
        uint64_t sum = 0;
        for (int32_t j = i * 10; j < (i + 1) * 10; ++j) {
            sum += static_cast<uint64_t>(j) * 2654435761u;
        }
        probe->sum  = sum;
        probe->tail = 0x0101010101010101ull * static_cast<uint64_t>(i + 1);
        for (int32_t k = static_cast<int32_t>(sizeof(XnSlotProbe)); k < kSlotBytes; ++k) {
            bufExpect[i * kSlotBytes + k] = static_cast<char>(i + 1);
        }
    }
    XN_CHECK_EQ(memcmp(bufParallel, bufExpect, usedBytes), 0);
    XN_CHECK_EQ(memcmp(bufSerial, bufExpect, usedBytes), 0);

    /* ── ② 核心判据：并行度 1 与并行度 N 的槽内容**逐位一致**（P6 的落点）── */
    XN_CHECK_EQ(memcmp(bufSerial, bufParallel, usedBytes), 0);

    /* ── ③ 旧入口仍在，且与新入口写出**相同**的槽内容（旧入口未被波及）────── */
    XnParallelOpts optsLegacy;
    optsLegacy.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    optsLegacy.nThreads   = 1;
    optsLegacy.slotBytes  = kSlotBytes;
    optsLegacy.capSlots   = nChunks;
    optsLegacy.partition  = -1;
    optsLegacy.reserved0  = 0;
    optsLegacy.slots      = bufLegacy;
    optsLegacy.nUsed      = &nUsedLegacy;
    optsLegacy.reserved1  = 0;
    XN_CHECK_STATUS(XnThread_RunChunks(&plan, &optsLegacy, sLegacyTask, &ctxLegacy));
    XN_CHECK_EQ(nUsedLegacy, nChunks);
    XN_CHECK_EQ(memcmp(bufLegacy, bufExpect, usedBytes), 0);

    /* ── ④ `XN_OVERFLOW`：容量不足 ⇒ 不执行、不写槽、只报需求数 ───────────── */
    alignas(XnSlotProbe) char bufOverflow[kMaxChunks * kSlotBytes];
    alignas(XnSlotProbe) char bufSentinel[kMaxChunks * kSlotBytes];
    memset(bufOverflow, 0xA5, sizeof(bufOverflow));
    memset(bufSentinel, 0xA5, sizeof(bufSentinel));

    int32_t nUsedOverflow = 12345;                 // 哨兵：只有 OVERFLOW 才允许改写
    XnSlotCtx ctxOverflow;
    memset(&ctxOverflow, 0, sizeof(ctxOverflow));
    ctxOverflow.slotBytes = kSlotBytes;

    XnParallelOpts optsOverflow;
    optsOverflow.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    optsOverflow.nThreads   = 4;
    optsOverflow.slotBytes  = kSlotBytes;
    optsOverflow.capSlots   = nChunks - 1;         // 3 < 4 ⇒ 容量不足
    optsOverflow.partition  = -1;
    optsOverflow.reserved0  = 0;
    optsOverflow.slots      = bufOverflow;
    optsOverflow.nUsed      = &nUsedOverflow;
    optsOverflow.reserved1  = 0;

    XN_CHECK_STATUS_EQ(XnThread_RunChunksInto(&plan, &optsOverflow, sSlotTask, &ctxOverflow),
                        XN_OVERFLOW);
    /* (a) 需求数被写出（两段式失败契约） */
    XN_CHECK_EQ(nUsedOverflow, nChunks);
    /* (b) 任务体一次都没被调用（不做部分执行） */
    for (int32_t i = 0; i < nChunks; ++i) {
        XN_CHECK_EQ(ctxOverflow.calls[i], 0);
    }
    /* (c) 槽内容一个字节都没被改写（哨兵 0xA5 仍在） */
    XN_CHECK_EQ(memcmp(bufOverflow, bufSentinel, usedBytes), 0);

    /* ── ⑤ 其余失败：一律不改写调用方出参、不写槽、不执行任务体 ───────────── */
    int32_t nUsedBad = 12345;                      // 哨兵
    alignas(XnSlotProbe) char bufBad[kMaxChunks * kSlotBytes];
    alignas(XnSlotProbe) char bufBadRef[kMaxChunks * kSlotBytes];
    memset(bufBad, 0x5A, sizeof(bufBad));
    memset(bufBadRef, 0x5A, sizeof(bufBadRef));

    XnSlotCtx ctxBad;
    memset(&ctxBad, 0, sizeof(ctxBad));
    ctxBad.slotBytes = kSlotBytes;

    XnParallelOpts optsBad;
    optsBad.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    optsBad.nThreads   = 4;
    optsBad.slotBytes  = kSlotBytes;
    optsBad.capSlots   = nChunks;
    optsBad.partition  = -1;
    optsBad.reserved0  = 0;
    optsBad.slots      = bufBad;
    optsBad.nUsed      = &nUsedBad;
    optsBad.reserved1  = 0;

    /* ① 任务体为 NULL */
    XN_CHECK_STATUS_EQ(XnThread_RunChunksInto(&plan, &optsBad, nullptr, &ctxBad), XN_BAD_PARAM);
    XN_CHECK_EQ(nUsedBad, 12345);
    XN_CHECK_EQ(memcmp(bufBad, bufBadRef, usedBytes), 0);
    /* ② 分块计划的 structSize 不符 */
    XnChunkPlan badPlan = plan;
    badPlan.structSize = static_cast<int32_t>(sizeof(XnChunkPlan)) - 1;
    XN_CHECK_STATUS_EQ(XnThread_RunChunksInto(&badPlan, &optsBad, sSlotTask, &ctxBad),
                        XN_BAD_PARAM);
    XN_CHECK_EQ(nUsedBad, 12345);
    XN_CHECK_EQ(memcmp(bufBad, bufBadRef, usedBytes), 0);
    /* ③ 并行域选项的 structSize 不符 */
    XnParallelOpts optsBadSize = optsBad;
    optsBadSize.structSize = static_cast<int32_t>(sizeof(XnParallelOpts)) - 1;
    XN_CHECK_STATUS_EQ(XnThread_RunChunksInto(&plan, &optsBadSize, sSlotTask, &ctxBad),
                        XN_BAD_PARAM);
    XN_CHECK_EQ(nUsedBad, 12345);
    XN_CHECK_EQ(memcmp(bufBad, bufBadRef, usedBytes), 0);
    /* 失败路径上任务体一次都没被调用 */
    for (int32_t i = 0; i < nChunks; ++i) {
        XN_CHECK_EQ(ctxBad.calls[i], 0);
    }

    /* ── ⑥ 无输出槽形态（`opts == NULL`）⇒ 任务体拿到的槽恒为 NULL ─────────── */
    XnSlotCtx ctxNoSlot;
    memset(&ctxNoSlot, 0, sizeof(ctxNoSlot));
    XN_CHECK_STATUS(XnThread_RunChunksInto(&plan, nullptr, sNoSlotTask, &ctxNoSlot));
    for (int32_t i = 0; i < nChunks; ++i) {
        XN_CHECK_EQ(ctxNoSlot.calls[i], 1);
        XN_CHECK_TRUE(ctxNoSlot.slotPtr[i] == nullptr);
    }
}

// ── 宿主进度转发面的断言体（W97 第三类浮点入参审计；详见文件内说明块）────────
static void sHostProgressForwarding()
{
    const double kNan = std::numeric_limits<double>::quiet_NaN();

    XnHostProgress pg;
    memset(&pg, 0, sizeof(pg));
    pg.structSize = static_cast<int32_t>(sizeof(XnHostProgress));
    pg.stage = 1;
    pg.stageCount = 3;
    pg.done = 2;
    pg.total = 10;
    pg.fraction = kNan;

    /* ① 引擎**不读** `fraction` ⇒ 非有限**不被拒**（台账 `NA` 处置：该入口
     *    **不读**该字段 ⇒ 不适用 ⇒ 不做过度校验 ⇒ 不误拒合法调用方）。 */
    XN_CHECK_STATUS(XnHost_ReportProgress(&pg));

    /* ② 载荷**原样透传**给宿主回调（`fraction` 的位模式**逐位不变** ⇒ 引擎既
     *    不读、也不改写它）。 */
    XnHostCallbacks cb;
    memset(&cb, 0, sizeof(cb));
    cb.structSize = static_cast<int32_t>(sizeof(XnHostCallbacks));
    cb.progress = sProgressRecorder;
    XN_CHECK_STATUS(XnHost_SetCallbacks(&cb));
    g_progressCalls = 0;
    g_progressFractionBits = 0;
    XN_CHECK_STATUS(XnHost_ReportProgress(&pg));
    XN_CHECK_EQ(g_progressCalls, 1);                // 回调确实被调
    uint64_t expectBits = 0;
    memcpy(&expectBits, &kNan, sizeof(expectBits));
    XN_CHECK_EQ(g_progressFractionBits, expectBits); // 原样透传：位模式逐位不变
    XN_CHECK_STATUS(XnHost_SetCallbacks(nullptr));   // 解绑（绑定是**进程级**的）

    /* ③ 该入口的两个可能返回码**恒属 CORE 段**（本用例主题：实现入口 → 层序）。 */
    const XnStatus stOk = XnHost_ReportProgress(&pg);
    const XnStatus stBad = XnHost_ReportProgress(nullptr);
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(stOk)),
                static_cast<long long>(XN_SEG_CORE));
    XN_CHECK_EQ(static_cast<long long>(XnStatus_Layer(stBad)),
                static_cast<long long>(XN_SEG_CORE));
    XN_NOTE("W97 NA 实测：XnHost_ReportProgress 不读 fraction ⇒ NaN 不被拒、"
            "载荷原样透传 ⇒ 处置 NA（不做过度校验）");
}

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

    /* 宿主进度转发面（W97 第三类浮点入参审计）：该入口**不读** `fraction` ⇒ 非
     *   有限**不被拒**（台账 `NA` 处置：零读点 ⇒ 不做过度校验 ⇒ 不误拒合法调用
     *   方）；同时钉住它的两个可能返回码**恒属 CORE 段**（本用例主题）。 */
    sHostProgressForwarding();
}

/// 槽位数据通道（L0 Core 并行槽，D-89 ① / D-99）
///
/// **独立成用例的原因**（负责人裁决）：本组初版把该组断言并入 `Unit.CoreStatusLayer`
/// ——但那个用例讲的是**段号与层序的一致性**，与"分块输出槽"**毫无关系**
/// ⇒ **用例名不副实比没有测试更危险**（后来者会误以为该用例覆盖了它）⇒ 独立成用例。
///
/// 覆盖：`XnThread_RunChunksInto` 的**每块专属槽**（不互相覆盖）、
/// **并行度 1 vs N 逐位一致**（P6 确定性）、`XN_OVERFLOW` 的三条要求
/// （写需求数 + 不执行任务体 + 不写槽）、**失败路径不改写调用方出参**。
XN_TEST(Unit, CoreThreadSlotChannel)
{
    sThreadSlotChannel();
}

/// 诊断文本所有权（W164 / D-196 ④）
///
/// 覆盖：① **栈缓冲**发布 ⇒ 回读**仍是原文**（修**悬垂指针**：旧实现把调用方
/// 的指针**原样**存进环形缓冲 ⇒ 宿主回读得到**已被复用的栈内存**）；② **回调**
/// 里文本**当场可读**；③ **超容** ⇒ 截断 + **显式标记**（**不静默丢**诊断）；
/// ④ **并发**写入 ⇒ 各条文本**互不踩踏**。
///
/// **独立成用例**（与 `CoreThreadSlotChannel` 同理）：`CoreStatusLayer` 讲的是
/// **段号与层序**，与"诊断文本归属"无关 ⇒ **用例名不副实比没有测试更危险**。
XN_TEST(Unit, CoreDiagMsgOwnership)
{
    sDiagMsgOwnership();
}
