/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestLayout.cpp
 *  模块:   tests / Contract（L3 契约层）/ layout（结构体布局与 ABI 快照）
 *  职责:   带 structSize 的公共结构体的 sizeof/offsetof 断言与跨 ABI 不变量
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么结构体布局属契约**（20 篇 §3 冻结纪律第 2 条、G5 的对象）：
 *      这些结构体是**宿主与引擎之间的边界**——`XnMove` 进刀路存档、`XnSimOpts`
 *      带调用方预分配数组的指针、`XnDiagRecord` 进宿主注入的诊断回调。三类越界
 *      后果都不是"崩溃"而是"静默错值"：指针字段错位会让宿主把别的内存当命中
 *      数组读，`structSize` 错位则让版本协商读到栈残值。故布局必须被钉死。
 *
 *      **插字段比删字段更危险**（20 篇 原文）：插字段会改变其后所有成员的偏移，
 *      而删字段至少还留在源码 diff 里。故本文件对**每一个**成员都断言偏移，
 *      而不只对关键成员。
 *
 *      **两档断言，理由不同**：
 *        ① `XN_CHECK_FIELD_ORDER` + `structSize` 在偏移 0 —— **跨 ABI 恒成立**，
 *           任何支持平台上都必须过；
 *        ② `XN_CHECK_OFFSET` / `XN_CHECK_SIZE` 的绝对数值 —— 是**x64 快照**
 *           （8 字节类型按 8 对齐；LP64 与 LLP64 在此一致，x64 Windows 与 x64
 *           Linux 布局相同）。非 x64 平台上跳过并**显式记 NOTE**，而不是拿一份
 *           别的 ABI 的数字来判红——那种"假红"会把排查引向完全无关的方向。
 *           换 ABI 时正确做法是**重做基线**（01 篇 §1.4），不是改这里的数字。
 *
 *      **覆盖范围**：10 个带 `structSize` 的版本化结构体（`XnMove` /
 *      `XnToolpathStats` / `XnArenaQuota` / `XnStockModel` / `XnIkOpts` /
 *      `XnIkResult` / `XnSimOpts` / `XnSimReport` / `XnPostOpts` /
 *      `XnPostResult`）+ `XnDiagRecord`（宿主回调边界）+ 数学基座
 *      （`XnVec2`/`XnVec3`/`XnFrame`）+ `XnSimHit` / `XnParamDesc` /
 *      `XnStrategyDesc`。
 *      **不覆盖** `[EVOLVING]` 且会尾部追加的结构体（`XnToolOpts` /
 *      `XnMachineOpts`）：把它们写进快照会造成**预期内的红**，反而淹没真回归。
 *      不透明类型（`XnArena` / `XnToolpath`）按契约本就无布局，不参与。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN 的 13 个公共头
 *  导出:   用例 Layout.AbiPortable / Layout.Core / Layout.Math / Layout.Move /
 *          Layout.Setup / Layout.Strategy / Layout.Ik / Layout.Sim / Layout.Post
 *  不变量: 见各用例；跨 ABI 部分恒成立，x64 快照部分与 docs/ABI 基线一致
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：14 个结构体的布局快照 + 跨 ABI 不变量）
 *============================================================================*/
#include <cstddef>

#include "XN/Core/Diag.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IK/IK.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"
#include "XN/Strategy/Strategy.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// x64（8 字节类型按 8 对齐）判定：LP64 与 LLP64 在此布局一致，故合并为一档。
#if defined(_WIN64) || defined(_M_ARM64) || defined(__LP64__) || defined(__x86_64__) || \
    defined(__aarch64__)
#define XN_TEST_ABI_X64 1
#endif

/// 字段顺序断言（**跨 ABI 恒成立**）：任何平台上成员偏移都不得倒序。
#define XN_CHECK_FIELD_ORDER(type, f1, f2) \
    XN_CHECK_TRUE(offsetof(type, f1) < offsetof(type, f2))

/// 版本化结构体的首字段断言（**跨 ABI 恒成立**，20 篇 §3 冻结纪律第 4 条）。
/// @note 用 `static_assert` 而非运行期断言：`structSize` 打在头字段是**契约**，
///       实现方与调用方双重校验的依据；它若不在 0，版本协商从一开始就无意义。
#define XN_CHECK_STRUCT_SIZE_HEAD(type) \
    static_assert(offsetof(type, structSize) == 0, #type " 的 structSize 必须在偏移 0")

} // namespace

#if defined(XN_TEST_ABI_X64)

/// 成员偏移快照断言（x64 ABI）。
#define XN_CHECK_OFFSET(type, field, expect) \
    XN_CHECK_EQ(static_cast<long long>(offsetof(type, field)), static_cast<long long>(expect))

/// 结构体尺寸快照断言（x64 ABI）。
#define XN_CHECK_SIZE(type, expect) \
    XN_CHECK_EQ(static_cast<long long>(sizeof(type)), static_cast<long long>(expect))

#else

/// 非 x64 平台：不比对绝对偏移（那会变成指向无关方向的假红），只留字段顺序断言。
#define XN_CHECK_OFFSET(type, field, expect) \
    do {                                     \
    } while (0)
#define XN_CHECK_SIZE(type, expect) \
    do {                            \
    } while (0)

#endif

// ── 跨 ABI 不变量 ──────────────────────────────────────────────────────────
XN_TEST(Layout, AbiPortable)
{
#if !defined(XN_TEST_ABI_X64)
    XN_NOTE("当前非 x64 平台：绝对偏移快照已跳过，只校验字段顺序与 structSize 头位；"
            "换 ABI 时应重做 docs/ABI 基线（01 篇 §1.4），而不是改本文件的数字");
#endif

    /* 版本化结构体的 structSize 一律打头（20 篇 冻结纪律第 4 条）。 */
    XN_CHECK_STRUCT_SIZE_HEAD(XnMove);
    XN_CHECK_STRUCT_SIZE_HEAD(XnToolpathStats);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArenaQuota);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockModel);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPostOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPostResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDiagRecord);

    /* 对齐下界：含 double 的结构体，对齐不得小于 8（否则 double 被错位，x86 亦然）。 */
    XN_CHECK_TRUE(alignof(XnMove) >= alignof(double));
    XN_CHECK_TRUE(alignof(XnSimOpts) >= alignof(double));
    XN_CHECK_TRUE(alignof(XnPostOpts) >= alignof(double));
    XN_CHECK_TRUE(alignof(XnIkOpts) >= alignof(double));

    /* 字段顺序（与头文件声明序一致，任何平台都不得倒序）。 */
    XN_CHECK_FIELD_ORDER(XnMove, structSize, kind);
    XN_CHECK_FIELD_ORDER(XnMove, tool, pt);
    XN_CHECK_FIELD_ORDER(XnMove, pt, axis);
    XN_CHECK_FIELD_ORDER(XnMove, feed, speedMode);
    XN_CHECK_FIELD_ORDER(XnMove, rpmMax, arcPlane);
    XN_CHECK_FIELD_ORDER(XnMove, arcFull, center);
    XN_CHECK_FIELD_ORDER(XnMove, center, radius);
    XN_CHECK_FIELD_ORDER(XnMove, radius, comp);
    XN_CHECK_FIELD_ORDER(XnMove, link, jointValid);
    XN_CHECK_FIELD_ORDER(XnMove, jointValid, pad0);
    XN_CHECK_FIELD_ORDER(XnMove, pad0, a);
    XN_CHECK_FIELD_ORDER(XnMove, b, c);

    XN_CHECK_FIELD_ORDER(XnSimReport, structSize, fault);
    XN_CHECK_FIELD_ORDER(XnSimReport, nClash, maxGouge);
    XN_CHECK_FIELD_ORDER(XnIkOpts, work, prev);
    XN_CHECK_FIELD_ORDER(XnIkOpts, nPrev, tolDeg);
    XN_CHECK_FIELD_ORDER(XnPostResult, nModalSaved, text);
    XN_CHECK_FIELD_ORDER(XnPostResult, text, bytes);
    XN_CHECK_FIELD_ORDER(XnDiagRecord, status, file);
    XN_CHECK_FIELD_ORDER(XnDiagRecord, msg, seq);
}

// ── Core：XnArenaQuota / XnDiagRecord ───────────────────────────────────────
XN_TEST(Layout, Core)
{
    /* XnArenaQuota：配额安全阀（Mem.h 文件头：超出配额报 XN_OOM 而非被系统 OOM 杀掉） */
    XN_CHECK_OFFSET(XnArenaQuota, structSize, 0);
    XN_CHECK_OFFSET(XnArenaQuota, maxBytes, 8);
    XN_CHECK_OFFSET(XnArenaQuota, maxBlocks, 16);
    XN_CHECK_OFFSET(XnArenaQuota, maxBlockBytes, 24);
    XN_CHECK_SIZE(XnArenaQuota, 32);

    /* XnDiagRecord：宿主注入回调的入参（字段错位 ⇒ 宿主读错内存，静默无告警） */
    XN_CHECK_OFFSET(XnDiagRecord, structSize, 0);
    XN_CHECK_OFFSET(XnDiagRecord, level, 4);
    XN_CHECK_OFFSET(XnDiagRecord, layer, 8);
    XN_CHECK_OFFSET(XnDiagRecord, line, 12);
    XN_CHECK_OFFSET(XnDiagRecord, status, 16);
    XN_CHECK_OFFSET(XnDiagRecord, file, 24);
    XN_CHECK_OFFSET(XnDiagRecord, msg, 32);
    XN_CHECK_OFFSET(XnDiagRecord, seq, 40);
    XN_CHECK_SIZE(XnDiagRecord, 48);
}

// ── Math：值类型基座 ────────────────────────────────────────────────────────
XN_TEST(Layout, Math)
{
    /* XnVec3 是全引擎的最小几何单元；零填充会直接变成 IR 的内存浪费。 */
    XN_CHECK_OFFSET(XnVec3, x, 0);
    XN_CHECK_OFFSET(XnVec3, y, 8);
    XN_CHECK_OFFSET(XnVec3, z, 16);
    XN_CHECK_SIZE(XnVec3, 24);
    XN_CHECK_OFFSET(XnVec2, x, 0);
    XN_CHECK_OFFSET(XnVec2, y, 8);
    XN_CHECK_SIZE(XnVec2, 16);

    /* XnFrame：origin + z + x + y（不变量 y = z × x，由 L1 实现保证） */
    XN_CHECK_OFFSET(XnFrame, origin, 0);
    XN_CHECK_OFFSET(XnFrame, z, 24);
    XN_CHECK_OFFSET(XnFrame, x, 48);
    XN_CHECK_OFFSET(XnFrame, y, 72);
    XN_CHECK_SIZE(XnFrame, 96);

    /* XnAxis 是 XnVec3 的别名（刀轴单位向量）：二者必须同型同尺寸。 */
    XN_CHECK_EQ(sizeof(XnAxis), sizeof(XnVec3));
    XN_CHECK_EQ(alignof(XnAxis), alignof(XnVec3));
}

// ── Motion：XnMove / XnToolpathStats ────────────────────────────────────────
XN_TEST(Layout, Move)
{
    /* XnMove：刀路 IR 记录，千万级刀路的主体内存（284 MB/Move 一百万条 ⇒ 布局敏感） */
    XN_CHECK_OFFSET(XnMove, structSize, 0);
    XN_CHECK_OFFSET(XnMove, kind, 4);
    XN_CHECK_OFFSET(XnMove, tool, 8);
    XN_CHECK_OFFSET(XnMove, pt, 16);
    XN_CHECK_OFFSET(XnMove, axis, 40);
    XN_CHECK_OFFSET(XnMove, feed, 64);
    XN_CHECK_OFFSET(XnMove, speedMode, 72);
    XN_CHECK_OFFSET(XnMove, rpm, 80);
    XN_CHECK_OFFSET(XnMove, rpmMax, 88);
    XN_CHECK_OFFSET(XnMove, arcPlane, 96);
    XN_CHECK_OFFSET(XnMove, arcSense, 100);
    XN_CHECK_OFFSET(XnMove, arcFull, 104);
    XN_CHECK_OFFSET(XnMove, center, 112);
    XN_CHECK_OFFSET(XnMove, radius, 136);
    XN_CHECK_OFFSET(XnMove, comp, 144);
    XN_CHECK_OFFSET(XnMove, link, 148);
    XN_CHECK_OFFSET(XnMove, jointValid, 152);
    XN_CHECK_OFFSET(XnMove, pad0, 156);
    XN_CHECK_OFFSET(XnMove, a, 160);
    XN_CHECK_OFFSET(XnMove, b, 168);
    XN_CHECK_OFFSET(XnMove, c, 176);
    XN_CHECK_SIZE(XnMove, 184);

    /* pad0 的存在理由被断言住：jointValid..a 之间需要 4 字节空洞保 8 对齐，
     * 因此 `a` 必须紧接在 pad0 之后，不得再插入对齐空洞。 */
    XN_CHECK_EQ(static_cast<long long>(offsetof(XnMove, a) - offsetof(XnMove, pad0)), 4);

    /* XnToolpathStats：报表与门禁基准的来源（G6 要求含 maxAxisTurn / cutTime） */
    XN_CHECK_OFFSET(XnToolpathStats, structSize, 0);
    XN_CHECK_OFFSET(XnToolpathStats, nMoves, 4);
    XN_CHECK_OFFSET(XnToolpathStats, nCut, 8);
    XN_CHECK_OFFSET(XnToolpathStats, cutLength, 16);
    XN_CHECK_OFFSET(XnToolpathStats, rapidLength, 24);
    XN_CHECK_OFFSET(XnToolpathStats, cutTime, 32);
    XN_CHECK_OFFSET(XnToolpathStats, rapidTime, 40);
    XN_CHECK_OFFSET(XnToolpathStats, bbMin, 48);
    XN_CHECK_OFFSET(XnToolpathStats, bbMax, 72);
    XN_CHECK_OFFSET(XnToolpathStats, minFeed, 96);
    XN_CHECK_OFFSET(XnToolpathStats, maxFeed, 104);
    XN_CHECK_OFFSET(XnToolpathStats, maxAxisTurn, 112);
    XN_CHECK_SIZE(XnToolpathStats, 120);
}

// ── Setup：XnStockModel ────────────────────────────────────────────────────
XN_TEST(Layout, Setup)
{
    /* 残料模型统计：跨工序累积状态（ADR-3，清根策略的唯一输入） */
    XN_CHECK_OFFSET(XnStockModel, structSize, 0);
    XN_CHECK_OFFSET(XnStockModel, predicted, 4);
    XN_CHECK_OFFSET(XnStockModel, nOps, 8);
    XN_CHECK_OFFSET(XnStockModel, bbMin, 16);
    XN_CHECK_OFFSET(XnStockModel, bbMax, 40);
    XN_CHECK_OFFSET(XnStockModel, residualVol, 64);
    XN_CHECK_OFFSET(XnStockModel, removedVol, 72);
    XN_CHECK_SIZE(XnStockModel, 80);
}

// ── Strategy：参数描述表 ────────────────────────────────────────────────────
XN_TEST(Layout, Strategy)
{
    /* XnParamDesc.offset 是构建期校验的落点（16 篇 §2.4：须落在 optsSize 内） */
    XN_CHECK_OFFSET(XnParamDesc, name, 0);
    XN_CHECK_OFFSET(XnParamDesc, type, 8);
    XN_CHECK_OFFSET(XnParamDesc, offset, 12);
    XN_CHECK_OFFSET(XnParamDesc, minVal, 16);
    XN_CHECK_OFFSET(XnParamDesc, maxVal, 24);
    XN_CHECK_OFFSET(XnParamDesc, defVal, 32);
    XN_CHECK_OFFSET(XnParamDesc, group, 40);
    XN_CHECK_OFFSET(XnParamDesc, unit, 48);
    XN_CHECK_OFFSET(XnParamDesc, label, 56);
    XN_CHECK_SIZE(XnParamDesc, 64);

    /* XnStrategyDesc：注册表项；version 变更布局必须递增（头文件不变量） */
    XN_CHECK_OFFSET(XnStrategyDesc, key, 0);
    XN_CHECK_OFFSET(XnStrategyDesc, name, 8);
    XN_CHECK_OFFSET(XnStrategyDesc, family, 16);
    XN_CHECK_OFFSET(XnStrategyDesc, version, 20);
    XN_CHECK_OFFSET(XnStrategyDesc, optsSize, 24);
    XN_CHECK_OFFSET(XnStrategyDesc, params, 32);
    XN_CHECK_OFFSET(XnStrategyDesc, nParams, 40);
    XN_CHECK_OFFSET(XnStrategyDesc, prereq, 48);
    XN_CHECK_SIZE(XnStrategyDesc, 56);
}

// ── IK：XnIkOpts / XnIkResult ──────────────────────────────────────────────
XN_TEST(Layout, Ik)
{
    /* XnIkOpts：prev[] 与 joints[] 均按 6 槽定长（= 关节数上界 6） */
    XN_CHECK_OFFSET(XnIkOpts, structSize, 0);
    XN_CHECK_OFFSET(XnIkOpts, mode, 4);
    XN_CHECK_OFFSET(XnIkOpts, lockAxis, 8);
    XN_CHECK_OFFSET(XnIkOpts, work, 16);
    XN_CHECK_OFFSET(XnIkOpts, prev, 112);
    XN_CHECK_OFFSET(XnIkOpts, nPrev, 160);
    XN_CHECK_OFFSET(XnIkOpts, tolDeg, 168);
    XN_CHECK_SIZE(XnIkOpts, 176);

    /* XnIkResult：axisErr 是"刀轴误差 <= tolDeg"不变式的度量，不得缺字段 */
    XN_CHECK_OFFSET(XnIkResult, structSize, 0);
    XN_CHECK_OFFSET(XnIkResult, status, 4);
    XN_CHECK_OFFSET(XnIkResult, joints, 8);
    XN_CHECK_OFFSET(XnIkResult, nJoints, 56);
    XN_CHECK_OFFSET(XnIkResult, axisErr, 64);
    XN_CHECK_SIZE(XnIkResult, 72);
}

// ── Sim：XnSimReport / XnSimOpts / XnSimHit ─────────────────────────────────
XN_TEST(Layout, Sim)
{
    /* XnSimReport：nGouge / nClash 分列（G8 与过切零容忍门禁的判据来源） */
    XN_CHECK_OFFSET(XnSimReport, structSize, 0);
    XN_CHECK_OFFSET(XnSimReport, fault, 4);
    XN_CHECK_OFFSET(XnSimReport, nHits, 8);
    XN_CHECK_OFFSET(XnSimReport, nGouge, 12);
    XN_CHECK_OFFSET(XnSimReport, nClash, 16);
    XN_CHECK_OFFSET(XnSimReport, maxGouge, 24);
    XN_CHECK_OFFSET(XnSimReport, cutTimeSec, 32);
    XN_CHECK_OFFSET(XnSimReport, totalTimeSec, 40);
    XN_CHECK_OFFSET(XnSimReport, removedVol, 48);
    XN_CHECK_OFFSET(XnSimReport, stockLeft, 56);
    XN_CHECK_OFFSET(XnSimReport, toolLifePct, 64);
    XN_CHECK_SIZE(XnSimReport, 72);

    /* XnSimOpts.hits 是**调用方预分配**数组的指针：错位会让宿主读错内存 */
    XN_CHECK_OFFSET(XnSimOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSimOpts, voxel, 4);
    XN_CHECK_OFFSET(XnSimOpts, checkHolder, 8);
    XN_CHECK_OFFSET(XnSimOpts, updateStock, 12);
    XN_CHECK_OFFSET(XnSimOpts, parallel, 16);
    XN_CHECK_OFFSET(XnSimOpts, feedOverride, 24);
    XN_CHECK_OFFSET(XnSimOpts, hits, 32);
    XN_CHECK_OFFSET(XnSimOpts, capHits, 40);
    XN_CHECK_SIZE(XnSimOpts, 48);

    /* XnSimHit：moveIndex 是"可审计性要求"（Sim.h 文件头），必须留在结构体内 */
    XN_CHECK_OFFSET(XnSimHit, target, 0);
    XN_CHECK_OFFSET(XnSimHit, kind, 4);
    XN_CHECK_OFFSET(XnSimHit, moveIndex, 8);
    XN_CHECK_OFFSET(XnSimHit, pt, 16);
    XN_CHECK_OFFSET(XnSimHit, depth, 40);
    XN_CHECK_SIZE(XnSimHit, 48);
}

// ── Post：XnPostOpts / XnPostResult ────────────────────────────────────────
XN_TEST(Layout, Post)
{
    /* XnPostOpts：程序号/压缩/小数位/模板指针（templates 属宿主字符串生命周期） */
    XN_CHECK_OFFSET(XnPostOpts, structSize, 0);
    XN_CHECK_OFFSET(XnPostOpts, dialect, 4);
    XN_CHECK_OFFSET(XnPostOpts, machine, 8);
    XN_CHECK_OFFSET(XnPostOpts, programNo, 16);
    XN_CHECK_OFFSET(XnPostOpts, modal, 20);
    XN_CHECK_OFFSET(XnPostOpts, blockJoin, 24);
    XN_CHECK_OFFSET(XnPostOpts, metric, 28);
    XN_CHECK_OFFSET(XnPostOpts, decimals, 32);
    XN_CHECK_OFFSET(XnPostOpts, safetyLine, 36);
    XN_CHECK_OFFSET(XnPostOpts, headerTpl, 40);
    XN_CHECK_OFFSET(XnPostOpts, footerTpl, 48);
    XN_CHECK_OFFSET(XnPostOpts, macroPath, 56);
    XN_CHECK_SIZE(XnPostOpts, 64);

    /* XnPostResult：G8 必检项 1（块结构）依赖 nBlocks/nLines/bytes 三者自洽 */
    XN_CHECK_OFFSET(XnPostResult, structSize, 0);
    XN_CHECK_OFFSET(XnPostResult, fault, 4);
    XN_CHECK_OFFSET(XnPostResult, nBlocks, 8);
    XN_CHECK_OFFSET(XnPostResult, nLines, 12);
    XN_CHECK_OFFSET(XnPostResult, nModalSaved, 16);
    XN_CHECK_OFFSET(XnPostResult, text, 24);
    XN_CHECK_OFFSET(XnPostResult, bytes, 32);
    XN_CHECK_SIZE(XnPostResult, 40);
}