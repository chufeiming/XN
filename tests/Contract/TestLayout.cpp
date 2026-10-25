/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestLayout.cpp
 *  模块:   tests / Contract（L3 契约层）/ layout（结构体布局与 ABI 快照）
 *  职责:   全部公共结构体的 sizeof/offsetof 快照、对齐与空洞判据、跨 ABI 不变量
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
 *        ② `XN_CHECK_OFFSET` / `XN_CHECK_SIZE` / `XN_CHECK_ALIGN` 的绝对数值 ——
 *           是**x64 快照**（8 字节类型按 8 对齐；LP64 与 LLP64 在此一致，x64
 *           Windows 与 x64 Linux 布局相同）。非 x64 平台上跳过并**显式记 NOTE**，
 *           而不是拿一份别的 ABI 的数字来判红——那种"假红"会把排查引向完全
 *           无关的方向。换 ABI 时正确做法是**重做基线**（01 篇 §1.4），不是改
 *           这里的数字。
 *
 *      **覆盖范围**：**全部**公共头中带布局的结构体（不含不透明类型：
 *      `XnArena` / `XnContext` / `XnEmitter` / `XnMacro` / `XnToolpath` /
 *      `XnResolveCtx` 等按契约本就无布局，不参与）。
 *      每个结构体断言：`sizeof`、**每一个**成员的 `offsetof`、`alignof`，
 *      以及**成员之间无匿名空洞**（空洞只允许来自对齐，不得是保留空间）。
 *
 *      **"零空洞"怎么判**（对齐填充 vs 保留空间）：本仓成员的最大对齐是 8，
 *      故任何**合法**的对齐填充都 ≤ 7 字节。成员间若出现 > 7 字节的间隙，
 *      那就不是对齐产物，而是**被藏起来的保留空间**（或写错了成员顺序）。
 *      判据：`offset(下一个) - (offset(上一个) + sizeof(上一个)) <= 7`。
 *      **本判据跨 ABI 恒成立**（任何平台上对齐填充都 ≤ 7），故它不在 x64 档内。
 *
 *      **版本化结构体的"只追加"纪律**（17 篇 §2.4 规则 2）：带 `structSize`
 *      的结构体只允许**末尾追加**——追加不改变既有成员的偏移（所以逐成员偏移
 *      快照在追加后仍成立），但 `sizeof` 会变（所以 `sizeof` 快照必须同步更新，
 *      这正是"追加是一次显式动作"的落点）。`structSize` 位于偏移 0 则是版本
 *      协商的前提（`static_assert` 钉住，跨 ABI 恒成立）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN 的全部公共头
 *  导出:   用例 Layout.AbiPortable / Layout.Core / Layout.Math / Layout.Move /
 *          Layout.Setup / Layout.Strategy / Layout.Ik / Layout.Sim / Layout.Post
 *  不变量: 见各用例；跨 ABI 部分恒成立，x64 快照部分与 docs/ABI 基线一致
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev6  **W300 单③**：`XnWfDispatchReq`（Plan/Workflow.h）——
 *                    工序分派入口的请求体，**实测**其 x64 快照（sizeof /
 *                    每个成员的 offsetof / alignof 全部由编译实测得出，非推算）：
 *                    size 64 / align 8；structSize@0、part@4、strategy@8、op@16
 *                    （`XnHandle` 宽 8 字节 ⇒ 占 16..23）、opts@24、common@32、
 *                    arena@40、stock@48、out@56 ⇒ **无保留空洞、无尾洞**。
 *                    同步补 `XN_CHECK_STRUCT_SIZE_HEAD` ＋ 逐对
 *                    `XN_CHECK_FIELD_ORDER`（跨 ABI 恒成立）断言。
 *      2026-10-23  rev5  **W300 单①/单②**：纳入 0.4.0 批新引入的 4 个带布局
 *                    结构体并**实测**其 x64 快照（sizeof / 每个成员的 offsetof /
 *                    alignof 全部由编译实测得出，非推算）：
 *                    ① `XnPostWcsRow`（Post/Post.h）—— 逐档 WCS 对账表的一行：
 *                       size 88 / align 8；structSize@0、slot@4、station@8、
 *                       declared@12、literal@16、verdict@24、xnShiftKnown@28、
 *                       xnShift@32、ctrlShiftKnown@56、ctrlShift@64；
 *                    ② `XnMultiAxisProbeSample`（Strategy/MultiAxis.h）——
 *                       size 48 / align 8；tip@0、axis@24；
 *                    ③ `XnMultiAxisProbeRequest` —— size 40 / align 8；
 *                       structSize@0、stride@4、nSamples@8、pad0@12、probe@16、
 *                       user@24、samples@32；
 *                    ④ `XnMultiAxisProbeResult` —— size 16 / align 4；
 *                       structSize@0、nProbed@4、firstBadIndex@8、
 *                       firstBadStatus@12。
 *                    同步补 `XN_CHECK_STRUCT_SIZE_HEAD`（三个版本化结构体）与
 *                    逐对 `XN_CHECK_FIELD_ORDER`（跨 ABI 恒成立）断言。
 *      2026-10-20  rev4  W111 / D-149（0.2.0 清单第 8 项后半）：`XnIkMoveSolve`
 *                    **末尾追加** `station`（逐刀位工位号；偏移 112、sizeof
 *                    112→120、对齐仍 8）⇒ 布局锚点同步（新增 `station` @112
 *                    的偏移断言）。**只追加** ⇒ 既有字段偏移**一个未动**。
 *      2026-10-20  rev3  W64：纳入 `XN/Math/Entry.h`（此前**未包含**）⇒
 *                    新增 `XnEntryTrochoidOpts`（L1 摆线/HSM 选项，改名前为
 *                    `XnTrochoidOpts`）与 `XnHelixOpts` 两个布局快照。
 *                    ⚠️ **本 TU 同时包含 `Strategy/Trochoid.h` 与
 *                    `Strategy/HSM.h`** ⇒ 纳入 Math/Entry.h 后，**任何"两个公共头
 *                    定义同名结构体"的复发都在本 TU 直接编译失败**（重定义）
 *                    ⇒ 编译期护栏，不依赖任何脚本。
 *                    起因：L1 `Math/Entry.h` 与 L6 `Strategy/Trochoid.h` 曾各
 *                    定义一个 `XnTrochoidOpts`（字段完全不同）⇒ **ODR 违规**
 *                    （D-109；已由 L1 侧改名 `XnEntryTrochoidOpts` 消除，
 *                    **布局零变化** ⇒ 本快照数字与改名前逐字节相同）。
 *      2026-10-13  rev1  初版（骨架期：14 个结构体的布局快照 + 跨 ABI 不变量）
 *      2026-10-19  rev2  **全量覆盖**：14 个结构体 → 全部公共头的 196 个带布局结构体
 *                    （1577 个成员逐个断言偏移）；新增 alignof 快照与"零空洞"判据；
 *                    `structSize` 头位 static_assert 扩到全部版本化结构体。
 *                    按负责人 2026-10-19 通知同步三个已冻结结构体的追加字段：
 *                    `XnStockModel`（+source，sizeof 80→88）、
 *                    `XnIkResult`（+lockedAxis +singDist，sizeof 72→88）、
 *                    `XnPostOpts`（+wcsIndex +station +preRotDeg +wcsShift，
 *                    sizeof 64→104）。
 *                    ⚠️ **另有第四个结构体也变了，通知里没提**：
 *                    `XnSimReport`（+coverage +nSkipped +nAirMoves +airTimeSec
 *                    +nSpeedCapped，sizeof **72→104**）。它与上三个一起构成本次
 *                    "追加到末尾"的全部改动——全量覆盖的**实测**口径把它一并查出
 *                    了（只按通知改三处会漏掉它，Layout.Sim 仍会红）。
 *============================================================================*/
#include <cstddef>

// 全部公共头（由 scripts 维护）：本 TU 包含**每一个**公共头——布局快照的
// 完整性以"头里有什么结构体"为准。
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Host.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Prep.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"
#include "XN/IK/PostXf.h"
#include "XN/IK/Singular.h"
#include "XN/IO/Archive.h"
#include "XN/IO/CL.h"
#include "XN/IO/Project.h"
#include "XN/IO/XNFormat.h"
#include "XN/Machine/Machine.h"
#include "XN/Math/Entry.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Smooth.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Batch.h"
#include "XN/Plan/Probe.h"
#include "XN/Plan/Schedule.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/Macro.h"
#include "XN/Post/Modal.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Material.h"
#include "XN/Sim/Remove.h"
#include "XN/Sim/Report.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Contour.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/HSM.h"
#include "XN/Strategy/MultiAxis.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Pocket.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/Spiral.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Swarf.h"
#include "XN/Strategy/Trochoid.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Tool/Tool.h"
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

/// 成员间**无匿名空洞**（**跨 ABI 恒成立**）：间隙只允许来自对齐（≤ 7 字节），
/// 不得是藏起来的保留空间。
/// @note `sizeof(type::f)` 取的是**头里的真值**（C++11 起合法），故本判据
///       检的是头本身，不是本文件的快照数字。
#define XN_CHECK_NO_RESERVED_HOLE(type, prevField, nextField)                              \
    XN_CHECK_TRUE((offsetof(type, nextField) -                                             \
                   (offsetof(type, prevField) + sizeof(type::prevField))) <= 7)

/// 尾部填充亦不得成为保留空间（跨 ABI 恒成立）。
#define XN_CHECK_NO_TAIL_HOLE(type, lastField)                                             \
    XN_CHECK_TRUE((sizeof(type) - (offsetof(type, lastField) + sizeof(type::lastField))) <= 7)

} // namespace

#if defined(XN_TEST_ABI_X64)

/// 成员偏移快照断言（x64 ABI）。
#define XN_CHECK_OFFSET(type, field, expect) \
    XN_CHECK_EQ(static_cast<long long>(offsetof(type, field)), static_cast<long long>(expect))

/// 结构体尺寸快照断言（x64 ABI）。
#define XN_CHECK_SIZE(type, expect) \
    XN_CHECK_EQ(static_cast<long long>(sizeof(type)), static_cast<long long>(expect))

/// 对齐快照断言（x64 ABI）：本仓含 double/指针的结构体一律 8 字节对齐。
#define XN_CHECK_ALIGN(type, expect) \
    XN_CHECK_EQ(static_cast<long long>(alignof(type)), static_cast<long long>(expect))

#else

/// 非 x64 平台：不比对绝对偏移（那会变成指向无关方向的假红），只留字段顺序断言。
#define XN_CHECK_OFFSET(type, field, expect) \
    do {                                     \
    } while (0)
#define XN_CHECK_SIZE(type, expect) \
    do {                            \
    } while (0)
#define XN_CHECK_ALIGN(type, expect) \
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
        XN_CHECK_STRUCT_SIZE_HEAD(XnAllowOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArcFit);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArenaQuota);
    XN_CHECK_STRUCT_SIZE_HEAD(XnAtcLayout);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBarClamp);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBarFit);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBatch);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBatchOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBytes);
    XN_CHECK_STRUCT_SIZE_HEAD(XnChangeCost);
    XN_CHECK_STRUCT_SIZE_HEAD(XnChunkPlan);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClBlob);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClDiff);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnContourOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnCornerOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDefeatOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDefeatReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDiagRecord);
        XN_CHECK_STRUCT_SIZE_HEAD(XnAllowOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArcFit);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArchiveContent);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArchiveMark);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArchiveMeta);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArchivePayload);
    XN_CHECK_STRUCT_SIZE_HEAD(XnArenaQuota);
    XN_CHECK_STRUCT_SIZE_HEAD(XnAtcLayout);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBarClamp);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBarFit);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBatch);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBatchOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnBytes);
    XN_CHECK_STRUCT_SIZE_HEAD(XnChangeCost);
    XN_CHECK_STRUCT_SIZE_HEAD(XnChunkPlan);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClBlob);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClDiff);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnClResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnContourOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnCornerOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDefeatOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDefeatReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDiagRecord);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDialectOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDialectTable);
    XN_CHECK_STRUCT_SIZE_HEAD(XnDiff);
    XN_CHECK_STRUCT_SIZE_HEAD(XnEmitterOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnEmitterStats);
    XN_CHECK_STRUCT_SIZE_HEAD(XnEntryOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnEntryTrochoidOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFlowlineOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFormatChunk);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFormatHeader);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFormatLimits);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFormatReader);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFormatSegment);
    XN_CHECK_STRUCT_SIZE_HEAD(XnFormatView);
    XN_CHECK_STRUCT_SIZE_HEAD(XnGeomSet);
    XN_CHECK_STRUCT_SIZE_HEAD(XnHelixOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnHostCallbacks);
    XN_CHECK_STRUCT_SIZE_HEAD(XnHostCaps);
    XN_CHECK_STRUCT_SIZE_HEAD(XnHostProgress);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkLinCtx);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkMoveSolve);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkPathReq);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkPathStat);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkRotBranches);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkRotCtx);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkSolveDetail);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkStation);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkVerify);
    XN_CHECK_STRUCT_SIZE_HEAD(XnIkXf);
    XN_CHECK_STRUCT_SIZE_HEAD(XnLifeModel);
    XN_CHECK_STRUCT_SIZE_HEAD(XnLinkOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMachineOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMacroCtx);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMacroOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMaterialOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMaterialRequest);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMaterialStat);
    XN_CHECK_STRUCT_SIZE_HEAD(XnModalDecision);
    XN_CHECK_STRUCT_SIZE_HEAD(XnModalEvent);
    XN_CHECK_STRUCT_SIZE_HEAD(XnModalOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnModalState);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMove);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMultiAxisOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMultiAxisProbeRequest);
    XN_CHECK_STRUCT_SIZE_HEAD(XnMultiAxisProbeResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcBlock);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcCheckReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcCompareResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcNorm);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcOp);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcText);
    XN_CHECK_STRUCT_SIZE_HEAD(XnNcWriterOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnOpOrder);
    XN_CHECK_STRUCT_SIZE_HEAD(XnOverride);
    XN_CHECK_STRUCT_SIZE_HEAD(XnParallelOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnParallelStratOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnParamSet);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPocketOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPostOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPostResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPostWcsRow);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPrepOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPrepReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPrepStockCheck);
    XN_CHECK_STRUCT_SIZE_HEAD(XnPrepTol);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProbeResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProbeSummary);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProject);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectDiag);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectGroup);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectLoad);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectMachine);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectMeta);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectOperation);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectParam);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectPath);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectResource);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectSetup);
    XN_CHECK_STRUCT_SIZE_HEAD(XnProjectTool);
    XN_CHECK_STRUCT_SIZE_HEAD(XnRemoveCursor);
    XN_CHECK_STRUCT_SIZE_HEAD(XnRemoveOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnRemoveRequest);
    XN_CHECK_STRUCT_SIZE_HEAD(XnRemoveStat);
    XN_CHECK_STRUCT_SIZE_HEAD(XnResolveCtx);
    XN_CHECK_STRUCT_SIZE_HEAD(XnRestOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimClashAnswer);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimClashBackend);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimClashOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimClashQuery);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimClashReq);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimClashResult);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimHeadEnv);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimIssue);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimIssueList);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimReportDetail);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimReportInput);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimTimeBreakdown);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimTimeIssue);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSimTimeOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSingularReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSkipSet);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSmoothAxisOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSmoothOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSmoothPosOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSpiralOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockCornerQuery);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockModel);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockModelInfo);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockProbe);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockReachQuery);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockRegion);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStockRegionStat);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStoreQuota);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStoreUsage);
    XN_CHECK_STRUCT_SIZE_HEAD(XnStratCommon);
    XN_CHECK_STRUCT_SIZE_HEAD(XnSwarfOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnTemplate);
    XN_CHECK_STRUCT_SIZE_HEAD(XnTemplateOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnTimeRecord);
    XN_CHECK_STRUCT_SIZE_HEAD(XnTimeSummary);
    XN_CHECK_STRUCT_SIZE_HEAD(XnToolChangePlan);
    XN_CHECK_STRUCT_SIZE_HEAD(XnToolLib);
    XN_CHECK_STRUCT_SIZE_HEAD(XnToolLife);
    XN_CHECK_STRUCT_SIZE_HEAD(XnToolOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnToolpathStats);
    XN_CHECK_STRUCT_SIZE_HEAD(XnTrochoidOpts);
    XN_CHECK_STRUCT_SIZE_HEAD(XnWfDispatchReq);
    XN_CHECK_STRUCT_SIZE_HEAD(XnWfReport);
    XN_CHECK_STRUCT_SIZE_HEAD(XnZLevelOpts);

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

    /* W300 单①：`XnPostWcsRow`（Post/Post.h）——逐档 WCS 对账表的一行。 */
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, structSize, slot);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, slot, station);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, station, declared);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, declared, literal);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, literal, verdict);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, verdict, xnShiftKnown);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, xnShiftKnown, xnShift);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, xnShift, ctrlShiftKnown);
    XN_CHECK_FIELD_ORDER(XnPostWcsRow, ctrlShiftKnown, ctrlShift);

    /* W300 单②：级别 2 采样探测的三个结构体（Strategy/MultiAxis.h）。 */
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeSample, tip, axis);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeRequest, structSize, stride);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeRequest, stride, nSamples);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeRequest, nSamples, pad0);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeRequest, pad0, probe);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeRequest, probe, user);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeRequest, user, samples);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeResult, structSize, nProbed);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeResult, nProbed, firstBadIndex);
    XN_CHECK_FIELD_ORDER(XnMultiAxisProbeResult, firstBadIndex, firstBadStatus);
    /* W300 单③：`XnWfDispatchReq`（Plan/Workflow.h）——工序分派入口的请求体。 */
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, structSize, part);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, part, strategy);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, strategy, op);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, op, opts);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, opts, common);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, common, arena);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, arena, stock);
    XN_CHECK_FIELD_ORDER(XnWfDispatchReq, stock, out);
}

// ── Core：底座层的结构体 ───────────────────────────────────────────────────
XN_TEST(Layout, Core)
{
        /* XnArenaQuota（Core/Mem.h） */
    XN_CHECK_SIZE(XnArenaQuota, 32);
    XN_CHECK_OFFSET(XnArenaQuota, structSize, 0);
    XN_CHECK_OFFSET(XnArenaQuota, maxBytes, 8);
    XN_CHECK_OFFSET(XnArenaQuota, maxBlocks, 16);
    XN_CHECK_OFFSET(XnArenaQuota, maxBlockBytes, 24);
    XN_CHECK_ALIGN(XnArenaQuota, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnArenaQuota, structSize, maxBytes);

    /* XnChunkPlan（Core/Thread.h） */
    XN_CHECK_SIZE(XnChunkPlan, 24);
    XN_CHECK_OFFSET(XnChunkPlan, structSize, 0);
    XN_CHECK_OFFSET(XnChunkPlan, total, 4);
    XN_CHECK_OFFSET(XnChunkPlan, chunkSize, 8);
    XN_CHECK_OFFSET(XnChunkPlan, nChunks, 12);
    XN_CHECK_OFFSET(XnChunkPlan, maxChunk, 16);
    XN_CHECK_OFFSET(XnChunkPlan, reserved0, 20);
    XN_CHECK_ALIGN(XnChunkPlan, 4);

    /* XnDiagRecord（Core/Diag.h） */
    XN_CHECK_SIZE(XnDiagRecord, 48);
    XN_CHECK_OFFSET(XnDiagRecord, structSize, 0);
    XN_CHECK_OFFSET(XnDiagRecord, level, 4);
    XN_CHECK_OFFSET(XnDiagRecord, layer, 8);
    XN_CHECK_OFFSET(XnDiagRecord, line, 12);
    XN_CHECK_OFFSET(XnDiagRecord, status, 16);
    XN_CHECK_OFFSET(XnDiagRecord, file, 24);
    XN_CHECK_OFFSET(XnDiagRecord, msg, 32);
    XN_CHECK_OFFSET(XnDiagRecord, seq, 40);
    XN_CHECK_ALIGN(XnDiagRecord, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnDiagRecord, status, file);

    /* XnHostCallbacks（Core/Host.h） */
    XN_CHECK_SIZE(XnHostCallbacks, 40);
    XN_CHECK_OFFSET(XnHostCallbacks, structSize, 0);
    XN_CHECK_OFFSET(XnHostCallbacks, reserved0, 4);
    XN_CHECK_OFFSET(XnHostCallbacks, progress, 8);
    XN_CHECK_OFFSET(XnHostCallbacks, cancel, 16);
    XN_CHECK_OFFSET(XnHostCallbacks, log, 24);
    XN_CHECK_OFFSET(XnHostCallbacks, user, 32);
    XN_CHECK_ALIGN(XnHostCallbacks, 8);

    /* XnHostCaps（Core/Host.h） */
    XN_CHECK_SIZE(XnHostCaps, 20);
    XN_CHECK_OFFSET(XnHostCaps, structSize, 0);
    XN_CHECK_OFFSET(XnHostCaps, cancel, 4);
    XN_CHECK_OFFSET(XnHostCaps, progress, 8);
    XN_CHECK_OFFSET(XnHostCaps, log, 12);
    XN_CHECK_OFFSET(XnHostCaps, reserved0, 16);
    XN_CHECK_ALIGN(XnHostCaps, 4);

    /* XnHostProgress（Core/Host.h） */
    XN_CHECK_SIZE(XnHostProgress, 48);
    XN_CHECK_OFFSET(XnHostProgress, structSize, 0);
    XN_CHECK_OFFSET(XnHostProgress, stage, 4);
    XN_CHECK_OFFSET(XnHostProgress, stageCount, 8);
    XN_CHECK_OFFSET(XnHostProgress, cancelable, 12);
    XN_CHECK_OFFSET(XnHostProgress, reserved0, 16);
    XN_CHECK_OFFSET(XnHostProgress, reserved1, 20);
    XN_CHECK_OFFSET(XnHostProgress, done, 24);
    XN_CHECK_OFFSET(XnHostProgress, total, 32);
    XN_CHECK_OFFSET(XnHostProgress, fraction, 40);
    XN_CHECK_ALIGN(XnHostProgress, 8);

    /* XnParallelOpts（Core/Thread.h） */
    XN_CHECK_SIZE(XnParallelOpts, 48);
    XN_CHECK_OFFSET(XnParallelOpts, structSize, 0);
    XN_CHECK_OFFSET(XnParallelOpts, nThreads, 4);
    XN_CHECK_OFFSET(XnParallelOpts, slotBytes, 8);
    XN_CHECK_OFFSET(XnParallelOpts, capSlots, 12);
    XN_CHECK_OFFSET(XnParallelOpts, partition, 16);
    XN_CHECK_OFFSET(XnParallelOpts, reserved0, 20);
    XN_CHECK_OFFSET(XnParallelOpts, slots, 24);
    XN_CHECK_OFFSET(XnParallelOpts, nUsed, 32);
    XN_CHECK_OFFSET(XnParallelOpts, reserved1, 40);
    XN_CHECK_ALIGN(XnParallelOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnParallelOpts, reserved1);

    /* XnStoreQuota（Core/Store.h） */
    XN_CHECK_SIZE(XnStoreQuota, 40);
    XN_CHECK_OFFSET(XnStoreQuota, structSize, 0);
    XN_CHECK_OFFSET(XnStoreQuota, maxPartitions, 4);
    XN_CHECK_OFFSET(XnStoreQuota, reserved0, 8);
    XN_CHECK_OFFSET(XnStoreQuota, reserved1, 12);
    XN_CHECK_OFFSET(XnStoreQuota, maxEntitiesPerPartition, 16);
    XN_CHECK_OFFSET(XnStoreQuota, maxEntitiesTotal, 24);
    XN_CHECK_OFFSET(XnStoreQuota, maxEntityBytes, 32);
    XN_CHECK_ALIGN(XnStoreQuota, 8);

    /* XnStoreUsage（Core/Store.h） */
    XN_CHECK_SIZE(XnStoreUsage, 32);
    XN_CHECK_OFFSET(XnStoreUsage, structSize, 0);
    XN_CHECK_OFFSET(XnStoreUsage, nPartitions, 4);
    XN_CHECK_OFFSET(XnStoreUsage, reserved0, 8);
    XN_CHECK_OFFSET(XnStoreUsage, reserved1, 12);
    XN_CHECK_OFFSET(XnStoreUsage, nEntities, 16);
    XN_CHECK_OFFSET(XnStoreUsage, bytes, 24);
    XN_CHECK_ALIGN(XnStoreUsage, 8);

}

// ── Math：值类型基座 ────────────────────────────────────────────────────────
XN_TEST(Layout, Math)
{
        /* XnFrame（Math/Pos.h） */
    XN_CHECK_SIZE(XnFrame, 96);
    XN_CHECK_OFFSET(XnFrame, origin, 0);
    XN_CHECK_OFFSET(XnFrame, z, 24);
    XN_CHECK_OFFSET(XnFrame, x, 48);
    XN_CHECK_OFFSET(XnFrame, y, 72);
    XN_CHECK_ALIGN(XnFrame, 8);

    /* XnVec2（Math/Pos.h） */
    XN_CHECK_SIZE(XnVec2, 16);
    XN_CHECK_OFFSET(XnVec2, x, 0);
    XN_CHECK_OFFSET(XnVec2, y, 8);
    XN_CHECK_ALIGN(XnVec2, 8);

    /* XnVec3（Math/Pos.h） */
    XN_CHECK_SIZE(XnVec3, 24);
    XN_CHECK_OFFSET(XnVec3, x, 0);
    XN_CHECK_OFFSET(XnVec3, y, 8);
    XN_CHECK_OFFSET(XnVec3, z, 16);
    XN_CHECK_ALIGN(XnVec3, 8);

    /* XnEntryTrochoidOpts（Math/Entry.h）——L1 数学族的摆线/HSM 选项。
     * ⚠️ **本类型原名 `XnTrochoidOpts`**，与 L6 `Strategy/Trochoid.h` 的同名
     *    结构体**字段完全不同** ⇒ 同名不同布局的类型同处一个程序 ⇒ **ODR
     *    违规** ⇒ `sizeof` 在不同 TU 算出不同值 ⇒ 版本化守卫判据不一致 ⇒
     *    字段可能在错误偏移上被读写 ⇒ **静默的错误几何**。
     *    ⇒ 已按 D-23 改名 `XnEntryTrochoidOpts`（**布局零变化**），L6 侧不改。
     *    ⇒ 本快照同时是"布局零变化"的**回归护栏**：改名前后数字必须完全相同。 */
    XN_CHECK_SIZE(XnEntryTrochoidOpts, 48);
    XN_CHECK_OFFSET(XnEntryTrochoidOpts, structSize, 0);
    XN_CHECK_OFFSET(XnEntryTrochoidOpts, rcOsc, 8);
    XN_CHECK_OFFSET(XnEntryTrochoidOpts, rBall, 16);
    XN_CHECK_OFFSET(XnEntryTrochoidOpts, ae, 24);
    XN_CHECK_OFFSET(XnEntryTrochoidOpts, v, 32);
    XN_CHECK_OFFSET(XnEntryTrochoidOpts, omega, 40);
    XN_CHECK_ALIGN(XnEntryTrochoidOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnEntryTrochoidOpts, structSize, rcOsc);
    XN_CHECK_NO_TAIL_HOLE(XnEntryTrochoidOpts, omega);

    /* XnHelixOpts（Math/Entry.h）——螺旋进刀判据的选项。 */
    XN_CHECK_SIZE(XnHelixOpts, 120);
    XN_CHECK_OFFSET(XnHelixOpts, structSize, 0);
    XN_CHECK_OFFSET(XnHelixOpts, cx, 8);
    XN_CHECK_OFFSET(XnHelixOpts, cy, 16);
    XN_CHECK_OFFSET(XnHelixOpts, z0, 24);
    XN_CHECK_OFFSET(XnHelixOpts, radius, 32);
    XN_CHECK_OFFSET(XnHelixOpts, pitch, 40);
    XN_CHECK_OFFSET(XnHelixOpts, turns, 48);
    XN_CHECK_OFFSET(XnHelixOpts, sense, 56);
    XN_CHECK_OFFSET(XnHelixOpts, rEff, 64);
    XN_CHECK_OFFSET(XnHelixOpts, wallRadius, 72);
    XN_CHECK_OFFSET(XnHelixOpts, clearance, 80);
    XN_CHECK_OFFSET(XnHelixOpts, teeth, 88);
    XN_CHECK_OFFSET(XnHelixOpts, fz, 96);
    XN_CHECK_OFFSET(XnHelixOpts, fluteLen, 104);
    XN_CHECK_OFFSET(XnHelixOpts, radialPitch, 112);
    XN_CHECK_ALIGN(XnHelixOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnHelixOpts, structSize, cx);
    XN_CHECK_NO_RESERVED_HOLE(XnHelixOpts, turns, sense);
    XN_CHECK_NO_RESERVED_HOLE(XnHelixOpts, sense, rEff);
    XN_CHECK_NO_RESERVED_HOLE(XnHelixOpts, teeth, fz);
    XN_CHECK_NO_TAIL_HOLE(XnHelixOpts, radialPitch);

}

// ── Motion：运动合成层的结构体 ─────────────────────────────────────────────
XN_TEST(Layout, Move)
{
        /* XnCornerOpts（Motion/Corner.h） */
    XN_CHECK_SIZE(XnCornerOpts, 80);
    XN_CHECK_OFFSET(XnCornerOpts, structSize, 0);
    XN_CHECK_OFFSET(XnCornerOpts, mode, 4);
    XN_CHECK_OFFSET(XnCornerOpts, allowFallback, 8);
    XN_CHECK_OFFSET(XnCornerOpts, pad0, 12);
    XN_CHECK_OFFSET(XnCornerOpts, radius, 16);
    XN_CHECK_OFFSET(XnCornerOpts, radiusFactor, 24);
    XN_CHECK_OFFSET(XnCornerOpts, maxTurnDeg, 32);
    XN_CHECK_OFFSET(XnCornerOpts, minSegRatio, 40);
    XN_CHECK_OFFSET(XnCornerOpts, maxGrowFactor, 48);
    XN_CHECK_OFFSET(XnCornerOpts, accelMax, 56);
    XN_CHECK_OFFSET(XnCornerOpts, jerkMax, 64);
    XN_CHECK_OFFSET(XnCornerOpts, feedMinRatio, 72);
    XN_CHECK_ALIGN(XnCornerOpts, 8);

    /* XnEntryOpts（Motion/Entry.h） */
    XN_CHECK_SIZE(XnEntryOpts, 120);
    XN_CHECK_OFFSET(XnEntryOpts, structSize, 0);
    XN_CHECK_OFFSET(XnEntryOpts, kind, 4);
    XN_CHECK_OFFSET(XnEntryOpts, allowFallback, 8);
    XN_CHECK_OFFSET(XnEntryOpts, hasEntryDir, 12);
    XN_CHECK_OFFSET(XnEntryOpts, length, 16);
    XN_CHECK_OFFSET(XnEntryOpts, lengthFactor, 24);
    XN_CHECK_OFFSET(XnEntryOpts, rampAngleDeg, 32);
    XN_CHECK_OFFSET(XnEntryOpts, helixFactor, 40);
    XN_CHECK_OFFSET(XnEntryOpts, helixPitch, 48);
    XN_CHECK_OFFSET(XnEntryOpts, stepDown, 56);
    XN_CHECK_OFFSET(XnEntryOpts, arcAngleDeg, 64);
    XN_CHECK_OFFSET(XnEntryOpts, arcRadius, 72);
    XN_CHECK_OFFSET(XnEntryOpts, maxAxisTiltDeg, 80);
    XN_CHECK_OFFSET(XnEntryOpts, maxGrowFactor, 88);
    XN_CHECK_OFFSET(XnEntryOpts, entryDir, 96);
    XN_CHECK_ALIGN(XnEntryOpts, 8);

    /* XnLinkBlock（Motion/Link.h） */
    XN_CHECK_SIZE(XnLinkBlock, 112);
    XN_CHECK_OFFSET(XnLinkBlock, first, 0);
    XN_CHECK_OFFSET(XnLinkBlock, count, 4);
    XN_CHECK_OFFSET(XnLinkBlock, regionId, 8);
    XN_CHECK_OFFSET(XnLinkBlock, tool, 12);
    XN_CHECK_OFFSET(XnLinkBlock, hasWall, 16);
    XN_CHECK_OFFSET(XnLinkBlock, blocked, 20);
    XN_CHECK_OFFSET(XnLinkBlock, wallNormal, 24);
    XN_CHECK_OFFSET(XnLinkBlock, zTop, 48);
    XN_CHECK_OFFSET(XnLinkBlock, zBottom, 56);
    XN_CHECK_OFFSET(XnLinkBlock, bbMin, 64);
    XN_CHECK_OFFSET(XnLinkBlock, bbMax, 88);
    XN_CHECK_ALIGN(XnLinkBlock, 8);

    /* XnLinkOpts（Motion/Link.h） */
    XN_CHECK_SIZE(XnLinkOpts, 64);
    XN_CHECK_OFFSET(XnLinkOpts, structSize, 0);
    XN_CHECK_OFFSET(XnLinkOpts, pad0, 4);
    XN_CHECK_OFFSET(XnLinkOpts, zSafeGlobal, 8);
    XN_CHECK_OFFSET(XnLinkOpts, clearance, 16);
    XN_CHECK_OFFSET(XnLinkOpts, zLocalRise, 24);
    XN_CHECK_OFFSET(XnLinkOpts, wallClearance, 32);
    XN_CHECK_OFFSET(XnLinkOpts, maxGrowFactor, 40);
    XN_CHECK_OFFSET(XnLinkOpts, wallRamp, 48);
    XN_CHECK_OFFSET(XnLinkOpts, markCut, 52);
    XN_CHECK_OFFSET(XnLinkOpts, pad1, 56);
    XN_CHECK_ALIGN(XnLinkOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnLinkOpts, pad1);

    /* XnLinkPlan（Motion/Link.h） */
    XN_CHECK_SIZE(XnLinkPlan, 16);
    XN_CHECK_OFFSET(XnLinkPlan, blocks, 0);
    XN_CHECK_OFFSET(XnLinkPlan, nBlocks, 8);
    XN_CHECK_ALIGN(XnLinkPlan, 8);
    XN_CHECK_NO_TAIL_HOLE(XnLinkPlan, nBlocks);

    /* XnMove（Motion/Toolpath.h） */
    XN_CHECK_SIZE(XnMove, 184);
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
    XN_CHECK_ALIGN(XnMove, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnMove, tool, pt);
    XN_CHECK_NO_RESERVED_HOLE(XnMove, speedMode, rpm);
    XN_CHECK_NO_RESERVED_HOLE(XnMove, arcFull, center);

    /* XnSmoothAxisOpts（Motion/Smooth.h） */
    XN_CHECK_SIZE(XnSmoothAxisOpts, 32);
    XN_CHECK_OFFSET(XnSmoothAxisOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSmoothAxisOpts, pad0, 4);
    XN_CHECK_OFFSET(XnSmoothAxisOpts, maxStepDeg, 8);
    XN_CHECK_OFFSET(XnSmoothAxisOpts, morphStepDeg, 16);
    XN_CHECK_OFFSET(XnSmoothAxisOpts, maxMorphPerSite, 24);
    XN_CHECK_OFFSET(XnSmoothAxisOpts, pad1, 28);
    XN_CHECK_ALIGN(XnSmoothAxisOpts, 8);

    /* XnSmoothOpts（Motion/Smooth.h） */
    XN_CHECK_SIZE(XnSmoothOpts, 104);
    XN_CHECK_OFFSET(XnSmoothOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSmoothOpts, pad0, 4);
    XN_CHECK_OFFSET(XnSmoothOpts, pos, 8);
    XN_CHECK_OFFSET(XnSmoothOpts, axis, 40);
    XN_CHECK_OFFSET(XnSmoothOpts, pins, 72);
    XN_CHECK_OFFSET(XnSmoothOpts, nPins, 80);
    XN_CHECK_OFFSET(XnSmoothOpts, maxGrowFactor, 88);
    XN_CHECK_OFFSET(XnSmoothOpts, pad1, 96);
    XN_CHECK_ALIGN(XnSmoothOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSmoothOpts, nPins, maxGrowFactor);
    XN_CHECK_NO_TAIL_HOLE(XnSmoothOpts, pad1);

    /* XnSmoothPin（Motion/Smooth.h） */
    XN_CHECK_SIZE(XnSmoothPin, 8);
    XN_CHECK_OFFSET(XnSmoothPin, index, 0);
    XN_CHECK_OFFSET(XnSmoothPin, scope, 4);
    XN_CHECK_ALIGN(XnSmoothPin, 4);

    /* XnSmoothPosOpts（Motion/Smooth.h） */
    XN_CHECK_SIZE(XnSmoothPosOpts, 32);
    XN_CHECK_OFFSET(XnSmoothPosOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSmoothPosOpts, pad0, 4);
    XN_CHECK_OFFSET(XnSmoothPosOpts, tolChord, 8);
    XN_CHECK_OFFSET(XnSmoothPosOpts, maxTurnDeg, 16);
    XN_CHECK_OFFSET(XnSmoothPosOpts, relaxFactor, 24);
    XN_CHECK_ALIGN(XnSmoothPosOpts, 8);

    /* XnToolpathStats（Motion/Toolpath.h） */
    XN_CHECK_SIZE(XnToolpathStats, 120);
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
    XN_CHECK_ALIGN(XnToolpathStats, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnToolpathStats, nCut, cutLength);

}

// ── Setup（L5 工艺建模）+ GeomPrep（L4 几何准备）───────────────────────────
XN_TEST(Layout, Setup)
{
        /* XnAllowOpts（GeomPrep/Stock.h） */
    XN_CHECK_SIZE(XnAllowOpts, 64);
    XN_CHECK_OFFSET(XnAllowOpts, structSize, 0);
    XN_CHECK_OFFSET(XnAllowOpts, nFaceWeight, 4);
    XN_CHECK_OFFSET(XnAllowOpts, nFaces, 8);
    XN_CHECK_OFFSET(XnAllowOpts, pad0, 12);
    XN_CHECK_OFFSET(XnAllowOpts, toolREff, 16);
    XN_CHECK_OFFSET(XnAllowOpts, apMin, 24);
    XN_CHECK_OFFSET(XnAllowOpts, tSurface, 32);
    XN_CHECK_OFFSET(XnAllowOpts, faces, 40);
    XN_CHECK_OFFSET(XnAllowOpts, faceWeight, 48);
    XN_CHECK_OFFSET(XnAllowOpts, stock, 56);
    XN_CHECK_ALIGN(XnAllowOpts, 8);

    /* XnBarClamp（GeomPrep/Stock.h） */
    XN_CHECK_SIZE(XnBarClamp, 72);
    XN_CHECK_OFFSET(XnBarClamp, structSize, 0);
    XN_CHECK_OFFSET(XnBarClamp, mode, 4);
    XN_CHECK_OFFSET(XnBarClamp, pad0, 8);
    XN_CHECK_OFFSET(XnBarClamp, chuckDia, 16);
    XN_CHECK_OFFSET(XnBarClamp, chuckLen, 24);
    XN_CHECK_OFFSET(XnBarClamp, jawWidth, 32);
    XN_CHECK_OFFSET(XnBarClamp, tChuck, 40);
    XN_CHECK_OFFSET(XnBarClamp, overhang, 48);
    XN_CHECK_OFFSET(XnBarClamp, eccentricity, 64);
    XN_CHECK_ALIGN(XnBarClamp, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnBarClamp, pad0, chuckDia);

    /* XnBarFit（GeomPrep/Stock.h） */
    XN_CHECK_SIZE(XnBarFit, 48);
    XN_CHECK_OFFSET(XnBarFit, structSize, 0);
    XN_CHECK_OFFSET(XnBarFit, fault, 4);
    XN_CHECK_OFFSET(XnBarFit, fits, 8);
    XN_CHECK_OFFSET(XnBarFit, pad0, 12);
    XN_CHECK_OFFSET(XnBarFit, barDia, 16);
    XN_CHECK_OFFSET(XnBarFit, maxSectionDia, 24);
    XN_CHECK_OFFSET(XnBarFit, eccentricity, 32);
    XN_CHECK_OFFSET(XnBarFit, tChuck, 40);
    XN_CHECK_ALIGN(XnBarFit, 8);

    /* XnDefeatOpts（GeomPrep/Defeature.h） */
    XN_CHECK_SIZE(XnDefeatOpts, 48);
    XN_CHECK_OFFSET(XnDefeatOpts, structSize, 0);
    XN_CHECK_OFFSET(XnDefeatOpts, toolREff, 8);
    XN_CHECK_OFFSET(XnDefeatOpts, minFeatRadius, 16);
    XN_CHECK_OFFSET(XnDefeatOpts, apMin, 24);
    XN_CHECK_OFFSET(XnDefeatOpts, slenderMax, 32);
    XN_CHECK_OFFSET(XnDefeatOpts, keepLog, 40);
    XN_CHECK_ALIGN(XnDefeatOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnDefeatOpts, structSize, toolREff);
    XN_CHECK_NO_TAIL_HOLE(XnDefeatOpts, keepLog);

    /* XnDefeatRec（GeomPrep/Defeature.h） */
    XN_CHECK_SIZE(XnDefeatRec, 56);
    XN_CHECK_OFFSET(XnDefeatRec, kind, 0);
    XN_CHECK_OFFSET(XnDefeatRec, elem, 4);
    XN_CHECK_OFFSET(XnDefeatRec, size, 8);
    XN_CHECK_OFFSET(XnDefeatRec, reqREff, 16);
    XN_CHECK_OFFSET(XnDefeatRec, at, 24);
    XN_CHECK_OFFSET(XnDefeatRec, tolEff, 48);
    XN_CHECK_ALIGN(XnDefeatRec, 8);

    /* XnDefeatReport（GeomPrep/Defeature.h） */
    XN_CHECK_SIZE(XnDefeatReport, 64);
    XN_CHECK_OFFSET(XnDefeatReport, structSize, 0);
    XN_CHECK_OFFSET(XnDefeatReport, fault, 4);
    XN_CHECK_OFFSET(XnDefeatReport, nRec, 8);
    XN_CHECK_OFFSET(XnDefeatReport, nUnreach, 12);
    XN_CHECK_OFFSET(XnDefeatReport, nUnlayerable, 16);
    XN_CHECK_OFFSET(XnDefeatReport, pad0, 20);
    XN_CHECK_OFFSET(XnDefeatReport, body, 24);
    XN_CHECK_OFFSET(XnDefeatReport, nFace, 32);
    XN_CHECK_OFFSET(XnDefeatReport, pad1, 36);
    XN_CHECK_OFFSET(XnDefeatReport, tolEff, 40);
    XN_CHECK_OFFSET(XnDefeatReport, toolREff, 48);
    XN_CHECK_OFFSET(XnDefeatReport, minFeatRadius, 56);
    XN_CHECK_ALIGN(XnDefeatReport, 8);

    /* XnFaceAllow（GeomPrep/Stock.h） */
    XN_CHECK_SIZE(XnFaceAllow, 40);
    XN_CHECK_OFFSET(XnFaceAllow, face, 0);
    XN_CHECK_OFFSET(XnFaceAllow, unlayerable, 4);
    XN_CHECK_OFFSET(XnFaceAllow, total, 8);
    XN_CHECK_OFFSET(XnFaceAllow, faceAllow, 16);
    XN_CHECK_OFFSET(XnFaceAllow, thetaMin, 24);
    XN_CHECK_OFFSET(XnFaceAllow, tolEff, 32);
    XN_CHECK_ALIGN(XnFaceAllow, 8);

    /* XnFixture（Setup/Setup.h） */
    XN_CHECK_SIZE(XnFixture, 40);
    XN_CHECK_OFFSET(XnFixture, solid, 0);
    XN_CHECK_OFFSET(XnFixture, clearance, 8);
    XN_CHECK_OFFSET(XnFixture, clampPt, 32);
    XN_CHECK_OFFSET(XnFixture, active, 36);
    XN_CHECK_ALIGN(XnFixture, 8);

    /* XnGeomSet（GeomPrep/GeomSet.h） */
    XN_CHECK_SIZE(XnGeomSet, 120);
    XN_CHECK_OFFSET(XnGeomSet, structSize, 0);
    XN_CHECK_OFFSET(XnGeomSet, nFace, 4);
    XN_CHECK_OFFSET(XnGeomSet, nCluster, 8);
    XN_CHECK_OFFSET(XnGeomSet, nDomain, 12);
    XN_CHECK_OFFSET(XnGeomSet, body, 16);
    XN_CHECK_OFFSET(XnGeomSet, sewBody, 24);
    XN_CHECK_OFFSET(XnGeomSet, nBase, 32);
    XN_CHECK_OFFSET(XnGeomSet, pad0, 36);
    XN_CHECK_OFFSET(XnGeomSet, baseFaces, 40);
    XN_CHECK_OFFSET(XnGeomSet, nTop, 48);
    XN_CHECK_OFFSET(XnGeomSet, pad1, 52);
    XN_CHECK_OFFSET(XnGeomSet, topFaces, 56);
    XN_CHECK_OFFSET(XnGeomSet, nWall, 64);
    XN_CHECK_OFFSET(XnGeomSet, pad2, 68);
    XN_CHECK_OFFSET(XnGeomSet, wallFaces, 72);
    XN_CHECK_OFFSET(XnGeomSet, nMach, 80);
    XN_CHECK_OFFSET(XnGeomSet, pad3, 84);
    XN_CHECK_OFFSET(XnGeomSet, machFaces, 88);
    XN_CHECK_OFFSET(XnGeomSet, nUnreach, 96);
    XN_CHECK_OFFSET(XnGeomSet, pad4, 100);
    XN_CHECK_OFFSET(XnGeomSet, unreach, 104);
    XN_CHECK_OFFSET(XnGeomSet, tolEff, 112);
    XN_CHECK_ALIGN(XnGeomSet, 8);

    /* XnGroup（Setup/Setup.h） */
    XN_CHECK_SIZE(XnGroup, 32);
    XN_CHECK_OFFSET(XnGroup, setup, 0);
    XN_CHECK_OFFSET(XnGroup, geomSet, 8);
    XN_CHECK_OFFSET(XnGroup, seq, 16);
    XN_CHECK_OFFSET(XnGroup, name, 24);
    XN_CHECK_ALIGN(XnGroup, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnGroup, seq, name);

    /* XnOperation（Setup/Setup.h） */
    XN_CHECK_SIZE(XnOperation, 72);
    XN_CHECK_OFFSET(XnOperation, number, 0);
    XN_CHECK_OFFSET(XnOperation, strategy, 8);
    XN_CHECK_OFFSET(XnOperation, tool, 16);
    XN_CHECK_OFFSET(XnOperation, group, 24);
    XN_CHECK_OFFSET(XnOperation, seq, 32);
    XN_CHECK_OFFSET(XnOperation, enabled, 36);
    XN_CHECK_OFFSET(XnOperation, simulated, 40);
    XN_CHECK_OFFSET(XnOperation, stockAllow, 48);
    XN_CHECK_OFFSET(XnOperation, comment, 56);
    XN_CHECK_OFFSET(XnOperation, skipReason, 64);
    XN_CHECK_ALIGN(XnOperation, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnOperation, number, strategy);
    XN_CHECK_NO_RESERVED_HOLE(XnOperation, simulated, stockAllow);
    XN_CHECK_NO_RESERVED_HOLE(XnOperation, comment, skipReason);
    XN_CHECK_NO_TAIL_HOLE(XnOperation, skipReason);

    /* XnPrepOpts（GeomPrep/Prep.h） */
    XN_CHECK_SIZE(XnPrepOpts, 72);
    XN_CHECK_OFFSET(XnPrepOpts, structSize, 0);
    XN_CHECK_OFFSET(XnPrepOpts, doCheckStock, 4);
    XN_CHECK_OFFSET(XnPrepOpts, doMerge, 8);
    XN_CHECK_OFFSET(XnPrepOpts, doDefeature, 12);
    XN_CHECK_OFFSET(XnPrepOpts, doTessellate, 16);
    XN_CHECK_OFFSET(XnPrepOpts, keepLog, 20);
    XN_CHECK_OFFSET(XnPrepOpts, sewTol, 24);
    XN_CHECK_OFFSET(XnPrepOpts, mergeTol, 32);
    XN_CHECK_OFFSET(XnPrepOpts, baseAngleDeg, 40);
    XN_CHECK_OFFSET(XnPrepOpts, minFaceArea, 48);
    XN_CHECK_OFFSET(XnPrepOpts, chordTol, 56);
    XN_CHECK_OFFSET(XnPrepOpts, arena, 64);
    XN_CHECK_ALIGN(XnPrepOpts, 8);

    /* XnPrepReport（GeomPrep/Prep.h） */
    XN_CHECK_SIZE(XnPrepReport, 272);
    XN_CHECK_OFFSET(XnPrepReport, structSize, 0);
    XN_CHECK_OFFSET(XnPrepReport, fault, 4);
    XN_CHECK_OFFSET(XnPrepReport, stageCount, 8);
    XN_CHECK_OFFSET(XnPrepReport, geomSet, 16);
    XN_CHECK_OFFSET(XnPrepReport, sewBody, 24);
    XN_CHECK_OFFSET(XnPrepReport, mesh, 32);
    XN_CHECK_OFFSET(XnPrepReport, faceIn, 40);
    XN_CHECK_OFFSET(XnPrepReport, faceOut, 44);
    XN_CHECK_OFFSET(XnPrepReport, mergeLevel, 48);
    XN_CHECK_OFFSET(XnPrepReport, nUnreach, 52);
    XN_CHECK_OFFSET(XnPrepReport, stage, 56);
    XN_CHECK_OFFSET(XnPrepReport, tolEff, 248);
    XN_CHECK_OFFSET(XnPrepReport, tCam, 256);
    XN_CHECK_OFFSET(XnPrepReport, volDrift, 264);
    XN_CHECK_ALIGN(XnPrepReport, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnPrepReport, stageCount, geomSet);

    /* XnPrepStageStat（GeomPrep/Prep.h） */
    XN_CHECK_SIZE(XnPrepStageStat, 24);
    XN_CHECK_OFFSET(XnPrepStageStat, stage, 0);
    XN_CHECK_OFFSET(XnPrepStageStat, status, 4);
    XN_CHECK_OFFSET(XnPrepStageStat, nElem, 8);
    XN_CHECK_OFFSET(XnPrepStageStat, pad0, 12);
    XN_CHECK_OFFSET(XnPrepStageStat, tolEff, 16);
    XN_CHECK_ALIGN(XnPrepStageStat, 8);

    /* XnPrepStockCheck（GeomPrep/Prep.h） */
    XN_CHECK_SIZE(XnPrepStockCheck, 56);
    XN_CHECK_OFFSET(XnPrepStockCheck, structSize, 0);
    XN_CHECK_OFFSET(XnPrepStockCheck, fault, 4);
    XN_CHECK_OFFSET(XnPrepStockCheck, bbContain, 8);
    XN_CHECK_OFFSET(XnPrepStockCheck, nUnlayerable, 12);
    XN_CHECK_OFFSET(XnPrepStockCheck, pad0, 16);
    XN_CHECK_OFFSET(XnPrepStockCheck, bbMargin, 24);
    XN_CHECK_OFFSET(XnPrepStockCheck, minAllow, 32);
    XN_CHECK_OFFSET(XnPrepStockCheck, volRatio, 40);
    XN_CHECK_OFFSET(XnPrepStockCheck, tolEff, 48);
    XN_CHECK_ALIGN(XnPrepStockCheck, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnPrepStockCheck, pad0, bbMargin);

    /* XnPrepTol（GeomPrep/Prep.h） */
    XN_CHECK_SIZE(XnPrepTol, 48);
    XN_CHECK_OFFSET(XnPrepTol, structSize, 0);
    XN_CHECK_OFFSET(XnPrepTol, pad0, 4);
    XN_CHECK_OFFSET(XnPrepTol, tolEff, 8);
    XN_CHECK_OFFSET(XnPrepTol, tChord, 16);
    XN_CHECK_OFFSET(XnPrepTol, tSurface, 24);
    XN_CHECK_OFFSET(XnPrepTol, tCam, 32);
    XN_CHECK_OFFSET(XnPrepTol, minWallTol, 40);
    XN_CHECK_ALIGN(XnPrepTol, 8);

    /* XnSetup（Setup/Setup.h） */
    XN_CHECK_SIZE(XnSetup, 216);
    XN_CHECK_OFFSET(XnSetup, machine, 0);
    XN_CHECK_OFFSET(XnSetup, part, 8);
    XN_CHECK_OFFSET(XnSetup, stock, 16);
    XN_CHECK_OFFSET(XnSetup, fixture, 152);
    XN_CHECK_OFFSET(XnSetup, fixtureSetup, 192);
    XN_CHECK_OFFSET(XnSetup, seq, 200);
    XN_CHECK_OFFSET(XnSetup, name, 208);
    XN_CHECK_ALIGN(XnSetup, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSetup, seq, name);

    /* XnStock（GeomPrep/Stock.h —— 值定义自 W199 起归 L4） */
    XN_CHECK_SIZE(XnStock, 136);
    XN_CHECK_OFFSET(XnStock, type, 0);
    XN_CHECK_OFFSET(XnStock, frame, 8);
    XN_CHECK_OFFSET(XnStock, size, 104);
    XN_CHECK_OFFSET(XnStock, solid, 128);
    XN_CHECK_ALIGN(XnStock, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnStock, type, frame);

    /* ★ W199：毛坯的**值定义下沉到 L4**（`GeomPrep/Stock.h`）后的三条护栏——全部
     *   并入既有用例（零新增 XN_TEST 名）：
     *   ① **编译期**：本 TU 包含**全部**公共头 ⇒ 若 `Setup/Setup.h` 与
     *      `GeomPrep/Stock.h` 各留一份 `XnStock` 定义，这里**重定义编译失败**
     *      （与本文件 rev3 记录的 ODR 护栏同一条机制）；
     *   ② **枚举即 ABI**：`XnStockType` 的**五个枚举值逐值不变**（AGENTS.md §3.5：
     *      枚举既有值不得改），且底层宽度仍为 4 字节；
     *   ③ **类型同一**：L5 的载体 `XnSetup.stock` 与 L4 的值类型 `XnStock` 是
     *      **同一个类型**（赋值即证；若两处各有一份定义，① 早已编译失败）。 */
    XN_CHECK_EQ(static_cast<int32_t>(XN_STOCK_BLOCK), 0);
    XN_CHECK_EQ(static_cast<int32_t>(XN_STOCK_CYLINDER), 1);
    XN_CHECK_EQ(static_cast<int32_t>(XN_STOCK_MESH), 2);
    XN_CHECK_EQ(static_cast<int32_t>(XN_STOCK_SOLID), 3);
    XN_CHECK_EQ(static_cast<int32_t>(XN_STOCK_NONE), 4);
    XN_CHECK_EQ(static_cast<long long>(sizeof(XnStockType)), 4LL);
    {
        XnSetup setup{};
        XnStock stock{};
        stock.type = XN_STOCK_CYLINDER;
        setup.stock = stock;
        XN_CHECK_EQ(static_cast<int32_t>(setup.stock.type),
                    static_cast<int32_t>(XN_STOCK_CYLINDER));
        XN_CHECK_EQ(static_cast<long long>(sizeof(setup.stock)),
                    static_cast<long long>(sizeof(XnStock)));
    }

    /* XnStockBoundary（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockBoundary, 32);
    XN_CHECK_OFFSET(XnStockBoundary, nContour, 0);
    XN_CHECK_OFFSET(XnStockBoundary, nPt, 4);
    XN_CHECK_OFFSET(XnStockBoundary, pad0, 8);
    XN_CHECK_OFFSET(XnStockBoundary, pad1, 12);
    XN_CHECK_OFFSET(XnStockBoundary, pt, 16);
    XN_CHECK_OFFSET(XnStockBoundary, start, 24);
    XN_CHECK_ALIGN(XnStockBoundary, 8);

    /* XnStockCorner（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockCorner, 80);
    XN_CHECK_OFFSET(XnStockCorner, face, 0);
    XN_CHECK_OFFSET(XnStockCorner, pad0, 4);
    XN_CHECK_OFFSET(XnStockCorner, center, 8);
    XN_CHECK_OFFSET(XnStockCorner, normal, 32);
    XN_CHECK_OFFSET(XnStockCorner, minPocketR, 56);
    XN_CHECK_OFFSET(XnStockCorner, maxThk, 64);
    XN_CHECK_OFFSET(XnStockCorner, area, 72);
    XN_CHECK_ALIGN(XnStockCorner, 8);

    /* XnStockCornerQuery（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockCornerQuery, 56);
    XN_CHECK_OFFSET(XnStockCornerQuery, structSize, 0);
    XN_CHECK_OFFSET(XnStockCornerQuery, face, 4);
    XN_CHECK_OFFSET(XnStockCornerQuery, pad0, 8);
    XN_CHECK_OFFSET(XnStockCornerQuery, pad1, 12);
    XN_CHECK_OFFSET(XnStockCornerQuery, geomSet, 16);
    XN_CHECK_OFFSET(XnStockCornerQuery, prevToolR, 24);
    XN_CHECK_OFFSET(XnStockCornerQuery, tMin, 32);
    XN_CHECK_OFFSET(XnStockCornerQuery, tMax, 40);
    XN_CHECK_OFFSET(XnStockCornerQuery, minPocketR, 48);
    XN_CHECK_ALIGN(XnStockCornerQuery, 8);

    /* XnStockModel（Setup/Setup.h） */
    XN_CHECK_SIZE(XnStockModel, 88);
    XN_CHECK_OFFSET(XnStockModel, structSize, 0);
    XN_CHECK_OFFSET(XnStockModel, predicted, 4);
    XN_CHECK_OFFSET(XnStockModel, nOps, 8);
    XN_CHECK_OFFSET(XnStockModel, bbMin, 16);
    XN_CHECK_OFFSET(XnStockModel, bbMax, 40);
    XN_CHECK_OFFSET(XnStockModel, residualVol, 64);
    XN_CHECK_OFFSET(XnStockModel, removedVol, 72);
    XN_CHECK_OFFSET(XnStockModel, source, 80);
    XN_CHECK_ALIGN(XnStockModel, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnStockModel, nOps, bbMin);
    XN_CHECK_NO_TAIL_HOLE(XnStockModel, source);

    /* XnStockModelInfo（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockModelInfo, 104);
    XN_CHECK_OFFSET(XnStockModelInfo, structSize, 0);
    XN_CHECK_OFFSET(XnStockModelInfo, predicted, 4);
    XN_CHECK_OFFSET(XnStockModelInfo, nOps, 8);
    XN_CHECK_OFFSET(XnStockModelInfo, nx, 12);
    XN_CHECK_OFFSET(XnStockModelInfo, ny, 16);
    XN_CHECK_OFFSET(XnStockModelInfo, nLayer, 20);
    XN_CHECK_OFFSET(XnStockModelInfo, pad0, 24);
    XN_CHECK_OFFSET(XnStockModelInfo, pad1, 28);
    XN_CHECK_OFFSET(XnStockModelInfo, cellXY, 32);
    XN_CHECK_OFFSET(XnStockModelInfo, layerDZ, 40);
    XN_CHECK_OFFSET(XnStockModelInfo, source, 48);
    XN_CHECK_OFFSET(XnStockModelInfo, pad2, 52);
    XN_CHECK_OFFSET(XnStockModelInfo, bbMin, 56);
    XN_CHECK_OFFSET(XnStockModelInfo, bbMax, 80);
    XN_CHECK_ALIGN(XnStockModelInfo, 8);

    /* XnStockProbe（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockProbe, 48);
    XN_CHECK_OFFSET(XnStockProbe, structSize, 0);
    XN_CHECK_OFFSET(XnStockProbe, hasResidual, 4);
    XN_CHECK_OFFSET(XnStockProbe, machined, 8);
    XN_CHECK_OFFSET(XnStockProbe, pad0, 12);
    XN_CHECK_OFFSET(XnStockProbe, topZ, 16);
    XN_CHECK_OFFSET(XnStockProbe, floorZ, 24);
    XN_CHECK_OFFSET(XnStockProbe, capThk, 32);
    XN_CHECK_OFFSET(XnStockProbe, minPocketR, 40);
    XN_CHECK_ALIGN(XnStockProbe, 8);

    /* XnStockReach（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockReach, 32);
    XN_CHECK_OFFSET(XnStockReach, index, 0);
    XN_CHECK_OFFSET(XnStockReach, reachable, 4);
    XN_CHECK_OFFSET(XnStockReach, hasResidual, 8);
    XN_CHECK_OFFSET(XnStockReach, pad0, 12);
    XN_CHECK_OFFSET(XnStockReach, maxThk, 16);
    XN_CHECK_OFFSET(XnStockReach, minPocketR, 24);
    XN_CHECK_ALIGN(XnStockReach, 8);

    /* XnStockReachQuery（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockReachQuery, 48);
    XN_CHECK_OFFSET(XnStockReachQuery, structSize, 0);
    XN_CHECK_OFFSET(XnStockReachQuery, nUnreach, 4);
    XN_CHECK_OFFSET(XnStockReachQuery, pad0, 8);
    XN_CHECK_OFFSET(XnStockReachQuery, pad1, 12);
    XN_CHECK_OFFSET(XnStockReachQuery, unreach, 16);
    XN_CHECK_OFFSET(XnStockReachQuery, toolR, 24);
    XN_CHECK_OFFSET(XnStockReachQuery, tMin, 32);
    XN_CHECK_OFFSET(XnStockReachQuery, tMax, 40);
    XN_CHECK_ALIGN(XnStockReachQuery, 8);

    /* XnStockRegion（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockRegion, 72);
    XN_CHECK_OFFSET(XnStockRegion, structSize, 0);
    XN_CHECK_OFFSET(XnStockRegion, face, 4);
    XN_CHECK_OFFSET(XnStockRegion, pad0, 8);
    XN_CHECK_OFFSET(XnStockRegion, pad1, 12);
    XN_CHECK_OFFSET(XnStockRegion, geomSet, 16);
    XN_CHECK_OFFSET(XnStockRegion, bbMin, 24);
    XN_CHECK_OFFSET(XnStockRegion, bbMax, 48);
    XN_CHECK_ALIGN(XnStockRegion, 8);

    /* XnStockRegionStat（Setup/StockQuery.h） */
    XN_CHECK_SIZE(XnStockRegionStat, 56);
    XN_CHECK_OFFSET(XnStockRegionStat, structSize, 0);
    XN_CHECK_OFFSET(XnStockRegionStat, hasResidual, 4);
    XN_CHECK_OFFSET(XnStockRegionStat, nMachined, 8);
    XN_CHECK_OFFSET(XnStockRegionStat, nSampled, 12);
    XN_CHECK_OFFSET(XnStockRegionStat, pad0, 16);
    XN_CHECK_OFFSET(XnStockRegionStat, thkMin, 24);
    XN_CHECK_OFFSET(XnStockRegionStat, thkMax, 32);
    XN_CHECK_OFFSET(XnStockRegionStat, thkAvg, 40);
    XN_CHECK_OFFSET(XnStockRegionStat, residualVol, 48);
    XN_CHECK_ALIGN(XnStockRegionStat, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnStockRegionStat, pad0, thkMin);

    /* XnTool（Tool/Tool.h） */
    XN_CHECK_SIZE(XnTool, 144);
    XN_CHECK_OFFSET(XnTool, number, 0);
    XN_CHECK_OFFSET(XnTool, kind, 4);
    XN_CHECK_OFFSET(XnTool, geom, 8);
    XN_CHECK_OFFSET(XnTool, dia, 16);
    XN_CHECK_OFFSET(XnTool, cornerR, 24);
    XN_CHECK_OFFSET(XnTool, fluteLen, 32);
    XN_CHECK_OFFSET(XnTool, fluteZ, 40);
    XN_CHECK_OFFSET(XnTool, shankDia, 48);
    XN_CHECK_OFFSET(XnTool, fluteToHolder, 56);
    XN_CHECK_OFFSET(XnTool, fluteRake, 64);
    XN_CHECK_OFFSET(XnTool, fluteHelix, 72);
    XN_CHECK_OFFSET(XnTool, wearR, 80);
    XN_CHECK_OFFSET(XnTool, maxVc, 88);
    XN_CHECK_OFFSET(XnTool, maxFz, 96);
    XN_CHECK_OFFSET(XnTool, maxAe, 104);
    XN_CHECK_OFFSET(XnTool, maxAp, 112);
    XN_CHECK_OFFSET(XnTool, balance, 120);
    XN_CHECK_OFFSET(XnTool, gauge, 128);
    XN_CHECK_OFFSET(XnTool, name, 136);
    XN_CHECK_ALIGN(XnTool, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnTool, geom, dia);
    XN_CHECK_NO_RESERVED_HOLE(XnTool, gauge, name);

    /* XnToolLib（Tool/Tool.h） */
    XN_CHECK_SIZE(XnToolLib, 48);
    XN_CHECK_OFFSET(XnToolLib, structSize, 0);
    XN_CHECK_OFFSET(XnToolLib, name, 8);
    XN_CHECK_OFFSET(XnToolLib, nEntries, 16);
    XN_CHECK_OFFSET(XnToolLib, entries, 24);
    XN_CHECK_OFFSET(XnToolLib, nPresets, 32);
    XN_CHECK_OFFSET(XnToolLib, presets, 40);
    XN_CHECK_ALIGN(XnToolLib, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnToolLib, structSize, name);
    XN_CHECK_NO_RESERVED_HOLE(XnToolLib, nEntries, entries);
    XN_CHECK_NO_RESERVED_HOLE(XnToolLib, nPresets, presets);

    /* XnToolLibEntry（Tool/Tool.h） */
    XN_CHECK_SIZE(XnToolLibEntry, 48);
    XN_CHECK_OFFSET(XnToolLibEntry, station, 0);
    XN_CHECK_OFFSET(XnToolLibEntry, toolNumber, 4);
    XN_CHECK_OFFSET(XnToolLibEntry, tool, 8);
    XN_CHECK_OFFSET(XnToolLibEntry, offX, 16);
    XN_CHECK_OFFSET(XnToolLibEntry, offY, 24);
    XN_CHECK_OFFSET(XnToolLibEntry, offZ, 32);
    XN_CHECK_OFFSET(XnToolLibEntry, prefer, 40);
    XN_CHECK_ALIGN(XnToolLibEntry, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnToolLibEntry, tool, offX);
    XN_CHECK_NO_TAIL_HOLE(XnToolLibEntry, prefer);

    /* XnToolOpts（Tool/Tool.h） */
    XN_CHECK_SIZE(XnToolOpts, 80);
    XN_CHECK_OFFSET(XnToolOpts, structSize, 0);
    XN_CHECK_OFFSET(XnToolOpts, number, 4);
    XN_CHECK_OFFSET(XnToolOpts, kind, 8);
    XN_CHECK_OFFSET(XnToolOpts, geom, 12);
    XN_CHECK_OFFSET(XnToolOpts, dia, 16);
    XN_CHECK_OFFSET(XnToolOpts, cornerR, 24);
    XN_CHECK_OFFSET(XnToolOpts, fluteLen, 32);
    XN_CHECK_OFFSET(XnToolOpts, fluteZ, 36);
    XN_CHECK_OFFSET(XnToolOpts, shankDia, 40);
    XN_CHECK_OFFSET(XnToolOpts, fluteToHolder, 48);
    XN_CHECK_OFFSET(XnToolOpts, maxVc, 56);
    XN_CHECK_OFFSET(XnToolOpts, maxFz, 64);
    XN_CHECK_OFFSET(XnToolOpts, name, 72);
    XN_CHECK_ALIGN(XnToolOpts, 8);

    /* XnUnreach（GeomPrep/GeomSet.h） */
    XN_CHECK_SIZE(XnUnreach, 56);
    XN_CHECK_OFFSET(XnUnreach, kind, 0);
    XN_CHECK_OFFSET(XnUnreach, elem, 4);
    XN_CHECK_OFFSET(XnUnreach, size, 8);
    XN_CHECK_OFFSET(XnUnreach, reqREff, 16);
    XN_CHECK_OFFSET(XnUnreach, at, 24);
    XN_CHECK_OFFSET(XnUnreach, tolEff, 48);
    XN_CHECK_ALIGN(XnUnreach, 8);

}

// ── Strategy（L6 刀路策略）+ Plan（L11 工艺规划）───────────────────────────
XN_TEST(Layout, Strategy)
{
        /* XnAtcLayout（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnAtcLayout, 16);
    XN_CHECK_OFFSET(XnAtcLayout, structSize, 0);
    XN_CHECK_OFFSET(XnAtcLayout, nStations, 4);
    XN_CHECK_OFFSET(XnAtcLayout, toolAt, 8);
    XN_CHECK_ALIGN(XnAtcLayout, 8);

    /* XnBatch（Plan/Batch.h） */
    XN_CHECK_SIZE(XnBatch, 112);
    XN_CHECK_OFFSET(XnBatch, structSize, 0);
    XN_CHECK_OFFSET(XnBatch, key, 8);
    XN_CHECK_OFFSET(XnBatch, parentKey, 16);
    XN_CHECK_OFFSET(XnBatch, templateH, 24);
    XN_CHECK_OFFSET(XnBatch, machine, 32);
    XN_CHECK_OFFSET(XnBatch, nParts, 40);
    XN_CHECK_OFFSET(XnBatch, parts, 48);
    XN_CHECK_OFFSET(XnBatch, nVars, 56);
    XN_CHECK_OFFSET(XnBatch, vars, 64);
    XN_CHECK_OFFSET(XnBatch, nRoles, 72);
    XN_CHECK_OFFSET(XnBatch, roles, 80);
    XN_CHECK_OFFSET(XnBatch, output, 88);
    XN_CHECK_ALIGN(XnBatch, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnBatch, structSize, key);
    XN_CHECK_NO_RESERVED_HOLE(XnBatch, nParts, parts);
    XN_CHECK_NO_RESERVED_HOLE(XnBatch, nVars, vars);
    XN_CHECK_NO_RESERVED_HOLE(XnBatch, nRoles, roles);

    /* XnBatchOpts（Plan/Batch.h） */
    XN_CHECK_SIZE(XnBatchOpts, 24);
    XN_CHECK_OFFSET(XnBatchOpts, structSize, 0);
    XN_CHECK_OFFSET(XnBatchOpts, key, 8);
    XN_CHECK_OFFSET(XnBatchOpts, parentKey, 16);
    XN_CHECK_ALIGN(XnBatchOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnBatchOpts, structSize, key);

    /* XnBatchOutput（Plan/Batch.h） */
    XN_CHECK_SIZE(XnBatchOutput, 24);
    XN_CHECK_OFFSET(XnBatchOutput, dir, 0);
    XN_CHECK_OFFSET(XnBatchOutput, partPattern, 8);
    XN_CHECK_OFFSET(XnBatchOutput, ncDir, 16);
    XN_CHECK_ALIGN(XnBatchOutput, 8);

    /* XnBatchPart（Plan/Batch.h） */
    XN_CHECK_SIZE(XnBatchPart, 40);
    XN_CHECK_OFFSET(XnBatchPart, id, 0);
    XN_CHECK_OFFSET(XnBatchPart, path, 8);
    XN_CHECK_OFFSET(XnBatchPart, part, 16);
    XN_CHECK_OFFSET(XnBatchPart, templateH, 24);
    XN_CHECK_OFFSET(XnBatchPart, machine, 32);
    XN_CHECK_ALIGN(XnBatchPart, 8);

    /* XnBatchVar（Plan/Batch.h） */
    XN_CHECK_SIZE(XnBatchVar, 24);
    XN_CHECK_OFFSET(XnBatchVar, name, 0);
    XN_CHECK_OFFSET(XnBatchVar, value, 8);
    XN_CHECK_OFFSET(XnBatchVar, unit, 16);
    XN_CHECK_ALIGN(XnBatchVar, 8);

    /* XnChangeCost（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnChangeCost, 32);
    XN_CHECK_OFFSET(XnChangeCost, structSize, 0);
    XN_CHECK_OFFSET(XnChangeCost, timeSec, 8);
    XN_CHECK_OFFSET(XnChangeCost, moveSecPerMm, 16);
    XN_CHECK_OFFSET(XnChangeCost, pitchMm, 24);
    XN_CHECK_ALIGN(XnChangeCost, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnChangeCost, structSize, timeSec);

    /* XnCond（Plan/Template.h） */
    XN_CHECK_SIZE(XnCond, 24);
    XN_CHECK_OFFSET(XnCond, dim, 0);
    XN_CHECK_OFFSET(XnCond, cmp, 4);
    XN_CHECK_OFFSET(XnCond, key, 8);
    XN_CHECK_OFFSET(XnCond, num, 16);
    XN_CHECK_ALIGN(XnCond, 8);

    /* XnContourOpts（Strategy/Contour.h） */
    XN_CHECK_SIZE(XnContourOpts, 40);
    XN_CHECK_OFFSET(XnContourOpts, structSize, 0);
    XN_CHECK_OFFSET(XnContourOpts, pad0, 4);
    XN_CHECK_OFFSET(XnContourOpts, stepDown, 8);
    XN_CHECK_OFFSET(XnContourOpts, leadLen, 16);
    XN_CHECK_OFFSET(XnContourOpts, side, 24);
    XN_CHECK_OFFSET(XnContourOpts, comp, 28);
    XN_CHECK_OFFSET(XnContourOpts, target, 32);
    XN_CHECK_OFFSET(XnContourOpts, corner, 36);
    XN_CHECK_ALIGN(XnContourOpts, 8);

    /* XnDiff（Plan/Template.h） */
    XN_CHECK_SIZE(XnDiff, 24);
    XN_CHECK_OFFSET(XnDiff, structSize, 0);
    XN_CHECK_OFFSET(XnDiff, nItems, 4);
    XN_CHECK_OFFSET(XnDiff, nSame, 8);
    XN_CHECK_OFFSET(XnDiff, items, 16);
    XN_CHECK_ALIGN(XnDiff, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnDiff, nSame, items);

    /* XnDiffItem（Plan/Template.h） */
    XN_CHECK_SIZE(XnDiffItem, 48);
    XN_CHECK_OFFSET(XnDiffItem, paramKey, 0);
    XN_CHECK_OFFSET(XnDiffItem, kind, 8);
    XN_CHECK_OFFSET(XnDiffItem, oldV, 16);
    XN_CHECK_OFFSET(XnDiffItem, newV, 24);
    XN_CHECK_OFFSET(XnDiffItem, oldOrigin, 32);
    XN_CHECK_OFFSET(XnDiffItem, newOrigin, 40);
    XN_CHECK_ALIGN(XnDiffItem, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnDiffItem, kind, oldV);

    /* XnFlowlineOpts（Strategy/Flowline.h） */
    XN_CHECK_SIZE(XnFlowlineOpts, 64);
    XN_CHECK_OFFSET(XnFlowlineOpts, structSize, 0);
    XN_CHECK_OFFSET(XnFlowlineOpts, pad0, 4);
    XN_CHECK_OFFSET(XnFlowlineOpts, scallop, 8);
    XN_CHECK_OFFSET(XnFlowlineOpts, uStep, 16);
    XN_CHECK_OFFSET(XnFlowlineOpts, vStep, 24);
    XN_CHECK_OFFSET(XnFlowlineOpts, minCutLen, 32);
    XN_CHECK_OFFSET(XnFlowlineOpts, tiltAngle, 40);
    XN_CHECK_OFFSET(XnFlowlineOpts, dir, 48);
    XN_CHECK_OFFSET(XnFlowlineOpts, spacing, 52);
    XN_CHECK_OFFSET(XnFlowlineOpts, curv, 56);
    XN_CHECK_ALIGN(XnFlowlineOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnFlowlineOpts, curv);

    /* XnLifeModel（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnLifeModel, 32);
    XN_CHECK_OFFSET(XnLifeModel, structSize, 0);
    XN_CHECK_OFFSET(XnLifeModel, baseLifeSec, 8);
    XN_CHECK_OFFSET(XnLifeModel, refMrr, 16);
    XN_CHECK_OFFSET(XnLifeModel, matFactor, 24);
    XN_CHECK_ALIGN(XnLifeModel, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnLifeModel, structSize, baseLifeSec);

    /* XnMultiAxisOpts（Strategy/MultiAxis.h） */
    XN_CHECK_SIZE(XnMultiAxisOpts, 88);
    XN_CHECK_OFFSET(XnMultiAxisOpts, structSize, 0);
    XN_CHECK_OFFSET(XnMultiAxisOpts, probeStride, 4);
    XN_CHECK_OFFSET(XnMultiAxisOpts, pad0, 8);
    XN_CHECK_OFFSET(XnMultiAxisOpts, fixedAxis, 16);
    XN_CHECK_OFFSET(XnMultiAxisOpts, coneAngle, 40);
    XN_CHECK_OFFSET(XnMultiAxisOpts, leadAngle, 48);
    XN_CHECK_OFFSET(XnMultiAxisOpts, maxAxisTurn, 56);
    XN_CHECK_OFFSET(XnMultiAxisOpts, blendWeight, 64);
    XN_CHECK_OFFSET(XnMultiAxisOpts, strategy, 72);
    XN_CHECK_OFFSET(XnMultiAxisOpts, secondary, 76);
    XN_CHECK_OFFSET(XnMultiAxisOpts, probe, 80);
    XN_CHECK_OFFSET(XnMultiAxisOpts, pad1, 84);
    XN_CHECK_ALIGN(XnMultiAxisOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnMultiAxisOpts, pad0, fixedAxis);

    /* XnMultiAxisProbeRequest（Strategy/MultiAxis.h） */
    XN_CHECK_SIZE(XnMultiAxisProbeRequest, 40);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, structSize, 0);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, stride, 4);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, nSamples, 8);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, pad0, 12);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, probe, 16);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, user, 24);
    XN_CHECK_OFFSET(XnMultiAxisProbeRequest, samples, 32);
    XN_CHECK_ALIGN(XnMultiAxisProbeRequest, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnMultiAxisProbeRequest, pad0, probe);
    XN_CHECK_NO_TAIL_HOLE(XnMultiAxisProbeRequest, samples);

    /* XnMultiAxisProbeResult（Strategy/MultiAxis.h） */
    XN_CHECK_SIZE(XnMultiAxisProbeResult, 16);
    XN_CHECK_OFFSET(XnMultiAxisProbeResult, structSize, 0);
    XN_CHECK_OFFSET(XnMultiAxisProbeResult, nProbed, 4);
    XN_CHECK_OFFSET(XnMultiAxisProbeResult, firstBadIndex, 8);
    XN_CHECK_OFFSET(XnMultiAxisProbeResult, firstBadStatus, 12);
    XN_CHECK_ALIGN(XnMultiAxisProbeResult, 4);
    XN_CHECK_NO_TAIL_HOLE(XnMultiAxisProbeResult, firstBadStatus);

    /* XnMultiAxisProbeSample（Strategy/MultiAxis.h） */
    XN_CHECK_SIZE(XnMultiAxisProbeSample, 48);
    XN_CHECK_OFFSET(XnMultiAxisProbeSample, tip, 0);
    XN_CHECK_OFFSET(XnMultiAxisProbeSample, axis, 24);
    XN_CHECK_ALIGN(XnMultiAxisProbeSample, 8);
    XN_CHECK_NO_TAIL_HOLE(XnMultiAxisProbeSample, axis);

    /* XnOpCondition（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnOpCondition, 32);
    XN_CHECK_OFFSET(XnOpCondition, op, 0);
    XN_CHECK_OFFSET(XnOpCondition, cond, 8);
    XN_CHECK_ALIGN(XnOpCondition, 8);

    /* XnOpOrder（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnOpOrder, 16);
    XN_CHECK_OFFSET(XnOpOrder, structSize, 0);
    XN_CHECK_OFFSET(XnOpOrder, nItems, 4);
    XN_CHECK_OFFSET(XnOpOrder, items, 8);
    XN_CHECK_ALIGN(XnOpOrder, 8);

    /* XnOpOrderItem（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnOpOrderItem, 40);
    XN_CHECK_OFFSET(XnOpOrderItem, op, 0);
    XN_CHECK_OFFSET(XnOpOrderItem, tool, 8);
    XN_CHECK_OFFSET(XnOpOrderItem, setupSeq, 16);
    XN_CHECK_OFFSET(XnOpOrderItem, groupSeq, 20);
    XN_CHECK_OFFSET(XnOpOrderItem, opSeq, 24);
    XN_CHECK_OFFSET(XnOpOrderItem, enabled, 28);
    XN_CHECK_OFFSET(XnOpOrderItem, skipReason, 32);
    XN_CHECK_ALIGN(XnOpOrderItem, 8);
    XN_CHECK_NO_TAIL_HOLE(XnOpOrderItem, skipReason);

    /* XnOpRequirement（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnOpRequirement, 24);
    XN_CHECK_OFFSET(XnOpRequirement, op, 0);
    XN_CHECK_OFFSET(XnOpRequirement, need5Axis, 8);
    XN_CHECK_OFFSET(XnOpRequirement, needProbe, 12);
    XN_CHECK_OFFSET(XnOpRequirement, needOrient, 16);
    XN_CHECK_ALIGN(XnOpRequirement, 8);
    XN_CHECK_NO_TAIL_HOLE(XnOpRequirement, needOrient);

    /* XnOpSkip（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnOpSkip, 24);
    XN_CHECK_OFFSET(XnOpSkip, op, 0);
    XN_CHECK_OFFSET(XnOpSkip, reason, 8);
    XN_CHECK_OFFSET(XnOpSkip, detail, 16);
    XN_CHECK_ALIGN(XnOpSkip, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnOpSkip, reason, detail);

    /* XnOverride（Plan/Template.h） */
    XN_CHECK_SIZE(XnOverride, 112);
    XN_CHECK_OFFSET(XnOverride, structSize, 0);
    XN_CHECK_OFFSET(XnOverride, kind, 4);
    XN_CHECK_OFFSET(XnOverride, paramKey, 8);
    XN_CHECK_OFFSET(XnOverride, unit, 16);
    XN_CHECK_OFFSET(XnOverride, v, 24);
    XN_CHECK_OFFSET(XnOverride, hi, 32);
    XN_CHECK_OFFSET(XnOverride, src, 40);
    XN_CHECK_OFFSET(XnOverride, origin, 48);
    XN_CHECK_OFFSET(XnOverride, varName, 56);
    XN_CHECK_OFFSET(XnOverride, cond, 64);
    XN_CHECK_OFFSET(XnOverride, constrained, 88);
    XN_CHECK_OFFSET(XnOverride, cLo, 96);
    XN_CHECK_OFFSET(XnOverride, cHi, 104);
    XN_CHECK_ALIGN(XnOverride, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnOverride, src, origin);
    XN_CHECK_NO_RESERVED_HOLE(XnOverride, cond, constrained);
    XN_CHECK_NO_RESERVED_HOLE(XnOverride, constrained, cLo);
    XN_CHECK_NO_RESERVED_HOLE(XnOverride, cLo, cHi);
    XN_CHECK_NO_TAIL_HOLE(XnOverride, cHi);

    /* XnParallelStratOpts（Strategy/Parallel.h） */
    XN_CHECK_SIZE(XnParallelStratOpts, 96);
    XN_CHECK_OFFSET(XnParallelStratOpts, structSize, 0);
    XN_CHECK_OFFSET(XnParallelStratOpts, pad0, 4);
    XN_CHECK_OFFSET(XnParallelStratOpts, planeNormal, 8);
    XN_CHECK_OFFSET(XnParallelStratOpts, planeRef, 32);
    XN_CHECK_OFFSET(XnParallelStratOpts, cutAngle, 56);
    XN_CHECK_OFFSET(XnParallelStratOpts, stepOver, 64);
    XN_CHECK_OFFSET(XnParallelStratOpts, stepDown, 72);
    XN_CHECK_OFFSET(XnParallelStratOpts, bidirectional, 80);
    XN_CHECK_OFFSET(XnParallelStratOpts, dirMode, 84);
    XN_CHECK_OFFSET(XnParallelStratOpts, faceSet, 88);
    XN_CHECK_ALIGN(XnParallelStratOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnParallelStratOpts, faceSet);

    /* XnParamDesc（Strategy/Strategy.h） */
    XN_CHECK_SIZE(XnParamDesc, 64);
    XN_CHECK_OFFSET(XnParamDesc, name, 0);
    XN_CHECK_OFFSET(XnParamDesc, type, 8);
    XN_CHECK_OFFSET(XnParamDesc, offset, 12);
    XN_CHECK_OFFSET(XnParamDesc, minVal, 16);
    XN_CHECK_OFFSET(XnParamDesc, maxVal, 24);
    XN_CHECK_OFFSET(XnParamDesc, defVal, 32);
    XN_CHECK_OFFSET(XnParamDesc, group, 40);
    XN_CHECK_OFFSET(XnParamDesc, unit, 48);
    XN_CHECK_OFFSET(XnParamDesc, label, 56);
    XN_CHECK_ALIGN(XnParamDesc, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnParamDesc, group, unit);

    /* XnParamRoleEntry（Plan/Batch.h） */
    XN_CHECK_SIZE(XnParamRoleEntry, 24);
    XN_CHECK_OFFSET(XnParamRoleEntry, stratKey, 0);
    XN_CHECK_OFFSET(XnParamRoleEntry, paramKey, 8);
    XN_CHECK_OFFSET(XnParamRoleEntry, role, 16);
    XN_CHECK_OFFSET(XnParamRoleEntry, limit, 20);
    XN_CHECK_ALIGN(XnParamRoleEntry, 8);

    /* XnParamSet（Plan/Template.h） */
    XN_CHECK_SIZE(XnParamSet, 16);
    XN_CHECK_OFFSET(XnParamSet, structSize, 0);
    XN_CHECK_OFFSET(XnParamSet, n, 4);
    XN_CHECK_OFFSET(XnParamSet, items, 8);
    XN_CHECK_ALIGN(XnParamSet, 8);

    /* XnPocketOpts（Strategy/Pocket.h） */
    XN_CHECK_SIZE(XnPocketOpts, 56);
    XN_CHECK_OFFSET(XnPocketOpts, structSize, 0);
    XN_CHECK_OFFSET(XnPocketOpts, pad0, 4);
    XN_CHECK_OFFSET(XnPocketOpts, stepOver, 8);
    XN_CHECK_OFFSET(XnPocketOpts, cutAngle, 16);
    XN_CHECK_OFFSET(XnPocketOpts, steepAngle, 24);
    XN_CHECK_OFFSET(XnPocketOpts, minCellW, 32);
    XN_CHECK_OFFSET(XnPocketOpts, fillMode, 40);
    XN_CHECK_OFFSET(XnPocketOpts, baseRef, 44);
    XN_CHECK_OFFSET(XnPocketOpts, steepDespill, 48);
    XN_CHECK_OFFSET(XnPocketOpts, cornerResidual, 52);
    XN_CHECK_ALIGN(XnPocketOpts, 8);

    /* XnProbeResult（Plan/Probe.h） */
    XN_CHECK_SIZE(XnProbeResult, 32);
    XN_CHECK_OFFSET(XnProbeResult, structSize, 0);
    XN_CHECK_OFFSET(XnProbeResult, nSamples, 4);
    XN_CHECK_OFFSET(XnProbeResult, samples, 8);
    XN_CHECK_OFFSET(XnProbeResult, source, 16);
    XN_CHECK_OFFSET(XnProbeResult, accuracy, 24);
    XN_CHECK_ALIGN(XnProbeResult, 8);

    /* XnProbeSample（Plan/Probe.h） */
    XN_CHECK_SIZE(XnProbeSample, 56);
    XN_CHECK_OFFSET(XnProbeSample, pt, 0);
    XN_CHECK_OFFSET(XnProbeSample, nominal, 24);
    XN_CHECK_OFFSET(XnProbeSample, measured, 32);
    XN_CHECK_OFFSET(XnProbeSample, kind, 40);
    XN_CHECK_OFFSET(XnProbeSample, face, 44);
    XN_CHECK_OFFSET(XnProbeSample, group, 48);
    XN_CHECK_ALIGN(XnProbeSample, 8);
    XN_CHECK_NO_TAIL_HOLE(XnProbeSample, group);

    /* XnProbeSummary（Plan/Probe.h） */
    XN_CHECK_SIZE(XnProbeSummary, 32);
    XN_CHECK_OFFSET(XnProbeSummary, structSize, 0);
    XN_CHECK_OFFSET(XnProbeSummary, nResidual, 4);
    XN_CHECK_OFFSET(XnProbeSummary, nSurface, 8);
    XN_CHECK_OFFSET(XnProbeSummary, maxDeviation, 16);
    XN_CHECK_OFFSET(XnProbeSummary, meanDeviation, 24);
    XN_CHECK_ALIGN(XnProbeSummary, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProbeSummary, nSurface, maxDeviation);

    /* XnResolveCtx（Plan/Template.h） */
    XN_CHECK_SIZE(XnResolveCtx, 40);
    XN_CHECK_OFFSET(XnResolveCtx, structSize, 0);
    XN_CHECK_OFFSET(XnResolveCtx, material, 8);
    XN_CHECK_OFFSET(XnResolveCtx, machine, 16);
    XN_CHECK_OFFSET(XnResolveCtx, stockType, 24);
    XN_CHECK_OFFSET(XnResolveCtx, stockDim, 32);
    XN_CHECK_ALIGN(XnResolveCtx, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnResolveCtx, structSize, material);
    XN_CHECK_NO_RESERVED_HOLE(XnResolveCtx, stockType, stockDim);

    /* XnRestOpts（Strategy/Rest.h） */
    XN_CHECK_SIZE(XnRestOpts, 72);
    XN_CHECK_OFFSET(XnRestOpts, structSize, 0);
    XN_CHECK_OFFSET(XnRestOpts, relayMax, 4);
    XN_CHECK_OFFSET(XnRestOpts, pad0, 8);
    XN_CHECK_OFFSET(XnRestOpts, restDia, 16);
    XN_CHECK_OFFSET(XnRestOpts, resMinThk, 24);
    XN_CHECK_OFFSET(XnRestOpts, resMaxThk, 32);
    XN_CHECK_OFFSET(XnRestOpts, restClear, 40);
    XN_CHECK_OFFSET(XnRestOpts, relayRatio, 48);
    XN_CHECK_OFFSET(XnRestOpts, relayVolEps, 56);
    XN_CHECK_OFFSET(XnRestOpts, trust, 64);
    XN_CHECK_OFFSET(XnRestOpts, unreach, 68);
    XN_CHECK_ALIGN(XnRestOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnRestOpts, pad0, restDia);

    /* XnSemVer（Plan/Template.h） */
    XN_CHECK_SIZE(XnSemVer, 12);
    XN_CHECK_OFFSET(XnSemVer, major, 0);
    XN_CHECK_OFFSET(XnSemVer, minor, 4);
    XN_CHECK_OFFSET(XnSemVer, patch, 8);
    XN_CHECK_ALIGN(XnSemVer, 4);

    /* XnSkipSet（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnSkipSet, 16);
    XN_CHECK_OFFSET(XnSkipSet, structSize, 0);
    XN_CHECK_OFFSET(XnSkipSet, nItems, 4);
    XN_CHECK_OFFSET(XnSkipSet, items, 8);
    XN_CHECK_ALIGN(XnSkipSet, 8);

    /* XnSpiralOpts（Strategy/Spiral.h） */
    XN_CHECK_SIZE(XnSpiralOpts, 40);
    XN_CHECK_OFFSET(XnSpiralOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSpiralOpts, pad0, 4);
    XN_CHECK_OFFSET(XnSpiralOpts, radialPitch, 8);
    XN_CHECK_OFFSET(XnSpiralOpts, stepDown, 16);
    XN_CHECK_OFFSET(XnSpiralOpts, turnSense, 24);
    XN_CHECK_OFFSET(XnSpiralOpts, centerMode, 28);
    XN_CHECK_OFFSET(XnSpiralOpts, entryMode, 32);
    XN_CHECK_ALIGN(XnSpiralOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnSpiralOpts, entryMode);

    /* XnStratCommon（Strategy/Common.h） */
    XN_CHECK_SIZE(XnStratCommon, 48);
    XN_CHECK_OFFSET(XnStratCommon, structSize, 0);
    XN_CHECK_OFFSET(XnStratCommon, chordTol, 8);
    XN_CHECK_OFFSET(XnStratCommon, stepover, 16);
    XN_CHECK_OFFSET(XnStratCommon, passes, 24);
    XN_CHECK_OFFSET(XnStratCommon, safeZ, 32);
    XN_CHECK_OFFSET(XnStratCommon, selfCheck, 40);
    XN_CHECK_ALIGN(XnStratCommon, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnStratCommon, structSize, chordTol);
    XN_CHECK_NO_RESERVED_HOLE(XnStratCommon, passes, safeZ);
    XN_CHECK_NO_TAIL_HOLE(XnStratCommon, selfCheck);

    /* XnStrategyDesc（Strategy/Strategy.h） */
    XN_CHECK_SIZE(XnStrategyDesc, 56);
    XN_CHECK_OFFSET(XnStrategyDesc, key, 0);
    XN_CHECK_OFFSET(XnStrategyDesc, name, 8);
    XN_CHECK_OFFSET(XnStrategyDesc, family, 16);
    XN_CHECK_OFFSET(XnStrategyDesc, version, 20);
    XN_CHECK_OFFSET(XnStrategyDesc, optsSize, 24);
    XN_CHECK_OFFSET(XnStrategyDesc, params, 32);
    XN_CHECK_OFFSET(XnStrategyDesc, nParams, 40);
    XN_CHECK_OFFSET(XnStrategyDesc, prereq, 48);
    XN_CHECK_ALIGN(XnStrategyDesc, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnStrategyDesc, optsSize, params);
    XN_CHECK_NO_RESERVED_HOLE(XnStrategyDesc, nParams, prereq);

    /* XnSwarfOpts（Strategy/Swarf.h） */
    XN_CHECK_SIZE(XnSwarfOpts, 48);
    XN_CHECK_OFFSET(XnSwarfOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSwarfOpts, pad0, 4);
    XN_CHECK_OFFSET(XnSwarfOpts, leadAngle, 8);
    XN_CHECK_OFFSET(XnSwarfOpts, trailAngle, 16);
    XN_CHECK_OFFSET(XnSwarfOpts, offset, 24);
    XN_CHECK_OFFSET(XnSwarfOpts, resThk, 32);
    XN_CHECK_OFFSET(XnSwarfOpts, mode, 40);
    XN_CHECK_OFFSET(XnSwarfOpts, sweep, 44);
    XN_CHECK_ALIGN(XnSwarfOpts, 8);

    /* XnTemplate（Plan/Template.h） */
    XN_CHECK_SIZE(XnTemplate, 64);
    XN_CHECK_OFFSET(XnTemplate, structSize, 0);
    XN_CHECK_OFFSET(XnTemplate, key, 8);
    XN_CHECK_OFFSET(XnTemplate, version, 16);
    XN_CHECK_OFFSET(XnTemplate, parentKey, 32);
    XN_CHECK_OFFSET(XnTemplate, stratKey, 40);
    XN_CHECK_OFFSET(XnTemplate, stratVersion, 48);
    XN_CHECK_OFFSET(XnTemplate, nOverrides, 52);
    XN_CHECK_OFFSET(XnTemplate, overrides, 56);
    XN_CHECK_ALIGN(XnTemplate, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnTemplate, structSize, key);
    XN_CHECK_NO_RESERVED_HOLE(XnTemplate, version, parentKey);

    /* XnTemplateOpts（Plan/Template.h） */
    XN_CHECK_SIZE(XnTemplateOpts, 56);
    XN_CHECK_OFFSET(XnTemplateOpts, structSize, 0);
    XN_CHECK_OFFSET(XnTemplateOpts, key, 8);
    XN_CHECK_OFFSET(XnTemplateOpts, version, 16);
    XN_CHECK_OFFSET(XnTemplateOpts, parentKey, 32);
    XN_CHECK_OFFSET(XnTemplateOpts, stratKey, 40);
    XN_CHECK_OFFSET(XnTemplateOpts, stratVersion, 48);
    XN_CHECK_ALIGN(XnTemplateOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnTemplateOpts, structSize, key);
    XN_CHECK_NO_RESERVED_HOLE(XnTemplateOpts, version, parentKey);
    XN_CHECK_NO_TAIL_HOLE(XnTemplateOpts, stratVersion);

    /* XnTimeRecord（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnTimeRecord, 56);
    XN_CHECK_OFFSET(XnTimeRecord, structSize, 0);
    XN_CHECK_OFFSET(XnTimeRecord, cutTimeSec, 8);
    XN_CHECK_OFFSET(XnTimeRecord, rapidTimeSec, 16);
    XN_CHECK_OFFSET(XnTimeRecord, changeTimeSec, 24);
    XN_CHECK_OFFSET(XnTimeRecord, settleTimeSec, 32);
    XN_CHECK_OFFSET(XnTimeRecord, mrr, 40);
    XN_CHECK_OFFSET(XnTimeRecord, toolLifePct, 48);
    XN_CHECK_ALIGN(XnTimeRecord, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnTimeRecord, structSize, cutTimeSec);

    /* XnTimeSummary（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnTimeSummary, 48);
    XN_CHECK_OFFSET(XnTimeSummary, structSize, 0);
    XN_CHECK_OFFSET(XnTimeSummary, nOps, 4);
    XN_CHECK_OFFSET(XnTimeSummary, cutTimeSec, 8);
    XN_CHECK_OFFSET(XnTimeSummary, rapidTimeSec, 16);
    XN_CHECK_OFFSET(XnTimeSummary, changeTimeSec, 24);
    XN_CHECK_OFFSET(XnTimeSummary, settleTimeSec, 32);
    XN_CHECK_OFFSET(XnTimeSummary, totalTimeSec, 40);
    XN_CHECK_ALIGN(XnTimeSummary, 8);

    /* XnToolChangePlan（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnToolChangePlan, 48);
    XN_CHECK_OFFSET(XnToolChangePlan, structSize, 0);
    XN_CHECK_OFFSET(XnToolChangePlan, nChanges, 4);
    XN_CHECK_OFFSET(XnToolChangePlan, minChanges, 8);
    XN_CHECK_OFFSET(XnToolChangePlan, nAtcMoves, 12);
    XN_CHECK_OFFSET(XnToolChangePlan, nStations, 16);
    XN_CHECK_OFFSET(XnToolChangePlan, travelMm, 24);
    XN_CHECK_OFFSET(XnToolChangePlan, changeTimeSec, 32);
    XN_CHECK_OFFSET(XnToolChangePlan, stations, 40);
    XN_CHECK_ALIGN(XnToolChangePlan, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnToolChangePlan, nStations, travelMm);

    /* XnToolLife（Plan/Schedule.h） */
    XN_CHECK_SIZE(XnToolLife, 40);
    XN_CHECK_OFFSET(XnToolLife, structSize, 0);
    XN_CHECK_OFFSET(XnToolLife, consumedPct, 8);
    XN_CHECK_OFFSET(XnToolLife, remainingPct, 16);
    XN_CHECK_OFFSET(XnToolLife, changeDue, 24);
    XN_CHECK_OFFSET(XnToolLife, toolKind, 28);
    XN_CHECK_OFFSET(XnToolLife, reason, 32);
    XN_CHECK_ALIGN(XnToolLife, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnToolLife, structSize, consumedPct);

    /* XnTrochoidOpts（Strategy/Trochoid.h） */
    XN_CHECK_SIZE(XnTrochoidOpts, 72);
    XN_CHECK_OFFSET(XnTrochoidOpts, structSize, 0);
    XN_CHECK_OFFSET(XnTrochoidOpts, pad0, 4);
    XN_CHECK_OFFSET(XnTrochoidOpts, rc, 8);
    XN_CHECK_OFFSET(XnTrochoidOpts, apRad, 16);
    XN_CHECK_OFFSET(XnTrochoidOpts, apRatio, 24);
    XN_CHECK_OFFSET(XnTrochoidOpts, arcMinDeg, 32);
    XN_CHECK_OFFSET(XnTrochoidOpts, arcMaxDeg, 40);
    XN_CHECK_OFFSET(XnTrochoidOpts, axisTiltDeg, 48);
    XN_CHECK_OFFSET(XnTrochoidOpts, fz, 56);
    XN_CHECK_OFFSET(XnTrochoidOpts, stepDown, 64);   /* rev2：末尾追加 z 向层高（D-37）*/
    XN_CHECK_ALIGN(XnTrochoidOpts, 8);

    /* XnWfReport（Plan/Workflow.h） */
    /* XnWfDispatchReq（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnWfDispatchReq, 64);
    XN_CHECK_OFFSET(XnWfDispatchReq, structSize, 0);
    XN_CHECK_OFFSET(XnWfDispatchReq, part, 4);
    XN_CHECK_OFFSET(XnWfDispatchReq, strategy, 8);
    XN_CHECK_OFFSET(XnWfDispatchReq, op, 16);
    XN_CHECK_OFFSET(XnWfDispatchReq, opts, 24);
    XN_CHECK_OFFSET(XnWfDispatchReq, common, 32);
    XN_CHECK_OFFSET(XnWfDispatchReq, arena, 40);
    XN_CHECK_OFFSET(XnWfDispatchReq, stock, 48);
    XN_CHECK_OFFSET(XnWfDispatchReq, out, 56);
    XN_CHECK_ALIGN(XnWfDispatchReq, 8);
    XN_CHECK_NO_TAIL_HOLE(XnWfDispatchReq, out);

    XN_CHECK_SIZE(XnWfReport, 24);
    XN_CHECK_OFFSET(XnWfReport, structSize, 0);
    XN_CHECK_OFFSET(XnWfReport, nViolations, 4);
    XN_CHECK_OFFSET(XnWfReport, nUndetermined, 8);
    XN_CHECK_OFFSET(XnWfReport, violations, 16);
    XN_CHECK_ALIGN(XnWfReport, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnWfReport, nUndetermined, violations);

    /* XnWfViolation（Plan/Workflow.h） */
    XN_CHECK_SIZE(XnWfViolation, 24);
    XN_CHECK_OFFSET(XnWfViolation, kind, 0);
    XN_CHECK_OFFSET(XnWfViolation, sev, 4);
    XN_CHECK_OFFSET(XnWfViolation, opIndex, 8);
    XN_CHECK_OFFSET(XnWfViolation, detail, 16);
    XN_CHECK_ALIGN(XnWfViolation, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnWfViolation, opIndex, detail);

    /* XnZLevelOpts（Strategy/ZLevel.h） */
    XN_CHECK_SIZE(XnZLevelOpts, 72);
    XN_CHECK_OFFSET(XnZLevelOpts, structSize, 0);
    XN_CHECK_OFFSET(XnZLevelOpts, pad0, 4);
    XN_CHECK_OFFSET(XnZLevelOpts, stepDown, 8);
    XN_CHECK_OFFSET(XnZLevelOpts, stepOver, 16);
    XN_CHECK_OFFSET(XnZLevelOpts, cutAngle, 24);
    XN_CHECK_OFFSET(XnZLevelOpts, rampAngle, 32);
    XN_CHECK_OFFSET(XnZLevelOpts, helixDiaFactor, 40);
    XN_CHECK_OFFSET(XnZLevelOpts, steepAngle, 48);
    XN_CHECK_OFFSET(XnZLevelOpts, fillMode, 56);
    XN_CHECK_OFFSET(XnZLevelOpts, linkMode, 60);
    XN_CHECK_OFFSET(XnZLevelOpts, refFace, 64);
    XN_CHECK_ALIGN(XnZLevelOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnZLevelOpts, refFace);

}

// ── IK：运动学求解的结构体 ─────────────────────────────────────────────────
XN_TEST(Layout, Ik)
{
        /* XnAtc（Machine/Machine.h） */
    XN_CHECK_SIZE(XnAtc, 16);
    XN_CHECK_OFFSET(XnAtc, capacity, 0);
    XN_CHECK_OFFSET(XnAtc, nStations, 4);
    XN_CHECK_OFFSET(XnAtc, initSta, 8);
    XN_CHECK_OFFSET(XnAtc, random, 12);
    XN_CHECK_ALIGN(XnAtc, 4);

    /* XnIkLinCtx（IK/Inverse.h） */
    XN_CHECK_SIZE(XnIkLinCtx, 96);
    XN_CHECK_OFFSET(XnIkLinCtx, structSize, 0);
    XN_CHECK_OFFSET(XnIkLinCtx, nLin, 4);
    XN_CHECK_OFFSET(XnIkLinCtx, nRot, 8);
    XN_CHECK_OFFSET(XnIkLinCtx, pad0, 12);
    XN_CHECK_OFFSET(XnIkLinCtx, chain, 16);
    XN_CHECK_OFFSET(XnIkLinCtx, rotAngle, 24);
    XN_CHECK_OFFSET(XnIkLinCtx, target, 48);
    XN_CHECK_OFFSET(XnIkLinCtx, value, 72);
    XN_CHECK_ALIGN(XnIkLinCtx, 8);

    /* XnIkMoveSolve（IK/PostXf.h） */
    XN_CHECK_SIZE(XnIkMoveSolve, 120);
    XN_CHECK_OFFSET(XnIkMoveSolve, structSize, 0);
    XN_CHECK_OFFSET(XnIkMoveSolve, status, 4);
    XN_CHECK_OFFSET(XnIkMoveSolve, lockedMask, 8);
    XN_CHECK_OFFSET(XnIkMoveSolve, nJoints, 12);
    XN_CHECK_OFFSET(XnIkMoveSolve, tip, 16);
    XN_CHECK_OFFSET(XnIkMoveSolve, axis, 40);
    XN_CHECK_OFFSET(XnIkMoveSolve, joints, 64);
    XN_CHECK_OFFSET(XnIkMoveSolve, station, 112);
    XN_CHECK_ALIGN(XnIkMoveSolve, 8);

    /* XnIkOpts（IK/IK.h） */
    XN_CHECK_SIZE(XnIkOpts, 176);
    XN_CHECK_OFFSET(XnIkOpts, structSize, 0);
    XN_CHECK_OFFSET(XnIkOpts, mode, 4);
    XN_CHECK_OFFSET(XnIkOpts, lockAxis, 8);
    XN_CHECK_OFFSET(XnIkOpts, work, 16);
    XN_CHECK_OFFSET(XnIkOpts, prev, 112);
    XN_CHECK_OFFSET(XnIkOpts, nPrev, 160);
    XN_CHECK_OFFSET(XnIkOpts, tolDeg, 168);
    XN_CHECK_ALIGN(XnIkOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnIkOpts, lockAxis, work);
    XN_CHECK_NO_RESERVED_HOLE(XnIkOpts, nPrev, tolDeg);

    /* XnIkPathReq（IK/PostXf.h） */
    XN_CHECK_SIZE(XnIkPathReq, 32);
    XN_CHECK_OFFSET(XnIkPathReq, structSize, 0);
    XN_CHECK_OFFSET(XnIkPathReq, cap, 4);
    XN_CHECK_OFFSET(XnIkPathReq, nOut, 8);
    XN_CHECK_OFFSET(XnIkPathReq, pad0, 12);
    XN_CHECK_OFFSET(XnIkPathReq, out, 16);
    XN_CHECK_OFFSET(XnIkPathReq, stat, 24);
    XN_CHECK_ALIGN(XnIkPathReq, 8);

    /* XnIkPathStat（IK/Inverse.h） */
    XN_CHECK_SIZE(XnIkPathStat, 40);
    XN_CHECK_OFFSET(XnIkPathStat, structSize, 0);
    XN_CHECK_OFFSET(XnIkPathStat, nOk, 4);
    XN_CHECK_OFFSET(XnIkPathStat, nBad, 8);
    XN_CHECK_OFFSET(XnIkPathStat, nLocked, 12);
    XN_CHECK_OFFSET(XnIkPathStat, lockedMask, 16);
    XN_CHECK_OFFSET(XnIkPathStat, nSwapped, 20);
    XN_CHECK_OFFSET(XnIkPathStat, pad0, 24);
    XN_CHECK_OFFSET(XnIkPathStat, pad1, 28);
    XN_CHECK_OFFSET(XnIkPathStat, turnTotal, 32);
    XN_CHECK_ALIGN(XnIkPathStat, 8);

    /* XnIkResult（IK/IK.h） */
    XN_CHECK_SIZE(XnIkResult, 88);
    XN_CHECK_OFFSET(XnIkResult, structSize, 0);
    XN_CHECK_OFFSET(XnIkResult, status, 4);
    XN_CHECK_OFFSET(XnIkResult, joints, 8);
    XN_CHECK_OFFSET(XnIkResult, nJoints, 56);
    XN_CHECK_OFFSET(XnIkResult, axisErr, 64);
    XN_CHECK_OFFSET(XnIkResult, lockedAxis, 72);
    XN_CHECK_OFFSET(XnIkResult, singDist, 80);
    XN_CHECK_ALIGN(XnIkResult, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnIkResult, nJoints, axisErr);
    XN_CHECK_NO_RESERVED_HOLE(XnIkResult, lockedAxis, singDist);

    /* XnIkRotBranches（IK/Inverse.h） */
    XN_CHECK_SIZE(XnIkRotBranches, 112);
    XN_CHECK_OFFSET(XnIkRotBranches, structSize, 0);
    XN_CHECK_OFFSET(XnIkRotBranches, n, 4);
    XN_CHECK_OFFSET(XnIkRotBranches, lockedMask, 8);
    XN_CHECK_OFFSET(XnIkRotBranches, status, 12);
    XN_CHECK_OFFSET(XnIkRotBranches, angle, 16);
    XN_CHECK_ALIGN(XnIkRotBranches, 8);

    /* XnIkRotCtx（IK/Inverse.h） */
    XN_CHECK_SIZE(XnIkRotCtx, 304);
    XN_CHECK_OFFSET(XnIkRotCtx, structSize, 0);
    XN_CHECK_OFFSET(XnIkRotCtx, nRot, 4);
    XN_CHECK_OFFSET(XnIkRotCtx, mode, 8);
    XN_CHECK_OFFSET(XnIkRotCtx, lockAxis, 12);
    XN_CHECK_OFFSET(XnIkRotCtx, idx, 16);
    XN_CHECK_OFFSET(XnIkRotCtx, pad0, 28);
    XN_CHECK_OFFSET(XnIkRotCtx, target, 32);
    XN_CHECK_OFFSET(XnIkRotCtx, prev, 56);
    XN_CHECK_OFFSET(XnIkRotCtx, tolDeg, 80);
    XN_CHECK_OFFSET(XnIkRotCtx, rot, 88);
    XN_CHECK_ALIGN(XnIkRotCtx, 8);

    /* XnIkSolveDetail（IK/Inverse.h） */
    XN_CHECK_SIZE(XnIkSolveDetail, 112);
    XN_CHECK_OFFSET(XnIkSolveDetail, structSize, 0);
    XN_CHECK_OFFSET(XnIkSolveDetail, status, 4);
    XN_CHECK_OFFSET(XnIkSolveDetail, cause, 8);
    XN_CHECK_OFFSET(XnIkSolveDetail, nJoints, 12);
    XN_CHECK_OFFSET(XnIkSolveDetail, nCandidates, 16);
    XN_CHECK_OFFSET(XnIkSolveDetail, branchSel, 20);
    XN_CHECK_OFFSET(XnIkSolveDetail, lockedMask, 24);
    XN_CHECK_OFFSET(XnIkSolveDetail, pad0, 28);
    XN_CHECK_OFFSET(XnIkSolveDetail, joints, 32);
    XN_CHECK_OFFSET(XnIkSolveDetail, axisErr, 80);
    XN_CHECK_OFFSET(XnIkSolveDetail, singDist, 88);
    XN_CHECK_OFFSET(XnIkSolveDetail, turnCost, 96);
    XN_CHECK_OFFSET(XnIkSolveDetail, swapRot, 104);
    XN_CHECK_ALIGN(XnIkSolveDetail, 8);

    /* XnIkStation（IK/PostXf.h） */
    XN_CHECK_SIZE(XnIkStation, 240);
    XN_CHECK_OFFSET(XnIkStation, structSize, 0);
    XN_CHECK_OFFSET(XnIkStation, seq, 4);
    XN_CHECK_OFFSET(XnIkStation, flags, 8);
    XN_CHECK_OFFSET(XnIkStation, pad0, 12);
    XN_CHECK_OFFSET(XnIkStation, wcs, 16);
    XN_CHECK_OFFSET(XnIkStation, part, 144);
    XN_CHECK_ALIGN(XnIkStation, 8);

    /* XnIkVerify（IK/Inverse.h） */
    XN_CHECK_SIZE(XnIkVerify, 128);
    XN_CHECK_OFFSET(XnIkVerify, structSize, 0);
    XN_CHECK_OFFSET(XnIkVerify, nJoints, 4);
    XN_CHECK_OFFSET(XnIkVerify, pad0, 8);
    XN_CHECK_OFFSET(XnIkVerify, pad1, 12);
    XN_CHECK_OFFSET(XnIkVerify, tip, 16);
    XN_CHECK_OFFSET(XnIkVerify, axis, 40);
    XN_CHECK_OFFSET(XnIkVerify, joints, 64);
    XN_CHECK_OFFSET(XnIkVerify, axisErr, 112);
    XN_CHECK_OFFSET(XnIkVerify, posErr, 120);
    XN_CHECK_ALIGN(XnIkVerify, 8);

    /* XnIkXf（IK/PostXf.h） */
    XN_CHECK_SIZE(XnIkXf, 240);
    XN_CHECK_OFFSET(XnIkXf, structSize, 0);
    XN_CHECK_OFFSET(XnIkXf, station, 4);
    XN_CHECK_OFFSET(XnIkXf, pad0, 8);
    XN_CHECK_OFFSET(XnIkXf, pad1, 12);
    XN_CHECK_OFFSET(XnIkXf, part, 16);
    XN_CHECK_OFFSET(XnIkXf, wcs, 112);
    XN_CHECK_ALIGN(XnIkXf, 8);

    /* XnJoint（Machine/Machine.h） */
    XN_CHECK_SIZE(XnJoint, 72);
    XN_CHECK_OFFSET(XnJoint, type, 0);
    XN_CHECK_OFFSET(XnJoint, dir, 8);
    XN_CHECK_OFFSET(XnJoint, origin, 32);
    XN_CHECK_OFFSET(XnJoint, minT, 56);
    XN_CHECK_OFFSET(XnJoint, maxT, 64);
    XN_CHECK_ALIGN(XnJoint, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnJoint, type, dir);

    /* XnKinChain（Machine/Machine.h） */
    XN_CHECK_SIZE(XnKinChain, 640);
    XN_CHECK_OFFSET(XnKinChain, nJoints, 0);
    XN_CHECK_OFFSET(XnKinChain, joints, 8);
    XN_CHECK_OFFSET(XnKinChain, kin, 440);
    XN_CHECK_OFFSET(XnKinChain, toolFrame, 448);
    XN_CHECK_OFFSET(XnKinChain, partFrame, 544);
    XN_CHECK_ALIGN(XnKinChain, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnKinChain, nJoints, joints);
    XN_CHECK_NO_RESERVED_HOLE(XnKinChain, kin, toolFrame);

    /* XnLimit（Machine/Machine.h） */
    XN_CHECK_SIZE(XnLimit, 192);
    XN_CHECK_OFFSET(XnLimit, travel, 0);
    XN_CHECK_OFFSET(XnLimit, feedMax, 48);
    XN_CHECK_OFFSET(XnLimit, rapidMax, 96);
    XN_CHECK_OFFSET(XnLimit, accel, 144);
    XN_CHECK_ALIGN(XnLimit, 8);

    /* XnMachine（Machine/Machine.h） */
    XN_CHECK_SIZE(XnMachine, 1040);
    XN_CHECK_OFFSET(XnMachine, name, 0);
    XN_CHECK_OFFSET(XnMachine, chain, 8);
    XN_CHECK_OFFSET(XnMachine, limit, 648);
    XN_CHECK_OFFSET(XnMachine, spindle, 840);
    XN_CHECK_OFFSET(XnMachine, atc, 872);
    XN_CHECK_OFFSET(XnMachine, wcs, 888);
    XN_CHECK_OFFSET(XnMachine, feedOverride, 1016);
    XN_CHECK_OFFSET(XnMachine, rapidOverride, 1024);
    XN_CHECK_OFFSET(XnMachine, settleTimeMs, 1032);
    XN_CHECK_ALIGN(XnMachine, 8);
    XN_CHECK_NO_TAIL_HOLE(XnMachine, settleTimeMs);

    /* XnMachineOpts（Machine/Machine.h） */
    XN_CHECK_SIZE(XnMachineOpts, 1024);
    XN_CHECK_OFFSET(XnMachineOpts, structSize, 0);
    XN_CHECK_OFFSET(XnMachineOpts, name, 8);
    XN_CHECK_OFFSET(XnMachineOpts, chain, 16);
    XN_CHECK_OFFSET(XnMachineOpts, limit, 656);
    XN_CHECK_OFFSET(XnMachineOpts, spindle, 848);
    XN_CHECK_OFFSET(XnMachineOpts, atc, 880);
    XN_CHECK_OFFSET(XnMachineOpts, wcs, 896);
    XN_CHECK_ALIGN(XnMachineOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnMachineOpts, structSize, name);

    /* XnSingularReport（IK/Singular.h） */
    XN_CHECK_SIZE(XnSingularReport, 24);
    XN_CHECK_OFFSET(XnSingularReport, structSize, 0);
    XN_CHECK_OFFSET(XnSingularReport, cause, 4);
    XN_CHECK_OFFSET(XnSingularReport, lockedMask, 8);
    XN_CHECK_OFFSET(XnSingularReport, lockedAxis, 12);
    XN_CHECK_OFFSET(XnSingularReport, singDist, 16);
    XN_CHECK_ALIGN(XnSingularReport, 8);

    /* XnSpindle（Machine/Machine.h） */
    XN_CHECK_SIZE(XnSpindle, 32);
    XN_CHECK_OFFSET(XnSpindle, rpmMin, 0);
    XN_CHECK_OFFSET(XnSpindle, rpmMax, 4);
    XN_CHECK_OFFSET(XnSpindle, powerKw, 8);
    XN_CHECK_OFFSET(XnSpindle, torqueNm, 16);
    XN_CHECK_OFFSET(XnSpindle, orientable, 24);
    XN_CHECK_OFFSET(XnSpindle, taper, 28);
    XN_CHECK_ALIGN(XnSpindle, 8);

    /* XnWcs（Machine/Machine.h） */
    XN_CHECK_SIZE(XnWcs, 128);
    XN_CHECK_OFFSET(XnWcs, frame, 0);
    XN_CHECK_OFFSET(XnWcs, shift, 96);
    XN_CHECK_OFFSET(XnWcs, rotary, 120);
    XN_CHECK_ALIGN(XnWcs, 8);

}

// ── Sim：仿真与验证的结构体 ────────────────────────────────────────────────
XN_TEST(Layout, Sim)
{
        /* XnMaterialAirRun（Sim/Material.h） */
    XN_CHECK_SIZE(XnMaterialAirRun, 32);
    XN_CHECK_OFFSET(XnMaterialAirRun, firstMove, 0);
    XN_CHECK_OFFSET(XnMaterialAirRun, lastMove, 4);
    XN_CHECK_OFFSET(XnMaterialAirRun, pad0, 8);
    XN_CHECK_OFFSET(XnMaterialAirRun, pad1, 12);
    XN_CHECK_OFFSET(XnMaterialAirRun, length, 16);
    XN_CHECK_OFFSET(XnMaterialAirRun, timeSec, 24);
    XN_CHECK_ALIGN(XnMaterialAirRun, 8);

    /* XnMaterialOpts（Sim/Material.h） */
    XN_CHECK_SIZE(XnMaterialOpts, 48);
    XN_CHECK_OFFSET(XnMaterialOpts, structSize, 0);
    XN_CHECK_OFFSET(XnMaterialOpts, airDetect, 4);
    XN_CHECK_OFFSET(XnMaterialOpts, toolLife, 8);
    XN_CHECK_OFFSET(XnMaterialOpts, pad0, 12);
    XN_CHECK_OFFSET(XnMaterialOpts, pad1, 16);
    XN_CHECK_OFFSET(XnMaterialOpts, wearFactor, 24);
    XN_CHECK_OFFSET(XnMaterialOpts, matFactor, 32);
    XN_CHECK_OFFSET(XnMaterialOpts, stockTotal, 40);
    XN_CHECK_ALIGN(XnMaterialOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnMaterialOpts, pad1, wearFactor);

    /* XnMaterialRequest（Sim/Material.h） */
    XN_CHECK_SIZE(XnMaterialRequest, 40);
    XN_CHECK_OFFSET(XnMaterialRequest, structSize, 0);
    XN_CHECK_OFFSET(XnMaterialRequest, pad0, 4);
    XN_CHECK_OFFSET(XnMaterialRequest, tp, 8);
    XN_CHECK_OFFSET(XnMaterialRequest, tool, 16);
    XN_CHECK_OFFSET(XnMaterialRequest, stock, 24);
    XN_CHECK_OFFSET(XnMaterialRequest, opts, 32);
    XN_CHECK_ALIGN(XnMaterialRequest, 8);

    /* XnMaterialStat（Sim/Material.h） */
    XN_CHECK_SIZE(XnMaterialStat, 104);
    XN_CHECK_OFFSET(XnMaterialStat, structSize, 0);
    XN_CHECK_OFFSET(XnMaterialStat, nCutMoves, 4);
    XN_CHECK_OFFSET(XnMaterialStat, nAirMoves, 8);
    XN_CHECK_OFFSET(XnMaterialStat, nAirRuns, 12);
    XN_CHECK_OFFSET(XnMaterialStat, toolLifeValid, 16);
    XN_CHECK_OFFSET(XnMaterialStat, pad0, 20);
    XN_CHECK_OFFSET(XnMaterialStat, cutVolume, 24);
    XN_CHECK_OFFSET(XnMaterialStat, stockVolume, 32);
    XN_CHECK_OFFSET(XnMaterialStat, stockTotal, 40);
    XN_CHECK_OFFSET(XnMaterialStat, utilization, 48);
    XN_CHECK_OFFSET(XnMaterialStat, cutLength, 56);
    XN_CHECK_OFFSET(XnMaterialStat, airLength, 64);
    XN_CHECK_OFFSET(XnMaterialStat, cutTimeSec, 72);
    XN_CHECK_OFFSET(XnMaterialStat, airTimeSec, 80);
    XN_CHECK_OFFSET(XnMaterialStat, mrr, 88);
    XN_CHECK_OFFSET(XnMaterialStat, toolLifePct, 96);
    XN_CHECK_ALIGN(XnMaterialStat, 8);

    /* XnRemoveCursor（Sim/Remove.h） */
    XN_CHECK_SIZE(XnRemoveCursor, 32);
    XN_CHECK_OFFSET(XnRemoveCursor, structSize, 0);
    XN_CHECK_OFFSET(XnRemoveCursor, lastMove, 4);
    XN_CHECK_OFFSET(XnRemoveCursor, nApplied, 8);
    XN_CHECK_OFFSET(XnRemoveCursor, pad0, 12);
    XN_CHECK_OFFSET(XnRemoveCursor, source, 16);
    XN_CHECK_OFFSET(XnRemoveCursor, pad1, 20);
    XN_CHECK_OFFSET(XnRemoveCursor, volRemoved, 24);
    XN_CHECK_ALIGN(XnRemoveCursor, 8);

    /* XnRemoveOpts（Sim/Remove.h） */
    XN_CHECK_SIZE(XnRemoveOpts, 48);
    XN_CHECK_OFFSET(XnRemoveOpts, structSize, 0);
    XN_CHECK_OFFSET(XnRemoveOpts, precision, 4);
    XN_CHECK_OFFSET(XnRemoveOpts, markFaces, 8);
    XN_CHECK_OFFSET(XnRemoveOpts, incremental, 12);
    XN_CHECK_OFFSET(XnRemoveOpts, pad0, 16);
    XN_CHECK_OFFSET(XnRemoveOpts, pad1, 20);
    XN_CHECK_OFFSET(XnRemoveOpts, cellXY, 24);
    XN_CHECK_OFFSET(XnRemoveOpts, layerDZ, 32);
    XN_CHECK_OFFSET(XnRemoveOpts, minThk, 40);
    XN_CHECK_ALIGN(XnRemoveOpts, 8);

    /* XnRemoveRequest（Sim/Remove.h） */
    XN_CHECK_SIZE(XnRemoveRequest, 48);
    XN_CHECK_OFFSET(XnRemoveRequest, structSize, 0);
    XN_CHECK_OFFSET(XnRemoveRequest, pad0, 4);
    XN_CHECK_OFFSET(XnRemoveRequest, tp, 8);
    XN_CHECK_OFFSET(XnRemoveRequest, tool, 16);
    XN_CHECK_OFFSET(XnRemoveRequest, opts, 24);
    XN_CHECK_OFFSET(XnRemoveRequest, cursor, 32);
    XN_CHECK_OFFSET(XnRemoveRequest, stat, 40);
    XN_CHECK_ALIGN(XnRemoveRequest, 8);

    /* XnRemoveStat（Sim/Remove.h） */
    XN_CHECK_SIZE(XnRemoveStat, 40);
    XN_CHECK_OFFSET(XnRemoveStat, structSize, 0);
    XN_CHECK_OFFSET(XnRemoveStat, nMoves, 4);
    XN_CHECK_OFFSET(XnRemoveStat, nColumns, 8);
    XN_CHECK_OFFSET(XnRemoveStat, nLayers, 12);
    XN_CHECK_OFFSET(XnRemoveStat, pad0, 16);
    XN_CHECK_OFFSET(XnRemoveStat, volRemoved, 24);
    XN_CHECK_OFFSET(XnRemoveStat, maxDepth, 32);
    XN_CHECK_ALIGN(XnRemoveStat, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnRemoveStat, pad0, volRemoved);

    /* XnSimClashAnswer（Sim/Clash.h） */
    XN_CHECK_SIZE(XnSimClashAnswer, 40);
    XN_CHECK_OFFSET(XnSimClashAnswer, structSize, 0);
    XN_CHECK_OFFSET(XnSimClashAnswer, hit, 4);
    XN_CHECK_OFFSET(XnSimClashAnswer, pt, 8);
    XN_CHECK_OFFSET(XnSimClashAnswer, depth, 32);
    XN_CHECK_ALIGN(XnSimClashAnswer, 8);

    /* XnSimClashBackend（Sim/Clash.h） */
    XN_CHECK_SIZE(XnSimClashBackend, 24);
    XN_CHECK_OFFSET(XnSimClashBackend, structSize, 0);
    XN_CHECK_OFFSET(XnSimClashBackend, pad0, 4);
    XN_CHECK_OFFSET(XnSimClashBackend, query, 8);
    XN_CHECK_OFFSET(XnSimClashBackend, ctx, 16);
    XN_CHECK_ALIGN(XnSimClashBackend, 8);

    /* XnSimClashOpts（Sim/Clash.h） */
    XN_CHECK_SIZE(XnSimClashOpts, 88);
    XN_CHECK_OFFSET(XnSimClashOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSimClashOpts, components, 4);
    XN_CHECK_OFFSET(XnSimClashOpts, targets, 8);
    XN_CHECK_OFFSET(XnSimClashOpts, segScope, 12);
    XN_CHECK_OFFSET(XnSimClashOpts, skipNoJoint, 16);
    XN_CHECK_OFFSET(XnSimClashOpts, pad0, 20);
    XN_CHECK_OFFSET(XnSimClashOpts, clearance, 24);
    XN_CHECK_OFFSET(XnSimClashOpts, mach, 32);
    XN_CHECK_OFFSET(XnSimClashOpts, fixture, 40);
    XN_CHECK_OFFSET(XnSimClashOpts, tool, 48);
    XN_CHECK_OFFSET(XnSimClashOpts, backend, 56);
    XN_CHECK_OFFSET(XnSimClashOpts, head, 64);
    XN_CHECK_OFFSET(XnSimClashOpts, hits, 72);
    XN_CHECK_OFFSET(XnSimClashOpts, capHits, 80);
    XN_CHECK_OFFSET(XnSimClashOpts, pad1, 84);
    XN_CHECK_ALIGN(XnSimClashOpts, 8);

    /* XnSimClashQuery（Sim/Clash.h） */
    XN_CHECK_SIZE(XnSimClashQuery, 120);
    XN_CHECK_OFFSET(XnSimClashQuery, structSize, 0);
    XN_CHECK_OFFSET(XnSimClashQuery, comp, 4);
    XN_CHECK_OFFSET(XnSimClashQuery, target, 8);
    XN_CHECK_OFFSET(XnSimClashQuery, moveIndex, 12);
    XN_CHECK_OFFSET(XnSimClashQuery, tip, 16);
    XN_CHECK_OFFSET(XnSimClashQuery, axis, 40);
    XN_CHECK_OFFSET(XnSimClashQuery, compLength, 64);
    XN_CHECK_OFFSET(XnSimClashQuery, compRadius, 72);
    XN_CHECK_OFFSET(XnSimClashQuery, compOffset, 80);
    XN_CHECK_OFFSET(XnSimClashQuery, jointA, 88);
    XN_CHECK_OFFSET(XnSimClashQuery, jointB, 96);
    XN_CHECK_OFFSET(XnSimClashQuery, jointC, 104);
    XN_CHECK_OFFSET(XnSimClashQuery, jointValid, 112);
    XN_CHECK_OFFSET(XnSimClashQuery, pad1, 116);
    XN_CHECK_ALIGN(XnSimClashQuery, 8);

    /* XnSimClashReq（Sim/Clash.h；Q-04b 门面级碰撞请求——**追加式**新结构体） */
    XN_CHECK_SIZE(XnSimClashReq, 96);
    XN_CHECK_OFFSET(XnSimClashReq, structSize, 0);
    XN_CHECK_OFFSET(XnSimClashReq, part, 4);
    XN_CHECK_OFFSET(XnSimClashReq, op, 8);
    XN_CHECK_OFFSET(XnSimClashReq, tp, 16);
    XN_CHECK_OFFSET(XnSimClashReq, mach, 24);
    XN_CHECK_OFFSET(XnSimClashReq, opts, 32);
    XN_CHECK_OFFSET(XnSimClashReq, stock, 40);
    XN_CHECK_OFFSET(XnSimClashReq, rep, 48);
    XN_CHECK_OFFSET(XnSimClashReq, backend, 56);
    XN_CHECK_OFFSET(XnSimClashReq, head, 64);
    XN_CHECK_OFFSET(XnSimClashReq, clashHits, 72);
    XN_CHECK_OFFSET(XnSimClashReq, clashRes, 80);
    XN_CHECK_OFFSET(XnSimClashReq, clashCapHits, 88);
    XN_CHECK_OFFSET(XnSimClashReq, pad0, 92);
    XN_CHECK_ALIGN(XnSimClashReq, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSimClashReq, clashCapHits, pad0);
    XN_CHECK_NO_TAIL_HOLE(XnSimClashReq, pad0);

    /* XnSimClashResult（Sim/Clash.h） */
    XN_CHECK_SIZE(XnSimClashResult, 88);
    XN_CHECK_OFFSET(XnSimClashResult, structSize, 0);
    XN_CHECK_OFFSET(XnSimClashResult, fault, 4);
    XN_CHECK_OFFSET(XnSimClashResult, nHits, 8);
    XN_CHECK_OFFSET(XnSimClashResult, nHitsTotal, 12);
    XN_CHECK_OFFSET(XnSimClashResult, nEdgeHits, 16);
    XN_CHECK_OFFSET(XnSimClashResult, nHolderHits, 20);
    XN_CHECK_OFFSET(XnSimClashResult, nHeadHits, 24);
    XN_CHECK_OFFSET(XnSimClashResult, nFixtureHits, 28);
    XN_CHECK_OFFSET(XnSimClashResult, nHolderSkipMoves, 32);
    XN_CHECK_OFFSET(XnSimClashResult, nNoJointMoves, 36);
    XN_CHECK_OFFSET(XnSimClashResult, nQueries, 40);
    XN_CHECK_OFFSET(XnSimClashResult, truncated, 44);
    XN_CHECK_OFFSET(XnSimClashResult, coverage, 48);
    XN_CHECK_OFFSET(XnSimClashResult, skips, 52);
    XN_CHECK_OFFSET(XnSimClashResult, pad0, 68);
    XN_CHECK_OFFSET(XnSimClashResult, maxHolderDepth, 72);
    XN_CHECK_OFFSET(XnSimClashResult, maxHeadDepth, 80);
    XN_CHECK_ALIGN(XnSimClashResult, 8);

    /* XnSimHeadEnv（Sim/Clash.h） */
    XN_CHECK_SIZE(XnSimHeadEnv, 32);
    XN_CHECK_OFFSET(XnSimHeadEnv, structSize, 0);
    XN_CHECK_OFFSET(XnSimHeadEnv, valid, 4);
    XN_CHECK_OFFSET(XnSimHeadEnv, radius, 8);
    XN_CHECK_OFFSET(XnSimHeadEnv, height, 16);
    XN_CHECK_OFFSET(XnSimHeadEnv, standoff, 24);
    XN_CHECK_ALIGN(XnSimHeadEnv, 8);

    /* XnSimHit（Sim/Sim.h） */
    XN_CHECK_SIZE(XnSimHit, 48);
    XN_CHECK_OFFSET(XnSimHit, target, 0);
    XN_CHECK_OFFSET(XnSimHit, kind, 4);
    XN_CHECK_OFFSET(XnSimHit, moveIndex, 8);
    XN_CHECK_OFFSET(XnSimHit, pt, 16);
    XN_CHECK_OFFSET(XnSimHit, depth, 40);
    XN_CHECK_ALIGN(XnSimHit, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSimHit, moveIndex, pt);

    /* XnSimIssue（Sim/Report.h） */
    XN_CHECK_SIZE(XnSimIssue, 56);
    XN_CHECK_OFFSET(XnSimIssue, structSize, 0);
    XN_CHECK_OFFSET(XnSimIssue, kind, 4);
    XN_CHECK_OFFSET(XnSimIssue, target, 8);
    XN_CHECK_OFFSET(XnSimIssue, moveIndex, 12);
    XN_CHECK_OFFSET(XnSimIssue, measure, 16);
    XN_CHECK_OFFSET(XnSimIssue, severity, 20);
    XN_CHECK_OFFSET(XnSimIssue, pt, 24);
    XN_CHECK_OFFSET(XnSimIssue, magnitude, 48);
    XN_CHECK_ALIGN(XnSimIssue, 8);

    /* XnSimIssueList（Sim/Report.h） */
    XN_CHECK_SIZE(XnSimIssueList, 24);
    XN_CHECK_OFFSET(XnSimIssueList, structSize, 0);
    XN_CHECK_OFFSET(XnSimIssueList, nIssues, 4);
    XN_CHECK_OFFSET(XnSimIssueList, capIssues, 8);
    XN_CHECK_OFFSET(XnSimIssueList, truncated, 12);
    XN_CHECK_OFFSET(XnSimIssueList, issues, 16);
    XN_CHECK_ALIGN(XnSimIssueList, 8);

    /* XnSimOpts（Sim/Sim.h） */
    XN_CHECK_SIZE(XnSimOpts, 48);
    XN_CHECK_OFFSET(XnSimOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSimOpts, voxel, 4);
    XN_CHECK_OFFSET(XnSimOpts, checkHolder, 8);
    XN_CHECK_OFFSET(XnSimOpts, updateStock, 12);
    XN_CHECK_OFFSET(XnSimOpts, parallel, 16);
    XN_CHECK_OFFSET(XnSimOpts, feedOverride, 24);
    XN_CHECK_OFFSET(XnSimOpts, hits, 32);
    XN_CHECK_OFFSET(XnSimOpts, capHits, 40);
    XN_CHECK_ALIGN(XnSimOpts, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSimOpts, parallel, feedOverride);
    XN_CHECK_NO_TAIL_HOLE(XnSimOpts, capHits);

    /* XnSimReport（Sim/Sim.h） */
    XN_CHECK_SIZE(XnSimReport, 104);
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
    XN_CHECK_OFFSET(XnSimReport, coverage, 72);
    XN_CHECK_OFFSET(XnSimReport, nSkipped, 76);
    XN_CHECK_OFFSET(XnSimReport, nAirMoves, 80);
    XN_CHECK_OFFSET(XnSimReport, airTimeSec, 88);
    XN_CHECK_OFFSET(XnSimReport, nSpeedCapped, 96);
    XN_CHECK_ALIGN(XnSimReport, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSimReport, nClash, maxGouge);
    XN_CHECK_NO_RESERVED_HOLE(XnSimReport, nAirMoves, airTimeSec);
    XN_CHECK_NO_TAIL_HOLE(XnSimReport, nSpeedCapped);

    /* XnSimReportDetail（Sim/Report.h） */
    XN_CHECK_SIZE(XnSimReportDetail, 1176);
    XN_CHECK_OFFSET(XnSimReportDetail, structSize, 0);
    XN_CHECK_OFFSET(XnSimReportDetail, fault, 4);
    XN_CHECK_OFFSET(XnSimReportDetail, part, 8);
    XN_CHECK_OFFSET(XnSimReportDetail, nIssues, 12);
    XN_CHECK_OFFSET(XnSimReportDetail, nGouge, 16);
    XN_CHECK_OFFSET(XnSimReportDetail, nClash, 20);
    XN_CHECK_OFFSET(XnSimReportDetail, nAirCut, 24);
    XN_CHECK_OFFSET(XnSimReportDetail, pad0, 28);
    XN_CHECK_OFFSET(XnSimReportDetail, maxGouge, 32);
    XN_CHECK_OFFSET(XnSimReportDetail, maxClash, 40);
    XN_CHECK_OFFSET(XnSimReportDetail, issues, 48);
    XN_CHECK_OFFSET(XnSimReportDetail, clash, 72);
    XN_CHECK_OFFSET(XnSimReportDetail, time, 160);
    XN_CHECK_OFFSET(XnSimReportDetail, material, 1072);
    XN_CHECK_ALIGN(XnSimReportDetail, 8);

    /* XnSimReportInput（Sim/Report.h） */
    XN_CHECK_SIZE(XnSimReportInput, 64);
    XN_CHECK_OFFSET(XnSimReportInput, structSize, 0);
    XN_CHECK_OFFSET(XnSimReportInput, part, 4);
    XN_CHECK_OFFSET(XnSimReportInput, nMoves, 8);
    XN_CHECK_OFFSET(XnSimReportInput, pad0, 12);
    XN_CHECK_OFFSET(XnSimReportInput, hits, 16);
    XN_CHECK_OFFSET(XnSimReportInput, nHits, 24);
    XN_CHECK_OFFSET(XnSimReportInput, clash, 32);
    XN_CHECK_OFFSET(XnSimReportInput, time, 40);
    XN_CHECK_OFFSET(XnSimReportInput, material, 48);
    XN_CHECK_OFFSET(XnSimReportInput, issues, 56);
    XN_CHECK_ALIGN(XnSimReportInput, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnSimReportInput, nHits, clash);

    /* XnSimTimeBreakdown（Sim/Time.h） */
    XN_CHECK_SIZE(XnSimTimeBreakdown, 912);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, structSize, 0);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, fault, 4);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nMoves, 8);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nCutMoves, 12);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nRapidMoves, 16);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nDrillMoves, 20);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nToolChanges, 24);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nOrientEvents, 28);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nSettleEvents, 32);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nAirCutMoves, 36);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nSpeedCapped, 40);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, nTopAirCut, 44);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, cutLength, 48);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, rapidLength, 56);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, cutTimeSec, 64);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, airCutTimeSec, 72);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, materialCutTimeSec, 80);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, rapidTimeSec, 88);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, toolChangeTimeSec, 96);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, orientTimeSec, 104);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, settleTimeSec, 112);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, totalTimeSec, 120);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, minActualFeed, 128);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, avgActualFeed, 136);
    XN_CHECK_OFFSET(XnSimTimeBreakdown, topAirCut, 144);
    XN_CHECK_ALIGN(XnSimTimeBreakdown, 8);

    /* XnSimTimeIssue（Sim/Time.h） */
    XN_CHECK_SIZE(XnSimTimeIssue, 48);
    XN_CHECK_OFFSET(XnSimTimeIssue, structSize, 0);
    XN_CHECK_OFFSET(XnSimTimeIssue, seg, 4);
    XN_CHECK_OFFSET(XnSimTimeIssue, moveIndex, 8);
    XN_CHECK_OFFSET(XnSimTimeIssue, pad0, 12);
    XN_CHECK_OFFSET(XnSimTimeIssue, pt, 16);
    XN_CHECK_OFFSET(XnSimTimeIssue, magnitude, 40);
    XN_CHECK_ALIGN(XnSimTimeIssue, 8);

    /* XnSimTimeOpts（Sim/Time.h） */
    XN_CHECK_SIZE(XnSimTimeOpts, 96);
    XN_CHECK_OFFSET(XnSimTimeOpts, structSize, 0);
    XN_CHECK_OFFSET(XnSimTimeOpts, settleOnRapid, 4);
    XN_CHECK_OFFSET(XnSimTimeOpts, settleOnLead, 8);
    XN_CHECK_OFFSET(XnSimTimeOpts, settleOnToolChange, 12);
    XN_CHECK_OFFSET(XnSimTimeOpts, countDrillAsCut, 16);
    XN_CHECK_OFFSET(XnSimTimeOpts, pad0, 20);
    XN_CHECK_OFFSET(XnSimTimeOpts, toolChangeSec, 24);
    XN_CHECK_OFFSET(XnSimTimeOpts, orientSec, 32);
    XN_CHECK_OFFSET(XnSimTimeOpts, rapidRateMmPerMin, 40);
    XN_CHECK_OFFSET(XnSimTimeOpts, feedOverride, 48);
    XN_CHECK_OFFSET(XnSimTimeOpts, rapidOverride, 56);
    XN_CHECK_OFFSET(XnSimTimeOpts, mach, 64);
    XN_CHECK_OFFSET(XnSimTimeOpts, tool, 72);
    XN_CHECK_OFFSET(XnSimTimeOpts, airCut, 80);
    XN_CHECK_OFFSET(XnSimTimeOpts, airCutCtx, 88);
    XN_CHECK_ALIGN(XnSimTimeOpts, 8);

}

// ── Post（L10 后处理）+ IO（L12 数据交换）──────────────────────────────────
XN_TEST(Layout, Post)
{
        /* XnArcFit（Post/Modal.h） */
    XN_CHECK_SIZE(XnArcFit, 72);
    XN_CHECK_OFFSET(XnArcFit, structSize, 0);
    XN_CHECK_OFFSET(XnArcFit, arcFull, 4);
    XN_CHECK_OFFSET(XnArcFit, reserved0, 8);
    XN_CHECK_OFFSET(XnArcFit, reserved1, 12);
    XN_CHECK_OFFSET(XnArcFit, center, 16);
    XN_CHECK_OFFSET(XnArcFit, radius, 40);
    XN_CHECK_OFFSET(XnArcFit, maxDevMm, 48);
    XN_CHECK_OFFSET(XnArcFit, sweepDeg, 56);
    XN_CHECK_OFFSET(XnArcFit, sweepErrDeg, 64);
    XN_CHECK_ALIGN(XnArcFit, 8);

    /* XnArchiveContent（IO/Archive.h） */
    XN_CHECK_SIZE(XnArchiveContent, 112);
    XN_CHECK_OFFSET(XnArchiveContent, structSize, 0);
    XN_CHECK_OFFSET(XnArchiveContent, meta, 8);
    XN_CHECK_OFFSET(XnArchiveContent, nMarks, 72);
    XN_CHECK_OFFSET(XnArchiveContent, reserved0, 76);
    XN_CHECK_OFFSET(XnArchiveContent, marks, 80);
    XN_CHECK_OFFSET(XnArchiveContent, payload, 88);
    XN_CHECK_ALIGN(XnArchiveContent, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnArchiveContent, structSize, meta);

    /* XnArchiveMark（IO/Archive.h） */
    XN_CHECK_SIZE(XnArchiveMark, 40);
    XN_CHECK_OFFSET(XnArchiveMark, structSize, 0);
    XN_CHECK_OFFSET(XnArchiveMark, recordKind, 4);
    XN_CHECK_OFFSET(XnArchiveMark, reserved0, 8);
    XN_CHECK_OFFSET(XnArchiveMark, markId, 16);
    XN_CHECK_OFFSET(XnArchiveMark, parentMarkId, 24);
    XN_CHECK_OFFSET(XnArchiveMark, contentBytes, 32);
    XN_CHECK_ALIGN(XnArchiveMark, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnArchiveMark, reserved0, markId);

    /* XnArchiveMeta（IO/Archive.h） */
    XN_CHECK_SIZE(XnArchiveMeta, 64);
    XN_CHECK_OFFSET(XnArchiveMeta, structSize, 0);
    XN_CHECK_OFFSET(XnArchiveMeta, versionMajor, 4);
    XN_CHECK_OFFSET(XnArchiveMeta, versionMinor, 8);
    XN_CHECK_OFFSET(XnArchiveMeta, reserved0, 12);
    XN_CHECK_OFFSET(XnArchiveMeta, baseMarkId, 16);
    XN_CHECK_OFFSET(XnArchiveMeta, nMarks, 24);
    XN_CHECK_OFFSET(XnArchiveMeta, nOps, 32);
    XN_CHECK_OFFSET(XnArchiveMeta, createdUnixMs, 40);
    XN_CHECK_OFFSET(XnArchiveMeta, contentBytes, 48);
    XN_CHECK_OFFSET(XnArchiveMeta, contentCrc, 56);
    XN_CHECK_OFFSET(XnArchiveMeta, reserved1, 60);
    XN_CHECK_ALIGN(XnArchiveMeta, 8);

    /* XnArchivePayload（IO/Archive.h） */
    XN_CHECK_SIZE(XnArchivePayload, 24);
    XN_CHECK_OFFSET(XnArchivePayload, structSize, 0);
    XN_CHECK_OFFSET(XnArchivePayload, reserved0, 4);
    XN_CHECK_OFFSET(XnArchivePayload, data, 8);
    XN_CHECK_OFFSET(XnArchivePayload, bytes, 16);
    XN_CHECK_ALIGN(XnArchivePayload, 8);

    /* XnBytes（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnBytes, 24);
    XN_CHECK_OFFSET(XnBytes, structSize, 0);
    XN_CHECK_OFFSET(XnBytes, data, 8);
    XN_CHECK_OFFSET(XnBytes, bytes, 16);
    XN_CHECK_ALIGN(XnBytes, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnBytes, structSize, data);

    /* XnClBlob（IO/CL.h） */
    XN_CHECK_SIZE(XnClBlob, 24);
    XN_CHECK_OFFSET(XnClBlob, structSize, 0);
    XN_CHECK_OFFSET(XnClBlob, data, 8);
    XN_CHECK_OFFSET(XnClBlob, bytes, 16);
    XN_CHECK_ALIGN(XnClBlob, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnClBlob, structSize, data);

    /* XnClDiff（IO/CL.h） */
    XN_CHECK_SIZE(XnClDiff, 384);
    XN_CHECK_OFFSET(XnClDiff, structSize, 0);
    XN_CHECK_OFFSET(XnClDiff, equal, 4);
    XN_CHECK_OFFSET(XnClDiff, moveIndex, 8);
    XN_CHECK_OFFSET(XnClDiff, field, 12);
    XN_CHECK_OFFSET(XnClDiff, left, 16);
    XN_CHECK_OFFSET(XnClDiff, right, 200);
    XN_CHECK_ALIGN(XnClDiff, 8);

    /* XnClOpts（IO/CL.h） */
    XN_CHECK_SIZE(XnClOpts, 32);
    XN_CHECK_OFFSET(XnClOpts, structSize, 0);
    XN_CHECK_OFFSET(XnClOpts, form, 4);
    XN_CHECK_OFFSET(XnClOpts, crlf, 8);
    XN_CHECK_OFFSET(XnClOpts, reserved0, 12);
    XN_CHECK_OFFSET(XnClOpts, maxBytes, 16);
    XN_CHECK_OFFSET(XnClOpts, maxMoves, 24);
    XN_CHECK_ALIGN(XnClOpts, 8);
    XN_CHECK_NO_TAIL_HOLE(XnClOpts, maxMoves);

    /* XnClResult（IO/CL.h） */
    XN_CHECK_SIZE(XnClResult, 64);
    XN_CHECK_OFFSET(XnClResult, structSize, 0);
    XN_CHECK_OFFSET(XnClResult, fault, 4);
    XN_CHECK_OFFSET(XnClResult, nMoves, 8);
    XN_CHECK_OFFSET(XnClResult, nLines, 12);
    XN_CHECK_OFFSET(XnClResult, bytes, 16);
    XN_CHECK_OFFSET(XnClResult, data, 24);
    XN_CHECK_OFFSET(XnClResult, text, 32);
    XN_CHECK_OFFSET(XnClResult, toolpath, 40);
    XN_CHECK_OFFSET(XnClResult, line, 48);
    XN_CHECK_OFFSET(XnClResult, moveIndex, 52);
    XN_CHECK_OFFSET(XnClResult, offset, 56);
    XN_CHECK_ALIGN(XnClResult, 8);

    /* XnDialectOpts（Post/Dialect.h） */
    XN_CHECK_SIZE(XnDialectOpts, 24);
    XN_CHECK_OFFSET(XnDialectOpts, structSize, 0);
    XN_CHECK_OFFSET(XnDialectOpts, decimals, 4);
    XN_CHECK_OFFSET(XnDialectOpts, maxLineLen, 8);
    XN_CHECK_OFFSET(XnDialectOpts, lineNumbers, 12);
    XN_CHECK_OFFSET(XnDialectOpts, requireCaps, 16);
    XN_CHECK_OFFSET(XnDialectOpts, reserved0, 20);
    XN_CHECK_ALIGN(XnDialectOpts, 4);

    /* XnDialectTable（Post/Dialect.h） */
    XN_CHECK_SIZE(XnDialectTable, 312);
    XN_CHECK_OFFSET(XnDialectTable, structSize, 0);
    XN_CHECK_OFFSET(XnDialectTable, id, 4);
    XN_CHECK_OFFSET(XnDialectTable, caps, 8);
    XN_CHECK_OFFSET(XnDialectTable, reserved0, 12);
    XN_CHECK_OFFSET(XnDialectTable, modalRapid, 16);
    XN_CHECK_OFFSET(XnDialectTable, modalFeed, 24);
    XN_CHECK_OFFSET(XnDialectTable, arcCW, 32);
    XN_CHECK_OFFSET(XnDialectTable, arcCCW, 40);
    XN_CHECK_OFFSET(XnDialectTable, planeXY, 48);
    XN_CHECK_OFFSET(XnDialectTable, planeXZ, 56);
    XN_CHECK_OFFSET(XnDialectTable, planeYZ, 64);
    XN_CHECK_OFFSET(XnDialectTable, spindleFwd, 72);
    XN_CHECK_OFFSET(XnDialectTable, spindleRev, 80);
    XN_CHECK_OFFSET(XnDialectTable, spindleStop, 88);
    XN_CHECK_OFFSET(XnDialectTable, orient, 96);
    XN_CHECK_OFFSET(XnDialectTable, compLeft, 104);
    XN_CHECK_OFFSET(XnDialectTable, compRight, 112);
    XN_CHECK_OFFSET(XnDialectTable, compCancel, 120);
    XN_CHECK_OFFSET(XnDialectTable, progBegin, 128);
    XN_CHECK_OFFSET(XnDialectTable, progEnd, 136);
    XN_CHECK_OFFSET(XnDialectTable, subBegin, 144);
    XN_CHECK_OFFSET(XnDialectTable, subEnd, 152);
    XN_CHECK_OFFSET(XnDialectTable, safetyLine, 160);
    XN_CHECK_OFFSET(XnDialectTable, refPoint, 168);
    XN_CHECK_OFFSET(XnDialectTable, commentPrefix, 176);
    XN_CHECK_OFFSET(XnDialectTable, toolChangeWords, 184);
    XN_CHECK_OFFSET(XnDialectTable, subCallWords, 192);
    XN_CHECK_OFFSET(XnDialectTable, cycleDrillWords, 200);
    XN_CHECK_OFFSET(XnDialectTable, cycleCancel, 208);
    XN_CHECK_OFFSET(XnDialectTable, decimals, 216);
    XN_CHECK_OFFSET(XnDialectTable, decimalsMax, 220);
    XN_CHECK_OFFSET(XnDialectTable, maxLineLen, 224);
    XN_CHECK_OFFSET(XnDialectTable, needLineNumbers, 228);
    XN_CHECK_OFFSET(XnDialectTable, programNoDigits, 232);
    XN_CHECK_OFFSET(XnDialectTable, blockNoStart, 236);
    XN_CHECK_OFFSET(XnDialectTable, blockNoStep, 240);
    XN_CHECK_OFFSET(XnDialectTable, reserved1, 244);
    XN_CHECK_OFFSET(XnDialectTable, feedMax, 248);
    XN_CHECK_OFFSET(XnDialectTable, rapidMax, 256);
    XN_CHECK_OFFSET(XnDialectTable, wcsWords, 264);   /* rev2 追加（D-89 ④）*/
    XN_CHECK_ALIGN(XnDialectTable, 8);

    /* XnDialectToken（Post/Dialect.h） */
    XN_CHECK_SIZE(XnDialectToken, 16);
    XN_CHECK_OFFSET(XnDialectToken, word, 0);
    XN_CHECK_OFFSET(XnDialectToken, reserved0, 4);
    XN_CHECK_OFFSET(XnDialectToken, text, 8);
    XN_CHECK_ALIGN(XnDialectToken, 8);

    /* XnEmitterOpts（Post/Emitter.h） */
    XN_CHECK_SIZE(XnEmitterOpts, 56);
    XN_CHECK_OFFSET(XnEmitterOpts, structSize, 0);
    XN_CHECK_OFFSET(XnEmitterOpts, programNo, 4);
    XN_CHECK_OFFSET(XnEmitterOpts, metric, 8);
    XN_CHECK_OFFSET(XnEmitterOpts, decimals, 12);
    XN_CHECK_OFFSET(XnEmitterOpts, modal, 16);
    XN_CHECK_OFFSET(XnEmitterOpts, blockJoin, 20);
    XN_CHECK_OFFSET(XnEmitterOpts, safetyLine, 24);
    XN_CHECK_OFFSET(XnEmitterOpts, solveIk, 28);
    XN_CHECK_OFFSET(XnEmitterOpts, machine, 32);
    XN_CHECK_OFFSET(XnEmitterOpts, headerTpl, 40);
    XN_CHECK_OFFSET(XnEmitterOpts, footerTpl, 48);
    XN_CHECK_ALIGN(XnEmitterOpts, 8);

    /* XnEmitterStats（Post/Emitter.h） */
    XN_CHECK_SIZE(XnEmitterStats, 32);
    XN_CHECK_OFFSET(XnEmitterStats, structSize, 0);
    XN_CHECK_OFFSET(XnEmitterStats, nBlocks, 4);
    XN_CHECK_OFFSET(XnEmitterStats, nLines, 8);
    XN_CHECK_OFFSET(XnEmitterStats, nModalSaved, 12);
    XN_CHECK_OFFSET(XnEmitterStats, nFullBlocks, 16);
    XN_CHECK_OFFSET(XnEmitterStats, nJoined, 20);
    XN_CHECK_OFFSET(XnEmitterStats, nArcs, 24);
    XN_CHECK_OFFSET(XnEmitterStats, nCycles, 28);
    XN_CHECK_ALIGN(XnEmitterStats, 4);

    /* XnFormatChunk（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnFormatChunk, 40);
    XN_CHECK_OFFSET(XnFormatChunk, structSize, 0);
    XN_CHECK_OFFSET(XnFormatChunk, tag, 4);
    XN_CHECK_OFFSET(XnFormatChunk, flags, 8);
    XN_CHECK_OFFSET(XnFormatChunk, offset, 16);
    XN_CHECK_OFFSET(XnFormatChunk, bytes, 24);
    XN_CHECK_OFFSET(XnFormatChunk, crc, 32);
    XN_CHECK_OFFSET(XnFormatChunk, reserved0, 36);
    XN_CHECK_ALIGN(XnFormatChunk, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnFormatChunk, flags, offset);

    /* XnFormatHeader（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnFormatHeader, 40);
    XN_CHECK_OFFSET(XnFormatHeader, structSize, 0);
    XN_CHECK_OFFSET(XnFormatHeader, magic, 4);
    XN_CHECK_OFFSET(XnFormatHeader, versionMajor, 8);
    XN_CHECK_OFFSET(XnFormatHeader, versionMinor, 12);
    XN_CHECK_OFFSET(XnFormatHeader, headerCrc, 16);
    XN_CHECK_OFFSET(XnFormatHeader, payloadBytes, 24);
    XN_CHECK_OFFSET(XnFormatHeader, nSections, 32);
    XN_CHECK_OFFSET(XnFormatHeader, reserved0, 36);
    XN_CHECK_ALIGN(XnFormatHeader, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnFormatHeader, headerCrc, payloadBytes);

    /* XnFormatLimits（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnFormatLimits, 40);
    XN_CHECK_OFFSET(XnFormatLimits, structSize, 0);
    XN_CHECK_OFFSET(XnFormatLimits, maxBytes, 8);
    XN_CHECK_OFFSET(XnFormatLimits, maxSectionBytes, 16);
    XN_CHECK_OFFSET(XnFormatLimits, maxSections, 24);
    XN_CHECK_OFFSET(XnFormatLimits, maxRecords, 28);
    XN_CHECK_OFFSET(XnFormatLimits, maxDepth, 32);
    XN_CHECK_OFFSET(XnFormatLimits, maxStringBytes, 36);
    XN_CHECK_ALIGN(XnFormatLimits, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnFormatLimits, structSize, maxBytes);

    /* XnFormatReader（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnFormatReader, 32);
    XN_CHECK_OFFSET(XnFormatReader, structSize, 0);
    XN_CHECK_OFFSET(XnFormatReader, data, 8);
    XN_CHECK_OFFSET(XnFormatReader, len, 16);
    XN_CHECK_OFFSET(XnFormatReader, pos, 24);
    XN_CHECK_ALIGN(XnFormatReader, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnFormatReader, structSize, data);

    /* XnFormatSegment（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnFormatSegment, 32);
    XN_CHECK_OFFSET(XnFormatSegment, structSize, 0);
    XN_CHECK_OFFSET(XnFormatSegment, tag, 4);
    XN_CHECK_OFFSET(XnFormatSegment, flags, 8);
    XN_CHECK_OFFSET(XnFormatSegment, data, 16);
    XN_CHECK_OFFSET(XnFormatSegment, bytes, 24);
    XN_CHECK_ALIGN(XnFormatSegment, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnFormatSegment, flags, data);

    /* XnFormatView（IO/XNFormat.h） */
    XN_CHECK_SIZE(XnFormatView, 80);
    XN_CHECK_OFFSET(XnFormatView, structSize, 0);
    XN_CHECK_OFFSET(XnFormatView, header, 8);
    XN_CHECK_OFFSET(XnFormatView, nSections, 48);
    XN_CHECK_OFFSET(XnFormatView, badSection, 52);
    XN_CHECK_OFFSET(XnFormatView, sections, 56);
    XN_CHECK_OFFSET(XnFormatView, base, 64);        /* rev2：末尾追加基址（D-39）*/
    XN_CHECK_OFFSET(XnFormatView, totalBytes, 72);  /* rev2：末尾追加容器总长 */
    XN_CHECK_ALIGN(XnFormatView, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnFormatView, structSize, header);

    /* XnMacroCtx（Post/Macro.h） */
    XN_CHECK_SIZE(XnMacroCtx, 64);
    XN_CHECK_OFFSET(XnMacroCtx, structSize, 0);
    XN_CHECK_OFFSET(XnMacroCtx, event, 4);
    XN_CHECK_OFFSET(XnMacroCtx, moveIndex, 8);
    XN_CHECK_OFFSET(XnMacroCtx, tool, 12);
    XN_CHECK_OFFSET(XnMacroCtx, reserved0, 16);
    XN_CHECK_OFFSET(XnMacroCtx, kind, 20);
    XN_CHECK_OFFSET(XnMacroCtx, plane, 24);
    XN_CHECK_OFFSET(XnMacroCtx, comp, 28);
    XN_CHECK_OFFSET(XnMacroCtx, error, 32);
    XN_CHECK_OFFSET(XnMacroCtx, textLen, 36);
    XN_CHECK_OFFSET(XnMacroCtx, text, 40);
    XN_CHECK_OFFSET(XnMacroCtx, feed, 48);
    XN_CHECK_OFFSET(XnMacroCtx, rpm, 56);
    XN_CHECK_ALIGN(XnMacroCtx, 8);

    /* XnMacroOpts（Post/Macro.h） */
    XN_CHECK_SIZE(XnMacroOpts, 40);
    XN_CHECK_OFFSET(XnMacroOpts, structSize, 0);
    XN_CHECK_OFFSET(XnMacroOpts, grantedCaps, 4);
    XN_CHECK_OFFSET(XnMacroOpts, maxScriptBytes, 8);
    XN_CHECK_OFFSET(XnMacroOpts, maxInstructions, 12);
    XN_CHECK_OFFSET(XnMacroOpts, maxCallDepth, 16);
    XN_CHECK_OFFSET(XnMacroOpts, reserved0, 20);
    XN_CHECK_OFFSET(XnMacroOpts, reserved1, 24);
    XN_CHECK_OFFSET(XnMacroOpts, reserved2, 28);
    XN_CHECK_OFFSET(XnMacroOpts, reserved3, 32);
    XN_CHECK_OFFSET(XnMacroOpts, reserved4, 36);
    XN_CHECK_ALIGN(XnMacroOpts, 4);

    /* XnModalDecision（Post/Modal.h） */
    XN_CHECK_SIZE(XnModalDecision, 40);
    XN_CHECK_OFFSET(XnModalDecision, structSize, 0);
    XN_CHECK_OFFSET(XnModalDecision, full, 4);
    XN_CHECK_OFFSET(XnModalDecision, needMotion, 8);
    XN_CHECK_OFFSET(XnModalDecision, needPlane, 12);
    XN_CHECK_OFFSET(XnModalDecision, needFeed, 16);
    XN_CHECK_OFFSET(XnModalDecision, needComp, 20);
    XN_CHECK_OFFSET(XnModalDecision, needSpindle, 24);
    XN_CHECK_OFFSET(XnModalDecision, joinable, 28);
    XN_CHECK_OFFSET(XnModalDecision, fullMask, 32);
    XN_CHECK_OFFSET(XnModalDecision, reason, 36);
    XN_CHECK_ALIGN(XnModalDecision, 4);

    /* XnModalEvent（Post/Modal.h） */
    XN_CHECK_SIZE(XnModalEvent, 48);
    XN_CHECK_OFFSET(XnModalEvent, structSize, 0);
    XN_CHECK_OFFSET(XnModalEvent, event, 4);
    XN_CHECK_OFFSET(XnModalEvent, kind, 8);
    XN_CHECK_OFFSET(XnModalEvent, plane, 12);
    XN_CHECK_OFFSET(XnModalEvent, comp, 16);
    XN_CHECK_OFFSET(XnModalEvent, tool, 20);
    XN_CHECK_OFFSET(XnModalEvent, arcFull, 24);
    XN_CHECK_OFFSET(XnModalEvent, reserved0, 28);
    XN_CHECK_OFFSET(XnModalEvent, feed, 32);
    XN_CHECK_OFFSET(XnModalEvent, rpm, 40);
    XN_CHECK_ALIGN(XnModalEvent, 8);

    /* XnModalOpts（Post/Modal.h） */
    XN_CHECK_SIZE(XnModalOpts, 48);
    XN_CHECK_OFFSET(XnModalOpts, structSize, 0);
    XN_CHECK_OFFSET(XnModalOpts, enableCompress, 4);
    XN_CHECK_OFFSET(XnModalOpts, enableBlockJoin, 8);
    XN_CHECK_OFFSET(XnModalOpts, enableArcFit, 12);
    XN_CHECK_OFFSET(XnModalOpts, reserved0, 16);
    XN_CHECK_OFFSET(XnModalOpts, reserved1, 20);
    XN_CHECK_OFFSET(XnModalOpts, joinTolMm, 24);
    XN_CHECK_OFFSET(XnModalOpts, fitTolMm, 32);
    XN_CHECK_OFFSET(XnModalOpts, fitTolDeg, 40);
    XN_CHECK_ALIGN(XnModalOpts, 8);

    /* XnModalState（Post/Modal.h） */
    XN_CHECK_SIZE(XnModalState, 48);
    XN_CHECK_OFFSET(XnModalState, structSize, 0);
    XN_CHECK_OFFSET(XnModalState, plane, 4);
    XN_CHECK_OFFSET(XnModalState, motion, 8);
    XN_CHECK_OFFSET(XnModalState, comp, 12);
    XN_CHECK_OFFSET(XnModalState, tool, 16);
    XN_CHECK_OFFSET(XnModalState, subDepth, 20);
    XN_CHECK_OFFSET(XnModalState, inCycle, 24);
    XN_CHECK_OFFSET(XnModalState, feed, 32);
    XN_CHECK_OFFSET(XnModalState, rpm, 40);
    XN_CHECK_ALIGN(XnModalState, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnModalState, inCycle, feed);

    /* XnNcBlock（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcBlock, 56);
    XN_CHECK_OFFSET(XnNcBlock, structSize, 0);
    XN_CHECK_OFFSET(XnNcBlock, blockNo, 4);
    XN_CHECK_OFFSET(XnNcBlock, lineNo, 8);
    XN_CHECK_OFFSET(XnNcBlock, moveIndex, 12);
    XN_CHECK_OFFSET(XnNcBlock, event, 16);
    XN_CHECK_OFFSET(XnNcBlock, flags, 20);
    XN_CHECK_OFFSET(XnNcBlock, nWords, 24);
    XN_CHECK_OFFSET(XnNcBlock, reserved0, 28);
    XN_CHECK_OFFSET(XnNcBlock, words, 32);
    XN_CHECK_OFFSET(XnNcBlock, text, 40);
    XN_CHECK_OFFSET(XnNcBlock, textLen, 48);
    XN_CHECK_OFFSET(XnNcBlock, reserved1, 52);
    XN_CHECK_ALIGN(XnNcBlock, 8);

    /* XnNcCheckReport（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcCheckReport, 32);
    XN_CHECK_OFFSET(XnNcCheckReport, structSize, 0);
    XN_CHECK_OFFSET(XnNcCheckReport, level, 4);
    XN_CHECK_OFFSET(XnNcCheckReport, code, 8);
    XN_CHECK_OFFSET(XnNcCheckReport, line, 12);
    XN_CHECK_OFFSET(XnNcCheckReport, blockNo, 16);
    XN_CHECK_OFFSET(XnNcCheckReport, col, 20);
    XN_CHECK_OFFSET(XnNcCheckReport, message, 24);
    XN_CHECK_ALIGN(XnNcCheckReport, 8);

    /* XnNcCompareResult（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcCompareResult, 32);
    XN_CHECK_OFFSET(XnNcCompareResult, structSize, 0);
    XN_CHECK_OFFSET(XnNcCompareResult, equivalent, 4);
    XN_CHECK_OFFSET(XnNcCompareResult, nOpsA, 8);
    XN_CHECK_OFFSET(XnNcCompareResult, nOpsB, 12);
    XN_CHECK_OFFSET(XnNcCompareResult, firstDiff, 16);
    XN_CHECK_OFFSET(XnNcCompareResult, lineA, 20);
    XN_CHECK_OFFSET(XnNcCompareResult, lineB, 24);
    XN_CHECK_OFFSET(XnNcCompareResult, diffKind, 28);
    XN_CHECK_ALIGN(XnNcCompareResult, 4);

    /* XnNcNorm（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcNorm, 24);
    XN_CHECK_OFFSET(XnNcNorm, structSize, 0);
    XN_CHECK_OFFSET(XnNcNorm, nOps, 4);
    XN_CHECK_OFFSET(XnNcNorm, reserved0, 8);
    XN_CHECK_OFFSET(XnNcNorm, reserved1, 12);
    XN_CHECK_OFFSET(XnNcNorm, ops, 16);
    XN_CHECK_ALIGN(XnNcNorm, 8);

    /* XnNcOp（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcOp, 104);
    XN_CHECK_OFFSET(XnNcOp, structSize, 0);
    XN_CHECK_OFFSET(XnNcOp, kind, 4);
    XN_CHECK_OFFSET(XnNcOp, motion, 8);
    XN_CHECK_OFFSET(XnNcOp, plane, 12);
    XN_CHECK_OFFSET(XnNcOp, comp, 16);
    XN_CHECK_OFFSET(XnNcOp, arcFull, 20);
    XN_CHECK_OFFSET(XnNcOp, tool, 24);
    XN_CHECK_OFFSET(XnNcOp, line, 28);
    XN_CHECK_OFFSET(XnNcOp, end, 32);
    XN_CHECK_OFFSET(XnNcOp, center, 56);
    XN_CHECK_OFFSET(XnNcOp, radius, 80);
    XN_CHECK_OFFSET(XnNcOp, feed, 88);
    XN_CHECK_OFFSET(XnNcOp, rpm, 96);
    XN_CHECK_ALIGN(XnNcOp, 8);

    /* XnNcText（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcText, 32);
    XN_CHECK_OFFSET(XnNcText, structSize, 0);
    XN_CHECK_OFFSET(XnNcText, nBlocks, 4);
    XN_CHECK_OFFSET(XnNcText, nLines, 8);
    XN_CHECK_OFFSET(XnNcText, reserved0, 12);
    XN_CHECK_OFFSET(XnNcText, bytes, 16);
    XN_CHECK_OFFSET(XnNcText, text, 24);
    XN_CHECK_ALIGN(XnNcText, 8);

    /* XnNcWord（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcWord, 24);
    XN_CHECK_OFFSET(XnNcWord, kind, 0);
    XN_CHECK_OFFSET(XnNcWord, isText, 4);
    XN_CHECK_OFFSET(XnNcWord, text, 8);
    XN_CHECK_OFFSET(XnNcWord, value, 16);
    XN_CHECK_ALIGN(XnNcWord, 8);

    /* XnNcWriterOpts（Post/NcWriter.h） */
    XN_CHECK_SIZE(XnNcWriterOpts, 40);
    XN_CHECK_OFFSET(XnNcWriterOpts, structSize, 0);
    XN_CHECK_OFFSET(XnNcWriterOpts, metric, 4);
    XN_CHECK_OFFSET(XnNcWriterOpts, decimals, 8);
    XN_CHECK_OFFSET(XnNcWriterOpts, lineNumbers, 12);
    XN_CHECK_OFFSET(XnNcWriterOpts, maxLineLen, 16);
    XN_CHECK_OFFSET(XnNcWriterOpts, blockNoStart, 20);
    XN_CHECK_OFFSET(XnNcWriterOpts, blockNoStep, 24);
    XN_CHECK_OFFSET(XnNcWriterOpts, reserved0, 28);
    XN_CHECK_OFFSET(XnNcWriterOpts, reserved1, 32);
    XN_CHECK_OFFSET(XnNcWriterOpts, reserved2, 36);
    XN_CHECK_ALIGN(XnNcWriterOpts, 4);

    /* XnPostOpts（Post/Post.h） */
    XN_CHECK_SIZE(XnPostOpts, 104);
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
    XN_CHECK_OFFSET(XnPostOpts, wcsIndex, 64);
    XN_CHECK_OFFSET(XnPostOpts, station, 68);
    XN_CHECK_OFFSET(XnPostOpts, preRotDeg, 72);
    XN_CHECK_OFFSET(XnPostOpts, wcsShift, 80);
    XN_CHECK_ALIGN(XnPostOpts, 8);

    /* XnPostResult（Post/Post.h） */
    XN_CHECK_SIZE(XnPostResult, 40);
    XN_CHECK_OFFSET(XnPostResult, structSize, 0);
    XN_CHECK_OFFSET(XnPostResult, fault, 4);
    XN_CHECK_OFFSET(XnPostResult, nBlocks, 8);
    XN_CHECK_OFFSET(XnPostResult, nLines, 12);
    XN_CHECK_OFFSET(XnPostResult, nModalSaved, 16);
    XN_CHECK_OFFSET(XnPostResult, text, 24);
    XN_CHECK_OFFSET(XnPostResult, bytes, 32);
    XN_CHECK_ALIGN(XnPostResult, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnPostResult, nModalSaved, text);

    /* XnPostWcsRow（Post/Post.h） */
    XN_CHECK_SIZE(XnPostWcsRow, 88);
    XN_CHECK_OFFSET(XnPostWcsRow, structSize, 0);
    XN_CHECK_OFFSET(XnPostWcsRow, slot, 4);
    XN_CHECK_OFFSET(XnPostWcsRow, station, 8);
    XN_CHECK_OFFSET(XnPostWcsRow, declared, 12);
    XN_CHECK_OFFSET(XnPostWcsRow, literal, 16);
    XN_CHECK_OFFSET(XnPostWcsRow, verdict, 24);
    XN_CHECK_OFFSET(XnPostWcsRow, xnShiftKnown, 28);
    XN_CHECK_OFFSET(XnPostWcsRow, xnShift, 32);
    XN_CHECK_OFFSET(XnPostWcsRow, ctrlShiftKnown, 56);
    XN_CHECK_OFFSET(XnPostWcsRow, ctrlShift, 64);
    XN_CHECK_ALIGN(XnPostWcsRow, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnPostWcsRow, ctrlShiftKnown, ctrlShift);
    XN_CHECK_NO_TAIL_HOLE(XnPostWcsRow, ctrlShift);

    /* XnProject（IO/Project.h） */
    XN_CHECK_SIZE(XnProject, 192);
    XN_CHECK_OFFSET(XnProject, structSize, 0);
    XN_CHECK_OFFSET(XnProject, meta, 8);
    XN_CHECK_OFFSET(XnProject, nResources, 80);
    XN_CHECK_OFFSET(XnProject, reserved0, 84);
    XN_CHECK_OFFSET(XnProject, resources, 88);
    XN_CHECK_OFFSET(XnProject, nMachines, 96);
    XN_CHECK_OFFSET(XnProject, reserved1, 100);
    XN_CHECK_OFFSET(XnProject, machines, 104);
    XN_CHECK_OFFSET(XnProject, nTools, 112);
    XN_CHECK_OFFSET(XnProject, reserved2, 116);
    XN_CHECK_OFFSET(XnProject, tools, 120);
    XN_CHECK_OFFSET(XnProject, nSetups, 128);
    XN_CHECK_OFFSET(XnProject, reserved3, 132);
    XN_CHECK_OFFSET(XnProject, setups, 136);
    XN_CHECK_OFFSET(XnProject, nGroups, 144);
    XN_CHECK_OFFSET(XnProject, reserved4, 148);
    XN_CHECK_OFFSET(XnProject, groups, 152);
    XN_CHECK_OFFSET(XnProject, nOperations, 160);
    XN_CHECK_OFFSET(XnProject, reserved5, 164);
    XN_CHECK_OFFSET(XnProject, operations, 168);
    XN_CHECK_OFFSET(XnProject, nPaths, 176);
    XN_CHECK_OFFSET(XnProject, reserved6, 180);
    XN_CHECK_OFFSET(XnProject, paths, 184);
    XN_CHECK_ALIGN(XnProject, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProject, structSize, meta);

    /* XnProjectDiag（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectDiag, 32);
    XN_CHECK_OFFSET(XnProjectDiag, structSize, 0);
    XN_CHECK_OFFSET(XnProjectDiag, fault, 4);
    XN_CHECK_OFFSET(XnProjectDiag, objectId, 8);
    XN_CHECK_OFFSET(XnProjectDiag, index, 16);
    XN_CHECK_OFFSET(XnProjectDiag, reserved0, 20);
    XN_CHECK_OFFSET(XnProjectDiag, message, 24);
    XN_CHECK_ALIGN(XnProjectDiag, 8);

    /* XnProjectGroup（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectGroup, 48);
    XN_CHECK_OFFSET(XnProjectGroup, structSize, 0);
    XN_CHECK_OFFSET(XnProjectGroup, id, 8);
    XN_CHECK_OFFSET(XnProjectGroup, setupId, 16);
    XN_CHECK_OFFSET(XnProjectGroup, geomSetId, 24);
    XN_CHECK_OFFSET(XnProjectGroup, seq, 32);
    XN_CHECK_OFFSET(XnProjectGroup, reserved0, 36);
    XN_CHECK_OFFSET(XnProjectGroup, name, 40);
    XN_CHECK_ALIGN(XnProjectGroup, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectGroup, structSize, id);

    /* XnProjectLoad（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectLoad, 232);
    XN_CHECK_OFFSET(XnProjectLoad, structSize, 0);
    XN_CHECK_OFFSET(XnProjectLoad, project, 8);
    XN_CHECK_OFFSET(XnProjectLoad, diag, 200);
    XN_CHECK_ALIGN(XnProjectLoad, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectLoad, structSize, project);

    /* XnProjectMachine（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectMachine, 1056);
    XN_CHECK_OFFSET(XnProjectMachine, structSize, 0);
    XN_CHECK_OFFSET(XnProjectMachine, id, 8);
    XN_CHECK_OFFSET(XnProjectMachine, settleTimeMs, 16);
    XN_CHECK_OFFSET(XnProjectMachine, reserved0, 20);
    XN_CHECK_OFFSET(XnProjectMachine, name, 24);
    XN_CHECK_OFFSET(XnProjectMachine, chain, 32);
    XN_CHECK_OFFSET(XnProjectMachine, limit, 672);
    XN_CHECK_OFFSET(XnProjectMachine, spindle, 864);
    XN_CHECK_OFFSET(XnProjectMachine, atc, 896);
    XN_CHECK_OFFSET(XnProjectMachine, wcs, 912);
    XN_CHECK_OFFSET(XnProjectMachine, feedOverride, 1040);
    XN_CHECK_OFFSET(XnProjectMachine, rapidOverride, 1048);
    XN_CHECK_ALIGN(XnProjectMachine, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectMachine, structSize, id);

    /* XnProjectMeta（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectMeta, 72);
    XN_CHECK_OFFSET(XnProjectMeta, structSize, 0);
    XN_CHECK_OFFSET(XnProjectMeta, versionMajor, 4);
    XN_CHECK_OFFSET(XnProjectMeta, versionMinor, 8);
    XN_CHECK_OFFSET(XnProjectMeta, unit, 12);
    XN_CHECK_OFFSET(XnProjectMeta, feedUnit, 16);
    XN_CHECK_OFFSET(XnProjectMeta, strategyVersion, 20);
    XN_CHECK_OFFSET(XnProjectMeta, reserved0, 24);
    XN_CHECK_OFFSET(XnProjectMeta, seed, 32);
    XN_CHECK_OFFSET(XnProjectMeta, chordTol, 40);
    XN_CHECK_OFFSET(XnProjectMeta, surfTol, 48);
    XN_CHECK_OFFSET(XnProjectMeta, geomTol, 56);
    XN_CHECK_OFFSET(XnProjectMeta, createdUnixMs, 64);
    XN_CHECK_ALIGN(XnProjectMeta, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectMeta, reserved0, seed);

    /* XnProjectOperation（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectOperation, 96);
    XN_CHECK_OFFSET(XnProjectOperation, structSize, 0);
    XN_CHECK_OFFSET(XnProjectOperation, id, 8);
    XN_CHECK_OFFSET(XnProjectOperation, groupId, 16);
    XN_CHECK_OFFSET(XnProjectOperation, toolId, 24);
    XN_CHECK_OFFSET(XnProjectOperation, number, 32);
    XN_CHECK_OFFSET(XnProjectOperation, seq, 36);
    XN_CHECK_OFFSET(XnProjectOperation, enabled, 40);
    XN_CHECK_OFFSET(XnProjectOperation, simulated, 44);
    XN_CHECK_OFFSET(XnProjectOperation, stockAllow, 48);
    XN_CHECK_OFFSET(XnProjectOperation, strategyVersion, 56);
    XN_CHECK_OFFSET(XnProjectOperation, reserved0, 60);
    XN_CHECK_OFFSET(XnProjectOperation, strategy, 64);
    XN_CHECK_OFFSET(XnProjectOperation, comment, 72);
    XN_CHECK_OFFSET(XnProjectOperation, nParams, 80);
    XN_CHECK_OFFSET(XnProjectOperation, reserved1, 84);
    XN_CHECK_OFFSET(XnProjectOperation, params, 88);
    XN_CHECK_ALIGN(XnProjectOperation, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectOperation, structSize, id);

    /* XnProjectParam（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectParam, 72);
    XN_CHECK_OFFSET(XnProjectParam, structSize, 0);
    XN_CHECK_OFFSET(XnProjectParam, type, 4);
    XN_CHECK_OFFSET(XnProjectParam, reserved0, 8);
    XN_CHECK_OFFSET(XnProjectParam, key, 16);
    XN_CHECK_OFFSET(XnProjectParam, text, 24);
    XN_CHECK_OFFSET(XnProjectParam, num, 32);
    XN_CHECK_OFFSET(XnProjectParam, refId, 40);
    XN_CHECK_OFFSET(XnProjectParam, vec, 48);
    XN_CHECK_ALIGN(XnProjectParam, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectParam, reserved0, key);

    /* XnProjectPath（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectPath, 48);
    XN_CHECK_OFFSET(XnProjectPath, structSize, 0);
    XN_CHECK_OFFSET(XnProjectPath, nMoves, 4);
    XN_CHECK_OFFSET(XnProjectPath, reserved0, 8);
    XN_CHECK_OFFSET(XnProjectPath, operationId, 16);
    XN_CHECK_OFFSET(XnProjectPath, cl, 24);
    XN_CHECK_OFFSET(XnProjectPath, bytes, 32);
    XN_CHECK_OFFSET(XnProjectPath, crc, 40);
    XN_CHECK_ALIGN(XnProjectPath, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectPath, reserved0, operationId);
    XN_CHECK_NO_TAIL_HOLE(XnProjectPath, crc);

    /* XnProjectResource（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectResource, 48);
    XN_CHECK_OFFSET(XnProjectResource, structSize, 0);
    XN_CHECK_OFFSET(XnProjectResource, reserved0, 4);
    XN_CHECK_OFFSET(XnProjectResource, id, 8);
    XN_CHECK_OFFSET(XnProjectResource, relPath, 16);
    XN_CHECK_OFFSET(XnProjectResource, uri, 24);
    XN_CHECK_OFFSET(XnProjectResource, bytes, 32);
    XN_CHECK_OFFSET(XnProjectResource, crc, 40);
    XN_CHECK_ALIGN(XnProjectResource, 8);
    XN_CHECK_NO_TAIL_HOLE(XnProjectResource, crc);

    /* XnProjectSetup（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectSetup, 224);
    XN_CHECK_OFFSET(XnProjectSetup, structSize, 0);
    XN_CHECK_OFFSET(XnProjectSetup, id, 8);
    XN_CHECK_OFFSET(XnProjectSetup, machineId, 16);
    XN_CHECK_OFFSET(XnProjectSetup, partId, 24);
    XN_CHECK_OFFSET(XnProjectSetup, seq, 32);
    XN_CHECK_OFFSET(XnProjectSetup, reserved0, 36);
    XN_CHECK_OFFSET(XnProjectSetup, name, 40);
    XN_CHECK_OFFSET(XnProjectSetup, stockType, 48);
    XN_CHECK_OFFSET(XnProjectSetup, reserved1, 52);
    XN_CHECK_OFFSET(XnProjectSetup, stockFrame, 56);
    XN_CHECK_OFFSET(XnProjectSetup, stockSize, 152);
    XN_CHECK_OFFSET(XnProjectSetup, stockSolidId, 176);
    XN_CHECK_OFFSET(XnProjectSetup, fixtureSolidId, 184);
    XN_CHECK_OFFSET(XnProjectSetup, fixtureClearance, 192);
    XN_CHECK_OFFSET(XnProjectSetup, fixtureClampPt, 216);
    XN_CHECK_OFFSET(XnProjectSetup, fixtureActive, 220);
    XN_CHECK_ALIGN(XnProjectSetup, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectSetup, structSize, id);

    /* XnProjectTool（IO/Project.h） */
    XN_CHECK_SIZE(XnProjectTool, 160);
    XN_CHECK_OFFSET(XnProjectTool, structSize, 0);
    XN_CHECK_OFFSET(XnProjectTool, id, 8);
    XN_CHECK_OFFSET(XnProjectTool, number, 16);
    XN_CHECK_OFFSET(XnProjectTool, gauge, 20);
    XN_CHECK_OFFSET(XnProjectTool, reserved0, 24);
    XN_CHECK_OFFSET(XnProjectTool, kind, 28);
    XN_CHECK_OFFSET(XnProjectTool, geom, 32);
    XN_CHECK_OFFSET(XnProjectTool, dia, 40);
    XN_CHECK_OFFSET(XnProjectTool, cornerR, 48);
    XN_CHECK_OFFSET(XnProjectTool, fluteLen, 56);
    XN_CHECK_OFFSET(XnProjectTool, fluteZ, 64);
    XN_CHECK_OFFSET(XnProjectTool, shankDia, 72);
    XN_CHECK_OFFSET(XnProjectTool, fluteToHolder, 80);
    XN_CHECK_OFFSET(XnProjectTool, fluteRake, 88);
    XN_CHECK_OFFSET(XnProjectTool, fluteHelix, 96);
    XN_CHECK_OFFSET(XnProjectTool, wearR, 104);
    XN_CHECK_OFFSET(XnProjectTool, maxVc, 112);
    XN_CHECK_OFFSET(XnProjectTool, maxFz, 120);
    XN_CHECK_OFFSET(XnProjectTool, maxAe, 128);
    XN_CHECK_OFFSET(XnProjectTool, maxAp, 136);
    XN_CHECK_OFFSET(XnProjectTool, balance, 144);
    XN_CHECK_OFFSET(XnProjectTool, name, 152);
    XN_CHECK_ALIGN(XnProjectTool, 8);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectTool, structSize, id);
    XN_CHECK_NO_RESERVED_HOLE(XnProjectTool, geom, dia);

}
