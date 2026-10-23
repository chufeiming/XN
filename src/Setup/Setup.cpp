/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Setup.cpp
 *  模块:   setup（L5 工艺建模） / setup（工艺树与残料模型）
 *  职责:   Setup → Group → Operation 三层工艺树的实体簿记与读写入口
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件实现工艺树的"实体簿记"**：`XnSetup` / `XnGroup` / `XnOperation`
 *      三类实体各自落在分区实体表（`XN/Core/Store.h`）里，载荷就是**冻结头里
 *      那三个结构体本身**——本层不另造一套影子结构，避免"写进去的与读出来的
 *      不是同一份"这类最常见的簿记漂移。
 *
 *      **实体表的三个入口各司其职**（`XN/Core/Store.h:186-301`）：
 *      `XnStore_Create` 分配槽位与载荷、`XnStore_Lookup` 做世代与分区校验、
 *      `XnStore_Enumerate` 按槽位号**严格升序**枚举。本文件的全部列举入口都
 *      建立在"先枚举全部、再按父句柄过滤"之上——过滤后的顺序仍是槽位升序，
 *      故**同一工程两次列举逐项相同**（`Store.h:282-283` 的顺序即契约）。
 *
 *      **分区解析靠绑定关系**：`XnStore_Partition` 需要 `XnContext*`，而本引擎
 *      **不设全局上下文注册表**（`Store.h:420-424`，D-08 裁决），故分区对象
 *      一律经 `XnThread_Current` 取当前线程绑定的分区，再校验其分区号与调用方
 *      传入的 `part` 一致。**未绑定或绑到别的分区 ⇒ `XN_WRONG_PARTITION`**。
 *
 *      **诚实桩清单**（本工程以 `-DXN_WITH_XK=OFF` 构建；L6 的族生成入口**仍全是
 *      几何桩**，但 L6 的**统一入口已落地**）：
 *      ① `XnOperation_Generate`：**L5 → L6 是向上依赖**（`00 篇` §3：依赖只
 *         向下），本层**不得**直接调用 `XN/Strategy/Strategy.h` 的
 *         `XnStrategy_Run`；而"策略注册表 → 分派"的**回调机制**在冻结契约中
 *         没有给出（`Setup.h:414-415` 只说"靠 `op->strategy` 分派"；同处
 *         `Setup.h:416-425` 已如实登记本入口**整体降级**）⇒
 *         本入口整体降级 `XN_NOT_IMPLEMENTED`。**参数校验已真实实现。**
 *         ⚠️ **rev4（2026-10-23，文档事实订正，D-261）**：本段原写「L6 的
 *         `XnStrategy_Run` 本身亦尚无实现 ⇒ 本入口整体降级」⇒ **该陈述已过期**：
 *         L6 的**统一入口 `XnStrategy_Run` 已完整实现**（2026-10-19 rev1 起，
 *         `src/Strategy/Strategy.cpp`）⇒ ⇒ **本入口仍降级的真实理由不是
 *         「L6 未实现」，也不是「分派机制未冻结」（**W300 单③：分派机制已冻结
 *         ——落在 L11 的 `XnWorkflow_Dispatch`**），而是「L5 → L6 是向上依赖」**
 *         （违反"依赖只向下"；`21 篇` §5 第 4 条的「注册表中介」即该机制）
 *         ⇒ ⇒ **分派落在 L11（Plan）**（L11 → L6 是向下依赖，合法）⇒ 见台账
 *         **D-261 ③②** ⇒ **本入口保持桩**，**不因 L6 已实现而改称"已实现"**。
 *      ② 残料模型的创建与统计（`XnStockModel_Create` / `XnStockModel_Stats`）
 *         **不在本文件**：残料模型的内部结构（列高度场）由
 *         `src/Setup/StockQuery.cpp` 持有，两者在同一层目录、无跨层依赖。
 *
 *      **契约缺口登记（现象 → 依据 → 处置 → 待裁）**：
 *
 *      ① **工序号与顺序号的分配规则未在契约中规定**：现象——`XnOperation.number`
 *         记"工序号（1 起；NC 中的 O 号）"，`seq` 记"工序顺序（可重排；由 Plan
 *         层维护）"，但**创建时怎么取号**没有规定（`XN/Setup/Setup.h:149/155`）。
 *         处置——本实现按**同组内现有工序数**分配：`number = 组内工序数 + 1`、
 *         `seq = 组内工序数`（均从 0 起算的现有数量，故首个工序得 1 / 0）。
 *         组号同法（分区内存放组数）。**不静默改动已有号的语义**。
 *         待裁——取号规则是否应改由 Plan 层统一分配。
 *
 *      ② **`XnOperation_SetSeq` 的唯一性处置**：现象——契约要求"同组内唯一性
 *         由实现保证"（`XN/Setup/Setup.h:339`），但未规定是**拒绝**还是
 *         **重排**。
 *         处置——本实现取**拒绝**：目标 `seq` 已被同组其它工序占用 ⇒
 *         `XN_BAD_PARAM`（不静默改动别的工序的号）。
 *         待裁——是否改为"插入式重排"（把占用者整体后移）。
 *
 *      ③ **`XnSetup_Delete` 不预检子 Group**：现象——契约明写"删除 Setup 时本
 *         引擎**不级联删除**子节点"（`XN/Setup/Setup.h:243-245`），孤儿 Group
 *         是**调用方的责任**。
 *         处置——本实现照办：删除只回收 Setup 自己的槽位。
 *         待裁——是否在删除时返回告警位（当前契约无告警出参通道）。
 *
 *      ④ **策略引用的解析口径跨层落到 L6**（rev2，2026-10-20，负责人裁决
 *         D-49）：现象——`XnOperation_Create` 校验 `op->strategy` 的方式是**在
 *         分区实体表里查**（`lookupPayload(part, op->strategy, XN_STORE_STRATEGY,
 *         …)`），而 L6 的策略注册表是**引擎级静态表**（D-33）⇒ 静态表里的句柄
 *         不在分区实体表里 ⇒ 查不到 ⇒ **运行期任何工序都建不出来**（实测恒返
 *         `XN_STRAT_FAULT`）。
 *         依据——**L5 不得依赖 L6**（`00 篇` §3：依赖只向下）⇒ 本层**不得**
 *         include `Strategy.h`、不得调 L6 任何函数 ⇒ 校验**只能**经分区实体表
 *         ⇒ **策略实体必须真实存在于分区的 `XN_STORE_STRATEGY` 类里**。
 *         处置——由 **L6** 负责"按分区惰性物化"（`src/Strategy/Strategy.cpp`
 *         rev2：`XnStrategy_Register` / `XnStrategy_Find` 在分区已绑定时建该
 *         实体槽位），本层**逻辑不变**（仍不接受"先建着后补"）。
 *         待裁——① `XnOperation.strategy` 的头注释仍写"注册表键"，而类型是
 *         `XnHandle`（措辞与类型不符，公共头改动待负责人批准）；
 *         ② 跨区引用（策略属其它分区）当前被归为 `XN_STRAT_FAULT`（"未登记"），
 *         是否应改报 `XN_WRONG_PARTITION`（更贴近真实病因）待裁。
 *
 *      ⑤ **策略引用的失败病因必须可区分**（rev3，2026-10-20，W39 落实负责人
 *         裁决）：现象——`XnOperation_Create` 把 `lookupPayload` 的**任何**失败
 *         （含 `XN_WRONG_PARTITION`）一律折成 `XN_STRAT_FAULT`（"未在策略注册
 *         表登记"）⇒ **真实病因（策略属其它分区）被误报为配置缺失**。
 *         依据——`XN/Core/Status.h:128` 的 `XN_WRONG_PARTITION` 定义即"跨分区
 *         引用"，`src/Core/Store.cpp` 的 `sResolve` **先校分区归属再校世代**
 *         ⇒ 两类病因在实现层**本就可分**；且 `Setup/Setup.h` 其它入口
 *         （`XnGroup_Create` 等）本就用 `XN_WRONG_PARTITION` 表达同类事实。
 *         处置——跨区引用改报 `XN_WRONG_PARTITION`；本分区内的悬空 / 类别不符
 *         仍报 `XN_STRAT_FAULT` ⇒ **两种病因可区分**。
 *         待裁——`XN/Setup/Setup.h:389-393` 的 `@retval` 只列了 `XN_STRAT_FAULT`，
 *         尚未列 `XN_WRONG_PARTITION`（**纯注释、零 ABI**，但属公共头改动，
 *         待负责人批准后补）。
 *      ⑥ **刀具引用的失败病因与策略同构**（rev4，2026-10-20，W46 落实 D-69）：
 *         现象——`op->tool` 的解析结果被折成 `XN_TOOL_FAULT`（"刀具故障"）⇒
 *         跨区引用与"未登记"不可分。处置——跨区刀具引用改报
 *         `XN_WRONG_PARTITION`；**未给刀具（空句柄）**与本分区内悬空 / 类别
 *         不符仍报 `XN_TOOL_FAULT`（与 D-58 同理由）。待裁——策略侧的空句柄
 *         仍走实体表分区判（见 `XnOperation_Create` 上方 rev4 注）。
 *      ⑦ **毛坯尺寸的 `+Inf` 漏过毛坯自洽性校验**（rev5，2026-10-20，W82）：
 *         现象——`XnSetup_Create` 把 `opts->stock` 交给 L4 的 `XnStock_Validate`
 *         判自洽，而该判据是 `!(x > 0.0)`（D-107 统一文本）⇒ 拒 `NaN` 与
 *         `≤ 0`，但 **`+Inf` 通过**（`Inf > 0.0` 为真）⇒ 无限大的毛坯被原样
 *         存进 Setup 实体 ⇒ 后续建体得到无界包围盒 ⇒ 加工区域无界 ⇒ **过切**。
 *         依据——D-94（结构体指针承载的浮点必须逐字段审计）+ D-93（精确可表示量
 *         用位模式硬判据）。
 *         处置——本入口在 `XnStock_Validate` **之后**补 `isfinite` 守卫 ⇒ 只拦
 *         既有判据漏下的 `+Inf` ⇒ `XN_BAD_PARAM`；**既有判据与错误码原样保留**
 *         （D-102 ①：`NaN` 与非正值仍报 `XN_PREP_FAULT`）。
 *         待裁——L4 的 `XnStock_Validate` 本身仍有同一缺口（属 GeomPrep 路权，
 *         本组不代改；已报负责人）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/store、core/thread、math/pos、
 *          geomprep/stock（毛坯自洽性校验）、setup/setup
 *  导出:   XnSetup_Create、XnSetup_Delete、XnSetup_CanDelete、XnSetup_Ask、
 *          XnGroup_Create、XnGroup_Ask、XnOperation_Ask、XnOperation_SetEnabled、
 *          XnOperation_SetSeq、XnSetup_EnumerateGroups、
 *          XnGroup_EnumerateOperations、XnOperation_Create、XnOperation_Generate；
 *          层内协作符号 XnSetup_SetOperationSkipReason（**不进公共头**，
 *          供 L11 `Plan/Workflow.cpp` 回写 `XnOperation.skipReason`）
 *  不变量: 每个 Setup / Group / Operation 恰占用一个实体槽位；Group 必挂在某个
 *          Setup 下；Operation 必挂在某个 Group 下；列举结果按槽位号严格升序
 *  线程:   partition-confined（实体表不做内部加锁；调用线程须已绑定分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev8  W300 单③：**把 `XnOperation_Generate` 的 @note 与本文件
 *                    的降级点注记订正为"分派在 L11"的事实**（纯注释、零 ABI、
 *                    零行为改动）——分派机制**已冻结**（落在 L11 的
 *                    `XnWorkflow_Dispatch`），而 L5 → L6 是**向上依赖**
 *                    ⇒ 本入口**保持桩**；另**订正本文件指向 `Setup.h` 的失效
 *                    行号引用** 7 处（`87-97` / `153` / `154-155` / `164-166` /
 *                    `182` / `244` / `343`）＋ 随本头改动同步更新的 2 处。
 *      2026-10-23  rev7  W299：**订正"L6 唯一入口"承诺的事实描述**（纯注释、
 *                    零 ABI、零行为改动）——① 公共头 `XN/Setup/Setup.h` 的
 *                    `XnOperation_Generate` @note 原写"等高/平行/流线/区域清除/
 *                    侧铣/5 轴等**全部**共用本入口，靠 `op->strategy` 分派"
 *                    ⇒ **该承诺为假**（本入口**整体降级 `XN_NOT_IMPLEMENTED`**，
 *                    末行即 `return XN_NOT_IMPLEMENTED;`）⇒ 已改为事实描述，
 *                    并**补齐缺失的 @retval**（`XN_NOT_IMPLEMENTED` /
 *                    `XN_WRONG_PARTITION` / `XN_STALE_HANDLE`——三者均为本实现
 *                    **实际返回**的码，此前未列）。② **订正本文件两处失效的
 *                    行号引用**：`Setup.h:311-314` 指向的是
 *                    `XnOperation_SetEnabled` 的 rev3 注记（**与 L6 唯一入口
 *                    无关**），真实位置是 `Setup.h:414-415`（唯一形态注记）与
 *                    `Setup.h:416-425`（实现状态注记）⇒ 两处均已改指。
 *      2026-10-23  rev6  W269（文档事实订正，D-261）：订正文件头说明段 ① 与
 *                    `XnOperation_Generate` 上方注释里「`XnStrategy_Run` 尚无
 *                    实现」的过期陈述 ⇒ L6 统一入口已实现（2026-10-19 rev1 起）；
 *                    本入口仍降级的真实理由是「L5 → L6 的分派机制未冻结」，
 *                    分派落在 L11（D-261 ③②）⇒ **纯注释、零 ABI、零行为改动**
 *      2026-10-20  rev5  W82：Setup 层第三类浮点入参审计（D-94）——`XnSetup_Create`
 *                    补毛坯尺寸的 `+Inf` 拒绝（既有判据与错误码不变，D-102 ①）
 *      2026-10-20  rev4  W46：跨区刀具引用改报 `XN_WRONG_PARTITION`（D-69），
 *                    本分区内未登记仍报 `XN_TOOL_FAULT` ⇒ 两种病因可区分
 *      2026-10-20  rev3  W39：跨区策略引用改报 `XN_WRONG_PARTITION`（真实病因
 *                    是"属其它分区"），本分区内未登记仍报 `XN_STRAT_FAULT`
 *                    ⇒ 两种病因可区分（见说明 ⑤）
 *      2026-10-20  rev2  D-49：登记"策略引用经分区实体表解析"这一跨层依赖
 *                    （L6 负责按分区物化策略实体；本层逻辑不变）
 *      2026-10-20  rev1  初版（W20d 实现组：工艺树簿记完整实现，刀路生成入口
 *                    按"分层纪律 + L6 未落地"降级）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"

#include "XN/GeomPrep/Stock.h"
#include "XN/Setup/Setup.h"

#include <cmath>

namespace {

/// 枚举时的本地暂存上限（实体数量在实操中远小于此；超出时按契约写需求数）
constexpr int32_t kMaxLocalHandles = 256;

/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致
///
/// @note 分区对象只能经绑定关系取（`XN/Core/Store.h:420-424`：本引擎不设全局
///       上下文注册表），故"分区号 → 分区对象"这条路上唯一的入口是
///       `XnThread_Current`。
XnStatus resolvePartition(int32_t part, XnPartition** out)
{
    if (out == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* bound = nullptr;
    const XnStatus st = XnThread_Current(&bound);
    if (st != XN_OK) {
        return st;
    }
    if (bound == nullptr) {
        return XN_WRONG_PARTITION;                // 线程未绑定分区
    }
    int32_t id = 0;
    const XnStatus stId = XnThread_PartitionId(bound, &id);
    if (stId != XN_OK) {
        return stId;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;                // 绑到的分区不是调用方指定的那个
    }
    *out = bound;
    return XN_OK;
}

/// 句柄 → 载荷：校验存活、分区归属与**实体类别**
///
/// @note 类别不符时返回 `XN_STALE_HANDLE`："这个句柄不是该类实体"与"句柄悬空"
///       对调用方是同一件事——都意味着不能按该类实体解读它。
XnStatus lookupPayload(const XnPartition* p, XnHandle h, XnStoreClass cls,
                       void** out)
{
    if (p == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    void* payload = nullptr;
    const XnStatus st = XnStore_Lookup(p, h, &payload);
    if (st != XN_OK) {
        return st;                                // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    XnStoreClass actual = XN_STORE_NONE;
    const XnStatus stCls = XnStore_ClassOf(p, h, &actual);
    if (stCls != XN_OK) {
        return stCls;
    }
    if (actual != cls) {
        return XN_STALE_HANDLE;
    }
    *out = payload;
    return XN_OK;
}

/// 取分区内的某类实体总数（供两段式列举预判）
XnStatus countEntities(const XnPartition* p, XnStoreClass cls, int32_t* n)
{
    if (p == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    return XnStore_Count(p, cls, n);
}

/// 把某类实体按槽位升序枚举到本地暂存数组
///
/// @note 数量超过本地容量时**不**做部分枚举（`XN_OVERFLOW` + 需求数）——
///       部分枚举会让"需求数"变成半个真相。
XnStatus enumerateLocal(const XnPartition* p, XnStoreClass cls, XnHandle* local,
                         int32_t localCap, int32_t* nLocal, int32_t* nAll)
{
    if (p == nullptr || local == nullptr || nLocal == nullptr || nAll == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stCount = XnStore_Count(p, cls, nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    if (*nAll <= 0) {
        *nLocal = 0;
        return XN_OK;
    }
    if (*nAll > localCap) {
        return XN_OVERFLOW;                       // 需求数已写入 *nAll
    }
    const XnStatus stEnum = XnStore_Enumerate(p, cls, local, localCap, nLocal);
    if (stEnum != XN_OK) {
        return stEnum;
    }
    return XN_OK;
}

}  // namespace

// ── 创建 Setup（一次装夹）────────────────────────────────────────────────────
//
// 载荷就是 `XnSetup` 本体：`machine` / `part` / `stock` / `fixture` / `name`
// 全部照抄，**不裁剪、不自动修正**。毛坯自洽性由 L4 的 `XnStock_Validate`
// 兜底（毛坯装不下零件在导入期就拦下，而不是跑到策略层才炸）。
XnStatus XnSetup_Create(int32_t part, const XnSetup* opts, XnHandle* out)
{
    if (part < 0 || opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    // 机床句柄必须在位（`XN/Setup/Setup.h:174`）：悬空时不是"没机床"，而是
    // "指向了不存在的机床"——后者必须报错，前者才可放行。
    void* machinePayload = nullptr;
    const XnStatus stMachine = lookupPayload(p, opts->machine, XN_STORE_MACHINE,
                                              &machinePayload);
    if (stMachine == XN_STALE_HANDLE) {
        return XN_MACH_UNKNOWN;
    }
    if (stMachine != XN_OK) {
        return stMachine;                         // 跨分区引用等
    }
    // 零件体句柄（可空 = 尚未指定零件）；非空时须在本分区。
    if (opts->part != XN_HANDLE_NULL) {
        void* bodyPayload = nullptr;
        const XnStatus stBody = lookupPayload(p, opts->part, XN_STORE_BODY,
                                               &bodyPayload);
        if (stBody != XN_OK) {
            return stBody;
        }
    }
    // 毛坯自洽性（纯值校验，不依赖几何内核）
    XnPrepFault stockFault = XN_PREPFAULT_OK;
    const XnStatus stStock = XnStock_Validate(&opts->stock, &stockFault);
    if (stStock != XN_OK) {
        return stStock;                           // XN_PREP_FAULT
    }
    // 毛坯尺寸的**非有限**拒绝（**第三类浮点入参**：字段藏在 `XnSetup` 里，D-94）：
    // `XnStock_Validate` 的判据是 `!(x > 0.0)`（D-107 统一文本）⇒ 拒 `NaN` 与
    // `≤ 0`，但 **`+Inf` 通过**（`Inf > 0.0` 为真）⇒ 无限大的毛坯会被原样存进
    // Setup 实体 ⇒ 后续建体得到无界包围盒 ⇒ 加工区域无界 ⇒ **过切**。
    // 既有判据与错误码**原样保留**（D-102 ①：`NaN` 与非正值仍报 `XN_PREP_FAULT`），
    // 本批只补**新增覆盖**的 `+Inf` ⇒ `XN_BAD_PARAM`（失败时 `*out` 未改写）。
    if (!std::isfinite(opts->stock.size.x) ||
        !std::isfinite(opts->stock.size.y) ||
        !std::isfinite(opts->stock.size.z)) {
        return XN_BAD_PARAM;
    }
    XnHandle h = XN_HANDLE_NULL;
    const XnStatus stCreate = XnStore_Create(p, XN_STORE_SETUP,
                                             static_cast<int64_t>(sizeof(XnSetup)),
                                             &h);
    if (stCreate != XN_OK) {
        return stCreate;                          // XN_OVERFLOW / XN_OOM
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_SETUP, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    *static_cast<XnSetup*>(payload) = *opts;      // 逐字段照抄（含借用视图指针）
    *out = h;
    return XN_OK;
}

// ── 删除 Setup（**不级联**）──────────────────────────────────────────────────
//
// 子 Group 成为孤儿是**调用方的责任**（`XN/Setup/Setup.h:243-245`）：本引擎
// 不做隐式级联，因为"删除时如何处置子工序"是上层工艺语义（P3）。
XnStatus XnSetup_Delete(XnHandle h)
{
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_SETUP, &payload);
    if (stLookup != XN_OK) {
        return stLookup;                          // XN_STALE_HANDLE
    }
    const XnStatus stDestroy = XnStore_Destroy(p, h);
    if (stDestroy != XN_OK) {
        return stDestroy;
    }
    return XN_OK;
}

// ── 预检 Setup 是否可删（无子 Group）────────────────────────────────────────
//
// **"可删"只看子 Group**：Operation 是挂在 Group 下的，Group 没了它们自然
// 也得先被调用方删掉——本入口不替调用方决定子树怎么处置。
XnStatus XnSetup_CanDelete(XnHandle h, int32_t* out)
{
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_SETUP, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    int32_t nAll = 0;
    const XnStatus stCount = countEntities(p, XN_STORE_GROUP, &nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    int32_t nChild = 0;
    if (nAll > 0) {
        XnHandle local[kMaxLocalHandles];
        int32_t nLocal = 0;
        const XnStatus stEnum = enumerateLocal(p, XN_STORE_GROUP, local,
                                               kMaxLocalHandles, &nLocal, &nAll);
        if (stEnum != XN_OK) {
            return stEnum;                        // XN_OVERFLOW：分组过多，无法预检
        }
        for (int32_t i = 0; i < nLocal; ++i) {
            void* groupPayload = nullptr;
            if (lookupPayload(p, local[i], XN_STORE_GROUP, &groupPayload) != XN_OK) {
                continue;                         // 枚举与读取之间被删（不应发生）
            }
            const XnGroup* group = static_cast<const XnGroup*>(groupPayload);
            if (group->setup == h) {
                ++nChild;
            }
        }
    }
    if (out != nullptr) {
        *out = (nChild > 0) ? 1 : 0;              // 0 = 可删；非 0 = 仍有子 Group
    }
    return XN_OK;
}

// ── 读取 Setup 属性（**rev2 追加**：负责人裁决 D-41）───────────────────────
//
// 与 `XnGroup_Ask` / `XnOperation_Ask` **同形**：读属性拷贝、失败**不改写**出参
// （`XN_BAD_PARAM` 空指针、`XN_STALE_HANDLE` 句柄悬空）。
//
// **为什么补这个入口**（D-41）：12 篇 §3 的排序键**第一条**就是"装夹顺序
// （`Setup.seq`）——硬约束：不同装夹不能混排"，而机床能力检查还需要
// `Setup.machine`。L11 因此绕开本层公共接口，直接经 `XnStore_Lookup` 读
// `XN_STORE_SETUP` 的载荷——那是**存储层后门**：绕过层接口读私有载荷，使
// 本层各字段的语义**失去唯一出处**（今天读 `stock` 走 Setup 头、明天读
// `stock` 走 Store 载荷，两条路可以给出不同答案）。本入口是装夹属性的
// **唯一**合法出处。
//
// **无 `part` 形参**：与 `XnGroup_Ask` / `XnOperation_Ask` 同族——句柄自带
// 分区号（`partition:16`），分区归属由实体表校验，失败返回 `XN_STALE_HANDLE`。
XnStatus XnSetup_Ask(XnHandle h, XnSetup* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_SETUP, &payload);
    if (stLookup != XN_OK) {
        return stLookup;                           // XN_STALE_HANDLE
    }
    *out = *static_cast<const XnSetup*>(payload);
    return XN_OK;
}

// ── 创建 Group 并挂到 Setup 下───────────────────────────────────────────────
//
// `geomSet == 0` 表示"用零件整体"（`XN/Setup/Setup.h:167`），此时不校验。
XnStatus XnGroup_Create(int32_t part, XnHandle setup, XnHandle geomSet,
                        XnHandle* out)
{
    if (part < 0 || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* setupPayload = nullptr;
    const XnStatus stSetup = lookupPayload(p, setup, XN_STORE_SETUP, &setupPayload);
    if (stSetup != XN_OK) {
        return stSetup;                           // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    if (geomSet != XN_HANDLE_NULL) {
        void* geomPayload = nullptr;
        const XnStatus stGeom = lookupPayload(p, geomSet, XN_STORE_GEOMSET,
                                               &geomPayload);
        if (stGeom != XN_OK) {
            return stGeom;
        }
    }
    int32_t nGroups = 0;
    const XnStatus stCount = countEntities(p, XN_STORE_GROUP, &nGroups);
    if (stCount != XN_OK) {
        return stCount;
    }
    XnHandle h = XN_HANDLE_NULL;
    const XnStatus stCreate = XnStore_Create(p, XN_STORE_GROUP,
                                             static_cast<int64_t>(sizeof(XnGroup)),
                                             &h);
    if (stCreate != XN_OK) {
        return stCreate;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_GROUP, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    XnGroup* group = static_cast<XnGroup*>(payload);
    group->setup = setup;
    group->geomSet = geomSet;
    group->seq = nGroups;                         // 组顺序 = 分区内现有组数
    group->name = nullptr;                        // 组名是借用视图，建时无名
    *out = h;
    return XN_OK;
}

// ── 读取 Group 属性 ────────────────────────────────────────────────────────
//
// 与 `XnTool_Ask` / `XnMachine_Ask` 同族：**无 `part` 形参**——句柄自带分区号
// （`partition:16`），分区归属由实体表校验，失败返回 `XN_STALE_HANDLE`。
XnStatus XnGroup_Ask(XnHandle h, XnGroup* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_GROUP, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    *out = *static_cast<const XnGroup*>(payload);
    return XN_OK;
}

// ── 读取 Operation 属性 ─────────────────────────────────────────────────────
XnStatus XnOperation_Ask(XnHandle h, XnOperation* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_OPERATION, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    *out = *static_cast<const XnOperation*>(payload);
    return XN_OK;
}

// ── 设置工序的抑制状态 ──────────────────────────────────────────────────────
//
// **抑制 ≠ 删除**：参数（刀、留量、注释）全部保留，恢复时还能拿回来。
XnStatus XnOperation_SetEnabled(XnHandle h, int32_t enabled)
{
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_OPERATION, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    static_cast<XnOperation*>(payload)->enabled = (enabled != 0) ? 1 : 0;
    return XN_OK;
}

// ── 层内内部入口：写工序的跳过原因（**不进公共头**）────────────────────────
//
// **为什么需要它**：D-42 裁定"跳过原因是**持久语义**，不是运行期状态"——
// `XnOperation.skipReason` 落在 **L5** 的工序属性上，而 L5 **不得**依赖 L11
// （依赖只向下，`00 篇` §3）⇒ L11 无法直接改写 L5 的实体载荷。本入口是 L5
// 暴露给 L11 的**唯一**合法写路径（L11 `Plan/Workflow.cpp` 的
// `XnWorkflow_SetSkip` 回写时经它）。
//
// **为什么不是公共 API**：冻结头里"跳过原因"与"抑制标志"是**两件事**
// （D-42：`enabled == 0` 是用户意图，`skipReason` 是系统判定结果），故不能
// 借 `XnOperation_SetEnabled` 夹带；而公共头是**冻结的 ABI 面**，新增公开
// 入口须走负责人的 ABI 裁决流程。故按本仓既有处置（同本层与 L11 之间共用的
// 条件求值入口那样）走**层内协作符号**：只在层内可见，不进公共头。
//
// **失败契约**：句柄悬空 ⇒ `XN_STALE_HANDLE`；`reason` 越界 ⇒ `XN_BAD_PARAM`。
// 两者都**不改写**任何调用方出参（本入口无出参）；失败时载荷**保持原样**。
extern "C" XnStatus XnSetup_SetOperationSkipReason(XnHandle h, int32_t reason)
{
    if (reason < static_cast<int32_t>(XN_SKIP_NONE) ||
        reason > static_cast<int32_t>(XN_SKIP_UNRESOLVED)) {
        return XN_BAD_PARAM;                     // 枚举值越界
    }
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_OPERATION, &payload);
    if (stLookup != XN_OK) {
        return stLookup;                          // XN_STALE_HANDLE
    }
    static_cast<XnOperation*>(payload)->skipReason = reason;
    return XN_OK;
}

// ── 设置工序顺序 ────────────────────────────────────────────────────────────
//
// **同组内唯一性由实现保证**：目标 `seq` 已被同组其它工序占用 ⇒ 拒绝
// （`XN_BAD_PARAM`），不静默改动别人的号。见文件头缺口 ②。
XnStatus XnOperation_SetSeq(XnHandle h, int32_t seq)
{
    if (seq < 0) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(h);
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_OPERATION, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    XnOperation* op = static_cast<XnOperation*>(payload);
    int32_t nAll = 0;
    const XnStatus stCount = countEntities(p, XN_STORE_OPERATION, &nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    if (nAll > 0) {
        XnHandle local[kMaxLocalHandles];
        int32_t nLocal = 0;
        const XnStatus stEnum = enumerateLocal(p, XN_STORE_OPERATION, local,
                                               kMaxLocalHandles, &nLocal, &nAll);
        if (stEnum != XN_OK) {
            return stEnum;                        // XN_OVERFLOW：无法查重
        }
        for (int32_t i = 0; i < nLocal; ++i) {
            if (local[i] == h) {
                continue;                         // 自身不与自己冲突
            }
            void* otherPayload = nullptr;
            if (lookupPayload(p, local[i], XN_STORE_OPERATION, &otherPayload) != XN_OK) {
                continue;
            }
            const XnOperation* other = static_cast<const XnOperation*>(otherPayload);
            if (other->group == op->group && other->seq == seq) {
                return XN_BAD_PARAM;              // 同组内序号已占用
            }
        }
    }
    op->seq = seq;
    return XN_OK;
}

// ── 列出某个 Setup 下的全部 Group（两段式）─────────────────────────────────
//
// **顺序即契约**：按槽位号严格升序（`XN/Core/Store.h:282-283`），与创建顺序
// 无关、与历史无关。`XN_OVERFLOW` 时 `*n` 写**需求数**（子 Group 的个数），
// `buf` 内容调用方不得依赖。
XnStatus XnSetup_EnumerateGroups(int32_t part, XnHandle h, XnHandle* buf,
                                 int32_t cap, int32_t* n)
{
    if (part < 0 || n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* setupPayload = nullptr;
    const XnStatus stSetup = lookupPayload(p, h, XN_STORE_SETUP, &setupPayload);
    if (stSetup != XN_OK) {
        return stSetup;
    }
    int32_t nAll = 0;
    const XnStatus stCount = countEntities(p, XN_STORE_GROUP, &nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    if (nAll <= 0) {
        *n = 0;
        return XN_OK;
    }
    XnHandle local[kMaxLocalHandles];
    int32_t nLocal = 0;
    const XnStatus stEnum = enumerateLocal(p, XN_STORE_GROUP, local,
                                           kMaxLocalHandles, &nLocal, &nAll);
    if (stEnum != XN_OK) {
        if (stEnum == XN_OVERFLOW) {
            *n = nAll;                            // 需求数（分组数上界）
        }
        return stEnum;
    }
    int32_t nChild = 0;
    for (int32_t i = 0; i < nLocal; ++i) {
        void* groupPayload = nullptr;
        if (lookupPayload(p, local[i], XN_STORE_GROUP, &groupPayload) != XN_OK) {
            continue;
        }
        const XnGroup* group = static_cast<const XnGroup*>(groupPayload);
        if (group->setup == h) {
            ++nChild;
        }
    }
    if (nChild > cap) {
        *n = nChild;                              // 需求数；buf 内容不得依赖
        return XN_OVERFLOW;
    }
    int32_t w = 0;
    for (int32_t i = 0; i < nLocal; ++i) {
        void* groupPayload = nullptr;
        if (lookupPayload(p, local[i], XN_STORE_GROUP, &groupPayload) != XN_OK) {
            continue;
        }
        const XnGroup* group = static_cast<const XnGroup*>(groupPayload);
        if (group->setup == h) {
            buf[w] = local[i];
            ++w;
        }
    }
    *n = w;
    return XN_OK;
}

// ── 列出某个 Group 下的全部 Operation（两段式）──────────────────────────────
XnStatus XnGroup_EnumerateOperations(int32_t part, XnHandle h, XnHandle* buf,
                                     int32_t cap, int32_t* n)
{
    if (part < 0 || n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* groupPayload = nullptr;
    const XnStatus stGroup = lookupPayload(p, h, XN_STORE_GROUP, &groupPayload);
    if (stGroup != XN_OK) {
        return stGroup;
    }
    int32_t nAll = 0;
    const XnStatus stCount = countEntities(p, XN_STORE_OPERATION, &nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    if (nAll <= 0) {
        *n = 0;
        return XN_OK;
    }
    XnHandle local[kMaxLocalHandles];
    int32_t nLocal = 0;
    const XnStatus stEnum = enumerateLocal(p, XN_STORE_OPERATION, local,
                                           kMaxLocalHandles, &nLocal, &nAll);
    if (stEnum != XN_OK) {
        if (stEnum == XN_OVERFLOW) {
            *n = nAll;                            // 需求数（工序数上界）
        }
        return stEnum;
    }
    int32_t nChild = 0;
    for (int32_t i = 0; i < nLocal; ++i) {
        void* opPayload = nullptr;
        if (lookupPayload(p, local[i], XN_STORE_OPERATION, &opPayload) != XN_OK) {
            continue;
        }
        const XnOperation* op = static_cast<const XnOperation*>(opPayload);
        if (op->group == h) {
            ++nChild;
        }
    }
    if (nChild > cap) {
        *n = nChild;
        return XN_OVERFLOW;
    }
    int32_t w = 0;
    for (int32_t i = 0; i < nLocal; ++i) {
        void* opPayload = nullptr;
        if (lookupPayload(p, local[i], XN_STORE_OPERATION, &opPayload) != XN_OK) {
            continue;
        }
        const XnOperation* op = static_cast<const XnOperation*>(opPayload);
        if (op->group == h) {
            buf[w] = local[i];
            ++w;
        }
    }
    *n = w;
    return XN_OK;
}

// ── 创建 Operation 并挂到 Group 下──────────────────────────────────────────
//
// **策略与刀具必须有效**：`strategy` 须是登记在策略注册表（实体类别
// `XN_STORE_STRATEGY`）里的句柄，`tool` 须是刀具实体。二者都不是就报错，
// 不接受"先建着后补"——那会让工序树里躺着一个永远跑不起来的工序。
//
// **rev2（2026-10-20，负责人裁决 D-49）：策略引用的解析口径**——本层的校验
// **只能经分区实体表**（`lookupPayload(part, op->strategy, XN_STORE_STRATEGY, …)`），
// 因为 **L5 不得依赖 L6**（依赖只向下）⇒ 不能 include `Strategy.h`、不能调
// L6 的任何函数。⇒ **策略实体必须真实存在于本分区实体表的 `XN_STORE_STRATEGY`
// 类里**——这由 **L6** 负责（`XnStrategy_Register` / `XnStrategy_Find` 在分区
// 已绑定时**按分区惰性物化**该实体；见 `src/Strategy/Strategy.cpp` rev2）。
// D-49 的根因正是：引擎级静态注册表里的句柄**不在分区实体表里** ⇒ 本入口
// 恒返 `XN_STRAT_FAULT` ⇒ 工序树在运行期建不出任何工序。
// **本层的校验逻辑不变**（"不接受先建着后补"的取舍正确，保留）。
//
// **rev3（2026-10-20，W39）：策略引用的失败病因必须可区分**——
//   · 句柄**属其它分区** ⇒ `XN_WRONG_PARTITION`（真实病因是**调用方分区用
//     错了**；`XnStore_Lookup` 先校分区归属，故该病因可先于"悬空"被识别）。
//   · 句柄在本分区但**不是活着的策略实体**（悬空 / 类别不符）⇒ `XN_STRAT_FAULT`
//     （真实病因是**未登记**）。
// 二者混用会让上层给出误导性诊断："策略没登记"会把排查方向引到注册表上，
// 而实际问题在分区归属。⚠️ `XN/Setup/Setup.h:389-393` 的 `@retval` 尚未列出
// `XN_WRONG_PARTITION`（**公共头改动待负责人批准**）。
//
// **rev4（2026-10-20，W46，落实负责人裁决 D-69）：刀具引用同构**——
//   · `op->tool` **属其它分区** ⇒ `XN_WRONG_PARTITION`（真实病因是**调用方
//     分区用错了**）。
//   · 刀具在本分区但**不是活着的刀具实体**（悬空 / 类别不符）⇒ `XN_TOOL_FAULT`
//     （真实病因是**未登记 / 已销毁**）。
//   · **根本没给刀具**（空句柄）⇒ `XN_TOOL_FAULT`（真实病因是**配置缺失**，
//     **不是**分区用错）——显式短路：空句柄的分区域恒为 0，交给实体表判分区
//     会在非 0 分区上把"没给刀具"误报成"跨分区引用"。
// 理由与 D-58 一致：错误码要能区分"**没有这个刀具**"（配置缺失，去查刀具库）
// 与"**这个刀具在别的分区**"（调用方的分区用错了）——混用会让上层给出误导性
// 诊断。策略与刀具**同族**（都经分区实体表解析），故两者的失败口径必须一致。
// ✅ **策略侧同款缺口已由负责人补齐**（W46 报出、负责人落地）：空策略句柄现在**同样
// 显式短路** ⇒ 恒报 `XN_STRAT_FAULT`（"没登记策略"），不再因分区号不同而在
// "跨分区引用"与"未登记"之间摇摆（同一输入两种码 = 不可复现的诊断）。
XnStatus XnOperation_Create(int32_t part, XnHandle group, const XnOperation* op,
                            XnHandle* out)
{
    if (part < 0 || op == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* groupPayload = nullptr;
    const XnStatus stGroup = lookupPayload(p, group, XN_STORE_GROUP, &groupPayload);
    if (stGroup != XN_OK) {
        return stGroup;
    }
    if (op->strategy == XN_HANDLE_NULL) {
        // **根本没给策略** ⇒ 真实病因是"**没登记策略**"（配置缺失），**不是**
        // "这个策略在别的分区"（调用方分区用错了）——与刀具侧**同一理由**显式短路：
        // 空句柄的分区域恒为 0，若交给实体表判分区，非 0 分区上会把"没给策略"
        // 误报成"跨分区引用"（而 0 分区上又报"未登记"⇒ **同一输入两种码**）。
        return XN_STRAT_FAULT;
    }
    void* strategyPayload = nullptr;
    const XnStatus stStrategy = lookupPayload(p, op->strategy, XN_STORE_STRATEGY,
                                               &strategyPayload);
    if (stStrategy == XN_WRONG_PARTITION) {
        // **真实病因是"属其它分区"**（`XnStore_Lookup` 先校分区归属，见
        // `src/Core/Store.cpp` 的 `sResolve`）⇒ 报"跨分区引用"，**不报**
        // "未登记"——后者会把排查方向引到注册表上，而实际是调用方分区用错了。
        return XN_WRONG_PARTITION;
    }
    if (stStrategy != XN_OK) {
        return XN_STRAT_FAULT;                    // 确实未在策略注册表登记
    }
    if (op->tool == XN_HANDLE_NULL) {
        // **根本没给刀具** ⇒ 真实病因是"**没有这个刀具**"（配置缺失），**不是**
        // "这个刀具在别的分区"（调用方分区用错了）——D-69 要求这两种病因**可分**。
        // 显式短路：空句柄的分区域恒为 0，若交给实体表判分区，非 0 分区上会把
        // "没给刀具"误报成"跨分区引用"。
        return XN_TOOL_FAULT;
    }
    void* toolPayload = nullptr;
    const XnStatus stTool = lookupPayload(p, op->tool, XN_STORE_TOOL, &toolPayload);
    if (stTool == XN_WRONG_PARTITION) {
        // **真实病因是"属其它分区"**（`XnStore_Lookup` 先校分区归属，见
        // `src/Core/Store.cpp` 的 `sResolve`）⇒ 报"跨分区引用"，**不报**
        // "刀具故障"——后者会把排查方向引到刀具库上，而实际是调用方分区用错了
        // （D-69：与策略引用同改，理由与 D-58 一致）。
        return XN_WRONG_PARTITION;
    }
    if (stTool != XN_OK) {
        return XN_TOOL_FAULT;                     // 本分区内未登记 / 类别不符
    }
    // 组内现有工序数（取号用；见文件头缺口 ①）
    int32_t nInGroup = 0;
    int32_t nAll = 0;
    const XnStatus stCount = countEntities(p, XN_STORE_OPERATION, &nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    if (nAll > 0) {
        XnHandle local[kMaxLocalHandles];
        int32_t nLocal = 0;
        const XnStatus stEnum = enumerateLocal(p, XN_STORE_OPERATION, local,
                                               kMaxLocalHandles, &nLocal, &nAll);
        if (stEnum != XN_OK) {
            return stEnum;                        // XN_OVERFLOW：无法取号
        }
        for (int32_t i = 0; i < nLocal; ++i) {
            void* opPayload = nullptr;
            if (lookupPayload(p, local[i], XN_STORE_OPERATION, &opPayload) != XN_OK) {
                continue;
            }
            const XnOperation* other = static_cast<const XnOperation*>(opPayload);
            if (other->group == group) {
                ++nInGroup;
            }
        }
    }
    XnHandle h = XN_HANDLE_NULL;
    const XnStatus stCreate = XnStore_Create(p, XN_STORE_OPERATION,
                                             static_cast<int64_t>(sizeof(XnOperation)),
                                             &h);
    if (stCreate != XN_OK) {
        return stCreate;
    }
    void* payload = nullptr;
    const XnStatus stLookup = lookupPayload(p, h, XN_STORE_OPERATION, &payload);
    if (stLookup != XN_OK) {
        return stLookup;
    }
    XnOperation* created = static_cast<XnOperation*>(payload);
    *created = *op;                              // 逐字段照抄
    created->group = group;                      // 父引用由本入口确定
    created->number = nInGroup + 1;              // 工序号从 1 起
    created->seq = nInGroup;                     // 顺序号 = 组内现有工序数
    *out = h;
    return XN_OK;
}

// ── 生成一条 Operation 的刀路 ──────────────────────────────────────────────
//
// **降级点**：`XN/Setup/Setup.h:414-415` 说"全部策略共用本入口，靠
// `op->strategy` 分派"（同处 `:416-425` 已如实登记本入口**整体降级**），
// 但**本层不得跨层分派**：L6 的统一入口
// `XnStrategy_Run` 属 `XN/Strategy/Strategy.h`（L6），而 **L5 → L6 是向上
// 依赖**（`00 篇` §3：依赖只向下），本层**不得**直接调用它。
//
// ⚠️ **rev4（2026-10-23，文档事实订正，D-261）**：本块原写「……且该入口本身
// 尚无实现」⇒ **该陈述已过期**：L6 的统一入口 `XnStrategy_Run` **已完整实现**
// （2026-10-19 rev1 起）⇒ **本入口仍降级的真实理由是「L5 → L6 是向上依赖」**
// （违反"依赖只向下"）⇒ **分派落在 L11**（向下依赖，合法）⇒ 见台账 **D-261 ③②**。
//
// ⚠️ **rev5（2026-10-23，W300 单③）**：分派机制**已冻结**，落在 **L11** 的
// `XnWorkflow_Dispatch`（`XN/Plan/Workflow.h`）⇒ 本块"机制未冻结"的说法**已过期**；
// 本入口**仍保持桩**（理由改为"跨层"：L5 不得直接调 L6）。
//
// **参数校验已真实实现**：分区、工序句柄、Arena 出参全部在此拦下。
//
// 接上 XK 与 L6 之后要做的事：取 `op->strategy` 的注册项 → 由注册表回调
// 取得族实现 → 传入通用参数与族选项生成刀路 → 非空 `stock` 时按**预测**
// 结果就地更新残料（更新后 `predicted` 置 1，见 `Setup.h` 更新纪律）。
XnStatus XnOperation_Generate(int32_t part, XnHandle op, XnArena* arena,
                              XnToolpath** out, XnStockModel* stock)
{
    if (part < 0 || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = resolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    void* opPayload = nullptr;
    const XnStatus stOp = lookupPayload(p, op, XN_STORE_OPERATION, &opPayload);
    if (stOp != XN_OK) {
        return stOp;                             // XN_STALE_HANDLE
    }
    (void)stock;                                 // 残料预测更新随策略分派一并落地
    return XN_NOT_IMPLEMENTED;                   // 缺 L6 策略分派机制
}
