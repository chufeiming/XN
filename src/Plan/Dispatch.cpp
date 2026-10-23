/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Dispatch.cpp
 *  模块:   plan（L11 工艺规划） / dispatch（工序分派）
 *  职责:   按策略键把一道工序分派到 L6 的策略族并生成刀路（**L11 → L6 的分派面**）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **分派为什么落在 L11**：L11 → L6 是**向下依赖**（合法，`CMakeLists.txt`
 *      的 `xn_plan DEPENDS xn_strategy xn_setup`），而 L5 → L6 是**向上依赖**
 *      ⇒ 破它要改"依赖只向下"铁律（`tools/depscan.py` 强制）⇒ 代价与收益不成
 *      比例 ⇒ **分派落在 L11**（台账 D-261 ③② / D-262 ④ 裁决 ② 与裁决 4）。
 *      ⇒ 后果：**L5 的 `XnOperation_Generate` 保持桩**（行为一字未改，只改其
 *      公共头注释），本层提供**纯追加**的新分派入口。
 *
 *      **经注册表取族实现，不直接 include 族头**（21 篇 §5 第 4 条：Component
 *      之间互不依赖，必要时经 **Core 机制中介（如策略注册表、事件总线）**）：
 *      本文件**只 include L6 的公共头**（`strategy/strategy`）⇒ 族实现经**策略
 *      注册表**（`XnStrategy_Find` / `XnStrategy_AskDesc` / `XnStrategy_Run`）取
 *      ⇒ **D005**（核心/上层不得 include 族头）不判红，且**族清单不落到本层**
 *      ⇒ 新增一族**不改本文件**（与 L6 的"新增族只加一个 .cpp"同纪律）。
 *
 *      **分派是三段式**：① **预检**（零写入：请求自证、族存在性、布局自证、
 *      分区归属）⇒ ② **分派**（交 L6 的统一入口，它按"键 → 族实现"分派）⇒
 *      ③ **出参保存-还原**（失败时 `*out` **逐字节未改写**）。**失败期不自动
 *      修正运动、不填诊断、绝不产出假坐标**（两段式失败契约）。
 *
 *      **失败语义分层（不可合并）**：① **非法请求**（族不存在 / 布局不自证 /
 *      未绑分区 / 空指针 / 版本错配）⇒ `XN_BAD_PARAM`；② **属别的分区**（与
 *      "悬空"是**两种病因**，D-58 / D-69）⇒ `XN_WRONG_PARTITION`；③ **悬空**
 *      ⇒ `XN_STALE_HANDLE`（原样传播）。**把 ① 报成 ② 或 ③ 会让宿主分不清
 *      "调用方写错了"与"实体没了"** ⇒ 本实现**逐病因分流**，不合并。
 *
 *      **"族选项只能由宿主填"**：`XnParamDesc[]` 的 `offset` **无宽度信息**、
 *      且全仓**无**"按参数表构造 opts"的既有代码 ⇒ 本层**不替宿主消除"要填
 *      哪个族结构体"这一负担** ⇒ 宿主仍须按目标族填对应结构的 `opts`。
 *
 *      **清根族的残料来源闸门当前在族内不可兑现**：该闸门依赖的判据是**层内
 *      符号、不在公共头** ⇒ L11 **调不到** ⇒ 本层**不做**该闸门 ⇒ **不伪装
 *      成已兑现**（缺口已在台账登记为待裁项）。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、core/thread、
 *           motion/toolpath（**IR 数据契约面**，00 篇 §3.0 例外）、
 *           setup/setup、strategy/common、strategy/strategy、plan/workflow
 *  导出:   XnWorkflow_Dispatch
 *  不变量: 失败时 `*out` **逐字节未改写**（本层的**独立保证**：保存-还原，
 *          **不依赖** L6 的当前行为）；分派目标**只由请求的策略键决定**；
 *          族实现**只经策略注册表取**（本文件不持有任何族符号）；
 *          本层**不改写**任何工艺参数、**不产出假坐标**
 *  线程:   partition-confined（调用线程须已绑定 `req->part` 所在的分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev1  W300 单③：初版（**L11 → L6 的工序分派入口**）。
 *                    **纯追加**：既有层内符号与既有入口**逐字未动** ⇒ 既有
 *                    行为零变化；L5 的 `XnOperation_Generate` **保持桩**。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Plan/Workflow.h"

#include <string.h>

namespace {

/// 读选项结构体的首字段（**布局自证**用；`memcpy` 规避别名假设）。
///
/// @note 与 L6 的同名助手**同实现**（`src/Strategy/Strategy.cpp`）：首字段
///       `structSize` 是族选项结构的**版本号打头**，读它即读布局声明。
/// @note **读的是调用方给的缓冲**：缓冲至少 4 字节是**调用方的责任**
///       （与 L6 的同一约定：布局自证只证明"布局对得上"，不证明"块够大"）。
int32_t sReadStructSize(const void* opts)
{
    int32_t v = 0;
    memcpy(&v, opts, sizeof(v));
    return v;
}

} // namespace

// ── 工序分派：按策略键分派到 L6 的族并生成刀路 ──────────────────────────────
extern "C" XnStatus XnWorkflow_Dispatch(const XnWfDispatchReq* req)
{
    // ── ① 预检（零写入；任何一条不过即失败，`*out` 逐字节未改写）────────────
    if (req == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnWfDispatchReq))) {
        return XN_BAD_PARAM;              // 版本错配：不是本层的请求
    }
    if (req->part < 0) {
        return XN_BAD_PARAM;              // 请求未绑定分区
    }
    if (req->out == nullptr || req->arena == nullptr || req->opts == nullptr ||
        req->strategy == nullptr) {
        return XN_BAD_PARAM;
    }
    if (XnHandle_Valid(req->op) == 0) {
        return XN_BAD_PARAM;              // 工位未绑分区：句柄不带分区归属
    }

    /* 分区即锁域：调用线程必须绑在请求声明的分区上。
     * @note **"未绑分区"与"绑到别的分区"是两种病因**：前者是**调用方还没准备
     *       好**（非法请求 ⇒ `XN_BAD_PARAM`），后者是**调用方分区用错了**
     *       （⇒ `XN_WRONG_PARTITION`，D-58 / D-69）。合并二者会让宿主分不清
     *       "忘了绑定"与"用错了分区"。 */
    XnPartition* bound = nullptr;
    const XnStatus stBound = XnThread_Current(&bound);
    if (stBound != XN_OK) {
        return stBound;                   // 原样传播
    }
    if (bound == nullptr) {
        return XN_BAD_PARAM;              // 工位未绑分区：调用线程未绑定任何分区
    }
    int32_t boundId = 0;
    const XnStatus stBoundId = XnThread_PartitionId(bound, &boundId);
    if (stBoundId != XN_OK) {
        return stBoundId;                 // 原样传播
    }
    if (boundId != req->part) {
        return XN_WRONG_PARTITION;        // 绑到的分区不是请求声明的那个
    }
    if (XN_HANDLE_PARTITION(req->op) != req->part) {
        return XN_WRONG_PARTITION;        // 工位属别的分区（与"悬空"是两种病因）
    }

    /* 族存在性：**经策略注册表取**（不直接 include 族头 —— D005）。
     * @note "族不存在"（键未登记）与"键本身非法"（空 / 超长 / 非 ASCII）**都是
     *       非法请求** ⇒ 统一报 `XN_BAD_PARAM`；**资源类失败**（配额 / OOM）
     *       **原样上抛**，不降级成"参数非法"（那会把"机器满了"说成"你写错了"）。 */
    XnHandle strat = XN_HANDLE_NULL;
    const XnStatus stFind = XnStrategy_Find(req->strategy, &strat);
    if (stFind == XN_STRAT_FAULT || stFind == XN_BAD_PARAM) {
        return XN_BAD_PARAM;              // 族不存在 / 键非法
    }
    if (stFind != XN_OK) {
        return stFind;                    // 资源类失败：原样上抛
    }

    /* 布局自证：族选项的首字段 `structSize` 必须等于该族登记时的 `optsSize`
     * （**不做静默重解释** —— 传错布局若被默许，读到的就是别人的字段）。
     * @note 这是**本层自己的**预检（不依赖 L6 的同一道判据）：本层要对
     *       "布局不自证 ⇒ 非法请求"给出**可承诺的**契约。 */
    XnStrategyDesc desc;
    memset(&desc, 0, sizeof(desc));
    const XnStatus stDesc = XnStrategy_AskDesc(strat, &desc);
    if (stDesc != XN_OK) {
        return stDesc;                    // XN_STALE_HANDLE / XN_WRONG_PARTITION：原样
    }
    if (sReadStructSize(req->opts) != desc.optsSize) {
        return XN_BAD_PARAM;
    }

    // ── ② 分派（交 L6 的统一入口：它按"键 → 族实现"分派）────────────────────
    /* 出参保存-还原：**失败时 `*out` 逐字节未改写**是**本层的独立保证**
     * ⇒ 不依赖 L6 的当前行为（L6 亦承诺失败不写出参）。 */
    XnToolpath* saved = *req->out;
    const XnStatus st = XnStrategy_Run(req->part, strat, req->op, req->common,
                                       req->opts, req->arena, req->stock, req->out);

    // ── ③ 出参还原（仅失败路径；成功路径保留族写出的刀路）────────────────────
    if (st != XN_OK) {
        *req->out = saved;
    }
    return st;
}
