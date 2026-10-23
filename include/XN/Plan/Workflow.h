/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Workflow.h
 *  模块:   plan（L11 工艺规划） / workflow（工序编排）
 *  职责:   工序的排序键、约束检查、抑制与条件跳过
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L11 属 Component，不进 `xn_core`**（21 篇 §3.2）：工序编排携带工艺
 *      语义（先粗后精、留量、顺序），是**可变的业务资产**；进核心会被模板
 *      与编排规则的演化绑架 ABI 冻结。
 *
 *      **排序键是三级且第一级是硬约束**（12 篇 §3.1）：装夹序 `Setup.seq` →
 *      组序 `Group.seq` → 工序序 `Operation.seq`。**不同装夹不能混排**——
 *      这不是偏好，是物理事实：一次装夹是一次坐标与夹具的绑定，把两个装夹
 *      的工序交错排在一起，生成的 NC 在机床上根本装不上。
 *
 *      **约束检查是"有限能力"，不是通用 CSP**（12 篇 §3.1 的表）：残料依赖、
 *      刀具冲突、机床能力、毛坯余量四类。**刻意不做通用排程优化**
 *      （遗传算法 / 模拟退火）：本领域的收益低、可解释性差——工艺人员不会
 *      采纳一个"最优解"却说不出理由的顺序，而**规则 + 人工微调**是工业界
 *      的实际做法（12 篇 §3.1 末段）。XN 尊重这一点：引擎负责保证"这样排
 *      不会撞刀、不会超刀具额定"，**不负责替人思考**（12 篇 §7）。
 *
 *      **抑制与跳过必须保留参数**（12 篇 §3.2）：`enabled = 0` 只是"这次
 *      不生成刀路"，**不是**"删掉工序"。参数正是工艺资产（12 篇 §1 第 2 条），
 *      恢复时丢参数等于让几个月调出来的工艺归零。本层的抑制入口因此
 *      **只动标志位，不触碰任何参数**——这是本头最硬的一条纪律。
 *
 *      **检查结果必须能区分"没查"与"查过没问题"**：残料依赖一类判据需要
 *      残料模型的**区域级**余量查询，而 L5 当前只提供统计量（见"待新增
 *      契约"注记）。故报告里单列**未判定计数**——把"查不出"报成"没问题"
 *      是本仓明令禁止的假绿（01 篇 §2.3 纪律三）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、tool/tool、machine/machine、
 *           motion/toolpath（**IR 数据契约面**，00 篇 §3.0 例外）、
 *           setup/setup、**strategy/common**、plan/template
 *  导出:   XnWfConstraint、XnWfSeverity、XnOpCondition、
 *          XnOpSkip、XnSkipSet、XnOpRequirement、XnOpOrderItem、XnOpOrder、
 *          XnWfViolation、XnWfReport、XnStationPlanEntry、XnOpPathPair、
 *          XnStationGap、**XnWfDispatchReq**、
 *          XnWorkflow_Order / _Check / _SetEnabled /
 *          _SetSkip / _Evaluate / _PlanStations / _AssembleStations /
 *          _ReportStationGaps / **_Dispatch**
 *          （`XnSkipReason` **自本头迁至 `setup/setup`**：见下方 rev2 注记）
 *  不变量: 排序结果中**同一装夹的工序连续**（不同装夹不混排）；
 *          抑制/跳过**不改变任何工艺参数**（只改标志与跳过原因）；
 *          报告中每条违反都带定位下标与严重级；未判定的约束**单列计数**，
 *          不计入"无违反"；
 *          **工位计划**：工位号按**装夹顺序**连续编号（0 起），同一装夹的工序
 *          **同号**；计划**只出元数据**（不改 IR、不替调用方打标）
 *          **工位装配**：拼接顺序**由本层定**（与工位计划**同一排序口径**）⇒
 *          调用方不能自行决定工序先后；**每个产出的工位恰好一个** `XN_LINK_STATION`
 *          **标记**（标记的出现序 == 工位号，0 起），且**只改那一条 `link`**、
 *          其余 Move 字段**逐位原样搬运**；
 *          **工位缺口对账**：**只报告、绝不代偿**（不改刀路、不补标记、不重排工位）；
 *          工位归属与工位号**复用**计划 / 装配的**同一份**口径 ⇒ 报出的 `station`
 *          是**计划工位号**（0 起），**不是**标记出现序；**缺口为零是合法结果**
 *          （`XN_OK` + `*n == 0`）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev8  W300 单③：**新增工序分派入口**（`XnWfDispatchReq` +
 *                    `XnWorkflow_Dispatch`，**+2 条 ABI**）——**L5 → L6 的策略
 *                    分派机制落在 L11**（台账 D-261 ③② / D-262 ④ 的裁决 ② 与
 *                    裁决 4）。**只追加**：既有类型与入口**逐字未动** ⇒ 既有
 *                    契约零变化。
 *                    ① **为什么落 L11**：L11 → L6 是**向下依赖**（合法，
 *                       `CMakeLists.txt` 的 `xn_plan DEPENDS xn_strategy`），
 *                       而 L5 → L6 是**向上依赖** ⇒ 破它要改"依赖只向下"铁律
 *                       （`tools/depscan.py` 强制）⇒ 代价与收益不成比例。
 *                    ② **经注册表取族实现**（21 篇 §5 第 4 条：Component 之间
 *                       互不依赖，必要时经 Core 机制中介）：本头**不 include
 *                       任何族头**（D005）⇒ 族实现经 L6 的**策略注册表**取。
 *                    ③ **L5 的 `XnOperation_Generate` 保持桩**（行为一字未改，
 *                       只改其公共头注释）——分派在 L11，**不因本单而解冻**。
 *      2026-10-21  rev7  W159（rev1 + rev2）：**装配层补写 `XnMove.tool`（T 号）**
 *                       ＋ **刀具查号两病因可分**（**只改注释** ⇒ 零 ABI；既有 `@note` /
 *                       `@retval` 的**语义**逐字未动）——① **`@note` 解冻**：`tool` 在
 *                       **原值为 0** 时由装配层补写**本工序的刀号**（原值非 0 者
 *                       **一律不改写** ⇒ CL 读入器 / 宿主已注入的刀号不受影响；查不到
 *                       ⇒ 不写、保持 0 = 「不换刀」、**不臆造**）；② **两病因可分**：
 *                       「**刀具实体已删**」⇒ 不写不失败；「**调用方分区用错了**」⇒
 *                       **报 `XN_WRONG_PARTITION`**（**兑现**下方 `@retval` 的**既有**
 *                       承诺，**不是新增契约**）⇒ 失败在**预检遍**（零写入）⇒ `out`
 *                       **逐字节未改写**。附：rev1 的 `@note` 解冻**曾未**记入本变更表
 *                       ⇒ 由负责人**补记**（如实登记，不隐去）。
 *      2026-10-21  rev6  W152：追加**工位缺口对账**契约（`XnStationGap` +
 *                       `XnWorkflow_ReportStationGaps`）——**只报告、绝不代偿**的
 *                       **只读**入口：报告哪些**计划工位一条 Move 都不产** ⇒ 其
 *                       `XN_LINK_STATION` **标记缺失** ⇒ **标记出现序号与计划工位号
 *                       错位**（写出器 / 仿真按**标记出现序**取 G54 族 ⇒ 后一个工位的
 *                       档位会被配给前一个工位的刀位 ⇒ 坐标系与实际装夹**反过来**）。
 *                       **工位归属与工位号复用**计划 / 装配的**同一份**实现
 *                       （`sCollectStationRecs` / `sSortStations`）⇒ **口径必然一致**。
 *                       **只追加**：既有类型与入口逐字未动 ⇒ 零布局变化。
 *                       ⚠️ **零消费者**（负责人登记）：本波**无生产调用方**（消费路径
 *                       在宿主侧）⇒ **不是"功能已交付"**。
 *      2026-10-21  rev5  W125：追加**工位程序装配**契约（`XnOpPathPair` +
 *                       `XnWorkflow_AssembleStations`）——**"多工序 → 一条 IR"的拼接层
 *                       落地**：把多道工序的刀路按**装夹顺序**拼成一条 IR，并在每个
 *                       **工位的第一条 Move** 上打 `XN_LINK_STATION`。
 *                       **只追加**：既有类型与入口逐字未动 ⇒ 零布局变化。
 *                       **新增 include**：`XN/Motion/Toolpath.h`（**IR 数据契约面**，
 *                       00 篇 §3.0 的 L5..L12 例外）——新结构含 `XnToolpath*` 字段、
 *                       新入口含 `XnToolpath*` 出参 ⇒ **必须**可见；按 L015 的层升序
 *                       放在 `machine/machine`（L3）与 `setup/setup`（L5）之间。
 *      2026-10-21  rev4  **订正 rev3 的三处遗漏**（**零 ABI、零行为变化**——布局与
 *                       语义一个未动，只补注释与 `@retval`）：① **`@retval` 未列
 *                       `XN_OVERFLOW`**——实现按**两段式失败契约**在 `cap` 不足时必报
 *                       `XN_OVERFLOW` 且 **`nOut` 写出需求数**（对照 `Setup.h` 的同类
 *                       入口均已列）⇒ 补列；② **`@retval` 未列 `XN_WRONG_PARTITION`**
 *                       ——句柄**属别的分区**与**悬空**是**两种病因**（D-58 / D-69）⇒
 *                       补列；③ **`pad0` 注释写"保持 8 字节对齐"与实测不符**
 *                       （实测 `sizeof` = 20 / `alignof` = 4）⇒ 改为"**本结构按 4 字节
 *                       对齐**"。另补 `@note` 说明**"先问需求数"的用法**
 *                       （`out == NULL` 且 `cap == 0` ⇒ `XN_OVERFLOW` + 需求数，
 *                       与 L5 `XnSetup_EnumerateGroups` 及本文件 `XnWorkflow_Order` 同口径）。
 *                       ⚠️ **这三处遗漏是我派工单里的**（逐字给定的 `@retval` 写漏了）
 *                       ⇒ 组员**如实报出而未擅改**（正确处置）⇒ 由负责人补齐。
 *      2026-10-21  rev3  W122：追加**工位分段计划**契约（`XnStationPlanEntry` +
 *                       `XnWorkflow_PlanStations`）——**工位号由本层按装夹顺序
 *                       算**，调用方**不得自行编号**（自行编号会把"装夹顺序"与
 *                       "刀路顺序"搞混 ⇒ 写出的坐标系与实际装夹反过来 ⇒ 过切）。
 *                       **只追加**：既有类型逐字未动 ⇒ 零布局变化。
 *      2026-10-19  rev1  初版（阶段一：L11 工艺规划契约冻结；工艺规划组）
 *      2026-10-20  rev2  `XnSkipReason` 迁至 `setup/setup`（负责人裁决 D-42 附注）：
 *                       `skipReason` 字段落在 **L5** 的 `XnOperation` 上，而 L5 不得
 *                       依赖 L11 ⇒ 枚举须与字段同层可及。**既有枚举值逐值不变**
 *                       （0 / 1 / 2），仅追加新值 ⇒ 枚举即 ABI 的约束满足；
 *                       本头已 include `setup/setup`，故**源码兼容**，调用方无须改。
 *============================================================================*/
#ifndef XN_PLAN_WORKFLOW_H
#define XN_PLAN_WORKFLOW_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Plan/Template.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 约束类别（12 篇 §3.1 的四类）[EVOLVING]
typedef enum XnWfConstraint {
    XN_WFC_NONE       = 0,  ///< 哨兵：未分类（非有效记录）
    XN_WFC_RESIDUAL   = 1,  ///< 残料依赖：后序工序的加工区域须已被前序清除
    XN_WFC_TOOL       = 2,  ///< 刀具冲突：同一装夹内连续工序的换刀次数
    XN_WFC_MACHINE    = 3,  ///< 机床能力：策略所需能力（5 轴 / 测头）机床须支持
    XN_WFC_STOCKALLOW = 4   ///< 毛坯余量：工序留量须单调收敛
} XnWfConstraint;

/// 约束违反的严重级 [EVOLVING]
typedef enum XnWfSeverity {
    XN_WFSEV_INFO  = 0,  ///< 提示：工艺人员自行判断（不阻断）
    XN_WFSEV_WARN  = 1,  ///< 警告：偏离惯例，建议复核（不阻断）
    XN_WFSEV_ERROR = 2   ///< 错误：违反硬约束（会撞刀 / 会超额定），须人工处置
} XnWfSeverity;

/// 工序级条件（由模板的工序规格派生；条件不成立则跳过该工序）[EVOLVING]
typedef struct XnOpCondition {
    XnHandle op;   ///< 工序句柄
    XnCond   cond; ///< 判据（`dim` 为 `XN_COND_NONE` 表示无条件 ⇒ 恒执行）
} XnOpCondition;

/// 单条跳过判定 [EVOLVING]
typedef struct XnOpSkip {
    XnHandle     op;     ///< 工序句柄
    XnSkipReason reason; ///< 跳过原因
    const char*  detail; ///< 说明（借用视图；可空）
} XnOpSkip;

/// 跳过判定集合 [EVOLVING]
typedef struct XnSkipSet {
    int32_t         structSize; ///< 必须为 `sizeof(XnSkipSet)`；版本化打头
    int32_t         nItems;     ///< 条目数
    const XnOpSkip* items;      ///< 条目数组（借用视图，随 Arena）
} XnSkipSet;

/// 工序的机床能力需求（**由模板或宿主声明**，不由 `XnOperation` 携带）[EVOLVING]
typedef struct XnOpRequirement {
    XnHandle op;        ///< 工序句柄
    int32_t  need5Axis;  ///< 非 0 = 需五轴联动能力
    int32_t  needProbe;  ///< 非 0 = 需在机测头
    int32_t  needOrient; ///< 非 0 = 需主轴定向（M19；换刀前置位必需）
} XnOpRequirement;

/// 排序结果中的单个工序 [EVOLVING]
typedef struct XnOpOrderItem {
    XnHandle     op;         ///< 工序句柄
    XnHandle     tool;       ///< 刀具句柄
    int32_t      setupSeq;   ///< 所属装夹顺序（`XnSetup.seq`）
    int32_t      groupSeq;   ///< 所属组顺序（`XnGroup.seq`）
    int32_t      opSeq;      ///< 工序顺序（`XnOperation.seq`）
    int32_t      enabled;    ///< 0 = 被抑制（**参数仍保留**）
    XnSkipReason skipReason; ///< 跳过原因
} XnOpOrderItem;

/// 排序结果 [EVOLVING]
typedef struct XnOpOrder {
    int32_t             structSize; ///< 必须为 `sizeof(XnOpOrder)`；版本化打头
    int32_t             nItems;     ///< 条目数
    const XnOpOrderItem* items;     ///< 条目数组（借用视图，随 Arena）
} XnOpOrder;

/// 单条约束违反 [EVOLVING]
typedef struct XnWfViolation {
    XnWfConstraint kind;   ///< 约束类别
    XnWfSeverity  sev;     ///< 严重级
    int32_t       opIndex; ///< 涉及工序在排序结果中的下标（-1 = 全体）
    const char*   detail;  ///< 说明（借用视图）
} XnWfViolation;

/// 约束检查报告 [EVOLVING]
typedef struct XnWfReport {
    int32_t            structSize;  ///< 必须为 `sizeof(XnWfReport)`；版本化打头
    int32_t            nViolations; ///< 违反条数
    int32_t            nUndetermined;///< **未判定**的约束项数（不等于"无违反"）
    const XnWfViolation* violations; ///< 违反数组（借用视图，随 Arena）
} XnWfReport;

/**
 * @brief 按三级排序键排出一装夹的工序次序。[STABLE]
 * @param[in]  setup 装夹句柄。
 * @param[in]  arena Arena（结果数组在其中分配；由调用方持有并释放）。
 * @param[out] out   接收排序结果（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **排序键**：`Setup.seq` → `Group.seq` → `Operation.seq`（12 篇 §3.1）。
 *       键值相等时**按工序号升序**兜底——同一 `seq` 的两个工序若序值也相同，
 *       排序结果就依赖遍历顺序，那会让存档不可复现（违反 P6）。
 * @note **被抑制的工序仍出现在结果里**（`enabled = 0`），只是不参与生成。
 *       把它从排序里抹掉会让人看不出"这里原本有一道被跳过的工序"，
 *       而恢复时参数必须还在（12 篇 §3.2）。
 * @note **实现依赖 L5 的子节点枚举入口**（Setup→Group、Group→Operation 的
 *       列表查询）：**rev3 订正（W122）**——该缺口**已关闭**
 *       （`XnSetup_EnumerateGroups` / `XnGroup_EnumerateOperations` 已提供并
 *       实现；契约见 `include/XN/Setup/Setup.h:347-364/366-380`）。本注记此前仍写
 *       "未提供"，属**陈旧注记**（D-154 ① 的同类问题），本次一并订正。
 */
XnStatus XnWorkflow_Order(XnHandle setup, XnArena* arena, XnOpOrder** out);

/**
 * @brief 按四类约束检查一道工序次序。[STABLE]
 * @param[in]  setup 装夹句柄（提供机床与毛坯上下文）。
 * @param[in]  order 排序结果（可空 = 先按默认键排再检查）。
 * @param[in]  reqs  能力需求表（可空；给出各工序所需的机床能力）。
 * @param[in]  nReqs 能力需求表长度。
 * @param[in]  arena Arena（报告数组在其中分配；由调用方持有并释放）。
 * @param[out] out   接收检查报告（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **四类约束**（12 篇 §3.1）：残料依赖、刀具冲突、机床能力、毛坯余量。
 *       其中**残料依赖**当前**判不了**——它需要残料模型的区域级余量查询，
 *       而 L5 只提供统计量；此类判据计入报告的 `nUndetermined`，
 *       **不得**计入"无违反"（把"查不出"报成"没问题"是假绿）。
 * @note **留量单调收敛**判据读 `XnOperation.stockAllow`：同一装夹内沿排序
 *       方向，留量应不增（粗→半精→精）。偏离判**警告**不判错误——留量分配
 *       是工艺决策，引擎只提示不代决（12 篇 §7）。
 * @note **不做通用排程优化**：本入口不搜索"更优顺序"，只报告当前顺序的
 *       问题。理由见文件头——工艺人员不会采纳一个说不出理由的最优解。
 */
XnStatus XnWorkflow_Check(XnHandle setup, const XnOpOrder* order,
                           const XnOpRequirement* reqs, int32_t nReqs,
                           XnArena* arena, XnWfReport** out);

/**
 * @brief 抑制或恢复一道工序（**只改标志，保留全部参数**）。[STABLE]
 * @param[in] op      工序句柄。
 * @param[in] enabled 非 0 = 启用；0 = 抑制（不生成刀路，参数原样保留）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 句柄非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **本入口不得触碰任何工艺参数**：抑制 ≠ 删除。参数即工艺资产
 *       （12 篇 §1 第 2 条），恢复时丢参数等于让几个月调出来的工艺归零。
 *       12 篇 §3.2 的原文即"保留全部参数，跳过生成"。
 * @note 实现依赖 L5 的 Operation **写入口**（`enabled` 的回写当前**未提供**）；
 *       该缺口已列入待新增契约清单。
 */
XnStatus XnWorkflow_SetEnabled(XnHandle op, int32_t enabled);

/**
 * @brief 记录一道工序的跳过原因（**保留全部参数**）。[STABLE]
 * @param[in] op     工序句柄。
 * @param[in] reason 跳过原因（`XN_SKIP_NONE` = 取消跳过）。
 * @param[in] detail 说明文本（可空；借用视图；须为常量或长期存活）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 句柄非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 与抑制的区别：抑制是**人工**决定的（`enabled = 0`），跳过是**条件**
 *       判定出来的（12 篇 §3.2）。两者都**不改变参数**，恢复路径相同。
 * @note 跳过原因**必须留痕**：工序树上"这一道为什么没跑"是复盘与交班
 *       的高频问题；不留痕的结果是几个月后没人说得清。
 */
XnStatus XnWorkflow_SetSkip(XnHandle op, XnSkipReason reason, const char* detail);

/**
 * @brief 按上下文求值工序条件，得出逐工序的跳过判定。[STABLE]
 * @param[in]  setup 装夹句柄。
 * @param[in]  conds 工序条件表（可空 = 无条件可判）。
 * @param[in]  nConds 条件表长度。
 * @param[in]  ctx   求值上下文（可空 = 只判无条件项）。
 * @param[in]  arena Arena（结果数组在其中分配；由调用方持有并释放）。
 * @param[out] out   接收跳过集合（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针；**或本批新增覆盖的浮点字段为 NaN / ±Inf**
 *         （`ctx->stockDim`，以及条件表**数值维度**的 `cond.num`）——**形态非法**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **条件只取上下文属性**（材料 / 机床 / 毛坯类型 / 毛坯尺寸）：
 *       12 篇 §3.2 的例子是"仅当毛坯为棒料时才执行"。条件**不引入参数间
 *       耦合规则**——那会把模板变成一个求值顺序不可复现的规则引擎。
 * @note **求值只读**：本入口不改变任何工序状态；判定结果交由上层决定
 *       是否调用 `XnWorkflow_SetSkip` 落库（机制与决策分离，12 篇 §7）。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：入参是结构体指针
 *       ⇒ 浮点字段藏在签名之外 ⇒ `NaN` 让 `>=` / `<=` 判据**恒不成立**
 *       ⇒ **工序被静默跳过**（漏报 ⇒ 过切侧）。校验置于**任何落笔之前**
 *       ⇒ 失败时 `*out` 逐字节未改写。
 */
XnStatus XnWorkflow_Evaluate(XnHandle setup, const XnOpCondition* conds,
                              int32_t nConds, const XnResolveCtx* ctx,
                              XnArena* arena, XnSkipSet** out);

/// 工位分段计划条目（**元数据**：宿主据此给 IR 打 `XN_LINK_STATION` 标记）[STABLE]
typedef struct XnStationPlanEntry {
    int32_t structSize;   ///< 必须为 `sizeof(XnStationPlanEntry)`
    int32_t opIndex;      ///< 工序在**调用方给定列表**中的下标（0 起）
    int32_t station;      ///< 工位号（**按装夹顺序**连续编号，0 起；同一装夹的工序同号）
    int32_t isNewStation; ///< 1 = 本工序是该装夹的**第一道参与工序** ⇒ 此处要打标记；0 = 否
    int32_t pad0;         ///< 显式填充（ABI 保留位；**本结构按 4 字节对齐**，`sizeof` = 20）
} XnStationPlanEntry;

/**
 * @brief 计算**工位分段计划**：按**装夹顺序**给工序分组并编号。[STABLE]
 * @param[in]  part 分区号（>= 0）。
 * @param[in]  ops  工序句柄数组（**调用方给定参与顺序**；本层按装夹顺序重排后编号）。
 * @param[in]  nOps 数组长度（>= 0）。
 * @param[out] out  接收计划条目数组（**可空** = 只取 `nOut`）。
 * @param[in]  cap  `out` 的容量（条）。
 * @param[out] nOut 接收**实际写入**的条数（**可空**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`part < 0` / `nOps < 0` / `out == NULL` 而 `cap > 0` /
 *         `cap < 0` / 句柄**悬空**）。
 * @retval XN_WRONG_PARTITION 句柄**属于别的分区**（与"悬空"是**两种病因**，D-58 / D-69）。
 * @retval XN_OVERFLOW `cap` 不足 ⇒ **`nOut` 写出需求数**（两段式失败契约）⇒
 *         `out` 的其余内容**逐字节未改写**。
 * @note **工位号由本层算，调用方不得自行编号**——自行编号会把"装夹顺序"与"刀路顺序"
 *       搞混（W118 的危害实例：偏 120.0 mm ⇒ 过切）。
 * @note **"先问需求数"的用法**：`out == NULL` 且 `cap == 0` ⇒ 返回 **`XN_OVERFLOW`**
 *       且 `nOut` 给出需求数（与 L5 `XnSetup_EnumerateGroups` 及本文件 `XnWorkflow_Order`
 *       的既有口径**同口径**）⇒ 调用方据此预分配再取。
 * @note **本入口只出元数据，不改 IR**：调用方按 `isNewStation` 在自己拼出的 IR 的
 *       对应位置打 `XN_LINK_STATION`（打标动作在调用方，因为"多工序 → 一条 IR"的
 *       拼接层尚不存在）。
 */
XnStatus XnWorkflow_PlanStations(int32_t part, const XnHandle* ops, int32_t nOps,
                                 XnStationPlanEntry* out, int32_t cap, int32_t* nOut);

/// 工序 ↔ 刀路的**一一对应**项（装配工位程序用）[STABLE]
typedef struct XnOpPathPair {
    int32_t      structSize; ///< 必须为 `sizeof(XnOpPathPair)`
    XnHandle     op;         ///< 工序句柄
    XnToolpath*  path;       ///< 该工序的刀路（**借用视图**；**可空** = 该工序不产 Move）
} XnOpPathPair;

/**
 * @brief 装配**工位程序**：把多道工序的刀路按**装夹顺序**拼成**一条** IR，
 *        并在每个**新工位的第一条 Move** 上打 `XN_LINK_STATION` 标记。[STABLE]
 * @param[in]  part  分区号（>= 0）。
 * @param[in]  items 工序 ↔ 刀路的一一对应数组（**长度 = 工序数**）。
 * @param[in]  nItems 数组长度（>= 0）。
 * @param[out] out   接收装配结果（**调用方预建的空刀路**；本入口往里 append）。
 * @param[in]  arena Arena（用于装配过程中的临时分配；**可空**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @note **拼接顺序由本层定**（装夹序 → 组序 → 工序序 → 工序号 → 调用方下标）
 *       ⇒ 调用方**不能**自己决定工序先后 ⇒ 也就**不能**把工位编号搞反。
 * @note **只改 `link` 与（必要时）`tool`**：除"每个新工位的第一条 Move"的 `link` 被置为
 *       `XN_LINK_STATION` 外，**不改动任何 Move 的任何其它字段**（坐标、刀轴、进给、
 *       转速、补偿……一律**原样搬运**）；**唯一的另一个例外**是 `tool`（T 号）：当它
 *       **原值为 0** 时**补写**本工序的刀号（`XnOperation.tool` ⇒ `XnTool.number`），
 *       **原值非 0 者一律不改写**（⇒ CL 读入器 / 宿主已注入的刀号**不受影响**）；
 *       **查不到刀号时不写**（保持 0 = "不换刀"，**不臆造**）。
 * @note **刀具查号的两种病因可分（rev2，W159）**：「**刀具实体已删**」⇒ **不写、
 *       不失败**（保持 `tool = 0` = 「不换刀」，**不臆造**）；「**调用方分区用错了**」
 *       ⇒ **本入口报 `XN_WRONG_PARTITION`**（**兑现**下方 `@retval` 的**既有**承诺，
 *       **不是新增契约**）⇒ 失败发生在**预检遍**（零写入）⇒ `out` **逐字节未改写**。
 * @note **本入口不改 IR 的既有语义**：它只做"拼接 + 打标"，不做连刀、不做平滑、
 *       不做坐标变换（**`tool` 的补写不属于"改语义"**：它只**填上** IR 本该携带、
 *       而此前恒为 0 的"Move → 刀"绑定，**不改写**任何既有值）。
 *
 * @note **追加说明（W125 组员补；上文派工原文一字未动）**：
 *       ① **标记落点 = 该工位在装配结果里的**第一条 Move**（不限于该工位的**第一道
 *          工序**）——若该工位的首道工序刀路为空（`path == NULL` / `Count == 0`），
 *          标记顺延到该工位的**下一条**实际 Move；只有当**整个工位不产任何 Move**
 *          时该工位才**无标记**（此时也**不会**把标记打到别工位的刀位上）。
 *          **理由**：`XN_LINK_STATION` 的语义是"工位序号 = 该标记的出现序号，0 起"
 *          ⇒ 标记的出现序必须**等于**工位号 ⇒ 工位 0 也**必须**带标记，否则写出器
 *          会在错误的坐标系上切 G54 族（过切侧）。
 *       ② **`items[i].structSize`**：接受 `0`（**未设置**，视同当前版本）或
 *          `sizeof(XnOpPathPair)`；**其它值** ⇒ `XN_BAD_PARAM`（真正的版本错配）。
 *       ③ **落笔遍只可能因 Arena 配额不足而中止** ⇒ 此时 `out` **可能已含部分 Move**
 *          （**半写**）——这是 IR 层 `XnToolpath_Push` 的**既有语义**，本入口**不**
 *          新增回滚机制（不越权改 IR 层口径）。
 * @retval XN_BAD_PARAM 参数非法（`part < 0` / `nItems < 0` / `items == NULL` /
 *         `out == NULL` / 句柄**悬空**或为空 / `structSize` 错配 / 工序数超本层
 *         固定上限且未提供 `arena`）。
 * @retval XN_WRONG_PARTITION 句柄**属于别的分区**（与"悬空"是**两种病因**，D-58 / D-69）。
 * @retval XN_OOM Arena 配额不足（`arena` 为空时**不**出现）。
 * @note **订正**：`XnWorkflow_PlanStations` 的 `@note` 里"拼接层尚不存在"一句
 *       **已被本入口取代**——拼接与打标现由本层完成，调用方**不再**需要自己拼 IR。
 */
XnStatus XnWorkflow_AssembleStations(int32_t part, const XnOpPathPair* items, int32_t nItems,
                                     XnToolpath* out, XnArena* arena);

/// 计划工位与 IR 标记的**缺口**记录（**只报告，不代偿**）[STABLE]
typedef struct XnStationGap {
    int32_t structSize; ///< 必须为 `sizeof(XnStationGap)`；版本化打头
    int32_t station;    ///< 计划工位号（0 起）
    int32_t opIndex;    ///< 该计划工位所属的工序下标（>= 0）
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
} XnStationGap;

/**
 * @brief 对账「计划工位」与 IR 的 `XN_LINK_STATION` 标记：**报告**哪些计划工位**没有产出
 *        任何 Move**（⇒ 其标记缺失 ⇒ 标记出现序号与计划工位号**错位**）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  req  工序 / 刀路对（`XnOpPathPair`；**长度 = `nReq`**）。
 * @param[in]  nReq `req` 的长度（元素数；>= 0）。
 * @param[out] buf  接收缺口记录（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap  `buf` 的容量（元素数；**0** = 只取缺口数）。
 * @param[out] n    接收缺口数（成功时为已写入数；溢出时为**需求数**；**不可空**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法（空指针 / `cap < 0` / `structSize` 不符）。
 * @retval XN_WRONG_PARTITION 句柄或模型不属本分区。
 * @retval XN_STALE_HANDLE 句柄悬空（**原样传播**）。
 * @retval XN_OOM 内部工作区（临时 Arena）配额不足。
 * @note **本入口只报告，绝不代偿**：它**不改**任何刀路、**不补**标记、**不**重排工位 ⇒ 修不修
 *       由宿主决定（宿主可以自行补一条 `XN_LINK_STATION` 标记，或重排计划）。
 * @note **缺口为零是合法结果**（`XN_OK` + `*n == 0`）⇒ **不得**把它读成"检查失败"。
 * @note **口径必须与写出器/仿真一致**：工位归属按 IR 的 `XN_LINK_STATION` 标记**出现序**
 *       ⇒ 本入口报出的 `station` 是**计划工位号**，而写出器取档用的是**标记序** ⇒ 两者的
 *       错位正是本入口要暴露的东西 ⇒ **不要**把 `station` 写成"标记序"。
 * @note **零消费者（2026-10-21，负责人登记）**：本入口在本波**无生产调用方**（其消费路径是
 *       宿主侧的对账）⇒ **不是"功能已交付"**。
 * @note **`opIndex` 的口径**：该工位**第一道参与工序**在 `req` 数组中的下标（与
 *       `XnStationPlanEntry.opIndex` **同口径**：即该工位 `isNewStation = 1` 的那条）
 *       ⇒ 定位到"哪个工位的哪道工序没出刀路"。
 * @note **"先问需求数"的用法**：`buf == NULL` 且 `cap == 0` ⇒ 返回 **`XN_OVERFLOW`** 且
 *       `*n` 给出**需求数**（与本文件 `XnWorkflow_PlanStations` / `XnWorkflow_Order` 的
 *       既有口径**同口径**）⇒ 调用方据此预分配再取。
 * @note **布局事实**：本结构 `sizeof` = 16 / `alignof` = 4（四个 `int32_t`）⇒ `pad0` 的
 *       "保持 8 字节对齐"是**沿用全仓 `pad0` 的统一措辞**，**实测对齐为 4 字节**
 *       （本头 rev4 ③ 对 `XnStationPlanEntry` 有**同款订正**先例）。
 */
XnStatus XnWorkflow_ReportStationGaps(int32_t part, const XnOpPathPair* req, int32_t nReq,
                                      XnStationGap* buf, int32_t cap, int32_t* n);

/// 工序分派请求（**L11 → L6 的分派面**：本层唯一的策略分派入口契约）[STABLE]
///
/// @note 本结构体是**输入契约**（调用方填、实现方只读）⇒ 实现**逐字段读**、
///       **不回填、不改写**（两段式失败契约）。
/// @note **两个"策略"不是同一件东西**：`strategy` 是**分派目标**（**策略键**）；
///       `XnOperation.strategy`（L5 的**持久关联**）是**分区实体句柄** ⇒ 宿主若
///       要按工序自身的策略分派，取 `XnStrategy_AskDesc` 的 `desc.key`
///       （**借用视图**，进程级寿命）填进 `strategy` 即可。
typedef struct XnWfDispatchReq {
    int32_t              structSize; ///< 必须为 `sizeof(XnWfDispatchReq)`；版本化打头
    int32_t              part;       ///< 所属分区号（>= 0）
    const char*          strategy;   ///< 策略键（如 "rough_zlevel"）；**分派目标**
    XnHandle             op;         ///< 工序句柄（几何 / 刀具 / 留量上下文）
    const void*          opts;       ///< 族特有选项（首字段 `structSize` == 该族 `optsSize`）
    const XnStratCommon* common;     ///< 跨族通用参数（**可空** = 引擎默认）
    XnArena*             arena;      ///< Arena（刀路在其中分配）
    XnStockModel*        stock;      ///< 残料模型（**可空**；见入口的 @note）
    XnToolpath**         out;        ///< 接收刀路（**借用视图**，随 Arena 生命周期）
} XnWfDispatchReq;

/**
 * @brief 工序分派：按策略键把一道工序分派到对应的 L6 策略族并生成刀路。[STABLE]
 * @param[in] req 分派请求（`XnWfDispatchReq`；**逐字段读，不回填**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM **非法请求**（`req == NULL` / `req->structSize` 不符 /
 *         `req->part < 0`（请求**未绑定分区**）/ `req->out` 或 `req->arena` 或
 *         `req->opts` 或 `req->strategy` 为空 / **族不存在**（策略键未登记，
 *         或键本身非法）/ **`opts` 的 `structSize` 与该族 `optsSize` 不符** /
 *         **工位未绑分区**（**调用线程未绑定任何分区**，或工序句柄**不带分区
 *         归属**——两者都是"还没准备好"，故同报"非法请求"；与"绑到了**别的**
 *         分区"＝ `XN_WRONG_PARTITION` 是**两种病因**））。
 * @retval XN_WRONG_PARTITION 工序句柄**属于别的分区**（与"悬空"是**两种病因**，
 *         D-58 / D-69）。
 * @retval XN_STALE_HANDLE 工序句柄悬空（**原样传播**）。
 * @retval XN_NOT_IMPLEMENTED 目标族在本构建**尚无族实现**，或几何未接入
 *         （**原样传播** L6 的诚实桩；本层**不产出假坐标**）。
 * @retval XN_STRAT_EMPTY_REGION 加工区域为空（族级判定，**原样传播**）。
 * @retval XN_STRAT_UNREACHABLE 区域不可达（族级判定，**原样传播**）。
 * @retval XN_STRAT_TOL_NOT_MET 离散公差严于几何能力（族级判定，**原样传播**）。
 * @retval XN_STRAT_GOUGE_PREDICT 自检预判过切（**MILD，可继续**；原样传播）。
 * @retval XN_STRAT_FAULT 策略执行失败（族级判定，**原样传播**）。
 * @retval XN_OOM 内存不足或超出 Arena 配额（**原样传播**）。
 * @retval XN_OVERFLOW 容量或数值溢出（**原样传播**）。
 * @note **分派落在 L11 是依赖方向的必然结果**：L11 → L6 是**向下依赖**（合法）；
 *       L5 → L6 是**向上依赖**（违反"依赖只向下"，`tools/depscan.py` 强制）
 *       ⇒ 故 L5 的 `XnOperation_Generate` **保持桩**，分派入口在本层。
 * @note **经注册表取族实现，不直接 include 族头**（21 篇 §5 第 4 条：Component
 *       之间互不依赖，必要时经 Core 机制中介）：本层只经 L6 的**策略注册表**
 *       （`XnStrategy_Find` / `XnStrategy_AskDesc` / `XnStrategy_Run`）取族实现
 *       ⇒ **本头与本实现都不 include 任何族头**（D005）。
 * @note **族选项只能由宿主填**：`XnParamDesc[]` 的 `offset` **无宽度信息**、且
 *       全仓**无**"按参数表构造 opts"的既有代码 ⇒ **本入口不替宿主消除"要填
 *       哪个族结构体"这一负担** ⇒ 宿主仍须按目标族填对应结构的 `opts`。
 * @note **清根族的残料来源闸门当前在族内不可兑现**：该闸门依赖的判据（残料来源
 *       可信度三态判定）是**族内符号、不在公共头** ⇒ L11 **调不到** ⇒ 本入口
 *       **不做**该闸门 ⇒ **不伪装成已兑现**（缺口已在台账登记为待裁项）。
 * @note **两段式失败契约**：失败期**不改写出参**（`*out` **逐字节未改写**）、
 *       **不自动修正运动**、**不填诊断**；**禁假坐标糊桩**（族返回未实现时
 *       **原样传播**，绝不以假坐标产出"看起来像刀路"的结果）。
 * @note **`*out` 的"逐字节未改写"是本层的独立保证**：本入口对 `*req->out` 做
 *       **保存-还原** ⇒ 即使被调方在失败路径上写了出参，本层也**还原**回调用
 *       方交给本层时的原值 ⇒ **不依赖** L6 的当前行为（L6 亦承诺不写）。
 * @note **`stock` 的就地更新当前未被 L6 兑现**（L6 的 `XnStrategy_Run` 至今
 *       **从不写** `stock`）⇒ 本入口**原样透传**该指针、**不代写**（该不实承诺
 *       已在台账登记为待裁项）。
 * @note ⚠️ **零消费者**（本波**无生产调用方**；消费路径在宿主侧）⇒ **不是
 *       "功能已交付"**。
 */
XnStatus XnWorkflow_Dispatch(const XnWfDispatchReq* req);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_PLAN_WORKFLOW_H */
