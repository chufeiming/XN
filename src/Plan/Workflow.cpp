/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Workflow.cpp
 *  模块:   plan（L11 工艺规划） / workflow（工序编排）
 *  职责:   工序的排序键、约束检查、抑制与条件跳过
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **排序键是三级且第一级是硬约束**（12 篇 §3.1）：装夹序 `Setup.seq` →
 *      组序 `Group.seq` → 工序序 `Operation.seq`。**不同装夹不能混排**——这不是
 *      偏好，是物理事实：一次装夹是一次坐标与夹具的绑定，把两个装夹的工序交错
 *      排在一起，生成的 NC 在机床上根本装不上。本实现的 `XnWorkflow_Order`
 *      **只枚举一个装夹的子树**，故"不混排"是结构保证而非事后检查。
 *
 *      **约束检查是"有限能力"，不是通用 CSP**（12 篇 §3.1 的表）：残料依赖、
 *      刀具冲突、机床能力、毛坯余量四类。**刻意不做通用排程优化**（遗传算法 /
 *      模拟退火）：本领域的收益低、可解释性差——工艺人员不会采纳一个"最优解"
 *      却说不出理由的顺序，而**规则 + 人工微调**是工业界的实际做法（§3.1 末段）。
 *
 *      **抑制与跳过必须保留参数**（12 篇 §3.2）：`enabled = 0` 只是"这次不生成
 *      刀路"，**不是**"删掉工序"。本层的抑制入口**只动标志位，不触碰任何参数**。
 *
 *      **检查结果必须能区分"没查"与"查过没问题"**：残料依赖一类判据需要残料
 *      模型的**区域级**余量查询，而 L5 当前只提供统计量。故报告里单列**未判定
 *      计数**——把"查不出"报成"没问题"是本仓明令禁止的假绿（01 篇 §2.3 纪律三）。
 *
 *      **装夹属性只走 L5 的读入口（rev2，负责人裁决 D-41）**：排序键第一级
 *      （`Setup.seq`）与机床能力检查所需的 `Setup.machine` 都在装夹属性里。
 *      rev1 曾为拿这两个字段**直接经存储层直读装夹载荷**——那是**存储层后门**：
 *      绕过层接口读私有载荷，使 L5 各字段的语义**失去唯一出处**。L5 已补装夹
 *      读入口，本实现**全部改走它**，后门已删。
 *
 *      **跳过原因落在工序属性上（rev2，负责人裁决 D-42）**：跳过原因是**持久
 *      语义**，不是运行期状态——"这步为什么没跑"必须**随工程文件持久化**，
 *      否则重启后只剩一道空洞的缺口（12 篇 §3.2：抑制与跳过**保留参数**，
 *      参数是工艺资产）。故本层**不再自持"跳过原因"侧表**（rev1 的侧表不随
 *      工程文件持久化 ⇒ 语义在持久化边界处丢失），而是把原因写在工序属性的
 *      `skipReason` 字段（L5 的持久载体）上，经 L5 的层内写入口回写。
 *      **唯一真源**：工序属性上的 `skipReason`；本层的侧表只留**说明文本**
 *      （`XnWorkflow_SetSkip` 的 `detail`，Plan 层、不持久）——两者语义不同，
 *      **不合并**。
 *
 *      **跳过原因的判定与落库**：本层有**一处**落库入口（`XnWorkflow_SetSkip`），
 *      各判定点经它落库，判定与落库**分离**（12 篇 §7：机制与决策分离）：
 *        · `XnWorkflow_SetEnabled(op, 0)` ⇒ `XN_SKIP_DISABLED`（用户抑制）；
 *          `SetEnabled(op, 1)` ⇒ `XN_SKIP_NONE`（取消跳过）。
 *        · `XnWorkflow_Order` ⇒ 刀具不可用 ⇒ `XN_SKIP_NO_TOOL`（无刀在库）。
 *        · `XnWorkflow_Check` ⇒ 硬约束冲突 ⇒ `XN_SKIP_CONSTRAINT`；**逐工序**
 *          的判据不可得 ⇒ `XN_SKIP_UNRESOLVED`（**未判定 ≠ 无违反**，绝不可
 *          写成 `XN_SKIP_NONE`）。
 *        · 条件不成立 ⇒ `XN_SKIP_CONDITION`：`XnWorkflow_Evaluate` 依冻结头
 *          约定**只读**（"求值只读……判定结果交由上层决定是否调用
 *          `XnWorkflow_SetSkip` 落库"），故由**上层**经 `XnWorkflow_SetSkip`
 *          落库——本入口不自行改写工序状态。
 *      **自动落库只升不降**：已记录的更强原因不被后来的弱原因覆盖（见
 *      `sSkipRank`）；`XnWorkflow_SetSkip` 本身是**显式**入口，无条件写入。
 *
 *      **工位分段计划（rev5，W122）**：IR 侧已有 `XN_LINK_STATION`（段级标记），
 *      写出器 / IK / 仿真都认识它，但**引擎内没有任何生产者**（W116 缺口 ⑥）
 *      ⇒ "自动换面"不存在。本层出**元数据**（`XnStationPlanEntry`）：**工位号
 *      按装夹顺序（`Setup.seq`）连续编号**，同一装夹的工序**同号**，并标出各
 *      工位的**第一道参与工序**（`isNewStation`）⇒ 宿主照着计划给 IR 打标记。
 *      **工位号必须由本层算**：宿主若自行编号（哪怕按刀具号排），会把"装夹
 *      顺序"与"刀路顺序"搞混 ⇒ 标记序与工位表序反过来 ⇒ 写出器在错误的档位
 *      上切 G54 族 ⇒ **NC 坐标系与实际装夹完全反过来** ⇒ 偏 120.0 mm ⇒
 *      过切 / 撞夹具（W118 §2.5 的危害实例）。**本层只出元数据、不改 IR**：
 *      "多工序 → 一条 IR"的拼接层尚不存在 ⇒ 打标动作在调用方。
 *      **不自动修正**：被抑制的工序**仍参与装夹分组**（它仍是一道工序），其
 *      `isNewStation` 仍按"第一道**参与**工序"判；本层看不到 Move ⇒ **不**
 *      替调用方决定"没 Move 就不算第一道"。
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① ~~**Setup 层无读入口**~~（**rev2 已关闭**，负责人裁决 D-41）：L5 已补
 *         装夹读入口；本实现**全部改走该入口**，经存储层直读载荷的后门**已删**。
 *         理由——那是**存储层后门**：绕过层接口读私有载荷，使 L5 各字段的语义
 *         **失去唯一出处**（今天读 `stock` 走 Setup 头、明天读 `stock` 走 Store
 *         载荷，两条路可以给出不同答案）。
 *      ② ~~**跳过原因无处落库**~~（**rev2 已关闭**，负责人裁决 D-42）：原因落在
 *         `XnOperation.skipReason`（L5 的**持久载体**）上，经 L5 的层内写入口
 *         回写。rev1 的侧表（**不随工程文件持久化** ⇒ 语义在持久化边界处丢失）
 *         已降级为**只存说明文本**（Plan 层、不持久）。
 *      ③ **机床能力表缺"测头"项**：`XnMachine` 无测头字段，故 `needProbe` 一项
 *         **判不了**——计入 `nUndetermined`，**不**计入"无违反"；该工序的跳过
 *         原因记为 `XN_SKIP_UNRESOLVED`（判据不可得，**不是**"无违反"）。
 *      ④ **残料依赖判据是"整树级"的未判定**（**待裁**）：该判据需残料模型的
 *         **区域级**余量查询，而 L5 只提供统计量 ⇒ 对**每道工序**都判不了。
 *         本实现把它计入报告的 `nUndetermined`（**不**计入"无违反"），但
 *         **不**逐工序记 `XN_SKIP_UNRESOLVED`——那会让**每一道**工序都带上
 *         "未判定"标记，把逐工序的信号淹掉（且"未判定"并不等于"这一步没跑"）。
 *         待裁：是否把"整树级未判定"也上到逐工序的跳过原因上。
 *      ⑤ **无几何依赖 ⇒ 无诚实桩**：排序、抑制、条件跳过与三类可判的约束检查
 *         全是纯簿记，全部真实实现；本文件**不返回** XN_NOT_IMPLEMENTED。
 *         残料依赖一类判据**判不了**（需区域级余量查询），按纪律计入未判定。
 *      ⑥ **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类浮点入参）：本入口吃
 *         `XnResolveCtx`（`stockDim`）与 `XnOpCondition`（`cond.num`）⇒ 浮点
 *         字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**这一类。`NaN` 让
 *         `>=` / `<=` 判据**恒不成立** ⇒ **工序被静默跳过**（漏报 ⇒ 过切侧）。
 *         守卫**落在本入口**（不改共享助手 XnPlan_CondHolds 的签名），置于
 *         **既有守卫之后、任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
 *      ⑦ **"宿主如何用这份计划打标"无契约**（**待裁**，W122 登记）：本层只出
 *         **元数据**（工位号 + `isNewStation`），**没有**"多工序 → 一条 IR"的
 *         拼接层（公共头无 Append / Concat / Merge 入口，W120 §4 已查实）⇒
 *         "把哪几段 Move 并成一条 IR、在哪一条上打 `XN_LINK_STATION`"**在调用
 *         方**。本层**不**假装能做这件事，也**不**替调用方决定。缺口的三点：
 *         ① **拼接层缺失**（IR 侧无追加入口）；② **工序 → 段落的映射无契约**
 *         （一道工序产出几条 Move、段边界在哪，本层看不到 Move）；③ **打标后
 *         的校验缺位**（"标记序 == 宿主工位表序"这条可机械校验的不变量，现
 *         无处可判——W118 §2.4 把它放在 L8 的逐工位入口，而该入口尚未存在）。
 *         ⇒ 处置：本波**只**把工位号算对并交出计划（引擎负责"算对"），打标
 *         与校验待拼接层落地后另议。**待裁**：拼接层落在 L6（IR 侧）还是 L11。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、core/thread、tool/tool、
 *           machine/machine、setup/setup、plan/template、plan/workflow
 *  导出:   XnWorkflow_Order、XnWorkflow_Check、XnWorkflow_SetEnabled、
 *          XnWorkflow_SetSkip、XnWorkflow_Evaluate、XnWorkflow_PlanStations
 *  不变量: 排序结果中同一装夹的工序连续（不同装夹不混排）；抑制 / 跳过不改变
 *          任何工艺参数（只改标志与跳过原因）；**跳过原因的唯一真源是工序
 *          属性上的 skipReason**（持久），侧表只存不持久的说明文本；报告中每条
 *          违反都带定位下标与严重级；未判定的约束单列计数，不计入"无违反"；
 *          **工位计划**：工位号按**装夹顺序**连续编号（0 起），同一装夹的工序
 *          **同号**；计划**只出元数据**（不改 IR、不替调用方打标）
 *  线程:   ctx-confined（数据；说明文本侧表在引擎级共享，初始化期写、运行期读写）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev5  W122：新增**工位分段计划**入口 `XnWorkflow_PlanStations`
 *                         （`XnStationPlanEntry` 为元数据载体）——**工位号由本层
 *                         按装夹顺序算** ⇒ **调用方不得自行编号**：自行编号会把
 *                         "装夹顺序"与"刀路顺序"搞混 ⇒ 写出的坐标系与实际装夹
 *                         **反过来** ⇒ 偏 120.0 mm ⇒ 过切（W118 §2.5 的危害实例）。
 *                         排序口径**复用**既有三级键（`Setup.seq` → `Group.seq`
 *                         → `Operation.seq` → 工序号）+ **调用方下标**兜底 ⇒ 键
 *                         **全序** ⇒ 与遍历顺序无关（P6）。**只出元数据**：不改 IR
 *                         （"多工序 → 一条 IR"的拼接层尚不存在 ⇒ 打标在调用方）。
 *      2026-10-20  rev4  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：工序排序 / 约束检查 /
 *                         抑制与跳过）
 *      2026-10-20  rev2  装夹属性改走 L5 读入口（负责人裁决 D-41，删存储层后门）；
 *                         跳过原因回写工序属性（负责人裁决 D-42，持久化载体），
 *                         侧表降级为只存说明文本；补 7 值跳过原因的判定与落库
 *      2026-10-20  rev3  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项，
 *                         负责人授权扩路权）：`XnWorkflow_Evaluate` 先校验
 *                         `ctx->stockDim` 与条件表**数值维度**的 `cond.num`
 *                         ⇒ 非有限 ⇒ `XN_BAD_PARAM`（置于任何落笔之前）
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Setup/Setup.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 容量常量（固定容量 ⇒ 运行期零分配）────────────────────────────────────
constexpr int32_t kWfMaxGroups   = 256;  ///< 单装夹的组数上限
constexpr int32_t kWfMaxOps      = 256;  ///< 单组的工序数上限
constexpr int32_t kWfMaxSkipRows = 256;  ///< 跳过说明侧表条目数上限

/// 跳过**说明文本**侧表条目（工序句柄 → 说明；**不持久**）。
///
/// @note **rev2（D-42）**：跳过**原因**不再存在这里——它的**唯一真源**是工序
///       属性上的 `skipReason`（L5 的持久载体，随工程文件持久化）。本表只留
///       **说明文本**（`XnWorkflow_SetSkip` 的 `detail`）：那是 Plan 层的运行时
///       信息，与持久的原因**语义不同、不合并**（12 篇 §3.2 要求"留痕"，但
///       要求留痕的是**原因**，说明文字不必持久）。
struct XnSkipRow {
    XnHandle    op;      ///< 工序句柄
    const char* detail;  ///< 说明（借用视图；须为常量或长期存活）
    int32_t     used;    ///< 非 0 = 已被占用
};

XnSkipRow s_skips[kWfMaxSkipRows];  ///< 侧表（索引升序遍历 ⇒ 确定性）
int32_t   s_skipCount = 0;          ///< 已占用条目数

// ── Arena 分配助手（类型化；经 void* 中转以避免常量性歧义）─────────────────
template <typename T>
XnStatus sAllocArray(XnArena* arena, int64_t count, T** out)
{
    if (arena == nullptr || out == nullptr || count <= 0) {
        return XN_BAD_PARAM;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_AllocArray(arena, count,
                                           static_cast<int64_t>(sizeof(T)), &raw);
    if (st != XN_OK) {
        return st;                          // XN_OOM（配额不足）
    }
    *out = static_cast<T*>(raw);
    return XN_OK;
}

/// 跳过原因的**优先级**（数值大者 = 更强）。
///
/// @note 用于"自动落库只升不降"：已记录的**更强**原因不被后来的弱原因覆盖。
///       排序依据是"离'这一步没跑'更近"：用户抑制最直接，条件不成立次之，
///       工具不可用 / 硬约束冲突是物理阻塞，"判据不可得"最弱（只是不知道）。
int32_t sSkipRankRaw(int32_t rRaw)
{
    switch (rRaw) {
        case XN_SKIP_NONE:       return 0;
        case XN_SKIP_UNRESOLVED: return 1;
        case XN_SKIP_CONSTRAINT: return 2;
        case XN_SKIP_NO_TOOL:    return 3;
        case XN_SKIP_CONDITION:  return 4;
        case XN_SKIP_DISABLED:   return 5;
        default:                 return 0;     // 非法值按"无跳过"处理
    }
}

/// 读工序上**已记录**的跳过原因（未记录 ⇒ 无跳过）。
///
/// @note **rev2（D-42）**：原因的真源是**工序属性**（持久），不再是本层的
///       侧表（不持久）——侧表只存说明文本。
XnSkipReason sSkipReasonOf(XnHandle op)
{
    XnOperation o;
    if (XnOperation_Ask(op, &o) != XN_OK) {
        return XN_SKIP_NONE;                    // 句柄悬空 ⇒ 按"无跳过"读
    }
    if (o.skipReason < static_cast<int32_t>(XN_SKIP_NONE) ||
        o.skipReason > static_cast<int32_t>(XN_SKIP_UNRESOLVED)) {
        return XN_SKIP_NONE;                    // 非法值按"无跳过"读
    }
    return static_cast<XnSkipReason>(o.skipReason);
}

/// 该工序的**有效**跳过原因（用户抑制优先于系统判定）。
///
/// @note 抑制是**用户意图**（`enabled == 0`），系统判定（条件 / 无刀 / 约束）
///       是另一回事；二者同在时，"这一步为什么没跑"的答案就是抑制——用户按下的
///       那个按钮。D-42 明确二者**不合并**，但**显示**时用户意图优先。
XnSkipReason sEffectiveReason(XnHandle handle, const XnOperation& op)
{
    if (op.enabled == 0) {
        return XN_SKIP_DISABLED;
    }
    return sSkipReasonOf(handle);
}

/// 工序所需的刀具**是否在位**（可读 ⇒ 在位；句柄为空或实体已删 ⇒ 无刀在库）。
///
/// @note 本层没有"刀库在位表"契约，故以**刀具实体可读性**为准。**如实登记**：
///       "刀具被删除"与"刀库中无此刀"在本层**不可区分**，两者都记为
///       `XN_SKIP_NO_TOOL`——从"这一步跑不了"的角度看，处置相同。
bool sToolAvailable(XnHandle tool)
{
    if (tool == XN_HANDLE_NULL) {
        return false;
    }
    XnTool t;
    return XnTool_Ask(tool, &t) == XN_OK;
}

/// 排序键比较（装夹序 → 组序 → 工序序 → 工序号；全等则保持原序 ⇒ 稳定）。
///
/// @note **工序号不在 `XnOpOrderItem` 里**（冻结头的结构体没有该字段），故
///       兜底键由本实现**平行数组**携带，随排序一起换位。
int32_t sOrderCmp(const XnOpOrderItem& a, int32_t aNum, const XnOpOrderItem& b, int32_t bNum)
{
    if (a.setupSeq != b.setupSeq) {
        return (a.setupSeq < b.setupSeq) ? -1 : 1;
    }
    if (a.groupSeq != b.groupSeq) {
        return (a.groupSeq < b.groupSeq) ? -1 : 1;
    }
    if (a.opSeq != b.opSeq) {
        return (a.opSeq < b.opSeq) ? -1 : 1;
    }
    if (aNum != bNum) {
        return (aNum < bNum) ? -1 : 1;
    }
    return 0;
}

/// 插入排序（稳定、确定性、无分配；工序数在实操中为十量级）。
void sSortOrder(XnOpOrderItem* items, int32_t* nums, int32_t n)
{
    for (int32_t i = 1; i < n; ++i) {
        const XnOpOrderItem cur = items[i];
        const int32_t curNum = nums[i];
        int32_t j = i - 1;
        while (j >= 0 && sOrderCmp(items[j], nums[j], cur, curNum) > 0) {
            items[j + 1] = items[j];
            nums[j + 1] = nums[j];
            --j;
        }
        items[j + 1] = cur;
        nums[j + 1] = curNum;
    }
}

// ── 工位计划的内部记录与排序（**不进公共头**：L11 内部机制，不是对外契约）────
//
// **为什么工位号必须由本层算**（W118 §2.5 的危害实例）：装夹#1 原点 (0,0,0)、
// 装夹#2 原点 (120,0,0)；宿主若按**刀具号**而不是按装夹序排序 ⇒ 标记序 =
// [#2,#1] 而表序 = [#1,#2] ⇒ 写出器在 Move 0 切 G54（应是 G55）⇒ **NC 坐标系
// 与实际装夹完全反过来** ⇒ 偏 120.0 mm ⇒ 过切 / 撞夹具。⇒ 工位号**只能**由
// 引擎按**装夹顺序**算，调用方不得自行编号。
//
// **排序口径（复用既有口径，不另立排序）**：工位序 = `Setup.seq` 升序（12 篇
// §3.1 排序键的**首键**：不同装夹不能混排——一次装夹是一次坐标与夹具的绑定）；
// 工位内的工序序 = `Group.seq` → `Operation.seq` → 工序号（与 `sOrderCmp` 同一
// 套键；公共头 `Workflow.h:160-162` 的注记）；**最后一级兜底 = 调用方给定数组
// 的下标** ⇒ 键**全序** ⇒ 计划与遍历顺序无关（P6 确定性）。
struct XnStationRec {
    XnHandle setup;     ///< 所属装夹句柄（工位的**身份**）
    int32_t  setupSeq;  ///< 装夹顺序（工位排序键第一级）
    int32_t  groupSeq;  ///< 组顺序（工位内排序键第二级）
    int32_t  opSeq;     ///< 工序顺序（工位内排序键第三级）
    int32_t  opNumber;  ///< 工序号（工位内排序键第四级；`sOrderCmp` 的兜底键）
    int32_t  callerIdx; ///< 调用方给定数组中的下标（**最终**兜底键 ⇒ 键全序）
};

/// 工位计划的排序键比较（工位序 → 工位内序 → 调用方下标；全等则保持原序）。
///
/// @note **同一 `Setup.seq` 的两个不同装夹**：装夹序相同 ⇒ 用**装夹句柄**定序。
///       装夹序本应唯一（否则"装夹顺序"本身无意义），但数据未规范化时**必须**
///       给出一个**确定**的序（P6：同一输入连跑两次必须逐字节相同）⇒ 句柄是
///       唯一稳定身份，天然可作兜底键。
int32_t sStationCmp(const XnStationRec& a, const XnStationRec& b)
{
    if (a.setupSeq != b.setupSeq) {
        return (a.setupSeq < b.setupSeq) ? -1 : 1;
    }
    if (a.setup != b.setup) {
        return (a.setup < b.setup) ? -1 : 1;
    }
    if (a.groupSeq != b.groupSeq) {
        return (a.groupSeq < b.groupSeq) ? -1 : 1;
    }
    if (a.opSeq != b.opSeq) {
        return (a.opSeq < b.opSeq) ? -1 : 1;
    }
    if (a.opNumber != b.opNumber) {
        return (a.opNumber < b.opNumber) ? -1 : 1;
    }
    if (a.callerIdx != b.callerIdx) {
        return (a.callerIdx < b.callerIdx) ? -1 : 1;
    }
    return 0;
}

/// 工位计划的插入排序（稳定、确定性、无额外分配）。
void sSortStations(XnStationRec* recs, int32_t n)
{
    for (int32_t i = 1; i < n; ++i) {
        const XnStationRec cur = recs[i];
        int32_t j = i - 1;
        while (j >= 0 && sStationCmp(recs[j], cur) > 0) {
            recs[j + 1] = recs[j];
            --j;
        }
        recs[j + 1] = cur;
    }
}

/// 工序在排序结果中的下标（找不到 ⇒ -1）。
int32_t sIndexOfOp(const XnOpOrder* ord, XnHandle op)
{
    if (ord == nullptr) {
        return -1;
    }
    for (int32_t i = 0; i < ord->nItems; ++i) {
        if (ord->items[i].op == op) {
            return i;
        }
    }
    return -1;
}

/// 条件不成立的说明（固定字面量 ⇒ 借用视图恒有效）。
const char* sCondDetail(XnCondDim dim)
{
    switch (dim) {
        case XN_COND_MATERIAL:  return "material condition not met";
        case XN_COND_MACHINE:   return "machine condition not met";
        case XN_COND_STOCKTYPE: return "stock type condition not met";
        case XN_COND_STOCKDIM:  return "stock dimension condition not met";
        default:                return "condition not met";
    }
}

/// 判据维度是否为**数值维度**（数值维度才允许 GE / LE；与 `Template.cpp` 的
/// 同名助手**同一语义**——本处只复制"维度分类"这一**纯枚举判据**，条件求值
/// 本身仍单点实现在 XnPlan_CondHolds（`Template.cpp`）里，避免两处语义漂移）。
bool sCondDimIsNumeric(XnCondDim dim)
{
    return (dim == XN_COND_STOCKTYPE) || (dim == XN_COND_STOCKDIM);
}

/// 机床的旋转关节数（判定五轴联动能力）。
int32_t sRotaryJoints(const XnMachine& m)
{
    int32_t nRot = 0;
    for (int32_t i = 0; i < m.chain.nJoints && i < 6; ++i) {
        if (m.chain.joints[i].type == XN_JOINT_ROTARY) {
            ++nRot;
        }
    }
    return nRot;
}

}  // namespace

// ── 层内内部入口：条件求值（与模板的条件覆盖共用同一套语义）───────────────
//
// **不进公共头**：它是 L11 内部的共享机制，不是对外契约（同 Strategy 族入口
//   的处置方式——公共头是冻结的 ABI 面，层内协作符号只在本层可见）。
// **声明在文件作用域**（不放匿名命名空间内）：`extern "C"` 声明必须指向**外部
//   实体**，放进匿名命名空间会让读者误以为它是本 TU 的内部副本。
extern "C" int32_t XnPlan_CondHolds(const XnCond* c, const XnResolveCtx* ctx);

// ── 层内协作入口（L5 侧）：写工序属性上的**跳过原因**（**不进公共头**）─────
//
// **为什么需要它**：D-42 裁定跳过原因是**持久语义**——`skipReason` 字段落在
// **L5** 的工序属性上，而 L5 **不得**依赖 L11（依赖只向下）⇒ L11 无法直接
// 改写 L5 的实体载荷。本符号是 L5 暴露给 L11 的**唯一**合法写路径
// （实现见 src/Setup/Setup.cpp）。
// **声明在文件作用域**（不放匿名命名空间内）：`extern "C"` 声明必须指向**外部
// 实体**，放进匿名命名空间会让读者误以为它是本 TU 的内部副本。
extern "C" XnStatus XnSetup_SetOperationSkipReason(XnHandle h, int32_t reason);

namespace {

/// 自动落库跳过原因：**只升不降**（已记录的更强原因不被弱原因覆盖）。
///
/// @note 显式入口（`XnWorkflow_SetSkip`）**无条件**写入——那是调用方的明确
///       决定；本辅助只服务于**引擎自身的判定**，故取"只升不降"以免弱判据
///       覆盖强判据（例如：已记"用户抑制"的工序，不该被后来的"无刀在库"改写）。
/// @note 落库失败（句柄悬空）**不静默**：本辅助的失败交由调用点按纪律处理。
XnStatus sRecordSkip(XnHandle op, XnSkipReason reason)
{
    const XnSkipReason cur = sSkipReasonOf(op);
    if (sSkipRankRaw(sEnumRaw(cur)) >= sSkipRankRaw(sEnumRaw(reason))) {
        return XN_OK;                           // 已有更强或同等的原因
    }
    return XnWorkflow_SetSkip(op, reason, nullptr);
}

}  // namespace

// ── 按三级排序键排出一装夹的工序次序（被抑制的工序仍出现在结果里）────────
extern "C" XnStatus XnWorkflow_Order(XnHandle setup, XnArena* arena, XnOpOrder** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(setup);
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    XnSetup s;
    const XnStatus stSetup = XnSetup_Ask(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
    }

    /* 枚举 Group（两段式：先问需求数，再取数组）。*/
    XnHandle groups[kWfMaxGroups];
    int32_t nGroups = 0;
    XnStatus st = XnSetup_EnumerateGroups(part, setup, groups, kWfMaxGroups, &nGroups);
    if (st != XN_OK) {
        return st;                           // XN_OVERFLOW（需求数见 nGroups）
    }

    /* 统计工序总数（决定 Arena 分配量）。*/
    int32_t nOpsTotal = 0;
    for (int32_t g = 0; g < nGroups; ++g) {
        int32_t nOps = 0;
        const XnStatus stOps = XnGroup_EnumerateOperations(part, groups[g], nullptr, 0,
                                                           &nOps);
        if (stOps == XN_OVERFLOW) {
            nOpsTotal += nOps;
            continue;
        }
        if (stOps != XN_OK) {
            return stOps;
        }
        nOpsTotal += nOps;
    }

    XnOpOrderItem* items = nullptr;
    int32_t* opNumbers = nullptr;
    if (nOpsTotal > 0) {
        const XnStatus stAlloc = sAllocArray<XnOpOrderItem>(arena, nOpsTotal, &items);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
        const XnStatus stNums = sAllocArray<int32_t>(arena, nOpsTotal, &opNumbers);
        if (stNums != XN_OK) {
            return stNums;
        }
    }

    int32_t w = 0;
    for (int32_t g = 0; g < nGroups; ++g) {
        XnGroup grp;
        const XnStatus stGrp = XnGroup_Ask(groups[g], &grp);
        if (stGrp != XN_OK) {
            return stGrp;                     // XN_STALE_HANDLE
        }
        XnHandle ops[kWfMaxOps];
        int32_t nOps = 0;
        const XnStatus stOps = XnGroup_EnumerateOperations(part, groups[g], ops,
                                                           kWfMaxOps, &nOps);
        if (stOps != XN_OK) {
            return stOps;
        }
        for (int32_t k = 0; k < nOps; ++k) {
            XnOperation op;
            const XnStatus stOp = XnOperation_Ask(ops[k], &op);
            if (stOp != XN_OK) {
                return stOp;                  // XN_STALE_HANDLE
            }
            /* **无刀在库**的判定：工序所需的刀具在实体表里取不到（已被删除 /
             *  从未在位）⇒ 这道工序**跑不了**。判据是"刀具实体不可读"——本层
             *  没有"刀库在位表"这一契约，故以刀具实体的可读性为准（**如实
             *  登记**：刀具被删与刀库无刀在本层不可区分）。*/
            if (op.enabled != 0 && !sToolAvailable(op.tool)) {
                (void)sRecordSkip(ops[k], XN_SKIP_NO_TOOL);
            }
            XnOpOrderItem& it = items[w];
            it.op = ops[k];
            it.tool = op.tool;
            it.setupSeq = s.seq;
            it.groupSeq = grp.seq;
            it.opSeq = op.seq;
            it.enabled = op.enabled;
            it.skipReason = sEffectiveReason(ops[k], op);
            opNumbers[w] = op.number;
            ++w;
        }
    }
    sSortOrder(items, opNumbers, w);

    XnOpOrder* order = nullptr;
    const XnStatus stOrder = sAllocArray<XnOpOrder>(arena, 1, &order);
    if (stOrder != XN_OK) {
        return stOrder;
    }
    order->structSize = static_cast<int32_t>(sizeof(XnOpOrder));
    order->nItems = w;
    order->items = items;
    *out = order;
    return XN_OK;
}

// ── 按四类约束检查一道工序次序（"查不出"与"没问题"必须可区分）────────────
extern "C" XnStatus XnWorkflow_Check(XnHandle setup, const XnOpOrder* order,
                                     const XnOpRequirement* reqs, int32_t nReqs,
                                     XnArena* arena, XnWfReport** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nReqs < 0 || (reqs == nullptr && nReqs > 0)) {
        return XN_BAD_PARAM;
    }
    XnSetup s;
    const XnStatus stSetup = XnSetup_Ask(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
    }

    /* 序未给出 ⇒ 先按默认键排再检查（临时 Arena，检查完即释放）。*/
    XnArena* tmp = nullptr;
    const XnOpOrder* ord = order;
    if (ord == nullptr) {
        XnStatus st = XnArena_Create(&tmp, nullptr);
        if (st != XN_OK) {
            return st;
        }
        XnOpOrder* gen = nullptr;
        st = XnWorkflow_Order(setup, tmp, &gen);
        if (st != XN_OK) {
            XnArena_Destroy(tmp);
            return st;
        }
        ord = gen;
    }

    /* 违反数组按上界分配（实际条数见 nViolations；多余槽位零初始化）。*/
    const int32_t maxV = 1 + ord->nItems + 3 * nReqs;
    XnWfViolation* viols = nullptr;
    const XnStatus stViol = sAllocArray<XnWfViolation>(arena, maxV, &viols);
    if (stViol != XN_OK) {
        XnArena_Destroy(tmp);
        return stViol;
    }
    int32_t nViol = 0;
    int32_t nUndet = 0;

    /* ① 残料依赖：**判不了**（需区域级余量查询，L5 只给统计量）⇒ 计入未判定，
     *    绝不计入"无违反"（把"查不出"报成"没问题"是假绿）。*/
    nUndet += ord->nItems;

    /* ② 刀具冲突：同一装夹内连续工序的换刀次数。*/
    {
        int32_t nChanges = 0;
        int32_t nDistinct = 0;
        XnHandle prev = XN_HANDLE_NULL;
        bool havePrev = false;
        for (int32_t i = 0; i < ord->nItems; ++i) {
            if (ord->items[i].enabled == 0) {
                continue;                   // 被抑制的工序不参与换刀统计
            }
            const XnHandle t = ord->items[i].tool;
            if (!havePrev || t != prev) {
                ++nChanges;
                prev = t;
                havePrev = true;
            }
            bool seen = false;
            for (int32_t j = 0; j < i; ++j) {
                if (ord->items[j].enabled != 0 && ord->items[j].tool == t) {
                    seen = true;
                    break;
                }
            }
            if (!seen) {
                ++nDistinct;
            }
        }
        if (nChanges > nDistinct) {
            XnWfViolation& v = viols[nViol];
            v.kind = XN_WFC_TOOL;
            v.sev = XN_WFSEV_WARN;
            v.opIndex = -1;
            v.detail = "tool changes exceed the lower bound (distinct tool count)";
            ++nViol;
        }
    }

    /* ③ 毛坯余量：留量应单调收敛（粗→半精→精）；偏离判**警告**不判错误。*/
    {
        double prevAllow = 0.0;
        bool havePrev = false;
        for (int32_t i = 0; i < ord->nItems; ++i) {
            if (ord->items[i].enabled == 0) {
                continue;
            }
            XnOperation op;
            if (XnOperation_Ask(ord->items[i].op, &op) != XN_OK) {
                continue;
            }
            if (havePrev && op.stockAllow > prevAllow) {
                XnWfViolation& v = viols[nViol];
                v.kind = XN_WFC_STOCKALLOW;
                v.sev = XN_WFSEV_WARN;
                v.opIndex = i;
                v.detail = "stock allowance does not converge monotonically";
                ++nViol;
            }
            prevAllow = op.stockAllow;
            havePrev = true;
        }
    }

    /* ④ 机床能力：策略所需能力机床须支持。
     *
     * **跳过原因落库**（D-42）：
     *   · 硬约束冲突（`XN_WFSEV_ERROR`：机床能力不足）⇒ `XN_SKIP_CONSTRAINT`
     *     ——这道工序在这台机床上**跑不了**（会撞刀 / 会超额定），是"约束未解"。
     *   · **判据不可得**（机床能力表缺项 / 机床读不到）⇒ `XN_SKIP_UNRESOLVED`
     *     ——**未判定 ≠ 无违反**，绝不可写成 `XN_SKIP_NONE`（那是假绿）。
     * 落库只升不降（`sRecordSkip`）：已记录的更强原因不被弱判据覆盖。*/
    {
        XnMachine m;
        const bool haveMachine = (XnMachine_Ask(s.machine, &m) == XN_OK);
        for (int32_t i = 0; i < nReqs; ++i) {
            const int32_t idx = sIndexOfOp(ord, reqs[i].op);
            if (reqs[i].needOrient != 0) {
                if (!haveMachine) {
                    ++nUndet;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_UNRESOLVED);
                } else if (m.spindle.orientable == 0) {
                    XnWfViolation& v = viols[nViol];
                    v.kind = XN_WFC_MACHINE;
                    v.sev = XN_WFSEV_ERROR;
                    v.opIndex = idx;
                    v.detail = "machine does not support spindle orientation";
                    ++nViol;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_CONSTRAINT);
                }
            }
            if (reqs[i].need5Axis != 0) {
                if (!haveMachine) {
                    ++nUndet;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_UNRESOLVED);
                } else if (sRotaryJoints(m) < 3) {
                    XnWfViolation& v = viols[nViol];
                    v.kind = XN_WFC_MACHINE;
                    v.sev = XN_WFSEV_ERROR;
                    v.opIndex = idx;
                    v.detail = "machine lacks 5-axis linkage capability";
                    ++nViol;
                    (void)sRecordSkip(reqs[i].op, XN_SKIP_CONSTRAINT);
                }
            }
            if (reqs[i].needProbe != 0) {
                ++nUndet;                    // 机床模型无测头字段 ⇒ 判不了
                (void)sRecordSkip(reqs[i].op, XN_SKIP_UNRESOLVED);
            }
        }
    }

    XnWfReport* rep = nullptr;
    const XnStatus stRep = sAllocArray<XnWfReport>(arena, 1, &rep);
    if (stRep != XN_OK) {
        XnArena_Destroy(tmp);
        return stRep;
    }
    rep->structSize = static_cast<int32_t>(sizeof(XnWfReport));
    rep->nViolations = nViol;
    rep->nUndetermined = nUndet;
    rep->violations = viols;
    *out = rep;
    XnArena_Destroy(tmp);
    return XN_OK;
}

// ── 抑制或恢复一道工序（**只改标志，保留全部参数**）───────────────────────
extern "C" XnStatus XnWorkflow_SetEnabled(XnHandle op, int32_t enabled)
{
    if (op == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    /* L5 的写入口只改 `enabled` 标志，不触碰任何工艺参数（抑制 ≠ 删除）。*/
    const XnStatus stSet = XnOperation_SetEnabled(op, enabled);
    if (stSet != XN_OK) {
        return stSet;
    }
    /* **跳过原因随抑制落库**（D-42）：抑制 ⇒ `XN_SKIP_DISABLED`（用户意图）；
     * 恢复 ⇒ `XN_SKIP_NONE`（取消跳过——冻结头："`XN_SKIP_NONE` = 取消跳过"）。
     * 恢复时复位而非保留旧值：旧的系统判定（条件 / 无刀 / 约束）**已经过期**，
     * 须由下一轮判定重写；留着旧的"用户抑制"更糟（工序明明在跑，却写着被抑制）。
     * 注意：这**只清原因、不碰参数**——参数是工艺资产（12 篇 §3.2）。*/
    return XnWorkflow_SetSkip(op, (enabled != 0) ? XN_SKIP_NONE : XN_SKIP_DISABLED,
                               nullptr);
}

// ── 记录一道工序的跳过原因（**保留全部参数**）──────────────────────────────
//
// **本层唯一的落库入口**（D-42）：各判定点经它落库，落库与判定**分离**
// （12 篇 §7：机制与决策分离）。**两处载体，语义不同、不合并**：
//   · **持久**：工序属性上的 `skipReason`（L5，随工程文件持久化）——"这步为什么
//     没跑"必须**重启后仍答得出来**，否则只剩一道空洞的缺口。
//   · **不持久**：本层的说明文本侧表（`detail`）——Plan 层的运行时说明。
extern "C" XnStatus XnWorkflow_SetSkip(XnHandle op, XnSkipReason reason,
                                        const char* detail)
{
    if (op == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    /* **按位取值**（D-109 ③）：枚举的值域只含它列出的那几个值 ⇒ **读取**越界
       枚举对象本身即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷对象
       表示（字节），不做枚举转换 ⇒ 对越界值安全。判据与错误码**一律不动**。 */
    const int32_t reasonRaw = sEnumRaw(reason);
    if (reasonRaw < XN_SKIP_NONE || reasonRaw > XN_SKIP_UNRESOLVED) {
        return XN_BAD_PARAM;                     // 非法枚举值
    }
    XnOperation o;
    const XnStatus st = XnOperation_Ask(op, &o);
    if (st != XN_OK) {
        return st;                          // XN_STALE_HANDLE
    }
    /* ① **持久载体**：回写工序属性上的跳过原因（L5 的层内写入口）。
     *    回写失败 ⇒ **不得报成功**（"落库失败却返回成功"= 假绿）；此时侧表
     *    也**不动**（两处载体不允许一个成一、一个不成）。*/
    const XnStatus stWrite = XnSetup_SetOperationSkipReason(op, reasonRaw);
    if (stWrite != XN_OK) {
        return stWrite;                      // XN_STALE_HANDLE / XN_BAD_PARAM
    }
    /* ② **不持久载体**：说明文本（`detail`）。取消跳过（`XN_SKIP_NONE`）⇒
     *    一并清掉说明，免得留下与现状矛盾的旧文字。*/
    for (int32_t i = 0; i < s_skipCount; ++i) {
        if (s_skips[i].used != 0 && s_skips[i].op == op) {
            s_skips[i].detail = (reasonRaw == XN_SKIP_NONE) ? nullptr : detail;
            return XN_OK;
        }
    }
    if (reasonRaw == XN_SKIP_NONE) {
        return XN_OK;                        // 无需登记说明
    }
    if (s_skipCount >= kWfMaxSkipRows) {
        return XN_OVERFLOW;                 // 侧表已满（**原因已落库**）
    }
    s_skips[s_skipCount].op = op;
    s_skips[s_skipCount].detail = detail;
    s_skips[s_skipCount].used = 1;
    ++s_skipCount;
    return XN_OK;
}

// ── 按上下文求值工序条件，得出逐工序的跳过判定（**只读**）────────────────
extern "C" XnStatus XnWorkflow_Evaluate(XnHandle setup, const XnOpCondition* conds,
                                        int32_t nConds, const XnResolveCtx* ctx,
                                        XnArena* arena, XnSkipSet** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nConds < 0 || (conds == nullptr && nConds > 0)) {
        return XN_BAD_PARAM;
    }
    XnSetup s;
    const XnStatus stSetup = XnSetup_Ask(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
    }
    /* **第三类浮点入参（D-94）**：`ctx->stockDim` 与条件表里的**数值阈值**
       （`cond.num`）参与条件判据求值（共享的 XnPlan_CondHolds）⇒ `NaN` 与
       任何值的比较**恒为 false** ⇒ `>=` / `<=` 判据**恒不成立** ⇒ 条件恒不成立
       ⇒ **该工序被静默跳过**（漏报 ⇒ 过切侧）；`!=` **恒成立** ⇒ 反向地误判成立。
       守卫**落在本入口**（**不改**共享助手 XnPlan_CondHolds 的签名：它返回
       `int32_t`，承载不了错误码 ⇒ 改签名会波及别的调用方）。
       置于**既有守卫之后、任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。*/
    if (ctx != nullptr && !isfinite(ctx->stockDim)) {
        return XN_BAD_PARAM;                // 形态非法：NaN / ±Inf
    }
    for (int32_t i = 0; i < nConds; ++i) {
        if (sCondDimIsNumeric(conds[i].cond.dim) && !isfinite(conds[i].cond.num)) {
            return XN_BAD_PARAM;            // 形态非法：NaN / ±Inf
        }
    }
    int32_t nSkip = 0;
    for (int32_t i = 0; i < nConds; ++i) {
        if (conds[i].cond.dim == XN_COND_NONE) {
            continue;                        // 无条件 ⇒ 恒执行
        }
        if (XnPlan_CondHolds(&conds[i].cond, ctx) == 0) {
            ++nSkip;                         // 条件不成立 ⇒ 该工序跳过
        }
    }
    XnOpSkip* items = nullptr;
    if (nSkip > 0) {
        const XnStatus stAlloc = sAllocArray<XnOpSkip>(arena, nSkip, &items);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
    }
    int32_t w = 0;
    for (int32_t i = 0; i < nConds; ++i) {
        if (conds[i].cond.dim == XN_COND_NONE) {
            continue;
        }
        if (XnPlan_CondHolds(&conds[i].cond, ctx) != 0) {
            continue;                        // 条件成立 ⇒ 执行
        }
        XnOpSkip& sk = items[w];
        sk.op = conds[i].op;
        sk.reason = XN_SKIP_CONDITION;
        sk.detail = sCondDetail(conds[i].cond.dim);
        ++w;
    }
    XnSkipSet* set = nullptr;
    const XnStatus stSet = sAllocArray<XnSkipSet>(arena, 1, &set);
    if (stSet != XN_OK) {
        return stSet;
    }
    set->structSize = static_cast<int32_t>(sizeof(XnSkipSet));
    set->nItems = nSkip;
    set->items = items;
    *out = set;
    return XN_OK;
}

// ── 工位分段计划：按**装夹顺序**给工序分组并编号（**工位号由本层算**）────────
//
// **本入口只出元数据，不改 IR**：IR 侧已有 `XN_LINK_STATION`（`Motion/Toolpath.h`
// 的段级标记），但**引擎内无任何生产者**（W116 缺口 ⑥）⇒ 本层出计划，宿主照着
// 计划给 IR 打标记（"多工序 → 一条 IR"的拼接层尚不存在 ⇒ 打标动作在调用方）。
//
// **为什么工位号必须由本层算**（W118 §2.5 的危害实例）：装夹#1 原点 (0,0,0)、
// 装夹#2 原点 (120,0,0)；宿主若按**刀具号**排序 ⇒ 标记序 = [#2,#1] 而表序 =
// [#1,#2] ⇒ 写出器在 Move 0 切 G54（应是 G55）⇒ **NC 坐标系与实际装夹完全
// 反过来** ⇒ 偏 120.0 mm ⇒ 过切 / 撞夹具。⇒ **调用方不得自行编号**。
//
// **不自动修正**（铁律）：被抑制的工序（`enabled = 0`）**仍然参与装夹分组**——
// 它仍是一道工序；它的 `isNewStation` 仍按"该装夹的**第一道参与工序**"判定。
// 本层**不**替调用方决定"没 Move 就不算第一道"（本层看不到 Move）⇒ 只给元数据，
// 由调用方结合"该工序有没有 Move"决定打不打标。
extern "C" XnStatus XnWorkflow_PlanStations(int32_t part, const XnHandle* ops, int32_t nOps,
                                            XnStationPlanEntry* out, int32_t cap, int32_t* nOut)
{
    /* ── ① 入参校验（**任何落笔之前** ⇒ 失败时出参逐字节未改写） ────────── */
    if (part < 0 || nOps < 0 || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (ops == nullptr && nOps > 0) {
        return XN_BAD_PARAM;                   // 有条目却没数组
    }
    if (out == nullptr && cap > 0) {
        return XN_BAD_PARAM;                   // 有容量却没接收数组
    }

    /* ── ② 空程序：**合法状态**，不报错（空程序不是失败） ─────────────── */
    if (nOps == 0) {
        if (nOut != nullptr) {
            *nOut = 0;
        }
        return XN_OK;
    }

    /* ── ③ 逐工序取装夹归属（**只走 L5 的读入口**：不碰存储层载荷） ────── */
    XnArena* scratch = nullptr;               // 临时 Arena（用完即释放）
    XnStatus st = XnArena_Create(&scratch, nullptr);
    if (st != XN_OK) {
        return st;                             // XN_OOM
    }
    XnStationRec* recs = nullptr;
    st = sAllocArray<XnStationRec>(scratch, nOps, &recs);
    if (st != XN_OK) {
        XnArena_Destroy(scratch);
        return st;                             // XN_OOM（配额不足）
    }
    for (int32_t i = 0; i < nOps; ++i) {
        const XnHandle op = ops[i];
        if (op == XN_HANDLE_NULL) {
            XnArena_Destroy(scratch);
            return XN_BAD_PARAM;               // 空句柄：非法入参
        }
        if (XN_HANDLE_PARTITION(op) != part) {
            XnArena_Destroy(scratch);
            return XN_WRONG_PARTITION;         // 真实病因：跨分区引用（D-58/D-69）
        }
        XnOperation o;
        const XnStatus stOp = XnOperation_Ask(op, &o);
        if (stOp != XN_OK) {
            XnArena_Destroy(scratch);
            return (stOp == XN_WRONG_PARTITION) ? XN_WRONG_PARTITION : XN_BAD_PARAM;
        }                                        // 句柄悬空 ⇒ XN_BAD_PARAM
        XnGroup g;
        const XnStatus stGrp = XnGroup_Ask(o.group, &g);
        if (stGrp != XN_OK) {
            XnArena_Destroy(scratch);
            return (stGrp == XN_WRONG_PARTITION) ? XN_WRONG_PARTITION : XN_BAD_PARAM;
        }
        XnSetup s;
        const XnStatus stSetup = XnSetup_Ask(g.setup, &s);
        if (stSetup != XN_OK) {
            XnArena_Destroy(scratch);
            return (stSetup == XN_WRONG_PARTITION) ? XN_WRONG_PARTITION : XN_BAD_PARAM;
        }
        recs[i].setup = g.setup;
        recs[i].setupSeq = s.seq;
        recs[i].groupSeq = g.seq;
        recs[i].opSeq = o.seq;
        recs[i].opNumber = o.number;
        recs[i].callerIdx = i;
    }

    /* ── ④ 排序（工位序 → 工位内序 → 调用方下标） ⇒ 计划按工位顺序排列 ── */
    sSortStations(recs, nOps);

    /* ── ⑤ 容量检查（**两段式失败契约**：需求数写 `nOut`；`out` 不改写） ── */
    if (cap < nOps) {
        if (nOut != nullptr) {
            *nOut = nOps;                       // **需求数**（不是写入数）
        }
        XnArena_Destroy(scratch);
        return XN_OVERFLOW;
    }

    /* ── ⑥ 落笔：逐工位编号 + 标出各工位的**第一道参与工序** ─────────── */
    int32_t station = -1;
    XnHandle curSetup = XN_HANDLE_NULL;
    for (int32_t k = 0; k < nOps; ++k) {
        const XnStationRec& r = recs[k];
        const bool newStation = (k == 0) || (r.setup != curSetup);
        if (newStation) {
            ++station;                          // 工位号：按装夹顺序连续编号（0 起）
            curSetup = r.setup;
        }
        out[k].structSize = static_cast<int32_t>(sizeof(XnStationPlanEntry));
        out[k].opIndex = r.callerIdx;           // 回指调用方给定数组的下标
        out[k].station = station;
        out[k].isNewStation = newStation ? 1 : 0;
        out[k].pad0 = 0;
    }
    if (nOut != nullptr) {
        *nOut = nOps;
    }
    XnArena_Destroy(scratch);
    return XN_OK;
}
