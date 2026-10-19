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
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **Setup 层无读入口**：冻结头 `Setup.h` 提供 `XnGroup_Ask` 与
 *         `XnOperation_Ask`，但**没有装夹读入口**（无 XnSetup_Ask）——而排序
 *         键的第一级（`Setup.seq`）与机床能力检查所需的 `Setup.machine` 都在
 *         装夹属性里。
 *         本实现因此经 `XnStore_Lookup` 直接读 `XN_STORE_SETUP` 的载荷
 *         （载荷布局即 `Setup.h` 的 `XnSetup`），并用 `XnStore_ClassOf` 核对
 *         类别，确保不会把别的实体当装夹读。**建议 Setup 层补一个装夹读入口**
 *         （追加式，不动既有 ABI），届时本处可退回公共读入口。
 *      ② **跳过原因无处落库**：`XnOperation` 无"跳过原因"字段，L5 也没有对应
 *         的写入口。本层因此**自持一张跳过原因侧表**（工序句柄 → 原因 + 说明）。
 *         代价如实登记：该侧表**不随工程文件持久化**——"这一道为什么没跑"在
 *         存档往返后会丢失。**建议 `Setup.h` 在 `XnOperation` 末尾追加**跳过
 *         原因字段（**不得插入**：插入会让已存档的工序整体错位）。
 *      ③ **机床能力表缺"测头"项**：`XnMachine` 无测头字段，故 `needProbe` 一项
 *         **判不了**——计入 `nUndetermined`，**不**计入"无违反"。
 *      ④ **无几何依赖 ⇒ 无诚实桩**：排序、抑制、条件跳过与三类可判的约束检查
 *         全是纯簿记，全部真实实现；本文件**不返回** XN_NOT_IMPLEMENTED。
 *         残料依赖一类判据**判不了**（需区域级余量查询），按纪律计入未判定。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、core/store、core/thread、
 *           tool/tool、machine/machine、setup/setup、plan/template、plan/workflow
 *  导出:   XnWorkflow_Order、XnWorkflow_Check、XnWorkflow_SetEnabled、
 *          XnWorkflow_SetSkip、XnWorkflow_Evaluate
 *  不变量: 排序结果中同一装夹的工序连续（不同装夹不混排）；抑制 / 跳过不改变
 *          任何工艺参数（只改标志与跳过原因）；报告中每条违反都带定位下标与
 *          严重级；未判定的约束单列计数，不计入"无违反"
 *  线程:   ctx-confined（数据；跳过原因侧表在引擎级共享，初始化期写、运行期读写）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：工序排序 / 约束检查 /
 *                         抑制与跳过）
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Setup/Setup.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"

#include <stddef.h>

namespace {

// ── 容量常量（固定容量 ⇒ 运行期零分配）────────────────────────────────────
constexpr int32_t kWfMaxGroups   = 256;  ///< 单装夹的组数上限
constexpr int32_t kWfMaxOps      = 256;  ///< 单组的工序数上限
constexpr int32_t kWfMaxSkipRows = 256;  ///< 跳过原因侧表条目数上限

/// 跳过原因侧表条目（工序句柄 → 原因 + 说明；见文件头缺口 ②）。
struct XnSkipRow {
    XnHandle     op;      ///< 工序句柄
    XnSkipReason reason;  ///< 跳过原因
    const char*  detail;  ///< 说明（借用视图；须为常量或长期存活）
    int32_t      used;    ///< 非 0 = 已被占用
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

/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致。
///
/// @note 分区对象只能经绑定关系取（`Store.h`：本引擎不设全局上下文注册表），
///       故"分区号 → 分区对象"这条路上唯一的入口是 `XnThread_Current`。
XnStatus sResolvePartition(int32_t part, XnPartition** out)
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
        return XN_WRONG_PARTITION;           // 线程未绑定分区
    }
    int32_t id = 0;
    const XnStatus stId = XnThread_PartitionId(bound, &id);
    if (stId != XN_OK) {
        return stId;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;           // 绑到的分区不是调用方指定的那个
    }
    *out = bound;
    return XN_OK;
}

/// 读装夹属性（`seq` / `machine`）——经实体表读载荷，见文件头缺口 ①。
XnStatus sAskSetup(XnHandle setup, XnSetup* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t part = XN_HANDLE_PARTITION(setup);
    XnPartition* p = nullptr;
    const XnStatus stPart = sResolvePartition(part, &p);
    if (stPart != XN_OK) {
        return stPart;
    }
    XnStoreClass cls = XN_STORE_NONE;
    const XnStatus stCls = XnStore_ClassOf(p, setup, &cls);
    if (stCls != XN_OK) {
        return stCls;                        // XN_STALE_HANDLE（句柄悬空）
    }
    if (cls != XN_STORE_SETUP) {
        return XN_BAD_PARAM;                 // 句柄不是装夹
    }
    void* payload = nullptr;
    const XnStatus st = XnStore_Lookup(p, setup, &payload);
    if (st != XN_OK) {
        return st;
    }
    *out = *static_cast<const XnSetup*>(payload);
    return XN_OK;
}

/// 查跳过原因（未登记 ⇒ 无跳过）。
XnSkipReason sSkipReasonOf(XnHandle op)
{
    for (int32_t i = 0; i < s_skipCount; ++i) {
        if (s_skips[i].used != 0 && s_skips[i].op == op) {
            return s_skips[i].reason;
        }
    }
    return XN_SKIP_NONE;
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
    const XnStatus stSetup = sAskSetup(setup, &s);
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
            XnOpOrderItem& it = items[w];
            it.op = ops[k];
            it.tool = op.tool;
            it.setupSeq = s.seq;
            it.groupSeq = grp.seq;
            it.opSeq = op.seq;
            it.enabled = op.enabled;
            it.skipReason = sSkipReasonOf(ops[k]);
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
    const XnStatus stSetup = sAskSetup(setup, &s);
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

    /* ④ 机床能力：策略所需能力机床须支持。*/
    {
        XnMachine m;
        const bool haveMachine = (XnMachine_Ask(s.machine, &m) == XN_OK);
        for (int32_t i = 0; i < nReqs; ++i) {
            const int32_t idx = sIndexOfOp(ord, reqs[i].op);
            if (reqs[i].needOrient != 0) {
                if (!haveMachine) {
                    ++nUndet;
                } else if (m.spindle.orientable == 0) {
                    XnWfViolation& v = viols[nViol];
                    v.kind = XN_WFC_MACHINE;
                    v.sev = XN_WFSEV_ERROR;
                    v.opIndex = idx;
                    v.detail = "machine does not support spindle orientation";
                    ++nViol;
                }
            }
            if (reqs[i].need5Axis != 0) {
                if (!haveMachine) {
                    ++nUndet;
                } else if (sRotaryJoints(m) < 3) {
                    XnWfViolation& v = viols[nViol];
                    v.kind = XN_WFC_MACHINE;
                    v.sev = XN_WFSEV_ERROR;
                    v.opIndex = idx;
                    v.detail = "machine lacks 5-axis linkage capability";
                    ++nViol;
                }
            }
            if (reqs[i].needProbe != 0) {
                ++nUndet;                    // 机床模型无测头字段 ⇒ 判不了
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
    return XnOperation_SetEnabled(op, enabled);
}

// ── 记录一道工序的跳过原因（**保留全部参数**）──────────────────────────────
extern "C" XnStatus XnWorkflow_SetSkip(XnHandle op, XnSkipReason reason,
                                        const char* detail)
{
    if (op == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    if (reason != XN_SKIP_NONE && reason != XN_SKIP_DISABLED &&
        reason != XN_SKIP_CONDITION) {
        return XN_BAD_PARAM;
    }
    XnOperation o;
    const XnStatus st = XnOperation_Ask(op, &o);
    if (st != XN_OK) {
        return st;                          // XN_STALE_HANDLE
    }
    for (int32_t i = 0; i < s_skipCount; ++i) {
        if (s_skips[i].used != 0 && s_skips[i].op == op) {
            s_skips[i].reason = reason;
            s_skips[i].detail = detail;
            return XN_OK;
        }
    }
    if (s_skipCount >= kWfMaxSkipRows) {
        return XN_OVERFLOW;                 // 侧表已满
    }
    s_skips[s_skipCount].op = op;
    s_skips[s_skipCount].reason = reason;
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
    const XnStatus stSetup = sAskSetup(setup, &s);
    if (stSetup != XN_OK) {
        return stSetup;                      // XN_STALE_HANDLE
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
