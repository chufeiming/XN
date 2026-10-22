/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Schedule.cpp
 *  模块:   plan（L11 工艺规划） / schedule（排程与工时）
 *  职责:   换刀路径与换刀时机、工时汇总、刀具寿命估算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层是"算"不是"排"**：它给出换刀次数、刀库行程、工时合计与刀具寿命
 *      消耗，但**不决定**工序顺序、也不决定"跑哪一批"（12 篇 §7）。换刀优化
 *      尤其如此——12 篇 §3.1 明写"规则 + 人工微调是工业界实际做法"，故本层
 *      **只报告当前顺序的代价并给出下界**，由工艺人员决定是否重排。
 *
 *      **换刀路径是确定性的，不是"最优解"**：ATC 的最短换刀路径按
 *      **最近邻 + 平局取小刀位号**求解，固定刀具序列下的路径因此可复现
 *      （P6）。不做 TSP 精确解：换刀顺序由工艺顺序决定，刀库排布是次要
 *      问题，而精确解的代价与不透明性换不来工艺认可。
 *
 *      **代价口径（本实现的自证定义，写在此处以免读码人各自推算）**：
 *      | 量 | 定义 |
 *      |---|------|
 *      | `nChanges` | 所需刀具与"当前在主轴上的刀"不同的次数；主轴初始为空 ⇒ 首把刀必计一次 |
 *      | `minChanges` | 刀具序列中**不同刀具的个数**（下界，非承诺） |
 *      | `stations` | 刀位路径：首位是 `atc.initSta`，其后每次换刀追加目标刀位 |
 *      | `nAtcMoves` | 空行程段数 = 2 × `nChanges`（回库 + 取刀两段） |
 *      | `travelMm` | Σ \|刀位差\| × `pitchMm` |
 *      | `changeTimeSec` | `nChanges` × `timeSec` + `travelMm` × `moveSecPerMm` |
 *
 *      **工时数据经记录传入，不经头文件耦合**：工时由 L9 仿真（或宿主自算）
 *      填入 `XnTimeRecord` 后传入。本层**不 include** L9 的头——工艺规划作为
 *      Component，其依赖面应停在工艺语义与实体层，工时数据由调用方中介传入。
 *
 *      **工时链的构成**（10 篇 §6）：切削时间 + 换刀时间 + 快移时间 +
 *      定位稳定时间。**恒线速段须按实际 rpm 反算进给**——该修正发生在 L9，
 *      本层只汇总，不重算。
 *
 *      **刀具寿命是排程的输入，不是事后统计**：磨损改变有效刃口半径，进而
 *      影响残料与表面质量；多工序排程必须知道"何时换刀"。寿命消耗按 MRR、
 *      切削速度与材料系数估算（10 篇 §6），超过剩余寿命即过载告警。
 *
 *      **本层无几何依赖 ⇒ 无诚实桩**：换刀路径、工时汇总与寿命折算全是纯
 *      簿记与算术，全部真实实现；本文件**不返回** `XN_NOT_IMPLEMENTED`。
 *
 *      **结构体入参的浮点字段必须有限**（D-94 第三类浮点入参）：本层的三个
 *      入参结构体（`XnChangeCost` / `XnTimeRecord` / `XnLifeModel`）都**以结构体
 *      指针**承载浮点 ⇒ 只按入口签名枚举**必然漏掉**这一类。守卫范围按**各
 *      入口实际读取的字段**划分（汇总读工时链四段；寿命读负荷域 ⇒ 互不误拒）；
 *      非有限一律 `XN_BAD_PARAM`，**不自动修正**（不夹值、不换缺省、不静默
 *      忽略），校验置于**任何落笔之前** ⇒ 失败时出参逐字节未改写。
 *
 *      **`XnTool` 在本层只被读一个非浮点字段**：`XnSchedule_ToolLife` 只取
 *      `tool->kind`（写入 `out->toolKind`）⇒ `XnTool` 的 14 个 `double` 本层
 *      **一个都不读** ⇒ 不拒（不误拒；台账记 `NA`）。
 *
 *      **`tool->kind` 的枚举值域必须自守**：`XnTool` 是宿主自备结构 ⇒ `kind` 是
 *      **宿主可写**的公共枚举字段 ⇒ 域外取值**一读即 UB**（D-109 ③）⇒ 本入口
 *      在**任何读取之前**按位取值（`sEnumRaw`）并判域，域外 ⇒ `XN_BAD_PARAM`
 *      （**只报错、绝不修正**：不钳位、不换缺省）；置于**任何落笔之前** ⇒ 失败时
 *      `out` 逐字节未改写；合法入参逐位不变。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、tool/tool、machine/machine、plan/schedule
 *  导出:   XnSchedule_PlanToolChange、XnSchedule_SumTime、XnSchedule_ToolLife、
 *          XnSchedule_CheckTools
 *  不变量: 换刀路径确定性（同输入必得同输出，平局取小刀位号）；换刀次数
 *          不小于不同刀具数；工时合计 = 切削 + 换刀 + 快移 + 定位稳定；
 *          寿命消耗超剩余寿命判过载（MILD 告警，非失败）
 *  线程:   ctx-confined（纯数据；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev3  W210：补 `XnSchedule_ToolLife` 的**刀具用途枚举值域守卫**——
 *                     `tool->kind` 是**宿主可写**的公共枚举字段 ⇒ 域外取值
 *                     **一读即 UB**（D-109 ③）⇒ 本入口在**任何读取之前**按位取值
 *                     （`sEnumRaw`）并判域，域外 ⇒ `XN_BAD_PARAM`（**只报错、
 *                     绝不修正**）；置于**任何落笔之前** ⇒ 失败时 `out` 逐字节
 *                     未改写；合法入参逐位不变。读点 `:419` 的 `out->toolKind =
 *                     tool->kind` 改**按位写入**（不做枚举转换）⇒ 链路上无枚举值
 *                     的读取。**零 ABI**（未动公共头）。
 *      2026-10-20  rev2  W62：结构体入参（`XnChangeCost` / `XnTimeRecord` /
 *                     `XnLifeModel`）的浮点字段拒非有限 ⇒ `XN_BAD_PARAM`（D-94）
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：换刀路径 / 工时汇总 /
 *                         刀具寿命估算）
 *============================================================================*/

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Plan/Schedule.h"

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

// ── 判定用途分类枚举是否合法（**按整数值判**；未登记值按参数非法处理）──────
//
// **值域集合与 `src/Tool/Tool.cpp` 的 `sValidKindRaw` 同一集合**（同一个枚举
// `XnToolKind`）⇒ 两处口径一致（判据集合一字未动，D-102 ①）。
bool sValidKindRaw(int32_t raw)
{
    switch (raw) {
    case XN_TOOL_MILL:
    case XN_TOOL_DRILL:
    case XN_TOOL_TAP:
    case XN_TOOL_BORE:
    case XN_TOOL_REAM:
    case XN_TOOL_CENTER:
    case XN_TOOL_THREAD:
    case XN_TOOL_GROOVE:
    case XN_TOOL_FORM:
        return true;
    default:
        return false;
    }
}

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

// ── 刀位查找：某刀具所在的刀位（最近邻；平局取小刀位号）────────────────────
///
/// @param cur 当前所在刀位（比较基准）。
/// @return 命中的刀位号；未在库 ⇒ -1。
int32_t sNearestStation(const XnAtcLayout* layout, int32_t tool, int32_t cur)
{
    int32_t best = -1;
    int64_t bestDist = 0;
    for (int32_t s = 0; s < layout->nStations; ++s) {
        if (layout->toolAt[s] != tool) {
            continue;
        }
        const int64_t d = (static_cast<int64_t>(s) > static_cast<int64_t>(cur))
                              ? (static_cast<int64_t>(s) - static_cast<int64_t>(cur))
                              : (static_cast<int64_t>(cur) - static_cast<int64_t>(s));
        /* 平局取刀位号较小者：扫描升序 + 严格小于 ⇒ 首个最小者胜。*/
        if (best < 0 || d < bestDist) {
            best = s;
            bestDist = d;
        }
    }
    return best;
}

// ── 刀具序列中的不同刀具数（下界）──────────────────────────────────────────
int32_t sDistinctTools(const int32_t* toolSeq, int32_t n)
{
    int32_t nDistinct = 0;
    for (int32_t i = 0; i < n; ++i) {
        bool seen = false;
        for (int32_t j = 0; j < i; ++j) {
            if (toolSeq[j] == toolSeq[i]) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            ++nDistinct;
        }
    }
    return nDistinct;
}

// ── 结构体入参的浮点守卫（**第三类浮点入参**，D-94）──────────────────────────
//
// 口径（与 W59 的 `src/Motion/Corner.cpp` 同）：**按各入口实际读取的字段**
// 划分 ⇒ 不误拒；非有限一律 `XN_BAD_PARAM`；**不自动修正**（不夹值、不换
// 缺省、不静默忽略）；校验置于**任何落笔之前** ⇒ 失败时出参逐字节未改写。
//
// `XnTimeRecord` 的 6 个 `double`：`cutTimeSec` / `rapidTimeSec` /
// `changeTimeSec` / `settleTimeSec`（工时链四段）/ `mrr`（负荷）/ `toolLifePct`
// （L9 已给出的寿命消耗）⇒ **两个入口读的字段不同**（汇总读四段；寿命读
// 折算域）⇒ 分域守卫，互不误拒。
// `XnLifeModel` 的 3 个 `double`：`baseLifeSec` / `refMrr` / `matFactor`。
// `XnChangeCost` 的 3 个 `double`：`timeSec` / `moveSecPerMm` / `pitchMm`。

/// 换刀成本模型的浮点守卫（`XnSchedule_PlanToolChange` 读**全部三个**）
bool sChangeCostFinite(const XnChangeCost* c)
{
    return isfinite(c->timeSec) && isfinite(c->moveSecPerMm) && isfinite(c->pitchMm);
}

/// 工时记录的**工时链四段**浮点守卫（`XnSchedule_SumTime` 只读这四个）
bool sRecordTimeFinite(const XnTimeRecord* r)
{
    return isfinite(r->cutTimeSec) && isfinite(r->rapidTimeSec) &&
           isfinite(r->changeTimeSec) && isfinite(r->settleTimeSec);
}

/// 工时记录的**寿命折算域**浮点守卫（`XnSchedule_ToolLife` 读 `mrr` /
/// `toolLifePct` / `cutTimeSec`；`rapidTimeSec` / `changeTimeSec` /
/// `settleTimeSec` 本入口**不读** ⇒ 不拒）
bool sRecordToolLifeFinite(const XnTimeRecord* r)
{
    return isfinite(r->mrr) && isfinite(r->toolLifePct) && isfinite(r->cutTimeSec);
}

/// 寿命模型的浮点守卫（`baseLifeSec` / `refMrr`；`matFactor` 由**既有守卫**覆盖）
bool sLifeModelFinite(const XnLifeModel* m)
{
    return isfinite(m->baseLifeSec) && isfinite(m->refMrr);
}

}  // namespace

// ── 规划换刀路径并累计换刀代价（确定性：最近邻 + 平局取小刀位号）──────────
extern "C" XnStatus XnSchedule_PlanToolChange(const int32_t* toolSeq, int32_t n,
                                              const XnAtc* atc, const XnAtcLayout* layout,
                                              const XnChangeCost* cost, XnArena* arena,
                                              XnToolChangePlan** out)
{
    if (atc == nullptr || layout == nullptr || cost == nullptr || arena == nullptr ||
        out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (n < 0 || (toolSeq == nullptr && n > 0)) {
        return XN_BAD_PARAM;
    }
    /* XnAtc 无版本化打头（Machine.h 冻结如此），故只校验其余两个带打头的结构。*/
    if (layout->structSize != static_cast<int32_t>(sizeof(XnAtcLayout)) ||
        cost->structSize != static_cast<int32_t>(sizeof(XnChangeCost))) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）**：本入口读 `cost` 的**全部三个** `double`
       （`pitchMm` 进行程换算、`timeSec` / `moveSecPerMm` 进换刀时间）⇒
       非有限一律 `XN_BAD_PARAM`（不夹值、不换缺省、不静默忽略）。危害：
       `pitchMm = NaN` ⇒ `travelMm` 变 `NaN` ⇒ 换刀时间与总工时**静默失真**；
       `+Inf` ⇒ 行程时间变 `Inf`。校验置于**任何分配与落笔之前** ⇒ 失败时
       不消耗 Arena 配额、调用方出参未改写。 */
    if (!sChangeCostFinite(cost)) {
        return XN_BAD_PARAM;
    }
    if (layout->nStations <= 0 || layout->toolAt == nullptr) {
        return XN_BAD_PARAM;                // 刀位表必须非空
    }
    if (atc->initSta < 0 || atc->initSta >= layout->nStations) {
        return XN_BAD_PARAM;                // 初始刀位越界
    }

    /* 第一遍：数换刀次数（所需刀具与当前在主轴上的刀不同者）。*/
    int32_t nChanges = 0;
    int32_t cur = atc->initSta;
    int32_t curTool = -1;                  // 主轴初始为空
    for (int32_t i = 0; i < n; ++i) {
        if (toolSeq[i] != curTool) {
            ++nChanges;
            curTool = toolSeq[i];
        }
    }
    const int32_t nStations = nChanges + 1;   // 初始刀位 + 每次换刀的刀位
    int32_t* path = nullptr;
    const XnStatus stAlloc = sAllocArray<int32_t>(arena, nStations, &path);
    if (stAlloc != XN_OK) {
        return stAlloc;
    }

    /* 第二遍：走路径（最近邻；平局取小刀位号），并累计行程与换刀时间。*/
    path[0] = atc->initSta;
    int32_t nAtcMoves = 0;
    double travelMm = 0.0;
    cur = atc->initSta;
    curTool = -1;
    int32_t w = 1;
    for (int32_t i = 0; i < n; ++i) {
        const int32_t tool = toolSeq[i];
        if (tool == curTool) {
            continue;                       // 同一把刀 ⇒ 不换刀
        }
        const int32_t target = sNearestStation(layout, tool, cur);
        if (target < 0) {
            return XN_MACH_NO_TOOL;         // 刀库中无此刀
        }
        const int64_t d = (static_cast<int64_t>(target) > static_cast<int64_t>(cur))
                              ? (static_cast<int64_t>(target) - static_cast<int64_t>(cur))
                              : (static_cast<int64_t>(cur) - static_cast<int64_t>(target));
        travelMm += static_cast<double>(d) * cost->pitchMm;
        nAtcMoves += 2;                     // 回库 + 取刀两段空行程
        path[w] = target;
        ++w;
        cur = target;
        curTool = tool;
    }

    XnToolChangePlan* plan = nullptr;
    const XnStatus stPlan = sAllocArray<XnToolChangePlan>(arena, 1, &plan);
    if (stPlan != XN_OK) {
        return stPlan;
    }
    plan->structSize = static_cast<int32_t>(sizeof(XnToolChangePlan));
    plan->nChanges = nChanges;
    plan->minChanges = sDistinctTools(toolSeq, n);
    plan->nAtcMoves = nAtcMoves;
    plan->nStations = nStations;
    plan->travelMm = travelMm;
    plan->changeTimeSec = static_cast<double>(nChanges) * cost->timeSec +
                          travelMm * cost->moveSecPerMm;
    plan->stations = path;
    *out = plan;
    return XN_OK;
}

// ── 校核刀具序列所需的刀具是否都在刀库里 ─────────────────────────────────
extern "C" XnStatus XnSchedule_CheckTools(const int32_t* toolSeq, int32_t n,
                                          const XnAtcLayout* layout)
{
    if (layout == nullptr) {
        return XN_BAD_PARAM;
    }
    if (n < 0 || (toolSeq == nullptr && n > 0)) {
        return XN_BAD_PARAM;
    }
    if (layout->structSize != static_cast<int32_t>(sizeof(XnAtcLayout))) {
        return XN_BAD_PARAM;
    }
    if (n == 0) {
        return XN_OK;
    }
    if (layout->nStations <= 0 || layout->toolAt == nullptr) {
        return XN_BAD_PARAM;
    }
    for (int32_t i = 0; i < n; ++i) {
        bool found = false;
        for (int32_t s = 0; s < layout->nStations; ++s) {
            if (layout->toolAt[s] == toolSeq[i]) {
                found = true;
                break;
            }
        }
        if (!found) {
            return XN_MACH_NO_TOOL;         // 刀库中无此刀
        }
    }
    return XN_OK;
}

// ── 汇总一批工序的工时（总工时 = 切削 + 换刀 + 快移 + 定位稳定）────────────
extern "C" XnStatus XnSchedule_SumTime(const XnTimeRecord* recs, int32_t n,
                                       XnTimeSummary* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnTimeSummary))) {
        return XN_BAD_PARAM;
    }
    if (n < 0 || (recs == nullptr && n > 0)) {
        return XN_BAD_PARAM;
    }
    double cut = 0.0;
    double rapid = 0.0;
    double change = 0.0;
    double settle = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        if (recs[i].structSize != static_cast<int32_t>(sizeof(XnTimeRecord))) {
            return XN_BAD_PARAM;            // 失败路径不写调用方出参
        }
        /* **第三类浮点入参（D-94）**：本入口**只**读工时链四段 ⇒ 守卫这四个
           字段（`mrr` / `toolLifePct` 属负荷域，本入口**不读** ⇒ 不拒）。
           非有限一律 `XN_BAD_PARAM`（不夹 0、不换缺省）：`NaN` 会沿求和传播
           成"总工时未知"（显式失真），`±Inf` 则让总工时变成 ±Inf。校验置于
           **任何落笔之前**（本入口的写回在循环之后）⇒ 失败时出参未改写。 */
        if (!sRecordTimeFinite(&recs[i])) {
            return XN_BAD_PARAM;
        }
        cut += recs[i].cutTimeSec;
        rapid += recs[i].rapidTimeSec;
        change += recs[i].changeTimeSec;
        settle += recs[i].settleTimeSec;
    }
    out->nOps = n;
    out->cutTimeSec = cut;
    out->rapidTimeSec = rapid;
    out->changeTimeSec = change;
    out->settleTimeSec = settle;
    out->totalTimeSec = cut + rapid + change + settle;
    return XN_OK;
}

// ── 估算刀具寿命消耗并判定换刀时机 ───────────────────────────────────────
//
// **MILD 告警的写法（本层最硬的一条纪律）**：消耗超过剩余寿命时，本入口
// **先把结果写满出参**（changeDue / remainingPct 等），**再**返回
// XN_TOOL_OVERLOAD。该码是"成功执行并告警"而非失败——出参是本入口的产品，
// 不写等于把"何时换刀"这个答案吞掉（AGENTS.md：检出问题 ≠ 执行失败）。
extern "C" XnStatus XnSchedule_ToolLife(const XnTool* tool, const XnTimeRecord* rec,
                                        const XnLifeModel* model, double remainPct,
                                        XnToolLife* out)
{
    if (tool == nullptr || rec == nullptr || model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnToolLife))) {
        return XN_BAD_PARAM;
    }
    if (rec->structSize != static_cast<int32_t>(sizeof(XnTimeRecord))) {
        return XN_BAD_PARAM;
    }
    if (model->structSize != static_cast<int32_t>(sizeof(XnLifeModel))) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）**：本入口读 `rec` 的**寿命折算域**（`mrr` /
       `toolLifePct` / `cutTimeSec`）与 `model` 的 `baseLifeSec` / `refMrr` ⇒
       非有限一律 `XN_BAD_PARAM`（不夹值、不换缺省、不静默忽略）。危害：
       `toolLifePct` 为 `NaN` ⇒ `> 0.0` 恒 false ⇒ **L9 已给出的消耗被静默
       丢弃**（改走负荷折算）；`refMrr` 为 `+Inf` ⇒ 负荷比塌成 0 ⇒ 消耗被算成
       0 ⇒ "不用换刀"；`cutTimeSec` 为 `NaN` ⇒ 折算结果为 `NaN`。
       `model->matFactor` 与标量入参 `remainPct` 已由**既有守卫**覆盖（判据与
       错误码原样保留）。校验置于**任何落笔之前** ⇒ 失败时 `out` 逐字节未改写。 */
    if (!sRecordToolLifeFinite(rec) || !sLifeModelFinite(model)) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(model->matFactor) || model->matFactor <= 0.0) {
        return XN_BAD_PARAM;                // 材料系数须为正（1.0 = 基准材料）
    }
    if (!isfinite(remainPct) || remainPct < 0.0) {
        return XN_BAD_PARAM;
    }
    /* **枚举值域守卫（W210）**：`tool->kind` 是**公共结构 `XnTool` 的字段**、
       宿主**可构造**（本入口的刀具由**调用方**给出）⇒ 域外取值**一读即 UB**
       （D-109 ③）⇒ 必须在**任何读取之前**按位取值（`sEnumRaw`）并判域。
       域外 ⇒ `XN_BAD_PARAM`（**只报错、绝不修正**：不钳位、不换缺省——
       `00 篇` §3.3 禁"自动修正"）。置于**任何落笔之前**（本入口的落笔是下方
       的 `out->...`）⇒ 失败时 `out` 逐字节未改写；合法入参逐位不变。 */
    const int32_t toolKindRaw = sEnumRaw(tool->kind);   // **按位取值**（不读枚举值）
    if (!sValidKindRaw(toolKindRaw)) {
        return XN_BAD_PARAM;
    }

    double consumed = 0.0;
    if (rec->toolLifePct > 0.0) {
        consumed = rec->toolLifePct;        // 优先采信 L9 已给出的消耗
    } else if (model->refMrr > 0.0 && model->baseLifeSec > 0.0 && rec->cutTimeSec > 0.0) {
        /* 负荷比 × 时间比 ÷ 材料系数（10 篇 §6）。*/
        consumed = (rec->mrr / model->refMrr) *
                   (rec->cutTimeSec / model->baseLifeSec) / model->matFactor;
    }
    if (!isfinite(consumed) || consumed < 0.0) {
        return XN_BAD_PARAM;                // 负荷数据非法
    }

    const int32_t over = (consumed > remainPct) ? 1 : 0;
    double remaining = remainPct - consumed;
    if (remaining < 0.0) {
        remaining = 0.0;                    // 剩余寿命不记负值
    }
    const int32_t changeDue = ((over != 0) || (remaining <= 0.0)) ? 1 : 0;

    out->consumedPct = consumed;
    out->remainingPct = remaining;
    out->changeDue = changeDue;
    /* **按位写入**（D-109 ③）：`tool->kind` 是宿主给的枚举字段 ⇒ 先按位取整数值、
       再**按位写入**出参（不做枚举转换 ⇒ 链路上没有任何枚举值的读取）。 */
    memcpy(&out->toolKind, &toolKindRaw, sizeof(toolKindRaw));
    out->reason = (changeDue == 0)
                      ? nullptr
                      : ((over != 0) ? "consumption exceeds remaining life"
                                     : "tool life exhausted");
    return (over != 0) ? XN_TOOL_OVERLOAD : XN_OK;
}
