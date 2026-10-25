/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Clash.cpp
 *  模块:   sim（L9 仿真与验证） / clash（碰撞检测）
 *  职责:   刀柄 / 主轴头 / 夹具的逐 Move 求交编排、覆盖披露与漏检边界计数
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层不建几何，只编排"发什么问、期待什么答"**（`Clash.h` 的定位）。
 *      求交 / 布尔 / 加速结构一律走 XK，而 XK 未接入 ⇒ 本层把几何能力做成
 *      **注入点**（`XnSimClashBackend`）：调用方注入求交回调，本层负责
 *      ① 逐 Move 分段与段范围取舍；② 组件分解（刃部 / 刀柄 / 夹头 / 主轴头）；
 *      ③ 关节角可用性判定（5 轴姿态由 `XnMove` 内嵌的 `a`/`b`/`c` 重建）；
 *      ④ 命中记录（**逐条带 `moveIndex`**，可审计性强制）；⑤ 覆盖披露与
 *      漏检边界计数。
 *
 *      **注入点就是"几何已接入"的那条线**：无后端 ⇒ 一项都检不了 ⇒ 本入口
 *      返回 `XN_NOT_IMPLEMENTED`（**不写结果**）——返回 `XN_OK` 等于宣告
 *      "检过了、干净"，那是**假绿**（D-18 禁止）。有后端 ⇒ 逐项真实执行。
 *
 *      **"没检"必须能说清为什么没检**（`Clash.h` 的头文件纪律）。故本层用
 *      两套披露并行表达：覆盖位（`XN_CLASHCOV_*`，**被置位 ⟺ 该检查确实执行
 *      过**）+ 逐组件跳过原因（`XnSimClashResult.skips[]`）+ 漏检边界计数
 *      （`nHolderSkipMoves` / `nNoJointMoves`）。
 *
 *      **三件不同的事，不合并成一个布尔值**（10 篇 §4）：刃口过切 / 刀柄干涉
 *      / 主轴头碰撞的处置等级不同，故 `XnSimClash_Disposition` 按命中部位给出
 *      可接受 / 须改 / 事故三级；**命中本身不是失败**——命中写进结果，返回码
 *      仍是 `XN_OK`（或 `XN_SIM_CLASH_FOUND`），**绝不**把"检到碰撞"报成
 *      `XN_SIM_FAULT`。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **夹头锥度无来源**：`Clash.h` 的组件分解表写"夹头：半径由 taper 定"，
 *         而 `XnTool` **没有**锥度字段（锥度在机床侧 `XnSpindle.taper`）。
 *         ⇒ 本实现取"刀柄半径与夹头半径的较大者"（保守：多报不漏报），
 *         夹头与刀柄合并为一个 `XN_HIT_HOLDER` 组件。待裁：`XnTool` 追加锥度
 *         字段，或 `XnSimHitKind` 追加独立的"夹头"取值（后者是 ABI 变更）。
 *      ② **"半无限"长度取约定上限**：`XnTool` 无柄长字段（只有
 *         `fluteToHolder`），故柄长取本层约定的 `kSemiInfiniteLenMm`
 *         （1000 mm）。取有限值而非真无穷是为了让后端能构造有界几何；
 *         1000 mm 远大于任何实际刀柄，**只多报不漏报**。
 *      ③ **`skipNoJoint == 0` 的语义未定义**：头文件只写"非 0 = 关节角缺失
 *         即跳过该 Move（默认 1）"，未写 0 时的行为。本实现的解释见
 *         `sPlanComponents` 的注记（0 = 允许用刀轴近似，但仍计数披露）。
 *         待裁：把该字段的两种取值在冻结头里写死。
 *      ④ **夹具命中不升级状态码**：按 `Clash.h` 的 @retval 字面口径，
 *         `XN_SIM_CLASH_FOUND` 由**刀柄 / 主轴头**命中触发，**夹具命中
 *         不触发**（`nFixtureHits` 仍如实给出）。工业上夹具干涉同样不可
 *         接受 ⇒ 待裁：夹具命中是否应升级。
 *      ⑤ **EDGE 与 FLANK 共用刃部包络**：`Clash.h` 的组件表只给"刃部"一行
 *         （半径 `dia/2 + wearR`、长度 `fluteLen`、近端 0），而
 *         `XnSimHitKind` 把刃口与刃侧分成两个取值。⇒ 本层按契约"每个
 *         （组件 × 检测对象）发一次查询"分别发两次，几何相同、**判定归
 *         后端**（后端可只对刃口区报 `CUTTING_EDGE`、对刃身区报 `FLANK`）；
 *         本层不做几何去重（那需要几何能力）。
 *      ⑥ **`clearance` 无处传递**：`XnSimClashOpts.clearance`（最小允许间隙）
 *         在 `XnSimClashQuery` 里**没有对应字段** ⇒ 本层**不消费**该选项，
 *         间隙只能由后端自行从夹具模型读取。待裁：查询契约追加间隙字段，
 *         或明确该选项由后端自行解释。
 *      ⑦ **"夹具未检"的原因无披露位**：`XnSimClashSkip` 在**整个公共面**只有
 *         **一处**存储位——`XnSimClashResult.skips[]`，其下标是**组件**维度
 *         （`XnSimHitKind`：刃口 / 刃侧 / 刀柄 / 主轴头），而夹具是**目标**
 *         维度 ⇒ 公共面**没有**目标维度的跳过原因槽 ⇒ `XN_CLASHSKIP_NO_FIXTURE`
 *         （`Clash.h` 的枚举值 5）**至今无写入方**。⇒ 本层如实交付的是**事实**：
 *         覆盖位 `XN_CLASHCOV_FIXTURE` **不置位** ⇒ 调用方读得到"夹具未检"
 *         （D-18：未置位即"未检"，不得读作"检过且没问题"）；**"为什么没检"目前
 *         无处可写**。⇒ ★ **不得**把 `XN_CLASHSKIP_NO_FIXTURE` 硬塞进组件位
 *         （那会说谎：刃口 / 刀柄对**工件 / 毛坯**的检测照做 ⇒ 说成"因无夹具
 *         被跳过"是误归因）。待裁：在 `XnSimClashResult` 追加**目标维度**的
 *         跳过原因数组（纯追加 ⇒ 触发版本递增与 ABI 基线重拍）——本波**未获
 *         授权改公共头** ⇒ 只登记，不实施。
 *         ★ **rev5（A2 / 方案 D2）——缺口 ⑦ 消解了一半**：门面级入口
 *         （`XnSim_RunClash`）已按 D2 把"夹具**被请求**（`XnFixture.active != 0`）
 *         但**无实体**（`XnFixture.solid == XN_HANDLE_NULL`）"这一事实**如实计入**
 *         `rep.nSkipped`（**项**；**未请求**（`active == 0`）⇒ **不计入**，不误报
 *         "报告不完整"）⇒ ⇒ 报告被标注为"不完整" ⇒ 调用方不会把"夹具没检"读成
 *         "检过且干净"（D-18）。⚠️ **"为什么没检"的**原因**位仍然无处可写**
 *         ⇒ 本缺口**只消解了"是否未检"这一半**；"目标维度跳过原因槽"仍登记为
 *         **待裁项**（台账 D-293）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath、sim/sim、sim/clash
 *  导出:   XnSimClash_Check、XnSimClash_Disposition、XnSimClash_SkipText
 *  不变量: 每个 hit 的 `moveIndex` 落在 `[0, XnToolpath_Count)`；覆盖位
 *          `XN_CLASHCOV_*` 置位 ⟺ 对应检查**确实执行过**；检出碰撞时绝不
 *          修改刀路（只报告）；遍历按 Move 序号与固定枚举序升序
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev5  **A2（方案 D2）**：① "夹具被请求 ＋ 无实体"的**选项级**
 *                      判据**收拢到层内内部头** `src/Sim/SimFacade.h`
 *                      （`xn_sim_facade::sClashFixtureUnavailable`）⇒ 与门面级
 *                      **来源级**判据 `sFixtureRequestedAbsent` **同处一份真相**
 *                      ⇒ 不可能分叉；★ **判式与取值一字未改** ⇒ 本层行为**逐位
 *                      不变**；② 文件头缺口 ⑦ 补记 **D2 已消解"是否未检"这一半**
 *                      （"为什么没检"的原因位仍待裁，台账 D-293）。
 *                      **零公共头改动**（零 ABI）。
 *      2026-10-25  rev4  **W-A（夹具链路贯通）**：① 缺省表的调用点补上**夹具
 *                      来源**实参（直调入口无工序上下文 ⇒ 传空 ⇒ **缺省值一字
 *                      未动** ⇒ 直调路径逐位不变）；② "夹具被请求 ＋ 无实体"
 *                      这条路径**具名**为 `sFixtureUnavailable`（单一真相源）并
 *                      在**产生事实的地方**就地登记披露缺口（新增缺口 ⑦：
 *                      `XN_CLASHSKIP_NO_FIXTURE` **无写入方**——公共面没有
 *                      **目标维度**的跳过原因槽）。**零公共头改动**（零 ABI）；
 *                      **判定与错误码一字未动** ⇒ 既有行为零漂移。
 *      2026-10-20  rev3  **W94（第三类浮点入参审计）**：补两处 `isfinite` 守卫
 *                      ——① `opts->head`（`XnSimHeadEnv`）的三个 double（仅在
 *                      `valid != 0` 即**真被读**时判）；② 后端答案的 `depth` /
 *                      `pt`（写入命中记录**之前**判）。非有限 ⇒ `XN_BAD_PARAM`
 *                      （**不夹值、不换缺省**；既有判据与错误码**一字不动**，
 *                      D-102 ①）。缺口 ⑥（`clearance` 无处传递）**维持不变**。
 *      2026-10-20  rev2  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（L9 仿真实现组：碰撞检测编排 / 覆盖披露 / 漏检边界）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"

/* **层内内部头**（碰撞缺省表的**单一真相源**；`sClashDefaultOpts`）——见
   `src/Sim/SimFacade.h` 的同款说明：缺省表若在门面与本文件各存一份 ⇒ **两份
   真相** ⇒ 迟早分叉 ⇒ 门面检出的东西与直调检出的东西不一样 ⇒ 不可审计。 */
#include <Sim/SimFacade.h>

#include <cmath>
#include <math.h>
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

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr double kSemiInfiniteLenMm = 1000.0;  ///< "半无限"组件的约定长度上限（mm）
constexpr int32_t kHitKindCount = 4;           ///< `XnSimHitKind` 的取值个数

/// 命中部位 → 组件位掩码（**固定序**：刃口 → 刃侧 → 刀柄 → 主轴头）。
constexpr uint32_t kCompMaskOf[kHitKindCount] = {
    XN_CLASHCMP_EDGE, XN_CLASHCMP_FLANK, XN_CLASHCMP_HOLDER, XN_CLASHCMP_HEAD
};

/// 命中部位 → 检测对象位掩码（**固定序**：工件 → 夹具 → 毛坯 → 刀柄）。
constexpr uint32_t kTargetMaskOf[kHitKindCount] = {
    XN_CLASHTGT_WORKPIECE, XN_CLASHTGT_FIXTURE, XN_CLASHTGT_STOCK, XN_CLASHTGT_HOLDER
};

/// 单个刀具组件的包络（**内部形态**；由 `Clash.h` 的组件分解表导出）。
typedef struct XnSimCompGeom {
    double radius;  ///< 组件半径（mm）
    double length;  ///< 组件沿刀轴的长度（mm）
    double offset;  ///< 组件近端距刀尖的距离（mm）
} XnSimCompGeom;

/// 组件参与判定的结论（**内部形态**）。
typedef struct XnSimClashPlan {
    bool           edge;        ///< 刃口 / 刃侧参与
    bool           holder;      ///< 刀柄 / 夹头参与
    bool           head;        ///< 主轴头参与
    XnSimClashSkip edgeSkip;    ///< 刃口 / 刃侧跳过原因
    XnSimClashSkip holderSkip;  ///< 刀柄 / 夹头跳过原因
    XnSimClashSkip headSkip;    ///< 主轴头跳过原因
} XnSimClashPlan;

/// 命中部位 → 处置等级（`XN_DISP_*`）。
XnSimDisposition sDispositionOf(XnSimHitKind kind)
{
    switch (kind) {
    case XN_HIT_CUTTING_EDGE:
    case XN_HIT_FLANK:
        return XN_DISP_ACCEPT;
    case XN_HIT_HOLDER:
        return XN_DISP_REWORK;
    case XN_HIT_SPINDLE_HEAD:
        return XN_DISP_ACCIDENT;
    default:
        return XN_DISP_ACCIDENT;  // 未登记部位取**最严**等级（保守默认）
    }
}

/// 机床构型是否为**五轴**（需要关节角重建姿态）。
bool sIsFiveAxis(XnKinType kin)
{
    switch (kin) {
    case XN_KIN_TABLE_TABLE:
    case XN_KIN_TABLE_HEAD:
    case XN_KIN_HEAD_TABLE:
    case XN_KIN_HEAD_HEAD:
    case XN_KIN_MIXED:
        return true;
    case XN_KIN_3AXIS:
    case XN_KIN_MILLTURN:
    default:
        return false;
    }
}

/// 该 Move 是否为**切削段**（刀柄检测的段范围取舍；见 `Clash.h` 的 @note）。
bool sIsCutSegment(XnMoveKind kind)
{
    return kind == XN_MOVE_FEED || kind == XN_MOVE_ARC || kind == XN_MOVE_HELIX ||
           kind == XN_MOVE_TROCHOID || kind == XN_MOVE_DRILL;
}

/// 刃部包络：半径 `dia/2 + wearR`、长度 `fluteLen`、近端距刀尖 0。
///
/// 磨损带 `wearR` 计入刃部半径——过切判定须按**磨损后的实际刃口**，否则
/// 新刀合格、旧刀漏报的假绿会出现在批次后半程（`Clash.h` 的组件分解表）。
XnSimCompGeom sEdgeGeom(const XnTool* tool)
{
    XnSimCompGeom g;
    g.radius = 0.0;
    g.length = 0.0;
    g.offset = 0.0;
    if (tool == nullptr) {
        return g;  // 防御：参与判定的分支已保证刀具存在
    }
    g.radius = tool->dia * 0.5 + tool->wearR;
    g.length = tool->fluteLen;
    g.offset = 0.0;
    return g;
}

/// 刀柄 / 夹头包络：半径取刀柄与夹头的**较大者**、长度半无限、近端 `fluteToHolder`。
///
/// 夹头锥度取自机床（`XnSpindle.taper`，单位 mm 的公称柄径）；`XnTool` 无锥度
/// 字段（见文件头缺口 ①）⇒ 锥度不可得时退回刀柄半径。
XnSimCompGeom sHolderGeom(const XnTool* tool, const XnMachine* mach)
{
    XnSimCompGeom g;
    g.radius = 0.0;
    g.length = kSemiInfiniteLenMm;
    g.offset = 0.0;
    if (tool == nullptr) {
        return g;  // 防御：参与判定的分支已保证刀具存在
    }
    double radius = tool->shankDia * 0.5;
    if (mach != nullptr && mach->spindle.taper > 0) {
        const double collet = static_cast<double>(mach->spindle.taper) * 0.5;
        if (collet > radius) {
            radius = collet;  // 保守：取大者（多报不漏报）
        }
    }
    g.radius = radius;
    g.length = kSemiInfiniteLenMm;
    g.offset = tool->fluteToHolder;
    return g;
}

/// 主轴头包络：全部取自**注入的** `XnSimHeadEnv`（机床外形未建模 ⇒ 不检）。
XnSimCompGeom sHeadGeom(const XnSimHeadEnv* head)
{
    XnSimCompGeom g;
    g.radius = 0.0;
    g.length = 0.0;
    g.offset = 0.0;
    if (head == nullptr) {
        return g;  // 防御：参与判定的分支已保证外形已注入
    }
    g.radius = head->radius;
    g.length = head->height;
    g.offset = head->standoff;
    return g;
}

/// 组件参与判定（**一次性**算清，各 Move 不再变）。
///
/// 跳过原因优先级：**无机床 > 无刀具 > 主轴头未建模 > 关节角缺失**。
/// 理由：无机床则连"姿态"都无从定义（`XN_CLASHSKIP_NO_MACHINE` 的原意）；
/// 无刀具则组件尺寸未知（半径无来源）；主轴头未建模是**外形数据缺失**，
/// 比前两者更局部，故排其后。
///
/// **`skipNoJoint` 的解释**（头文件未定义 0 的行为，见文件头缺口 ③）：
/// 非 0（默认）⇒ 关节角缺失的 Move **整条跳过**（不发起任何查询），并计入
/// `nNoJointMoves`；0 ⇒ 允许用刀轴近似参与检测，但**仍计入**
/// `nNoJointMoves`（便于调用方量化近似的影响）且覆盖位 `XN_CLASHCOV_JOINT`
/// 不置位。两种模式下"关节角缺失"的事实都被计数披露。
void sPlanComponents(const XnTool* tool, const XnMachine* mach,
                     const XnSimHeadEnv* head, XnSimClashPlan* plan)
{
    plan->edge = false;
    plan->holder = false;
    plan->head = false;
    plan->edgeSkip = XN_CLASHSKIP_NONE;
    plan->holderSkip = XN_CLASHSKIP_NONE;
    plan->headSkip = XN_CLASHSKIP_NONE;

    const bool hasTool = (tool != nullptr);
    const bool hasMach = (mach != nullptr);
    const bool hasHead = (head != nullptr && head->valid != 0);

    // ── 刃口 / 刃侧：只依赖刀具（组件半径与刃长）─────────────────────────
    if (!hasTool) {
        plan->edgeSkip = XN_CLASHSKIP_NO_TOOL;
    } else {
        plan->edge = true;
    }

    // ── 刀柄 / 夹头：需要机床（锥度与姿态）与刀具（柄径与刃长）──────────
    if (!hasMach) {
        plan->holderSkip = XN_CLASHSKIP_NO_MACHINE;
    } else if (!hasTool) {
        plan->holderSkip = XN_CLASHSKIP_NO_TOOL;
    } else {
        plan->holder = true;
    }

    // ── 主轴头：需要注入的外形包络 + 机床（姿态）+ 刀具（近端距离）──────
    if (!hasMach) {
        plan->headSkip = XN_CLASHSKIP_NO_MACHINE;
    } else if (!hasTool) {
        plan->headSkip = XN_CLASHSKIP_NO_TOOL;
    } else if (!hasHead) {
        plan->headSkip = XN_CLASHSKIP_HEAD_UNMODELED;
    } else {
        plan->head = true;
    }
}

}  // namespace

/**
 * @brief 对一条刀路执行碰撞检测（刀柄 / 主轴头 / 夹具）。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts  选项（`structSize` 必须为 `sizeof(XnSimClashOpts)`；可空 = 默认）。
 * @param[in]  tp   刀路（只读；本函数**绝不修改**刀路）。
 * @param[out] res  接收结果（`structSize` 必须为 `sizeof(XnSimClashResult)`）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符、句柄跨区或组件/对象掩码为空。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @retval XN_SIM_FAULT 执行失败（原因见 `res->fault`；空刀路 → `XN_SIM_INPUT`，
 *         几何后端查询失败 → `XN_SIM_OTHER`；命中缓冲截断 → `XN_SIM_MEMORY`）。
 * @retval XN_SIM_CLASH_FOUND 检出碰撞（刀柄或主轴头）。
 * @retval XN_NOT_IMPLEMENTED **无几何后端**（`opts->backend` 为空）——本层不建
 *         几何，一项都检不了 ⇒ **不写结果**（返回 `XN_OK` 等于宣告"检过且
 *         干净"，那是假绿）。
 * @note **命中不是失败**：命中写进 `res`，返回码为 `XN_OK` 或
 *       `XN_SIM_CLASH_FOUND`，**绝不**报成 `XN_SIM_FAULT`。
 * @note **覆盖披露**：覆盖位 `XN_CLASHCOV_*` **被置位 ⟺ 对应检查确实执行过**；
 *       逐组件的跳过原因见 `res->skips[]`（下标 = `XnSimHitKind` 取值）。
 * @note **漏检边界**：默认段范围 `XN_CLASHSEG_NONCUT` 下，切削段
 *       （FEED / ARC / HELIX / TROCHOID / DRILL）的刀柄与主轴头**不参与**，
 *       规模由 `res->nHolderSkipMoves` 给出，边界由覆盖位
 *       `XN_CLASHCOV_HOLDER_NONCUT` 标记；改用 `XN_CLASHSEG_ALL` 可消除该
 *       边界（代价 5–10 倍时间），此时置 `XN_CLASHCOV_HOLDER_ALLSEG`。
 */
XnStatus XnSimClash_Check(int32_t part, const XnSimClashOpts* opts,
                          const XnToolpath* tp, XnSimClashResult* res)
{
    if (tp == nullptr || res == nullptr) {
        return XN_BAD_PARAM;
    }
    if (res->structSize != static_cast<int32_t>(sizeof(XnSimClashResult))) {
        return XN_BAD_PARAM;
    }

    // ── 选项归一（可空 = 全部默认）─────────────────────────────────────────
    XnSimClashOpts o = {};
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnSimClashOpts))) {
            return XN_BAD_PARAM;
        }
        o = *opts;
    } else {
        /* ★ **缺省表的唯一实现**（Q-04b / R4）：本段与门面级碰撞入口
           （`XnSim_RunClash`）**共用** `xn_sim_facade::sClashDefaultOpts`
           ⇒ **两份真相不可能发生**。取值逐条照抄自本文件原缺省段
           （**一字未改** ⇒ 直调路径行为逐位不变）。
           ★ **rev2（W-A）**：夹具来源实参传**空** ⇒ 直调入口**无工序上下文**
           ⇒ 夹具三槽（`fixture` / `clearance` / `targets` 的夹具位）保持缺省
           ⇒ **直调路径逐位不变**（夹具缺省仍 = "不检夹具"）。 */
        xn_sim_facade::sClashDefaultOpts(&o, nullptr);
    }
    if (o.components == 0u || o.targets == 0u) {
        return XN_BAD_PARAM;  // 空掩码 = 无从检查（入参错误，不是"检过且干净"）
    }
    if (o.capHits < 0) {
        return XN_BAD_PARAM;
    }
    if (o.hits == nullptr && o.capHits > 0) {
        return XN_BAD_PARAM;  // 容量非零却无缓冲
    }
    if (o.hits != nullptr && o.capHits <= 0) {
        return XN_BAD_PARAM;  // 有缓冲却无容量
    }
    /* **第三类浮点入参（D-94）·主轴头外形包络**：`XnSimHeadEnv` 的三个 double
       经**指针**间接到达（`opts->head`）⇒ 属 B 类盲区、门禁**枚举不到**逐字段
       键 ⇒ 本批按**族级**登记。本层**确实读**它们（`sHeadGeom`：半径 / 高度 /
       近端距离）⇒ 非有限时的后果是**静默的漏检**：
         · `radius` = NaN ⇒ 求交请求的 `compRadius` 是 NaN ⇒ 后端多半回
           "不相交" ⇒ **主轴头碰撞被静默漏检**（本层的头注：主轴头碰撞是
           **安全事故**）；
         · `height` / `standoff` 非有限 ⇒ 同理，组件包络的轴向范围失真。
       本入口**有错误码通道** ⇒ 非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**）；
       判据置于**任何落笔之前** ⇒ `res` 逐字节未改写（实测）。
       ⚠️ **不读不判**：`head->valid == 0`（外形未建模）⇒ 三个字段**根本不读**
       （`sPlanComponents` 置 `headSkip = XN_CLASHSKIP_HEAD_UNMODELED`，
       `sHeadGeom` 不会被调用）⇒ 此时**不拒**（不误拒）。 */
    if (o.head != nullptr && o.head->valid != 0 &&
        (!std::isfinite(o.head->radius) || !std::isfinite(o.head->height) ||
         !std::isfinite(o.head->standoff))) {
        return XN_BAD_PARAM;  // 主轴头包络非有限：不可拿它去发求交请求
    }
    if (o.mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.mach) != part) {
        return XN_WRONG_PARTITION;
    }
    if (o.fixture != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.fixture) != part) {
        return XN_WRONG_PARTITION;
    }
    if (o.tool != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.tool) != part) {
        return XN_WRONG_PARTITION;
    }
    if (o.backend == nullptr || o.backend->query == nullptr) {
        return XN_NOT_IMPLEMENTED;  // 无几何后端：一项都检不了（诚实桩）
    }
    if (XnToolpath_Count(tp) <= 0) {
        res->fault = XN_SIM_INPUT;  // 空刀路：失败**原因出参**，其余字段不动
        return XN_SIM_FAULT;
    }

    // ── 实体读取（刀具 / 机床）：句柄悬空如实上报 ─────────────────────────
    XnTool tool = {};
    const XnTool* toolPtr = nullptr;
    if (o.tool != XN_HANDLE_NULL) {
        const XnStatus st = XnTool_Ask(o.tool, &tool);
        if (st != XN_OK) {
            return st;
        }
        toolPtr = &tool;
    }
    XnMachine mach = {};
    const XnMachine* machPtr = nullptr;
    if (o.mach != XN_HANDLE_NULL) {
        const XnStatus st = XnMachine_Ask(o.mach, &mach);
        if (st != XN_OK) {
            return st;
        }
        machPtr = &mach;
    }
    const XnSimHeadEnv* headPtr = o.head;

    // ── 组件参与判定（一次性算清）─────────────────────────────────────────
    XnSimClashPlan plan;
    sPlanComponents(toolPtr, machPtr, headPtr, &plan);
    if (!plan.edge && !plan.holder && !plan.head) {
        // 一个组件都检不了：如实记录跳过原因，覆盖位全 0
        res->fault = XN_SIM_OK;
        res->nHits = 0;
        res->nHitsTotal = 0;
        res->nEdgeHits = 0;
        res->nHolderHits = 0;
        res->nHeadHits = 0;
        res->nFixtureHits = 0;
        res->nHolderSkipMoves = 0;
        res->nNoJointMoves = 0;
        res->nQueries = 0;
        res->truncated = 0;
        res->coverage = 0;
        for (int32_t i = 0; i < kHitKindCount; ++i) {
            res->skips[i] = XN_CLASHSKIP_NONE;
        }
        res->skips[XN_HIT_CUTTING_EDGE] = plan.edgeSkip;
        res->skips[XN_HIT_FLANK] = plan.edgeSkip;
        res->skips[XN_HIT_HOLDER] = plan.holderSkip;
        res->skips[XN_HIT_SPINDLE_HEAD] = plan.headSkip;
        res->pad0 = 0;
        res->maxHolderDepth = 0.0;
        res->maxHeadDepth = 0.0;
        return XN_OK;
    }

    // ── 结果初始化（成功路径一次性写全）──────────────────────────────────
    res->fault = XN_SIM_OK;
    res->nHits = 0;
    res->nHitsTotal = 0;
    res->nEdgeHits = 0;
    res->nHolderHits = 0;
    res->nHeadHits = 0;
    res->nFixtureHits = 0;
    res->nHolderSkipMoves = 0;
    res->nNoJointMoves = 0;
    res->nQueries = 0;
    res->truncated = 0;
    res->coverage = 0;
    for (int32_t i = 0; i < kHitKindCount; ++i) {
        res->skips[i] = XN_CLASHSKIP_NONE;
    }
    res->skips[XN_HIT_CUTTING_EDGE] = plan.edgeSkip;
    res->skips[XN_HIT_FLANK] = plan.edgeSkip;
    res->skips[XN_HIT_HOLDER] = plan.holderSkip;
    res->skips[XN_HIT_SPINDLE_HEAD] = plan.headSkip;
    res->pad0 = 0;
    res->maxHolderDepth = 0.0;
    res->maxHeadDepth = 0.0;

    // ── 逐 Move 推进（遍历按序号升序，结果与并行度无关，见 P6）────────────
    const bool fiveAxis = (machPtr != nullptr) && sIsFiveAxis(machPtr->chain.kin);
    const int32_t nMoves = XnToolpath_Count(tp);
    int32_t nTotal = 0;
    int32_t nWritten = 0;
    int32_t nEdgeHits = 0;
    int32_t nHolderHits = 0;
    int32_t nHeadHits = 0;
    int32_t nFixtureHits = 0;
    int32_t nQueries = 0;
    int32_t nHolderSkipMoves = 0;
    int32_t nNoJointMoves = 0;
    bool allJointsValid = true;
    bool queriedEdge = false;
    bool queriedHolder = false;
    bool queriedHead = false;
    bool queriedFixture = false;
    bool jointSkipRecorded = false;
    double maxHolderDepth = 0.0;
    double maxHeadDepth = 0.0;

    /* ★ **夹具"检不了"的判据**（单一真相源；`xn_sim_facade::sClashFixtureUnavailable`
       —— **rev5（A2 / D2）**：判据本体**收拢到层内内部头** `src/Sim/SimFacade.h`
       ⇒ 与**来源级**判据 `sFixtureRequestedAbsent`（门面级用它把"被请求但无实体"
       **如实计入 `rep.nSkipped`**）**同处一份真相** ⇒ 不可能分叉；
       **判式与取值一字未改** ⇒ 本层行为逐位不变）：夹具**被请求 ＋ 无实体令牌**
       ⇒ 夹具对象**整体不参与**（下标是**目标**维度 ⇒ **不逐组件记原因**
       ⇒ 见文件头缺口 ⑦）。
       ⚠️ **本判据只产出一个事实**（"夹具未检"）：覆盖位 `XN_CLASHCOV_FIXTURE`
       **不置位** ⇒ 调用方读得到"未检"（D-18）；**"为什么没检"仍无处可写**。 */
    const bool fixtureUnavailable = xn_sim_facade::sClashFixtureUnavailable(&o);

    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus stMv = XnToolpath_At(tp, i, &mv);
        if (stMv != XN_OK || mv == nullptr) {
            return (stMv != XN_OK) ? stMv : XN_BAD_PARAM;
        }

        // ── 段范围取舍：刀柄 / 主轴头默认只参与非切削段 ───────────────────
        bool holderThis = plan.holder;
        bool headThis = plan.head;
        if (sEnumRaw(o.segScope) == XN_CLASHSEG_NONCUT && sIsCutSegment(mv->kind)) {
            if (plan.holder) {
                nHolderSkipMoves += 1;  // 漏检边界规模
            }
            holderThis = false;
            headThis = false;
        }

        // ── 关节角可用性（5 轴姿态由关节角重建）───────────────────────────
        if (fiveAxis && mv->jointValid == 0) {
            nNoJointMoves += 1;
            allJointsValid = false;
            if (o.skipNoJoint != 0) {
                // 关节角缺失 ⇒ **整条 Move 跳过**（不发起任何查询）
                jointSkipRecorded = true;
                continue;
            }
            // 允许近似：关节相关组件改用刀轴（计数仍如实披露）
        }

        for (int32_t k = 0; k < kHitKindCount; ++k) {
            const XnSimHitKind kind = static_cast<XnSimHitKind>(k);
            if ((o.components & kCompMaskOf[k]) == 0u) {
                continue;
            }
            bool participate = false;
            if (kind == XN_HIT_CUTTING_EDGE || kind == XN_HIT_FLANK) {
                participate = plan.edge;
            } else if (kind == XN_HIT_HOLDER) {
                participate = holderThis;
            } else {
                participate = headThis;
            }
            if (!participate) {
                continue;
            }

            XnSimCompGeom geom;
            if (kind == XN_HIT_HOLDER) {
                geom = sHolderGeom(toolPtr, machPtr);
            } else if (kind == XN_HIT_SPINDLE_HEAD) {
                geom = sHeadGeom(headPtr);
            } else {
                geom = sEdgeGeom(toolPtr);
            }

            for (int32_t t = 0; t < kHitKindCount; ++t) {
                const XnSimTarget target = static_cast<XnSimTarget>(t);
                if ((o.targets & kTargetMaskOf[t]) == 0u) {
                    continue;
                }
                if (target == XN_SIM_FIXTURE && fixtureUnavailable) {
                    /* ★ 夹具**被请求 ＋ 无实体** ⇒ 夹具对象整体不参与。
                       **不逐组件记原因**：组件位是**组件**维度（`XnSimHitKind`），
                       夹具是**目标**维度 ⇒ 硬塞进组件位**会说谎**（刃口 / 刀柄对
                       工件 / 毛坯的检测照做）⇒ 见文件头缺口 ⑦。
                       ⇒ 本层如实交付的**事实**是：覆盖位 `XN_CLASHCOV_FIXTURE`
                       **不置位**（调用方据此读出"夹具未检"）。 */
                    continue;
                }

                XnSimClashQuery q = {};
                q.structSize = static_cast<int32_t>(sizeof(XnSimClashQuery));
                q.comp = kind;
                q.target = target;
                q.moveIndex = i;
                q.tip = mv->pt;
                q.axis = mv->axis;
                q.compLength = geom.length;
                q.compRadius = geom.radius;
                q.compOffset = geom.offset;
                q.jointA = mv->a;
                q.jointB = mv->b;
                q.jointC = mv->c;
                q.jointValid = mv->jointValid;
                q.pad1 = 0;

                XnSimClashAnswer ans = {};
                ans.structSize = static_cast<int32_t>(sizeof(XnSimClashAnswer));
                const int32_t qrc = o.backend->query(o.backend->ctx, &q, &ans);
                nQueries += 1;
                if (qrc != 0) {
                    res->fault = XN_SIM_OTHER;  // 后端查询失败：失败原因出参
                    return XN_SIM_FAULT;
                }
                if (kind == XN_HIT_CUTTING_EDGE || kind == XN_HIT_FLANK) {
                    queriedEdge = true;
                } else if (kind == XN_HIT_HOLDER) {
                    queriedHolder = true;
                } else {
                    queriedHead = true;
                }
                if (target == XN_SIM_FIXTURE) {
                    queriedFixture = true;
                }
                if (ans.hit == 0) {
                    continue;
                }
                /* **第三类浮点入参（D-94）·后端答案的浮点**：深度与位置由**注入
                   的几何后端**给出（外部数据）⇒ 有限性由本层把关。
                   非有限深度的后果是**静默的 0**：`ans.depth > maxHolderDepth`
                   对 NaN **恒假** ⇒ `maxHolderDepth` 停在 **0.0** ⇒ 结果写
                   "最大侵入量 = 0" ⇒ **碰撞被静默隐藏**（D-98：漏报 = 过切）。
                   非有限位置 ⇒ 命中记录**不可定位**（本层的硬要求）。
                   ⚠️ **走本入口既有的"后端失败"路径**（`qrc != 0` 同款）⇒
                   `res->fault = XN_SIM_OTHER` + `XN_SIM_FAULT`，**不新造**
                   `XN_BAD_PARAM`：① 两者是**不同的病**——调用方的参数没问题，
                   是**注入的后端违约** ⇒ 报"参数非法"是**误归因**；② 本入口的
                   结果结构在进循环**之前**已被初始化 ⇒ 若只回错误码而不写
                   `res->fault`，调用方拿到的是一份"0 命中 / fault=OK"的
                   **看起来干净**的结果（假绿）⇒ 失败原因**必须**经本入口既有的
                   原因通道（`res->fault`）披露（见本函数 `@retval`）。
                   判据置于**写命中记录之前** ⇒ 该条坏记录**不落进**调用方的
                   命中数组。 */
                if (!std::isfinite(ans.depth) || !std::isfinite(ans.pt.x) ||
                    !std::isfinite(ans.pt.y) || !std::isfinite(ans.pt.z)) {
                    res->fault = XN_SIM_OTHER;  // 后端给了非有限的深度 / 位置
                    return XN_SIM_FAULT;
                }

                // ── 命中记录（**逐条带 moveIndex**，可审计性强制）──────────
                if (nWritten < o.capHits && o.hits != nullptr) {
                    XnSimHit hit = {};
                    hit.target = target;
                    hit.kind = kind;
                    hit.moveIndex = i;
                    hit.pt = ans.pt;
                    hit.depth = ans.depth;
                    o.hits[nWritten] = hit;
                    nWritten += 1;
                }
                nTotal += 1;
                if (kind == XN_HIT_CUTTING_EDGE || kind == XN_HIT_FLANK) {
                    nEdgeHits += 1;
                } else if (kind == XN_HIT_HOLDER) {
                    nHolderHits += 1;
                    if (ans.depth > maxHolderDepth) {
                        maxHolderDepth = ans.depth;
                    }
                } else {
                    nHeadHits += 1;
                    if (ans.depth > maxHeadDepth) {
                        maxHeadDepth = ans.depth;
                    }
                }
                if (target == XN_SIM_FIXTURE) {
                    nFixtureHits += 1;
                }
            }
        }
    }

    // ── 覆盖位（**被置位 ⟺ 对应检查确实执行过**）─────────────────────────
    uint32_t coverage = 0;
    if (queriedEdge) {
        coverage |= XN_CLASHCOV_EDGE;
    }
    if (queriedHolder) {
        coverage |= XN_CLASHCOV_HOLDER;
    }
    if (queriedHead) {
        coverage |= XN_CLASHCOV_HEAD;
    }
    if (queriedFixture) {
        coverage |= XN_CLASHCOV_FIXTURE;
    }
    if (fiveAxis && allJointsValid && nQueries > 0) {
        coverage |= XN_CLASHCOV_JOINT;
    }
    if (sEnumRaw(o.segScope) == XN_CLASHSEG_NONCUT) {   // **按位取值**（不读枚举值）
        coverage |= XN_CLASHCOV_HOLDER_NONCUT;  // 漏检边界生效
    } else {
        coverage |= XN_CLASHCOV_HOLDER_ALLSEG;  // 全程检测，无漏检边界
    }

    res->nHits = nWritten;
    res->nHitsTotal = nTotal;
    res->nEdgeHits = nEdgeHits;
    res->nHolderHits = nHolderHits;
    res->nHeadHits = nHeadHits;
    res->nFixtureHits = nFixtureHits;
    res->nHolderSkipMoves = nHolderSkipMoves;
    res->nNoJointMoves = nNoJointMoves;
    res->nQueries = nQueries;
    res->truncated = (nTotal > nWritten) ? 1 : 0;
    if (res->truncated != 0) {
        res->fault = XN_SIM_MEMORY;  // 截断留痕（返回码仍为成功，见 Report.h 口径）
    }
    res->coverage = coverage;
    res->skips[XN_HIT_CUTTING_EDGE] = plan.edgeSkip;
    res->skips[XN_HIT_FLANK] = plan.edgeSkip;
    res->skips[XN_HIT_HOLDER] = plan.holderSkip;
    res->skips[XN_HIT_SPINDLE_HEAD] = plan.headSkip;
    if (jointSkipRecorded && res->skips[XN_HIT_HOLDER] == XN_CLASHSKIP_NONE) {
        res->skips[XN_HIT_HOLDER] = XN_CLASHSKIP_NO_JOINT;
    }
    if (jointSkipRecorded && res->skips[XN_HIT_SPINDLE_HEAD] == XN_CLASHSKIP_NONE) {
        res->skips[XN_HIT_SPINDLE_HEAD] = XN_CLASHSKIP_NO_JOINT;
    }
    res->maxHolderDepth = maxHolderDepth;
    res->maxHeadDepth = maxHeadDepth;

    if (nHolderHits > 0 || nHeadHits > 0) {
        return XN_SIM_CLASH_FOUND;  // **命中不是失败**：状态码披露碰撞
    }
    return XN_OK;
}

/**
 * @brief 取某命中部位的处置等级。[STABLE]
 * @param[in] kind 命中部位（`XnSimHitKind` 取值）。
 * @return 对应的处置等级：刃口 / 刃侧 = `XN_DISP_ACCEPT`，刀柄 = `XN_DISP_REWORK`，
 *         主轴头 = `XN_DISP_ACCIDENT`；**未登记部位取最严的 `XN_DISP_ACCIDENT`**
 *         （保守默认：宁可使调用方按事故处理，不可把未知部位读成可接受）。
 * @note **这是"不合并成一个布尔值"的落点**：三个部位的处置不同，调用方必须
 *       按等级分别决策（刃口可接受、刀柄须改、主轴头是事故）。
 */
XnSimDisposition XnSimClash_Disposition(XnSimHitKind kind)
{
    return sDispositionOf(kind);
}

/**
 * @brief 取跳过原因的文本描述。[STABLE]
 * @param[in] skip 跳过原因（`XnSimClashSkip` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 * @note 记号为稳定 ASCII 记号（`no_machine` / `no_tool` / `head_unmodeled` /
 *       `no_joint` / `no_fixture` / `no_backend`），供 CI 逐字节比对与 UI 解析，
 *       不随语言环境变化。
 */
const char* XnSimClash_SkipText(XnSimClashSkip skip)
{
    switch (skip) {
    case XN_CLASHSKIP_NONE:
        return "none";
    case XN_CLASHSKIP_NO_MACHINE:
        return "no_machine";
    case XN_CLASHSKIP_NO_TOOL:
        return "no_tool";
    case XN_CLASHSKIP_HEAD_UNMODELED:
        return "head_unmodeled";
    case XN_CLASHSKIP_NO_JOINT:
        return "no_joint";
    case XN_CLASHSKIP_NO_FIXTURE:
        return "no_fixture";
    case XN_CLASHSKIP_NO_BACKEND:
        return "no_backend";
    case XN_CLASHSKIP_OTHER:
        return "other";
    default:
        return "unknown";
    }
}
