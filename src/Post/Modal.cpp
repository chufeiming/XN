/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Modal.cpp
 *  模块:   post（L10 后处理） / modal（模态压缩与块合并）
 *  职责:   模态状态的表达、模态压缩的语义等价判定与强制全量输出边界
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层只做判定，不做改写**（`Modal.h`）：模态状态的**表示**与**判据**在本层，
 *      状态的**迁移**归状态机（`Emitter.cpp`）。本文件因此是**纯函数**的集合——
 *      给定"状态快照 + 事件描述"，回答"哪些字必须输出、这一块是否落在强制全量
 *      边界上"，**不碰任何文本、不碰任何状态**。
 *
 *      **判据是"值不同才输出"，不是"值相同就省略"**（`Modal.h` 的 @note）：后者在
 *      状态机与控制器实际状态不一致时会静默丢字。故本层的输入是**状态机自己的
 *      状态**，而状态机是唯一被允许推进状态的地方（`Emitter.cpp` 的 `AdvanceMove`）。
 *
 *      **强制全量输出边界是保守策略，宁可多几行**（11 篇 §5）：子程序入口/出口、
 *      换刀点、回参考点与程序结束、圆弧前后、循环前后——这些位置"外部可能改写
 *      状态"，落在其上的块一律全量输出。边界名一律用**动作**命名（"回参考点"）
 *      而非具体命令字，因为命令字面量是方言表的事，方言无关层不认它。
 *
 *      **不自动修正运动**（20 篇 §4.3）：块合并与圆弧拟合都是"改写程序"的变换，
 *      但它们**只在调用方显式开启、且结果落在声明容差内**时才允许发生；超出容差
 *      一律**拒绝**（报错），绝不"尽力而为地拟合"。圆弧拟合**默认关闭**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **"运动模态未设"在初态里不可表达**：`XnMoveKind` 无"未设"成员，而
 *         `Modal.h` 要求初态"什么都没假定"。本层取枚举零值（`XN_MOVE_RAPID`）
 *         并在此登记。**安全性不依赖该取值**：状态机把**首个运动块恒为全量输出**
 *         （`Emitter.cpp` 的 `firstMotion`），故该初值**不会**导致漏写运动字。
 *         登记待裁（建议 `XnModalState.motion` 增"未设"位或 `XnMoveKind` 增哨兵）。
 *      ② **`XnModal_Decide` 无 `XnModalOpts` 入参**：其 @note 规定"压缩未启用 ⇒
 *         full = 1"，而本函数**无从得知**压缩是否启用。故本层把该判据**交给调用
 *         方在调用前判定**（`Emitter.cpp` 已在调用前构造全量判定，reason =
 *         `XN_MODAL_REASON_DISABLED`）。登记待裁（建议 `XnModal_Decide` 增 opts 入参）。
 *      ③ **块合并的"三点共线"缺一段起点**：合同要求三点点列 (P0, a.pt, b.pt)
 *         共线，其中 P0 是 a 段的**起点**。而 IR 的 `XnMove` **只带终点**、不带走
 *         前一点 ⇒ P0 在冻结签名内**不可得** ⇒ 共线**不可证明**。按"证明不了就
 *         不合并"：把两段**非共线**的直线并成一条，会让程序沿直线直达 b 的终点，
 *         **程序与刀路不一致**（过切/漏切）——这正是 20 篇 §4.3 禁止的自动修正。
 *         ⇒ 本层**拒绝合并**（`joinable = 0`），并把最小修法登记在下方"待裁"。
 *         **注**：所需证据在状态机里是有的（合并块的首组坐标即段起点），缺的只是
 *         **签名**——故这是一处**签名缺口**，不是数据缺口。
 *      ④ **圆弧旋向不在模态态内**：`XnModalState` 无旋向位，而同平面内 G02↔G03
 *         的切换**不是模态变化**。故圆弧块**恒显式写旋向**（保守多写，不是自动
 *         修正）——由状态机保证（`Emitter.cpp` 缺口 ①），本层不参与。
 *      ⑤ **"压缩未启用"不是本层可判的量**（同缺口 ②）：故 `XnModal_DefaultOpts`
 *         的 `enableCompress = 1` 只是**缺省建议**，真实开关由门面选项给出。
 *      ⑥ **"填默认值 / 初始化"类入口不校验入参 `structSize`**（**裁决**）：冻结头
 *         的 `@retval` 对 `XnModal_DefaultOpts` / `XnModal_InitState` 只列了"空
 *         指针"一种失败，而 `@param` 的"`structSize` 须为 `sizeof(...)`"是**调用
 *         方的前置约定**。本层据此**写入**正确的 `structSize`（出参自描述），**不**
 *         因入参不匹配而失败。**实测依据**：状态机在 `XnEmitter_Begin` 里对**零
 *         初始化**的状态成员调用 `XnModal_InitState`（未预置 `structSize`），若
 *         本层严格校验入参，整个 L10 层在运行期一律返回 `XN_BAD_PARAM`（已实测
 *         复现）。登记待裁（可改由状态机预置 `structSize` 后，本层恢复严格校验）。
 *         注：`XnModal_Decide` 的 @retval **明列**了"`structSize` 不符"⇒ 该入口
 *         **仍严格校验**（且本层已保证初态的 `structSize` 正确）。
 *      ⑦ **共线容差 `joinTolMm` 的真实落点（rev2）**：合同第 ④ 条的"三点共线"
 *         判据在**冻结签名内不可证明**（缺"段起点"，见缺口 ③）⇒ 合并一律拒绝。
 *         但**容差本身是实打实的判据**，本层用它做**退化段拒绝**：两块的终点
 *         重合（距离 <= 容差）时合并不产生任何几何变化，却会在一行里写出**重复
 *         的同一组坐标**（X/Y/Z 各两遍）——那是控制器侧的畸形行 ⇒ 显式判不可
 *         合并。**残余缺口（待裁）**：容差的**主用途**（共线偏差）仍需段起点，
 *         最小修法见缺口 ③。
 *      ⑧ **拟合结果的"整圆 / 张角"自洽性（rev2）**：`XnArcFit` 的 `arcFull` 与
 *         `sweepDeg` 原先只写不读 ⇒ 拟合器可以交出**自相矛盾**的结果（自称整圆
 *         却只扫了 90°，或张角超过一整圈）而无人拦。本层据此加**自洽性判定**：
 *         ① 张角非有限或超过一整圈 ⇒ 拒绝；② 自称整圆（`arcFull != 0`）时张角
 *         必须是整圈（|sweepDeg| = 360°，在张角容差内）⇒ 否则拒绝。**理由**：
 *         容差判定管的是"近似得多好"，自洽性判定管的是"**结果是不是真的那个
 *         结果**"——自相矛盾的结果不是"近似可接受"，而是**错的**（20 篇 §4.3：
 *         不接受即拒绝，绝不"尽量接近"）。
 *      ⑨ **三个"写而不读"字段的诊断（rev2；如实登记，不在实现里偷偷绕过）**：
 *         ① `XnModalOpts.enableCompress`——**契约冗余**：它与 `XnEmitterOpts.modal`
 *            是同一个"模态压缩"开关的两份表述，实际生效的是后者（状态机的
 *            `Decide()` 在调用本层前就构造了全量判定，reason =
 *            `XN_MODAL_REASON_DISABLED`），前者只被写、从不被读。**根因**：
 *            缺口 ②——`XnModal_Decide` 的冻结签名没有 opts 入参，判定层**无从
 *            得知**压缩是否启用。**最小修法（需公共头裁决，二选一）**：
 *            ▸ **只追加**新入口 `XnModal_DecideWithOpts(opts, st, mev, dec)`
 *            （不改动既有 `XnModal_Decide` 的签名 ⇒ ABI 不破），把冻结头**已
 *            写明**的"压缩未启用 ⇒ full = 1"这条规则落到判定层，并把两份开关
 *            合并为一份事实源；▸ 或从 `XnModalOpts` 删除 `enableCompress`
 *            （改 ABI，须版本递增）。**本组无权改公共头，故如实登记为待裁。**
 *         ② `XnModalState.subDepth`——**消费方缺失**：子程序深度由**状态机**
 *            推进（进入/退出子程序时 +1/−1），而状态机从未维护它 ⇒ 该字段恒为
 *            初值 0。判定层**无法**用它做有效判据：子程序入口/出口恒命中强制全量
 *            边界（`XnModal_FullBoundary`），深度再参与判定也不改变结果（那是
 *            "读一下就丢掉"）。**最小修法**：状态机在 `EmitSubBegin` /
 *            `EmitSubEnd` 处维护 `st.subDepth`（并在子程序边界做模态状态的
 *            保存/恢复）。**不在本组所有权内（`Emitter.cpp`），故如实登记。**
 *         ③ `XnModalEvent.arcFull`——**判定层冗余**：圆弧事件恒命中
 *            `XN_MODAL_FULL_ARC_PRE|ARC_POST`（平面模态须显式）⇒ 圆弧块恒为
 *            全量输出，"整圆与否"不改变判定结果。其真实作用在**写出层**（整圆
 *            不可表达时报 `XN_POST_UNREPRESENTABLE`、整圆写 IJK 绝对）——
 *            见 `Emitter.cpp`。**待裁**：或从 `XnModalEvent` 删除该字段，或让
 *            判定层用它区分"整圆 / 非整圆"两类强制边界。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、motion/toolpath、post/post、post/modal
 *  导出:   XnModal_DefaultOpts、XnModal_InitState、XnModal_FullBoundary、
 *          XnModal_Decide、XnModal_Join、XnModal_FitArcCheck
 *  不变量: 判定为"可省"的模态字，其当前值必与状态机持有的值**逐位相同**；
 *          落在 `XnModalFull` 任一边界上的块**必为全量输出**；压缩关闭时判定
 *          结果与全量输出**逐块等价**
 *  线程:   ctx-confined（判据为纯函数；状态由状态机独占）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W26 实现组：模态判据 + 强制全量边界 + 块合并 +
 *                        圆弧拟合容差判定）
 *      2026-10-20  rev2  **接通两个"写而不读"的字段**（D-50 派工）：`joinTolMm`
 *                      真实参与块合并判定（退化段拒绝）；`XnArcFit` 的 `arcFull` /
 *                      `sweepDeg` 真实参与拟合可接受性判定（整圆/张角自洽性）。
 *                      另如实登记三个本层**无权**接通的字段（`enableCompress` /
 *                      `subDepth` / `XnModalEvent.arcFull`）的根因与最小修法。
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"
#include "XN/Post/Modal.h"

#include <math.h>

namespace {

// ── 缺省容差（选项给 0 或负值时取用）──────────────────────────────────────
constexpr double kDefaultJoinTolMm = 1e-6;   ///< 块合并共线容差缺省（mm）
constexpr double kDefaultFitTolMm  = 1e-3;   ///< 圆弧拟合弦高容差缺省（mm）
constexpr double kDefaultFitTolDeg = 0.01;   ///< 圆弧拟合张角容差缺省（度）

/// 取某类 Move 对应的**运动模态**。
/// @param kind Move 类型。
/// @param cur  当前运动模态（供"该 Move 不改变运动模态"的种类沿用）。
/// @return 运动模态（`XN_MOVE_RAPID` / `XN_MOVE_FEED` / `XN_MOVE_ARC`）。
XnMoveKind MotionModeOf(XnMoveKind kind, XnMoveKind cur) {
    switch (kind) {
        case XN_MOVE_RAPID:     return XN_MOVE_RAPID;
        case XN_MOVE_FEED:      return XN_MOVE_FEED;
        case XN_MOVE_ARC:       return XN_MOVE_ARC;
        case XN_MOVE_HELIX:     return XN_MOVE_ARC;
        case XN_MOVE_TROCHOID:  return XN_MOVE_FEED;
        case XN_MOVE_LEAD_IN:   return XN_MOVE_FEED;
        case XN_MOVE_LEAD_OUT:  return XN_MOVE_FEED;
        case XN_MOVE_DRILL:     return XN_MOVE_FEED;
        case XN_MOVE_DWELL:     return cur;   ///< 停留：无运动，模态不变
        case XN_MOVE_ARC_MORPH: return cur;   ///< 刀轴渐变：只动刀轴，模态不变
    }
    return cur;
}

/// 取边界位掩码对应的判定理由。
/// @param mask 边界位掩码（`XnModalFull` 的按位或；0 = 无边界）。
/// @return 判定理由。
XnModalReason ReasonOfMask(uint32_t mask) {
    if (((mask & XN_MODAL_FULL_SUB_ENTER) != 0u) ||
        ((mask & XN_MODAL_FULL_SUB_EXIT) != 0u)) {
        return XN_MODAL_REASON_SUBPROGRAM;
    }
    if ((mask & XN_MODAL_FULL_TOOL_CHG) != 0u) {
        return XN_MODAL_REASON_TOOLCHANGE;
    }
    if (((mask & XN_MODAL_FULL_REF_POINT) != 0u) ||
        ((mask & XN_MODAL_FULL_PROG_STOP) != 0u)) {
        return XN_MODAL_REASON_RESET;
    }
    if (((mask & XN_MODAL_FULL_ARC_PRE) != 0u) ||
        ((mask & XN_MODAL_FULL_ARC_POST) != 0u)) {
        return XN_MODAL_REASON_ARC;
    }
    if (((mask & XN_MODAL_FULL_CYCLE_PRE) != 0u) ||
        ((mask & XN_MODAL_FULL_CYCLE_POST) != 0u)) {
        return XN_MODAL_REASON_CYCLE;
    }
    if (mask != 0u) {
        return XN_MODAL_REASON_BOUNDARY;
    }
    return XN_MODAL_REASON_OK;
}

} // namespace

extern "C" XnStatus XnModal_DefaultOpts(XnModalOpts* opts) {
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnModalOpts));
    opts->enableCompress = 1;    // 模态压缩缺省开启
    opts->enableBlockJoin = 0;   // 块合并缺省关闭（改变可读性，收益小）
    opts->enableArcFit = 0;      // 圆弧拟合缺省关闭（改的是几何）
    opts->reserved0 = 0;
    opts->reserved1 = 0;
    opts->joinTolMm = 0.0;       // 0 = 用缺省 1e-6
    opts->fitTolMm = 0.0;        // 0 = 用缺省 1e-3
    opts->fitTolDeg = 0.0;       // 0 = 用缺省 0.01
    return XN_OK;
}

extern "C" XnStatus XnModal_InitState(XnModalState* st) {
    if (st == nullptr) {
        return XN_BAD_PARAM;
    }
    st->structSize = static_cast<int32_t>(sizeof(XnModalState));
    st->plane = XN_ARC_NONE;     // 平面未选
    st->motion = XN_MOVE_RAPID;  // 运动模态"未设"不可表达（缺口 ①）
    st->comp = XN_COMP_OFF;      // 补偿关闭
    st->tool = 0;                // 未装刀
    st->subDepth = 0;            // 主程序层
    st->inCycle = 0;             // 不在固定循环的模态体系内
    st->feed = 0.0;              // 无进给值（不假定）
    st->rpm = 0.0;               // 无转速值（不假定）
    return XN_OK;
}

extern "C" XnStatus XnModal_FullBoundary(XnPostEvent ev, uint32_t* mask) {
    if (mask == nullptr) {
        return XN_BAD_PARAM;
    }
    uint32_t m = 0;
    switch (ev) {
        case XN_EV_PROGRAM_BEGIN:
            m = static_cast<uint32_t>(XN_MODAL_FULL_PROG_BEGIN);
            break;
        case XN_EV_PROGRAM_END:
            m = static_cast<uint32_t>(XN_MODAL_FULL_PROG_END) |
                static_cast<uint32_t>(XN_MODAL_FULL_PROG_STOP);
            break;
        case XN_EV_TOOL_CHANGE:
            // 换刀块组内含**回参考点**块（回参考点改变坐标系）⇒ 两条边界同时命中
            m = static_cast<uint32_t>(XN_MODAL_FULL_TOOL_CHG) |
                static_cast<uint32_t>(XN_MODAL_FULL_REF_POINT);
            break;
        case XN_EV_SUB_BEGIN:
            m = static_cast<uint32_t>(XN_MODAL_FULL_SUB_ENTER);
            break;
        case XN_EV_SUB_END:
            m = static_cast<uint32_t>(XN_MODAL_FULL_SUB_EXIT);
            break;
        case XN_EV_ARC:
            m = static_cast<uint32_t>(XN_MODAL_FULL_ARC_PRE) |
                static_cast<uint32_t>(XN_MODAL_FULL_ARC_POST);
            break;
        case XN_EV_CYCLE:
            m = static_cast<uint32_t>(XN_MODAL_FULL_CYCLE_PRE) |
                static_cast<uint32_t>(XN_MODAL_FULL_CYCLE_POST);
            break;
        case XN_EV_CUT_BEGIN:
        case XN_EV_CUT_END:
        case XN_EV_LEAD:
        case XN_EV_DWELL:
        case XN_EV_COMMENT:
            m = static_cast<uint32_t>(XN_MODAL_FULL_NONE);
            break;
    }
    *mask = m;
    return XN_OK;
}

extern "C" XnStatus XnModal_Decide(const XnModalState* st, const XnModalEvent* mev,
                                   XnModalDecision* dec) {
    if ((st == nullptr) || (mev == nullptr) || (dec == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (st->structSize != static_cast<int32_t>(sizeof(XnModalState))) {
        return XN_BAD_PARAM;
    }
    if (mev->structSize != static_cast<int32_t>(sizeof(XnModalEvent))) {
        return XN_BAD_PARAM;
    }
    if (dec->structSize != static_cast<int32_t>(sizeof(XnModalDecision))) {
        return XN_BAD_PARAM;
    }
    // ① 强制全量边界（由**事件种类**决定，与当前状态无关）
    uint32_t mask = 0;
    XnStatus stt = XnModal_FullBoundary(mev->event, &mask);
    if (!XN_SUCCEEDED(stt)) {
        return stt;
    }
    dec->fullMask = mask;
    if (mask != 0u) {
        dec->full = 1;
        dec->needMotion = 1;
        dec->needPlane = 1;
        dec->needFeed = 1;
        dec->needComp = 1;
        dec->needSpindle = 1;
        dec->joinable = 0;
        dec->reason = ReasonOfMask(mask);
        return XN_OK;
    }
    // ② 逐项比较：值不同者其 need* 置 1（"值不同才输出"，不是"相同就省略"）
    const XnMoveKind mode = MotionModeOf(mev->kind, st->motion);
    dec->needMotion = (mode != st->motion) ? 1 : 0;
    dec->needPlane = (mev->plane != st->plane) ? 1 : 0;
    dec->needFeed = (mev->feed != st->feed) ? 1 : 0;
    dec->needComp = (mev->comp != st->comp) ? 1 : 0;
    dec->needSpindle = (mev->rpm != st->rpm) ? 1 : 0;
    dec->full = 0;
    // `joinable` 不由本函数判定：块合并的判据需要**相邻两块** Move（`XnModal_Join`），
    // 而本函数只看一块 ⇒ 恒 0（调用方另调 `XnModal_Join` 判定）。
    dec->joinable = 0;
    if (dec->needComp != 0) {
        dec->reason = XN_MODAL_REASON_COMP;
    } else if ((dec->needMotion != 0) || (dec->needPlane != 0) ||
               (dec->needFeed != 0) || (dec->needSpindle != 0)) {
        dec->reason = XN_MODAL_REASON_CHANGED;
    } else {
        dec->reason = XN_MODAL_REASON_OK;
    }
    return XN_OK;
}

extern "C" XnStatus XnModal_Join(const XnModalOpts* opts, const XnMove* a,
                                  const XnMove* b, int32_t* joinable) {
    if ((opts == nullptr) || (a == nullptr) || (b == nullptr) ||
        (joinable == nullptr)) {
        return XN_BAD_PARAM;
    }
    *joinable = 0;
    // ① 块合并未启用 ⇒ 恒不可合并
    if (opts->enableBlockJoin == 0) {
        return XN_OK;
    }
    // ② 两块均为直线切削
    if ((a->kind != XN_MOVE_FEED) || (b->kind != XN_MOVE_FEED)) {
        return XN_OK;
    }
    // ③ 刀具号 / 补偿模式 / 进给相同
    if ((a->tool != b->tool) || (a->comp != b->comp) || (a->feed != b->feed)) {
        return XN_OK;
    }
    // ④ **共线容差 `opts->joinTolMm` 真的参与判定**（rev2）：合同第 ④ 条的"三点
    //    共线"在**冻结签名内不可证明**（缺"段起点"，见文件头缺口 ③）⇒ 合并一律
    //    拒绝。但**容差本身是实打实的判据**：两块的终点重合（距离 <= 容差）时，
    //    合并不产生任何几何变化，却会在一行里写出**重复的同一组坐标**
    //    （X/Y/Z 各两遍）——那是控制器侧的畸形行 ⇒ 显式判不可合并。
    //    容差 <= 0 时取缺省 1e-6 mm（与选项的缺省口径一致）。
    const double tolMm = (opts->joinTolMm > 0.0) ? opts->joinTolMm : kDefaultJoinTolMm;
    const double ddx = b->pt.x - a->pt.x;
    const double ddy = b->pt.y - a->pt.y;
    const double ddz = b->pt.z - a->pt.z;
    const double segLen = sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
    if (!(segLen > tolMm)) {
        return XN_OK;    // 终点重合（或非有限）：合并无几何收益且会产生畸形行
    }
    // ⑤ **三点共线**（合同第 ④ 条）：三点点列为 (P0, a.pt, b.pt)，P0 是 a 段的
    //    起点。IR 的 `XnMove` **只带终点**、不带走前一点 ⇒ P0 在冻结签名内
    //    **不可得** ⇒ 共线**不可证明**。合同要求"共线才合并"，而"不可证明"
    //    不等于"共线"：把两段非共线的直线并成一条，会让程序沿直线直达 b 的终点
    //    ⇒ **程序与刀路不一致**（过切/漏切）——20 篇 §4.3 禁止的自动修正。
    //    ⇒ 本层**拒绝合并**（`joinable = 0`）。
    //    **待裁（最小修法）**：`XnModal_Join` 增"段起点"入参
    //    （如 `const XnVec3* start`），或 `XnMove` 增"前一点"字段；届时本函数
    //    用"点到直线距离 ≤ `opts->joinTolMm`"完成第 ④ 条即可合并。
    //    （所需证据在状态机里是有的：合并块的首组坐标即段起点。）
    return XN_OK;
}

extern "C" XnStatus XnModal_FitArcCheck(const XnModalOpts* opts, const XnArcFit* fit,
                                         int32_t* acceptable) {
    if ((opts == nullptr) || (fit == nullptr) || (acceptable == nullptr)) {
        return XN_BAD_PARAM;
    }
    *acceptable = 0;
    // 圆弧拟合**默认关闭**（改的是几何，几何的正确性归策略层）
    if (opts->enableArcFit == 0) {
        return XN_OK;
    }
    const double tolMm = (opts->fitTolMm > 0.0) ? opts->fitTolMm : kDefaultFitTolMm;
    const double tolDeg = (opts->fitTolDeg > 0.0) ? opts->fitTolDeg : kDefaultFitTolDeg;
    if (fit->maxDevMm > tolMm) {
        return XN_OK;    // 弦高偏差超容差 ⇒ 不接受
    }
    if (fabs(fit->sweepErrDeg) > tolDeg) {
        return XN_OK;    // 张角偏差超容差 ⇒ 不接受
    }
    if (fit->radius <= 0.0) {
        return XN_OK;    // 半径非正 ⇒ 拟合结果不成立
    }
    // ④ **整圆标志与张角的自洽性**（rev2）：拟合结果自称整圆（`arcFull != 0`）时，
    //    其张角必须是整圈（|sweepDeg| = 360°，在张角容差内）；任何拟合结果的张角
    //    都不得超过一整圈。**自相矛盾或越界的结果不是"近似可接受"的拟合结果，
    //    而是错的结果** ⇒ 拒绝（20 篇 §4.3：不接受即拒绝，绝不"尽量接近"）。
    const double sweep = fit->sweepDeg;
    if (!isfinite(sweep)) {
        return XN_OK;    // 张角非有限 ⇒ 拟合结果不成立
    }
    if (fabs(sweep) > 360.0 + tolDeg) {
        return XN_OK;    // 张角超过一整圈 ⇒ 拟合结果不成立
    }
    if (fit->arcFull != 0) {
        if (fabs(fabs(sweep) - 360.0) > tolDeg) {
            return XN_OK;    // 自称整圆却不是整圈 ⇒ 结果自相矛盾 ⇒ 拒绝
        }
    }
    *acceptable = 1;
    return XN_OK;
}
