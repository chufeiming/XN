/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Modal.h
 *  模块:   post（L10 后处理） / modal（模态压缩与块合并）
 *  职责:   模态状态的表达、模态压缩的语义等价判定与强制全量输出边界
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **模态压缩是"语义等价"而非"文本等价"**（11 篇 §5）。删掉一行冗余的
 *      `G01` 之前必须确认两件事：① 当前控制器确实处于该模态下；② 这个位置
 *      不在"外部可能改写状态"的边界上。缺了第②项，程序行为就依赖了隐含状态，
 *      而隐含状态在别的机器、别的刀、别的操作顺序下可能不同——这是 Post 调试
 *      周期以周计的根本原因之一。
 *
 *      **本层只做判定，不做改写**。模态状态（平面/运动模态/补偿/子程序深度）
 *      由状态机持有并推进；本头提供的是**纯函数式判据**：给定"当前状态快照 +
 *      事件描述"，回答"哪些字必须输出、这一块是否落在强制全量边界上"。状态
 *      的**迁移**归状态机（见 `Emitter.h`），状态的**表示**与**判据**归本头。
 *
 *      **强制全量输出边界是保守策略，宁可多几行**（11 篇 §5）：子程序入口/出口
 *      （控制器的子程序调用后模态可能不继承，各机不同）、换刀点（换刀可能重置
 *      某些模态）、回参考点与程序结束（回参考点改变坐标系）、圆弧前后（平面模态
 *      必须在切换点显式）、循环前后（固定循环有独立的模态体系）。本层把这条
 *      清单做成**位掩码**（`XnModalFull`），使它可被门禁逐条核对，而不是散落
 *      在若干 `if` 里。边界名一律用**动作**命名（如"回参考点"）而非具体命令字，
 *      因为命令字面量是方言表的事，方言无关层不认它。
 *
 *      **"压缩前后语义等价"是 G8 门禁的断言对象，必须可被机械判定**：压缩后的
 *      程序与未压缩的程序须经同一个解析器归一到同一中间表示再比对（见
 *      `NcWriter.h` 的 `XnNcNormalize` / `XnNcCompare`）。"我看了下应该对"不是
 *      验收标准。
 *
 *      **不自动修正运动**（20 篇 §4.3）：块合并与圆弧拟合都是"改写程序"的
 *      变换，但它们**只在调用方显式开启、且结果落在声明容差内**时才允许发生；
 *      超出容差一律**拒绝**（报错），绝不"尽力而为地拟合"。圆弧拟合**默认关闭**
 *      （`enableArcFit = 0`），因为拟合改的是几何，而几何的正确性属于策略层。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、motion/toolpath、post/post、post/dialect
 *  导出:   XnModalFull、XnModalReason、XnModalState、XnModalOpts、XnModalEvent、
 *          XnModalDecision、XnArcFit、XnModal_DefaultOpts、XnModal_InitState、
 *          XnModal_FullBoundary、XnModal_Decide、XnModal_Join、XnModal_FitArcCheck
 *  不变量: 判定为"可省"的模态字，其当前值必与状态机持有的值**逐位相同**；
 *          落在 `XnModalFull` 任一边界上的块**必为全量输出**；压缩关闭时判定
 *          结果与全量输出**逐块等价**
 *  线程:   ctx-confined（判据为纯函数；状态由状态机独占）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  **只改注释**（W103 / D-143 ④③）：`XnModal_Join` 补
 *                    "`mv` 的 `pt` 三分量或 `feed` 非有限 ⇒ `XN_BAD_PARAM`"的
 *                    `@retval` 与危害说明（`pt` 非有限 ⇒ 段长判据恒真 ⇒ **静默判
 *                    不可合并、调用方零告警**）。**零 ABI 变化**。
 *      2026-10-19  rev1  初版（L10 后处理契约冻结：门面 `Post.h` 的内部拆分之一）
 *      2026-10-20  rev2  **只改注释**（W88，D-94 第三类浮点入参审计）：`XnModal_Decide`
 *                    增"进给/转速非有限 ⇒ `XN_BAD_PARAM`"的 `@retval` 与判据说明；
 *                    `XnModal_Join` 增"`joinTolMm` 非有限 ⇒ `XN_BAD_PARAM`"的
 *                    `@retval` 与判据说明。**零 ABI 变化**（未改字段 / 类型 / 签名）。
 *============================================================================*/
#ifndef XN_POST_MODAL_H
#define XN_POST_MODAL_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Post.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 强制全量输出的边界（位掩码；可按位或）[STABLE]
typedef enum XnModalFull {
    XN_MODAL_FULL_NONE       = 0,       ///< 哨兵：未落在任何强制全量边界上
    XN_MODAL_FULL_PROG_BEGIN = 1 << 0,  ///< 程序头（自带完整模态，11 篇 §4）
    XN_MODAL_FULL_PROG_END   = 1 << 1,  ///< 程序尾（收尾须自洽）
    XN_MODAL_FULL_SUB_ENTER  = 1 << 2,  ///< 子程序入口（调用后模态可能不继承）
    XN_MODAL_FULL_SUB_EXIT   = 1 << 3,  ///< 子程序出口
    XN_MODAL_FULL_TOOL_CHG   = 1 << 4,  ///< 换刀点（换刀可能重置某些模态）
    XN_MODAL_FULL_REF_POINT  = 1 << 5,  ///< 回参考点（改变坐标系；命令字面量属方言表）
    XN_MODAL_FULL_PROG_STOP  = 1 << 6,  ///< 程序结束与收尾（命令字面量属方言表）
    XN_MODAL_FULL_ARC_PRE    = 1 << 7,  ///< 圆弧之前（平面模态须显式）
    XN_MODAL_FULL_ARC_POST   = 1 << 8,  ///< 圆弧之后
    XN_MODAL_FULL_CYCLE_PRE  = 1 << 9,  ///< 循环之前（循环模态体系独立）
    XN_MODAL_FULL_CYCLE_POST = 1 << 10  ///< 循环之后
} XnModalFull;

/// 模态判定的理由码 [STABLE]
typedef enum XnModalReason {
    XN_MODAL_REASON_OK         = 0, ///< 与当前模态相同（该字可省）
    XN_MODAL_REASON_CHANGED    = 1, ///< 模态已改变（该字须输出）
    XN_MODAL_REASON_BOUNDARY   = 2, ///< 命中强制全量边界
    XN_MODAL_REASON_SUBPROGRAM = 3, ///< 子程序边界（模态可能不继承）
    XN_MODAL_REASON_TOOLCHANGE = 4, ///< 换刀可能重置模态
    XN_MODAL_REASON_ARC        = 5, ///< 圆弧前后（平面模态须显式）
    XN_MODAL_REASON_CYCLE      = 6, ///< 固定循环有独立模态体系
    XN_MODAL_REASON_COMP       = 7, ///< 补偿进入/取消（补偿状态显式表达）
    XN_MODAL_REASON_RESET      = 8, ///< 回参考点/程序结束改变坐标系
    XN_MODAL_REASON_DISABLED   = 9  ///< 压缩未启用（按全量输出处理）
} XnModalReason;

/** 模态状态快照（**状态的唯一表示**；由状态机持有并推进）[EVOLVING]
 *
 *  @note 本结构只含**可在控制器上被隐式继承**的状态量。块号等纯计数不进这里，
 *        它们不是模态。
 */
typedef struct XnModalState {
    int32_t    structSize; ///< 必须为 `sizeof(XnModalState)`；版本化打头
    XnArcPlane plane;      ///< 当前平面模态（`XN_ARC_NONE` = 尚未选定）
    XnMoveKind motion;     ///< 当前运动模态（快移 / 直线 / 圆弧）
    XnCompMode comp;       ///< 当前刀具半径补偿状态
    int32_t    tool;       ///< 当前刀号（0 = 未装刀）
    int32_t    subDepth;   ///< 子程序嵌套深度（0 = 主程序层）
    int32_t    inCycle;    ///< 非 0 = 处于固定循环的模态体系内
    double     feed;       ///< 当前进给（mm/min）
    double     rpm;        ///< 当前主轴转速（rpm）
} XnModalState;

/** 模态压缩选项（版本化）[EVOLVING] */
typedef struct XnModalOpts {
    int32_t  structSize;     ///< 必须为 `sizeof(XnModalOpts)`；版本化打头
    int32_t  enableCompress; ///< 非 0 = 启用模态压缩
    int32_t  enableBlockJoin;///< 非 0 = 启用块合并（单运动块行合并）
    int32_t  enableArcFit;   ///< 非 0 = 启用圆弧拟合（**默认关闭**）
    int32_t  reserved0;      ///< ABI 保留位（必须置 0）
    int32_t  reserved1;      ///< ABI 保留位（必须置 0）
    double   joinTolMm;      ///< 块合并的共线容差（mm；<= 0 = 用默认值 1e-6）
    double   fitTolMm;       ///< 圆弧拟合的弦高容差（mm；<= 0 = 用默认值 1e-3）
    double   fitTolDeg;      ///< 圆弧拟合的张角容差（度；<= 0 = 用默认值 0.01）
} XnModalOpts;

/** 事件的结构化展开（判据的输入）[EVOLVING]
 *
 *  @note 本结构是 `XnPostEvent` 的**数据化展开**：事件只说"发生了什么"，而
 *        压缩判据需要知道"变成什么值"才能比较。两者分开，判据才是纯函数。
 */
typedef struct XnModalEvent {
    int32_t     structSize; ///< 必须为 `sizeof(XnModalEvent)`；版本化打头
    XnPostEvent event;      ///< 事件种类（`XnPostEvent`）
    XnMoveKind  kind;       ///< 对应 Move 的类型（`XnMoveKind`）
    XnArcPlane  plane;      ///< 该块的平面（圆弧事件有效）
    XnCompMode  comp;       ///< 该块的补偿模式
    int32_t     tool;       ///< 刀号
    int32_t     arcFull;    ///< 非 0 = 整圆
    int32_t     reserved0;  ///< ABI 保留位（必须置 0；保证 8 字节对齐）
    double      feed;       ///< 进给（mm/min）
    double      rpm;        ///< 转速（rpm）
} XnModalEvent;

/** 模态判定结果 [EVOLVING] */
typedef struct XnModalDecision {
    int32_t       structSize; ///< 必须为 `sizeof(XnModalDecision)`；版本化打头
    int32_t       full;       ///< 非 0 = 强制全量输出（本块不省任何模态字）
    int32_t       needMotion; ///< 非 0 = 须输出运动模态字
    int32_t       needPlane;  ///< 非 0 = 须输出平面选择字
    int32_t       needFeed;   ///< 非 0 = 须输出进给字
    int32_t       needComp;   ///< 非 0 = 须输出补偿字
    int32_t       needSpindle;///< 非 0 = 须输出主轴转速字
    int32_t       joinable;   ///< 非 0 = 本块可与相邻直线块合并
    uint32_t      fullMask;   ///< 命中的强制全量边界位（`XnModalFull` 的按位或）
    XnModalReason reason;     ///< 判定理由（供诊断与门禁报告）
} XnModalDecision;

/** 圆弧拟合结果（由拟合器给出；本层只判定其是否落在容差内）[EVOLVING]
 *
 *  @note 拟合**改的是几何**，故它默认关闭，且其"可接受性"由显式容差判定，
 *        不由"拟合器觉得自己拟合得不错"决定。
 */
typedef struct XnArcFit {
    int32_t  structSize;  ///< 必须为 `sizeof(XnArcFit)`；版本化打头
    int32_t  arcFull;     ///< 非 0 = 拟合结果为整圆
    int32_t  reserved0;   ///< ABI 保留位（必须置 0）
    int32_t  reserved1;   ///< ABI 保留位（必须置 0）
    XnVec3   center;      ///< 拟合圆心（mm）
    double   radius;      ///< 拟合半径（mm；> 0）
    double   maxDevMm;    ///< 拟合的最大弦高偏差（mm）
    double   sweepDeg;    ///< 拟合圆弧张角（度；正 = 逆时针）
    double   sweepErrDeg; ///< 张角与原始折线的角偏差（度）
} XnArcFit;

/**
 * @brief 填入模态选项的默认值。[EVOLVING]
 * @param[out] opts 接收默认选项（`opts->structSize` 须为 `sizeof(XnModalOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认值：`enableCompress = 1`、`enableBlockJoin = 0`、
 *       `enableArcFit = 0`（**默认关闭**）、`joinTolMm = 0`（用默认 1e-6）、
 *       `fitTolMm = 0`（用默认 1e-3）、`fitTolDeg = 0`（用默认 0.01）。
 * @note **块合并默认关闭**：合并会改变程序的可读性与单块可编辑性，而它的收益
 *       （块数）远小于模态压缩，故不默认开启。
 */
XnStatus XnModal_DefaultOpts(XnModalOpts* opts);

/**
 * @brief 初始化模态状态（进入程序前的初态）。[EVOLVING]
 * @param[out] st 接收初始状态（`st->structSize` 须为 `sizeof(XnModalState)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `st` 为 NULL。
 * @note 初态即"**什么都没假定**"：平面未选、运动模态未设、补偿关闭、子程序
 *       深度 0。**不得**把初态设成某个常见控制器的默认值——那等于替用户假定
 *       控制器处于某种状态。
 * @note **rev2 澄清（2026-10-20，负责人裁决 D-40）——`st` 是出参，本函数
 *       **写入** `structSize`，调用方无需预置**：本函数的 `structSize` 属于
 *       **被写出的结果**，不是被校验的输入（对比 `XnModal_Decide` 的 `st` 是
 *       `[in]`，其 `structSize` **必须**由调用方预置为 `sizeof(XnModalState)`，
 *       不符即 `XN_BAD_PARAM`）。两者的差异来自**参数方向**，不是口径不一致。
 *       调用方**不得**据此推断"本层不校验 `structSize`"——那会波及
 *       `XnModal_Decide` 这类真正需要校验的入参。
 */
XnStatus XnModal_InitState(XnModalState* st);

/**
 * @brief 取某类事件命中的强制全量输出边界。[EVOLVING]
 * @param[in]  ev   事件种类（`XnPostEvent`）。
 * @param[out] mask 接收边界位掩码（`XnModalFull` 的按位或；0 = 无边界）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `mask` 为 NULL。
 * @note 清单对应 11 篇 §5 的五条强制边界（子程序入口/出口、换刀点、回参考点与
 *       程序结束、圆弧前后、循环前后）另加程序头与程序尾。
 * @note 边界由**事件种类**决定而非由"当前状态"决定：边界是"外部可能改写状态"
 *       的位置，与状态无关，故可被门禁逐条枚举核对。
 */
XnStatus XnModal_FullBoundary(XnPostEvent ev, uint32_t* mask);

/**
 * @brief 判定一个事件下的模态输出要求（**纯函数**：不改写状态）。[EVOLVING]
 * @param[in]  st  当前模态状态（只读）。
 * @param[in]  mev 事件描述（只读）。
 * @param[out] dec 接收判定结果（`dec->structSize` 须为 `sizeof(XnModalDecision)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL 或 `structSize` 不符。
 * @retval XN_BAD_PARAM **`st` / `mev` 的进给或转速为 NaN / Inf**（`feed` / `rpm`
 *         四个字段任一非有限）。`<= 0` **合法**（0 = "不假定任何进给/转速"）⇒
 *         守卫**只判非有限**。
 * @note 判定规则：① 命中 `XnModal_FullBoundary` 的边界 ⇒ `full = 1` 且所有
 *       `need*` 置 1；② 否则逐项比较 `st` 与 `mev`，值不同者其 `need*` 置 1；
 *       ③ 压缩未启用 ⇒ `full = 1`、`reason = XN_MODAL_REASON_DISABLED`。
 * @note 判据是**"值不同才输出"**，不是"值相同就省略"——后者在状态机与实际
 *       控制器状态不一致时会静默丢字。故本判据的输入是**状态机自己的状态**，
 *       而状态机是唯一被允许推进状态的地方。
 * @note **非有限值必须拒绝而非放行**：判据是 `mev->feed != st->feed`，而 **NaN
 *       与任何值的比较恒为 true** ⇒ NaN 让判据**恒真化**；写出层又以
 *       `feed > 0.0` 决定是否写 F 字 ⇒ **NaN > 0.0 为 false** ⇒ **F 字被静默
 *       省略** ⇒ 程序里那一块没有进给 ⇒ **程序与刀路不一致 ⇒ 过切**。
 */
XnStatus XnModal_Decide(const XnModalState* st, const XnModalEvent* mev,
                        XnModalDecision* dec);

/**
 * @brief 判定相邻两个直线块是否可合并为一块。[EVOLVING]
 * @param[in]  opts      模态选项（只读；`enableBlockJoin` 为 0 时恒判不可合并）。
 * @param[in]  a         前一块的 Move（只读）。
 * @param[in]  b         后一块的 Move（只读）。
 * @param[out] joinable  接收判定结果（非 0 = 可合并）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL。
 * @retval XN_BAD_PARAM **`mv` 的 `pt` 三分量或 `feed` 为 `NaN` / `±Inf`**——
 *         **形态非法**（`pt` 非有限 ⇒ 段长判据恒真 ⇒ **静默判不可合并、调用方
 *         零告警**；`feed` 非有限 ⇒ 进给相等判据静默失效）。校验置于**任何落笔
 *         之前** ⇒ 失败时 `*joinable` **逐字节未改写**。
 * @retval XN_BAD_PARAM **`opts->joinTolMm` 为 NaN / Inf**。`<= 0` **合法**
 *         （0 = 用缺省 1e-6 mm）⇒ 守卫**只判非有限**。
 * @note 合并条件：两块均为直线切削（`XN_MOVE_FEED`）、刀具号相同、补偿模式
 *       相同、进给相同，且三点共线偏差不超过 `opts->joinTolMm`。
 * @note **合并不改变运动**：合并的是"两个块"而非"两段运动"，终点仍是 `b` 的
 *       终点，中间的 `a` 终点只作为共线校验点。若共线不成立则**不合并**，
 *       绝不"合并并把偏差吃掉"——那正是 20 篇 §4.3 禁止的自动修正。
 * @note **非有限容差必须拒绝而非静默换缺省**：缺省口径是 `joinTolMm > 0.0`，
 *       而 **NaN > 0.0 为 false** ⇒ NaN 会被**静默换成缺省 1e-6 mm**（调用方
 *       给的容差从未生效）；`+Inf` 则让容差恒真 ⇒ 合并恒被拒。两者都是**静默
 *       改写调用方的参数**（属"自动修正"，`00 篇` §3.3 禁）⇒ 只报错。
 */
XnStatus XnModal_Join(const XnModalOpts* opts, const XnMove* a, const XnMove* b,
                       int32_t* joinable);

/**
 * @brief 判定一个圆弧拟合结果是否落在声明容差内。[EVOLVING]
 * @param[in]  opts        模态选项（只读；`enableArcFit` 为 0 时恒判不可接受）。
 * @param[in]  fit         拟合结果（只读）。
 * @param[out] acceptable  接收判定结果（非 0 = 可接受）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL。
 * @retval XN_BAD_PARAM **拟合结果或拟合容差含非有限浮点**（`fit->radius` /
 *         `fit->maxDevMm` / `fit->sweepErrDeg` / `opts->fitTolMm` /
 *         `opts->fitTolDeg` 任一为 NaN / Inf）⇒ 参数值非法。
 * @note 接受条件：`fit->maxDevMm <= opts->fitTolMm` 且
 *       `fabs(fit->sweepErrDeg) <= opts->fitTolDeg` 且 `fit->radius > 0`。
 * @note **不接受即拒绝**：超容差的拟合结果必须被丢弃并报错，而不是"尽量接近"。
 *       拟合改的是几何，几何的正确性归策略层——后处理无权替它决定。
 * @note **张角 `sweepDeg` 非有限 ⇒ 判为"不可接受"（`XN_OK` + `acceptable = 0`）**，
 *       与上面几个字段的"`XN_BAD_PARAM`"**口径不同**：张角只参与"整圆自洽性"
 *       判定（自称整圆却不是整圈 ⇒ 结果自相矛盾 ⇒ 拒绝），**不是参数形态非法**
 *       ⇒ 按既有判据**报错即拒**、不改判据也不改错误码（D-102 ①）。
 */
XnStatus XnModal_FitArcCheck(const XnModalOpts* opts, const XnArcFit* fit,
                              int32_t* acceptable);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_POST_MODAL_H */
