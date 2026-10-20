/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Emitter.h
 *  模块:   post（L10 后处理） / emitter（事件驱动状态机）
 *  职责:   消费 Move IR 的十二种事件，推进模态状态并生成 NC 块
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **事件驱动而非遍历翻译**（11 篇 §4）。遍历式翻译要求每种方言都理解"上下文
 *      完整性"（上一块写了什么、当前在哪个平面、切削是否已开始）；方言表一旦在
 *      这一点上有错，产出就是**静默的语法错误**——而这正是研究资料指出的后处理
 *      头号问题。事件模型把上下文收敛到**唯一的状态机**里，方言只需声明"遇到
 *      某个事件时写什么命令字面量"，而上下文的正确性由状态机独自保证。
 *
 *      **十二个事件与 IR 的对应关系**（11 篇 §4 的事件表落到本层）：
 *
 *        IR 触发                     事件                 本层动作
 *        --------------------------  -------------------  --------------------
 *        首条 Move                   XN_EV_PROGRAM_BEGIN  程序头 + 安全行
 *        `tool` 变化                 XN_EV_TOOL_CHANGE     定向 → 退刀 → 换刀
 *        `link == XN_LINK_CUT`       XN_EV_CUT_BEGIN      切入切削模态
 *        切削段结束                   XN_EV_CUT_END        收束切削模态
 *        `kind` 为圆弧                XN_EV_ARC            圆弧块
 *        `kind` 为进刀/退刀           XN_EV_LEAD           进退刀块
 *        `kind` 为钻削                XN_EV_CYCLE          固定循环块
 *        `kind` 为停留                XN_EV_DWELL          停留块
 *        `link == XN_LINK_SUB_BEGIN` XN_EV_SUB_BEGIN      子程序边界
 *        `link == XN_LINK_SUB_END`   XN_EV_SUB_END        子程序边界
 *        工序头注释                   XN_EV_COMMENT        注释块
 *        末条 Move 之后               XN_EV_PROGRAM_END    收尾（取消补偿 → 停主轴）
 *
 *      **本层方言无关：不得出现任何具体命令字面量**。G/M 码的写法、字序、格式
 *      全部取自方言表（见 `Dialect.h`）；本层只知道"要写一个平面选择""要写一个
 *      圆弧块"这类**动作**，不知道它们在某个控制器上长什么样。这条纪律是"一条
 *      刀轨多机复用"的技术前提：新增一个控制器只应新增一张表，不应改状态机。
 *
 *      **可失败语义与状态码的分工**（与已冻结的门面 `Post.h` 自洽）：
 *
 *        情形                          状态码                     失败分类
 *        ----------------------------  -------------------------  ------------
 *        参数非法 / `structSize` 不符   XN_BAD_PARAM               —
 *        方言未登记或缺所需能力         XN_POST_DIALECT_UNKNOWN    XN_POST_DIALECT
 *        运动超出控制器能力（超限）     XN_POST_UNREPRESENTABLE    XN_POST_LIMIT
 *        圆弧不可表达（平面/整圆/IJK）  XN_POST_UNREPRESENTABLE    XN_POST_ARC
 *        固定循环不可表达               XN_POST_UNREPRESENTABLE    XN_POST_CYCLE
 *        宏编译或运行期错误             XN_POST_MACRO_ERROR        XN_POST_MACRO
 *        其它                           XN_POST_FAULT              XN_POST_OTHER
 *
 *      ⚠️ **`XN_POST_ARC` 与 `XN_POST_CYCLE` 是 `XnPostFault` 的枚举值，不是状态码**。
 *      L10 段在 `Core/Status.h` 里只有四个码（`XN_POST_FAULT` /
 *      `XN_POST_DIALECT_UNKNOWN` / `XN_POST_MACRO_ERROR` /
 *      `XN_POST_UNREPRESENTABLE`），门面 `XnPost_Run` 也只暴露这四个；细分类由
 *      `XnPostResult.fault` 承载。**同名不同物**是本层最容易误用的一处，故在此
 *      显式写明。
 *
 *      **不自动修正运动**（20 篇 §4.3）：超限、不可表达、关节角缺失，一律**报错**，
 *      绝不裁剪、绝不用近似代替、绝不沿用上一组角度顶替。程序与刀路不一致的
 *      过切责任在软件侧，故裁量权归人——这是本层与"自动修正"路线的显式分歧。
 *
 *      **确定性（P6）**：同一 IR + 同一方言 + 同一选项 ⇒ **逐字节相同**的 NC。
 *      状态机的推进只依赖 IR 顺序与方言表，不含时间戳、随机数与哈希序迭代。
 *
 *      **块元数据的运行期可观测面**（rev3，W138 / D-158 ②）：块的 `event` / `flags`
 *      由本层打标，但写出器**消费后即丢弃** ⇒ **经门面产出的程序**此前**无法在
 *      运行期**区分"工位切换行"（`XN_EV_STATION` / `XN_NC_BLOCK_STATION`）与"程序头
 *      基准坐标系声明行"（`XN_EV_PROGRAM_BEGIN` / `XN_NC_BLOCK_PROGRAM`）⇒ 那两个
 *      标签此前**只在契约层成立**。本层据此**追加**入口 `XnEmitter_BlockInfo`：
 *      **只读出**已产出块流的摘要（序号 / 事件 / 标志 / 输出字数）⇒ **不改产出**
 *      （NC 文本**逐字节不变**）、**不改写**任何块。摘要口径**转交**写出器层
 *      （`XnNcWriter_BlockInfo`）⇒ **不另写一套摘要逻辑**。**既有入口与既有结构体
 *      一个字节未改**（零布局变化、零破坏）；**零新枚举值**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、motion/toolpath、
 *           ik/ik、post/post、post/dialect、post/modal、post/ncwriter、post/macro
 *  导出:   XnEmitterOpts、XnEmitterStats、XnEmitter、XnEmitter_Create、
 *          XnEmitter_DefaultOpts、XnEmitter_SetMacro、XnEmitter_Begin、
 *          XnEmitter_Move、XnEmitter_End、XnEmitter_Fault、XnEmitter_BlockInfo
 *  不变量: 输出块数 >= Move 数（每个 Move 至少产出一个块）；被判定为"可省"的
 *          模态字其当前值与状态机持有的值**逐位相同**；落在强制全量边界上的块
 *          **必为全量输出**；同一输入重复执行产出**逐字节相同**的文本
 *  线程:   ctx-confined（状态机实例由调用方独占；方言表与机床句柄只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev3  **块元数据的运行期可观测面**（W138 / D-158 ②）：**追加**
 *                    `XnEmitter_BlockInfo`（取已产出块流的逐块摘要：序号 / 事件 /
 *                    标志 / 输出字数）⇒ **经门面产出的程序**的逐块元数据**可被调用方
 *                    取到**（此前写出器消费后即丢弃 ⇒ 门面层**拿不到**）。**只读出、
 *                    不改产出**（NC 文本**逐字节不变**）；摘要口径**转交**
 *                    `XnNcWriter_BlockInfo`（**不另写一套摘要逻辑**）；容量不足 ⇒
 *                    `XN_OVERFLOW` + **写出需求数**、摘要数组**逐字节未改写**。
 *                    **既有入口与既有结构体一个字节未改**（零布局变化、零破坏）；
 *                    **零新枚举值**（未动契约登记表）。
 *      2026-10-20  rev2  **只改注释**（W103 / D-143 ④③）：`XnEmitter_Move` 补
 *                    "`mv` 的浮点字段（`pt`/`center`/`axis`/`a`/`b`/`c`）非有限 ⇒
 *                    `XN_BAD_PARAM`"的 `@retval` 与危害说明（`center` 非有限 ⇒ 圆弧
 *                    半径判据恒假 ⇒ **判据被架空**；`a`/`b`/`c` 非有限 ⇒ 角度原样写进
 *                    NC 的 A/B/C 字）。**零 ABI 变化**。
 *      2026-10-19  rev1  初版（L10 后处理契约冻结：门面 `Post.h` 的内部拆分之一）
 *============================================================================*/
#ifndef XN_POST_EMITTER_H
#define XN_POST_EMITTER_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Macro.h"
#include "XN/Post/Modal.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 状态机选项（版本化；门面 `XnPostOpts` 的内部形式）[EVOLVING]
 *
 *  @note 本结构是门面选项的**内部细化**：门面把用户选项翻译成本结构，本层的
 *        其余子模块只认本结构，从而不反向依赖门面的公开选项布局。
 */
typedef struct XnEmitterOpts {
    int32_t     structSize; ///< 必须为 `sizeof(XnEmitterOpts)`；版本化打头
    int32_t     programNo;  ///< 程序号（<= 0 = 用 1）
    int32_t     metric;     ///< 非 0 = 公制（否则英制）
    int32_t     decimals;   ///< 坐标小数位（0 = 用方言默认）
    int32_t     modal;      ///< 非 0 = 启用模态压缩
    int32_t     blockJoin;  ///< 非 0 = 合并单运动块行
    int32_t     safetyLine; ///< 安全起始行（与门面 `XnPostOpts.safetyLine` 同义，
                            ///< **本层原样透传**，不重新解释其含义）
    int32_t     solveIk;    ///< 非 0 = 对未解算的刀位就地求 IK
    XnHandle    machine;    ///< 机床句柄（`solveIk` 非 0 时必填；否则可空）
    const char* headerTpl;  ///< 程序头模板（可空）
    const char* footerTpl;  ///< 程序尾模板（可空）
} XnEmitterOpts;

/// 状态机统计（供门禁与报表）[EVOLVING]
typedef struct XnEmitterStats {
    int32_t structSize;  ///< 必须为 `sizeof(XnEmitterStats)`；版本化打头
    int32_t nBlocks;     ///< 输出块数
    int32_t nLines;      ///< 输出物理行数
    int32_t nModalSaved; ///< 模态压缩节省的块数
    int32_t nFullBlocks; ///< 强制全量输出的块数
    int32_t nJoined;     ///< 块合并省下的块数
    int32_t nArcs;       ///< 圆弧块数
    int32_t nCycles;     ///< 固定循环块数
} XnEmitterStats;

/// 后处理状态机（不透明；驻留于宿主提供的 Arena）[STABLE]
typedef struct XnEmitter XnEmitter;

/**
 * @brief 在 Arena 中创建空的后处理状态机。[EVOLVING]
 * @param[in]  arena Arena（状态机本体在其中分配，无独立销毁入口）。
 * @param[out] out   接收状态机指针。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `arena` 或 `out` 为 NULL。
 * @retval XN_OOM Arena 配额不足。
 * @note **无 Destroy 是刻意的**（与 `Mem.h` 的"只有整体释放"纪律一致）。
 */
XnStatus XnEmitter_Create(XnArena* arena, XnEmitter** out);

/**
 * @brief 填入状态机选项的默认值。[EVOLVING]
 * @param[out] opts 接收默认选项（`opts->structSize` 须为 `sizeof(XnEmitterOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认值：`programNo = 1`、`metric = 1`（公制）、`decimals = 0`、
 *       `modal = 1`（启用模态压缩）、`blockJoin = 0`、`safetyLine = 0`、
 *       `solveIk = 0`、`machine = XN_HANDLE_NULL`、模板为空。
 */
XnStatus XnEmitter_DefaultOpts(XnEmitterOpts* opts);

/**
 * @brief 挂接用户宏（可空 = 不挂接）。[EVOLVING]
 * @param[in,out] em    状态机。
 * @param[in]     macro 宏管理器（**借用**，生命周期须覆盖状态机的使用期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `em` 为 NULL。
 * @note 挂接后，状态机在每个事件处派发一次宏回调（见 `XnMacro_Dispatch`）。
 * @note 宏**缺席不影响正确性**：未挂接或未加载脚本时，事件照常派发、块照常生成。
 */
XnStatus XnEmitter_SetMacro(XnEmitter* em, XnMacro* macro);

/**
 * @brief 开启一次翻译（绑定方言表与选项）。[EVOLVING]
 * @param[in,out] em      状态机。
 * @param[in]     dialect 方言表（只读；**生命周期须覆盖翻译全过程**）。
 * @param[in]     opts    状态机选项（可空 = 取默认）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `em`/`dialect` 为 NULL，或 `opts->structSize` 不符。
 * @retval XN_POST_DIALECT_UNKNOWN 方言缺本次翻译所需的能力（见 `XnDialect_Capable`）。
 * @note 本入口**不产出任何块**：程序头与安全行在第一条 Move 到达时随
 *       `XN_EV_PROGRAM_BEGIN` 一起产出，故空刀路不会得到"只有头尾"的程序。
 */
XnStatus XnEmitter_Begin(XnEmitter* em, const XnDialectTable* dialect,
                         const XnEmitterOpts* opts);

/**
 * @brief 消费一条 IR Move（推进状态并生成块）。[EVOLVING]
 * @param[in,out] em    状态机。
 * @param[in]     mv    待消费的 Move（只读；`mv->structSize` 须为 `sizeof(XnMove)`）。
 * @param[in]     index 该 Move 在刀路中的序号（>= 0；用于块与 Move 的对应关系）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `em`/`mv` 为 NULL、`structSize` 不符、序号为负或未 Begin；
 *         **或 `mv` 的浮点字段（`pt`/`center`/`axis`/`a`/`b`/`c`）为 `NaN` /
 *         `±Inf`**——**形态非法**（`center` 非有限 ⇒ 圆弧半径判据 `fabs(r1-r2)>tol`
 *         **恒假** ⇒ 判据被架空；`a`/`b`/`c` 非有限 ⇒ 角度原样写进 NC 的 A/B/C 字）。
 *         校验置于**任何落笔之前** ⇒ 失败时**不改写**写出器既有状态。
 * @retval XN_POST_UNREPRESENTABLE 运动不可表达（圆弧 / 超限 / 关节角缺失）。
 * @retval XN_POST_DIALECT_UNKNOWN 方言缺所需能力（此时**不产出**任何块）。
 * @retval XN_POST_MACRO_ERROR 宏在本次事件中运行期出错。
 * @note **本入口是"报告"而非"修正"**：不可表达的运动一律报错并停止翻译，
 *       **绝不**裁剪、钳位或用近似运动代替（20 篇 §4.3）。
 * @note 关节角规则：`mv->jointValid` 为 0 且方言支持五轴时，**不得**沿用上一组
 *       角度（那会造成跳变），须由 `solveIk` 就地求解；解不出即报
 *       `XN_POST_UNREPRESENTABLE`。IK 报 `XN_IK_AXIS_LOCKED` 的刀位**不是失败**，
 *       其角度由上游固定，本层按给定值输出（见 `XnIkStatus`）。
 */
XnStatus XnEmitter_Move(XnEmitter* em, const XnMove* mv, int32_t index);

/**
 * @brief 结束翻译并取回产物与统计。[EVOLVING]
 * @param[in,out] em    状态机。
 * @param[out]    stats 接收统计（可空；`stats->structSize` 须为 `sizeof(XnEmitterStats)`）。
 * @param[out]    text  接收文本视图（`text->structSize` 须为 `sizeof(XnNcText)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `em`/`text` 为 NULL、`structSize` 不符，或尚未 Begin。
 * @note `text->text` 是**借用视图**（随 Arena 生命周期），调用方不得改写或释放。
 * @note 结束时会派发 `XN_EV_PROGRAM_END`（收尾：取消补偿 → 停主轴 → 程序尾）。
 * @note 失败时**不写** `*stats` / `*text`（17 篇 §3.1 的失败契约）。
 */
XnStatus XnEmitter_End(XnEmitter* em, XnEmitterStats* stats, XnNcText* text);

/**
 * @brief 取状态机已产出块流的**逐块元数据摘要**（事件 / 标志 / 输出字数）。[STABLE]
 * @param[in]  em   状态机（只读；须已 Begin）。
 * @param[out] out  摘要数组（**调用方预分配**；`cap` 个 `XnNcBlockInfo`）。
 * @param[in]  cap  `out` 的元素个数（>= 0；0 = 只要需求数）。
 * @param[out] nOut 接收摘要条数（容量不足时接收**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `em`/`nOut` 为 NULL、`cap < 0`、`out` 为 NULL 而 `cap > 0`，
 *         或尚未 Begin。
 * @retval XN_OVERFLOW `cap` 不足 ⇒ `*nOut` 写出**需求数**（两段式失败契约），
 *         摘要数组**逐字节未改写**（**不截断**——截断会让调用方误以为"块少了几块"）。
 * @note **只读出，不改产出**：本入口**不改写**任何块的 `event` / `flags`，也**不影响**
 *       NC 文本（有/无本次调用 ⇒ 文本**逐字节相同**）。
 * @note **摘要口径与写出器层同源**：本入口**只是转交** `XnNcWriter_BlockInfo`
 *       （`NcWriter.h`）⇒ **不另写一套摘要逻辑** ⇒ 事件 / 标志 / 输出字数 / 两段式
 *       失败契约**逐字同一**。
 * @note **确定性（P6）**：块按序号升序输出；同一输入两次 ⇒ 摘要数组**逐字节相同**。
 */
XnStatus XnEmitter_BlockInfo(const XnEmitter* em, XnNcBlockInfo* out, int32_t cap,
                             int32_t* nOut);

/**
 * @brief 查最近一次失败的分类。[EVOLVING]
 * @param[in]  em   状态机。
 * @param[out] out  接收失败分类（`XN_POST_OK` = 无失败）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `em`/`out` 为 NULL。
 * @note 分类用于**细分**门面的四个 L10 状态码（见本文件头的对照表）：
 *       同一个 `XN_POST_UNREPRESENTABLE` 可对应"超限""圆弧""循环"三种原因。
 */
XnStatus XnEmitter_Fault(const XnEmitter* em, XnPostFault* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_POST_EMITTER_H */
