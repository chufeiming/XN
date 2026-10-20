/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   NcWriter.h
 *  模块:   post（L10 后处理） / ncwriter（NC 文本输出与语法自检）
 *  职责:   NC 块的文本渲染与写出，以及 G8 NC 语义门禁的解析器契约
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **"产物可被二次解析"是本层契约的一部分，不是实现细节**（11 篇 §8）。传统
 *      C++ 门禁查不出"语法合法但语义错误"的 NC，因为它们看源码而不是产物；故
 *      本头把**词法 / 语法 / 语义三层的判据**写成可调用的契约，让 G8 门禁能
 *      对 NC 产物本身下判断。
 *
 *      **三层的分工必须机械可判**（11 篇 §8）：
 *        ① 词法：坐标字格式（`X-1.234`）、数值范围、无非法字符；
 *        ② 语法：块结构完整、G/M 码合法、模态闭合；
 *        ③ 语义：圆弧 I/J/K 与半径/终点自洽、子程序 BEGIN/END 配对、
 *           补偿的进入/取消配对、循环的进入/取消（G80）配对。
 *      门禁失败**必须报告具体行号与块号**，否则使用者无法定位——这是 09 篇
 *      "可审计性"在 NC 产物上的延伸。
 *
 *      **写出器是"渲染器"而非"决策者"**：哪些字要输出由模态判据决定（见
 *      `Modal.h`），状态机的推进在 `Emitter.h`，本层只负责把"字列表"渲染成
 *      文本并管住行缓冲、块号与行宽。命令字面量全部来自方言表（见
 *      `Dialect.h`），**本层不出现任何 G/M 码字面量**。
 *
 *      **块元数据必须有运行期可观测面**（rev5）：块的 `event` / `flags` 由状态机
 *      打标（`Emitter.h`），但写出器此前**只读** `structSize` / `blockNo` /
 *      `words` / `text` ⇒ 消费后即**丢弃** ⇒ **下游无法在运行期**区分"工位切换行"
 *      （`XN_EV_STATION` / `XN_NC_BLOCK_STATION`）与"程序头基准坐标系声明行"
 *      （`XN_EV_PROGRAM_BEGIN` / `XN_NC_BLOCK_PROGRAM`）⇒ 那两个标签此前**只在契约层
 *      成立**。本头因此新增 `XnNcBlockInfo` 与 `XnNcWriter_BlockInfo`：**追加式**的
 *      块摘要出参（**既有结构体与既有入口一个字节未改** ⇒ 零布局变化、零破坏）。
 *
 *      **确定性（P6）**：同一 IR + 同一方言 + 同一选项 ⇒ **逐字节相同**的 NC。
 *      为此本层规定：① 数值格式化**不经 printf**（不受 locale 影响），采用
 *      "十进制四舍五入、半值远离零"；② 地址字母由 ISO 6983 固定，不随方言
 *      变；③ 块号与行号由计数器决定，与时间、地址、哈希序无关。
 *
 *      **不自动修正运动**（20 篇 §4.3）：单行超长即**报错**，不折行、不截断。
 *      折行会改变程序语义（某些控制器把换行当作块结束），截断会丢运动。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos、motion/toolpath、post/post、
 *           post/dialect
 *  导出:   XnNcBlockFlag、XnNcWord、XnNcBlock、XnNcBlockInfo、XnNcWriterOpts、
 *          XnNcText、XnNcWriter、XnNcWriter_Create、XnNcWriter_DefaultOpts、
 *          XnNcWriter_Begin、XnNcWriter_Append、XnNcWriter_Finish、
 *          XnNcWriter_BlockInfo、XnNcCheckLevel、XnNcCheckCode、XnNcCheckReport、
 *          XnNcCheck_Parse、XnNcOpKind、XnNcOp、XnNcNorm、XnNcDiffKind、
 *          XnNcCompareResult、XnNcNormalize、XnNcCompare
 *  不变量: 同一输入（文本 + 方言表 + 选项）经 `XnNcNormalize` 得到**逐字段相同**
 *          的算子序列；`XnNcCompare` 对同一对输入的判定结果**可复现**；
 *          写出的文本以 NUL 结尾且 `bytes` 与实际长度一致
 *  线程:   ctx-confined（写出器实例由调用方独占）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev5  **块元数据的运行期可观测面**（W137 / D-158 ②）：**追加**
 *                    `XnNcBlockInfo`（块摘要：序号 / 事件 / 标志 / 输出字数）与
 *                    `XnNcWriter_BlockInfo`（取块摘要数组；调用方预分配，容量不足
 *                    ⇒ `XN_OVERFLOW` 并**写出需求数**，**不截断**）⇒ 写出器消费掉的
 *                    `event` / `flags` **不再丢弃** ⇒ 下游可在**运行期**区分"工位切换行"
 *                    与"程序头基准坐标系声明行"（事件不同 **且** 标志互斥）。
 *                    **既有结构体与既有入口一个字节未改**（零布局变化、零破坏）；
 *                    **零新枚举值**（未动契约登记表）。
 *      2026-10-21  rev4  **枚举追加**（W113' / D-149）：`XnNcBlockFlag` 末尾追加
 *                    `XN_NC_BLOCK_STATION = 1 << 9`（工位/换面切换块）——**既有 10 项
 *                    的值与顺序一个未动** ⇒ 零布局变化、对既有调用方零破坏；本项是
 *                    **0.2.0 待做清单第 8 项**（刀路 IR 的换面标记）的**契约侧配套**：
 *                    工位切换行此前**沿用程序头基准行的标签** ⇒ 下游无法区分二者。
 *      2026-10-20  rev3  **只改注释**（W100 的产出端守卫，D-139 ⑤① 负责人统一补）：
 *                    `XnNcNormalize` 补"文本含**不可表示的数值** ⇒ `XN_BAD_PARAM`"的
 *                    `@retval`（原 `@retval` 只列"形参为 NULL 或 `structSize` 不符"，
 *                    与实现**已兑现**的语义不符 ⇒ **注释必须真**，D-38）；
 *                    `XnNcWriter_Append` 补"块的**数值不可表达**"进
 *                    `XN_POST_UNREPRESENTABLE` 的说明。**零 ABI 变化**。
 *      2026-10-19  rev1  初版（L10 后处理契约冻结：门面 `Post.h` 的内部拆分之一）
 *      2026-10-20  rev2  **只改注释**（W88，D-94 第三类浮点入参审计）：`XnNcCompare`
 *                    增"算子含非有限浮点 ⇒ `XN_BAD_PARAM`"的 `@retval` 与判据说明
 *                    （`XnNcOp` 的浮点承载经 `ops` **指针数组**间接到达 ⇒ 族级登记）。
 *                    **零 ABI 变化**（未改字段 / 类型 / 签名）。
 *============================================================================*/
#ifndef XN_POST_NCWRITER_H
#define XN_POST_NCWRITER_H

#include <stdint.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Post.h"

#ifdef __cplusplus
extern "C" {
#endif

/// NC 块标志位（位掩码；可按位或）[STABLE]
typedef enum XnNcBlockFlag {
    XN_NC_BLOCK_NONE        = 0,      ///< 哨兵：无标志
    XN_NC_BLOCK_MODAL_FULL  = 1 << 0, ///< 强制全量输出（命中 `XnModalFull` 边界）
    XN_NC_BLOCK_ARC         = 1 << 1, ///< 圆弧块
    XN_NC_BLOCK_CYCLE       = 1 << 2, ///< 固定循环块
    XN_NC_BLOCK_TOOL_CHANGE = 1 << 3, ///< 换刀块
    XN_NC_BLOCK_SUB         = 1 << 4, ///< 子程序边界块
    XN_NC_BLOCK_COMMENT     = 1 << 5, ///< 注释块
    XN_NC_BLOCK_JOINED      = 1 << 6, ///< 由块合并产生的块
    XN_NC_BLOCK_MACRO       = 1 << 7, ///< 由用户宏追加的块
    XN_NC_BLOCK_PROGRAM     = 1 << 8, ///< 程序头 / 程序尾块
    XN_NC_BLOCK_STATION     = 1 << 9  ///< 工位/换面切换块（工件坐标系切换行）
} XnNcBlockFlag;

/// 输出字（写出器的渲染输入单位）[EVOLVING]
typedef struct XnNcWord {
    XnDialectWord kind;  ///< 字种类（`XN_DIALECT_WORD_NONE` = 字面量）
    int32_t       isText;///< 非 0 = 本项是字面量（`text` 有效，`value` 忽略）
    const char*   text;  ///< 字面量文本（`isText` 非 0 时有效；否则可空）
    double        value; ///< 数值（`isText` 为 0 时有效）
} XnNcWord;

/// NC 块（一个可寻址的输出单元）[EVOLVING]
typedef struct XnNcBlock {
    int32_t         structSize; ///< 必须为 `sizeof(XnNcBlock)`；版本化打头
    int32_t         blockNo;    ///< 块号（<= 0 = 本块不编号；写出器按策略回填）
    int32_t         lineNo;     ///< 物理行号（1 起；由写出器回填）
    int32_t         moveIndex;  ///< 对应的 IR Move 序号（-1 = 无对应 Move）
    XnPostEvent     event;      ///< 触发该块的事件（`XnPostEvent`）
    uint32_t        flags;      ///< 块标志位（`XnNcBlockFlag` 的按位或）
    int32_t         nWords;     ///< `words` 的字数（<= 0 = 无字）
    int32_t         reserved0;  ///< ABI 保留位（必须置 0）
    const XnNcWord* words;      ///< 字数组（**借用视图**；`nWords > 0` 时有效）
    const char*     text;       ///< 整块文本（可空 = 由 `words` 渲染；非空时优先）
    int32_t         textLen;    ///< `text` 的字符数（不含结尾 NUL）
    int32_t         reserved1;  ///< ABI 保留位（必须置 0）
} XnNcBlock;

/// NC 块元数据摘要（**运行期可观测面**：把写出器消费掉的 `event`/`flags` 交出来）[STABLE]
typedef struct XnNcBlockInfo {
    int32_t structSize; ///< 必须为 `sizeof(XnNcBlockInfo)`
    int32_t blockNo;    ///< 块**流内**的 0 起连续序号（**不是** NC 文本里的 `N` 块号——后者
                        ///<   随方言/选项的块号策略变化、1 起 ⇒ **不可作稳定索引**）
    int32_t event;      ///< 块事件（`XnPostEvent` 的值）
    int32_t flags;      ///< 块标志（`XnNcBlockFlag` 的位掩码）
    int32_t wordCount;  ///< 该块写出的**输出字数**（`XnNcWord` 条数）
} XnNcBlockInfo;

/// NC 写出选项（版本化）[EVOLVING]
typedef struct XnNcWriterOpts {
    int32_t structSize;   ///< 必须为 `sizeof(XnNcWriterOpts)`；版本化打头
    int32_t metric;       ///< 非 0 = 公制（否则英制；换算只在此边界发生）
    int32_t decimals;     ///< 坐标小数位（0 = 用方言默认）
    int32_t lineNumbers;  ///< 块序号策略（0 = 用方言默认；1 = 强制输出；-1 = 禁止）
    int32_t maxLineLen;   ///< 单行长度上限（0 = 用方言默认）
    int32_t blockNoStart; ///< 块号起始值（0 = 用方言默认）
    int32_t blockNoStep;  ///< 块号增量（0 = 用方言默认）
    int32_t reserved0;    ///< ABI 保留位（必须置 0）
    int32_t reserved1;    ///< ABI 保留位（必须置 0）
    int32_t reserved2;    ///< ABI 保留位（必须置 0；保证 8 字节对齐）
} XnNcWriterOpts;

/// NC 文本输出视图（借用视图，随 Arena 生命周期）[EVOLVING]
typedef struct XnNcText {
    int32_t    structSize; ///< 必须为 `sizeof(XnNcText)`；版本化打头
    int32_t    nBlocks;    ///< 输出块数
    int32_t    nLines;     ///< 输出物理行数
    int32_t    reserved0;  ///< ABI 保留位（必须置 0）
    int64_t    bytes;      ///< `text` 的字节数（不含结尾 NUL）
    const char* text;      ///< NC 文本（**借用视图**：不可改写、不可释放）
} XnNcText;

/// NC 写出器（不透明；驻留于宿主提供的 Arena）[STABLE]
typedef struct XnNcWriter XnNcWriter;

/// G8 自检的分层判定 [STABLE]
typedef enum XnNcCheckLevel {
    XN_NC_CHECK_OK       = 0, ///< 三层全部通过
    XN_NC_CHECK_LEXICAL  = 1, ///< 词法层失败（字符 / 数值格式 / 取值范围）
    XN_NC_CHECK_SYNTAX   = 2, ///< 语法层失败（块结构 / G 码 / M 码 / 模态闭合）
    XN_NC_CHECK_SEMANTIC = 3  ///< 语义层失败（圆弧 / 子程序 / 补偿 / 循环配对）
} XnNcCheckLevel;

/// G8 自检的失败细项码 [STABLE]
typedef enum XnNcCheckCode {
    XN_NC_CHECK_CODE_OK             = 0,  ///< 无失败
    XN_NC_CHECK_CODE_BAD_CHAR       = 1,  ///< 非法字符
    XN_NC_CHECK_CODE_BAD_NUMBER     = 2,  ///< 数值格式非法（如 ".5"：缺少整数位）
                                        ///< **rev2 订正（2026-10-20，负责人裁决
                                        ///< D-54）**：原文的示例写作 "1.2.3"，但
                                        ///< 双小数点是**字符层**非法（报
                                        ///< `BAD_CHAR`），本码的真实语义是
                                        ///< **数值格式非法**——实现
                                        ///< `NcWriter.cpp` 的判定是"**缺少整数位**"
                                        ///< （如 ".5"）。示例与实现不符会误导读者
                                        ///< 与调用方，纯注释订正，零 ABI。
    XN_NC_CHECK_CODE_VALUE_RANGE    = 3,  ///< 数值越界（超出控制器量程）
    XN_NC_CHECK_CODE_BAD_WORD       = 4,  ///< 非法地址字
    XN_NC_CHECK_CODE_BAD_GCODE      = 5,  ///< 非法 G 码
    XN_NC_CHECK_CODE_BAD_MCODE      = 6,  ///< 非法 M 码
    XN_NC_CHECK_CODE_EMPTY_BLOCK    = 7,  ///< 空块（只有块号而无任何指令）
    XN_NC_CHECK_CODE_MODAL_OPEN     = 8,  ///< 模态未闭合（如补偿已进未取消）
    XN_NC_CHECK_CODE_ARC_IJK        = 9,  ///< 圆弧 I/J/K 与终点/半径不自洽
    XN_NC_CHECK_CODE_SUB_UNPAIRED   = 10, ///< 子程序 BEGIN/END 不配对
    XN_NC_CHECK_CODE_COMP_UNPAIRED  = 11, ///< 补偿进入 / 取消不配对
    XN_NC_CHECK_CODE_CYCLE_UNPAIRED = 12, ///< 循环进入 / 取消不配对
    XN_NC_CHECK_CODE_LINE_TOO_LONG  = 13, ///< 单行超长
    XN_NC_CHECK_CODE_NO_GEOMETRY    = 14, ///< 几何块缺终点字
    XN_NC_CHECK_CODE_BAD_PROGRAM_NO = 15  ///< 程序号非法
} XnNcCheckCode;

/// G8 自检报告 [EVOLVING]
typedef struct XnNcCheckReport {
    int32_t        structSize; ///< 必须为 `sizeof(XnNcCheckReport)`；版本化打头
    XnNcCheckLevel level;      ///< 失败所在层（`XN_NC_CHECK_OK` = 通过）
    XnNcCheckCode  code;       ///< 失败细项码
    int32_t        line;       ///< 失败所在行号（1 起；0 = 不适用）
    int32_t        blockNo;    ///< 失败所在块号（0 = 该行无块号）
    int32_t        col;        ///< 失败所在列（1 起；0 = 不适用）
    const char*    message;    ///< 失败描述（**借用视图**；恒非 NULL）
} XnNcCheckReport;

/// 规范化算子种类 [STABLE]
typedef enum XnNcOpKind {
    XN_NC_OP_NONE       = 0, ///< 哨兵
    XN_NC_OP_MOTION     = 1, ///< 运动块
    XN_NC_OP_TOOL_CHG   = 2, ///< 换刀
    XN_NC_OP_DWELL      = 3, ///< 停留
    XN_NC_OP_CYCLE      = 4, ///< 固定循环
    XN_NC_OP_SUB_BEGIN  = 5, ///< 子程序开始
    XN_NC_OP_SUB_END    = 6, ///< 子程序结束
    XN_NC_OP_PROG_BEGIN = 7, ///< 程序头
    XN_NC_OP_PROG_END   = 8  ///< 程序尾
} XnNcOpKind;

/// 规范化算子（归一后的最小语义单元）[EVOLVING]
typedef struct XnNcOp {
    int32_t    structSize; ///< 必须为 `sizeof(XnNcOp)`；版本化打头
    XnNcOpKind kind;       ///< 算子种类
    XnMoveKind motion;     ///< 运动模态（运动块有效）
    XnArcPlane plane;      ///< 平面
    XnCompMode comp;       ///< 补偿状态
    int32_t    arcFull;    ///< 非 0 = 整圆
    int32_t    tool;       ///< 刀号
    int32_t    line;       ///< 来源行号（1 起；供差异定位）
    XnVec3     end;        ///< 终点（mm；运动块有效）
    XnVec3     center;     ///< 圆心（mm；圆弧有效）
    double     radius;     ///< 半径（mm；圆弧有效）
    double     feed;       ///< 进给（mm/min）
    double     rpm;        ///< 转速（rpm）
} XnNcOp;

/// 规范化中间表示（等价性比对的载体）[EVOLVING]
typedef struct XnNcNorm {
    int32_t  structSize; ///< 必须为 `sizeof(XnNcNorm)`；版本化打头
    int32_t  nOps;       ///< 算子数
    int32_t  reserved0;  ///< ABI 保留位（必须置 0）
    int32_t  reserved1;  ///< ABI 保留位（必须置 0）
    XnNcOp*  ops;        ///< 算子数组（**借用视图**：随 Arena 生命周期）
} XnNcNorm;

/// 等价性差异种类 [STABLE]
typedef enum XnNcDiffKind {
    XN_NC_DIFF_NONE      = 0, ///< 无差异
    XN_NC_DIFF_COUNT     = 1, ///< 算子数不同
    XN_NC_DIFF_KIND      = 2, ///< 算子种类不同
    XN_NC_DIFF_GEOMETRY  = 3, ///< 几何不同（终点 / 圆心 / 半径）
    XN_NC_DIFF_MODAL     = 4, ///< 模态不同（平面 / 补偿 / 进给 / 转速）
    XN_NC_DIFF_TOOL      = 5, ///< 刀号不同
    XN_NC_DIFF_STRUCTURE = 6  ///< 结构不同（子程序 / 循环配对等）
} XnNcDiffKind;

/// 等价性比对结果 [EVOLVING]
typedef struct XnNcCompareResult {
    int32_t      structSize; ///< 必须为 `sizeof(XnNcCompareResult)`；版本化打头
    int32_t      equivalent; ///< 非 0 = 语义等价
    int32_t      nOpsA;      ///< A 侧算子数
    int32_t      nOpsB;      ///< B 侧算子数
    int32_t      firstDiff;  ///< 首个差异的算子序号（-1 = 无差异）
    int32_t      lineA;      ///< A 侧对应行号（0 = 未知）
    int32_t      lineB;      ///< B 侧对应行号（0 = 未知）
    XnNcDiffKind diffKind;   ///< 差异种类
} XnNcCompareResult;

/**
 * @brief 在 Arena 中创建空的 NC 写出器。[EVOLVING]
 * @param[in]  arena Arena（写出器本体在其中分配，无独立销毁入口）。
 * @param[out] out   接收写出器指针。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `arena` 或 `out` 为 NULL。
 * @retval XN_OOM Arena 配额不足。
 * @note **无 Destroy 是刻意的**（与 `Mem.h` 的"只有整体释放"纪律一致）。
 */
XnStatus XnNcWriter_Create(XnArena* arena, XnNcWriter** out);

/**
 * @brief 填入写出选项的默认值。[EVOLVING]
 * @param[out] opts 接收默认选项（`opts->structSize` 须为 `sizeof(XnNcWriterOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认值：`metric = 1`（公制）、`decimals = 0`、`lineNumbers = 0`、
 *       `maxLineLen = 0`、`blockNoStart = 0`、`blockNoStep = 0`。
 */
XnStatus XnNcWriter_DefaultOpts(XnNcWriterOpts* opts);

/**
 * @brief 开启一次写出（绑定方言表与选项）。[EVOLVING]
 * @param[in,out] w       写出器。
 * @param[in]     dialect  方言表（只读；**生命周期须覆盖写出全过程**）。
 * @param[in]     opts    写出选项（可空 = 取默认）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `w`/`dialect` 为 NULL，或 `opts->structSize` 不符。
 * @note 同一写出器**重复 Begin 视为非法**（会丢弃已写内容），返回 `XN_BAD_PARAM`。
 * @note 方言表的小数位/行宽/块号策略在此与选项**合并**：选项的非零值优先，
 *       方言值作缺省，故"用户选择"永远压过"方言默认"。
 */
XnStatus XnNcWriter_Begin(XnNcWriter* w, const XnDialectTable* dialect,
                          const XnNcWriterOpts* opts);

/**
 * @brief 追加一个输出块。[EVOLVING]
 * @param[in,out] w     写出器。
 * @param[in]     block 待写出的块（`block->structSize` 须为 `sizeof(XnNcBlock)`）。
 * @param[out]    fault 接收失败分类（可空；失败时写入 `XN_POST_LIMIT` 等）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `w`/`block` 为 NULL、`structSize` 不符，或尚未 Begin。
 * @retval XN_POST_UNREPRESENTABLE 块渲染后超过单行长度上限（**不折行、不截断**），
 *         **或**块中的**数值不可表达**（如坐标/进给为 `NaN`/`±Inf` ⇒ 无法渲染成
 *         有限字面量）——此时**不写**该块，写出器既有输出**逐字节不变**。
 * @retval XN_OOM Arena 分配失败。
 * @note 块的 `text` 非空时**整块原样写出**；否则由 `words` 逐字渲染。
 * @note **模态抑制在本层不重做**：哪些字该省已由 `XnModal_Decide` 判定并体现在
 *       `words` 的内容里；写出器只忠实渲染，不做二次判断（两处各判一次会出现
 *       "判据说省、渲染器又说写"的不一致）。
 */
XnStatus XnNcWriter_Append(XnNcWriter* w, const XnNcBlock* block,
                            XnPostFault* fault);

/**
 * @brief 结束写出并取回文本视图。[EVOLVING]
 * @param[in,out] w  写出器。
 * @param[out]    out 接收文本视图（`out->structSize` 须为 `sizeof(XnNcText)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `w`/`out` 为 NULL、`structSize` 不符，或尚未 Begin。
 * @note 返回的 `text` 是**借用视图**（随 Arena 生命周期），调用方不得改写或释放。
 * @note 失败时**不写** `*out`（17 篇 §3.1 的失败契约）。
 */
XnStatus XnNcWriter_Finish(XnNcWriter* w, XnNcText* out);

/**
 * @brief 取写出器已写块流的**逐块元数据摘要**（事件 / 标志 / 输出字数）。[STABLE]
 * @param[in]  w    写出器（只读；须已 Begin）。
 * @param[out] out   摘要数组（**调用方预分配**；`cap` 个 `XnNcBlockInfo`）。
 * @param[in]  cap   `out` 的元素个数（>= 0；0 = 只要需求数）。
 * @param[out] nOut  接收摘要条数（容量不足时接收**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `w`/`nOut` 为 NULL、`cap < 0`、`out` 为 NULL 而 `cap > 0`、
 *         尚未 Begin，或 `out[i].structSize` 非 0 且不等于 `sizeof(XnNcBlockInfo)`。
 * @retval XN_OVERFLOW `cap` 不足 ⇒ `*nOut` 写出**需求数**（两段式失败契约），
 *         摘要数组**逐字节未改写**（**不截断**——截断会让调用方误以为"块少了几块"）。
 * @note **只读出，不改产出**：本入口**不改写**任何既有块的 `event` / `flags`，
 *       也**不影响** NC 文本（有/无本次调用 ⇒ 文本**逐字节相同**）。
 * @note **逐元素校 `structSize`**（同 `XnIkXf_SolvePath` 的口径）：① `out[i].structSize == 0`
 *       （**未预置**）⇒ 引擎按当前布局代写；② `== sizeof(XnNcBlockInfo)` ⇒ 正常；
 *       ③ 其它（**非 0 且不符**，典型是旧布局）⇒ `XN_BAD_PARAM`。
 *       校验在**预检遍**、**任何落笔之前** ⇒ 失败时摘要数组**逐字节未改写**。
 * @note `blockNo` 是**块流内的 0 起连续序号**（**不是** NC 文本里的 `N` 块号——
 *       后者随方言/选项的块号策略变化，**不可作稳定索引**）。
 * @note `wordCount` 是该块**实际写出**的词条数（`text` 整块写出 ⇒ 0）。
 * @note **确定性（P6）**：块按序号升序输出；同一输入两次 ⇒ 摘要数组**逐字节相同**。
 */
XnStatus XnNcWriter_BlockInfo(const XnNcWriter* w, XnNcBlockInfo* out, int32_t cap,
                              int32_t* nOut);

/**
 * @brief 对 NC 文本做分层自检（**G8 门禁的判据入口**）。[EVOLVING]
 * @param[in]  text   NC 文本（只读）。
 * @param[in]  bytes  `text` 的字节数（不含结尾 NUL）。
 * @param[in]  dialect 方言表（只读；用于判定合法的 G/M 码与格式）。
 * @param[in]  depth  校验到哪一层为止（`XN_NC_CHECK_SEMANTIC` = 三层全查）。
 * @param[out] rep    接收自检报告（`rep->structSize` 须为 `sizeof(XnNcCheckReport)`）。
 * @return XnStatus 三层全部通过返回 `XN_OK`；否则返回 `XN_POST_FAULT`。
 * @retval XN_BAD_PARAM `text`/`rep` 为 NULL、`rep->structSize` 不符。
 * @note 失败原因在 `rep->code` 与 `rep->line`（**必须给出具体行号**，否则使用者
 *       无法定位）；`rep->message` 为借用视图，恒非 NULL。
 * @note 本入口不返回 `XnPostFault`：失败是**产物**的性质，不是运动的不变量。
 */
XnStatus XnNcCheck_Parse(const char* text, int64_t bytes,
                         const XnDialectTable* dialect, XnNcCheckLevel depth,
                         XnNcCheckReport* rep);

/**
 * @brief 把 NC 文本归一为中间表示（等价性比对的输入）。[EVOLVING]
 * @param[in]  arena   Arena（算子数组在其中分配）。
 * @param[in]  text    NC 文本（只读）。
 * @param[in]  bytes   `text` 的字节数（不含结尾 NUL）。
 * @param[in]  dialect 方言表（只读）。
 * @param[out] out     接收中间表示（`out->structSize` 须为 `sizeof(XnNcNorm)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL 或 `structSize` 不符，**或**文本中的数值
 *         **不可表达**（`NaN`/`±Inf` ⇒ 词法层可累出非有限数 ⇒ 算子不可渲染）——
 *         失败时 `*out` **逐字节未改写**。
 * @retval XN_POST_FAULT 文本无法归一（解析失败；原因见 `XnNcCheck_Parse` 的码）。
 * @retval XN_OOM Arena 分配失败。
 * @note **不可表示的数值必须拒，不得写进程序**（W100 补注）：归一产出的算子若带
 *       `NaN`/`±Inf`，`XnNcCompare` 的等价判据 `fabs(a-b) > 1e-6` 对 `NaN`
 *       **恒假** ⇒ 两份**不同**的程序被判"逐算子等价" ⇒ **G8 等价门禁被架空**
 *       （漏报 = 过切侧，D-98）⇒ 非有限一律 `XN_BAD_PARAM`。
 * @note 归一是**模态无关**的：被省略的模态字在归一后被补回，因此"压缩后的
 *       程序"与"未压缩的程序"能被逐算子比较——这正是 G8 的等价性断言对象。
 */
XnStatus XnNcNormalize(XnArena* arena, const char* text, int64_t bytes,
                        const XnDialectTable* dialect, XnNcNorm* out);

/**
 * @brief 比对两份中间表示的语义等价性。[EVOLVING]
 * @param[in]  a   第一份中间表示（只读）。
 * @param[in]  b   第二份中间表示（只读）。
 * @param[out] out 接收比对结果（`out->structSize` 须为 `sizeof(XnNcCompareResult)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL 或 `structSize` 不符。
 * @retval XN_BAD_PARAM **算子含非有限浮点**（`XnNcOp` 的 `end` / `center` /
 *         `radius` / `feed` / `rpm` 任一为 NaN / Inf）或算子数非零而无算子数组。
 * @note 等价判据：算子数相同，且逐算子的**种类、几何、模态、刀号**相同；
 *       数值比较按归一精度（`1e-6`）判等，故纯格式化差异不算不等价。
 * @note **非有限算子必须拒绝而非判"等价"**：判据是 `fabs(a - b) > 1e-6`，而
 *       **NaN 与任何值的比较恒为 false** ⇒ NaN 会让**差异被静默漏报** ⇒ 两份
 *       不同的程序被判"逐算子等价" ⇒ 等价性门禁被架空（D-98：漏报 = 过切）。
 * @note 失败时**不写** `*out`（17 篇 §3.1 的失败契约）。
 */
XnStatus XnNcCompare(const XnNcNorm* a, const XnNcNorm* b,
                     XnNcCompareResult* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_POST_NCWRITER_H */
