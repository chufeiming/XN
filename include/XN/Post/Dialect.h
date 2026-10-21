/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Dialect.h
 *  模块:   post（L10 后处理） / dialect（控制器方言表）
 *  职责:   控制器方言的纯数据表、能力位声明与方言注册/查找
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **方言表是纯数据，不含任何函数指针回调**（11 篇 §2）。理由有二：① 跨模块
 *      的函数指针调用难以静态分析与审计（门禁 G3/G4 判不到被调函数体里做了什么）；
 *      ② 它会让第三方方言**访问宿主内存**，与 01 篇 §8 的"最小权限"冲突。
 *      需要逻辑的扩展一律走 Lua 宏（沙箱化，见 `Macro.h`）——这是"数据与代码
 *      分家"在本层的落点，不是风格偏好。
 *
 *      **能力位必须显式声明："不支持"与"没写"不是同一件事**。控制器之间真正会
 *      咬人的差异不在 G 码字面，而在"能不能表达某种运动"：能否五轴联动、能否
 *      在非默认平面画圆弧、整圆的 I/J/K 是绝对还是增量、R 字能否为负。把这些
 *      做成表里的字符串，写表的人不会注意到；而**默认按"能表达"处理，等于替
 *      用户做了他没做的决定**。
 *
 *      **"整圆的 I/J/K 是绝对还是增量"必须进能力位**（11 篇 §6 陷阱一）：部分
 *      控制器对整圆的 I/J/K 解释与增量定义不同。取错一边，程序画出来的不是整圆
 *      而是**偏心圆**——偏心圆在工件上就是过切，而现场报警是"尺寸超差"而不是
 *      "后处理错了"，几乎无法归因。故本项在表里**显式置位**表示绝对、**未置位**
 *      表示增量；`XN_DIALECT_CAP_ARC_FULL` 未置位则整圆根本不可表达（报错而非
 *      拆成两个半圆——拆半圆同样是"近似"，近似即不一致）。
 *
 *      **不自动修正运动**（20 篇 §4.3）：方言能力不足时**报错**，绝不以近似运动
 *      代替（近似圆弧、拆半圆、钳位进给、自行降轴）。近似会让程序与刀路不一致，
 *      而不一致的过切责任在软件侧——裁量权归人，不归后处理器。
 *
 *      **G54 族（工件坐标系）选择命令字归方言所有**（D-89 ④）：G/M 码字面量本就
 *      是方言的事（`modalRapid`/`planeXY`/`safetyLine` 全是字面量），后处理层
 *      **不得臆造** G/M 码。故 `wcsWords[6]` 承载 G54…G59 的字面量，**可空 = 该
 *      方言不支持该 WCS** ⇒ 不可表达 ⇒ 报错（不静默省略、不换缺省坐标系）。
 *      缺的正是"写出口"：`XnPostOpts.wcsIndex` 早已被**真消费**（可表达性校验），
 *      此前却**写不出去** ⇒ 程序落在机床默认坐标系里跑 ⇒ **程序与刀路不一致
 *      ⇒ 实际过切**（D-11 给该通道加"原理由"）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、post/post
 *  导出:   XnDialectCap、XnDialectWord、XnDialectToken、XnDialectTable、
 *          XnDialectOpts、XnDialect_DefaultOpts、XnDialect_Validate、
 *          XnDialect_Register、XnDialect_Find、XnDialect_Builtin、
 *          XnDialect_Capable
 *  不变量: 已注册方言名全局唯一；**重名注册必被拒绝（不覆盖）**；方言表的
 *          `structSize` 恒为 `sizeof(XnDialectTable)`；能力位与表内字面量自洽
 *          （置位的能力必有对应的命令字面量或字序模板）
 *  线程:   ctx-confined（注册只在引擎初始化期；运行期只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L10 后处理契约冻结：门面 `Post.h` 的内部拆分之一）
 *      2026-10-20  rev2  **G54 族字面量载体**（D-89 ④，**只追加**）：末尾追加
 *                    `wcsWords[6]`；能力位追加 `XN_DIALECT_CAP_WCS_SELECT`
 *                    （既有值一个未改）；`XnDialect_Validate` 增"置位 ⇒
 *                    `wcsWords[0]` 非空"规则。
 *      2026-10-20  rev3  **语义补注**（0.2.0 清单第 4 项）：`feedMax`/`rapidMax` 由
 *                    "只写不读"改为**可强制**——非有限 ⇒ `XnDialect_Validate` 报
 *                    `XN_BAD_PARAM`；超限 ⇒ 写出器**告警**并原样写出（**不静默钳位**）。
 *                    **零 ABI 变化**。
 *============================================================================*/
#ifndef XN_POST_DIALECT_H
#define XN_POST_DIALECT_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Post/Post.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 控制器能力位（位掩码；可按位或）[STABLE]
typedef enum XnDialectCap {
    XN_DIALECT_CAP_NONE             = 0,       ///< 哨兵：无任何可选能力（仅三轴直线）
    XN_DIALECT_CAP_5AXIS            = 1 << 0,  ///< 支持五轴联动（可输出 A/B/C 旋转字）
    XN_DIALECT_CAP_ARC_XY           = 1 << 1,  ///< 支持 XY 平面圆弧
    XN_DIALECT_CAP_ARC_XZ           = 1 << 2,  ///< 支持 XZ 平面圆弧
    XN_DIALECT_CAP_ARC_YZ           = 1 << 3,  ///< 支持 YZ 平面圆弧
    XN_DIALECT_CAP_ARC_R            = 1 << 4,  ///< 支持 R 字圆弧
    XN_DIALECT_CAP_ARC_R_NEG        = 1 << 5,  ///< R 字允许为负（未置位则 R 恒取正）
    XN_DIALECT_CAP_ARC_FULL         = 1 << 6,  ///< 支持整圆单块（终点字省略）
    XN_DIALECT_CAP_ARC_FULL_ABS_IJK = 1 << 7,  ///< 整圆的 I/J/K 为**绝对**（未置位 = 增量）
    XN_DIALECT_CAP_CYCLE            = 1 << 8,  ///< 支持固定循环
    XN_DIALECT_CAP_SUBPROGRAM       = 1 << 9,  ///< 支持子程序调用与返回
    XN_DIALECT_CAP_COMP             = 1 << 10, ///< 支持刀具半径补偿
    XN_DIALECT_CAP_TOOL_CHANGE      = 1 << 11, ///< 支持换刀指令
    XN_DIALECT_CAP_ORIENT           = 1 << 12, ///< 支持换刀前主轴定向
    XN_DIALECT_CAP_LINE_NUMBER      = 1 << 13, ///< 支持并要求 N 块序号
    XN_DIALECT_CAP_M30              = 1 << 14, ///< 支持 M30 收尾（未置位则用 M02）
    XN_DIALECT_CAP_G28              = 1 << 15, ///< 支持 G28 回参考点
    XN_DIALECT_CAP_HELIX            = 1 << 16, ///< 支持螺旋（圆弧与直线同步插补）
    XN_DIALECT_CAP_TROCHOID         = 1 << 17, ///< 支持摆线插补
    XN_DIALECT_CAP_WCS_SELECT       = 1 << 18  ///< 支持工件坐标系选择（G54 族）
} XnDialectCap;

/// 方言表中的地址字种类 [STABLE]
typedef enum XnDialectWord {
    XN_DIALECT_WORD_NONE = 0,  ///< 哨兵：该项不是地址字（字序模板的结束标记）
    XN_DIALECT_WORD_X    = 1,  ///< X 坐标字
    XN_DIALECT_WORD_Y    = 2,  ///< Y 坐标字
    XN_DIALECT_WORD_Z    = 3,  ///< Z 坐标字
    XN_DIALECT_WORD_A    = 4,  ///< A 旋转轴字（度）
    XN_DIALECT_WORD_B    = 5,  ///< B 旋转轴字（度）
    XN_DIALECT_WORD_C    = 6,  ///< C 旋转轴字（度）
    XN_DIALECT_WORD_R    = 7,  ///< R 字（退刀平面 / 圆弧半径）
    XN_DIALECT_WORD_Q    = 8,  ///< Q 字（每次切削量）
    XN_DIALECT_WORD_P    = 9,  ///< P 字（暂停时间 / 子程序号）
    XN_DIALECT_WORD_F    = 10, ///< F 字（进给）
    XN_DIALECT_WORD_S    = 11, ///< S 字（主轴转速）
    XN_DIALECT_WORD_T    = 12, ///< T 字（刀号）
    XN_DIALECT_WORD_D    = 13, ///< D 字（刀具号补偿号）
    XN_DIALECT_WORD_I    = 14, ///< I 字（圆心偏移）
    XN_DIALECT_WORD_J    = 15, ///< J 字（圆心偏移）
    XN_DIALECT_WORD_K    = 16, ///< K 字（圆心偏移）
    XN_DIALECT_WORD_L    = 17, ///< L 字（重复次数 / 长度）
    XN_DIALECT_WORD_PROG = 18  ///< 程序号字（O 号）
} XnDialectWord;

/// 方言表复合指令的字序模板项 [STABLE]
typedef struct XnDialectToken {
    XnDialectWord word;  ///< 字种类（`XN_DIALECT_WORD_NONE` = 本项是字面量）
    int32_t       reserved0; ///< ABI 保留位（必须置 0；保证 8 字节对齐）
    const char*   text;  ///< 字面量文本（`word == XN_DIALECT_WORD_NONE` 时有效；否则可空）
} XnDialectToken;

/** 控制器方言表（**纯数据**：命令字面量 / 字序模板 / 能力位；**不含函数指针**）
 *  [EVOLVING]
 *
 *  @note 结构体以 `structSize` 打头并参与版本演进；**新增字段只能追加到末尾**。
 *  @note 表内字符串与字序模板的**生命周期由注册方保证为进程级**（方言表是只读的
 *        静态数据，不随 Arena 释放；见 `XnDialect_Register` 的契约）。
 *  @note **本表不含坐标数值**：数值格式（小数位、单位换算）由写出器统一处理
 *        （见 `NcWriter.h`），故方言之间不会因"谁负责四舍五入"而产出不同字节。
 *  @note **G54 族字面量与"运行期收窄"约定**：`wcsWords[k]` 是第 k 个工件坐标系
 *        （k=0 ⇒ G54 … k=5 ⇒ G59）的选择命令字面量；**可空 = 该方言不支持该
 *        WCS**（不支持 ⇒ 不可表达 ⇒ 报错，不静默省略）。门面 `XnPost_Run` 在翻译
 *        前把方言表**收窄成运行期副本**：`wcsWords` 只保留**本次选中的那一个**
 *        槽位（其余置空），且 `XN_DIALECT_CAP_WCS_SELECT` 位**仅在已选中时**
 *        置位；状态机据此写出选择命令（见 `Emitter.h`）。**未经收窄的完整表不写
 *        选择命令**（未指定选择 ⇒ 不猜），故本约定只经门面路径生效。
 */
typedef struct XnDialectTable {
    int32_t     structSize;    ///< 必须为 `sizeof(XnDialectTable)`；版本化打头
    XnDialect   id;            ///< 方言标识（须与注册名一一对应）
    uint32_t    caps;          ///< 能力位（`XnDialectCap` 的按位或）
    int32_t     reserved0;     ///< ABI 保留位（必须置 0；保证 8 字节对齐）

    /* ── 运动块的前缀命令字（空串 = 该控制器不需要前缀）────────────────── */
    const char* modalRapid;    ///< 快移前缀（如 "G00"）
    const char* modalFeed;     ///< 直线切削前缀（如 "G01"）
    const char* arcCW;         ///< 顺时针圆弧前缀（如 "G02"）
    const char* arcCCW;        ///< 逆时针圆弧前缀（如 "G03"）

    /* ── 平面选择命令字 ─────────────────────────────────────────────────── */
    const char* planeXY;       ///< XY 平面选择（如 "G17"；可空 = 隐式平面）
    const char* planeXZ;       ///< XZ 平面选择（如 "G18"）
    const char* planeYZ;       ///< YZ 平面选择（如 "G19"）

    /* ── 主轴 / 定向 / 补偿 ─────────────────────────────────────────────── */
    const char* spindleFwd;    ///< 主轴正转（如 "M03"）
    const char* spindleRev;    ///< 主轴反转（如 "M04"）
    const char* spindleStop;   ///< 主轴停（如 "M05"）
    const char* orient;        ///< 换刀前定向（如 "M19"；可空 = 不定向）
    const char* compLeft;      ///< 左补偿（如 "G41"）
    const char* compRight;     ///< 右补偿（如 "G42"）
    const char* compCancel;    ///< 补偿取消（如 "G40"）

    /* ── 程序结构 ───────────────────────────────────────────────────────── */
    const char* progBegin;     ///< 程序号前缀（如 "O"；可空 = 该控制器无 O 号）
    const char* progEnd;       ///< 程序尾命令（如 "M30"）
    const char* subBegin;      ///< 子程序号前缀（如 "O"；可空 = 不支持子程序）
    const char* subEnd;        ///< 子程序返回命令（如 "M99"）
    const char* safetyLine;    ///< 安全起始行（自由文本，如 "G90 G40 G49 G80"）
    const char* refPoint;      ///< 回参考点命令（自由文本，如 "G28 Z0"；可空）
    const char* commentPrefix; ///< 注释前缀（如 "(" 或 ";"；可空 = 不输出注释）

    /* ── 复合指令的字序模板（以 `XN_DIALECT_WORD_NONE` 结束）────────────── */
    const XnDialectToken* toolChangeWords;  ///< 换刀指令字序（可空 = 不支持换刀）
    const XnDialectToken* subCallWords;     ///< 子程序调用字序（可空 = 不支持子程序）
    const XnDialectToken* cycleDrillWords;  ///< 钻孔循环字序（可空 = 不支持固定循环）
    const char*             cycleCancel;    ///< 循环取消命令（如 "G80"；可空）

    /* ── 格式与限值 ─────────────────────────────────────────────────────── */
    int32_t     decimals;      ///< 坐标小数位（2..6）
    int32_t     decimalsMax;   ///< 控制器允许的小数位上限（2..6）
    int32_t     maxLineLen;    ///< 单行最大字符数（超出须折行；<=0 = 不限）
    int32_t     needLineNumbers;///< 非 0 = 必须输出 N 块序号
    int32_t     programNoDigits;///< 程序号/子程序号补零位数（<=0 = 不补零）
    int32_t     blockNoStart;  ///< 块号起始值（<=0 = 用 1）
    int32_t     blockNoStep;   ///< 块号增量（>= 1）
    int32_t     reserved1;     ///< ABI 保留位（必须置 0；保证 8 字节对齐）
    double      feedMax;       ///< 进给上限（mm/min；<=0 = 不限；**非有限 ⇒ 方言表非法**
                                ///<   ⇒ `XnDialect_Validate` 报 `XN_BAD_PARAM`**）。
                                ///<   刀路进给**超出**它 ⇒ 写出器**告警**并**原样写出**
                                ///<   （**不静默钳位**））
    double      rapidMax;      ///< 快移上限（mm/min；<=0 = 不限；语义同 `feedMax`）

    /* ── 工件坐标系（G54 族）选择命令字 ─────────────────────────────────── */
    const char* wcsWords[6];  ///< G54 族命令字面量（`wcsWords[0]`="G54" … `wcsWords[5]`="G59"；
                            ///< 可空 = 该方言不支持该 WCS；**收窄约定见本结构 @note**）
} XnDialectTable;

/** 方言表解析选项（版本化）[EVOLVING]
 *
 *  @note ⚠️ **当前无人生产、无人消费本结构**（W174 实测：门面**不产**、本层其余子模块
 *        **不收**；全仓仅 `XnDialect_DefaultOpts` 填它的默认值）⇒ ⇒ 原注记所述
 *        「门面把用户选项翻译成本结构、本层其余三个子模块只认本结构」描述的是
 *        **设计意图，不是现状** ⇒ 本注记改为**如实陈述现状**。
 *        ⇒ **登记为「死契约」待裁**（删除公共头里的结构体 = **ABI 破坏** ⇒ 须走解冻批
 *        ⇒ 本波**不动它**，只把话说准）；⇒ ⇒ **它也不能作为「给方言选项加名字字段」
 *        的落点**（无消费者 ⇒ 加了字段仍然无人读）。
 */
typedef struct XnDialectOpts {
    int32_t  structSize;  ///< 必须为 `sizeof(XnDialectOpts)`；版本化打头
    int32_t  decimals;    ///< 覆盖坐标小数位（0 = 用方言默认；须 <= 方言上限）
    int32_t  maxLineLen;  ///< 覆盖单行长度上限（0 = 用方言默认；> 0 生效）
    int32_t  lineNumbers; ///< 块序号策略（0 = 用方言默认；1 = 强制输出；-1 = 强制不输出）
    uint32_t requireCaps; ///< 追加要求的能力位（`XnDialectCap` 的按位或；0 = 不追加）
    int32_t  reserved0;   ///< ABI 保留位（必须置 0；保证 8 字节对齐）
} XnDialectOpts;

/**
 * @brief 填入方言选项的默认值。[EVOLVING]
 * @param[out] opts 接收默认选项（`opts->structSize` 须为 `sizeof(XnDialectOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认值：`decimals = 0`（用方言默认）、`maxLineLen = 0`（用方言默认）、
 *       `lineNumbers = 0`（用方言默认）、`requireCaps = 0`（不追加要求）。
 * @warning 失败时**不写** `*opts`（两段式失败契约，17 篇 §3.1）。
 */
XnStatus XnDialect_DefaultOpts(XnDialectOpts* opts);

/**
 * @brief 校验方言表的自洽性。[EVOLVING]
 * @param[in] table 待校验的方言表（`table->structSize` 须为 `sizeof(XnDialectTable)`）。
 * @return XnStatus 合法返回 `XN_OK`。
 * @retval XN_BAD_PARAM `table` 为 NULL、`structSize` 不符或字段取值越界，
 *                    **或上限字段（`feedMax`/`rapidMax`）非有限**。
 * @note 校验项：`decimals`/`decimalsMax` 在 [2, 6] 且 `decimals <= decimalsMax`；
 *       置位的能力位必有对应的命令字面量或字序模板（如置了
 *       `XN_DIALECT_CAP_ARC_XY` 就必须有非空的 `planeXY`；置了
 *       `XN_DIALECT_CAP_WCS_SELECT` 就必须有非空的 `wcsWords[0]`）。
 * @note **校验在注册时一次做完**：方言表通常来自机床厂商表格，错了要立刻发现，
 *       不能带着错配置跑完整条刀路（与 `XnMachine_Create` 的同一纪律）。
 */
XnStatus XnDialect_Validate(const XnDialectTable* table);

/**
 * @brief 注册一个自定义控制器方言。[EVOLVING]
 * @param[in] name  方言名（ASCII，<= 32 字符；全局唯一）。
 * @param[in] table 方言表（`table->structSize` 须为 `sizeof(XnDialectTable)`；
 *                      **生命周期须覆盖引擎进程的运行期**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `name`/`table` 为空、名字过长或表不合法。
 * @retval XN_OVERFLOW 同名方言已注册（**不覆盖**）**或**方言注册表已满（上限 64）
 *         ⇒ ★ **两者共用此码**（`src/Post/Dialect.cpp` 的两条返回路径）⇒ 宿主**无法
 *         仅凭返回码**区分这两种失败 ⇒ 本层在两条路径上**各发一条 WARN 诊断**说明
 *         原因（**诊断不是出参**）⇒ 宿主**读诊断**即可确认"我注册成功了吗"。
 * @note **不覆盖是刻意的**：静默覆盖会让已存档的工艺文件指向错误的方言表，
 *       而这类错误要等到上机才暴露。既有方言的更换应换名字重新注册。
 * @note 门面 `XnPost_RegisterDialect` 是本入口的公开外壳（`const void*` 语义），
 *       二者的校验与失败语义必须一致。
 */
XnStatus XnDialect_Register(const char* name, const XnDialectTable* table);

/**
 * @brief 按名查找已注册的方言。[EVOLVING]
 * @param[in]  name 方言名（ASCII）。
 * @param[out] out  接收方言表指针（**借用视图**：指向注册时的表，不可改写、
 *                  不可释放；生命周期随注册项）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `name`/`out` 为 NULL。
 * @retval XN_POST_DIALECT_UNKNOWN 未登记该名字。
 * @note 查找**不依赖注册顺序**：注册表按名字索引，故同一方言的产出与注册先后
 *       无关（确定性 P6 的前提之一）。
 */
XnStatus XnDialect_Find(const char* name, const XnDialectTable** out);

/**
 * @brief 取内置方言表。[EVOLVING]
 * @param[in]  id  方言标识（`XnDialect` 的八个已冻结取值之一）。
 * @param[out] out 接收方言表指针（**借用视图**：指向引擎内置的静态表）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL。
 * @retval XN_POST_DIALECT_UNKNOWN 该标识无内置表（如"自定义方言"那一项）。
 * @note 内置表是**只读静态数据**：调用方不得改写其内容。
 */
XnStatus XnDialect_Builtin(XnDialect id, const XnDialectTable** out);

/**
 * @brief 判定方言是否具备全部要求的能力。[EVOLVING]
 * @param[in]  table    方言表（可空 = 视为无能力）。
 * @param[in]  required 要求的能力位（`XnDialectCap` 的按位或；0 = 无要求）。
 * @param[out] out      接收判定结果（非 0 = 全部具备）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL。
 * @note 判定是**纯按位与**：`required` 的每一位都必须在 `table->caps` 中置位。
 *       缺位时调用方据此报 `XN_POST_DIALECT_UNKNOWN`（见 `Post.h` 的门面约定）。
 */
XnStatus XnDialect_Capable(const XnDialectTable* table, uint32_t required,
                           int32_t* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_POST_DIALECT_H */
