/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Post.h
 *  模块:   post（L10 后处理） / post（NC 生成、方言与宏）
 *  职责:   Move IR → NC 代码的状态机、控制器方言与用户宏接口
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **后处理是 CAM 的真正工业痛点**（研究资料 §2.2：Post 调试耗时 ≈ 建模 +
 *      编程之和；三轴 Post 1–5 天，五轴通用 1–3 周，"完美"的要数月 + 实测）。
 *      本层的架构目标只有一个：**让 Post 从"每个用户重写一遍"变成"一次编写、
 *      多机复用、可持续演进"**。
 *
 *      **三段式架构**（ADR-6）：
 *
 *          ┌─ Dialect（方言表）─┐  控制器差异：G/M 码映射、刀库格式、圆弧格式
 *          ├─ Emitter（状态机）─┤  通用块生成、模态压缩、块合并
 *          └─ Macro（用户宏）───┘  Lua 脚本：自定义循环/攻丝/测量/车间惯例
 *
 *      **事件驱动而非状态机遍历**：本层按"事件"消费 IR（换刀、切削起止、圆弧、
 *      抬刀、子程序），而非遍历 Move 逐条翻译。事件模型让方言表可以只声明
 *      "遇到 G02 圆弧时怎么写"，而无需关心上下文完整性——这与 Mastercam 的
 *      MPL、hyperMILL 的 Post Processor 事件模型同源，但本层把它做成稳定 C ABI。
 *
 *      **为什么宏选 Lua 而不是 TCL/私有语言**（ADR-6 的超越点）：
 *      NX 的 TCL 与 Mastercam 的 MPL 都是**宿主语言**——用户被迫学一门为某个
 *      产品定制的语言，且随版本演化。Lua 是 MIT、~250 KB、语法稳定十年、
 *      可沙箱（禁 os/io 库即可）。本层把 Lua 限定在 `xn_post` 可选组件内，
 *      **核心保持零第三方依赖**（ADR-7）；未链接 Lua 时宏能力优雅降级，
 *      不是致命缺失。
 *
 *      **模态压缩是"语义等价"而非"文本等价"**：删掉一行冗余的 `G01` 之前必须
 *      确认当前控制器确实处于该模态下，且不在子程序边界/换刀点之后。本层保守
 *      策略：**任何状态可能被外部改变的位置（子程序入口、换刀、G28/M30）强制
 *      全量输出**。宁可多几行，不可让程序行为依赖隐含状态。
 *
 *      **逐块元数据在门面层的可观测面**（rev5，W138 / D-158 ②）：块的 `event` /
 *      `flags` 由状态机打标，但写出器**消费后即丢弃** ⇒ **经本门面产出的程序**，
 *      调用方此前**拿不到**逐块元数据 ⇒ "工位切换行"与"程序头基准坐标系声明行"
 *      在**运行期**无法区分（那两个标签此前**只在契约层成立**）。本门面据此
 *      **追加**入口 `XnPost_RunWithBlockInfo`：**同一份产出**（既有 `XnPost_Run`
 *      **一个字节未改**）+ **逐块元数据**（摘要口径**转交** `XnNcWriter_BlockInfo`
 *      ⇒ **不另写一套摘要逻辑**）。**只读出、不改产出**（NC 文本**逐字节不变**）；
 *      容量不足 ⇒ `XN_OVERFLOW` + **写出需求数**、摘要数组**逐字节未改写**。
 *      **零新枚举值**；**既有结构体一个字节未改**（`XnPostResult` **不加字段**）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、machine/machine、
 *           motion/toolpath
 *  导出:   XnDialect、XnPostFault、XnPostEvent、XnPostOpts、XnPostResult、
 *          XnPostWcsVerdict、XnPostWcsRow、XnPost_Run、XnPost_RunWithBlockInfo、
 *          XnPost_RegisterDialect、XnPost_LoadMacro、XnPost_WcsReconcile
 *  不变量: 输出块数 >= Move 数；模态压缩后程序与未压缩程序语义等价；
 *          所有已声明方言均须产出可被目标控制器解析的代码
 *  线程:   ctx-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev6  **W300 单①：伴随逐档 WCS 对账表**（D-261 ③① 的「丙」案
 *                    ＋ 裁决⑤）：**追加** `XnPostWcsVerdict` / `XnPostWcsRow` /
 *                    `XnPost_WcsReconcile`——**只读**的逐档对账表（XN **实际写出**的
 *                    档位字面量 ＋ **该刀位属第几工位** ＋ **XN 自己知道的偏置**）
 *                    ⇒ 把「宿主配错」从**不可见**变成**可对账** ⇒ **零行为变更**
 *                    （不改 NC 文本、不改坐标、不写偏置、不发 `G10` 类命令）；
 *                    **判定值域刻意没有「一致／已校验通过」**（`C_k` 恒不可知 ⇒
 *                    给了「一致」值就是**假凭证**）⇒ 值 0 的措辞是「仍须宿主逐档
 *                    核对」⇒ **值域内无任何一项能被读成「已验证」**；**纯追加** ⇒
 *                    既有结构体与枚举**一个字节未改**。
 *      2026-10-21  rev5  **门面层的逐块元数据可观测面**（W138 / D-158 ②）：**追加**
 *                    `XnPost_RunWithBlockInfo`——**同一份产出**（既有 `XnPost_Run`
 *                    **一个字节未改**）+ **逐块元数据**（事件 / 标志 / 输出字数）
 *                    ⇒ **经门面产出的程序**的逐块元数据**可被调用方取到**（此前
 *                    写出器消费后即丢弃 ⇒ 门面层**拿不到**）。摘要口径**转交**
 *                    `XnNcWriter_BlockInfo`（**不另写一套摘要逻辑**）；**只读出、
 *                    不改产出**（NC 文本**逐字节不变**）；容量不足 ⇒ `XN_OVERFLOW`
 *                    + **写出需求数**、摘要数组**逐字节未改写**，且 `*res` **逐字节
 *                    未改写**（提取置于 `*res` 的提交之前）。**既有结构体一个字节
 *                    未改**（`XnPostResult` **不加字段**）；**零新枚举值**。
 *                    **跨头引用的方式**：本头只**前置声明** `struct XnNcBlockInfo`
 *                    （**不带 typedef** ⇒ 不污染 ABI 快照；`NcWriter.h` 依赖本头
 *                    ⇒ 反向包含会成环）⇒ 调用方须自行包含 `XN/Post/NcWriter.h`。
 *      2026-10-21  rev4  **只改注释**（W135）：`XnPostOpts.preRotDeg` 补**"工件坐标系
 *                    旋转角二选一"**的约束——**不得**与机床侧 `XnMachine.wcs.rotary`
 *                    **同时非零**（两者是**同一个物理量**——工件系相对机床系绕 Z 的旋转
 *                    角）⇒ 同时非零 ⇒ 引擎把旋转算成**两者之和**（IK 目标
 *                    `R_z(α+β)·p_work`、A/B 亦只依赖 `α+β`）⇒ **重复旋转** ⇒ 门面
 *                    因此报 `XN_BAD_PARAM`（**谁提供都行，但不能两个都提供**；与
 *                    `wcsShift` / `wcs.shift` 的「二选一」守卫同款）。另补三条**残余**
 *                    （`wcs.frame.z` 不平行 +Z 时退化为两轴复合、`jointValid=1` 路径独立
 *                    不自洽、装夹角归属取决于控制器侧 G54 约定而本仓库无权威文本）。
 *                    **零 ABI 变化**（只加注释，字段与类型未动）。
 *      2026-10-21  rev3  **只改注释**（W113' / D-157）：`XnPostOpts.wcsShift` 补
 *                    **"工件坐标系偏置二选一"**的约束——**不得**与机床侧
 *                    `XnWcs.shift` **同时非零**（两者是**同一个语义量**）⇒ 同时非零
 *                    ⇒ 程序坐标被平移一次、控制器又按 `G54` 再偏一次 ⇒ **偏两遍 ⇒
 *                    实际过切** ⇒ 门面报 `XN_BAD_PARAM`（**谁提供都行，但不能两个都
 *                    提供**）。**零 ABI 变化**（只加注释，字段与类型未动）。
 *      2026-10-21  rev2  **枚举追加**（W113' / D-149）：`XnPostEvent` 末尾追加
 *                    `XN_EV_STATION = 12`（工位/换面切换行）——**既有 12 项的值与
 *                    顺序一个未动** ⇒ 零布局变化、对既有调用方零破坏；本项是
 *                    **0.2.0 待做清单第 8 项**（刀路 IR 的换面标记）的**契约侧配套**：
 *                    工位切换行此前**沿用程序头基准行的标签** ⇒ 下游无法区分二者。
 *      2026-10-12  rev1  初版（阶段一：L10 后处理契约冻结）
 *============================================================================*/
#ifndef XN_POST_POST_H
#define XN_POST_POST_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/* NC 块元数据摘要（**完整定义见 `XN/Post/NcWriter.h`**）——
 *
 * 本头只作**前置声明**（**不带 typedef**）：`NcWriter.h` 依赖本头（`XnPostEvent` /
 * `XnPostFault`）⇒ 本头反向包含它会**成环** ⇒ 门面入口只能以**指针**跨头引用该
 * 类型。**刻意不用 `typedef`**：`typedef struct X X;` 在 ABI 快照工具（`tools/abi.py`）
 * 眼里是"**不透明类型**"⇒ 会与 `NcWriter.h` 里的**完整定义**并存成两条**互相矛盾**
 * 的记录 ⇒ 快照**自相矛盾** ⇒ 不可接受。调用方须自行包含 `XN/Post/NcWriter.h`
 * 取完整定义（**门面入口只交指针，不碰其内容**）。
 */
struct XnNcBlockInfo;

/// 控制器方言标识 [STABLE]
typedef enum XnDialect {
    XN_DIALECT_GENERIC   = 0,  ///< 通用 ISO 6983 / RS-274
    XN_DIALECT_FANUC     = 1,  ///< FANUC（0i/30i；国内机床主流）
    XN_DIALECT_HEIDENHAIN= 2,  ///< HEIDENHAIN 对话式（iTNC/TNC；L/CC/C 块 + Q 参数）
    XN_DIALECT_SINUMERIK = 3,  ///< Siemens 840D / 828D
    XN_DIALECT_MAZAK     = 4,  ///< Mazak（MAZATROL 兼容 + G 代码）
    XN_DIALECT_HAAS      = 5,  ///< Haas（紧凑型 5 轴）
    XN_DIALECT_OKUMA     = 6,  ///< Okuma（OSP-P）
    XN_DIALECT_CUSTOM    = 7   ///< 用户自定义方言（**当前无实现**：**既无** Lua 宏路径
                              ///<   **也无**"表文件"加载器 ⇒ 门面用此值**恒**报
                              ///<   `XN_POST_DIALECT_UNKNOWN`；自定义方言的**注册**入口是
                              ///<   `XnPost_RegisterDialect`，但**门面按名选用**的路径
                              ///<   **尚不存在** ⇒ 见 23 篇 D-199 ⑤）
} XnDialect;

/// 后处理结构化失败分类 [STABLE]
typedef enum XnPostFault {
    XN_POST_OK            = 0,  ///< 无失败
    XN_POST_DIALECT       = 1,  ///< 方言缺失或不支持所需特性
    XN_POST_LIMIT         = 2,  ///< 运动超出控制器表达/行程能力
    XN_POST_ARC           = 3,  ///< 圆弧不可表达（平面/半径/跨度不合法）
    XN_POST_CYCLE         = 4,  ///< 固定循环参数超出控制器支持范围
    XN_POST_MACRO         = 5,  ///< 用户宏错误
    XN_POST_OTHER         = 6   ///< 其它
} XnPostFault;

/// 宏事件（消费 IR 的触发点，供 Lua 挂接）[STABLE]
typedef enum XnPostEvent {
    XN_EV_PROGRAM_BEGIN = 0,  ///< 程序头
    XN_EV_PROGRAM_END   = 1,  ///< 程序尾
    XN_EV_TOOL_CHANGE   = 2,  ///< 换刀
    XN_EV_CUT_BEGIN     = 3,  ///< 切削段开始
    XN_EV_CUT_END       = 4,  ///< 切削段结束
    XN_EV_ARC           = 5,  ///< 圆弧块
    XN_EV_LEAD          = 6,  ///< 进/退刀
    XN_EV_CYCLE         = 7,  ///< 固定循环
    XN_EV_DWELL         = 8,  ///< 停留
    XN_EV_SUB_BEGIN     = 9,  ///< 子程序开始
    XN_EV_SUB_END       = 10,  ///< 子程序结束
    XN_EV_COMMENT       = 11, ///< 注释/工序头
    XN_EV_STATION     = 12  ///< 工位/换面切换（工件坐标系切换行；**不是**程序头基准行）
} XnPostEvent;

/// 后处理选项（版本化）[EVOLVING]
typedef struct XnPostOpts {
    int32_t    structSize;  ///< 必须为 `sizeof(XnPostOpts)`
    XnDialect  dialect;     ///< 控制器方言
    XnHandle   machine;     ///< 机床句柄（供 IK 与限位；0 表示不做 IK）
    int32_t    programNo;   ///< 程序号（O 号；<= 0 用 1）
    int32_t    modal;       ///< 非 0 = 启用模态压缩（默认建议开启）
    int32_t    blockJoin;   ///< 非 0 = 合并单运动块行（block joining）
    int32_t    metric;      ///< 非 0 = 公制（否则英制）
    int32_t    decimals;    ///< 小数位数（2..6；超出控制器能力将报错）
    int32_t    safetyLine;  ///< 安全起始行（G 代码，0 = 用方言默认）
    const char* headerTpl;  ///< 程序头模板（可空）
    const char* footerTpl;  ///< 程序尾模板（可空）
    const char* macroPath;  ///< 用户宏脚本路径（可空；无 Lua 时降级为忽略）
    /* ── rev2 追加（2026-10-13，负责人裁定 D-11）──────────────────────────── */
    /* **WCS / 工位 / 预旋转角通道**——W11 组报出的缺口：
     * 五轴的 `XN_IK_SWAPPED`（头/台等效替换）会让**工件坐标系**发生变化
     * （如 C 轴转 90° 后，XY 平面在机床系里换了向）。若后处理不知道这个预旋转角，
     * 就会在错误的平面上解释 XY 刀位 ⇒ **程序与刀路不一致** ⇒ 实际过切。
     * ⇒ 这三个通道是**安全性必需**，不是"锦上添花"。 */
    int32_t    wcsIndex;    ///< 工件坐标系号（G54 族）。**取值域**（D-85/T2 + D-89 ④）：
                           ///< **1..6** = 族内序号（1→G54 … 6→G59）；**也接受** 54..59 的
                           ///< G 代码号写法；**`<= 0`** = 用机床默认（**不输出**选择命令）；
                           ///< **其它值（7..53 / 60..999）= 不可表达** ⇒ `XN_BAD_PARAM`。
                           ///< **D-89 ④ 起该号真写进 NC 程序**（安全行之后、首个运动块之前独占一行）；
                           ///< 方言表须以 `wcsWords[6]` 提供 G54..G59 字面量，
                           ///< **缺项 = 该方言不支持该 WCS ⇒ `XN_BAD_PARAM`（不静默省略）**。
    int32_t    station;     ///< 工位号（多工位/多装夹；<= 0 = 单工位）
    double     preRotDeg;   ///< **预旋转角**（度）：swapped 解带来的工件系绕 Z 旋转
                            ///< （0 = 无）。后处理据此修正 XY 平面的解释。
                            ///< ⚠️ **不得**与机床侧 `XnMachine.wcs.rotary`（工件坐标系旋转角）**同时非零**——两者是
                            ///<   **同一个物理量**（工件系相对机床系绕 Z 的旋转角）⇒ 同时非零 ⇒ 引擎把旋转算成
                            ///<   **两者之和**（IK 目标 `R_z(α+β)·p_work`、A/B 亦只依赖 `α+β`）⇒ **重复旋转** ⇒
                            ///<   门面因此报 `XN_BAD_PARAM`（**谁提供都行，但不能两个都提供**；与
                            ///<   `wcsShift` / `wcs.shift` 的「二选一」守卫同款）。
                            ///< **残余 ①**：`XnWcs.frame.z` **不平行于 +Z** 时（实测 T 组：两路旋转轴**不同**
                            ///<   ⇒ 不再等价）⇒「重复」退化为**两轴复合**，其合法性转由**宿主意图**决定 ⇒
                            ///<   引擎**无法判定** ⇒ 守卫**仍应触发**（**保守报错**）。
                            ///< **残余 ②**：`jointValid=1` 路径**独立不自洽**（门面的 α 改**坐标但不改 A/B**，
                            ///<   而机床侧 β **静默无效**）⇒ 门面**无法**按逐刀 `jointValid` 分流 ⇒ **独立
                            ///<   缺口** ⇒ 登记**待裁**（属另一批）。
                            ///< **残余 ③**：**哪一路承载装夹角取决于控制器侧的 G54 约定** ⇒ **本仓库无权威
                            ///<   文本** ⇒ **不能由 XN 单方裁定** ⇒ 调用方须按其控制器约定**择一**提供。
    double     wcsShift[3]; ///< 工件坐标系偏置（mm；用于二次装夹的坐标换算）**由门面
                            ///< 烘进 NC 坐标**（`TransformPos`）⇒ **程序里不含偏置数值**
                            ///< （全仓无 `G10` 类偏置写入命令；方言表亦无 per-slot 偏置字段）
                            ///< ⇒ **偏置数值本身由控制器侧承担**（**设计如此**，非缺陷）。
                            ///< **不得**与机床侧工件坐标系偏置（`XnMachine` 的 `wcs.shift`）**同时
                            ///< 非零**——两者是**同一个语义量**⇒ 同时非零 ⇒ 程序坐标被平移一次、
                            ///< 控制器又按 `G54` 再偏一次 ⇒ **偏两遍 ⇒ 实际过切** ⇒ 门面因此报
                            ///< `XN_BAD_PARAM`（**谁提供都行，但不能两个都提供**）。
                            ///< ★ **W181 实测订正（D-203）**：「控制器又按 `G54` 再偏一次」这个前提
                            ///< **只在 `wcsIndex > 0`（写了坐标系选择命令）时成立** ⇒ ⇒
                            ///< ① `wcsIndex > 0` ＋ 本值非零 ⇒ 偏置**既烘进坐标**、控制器**又偏
                            ///<   一次** ⇒ **实际过切**，而 XN **检测不到**（**单档模型** ⇒ 无
                            ///<   per-slot 概念）⇒ **责任在宿主**（它既选了档位又给了偏置）⇒ 本仓
                            ///<   **无权威控制器文本** ⇒ **不能由 XN 单方裁定**（同「残余 ③」）。
                            ///< ② `wcsIndex <= 0` ＋ 本值非零 ⇒ 程序**不声明坐标系**（全文无 G54 族
                            ///<   选择命令）⇒ 坐标系**由机床当前激活状态决定** ⇒ ⇒ 门面发一条
                            ///<   **WARN 诊断**提醒宿主核对（**检出 ≠ 失败** ⇒ 返回码仍 `XN_OK`）。
} XnPostOpts;

/// 后处理结果 [STABLE]
typedef struct XnPostResult {
    int32_t     structSize; ///< 必须为 `sizeof(XnPostResult)`
    XnPostFault fault;      ///< 结构化失败分类
    int32_t     nBlocks;    ///< 输出代码块数
    int32_t     nLines;     ///< 输出物理行数
    int32_t     nModalSaved;///< 模态压缩节省的块数（可作为门禁指标）
    const char* text;       ///< NC 文本（借用视图，随 arena 生命周期）
    int64_t     bytes;      ///< `text` 字节数（不含结尾 NUL）
} XnPostResult;

/// 逐档 WCS 对账的**判定**（**值域内没有任何一项能被读成「已验证」**）[STABLE]
///
/// @note **为什么值域里刻意没有「一致／已校验通过」这一项**（台账 D-261 ③① 裁决⑤
///       采纳的组员偏离）：控制器侧每档偏置 `C_k` **恒不可知**（本仓**无权威控制器
///       文本**）⇒ 若给一个「一致」值，宿主极可能读成「**XN 已校验通过**」⇒
///       **误读风险从「宿主配错」升级为「宿主拿假凭证放行」⇒ 比没有更危险** ⇒ ⇒
///       值 0 改用**措辞即「仍须宿主逐档核对」**的写法 ⇒ **值域里没有任何一项能被
///       读成「已验证」**。
/// @note **同款纪律可援引**：`XnGougeStationResult.judged`（「0 = **未判** ⇒
///       **不得**读成『干净』」）——本枚举是**同一条纪律**在 WCS 侧的重演。
typedef enum XnPostWcsVerdict {
    XN_POST_WCS_HOST_CHECK_REQUIRED = 0, ///< 「仍须宿主逐档核对」——**通用兜底**；
                                          ///<   **不得**读成「已校验通过」/「一致」
    XN_POST_WCS_CTRL_OFFSET_MUST_BE_ZERO = 1, ///< XN 已把**非零**偏置烘进坐标 ⇒
                                          ///<   **控制器侧该档偏置必须为零**
    XN_POST_WCS_CTRL_OFFSET_UNKNOWN = 2, ///< 控制器侧该档偏置**不可知**（**不是 0**）
                                         ///<   ⇒ 须宿主按装夹自行核对
    XN_POST_WCS_NOT_DECLARED = 3, ///< 程序**未声明**该档坐标系 ⇒ 由**机床当前激活**
                                  ///<   的坐标系决定 ⇒ 须宿主核对
    XN_POST_WCS_MULTI_SLOT_SHIFT_BAKED = 4, ///< **多工位** ＋ 非零偏置已烘入 ⇒
                                  ///<   **所有档**都要求控制器侧偏置为零 ⇒
                                  ///<   **至多一档能对上**
    XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL = 5 ///< **多工位** ＋ 偏置**只有
                                  ///<   程序级/机床级单值** ⇒ 各档**不可分辨**
                                  ///<   ⇒ 须逐档核对
} XnPostWcsVerdict;

/// 逐档 WCS 对账表的**一行**（**只含 XN 侧事实**；**不含**任何宿主观测值）[STABLE]
///
/// @note **三类事实**：① XN **实际写出**的档位字面量；② 该刀位属**第几工位**；
///       ③ XN **自己知道**的偏置 ⇒ 宿主拿它与**控制器侧配置**逐档核对 ⇒ 把
///       「宿主配错」从**不可见**变成**可对账**。
/// @note **控制器侧偏置 `C_k` 恒不可知** ⇒ `ctrlShiftKnown` **恒为 0**、
///       `ctrlShift[3]` **恒无意义** ⇒ **不得**读成 0 ⇒ **严禁臆造数值**。
typedef struct XnPostWcsRow {
    int32_t         structSize;     ///< 必须为 `sizeof(XnPostWcsRow)`
    int32_t         slot;           ///< 族内档位序号（0 = G54 … 5 = G59）；
                                    ///<   **-1 = 无档位**（程序未声明坐标系）
    int32_t         station;        ///< 工位号（0 起；= `XN_LINK_STATION` 标记出现序）；
                                    ///<   **-1 = 该程序无工位标记**（工位不适用）
    int32_t         declared;       ///< 1 = 该档的坐标系选择命令**已写进 NC**；0 = 未写
    const char*     literal;        ///< XN **实际写出**的档位字面量（借用视图；如 `"G54"`）；
                                    ///<   `declared == 0` ⇒ **空串**（不臆造字面量）
    XnPostWcsVerdict verdict;       ///< 判定（**值域内无任何一项**能被读成「已验证」）
    int32_t         xnShiftKnown;   ///< 1 = `xnShift` 有意义；0 = **未知**（**不得**读成 0）
                                    ///<   （宿主**未提供**偏置 ⇒ 零向量与「未设」**不可
                                    ///<   区分** ⇒ XN **不**把零当作已知值）
    double          xnShift[3];     ///< XN **已知**偏置（mm；**烘进坐标**的那一个）；
                                    ///<   `xnShiftKnown == 0` ⇒ 本槽**无意义**
    int32_t         ctrlShiftKnown; ///< **恒 0**（控制器侧偏置 `C_k` **恒不可知**）
    double          ctrlShift[3];   ///< **保留槽**（恒无意义；**不得**读成 0）
} XnPostWcsRow;

/**
 * @brief 把刀路翻译为目标控制器的 NC 代码。[STABLE]
 * @param[in]  mach   机床句柄（可空 = 不做 IK 与限位；此时 `opts.machine` 也应为空）。
 * @param[in]  tp     刀路（只读）。
 * @param[in]  opts   后处理选项（`opts->structSize` 必须为 `sizeof(XnPostOpts)`）。
 * @param[in]  arena  Arena（NC 文本在其中分配）。
 * @param[out] res    接收结果（`res->structSize` 必须为 `sizeof(XnPostResult)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或本批新增覆盖的浮点
 *         字段为 NaN / ±Inf**（`preRotDeg` 与 `wcsShift[3]`）——**形态非法**。
 * @retval XN_POST_DIALECT_UNKNOWN 控制器方言**未登记**（方言 id 落在值域外，
 *         或该方言的表不完整）——**不含**"方言不支持所需五轴能力"（那走
 *         `XN_POST_UNREPRESENTABLE`，见下一条）。
 * @retval XN_POST_UNREPRESENTABLE 控制器无法表达某段运动（详见 `res->fault`）。
 *         **"方言不支持所需五轴能力"亦走此码**（此时 `res->fault = XN_POST_DIALECT`）。
 * @retval XN_POST_MACRO_ERROR 用户宏运行期错误（详见 `res->fault`）。
 * @warning **不过滤超限运动**：`XN_POST_UNREPRESENTABLE` 是**报告**而非修正。
 *          自动裁剪会让程序与刀路不一致，而程序不一致的过切责任在软件侧。
 *          本引擎把裁量权交给人——这是与"自动修正"路线的显式分歧（见 ADR 决议）。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：`preRotDeg` 进
 *       `cos` / `sin`，非有限 ⇒ **每个坐标分量都变 NaN** ⇒ NC 程序里出现
 *       `nan` 坐标 ⇒ 机床执行垃圾程序。校验置于**任何落笔之前** ⇒ 失败时
 *       `*res` 逐字节未改写。
 * @note **机床句柄的权威性（D-12 裁定，2026-10-13）**：`mach` 形参与
 *       `opts->machine` 语义重复。**裁定：`opts->machine` 为准**——
 *       它与方言、WCS、工位等其余后处理参数同源，自洽性由调用方一次配齐。
 *       `mach` 形参保留为**便捷入口**（不想填 opts 时的简写），但：
 *       ① `opts->machine == 0` 时以 `mach` 为准；
 *       ② 两者**都非 0 且不相等** ⇒ 返回 `XN_BAD_PARAM`（静默取其一会掩盖
 *          "机床配错了"这种真实错误）。
 */
XnStatus XnPost_Run(XnHandle mach, const XnToolpath* tp, const XnPostOpts* opts,
                    XnArena* arena, XnPostResult* res);

/**
 * @brief 把刀路翻译为目标控制器的 NC 代码，**并同时取回逐块元数据**。[STABLE]
 *
 * **与 `XnPost_Run` 的关系**：本入口是 `XnPost_Run` 的**摘要伴随版**——**同一份
 * 产出**（同一刀路 + 同一方言 + 同一选项 ⇒ **逐字节相同的 NC**），**外加**该程序
 * 的**逐块元数据**（事件 / 标志 / 输出字数）。既有入口 `XnPost_Run` **一个字节未改**
 * （零布局变化、零破坏）。
 *
 * @param[in]  mach 机床句柄（可空 = 不做 IK 与限位；此时 `opts.machine` 也应为空）。
 * @param[in]  tp   刀路（只读）。
 * @param[in]  opts 后处理选项（`opts->structSize` 必须为 `sizeof(XnPostOpts)`）。
 * @param[in]  arena Arena（NC 文本在其中分配）。
 * @param[out] res   接收结果（`res->structSize` 必须为 `sizeof(XnPostResult)`）。
 * @param[out] out   摘要数组（**调用方预分配**；`cap` 个 `XnNcBlockInfo`；**完整
 *                    定义见 `XN/Post/NcWriter.h`**；可空 = 只取需求数）。
 * @param[in]  cap   `out` 的元素个数（>= 0；0 = 只要需求数）。
 * @param[out] nOut  接收摘要条数（容量不足时接收**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或 `nOut` 为 NULL**、
 *         `cap < 0`、`out` 为 NULL 而 `cap > 0`。
 * @retval XN_POST_DIALECT_UNKNOWN 控制器方言**未登记**（方言 id 落在值域外，
 *         或该方言的表不完整）——**不含**"方言不支持所需五轴能力"（那走
 *         `XN_POST_UNREPRESENTABLE`，见下一条）。
 * @retval XN_POST_UNREPRESENTABLE 控制器无法表达某段运动（详见 `res->fault`）。
 *         **"方言不支持所需五轴能力"亦走此码**（此时 `res->fault = XN_POST_DIALECT`）。
 * @retval XN_POST_MACRO_ERROR 用户宏运行期错误（详见 `res->fault`）。
 * @retval XN_OVERFLOW `cap` 不足 ⇒ `*nOut` 写出**需求数**（两段式失败契约），
 *         摘要数组**逐字节未改写**（**不截断**）。
 * @note **只读出，不改产出**：本入口**不改写**任何块的 `event` / `flags`，也**不影响**
 *       NC 文本（有/无取摘要 ⇒ 文本**逐字节相同**）。
 * @note **摘要口径与写出器层同源**：门面 → `XnEmitter_BlockInfo` →
 *       `XnNcWriter_BlockInfo` ⇒ **不另写一套摘要逻辑**。
 * @note **容量不足 ⇒ 整入口失败**：摘要的提取置于 `*res` 的**提交之前** ⇒ 容量不足
 *       ⇒ `XN_OVERFLOW` + **需求数**，而 `*res` **逐字节未改写**（失败路径不改写
 *       调用方出参；两段式失败契约只允许写需求数这一个出参）。
 * @note **确定性（P6）**：块按序号升序输出；同一输入两次 ⇒ 摘要数组**逐字节相同**。
 */
XnStatus XnPost_RunWithBlockInfo(XnHandle mach, const XnToolpath* tp, const XnPostOpts* opts,
                                 XnArena* arena, XnPostResult* res,
                                 struct XnNcBlockInfo* out, int32_t cap, int32_t* nOut);

/**
 * @brief 注册自定义控制器方言。[STABLE]
 * @param[in] name  方言名（ASCII，<= 32 字符；全局唯一）。
 * @param[in] table 方言表（生命周期须覆盖本引擎进程的运行期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_OVERFLOW 同名方言已注册。
 * @note 方言表是**纯数据**（码映射/格式串/能力位），不含回调。含回调的扩展
 *       走 Lua 宏——保持 C ABI 无函数指针跨模块调用，便于静态分析与审计。
 */
XnStatus XnPost_RegisterDialect(const char* name, const void* table);

/**
 * @brief 加载用户宏脚本（Lua）。[STABLE]
 * @param[in] path  脚本路径。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_POST_DIALECT_UNKNOWN 引擎未链接 Lua（**优雅降级**，非致命）。
 * @retval XN_POST_MACRO_ERROR 脚本编译或语法错误。
 * @note 未链接 Lua 时返回 `XN_POST_DIALECT_UNKNOWN` 而非崩溃：宏是增强能力，
 *       不应是硬依赖（ADR-7 的直接体现）。
 */
XnStatus XnPost_LoadMacro(const char* path);

/**
 * @brief 产出「伴随逐档 WCS 对账表」——**只读**、**零行为变更**。[STABLE]
 *
 * **这是什么**：把 **XN 实际写出去的** G54…G59 档位字面量、**该刀位属第几工位**、
 * **XN 自己知道的偏置**逐档列出来 ⇒ 宿主与**控制器侧配置**逐档核对 ⇒ 把
 * 「宿主配错」从**不可见**变成**可对账**。
 *
 * **为什么需要它**（**结构性根因，不是猜测**）：`XnPostOpts.wcsShift[3]`（程序级）
 * 与 `XnMachine.wcs.shift[3]`（机器级）**都是单值**，而门面把**同一个**
 * `wcsShift` **无条件加到每一条 Move 上**（**不按工位分流**）⇒ ⇒ **多工位下不
 * 存在「每档应有的偏置」这个量** ⇒ ⇒ 正确性要求「控制器该档偏置 = −S」对
 * **所有**档同时成立 ⇒ ⇒ 真正的多装夹场景（各装夹偏置不同）下**至多一个工位能
 * 对上** ⇒ ⇒ **宿主配错在 XN 侧不可见** ⇒ 本入口把 XN 侧的事实**摊开**给宿主。
 *
 * @param[in]  mach 机床句柄（可空 = 不做 IK 与限位；此时 `opts->machine` 也应为空）。
 * @param[in]  tp   刀路（只读）。
 * @param[in]  opts 后处理选项（`opts->structSize` 必须为 `sizeof(XnPostOpts)`）。
 * @param[out] out  对账表（**调用方预分配**；`cap` 个 `XnPostWcsRow`；可空 = 只取
 *                   需求数）。
 * @param[in]  cap  `out` 的元素个数（>= 0；0 = 只要需求数）。
 * @param[out] nOut 接收行数（容量不足时接收**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或**多工位下
 *         `opts->wcsIndex` **未解析为 slot 0**（`<= 0` 或解析到 slot >= 1）⇒
 *         **不裁剪、不投影、不静默忽略用户的声明**（**绝不自动修正运动**）；
 *         **或**门面侧与机床侧的工件坐标系偏置**同时非零**（「二选一」守卫）。
 * @retval XN_POST_DIALECT_UNKNOWN 方言不可表达该档位（缺能力位 / 缺字面量 /
 *         工位数超出 G54 族档数）。
 * @retval XN_OVERFLOW `cap` 不足 ⇒ `*nOut` 写出**需求数**，对账表数组
 *         **逐字节未改写**（**不截断**）。
 * @note **零行为变更**：本入口**不产出 NC 文本**、不改坐标、不写偏置、不发
 *       `G10` 类命令 ⇒ 既有产出**逐字节不变**。
 * @note **只产出「XN 侧事实」**：**不接受**宿主给的 per-slot 期望偏置、**不做**
 *       「一致／不一致」判定 ⇒ `C_k` **恒不可知** ⇒ 判定值域里**没有**任何一项
 *       能被读成「已校验通过」（见 `XnPostWcsVerdict` 的说明）。
 * @note **字面量与 NC 逐字一致**：本入口与写出路径**共用**同一份收窄代码 ⇒
 *       对账表里的字面量就是 NC 里写出的那一个（**构造性保证**，非「约定一致」）。
 * @note **失败路径不改写调用方出参**：除 `XN_OVERFLOW`（写需求数）外，任何失败
 *       都**不改写** `out` 与 `*nOut` ⇒ 调用方**看得见哨兵未被改写**。
 * @note **确定性（P6）**：行按**档位序号升序**输出；同一输入两次 ⇒ 对账表
 *       **逐字节相同**。
 */
XnStatus XnPost_WcsReconcile(XnHandle mach, const XnToolpath* tp, const XnPostOpts* opts,
                              XnPostWcsRow* out, int32_t cap, int32_t* nOut);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_POST_POST_H */