/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Macro.h
 *  模块:   post（L10 后处理） / macro（用户宏与 Lua 绑定）
 *  职责:   事件回调式用户宏、沙箱能力边界与 Lua 缺席时的优雅降级
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **宏是"逻辑扩展"的唯一入口**：方言表是纯数据（无函数指针，见 `Dialect.h`），
 *      而"用户要一段特殊逻辑"（自定义循环、攻丝、测量、车间惯例的头尾）必须有地方
 *      落。本层用 Lua 承载它——MIT、~250 KB、语法稳定十年、**可沙箱**。
 *
 *      **为什么不是 TCL / 私有语言**（11 篇 §7）：NX 的 TCL 与 Mastercam 的 MPL
 *      都是**宿主语言**——用户被迫学一门为某个产品定制的语言，且随版本演化。Lua
 *      的语法十年不变，且禁掉 `os`/`io` 后就没有文件与网络能力。
 *
 *      **沙箱能力边界是契约，不是建议**（11 篇 §7）：文件、网络、反射三项**恒不
 *      授予**，且这三项在能力枚举里**显式列出**（`XN_MACRO_CAP_FILE` 等），使
 *      "沙箱到底挡住了什么"可被审计，而不是"实现里记得别开"。反射/元编程一并禁
 *      止，因为它是逃逸沙箱的常用跳板。
 *
 *      **宏是增强能力，不是硬依赖**（ADR-7）：未链接 Lua 时 `XnMacro_Load` 返回
 *      `XN_POST_DIALECT_UNKNOWN`（与门面 `XnPost_LoadMacro` 一致），**不是崩溃**。
 *      同一路径上"宏出错"则返回 `XN_POST_MACRO_ERROR`——两者必须可区分：前者是
 *      "本机没有这个能力"，后者是"脚本写错了"，处置方式完全不同。
 *
 *      **不自动修正运动**（20 篇 §4.3）：宏**不能**改写运动参数。宏可追加文本
 *      （车间惯例的头尾、注释、额外的安全行），但**不可**改写坐标、进给、刀轴——
 *      宏改出来的运动与刀路不一致，其过切责任同样落在软件侧。能力位
 *      `XN_MACRO_CAP_WRITE_TEXT` 只授予"追加文本"，不授予"改写运动"。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、motion/toolpath、post/post
 *  导出:   XnMacroCap、XnMacroOpts、XnMacroCtx、XnMacro、XnMacro_Create、
 *          XnMacro_DefaultOpts、XnMacro_Load、XnMacro_Unload、XnMacro_Available,
 *          XnMacro_Caps、XnMacro_HandlerName、XnMacro_Dispatch
 *  不变量: 宏管理器持有的一切能力位**不含** `XN_MACRO_CAP_FILE` /
 *          `XN_MACRO_CAP_NETWORK` / `XN_MACRO_CAP_REFLECT`；未加载脚本时
 *          `XnMacro_Dispatch` 恒返回 `XN_OK` 且不产生文本
 *  线程:   ctx-confined（宏管理器实例由调用方独占；脚本执行不跨线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev3  **W144 查实 / D-176：补 `XnMacro_HandlerName` 的入参值域约束**
 *                    （**纯注释、零布局变化、零 ABI**）：查实 `XnPostEvent` 是**无固定
 *                    底层类型**的枚举 ⇒ 按 C++ [dcl.enum]/8，其值域 = 「**最小宽度 M** 的
 *                    整数类型所能表示的值」⇒ 枚举值 0..12 ⇒ M = 4 ⇒ **值域 = [0,15]**
 *                    ⇒ **13 是合法值** ⇒ 原待裁项「越界值按值传是 UB」的**前提被证伪**
 *                    ⇒ 只登记**真 UB 的那部分**：**< 0 或 >= 16 不得按值传入**（值域外的
 *                    枚举取值 ⇒ 读取即 UB，且 UB 发生在**进入函数体之前** ⇒ 实现侧
 *                    `memcpy` 按位取值**规避不了**）。**不新增符号**（今天零调用方制造
 *                    域外值 ⇒ 不为假想需求付 ABI 抖动）⇒ **无需重拍 ABI 基线**。
 *                    **函数签名、枚举、取值一个未改**。
 *      2026-10-21  rev2  **注释订正**（零 ABI、零行为变化）：`XnMacro_HandlerName` 的
 *                    @note 原写"**十二个**事件与脚本侧函数名一一对应"——W113' 追加
 *                    `XN_EV_STATION = 12` 后公共头已是**十三个** ⇒ 订正为"十三个"
 *                    并补上 `on_station` ⇒ **头与实现重新一致**（W124 落地了该名字）。
 *      2026-10-19  rev1  初版（L10 后处理契约冻结：门面 `Post.h` 的内部拆分之一）
 *============================================================================*/
#ifndef XN_POST_MACRO_H
#define XN_POST_MACRO_H

#include <stdint.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 用户宏的能力位（位掩码；可按位或）[STABLE]
typedef enum XnMacroCap {
    XN_MACRO_CAP_NONE         = 0,      ///< 哨兵：无任何能力
    XN_MACRO_CAP_READ_PARAM   = 1 << 0, ///< 只读机床与工艺参数
    XN_MACRO_CAP_WRITE_TEXT   = 1 << 1, ///< 向 NC 文本**追加**内容（不改写运动）
    XN_MACRO_CAP_QUERY_IR     = 1 << 2, ///< 只读查询当前 IR 与模态状态
    XN_MACRO_CAP_CUSTOM_CYCLE = 1 << 3, ///< 自定义固定循环
    XN_MACRO_CAP_FILE         = 1 << 4, ///< **禁用**：文件系统访问（恒不授予）
    XN_MACRO_CAP_NETWORK      = 1 << 5, ///< **禁用**：网络访问（恒不授予）
    XN_MACRO_CAP_REFLECT      = 1 << 6  ///< **禁用**：反射与元编程（恒不授予）
} XnMacroCap;

/** 用户宏选项（版本化）[EVOLVING]
 *
 *  @note `grantedCaps` 里若出现被禁能力位，**加载即失败**（`XN_BAD_PARAM`）——
 *        沙箱边界是强制的，不是"建议不要用"。
 */
typedef struct XnMacroOpts {
    int32_t  structSize;      ///< 必须为 `sizeof(XnMacroOpts)`；版本化打头
    uint32_t grantedCaps;     ///< 授予的能力位（**禁能力恒不授予**）
    int32_t  maxScriptBytes;  ///< 脚本字节上限（<= 0 = 用默认 1 MiB）
    int32_t  maxInstructions; ///< 单次执行的指令数上限（<= 0 = 用默认 1000000）
    int32_t  maxCallDepth;    ///< 回调嵌套深度上限（<= 0 = 用默认 8）
    int32_t  reserved0;       ///< ABI 保留位（必须置 0）
    int32_t  reserved1;       ///< ABI 保留位（必须置 0）
    int32_t  reserved2;       ///< ABI 保留位（必须置 0）
    int32_t  reserved3;       ///< ABI 保留位（必须置 0）
    int32_t  reserved4;       ///< ABI 保留位（必须置 0；保证 8 字节对齐）
} XnMacroOpts;

/** 宏回调上下文 [EVOLVING]
 *
 *  @note 入参（事件、刀号、进给、转速…）**只读**；出参（追加文本、错误标记）
 *        由宏填写。本结构**不含任何可写回引擎的句柄**——宏拿不到引擎内存。
 */
typedef struct XnMacroCtx {
    int32_t     structSize; ///< 必须为 `sizeof(XnMacroCtx)`；版本化打头
    XnPostEvent event;      ///< 事件种类（`XnPostEvent`）
    int32_t     moveIndex;  ///< 触发该事件的 Move 序号（-1 = 无对应 Move）
    int32_t     tool;       ///< 刀号
    int32_t     reserved0;  ///< ABI 保留位（必须置 0）
    XnMoveKind  kind;       ///< 对应 Move 的类型（`XnMoveKind`）
    XnArcPlane  plane;      ///< 圆弧平面（圆弧事件有效）
    XnCompMode  comp;       ///< 补偿模式
    int32_t     error;      ///< 非 0 = 本次回调失败（宏填写）
    int32_t     textLen;    ///< `text` 的字符数（不含结尾 NUL）
    const char* text;       ///< 宏产生的追加文本（**借用视图**；可空）
    double      feed;       ///< 进给（mm/min）
    double      rpm;        ///< 转速（rpm）
} XnMacroCtx;

/// 用户宏管理器（不透明；驻留于宿主提供的 Arena）[STABLE]
typedef struct XnMacro XnMacro;

/**
 * @brief 在 Arena 中创建空的宏管理器。[EVOLVING]
 * @param[in]  arena Arena（管理器本体在其中分配，无独立销毁入口）。
 * @param[out] out   接收宏管理器指针。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `arena` 或 `out` 为 NULL。
 * @retval XN_OOM Arena 配额不足。
 * @note 空管理器**不持有脚本**：`XnMacro_Dispatch` 在未加载时恒返回 `XN_OK`
 *       且不产生文本（宏是可选增强，不是必需依赖）。
 */
XnStatus XnMacro_Create(XnArena* arena, XnMacro** out);

/**
 * @brief 填入宏选项的默认值。[EVOLVING]
 * @param[out] opts 接收默认选项（`opts->structSize` 须为 `sizeof(XnMacroOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认值：`grantedCaps = XN_MACRO_CAP_READ_PARAM | XN_MACRO_CAP_WRITE_TEXT |
 *       XN_MACRO_CAP_QUERY_IR`（**不含**文件/网络/反射），其余上限取默认值。
 */
XnStatus XnMacro_DefaultOpts(XnMacroOpts* opts);

/**
 * @brief 加载用户宏脚本（Lua）。[EVOLVING]
 * @param[in,out] m    宏管理器。
 * @param[in]     path 脚本路径。
 * @param[in]     opts 宏选项（可空 = 取默认）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `m`/`path` 为空、`opts->structSize` 不符，或请求了被禁能力。
 * @retval XN_POST_DIALECT_UNKNOWN **引擎未链接 Lua**（优雅降级，非致命）。
 * @retval XN_POST_MACRO_ERROR 脚本编译或语法错误。
 * @note **"未链接 Lua"与"脚本写错"必须可区分**：前者是本机能力缺失（可继续出
 *       程序，只是不带宏），后者是用户的脚本有问题（必须改脚本）。故二者用不同
 *       的失败码（与门面 `XnPost_LoadMacro` 的约定一致）。
 * @note 脚本**只读**执行：沙箱内无文件、网络与反射能力（见 `XnMacroCap`）。
 */
XnStatus XnMacro_Load(XnMacro* m, const char* path, const XnMacroOpts* opts);

/**
 * @brief 卸载脚本（释放脚本与其状态）。[EVOLVING]
 * @param[in,out] m 宏管理器。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `m` 为 NULL。
 * @note 卸载是幂等的：未加载脚本时亦返回 `XN_OK`。
 */
XnStatus XnMacro_Unload(XnMacro* m);

/**
 * @brief 查询本引擎是否链接了 Lua。[EVOLVING]
 * @param[out] out 接收结果（非 0 = 已链接 Lua，宏能力可用）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL。
 * @note 本入口**永不失败**（除参数非法）：未链接 Lua 是部署形态，不是错误。
 */
XnStatus XnMacro_Available(int32_t* out);

/**
 * @brief 查询宏管理器实际持有的能力位。[EVOLVING]
 * @param[in]  m   宏管理器。
 * @param[out] out 接收能力位（`XnMacroCap` 的按位或；未加载脚本时为 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `m`/`out` 为 NULL。
 * @note 返回值**恒不含** `XN_MACRO_CAP_FILE` / `XN_MACRO_CAP_NETWORK` /
 *       `XN_MACRO_CAP_REFLECT`——沙箱边界对查询者同样成立。
 */
XnStatus XnMacro_Caps(const XnMacro* m, uint32_t* out);

/**
 * @brief 取某事件在脚本侧的处理器名。[EVOLVING]
 * @param[in]  ev   事件种类（`XnPostEvent`）。
 * @param[out] name 接收处理器名（**借用视图**：指向静态常量，恒非 NULL）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `name` 为 NULL。
 * @note **十三个**事件与脚本侧函数名一一对应（`on_program_begin` … `on_comment` ·
 *       `on_station`），命名规则为 `on_` + 事件名的**小写下划线形式**。
 *       （**2026-10-21 订正**：原文写"十二个"——W113' 追加 `XN_EV_STATION = 12` 后
 *       已是**十三个**；W124 补上了 `on_station` ⇒ 头与实现**重新一致**。）
 * @note 事件与处理器的对应关系是**本层的稳定契约**：脚本作者按名字挂接，
 *       引擎按名字调用，二者不靠"注册顺序"这类隐式约定。
 * @note **入参值域（本入口的硬约束，W144 实测）**：`XnPostEvent` 是**无固定底层类型**的
 *       枚举 ⇒ 按 C++ [dcl.enum]/8，其值域 = 「**最小宽度 M** 的整数类型所能表示的值」，
 *       而 `XnPostEvent` 的枚举值是 0..12 ⇒ M = 4 ⇒ **值域 = [0, 15]**（clang 21.1.8 的
 *       `-fsanitize=undefined` 值域扫描实测一致：0..15 接受；16 / 255 / 256 / 0x7FFFFFFF /
 *       0x80000000 / -1 判越界）。
 *       ⇒ **合法输入**：0..12 ⇒ `XN_OK`；**13..15 合法但未登记** ⇒ `XN_BAD_PARAM`
 *       （既有行为即如此）。
 *       ⇒ ⛔ **< 0 或 >= 16 的值不得按值传入**：那是**值域外**的枚举取值 ⇒ 读取它本身
 *       就是**未定义行为**，且 UB 发生在**进入函数体之前**（调用点的读）⇒ 实现侧用
 *       `memcpy` 按位取值**规避不了**（它只防住了函数体内部的读）。
 */
XnStatus XnMacro_HandlerName(XnPostEvent ev, const char** name);

/**
 * @brief 触发一次事件回调（把事件交给脚本处理）。[EVOLVING]
 * @param[in,out] m   宏管理器。
 * @param[in]     ev  事件种类（`XnPostEvent`）。
 * @param[in,out] ctx 回调上下文（入参只读；出参由宏填写）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `m`/`ctx` 为 NULL 或 `ctx->structSize` 不符。
 * @retval XN_POST_MACRO_ERROR 脚本在本次回调中**运行期出错**（`ctx->error` 置位，
 *         `ctx->text` 给出错误描述）。
 * @note 未加载脚本时**恒返回 `XN_OK`** 且不修改 `ctx`（宏是可选增强）。
 * @note 脚本追加的文本**只能追加**，不能改写运动：宏可产出一段 NC 文本，
 *       但坐标、进给、刀轴的最终值由状态机与方言表决定。
 */
XnStatus XnMacro_Dispatch(XnMacro* m, XnPostEvent ev, XnMacroCtx* ctx);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_POST_MACRO_H */
