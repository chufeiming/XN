/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Macro.cpp
 *  模块:   post（L10 后处理） / macro（用户宏与 Lua 绑定）
 *  职责:   事件回调式用户宏、沙箱能力边界与 Lua 缺席时的优雅降级
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **宏是"逻辑扩展"的唯一入口**（`Macro.h`）：方言表是纯数据（无函数指针），
 *      而"用户要一段特殊逻辑"（自定义循环、攻丝、测量、车间惯例的头尾）必须有
 *      地方落。本层用 Lua 承载它——MIT、~250 KB、语法稳定十年、**可沙箱**。
 *
 *      **核心零第三方依赖**（ADR-7）：**Lua 不进核心链接**。宏是**增强能力，不是
 *      硬依赖**——未接入脚本运行时时，`XnMacro_Load` 返回
 *      `XN_POST_DIALECT_UNKNOWN`（"本机没有这个能力"），而**不是**崩溃，也**不是**
 *      与"脚本写错了"（`XN_POST_MACRO_ERROR`）混用的同一个码：两者的处置方式
 *      完全不同（前者可继续出程序，后者必须改脚本）。
 *
 *      **宏缺席时事件照常派发、块照常生成**：`XnMacro_Dispatch` 在未加载脚本时恒
 *      返回 `XN_OK`、**不产生文本、也不改写 `ctx`**。这是**冻结头明定的降级行为**，
 *      **不是临时桩**。
 *
 *      **沙箱能力边界是契约，不是建议**（11 篇 §7）：文件、网络、反射三项**恒不
 *      授予**，且在能力枚举里**显式列出**，使"沙箱到底挡住了什么"可被审计。本层
 *      把这条边界落实在**能力位层面**（比"运行时禁库"更强：请求即加载失败），
 *      故它**恒不依赖运行时是否在场**。
 *
 *      **宏不改写运动**（20 篇 §4.3）：宏可追加文本（车间惯例的头尾、注释、额外
 *      的安全行），但**不可**改写坐标、进给、刀轴——宏改出来的运动与刀路不一致，
 *      其过切责任同样落在软件侧。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **脚本运行时（Lua 绑定）未接入核心**：本层实现的是**降级路径**与其全部
 *         契约（能力边界、处理器名契约、派发空操作、生命周期）。即便构建时链接
 *         了 Lua，本层也**不使用**它——Lua 绑定必须是**可选组件**（不进核心链接），
 *         否则违反 ADR-7。故 `XnMacro_Available` 恒 0、`XnMacro_Load` 恒
 *         `XN_POST_DIALECT_UNKNOWN`。登记待裁（由可选组件提供运行时后，本层改为
 *         按可用性分派）。
 *      ② **追加文本的存储归属未定**：`XnMacroCtx.text` 是**借用视图**，而契约里
 *         **没有文本缓冲的所有者**（宏拿不到引擎内存，也不该持有引擎内存）。本层
 *         在无运行时时恒不写该字段；接入运行时后须约定所有者（候选：宿主提供的
 *         追加缓冲区）。登记待裁。
 *      ③ **沙箱边界的落点**：本层把"禁文件/网络/反射"落在**能力位**上（请求即
 *         加载失败），而非"运行时禁 os/io 库"——前者**更强**（编译期即拒绝）且
 *         **与运行时是否在场无关**。此为**裁决**（非缺口）：两条路径都满足
 *         "沙箱边界是契约"，且能力位路径可被门禁逐条核对。
 *      ④ **十二个事件与处理器名一一对应**是本层的**稳定契约**：脚本作者按名字
 *         挂接、引擎按名字调用，二者不靠"注册顺序"这类隐式约定。本层以静态
 *         常量表实现并**按事件索引**取 ⇒ 确定性（P6）不受注册先后影响。
 *      ⑤ **"填默认值"入口不校验入参 `structSize`**（**裁决**）：冻结头的 `@retval`
 *         对 `XnMacro_DefaultOpts` 只列了"空指针"一种失败，而 `@param` 的
 *         "`structSize` 须为 `sizeof(...)`"是**调用方的前置约定**。本层据此**写入**
 *         正确的 `structSize`（出参自描述），**不**因入参不匹配而失败。
 *         （`XnMacro_Load` 的 @retval **明列**了"`opts->structSize` 不符"⇒ 该入口
 *         **仍严格校验**。）
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、motion/toolpath、post/post、post/macro
 *  导出:   XnMacro_Create、XnMacro_DefaultOpts、XnMacro_Load、XnMacro_Unload、
 *          XnMacro_Available、XnMacro_Caps、XnMacro_HandlerName、XnMacro_Dispatch
 *  不变量: 宏管理器持有的一切能力位**不含** `XN_MACRO_CAP_FILE` /
 *          `XN_MACRO_CAP_NETWORK` / `XN_MACRO_CAP_REFLECT`；未加载脚本时
 *          `XnMacro_Dispatch` 恒返回 `XN_OK` 且不产生文本
 *  线程:   ctx-confined（宏管理器实例由调用方独占；脚本执行不跨线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W26 实现组：能力沙箱 + 处理器名契约 + 优雅降级）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"
#include "XN/Post/Macro.h"

#include <string.h>

namespace {

// ── 沙箱常量 ──────────────────────────────────────────────────────────────
/// **恒不授予**的三项能力（文件 / 网络 / 反射）。
constexpr uint32_t kForbiddenCaps = static_cast<uint32_t>(XN_MACRO_CAP_FILE) |
                                   static_cast<uint32_t>(XN_MACRO_CAP_NETWORK) |
                                   static_cast<uint32_t>(XN_MACRO_CAP_REFLECT);

/// 缺省上限（与 `Macro.h` 的 @note 一致）。
constexpr int32_t kDefaultMaxScriptBytes  = 1048576;  ///< 1 MiB
constexpr int32_t kDefaultMaxInstructions = 1000000;   ///< 100 万条
constexpr int32_t kDefaultMaxCallDepth    = 8;         ///< 8 层

} // namespace

/// 宏管理器本体（不透明类型 `XnMacro` 的私有布局；公共头只前置声明）。
struct XnMacro {
    XnArena* arena;      ///< 所属 Arena
    uint32_t caps;       ///< 实际持有的能力位（**恒不含**被禁能力）
    int32_t  loaded;     ///< 是否已加载脚本（核心构建无运行时 ⇒ 恒 0）
    int32_t  reserved0;  ///< ABI 保留位（必须置 0）
};

extern "C" XnStatus XnMacro_Create(XnArena* arena, XnMacro** out) {
    if ((arena == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    XnMacro* m = nullptr;
    XnStatus st = XN_ARENA_NEW(arena, XnMacro, 1, &m);
    if (!XN_SUCCEEDED(st)) {
        return st;           // XN_OOM：Arena 配额不足（不写 *out）
    }
    m->arena = arena;
    m->caps = 0;
    m->loaded = 0;
    m->reserved0 = 0;
    *out = m;
    return XN_OK;
}

extern "C" XnStatus XnMacro_DefaultOpts(XnMacroOpts* opts) {
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnMacroOpts));
    opts->grantedCaps = static_cast<uint32_t>(XN_MACRO_CAP_READ_PARAM) |
                        static_cast<uint32_t>(XN_MACRO_CAP_WRITE_TEXT) |
                        static_cast<uint32_t>(XN_MACRO_CAP_QUERY_IR);
    opts->maxScriptBytes = kDefaultMaxScriptBytes;
    opts->maxInstructions = kDefaultMaxInstructions;
    opts->maxCallDepth = kDefaultMaxCallDepth;
    opts->reserved0 = 0;
    opts->reserved1 = 0;
    opts->reserved2 = 0;
    opts->reserved3 = 0;
    opts->reserved4 = 0;
    return XN_OK;
}

extern "C" XnStatus XnMacro_Load(XnMacro* m, const char* path,
                                  const XnMacroOpts* opts) {
    if ((m == nullptr) || (path == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (path[0] == '\0') {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnMacroOpts))) {
            return XN_BAD_PARAM;
        }
        // **沙箱边界是强制的**：请求被禁能力 ⇒ 加载即失败（不是"建议不要用"）
        if ((opts->grantedCaps & kForbiddenCaps) != 0u) {
            return XN_BAD_PARAM;
        }
    }
    // **核心零第三方依赖**（ADR-7）：核心构建**不接入脚本运行时** ⇒ 恒"本机没有
    // 这个能力"。这是冻结头明定的**优雅降级**（非致命），与"脚本写错了"
    // （`XN_POST_MACRO_ERROR`）用**不同的码**，处置方式完全不同。
    m->caps = 0;
    m->loaded = 0;
    return XN_POST_DIALECT_UNKNOWN;
}

extern "C" XnStatus XnMacro_Unload(XnMacro* m) {
    if (m == nullptr) {
        return XN_BAD_PARAM;
    }
    m->caps = 0;        // 幂等：未加载脚本时亦返回 XN_OK
    m->loaded = 0;
    return XN_OK;
}

extern "C" XnStatus XnMacro_Available(int32_t* out) {
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    // 核心构建不接入脚本运行时（ADR-7）⇒ 宏能力不可用。
    // 本入口**永不失败**（除参数非法）：未接入运行时是部署形态，不是错误。
    *out = 0;
    return XN_OK;
}

extern "C" XnStatus XnMacro_Caps(const XnMacro* m, uint32_t* out) {
    if ((m == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    // 沙箱边界对**查询者**同样成立：被禁能力恒不外泄
    *out = m->caps & ~kForbiddenCaps;
    return XN_OK;
}

extern "C" XnStatus XnMacro_HandlerName(XnPostEvent ev, const char** name) {
    if (name == nullptr) {
        return XN_BAD_PARAM;
    }
    const char* h = nullptr;
    switch (ev) {
        case XN_EV_PROGRAM_BEGIN: h = "on_program_begin"; break;
        case XN_EV_PROGRAM_END:   h = "on_program_end";   break;
        case XN_EV_TOOL_CHANGE:   h = "on_tool_change";   break;
        case XN_EV_CUT_BEGIN:     h = "on_cut_begin";     break;
        case XN_EV_CUT_END:       h = "on_cut_end";       break;
        case XN_EV_ARC:           h = "on_arc";           break;
        case XN_EV_LEAD:          h = "on_lead";          break;
        case XN_EV_CYCLE:         h = "on_cycle";         break;
        case XN_EV_DWELL:         h = "on_dwell";         break;
        case XN_EV_SUB_BEGIN:     h = "on_sub_begin";     break;
        case XN_EV_SUB_END:       h = "on_sub_end";       break;
        case XN_EV_COMMENT:       h = "on_comment";       break;
        default:                  return XN_BAD_PARAM;   // 未登记的事件
    }
    if (h == nullptr) {
        return XN_BAD_PARAM;   // 契约：处理器名恒非 NULL
    }
    *name = h;                 // 借用视图：指向静态常量
    return XN_OK;
}

extern "C" XnStatus XnMacro_Dispatch(XnMacro* m, XnPostEvent ev, XnMacroCtx* ctx) {
    if ((m == nullptr) || (ctx == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnMacroCtx))) {
        return XN_BAD_PARAM;
    }
    if (m->loaded == 0) {
        // 未加载脚本：宏是**可选增强** ⇒ 事件照常派发、不产生文本、**不改写 ctx**
        return XN_OK;
    }
    // 已加载脚本：处理器名是本层的**稳定契约**（脚本按名字挂接，引擎按名字调用）
    const char* handler = nullptr;
    XnStatus st = XnMacro_HandlerName(ev, &handler);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (handler == nullptr) {
        return XN_BAD_PARAM;
    }
    // 核心构建**无脚本运行时**（Lua 不进核心链接，ADR-7）⇒ 无文本可追加；
    // `ctx` 的出参保持调用方写入的值（宏不改写运动）。
    return XN_OK;
}
