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
 *      ④ **十三个事件与处理器名一一对应**是本层的**稳定契约**：脚本作者按名字
 *         挂接、引擎按名字调用，二者不靠"注册顺序"这类隐式约定。本层以静态
 *         常量表实现并**按事件索引**取 ⇒ 确定性（P6）不受注册先后影响。
 *         **第 13 个（`XN_EV_STATION`）由 W124 追加**（见下方"变更"rev4）⇒ 既有
 *         12 个的名字**逐字节不变**（实测对照表见交付报告）。
 *      ⑤ **"填默认值"入口不校验入参 `structSize`**（**裁决**）：冻结头的 `@retval`
 *         对 `XnMacro_DefaultOpts` 只列了"空指针"一种失败，而 `@param` 的
 *         "`structSize` 须为 `sizeof(...)`"是**调用方的前置约定**。本层据此**写入**
 *         正确的 `structSize`（出参自描述），**不**因入参不匹配而失败。
 *         （`XnMacro_Load` 的 @retval **明列**了"`opts->structSize` 不符"⇒ 该入口
 *         **仍严格校验**。）
 *      ⑥ **三项资源上限的执行期可达性（rev2 登记）**：指令数与调用深度的守门
 *         点**已实装**并接在派发路径上（族内记账入口 XnMacro_SandboxEnter /
 *         XnMacro_SandboxTick / XnMacro_SandboxLeave），但**核心构建无脚本运行时**
 *         （ADR-7）⇒ 派发路径恒走"未加载脚本"的降级分支 ⇒ 守门点在本构建中
 *         **不可由公共 API 到达**。运行时绑定接入后**必须**逐条调用那三个记账
 *         入口。登记待裁（运行时接入即自动生效；在此之前，执行期两项上限只有
 *         "可测的守门点"而无"可到达的守门点"——**如实登记，不假称已拦下**）。
 *
 *      **三项资源上限是 ADR-7 沙箱唯一的"量"的边界**（rev2 实装）：能力位管的是
 *      "**能不能做**"（文件/网络/反射恒不授予），上限管的是"**能做多少**"——
 *      脚本可以无限递归、无限吃内存，若无上限则"沙箱"只挡了能力、没挡住资源。
 *      三者的落点各不相同：
 *        ① `maxScriptBytes`（脚本字节上限）⇒ **加载路径实测**：读脚本文件并
 *           **按块计数**（固定 4 KiB 探测缓冲，**落在局部 Arena 里**——不占宿主
 *           栈帧，**不整读**），**一旦超过上限立即停读并拒绝加载**
 *           （`XN_POST_MACRO_ERROR`）——不静默截断、不"尽力而为"。本层**只测量、
 *           不保留脚本内容**（内容的所有权属运行时，见缺口 ②）；文件不可读时
 *           **不按超限论处**（读不到就装不进沙箱，由既有降级路径处置）。
 *        ② `maxInstructions`（单次执行指令上限）⇒ **执行路径**的指令预算：一次
 *           执行（最外层派发）重置预算，嵌套派发与运行时上报的指令都从**同一
 *           预算**里扣；超预算 ⇒ **中止**（`XN_POST_MACRO_ERROR`），不截断执行。
 *        ③ `maxCallDepth`（回调嵌套深度上限）⇒ **防无限递归**：进入回调即深度
 *           +1，超上限 ⇒ **中止**（`XN_POST_MACRO_ERROR`）。
 *      **确定性（P6）**：限额的判定只依赖**计数与深度**这两个整数量，不依赖浮点、
 *      不依赖执行顺序 ⇒ 与调用次序无关地稳定。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、motion/toolpath、post/post、post/macro
 *  导出:   XnMacro_Create、XnMacro_DefaultOpts、XnMacro_Load、XnMacro_Unload、
 *          XnMacro_Available、XnMacro_Caps、XnMacro_HandlerName、XnMacro_Dispatch
 *          （族内记账入口 XnMacro_SandboxEnter、XnMacro_SandboxTick、
 *            XnMacro_SandboxLeave：运行时绑定与自测取证用，不进公共头）
 *  不变量: 宏管理器持有的一切能力位**不含** `XN_MACRO_CAP_FILE` /
 *          `XN_MACRO_CAP_NETWORK` / `XN_MACRO_CAP_REFLECT`；未加载脚本时
 *          `XnMacro_Dispatch` 恒返回 `XN_OK` 且不产生文本
 *  线程:   ctx-confined（宏管理器实例由调用方独占；脚本执行不跨线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev5  **栈帧收敛**（全仓 ≥4 KiB 栈帧治理）：`sMeasureScript`
 *                    的 4 KiB 探测缓冲从**栈**搬进**局部 Arena**（D-259 先例：
 *                    实现侧建、用完 `XnArena_Destroy`）⇒ 该函数栈帧 4160 B ⇒
 *                    百字节级。**fread 粒度不变**（仍 4096 B/次）⇒ 累计字节数与
 *                    超限判定点**逐位不变** ⇒ `*bytesOut`（失败时写进
 *                    `m->scriptBytes`，宿主可读）**逐位不变**；判据与错误码语义
 *                    未动（只多一条仅内存枯竭可达的 `XN_OOM`）。
 *      2026-10-21  rev4  W124：**补 `XN_EV_STATION` 的处理器名**——`on_station`。
 *                    公共头 `Post.h` 的 `XN_EV_STATION = 12`（W113' 冻结，既有 0..11
 *                    一个未动）已进契约，但本层的**查名表未登记**它 ⇒ 查名返回
 *                    `XN_BAD_PARAM` ⇒ 与 `Macro.h` 的"事件与处理器名**一一对应**"
 *                    （稳定契约）**分叉**（D-91）。名字按**既有规律**取（`Macro.h:186`：
 *                    `on_` + 事件名的**小写下划线形式**）⇒ `on_station`。
 *                    本波**只追加一个分支**：既有 12 个事件的分支、判据、返回文本、
 *                    错误码**一字不动**（D-102 ①）⇒ 既有名字**逐字节不变**。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（W26 实现组：能力沙箱 + 处理器名契约 + 优雅降级）
 *      2026-10-20  rev2  **三项资源上限实装**（D-50 派工）：`maxScriptBytes` 在
 *                      加载路径实测并拒绝超限脚本；`maxInstructions` 与
 *                      `maxCallDepth` 的守门点接进派发路径，并导出族内记账入口
 *                      供运行时绑定接入与自测取证（执行期可达性缺口如实登记）。
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"
#include "XN/Post/Macro.h"

#include <stdio.h>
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

/// 测量脚本字节数时的**固定读缓冲**（栈上；不分配动态内存）。
constexpr size_t kScriptProbeBufBytes = 4096;

/// 脚本字节数的计数上限（防溢出；1 TiB 远超任何脚本，而选项上限是 int32）。
constexpr int64_t kScriptBytesHardMax = 1099511627776;

} // namespace

/// 宏管理器本体（不透明类型 `XnMacro` 的私有布局；公共头只前置声明）。
struct XnMacro {
    XnArena* arena;      ///< 所属 Arena
    uint32_t caps;       ///< 实际持有的能力位（**恒不含**被禁能力）
    int32_t  loaded;     ///< 是否已加载脚本（核心构建无运行时 ⇒ 恒 0）
    int32_t  maxScriptBytes;  ///< 生效的脚本字节上限（> 0）
    int32_t  maxInstructions; ///< 生效的单次执行指令上限（> 0）
    int32_t  maxCallDepth;    ///< 生效的回调嵌套深度上限（> 0）
    int32_t  callDepth;       ///< 当前回调嵌套深度（0 = 不在回调内）
    int64_t  instrUsed;       ///< 当前执行已消耗的指令数
    int64_t  scriptBytes;     ///< 已测得的脚本字节数（0 = 未测得）
    int32_t  reserved0;       ///< ABI 保留位（必须置 0）
};

namespace {

// ── 沙箱：生效上限的解析（<= 0 = 取缺省；与 `Macro.h` 的 @note 一致）──────────
void sResolveLimits(const XnMacroOpts* opts, int32_t* maxBytes, int32_t* maxInstr,
                    int32_t* maxDepth)
{
    *maxBytes = ((opts != nullptr) && (opts->maxScriptBytes > 0))
                    ? opts->maxScriptBytes : kDefaultMaxScriptBytes;
    *maxInstr = ((opts != nullptr) && (opts->maxInstructions > 0))
                    ? opts->maxInstructions : kDefaultMaxInstructions;
    *maxDepth = ((opts != nullptr) && (opts->maxCallDepth > 0))
                    ? opts->maxCallDepth : kDefaultMaxCallDepth;
}

// ── 沙箱：脚本字节数**实测**（只测量，不保留内容）──────────────────────────
//
// 固定 4 KiB 探测缓冲 + **按块计数** ⇒ 不整读大文件、不分配动态内存。
// **一旦超过上限立即停读**（不把超大文件读完再判）。
//
// **rev5（栈帧收敛）**：探测缓冲**不再留在栈上**——4 KiB 的 `char[]` 让本函数
// （`XnMacro_Load` 的**公共 API 可达**路径）的栈帧达 **4160 B**：栈占用是**宿主
// 的事**（宿主可能在自己的 worker 线程里调用，线程栈可能只有 64 KB）⇒ ⇒
// 按 D-259 的先例，缓冲搬进**局部 Arena**（用完 `XnArena_Destroy`）⇒ 本帧降到
// 百字节级。
// ★ **fread 粒度不变**（仍是 4096 B/次）⇒ 累计字节数与超限判定点**逐位不变**
// ⇒ `*bytesOut`（失败时写进 `m->scriptBytes`，宿主可读）**逐位不变**。
// ⇒ **未改判据、未改错误码语义**：只多一条 `XN_OOM`（Arena 建不出来时；仅内存
// 枯竭可达）——如实登记，不静默降级。
//
// @return XN_OK = 已测得（`*bytesOut` = 字节数）；`XN_POST_MACRO_ERROR` = 超过上限；
//         `XN_BAD_PARAM` = 文件不可读（**不按超限论处**：读不到就装不进沙箱）；
//         `XN_OOM` = 局部 Arena 建不出来（内存枯竭）。
XnStatus sMeasureScript(const char* path, int32_t limit, int64_t* bytesOut)
{
    *bytesOut = 0;
    FILE* f = fopen(path, "rb");
    if (f == nullptr) {
        return XN_BAD_PARAM;
    }
    /* **局部 Arena**（D-259 先例）：承载 4 KiB 探测缓冲 ⇒ 栈帧不含该缓冲。*/
    XnArena* scratch = nullptr;
    XnStatus st = XnArena_Create(&scratch, nullptr);
    if (st != XN_OK) {
        fclose(f);
        return st;                                // XN_OOM（Arena 建不出来）
    }
    char* buf = nullptr;
    st = XN_ARENA_NEW(scratch, char, kScriptProbeBufBytes, &buf);
    if (st != XN_OK) {
        XnArena_Destroy(scratch);
        fclose(f);
        return st;                                // XN_OOM（配额/底层分配失败）
    }
    int64_t total = 0;
    st = XN_OK;
    for (;;) {
        const size_t n = fread(buf, 1, kScriptProbeBufBytes, f);
        if (n == 0) {
            break;                       // EOF 或读错误：按已测得的字节数处置
        }
        total += static_cast<int64_t>(n);
        if (total > static_cast<int64_t>(limit)) {
            st = XN_POST_MACRO_ERROR;    // 超限：立即停读（不静默截断）
            break;
        }
        if (total > kScriptBytesHardMax) {
            st = XN_POST_MACRO_ERROR;    // 计数封顶（不可能发生的极端情况）
            break;
        }
    }
    fclose(f);
    XnArena_Destroy(scratch);            // 局部 Arena：整体释放（用完即走）
    *bytesOut = total;
    return st;
}

} // namespace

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
    m->maxScriptBytes = kDefaultMaxScriptBytes;
    m->maxInstructions = kDefaultMaxInstructions;
    m->maxCallDepth = kDefaultMaxCallDepth;
    m->callDepth = 0;
    m->instrUsed = 0;
    m->scriptBytes = 0;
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
    // ── 资源上限：解析并落到管理器（<= 0 = 取缺省）────────────────────────
    int32_t maxBytes = 0;
    int32_t maxInstr = 0;
    int32_t maxDepth = 0;
    sResolveLimits(opts, &maxBytes, &maxInstr, &maxDepth);
    m->maxScriptBytes = maxBytes;
    m->maxInstructions = maxInstr;
    m->maxCallDepth = maxDepth;
    m->callDepth = 0;
    m->instrUsed = 0;
    // ── 脚本字节上限：**实测**并拒绝超限脚本 ─────────────────────────────
    //
    // 只测量、不保留内容（内容的所有权属运行时，见文件头缺口 ②）。
    // 超限 ⇒ **拒绝加载**（`XN_POST_MACRO_ERROR`）：不静默截断、不"尽力而为"。
    int64_t scriptBytes = 0;
    const XnStatus stSize = sMeasureScript(path, maxBytes, &scriptBytes);
    if (stSize == XN_POST_MACRO_ERROR) {
        m->scriptBytes = scriptBytes;
        return XN_POST_MACRO_ERROR;  // 脚本超出字节上限 ⇒ 拒绝
    }
    m->scriptBytes = (stSize == XN_OK) ? scriptBytes : 0;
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
    m->callDepth = 0;   // 沙箱记账复位：卸载后不留半截的执行上下文
    m->instrUsed = 0;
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

extern "C" XnStatus XnMacro_HandlerName(XnPostEvent ev, const char** name) {
    if (name == nullptr) {
        return XN_BAD_PARAM;
    }
    const char* h = nullptr;
    switch (sEnumRaw(ev)) {                          // **按位取值**（不读枚举值）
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
        case XN_EV_STATION:       h = "on_station";       break;
        default:                  return XN_BAD_PARAM;   // 未登记的事件
    }
    if (h == nullptr) {
        return XN_BAD_PARAM;   // 契约：处理器名恒非 NULL
    }
    *name = h;                 // 借用视图：指向静态常量
    return XN_OK;
}

// ── 沙箱记账入口（族内；运行时绑定与自测取证用；**不进公共头**）────────────
//
// **上报已执行的指令数**：超预算 ⇒ 中止，且**不**扣减（预算停在限额内 ⇒ 判定
// 只依赖计数，与执行顺序无关，P6 稳定）。
// @param[in,out] m     宏管理器。
// @param[in]     nInstr 本次上报的指令条数（>= 0）。
// @return XnStatus `XN_OK` = 记账成功；`XN_POST_MACRO_ERROR` = 超指令预算。
extern "C" XnStatus XnMacro_SandboxTick(XnMacro* m, int32_t nInstr) {
    if (m == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nInstr < 0) {
        return XN_BAD_PARAM;
    }
    const int64_t used = m->instrUsed + static_cast<int64_t>(nInstr);
    if (used > static_cast<int64_t>(m->maxInstructions)) {
        return XN_POST_MACRO_ERROR;   // 超指令预算 ⇒ 中止（不截断执行）
    }
    m->instrUsed = used;
    return XN_OK;
}

// ── 沙箱记账：进入一次脚本执行（深度 +1；最外层进入时重置指令预算）─────────
//
// **防无限递归**：进入前先查深度，超上限 ⇒ 中止（不执行处理器）。
// @return XnStatus `XN_OK` = 进入成功；`XN_POST_MACRO_ERROR` = 超深度 / 超预算。
extern "C" XnStatus XnMacro_SandboxEnter(XnMacro* m) {
    if (m == nullptr) {
        return XN_BAD_PARAM;
    }
    if (m->callDepth >= m->maxCallDepth) {
        return XN_POST_MACRO_ERROR;   // 超嵌套深度 ⇒ 中止（防无限递归）
    }
    if (m->callDepth == 0) {
        m->instrUsed = 0;              // 一次执行开始：指令预算重置
    }
    m->callDepth += 1;
    const XnStatus st = XnMacro_SandboxTick(m, 1);   // 本次处理器调用计 1 条
    if (!XN_SUCCEEDED(st)) {
        m->callDepth -= 1;             // 记账失败：深度回退（不留脏状态）
    }
    return st;
}

// ── 沙箱记账：退出一次脚本执行（深度 -1；与 Enter 配对）─────────────────────
extern "C" XnStatus XnMacro_SandboxLeave(XnMacro* m) {
    if (m == nullptr) {
        return XN_BAD_PARAM;
    }
    if (m->callDepth > 0) {
        m->callDepth -= 1;
    }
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
    // 已加载脚本：**先过沙箱**（调用深度 + 指令预算）；超限 ⇒ **中止**——
    // 不执行处理器、**不改写 ctx**（失败路径不改写调用方出参）。
    const XnStatus stEnter = XnMacro_SandboxEnter(m);
    if (!XN_SUCCEEDED(stEnter)) {
        return stEnter;   // XN_POST_MACRO_ERROR：超深度 / 超预算 ⇒ 中止
    }
    // 处理器名是本层的**稳定契约**（脚本按名字挂接，引擎按名字调用）
    const char* handler = nullptr;
    XnStatus st = XnMacro_HandlerName(ev, &handler);
    if (!XN_SUCCEEDED(st) || (handler == nullptr)) {
        XnMacro_SandboxLeave(m);
        return (handler == nullptr) ? XN_BAD_PARAM : st;
    }
    // 核心构建**无脚本运行时**（Lua 不进核心链接，ADR-7）⇒ 无文本可追加；
    // `ctx` 的出参保持调用方写入的值（宏不改写运动）。
    XnMacro_SandboxLeave(m);
    return XN_OK;
}
