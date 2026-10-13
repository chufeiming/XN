/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Host.h
 *  模块:   core（L0 底座） / host（宿主边界：进度、取消与叙述日志）
 *  职责:   宿主回调契约（进度 / 取消 / 日志）、回调能力查询与引擎侧上报入口
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **内核零权限：一切外部能力经宿主回调注入**（`01 篇 §8` 最小权限）。引擎拿到路径
 *      就能读任意文件、拿到 socket 就能外发数据，而"该不该读"是工艺决策不是几何决策——
 *      故本引擎**不做文件与网络操作**（IO 只在 L12 且路径由调用方传入）。日志去向、进度
 *      显示、取消开关全部由宿主决定：同一份引擎库，在 GUI 里进度条走 UI 控件，在批处理
 *      里走控制台行，在产线 MES 里走消息队列——差异全在宿主，引擎无须为此分叉。
 *
 *      **叙述日志与诊断记录是两条通道，不是同一条**（分工理由见 `Core/Diag.h` 文件头）：
 *      `Diag.h` 面向开发与审计——结构化记录、有界环形缓冲、`thread-safe`、按 `seq` 可
 *      稳定排序；本头的日志面向使用者——"正在计算残根区域…"这类工艺叙述。把二者合成一条，
 *      错误处理代码会被叙述文字刷满（两者消费者的**时序**本就不同：调用方在返回点就读
 *      状态码，叙述要到很久之后才被读到）。
 *
 *      **回调内禁止重入引擎（本头最容易出错的地方，故写成硬纪律）**：回调在引擎工作线程
 *      上、且引擎正处于中途态（块已写一半、并行域已派发）。此时引擎**没有可重入的锁域**——
 *      回调里再调引擎 API，会撞上"块/槽位正在被复用"的世代校验窗口，拿到**已被释放的
 *      载荷指针**（悬垂），或让实体表在同一线程上自锁。这类缺陷不崩溃、不报错，只是把一个
 *      合法句柄变成了野指针。唯一允许的引擎调用是纯读句柄 `XnHost_Ask` / `XnHost_AskCaps`
 *      （不取锁、不触碰任何状态）。
 *
 *      **回调必须线程安全、且不可阻塞**：进度回调位于块边界热路径上（每块可被调用一次），
 *      耗时回调会直接拖慢刀路生成；取消回调可能由宿主的 GUI 线程触发，与引擎工作线程
 *      并发，宿主实现须自行保证线程安全。引擎侧只读它返回的布尔结论，不加锁、不缓存其
 *      内部对象。
 *
 *      **本头是本引擎唯一合法的函数指针面**：`Post/Post.h` 刻意让方言表保持纯数据
 *      （"含回调的扩展走 Lua 宏——保持 C ABI 无函数指针跨模块调用"）。二者不矛盾：
 *      方言表是**跨模块的数据交换**（可被任意第三方构造），而宿主回调是**进程内的信任
 *      边界**（宿主与应用同址、由宿主自己写）。把函数指针放进数据表才是真正难审计的那个。
 *------------------------------------------------------------------------------
 *  依赖:   core/status（L0 同层最底部；不引入任何几何/实体/线程依赖）
 *  导出:   XnHostLogLevel、XnHostProgress、XnHostCaps、XnHostProgressFn、
 *          XnHostCancelFn、XnHostLogFn、XnHostCallbacks、XnHost_SetCallbacks、
 *          XnHost_Ask、XnHost_AskCaps、XnHost_ReportProgress、XnHost_ReportLog、
 *          XnHost_IsCancelRequested
 *  不变量: 宿主回调无返回值通路（引擎无法感知其失败，故回调**不得**失败）；未绑定对应
 *          回调时上报入口为无操作且返回 XN_OK；回调绑定自 SetCallbacks 起有效，
 *          宿主须维持到引擎进程结束
 *  线程:   thread-safe（绑定为全局只读快照；回调在其触发的工作线程上被调用，取消回调
 *          可来自宿主任意线程——宿主实现须自行线程安全）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（W1-O103：宿主进度/取消/日志回调契约冻结）
 *============================================================================*/
#ifndef XN_CORE_HOST_H
#define XN_CORE_HOST_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 宿主叙述日志级别（**与 `XnDiagLevel` 是两条独立通道**）[STABLE]
typedef enum XnHostLogLevel {
    XN_HOST_LOG_INFO   = 0, ///< 进度性叙述（"正在计算残根区域…"）
    XN_HOST_LOG_NOTICE = 1, ///< 需留意的工艺提示（参数回退、降级到近似）
    XN_HOST_LOG_WARN   = 2, ///< 工艺风险告警（刀具过载、降速点密集、残料不足）
    XN_HOST_LOG_ERROR  = 3  ///< 面向使用者的错误（本次操作未成功，须丢弃其产物）
} XnHostLogLevel;

/// 进度上报载荷（版本化；引擎 → 宿主方向）[EVOLVING]
typedef struct XnHostProgress {
    int32_t structSize; ///< 必须为 `sizeof(XnHostProgress)`；版本化打头
    int32_t stage;      ///< 阶段序号（0 起；一次操作内单调递增）
    int32_t stageCount; ///< 本次操作阶段总数（<= 0 表示未知）
    int32_t cancelable; ///< 非 0 = 本阶段可被取消（宿主据此决定是否显示"停止"）
    int32_t reserved0;  ///< ABI 保留位（与 reserved1 共同保证 `double` 前无空洞）
    int32_t reserved1;  ///< ABI 保留位（必须置 0）
    int64_t done;       ///< 本阶段已完成量（元素数 / 块数，语义随阶段）
    int64_t total;      ///< 本阶段总量（<= 0 表示未知）
    double  fraction;   ///< 总进度比例 `[0, 1]`；未知时为 **-1**，宿主不得自行猜测
} XnHostProgress;

/// 宿主回调能力查询（版本化）[STABLE]
typedef struct XnHostCaps {
    int32_t structSize; ///< 必须为 `sizeof(XnHostCaps)`；版本化打头
    int32_t cancel;     ///< 非 0 = 宿主实现了取消回调（引擎才发取消检查点）
    int32_t progress;   ///< 非 0 = 宿主实现了进度回调（否则引擎不做进度节流计算）
    int32_t log;        ///< 非 0 = 宿主实现了日志回调
    int32_t reserved0;  ///< ABI 保留位（必须置 0）
} XnHostCaps;

/** 进度回调（引擎 → 宿主）。[STABLE]
 *
 *  @param[in] progress 进度载荷（**借用视图**，仅本次调用内有效；须为 `const`）。
 *  @param[in] user     `XnHostCallbacks::user` 原样回传。
 *  @note **调用线程 = 触发该进度的工作线程**（并行阶段下可能是多个线程之一），
 *        故宿主实现必须线程安全。`progress` 指向**引擎的栈上临时**，回调返回即失效。
 *  @warning 禁止在本回调内调用任何引擎 API（唯一例外：`XnHost_Ask` / `XnHost_AskCaps`
 *          两个纯读句柄）——见文件头"回调内禁止重入"。
 *  @warning 禁止在本回调内释放、改写 `user` 指向的对象；也禁止长时间阻塞。
 */
typedef void (*XnHostProgressFn)(const XnHostProgress* progress, void* user);

/** 取消查询回调（宿主 → 引擎方向，引擎在检查点轮询）。[STABLE]
 *
 *  @param[in] user `XnHostCallbacks::user` 原样回传。
 *  @return 非 0 表示用户已请求取消（引擎在下一个检查点返回 `XN_CANCELLED`）。
 *  @note 本回调**可由宿主的任意线程触发**（典型是 GUI 线程收到"停止"点击），与引擎工作
 *        线程并发；宿主实现须保证线程安全，且**不得阻塞**（它在取消路径上被调用）。
 *  @note 返回非 0 是**幂等**的：引擎不负责复位，宿主须在调用方明确"重新开始"时自行清零。
 *  @warning 禁止在本回调内调用引擎的**生成类**入口；只允许纯读查询。
 */
typedef int32_t (*XnHostCancelFn)(void* user);

/** 叙述日志回调（引擎 → 宿主）。[STABLE]
 *
 *  @param[in] level 日志级别。
 *  @param[in] msg   文本（**借用视图**，仅本次调用内有效；须为 `const`，通常为静态串）。
 *  @param[in] user  `XnHostCallbacks::user` 原样回传。
 *  @note 面向使用者的工艺叙述，**与 `Diag.h` 的诊断记录互不替代**：需要结构化字段、
 *        需要 `seq` 排序、需要 `thread-safe` 环形缓冲时，用 `XnDiag_*` 通道。
 *  @warning 禁止在本回调内调用任何引擎 API；禁止阻塞；禁止改写 `msg`。
 */
typedef void (*XnHostLogFn)(XnHostLogLevel level, const char* msg, void* user);

/// 宿主回调绑定表（版本化；三个回调均可为 NULL）[EVOLVING]
typedef struct XnHostCallbacks {
    int32_t          structSize; ///< 必须为 `sizeof(XnHostCallbacks)`；版本化打头
    int32_t          reserved0;  ///< ABI 保留位（保证指针成员前无空洞）
    XnHostProgressFn progress;   ///< 进度回调（可空 = 引擎不计算进度节流）
    XnHostCancelFn   cancel;     ///< 取消查询回调（可空 = 全引擎不可取消）
    XnHostLogFn      log;        ///< 叙述日志回调（可空 = 叙述丢弃，诊断仍走 Diag 通道）
    void*            user;       ///< 三回调共用上下文（引擎不解释其内容、不持有所有权）
} XnHostCallbacks;

/**
 * @brief 绑定宿主回调。[STABLE]
 * @param[in] cb 回调表（`cb->structSize` 必须为 `sizeof(XnHostCallbacks)`；传 NULL = 解绑）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `cb->structSize` 不符（**绝不静默按旧布局解释**，见《17 篇 §2.4》）。
 * @note 绑定是**进程级**的（与 `XnDiag_SetSink` 同形态）：宿主与引擎同址运行，不存在
 *       "每个会话各配一套回调"的场景；多会话并行时各会话的回调须自行按上下文分流。
 * @note 三个回调可**分别**为空，能力位由 `XnHost_AskCaps` 如实反映——引擎据此决定是否
 *       发取消检查点、是否做进度节流。**未绑定取消回调不是缺陷**：批处理场景本就不需要。
 * @warning 宿主须保证回调在**引擎进程结束前**始终有效；解绑须先停止所有引擎调用。
 */
XnStatus XnHost_SetCallbacks(const XnHostCallbacks* cb);

/**
 * @brief 读回当前回调绑定（纯读，**回调内可安全调用**）。[STABLE]
 * @param[out] out 接收当前绑定（`out->structSize` 必须为 `sizeof(XnHostCallbacks)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL 或 `out->structSize` 不符。
 * @note 未绑定时**写入全零绑定**（`progress`/`cancel`/`log` 均为 NULL，`user` 为 NULL），
 *       而非报失败——"没绑定"是一个合法状态，不是错误。
 * @note 本入口不取任何锁、不触碰任何引擎状态，故它是**回调内唯一允许的两个引擎调用之一**
 *       （另一个是 `XnHost_AskCaps`）。
 */
XnStatus XnHost_Ask(XnHostCallbacks* out);

/**
 * @brief 查宿主回调能力位。[STABLE]
 * @param[out] caps 接收能力（`caps->structSize` 必须为 `sizeof(XnHostCaps)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `caps` 为 NULL 或 `caps->structSize` 不符。
 * @note **用显式字段而非位掩码**：位掩码会把能力位变成一组硬编码常量，调用方从此依赖
 *       具体位号，而能力集合是要随宿主演进的；显式字段让"新增一项能力"只表现为末尾追加
 *       一个 `int32_t`，旧调用方不需改动（`17 篇 §2.4` 只追加不修改）。
 * @note 纯读，回调内可安全调用。
 */
XnStatus XnHost_AskCaps(XnHostCaps* caps);

/**
 * @brief 上报进度（引擎 → 宿主的**供各层调用**入口）。[STABLE]
 * @param[in] progress 进度载荷（`progress->structSize` 必须为 `sizeof(XnHostProgress)`）。
 * @return XnStatus 已上报返回 `XN_OK`；未绑定进度回调时为无操作且返回 `XN_OK`。
 * @retval XN_BAD_PARAM `progress` 为 NULL 或 `structSize` 不符。
 * @note **宿主不应主动调用本入口**：它是各层向上汇报的通道，宿主要看进度只需实现回调。
 * @note `fraction` 未知时必须写 **-1**，不得写 0——写 0 会让宿主把"刚开始"显示成"已完成
 *       0%"，在批次列表里造成"卡住"的误判。
 * @note 引擎**不**对上报做节流：节流策略属于宿主（不同宿主的刷新率差一个数量级）。
 */
XnStatus XnHost_ReportProgress(const XnHostProgress* progress);

/**
 * @brief 上报叙述日志（引擎 → 宿主的**供各层调用**入口）。[STABLE]
 * @param[in] level 日志级别。
 * @param[in] msg   文本（须为**静态存储期**的字符串；引擎不复制，故不得传栈上缓冲）。
 * @return XnStatus 已上报返回 `XN_OK`；未绑定日志回调时为无操作且返回 `XN_OK`。
 * @retval XN_BAD_PARAM `msg` 为 NULL。
 * @note 面向使用者的叙述；结构化诊断请走 `Diag.h` 的 `XnDiag_Record`（见文件头分工）。
 * @note 核心禁 C 风格变参（`17 篇 §3`），故本入口**不做字符串格式化**：需要拼接时由
 *       调用层用固定缓冲格式化后再传入，或改走诊断通道的结构化字段。
 */
XnStatus XnHost_ReportLog(XnHostLogLevel level, const char* msg);

/**
 * @brief 询问宿主是否已请求取消（`XnThread_CheckCancel` 的实现落点）。[STABLE]
 * @param[out] outRequested 接收取消标志（非 0 = 已请求取消）。
 * @return XnStatus 成功返回 `XN_OK`（**未绑定取消回调也是 `XN_OK`，且 `*outRequested` 写 0**）。
 * @retval XN_BAD_PARAM `outRequested` 为 NULL。
 * @note 宿主未实现取消回调时恒写 0——**"不可取消"不是错误**，批处理场景本就如此。
 * @note 本入口**不加锁、不缓存**宿主结论，每次调用都直读回调。这是刻意的：取消的正确性
 *       比一次函数调用的开销重要，而缓存会让"点了停止没反应"变成可能。
 * @warning 宿主回调自身必须线程安全（可能与其写入线程并发，见 `XnHostCancelFn`）。
 * @see XN_CANCELLED、XnThread_CheckCancel
 */
XnStatus XnHost_IsCancelRequested(int32_t* outRequested);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_HOST_H */