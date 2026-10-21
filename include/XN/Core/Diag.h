/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Diag.h
 *  模块:   core（L0 底座） / diag（诊断、断言与传播）
 *  职责:   结构化诊断记录、不变式断言宏与错误传播宏
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **诊断在 CAM 里比在几何内核里更重要**：一条错误的刀路不会当场崩溃，
 *      它会在机床上跑几百毫米后把工件废掉，且**没有任何异常抛出**。因此本头
 *      提供的断言在 Release 下**保留**（不开 NDEBUG 即失效）——它们不是调试
 *      辅助，是把"我以为成立的不变量"变成"被验证的事实"。
 *
 *      **错误码是唯一的控制流**：所有可失败路径返回 `XnStatus`，诊断信息
 *      走**独立的记录通道**而非错误通道。理由是二者消费者的**时序不同**：
 *      调用方在返回点就处理状态码，而诊断记录常在很久之后才被读取；
 *      把二者混在一起会让错误处理代码被诊断写满。
 *
 *      **传播宏而不是异常**（00 篇 §2 P4）：`-fno-exceptions` 是编译期强制，
 *      一条十万步的刀路生成若靠异常回溯，代价与栈风险都不可接受。
 *
 *      **诊断文本由本层拥有**：环形缓冲里的 `msg` 指向**记录槽自有**的存储 ⇒
 *      文本在**该记录被覆盖前**始终有效 ⇒ 调用方**无需**保证静态存储期
 *      （**栈缓冲也合法**）。这是**放宽**（原契约要求静态存储期），零 ABI 变化。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnDiagLevel、XnDiagRecord、XnDiagSink、XN_DIAG_MAX_RECORDS、
 *          XnDiag_SetSink、XnDiag_Read、XnDiag_Clear、XnDiag_Record、
 *          XnDiag_Assert、XnDiag_AssertMsg、
 *          XN_PROPAGATE、XN_PROPAGATE_MSG、XN_CHECK、XN_CHECK_MSG、XN_UNREACHABLE
 *  不变量: 诊断回调永不抛出、永不失败；记录队列有界，溢出时丢弃最旧并计数
 *  线程:   thread-safe（诊断写入加锁；记录本身不可变）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev4  **W164：文本所有权入头**——`msg` 的注记由「借用视图」
 *                    改为「**本层自有**（记录槽自有的存储 ⇒ **该记录被覆盖前**
 *                    有效）」；`XnDiag_Record` / `XnDiag_Assert` /
 *                    `XnDiag_AssertMsg` 的文本入参**不再要求静态存储期**
 *                    （**会被拷入记录槽**⇒ 调用方无需保证）；并补
 *                    `XnDiag_Read` / `XnDiag_SetSink` 的文本有效期注记。
 *                    **纯注释，零 ABI 变化**（布局一字未动、枚举未动）。
 *      2026-10-21  rev3  **D-186 ③：订正 `XnDiagRecord.layer` 的注释**——曾写
 *                    「所属模块段（`XN_SEG_*`）」，**不准确**：本字段是**状态码**派生
 *                    （`XnStatus_Layer(status)`，`src/Core/Diag.cpp`），**不是发出诊断的
 *                    模块段**；且 **API 无 layer 参数** ⇒ 宿主不能覆盖 ⇒ **INFO / WARN 级
 *                    诊断的 status 恒为 `XN_OK`** ⇒ `layer` **恒为 `XN_SEG_CORE`**
 *                    ⇒ **宿主不能靠 `layer` 区分来源层** ⇒ 来源须由**消息文本**判读
 *                    ——**纯注释，零 ABI 变化**。
 *      2026-10-13  rev2  `XnDiag_Emit` 改名 `XnDiag_Read`（名字与语义相反，ABI
 *                    基线尚未生成，此刻改名成本为零）；补 `@retval`
 *      2026-10-12  rev1  初版（阶段一：Core 底座契约补全）
 *============================================================================*/
#ifndef XN_CORE_DIAG_H
#define XN_CORE_DIAG_H

#include <stdint.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 诊断级别 [STABLE]
typedef enum XnDiagLevel {
    XN_DIAG_INFO    = 0,  ///< 一般信息（策略选择、参数回退）
    XN_DIAG_WARN    = 1,  ///< 告警（工艺风险：过切预判、刀具过载、精度降级）
    XN_DIAG_ERROR   = 2,  ///< 错误（对应一条 `XnStatus`）
    XN_DIAG_FATAL   = 3,  ///< 致命（引擎状态不可信，须回滚）
    XN_DIAG_ASSERT  = 4   ///< 不变式被破坏（应视为引擎缺陷）
} XnDiagLevel;

/// 诊断记录 [STABLE]
typedef struct XnDiagRecord {
    int32_t     structSize; ///< 必须为 `sizeof(XnDiagRecord)`
    XnDiagLevel level;      ///< 级别
    int32_t     layer;      ///< **状态码所属的模块段**（`XN_SEG_*`）——**不是发出诊断的模块段**
                          ///< ⚠️ **D-186 ③**：本字段由 `XnStatus_Layer(status)` **自动派生**
                          ///< （`src/Core/Diag.cpp`），而 **API 无 layer 参数** ⇒ 宿主**不能**
                          ///< 覆盖 ⇒ **INFO / WARN 级诊断的 status 恒为 `XN_OK`** ⇒ 本字段
                          ///< **恒为 `XN_SEG_CORE`** ⇒ **宿主不能靠 `layer` 区分诊断来自
                          ///< 哪一层** ⇒ 来源须由**消息文本**自己判读。
    int32_t     line;       ///< 源文件行号（诊断宏注入）
    XnStatus    status;     ///< 对应错误码（INFO/WARN 时为 XN_OK）
    const char* file;       ///< 源文件名（**借用视图**，须为静态存储期；**不**像
                          ///< `msg` 那样被拷入本层存储）
    const char* msg;        ///< 消息文本（**本层自有**：指向**记录槽自有的存储**——
                          ///< **该记录被覆盖前**有效；被覆盖后宿主须自行拷贝）
    int64_t     seq;        ///< 单调序号（跨线程可用于稳定排序）
} XnDiagRecord;

/// 诊断接收回调（宿主注入）
typedef void (*XnDiagSink)(const XnDiagRecord* rec, void* user);

/// 诊断队列上限（记录有界，避免长会话无界增长）[STABLE]
#define XN_DIAG_MAX_RECORDS 4096

/**
 * @brief 设置诊断接收回调。[STABLE]
 * @param[in] sink 回调（传 NULL 关闭诊断输出）。
 * @param[in] user 用户上下文（回调内原样回传）。
 * @note 诊断是引擎的**唯一可观测出口**（核心不写文件、不打日志），
 *       最小权限原则要求由宿主决定去向。
 * @note **回调收到的 `rec->msg` 与环形缓冲里那条记录同源**（同一份记录槽自有
 *       的文本）⇒ 其有效期与该记录一致（**该记录被覆盖前**有效）；宿主若要
 *       留存文本，须**自行拷贝**。
 */
void XnDiag_SetSink(XnDiagSink sink, void* user);

/**
 * @brief 读取自引擎启动以来的诊断记录（环形缓冲）。[STABLE]
 * @param[out] buf   接收记录数组（**由调用方预分配**）。
 * @param[in]  cap   `buf` 容量。
 * @param[out] n     接收记录数（可空）。
 * @param[out] dropped 接收被丢弃的记录数（可空；环形缓冲溢出时 > 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `buf` 为 NULL 或 `cap <= 0`。
 * @note **rev2 改名（2026-10-13）**：本入口原名 `XnDiag_Emit`，但它是**读**；
 *       真正的写入接口是 `XnDiag_Record`。名字与语义相反是"照着注释写码就写反"
 *       的典型诱因，且 ABI 一旦冻结就永远改不了——故在**基线尚未生成**时改正。
 * @note 按 `seq` 升序返回（最旧在前）。**容量不足时丢弃最旧**并如实计数——
 *       静默截断会让使用者以为诊断完整，那是比没有诊断更糟的失败模式。
 * @note 返回记录里的 `msg` 指向**本层自有**的存储（记录槽）⇒ 文本在**该记录
 *       被覆盖前**有效；宿主若要留存，须**自行拷贝**。
 */
XnStatus XnDiag_Read(XnDiagRecord* buf, int32_t cap, int32_t* n,
                     int32_t* dropped);

/**
 * @brief 清除诊断缓冲。[STABLE]
 * @note 用于长会话的周期清理；不影响序号单调性。
 */
void XnDiag_Clear(void);

/* ───────────────────────────────────────────────────────────────────────────
 * 断言与传播宏
 *
 * 纪律（三条，均为"必须"）：
 *  ① `XN_CHECK` 在 **Release 下仍然生效**——它验证的是不变量，不是调试状态；
 *  ② 断言触发**不中止进程**，只发 `XN_DIAG_ASSERT` 诊断并走 `XN_UNREACHABLE`
 *     的返回路径；内核无权替宿主决定退出（宿主可能在 GUI 线程里跑它）；
 *  ③ 不变式消息必须是**可定位的**（哪个实体、哪个量），不得只写"invalid state"。
 * ──────────────────────────────────────────────────────────────────────── */

/// 错误传播：失败即原样返回（`XN_PROPAGATE(st)` ≡ `if (st != XN_OK) return st;`）
#define XN_PROPAGATE(st)                        \
    do {                                        \
        XnStatus xn__st = (st);                 \
        if (xn__st != XN_OK) {                   \
            return xn__st;                       \
        }                                       \
    } while (0)

/// 错误传播（带上下文消息）：失败时追加诊断后原样返回
#define XN_PROPAGATE_MSG(st, msg)               \
    do {                                        \
        XnStatus xn__st = (st);                 \
        if (xn__st != XN_OK) {                   \
            XnDiag_Record(XN_DIAG_ERROR, xn__st, msg); \
            return xn__st;                       \
        }                                       \
    } while (0)

/// 不变式断言：条件不成立时发 `XN_DIAG_ASSERT` 诊断并返回 `err`
#define XN_CHECK(cond, err)                     \
    do {                                        \
        if (!(cond)) {                          \
            XnDiag_Assert(__FILE__, __LINE__, #cond, (err)); \
            return (err);                        \
        }                                       \
    } while (0)

/// 同上，但附带可读消息（诊断里会同时给出条件文本与消息）
#define XN_CHECK_MSG(cond, err, msg)            \
    do {                                        \
        if (!(cond)) {                          \
            XnDiag_AssertMsg(__FILE__, __LINE__, #cond, (err), (msg)); \
            return (err);                        \
        }                                       \
    } while (0)

/// 不可达：switch 未覆盖枚举值。发断言诊断并返回 `err`
#define XN_UNREACHABLE(err)                     \
    do {                                        \
        XnDiag_Assert(__FILE__, __LINE__, "unreachable", (err)); \
        return (err);                            \
    } while (0)

/**
 * @brief 发出一条诊断记录。[STABLE]
 * @param[in] level 级别。
 * @param[in] st    对应错误码（INFO/WARN 级别时传 `XN_OK`）。
 * @param[in] msg   消息文本（**会被拷入记录槽**⇒ 调用方**无需**保证静态存储期；
 *                   文本在本层自有存储中，**该记录被覆盖前**有效）。
 * @note 与 `XnDiag_Assert` 的分工：本入口发**运行时**诊断（策略参数回退、
 *       工艺风险告警），后者发**不变式**诊断。两者都进同一环形缓冲。
 */
void XnDiag_Record(XnDiagLevel level, XnStatus st, const char* msg);

/**
 * @brief 发出一条不变式断言诊断。[STABLE]
 * @param[in] file 源文件名。
 * @param[in] line 源行号。
 * @param[in] cond 条件文本（宏注入的字面量；**会被拷入记录槽**⇒ 无需保证
 *                  静态存储期）。
 * @param[in] err  对应错误码。
 */
void XnDiag_Assert(const char* file, int32_t line, const char* cond,
                   XnStatus err);

/**
 * @brief 发出一条带消息的不变式断言诊断。[STABLE]
 * @param[in] file 源文件名。
 * @param[in] line 源行号。
 * @param[in] cond 条件文本。
 * @param[in] err  对应错误码。
 * @param[in] msg  可读消息（**会被拷入记录槽**⇒ 调用方**无需**保证静态
 *                 存储期）。
 */
void XnDiag_AssertMsg(const char* file, int32_t line, const char* cond,
                      XnStatus err, const char* msg);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_DIAG_H */