/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Mem.h
 *  模块:   core（L0 底座） / mem（内存与 Arena）
 *  职责:   引擎统一分配器、Arena 作用域分配器与配额纪律
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **Arena 是本引擎唯一的临时大块内存纪律**。刀路生成是"大进大出"的典型：
 *      一条五轴刀路可达千万个 Move，过程里产生大量求交点、截面环、临时刀轨块。
 *      若每步都 new/delete，将同时踩中两个坑——碎片（长会话）与异常路径泄漏
 *      （中途返回时无人 delete）。Arena 让"整批释放"成为唯一且必然的结局。
 *
 *      **只有整体释放，没有单个释放**（与 XK 同纪律）。这是刻意的取舍：单个释放
 *      需要空闲链表与合并逻辑，复杂度与二进制的体积不划算；而刀路这种数据本就
 *      生命周期一致。需要长生命周期的东西（工序、刀具、机床模型）走实体表句柄，
 *      不走 Arena。
 *
 *      **配额是安全阀，不是可选项**：恶意或病态输入（百万面零件 × 极小步距）
 *      可能让刀路膨胀到 GB 级。`XnArenaQuota` 让宿主能在**分配发生前**中止，
 *      而不是等 OOM 后被系统杀掉。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnArena、XnArenaQuota、XnArena_Create / XnArena_Destroy /
 *          XnArena_Alloc / XnArena_AllocArray / XnArena_Reset /
 *          XnArena_Bytes / XnArena_Count
 *  不变量: Arena 非空指针才可分配；超出配额返回 XN_OOM 且不返回指针
 *  线程:   ctx-confined（一个 Arena 归属单一 Context；跨线程须显式移交所有权）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-12  rev1  初版（阶段一：Core 底座契约冻结）
 *      2026-10-20  rev2  `XN_ARENA_NEW` 的 C 风格转换改 `static_cast` /
 *                      `reinterpret_cast`（C 分支保留原写法）。C 级 ABI
 *                      **零影响**——宏展开后的函数调用与类型完全不变，
 *                      仅消除 `-Wold-style-cast -Werror` 的编译期阻断。
 *                      见《23_项目决策记录.md》D-32。
 *============================================================================*/
#ifndef XN_CORE_MEM_H
#define XN_CORE_MEM_H

#include <stddef.h>
#include <stdint.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Arena 作用域分配器（不透明，布局私有，只经 `XnArena_*` 访问）。[STABLE] */
typedef struct XnArena XnArena;

/// Arena 配额（宿主可设上限，作为 OOM 前的安全阀）[STABLE]
typedef struct XnArenaQuota {
    int32_t structSize; ///< 必须为 `sizeof(XnArenaQuota)`；版本化打头
    int64_t maxBytes;   ///< 单个 Arena 字节上限（<=0 表示不限）
    int64_t maxBlocks;  ///< 单个 Arena 块数上限（<=0 表示不限）
    int64_t maxBlockBytes; ///< 单个分配块字节上限（<=0 表示不限）
} XnArenaQuota;

/**
 * @brief 创建 Arena。[STABLE]
 * @param[out] out    接收 Arena 指针。
 * @param[in]  quota  配额（可空 ⇒ 不限）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL。
 * @retval XN_OOM 底层分配失败。
 */
XnStatus XnArena_Create(XnArena** out, const XnArenaQuota* quota);

/**
 * @brief 销毁 Arena，**整体释放**其名下全部分配。[STABLE]
 * @param[in] arena 待销毁 Arena（可空，空指针是无操作）。
 * @note 与"单个释放"成对的设计取舍见文件头说明：本引擎不提供单个释放入口。
 */
void XnArena_Destroy(XnArena* arena);

/**
 * @brief 在 Arena 中分配一块对齐内存（**零初始化**）。[STABLE]
 * @param[in] arena Arena。
 * @param[in] bytes 字节数（必须 > 0）。
 * @param[in] align 对齐字节数（2 的幂；0 表示引擎默认 16）。
 * @param[out] out  接收指针。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `arena`/`out` 为空或 `bytes <= 0` 或 `align` 非 2 的幂。
 * @retval XN_OOM 超出配额或底层分配失败；此时 `*out` 保持调用方原值不写。
 */
XnStatus XnArena_Alloc(XnArena* arena, int64_t bytes, int32_t align, void** out);

/**
 * @brief 在 Arena 中分配一个类型化数组（**零初始化**）。[STABLE]
 * @param[in]  arena Arena。
 * @param[in]  count 元素个数（必须 > 0）。
 * @param[in]  size  单元素字节数（必须 > 0）。
 * @param[out] out   接收指针（类型化宏，见文件尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_OOM `count * size` 溢出或超出配额。
 * @warning **溢出防护**：本入口内部检查乘法溢出，溢出即 `XN_OOM`。这是本引擎
 *          唯一做乘法检查的分配入口——调用方不必重复检查，但**不得**据此认为
 *          其它算术也已受保护。
 */
XnStatus XnArena_AllocArray(XnArena* arena, int64_t count, int64_t size, void** out);

/**
 * @brief 重置 Arena：释放全部分配，但**保留 Arena 本体**以便复用。[STABLE]
 * @param[in] arena Arena。
 * @return XnStatus 成功返回 `XN_OK`；`XN_BAD_PARAM` 表示 arena 为空。
 * @note 复用而非销毁，是长会话（如批处理多条刀路）避免反复 malloc 的关键。
 */
XnStatus XnArena_Reset(XnArena* arena);

/**
 * @brief 查 Arena 当前已用字节数。[STABLE]
 * @param[in] arena Arena（可空 ⇒ 返回 0）。
 * @return 已分配字节总和（不含 Arena 本体与对齐填充）。
 */
int64_t XnArena_Bytes(const XnArena* arena);

/**
 * @brief 查 Arena 当前分配块数。[STABLE]
 * @param[in] arena Arena（可空 ⇒ 返回 0）。
 * @return 已分配块数。
 * @note 供宿主做分配风暴诊断；正常单次刀路生成的块数应保持在数百量级。
 */
int64_t XnArena_Count(const XnArena* arena);

/// 类型化数组分配宏（消除 `void**` 的转换噪声）
/// @note C++ 分支用 `static_cast` / `reinterpret_cast`——本工程的
///       `-Wold-style-cast -Werror` 会把 C 风格转换判红，而本宏是
///       **所有层**的通用分配入口，一处不修则全仓使用者皆无法编译（D-32）。
///       C 分支保留原写法（该警告是 C++ 专有）。
#ifdef __cplusplus
#define XN_ARENA_NEW(arena, T, count, outPtr) \
    XnArena_AllocArray((arena), static_cast<int64_t>(count), \
                       static_cast<int64_t>(sizeof(T)), \
                       reinterpret_cast<void**>(outPtr))
#else
#define XN_ARENA_NEW(arena, T, count, outPtr) \
    XnArena_AllocArray((arena), (int64_t)(count), (int64_t)sizeof(T), (void**)(outPtr))
#endif

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_MEM_H */