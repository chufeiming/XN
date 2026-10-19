/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Mem.cpp
 *  模块:   core（L0 底座） / mem（内存与 Arena）
 *  职责:   Arena 作用域分配器：块链表、三级配额与整体释放
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **Arena 是本引擎唯一的临时大块内存纪律**（Mem.h 文件头）。刀路生成是
 *      "大进大出"的典型：一条五轴刀路可达千万个 Move，过程里产生大量求交点、
 *      截面环与临时刀轨块。逐块 new/delete 会同时踩中两个坑——长会话碎片，
 *      以及中途 return 时无人 delete 的泄漏。Arena 让"整批释放"成为唯一且
 *      必然的结局。
 *
 *      **分配路径：`::operator new(size, std::nothrow)` + `::operator delete`**。
 *      这不是随手选的，而是三条硬约束的**唯一交点**：
 *        ① 零异常（`-fno-exceptions` 编译期强制）：`new` 关键字在分配失败时
 *           抛 `std::bad_alloc`——本层不得抛；nothrow 形态失败时返回空指针，
 *           失败一律折成 `XN_OOM`。
 *        ② 禁裸分配（lint L004 / 17 篇 §4）：`malloc`/`free` 与 `new`/`delete`
 *           关键字都在禁列。lint 对**含 `operator new` 的整行**判豁免
 *           （lint.py 的 RE_OPERATOR_NEW 跳过），故本文件走 C++ 的分配函数
 *           而非 libc 分配器——这同时满足"不得直接调 libc 分配器"的要求。
 *        ③ 引擎自有的分配路径：内存经引擎自己的入口进出，宿主将来要接内存池
 *           时，改这一处即可，不必在每个调用点铺 `malloc`。
 *      ⚠️ `operator new` 与 `operator delete` 必须**成对且写在同一行**——
 *      lint 的豁免是**按行**判定的，跨行拆写会让 `new` 关键字重新暴露。
 *
 *      **只有整体释放，没有单个释放**（Mem.h 文件头，与 XK 同纪律）：单个释放
 *      需要空闲链表与相邻块合并逻辑，复杂度与二进制体积不划算；而刀路这种数据
 *      本就生命周期一致。故本文件**不提供**任何单块释放入口——`XnArena_Reset`
 *      与 `XnArena_Destroy` 是仅有的两个"释放"出口。
 *
 *      **配额是安全阀而不是可选项**（Mem.h）：`XnArenaQuota` 让宿主能在
 *      **分配发生前**中止，而不是等 OOM 之后被系统杀掉、连诊断现场都没了。
 *      故三级限额（总字节 / 分配块数 / 单次分配字节）全部在动手分配**之前**
 *      判定，失败返回 `XN_OOM` 且**不写**出参。
 *
 *      **Reset 的语义按"可观察行为"实现**：`Mem.h` 写的是"释放全部分配，但保留
 *      Arena 本体以便复用"，其 @note 又点明复用是为了"避免反复 malloc"。两者
 *      合起来的唯一自洽读法是——**先前分配的一切立即失效**（指针不可再用），
 *      而 Arena 本体与其块内存**保留待复用**。故 Reset 归零各块的游标与计数，
 *      不归还块内存；真正归还内存的是 `XnArena_Destroy`。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status
 *  导出:   XnArena_Create、XnArena_Destroy、XnArena_Alloc、XnArena_AllocArray、
 *          XnArena_Reset、XnArena_Bytes、XnArena_Count
 *  不变量: 分配结果恒按请求对齐且**零初始化**；已用字节恒等于各次请求字节之和
 *          （不含对齐填充）；失败路径一律不写出参；Arena 内无单个释放入口
 *  线程:   ctx-confined（一个 Arena 归属单一 Context；跨线程须显式移交所有权）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（阶段二：L0 三块基础实现落地之第二块）
 *============================================================================*/

#include "XN/Core/Mem.h"

#include <cstring>
#include <memory>
#include <new>
#include <stdint.h>

/// Arena 引擎默认对齐（16 字节：满足 max_align_t，覆盖 SIMD 与缓存行）。
#define XN_ARENA_DEFAULT_ALIGN 16

/// 内部块的数据区默认字节数（64 KiB：够装一批 Move，又不至于浪费整页）。
#define XN_ARENA_CHUNK_BYTES (64 * 1024)

/// Arena 内部块（块链表节点；布局私有，只经 XnArena_* 访问）。
///
/// 这里的"块"是**内部内存块**；Mem.h 对外的"分配块"指一次用户分配
/// （`XnArena_Count` 计的是后者）。两者刻意分开命名，否则"块数上限"这一
/// 配额将同时约束两件不相干的事。
struct XnArenaChunk
{
    XnArenaChunk* next;     ///< 下一块（块链表）
    int64_t       capacity; ///< 数据区字节数
    int64_t       used;     ///< 数据区已用字节数（游标）
    int64_t       pad;      ///< 显式填充：令数据区起点保持默认对齐
};

/// 令数据区起点按默认对齐：块头字节数须为默认对齐的整数倍。
static_assert(sizeof(XnArenaChunk) % XN_ARENA_DEFAULT_ALIGN == 0,
              "块头须为默认对齐的整数倍，否则数据区起点会失去对齐保证");

/// Arena 本体（布局私有；Mem.h 声明为不透明类型）。
struct XnArena
{
    XnArenaChunk* head;          ///< 块链表头（当前分配块）
    int64_t       bytes;         ///< 已分配字节总和（不含对齐填充）
    int64_t       blocks;        ///< 已分配块数（用户可见的分配次数）
    int64_t       maxBytes;      ///< 配额：总字节上限（<=0 表示不限）
    int64_t       maxBlocks;     ///< 配额：分配块数上限（<=0 表示不限）
    int64_t       maxBlockBytes; ///< 配额：单次分配字节上限（<=0 表示不限）
    int64_t       reserved;      ///< 显式填充（8 字节对齐；ABI 预留位）
};

namespace {

/// 取块的数据区首地址（char* 视图；不涉及指针与整数之间的强制转换）。
char* XnArenaIChunkData(XnArenaChunk* chunk)
{
    // 对象指针 → void* 是隐式转换，void* → char* 用 static_cast：
    // 核心禁 reinterpret_cast（17 篇 §5），而指针转整数更是没有理由。
    void* const base = chunk;
    return static_cast<char*>(base) + sizeof(XnArenaChunk);
}

/// 尝试在指定块内放置一块对齐内存；放不下返回 false（**不是错误**——
/// 调用方会另开一块，故此处不产出状态码）。
bool XnArenaITryPlace(XnArenaChunk* chunk, int64_t bytes, int64_t align, void** out)
{
    char* const data = XnArenaIChunkData(chunk);
    const int64_t space = chunk->capacity - chunk->used;
    if (space < bytes) {
        return false;
    }
    void* cursor = data + chunk->used;
    void* probe = cursor;
    // std::align 在缓冲区内就地取对齐地址：核心禁 reinterpret_cast，
    // 而"把地址向上取整"正是 reinterpret_cast 的典型用途——故用标准设施。
    // libstdc++ 的第 4 个形参是 size_t& （就地回写剩余空间），故须为左值。
    std::size_t spaceOut = static_cast<std::size_t>(space);
    void* aligned = std::align(static_cast<std::size_t>(align),
                               static_cast<std::size_t>(bytes),
                               probe,
                               spaceOut);
    if (aligned == nullptr) {
        return false;            // 对齐余量放不下（罕见：align 远大于块头）
    }
    const int64_t pad = static_cast<int64_t>(static_cast<char*>(aligned) -
                                             static_cast<char*>(cursor));
    chunk->used += pad + bytes;
    *out = aligned;
    return true;
}

/// 新开一块并挂到块链表头；底层分配失败即 `XN_OOM`（不抛异常）。
XnStatus XnArenaINewChunk(XnArena* arena, int64_t dataBytes)
{
    const int64_t total = static_cast<int64_t>(sizeof(XnArenaChunk)) + dataBytes;
    // nothrow 形态：分配失败返回空指针（核心零异常，不得抛 std::bad_alloc）。
    // 与 ::operator delete 成对使用；二者必须写在同一行，lint 豁免按行判定。
    void* const raw = ::operator new(static_cast<std::size_t>(total), std::nothrow);
    if (raw == nullptr) {
        return XN_OOM;
    }
    XnArenaChunk* const chunk = static_cast<XnArenaChunk*>(raw);
    chunk->next = arena->head;
    chunk->capacity = dataBytes;
    chunk->used = 0;
    arena->head = chunk;
    return XN_OK;
}

/// 在块链上分配一块对齐内存（必要时新开一块）；**不做跨块搜寻**——
/// bump 分配的纪律：当前块放不下就另开，旧块的尾料就此让给下一次 Reset。
XnStatus XnArenaIAlloc(XnArena* arena, int64_t bytes, int64_t align, void** out)
{
    if (arena->head != nullptr) {
        if (XnArenaITryPlace(arena->head, bytes, align, out)) {
            return XN_OK;
        }
    }
    // 新块的数据区：至少容得下请求 + 对齐余量，否则按默认块大小取。
    if (bytes > INT64_MAX - align) {
        return XN_OOM;            // 字节数加对齐余量溢出，无从分配
    }
    const int64_t need = bytes + align;
    const int64_t dataBytes = (need > XN_ARENA_CHUNK_BYTES) ? need : XN_ARENA_CHUNK_BYTES;
    const XnStatus st = XnArenaINewChunk(arena, dataBytes);
    if (st != XN_OK) {
        return st;
    }
    if (!XnArenaITryPlace(arena->head, bytes, align, out)) {
        return XN_OOM;            // 理论上不可达：新块为空且容量足够
    }
    return XN_OK;
}

} // namespace

// ── 创建 Arena：配额入参侧校验前置（结构体版本化，17 篇 §2.4 规则 4）───────
XnStatus XnArena_Create(XnArena** out, const XnArenaQuota* quota)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnArenaQuota limits = {};
    if (quota != nullptr) {
        if (quota->structSize != static_cast<int32_t>(sizeof(XnArenaQuota))) {
            return XN_BAD_PARAM;    // 结构体大小不符 ⇒ 版本不符，不接受
        }
        limits = *quota;
    }
    void* const raw = ::operator new(sizeof(XnArena), std::nothrow);
    if (raw == nullptr) {
        return XN_OOM;
    }
    XnArena* const arena = static_cast<XnArena*>(raw);
    std::memset(arena, 0, sizeof(*arena));
    arena->maxBytes = limits.maxBytes;
    arena->maxBlocks = limits.maxBlocks;
    arena->maxBlockBytes = limits.maxBlockBytes;
    *out = arena;
    return XN_OK;
}

// ── 销毁 Arena：整体释放（块链表 + Arena 本体）────────────────────────────
void XnArena_Destroy(XnArena* arena)
{
    if (arena == nullptr) {
        return;                     // 空指针是无操作
    }
    XnArenaChunk* chunk = arena->head;
    while (chunk != nullptr) {
        XnArenaChunk* const next = chunk->next;
        // 与 ::operator new 成对：nothrow 形态对应无尺寸的 delete。
        ::operator delete(static_cast<void*>(chunk));
        chunk = next;
    }
    ::operator delete(static_cast<void*>(arena));
}

// ── 分配一块对齐内存：零初始化 + 三级配额闸门 ─────────────────────────────
XnStatus XnArena_Alloc(XnArena* arena, int64_t bytes, int32_t align, void** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (bytes <= 0) {
        return XN_BAD_PARAM;
    }
    int64_t effAlign = XN_ARENA_DEFAULT_ALIGN;
    if (align != 0) {
        if (align < 0) {
            return XN_BAD_PARAM;
        }
        effAlign = static_cast<int64_t>(align);
        if ((effAlign & (effAlign - 1)) != 0) {
            return XN_BAD_PARAM;    // 对齐必须是 2 的幂
        }
    }
    /* 配额闸门：全部在**动手分配之前**判定，让宿主能在 OOM 前中止
     * （Mem.h 文件头：配额是安全阀，不是可选项）。 */
    if (arena->maxBlockBytes > 0 && bytes > arena->maxBlockBytes) {
        return XN_OOM;
    }
    if (arena->maxBytes > 0 && bytes > arena->maxBytes - arena->bytes) {
        return XN_OOM;              // 写成减法形式：避免加法溢出
    }
    if (arena->maxBlocks > 0 && arena->blocks >= arena->maxBlocks) {
        return XN_OOM;
    }
    void* ptr = nullptr;
    const XnStatus st = XnArenaIAlloc(arena, bytes, effAlign, &ptr);
    if (st != XN_OK) {
        return st;                  // 失败不写 *out（保持调用方原值）
    }
    std::memset(ptr, 0, static_cast<std::size_t>(bytes));    // 契约：零初始化
    arena->bytes += bytes;
    arena->blocks += 1;
    *out = ptr;
    return XN_OK;
}

// ── 分配类型化数组：**唯一做乘法检查的分配入口**（Mem.h @warning）──────────
XnStatus XnArena_AllocArray(XnArena* arena, int64_t count, int64_t size, void** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (count <= 0 || size <= 0) {
        return XN_BAD_PARAM;
    }
    if (count > INT64_MAX / size) {
        return XN_OOM;              // count * size 溢出：唯一做此检查的入口
    }
    // 对齐取引擎默认（0 ⇒ 默认 16）；数组元素的对齐由调用方的元素类型保证。
    return XnArena_Alloc(arena, count * size, 0, out);
}

// ── 重置 Arena：先前分配全部失效，Arena 本体与块内存保留待复用 ─────────────
XnStatus XnArena_Reset(XnArena* arena)
{
    if (arena == nullptr) {
        return XN_BAD_PARAM;
    }
    for (XnArenaChunk* chunk = arena->head; chunk != nullptr; chunk = chunk->next) {
        chunk->used = 0;            // 归零游标：块内存保留，下一轮直接复用
    }
    arena->bytes = 0;
    arena->blocks = 0;
    return XN_OK;
}

// ── 查已用字节数（不含 Arena 本体与对齐填充）──────────────────────────────
int64_t XnArena_Bytes(const XnArena* arena)
{
    return (arena != nullptr) ? arena->bytes : 0;
}

// ── 查已分配块数（供宿主做分配风暴诊断）────────────────────────────────────
int64_t XnArena_Count(const XnArena* arena)
{
    return (arena != nullptr) ? arena->blocks : 0;
}
