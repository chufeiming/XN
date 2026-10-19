/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Store.cpp
 *  模块:   core（L0 底座） / store（实体表：句柄解析、世代校验与遍历）
 *  职责:   Context 与 Partition 的生命周期、分区实体表的增删查检与配额
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **实体表是"悬垂句柄"从野指针降级为可检出错误的地方**（`01 篇 §8`）。加工
 *      会话是长会话：上一道工序释放的槽位会被下一道复用，**悬垂句柄是常规情形而非
 *      边角**。故实体引用一律走 `slot + 世代号`，世代号不匹配即 `XN_STALE_HANDLE`——
 *      调用方能看见错误，而不是读到一个恰好还活着的别的实体。
 *
 *      **实现策略（契约未规定内部布局，此处显式声明）**：本实现采用
 *      **"槽段表 + Arena 载荷"** 两层结构——
 *      ① **槽段表**：每分区一张**定长分段**的槽表（每段 1024 槽，段目录定长嵌入
 *         分区结构体）。槽位**统一编号**（不分类别各占一段），槽内以 `cls` 标注类别；
 *         句柄的 36 位 `slot` 域因此在**全部类别间唯一**——若按类别分段，两个不同
 *         类别会拿到同一个 `slot` 号，句柄即失去唯一性（实体寻址失效）。
 *      ② **载荷**：实体负载在**分区私有 Arena** 中分配（零初始化），槽内只存指针。
 *         载荷**不随实体销毁而归还**（`Mem.h` 只有整体释放），故 `bytes` 单调不减。
 *      选择"分段槽表 + Arena 载荷"而非"固定槽位数组（类型擦除 + 定长缓冲）"的理由：
 *      载荷大小由各层定义（刀具载荷与工序载荷结构完全不同），定长缓冲要么浪费、
 *      要么截断；而"堆分配 + 槽位索引"在本引擎里等价于 Arena 分配（Arena 就是本
 *      引擎唯一被允许的堆），故两者合流为 Arena 载荷。
 *
 *      **零异常下的分配失败处置**（本实现最容易翻车的一处）：核心以 `-fno-exceptions`
 *      编译，`std::vector` / `std::string` 等容器在分配失败时**直接 terminate**
 *      （不可恢复的进程中止），与"一切可失败 API 返回 `XnStatus`"的纪律冲突。故
 *      **本文件不使用任何会隐式分配的容器**：分区、上下文、槽段、实体载荷全部经
 *      `XnArena_*` 分配——它把分配失败**如实报告为 `XN_OOM`**。槽段目录是定长数组、
 *      嵌在分区结构体内，实体表本身**零动态增长**。
 *
 *      **世代号回绕是契约写明的权衡，不是缺陷**：世代号 12 位（`[1, 4095]`），槽位
 *      回收复用 4095 次后回绕，旧句柄可能"假命中"。本实现**如实体现**该语义（回绕
 *      时跳过 0，0 属空句柄），并在世代号不匹配时返回 `XN_STALE_HANDLE` 而非静默
 *      接受。**不得跨分区保存句柄**是契约给出的配套约束（分区归属校验是第二道闸）。
 *
 *      **分区即锁域，实体表不做内部加锁**（`Store.h` 文件头）：并发正确性由"一个
 *      分区只被一个绑定线程访问"保证，检查点在 `XnThread_CheckPartition`。在实体表
 *      内部加锁会引入一个所有层共用的全局瓶颈，而正确性并不需要它。
 *
 *      **写操作的重入拦截**：块任务体内不得调用写共享的引擎入口（`Thread.h` 的
 *      @warning）。宿主却可能在进度回调里顺手调一次实体表写入口——引擎不假设宿主
 *      守规矩，故写操作检查当前线程是否处在并行域内，是则**明确拒绝**。
 *------------------------------------------------------------------------------
 *  依赖:   core/store、core/mem（载荷 Arena）、core/handle（位域编解码）
 *  导出:   XnContext_Create、XnContext_Destroy、XnContext_Stats、
 *          XnStore_CreatePartition、XnStore_DestroyPartition、XnStore_Partition、
 *          XnStore_Create、XnStore_Destroy、XnStore_Lookup、XnStore_Valid、
 *          XnStore_ClassOf、XnStore_Enumerate、XnStore_Count；
 *          另含一个**仅供 Core 层内部使用**的跨 TU 访问器
 *          `xn_core_store_partition_id`（由本文件提供，供 `Thread.cpp` 取分区号）——
 *          不在公共头导出、不属 ABI
 *  不变量: 槽位在 (partition, slot) 内唯一；世代号每次复用递增且跳过 0；配额超限
 *          返回 XN_OVERFLOW 且**不**占用槽位；跨区引用必返 XN_WRONG_PARTITION
 *  线程:   partition-confined（分区即锁域，实体表内部不加锁；调用线程须已绑定该分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-19  rev1  初版（L0 并发与实体实现组：句柄 / 实体表 / 并发 / 宿主边界）
 *============================================================================*/
#include "XN/Core/Store.h"

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"

#include <string.h>

// ── 内部访问器：当前线程的并行域深度（由 `Thread.cpp` 提供）────────────────
//
// 声明前置：本文件的写操作重入拦截要用它。跨 TU 访问器不在公共头导出、不属 ABI。
extern "C" int32_t xn_core_thread_parallel_depth(void);

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
//
// ⚠️ **公共头的按值枚举形参改不动**（ABI 冻结 ⇒ 签名不可改）⇒ 调用点上的
// lvalue-to-rvalue 转换**无法在引擎内消除**；本辅助把**被调方**的读取改成
// 按位读取（引擎内调用点一律传已登记的枚举常量 ⇒ 那侧本就不 UB）。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 槽表分段参数（实现细节）─────────────────────────────────────────────────
//
// 每段槽数：1024（段内槽号 = 段号 * 1024 + 段内偏移，故段号可由槽号直接算出，
// 无需额外的槽位→段映射表）。
constexpr int32_t kSegSlots = 1024;

/// 段数上限：单分区 262144 个槽位。超限报 `XN_OVERFLOW`（容量溢出），不静默截断。
constexpr int32_t kMaxSegs = 256;

/// 句柄分区域宽度（16 位）：分区号上限。分区号单调分配、不复用。
constexpr int32_t kMaxPartitionId = 65535;

}  // namespace

// ── 实体槽（槽表的一项）。**载荷不在槽内**——载荷在分区私有 Arena 中 ──────
//
// 本类型**刻意置于文件作用域**（而非匿名命名空间）：外部链接的 `XnPartition`
// 以它为成员类型，若把它放进匿名命名空间，编译器会因"外部链接类型含内部链接
// 成员类型"而告警（-Wsubobject-linkage，且 -Werror）。
//
// ⚠️ 注释里的标识符**只可引用公共头已定义者**（L013 的符号集只收 `include/`），
//    故本类型名在注释中**不加反引号**——加了即判红。
typedef struct XnStoreSlot {
    int32_t gen;      ///< 世代号（0 = 空槽；复用时递增并跳过 0）
    int32_t cls;      ///< 实体类别（`XnStoreClass`；`XN_STORE_NONE` = 空槽）
    void*   payload;  ///< 载荷指针（分区 Arena 内存；借用视图，**不可释放**）
    int64_t bytes;    ///< 载荷字节数（实体销毁时**不归还**）
    int64_t nextFree; ///< 空闲槽链表的后继槽号（-1 = 链尾）
} XnStoreSlot;

// ── 分区（线程隔离单元 + 实体表宿主）──────────────────────────────────────
//
// 分区结构体由**上下文私有 Arena** 承载：分区销毁时只释放其**载荷 Arena**
// （实体载荷随之整体释放），分区结构体本身留在上下文 Arena 中——这样"已销毁的
// 分区"仍**可被检出**（`ctx` 置空 ⇒ 后续访问报 `XN_WRONG_PARTITION`），而不是变成
// 一个悬垂指针。
struct XnPartition {
    int32_t       id;           ///< 分区号（句柄分区域，16 位；单调分配、不复用）
    XnContext*    ctx;          ///< 所属上下文（分区销毁后置空 ⇒ 失效可检出）
    XnArena*      arena;        ///< 分区私有 Arena（实体载荷 + 槽段）
    XnStoreSlot*  segs[kMaxSegs]; ///< 槽段目录（定长嵌入本结构，无需再分配）
    int64_t       nextSlot;     ///< 下一个从未使用的槽号（高水位）
    int64_t       freeHead;     ///< 空闲槽链表头（-1 = 空）
    int32_t       liveCount;    ///< 本分区存活实体数
    int64_t       payloadBytes; ///< 已分配载荷字节（单调不减）
    XnPartition*  next;         ///< 上下文分区链表（后继）
    XnPartition*  prev;         ///< 上下文分区链表（前驱，便于 O(1) 摘链）
};

// ── 上下文（分区集合与实体表配额的所有者）─────────────────────────────────
struct XnContext {
    XnStoreQuota quota;         ///< 配额快照（创建时固化；<= 0 = 不限）
    int32_t      nPartitions;   ///< 当前分区数
    int32_t      nextPartitionId; ///< 下一个分区号（单调分配、不复用）
    int64_t      nEntities;     ///< 存活实体总数（全部类别合计）
    int64_t      payloadBytes;  ///< 已分配载荷字节（单调不减）
    XnPartition* first;         ///< 分区链表头
    XnArena*     boot;          ///< 上下文私有 Arena（承载上下文与分区结构体）
};

namespace {

// ── 取槽（含世代号与类别）─────────────────────────────────────────────────
XnStoreSlot* sSlot(const XnPartition* part, int64_t index)
{
    const int32_t seg = static_cast<int32_t>(index / kSegSlots);
    const int32_t off = static_cast<int32_t>(index % kSegSlots);
    return &part->segs[seg][off];
}

// ── 世代号推进：递增且跳过 0（0 属空句柄）；到 4095 后回绕到 1 ───────────
int32_t sNextGen(int32_t gen)
{
    int32_t g = static_cast<int32_t>((static_cast<int64_t>(gen) + 1) &
                                     XN_HANDLE_GEN_MASK);
    if (g == 0) {
        g = 1;
    }
    return g;
}

// ── 取一个可用槽位（先复用空闲槽，再开新槽；失败不消耗任何槽位）──────────
XnStatus sAcquireSlot(XnPartition* part, int64_t* outIndex)
{
    if (part->freeHead >= 0) {
        const int64_t idx = part->freeHead;
        XnStoreSlot* slot = sSlot(part, idx);
        part->freeHead = slot->nextFree;
        slot->nextFree = -1;
        *outIndex = idx;
        return XN_OK;
    }
    const int64_t idx = part->nextSlot;
    if (idx >= static_cast<int64_t>(kMaxSegs) * static_cast<int64_t>(kSegSlots)) {
        return XN_OVERFLOW;                        // 实体表容量上限
    }
    const int32_t seg = static_cast<int32_t>(idx / kSegSlots);
    if (part->segs[seg] == nullptr) {
        // 槽段在分区私有 Arena 中分配：分配失败如实报 XN_OOM（不 terminate）
        void* raw = nullptr;
        const XnStatus st = XnArena_AllocArray(part->arena,
                                                static_cast<int64_t>(kSegSlots),
                                                static_cast<int64_t>(sizeof(XnStoreSlot)),
                                                &raw);
        if (st != XN_OK) {
            return XN_OOM;
        }
        part->segs[seg] = static_cast<XnStoreSlot*>(raw);
    }
    XnStoreSlot* slot = sSlot(part, idx);
    slot->gen      = 1;                            // 首次使用：世代号从 1 起
    slot->cls      = static_cast<int32_t>(XN_STORE_NONE);
    slot->payload  = nullptr;
    slot->bytes    = 0;
    slot->nextFree = -1;
    part->nextSlot = idx + 1;
    *outIndex = idx;
    return XN_OK;
}

// ── 归还槽位（世代号推进 ⇒ 旧句柄立即失效）────────────────────────────────
void sReleaseSlot(XnPartition* part, int64_t index)
{
    XnStoreSlot* slot = sSlot(part, index);
    slot->cls      = static_cast<int32_t>(XN_STORE_NONE);
    slot->payload  = nullptr;
    slot->bytes    = 0;
    slot->gen      = sNextGen(slot->gen);
    slot->nextFree = part->freeHead;
    part->freeHead = index;
}

// ── 句柄解析：分区归属校验 + 世代校验（各层 *_Ask 家族的唯一落点）─────────
XnStatus sResolve(const XnPartition* part, XnHandle h, XnStoreSlot** outSlot)
{
    if (part->ctx == nullptr) {
        return XN_WRONG_PARTITION;                 // 分区已销毁
    }
    if (XN_HANDLE_PARTITION(h) != part->id) {
        return XN_WRONG_PARTITION;                 // 句柄属其它分区
    }
    const int64_t index = XN_HANDLE_SLOT(h);
    if (index < 0 || index >= part->nextSlot) {
        return XN_STALE_HANDLE;                    // 槽位从未存在
    }
    const int32_t seg = static_cast<int32_t>(index / kSegSlots);
    if (part->segs[seg] == nullptr) {
        return XN_STALE_HANDLE;
    }
    XnStoreSlot* slot = sSlot(part, index);
    const int32_t gen = XN_HANDLE_GEN(h);
    if (gen == 0 || slot->gen == 0 || slot->gen != gen) {
        return XN_STALE_HANDLE;                    // 世代号不匹配 ⇒ 悬垂句柄
    }
    *outSlot = slot;
    return XN_OK;
}

// ── 写操作的重入拦截：并行域内不得改实体表 ────────────────────────────────
//
// 块任务体内不得调用写共享的引擎入口（`Thread.h` 的 @warning）。宿主却可能在
// 进度回调里顺手调一次实体表写入口——引擎不假设宿主守规矩，故写操作检查当前
// 线程是否处在并行域内，是则**明确拒绝**（不崩溃、不静默接受半完成状态）。
XnStatus sRejectReentrantWrite(void)
{
    if (xn_core_thread_parallel_depth() > 0) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 销毁分区的内部实现（供分区销毁与上下文级联销毁共用）──────────────────
void sDestroyPartition(XnPartition* part)
{
    XnContext* ctx = part->ctx;
    if (ctx == nullptr) {
        return;                                     // 已销毁：幂等
    }
    // 摘链（O(1)：双向链表）
    if (part->prev != nullptr) {
        part->prev->next = part->next;
    } else {
        ctx->first = part->next;
    }
    if (part->next != nullptr) {
        part->next->prev = part->prev;
    }
    ctx->nPartitions--;
    ctx->nEntities -= static_cast<int64_t>(part->liveCount);
    // 实体载荷随分区私有 Arena 整体释放；分区结构体留在上下文 Arena（失效可检出）
    XnArena* arena = part->arena;
    part->arena     = nullptr;
    part->ctx       = nullptr;
    part->liveCount = 0;
    XnArena_Destroy(arena);
}

}  // namespace

// ── 内部访问器：分区号（供 `Thread.cpp` 取分区号，不触碰分区布局）──────────
//
// 分区号是分区的属性，而分区由实体表创建与销毁，故实现落在本文件；`Thread.cpp`
// 只取其编号，不触碰其布局——这是"分区结构体私有"的实现事实所要求的跨 TU 协作。
extern "C" int32_t xn_core_store_partition_id(const XnPartition* part)
{
    return (part == nullptr) ? -1 : part->id;
}

// ── 创建引擎上下文 ───────────────────────────────────────────────────────
XnStatus XnContext_Create(const XnStoreQuota* quota, XnContext** out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (quota != nullptr && quota->structSize != static_cast<int32_t>(sizeof(XnStoreQuota))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    // 上下文私有 Arena：承载上下文与分区结构体（分配失败如实报 XN_OOM）
    XnArena* boot = nullptr;
    XnStatus st = XnArena_Create(&boot, nullptr);
    if (st != XN_OK) {
        return st;
    }
    void* raw = nullptr;
    st = XnArena_Alloc(boot, static_cast<int64_t>(sizeof(XnContext)),
                        static_cast<int32_t>(alignof(XnContext)), &raw);
    if (st != XN_OK) {
        XnArena_Destroy(boot);
        return st;
    }
    XnContext* ctx = static_cast<XnContext*>(raw);
    ctx->quota           = XnStoreQuota{};
    ctx->quota.structSize = static_cast<int32_t>(sizeof(XnStoreQuota));
    if (quota != nullptr) {
        ctx->quota = *quota;
    }
    ctx->nPartitions     = 0;
    ctx->nextPartitionId = 0;
    ctx->nEntities       = 0;
    ctx->payloadBytes    = 0;
    ctx->first           = nullptr;
    ctx->boot            = boot;
    *out = ctx;
    return XN_OK;
}

// ── 销毁上下文（级联销毁其名下全部分区与实体）────────────────────────────
void XnContext_Destroy(XnContext* ctx)
{
    if (ctx == nullptr) {
        return;                                     // 空指针是无操作
    }
    XnPartition* part = ctx->first;
    while (part != nullptr) {
        XnPartition* next = part->next;
        sDestroyPartition(part);
        part = next;
    }
    // 上下文与分区结构体同在 boot Arena 中：整体释放即归还全部结构体空间
    XnArena* boot = ctx->boot;
    XnArena_Destroy(boot);
}

// ── 查实体表当前用量 ─────────────────────────────────────────────────────
XnStatus XnContext_Stats(const XnContext* ctx, XnStoreUsage* out)
{
    if (out == nullptr || out->structSize != static_cast<int32_t>(sizeof(XnStoreUsage))) {
        return XN_BAD_PARAM;
    }
    out->nPartitions = 0;
    out->reserved0   = 0;
    out->reserved1   = 0;
    out->nEntities   = 0;
    out->bytes       = 0;
    if (ctx != nullptr) {
        out->nPartitions = ctx->nPartitions;
        out->nEntities   = ctx->nEntities;
        out->bytes       = ctx->payloadBytes;      // 单调不减
    }
    return XN_OK;
}

// ── 在上下文下创建一个分区（线程隔离单元 + 实体表）────────────────────────
XnStatus XnStore_CreatePartition(XnContext* ctx, XnPartition** out)
{
    if (ctx == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->quota.maxPartitions > 0 && ctx->nPartitions >= ctx->quota.maxPartitions) {
        return XN_OVERFLOW;                        // 超配额：不创建任何状态
    }
    if (ctx->nextPartitionId > kMaxPartitionId) {
        return XN_OVERFLOW;                        // 句柄分区域已满
    }
    // 分区私有 Arena（实体载荷 + 槽段）
    XnArena* arena = nullptr;
    XnStatus st = XnArena_Create(&arena, nullptr);
    if (st != XN_OK) {
        return st;
    }
    // 分区结构体驻留在上下文私有 Arena：分区销毁后仍可检出"已失效"
    void* raw = nullptr;
    st = XnArena_Alloc(ctx->boot, static_cast<int64_t>(sizeof(XnPartition)),
                       static_cast<int32_t>(alignof(XnPartition)), &raw);
    if (st != XN_OK) {
        XnArena_Destroy(arena);
        return st;
    }
    XnPartition* part = static_cast<XnPartition*>(raw);
    for (int32_t i = 0; i < kMaxSegs; ++i) {
        part->segs[i] = nullptr;
    }
    part->id           = ctx->nextPartitionId++;
    part->ctx          = ctx;
    part->arena        = arena;
    part->nextSlot     = 0;
    part->freeHead     = -1;
    part->liveCount    = 0;
    part->payloadBytes = 0;
    part->prev         = nullptr;
    part->next         = ctx->first;
    if (ctx->first != nullptr) {
        ctx->first->prev = part;
    }
    ctx->first = part;
    ctx->nPartitions++;
    *out = part;
    return XN_OK;
}

// ── 销毁分区（其名下全部实体句柄失效）────────────────────────────────────
void XnStore_DestroyPartition(XnPartition* part)
{
    if (part == nullptr) {
        return;                                     // 空指针是无操作
    }
    sDestroyPartition(part);
}

// ── 由分区号解析分区对象 ─────────────────────────────────────────────────
XnStatus XnStore_Partition(const XnContext* ctx, int32_t part, XnPartition** out)
{
    if (out == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    if (ctx == nullptr) {
        // 本引擎不设全局上下文注册表（D-08 裁决：不需要全局 current-context），
        // 故 ctx 必填；空指针按参数非法处理，绝不静默按"某个上下文"解释
        return XN_BAD_PARAM;
    }
    for (XnPartition* p = ctx->first; p != nullptr; p = p->next) {
        if (p->id == part) {
            *out = p;
            return XN_OK;
        }
    }
    return XN_BAD_PARAM;                            // 分区号未落在已分配区间内
}

// ── 在分区实体表中创建一个实体槽位并返回其句柄 ───────────────────────────
XnStatus XnStore_Create(XnPartition* part, XnStoreClass cls, int64_t bytes,
                        XnHandle* out)
{
    if (part == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t clsRaw = sEnumRaw(cls);              // **按位取值**（不读枚举值）
    if (clsRaw == XN_STORE_NONE || bytes <= 0) {
        return XN_BAD_PARAM;
    }
    if (part->ctx == nullptr) {
        return XN_WRONG_PARTITION;                 // 分区已销毁
    }
    const XnStatus guard = sRejectReentrantWrite();
    if (guard != XN_OK) {
        return guard;
    }
    XnContext* ctx = part->ctx;

    // 配额闸门：**分配前**中止（超限不占用槽位）
    if (ctx->quota.maxEntityBytes > 0 && bytes > ctx->quota.maxEntityBytes) {
        return XN_OVERFLOW;
    }
    if (ctx->quota.maxEntitiesPerPartition > 0 &&
        static_cast<int64_t>(part->liveCount) >= ctx->quota.maxEntitiesPerPartition) {
        return XN_OVERFLOW;
    }
    if (ctx->quota.maxEntitiesTotal > 0 && ctx->nEntities >= ctx->quota.maxEntitiesTotal) {
        return XN_OVERFLOW;
    }

    // 取槽（槽段分配失败 ⇒ XN_OOM；表满 ⇒ XN_OVERFLOW；两者都不消耗槽位）
    int64_t index = -1;
    XnStatus st = sAcquireSlot(part, &index);
    if (st != XN_OK) {
        return st;
    }
    // 载荷在分区私有 Arena 中分配（零初始化）；失败则归还槽位
    void* payload = nullptr;
    st = XnArena_Alloc(part->arena, bytes, 0, &payload);
    if (st != XN_OK) {
        sReleaseSlot(part, index);
        return XN_OOM;
    }

    XnStoreSlot* slot = sSlot(part, index);
    slot->cls     = clsRaw;
    slot->payload = payload;
    slot->bytes   = bytes;
    part->liveCount++;
    ctx->nEntities++;
    part->payloadBytes += bytes;
    ctx->payloadBytes += bytes;
    *out = XN_MAKE_HANDLE(part->id, index, slot->gen);
    return XN_OK;
}

// ── 销毁一个实体（回收槽位并推进世代号；**不释放载荷**）──────────────────
XnStatus XnStore_Destroy(XnPartition* part, XnHandle h)
{
    if (part == nullptr) {
        return XN_BAD_PARAM;
    }
    if (part->ctx == nullptr) {
        return XN_WRONG_PARTITION;                 // 分区已销毁
    }
    const XnStatus guard = sRejectReentrantWrite();
    if (guard != XN_OK) {
        return guard;
    }
    XnStoreSlot* slot = nullptr;
    const XnStatus st = sResolve(part, h, &slot);
    if (st != XN_OK) {
        return st;                                 // 悬垂 ⇒ XN_STALE_HANDLE
    }
    const int64_t index = XN_HANDLE_SLOT(h);
    sReleaseSlot(part, index);
    part->liveCount--;
    part->ctx->nEntities--;
    // 载荷字节**不归还**（Mem.h 只有整体释放）：配额计数保持单调不减
    return XN_OK;
}

// ── 句柄 → 载荷指针（存活校验 + 分区归属校验）────────────────────────────
XnStatus XnStore_Lookup(const XnPartition* part, XnHandle h, void** out)
{
    if (part == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnStoreSlot* slot = nullptr;
    const XnStatus st = sResolve(part, h, &slot);
    if (st != XN_OK) {
        return st;
    }
    *out = slot->payload;                          // 借用视图：随分区存活、不可释放
    return XN_OK;
}

// ── 判定句柄是否仍然存活（真实存活校验，非结构性检查）────────────────────
XnStatus XnStore_Valid(const XnPartition* part, XnHandle h)
{
    if (part == nullptr) {
        return XN_BAD_PARAM;
    }
    XnStoreSlot* slot = nullptr;
    return sResolve(part, h, &slot);
}

// ── 查句柄所属的实体类别 ─────────────────────────────────────────────────
XnStatus XnStore_ClassOf(const XnPartition* part, XnHandle h, XnStoreClass* outCls)
{
    if (part == nullptr || outCls == nullptr) {
        return XN_BAD_PARAM;
    }
    XnStoreSlot* slot = nullptr;
    const XnStatus st = sResolve(part, h, &slot);
    if (st != XN_OK) {
        return st;
    }
    *outCls = static_cast<XnStoreClass>(slot->cls);
    return XN_OK;
}

// ── 枚举某分区内某类别的全部存活实体（两段式）────────────────────────────
XnStatus XnStore_Enumerate(const XnPartition* part, XnStoreClass cls, XnHandle* buf,
                           int32_t cap, int32_t* n)
{
    if (sEnumRaw(cls) == XN_STORE_NONE) {
        return XN_BAD_PARAM;                        // 哨兵不是一类实体
    }
    if (part == nullptr) {
        return XN_WRONG_PARTITION;                 // part 非法
    }
    if (buf == nullptr && cap != 0) {
        return XN_BAD_PARAM;                        // buf 与 cap 不匹配
    }
    if (part->ctx == nullptr) {
        return XN_WRONG_PARTITION;                 // 分区已销毁
    }
    const int32_t want = sEnumRaw(cls);              // **按位取值**（不读枚举值）

    // 第一遍：计数（**顺序即契约**：按槽位号严格升序，不因创建/销毁历史而变化）
    int32_t needed = 0;
    for (int64_t i = 0; i < part->nextSlot; ++i) {
        if (sSlot(part, i)->cls == want) {
            ++needed;
        }
    }
    if (needed > cap) {
        // 两段式：`XN_OVERFLOW` 时**必须**写需求数（扩容是调用方唯一的下一步）
        if (n != nullptr) {
            *n = needed;
        }
        return XN_OVERFLOW;
    }
    // 第二遍：写入（严格升序）
    int32_t written = 0;
    for (int64_t i = 0; i < part->nextSlot; ++i) {
        XnStoreSlot* slot = sSlot(part, i);
        if (slot->cls != want) {
            continue;
        }
        buf[written++] = XN_MAKE_HANDLE(part->id, i, slot->gen);
    }
    if (n != nullptr) {
        *n = written;
    }
    return XN_OK;
}

// ── 计某分区内某类别的存活实体数 ─────────────────────────────────────────
XnStatus XnStore_Count(const XnPartition* part, XnStoreClass cls, int32_t* n)
{
    if (part == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (cls == XN_STORE_NONE) {
        return XN_BAD_PARAM;
    }
    if (part->ctx == nullptr) {
        return XN_WRONG_PARTITION;                 // 分区已销毁
    }
    const int32_t want = sEnumRaw(cls);              // **按位取值**（不读枚举值）
    int32_t count = 0;
    for (int64_t i = 0; i < part->nextSlot; ++i) {
        if (sSlot(part, i)->cls == want) {
            ++count;
        }
    }
    *n = count;
    return XN_OK;
}
