/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Thread.cpp
 *  模块:   core（L0 底座） / thread（分区隔离、确定性并行与取消检查点）
 *  职责:   分区绑定语义、固定分块的确定性并行原语与取消检查点的实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **并行不得改变结果，哪怕一个 bit**（`00 篇 §1` P6）。浮点加法不满足结合律，
 *      而"按完成顺序累加"或"归约树"会让归约次序随调度漂移——同一条刀路两次运行
 *      得到两个都"对"却不相等的工时与体积，后果是黄金快照随机失效。
 *
 *      **本文件如何兑现 P6（三条硬约束，缺一条则确定性即破）**：
 *
 *      ① **块边界是 `(total, chunkSize)` 的纯函数**。`XnThread_PlanChunks` 只做
 *         整数上取整除法，**不读线程数、不读机器负载、不读运行时刻**。块区间由
 *         `sChunkRange` 统一计算（`XnThread_ChunkRange` 与执行循环共用同一实现，
 *         杜绝"两处公式"这类经典漂移源）。线程数只决定"**谁做哪块**"，绝不决定
 *         "**块在哪**"。
 *
 *      ② **明确拒绝动态切块与 work-stealing**。执行循环从一条**固定的**块序列上
 *         取号（原子游标只决定"哪个线程领到哪一块已存在的块"，不新增、不合并、
 *         不切分块），因此**块集合在任何调度下都相同**。真正的 work-stealing 会
 *         按负载切分任务，让边界随负载漂移 ⇒ 破坏逐位一致，故本文件不提供该能力，
 *         也不提供任何可让调用方改变块边界的入口。
 *
 *      ③ **归约只提供"按块序号严格递增的单线程累加"**。`XnThread_ReduceDoubles` /
 *         `XnThread_SumInt64` 按块序号 0,1,2,... 在调用线程内顺序累加，**刻意不提供
 *         通用 `void*` 归约回调**——通用回调会把"归约次序"重新变成调用方自觉的
 *         约定，确定性就无法在契约层强制。块完成次序不保证，但完成次序**不参与**
 *         任何数值结果。
 *
 *      **线程库的选择**：公共头零线程库依赖（`Thread.h` 文件头），线程如何创建是
 *      实现细节。本文件用**标准库 `std::thread`**（与同族 XK 实现同款）：核心代码
 *      必须可移植到 MSVC（`cmake/XNPlatform.cmake` 的平台审计："核心代码必须可移植
 *      到 MSVC……Linux CI 会绿、Windows CI 才炸"），故**不用 POSIX 专有的 pthread**。
 *      **`-fno-exceptions` 的现实约束**：`std::thread` 的构造失败会走 `std::terminate`
 *      （不可捕获、不可恢复），故并发度由本文件的 `kMaxWorkers` 上限约束（64）。
 *      该失败**不改变任何结果**：块集合与归约次序只由分块计划决定，线程数只决定
 *      "谁做哪块"——这正是确定性并行的设计红利。
 *
 *      **取消破坏确定性**：被取消的阶段产物一律作废。引擎**不代为清理**已写槽位
 *      （槽的所有权在调用方），但**不写** `*opts->nUsed`——调用方据此知道结果
 *      不完整、必须丢弃（半截残料会让下一道工序误判"前刀已到" = 静默过切）。
 *
 *      **槽位资源契约由本层校验（rev2）**：`XnParallelOpts` 的 `slotBytes`（每块
 *      输出槽字节数）、`slots`（调用方预分配的块输出数组）、`capSlots`（数组可容纳
 *      的槽数）三项合起来是**调用方对引擎的资源承诺**：`capSlots >= plan->nChunks`
 *      且每块一块 `slotBytes` 字节的槽。此前这三项**只被声明、从未被消费** ⇒
 *      调用方给出与任务体实际写入方式矛盾的组合时（无槽却给数组 / 有槽却无数组 /
 *      声明容量却无数组），引擎照常派发任务体 ⇒ 任务体按错误假设写槽 ⇒ 越界写。
 *      本层据此**校验契约并报错**（只报错，**不修正、不裁剪**）：
 *      ① `slotBytes < 0` ⇒ 非法；② `slotBytes == 0`（= 任务无输出槽）却给了
 *      槽数组 ⇒ 矛盾；③ `slotBytes > 0`（= 每块有输出槽）却没给槽数组 ⇒ 矛盾；
 *      ④ `capSlots < nChunks` ⇒ `XN_OVERFLOW` 并写出需求槽数（既有行为，不做
 *      部分执行）。**"任务无输出槽"模式**（`slotBytes == 0` + `slots == NULL`）
 *      仍然可用：此时 `capSlots` 只是"容量声明"，不指向任何数组。
 *
 *      **槽位数据通道（rev3，已按裁决落地）**：`XnChunkTask` 的签名是
 *      `(chunkIndex, begin, end, user)`——**没有槽位参数** ⇒ 引擎**无从**把
 *      "每块自己的那一块输出槽"交给任务体（任务体只能经 `user` 自带基址，
 *      如 bench 的做法）。**依据**：D-85/T1 与 D-89 ① 裁决——**只追加**新入口
 *      `XnThread_RunChunksInto(plan, opts, taskInto, user)`，其任务体
 *      `XnChunkSlotTask` 多带一个 `void* slot` 入参，值 = **本块专属**的
 *      `slots + chunkIndex * slotBytes`；**旧入口与旧 typedef 一字未改**
 *      （只追加 ⇒ ABI 不破，D-38）。**处置**：本文件据此把 `slots` /
 *      `slotBytes` 从"只被校验的资源契约"升格为**真正的数据通道**——新入口把
 *      每块的专属槽指针交给任务体；块 i 与块 j 的槽地址相差 `slotBytes`、
 *      互不重叠 ⇒ 并行写不同块**不构成竞态**。**待裁**：无（"`XnChunkTask`
 *      增参数"那条路已被裁决否决：改签名 ⇒ ABI 破坏 ⇒ 版本递增，且全部调用方
 *      与任务体须同步改）。
 *      **反向风险（保留的校验）**：`slotBytes == 0` 与"给了槽数组"仍被判为矛盾，
 *      若既有调用方把 `slotBytes` 留 0 却仍传了数组，将被判 `XN_BAD_PARAM`——这是
 *      **契约歧义的暴露**，不是行为退化（全树调用方仅 bench 一处，已核对一致）。
 *------------------------------------------------------------------------------
 *  依赖:   core/thread、core/host（取消来源）
 *  导出:   XnThread_PartitionId、XnThread_CheckPartition、XnThread_Bind、
 *          XnThread_Unbind、XnThread_Current、XnThread_PlanChunks、
 *          XnThread_ChunkRange、XnThread_RunChunks、XnThread_ReduceDoubles、
 *          XnThread_SumInt64、XnThread_CheckCancel、XnThread_RunChunksInto；
 *          另含两个**仅供 Core 层内部使用**的跨 TU 访问器
 *          （`xn_core_store_partition_id` 由 `Store.cpp` 提供、
 *          `xn_core_thread_parallel_depth` 由本文件提供）——不在公共头导出、不属 ABI
 *  不变量: 块边界只由 (total, chunkSize) 决定；归约按块序号严格递增；跨区引用必返
 *          XN_WRONG_PARTITION；被取消的阶段不写 nUsed（产物一律作废）；槽位契约
 *          不自洽（有槽无数组 / 无槽有数组 / 容量与数组不符）必返 XN_BAD_PARAM
 *          或 XN_OVERFLOW（只报错，不修正）；带槽入口给每块**专属**槽且槽间不重叠
 *  线程:   partition-confined（绑定状态为线程局部；并行域内块间无共享写）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L0 并发与实体实现组：句柄 / 实体表 / 并发 / 宿主边界）
 *      2026-10-20  rev2  **槽位资源契约兑现**（D-61 死选项组 W43）：`slotBytes` /
 *                    `slots` / `capSlots` 由"只声明不消费"改为**契约校验**——不自洽
 *                    的组合一律报 `XN_BAD_PARAM`（容量不足仍报 `XN_OVERFLOW` 并写
 *                    需求槽数）；签名缺口（任务体拿不到自己的输出槽）如实登记待裁
 *      2026-10-20  rev3  **只追加**带槽新入口 `XnThread_RunChunksInto`（D-89 ①）：
 *                    任务体拿到**本块专属**的输出槽 ⇒ `slots` / `slotBytes` 从
 *                    "资源契约"升格为**数据通道**；两个入口共用同一执行核
 *                    （块边界 / 取消检查点 / 容量契约 / 归约纪律完全一致），
 *                    旧入口 `XnThread_RunChunks` 行为**逐位不变**
 *============================================================================*/
#include "XN/Core/Thread.h"

#include "XN/Core/Host.h"

#include <atomic>
#include <stdint.h>
#include <thread>

namespace {

// ── 线程局部状态：当前绑定分区 + 并行域嵌套深度 ───────────────────────────
//
// 绑定是**线程局部**的：宿主开 N 个工作线程、各自绑定一个分区，即得到 N 个互不可
// 见的实体域（"分区即锁域"，实体表内部因此不需要加锁——见 `Store.h` 文件头）。
thread_local XnPartition* t_boundPartition = nullptr;

/// 当前线程所处的并行域深度（> 0 = 正在某个并行域内）。
thread_local int32_t t_parallelDepth = 0;

/// 并行域内的工作线程数上限（实现细节：超过部分退化为更少线程，**结果不变**）。
constexpr int32_t kMaxWorkers = 64;

/// 单块任务上下文（并行域的共享状态；只含"块在哪"与取消标志，不含块边界）。
struct XnChunkJob {
    const XnChunkPlan* plan;      ///< 分块计划（只读；块边界的唯一来源）
    XnChunkTask task;             ///< 旧任务体（非空 ⇒ 旧路径；每块调用一次）
    XnChunkSlotTask taskInto;     ///< 新任务体（非空 ⇒ 带槽路径；多带本块专属槽）
    void* user;                   ///< 调用方上下文（原样回传）
    int32_t partition;            ///< 归属分区号（< 0 = 不做取消检查）
    char* slotBase;               ///< 槽数组基址（NULL = 本次无输出槽）
    int32_t slotBytes;            ///< 每块槽字节数（<= 0 = 本次无输出槽）
    std::atomic<int32_t> cursor;  ///< 下一个待取块号（只决定"谁做哪块"）
    std::atomic<int32_t> cancelled; ///< 取消标志（非 0 = 已请求取消）
};

// ── 块区间：纯整数，与并行度无关 ─────────────────────────────────────────
//
// **本文件唯一的块边界公式**：`XnThread_ChunkRange` 与并行执行循环共用它，
// 杜绝"两处公式各自演化"这类确定性漂移源。区间为半开区间 [begin, end)。
void sChunkRange(const XnChunkPlan* plan, int32_t chunkIndex, int32_t* begin,
                 int32_t* end)
{
    const int64_t b = static_cast<int64_t>(chunkIndex) *
                      static_cast<int64_t>(plan->chunkSize);
    const int64_t limit = static_cast<int64_t>(plan->total);
    const int64_t e = (b + static_cast<int64_t>(plan->chunkSize) < limit)
                          ? (b + static_cast<int64_t>(plan->chunkSize))
                          : limit;
    *begin = static_cast<int32_t>(b);
    *end = static_cast<int32_t>(e);
}

// ── 块槽定位：本块**专属**的输出槽（块 i 与块 j 的槽互不重叠）─────────────
//
// 槽地址 = `slots + chunkIndex * slotBytes`：块 i 与块 j 的地址相差 `slotBytes`
// 字节 ⇒ 并行写不同块**不构成竞态**。这正是"给所有块同一个指针"的反面：共享
// 一个指针 ⇒ 并行写同一块 ⇒ 竞态 ⇒ 结果依赖调度（P6 即破）。
// 偏移用 64 位算：`chunkIndex * slotBytes` 的两个因子都是调用方给的，极端组合
// 会在 32 位乘法里溢出（溢出即写到别的块或越界 ⇒ 静默的错块结果）。
void* sSlotFor(const XnChunkJob* job, int32_t chunkIndex)
{
    if (job->slotBase == nullptr || job->slotBytes <= 0) {
        return nullptr;                              // 本次无输出槽：任务体不得写
    }
    const int64_t off = static_cast<int64_t>(chunkIndex) *
                        static_cast<int64_t>(job->slotBytes);
    return static_cast<void*>(job->slotBase + off);
}

// ── 执行循环：从固定的块序列上取号，逐块调用任务体 ───────────────────────
//
// 原子游标**只决定哪个线程领到哪一块**——块集合由计划固定，取号过程不新增、不
// 合并、不切分块，故"块在哪"与"谁做哪块"彻底解耦。块完成次序不保证，但完成
// 次序**不参与**任何数值结果（归约一律在任务返回后按块序号递增执行）。
void sRunChunks(XnChunkJob* job)
{
    const int32_t nChunks = job->plan->nChunks;
    t_parallelDepth++;
    for (;;) {
        const int32_t idx = job->cursor.fetch_add(1, std::memory_order_relaxed);
        if (idx >= nChunks) {
            break;
        }
        if (job->cancelled.load(std::memory_order_relaxed) != 0) {
            break;                                  // 已被取消：不再领新块
        }
        // 取消检查点：块间检查（分区号取自 opts->partition；< 0 表示不检查）
        if (job->partition >= 0 &&
            XnThread_CheckCancel(job->partition) == XN_CANCELLED) {
            job->cancelled.store(1, std::memory_order_relaxed);
            break;
        }
        int32_t begin = 0;
        int32_t end = 0;
        sChunkRange(job->plan, idx, &begin, &end);
        if (job->taskInto != nullptr) {
            // 带槽路径：交给任务体的是**本块专属**的槽（`slots + idx * slotBytes`）
            job->taskInto(idx, begin, end, sSlotFor(job, idx), job->user);
        } else {
            job->task(idx, begin, end, job->user);
        }
    }
    t_parallelDepth--;
}

// ── 工作线程入口：与调用线程跑同一个执行循环 ─────────────────────────────
void sChunkWorker(void* arg)
{
    XnChunkJob* job = static_cast<XnChunkJob*>(arg);
    sRunChunks(job);
}

// ── 执行核：两个入口共用（块边界 / 取消检查点 / 容量契约 / 归约纪律同源）──
//
// `legacyTask` 与 `intoTask` **恰有一个非空**：非空者决定任务体形态，其余全是
// 同一段代码。旧入口 `XnThread_RunChunks` 由此**逐位不变**（同一循环、同一取号、
// 同一容量校验、同一取消语义）——"只追加"要的真追加，不许顺手改旧行为。
// ⚠️ 容量不足时**不做部分执行**：不调用任何任务体、不写任何槽，只报需求数
//    （`XN_OVERFLOW` 是唯一允许写 `*opts->nUsed` 的失败，见文件头）。
XnStatus sRunChunksCore(const XnChunkPlan* plan, const XnParallelOpts* opts,
                        XnChunkTask legacyTask, XnChunkSlotTask intoTask, void* user)
{
    if (plan == nullptr || (legacyTask == nullptr && intoTask == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (plan->structSize != static_cast<int32_t>(sizeof(XnChunkPlan))) {
        return XN_BAD_PARAM;
    }

    int32_t nThreads  = 1;
    int32_t partition = -1;
    char*   slotBase  = nullptr;
    int32_t slotBytes = 0;
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnParallelOpts))) {
            return XN_BAD_PARAM;
        }
        // ── 槽位资源契约（rev2）：`slotBytes` / `slots` / `capSlots` 真的被消费 ──
        //
        // 这三项是**调用方对引擎的资源承诺**（见文件头"槽位资源契约由本层校验"）。
        // 本层只**校验并报错**，绝不修正、绝不裁剪（`00 篇` §1 P3：不自动修正）。
        if (opts->slotBytes < 0) {
            return XN_BAD_PARAM;                    // 负的槽字节数：非法
        }
        if ((opts->slotBytes == 0) && (opts->slots != nullptr)) {
            // `slotBytes == 0` = 任务无输出槽（头注），却给了槽数组 ⇒ 契约矛盾
            return XN_BAD_PARAM;
        }
        if ((opts->slotBytes > 0) && (opts->slots == nullptr)) {
            // 每块有输出槽（`slotBytes > 0`），却没有槽数组 ⇒ 任务体无处可写
            return XN_BAD_PARAM;
        }
        if (opts->capSlots < plan->nChunks) {
            // 容量不足：**不做部分执行**（不调用任何任务体、不写任何槽），只报需求数
            if (opts->nUsed != nullptr) {
                *opts->nUsed = plan->nChunks;
            }
            return XN_OVERFLOW;
        }
        nThreads  = opts->nThreads;
        partition = opts->partition;
        // 带槽路径的数据通道：基址与槽长交给任务体定位"本块专属"的那一格
        slotBase  = static_cast<char*>(opts->slots);
        slotBytes = opts->slotBytes;
    }

    // 同线程重入保护：并行域内不得再开并行域（宿主回调里再调引擎 API 属此列）
    if (t_parallelDepth > 0) {
        return XN_BAD_PARAM;
    }
    if (plan->nChunks <= 0) {
        if (opts != nullptr && opts->nUsed != nullptr) {
            *opts->nUsed = 0;
        }
        return XN_OK;
    }

    XnChunkJob job;
    job.plan      = plan;
    job.task      = legacyTask;
    job.taskInto  = intoTask;
    job.user      = user;
    job.partition = partition;
    job.slotBase  = slotBase;
    job.slotBytes = slotBytes;
    job.cursor.store(0, std::memory_order_relaxed);
    job.cancelled.store(0, std::memory_order_relaxed);

    // 线程数只决定"谁做哪块"：工作线程数 = 建议并行度 - 1（调用线程也参与）
    int32_t workers = nThreads - 1;
    if (workers < 0) {
        workers = 0;
    }
    if (workers > plan->nChunks - 1) {
        workers = plan->nChunks - 1;                // 每块至多一个线程
    }
    if (workers > kMaxWorkers) {
        workers = kMaxWorkers;
    }

    // 工作线程数组：默认构造（非 joinable），无动态分配、无异常
    std::thread threads[kMaxWorkers];
    for (int32_t i = 0; i < workers; ++i) {
        threads[i] = std::thread(sChunkWorker, &job);
    }

    sRunChunks(&job);                               // 调用线程同样参与

    for (int32_t i = 0; i < workers; ++i) {
        if (threads[i].joinable()) {
            threads[i].join();                     // 必须汇合：否则工作线程访问已失效的栈
        }
    }
    if (job.cancelled.load(std::memory_order_relaxed) != 0) {
        // 被取消：产物一律作废 ⇒ **不写** nUsed（调用方据"未写"判定结果不完整）
        return XN_CANCELLED;
    }
    if (opts != nullptr && opts->nUsed != nullptr) {
        *opts->nUsed = plan->nChunks;
    }
    return XN_OK;
}

}  // namespace

// ── 内部访问器：分区号（由 `Store.cpp` 提供实现，分区结构体归实体表所有）──
//
// 跨 TU 访问器只解决"分区结构体私有"这一实现事实：分区号是分区的属性，而分区由
// 实体表创建与销毁，故实现落在 `Store.cpp`；本文件只取其编号，不触碰其布局。
extern "C" int32_t xn_core_store_partition_id(const XnPartition* part);

// ── 内部访问器：当前线程的并行域深度（供 `Store.cpp` 的写操作重入拦截）────
extern "C" int32_t xn_core_thread_parallel_depth(void)
{
    return t_parallelDepth;
}

// ── 取分区号 ─────────────────────────────────────────────────────────────
XnStatus XnThread_PartitionId(const XnPartition* part, int32_t* outId)
{
    if (part == nullptr || outId == nullptr) {
        return XN_BAD_PARAM;
    }
    *outId = xn_core_store_partition_id(part);
    return XN_OK;
}

// ── 跨区引用校验（各层入口的 XN_WRONG_PARTITION 由此兑现）────────────────
XnStatus XnThread_CheckPartition(const XnPartition* part, int32_t refPart)
{
    if (part == nullptr) {
        return XN_BAD_PARAM;
    }
    if (xn_core_store_partition_id(part) != refPart) {
        return XN_WRONG_PARTITION;
    }
    return XN_OK;
}

// ── 绑定当前线程的分区（幂等；换绑等价于隐式解绑后绑定）──────────────────
XnStatus XnThread_Bind(XnPartition* part)
{
    if (part == nullptr) {
        return XN_BAD_PARAM;
    }
    t_boundPartition = part;
    return XN_OK;
}

// ── 解绑当前线程的分区（幂等）────────────────────────────────────────────
XnStatus XnThread_Unbind(void)
{
    t_boundPartition = nullptr;
    return XN_OK;
}

// ── 取当前线程绑定的分区（未绑定时写 NULL，不算失败）────────────────────
XnStatus XnThread_Current(XnPartition** out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    *out = t_boundPartition;
    return XN_OK;
}

// ── 计算确定性分块计划（(total, chunkSize) 的纯整数函数）─────────────────
XnStatus XnThread_PlanChunks(int32_t total, int32_t chunkSize, XnChunkPlan* plan)
{
    if (plan == nullptr || chunkSize <= 0 || total < 0) {
        return XN_BAD_PARAM;
    }
    if (plan->structSize != static_cast<int32_t>(sizeof(XnChunkPlan))) {
        return XN_BAD_PARAM;
    }
    // 纯整数上取整除法：与线程数、机器负载、运行时刻全都无关
    const int64_t n = (static_cast<int64_t>(total) + static_cast<int64_t>(chunkSize) -
                       1) / static_cast<int64_t>(chunkSize);
    if (n > static_cast<int64_t>(INT32_MAX)) {
        return XN_OVERFLOW;
    }
    plan->structSize = static_cast<int32_t>(sizeof(XnChunkPlan));
    plan->total      = total;
    plan->chunkSize  = chunkSize;
    plan->nChunks    = static_cast<int32_t>(n);
    plan->maxChunk   = chunkSize;
    plan->reserved0  = 0;
    return XN_OK;
}

// ── 取块区间（半开区间 [begin, end)）─────────────────────────────────────
XnStatus XnThread_ChunkRange(const XnChunkPlan* plan, int32_t chunkIndex,
                             int32_t* begin, int32_t* end)
{
    if (plan == nullptr || begin == nullptr || end == nullptr) {
        return XN_BAD_PARAM;
    }
    if (plan->structSize != static_cast<int32_t>(sizeof(XnChunkPlan))) {
        return XN_BAD_PARAM;
    }
    if (chunkIndex < 0 || chunkIndex >= plan->nChunks) {
        return XN_BAD_PARAM;
    }
    sChunkRange(plan, chunkIndex, begin, end);
    return XN_OK;
}

// ── 执行只读并行阶段（逐块写出结果槽）────────────────────────────────────
XnStatus XnThread_RunChunks(const XnChunkPlan* plan, const XnParallelOpts* opts,
                            XnChunkTask task, void* user)
{
    return sRunChunksCore(plan, opts, task, nullptr, user);
}

// ── 执行只读并行阶段（把**本块专属**的输出槽交给任务体）────────────────────
//
// D-89 ①：**只追加**的新入口。旧入口 `XnThread_RunChunks` 与旧任务体
// `XnChunkTask` 一字未改（⇒ ABI 不破）；本入口与旧入口共用同一执行核，差别
// 仅在于任务体多拿到一个 `void* slot`——其值是 `slots + chunkIndex * slotBytes`，
// 即**本块专属**的那一格（块间不重叠 ⇒ 并行写不同块不构成竞态）。
XnStatus XnThread_RunChunksInto(const XnChunkPlan* plan, const XnParallelOpts* opts,
                                XnChunkSlotTask task, void* user)
{
    return sRunChunksCore(plan, opts, nullptr, task, user);
}

// ── 归约：按块序号严格递增的单线程累加（浮点）─────────────────────────────
XnStatus XnThread_ReduceDoubles(const double* chunks, int32_t nChunks, double* out)
{
    if (chunks == nullptr || out == nullptr || nChunks < 1) {
        return XN_BAD_PARAM;
    }
    double acc = 0.0;
    for (int32_t i = 0; i < nChunks; ++i) {
        acc += chunks[i];                           // 严格按块序号递增，不按完成顺序
    }
    *out = acc;                                     // NaN/发散如实返回，不做补偿
    return XN_OK;
}

// ── 归约：按块序号严格递增的单线程累加（整型计数）────────────────────────
XnStatus XnThread_SumInt64(const int64_t* chunks, int32_t nChunks, int64_t* out)
{
    if (chunks == nullptr || out == nullptr || nChunks < 1) {
        return XN_BAD_PARAM;
    }
    // 以无符号累加：溢出即模 2^64 回绕（避免有符号溢出的未定义行为）
    uint64_t acc = 0;
    for (int32_t i = 0; i < nChunks; ++i) {
        acc += static_cast<uint64_t>(chunks[i]);
    }
    *out = static_cast<int64_t>(acc);
    return XN_OK;
}

// ── 取消检查点（长耗时循环体内的中止询问点）──────────────────────────────
XnStatus XnThread_CheckCancel(int32_t part)
{
    if (part < 0) {
        return XN_OK;                               // 不检查：恒未取消
    }
    int32_t requested = 0;
    if (XnHost_IsCancelRequested(&requested) != XN_OK) {
        return XN_OK;                               // 询问失败不误判为取消
    }
    return (requested != 0) ? XN_CANCELLED : XN_OK;
}
