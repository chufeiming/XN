/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Thread.h
 *  模块:   core（L0 底座） / thread（分区隔离、确定性并行与取消检查点）
 *  职责:   Partition 线程隔离语义、固定分块与稳定归约的确定性并行原语、取消检查点
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **并行不得改变结果，哪怕一个 bit**（`00 篇 §1` P6、`01 篇 §8` "确定性输出"）。
 *      浮点加法**不满足结合律**：(a+b)+c ≠ a+(b+c)，末位差异可达 1 ulp；而"按完成
 *      顺序累加"或"归约树"这类常见写法会让**归约次序随调度漂移**，于是同一条刀路两次
 *      运行得到两个都"对"却不相等的工时与体积。后果不是精度小瑕疵，而是**G6 黄金快照
 *      与性能基线随机失效**——不可复现的回归比慢 3 倍更糟，因为它让每次失败都像新问题。
 *
 *      **因此本头刻意不提供 `for(parallel)`，只提供"固定分块 + 固定归约顺序"两步**：
 *      ① `XnThread_PlanChunks` 把序列切成**与并行度无关**的固定块——块边界是
 *      `(total, chunkSize)` 的纯函数，线程数只决定"谁做哪块"，不决定"块在哪"；
 *      ② `XnThread_ReduceDoubles` / `XnThread_SumInt64` 按**块序号严格递增**、在调用线程
 *      内单线程累加，刻意**不提供无序归约树**。二者合起来才兑现 P6：同一 `chunkSize`
 *      下并行度 1..N 的结果逐位一致。
 *
 *      **诚实划定"逐位一致"的边界**：一致是与**同一分块计划串行执行**的结果一致，
 *      而非与"任意另一种求和次序"一致——`chunkSize` 一变，加法结合方式就变，末位可能
 *      漂移。故 `chunkSize` 是**可复现性契约的一部分**（同一条刀路必须固定它，并随黄金
 *      快照一并记录）；它是纯整数上取整运算，不受编译期浮点模式影响（浮点求值一致性
 *      另由 `01 篇 §8` 的 `-ffp-model` 一致保证）。
 *
 *      **公共头零线程库依赖**（`00 篇` ADR-7、`01 篇 §8` 零第三方运行时依赖）：本头
 *      **禁止**出现 `std::thread` / `std::mutex` / `std::atomic`。对外只暴露
 *      `XnChunkTask` 回调与不透明分区标识——**工作线程如何创建、线程池如何复用、锁如何
 *      获取全是实现细节**。这样引擎能在任意宿主上以任意线程策略实现，而宿主无需知道线程
 *      拓扑、ABI 也不因线程库换代而变动。
 *
 *      **并行域只用于只读阶段**：每块只写自己那一个输出槽（`opts->slots[chunkIndex]`），
 *      块间无共享写、无跨块写、无锁。**写共享阶段（残料模型就地更新、实体表增删）一律
 *      不得并行化**——它同时破坏 P6 与并发安全（`01 篇 §8` 并发安全项）。分区内的跨区
 *      引用由 `XnThread_CheckPartition` 在入口拦截，返回 `XN_WRONG_PARTITION`。
 *
 *      **两个执行入口，一个并行语义**（D-89 ①）：`XnThread_RunChunks`（旧）与
 *      `XnThread_RunChunksInto`（新，只追加）**块边界、取消检查点、容量契约、
 *      归约纪律完全一致**，唯一差别是**任务体能否拿到自己的输出槽**：旧任务体
 *      `XnChunkTask` 的签名里没有槽参数（**一字未改**），新任务体 `XnChunkSlotTask`
 *      多带一个 `void* slot`，其值是**本块专属**的
 *      `slots + chunkIndex * slotBytes`（不是共享的同一块 ⇒ 并行写不同块不构成竞态）。
 *      旧入口保留的意义在于**不破 ABI**（D-38「只追加不重排」）：既有调用方与既有
 *      二进制继续可用，迁移是**逐个调用点**的事，不是全树一次切换。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/host（同层向下：取消来源由宿主回调提供，无环）
 *  导出:   XnPartition、XnChunkPlan、XnParallelOpts、XnChunkTask、
 *          XnThread_PartitionId、XnThread_CheckPartition、XnThread_Bind、
 *          XnThread_Unbind、XnThread_Current、XnThread_PlanChunks、
 *          XnThread_ChunkRange、XnThread_RunChunks、XnThread_ReduceDoubles、
 *          XnThread_SumInt64、XnThread_CheckCancel、XnChunkSlotTask、
 *          XnThread_RunChunksInto
 *  不变量: 块边界是 (total, chunkSize) 的纯函数，与并行度无关；归约按块序号严格递增
 *          单线程累加；跨区引用必返 XN_WRONG_PARTITION；取消后已写槽位内容无效；
 *          带槽入口给每块**专属**槽（块 i 与块 j 的槽互不重叠）
 *  线程:   partition-confined（绑定/解绑/当前分区为线程局部状态；并行域内块间无共享写）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（W1-O102：Partition、确定性并行原语与取消检查点契约冻结）
 *      2026-10-20  rev2  **只追加**带槽新入口 `XnThread_RunChunksInto` + 任务体
 *                    `XnChunkSlotTask`（D-89 ①）：把每块的**专属**输出槽交给任务体
 *                    ⇒ `slots` / `slotBytes` 成为真正的数据通道；旧入口
 *                    `XnThread_RunChunks` 与旧 typedef `XnChunkTask` **一字未改**
 *                    （只追加 ⇒ ABI 不破，D-38）
 *============================================================================*/
#ifndef XN_CORE_THREAD_H
#define XN_CORE_THREAD_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Status.h"
#include "XN/Core/Host.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 线程隔离单元（Partition）：分区号 + 实体表宿主的合体。[STABLE]
 *
 *  @note **本头不提供创建入口**：分区连同其实体表与线程亲和性一次建立，故创建/销毁
 *        归 `Core/Store.h` 的 `XnStore_CreatePartition` / `XnStore_DestroyPartition`
 *        所有；本头只定义它的**隔离语义**（分区号、绑定、跨区校验）。
 *  @note 分区号取 `int32_t`，与各层已冻结签名一致（`Tool/Tool.h`、`Setup/Setup.h`、
 *        `Sim/Sim.h` 的入口形参均为 `int32_t part`），且落在 `XN_HANDLE_PARTITION`
 *        的 16 位域内（`Handle.h`）。**分区号 0 是合法的首个分区**，不是哨兵。
 */
typedef struct XnPartition XnPartition;

/// 确定性分块计划（版本化；由 `XnThread_PlanChunks` 计算，不可手工构造）。[STABLE]
typedef struct XnChunkPlan {
    int32_t structSize; ///< 必须为 `sizeof(XnChunkPlan)`；版本化打头
    int32_t total;      ///< 元素总数（>= 0；0 表示空序列，此时 `nChunks` 为 0）
    int32_t chunkSize;  ///< 固定块长（必须 > 0；**属可复现性契约**，见文件头）
    int32_t nChunks;    ///< 块数 = 上取整除法 `ceil(total / chunkSize)`，纯整数运算
    int32_t maxChunk;   ///< 单块最大元素数（等于 `chunkSize`；末块可不足）
    int32_t reserved0;  ///< ABI 保留位（必须置 0；新版本才解释）
} XnChunkPlan;

/// 并行域选项（版本化；只读阶段的执行参数与输出槽）。[EVOLVING]
typedef struct XnParallelOpts {
    int32_t   structSize; ///< 必须为 `sizeof(XnParallelOpts)`；版本化打头
    int32_t   nThreads;   ///< 建议并行度（<= 1 走串行；**结果逐位不变**，见文件头）
    int32_t   slotBytes;  ///< 每块输出槽字节数（必须 > 0；0 表示任务无输出槽）
    int32_t   capSlots;   ///< `slots` 可容纳的槽数（须 >= `plan->nChunks`，否则 XN_OVERFLOW）
    int32_t   partition;  ///< 归属分区号（< 0 表示不做取消检查；块间检查点据此上报）
    int32_t   reserved0;  ///< ABI 保留位（必须置 0）
    void*     slots;      ///< 调用方预分配的块输出数组（长度 = `nChunks * slotBytes`）
    int32_t*  nUsed;      ///< 接收已写入槽数（可空；仅 `XN_OK` / `XN_OVERFLOW` 时有意义）
    int32_t   reserved1;  ///< ABI 保留位（必须置 0）
} XnParallelOpts;

/** 单块任务体：引擎派发一个块，任务只读区间、只写自己那一个槽。[STABLE]
 *
 *  @param[in] chunkIndex 块序号（`[0, plan->nChunks)`；**归约次序即此序号**）。
 *  @param[in] begin      块起始元素下标（含）。
 *  @param[in] end        块结束元素下标（不含）。
 *  @param[in] user       调用方上下文（`XnThread_RunChunks` 原样回传）。
 *  @note 任务体必须满足三条：**只写 `slots[chunkIndex]`**（越界即内存破坏，且使结果依赖
 *        调度）；**不写任何跨块共享状态**（含诊断缓冲以外的全局量）；**不抛异常、不阻塞**
 *        （核心零异常，`00 篇 §1` P4）。
 *  @note 单块耗时过长时（粗加工切屑计算级别），任务体应周期调用
 *        `XnThread_CheckCancel` 并在收到 `XN_CANCELLED` 后**立即返回**——此时本槽内容
 *        必须视为无效（引擎不代为清理，因为槽的所有权属于调用方）。
 */
typedef void (*XnChunkTask)(int32_t chunkIndex, int32_t begin, int32_t end,
                            void* user);

/**
 * @brief 取分区号。[STABLE]
 * @param[in]  part  分区。
 * @param[out] outId 接收分区号（`[0, 65535]`，落在 `XN_HANDLE_PARTITION` 域内）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `part` 或 `outId` 为 NULL。
 * @note 分区号**一经分配不复用**：分区号是 `XnHandle` 的分区域，一旦分配即被历史句柄
 *       引用，重用会让旧句柄指向新分区——那是一种**静默**的错实体引用，比报 stale 更糟。
 * @see XN_HANDLE_PARTITION（句柄侧读取分区域）
 */
XnStatus XnThread_PartitionId(const XnPartition* part, int32_t* outId);

/**
 * @brief 校验"某分区上下文"对"另一分区实体"的引用（跨区引用的唯一拦截点）。[STABLE]
 * @param[in] part     当前分区（引用发起方所属分区）。
 * @param[in] refPart  被引用实体所属的分区号（通常取自 `XN_HANDLE_PARTITION(h)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `part` 为 NULL。
 * @retval XN_WRONG_PARTITION `refPart` 与 `part` 的分区号不同。
 * @note 之所以**必检**：跨区引用若放行，实体表会返回另一个分区的载荷指针，调用方拿到的是
 *       一个"看起来完全合法"的句柄，读到的却是别处的实体——无异常、无越界、无告警。
 *       各层入口的 `@retval XN_WRONG_PARTITION` 均由本入口兑现（`Setup/Setup.h` 已按此
 *       冻结契约）。
 * @see XN_WRONG_PARTITION（真实失败码）
 */
XnStatus XnThread_CheckPartition(const XnPartition* part, int32_t refPart);

/**
 * @brief 把分区绑定到**当前调用线程**（一个线程至多绑定一个分区）。[STABLE]
 * @param[in] part 待绑定分区。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `part` 为 NULL。
 * @note 绑定是**线程局部**的：宿主开 N 个工作线程、各自绑定一个分区，即得到 N 个互不可
 *       见的实体域；引擎据此实现"分区即锁域"，而宿主无需为此协调任何锁。
 * @warning 重复绑定**不报错**——幂等绑定同一分区合法，换绑到另一分区亦合法
 *          （等价于隐式解绑后绑定）。宿主若要求"一线程一分区"的硬纪律，应在应用层自查。
 * @see XnThread_Unbind
 */
XnStatus XnThread_Bind(XnPartition* part);

/**
 * @brief 解绑当前线程的分区。[STABLE]
 * @return XnStatus 成功返回 `XN_OK`（未绑定时亦为 `XN_OK`，解绑是幂等操作）。
 * @retval XN_OK 恒成功：本入口不接受任何参数，因而没有可失败的原因（保留 `XnStatus` 是为
 *               与 `XnThread_Bind` 成对，并为将来可能的入参留位）。
 * @note 工作线程池常被复用：任务结束不解绑，下一个任务会被误判为"仍在原分区"，
 *       从而让**两个分区的工作在同一条线程上顺序执行**——串行化性能损失且极难定位。
 * @see XnThread_Bind
 */
XnStatus XnThread_Unbind(void);

/**
 * @brief 取当前线程绑定的分区。[STABLE]
 * @param[out] out 接收分区；**未绑定时写入 NULL**（这不是失败，判 `XN_OK`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL。
 * @note 供已冻结的**无 `part` 形参**入口解析分区（`XnTool_Ask`、`XnMachine_Ask`、
 *       `XnStrategy_Find` 一族：它们的签名里没有分区号，只能由绑定关系推出）。
 */
XnStatus XnThread_Current(XnPartition** out);

/**
 * @brief 计算确定性分块计划（`chunkSize` 与并行度无关的**纯整数**运算）。[STABLE]
 * @param[in]  total     元素总数（必须 >= 0）。
 * @param[in]  chunkSize 固定块长（必须 > 0）。
 * @param[out] plan      接收分块计划（`plan->structSize` 必须为 `sizeof(XnChunkPlan)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `chunkSize <= 0` 或 `plan` 为 NULL 或 `plan->structSize` 不符。
 * @retval XN_OVERFLOW `nChunks` 超出 `int32_t` 表示范围。
 * @note 计划只由 `(total, chunkSize)` 决定，**与线程数、机器负载、运行时刻全都无关**——
 *       这正是 P6 成立的前提。同一条刀路在不同机器上跑出同一份黄金快照，靠的就是它。
 * @note `total == 0` 合法（空序列 ⇒ `nChunks == 0`），用于"无待处理元素"的阶段收口。
 */
XnStatus XnThread_PlanChunks(int32_t total, int32_t chunkSize, XnChunkPlan* plan);

/**
 * @brief 取某个块的元素区间（块边界与并行度无关）。[STABLE]
 * @param[in]  plan       分块计划（只读）。
 * @param[in]  chunkIndex 块序号（必须落在 `[0, plan->nChunks)`）。
 * @param[out] begin      接收块起始下标（含）。
 * @param[out] end        接收块结束下标（**不含**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL、`plan->structSize` 不符或 `chunkIndex` 越界。
 * @note 返回**半开区间** `[begin, end)`：空区间（`begin == end`）合法，循环体自然跳过。
 * @warning `begin`/`end` 互不依赖：两者均为失败时**不写**，必须同判 `XN_OK` 后再读。
 */
XnStatus XnThread_ChunkRange(const XnChunkPlan* plan, int32_t chunkIndex,
                             int32_t* begin, int32_t* end);

/**
 * @brief 在固定分块计划上执行一个**只读并行阶段**，逐块写出结果槽。[STABLE]
 * @param[in] plan 分块计划（只读；其 `chunkSize` 决定归约次序）。
 * @param[in] opts 并行域选项（`opts->structSize` 必须为 `sizeof(XnParallelOpts)`；可空
 *                  = 默认串行、无输出槽、不做取消检查）。
 * @param[in] task 任务体（必须非空；每块调用一次，块序由引擎调度**不保证**与序号同序）。
 * @param[in] user 调用方上下文（`task` 内原样回传；引擎不解释其内容）。
 * @return XnStatus 全部块完成返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参非法（`task` 为 NULL 或 `plan`/`opts` 的 `structSize` 不符）。
 * @retval XN_OVERFLOW `opts->capSlots < plan->nChunks`；`*opts->nUsed` 写入所需槽数。
 * @retval XN_CANCELLED 宿主经取消回调请求中止（见 `XnThread_CheckCancel`）。
 * @note **容量不足时不做部分执行**：不调用任何任务体、不写任何槽，只报需求数。允许"写前
 *       N 槽再报错"会让调用方拿到半真半假的块结果——在确定性契约下，半结果比明确失败更糟。
 * @note 块的**完成次序不保证**，这是刻意的：正是"完成次序"会造成浮点归约漂移。归约一律
 *       在任务返回**之后**由调用方用 `XnThread_ReduceDoubles` / `XnThread_SumInt64` 按
 *       块序号递增执行（见文件头）。
 * @note 三问（`01 篇 §3.5`）：**离散**不适用——本入口不生成刀轨点，只把**既有**元素序列
 *       切成块，不参与弦高公差离散；**残料**——本入口为只读阶段，**不得**用于就地更新
 *       残料模型（`Setup/Setup.h` 的残料更新纪律：预测更新须带 `predicted=1`，且未仿真
 *       不得作为清根唯一依据），写共享的残料更新必须串行；**过切**不适用——本入口不做
 *       过切判定，检出过切一律走仿真层（`XN_SIM_GOUGE_FOUND`，见 `Status.h`）。
 * @warning 块任务体内**不得调用任何写共享的引擎入口**（实体表增删、残料更新）；只读查询
 *          与诊断（`XN_DIAG_*`）是允许的。
 * @warning `slots` 内存由调用方持有，其生命周期须覆盖本调用；引擎**不**释放、不清零。
 * @see XnThread_PlanChunks、XnThread_ReduceDoubles、XnThread_CheckCancel
 */
XnStatus XnThread_RunChunks(const XnChunkPlan* plan, const XnParallelOpts* opts,
                            XnChunkTask task, void* user);

/**
 * @brief 把各块结果按**块序号严格递增**单线程累加为单个 `double`。[STABLE]
 * @param[in]  chunks  块结果数组（`chunks[i]` 对应块 `i`；必须非空）。
 * @param[in]  nChunks 块数（必须 >= 1）。
 * @param[out] out     接收累加结果。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL 或 `nChunks < 1`。
 * @note **这是 P6 在浮点上的落点**：累加严格按块序号 `0, 1, 2, ...` 进行，**不使用无序
 *       归约树、不按完成顺序**——因此与"同计划串行执行"逐位一致。代价是失去归约树的
 *       并行度；在一份已经切成块的数组上顺序累加是内存带宽受限而非算力受限，这个交换
 *       在本引擎的段长（千级 double）下几乎无损。
 * @note 浮点求值一致性另需编译期保证（`01 篇 §8`：全程一致的 `-ffp-model`）；本函数
 *       只保证**次序**确定，不保证编译器不重排——那是构建纪律而非契约。
 * @warning 累加值为 `NaN`/发散时**如实返回 `NaN`**，不做任何补偿或截断：工时与体积的
 *          异常必须暴露给调用方，静默修正会让一份不可信的工时看起来可信。
 */
XnStatus XnThread_ReduceDoubles(const double* chunks, int32_t nChunks,
                               double* out);

/**
 * @brief 把各块结果按**块序号严格递增**单线程累加为单个 `int64_t`（计数类归约）。[STABLE]
 * @param[in]  chunks  块结果数组（`chunks[i]` 对应块 `i`；必须非空）。
 * @param[in]  nChunks 块数（必须 >= 1）。
 * @param[out] out     接收累加结果。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL 或 `nChunks < 1`。
 * @note 整型加法满足结合律，故本函数**不存在浮点漂移问题**；保留它是因为计数类归约
 *       （命中数、Move 数、加工点数）同样必须走"按序号递增"的统一形式，否则调用方会
 *       各自发明合并顺序，使"归约次序"在代码里失去唯一写法。
 * @warning 累加溢出**不检查**：`01 篇 §8` 的溢出保护只覆盖 `XnArena_AllocArray`（见
 *          `Mem.h`），本入口与其它算术同样不受保护。块结果之和须由调用方保证不溢出。
 */
XnStatus XnThread_SumInt64(const int64_t* chunks, int32_t nChunks, int64_t* out);

/**
 * @brief 取消检查点：长耗时循环体内的中止询问点。[STABLE]
 * @param[in] part 所属分区号（`< 0` 表示不检查，恒返回 `XN_OK`）。
 * @return XnStatus 未请求取消返回 `XN_OK`；宿主已请求取消返回 `XN_CANCELLED`。
 * @retval XN_CANCELLED 宿主已请求取消（调用方**必须**丢弃本阶段的全部产物）。
 * @note **取消必须在长耗时循环体内检查**：刀路生成可达千万次迭代，只在阶段边界检查等于
 *       让"取消"变成一句空话——宿主点了停止，机器还要再等几分钟才停。
 * @note 取消**唯一地破坏确定性**：被取消的阶段其结果不完整，**已写的块槽与已累加的
 *       归约值一律视为无效**，调用方必须丢弃。引擎不代为回滚，因为块槽与残料的所有权
 *       在调用方；把半截残料留在模型里，会让下一道工序以为"前刀已经到这里"——
 *       那是一次**静默的过切来源**（见 `Setup/Setup.h` 残料更新纪律）。
 * @note 宿主未绑定取消回调（`XnHostCaps::cancel` 字段为 0）时本入口恒返回 `XN_OK`，
 *       **不构成失败**。
 * @warning 取消回调可能由宿主的 UI 线程触发，与引擎工作线程并发；宿主实现必须自行保证
 *          线程安全（引擎侧只读它返回的布尔结论）。
 * @see XN_CANCELLED、XnHost_IsCancelRequested
 */
XnStatus XnThread_CheckCancel(int32_t part);

/**
 * 带槽位的单块任务体：引擎派发一个块，并把**本块专属**的输出槽交给任务体。[STABLE]
 *
 *  @param[in] chunkIndex 块序号（`[0, plan->nChunks)`；**归约次序即此序号**）。
 *  @param[in] begin      块起始元素下标（含）。
 *  @param[in] end        块结束元素下标（不含）。
 *  @param[in] slot       **本块专属**的输出槽（= `slots + chunkIndex * slotBytes`；
 *                        `opts` 为 NULL 或 `slotBytes == 0` 时为 NULL）。
 *  @param[in] user       调用方上下文（`XnThread_RunChunksInto` 原样回传）。
 *  @note 槽是**每块一份**而非共享的一份：`slotBytes > 0` 时块 i 与块 j 的槽地址
 *        相差 `slotBytes` 字节、互不重叠 ⇒ 并行写不同块**不构成竞态**。
 *  @note 任务体**只写 `slot` 指向的那 `slotBytes` 字节**：越界即内存破坏，且使
 *        结果依赖调度（与 `XnChunkTask` 的同款纪律）。
 *  @note 单块耗时过长时（粗加工切屑计算级别），任务体应周期调用
 *        `XnThread_CheckCancel` 并在收到 `XN_CANCELLED` 后**立即返回**——此时本槽
 *        内容必须视为无效（引擎不代为清理，槽的所有权属于调用方）。
 */
typedef void (*XnChunkSlotTask)(int32_t chunkIndex, int32_t begin, int32_t end,
                                void* slot, void* user);

/**
 * @brief 在固定分块计划上执行只读并行阶段，把**本块专属**的输出槽交给任务体。[STABLE]
 * @param[in] plan 分块计划（只读；其 `chunkSize` 决定归约次序）。
 * @param[in] opts 并行域选项（`opts->structSize` 必须为 `sizeof(XnParallelOpts)`；可空
 *                = 默认串行、无输出槽、不做取消检查）。
 * @param[in] task 任务体（必须非空；每块调用一次，块序由引擎调度**不保证**与序号同序）。
 * @param[in] user 调用方上下文（`task` 内原样回传；引擎不解释其内容）。
 * @return XnStatus 全部块完成返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参非法（`task` 为 NULL 或 `plan`/`opts` 的 `structSize` 不符）。
 * @retval XN_OVERFLOW `opts->capSlots < plan->nChunks`；`*opts->nUsed` 写入所需槽数。
 * @retval XN_CANCELLED 宿主经取消回调请求中止（见 `XnThread_CheckCancel`）。
 * @note **本入口是 `XnThread_RunChunks` 的带槽版本**（D-89 ①，只追加 ⇒ 旧入口与
 *       `XnChunkTask` 一字未改，ABI 不破）：任务体拿到的是**本块专属**的槽指针
 *       （`slots + chunkIndex * slotBytes`），不是共享的同一块。
 * @note **容量不足时不做部分执行**：不调用任何任务体、不写任何槽，只报需求数
 *       （与旧入口同款：允许"写前 N 槽再报错"会让调用方拿到半真半假的块结果）。
 * @note 块的**完成次序不保证**，这是刻意的：归约一律在任务返回**之后**由调用方用
 *       `XnThread_ReduceDoubles` / `XnThread_SumInt64` 按块序号递增执行（见文件头）。
 * @note **本入口不改分块**：块边界是 `(total, chunkSize)` 的纯函数（`opts` 无
 *       `chunkSize` 入参，引擎**无法**重规划；重规划即"自动修正"⇒ 禁）。
 * @warning 除 `XN_OVERFLOW`（写需求数）外，一切失败**不改写** `*opts->nUsed`、
 *          不写任何槽内容。
 * @warning 块任务体内**不得调用任何写共享的引擎入口**（实体表增删、残料更新）；
 *          只读查询与诊断（`XN_DIAG_*`）是允许的。
 * @warning `slots` 内存由调用方持有，其生命周期须覆盖本调用；引擎**不**释放、不清零。
 * @see XnThread_RunChunks、XnThread_PlanChunks、XnThread_ReduceDoubles
 */
XnStatus XnThread_RunChunksInto(const XnChunkPlan* plan, const XnParallelOpts* opts,
                                XnChunkSlotTask task, void* user);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_THREAD_H */