/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Store.h
 *  模块:   core（L0 底座） / store（实体表：句柄解析、世代校验与遍历）
 *  职责:   Context 与 Partition 的生命周期、分区实体表的增删查检与配额
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **实体表是"悬垂句柄"从野指针降级为可检出错误的地方**（`01 篇 §8`）。加工会话是长
 *      会话：上一道工序释放的槽位会被下一道复用，**悬垂句柄是常规情形而非边角**。故实体
 *      引用一律走 `slot + 世代号`（`Handle.h` 的 `partition:16|slot:36|gen:12`）：复用时
 *      世代号递增，世代号不匹配即 `XN_STALE_HANDLE`，**调用方能看见错误，而不是读到一个
 *      恰好还活着的别的实体**。
 *
 *      **12 位世代号的量化论证（与 `Handle.h` 一致，此处不重复推导）**：同一槽位被回收复用
 *      4096 次后，一个陈旧句柄才可能"假命中"新实体；把位宽从 12 让给 slot 是因为刀路相关
 *      实体数量远超几何实体（`Handle.h` 说明段）。**代价必须写在契约里**：假命中窗口存在，
 *      因此**不得跨分区保存句柄**（分区归属校验是第二道闸，见 `XnThread_CheckPartition`）。
 *
 *      **容器不进实体表**：已冻结签名显示 `XnToolpath_Create(arena, …)` 与
 *      `XnStockModel_Create(part, stock, arena, …)` 都**由调用方提供 Arena**、返回裸指针
 *      而非句柄——它们是**Arena 驻留的批量数据**（千万点级、生命周期随一次操作），不是
 *      需要世代校验的长期实体。把它们塞进实体表会让"一槽一实体"的复用模型失效，也让
 *      千万点刀路去申请一个 36 位槽位。故本头只管**有名字、有归属、会跨工序被引用**的
 *      实体（刀具/机床/策略/Setup/Group/Operation，以及外部几何句柄）。
 *
 *      **分区即锁域，实体表不做内部加锁**（`00 篇 §8` 并发安全 + `17 篇 §4` 无全局可变
 *      状态）：并发正确性由"一个分区只被一个绑定线程访问"保证，检查点在
 *      `XnThread_CheckPartition`（跨区引用 → `XN_WRONG_PARTITION`）。在实体表内部加锁会
 *      引入一个**所有层共用的全局瓶颈**，而正确性并不需要它。
 *
 *      **关于 `XnStore_Valid` 的一段历史（如实记录，不改既往裁定）**：`01 篇 §11` 缺口 3
 *      登记过"`Handle.h` 的 `@see` 指向不存在的 `XnStore_Valid`"，当时的裁定是**改 `@see`
 *      而不补 API**（"为消一个悬空引用而补实体表 API = 接口膨胀"）。本头落地后，该函数有了
 *      真实存在者与真实调用方（各层 `*_Ask` 家族的世代校验落点、IO 层工程文件校验），因此
 *      提供它**不是为消文档告警而膨胀接口**。**但 `Handle.h` 不回改**（跨组冻结头，本轮
 *      不动）：其 `@see` 指向 `XN_STALE_HANDLE` **仍然正确**——那本来就是失败码，不是函数。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、core/thread（同层向下，无环）
 *  导出:   XnContext、XnStoreClass、XnStoreQuota、XnStoreUsage、
 *          XnContext_Create、XnContext_Destroy、XnContext_Stats、
 *          XnStore_CreatePartition、XnStore_DestroyPartition、XnStore_Partition、
 *          XnStore_Create、XnStore_Destroy、XnStore_Lookup、XnStore_Valid、
 *          XnStore_ClassOf、XnStore_Enumerate、XnStore_Count
 *  不变量: 槽位在 (partition, slot) 内唯一；世代号每次复用递增且跳过 0（0 属空句柄）；
 *          配额超限返回 XN_OVERFLOW 且**不**占用槽位；跨区引用必返 XN_WRONG_PARTITION
 *  线程:   partition-confined（分区即锁域，实体表内部不加锁；调用线程须已绑定该分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（实体表底座契约冻结；02 篇 §3 未登记 W1 编号，待编排方补）
 *============================================================================*/
#ifndef XN_CORE_STORE_H
#define XN_CORE_STORE_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Status.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Thread.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 引擎上下文（不透明，布局私有，只经 `XnContext_*` / `XnStore_*` 接口访问）。[STABLE]
 *
 *  @note Context 是**分区集合与实体表配额的所有者**，同时是已冻结头中 `ctx-confined`
 *        标注（`Mem.h`、`Toolpath.h`、`IK.h`、`Strategy.h`、`Post.h`）所指的"ctx"的
 *        实体。它**不是**全局单例：宿主显式创建、显式销毁（`17 篇 §4` 禁静态全局可变
 *        状态）。
 *  @see XnStore_CreatePartition
 */
typedef struct XnContext XnContext;

/// 实体类别（实体表按类分槽；枚举即 ABI，只追加不改值）。[STABLE]
typedef enum XnStoreClass {
    XN_STORE_NONE      = 0, ///< 哨兵（不映射任何实体；仅用于"类别未指定"）
    XN_STORE_BODY      = 1, ///< 外部几何实体（XK Body / 网格；毛坯、夹具、零件体）
    XN_STORE_GEOMSET   = 2, ///< 目标几何集合（GeomPrep L4 产出，见 `Setup/Setup.h`）
    XN_STORE_TOOL      = 3, ///< 刀具（`Tool/Tool.h`；残料与过切判定的共同依赖）
    XN_STORE_MACHINE   = 4, ///< 机床模型（`Machine/Machine.h`）
    XN_STORE_STRATEGY  = 5, ///< 刀路策略注册表项（`Strategy/Strategy.h` 的注册句柄）
    XN_STORE_SETUP     = 6, ///< 装夹（`Setup/Setup.h`；一次装夹，可挂多个 Group）
    XN_STORE_GROUP     = 7, ///< 工序组（共享目标几何的一组工序）
    XN_STORE_OPERATION = 8  ///< 工序（`Setup/Setup.h`；刀路生成的唯一入口实体）
} XnStoreClass;

/// 实体表配额（版本化；宿主可设上限，作为分配前的安全阀）。[EVOLVING]
typedef struct XnStoreQuota {
    int32_t structSize;    ///< 必须为 `sizeof(XnStoreQuota)`；版本化打头
    int32_t maxPartitions; ///< 单 Context 分区数上限（<= 0 表示不限）
    int32_t reserved0;     ///< ABI 保留位（与 reserved1 共同保证 `int64` 前无空洞）
    int32_t reserved1;     ///< ABI 保留位（必须置 0）
    int64_t maxEntitiesPerPartition; ///< 单分区存活实体数上限（<= 0 表示不限）
    int64_t maxEntitiesTotal;        ///< 单 Context 存活实体总数上限（<= 0 表示不限）
    int64_t maxEntityBytes;          ///< 单实体载荷字节上限（<= 0 表示不限）
} XnStoreQuota;

/// 实体表用量（版本化；供宿主做配额展示与诊断）。[STABLE]
typedef struct XnStoreUsage {
    int32_t structSize;  ///< 必须为 `sizeof(XnStoreUsage)`；版本化打头
    int32_t nPartitions; ///< 当前分区数
    int32_t reserved0;   ///< ABI 保留位（与 reserved1 共同保证 `int64` 前无空洞）
    int32_t reserved1;   ///< ABI 保留位（必须置 0）
    int64_t nEntities;   ///< 当前存活实体总数（全部类别合计；已销毁者不计入）
    int64_t bytes;       ///< 已从分区 Arena 分配、尚未随 Arena 整体释放的载荷字节（**单调不减**）
} XnStoreUsage;

/**
 * @brief 创建引擎上下文。[STABLE]
 * @param[in]  quota 实体表配额（可空 = 不限）。
 * @param[out] out   接收 Context（分区须经它创建）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL 或 `quota->structSize` 不符。
 * @retval XN_OOM 底层分配失败。
 * @note **配额是安全阀而不是可选项**（理由同 `Mem.h`）：病态输入（百万面零件 × 极小步距）
 *       可能把实体数推到不可能收敛的量级，让宿主在**分配发生前**中止，而不是等系统 OOM。
 * @see XnStoreQuota
 */
XnStatus XnContext_Create(const XnStoreQuota* quota, XnContext** out);

/**
 * @brief 销毁上下文：**级联销毁其名下全部分区与实体**。[STABLE]
 * @param[in] ctx 待销毁 Context（可空，空指针是无操作）。
 * @warning 销毁后其名下**全部实体句柄立即失效**，且分区号不复用——复用分区号会让历史
 *          句柄静默指向新分区（见 `XnThread_PartitionId` 的说明）。
 */
void XnContext_Destroy(XnContext* ctx);

/**
 * @brief 查实体表当前用量。[STABLE]
 * @param[in]  ctx 上下文（可空 = 全零用量）。
 * @param[out] out 接收用量（`out->structSize` 必须为 `sizeof(XnStoreUsage)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL 或 `out->structSize` 不符。
 * @note `bytes` **单调不减**：实体销毁只回收槽位与世代号，载荷空间遵循 `Mem.h` 的
 *       "只有整体释放"纪律，随分区 Arena 整体释放才归还。因此长会话里大量
 *       创建/销毁实体（如参数扫描）应按**分区或 Arena 为单位**回收，勿指望逐个销毁省内存。
 */
XnStatus XnContext_Stats(const XnContext* ctx, XnStoreUsage* out);

/**
 * @brief 在上下文下创建一个分区（线程隔离单元 + 其实体表）。[STABLE]
 * @param[in]  ctx 上下文。
 * @param[out] out 接收分区。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `ctx` 或 `out` 为 NULL。
 * @retval XN_OVERFLOW 超出 `maxPartitions` 配额（此时不创建任何状态）。
 * @retval XN_OOM 底层分配失败。
 * @note **分区创建与线程绑定是两件事**：本入口只创建（分区号、实体表、私有 Arena），
 *       绑定到线程须另行调用 `XnThread_Bind`。刻意的分离是让"批量重算"这类场景能复用
 *       同一分区而不必重新绑线程。
 * @note 分区号由引擎**单调分配、不复用**（理由见 `XnThread_PartitionId`）。
 * @note 本头是分区的**唯一**创建入口——`Thread.h` 只定义隔离语义而不拥有生命周期。
 * @see XnThread_Bind、XnStore_DestroyPartition
 */
XnStatus XnStore_CreatePartition(XnContext* ctx, XnPartition** out);

/**
 * @brief 销毁分区：**其名下全部实体句柄失效**（世代号全部推进）。[STABLE]
 * @param[in] part 待销毁分区（可空，空指针是无操作）。
 * @note 分区私有的实体载荷 Arena 随之**整体释放**（`Mem.h` 纪律：没有单个释放入口）。
 * @note 本入口**不做引用计数、不检查子树**：销毁含 Group/Operation 的分区前，宿主须先
 *       用 `Setup/Setup.h` 的 `XnSetup_CanDelete` 预检并自行删除子树。隐式级联删除子树会
 *       把"误删一个 Setup"变成"整棵装夹树消失"，那是不可接受的静默数据损失。
 * @warning 销毁后该分区号不可再被 `XnStore_Partition` 解析到。
 */
void XnStore_DestroyPartition(XnPartition* part);

/**
 * @brief 由分区号解析分区对象。[STABLE]
 * @param[in]  ctx 上下文（可空 = 仅在全局已注册上下文中查找）。
 * @param[in]  part 分区号（必须落在已分配区间内）。
 * @param[out] out  接收分区。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为 NULL 或 `part` 为负。
 * @note 供**无 `part` 形参**的已冻结入口反查分区（`XnTool_Ask`、`XnMachine_Ask`、
 *       `XnStrategy_Find` 一族：签名里没有分区号，只能由句柄或绑定关系推出）。
 */
XnStatus XnStore_Partition(const XnContext* ctx, int32_t part, XnPartition** out);

/**
 * @brief 在分区实体表中创建一个实体槽位并返回其句柄。[STABLE]
 * @param[in]  part  所属分区。
 * @param[in]  cls   实体类别（`XN_STORE_NONE` 非法）。
 * @param[in]  bytes 载荷字节数（必须 > 0；载荷在分区私有 Arena 中分配且**零初始化**）。
 * @param[out] out   接收新实体句柄（`gen` 从 1 起）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参非法，或 `cls` 为哨兵值（`XnStoreClass` 的 0 值）。
 * @retval XN_WRONG_PARTITION `part` 非本 Context 的有效分区。
 * @retval XN_OVERFLOW 超出实体数或单实体字节配额（**不占用槽位**）。
 * @retval XN_OOM Arena 分配失败或 `bytes` 溢出。
 * @note **本入口创建的是空槽位**，不解释 `bytes` 的大小与内容——载荷结构由各层定义
 *       （如刀具载荷对应 `Tool/Tool.h` 的 `XnTool`），实体表只保证槽位唯一与世代正确。
 *       各层入口（`XnTool_Create` 等）建立在此之上。
 * @warning 调用线程须已绑定 `part`（`XnThread_Bind`）：实体表**不做内部加锁**
 *          （"分区即锁域"，见文件头）。未绑定不会被本入口查出，但会让并发访问变成竞争。
 */
XnStatus XnStore_Create(XnPartition* part, XnStoreClass cls, int64_t bytes,
                        XnHandle* out);

/**
 * @brief 销毁一个实体：回收槽位并推进世代号（**不释放载荷**）。[STABLE]
 * @param[in] part 所属分区。
 * @param[in] h    目标实体句柄（世代号必须与当前槽位一致）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `part` 为 NULL。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配或槽位为空）。
 * @retval XN_WRONG_PARTITION `h` 的分区号与 `part` 不符。
 * @note **载荷字节不归还**：`Mem.h` 只有整体释放，故此处只回收槽位与世代号。长会话的
 *       内存回收以**分区销毁**或 **Arena 重置**为单位（见 `XnContext_Stats` 的 `bytes`）。
 * @note **重复销毁是安全的**：第二次调用得到 `XN_STALE_HANDLE`，而**不是**误删槽位里
 *       后来新建的实体——这正是世代号机制存在的理由。
 */
XnStatus XnStore_Destroy(XnPartition* part, XnHandle h);

/**
 * @brief 句柄 → 载荷指针（存活校验 + 分区归属校验）。[STABLE]
 * @param[in]  part 分区。
 * @param[in]  h    实体句柄。
 * @param[out] out  接收载荷指针（**借用视图**：随实体存活、随分区销毁失效、不可释放）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `part` 或 `out` 为 NULL。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_WRONG_PARTITION `h` 属其它分区。
 * @note 这是各层 `*_Ask` / `*_Read` 家族的**唯一实现落点**：世代校验与分区校验都收敛在
 *       此，调用方不必各自实现一遍（而各自实现正是漏检的来源）。
 * @warning 借用视图不得跨分区持有、不得释放；跨版本或跨生命周期请深拷贝到宿主内存
 *          （`17 篇 §3.1.3` 借用视图契约）。
 * @see XnStore_Valid（只需判存活而不取载荷时用它）
 */
XnStatus XnStore_Lookup(const XnPartition* part, XnHandle h, void** out);

/**
 * @brief 判定句柄**是否仍然存活**（真实的存活校验，非结构性检查）。[STABLE]
 * @param[in] part 分区。
 * @param[in] h    待检句柄。
 * @return XnStatus 存活返回 `XN_OK`；否则返回失败码。
 * @retval XN_BAD_PARAM `part` 为 NULL。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配或槽位为空；含空句柄）。
 * @retval XN_WRONG_PARTITION `h` 属其它分区。
 * @note **与 `XnHandle_Valid` 的分工**：后者只做结构检查（非空且 `gen != 0`），**不查实体
 *       表**，因而不能证明句柄还活着；本函数才是"这个实体还在不在"的答案。
 * @note **历史（如实记录）**：`01 篇 §11` 缺口 3 曾因"`Handle.h` 的 `@see` 指向本函数但本
 *       函数不存在"而裁定**改 `@see` 而不补 API**。本头落地后本函数有了真实调用方
 *       （各层 `*_Ask` 的世代校验、IO 层工程文件校验），故提供它并非"为消告警而膨胀
 *       接口"。**`Handle.h` 不因此回改**（跨组冻结头）：其 `@see` 指向 `XN_STALE_HANDLE`
 *       仍然正确——那是一个失败码，不是一个待调用函数。
 * @see XN_STALE_HANDLE、XnHandle_Valid
 */
XnStatus XnStore_Valid(const XnPartition* part, XnHandle h);

/**
 * @brief 查句柄所属的实体类别。[STABLE]
 * @param[in]  part   分区。
 * @param[in]  h      实体句柄。
 * @param[out] outCls 接收类别（活着的实体恒不等于 `XN_STORE_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_WRONG_PARTITION `h` 属其它分区。
 * @note 供**通用消费方**按类别分派（IO 层读写工程文件、报表层枚举），避免"先试
 *       `XnTool_Ask` 失败再试 `XnMachine_Ask`"这种靠错误码探测类型的写法。
 */
XnStatus XnStore_ClassOf(const XnPartition* part, XnHandle h,
                         XnStoreClass* outCls);

/**
 * @brief 枚举某分区内某类别的全部存活实体（两段式）。[STABLE]
 * @param[in]  part 所属分区。
 * @param[in]  cls  实体类别（`XN_STORE_NONE` 非法）。
 * @param[out] buf  接收句柄数组（**由调用方预分配**；可空仅当 `cap == 0`）。
 * @param[in]  cap  `buf` 容量（元素个数）。
 * @param[out] n    接收写入的句柄数（可空）。
 * @return XnStatus 全部写入返回 `XN_OK`；容量不足返回 `XN_OVERFLOW`。
 * @retval XN_BAD_PARAM 形参非法（`cls` 为哨兵值，或 `buf` 与 `cap` 不匹配）。
 * @retval XN_WRONG_PARTITION `part` 非法。
 * @retval XN_OVERFLOW `cap <` 存活实体数；`*n` 写入**所需元素数**（可空则不写）。
 * @note **顺序即契约**：按槽位号**严格升序**返回，不因创建/销毁历史而变化。顺序确定是
 *       "同一工程文件两次导出逐字节相同"的前提。
 * @note 两段式失败契约按 `17 篇 §3.1` 主表：`XN_OVERFLOW` 时 `*n` 必须写需求数（扩容是
 *       调用方唯一的下一步）；**其余失败一律不写 `*n`、不写 `buf`**。
 * @warning 与 `XnStore_Create` 同：本入口不做内部加锁，调用线程须已绑定 `part`。
 */
XnStatus XnStore_Enumerate(const XnPartition* part, XnStoreClass cls,
                           XnHandle* buf, int32_t cap, int32_t* n);

/**
 * @brief 计某分区内某类别的存活实体数。[STABLE]
 * @param[in]  part 分区。
 * @param[in]  cls  实体类别（`XN_STORE_NONE` 非法）。
 * @param[out] n    接收存活实体数。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为 NULL，或 `cls` 为哨兵值。
 * @note `XN_STORE_NONE` 传参报 `XN_BAD_PARAM` 而非返回总数：`XN_OVERFLOW` 那类"总数"没有
 *       语义（哨兵不是一类实体），返回 0 会与"真的没有实体"无法区分。
 */
XnStatus XnStore_Count(const XnPartition* part, XnStoreClass cls, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_STORE_H */