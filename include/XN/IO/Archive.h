/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Archive.h
 *  模块:   io（L12 数据交换） / archive（会话归档与增量）
 *  职责:   会话快照与增量（Delta）的存取：归档容器、标记点与内容级回放
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **归档回答的是"这个会话当时是什么样"，不是"怎么回滚引擎"**——这两件事在
 *      本仓是**分属两级**的，必须写清楚，否则会有人把"归档能重放到任意 Mark"
 *      当成"引擎能回滚到任意 Mark"来用。
 *
 *      **当前支持到哪一级（如实声明，不承诺尚未实现的能力）**：
 *      - **引擎态回滚的当前粒度是 Arena 整体重置**。`Core/Status.h` 的 FATAL
 *        语义写得很直白：*"fatal 意味着残料模型与刀路状态均不可信……处置方式
 *        是丢弃该 Arena 并重建上下文"*；`Core/Mem.h` 亦只有整体释放一种纪律。
 *        本层**不改变**这一粒度，也**不提供**"回滚到某 Mark"的引擎态入口。
 *      - **本层提供的是内容级回放**：`XnArchive_ReplayToMark` 把**归档内容**
 *        重放到指定标记，返回该标记处的实体集合。它只读归档字节，**不触碰活动
 *        上下文**（不重建实体表、不动残料模型、不改刀路）。
 *      - **细粒度 Mark/Delta 对活动引擎状态的回滚**随 Session 层在后续阶段落地
 *        （见《20_接口先行与头文件冻结计划.md》）。本头**只定义格式与标识**，
 *        为它留好位置；**不承诺**当前已有该能力。
 *
 *      **为什么归档要自带 CRC 与分级损坏报告**（`01 篇 §8`）：归档是**会话的
 *      唯一退路**——用户做完一整批活，唯一的复现手段就是这个文件。一个被静默
 *      读坏的归档比"明确读失败"糟糕得多：它会让人以为参数还在，然后在几小时
 *      后发现某道工序的刀具是错的。本层因此沿用 `XNFormat.h` 的三级损坏分级，
 *      并在段级之上再分**记录级**（哪条实体记录坏了）。
 *
 *      **增量的表达方式**：一次增量 = 一串**操作**（新增 / 改写 / 删除），每条
 *      操作挂在某个**标记点**下。标记点构成一条链（`parentMarkId`），于是
 *      "回到任意 Mark" = 基准快照 + 该 Mark 的祖先链上的全部操作。**增量不存
 *      差分字节**——差分编码的收益在会话级归档上不抵它的脆弱性（一次比特翻转
 *      会让整条差分链不可解，而显式操作链的损坏是局部的、可定位的）。
 *
 *      **不存绝对路径**：归档只记实体 id 与内容，**不记文件路径**——归档要能
 *      在别的机器、别的目录下打开。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、io/xnformat
 *  导出:   XnArchiveClass、XnArchiveRecord、XnArchiveOp、XnArchiveMeta、
 *          XnArchiveMark、XnArchivePayload、XnArchiveContent、
 *          XnArchive_Write、XnArchive_Read、XnArchive_AskMarks、
 *          XnArchive_ReplayToMark
 *  不变量: 标记 id 在归档内唯一；标记的 `parentMarkId` 必指向同归档内的既有标记
 *          或 -1（根）；操作必挂在某标记下；回放结果只含该标记祖先链上的操作
 *  线程:   immutable（纯编解码与回放，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  **签名变更**（0.2.0 清单第 3 项）：两个入口增 `limits` 参数
 *                    （可空 = 用引擎默认）⇒ 与 IO 层其它入口的 `limits` 口径统一；
 *                    **调用方须改**。
 *      2026-10-19  rev1  初版（阶段二：L12 数据交换契约冻结）
 *============================================================================*/
#ifndef XN_IO_ARCHIVE_H
#define XN_IO_ARCHIVE_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IO/XNFormat.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ───────────────────────────────────────────────────────────────────────────
 * 归档格式规范（**本段即格式契约**）
 *
 * 归档文件 = 一个 `XNFormat` 容器，含两段：
 *   "ARCHM" 段：归档元信息（`XnArchiveMeta`，固定字段）
 *   "PAYLD" 段：内容区（下列布局）
 *
 * 内容区布局（小端）：
 *   0:u32 nMarks
 *   标记表：nMarks × **32 字节**（markId / parentMarkId / recordKind /
 *           opCount / contentBytes）
 *   0:u32 nOps
 *   操作表：nOps × (**40 字节头** + 载荷 + 填充到 8 字节)
 *   快照区：段内余下全部字节（实体记录序列，记录形状同操作表）
 *
 * 操作记录头（40 字节）：
 *    0:u32 op      （新增 / 改写 / 删除）
 *    4:u32 cls     （`XnArchiveClass`）
 *    8:u64 id      （实体 id）
 *   16:u32 bytes   （载荷字节数；删除为 0）
 *   20:u32 crc     （载荷 CRC-32）
 *   24:u64 markId  （所属标记 id）
 *   32:u32 flags   （恒 0）
 *   36:u32 pad     （恒 0）
 *
 * 快照区的记录与操作记录**同形状**，其 `op` 字段恒为"新增"——快照即"全量新增"。
 * 回放规则：基准快照的全部记录 + 目标标记**祖先链**上的全部操作，按操作表顺序
 * 施加；"改写"覆盖同 id 记录，"删除"移除同 id 记录。
 *------------------------------------------------------------------------------
 */

/// 归档内的实体类别 [STABLE]
typedef enum XnArchiveClass {
    XN_ARCHCLS_NONE      = 0,  ///< 哨兵：未指定
    XN_ARCHCLS_TOOL      = 1,  ///< 刀具
    XN_ARCHCLS_MACHINE   = 2,  ///< 机床
    XN_ARCHCLS_SETUP     = 3,  ///< 装夹
    XN_ARCHCLS_GROUP     = 4,  ///< 工序组
    XN_ARCHCLS_OPERATION = 5,  ///< 工序
    XN_ARCHCLS_TOOLPATH  = 6,  ///< 刀路
    XN_ARCHCLS_STOCK     = 7   ///< 残料模型
} XnArchiveClass;

/// 归档记录类型 [STABLE]
typedef enum XnArchiveRecord {
    XN_ARCHREC_NONE     = 0,  ///< 哨兵：未指定
    XN_ARCHREC_SNAPSHOT = 1,  ///< 全量快照
    XN_ARCHREC_DELTA    = 2,  ///< 增量（相对父标记）
    XN_ARCHREC_MARK     = 3   ///< 纯标记（不携带内容；用于标注工作点）
} XnArchiveRecord;

/// 归档增量操作类型 [STABLE]
typedef enum XnArchiveOp {
    XN_ARCHOP_NONE    = 0,  ///< 哨兵：未指定
    XN_ARCHOP_ADD     = 1,  ///< 新增实体
    XN_ARCHOP_REPLACE = 2,  ///< 改写实体（覆盖同 id 记录）
    XN_ARCHOP_REMOVE  = 3   ///< 删除实体
} XnArchiveOp;

/// 归档元信息（版本化）[EVOLVING]
typedef struct XnArchiveMeta {
    int32_t  structSize;    ///< 必须为 `sizeof(XnArchiveMeta)`；版本化打头
    int32_t  versionMajor;  ///< 归档主版本（与容器版本**独立**演进）
    int32_t  versionMinor;  ///< 归档次版本（仅追加 ⇒ +1）
    int32_t  reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    int64_t  baseMarkId;    ///< 基准快照标记 id（-1 = 本归档无快照）
    int64_t  nMarks;        ///< 标记数
    int64_t  nOps;          ///< 增量操作数
    int64_t  createdUnixMs; ///< 创建时刻（Unix 毫秒；**仅供展示**，不影响内容语义）
    uint64_t contentBytes;  ///< 内容区字节数
    uint32_t contentCrc;    ///< 内容区 CRC-32
    uint32_t reserved1;     ///< 显式填充（必须置 0；保持 8 字节对齐）
} XnArchiveMeta;

/// 归档标记点（一个可回放到的锚点）[EVOLVING]
typedef struct XnArchiveMark {
    int32_t structSize;   ///< 必须为 `sizeof(XnArchiveMark)`；版本化打头
    int32_t recordKind;   ///< 记录类型（`XnArchiveRecord`）
    int32_t reserved0;    ///< 显式填充（必须置 0；保持 8 字节对齐）
    int64_t markId;       ///< 标记 id（归档内唯一；> 0）
    int64_t parentMarkId; ///< 父标记 id（-1 = 根）
    int64_t contentBytes; ///< 该标记处的内容字节数
} XnArchiveMark;

/// 归档载荷（写入输入；**借用视图**）[EVOLVING]
typedef struct XnArchivePayload {
    int32_t        structSize; ///< 必须为 `sizeof(XnArchivePayload)`；版本化打头
    int32_t        reserved0;  ///< 显式填充（必须置 0；保持 8 字节对齐）
    const uint8_t* data;       ///< 内容区字节（**借用视图**；可空 ⇒ 空归档）
    int64_t        bytes;      ///< 内容区字节数
} XnArchivePayload;

/// 归档内容（读出结果）[EVOLVING]
typedef struct XnArchiveContent {
    int32_t             structSize; ///< 必须为 `sizeof(XnArchiveContent)`；版本化打头
    XnArchiveMeta       meta;       ///< 归档元信息（值拷贝）
    int32_t             nMarks;     ///< 标记数
    int32_t             reserved0;  ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnArchiveMark* marks;      ///< 标记表（**借用视图**，随 Arena 生命周期）
    XnBytes             payload;    ///< 内容区（**借用视图**，随 Arena 生命周期）
} XnArchiveContent;

/**
 * @brief 写归档（把元信息与内容区组装成 XNFormat 容器）。[STABLE]
 * @param[in]  meta    归档元信息（`meta->structSize` 必须为 `sizeof(XnArchiveMeta)`）。
 * @param[in]  payload 内容区（**借用视图**；其内部布局见本头格式规范段）。
 * @param[in]  limits  安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena   Arena（归档字节在其中分配）。
 * @param[out] out     接收归档字节（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_LIMIT 内容区字节数超出上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **写入是纯函数**：同一份元信息 + 同一份内容区 ⇒ 逐字节相同的归档
 *       （`meta->createdUnixMs` 除外——它是**显式传入**的时间戳，不取宿主时钟，
 *       故归档也是可复现的；"不可复现"来自"不传就取当前时间"这种偷懒写法）。
 */
XnStatus XnArchive_Write(const XnArchiveMeta* meta, const XnArchivePayload* payload,
                         const XnFormatLimits* limits, XnArena* arena, XnBytes* out);

/**
 * @brief 读归档（校验魔数 / 版本 / 头 CRC / 内容 CRC）。[STABLE]
 * @param[in]  data   归档字节（**借用视图**，由调用方持有）。
 * @param[in]  len    字节数（必须 >= 0）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena  Arena（标记表在其中分配）。
 * @param[out] out    接收归档内容（`out->structSize` 必须为 `sizeof(XnArchiveContent)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_FAULT 魔数不匹配或容器结构非法。
 * @retval XN_IO_VERSION 主版本不兼容。
 * @retval XN_IO_CRC 头部或内容区 CRC 不符（**整文件拒绝**）。
 * @retval XN_IO_LIMIT 超出安全上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **损坏即拒绝，绝不返回"半个归档"**：内容区 CRC 不符时返回 `XN_IO_CRC`，
 *       **不**写出可用的 `payload`——半份归档比明确的失败危险得多。
 */
XnStatus XnArchive_Read(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                        XnArena* arena, XnArchiveContent* out);

/**
 * @brief 枚举归档内的标记点（两段式）。[STABLE]
 * @param[in]  data 归档字节（**借用视图**）。
 * @param[in]  len  字节数（必须 >= 0）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[out] buf  接收标记数组（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap  `buf` 的容量（元素数）。
 * @param[out] n    接收标记数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法或 `cap < 0`。
 * @retval XN_IO_CRC 归档损坏（**不写** `*n` 与 `buf`）。
 * @retval XN_IO_LIMIT 超出安全上限。
 * @note **失败契约**（`17 篇 §3.1` 主表）：除 `XN_OVERFLOW` 外的一切失败
 *       **必须不写** `*n` 与 `buf`——写 0 与"没有标记"不可区分。
 */
XnStatus XnArchive_AskMarks(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                             XnArchiveMark* buf, int32_t cap, int32_t* n);

/**
 * @brief 把归档内容回放到指定标记（**内容级回放，不触碰活动上下文**）。[STABLE]
 * @param[in]  data   归档字节（**借用视图**）。
 * @param[in]  len    字节数（必须 >= 0）。
 * @param[in]  markId 目标标记 id（必须存在于归档内）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena  Arena（回放结果在其中分配）。
 * @param[out] out    接收回放结果（`out->structSize` 必须为 `sizeof(XnArchiveContent)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_MALFORMED 标记不存在、标记链断裂或记录非法。
 * @retval XN_IO_CRC 归档损坏。
 * @retval XN_IO_LIMIT 超出安全上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **回放的是归档内容，不是引擎状态**（见文件头"当前支持到哪一级"）：
 *       本入口**不**重建实体表、**不**恢复残料模型、**不**改动任何活动刀路。
 *       引擎态回滚的当前粒度仍是 **Arena 整体重置**（`Mem.h` / `Status.h`）。
 * @note 回放规则：基准快照的全部记录 + 目标标记**祖先链**上的全部操作，按操作
 *       表顺序施加（改写覆盖同 id、删除移除同 id）。结果与快照区**同形状**。
 */
XnStatus XnArchive_ReplayToMark(const uint8_t* data, int64_t len, int64_t markId,
                                 const XnFormatLimits* limits, XnArena* arena,
                                 XnArchiveContent* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IO_ARCHIVE_H */
