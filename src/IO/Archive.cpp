/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Archive.cpp
 *  模块:   io（L12 数据交换） / archive（会话归档与增量）
 *  职责:   会话归档的写、读、标记枚举与内容级回放
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **归档回答的是"这个会话当时是什么样"，不是"怎么回滚引擎"**。本层的
 *      `XnArchive_ReplayToMark` 只读归档字节、**不触碰活动上下文**（不重建
 *      实体表、不动残料模型、不改刀路）；引擎态回滚的当前粒度仍是 **Arena
 *      整体重置**（`Mem.h` / `Status.h`），本层不提供"回滚到某 Mark"的引擎态
 *      入口，也不承诺将来会有。
 *
 *      **损坏即拒绝，绝不返回"半个归档"**：内容区 CRC 不符时返回 `XN_IO_CRC`
 *      且**不**写出可用的 `payload`——半份归档比明确的失败危险得多（一个被静默
 *      读坏的归档会让人以为参数还在，几小时后发现某道工序的刀具是错的）。
 *
 *      **增量不存差分字节**：一次增量 = 一串操作（新增/改写/删除），每条挂在
 *      某个标记点下；标记点构成 `parentMarkId` 链。于是"回到任意 Mark" = 基准
 *      快照 + 该 Mark 祖先链上的全部操作。差分编码在会话级归档上不抵它的脆
 *      弱性（一次比特翻转会让整条差分链不可解，而显式操作链的损坏是局部的）。
 *
 *      **不存绝对路径**：归档只记实体 id 与内容，故能在别的机器、别的目录下
 *      打开。
 *
 *      **段标签的编码**：容器段标签是 `u32`，而本层与工程文件层的段名是 **5 个
 *      大写字母**（`ARCHM` / `PAYLD` / `META` / `RESRC` …）。本实现用
 *      **每字符 6 bit 打包**（`A`..`Z` → 1..26，首字符在低位）把段名装进
 *      `u32`：5 字符占 30 bit，`u32` 装得下且**可逆、无碰撞**。若改用"只取前 4
 *      字符"，`ARCHM` 与将来的 `ARCH2` 就会撞车——那是一个静默的错段风险。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 冻结头给出了容器段名（5 字符）与内容区布局，但**没有给出 `ARCHM` 段
 *         内部的字节布局**。本实现定义 `ARCHM` 为 56 字节定长记录（字段顺序
 *         见下），并在 `XnArchiveMeta` 的字段序上逐字段显式编码。待裁：是否把
 *         该布局提升为公共头的显式契约。
 *      ② 冻结头规定"回放结果与快照区同形状"，但**未规定回放产出的内容区前缀**
 *         （标记表 / 操作表是否保留）。本实现的处置：回放结果是一个**纯快照**
 *         ——内容区 = `[u32 nMarks=0][u32 nOps=0][结果记录区]`，即"该 Mark 处
 *         的实体集合"，历史（标记链与操作）不属于结果本身。待裁：是否要求结果
 *         保留原标记表。
 *      ③ 回放的"同 id"口径：冻结头写""改写"覆盖同 id 记录"。本实现以 **id
 *         单独**为键（不叠加类别），与冻结头字面一致；`ADD` 命中既有 id 时按
 *         "后写覆盖先写"处理（与"按操作表顺序施加"一致）。待裁：是否改为
 *         `(类别, id)` 复合键。
 *      ④ `XnArchive_AskMarks` 与 `XnArchive_ReplayToMark` 之外，冻结头未给
 *         归档**版本协商**细则：本实现以 `XnArchiveMeta.versionMajor` 为主
 *         版本（不同即拒读）、`versionMinor` 为次版本（高于读取端即拒读）。
 *      ⑤ **`XnFormatLimits` 的"宿主可收紧"契约已兑现**（rev3；负责人裁定
 *         D-115）：冻结头 `XNFormat.h:183-191` 承诺六个上限字段"`<= 0` = 引擎
 *         默认"且"宿主可收紧、**不可放宽到超过引擎默认**"。rev2 的
 *         `ResolveLimits` 只归一化前三个（`maxBytes` / `maxSectionBytes` /
 *         `maxSections`）⇒ 宿主在 `maxRecords` / `maxDepth` / `maxStringBytes`
 *         上的收紧被**静默忽略**（值恒为引擎默认）⇒ "宿主可收紧"只兑现了一半。
 *         rev3 补齐三项归一化（逐字段 `min(宿主, 默认)`）⇒ 两条规则同时兑现。
 *         本层的**比较点**：`maxRecords` 在 `XnArchive_Read`（`PAYLD` 段的记录
 *         数 = 标记表项数 + 操作表项数，**分配前**判定）与
 *         `XnArchive_ReplayToMark`（快照区记录数）；`maxDepth` 在
 *         `XnArchive_ReplayToMark` 的**祖先链**（祖先链长度 = 目标标记在标记
 *         树里的深度 ⇒ 本层**唯一**的层级深度概念；`maxDepth` 此前全树无人
 *         施加，是一条**空头支票**）；`maxStringBytes` 在本层**无适用点**
 *         （归档格式里没有字符串字段——标记/操作全是数值）⇒ 归一化已接上，
 *         但**无比较点**（如实登记，不凭空造字符串）。
 *         ⚠️ **已关闭**（rev4；0.2.0 清单第 3 项）：`XnArchive_AskMarks` /
 *         `XnArchive_ReplayToMark` 的冻结签名**没有 `limits` 参数** ⇒ 宿主在这
 *         两个入口**无法收紧**任何上限（只能用引擎默认）——本波按负责人**逐字指定**
 *         的签名增了 `limits`（可空 = 用引擎默认）⇒ 两个入口的 `ResolveLimits`
 *         **不再写死 `nullptr`** ⇒ 宿主可收紧 `maxBytes` / `maxRecords` /
 *         `maxDepth`（"宿主可收紧、不可放宽到超过引擎默认"两条规则同时兑现）。
 *         新增比较点：`XnArchive_AskMarks` 的**标记表项数**（`maxRecords`）、
 *         两个入口的**整档字节数**（`maxBytes`，与 `XnArchive_Read` 同口径）。
 *         ⚠️ **待裁**：`maxStringBytes` 在归档格式里**仍无适用点**（无字符串字段）——
 *         归一化已接上，但**无比较点**（本层不凭空造字符串）。
 *
 *      **回放结果不带"存活记录数"**（rev2，clang 构型暴露的死变量清理）：内容区
 *      的快照区**没有条数字段**——记录区由**内容区长度**界定（读侧自己重数，见
 *      `XnArchive_ReplayToMark` 的两遍走）⇒ "存活记录数"这个局部计数**没有消费
 *      方** ⇒ 原 `nAlive` 是死变量（clang `-Wunused-but-set-variable` 判红；gcc
 *      默认不报 ⇒ 只有 clang 构型能发现）⇒ **已删**（不改变任何一个输出字节）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、io/xnformat
 *  导出:   XnArchive_Write、XnArchive_Read、XnArchive_AskMarks、
 *          XnArchive_ReplayToMark
 *  不变量: 标记 id 在归档内唯一；标记的 `parentMarkId` 必指向同归档内的既有标记
 *          或 -1（根）；操作必挂在某标记下；回放结果只含该标记祖先链上的操作
 *  线程:   immutable（纯编解码与回放，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev4  0.2.0 清单第 3 项（**签名变更**）：`XnArchive_AskMarks` /
 *                    `XnArchive_ReplayToMark` 增 `limits` 参数（可空 = 用引擎默认）
 *                    ⇒ 两个入口的 `ResolveLimits` 不再写死 `nullptr` ⇒ 宿主可收紧
 *                    `maxBytes` / `maxRecords` / `maxDepth`（"不可放宽到超过引擎
 *                    默认"的口径不变）。新增比较点：`AskMarks` 的**标记表项数**
 *                    （`maxRecords`，**分配前**判定）、两入口的**整档字节数**
 *                    （`maxBytes`，与 `XnArchive_Read` 同口径）、`ReplayToMark` 的
 *                    **记录数**（`nMarks + nOps`，与 `XnArchive_Read` 同口径）。
 *                    失败契约不变：除 `XN_OVERFLOW` 外的一切失败**不写** `*n` 与
 *                    `buf`；**既有守卫的判据与错误码一字未动**（D-102 ①）。
 *                    公共头改动**由负责人逐字指定**（`include/XN/IO/Archive.h`）。
 *      2026-10-20  rev3  兑现 `XnFormatLimits` 的"宿主可收紧"契约（D-115）：
 *                    `ResolveLimits` 补齐 `maxRecords` / `maxDepth` /
 *                    `maxStringBytes` 三项归一化（逐字段 `min(宿主, 默认)`
 *                    ⇒ "`<= 0` = 引擎默认"与"不可放宽到超过引擎默认"两条规则
 *                    同时兑现），并补两个比较点——`XnArchive_Read` 的 `PAYLD`
 *                    段记录数（**分配前**判定 ⇒ 宿主收紧 `maxRecords` 可拒读）
 *                    与 `XnArchive_ReplayToMark` 的标记树嵌套深度（`maxDepth`
 *                    ⇒ 深度 > 归一后的上限即 `XN_IO_LIMIT`；判据放在**成环
 *                    判定之后** ⇒ 损坏分级不变）。`maxStringBytes` 在归档格式
 *                    里无适用点（无字符串字段）⇒ 如实登记。
 *      2026-10-20  rev2  删死变量 `nAlive`（回放结果的快照区无条数字段 ⇒ 该
 *                    计数无消费方；clang 构型暴露，gcc 不报）——零行为变更。
 *      2026-10-20  rev1  初版（W25 实现组：L12 归档容器实现）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IO/XNFormat.h"
#include "XN/IO/Archive.h"

#include <string.h>

namespace {

// ── 常量（格式事实）────────────────────────────────────────────────────────
constexpr int32_t kAlign = 8;             ///< 8 字节对齐
constexpr int32_t kMarkBytes = 32;        ///< 标记表项字节数
constexpr int32_t kOpHeaderBytes = 40;    ///< 操作记录头字节数
constexpr int32_t kMetaBytes = 56;        ///< `ARCHM` 段字节数
constexpr int32_t kArchiveMajor = 1;      ///< 归档主版本
constexpr int32_t kArchiveMinor = 0;      ///< 归档次版本
constexpr int64_t kDefaultMaxBytes = 2147483648LL;  ///< 整文件上限 2 GiB
constexpr int32_t kDefaultMaxSections = 4096;         ///< 段数上限

/// 段名打包：每字符 6 bit（`A`..`Z` → 1..26），首字符在低位。
constexpr uint32_t TagFromName(const char* name) {
    uint32_t tag = 0;
    for (int32_t i = 0; i < 5; ++i) {
        const char ch = name[i];
        const uint32_t v = (ch >= 'A' && ch <= 'Z')
                               ? static_cast<uint32_t>(ch - 'A' + 1)
                               : 0u;
        tag |= v << (6 * i);
    }
    return tag;
}

constexpr uint32_t kTagArchMeta = TagFromName("ARCHM");  ///< 元信息段标签
constexpr uint32_t kTagPayload  = TagFromName("PAYLD");  ///< 内容区段标签

// ── 显式小端存取（与容器字节序一致；不整块拷贝宿主结构体）────────────────
void PutLe32(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void PutLe64(uint8_t* dst, uint64_t v) {
    for (int32_t b = 0; b < 8; ++b) {
        dst[b] = static_cast<uint8_t>((v >> (8 * b)) & 0xFFu);
    }
}

uint32_t GetLe32(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

uint64_t GetLe64(const uint8_t* src) {
    uint64_t v = 0;
    for (int32_t b = 0; b < 8; ++b) {
        v |= static_cast<uint64_t>(src[b]) << (8 * b);
    }
    return v;
}

/// 向上对齐到 8 字节。
int64_t AlignUp8(int64_t v) {
    const int64_t rem = v % kAlign;
    return (rem == 0) ? v : (v + (kAlign - rem));
}

/// 引擎默认上限（宿主只能收紧）。
XnFormatLimits DefaultLimits() {
    XnFormatLimits lim;
    memset(&lim, 0, sizeof(lim));
    lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
    lim.maxBytes = kDefaultMaxBytes;
    lim.maxSectionBytes = 1073741824LL;
    lim.maxSections = kDefaultMaxSections;
    lim.maxRecords = 100000000;
    lim.maxDepth = 64;
    lim.maxStringBytes = 4096;
    return lim;
}

/// 逐字段取 `min(宿主值, 引擎默认)`。
///
/// @param in 宿主给定的上限（可空 ⇒ 返回全默认）。
/// @return 归一化后的上限副本（**局部副本**；绝不改写调用方的结构体）。
///
/// @note 冻结头 `XNFormat.h:183-191` 承诺"`<= 0` = 引擎默认"与"宿主可收紧、
///       **不可放宽到超过引擎默认**"两条规则 ⇒ 逐字段 `min(宿主, 默认)` **同时**
///       兑现这两条：宿主传 0/负数 ⇒ 取默认；宿主传小于默认的值 ⇒ 取宿主的；
///       宿主传大于默认的值 ⇒ 取默认（**不放宽**）。
/// @note **六个字段全部归一化**（rev3 补齐 `maxRecords` / `maxDepth` /
///       `maxStringBytes`）：rev2 只覆盖前三个 ⇒ 宿主在这三项上的收紧被**静默
///       忽略**（值恒为引擎默认），"宿主可收紧"这条契约只兑现了一半。
XnFormatLimits ResolveLimits(const XnFormatLimits* in) {
    XnFormatLimits out = DefaultLimits();
    if (in == nullptr) {
        return out;
    }
    if (in->maxBytes > 0 && in->maxBytes < out.maxBytes) { out.maxBytes = in->maxBytes; }
    if (in->maxSectionBytes > 0 && in->maxSectionBytes < out.maxSectionBytes) {
        out.maxSectionBytes = in->maxSectionBytes;
    }
    if (in->maxSections > 0 && in->maxSections < out.maxSections) {
        out.maxSections = in->maxSections;
    }
    if (in->maxRecords > 0 && in->maxRecords < out.maxRecords) {
        out.maxRecords = in->maxRecords;
    }
    if (in->maxDepth > 0 && in->maxDepth < out.maxDepth) {
        out.maxDepth = in->maxDepth;
    }
    if (in->maxStringBytes > 0 && in->maxStringBytes < out.maxStringBytes) {
        out.maxStringBytes = in->maxStringBytes;
    }
    return out;
}

// ── 内容区布局（`Archive.h` 的格式规范段）────────────────────────────────
/// 内容区头部视图（偏移相对内容区首字节）。
struct ContentView {
    int32_t nMarks;         ///< 标记数
    int64_t marksOffset;    ///< 标记表偏移
    int32_t nOps;           ///< 增量操作数
    int64_t opsOffset;      ///< 操作表偏移
    int64_t snapshotOffset; ///< 快照区起点
};

/// 记录描述符（一条实体记录；操作表与快照区同形状）。
struct RecDesc {
    uint32_t op;         ///< 操作类型（`XnArchiveOp`）
    uint32_t cls;        ///< 实体类别（`XnArchiveClass`）
    uint64_t id;         ///< 实体 id
    uint32_t bytes;      ///< 载荷字节数
    uint32_t crc;        ///< 载荷 CRC-32
    uint64_t markId;     ///< 所属标记 id
    int64_t  payloadOff; ///< 载荷在内容区中的偏移
};

/// 解析内容区头部（标记表 / 操作表 / 快照区的边界）。
XnStatus ParseContentHeader(const uint8_t* data, int64_t bytes, ContentView* cv) {
    if (bytes < 8) {
        return XN_IO_MALFORMED;
    }
    const uint32_t nMarks = GetLe32(data + 0);
    if (nMarks > 0x7FFFFFFFu) {
        return XN_IO_MALFORMED;
    }
    const int64_t marksOffset = 4;
    const int64_t afterMarks = marksOffset + static_cast<int64_t>(nMarks) * kMarkBytes;
    if (afterMarks > bytes - 4) {
        return XN_IO_MALFORMED;
    }
    const uint32_t nOps = GetLe32(data + afterMarks);
    if (nOps > 0x7FFFFFFFu) {
        return XN_IO_MALFORMED;
    }
    cv->nMarks = static_cast<int32_t>(nMarks);
    cv->marksOffset = marksOffset;
    cv->nOps = static_cast<int32_t>(nOps);
    cv->opsOffset = afterMarks + 4;
    cv->snapshotOffset = cv->opsOffset;
    return XN_OK;
}

/// 解一条标记表项（32 字节）。
void DecodeMark(const uint8_t* src, XnArchiveMark* mk) {
    memset(mk, 0, sizeof(*mk));
    mk->structSize = static_cast<int32_t>(sizeof(XnArchiveMark));
    mk->recordKind = static_cast<int32_t>(GetLe32(src + 16));
    mk->markId = static_cast<int64_t>(GetLe64(src + 0));
    mk->parentMarkId = static_cast<int64_t>(GetLe64(src + 8));
    mk->contentBytes = static_cast<int64_t>(GetLe64(src + 24));
}

/// 解一条记录头（40 字节）。
void DecodeOpHeader(const uint8_t* src, RecDesc* rd) {
    rd->op = GetLe32(src + 0);
    rd->cls = GetLe32(src + 4);
    rd->id = GetLe64(src + 8);
    rd->bytes = GetLe32(src + 16);
    rd->crc = GetLe32(src + 20);
    rd->markId = GetLe64(src + 24);
}

/// 走一条记录：返回下一条记录的起点（`AlignUp(头 + 载荷)`；越界即 -1）。
int64_t NextRecord(const uint8_t* data, int64_t bytes, int64_t pos, RecDesc* rd) {
    if (pos < 0 || pos > bytes - kOpHeaderBytes) {
        return -1;
    }
    DecodeOpHeader(data + pos, rd);
    const int64_t payload = pos + kOpHeaderBytes;
    if (static_cast<int64_t>(rd->bytes) > bytes - payload) {
        return -1;
    }
    rd->payloadOff = payload;
    int64_t next = AlignUp8(payload + static_cast<int64_t>(rd->bytes));
    if (next > bytes) {
        next = payload + static_cast<int64_t>(rd->bytes);   // 末条记录可无尾部填充
    }
    return next;
}

/// 回放用的记录槽（一条实体记录在结果中的位置）。
struct Slot {
    uint64_t id;         ///< 实体 id（回放的"同 id"键）
    uint32_t cls;        ///< 实体类别
    int64_t  payloadOff; ///< 载荷在内容区中的偏移
    uint32_t bytes;      ///< 载荷字节数
    uint32_t crc;        ///< 载荷 CRC-32
    uint64_t markId;     ///< 来源标记 id
    int32_t  removed;    ///< 非 0 = 已被"删除"操作移除
};

/// 找标记下标（线性扫描；确定性）。找不到返回 -1。
int32_t FindMark(const XnArchiveMark* marks, int32_t nMarks, int64_t markId) {
    for (int32_t i = 0; i < nMarks; ++i) {
        if (marks[i].markId == markId) {
            return i;
        }
    }
    return -1;
}

}  // namespace

// ── 写归档 ────────────────────────────────────────────────────────────────
XnStatus XnArchive_Write(const XnArchiveMeta* meta, const XnArchivePayload* payload,
                         const XnFormatLimits* limits, XnArena* arena, XnBytes* out) {
    if (meta == nullptr || payload == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (meta->structSize != static_cast<int32_t>(sizeof(XnArchiveMeta))) {
        return XN_BAD_PARAM;
    }
    if (payload->bytes < 0) {
        return XN_BAD_PARAM;
    }
    if (payload->bytes > 0 && payload->data == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    if (payload->bytes > lim.maxBytes) {
        return XN_IO_LIMIT;
    }
    // ── `ARCHM` 段（56 字节定长记录；字段顺序见文件头）──────────────────
    uint8_t metaBytes[kMetaBytes];
    memset(metaBytes, 0, sizeof(metaBytes));
    const int32_t versionMajor = (meta->versionMajor != 0) ? meta->versionMajor : kArchiveMajor;
    const int32_t versionMinor = (meta->versionMinor != 0) ? meta->versionMinor : kArchiveMinor;
    PutLe32(metaBytes + 0, static_cast<uint32_t>(versionMajor));
    PutLe32(metaBytes + 4, static_cast<uint32_t>(versionMinor));
    PutLe64(metaBytes + 8, static_cast<uint64_t>(meta->baseMarkId));
    PutLe64(metaBytes + 16, static_cast<uint64_t>(meta->nMarks));
    PutLe64(metaBytes + 24, static_cast<uint64_t>(meta->nOps));
    PutLe64(metaBytes + 32, static_cast<uint64_t>(meta->createdUnixMs));
    // 内容区字节数与 CRC 是**派生事实**：按实际内容重算（采信调用方的值必然
    // 写出"读不回来"的归档）。
    PutLe64(metaBytes + 40, static_cast<uint64_t>(payload->bytes));
    PutLe32(metaBytes + 48, XnFormat_Crc32(payload->data, payload->bytes));
    PutLe32(metaBytes + 52, 0u);
    // ── 组装容器（两段：元信息 + 内容区）────────────────────────────────
    XnFormatSegment segs[2];
    memset(segs, 0, sizeof(segs));
    segs[0].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[0].tag = kTagArchMeta;
    segs[0].flags = 0;
    segs[0].data = metaBytes;
    segs[0].bytes = kMetaBytes;
    segs[1].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[1].tag = kTagPayload;
    segs[1].flags = 0;
    segs[1].data = payload->data;
    segs[1].bytes = payload->bytes;
    return XnFormat_Build(segs, 2, &lim, arena, out);
}

// ── 读归档 ────────────────────────────────────────────────────────────────
namespace {

/// 取"元信息段 + 内容区段"（两段缺一即容器结构非法）。
XnStatus OpenArchive(const uint8_t* data, int64_t len, const XnFormatLimits* lim,
                     XnArena* arena, const uint8_t** metaBytes, int64_t* metaLen,
                     const uint8_t** payBytes, int64_t* payLen) {
    XnFormatView view;
    view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
    XnStatus st = XnFormat_Parse(data, len, lim, arena, &view);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = XnFormat_Section(&view, kTagArchMeta, metaBytes, metaLen);
    if (!XN_SUCCEEDED(st)) {
        return XN_IO_FAULT;   // 段缺失 = 容器结构非法
    }
    if (*metaLen != kMetaBytes) {
        return XN_IO_FAULT;
    }
    st = XnFormat_Section(&view, kTagPayload, payBytes, payLen);
    if (!XN_SUCCEEDED(st)) {
        return XN_IO_FAULT;
    }
    return XN_OK;
}

/// 解 `ARCHM` 段。
void DecodeMeta(const uint8_t* src, XnArchiveMeta* meta) {
    memset(meta, 0, sizeof(*meta));
    meta->structSize = static_cast<int32_t>(sizeof(XnArchiveMeta));
    meta->versionMajor = static_cast<int32_t>(GetLe32(src + 0));
    meta->versionMinor = static_cast<int32_t>(GetLe32(src + 4));
    meta->baseMarkId = static_cast<int64_t>(GetLe64(src + 8));
    meta->nMarks = static_cast<int64_t>(GetLe64(src + 16));
    meta->nOps = static_cast<int64_t>(GetLe64(src + 24));
    meta->createdUnixMs = static_cast<int64_t>(GetLe64(src + 32));
    meta->contentBytes = GetLe64(src + 40);
    meta->contentCrc = GetLe32(src + 48);
}

}  // namespace

XnStatus XnArchive_Read(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                        XnArena* arena, XnArchiveContent* out) {
    if (data == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnArchiveContent))) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    if (len > lim.maxBytes) {
        return XN_IO_LIMIT;
    }
    const uint8_t* metaBytes = nullptr;
    int64_t metaLen = 0;
    const uint8_t* pay = nullptr;
    int64_t payLen = 0;
    XnStatus st = OpenArchive(data, len, &lim, arena, &metaBytes, &metaLen, &pay, &payLen);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnArchiveMeta meta;
    DecodeMeta(metaBytes, &meta);
    if (meta.versionMajor != kArchiveMajor || meta.versionMinor > kArchiveMinor) {
        return XN_IO_VERSION;
    }
    if (meta.contentBytes != static_cast<uint64_t>(payLen)) {
        return XN_IO_FAULT;   // 内容区长度与元信息不符 = 结构非法
    }
    if (meta.contentCrc != XnFormat_Crc32(pay, payLen)) {
        return XN_IO_CRC;     // 内容区损坏 ⇒ 整文件拒绝
    }
    ContentView cv;
    if (!XN_SUCCEEDED(ParseContentHeader(pay, payLen, &cv))) {
        return XN_IO_FAULT;
    }
    if (static_cast<int64_t>(cv.nMarks) != meta.nMarks) {
        return XN_IO_FAULT;
    }
    // ── 段记录数上限（`XNFormat.h:189`："单段记录数上限"）────────────────
    //   `PAYLD` 段的记录数 = 标记表项数 + 操作表项数（快照区的记录数由内容区
    //   **长度**界定，不在头部声明 ⇒ 不计入本判据）。
    //   **分配前**判定（ADR-11）：标记表要按 `nMarks` 份 `XnArchiveMark` 申请
    //   Arena 内存 ⇒ 先判上限再申请（一个伪造的超大 `nMarks` 不得先吃内存再失败）。
    //   本判据是**宿主可收紧**的那一半（`lim` 已由 `ResolveLimits` 归一化 ⇒
    //   宿主的更小值生效、更大值被夹到引擎默认 1e8）。
    const int64_t recCount = static_cast<int64_t>(cv.nMarks) + static_cast<int64_t>(cv.nOps);
    if (recCount > lim.maxRecords) {
        return XN_IO_LIMIT;
    }
    XnArchiveMark* marks = nullptr;
    if (cv.nMarks > 0) {
        st = XN_ARENA_NEW(arena, XnArchiveMark, cv.nMarks, &marks);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        for (int32_t i = 0; i < cv.nMarks; ++i) {
            DecodeMark(pay + cv.marksOffset + static_cast<int64_t>(i) * kMarkBytes,
                       &marks[i]);
        }
    }
    out->meta = meta;
    out->nMarks = cv.nMarks;
    out->marks = marks;
    out->payload.structSize = static_cast<int32_t>(sizeof(XnBytes));
    out->payload.data = pay;
    out->payload.bytes = payLen;
    return XN_OK;
}

// ── 枚举标记点（两段式）──────────────────────────────────────────────────
XnStatus XnArchive_AskMarks(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                             XnArchiveMark* buf, int32_t cap, int32_t* n) {
    if (data == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (len < 0 || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (cap > 0 && buf == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    // 整档字节上限（与 `XnArchive_Read` **同口径**：宿主可收紧 ⇒ 收紧生效）。
    if (len > lim.maxBytes) {
        return XN_IO_LIMIT;
    }
    XnArena* arena = nullptr;
    XnStatus st = XnArena_Create(&arena, nullptr);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = XN_OK;
    const uint8_t* metaBytes = nullptr;
    int64_t metaLen = 0;
    const uint8_t* pay = nullptr;
    int64_t payLen = 0;
    int32_t nMarks = 0;
    const uint8_t* marksOffset = nullptr;
    st = OpenArchive(data, len, &lim, arena, &metaBytes, &metaLen, &pay, &payLen);
    if (XN_SUCCEEDED(st)) {
        ContentView cv;
        st = ParseContentHeader(pay, payLen, &cv);
        if (XN_SUCCEEDED(st)) {
            nMarks = cv.nMarks;
            marksOffset = pay + cv.marksOffset;
        }
    }
    // 标记表项数上限（`XNFormat.h:189` "单段记录数上限"）：本入口只枚举**标记表**
    // ⇒ 记录数 = 标记表项数（`XnArchive_Read` 同族口径数的是 `nMarks + nOps`——
    // 那里两个表都要读进来）。**分配前**判定（ADR-11）⇒ 宿主的 `maxRecords`
    // 收紧可拒读（`maxRecords` 的比较点本层此前只落在 `XnArchive_Read` 与
    // `XnArchive_ReplayToMark` 的快照区 ⇒ 本入口是第三个比较点）。
    if (XN_SUCCEEDED(st) && static_cast<int64_t>(nMarks) > lim.maxRecords) {
        st = XN_IO_LIMIT;
    }
    if (XN_SUCCEEDED(st) && nMarks > cap) {
        *n = nMarks;          // `XN_OVERFLOW` 必须写出需求数
        st = XN_OVERFLOW;
    } else if (XN_SUCCEEDED(st)) {
        for (int32_t i = 0; i < nMarks; ++i) {
            DecodeMark(marksOffset + static_cast<int64_t>(i) * kMarkBytes, &buf[i]);
        }
        *n = nMarks;
    }
    XnArena_Destroy(arena);
    return st;
}

// ── 内容级回放（**不触碰活动上下文**）────────────────────────────────────
namespace {

/// 写一条结果记录（40 字节头 + 载荷 + 填充到 8 字节；`op` 恒为"新增"）。
void EmitRecord(uint8_t* dst, const Slot& s, const uint8_t* content) {
    PutLe32(dst + 0, 1u);   // op = 新增（结果区即快照区）
    PutLe32(dst + 4, s.cls);
    PutLe64(dst + 8, s.id);
    PutLe32(dst + 16, s.bytes);
    PutLe32(dst + 20, s.crc);
    PutLe64(dst + 24, s.markId);
    PutLe32(dst + 32, 0u);  // flags
    PutLe32(dst + 36, 0u);  // pad
    if (s.bytes > 0) {
        memcpy(dst + kOpHeaderBytes, content + s.payloadOff, s.bytes);
    }
}

}  // namespace

XnStatus XnArchive_ReplayToMark(const uint8_t* data, int64_t len, int64_t markId,
                                 const XnFormatLimits* limits, XnArena* arena,
                                 XnArchiveContent* out) {
    if (data == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnArchiveContent))) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    // 整档字节上限（与 `XnArchive_Read` **同口径**：宿主可收紧 ⇒ 收紧生效）。
    if (len > lim.maxBytes) {
        return XN_IO_LIMIT;
    }
    const uint8_t* metaBytes = nullptr;
    int64_t metaLen = 0;
    const uint8_t* pay = nullptr;
    int64_t payLen = 0;
    XnStatus st = OpenArchive(data, len, &lim, arena, &metaBytes, &metaLen, &pay, &payLen);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnArchiveMeta meta;
    DecodeMeta(metaBytes, &meta);
    if (meta.versionMajor != kArchiveMajor || meta.versionMinor > kArchiveMinor) {
        return XN_IO_VERSION;
    }
    if (meta.contentBytes != static_cast<uint64_t>(payLen)) {
        return XN_IO_FAULT;
    }
    if (meta.contentCrc != XnFormat_Crc32(pay, payLen)) {
        return XN_IO_CRC;
    }
    ContentView cv;
    if (!XN_SUCCEEDED(ParseContentHeader(pay, payLen, &cv))) {
        return XN_IO_MALFORMED;
    }
    // 记录数上限（`XNFormat.h:189` "单段记录数上限"；与 `XnArchive_Read` **同口径**：
    // 记录数 = 标记表项数 + 操作表项数）⇒ 宿主可收紧。**分配前**判定（ADR-11）。
    const int64_t recCount = static_cast<int64_t>(cv.nMarks) + static_cast<int64_t>(cv.nOps);
    if (recCount > lim.maxRecords) {
        return XN_IO_LIMIT;
    }
    // ── 标记表 ───────────────────────────────────────────────────────────
    XnArchiveMark* marks = nullptr;
    if (cv.nMarks > 0) {
        st = XN_ARENA_NEW(arena, XnArchiveMark, cv.nMarks, &marks);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        for (int32_t i = 0; i < cv.nMarks; ++i) {
            DecodeMark(pay + cv.marksOffset + static_cast<int64_t>(i) * kMarkBytes,
                       &marks[i]);
        }
    }
    const int32_t target = FindMark(marks, cv.nMarks, markId);
    if (target < 0) {
        return XN_IO_MALFORMED;   // 标记不存在
    }
    // ── 祖先链（父标记必指向既有标记或 -1；链断即非法）──────────────────
    int32_t* inChain = nullptr;
    if (cv.nMarks > 0) {
        st = XN_ARENA_NEW(arena, int32_t, cv.nMarks, &inChain);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        for (int32_t i = 0; i < cv.nMarks; ++i) {
            inChain[i] = 0;
        }
    }
    int64_t cur = markId;
    int32_t steps = 0;
    while (cur != -1) {
        const int32_t idx = FindMark(marks, cv.nMarks, cur);
        if (idx < 0) {
            return XN_IO_MALFORMED;   // 标记链断裂
        }
        if (inChain != nullptr) {
            inChain[idx] = 1;
        }
        cur = marks[idx].parentMarkId;
        ++steps;
        if (steps > cv.nMarks) {
            return XN_IO_MALFORMED;   // 标记链成环
        }
    }
    // ── 标记树的**嵌套深度**上限（`XNFormat.h:190`）────────────────────────
    //   祖先链长度 = 目标标记在标记树里的深度（根 = 1）⇒ 这就是本层**唯一**的
    //   "层级深度"概念（`maxDepth` 此前全树无人施加 ⇒ 一条**空头支票**）。
    //   **放在成环判定之后**：成环是**损坏**（`XN_IO_MALFORMED`）、超深是**限额**
    //   （`XN_IO_LIMIT`）——两者的分级不得互相吞掉（D-102 ①：既有守卫判据与
    //   错误码不动）。
    if (steps > lim.maxDepth) {
        return XN_IO_LIMIT;
    }
    // ── 走操作表（定位快照区起点）────────────────────────────────────────
    int64_t pos = cv.opsOffset;
    for (int32_t i = 0; i < cv.nOps; ++i) {
        RecDesc rd;
        const int64_t next = NextRecord(pay, payLen, pos, &rd);
        if (next < 0) {
            return XN_IO_MALFORMED;
        }
        pos = next;
    }
    cv.snapshotOffset = pos;
    // ── 槽位表（快照记录为初始状态）──────────────────────────────────────
    int32_t nSlots = 0;
    int32_t capSlots = 0;
    Slot* slots = nullptr;
    int32_t* order = nullptr;
    int32_t nOrder = 0;
    // 先数一遍快照记录数（两遍走：先定容，再填）
    {
        int64_t p = cv.snapshotOffset;
        int32_t count = 0;
        while (p < payLen) {
            RecDesc rd;
            const int64_t next = NextRecord(pay, payLen, p, &rd);
            if (next < 0) {
                return XN_IO_MALFORMED;
            }
            p = next;
            ++count;
            if (count > lim.maxRecords) {
                return XN_IO_LIMIT;
            }
        }
        capSlots = count + cv.nOps + 1;
        st = XN_ARENA_NEW(arena, Slot, capSlots, &slots);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        st = XN_ARENA_NEW(arena, int32_t, capSlots, &order);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    // 填入快照记录
    {
        int64_t p = cv.snapshotOffset;
        while (p < payLen && nSlots < capSlots) {
            RecDesc rd;
            const int64_t next = NextRecord(pay, payLen, p, &rd);
            if (next < 0) {
                return XN_IO_MALFORMED;
            }
            Slot& s = slots[nSlots];
            s.id = rd.id;
            s.cls = rd.cls;
            s.payloadOff = rd.payloadOff;
            s.bytes = rd.bytes;
            s.crc = rd.crc;
            s.markId = rd.markId;
            s.removed = 0;
            // 按 id 插入有序索引（稳定：同 id 时按槽序）
            int32_t k = nOrder;
            while (k > 0 && slots[order[k - 1]].id > s.id) {
                order[k] = order[k - 1];
                --k;
            }
            order[k] = nSlots;
            ++nOrder;
            ++nSlots;
            p = next;
        }
    }
    // ── 施加祖先链上的操作（按操作表顺序）───────────────────────────────
    {
        int64_t p = cv.opsOffset;
        for (int32_t i = 0; i < cv.nOps; ++i) {
            RecDesc rd;
            const int64_t next = NextRecord(pay, payLen, p, &rd);
            if (next < 0) {
                return XN_IO_MALFORMED;
            }
            p = next;
            // 该操作是否在目标标记的祖先链上
            const int32_t midx = FindMark(marks, cv.nMarks, static_cast<int64_t>(rd.markId));
            const bool onChain = (midx >= 0 && inChain != nullptr && inChain[midx] != 0);
            if (!onChain) {
                continue;
            }
            if (rd.op == 3u) {   // 删除：移除同 id 记录
                int32_t k = 0;
                while (k < nOrder) {
                    if (slots[order[k]].id == rd.id) {
                        slots[order[k]].removed = 1;
                        for (int32_t j = k; j + 1 < nOrder; ++j) {
                            order[j] = order[j + 1];
                        }
                        --nOrder;
                        continue;
                    }
                    ++k;
                }
                continue;
            }
            // 新增 / 改写：命中既有 id 即覆盖（后写覆盖先写）
            int32_t hit = -1;
            int32_t k = 0;
            while (k < nOrder) {
                if (slots[order[k]].id == rd.id) {
                    hit = order[k];
                    break;
                }
                ++k;
            }
            if (hit >= 0) {
                Slot& s = slots[hit];
                s.cls = rd.cls;
                s.payloadOff = rd.payloadOff;
                s.bytes = rd.bytes;
                s.crc = rd.crc;
                s.markId = rd.markId;
                s.removed = 0;
                continue;
            }
            if (nSlots >= capSlots) {
                return XN_IO_LIMIT;
            }
            Slot& s = slots[nSlots];
            s.id = rd.id;
            s.cls = rd.cls;
            s.payloadOff = rd.payloadOff;
            s.bytes = rd.bytes;
            s.crc = rd.crc;
            s.markId = rd.markId;
            s.removed = 0;
            int32_t j = nOrder;
            while (j > 0 && slots[order[j - 1]].id > s.id) {
                order[j] = order[j - 1];
                --j;
            }
            order[j] = nSlots;
            ++nOrder;
            ++nSlots;
        }
    }
    // ── 产出结果内容区（纯快照：标记表与操作表为空）──────────────────────
    int64_t total = 8;
    for (int32_t i = 0; i < nSlots; ++i) {
        if (slots[i].removed != 0) {
            continue;
        }
        total += AlignUp8(static_cast<int64_t>(kOpHeaderBytes) + slots[i].bytes);
    }
    if (total > lim.maxBytes) {
        return XN_IO_LIMIT;
    }
    void* raw = nullptr;
    st = XnArena_Alloc(arena, total, kAlign, &raw);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    uint8_t* result = static_cast<uint8_t*>(raw);
    memset(result, 0, static_cast<size_t>(total));
    PutLe32(result + 0, 0u);   // nMarks = 0
    PutLe32(result + 4, 0u);   // nOps = 0
    int64_t w = 8;
    for (int32_t i = 0; i < nSlots; ++i) {
        if (slots[i].removed != 0) {
            continue;
        }
        EmitRecord(result + w, slots[i], pay);
        w += AlignUp8(static_cast<int64_t>(kOpHeaderBytes) + slots[i].bytes);
    }
    XnArchiveMeta rmeta;
    memset(&rmeta, 0, sizeof(rmeta));
    rmeta.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta));
    rmeta.versionMajor = kArchiveMajor;
    rmeta.versionMinor = kArchiveMinor;
    rmeta.baseMarkId = markId;
    rmeta.nMarks = 0;
    rmeta.nOps = 0;
    rmeta.createdUnixMs = meta.createdUnixMs;
    rmeta.contentBytes = static_cast<uint64_t>(total);
    rmeta.contentCrc = XnFormat_Crc32(result, total);
    out->meta = rmeta;
    out->nMarks = 0;
    out->marks = nullptr;
    out->payload.structSize = static_cast<int32_t>(sizeof(XnBytes));
    out->payload.data = result;
    out->payload.bytes = total;
    return XN_OK;
}
