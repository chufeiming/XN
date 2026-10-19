/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   XNFormat.h
 *  模块:   io（L12 数据交换） / xnformat（XN 自有二进制格式容器）
 *  职责:   XN 自有格式的容器原语：文件头 / 段表 / 标量编解码 / CRC / 安全上限
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **外部交换走 STEP，内部归档走 XNFormat**（双轨制）。外部交换格式（STEP /
 *      IGES）由同族几何内核 XK 承担，XN 不重造几何（`00 篇 §2` 依赖纪律）；XN
 *      自有的二进制格式只服务于**本引擎自己的数据**：工程文件、会话归档、刀路存档。
 *      这条分工决定了本头的三条硬约束：
 *
 *      ① **跨编译器可复现**：文件里**不得出现 `sizeof`、结构体填充或宿主字节序**
 *         ——同一份工程文件必须在 MSVC / GCC / Clang 上解出**逐位相同**的结果。
 *         故本头规定**显式字段宽度 + 固定小端字节序 + 8 字节对齐**，所有载荷
 *         按标量逐个编解码（`XnFormat_Writer_Put` / `XnFormat_Reader_Get`），
 *         **禁止整块 memcpy 宿主结构体**。这是本层与"随手 fwrite 一个 struct"的
 *         根本分野：后者的文件内容随编译器、编译选项、平台而变。
 *
 *      ② **浮点表示唯一**：文件里的实数恒为 **IEEE-754 binary64**（8 字节）、
 *         小端存放。**禁止依赖宿主 `long double` 宽度**（x86 为 80 位扩展精度、
 *         ARM 为 128 位四精度；一旦让宽度渗进文件，同一份文件在不同平台解出的
 *         尾数就不同，"可重现"当场失效）。
 *
 *      ③ **损坏分级报告，绝不静默加载半个文件**（`01 篇 §8` 安全性设计）：
 *         本头把损坏分成三级，各有明确处置：
 *         - **级 1（容器级 · 致命）**：魔数不匹配、头部 CRC 不符、长度不足。
 *           ⇒ 整文件拒绝，返回 `XN_IO_CRC` / `XN_IO_FAULT`。
 *         - **级 2（段级 · 可定位）**：头部完好但某段 CRC 不符。
 *           ⇒ 报出**段下标与段标签**（`XnFormatView.badSection`）；**默认仍拒绝
 *             整文件**，确需"只丢坏段"的宿主必须显式决策——本层**不自动降级**，
 *             因为"悄悄少加载一段"在 CAM 里等于"少一道工序"。
 *         - **级 3（记录级 · 可定位到条）**：段内某条记录的字段越界。
 *           ⇒ 报出**记录下标 + 字段名**（见 `CL.h` 的 `XnClResult` / `XnClField`）。
 *
 *      **安全上限是硬闸不是装饰**（`01 篇 §8`）：CL 数据与工程文件全部来自外部，
 *      一个"声明 4 GB 载荷、实则 40 字节"的畸形文件若被信任，会在分配阶段把宿主
 *      拖垮。故 `XnFormatLimits` 给出长度 / 段数 / 实例数 / 递归深度 / 字符串长度的
 *      限额，超限即 `XN_IO_LIMIT`，**在分配发生前**中止。
 *
 *      **表段编码约定（各格式的"表"统一按此编码）**：`u32 count`（记录数），其后
 *      逐条 `u32 bytes`（该记录字节数）+ 该记录字节；记录体内部按各格式定义的
 *      字段顺序**逐字段显式编码**（`XnFormatScalar` 线型）。**变长记录自带长度**
 *      ⇒ 读方不靠猜即可跳过未知字段（旧记录能被新读方安全跳过），而新记录不会被
 *      旧读方错位解析——旧读方遇到超出预期的记录长度即报 `XN_IO_MALFORMED`。
 *      字符串按 `u32 bytes` + UTF-8 字节编码（**不含结尾 NUL**）。
 *
 *      **本头是 L12 的基座头**：IO 段的结构化失败分类（`XnIoFault`）与容器原语都在
 *      此，`CL.h` / `Archive.h` / `Project.h` 依赖它。**本层不碰文件系统**——
 *      读文件是宿主的责任（路径、权限、编码都由宿主掌控），本层只处理**字节**。
 *
 *      **IO 段错误码清单（待负责人统一补进 `Core/Status.h`）**：`Core/Status.h`
 *      已冻结，本轮**不改它**，故这 5 个 IO 段码**临时**定义在本文件：
 *      `XN_IO_FAULT`（通用 IO 段失败）/ `XN_IO_VERSION`（版本不兼容）/
 *      `XN_IO_CRC`（校验和不符）/ `XN_IO_LIMIT`（超出安全上限）/
 *      `XN_IO_MALFORMED`（结构或记录非法）。
 *      ⇒ **迁移说明**：负责人把它们补进 `Status.h` 后，本文件的定义**应删除**
 *      （一次性迁移，不是双份定义）。故此处用 `#ifndef` 包裹：迁移前后都只有一个
 *      定义生效，迁移本身不产生重定义告警。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem（L0 底座；不依赖任何其它层）
 *  导出:   XnIoFault、XnFormatScalar、XnFormatHeader、XnFormatChunk、
 *          XnFormatLimits、XnFormatSegment、XnFormatView、XnBytes、
 *          XnFormatWriter、XnFormatReader、XnFormat_Crc32、XnFormat_ScalarBytes、
 *          XnFormat_Writer_*、XnFormat_Reader_*、XnFormat_Build、
 *          XnFormat_Parse、XnFormat_Section、XnFormat_FaultText
 *  不变量: 文件头恒 32 字节且段表项恒 32 字节；文件内所有多字节量恒为小端；
 *          文件内所有实数恒为 IEEE-754 binary64；段偏移恒 8 字节对齐；
 *          `XnFormatView.badSection` 为 -1 当且仅当全部段 CRC 校验通过
 *  线程:   immutable（纯编解码，无状态；写入器独占其 Arena）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（阶段二：L12 数据交换契约冻结；IO 段错误码与
 *                    `XnIoFault` 临时定义于本头，待负责人统一并入 `Status.h`）
 *      2026-10-20  rev2  `XnFormatView` **末尾追加** `base` / `totalBytes`
 *                    （负责人裁定 D-39）。缺口：`XnFormat_Section` 的冻结契约要求
 *                    "复核该段 CRC"并"指向调用方原始字节缓冲"，而视图**没有基址
 *                    字段** ⇒ 实现只能靠内部前置槽魔数反推基址（隐藏不变式，
 *                    属"在实现里偷偷绕过"）。追加基址后视图**自足**，
 *                    契约可被直接满足。**C 级 ABI 变更**（结构体布局），
 *                    基线 0.1.0 未发布故此刻追加零成本。
 *============================================================================*/
#ifndef XN_IO_XNFORMAT_H
#define XN_IO_XNFORMAT_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ───────────────────────────────────────────────────────────────────────────
 * IO 段错误码（`XN_SEG_IO`）
 * 说明：`Core/Status.h` 已冻结，本轮不改它，故这 5 个码**临时**定义于本头。
 *      负责人并入 `Status.h` 后应删除此处定义（一次性迁移）。用 `#ifndef` 包裹
 *      是为了让"迁移前"与"迁移后"两个状态都只有一个定义生效。
 * ──────────────────────────────────────────────────────────────────────── */
/* ⚠️ IO 段的 5 个错误码宏**已并入 `Core/Status.h`**（2026-10-13，负责人统一补入）。
 * 此处原先的 `#ifndef` 临时定义**已删除**——保留会造成"错误码定义在两个地方"，
 * 而 `Status.h` 是错误码的**唯一事实源**（`01 篇 §6`：错误码分层，公共头中定义）。
 * 段失败细分枚举 `XnIoFault` 仍留在本头（与 `XnPrepFault` / `XnStratFault` 同一先例：
 * 细分分类归对应层，错误码宏归 L0）。
 */

/* ───────────────────────────────────────────────────────────────────────────
 * 容器常量（属 ABI：文件布局的事实源，改动即改格式）
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_FORMAT_MAGIC          0x4D464E58  ///< 文件魔数：字节 'X','N','F','M'（小端读）
#define XN_FORMAT_VERSION_MAJOR  1           ///< 容器主版本（不兼容变更 ⇒ +1）
#define XN_FORMAT_VERSION_MINOR  0           ///< 容器次版本（仅追加字段 ⇒ +1）
#define XN_FORMAT_HEADER_BYTES   32          ///< 文件头字节数（固定）
#define XN_FORMAT_SECTION_BYTES  32          ///< 段表项字节数（固定）
#define XN_FORMAT_ALIGN          8           ///< 段载荷区的对齐字节数

/// L12 IO 段的结构化失败分类（`XN_IO_FAULT` 的原因出参）[STABLE]
typedef enum XnIoFault {
    XN_IOFAULT_OK          = 0,  ///< 无失败
    XN_IOFAULT_MAGIC       = 1,  ///< 魔数不匹配：不是 XN 容器文件
    XN_IOFAULT_VERSION     = 2,  ///< 主版本不同：无法读取
    XN_IOFAULT_CRC         = 3,  ///< 校验和不符：内容损坏（头部或某段）
    XN_IOFAULT_TRUNCATED   = 4,  ///< 长度不足：文件被截断
    XN_IOFAULT_LIMIT       = 5,  ///< 超出安全上限：疑似畸形/炸弹文件
    XN_IOFAULT_MALFORMED   = 6,  ///< 结构非法：字段越界/引用不闭合/记录非法
    XN_IOFAULT_UNSUPPORTED = 7,  ///< 不支持的形态或版本（次版本高于读取端）
    XN_IOFAULT_MISSING     = 8,  ///< 引用的资源缺失（工程文件/归档依赖未就位）
    XN_IOFAULT_ROUNDTRIP   = 9,  ///< 往返不等价：导入结果与原始记录逐位不同
    XN_IOFAULT_OTHER       = 10  ///< 其它
} XnIoFault;

/// 标量线型（XNFormat 唯一允许出现在文件里的标量宽度）[STABLE]
typedef enum XnFormatScalar {
    XN_FMT_NONE = 0,  ///< 哨兵：未指定（非法）
    XN_FMT_U16  = 1,  ///< 无符号 16 位（2 字节，小端）
    XN_FMT_U32  = 2,  ///< 无符号 32 位（4 字节，小端）
    XN_FMT_U64  = 3,  ///< 无符号 64 位（8 字节，小端）
    XN_FMT_I32  = 4,  ///< 有符号 32 位（4 字节，小端）
    XN_FMT_I64  = 5,  ///< 有符号 64 位（8 字节，小端）
    XN_FMT_F64  = 6   ///< IEEE-754 binary64 实数（8 字节，小端）
} XnFormatScalar;

/** 容器头（内存描述；**磁盘布局是显式的 32 字节**，见下方布局表）[STABLE]
 *
 *  @note **磁盘布局（字节偏移 · 小端）**：
 *        `0:u32 magic` / `4:u16 versionMajor` / `6:u16 versionMinor` /
 *        `8:u32 headerBytes(=32)` / `12:u32 flags(=0)` / `16:u64 payloadBytes` /
 *        `24:u32 nSections` / `28:u32 headerCrc`。
 *        `headerCrc` 覆盖字节 `[0,28)`。
 */
typedef struct XnFormatHeader {
    int32_t  structSize;    ///< 必须为 `sizeof(XnFormatHeader)`；版本化打头
    uint32_t magic;         ///< 恒为 `XN_FORMAT_MAGIC`；不匹配即"不是本格式文件"
    int32_t  versionMajor;  ///< 主版本（与 `XN_FORMAT_VERSION_MAJOR` 不同即拒绝）
    int32_t  versionMinor;  ///< 次版本（高于读取端 ⇒ 拒绝；低于读取端 ⇒ 按缺省补齐）
    uint32_t headerCrc;     ///< 头部 CRC-32（覆盖 `[0,28)` 字节）
    uint64_t payloadBytes;  ///< 载荷区总字节数（段表之后的所有字节）
    int32_t  nSections;     ///< 段数（受 `XnFormatLimits.maxSections` 约束）
    int32_t  reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
} XnFormatHeader;

/** 段表项（内存描述；**磁盘布局是显式的 32 字节**）[STABLE]
 *
 *  @note **磁盘布局（字节偏移 · 小端）**：
 *        `0:u32 tag` / `4:u32 flags(=0)` / `8:u64 offset` / `16:u64 bytes` /
 *        `24:u32 crc` / `28:u32 reserved(=0)`。
 *        `offset` 自**文件首字节**起算；`crc` 覆盖该段的 `bytes` 个字节。
 */
typedef struct XnFormatChunk {
    int32_t  structSize;    ///< 必须为 `sizeof(XnFormatChunk)`；版本化打头
    uint32_t tag;           ///< 段标签（由各格式定义，如 "META" / "TOOL"）
    int32_t  flags;         ///< 段标志（当前恒 0；保留位）
    int64_t  offset;        ///< 段载荷在文件中的字节偏移（8 字节对齐）
    int64_t  bytes;         ///< 段载荷字节数
    uint32_t crc;           ///< 段载荷 CRC-32
    int32_t  reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
} XnFormatChunk;

/// 容器安全上限（版本化；宿主可收紧，**不可放宽到超过引擎默认**）[STABLE]
typedef struct XnFormatLimits {
    int32_t  structSize;      ///< 必须为 `sizeof(XnFormatLimits)`；版本化打头
    int64_t  maxBytes;        ///< 整文件字节上限（<= 0 = 用引擎默认 2 GiB）
    int64_t  maxSectionBytes; ///< 单段字节上限（<= 0 = 用引擎默认 1 GiB）
    int32_t  maxSections;     ///< 段数上限（<= 0 = 用引擎默认 4096）
    int32_t  maxRecords;      ///< 单段记录数上限（<= 0 = 用引擎默认 1e8）
    int32_t  maxDepth;        ///< 递归深度上限（<= 0 = 用引擎默认 64）
    int32_t  maxStringBytes;  ///< 单个字符串字节上限（<= 0 = 用引擎默认 4096）
} XnFormatLimits;

/// 容器段输入（组装用；`XnFormat_Build` 的元素）[STABLE]
typedef struct XnFormatSegment {
    int32_t   structSize;   ///< 必须为 `sizeof(XnFormatSegment)`；版本化打头
    uint32_t  tag;          ///< 段标签（由各格式定义）
    int32_t   flags;        ///< 段标志（当前恒 0；保留位）
    const uint8_t* data;    ///< 段载荷（**借用视图**；可空 ⇒ 空段）
    int64_t   bytes;        ///< 段载荷字节数
} XnFormatSegment;

/// 容器解析视图（读入结果；段表数组随 Arena 生命周期）[STABLE]
typedef struct XnFormatView {
    int32_t   structSize;   ///< 必须为 `sizeof(XnFormatView)`；版本化打头
    XnFormatHeader header;  ///< 已校验的容器头（魔数/头部 CRC/版本均已通过）
    int32_t   nSections;    ///< 段数
    int32_t   badSection;   ///< 首个 CRC 不符的段下标（-1 = 全部段完好）
    const XnFormatChunk* sections; ///< 段表（**借用视图**，随 Arena 生命周期）
    /* ── rev2 追加（2026-10-20，负责人裁定 D-39）───────────────────────────
     * **末尾追加，不动既有字段的偏移**（"只追加不重排"）。 */
    const uint8_t* base;    ///< 容器原始字节缓冲首地址（**借用视图**）
                           ///< 段载荷位于 `base + sections[i].offset`。
                           ///< 有了它，`XnFormat_Section` 才能**复核该段 CRC**
                           ///< 并返回指向原始缓冲的载荷指针——这两件事都是
                           ///< `XnFormat_Section` 的冻结契约所要求的。
                           ///< 追加前视图**没有基址字段**，实现只能靠内部
                           ///< 前置槽魔数反推，属"在实现里偷偷绕过"，故补此项。
    int64_t   totalBytes;   ///< 容器原始缓冲总字节数（供边界校验）
} XnFormatView;

/// 字节块视图（**借用**；生命周期随产生它的 Arena）[STABLE]
typedef struct XnBytes {
    int32_t   structSize;   ///< 必须为 `sizeof(XnBytes)`；版本化打头
    const uint8_t* data;    ///< 字节首地址（借用视图；不可释放/改写）
    int64_t   bytes;        ///< 字节数
} XnBytes;

/// XNFormat 写入器（不透明；布局私有，只经 `XnFormat_Writer_*` 接口访问）[STABLE]
typedef struct XnFormatWriter XnFormatWriter;

/** XNFormat 读取器（**调用方持有的 POD**；不分配、不拥有底层字节）[STABLE]
 *
 *  @note `pos` 是公开的游标：调用方可直接改写它定位到任意边界（前提是该边界
 *        落在 `[0, len]` 内），本头不提供单独的 seek 入口——多一个入口就多
 *        一处"越界时写不写 `pos`"的失败契约要写。
 */
typedef struct XnFormatReader {
    int32_t        structSize; ///< 必须为 `sizeof(XnFormatReader)`；版本化打头
    const uint8_t* data;       ///< 底层字节（**借用视图**，由调用方持有）
    int64_t        len;        ///< 底层字节数
    int64_t        pos;        ///< 当前读位置（字节）
} XnFormatReader;

/**
 * @brief 计算 CRC-32（IEEE 802.3：反射式，多项式 0xEDB88320，初值 0xFFFFFFFF，
 *        末值异或 0xFFFFFFFF）。[STABLE]
 * @param[in] data 待校验字节（可空 ⇒ 当 `len` 为 0 处理）。
 * @param[in] len  字节数（<= 0 ⇒ 返回 0）。
 * @return CRC-32 值（32 位无符号）。
 * @note **选它是因为它有硬件实现与既有工具链**：zlib / PNG / Ethernet 同款，
 *       宿主可用现成实现交叉校验。**CRC-32 不是加密哈希**——它只防"传输损坏"
 *       与"意外截断"，不防**恶意篡改**（攻击者可以重算 CRC）。需要防篡改时
 *       须另加签名，本层不做。
 */
uint32_t XnFormat_Crc32(const uint8_t* data, int64_t len);

/**
 * @brief 取标量线型的字节宽度。[STABLE]
 * @param[in] type 标量线型。
 * @return 字节宽度（2 / 4 / 8）；`XN_FMT_NONE` 或非法值返回 0。
 */
int32_t XnFormat_ScalarBytes(XnFormatScalar type);

/**
 * @brief 在 Arena 中创建写入器。[STABLE]
 * @param[in]  arena Arena（写入器的缓冲在其中分配与增长）。
 * @param[out] out   接收写入器指针。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `arena` 或 `out` 为 NULL。
 * @retval XN_OOM Arena 配额不足。
 * @note 写入器**只增不减**：缓冲区按需翻倍，超过配额即 `XN_OOM`，不做部分写入。
 */
XnStatus XnFormat_Writer_Create(XnArena* arena, XnFormatWriter** out);

/**
 * @brief 向写入器追加标量数组（**小端**编码）。[STABLE]
 * @param[in,out] w    写入器。
 * @param[in]     type 标量线型（决定源数组的元素类型与字节宽度）。
 * @param[in]     src  源数组首地址（`count` 个元素；`count == 0` 时可空）。
 * @param[in]     count 元素个数（必须 >= 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`type` 为哨兵或 `count < 0`）。
 * @retval XN_OOM Arena 配额不足。
 * @note **这是本层唯一的写标量途径**：调用方**不得**自行 `memcpy` 宿主结构体
 *       （其填充与字节序随编译器而变），必须逐字段按本入口编码。
 */
XnStatus XnFormat_Writer_Put(XnFormatWriter* w, XnFormatScalar type,
                              const void* src, int32_t count);

/**
 * @brief 把写入位置补齐到 `align` 的整数倍（写入 0 字节）。[STABLE]
 * @param[in,out] w     写入器。
 * @param[in]     align 对齐字节数（2 的幂；<= 0 ⇒ 用 `XN_FORMAT_ALIGN`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `w` 为 NULL。
 * @retval XN_OOM Arena 配额不足。
 * @note 段载荷区恒 8 字节对齐（`XN_FORMAT_ALIGN`）——段偏移是对齐要求的直接
 *       产物，不对齐会让跨编译器复现失去保证。
 */
XnStatus XnFormat_Writer_Align(XnFormatWriter* w, int32_t align);

/**
 * @brief 查写入器当前已写字节数。[STABLE]
 * @param[in] w 写入器（可空 ⇒ 返回 0）。
 * @return 已写字节数。
 */
int64_t XnFormat_Writer_Bytes(const XnFormatWriter* w);

/**
 * @brief 取写入器当前缓冲的只读视图。[STABLE]
 * @param[in]  w     写入器（可空 ⇒ 返回 NULL）。
 * @param[out] bytes 接收字节数（可空）。
 * @return 缓冲首地址（**借用视图**，随写入器/Arena 生命周期；不可改写）。
 */
const uint8_t* XnFormat_Writer_Data(const XnFormatWriter* w, int64_t* bytes);

/**
 * @brief 初始化读取器（**不分配、不复制**底层字节）。[STABLE]
 * @param[out] r    接收读取器（调用方持有；通常是栈上局部量）。
 * @param[in]  data 底层字节（**借用视图**，调用方保证其生命周期覆盖读取全过程）。
 * @param[in]  len  字节数（必须 >= 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `r` 为 NULL 或 `len < 0`。
 * @note 读取器**不拥有** `data`：调用方释放底层缓冲前必须先用完读取器。
 */
XnStatus XnFormat_Reader_Init(XnFormatReader* r, const uint8_t* data, int64_t len);

/**
 * @brief 从读取器取标量数组（**小端**解码）。[STABLE]
 * @param[in,out] r     读取器。
 * @param[in]     type  标量线型（决定目的数组的元素类型与字节宽度）。
 * @param[out]    dst   目的数组首地址（容量须 >= `count` 个元素）。
 * @param[in]     count 元素个数（必须 >= 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`type` 为哨兵或 `count < 0`）。
 * @retval XN_IO_MALFORMED 剩余字节不足（**不写出参**）。
 * @note 失败时**不写** `dst`——半写出的数组比不写更危险（`17 篇 §3.1` 失败契约）。
 */
XnStatus XnFormat_Reader_Get(XnFormatReader* r, XnFormatScalar type,
                              void* dst, int32_t count);

/**
 * @brief 组装 XNFormat 容器（头 + 段表 + 载荷区）。[STABLE]
 * @param[in]  segments 段输入数组（`nSegments` 个；**借用视图**，本函数复制其内容）。
 * @param[in]  nSegments 段数（必须 > 0）。
 * @param[in]  limits  安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena   Arena（容器字节在其中分配）。
 * @param[out] out     接收容器字节（借用视图，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_IO_LIMIT 段数或某段字节数超出安全上限。
 * @retval XN_OOM Arena 配额不足。
 * @note 段载荷按 `XnFormatSegment` 的给出顺序排列，段偏移与每段 CRC 由本函数
 *       计算——**调用方不得自行填写偏移**，那是本层唯一的偏移事实源。
 */
XnStatus XnFormat_Build(const XnFormatSegment* segments, int32_t nSegments,
                         const XnFormatLimits* limits, XnArena* arena, XnBytes* out);

/**
 * @brief 解析 XNFormat 容器（**逐级校验**：魔数 → 头部 CRC → 版本 → 长度 →
 *        段表 → 逐段 CRC）。[STABLE]
 * @param[in]  data   容器字节（**借用视图**，由调用方持有）。
 * @param[in]  len    字节数（必须 >= 0）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena  Arena（段表数组在其中分配）。
 * @param[out] out    接收解析视图（`out->structSize` 必须为 `sizeof(XnFormatView)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_FAULT 魔数不匹配或容器结构非法（详见 `out->header`）。
 * @retval XN_IO_VERSION 主版本不兼容。
 * @retval XN_IO_CRC 头部 CRC 不符，或**某段** CRC 不符（坏段下标见 `out->badSection`）。
 * @retval XN_IO_LIMIT 超出安全上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **段级损坏不自动降级**：返回 `XN_IO_CRC` 时 `out->badSection >= 0`，
 *       指明第一个坏段；**整文件默认拒绝**。确需"只丢坏段"的宿主必须显式决策
 *       （`01 篇 §8` 的"损坏分级处理"要求分级**报告**，不要求自动容错）。
 */
XnStatus XnFormat_Parse(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                         XnArena* arena, XnFormatView* out);

/**
 * @brief 取某段的载荷（按标签查找；并**复核该段 CRC**）。[STABLE]
 * @param[in]  view  容器解析视图。
 * @param[in]  tag   段标签。
 * @param[out] data  接收段载荷首地址（**借用视图**，指向调用方原始字节缓冲）。
 * @param[out] bytes 接收段载荷字节数（可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或该标签不存在。
 * @retval XN_IO_CRC 该段 CRC 不符。
 */
XnStatus XnFormat_Section(const XnFormatView* view, uint32_t tag,
                           const uint8_t** data, int64_t* bytes);

/**
 * @brief 取 IO 段失败的文本描述。[STABLE]
 * @param[in] fault 失败种类。
 * @return 文本常量，恒非 NULL；未登记值返回 `XN_IOFAULT_` 族名 + `UNKNOWN` 拼成的哨兵文本
 *         （**该串是字面量、不是符号**）。
 * @note 与 `XnStatus_Text` 同风格：诊断路径上不得再失败。
 * @see XnIoFault
 */
const char* XnFormat_FaultText(XnIoFault fault);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IO_XNFORMAT_H */
