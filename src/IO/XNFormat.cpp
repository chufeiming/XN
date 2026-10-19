/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   XNFormat.cpp
 *  模块:   io（L12 数据交换） / xnformat（XN 自有二进制格式容器）
 *  职责:   XNFormat 容器实现：CRC-32、标量小端编解码、写入器/读取器、
 *          容器组装与逐级解析
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是"文件格式"的唯一事实源**。凡进入 XNFormat 容器的字节，都
 *      必须经本文件的标量入口逐字段编码；**任何地方都不允许整块拷贝宿主结构
 *      体**——`sizeof` 与编译器填充会随平台漂移，整块拷贝写出的文件在 MSVC 与
 *      GCC 上解出不同结果，"跨编译器可复现"当场失效。
 *
 *      **三级 CRC 的分工**（`XNFormat.h` 的损坏分级）：
 *      ① 头部 CRC 覆盖字节 `[0,28)`——它保护魔数、版本、段数与载荷长度，是
 *         "这文件是不是本格式、头有没有坏"的第一道闸；
 *      ② 段表项 CRC 覆盖该段的载荷字节——它把"哪一段坏了"定位到段下标；
 *      ③ 记录级校验由上层格式承担（CL 的记录 CRC、工程文件的记录域校验）。
 *      三级**各自独立**：头部 CRC 通过不代表段没坏，故解析必须逐段再校。
 *
 *      **显式小端 + 8 字节对齐**：所有多字节量按字节序**逐字节**写入（不依赖
 *      宿主字节序），实数恒为 IEEE-754 binary64（8 字节）；段载荷偏移恒为
 *      8 字节对齐（`XN_FORMAT_ALIGN`），以保证同一份内容在不同平台产出
 *      **逐字节相同**的文件。
 *
 *      **实数的位级传递**：`double` 与 `uint64_t` 之间用 `memcpy` 传位——它
 *      拷的是**值**不是**结构体布局**，故不违反"禁整块 memcpy 宿主结构体"；
 *      随后按小端逐字节写出，故不依赖宿主字节序。`static_assert` 锁定
 *      `sizeof(double) == 8`，宽度一旦不符即编译期失败。
 *
 *      **安全上限在分配前中止**：长度、段数、记录数等字段**先校验后分配**；
 *      一个"声明 4 GB 载荷、实则 40 字节"的畸形文件不得触发大分配。
 *
 *      **确定性**：CRC 表在**编译期**求值（`constexpr`），不引入运行期初始化
 *      顺序与线程竞争；全部遍历按索引升序；同一输入 ⇒ 逐位相同的输出。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① `XNFormat.h` 对 `XnFormatLimits` 有两句彼此张力的话：一处说
 *         "`<= 0` = 用引擎默认"，另一处说"宿主可收紧，**不可放宽到超过引擎
 *         默认**"。本实现取**逐字段 `min(宿主值, 引擎默认)`**——即宿主只能
 *         收紧，放宽请求被静默夹到默认；待裁：是否应显式报错而非夹取。
 *      ② `XnFormat.h` 要求解析失败时"坏段下标见 `out->badSection`"、"详见
 *         `out->header`"，这与通用纪律"失败路径不改写调用方出参"有张力。
 *         本实现以**冻结头的显式要求**优先：失败时写 `out->header` 与
 *         `out->badSection`，但 `out->sections` 可能半填充，调用方**只可依赖
 *         `header` 与 `badSection`**；待裁：是否另设诊断出参。
 *      ③ `XnFormat_Reader_Get` **不校验** `r->structSize`：依据是冻结头把
 *         `pos` 暴露为公开游标并允许调用方直接改写它定位，暗示"手动构造读
 *         取器"是被允许的用法；本实现只校验 `pos` 落在 `[0, len]` 内。
 *      ④ 容器层只消费 `maxBytes` / `maxSectionBytes` / `maxSections` 三个上
 *         限；`maxRecords` / `maxDepth` / `maxStringBytes` 是**记录层**的上限，
 *         由 CL 与工程文件层各自消费，容器层不代为施加（避免两处各判一半）。
 *      ⑤ 解析允许文件**尾部存在多余字节**（被忽略）；冻结头未规定尾随字节
 *         的处置，本实现取宽松解（只要求"不少于"）；待裁：是否要求严格相等。
 *      ⑥ `XnFormatView` **没有承载"原始字节缓冲首地址"的字段**，而冻结头要求
 *         `XnFormat_Section` "取某段的载荷……复核该段 CRC"并"指向调用方原始
 *         字节缓冲"——没有基址就既取不到载荷、也无法复核 CRC。**已由负责人
 *         裁定 D-39 关闭**：`XnFormatView` **末尾追加** `base` / `totalBytes`
 *         两个字段（属 ABI 变更；基线 0.1.0 未发布故此刻追加零成本），
 *         `XnFormat_Parse` 直接回填，视图**自足**，冻结契约可被直接满足。
 *         本实现仍保留 Arena 中的 `[魔数][基址][段表]` 一次性分配与前置槽
 *         魔数，但它们**降级为次级完整性护栏**（视图若非本层产出仍拒收），
 *         **不再是取基址的必要路径**——原实现靠"紧邻段表之前的两个槽"派生
 *         基址，那是**隐藏不变式**（视图不可自足、依赖分配布局），属"在实现
 *         里偷偷绕过"，已按裁决改为契约直述的字段。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、io/xnformat
 *  导出:   XnFormat_Crc32、XnFormat_ScalarBytes、XnFormat_Writer_Create、
 *          XnFormat_Writer_Put、XnFormat_Writer_Align、XnFormat_Writer_Bytes、
 *          XnFormat_Writer_Data、XnFormat_Reader_Init、XnFormat_Reader_Get、
 *          XnFormat_Build、XnFormat_Parse、XnFormat_Section、XnFormat_FaultText
 *  不变量: 文件头恒 32 字节且段表项恒 32 字节；文件内所有多字节量恒为小端；
 *          文件内所有实数恒为 IEEE-754 binary64；段偏移恒 8 字节对齐；
 *          `XnFormatView.badSection` 为 -1 当且仅当全部段 CRC 校验通过
 *  线程:   immutable（纯编解码，无状态；写入器独占其 Arena）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  负责人裁定 D-39 落地：`XnFormatView` 末尾追加
 *                    `base` / `totalBytes`，视图**自足**；`XnFormat_Section`
 *                    改为**直接取视图的基址**并独立校验段区间落在容器内。
 *                    前置槽魔数降级为次级完整性护栏（原实现靠它派生基址，
 *                    属隐藏不变式）。同步关闭文件头缺口 ⑥。
 *      2026-10-20  rev2  修正 rev1 的一处**出参回填缺陷**：`XnFormat_Parse` 未把
 *                    文件里的 `headerCrc` 回填到 `out->header.headerCrc`（恒为 0）
 *                    ——实测"头部 CRC 现场复算一致"因此判红；已修正为回填存储值。
 *      2026-10-20  rev1  初版（W25 实现组：L12 XNFormat 容器实现）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IO/XNFormat.h"

#include <string.h>

namespace {

// ── 常量（格式事实；与冻结头的宏一致）────────────────────────────────────
constexpr int32_t kAlign = 8;                       ///< 段载荷区对齐字节数
constexpr int32_t kHeaderBytes = 32;                ///< 文件头字节数
constexpr int32_t kChunkBytes = 32;                 ///< 段表项字节数
constexpr int32_t kWriterInitCapacity = 256;        ///< 写入器初始缓冲容量（字节）

// 引擎默认安全上限（宿主只能收紧，见文件头缺口 ①）
constexpr int64_t kDefaultMaxBytes = 2147483648LL;      ///< 整文件 2 GiB
constexpr int64_t kDefaultMaxSectionBytes = 1073741824LL;///< 单段 1 GiB
constexpr int32_t kDefaultMaxSections = 4096;            ///< 段数 4096
constexpr int32_t kDefaultMaxRecords = 100000000;        ///< 单段记录数 1e8
constexpr int32_t kDefaultMaxDepth = 64;                 ///< 递归深度 64
constexpr int32_t kDefaultMaxStringBytes = 4096;         ///< 字符串 4096 字节

/// 引擎默认上限（`limits` 可空 ⇒ 用此表）。
const XnFormatLimits kDefaultLimits = {
    static_cast<int32_t>(sizeof(XnFormatLimits)),
    kDefaultMaxBytes,
    kDefaultMaxSectionBytes,
    kDefaultMaxSections,
    kDefaultMaxRecords,
    kDefaultMaxDepth,
    kDefaultMaxStringBytes,
};

static_assert(sizeof(double) == 8, "XNFormat 要求 IEEE-754 binary64（8 字节）");

/// CRC-32 查表（编译期求值；运行期无初始化顺序与线程竞争）。
struct Crc32Table {
    uint32_t v[256];  ///< 逐字节查表项
};

/// 构造 CRC-32 查表（反射式；多项式 0xEDB88320）。
constexpr Crc32Table MakeCrc32Table() {
    Crc32Table t{};
    for (uint32_t i = 0; i < 256u; ++i) {
        uint32_t c = i;
        for (int k = 0; k < 8; ++k) {
            c = ((c & 1u) != 0u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
        t.v[i] = c;
    }
    return t;
}

constexpr Crc32Table kCrc32 = MakeCrc32Table();

/// 判定是否为 2 的幂（0 与 1 视为否）。
bool IsPowerOfTwo(int64_t v) {
    return v > 1 && (v & (v - 1)) == 0;
}

/// 向上对齐到 `align` 的整数倍。
int64_t AlignUp(int64_t v, int64_t align) {
    const int64_t rem = v % align;
    return (rem == 0) ? v : (v + (align - rem));
}

// ── 显式小端存取（不依赖宿主字节序；不整块拷贝宿主结构体）────────────────
void PutLe16(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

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

/// 写实数（IEEE-754 binary64 的位模式；小端）。
void PutLeF64(uint8_t* dst, double v) {
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    PutLe64(dst, bits);
}

uint16_t GetLe16(const uint8_t* src) {
    return static_cast<uint16_t>(static_cast<uint32_t>(src[0]) |
                                 (static_cast<uint32_t>(src[1]) << 8));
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

/// 读实数（IEEE-754 binary64 的位模式；小端）。
double GetLeF64(const uint8_t* src) {
    const uint64_t bits = GetLe64(src);
    double v = 0.0;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

// ── 标量数组的逐字段编解码（**唯一**的载荷写读途径）──────────────────────
/// 按类型宽度写入一个整数标量（显式处理符号位）。
template <typename T>
void StoreLe(uint8_t* dst, T v);

template <>
void StoreLe<uint16_t>(uint8_t* dst, uint16_t v) { PutLe16(dst, v); }

template <>
void StoreLe<uint32_t>(uint8_t* dst, uint32_t v) { PutLe32(dst, v); }

template <>
void StoreLe<uint64_t>(uint8_t* dst, uint64_t v) { PutLe64(dst, v); }

template <>
void StoreLe<int32_t>(uint8_t* dst, int32_t v) {
    PutLe32(dst, static_cast<uint32_t>(v));
}

template <>
void StoreLe<int64_t>(uint8_t* dst, int64_t v) {
    PutLe64(dst, static_cast<uint64_t>(v));
}

/// 从字节解出一个整数标量。
template <typename T>
void LoadLe(void* dst, uint64_t raw);

template <>
void LoadLe<uint16_t>(void* dst, uint64_t raw) {
    *static_cast<uint16_t*>(dst) = static_cast<uint16_t>(raw & 0xFFFFu);
}

template <>
void LoadLe<uint32_t>(void* dst, uint64_t raw) {
    *static_cast<uint32_t*>(dst) = static_cast<uint32_t>(raw & 0xFFFFFFFFu);
}

template <>
void LoadLe<uint64_t>(void* dst, uint64_t raw) { *static_cast<uint64_t*>(dst) = raw; }

template <>
void LoadLe<int32_t>(void* dst, uint64_t raw) {
    *static_cast<int32_t*>(dst) = static_cast<int32_t>(static_cast<uint32_t>(raw));
}

template <>
void LoadLe<int64_t>(void* dst, uint64_t raw) {
    *static_cast<int64_t*>(dst) = static_cast<int64_t>(raw);
}

/// 编码整数标量数组（`src` 为源数组首地址）。
template <typename T>
void PutIntArray(uint8_t* dst, const void* src, int32_t count) {
    const T* in = static_cast<const T*>(src);
    for (int32_t i = 0; i < count; ++i) {
        const int64_t off = static_cast<int64_t>(i) * static_cast<int64_t>(sizeof(T));
        StoreLe(dst + off, in[i]);
    }
}

/// 解码整数标量数组（`dst` 为目的数组首地址）。
template <typename T>
void GetIntArray(void* dst, const uint8_t* src, int32_t count) {
    for (int32_t i = 0; i < count; ++i) {
        const int64_t off = static_cast<int64_t>(i) * static_cast<int64_t>(sizeof(T));
        LoadLe<T>(static_cast<uint8_t*>(dst) + off, GetLe64(src + off));
    }
}

/// 按标量线型编码数组（**逐字段**，不做整块拷贝）。
void EncodeScalars(XnFormatScalar type, const void* src, int32_t count, uint8_t* dst) {
    switch (type) {
    case XN_FMT_U16: PutIntArray<uint16_t>(dst, src, count); break;
    case XN_FMT_U32: PutIntArray<uint32_t>(dst, src, count); break;
    case XN_FMT_U64: PutIntArray<uint64_t>(dst, src, count); break;
    case XN_FMT_I32: PutIntArray<int32_t>(dst, src, count); break;
    case XN_FMT_I64: PutIntArray<int64_t>(dst, src, count); break;
    case XN_FMT_F64: {
        const double* in = static_cast<const double*>(src);
        for (int32_t i = 0; i < count; ++i) {
            PutLeF64(dst + static_cast<int64_t>(i) * 8, in[i]);
        }
        break;
    }
    case XN_FMT_NONE:
    default: break;
    }
}

/// 按标量线型解码数组（**逐字段**，不做整块拷贝）。
void DecodeScalars(XnFormatScalar type, const uint8_t* src, void* dst, int32_t count) {
    switch (type) {
    case XN_FMT_U16: GetIntArray<uint16_t>(dst, src, count); break;
    case XN_FMT_U32: GetIntArray<uint32_t>(dst, src, count); break;
    case XN_FMT_U64: GetIntArray<uint64_t>(dst, src, count); break;
    case XN_FMT_I32: GetIntArray<int32_t>(dst, src, count); break;
    case XN_FMT_I64: GetIntArray<int64_t>(dst, src, count); break;
    case XN_FMT_F64: {
        for (int32_t i = 0; i < count; ++i) {
            const int64_t off = static_cast<int64_t>(i) * 8;
            const double v = GetLeF64(src + off);
            *reinterpret_cast<double*>(static_cast<uint8_t*>(dst) + off) = v;
        }
        break;
    }
    case XN_FMT_NONE:
    default: break;
    }
}

/// 解析后的安全上限（逐字段取 `min(宿主值, 引擎默认)`；`<= 0` 用默认）。
XnFormatLimits ResolveLimits(const XnFormatLimits* in) {
    XnFormatLimits out = kDefaultLimits;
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
    if (in->maxDepth > 0 && in->maxDepth < out.maxDepth) { out.maxDepth = in->maxDepth; }
    if (in->maxStringBytes > 0 && in->maxStringBytes < out.maxStringBytes) {
        out.maxStringBytes = in->maxStringBytes;
    }
    return out;
}

}  // namespace

// ── 写入器私有布局（公共头只暴露不透明句柄；此处是布局的唯一真值源）───────
struct XnFormatWriter {
    XnArena* arena;   ///< 所属 Arena（借用；扩容在同一 Arena 内进行）
    uint8_t* data;    ///< 缓冲首地址（Arena 内分配；扩容时旧块不回收）
    int64_t bytes;    ///< 已写字节数
    int64_t capacity; ///< 缓冲容量（字节）
};

namespace {

/// 写入器扩容：按需翻倍；旧块不回收（Arena 只有整体释放一种纪律）。
XnStatus WriterReserve(XnFormatWriter* w, int64_t need) {
    if (need <= w->capacity) {
        return XN_OK;
    }
    int64_t cap = (w->capacity > 0) ? w->capacity : kWriterInitCapacity;
    while (cap < need) {
        if (cap > (INT64_MAX / 2)) {
            return XN_OOM;
        }
        cap *= 2;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(w->arena, cap, kAlign, &raw);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (w->bytes > 0) {
        memcpy(raw, w->data, static_cast<size_t>(w->bytes));
    }
    w->data = static_cast<uint8_t*>(raw);
    w->capacity = cap;
    return XN_OK;
}

}  // namespace

// ── CRC-32 与标量线型 ─────────────────────────────────────────────────────
uint32_t XnFormat_Crc32(const uint8_t* data, int64_t len) {
    if (data == nullptr || len <= 0) {
        return 0;
    }
    uint32_t crc = 0xFFFFFFFFu;
    for (int64_t i = 0; i < len; ++i) {
        const uint8_t idx = static_cast<uint8_t>((crc ^ data[i]) & 0xFFu);
        crc = kCrc32.v[idx] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

int32_t XnFormat_ScalarBytes(XnFormatScalar type) {
    switch (type) {
    case XN_FMT_U16: return 2;
    case XN_FMT_U32: return 4;
    case XN_FMT_U64: return 8;
    case XN_FMT_I32: return 4;
    case XN_FMT_I64: return 8;
    case XN_FMT_F64: return 8;
    case XN_FMT_NONE:
    default: return 0;
    }
}

// ── 写入器 ────────────────────────────────────────────────────────────────
XnStatus XnFormat_Writer_Create(XnArena* arena, XnFormatWriter** out) {
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnFormatWriter* w = nullptr;
    const XnStatus st = XN_ARENA_NEW(arena, XnFormatWriter, 1, &w);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    void* raw = nullptr;
    const XnStatus st2 = XnArena_Alloc(arena, kWriterInitCapacity, kAlign, &raw);
    if (!XN_SUCCEEDED(st2)) {
        return st2;
    }
    w->arena = arena;
    w->data = static_cast<uint8_t*>(raw);
    w->bytes = 0;
    w->capacity = kWriterInitCapacity;
    *out = w;
    return XN_OK;
}

XnStatus XnFormat_Writer_Put(XnFormatWriter* w, XnFormatScalar type,
                              const void* src, int32_t count) {
    if (w == nullptr) {
        return XN_BAD_PARAM;
    }
    if (count < 0) {
        return XN_BAD_PARAM;
    }
    const int32_t width = XnFormat_ScalarBytes(type);
    if (width == 0) {
        return XN_BAD_PARAM;
    }
    if (count == 0) {
        return XN_OK;
    }
    if (src == nullptr) {
        return XN_BAD_PARAM;
    }
    const int64_t need = static_cast<int64_t>(count) * static_cast<int64_t>(width);
    const XnStatus st = WriterReserve(w, w->bytes + need);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    EncodeScalars(type, src, count, w->data + w->bytes);
    w->bytes += need;
    return XN_OK;
}

XnStatus XnFormat_Writer_Align(XnFormatWriter* w, int32_t align) {
    if (w == nullptr) {
        return XN_BAD_PARAM;
    }
    const int64_t a = (align <= 0) ? static_cast<int64_t>(kAlign)
                                   : static_cast<int64_t>(align);
    if (!IsPowerOfTwo(a)) {
        return XN_BAD_PARAM;
    }
    const int64_t rem = w->bytes % a;
    if (rem == 0) {
        return XN_OK;
    }
    const int64_t pad = a - rem;
    const XnStatus st = WriterReserve(w, w->bytes + pad);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    memset(w->data + w->bytes, 0, static_cast<size_t>(pad));
    w->bytes += pad;
    return XN_OK;
}

int64_t XnFormat_Writer_Bytes(const XnFormatWriter* w) {
    return (w == nullptr) ? 0 : w->bytes;
}

const uint8_t* XnFormat_Writer_Data(const XnFormatWriter* w, int64_t* bytes) {
    if (w == nullptr) {
        return nullptr;
    }
    if (bytes != nullptr) {
        *bytes = w->bytes;
    }
    return w->data;
}

// ── 读取器 ────────────────────────────────────────────────────────────────
XnStatus XnFormat_Reader_Init(XnFormatReader* r, const uint8_t* data, int64_t len) {
    if (r == nullptr || len < 0) {
        return XN_BAD_PARAM;
    }
    r->structSize = static_cast<int32_t>(sizeof(XnFormatReader));
    r->data = data;
    r->len = len;
    r->pos = 0;
    return XN_OK;
}

XnStatus XnFormat_Reader_Get(XnFormatReader* r, XnFormatScalar type,
                              void* dst, int32_t count) {
    if (r == nullptr) {
        return XN_BAD_PARAM;
    }
    if (count < 0) {
        return XN_BAD_PARAM;
    }
    const int32_t width = XnFormat_ScalarBytes(type);
    if (width == 0) {
        return XN_BAD_PARAM;
    }
    if (r->pos < 0 || r->pos > r->len) {
        return XN_IO_MALFORMED;
    }
    if (count == 0) {
        return XN_OK;
    }
    if (dst == nullptr) {
        return XN_BAD_PARAM;
    }
    const int64_t need = static_cast<int64_t>(count) * static_cast<int64_t>(width);
    if ((r->len - r->pos) < need) {
        return XN_IO_MALFORMED;   // 失败时不写 `dst`（半写出的数组更危险）
    }
    DecodeScalars(type, r->data + r->pos, dst, count);
    r->pos += need;
    return XN_OK;
}

// ── 容器组装 ──────────────────────────────────────────────────────────────
namespace {

/// 段 i 的文件偏移（确定性排布；同输入必得同结果）。
int64_t SectionOffsetAt(const XnFormatSegment* segments, int32_t nSegments, int32_t index) {
    const int64_t tableBytes = static_cast<int64_t>(nSegments) * kChunkBytes;
    int64_t cursor = AlignUp(static_cast<int64_t>(kHeaderBytes) + tableBytes, kAlign);
    for (int32_t i = 0; i < nSegments; ++i) {
        cursor = AlignUp(cursor, kAlign);
        if (i == index) {
            return cursor;
        }
        cursor += segments[i].bytes;
    }
    return cursor;
}

/// 载荷区起点（段表之后的 8 字节对齐处）。
int64_t PayloadStart(int32_t nSections) {
    const int64_t tableBytes = static_cast<int64_t>(nSections) * kChunkBytes;
    return AlignUp(static_cast<int64_t>(kHeaderBytes) + tableBytes, kAlign);
}

/// 视图前缀魔数（供 `XnFormat_Section` 安全识别"本层产出的视图"）。
constexpr uint64_t kViewMagic = 0x584E564945573031ULL;  ///< "XNVIEW01"

}  // namespace

XnStatus XnFormat_Build(const XnFormatSegment* segments, int32_t nSegments,
                         const XnFormatLimits* limits, XnArena* arena, XnBytes* out) {
    if (segments == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nSegments <= 0) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    if (nSegments > lim.maxSections) {
        return XN_IO_LIMIT;
    }
    // ── 先校验后分配：畸形输入不得触发大分配 ────────────────────────────
    for (int32_t i = 0; i < nSegments; ++i) {
        const XnFormatSegment& seg = segments[i];
        if (seg.bytes < 0) {
            return XN_BAD_PARAM;
        }
        if (seg.bytes > lim.maxSectionBytes) {
            return XN_IO_LIMIT;
        }
        if (seg.bytes > 0 && seg.data == nullptr) {
            return XN_BAD_PARAM;
        }
    }
    const int64_t payloadStart = PayloadStart(nSegments);
    const int64_t totalBytes = SectionOffsetAt(segments, nSegments, nSegments - 1) +
                               segments[nSegments - 1].bytes;
    if (totalBytes > lim.maxBytes) {
        return XN_IO_LIMIT;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(arena, totalBytes, kAlign, &raw);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    uint8_t* buf = static_cast<uint8_t*>(raw);
    // ── 写段载荷（缓冲零初始化 ⇒ 段间对齐填充恒为 0，输出可复现）─────────
    for (int32_t i = 0; i < nSegments; ++i) {
        const XnFormatSegment& seg = segments[i];
        if (seg.bytes <= 0) {
            continue;
        }
        const int64_t off = SectionOffsetAt(segments, nSegments, i);
        memcpy(buf + off, seg.data, static_cast<size_t>(seg.bytes));
    }
    // ── 写段表（偏移与 CRC 由本层计算——调用方不得自行填写偏移）──────────
    for (int32_t i = 0; i < nSegments; ++i) {
        const XnFormatSegment& seg = segments[i];
        const int64_t off = SectionOffsetAt(segments, nSegments, i);
        uint8_t* rec = buf + kHeaderBytes + static_cast<int64_t>(i) * kChunkBytes;
        PutLe32(rec + 0, seg.tag);
        PutLe32(rec + 4, static_cast<uint32_t>(seg.flags));
        PutLe64(rec + 8, static_cast<uint64_t>(off));
        PutLe64(rec + 16, static_cast<uint64_t>(seg.bytes));
        PutLe32(rec + 24, XnFormat_Crc32(buf + off, seg.bytes));
        PutLe32(rec + 28, 0u);
    }
    // ── 写文件头（32 字节；`headerCrc` 覆盖 `[0,28)`）──────────────────
    const int64_t payloadBytes = totalBytes - payloadStart;
    PutLe32(buf + 0, XN_FORMAT_MAGIC);
    PutLe16(buf + 4, static_cast<uint16_t>(XN_FORMAT_VERSION_MAJOR));
    PutLe16(buf + 6, static_cast<uint16_t>(XN_FORMAT_VERSION_MINOR));
    PutLe32(buf + 8, static_cast<uint32_t>(kHeaderBytes));
    PutLe32(buf + 12, 0u);
    PutLe64(buf + 16, static_cast<uint64_t>(payloadBytes));
    PutLe32(buf + 24, static_cast<uint32_t>(nSegments));
    PutLe32(buf + 28, XnFormat_Crc32(buf, 28));
    out->structSize = static_cast<int32_t>(sizeof(XnBytes));
    out->data = buf;
    out->bytes = totalBytes;
    return XN_OK;
}

// ── 容器解析 ──────────────────────────────────────────────────────────────
XnStatus XnFormat_Parse(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                         XnArena* arena, XnFormatView* out) {
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnFormatView))) {
        return XN_BAD_PARAM;
    }
    if (data == nullptr && len > 0) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    out->nSections = 0;
    out->badSection = -1;
    out->sections = nullptr;
    // rev2（D-39）：视图**自足**——基址与总长直接写进视图，`XnFormat_Section`
    // 才能按冻结契约"复核该段 CRC"并返回指向原始缓冲的载荷指针。
    // 早期实现靠内部前置槽魔数反推基址（隐藏不变式），现改为直接携带。
    out->base = data;
    out->totalBytes = len;
    XnFormatHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.structSize = static_cast<int32_t>(sizeof(XnFormatHeader));
    out->header = hdr;

    // ① 长度：不足一个头即截断
    if (len < kHeaderBytes) {
        return XN_IO_FAULT;
    }
    // ② 魔数
    hdr.magic = GetLe32(data + 0);
    if (hdr.magic != XN_FORMAT_MAGIC) {
        out->header = hdr;
        return XN_IO_FAULT;
    }
    // ③ 头部 CRC（覆盖 `[0,28)`）
    hdr.headerCrc = GetLe32(data + 28);
    if (hdr.headerCrc != XnFormat_Crc32(data, 28)) {
        out->header = hdr;
        return XN_IO_CRC;
    }
    // ④ 版本（主版本不同 ⇒ 拒读；次版本高于读取端 ⇒ 拒读）
    hdr.versionMajor = static_cast<int32_t>(GetLe16(data + 4));
    hdr.versionMinor = static_cast<int32_t>(GetLe16(data + 6));
    if (hdr.versionMajor != XN_FORMAT_VERSION_MAJOR) {
        out->header = hdr;
        return XN_IO_VERSION;
    }
    if (hdr.versionMinor > XN_FORMAT_VERSION_MINOR) {
        out->header = hdr;
        return XN_IO_VERSION;
    }
    // ⑤ 头部长度与上限（**分配前**中止）
    if (GetLe32(data + 8) != static_cast<uint32_t>(kHeaderBytes)) {
        out->header = hdr;
        return XN_IO_FAULT;
    }
    const uint64_t payloadBytesRaw = GetLe64(data + 16);
    const uint32_t nSectionsRaw = GetLe32(data + 24);
    if (nSectionsRaw > static_cast<uint32_t>(lim.maxSections)) {
        out->header = hdr;
        return XN_IO_LIMIT;
    }
    if (payloadBytesRaw > static_cast<uint64_t>(lim.maxBytes)) {
        out->header = hdr;
        return XN_IO_LIMIT;
    }
    const int32_t nSections = static_cast<int32_t>(nSectionsRaw);
    hdr.payloadBytes = payloadBytesRaw;
    hdr.nSections = nSections;
    out->header = hdr;

    // ⑥ 载荷区边界（截断即拒读）
    const int64_t payloadStart = PayloadStart(nSections);
    if (len < payloadStart) {
        return XN_IO_FAULT;
    }
    if (payloadBytesRaw > static_cast<uint64_t>(len - payloadStart)) {
        return XN_IO_FAULT;
    }
    const int64_t payloadBytes = static_cast<int64_t>(payloadBytesRaw);

    // ⑦ 段表：一次性分配（魔数 + 基址 + 段表，见文件头缺口 ⑥）
    const int64_t prefixBytes = 2 * static_cast<int64_t>(sizeof(uint64_t));
    const int64_t tableMemBytes = static_cast<int64_t>(nSections) *
                                  static_cast<int64_t>(sizeof(XnFormatChunk));
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(arena, prefixBytes + tableMemBytes, kAlign, &raw);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    uint8_t* block = static_cast<uint8_t*>(raw);
    uint64_t* magicSlot = reinterpret_cast<uint64_t*>(block);
    const uint8_t** baseSlot = reinterpret_cast<const uint8_t**>(block + sizeof(uint64_t));
    *magicSlot = kViewMagic;
    *baseSlot = data;
    XnFormatChunk* chunks = reinterpret_cast<XnFormatChunk*>(block + prefixBytes);

    for (int32_t i = 0; i < nSections; ++i) {
        const uint8_t* rec = data + kHeaderBytes + static_cast<int64_t>(i) * kChunkBytes;
        XnFormatChunk& c = chunks[i];
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnFormatChunk));
        c.tag = GetLe32(rec + 0);
        c.flags = static_cast<int32_t>(GetLe32(rec + 4));
        c.crc = GetLe32(rec + 24);
        const uint64_t offRaw = GetLe64(rec + 8);
        const uint64_t bytesRaw = GetLe64(rec + 16);
        if (offRaw > static_cast<uint64_t>(INT64_MAX) ||
            bytesRaw > static_cast<uint64_t>(INT64_MAX)) {
            out->nSections = nSections;
            out->sections = chunks;
            return XN_IO_FAULT;
        }
        c.offset = static_cast<int64_t>(offRaw);
        c.bytes = static_cast<int64_t>(bytesRaw);
        if (c.bytes > lim.maxSectionBytes) {
            out->nSections = nSections;
            out->sections = chunks;
            return XN_IO_LIMIT;
        }
        if (c.offset < payloadStart || (c.offset % kAlign) != 0) {
            out->nSections = nSections;
            out->sections = chunks;
            return XN_IO_FAULT;
        }
        if (c.offset > payloadStart + payloadBytes ||
            c.bytes > payloadStart + payloadBytes - c.offset) {
            out->nSections = nSections;
            out->sections = chunks;
            return XN_IO_FAULT;
        }
    }
    // ⑧ 段区间不得重叠（结构合法性；升序遍历，结果与输入顺序无关）
    for (int32_t i = 0; i < nSections; ++i) {
        if (chunks[i].bytes <= 0) {
            continue;
        }
        for (int32_t j = i + 1; j < nSections; ++j) {
            if (chunks[j].bytes <= 0) {
                continue;
            }
            const int64_t a0 = chunks[i].offset;
            const int64_t a1 = a0 + chunks[i].bytes;
            const int64_t b0 = chunks[j].offset;
            const int64_t b1 = b0 + chunks[j].bytes;
            if (a0 < b1 && b0 < a1) {
                out->nSections = nSections;
                out->sections = chunks;
                return XN_IO_FAULT;
            }
        }
    }
    // ⑨ 逐段 CRC（升序；首个坏段即整文件拒绝，**不自动降级**）
    for (int32_t i = 0; i < nSections; ++i) {
        const XnFormatChunk& c = chunks[i];
        if (XnFormat_Crc32(data + c.offset, c.bytes) != c.crc) {
            out->nSections = nSections;
            out->sections = chunks;
            out->badSection = i;
            return XN_IO_CRC;
        }
    }
    out->nSections = nSections;
    out->sections = chunks;
    return XN_OK;
}

XnStatus XnFormat_Section(const XnFormatView* view, uint32_t tag,
                           const uint8_t** data, int64_t* bytes) {
    if (view == nullptr || data == nullptr) {
        return XN_BAD_PARAM;
    }
    if (view->structSize != static_cast<int32_t>(sizeof(XnFormatView))) {
        return XN_BAD_PARAM;
    }
    if (view->nSections < 0 || view->sections == nullptr) {
        return XN_BAD_PARAM;
    }
    // rev2（D-39）：基址**直接取自视图**——`XnFormat_Parse` 已把原始缓冲首地址
    // 写进 `view->base`。早期实现靠内部前置槽魔数反推基址，那是**隐藏不变式**
    // （视图不可自足、依赖分配布局），现改为契约直述的字段。
    // 前置槽魔数仍作**次级完整性护栏**保留：视图若非本层产出，仍拒收。
    const uint8_t* base = view->base;
    if (base == nullptr) {
        return XN_BAD_PARAM;
    }
    const uint8_t* tableBase = reinterpret_cast<const uint8_t*>(view->sections);
    if (reinterpret_cast<uintptr_t>(tableBase) >= sizeof(uint64_t) * 2) {
        const uint64_t* magicSlot =
            reinterpret_cast<const uint64_t*>(tableBase - 2 * sizeof(uint64_t));
        if (*magicSlot != kViewMagic) {
            return XN_BAD_PARAM;
        }
    }
    for (int32_t i = 0; i < view->nSections; ++i) {
        const XnFormatChunk& c = view->sections[i];
        if (c.tag != tag) {
            continue;
        }
        // 段区间必须落在容器内（基址与总长来自视图，可独立校验）
        if (c.offset < 0 || c.bytes < 0 ||
            c.offset > view->totalBytes ||
            c.bytes > view->totalBytes - c.offset) {
            return XN_IO_FAULT;
        }
        // 复核该段 CRC（载荷已被改动即报 `XN_IO_CRC`）
        if (XnFormat_Crc32(base + c.offset, c.bytes) != c.crc) {
            return XN_IO_CRC;
        }
        *data = base + c.offset;
        if (bytes != nullptr) {
            *bytes = c.bytes;
        }
        return XN_OK;
    }
    return XN_BAD_PARAM;   // 该标签不存在
}

const char* XnFormat_FaultText(XnIoFault fault) {
    switch (fault) {
    case XN_IOFAULT_OK: return "XN_IOFAULT_OK";
    case XN_IOFAULT_MAGIC: return "XN_IOFAULT_MAGIC";
    case XN_IOFAULT_VERSION: return "XN_IOFAULT_VERSION";
    case XN_IOFAULT_CRC: return "XN_IOFAULT_CRC";
    case XN_IOFAULT_TRUNCATED: return "XN_IOFAULT_TRUNCATED";
    case XN_IOFAULT_LIMIT: return "XN_IOFAULT_LIMIT";
    case XN_IOFAULT_MALFORMED: return "XN_IOFAULT_MALFORMED";
    case XN_IOFAULT_UNSUPPORTED: return "XN_IOFAULT_UNSUPPORTED";
    case XN_IOFAULT_MISSING: return "XN_IOFAULT_MISSING";
    case XN_IOFAULT_ROUNDTRIP: return "XN_IOFAULT_ROUNDTRIP";
    case XN_IOFAULT_OTHER: return "XN_IOFAULT_OTHER";
    default: return "XN_IOFAULT_UNKNOWN";
    }
}
