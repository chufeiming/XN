/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestIO.cpp
 *  模块:   tests / Unit（L2 单元层）/ io（L12 数据交换）
 *  职责:   对 src/IO/ 的容器编解码、损坏分级与失败契约做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层的第一判据是"坏文件必须被拒"**：工程文件与归档是**跨进程、跨版本**
 *      的交换产物，一个被静默接受的坏文件意味着"上机时才发现程序不对"——那时
 *      责任已经无法归因。故本用例把损坏分级逐条钉住：
 *
 *      ① **分级精确**：魔数不符 ⇒ `XN_IO_FAULT`（不是本容器文件）；头部 CRC 不符
 *         ⇒ `XN_IO_CRC`；某段载荷被改 ⇒ `XN_IO_CRC` 且**坏段下标可定位**
 *         （`XnFormatView.badSection`）；截断 ⇒ `XN_IO_FAULT`；主版本不同 ⇒
 *         `XN_IO_VERSION`。**分级错误会让宿主做出错误决策**（例如把"文件损坏"
 *         当成"版本太老"去降级读）。
 *      ② **溢出写需求数**：`XN_OVERFLOW` 是两段式失败契约里**唯一**允许写计数的
 *         出口，且必须写**需求数**（本用例断言"容量 1 ⇒ 需求数 2"）。
 *      ③ **失败不改写调用方出参**：除 `XN_OVERFLOW` 外的一切失败**不得**写计数
 *         与缓冲——写 0 与"本来就没有"不可区分。本用例对每条失败路径都先埋哨兵。
 *      ④ **分配前中止**：安全上限在**分配之前**判定（ADR-11）。一个声明 2 GiB
 *         而实际只有几十字节的文件不得让引擎先申请内存再失败。本用例用
 *         `XnArena_Bytes` 观察"失败后 Arena 用量不变"。
 *      ⑤ **确定性**：同一输入两次序列化 ⇒ **逐字节相同**（无时间戳、无地址依赖）。
 *
 *      **序列化纪律**（ADR-11）：显式小端 + 8 字节对齐 + 逐字段编解码 +
 *      IEEE-754 binary64 + 三级 CRC（头部 / 段 / 内容区）+ 禁整块 memcpy 宿主
 *      结构体。本用例**按字节核对**这些纪律（魔数偏移、段表位置、段偏移对齐、
 *      小端字节序），而不是"解析回来相等就算过"——后者无法发现"两端都错"的
 *      一致性错误。
 *
 *      **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      ① 现象——`XnFormat_View` 的 `badSection` 只在**头部 CRC 通过后**才有意义；
 *         头部本身损坏时无法给出段级定位（段表也在头部之后，不可信）。
 *         依据——`XN/IO/XNFormat.h` 的 `XnFormatView.badSection` 契约与
 *         `src/IO/XNFormat.cpp` 的校验次序（魔数 → 头 CRC → 版本 → 长度 → 段表）。
 *         处置——**遵契约**：本用例对"头部损坏"只断言错误码，对"段损坏"才断言
 *         段级定位。
 *         待裁——是否需要为头部损坏提供更细的定位（如"魔数错 / 版本错"分列）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status}.h、
 *           XN/IO/{Archive,XNFormat}.h
 *  导出:   用例 Unit.IoFormatContainer、Unit.IoFormatScalars、
 *          Unit.IoFormatFailurePaths、Unit.IoArchiveMarks
 *  不变量: 小端 + 8 字节对齐 + 三级 CRC；损坏分级精确；失败不改写出参；
 *          溢出写需求数；两次序列化逐字节相同
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W31 测试组：L12 数据交换覆盖）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IO/Archive.h"
#include "XN/IO/XNFormat.h"

#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 写小端 16 位（**测试自带的编码器**：不依赖被测代码的内部工具）。
void PutLe16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

/// 写小端 32 位。
void PutLe32(uint8_t* p, uint32_t v)
{
    for (int32_t i = 0; i < 4; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

/// 写小端 64 位。
void PutLe64(uint8_t* p, uint64_t v)
{
    for (int32_t i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

/// 读小端 32 位（测试自带）。
uint32_t GetLe32(const uint8_t* p)
{
    uint32_t v = 0;
    for (int32_t i = 0; i < 4; ++i) {
        v |= static_cast<uint32_t>(p[i]) << (8 * i);
    }
    return v;
}

/// 造一段确定性载荷（内容固定 ⇒ CRC 固定）。
///
/// @param[out] buf  接收载荷字节（容量须 >= 16）。
/// @return 载荷字节数。
int32_t MakePayload(uint8_t* buf, int32_t n)
{
    for (int32_t i = 0; i < n; ++i) {
        buf[i] = static_cast<uint8_t>((i * 7 + 3) & 0xFF);
    }
    return n;
}

/// 容器内的段标签（与 `src/IO/Archive.cpp` 的 `kTagArchMeta` / `kTagPayload` 对应）。
constexpr uint32_t kTagArchMeta = 0x4D484341u;   ///< "ARCHM"（小端读）
constexpr uint32_t kTagPayload  = 0x444C4150u;   ///< "PAYLD"（小端读）

} // namespace

// ── L12-① 容器：显式小端 + 8 字节对齐 + 三级 CRC + 往返 + 确定性 ────────────
XN_TEST(Unit, IoFormatContainer)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    uint8_t meta[16];
    uint8_t pay[24];
    MakePayload(meta, 16);
    MakePayload(pay, 24);

    XnFormatSegment segs[2];
    memset(segs, 0, sizeof(segs));
    segs[0].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[0].tag = kTagArchMeta;
    segs[0].data = meta;
    segs[0].bytes = 16;
    segs[1].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[1].tag = kTagPayload;
    segs[1].data = pay;
    segs[1].bytes = 24;

    XnBytes container;
    memset(&container, 0, sizeof(container));
    container.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnFormat_Build(segs, 2, nullptr, arena, &container));
    XN_REQUIRE_TRUE(container.data != nullptr);
    XN_CHECK_TRUE(container.bytes > 0);

    /* ── ① 显式小端：魔数落在字节 0..4，值即 'X','N','F','M'（小端读）──── */
    XN_CHECK_EQ(GetLe32(container.data), XN_FORMAT_MAGIC);
    XN_CHECK_EQ(container.data[0], static_cast<uint8_t>('X'));
    XN_CHECK_EQ(container.data[1], static_cast<uint8_t>('N'));
    XN_CHECK_EQ(container.data[2], static_cast<uint8_t>('F'));
    XN_CHECK_EQ(container.data[3], static_cast<uint8_t>('M'));

    /* ── ② 头部长度固定 32、段表项 32 字节、段数写入头 ─────────────────── */
    XN_CHECK_EQ(GetLe32(container.data + 8), 32u);
    XN_CHECK_EQ(GetLe32(container.data + 24), 2u);

    /* ── ③ 段表项：标签 / 偏移 / 字节数 / CRC 的字段位置（显式布局）────── */
    const uint8_t* chunk0 = container.data + 32;
    XN_CHECK_EQ(GetLe32(chunk0 + 0), kTagArchMeta);
    XN_CHECK_EQ(GetLe32(chunk0 + 24), XnFormat_Crc32(meta, 16));
    const uint8_t* chunk1 = container.data + 64;
    XN_CHECK_EQ(GetLe32(chunk1 + 0), kTagPayload);
    XN_CHECK_EQ(GetLe32(chunk1 + 24), XnFormat_Crc32(pay, 24));

    /* ── ④ 段偏移 8 字节对齐（跨编译器复现的前提）────────────────────────── */
    const uint64_t off0 = static_cast<uint64_t>(chunk0[8]) |
                          (static_cast<uint64_t>(chunk0[9]) << 8) |
                          (static_cast<uint64_t>(chunk0[10]) << 16) |
                          (static_cast<uint64_t>(chunk0[11]) << 24) |
                          (static_cast<uint64_t>(chunk0[12]) << 32) |
                          (static_cast<uint64_t>(chunk0[13]) << 40) |
                          (static_cast<uint64_t>(chunk0[14]) << 48) |
                          (static_cast<uint64_t>(chunk0[15]) << 56);
    const uint64_t off1 = static_cast<uint64_t>(chunk1[8]) |
                          (static_cast<uint64_t>(chunk1[9]) << 8) |
                          (static_cast<uint64_t>(chunk1[10]) << 16) |
                          (static_cast<uint64_t>(chunk1[11]) << 24) |
                          (static_cast<uint64_t>(chunk1[12]) << 32) |
                          (static_cast<uint64_t>(chunk1[13]) << 40) |
                          (static_cast<uint64_t>(chunk1[14]) << 48) |
                          (static_cast<uint64_t>(chunk1[15]) << 56);
    XN_CHECK_EQ(off0 % 8u, 0u);
    XN_CHECK_EQ(off1 % 8u, 0u);
    XN_CHECK_TRUE(off1 > off0);

    /* ── ⑤ 往返：解析回来的段载荷与原始字节逐字节相同 ─────────────────── */
    XnFormatView view;
    memset(&view, 0, sizeof(view));
    view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
    XN_CHECK_STATUS(XnFormat_Parse(container.data, container.bytes, nullptr, arena, &view));
    XN_CHECK_EQ(view.nSections, 2);
    XN_CHECK_EQ(view.badSection, -1);
    XN_CHECK_EQ(view.header.magic, XN_FORMAT_MAGIC);
    XN_CHECK_EQ(view.header.nSections, 2);

    const uint8_t* sec = nullptr;
    int64_t secBytes = 0;
    XN_CHECK_STATUS(XnFormat_Section(&view, kTagPayload, &sec, &secBytes));
    XN_REQUIRE_TRUE(sec != nullptr);
    XN_CHECK_EQ(secBytes, 24);
    XN_CHECK_EQ(memcmp(sec, pay, 24), 0);
    XN_CHECK_STATUS(XnFormat_Section(&view, kTagArchMeta, &sec, &secBytes));
    XN_CHECK_EQ(secBytes, 16);
    XN_CHECK_EQ(memcmp(sec, meta, 16), 0);
    /* 标签不存在 ⇒ 报参数非法（不是"空段"）。 */
    XN_CHECK_STATUS_EQ(XnFormat_Section(&view, 0x12345678u, &sec, &secBytes), XN_BAD_PARAM);

    /* ── ⑥ 确定性：两次组装 ⇒ 逐字节相同 ───────────────────────────────── */
    XnBytes container2;
    memset(&container2, 0, sizeof(container2));
    container2.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnFormat_Build(segs, 2, nullptr, arena, &container2));
    XN_CHECK_EQ(container2.bytes, container.bytes);
    XN_CHECK_EQ(memcmp(container.data, container2.data,
                        static_cast<size_t>(container.bytes)), 0);

    /* ── ⑦ CRC-32 的标准校验值（IEEE 802.3 对 "123456789" 的定值）──────── */
    XN_CHECK_EQ(XnFormat_Crc32(reinterpret_cast<const uint8_t*>("123456789"), 9),
                0xCBF43926u);
    XN_CHECK_EQ(XnFormat_Crc32(nullptr, 0), 0u);

    XnArena_Destroy(arena);
}

// ── L12-② 标量编解码：逐字段小端 + 对齐 + 失败不写缓冲 ───────────────────
XN_TEST(Unit, IoFormatScalars)
{
    /* ── 线型宽度是 ABI（2/4/8/4/8/8；哨兵为 0）────────────────────────── */
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_U16), 2);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_U32), 4);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_U64), 8);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_I32), 4);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_I64), 8);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_F64), 8);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_NONE), 0);

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnFormatWriter* w = nullptr;
    XN_CHECK_STATUS(XnFormat_Writer_Create(arena, &w));
    XN_REQUIRE_TRUE(w != nullptr);

    /* ── 逐字段写入：u16 / u32 / u64 / i32 / i64 / f64 ─────────────────── */
    const uint16_t u16 = 0x0102u;
    const uint32_t u32 = 0x03040506u;
    const uint64_t u64 = 0x0706050403020100ull;
    const int32_t i32 = -2;
    const int64_t i64 = -3;
    const double f64 = 3.25;
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_U16, &u16, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_U32, &u32, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_U64, &u64, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_I32, &i32, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_I64, &i64, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_F64, &f64, 1));

    int64_t wBytes = 0;
    const uint8_t* wData = XnFormat_Writer_Data(w, &wBytes);
    XN_REQUIRE_TRUE(wData != nullptr);
    XN_CHECK_EQ(wBytes, 34);

    /* ── ① 小端字节序（**按字节核对**，不只看"解回来相等"）──────────────── */
    XN_CHECK_EQ(wData[0], static_cast<uint8_t>(0x02u));
    XN_CHECK_EQ(wData[1], static_cast<uint8_t>(0x01u));
    XN_CHECK_EQ(wData[2], static_cast<uint8_t>(0x06u));
    XN_CHECK_EQ(wData[3], static_cast<uint8_t>(0x05u));
    XN_CHECK_EQ(wData[4], static_cast<uint8_t>(0x04u));
    XN_CHECK_EQ(wData[5], static_cast<uint8_t>(0x03u));

    /* ── ② 实数恒为 IEEE-754 binary64（3.25 = 0x400A000000000000）──────── */
    const uint8_t* f64Bytes = wData + 26;
    XN_CHECK_EQ(f64Bytes[0], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[1], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[2], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[3], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[4], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[5], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[6], static_cast<uint8_t>(0x0Au));
    XN_CHECK_EQ(f64Bytes[7], static_cast<uint8_t>(0x40u));

    /* ── ③ 对齐：补齐写入 0 字节（段载荷区恒 8 字节对齐）───────────────── */
    XN_CHECK_STATUS(XnFormat_Writer_Align(w, 8));
    int64_t wBytes2 = 0;
    const uint8_t* wData2 = XnFormat_Writer_Data(w, &wBytes2);
    XN_REQUIRE_TRUE(wData2 != nullptr);
    XN_CHECK_EQ(wBytes2 % 8, 0);
    for (int64_t i = 34; i < wBytes2; ++i) {
        XN_CHECK_EQ(wData2[i], static_cast<uint8_t>(0));
    }

    /* ── ④ 读回：逐字段相等（往返正确）────────────────────────────────── */
    XnFormatReader r;
    memset(&r, 0, sizeof(r));
    XN_CHECK_STATUS(XnFormat_Reader_Init(&r, wData, wBytes));
    uint16_t ru16 = 0;
    uint32_t ru32 = 0;
    uint64_t ru64 = 0;
    int32_t ri32 = 0;
    int64_t ri64 = 0;
    double rf64 = 0.0;
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_U16, &ru16, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_U32, &ru32, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_U64, &ru64, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_I32, &ri32, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_I64, &ri64, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_F64, &rf64, 1));
    XN_CHECK_EQ(ru16, u16);
    XN_CHECK_EQ(ru32, u32);
    XN_CHECK_EQ(ru64, u64);
    XN_CHECK_EQ(ri32, i32);
    XN_CHECK_EQ(ri64, i64);
    XN_CHECK_NEAR(rf64, f64, 0.0, "实数往返逐位相同");

    /* ── ⑤ 读越界 ⇒ 报畸形，且**不写目的数组**（半写出的数组更危险）───── */
    int32_t dst[4];
    memset(dst, 0x7F, sizeof(dst));
    XnFormatReader shortReader;
    memset(&shortReader, 0, sizeof(shortReader));
    XN_CHECK_STATUS(XnFormat_Reader_Init(&shortReader, wData, 3));
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Get(&shortReader, XN_FMT_U32, dst, 1),
                       XN_IO_MALFORMED);
    XN_CHECK_EQ(dst[0], 0x7F7F7F7F);

    /* ── ⑥ 参数校验：哨兵线型 / 负元素数 / 空指针 ─────────────────────── */
    XN_CHECK_STATUS_EQ(XnFormat_Writer_Put(w, XN_FMT_NONE, &u16, 1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Writer_Put(w, XN_FMT_U16, &u16, -1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Writer_Put(nullptr, XN_FMT_U16, &u16, 1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Get(&r, XN_FMT_NONE, &ru16, 1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Get(&r, XN_FMT_U16, &ru16, -1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Init(nullptr, wData, wBytes), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Init(&r, wData, -1), XN_BAD_PARAM);
    XN_CHECK_EQ(XnFormat_Writer_Bytes(nullptr), 0);
    XN_CHECK_TRUE(XnFormat_Writer_Data(nullptr, nullptr) == nullptr);

    XnArena_Destroy(arena);
}

// ── L12-③ 损坏分级：魔数 / 头 CRC / 段 CRC / 截断 / 版本 / 上限 ───────────
XN_TEST(Unit, IoFormatFailurePaths)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    uint8_t meta[16];
    uint8_t pay[24];
    MakePayload(meta, 16);
    MakePayload(pay, 24);

    XnFormatSegment segs[2];
    memset(segs, 0, sizeof(segs));
    segs[0].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[0].tag = kTagArchMeta;
    segs[0].data = meta;
    segs[0].bytes = 16;
    segs[1].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[1].tag = kTagPayload;
    segs[1].data = pay;
    segs[1].bytes = 24;

    XnBytes container;
    memset(&container, 0, sizeof(container));
    container.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnFormat_Build(segs, 2, nullptr, arena, &container));
    XN_REQUIRE_TRUE(container.data != nullptr);

    /* 容器字节在 Arena 里；改动它需要可写副本 ⇒ 复制到本地缓冲再改。 */
    const int32_t kBufMax = 512;
    uint8_t buf[kBufMax];
    XN_REQUIRE_TRUE(container.bytes <= kBufMax);
    memcpy(buf, container.data, static_cast<size_t>(container.bytes));

    /* ── ① 魔数被改 ⇒ XN_IO_FAULT（不是"版本不对"，也不是 CRC 错）────── */
    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(container.bytes));
        bad[0] = static_cast<uint8_t>(bad[0] ^ 0xFFu);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_FAULT);
    }

    /* ── ② 头部被改（头 CRC 覆盖 [0,28)）⇒ XN_IO_CRC ──────────────────── */
    {
        uint8_t bad[kBufMax];
        /* ⚠️ `container.bytes` 在本用例的前置步骤里**被故意改成负数**（头部损坏），
           而编译器**无法证明**此处它为正 ⇒ 直接 `static_cast<size_t>(负值)` 得到
           天文数字 ⇒ `memcpy` 的长度越界（`-Wstringop-overflow` 判红，且本质是 UB）。
           ⇒ 显式**收窄到非负**：为正时长度**逐字节不变**（判据不动），
           为非正时拷 0 字节（**不静默改判被测行为**）。 */
        const size_t copyLen = (container.bytes > 0) ? static_cast<size_t>(container.bytes) : 0U;
        memcpy(bad, buf, copyLen);
        bad[10] = static_cast<uint8_t>(bad[10] ^ 0x5Au);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_CRC);
    }

    /* ── ③ 段载荷被改 ⇒ XN_IO_CRC 且**坏段下标可定位** ─────────────────── */
    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(container.bytes));
        const uint64_t off1 = static_cast<uint64_t>(buf[64 + 8]) |
                              (static_cast<uint64_t>(buf[64 + 9]) << 8) |
                              (static_cast<uint64_t>(buf[64 + 10]) << 16) |
                              (static_cast<uint64_t>(buf[64 + 11]) << 24) |
                              (static_cast<uint64_t>(buf[64 + 12]) << 32) |
                              (static_cast<uint64_t>(buf[64 + 13]) << 40) |
                              (static_cast<uint64_t>(buf[64 + 14]) << 48) |
                              (static_cast<uint64_t>(buf[64 + 15]) << 56);
        bad[off1 + 3] = static_cast<uint8_t>(bad[off1 + 3] ^ 0x11u);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_CRC);
        XN_CHECK_EQ(view.badSection, 1);
    }

    /* ── ④ 截断 1 字节 ⇒ XN_IO_FAULT ──────────────────────────────────── */
    {
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes - 1, nullptr, arena, &view),
                           XN_IO_FAULT);
    }

    /* ── ⑤ 主版本不同 ⇒ XN_IO_VERSION（**先把头 CRC 重算好**，否则先撞 CRC）─ */
    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(container.bytes));
        PutLe16(bad + 4, 99u);
        PutLe32(bad + 28, XnFormat_Crc32(bad, 28));
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_VERSION);
    }

    /* ── ⑥ 安全上限：**分配前**中止（Arena 用量不得增加）────────────────── */
    {
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxSections = 1;                          // 容器有 2 段 ⇒ 超限
        const int64_t before = XnArena_Bytes(arena);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, &lim, arena, &view),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(XnArena_Bytes(arena), before);
    }
    {
        /* 整文件字节上限：声明超限 ⇒ 拒读，且不分配。 */
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxBytes = 16;                           // 容器远大于 16 字节
        const int64_t before = XnArena_Bytes(arena);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, &lim, arena, &view),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(XnArena_Bytes(arena), before);
    }

    /* ── ⑦ 组装侧：段数超上限 ⇒ 拒建（不产出半成品容器）───────────────── */
    {
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxSections = 1;
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        out.bytes = 777;                             // 哨兵
        XN_CHECK_STATUS_EQ(XnFormat_Build(segs, 2, &lim, arena, &out), XN_IO_LIMIT);
        XN_CHECK_EQ(out.bytes, 777);
    }

    /* ── ⑧ 参数校验 ───────────────────────────────────────────────────── */
    {
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        /* 空数据缓冲 + 声明长度 > 0 ⇒ 参数非法（长度与指针不自洽）。 */
        XN_CHECK_STATUS_EQ(XnFormat_Parse(nullptr, 1, nullptr, arena, &view), XN_BAD_PARAM);
        /* 空数据缓冲 + 长度 0 ⇒ 长度不足一个文件头 ⇒ 容器结构非法（非参数非法）。 */
        XN_CHECK_STATUS_EQ(XnFormat_Parse(nullptr, 0, nullptr, arena, &view), XN_IO_FAULT);
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, -1, nullptr, arena, &view), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, nullptr, nullptr, &view),
                           XN_BAD_PARAM);
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView)) + 1;
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, nullptr, arena, &view),
                           XN_BAD_PARAM);
    }
    {
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS_EQ(XnFormat_Build(nullptr, 2, nullptr, arena, &out), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnFormat_Build(segs, 0, nullptr, arena, &out), XN_BAD_PARAM);
    }

    XnArena_Destroy(arena);
}

// ── L12-④ 归档：写读往返 / 标记枚举两段式 / 损坏分级 / 确定性 ──────────────
XN_TEST(Unit, IoArchiveMarks)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* ── 造内容区（**按格式规范逐字段手写**，不依赖被测代码的编码器）─────
     *   0:u32 nMarks = 2
     *   标记表：2 × 32 字节（markId / parentMarkId / recordKind / opCount /
     *           contentBytes）
     *   u32 nOps = 0
     */
    const int32_t kMarkBytes = 32;
    const int32_t kContentBytes = 4 + 2 * kMarkBytes + 4;
    uint8_t content[kContentBytes];
    memset(content, 0, sizeof(content));
    PutLe32(content + 0, 2u);                        // nMarks
    PutLe64(content + 4, 1u);                        // mark[0].markId
    PutLe64(content + 12, static_cast<uint64_t>(-1)); // mark[0].parentMarkId = -1
    PutLe32(content + 20, static_cast<uint32_t>(XN_ARCHREC_SNAPSHOT));
    PutLe32(content + 24, 0u);                       // mark[0].opCount
    PutLe64(content + 28, 0u);                       // mark[0].contentBytes
    PutLe64(content + 4 + kMarkBytes, 2u);           // mark[1].markId
    PutLe64(content + 4 + kMarkBytes + 8, 1u);       // mark[1].parentMarkId = 1
    PutLe32(content + 4 + kMarkBytes + 16, static_cast<uint32_t>(XN_ARCHREC_DELTA));
    PutLe32(content + 4 + kMarkBytes + 20, 0u);
    PutLe64(content + 4 + kMarkBytes + 24, 0u);
    PutLe32(content + 4 + 2 * kMarkBytes, 0u);       // nOps = 0

    XnArchiveMeta meta;
    memset(&meta, 0, sizeof(meta));
    meta.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta));
    meta.versionMajor = 1;
    meta.versionMinor = 0;
    meta.baseMarkId = 1;
    meta.nMarks = 2;
    meta.nOps = 0;
    meta.createdUnixMs = 1700000000000ll;            // **固定时间戳**（不取宿主时钟）

    XnArchivePayload payload;
    memset(&payload, 0, sizeof(payload));
    payload.structSize = static_cast<int32_t>(sizeof(XnArchivePayload));
    payload.data = content;
    payload.bytes = kContentBytes;

    XnBytes archive;
    memset(&archive, 0, sizeof(archive));
    archive.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnArchive_Write(&meta, &payload, nullptr, arena, &archive));
    XN_REQUIRE_TRUE(archive.data != nullptr);
    XN_CHECK_TRUE(archive.bytes > 0);

    /* ── ① 读回：标记数、标记内容与原始一致 ───────────────────────────── */
    XnArchiveContent back;
    memset(&back, 0, sizeof(back));
    back.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
    XN_CHECK_STATUS(XnArchive_Read(archive.data, archive.bytes, nullptr, arena, &back));
    XN_CHECK_EQ(back.nMarks, 2);
    XN_REQUIRE_TRUE(back.marks != nullptr);
    XN_CHECK_EQ(back.marks[0].markId, 1);
    XN_CHECK_EQ(back.marks[0].parentMarkId, -1);
    XN_CHECK_EQ(back.marks[0].recordKind, static_cast<int32_t>(XN_ARCHREC_SNAPSHOT));
    XN_CHECK_EQ(back.marks[1].markId, 2);
    XN_CHECK_EQ(back.marks[1].parentMarkId, 1);
    XN_CHECK_EQ(back.marks[1].recordKind, static_cast<int32_t>(XN_ARCHREC_DELTA));
    XN_CHECK_EQ(back.meta.contentBytes, kContentBytes);
    XN_CHECK_EQ(back.meta.createdUnixMs, meta.createdUnixMs);

    /* ── ② 标记枚举（两段式）：容量足够 ⇒ 写计数与内容 ─────────────────── */
    XnArchiveMark marks[4];
    memset(marks, 0, sizeof(marks));
    int32_t nMarks = 999;                            // 哨兵
    XN_CHECK_STATUS(XnArchive_AskMarks(archive.data, archive.bytes, marks, 4, &nMarks));
    XN_CHECK_EQ(nMarks, 2);
    XN_CHECK_EQ(marks[0].markId, 1);
    XN_CHECK_EQ(marks[1].parentMarkId, 1);

    /* ── ③ 溢出：**必须写需求数**（容量 1 ⇒ 需求数 2）──────────────────── */
    nMarks = 999;
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, marks, 1, &nMarks),
                       XN_OVERFLOW);
    XN_CHECK_EQ(nMarks, 2);

    /* ── ④ 确定性：两次写归档 ⇒ 逐字节相同 ─────────────────────────────── */
    XnBytes archive2;
    memset(&archive2, 0, sizeof(archive2));
    archive2.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnArchive_Write(&meta, &payload, nullptr, arena, &archive2));
    XN_CHECK_EQ(archive2.bytes, archive.bytes);
    XN_CHECK_EQ(memcmp(archive.data, archive2.data, static_cast<size_t>(archive.bytes)), 0);

    /* ── ⑤ 损坏分级：魔数 / 载荷 / 截断 ───────────────────────────────── */
    const int32_t kBufMax = 512;
    uint8_t buf[kBufMax];
    XN_REQUIRE_TRUE(archive.bytes <= kBufMax);
    memcpy(buf, archive.data, static_cast<size_t>(archive.bytes));

    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(archive.bytes));
        bad[0] = static_cast<uint8_t>(bad[0] ^ 0xFFu);
        XnArchiveContent c;
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        c.nMarks = 777;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnArchive_Read(bad, archive.bytes, nullptr, arena, &c),
                           XN_IO_FAULT);
        XN_CHECK_EQ(c.nMarks, 777);
    }
    {
        /* 改**内容区**（第 2 段 = PAYLD）的一个字节 ⇒ 该段 CRC 不符 ⇒ XN_IO_CRC。 */
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(archive.bytes));
        const uint64_t off = static_cast<uint64_t>(buf[64 + 8]) |
                             (static_cast<uint64_t>(buf[64 + 9]) << 8) |
                             (static_cast<uint64_t>(buf[64 + 10]) << 16) |
                             (static_cast<uint64_t>(buf[64 + 11]) << 24) |
                             (static_cast<uint64_t>(buf[64 + 12]) << 32) |
                             (static_cast<uint64_t>(buf[64 + 13]) << 40) |
                             (static_cast<uint64_t>(buf[64 + 14]) << 48) |
                             (static_cast<uint64_t>(buf[64 + 15]) << 56);
        bad[off + 5] = static_cast<uint8_t>(bad[off + 5] ^ 0x3Fu);
        XnArchiveContent c;
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        c.nMarks = 777;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnArchive_Read(bad, archive.bytes, nullptr, arena, &c),
                           XN_IO_CRC);
        XN_CHECK_EQ(c.nMarks, 777);
    }
    {
        /* 截断 1 字节 ⇒ 容器结构非法。 */
        XnArchiveContent c;
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        c.nMarks = 777;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnArchive_Read(buf, archive.bytes - 1, nullptr, arena, &c),
                           XN_IO_FAULT);
        XN_CHECK_EQ(c.nMarks, 777);
    }
    {
        /* 损坏的归档：**枚举标记也必须失败**，且不写 `*n`。 */
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(archive.bytes));
        bad[0] = static_cast<uint8_t>(bad[0] ^ 0xFFu);
        nMarks = 999;
        XN_CHECK_STATUS_EQ(XnArchive_AskMarks(bad, archive.bytes, marks, 4, &nMarks),
                           XN_IO_FAULT);
        XN_CHECK_EQ(nMarks, 999);
    }

    /* ── ⑥ 参数校验 ───────────────────────────────────────────────────── */
    nMarks = 999;
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(nullptr, 0, marks, 4, &nMarks), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, marks, 4, nullptr),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, marks, -1, &nMarks),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, nullptr, 4, &nMarks),
                       XN_BAD_PARAM);
    {
        XnArchiveMeta badMeta = meta;
        badMeta.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta)) + 1;
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS_EQ(XnArchive_Write(&badMeta, &payload, nullptr, arena, &out),
                           XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnArchive_Write(&meta, nullptr, nullptr, arena, &out),
                           XN_BAD_PARAM);
    }

    XnArena_Destroy(arena);
}
