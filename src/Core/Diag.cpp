/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Diag.cpp
 *  模块:   core（L0 底座） / diag（诊断、断言与传播）
 *  职责:   结构化诊断记录的环形缓冲、不变式断言上报与宿主回调
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **诊断在 CAM 里比在几何内核里更重要**（Diag.h 文件头）：一条错误的刀路
 *      不会当场崩溃，它会在机床上跑几百毫米后把工件废掉。故本层的断言在
 *      Release 下**仍然生效**——它们不是调试辅助，是把"我以为成立的不变量"
 *      变成"被验证的事实"。实现上体现为：断言**只发诊断、不中止进程**，
 *      走 `XN_UNREACHABLE` 的返回路径——内核无权替宿主决定退出。
 *
 *      **环形缓冲满时丢最旧，并把丢弃数如实报出去**（Diag.h 不变量）。静默
 *      截断会让使用者以为诊断完整，那是比没有诊断更糟的失败模式：宿主会据此
 *      判定"没有过切告警"。故本层同时维护"自上次 Clear 起的写入总数"，
 *      `XnDiag_Read` 据此算出**未送达的记录数**——环形覆盖掉的与本次读被截断
 *      的，一并计入，不让任何一条消失得无声无息。
 *
 *      **读侧容量不足时丢最旧**（Diag.h @note"容量不足时丢弃最旧"）：缓冲里有
 *      4096 条而调用方只给了 16 个槽时，返回的是**最新的 16 条**（仍按 seq 升序），
 *      最旧的那些被丢弃并计入 `dropped`。理由：落后的宿主要的是"刚刚发生了什么"，
 *      拿到最旧的 16 条等于永远看不到最近的告警。`*n` 始终写**需求数**（缓冲里
 *      实际有多少条），调用方据此扩容——这是两段式契约的唯一扩容依据。
 *
 *      **环形缓冲「拥有」消息文本**（W164）。`XnDiagRecord.msg` 是**借用视图**：
 *      旧实现把它**当指针**存进环形缓冲 ⇒ 调用方若用**栈缓冲**发诊断
 *      （`src/Sim/Time.cpp` 的 `sDiagNonFinite`），函数一返回那块栈即失效 ⇒
 *      宿主回读得到的是**已被复用的栈内存**（悬垂指针）。
 *      现改为：**发布时把文本拷进记录槽自有的存储**（**每槽一份** ⇒ 互不踩踏
 *      ⇒ 线程安全），`rec.msg` 指向它 ⇒ 文本在**该记录被覆盖前**始终有效。
 *      容量固定（每槽 256 字节）⇒ **零运行期分配**；装不下 ⇒ **截断 + 显式
 *      标记**（`...[TRUNCATED]`）⇒ **不静默丢诊断**。
 *
 *      **宿主回调在锁外触发**（本层唯一的并发敏感决策）。`XnDiagSink` 由宿主
 *      实现，它完全可能在回调里回读诊断（甚至再记一条）；若在持锁状态下回调，
 *      宿主回调一旦重入本层就是**自死锁**。故写入与取快照在锁内、回调在锁外。
 *      代价是"回调看到的记录可能已不是缓冲里的最新一条"——但记录自带不可变
 *      的 `seq`，宿主按 seq 排序即可复原次序。
 *
 *      **锁用自旋锁而非 `std::mutex`**（本层唯一的设施选择）。理由三条：
 *        ① `std::mutex::lock` 在标准里是**可能抛异常**的（system_error），
 *           而本层编译期禁异常——一旦它抛，进程直接终止，且没有诊断现场；
 *           自旋锁由构造/析构保证，无异常可能。
 *        ② 临界区是**有界**的（一次记录拷贝 + 计数器自增，几十纳秒），
 *           自旋不会变成"烧 CPU 等锁"。
 *        ③ L0 核心零第三方依赖（CMakeLists 的 xn_core 约束），自旋锁只依赖
 *           `<atomic>`，不引入 OS 线程库的链接面。
 *      另：状态对象放在**函数内 static**而非文件作用域——17 篇 §4 禁文件作用域
 *      可变静态状态，而诊断缓冲按契约必须是进程级的（API 不带上下文参数）。
 *
 *      **回调永不抛出、也永不失败**（Diag.h 不变量）：核心禁异常 ⇒ 本层没有
 *      `try`/`catch` 的能力 ⇒ 宿主回调**必须**自己保证不抛。本层能做的是
 *      保证"回调被调用"这件事本身永不失败：回调为空即跳过，且**不持锁**，
 *      故回调里的任何阻塞都不会卡住诊断写入。
 *------------------------------------------------------------------------------
 *  依赖:   core/diag、core/status
 *  导出:   XnDiag_SetSink、XnDiag_Read、XnDiag_Clear、XnDiag_Record、
 *          XnDiag_Assert、XnDiag_AssertMsg
 *  不变量: 缓冲容量恒为 XN_DIAG_MAX_RECORDS，满则丢最旧；读取恒按 seq 升序；
 *          `seq` 跨 Clear 单调不重置；回调在锁外触发且不持锁
 *  线程:   thread-safe（诊断写入加锁；记录本身不可变）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev2  W164：环形缓冲**拥有**消息文本——发布时把文本拷进
 *                    **记录槽自有**的存储（每槽 256 字节 ⇒ 零运行期分配、
 *                    互不踩踏 ⇒ 线程安全）⇒ `msg` 不再是调用方的借用指针 ⇒
 *                    调用方用栈缓冲发诊断（`src/Sim/Time.cpp` 的
 *                    `sDiagNonFinite`）不再留下悬垂指针；装不下 ⇒ 截断 +
 *                    显式标记（`...[TRUNCATED]`）⇒ **不静默丢诊断**。
 *      2026-10-19  rev1  初版（阶段二：L0 三块基础实现落地之第三块）
 *============================================================================*/

#include "XN/Core/Diag.h"

#include <atomic>
#include <stdint.h>
#include <string.h>

namespace {

/// **单条诊断消息文本的容量**（字节，含结尾 '\0'）。
///
/// 取值依据（W164 实测；测量脚本 `build/wave/w164_measure.py`，逐条量**构造值**）：
/// 仓内现有诊断文本产出点共 **19 处静态字面量 + 6 处运行期格式化**
/// （`src/Sim/Time.cpp` 的 `sDiagNonFinite`），**最长实测 251 字节**
/// （`src/IK/Inverse.cpp` 的 `kWcsOverrideMsg`）；运行期格式化的合成文本最长
/// **229 字节**（`XnSimTime_ComputeStations` + `": "` + 202 字节正文）。
/// ⇒ 255 字节载荷装得下**全部现有文本**（余 4 字节）⇒ **现有诊断文本一字不改**
/// （本波对宿主可见输出零影响）；新增的更长文本 ⇒ 截断 + **显式标记**
/// （由本文件里的文本拷贝助手完成），**不静默丢**。
static const int32_t kXnDiagMsgCap = 256;

/// 文本超容时的**显式截断标记**（ASCII：宿主可机器检索，不与正文混淆）。
static const char kXnDiagTruncMark[] = "...[TRUNCATED]";

/// 诊断层全局状态（进程级单例；只经 XnDiag_* 访问）。
struct XnDiagState
{
    std::atomic_flag lock;                  ///< 自旋锁（临界区有界，见文件头）
    XnDiagRecord     records[XN_DIAG_MAX_RECORDS]; ///< 环形缓冲（最旧在前）
    char             msgText[XN_DIAG_MAX_RECORDS][kXnDiagMsgCap]; ///< 每槽自有的消息文本
    int32_t          head;                  ///< 下一个写入位置
    int32_t          count;                 ///< 当前有效记录数
    int64_t          seq;                   ///< 下一个序号（单调，Clear 不重置）
    int64_t          written;               ///< 自上次 Clear 起的写入总数
    XnDiagSink       sink;                  ///< 宿主回调
    void*            user;                  ///< 回调上下文
};

/// 取诊断层状态（函数内 static：避免文件作用域可变静态状态，17 篇 §4）。
///
/// 首次调用时完成零初始化；因其成员皆为平凡类型，该初始化是**常量初始化**
/// （落在 .bss），无运行期构造开销，也无初始化顺序问题。
XnDiagState& XnDiagIState()
{
    static XnDiagState state{};
    return state;
}

/// 自旋锁守卫：构造加锁、析构解锁（RAII：任何提前返回路径都不会漏解锁）。
class XnDiagIGuard
{
public:
    explicit XnDiagIGuard(std::atomic_flag& flag) : m_flag(&flag)
    {
        // 自旋：临界区只做一次记录拷贝，持有时间有界（见文件头锁的选型理由）
        while (m_flag->test_and_set(std::memory_order_acquire)) {
        }
    }

    ~XnDiagIGuard()
    {
        m_flag->clear(std::memory_order_release);
    }

private:
    /* 刻意不可拷贝：拷贝一份守卫会让两次析构解锁同一把锁。
     * 此处用"私有且不定义"的拷贝构造而非 C++11 的 = delete 写法——lint L004
     * 的裸分配扫描不区分"删除运算符"与"删除语义声明"，= delete 会被判成裸
     * delete（假阳，见实现报告）。私有且不定义同样使本类不可拷贝。 */
    XnDiagIGuard(const XnDiagIGuard&);
    XnDiagIGuard& operator=(const XnDiagIGuard&);

    std::atomic_flag* m_flag;  ///< 所锁的标志
};

/// 把 `src` 的文本拷进 `dst`（容量 `cap` 字节，含结尾 '\0'）。
///
/// - **装得下** ⇒ 逐字节拷贝（含结尾 '\0'）；
/// - **装不下** ⇒ 截断正文并追加**显式截断标记**（`...[TRUNCATED]`）⇒ 宿主一眼
///   看得出这条文本被截断（**既不静默丢诊断、也不留无标记的半截**）；
/// - 截断点**回退到 UTF-8 字符边界** ⇒ 不切碎多字节序列（仓内诊断文本为中文）。
///
/// @param[out] dst 目标缓冲（至少 `cap` 字节）。
/// @param[in]  cap 目标容量（字节，含结尾 '\0'）。
/// @param[in]  src 源文本（可空 ⇒ 产出空串）。
/// @return `dst`（恒非空、恒以 '\0' 结尾）。
const char* XnDiagICopyText(char* dst, int32_t cap, const char* src)
{
    if (src == nullptr) {
        dst[0] = '\0';
        return dst;
    }
    const size_t n = strlen(src);
    if (n < static_cast<size_t>(cap)) {
        memcpy(dst, src, n + 1);
        return dst;
    }
    /* 装不下 ⇒ 正文截断 + **显式标记**（先给标记留位，余下才是正文） */
    const size_t markLen = sizeof(kXnDiagTruncMark) - 1;
    size_t keep = static_cast<size_t>(cap) - 1 - markLen;
    /* UTF-8 边界回退：若第 `keep` 字节是**续字节**（0b10xxxxxx）⇒ 它所属的字符
     * 被切成两半 ⇒ 回退到该字符的**首字节**（整字丢弃，不留半个字） */
    if (keep > 0 && (static_cast<unsigned char>(src[keep]) & 0xC0) == 0x80) {
        size_t k = keep;
        while (k > 0 && (static_cast<unsigned char>(src[k - 1]) & 0xC0) == 0x80) {
            --k;
        }
        keep = k;
    }
    memcpy(dst, src, keep);
    memcpy(dst + keep, kXnDiagTruncMark, markLen + 1);
    return dst;
}

/// 写入环形缓冲并在**锁外**触发宿主回调（本层唯一的写入路径）。
///
/// @param[in,out] rec 待写入的记录；本函数为其填 `seq`，并把 `msg` **改写为
///                   指向本槽自有文本**（文本在此刻被拷入 ⇒ 记录**拥有**文本）。
void XnDiagIPublish(XnDiagRecord& rec)
{
    XnDiagState& state = XnDiagIState();
    XnDiagSink sink = nullptr;
    void* user = nullptr;
    {
        const XnDiagIGuard guard(state.lock);
        // 序号自 1 起：记录体是 POD，宿主可能零初始化缓冲——seq 为 0 会与"未设置"
        // 混淆。state.seq 存的是**已分配到的最大序号**（跨 Clear 不重置）。
        rec.seq = state.seq + 1;
        state.seq = rec.seq;
        /* **文本拷进本槽自有的存储**（W164）：环形缓冲必须**拥有**消息文本 ⇒
         * 记录里的 `msg` 不再借用调用方的存储 ⇒ 调用方用**栈缓冲**发诊断
         * （`src/Sim/Time.cpp` 的 `sDiagNonFinite`）也不会留下悬垂指针（函数
         * 返回后那块栈即失效）。拷贝在**锁内**完成 ⇒ 与"同槽文本被下一条诊断
         * 覆盖"互斥（线程安全）。 */
        rec.msg = XnDiagICopyText(state.msgText[state.head], kXnDiagMsgCap, rec.msg);
        state.records[state.head] = rec;
        state.head = (state.head + 1) % XN_DIAG_MAX_RECORDS;
        if (state.count < XN_DIAG_MAX_RECORDS) {
            state.count += 1;
        }
        // 缓冲已满时本次写入覆盖最旧的一条：丢弃数由 written - delivered 体现
        state.written += 1;
        sink = state.sink;
        user = state.user;
    }
    // 锁外回调：宿主回调可安全地回读诊断（重入不会自死锁）
    if (sink != nullptr) {
        sink(&rec, user);
    }
}

} // namespace

// ── 设置宿主回调（线程安全：与写入同一把锁）────────────────────────────────
void XnDiag_SetSink(XnDiagSink sink, void* user)
{
    XnDiagState& state = XnDiagIState();
    const XnDiagIGuard guard(state.lock);
    state.sink = sink;
    state.user = user;
}

// ── 读取诊断记录：按 seq 升序（最旧在前）+ 诚实报丢弃数 ────────────────────
XnStatus XnDiag_Read(XnDiagRecord* buf, int32_t cap, int32_t* n, int32_t* dropped)
{
    if (buf == nullptr || cap <= 0) {
        return XN_BAD_PARAM;        // 失败不写 *n / *dropped（两段式契约）
    }
    XnDiagState& state = XnDiagIState();
    int32_t available = 0;
    int32_t delivered = 0;
    int64_t lost = 0;
    {
        const XnDiagIGuard guard(state.lock);
        available = state.count;
        delivered = (available < cap) ? available : cap;
        /* 取窗口起点：**满额时**是环形缓冲的最旧端（head - count）；
         * **容量不足时丢弃最旧**（Diag.h @note）⇒ 窗口后移，取最新的 delivered 条。
         * 两种情形同一公式：起点 = head - delivered。返回内容仍按 seq 升序。 */
        const int32_t start = (state.head - delivered + XN_DIAG_MAX_RECORDS) %
                              XN_DIAG_MAX_RECORDS;
        for (int32_t i = 0; i < delivered; ++i) {
            const int32_t index = (start + i) % XN_DIAG_MAX_RECORDS;
            buf[i] = state.records[index];
        }
        // 未送达的记录 = 写入总数 - 本次送达数（环形覆盖 + 本次被丢弃的旧记录）
        lost = state.written - static_cast<int64_t>(delivered);
    }
    if (n != nullptr) {
        *n = available;             // 需求数：容量不足时调用方据此扩容
    }
    if (dropped != nullptr) {
        *dropped = (lost > static_cast<int64_t>(INT32_MAX)) ? INT32_MAX
                                                             : static_cast<int32_t>(lost);
    }
    return (available > cap) ? XN_OVERFLOW : XN_OK;
}

// ── 清除诊断缓冲：序号单调性不重置（Diag.h @note）──────────────────────────
void XnDiag_Clear(void)
{
    XnDiagState& state = XnDiagIState();
    const XnDiagIGuard guard(state.lock);
    state.head = 0;
    state.count = 0;
    state.written = 0;
    // state.seq 刻意不动：序号跨 Clear 单调，宿主按 seq 排序不会错乱
}

// ── 发出一条运行时诊断（策略回退、工艺风险告警等）──────────────────────────
void XnDiag_Record(XnDiagLevel level, XnStatus st, const char* msg)
{
    XnDiagRecord rec = {};
    rec.structSize = static_cast<int32_t>(sizeof(XnDiagRecord));
    rec.level = level;
    rec.layer = XnStatus_Layer(st);      // 段号取自错误码（INFO/WARN 时为 Core 段）
    rec.line = 0;
    rec.status = st;
    rec.file = "";                       // 运行期诊断无源码位置：空串而非 NULL
    rec.msg = (msg != nullptr) ? msg : "";
    XnDiagIPublish(rec);
}

// ── 发出一条不变式断言诊断（条件不成立时）──────────────────────────────────
void XnDiag_Assert(const char* file, int32_t line, const char* cond, XnStatus err)
{
    XnDiagRecord rec = {};
    rec.structSize = static_cast<int32_t>(sizeof(XnDiagRecord));
    rec.level = XN_DIAG_ASSERT;
    rec.layer = XnStatus_Layer(err);
    rec.line = line;
    rec.status = err;
    rec.file = (file != nullptr) ? file : "";
    rec.msg = (cond != nullptr) ? cond : "";
    XnDiagIPublish(rec);
}

// ── 发出一条带可读消息的不变式断言诊断 ─────────────────────────────────────
//
// ⚠️ **记录体只有一个文本槽**（XnDiagRecord.msg），而本入口同时收 cond 与 msg。
// Diag.h 的宏注记说"诊断里会同时给出条件文本与消息"，但记录体放不下二者。
// 取舍：**可读消息优先**（msg 非空时用它，否则退回条件文本）——条件文本可由
// 记录里的 file/line 回溯到源码，而可读消息无处可寻。此为冻结头的**契约缺口**，
// 已在实现报告中登记；补法是给记录体加一个文本槽（公共头变更，走 G5）。
void XnDiag_AssertMsg(const char* file, int32_t line, const char* cond, XnStatus err,
                      const char* msg)
{
    XnDiagRecord rec = {};
    rec.structSize = static_cast<int32_t>(sizeof(XnDiagRecord));
    rec.level = XN_DIAG_ASSERT;
    rec.layer = XnStatus_Layer(err);
    rec.line = line;
    rec.status = err;
    rec.file = (file != nullptr) ? file : "";
    rec.msg = (msg != nullptr) ? msg : ((cond != nullptr) ? cond : "");
    XnDiagIPublish(rec);
}
