/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Host.cpp
 *  模块:   core（L0 底座） / host（宿主边界）
 *  职责:   宿主进度 / 取消 / 叙述日志回调的绑定、分发与重入保护
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本模块是内核与宿主之间唯一的信任边界**。引擎拿到路径就能读任意文件、
 *      拿到 socket 就能外发数据，而"该不该读"是工艺决策不是几何决策——故本引擎
 *      不做文件与网络操作，日志去向、进度显示、取消开关全部由宿主决定。
 *
 *      **绑定是进程级的只读快照**（`Host.h` 的不变量）。实现上采用"环形快照池 +
 *      原子发布指针"：写入侧整体替换一个槽并以 release 语义发布指针，读取侧以
 *      acquire 语义取指针后复制——**读侧全程不取任何锁**，这正是 `XnHost_Ask` /
 *      `XnHost_AskCaps` 被契约允许在宿主回调内调用的前提（回调内再取锁会在
 *      "引擎正持锁调用宿主"的方向上构成死锁）。
 *
 *      **槽的复用靠读者计数收敛**：写侧复用某槽前等待该槽的读者退场；读侧在复制
 *      前后各做一次指针复检（指针已变则重试）。于是即便宿主违反"解绑须先停止所有
 *      引擎调用"的告警，读侧也不会读到"写了一半"的快照。
 *
 *      **重入保护（本文件最容易出错的地方，故写成硬纪律）**：`Host.h` 规定"回调内
 *      禁止重入引擎"，唯一例外是 `XnHost_Ask` / `XnHost_AskCaps` 两个纯读入口。
 *      但**不能假设宿主真的守规矩**——宿主在进度回调里顺手调一次引擎 API 是极常见
 *      的写法。引擎侧的职责不是替宿主报错，而是**不崩溃、不破坏自身状态**：
 *      ① 分发入口带**同线程重入标志**（thread_local 深度计数），嵌套分发一律
 *      **拒绝分发**（no-op），并经诊断通道记一条 WARN（面向开发者，不是叙述通道）；
 *      ② 两个纯读入口**不受重入标志影响**，回调内可安全调用；
 *      ③ 取消查询在重入情形下返回"未取消"——宁可多算一会儿，也不可因重入而
 *      误判取消把一次正常加工中途掐掉。
 *
 *      **叙述与诊断是两条通道**：宿主回调走的是"叙述"（面向使用者），而重入这类
 *      契约违规属于"面向开发与审计"的信息，故记入 `Diag.h` 的诊断通道（见
 *      `Core/Diag.h` 文件头的分工说明），不混进叙述日志。
 *
 *      **进度载荷的浮点字段在引擎侧零读点**（rev2；W97 第三类浮点入参审计）：
 *      `XnHostProgress.fraction` 是**宿主填写**的载荷（`Host.h:83`：总进度比例
 *      `[0,1]`，未知时为 `-1`），而本入口只查 `NULL` 与 `structSize`，随后把
 *      **整个结构体指针**原样透传给宿主回调 ⇒ 引擎侧对该字段**零读点** ⇒ 按
 *      台账的 `NA` 口径（"该入口**不读**该字段 ⇒ 不适用"）**不拒**非有限。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **`XnHostProgress.fraction` 的非有限拒绝：改判 `GUARD` 需三处同步**
 *         （rev2；W97）：本入口**不读**该字段 ⇒ 按 D-131 ③（不扩大覆盖）与 D-94
 *         的 `NA` 口径（不做过度校验 ⇒ 会误拒合法调用方）**不拒**。⚠️ **实测的
 *         阻断**：引擎一旦读该字段，`tools/deadopts-bless.txt:54` 的
 *         `XnHostProgress.fraction` 豁免条目即失效（其理由"宿主进度结构体由调用
 *         方填写、宿主回调读取"的前提正是"引擎不读"）⇒ 门禁报 `DEADOPT-STALE`
 *         ⇒ **单方面加守卫会直接打红门禁**。**改判需三处同步**（均非本组独占）：
 *         ① 删该豁免条目（门禁工具组）；② 公共头 `Host.h:176-186` 的 `@retval`
 *         补非有限分支（公共头**冻结**）；③ 本文件补守卫（本组）。⇒ **登记为
 *         待裁**（负责人裁定）。
 *------------------------------------------------------------------------------
 *  依赖:   core/host、core/diag（重入事件记入诊断通道）
 *  导出:   XnHost_SetCallbacks、XnHost_Ask、XnHost_AskCaps、XnHost_ReportProgress、
 *          XnHost_ReportLog、XnHost_IsCancelRequested
 *  不变量: 快照一经发布即不可变；未绑定回调时三个上报入口为无操作且返回 XN_OK；
 *          读侧不取任何锁；嵌套分发一律被拒绝（同线程重入）
 *  线程:   thread-safe（绑定为进程级只读快照，读侧无锁；回调在其触发的工作线程上
 *          被调用，取消回调可来自宿主任意线程——宿主实现须自行线程安全）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W97（第三类浮点入参审计）：**零行为改动**——登记
 *                    `XnHostProgress.fraction` 在引擎侧**零读点** ⇒ 该入口按台账
 *                    `NA` 口径**不拒**非有限，并把"改判 `GUARD` 需三处同步"的
 *                    阻断（`deadopts` 豁免条目的前提会失效）与待裁路径如实登记
 *                    于文件头。零公共头改动、零 ABI 变化。
 *      2026-10-19  rev1  初版（L0 并发与实体实现组：句柄 / 实体表 / 并发 / 宿主边界）
 *============================================================================*/
#include "XN/Core/Host.h"

#include "XN/Core/Diag.h"

#include <atomic>
#include <mutex>
#include <thread>

namespace {

// ── 进程级绑定状态（`Host.h` 明写"绑定是进程级的"，故此处为文件级状态）─────
//
// ⚠️ 17 篇 §4 禁"静态全局可变状态"，而本模块是**契约明文授权的例外**：宿主回调
//    是进程内唯一的信任边界，`Host.h` 的"绑定是进程级"与"自 SetCallbacks 起有效、
//    宿主须维持到引擎进程结束"共同要求一个进程级单例注册点。XK 同族实现同样把
//    宿主接口做成文件级单例（见其 Host.cpp 的同款注记）。本文件不引入其它全局可变
//    状态：其余全部状态（Context / Arena / Partition）经显式创建的对象持有。

/// 快照槽数（环形池）。取 8 槽：写侧复用某槽前须等该槽读者退场，
/// 8 槽使"发布—复用"的间隔远大于任何一次快照复制的耗时。
constexpr int32_t kSlotCount = 8;

/// 进程级快照池（每槽一份不可变快照；槽内数据只在写侧未发布时修改）。
XnHostCallbacks g_slots[kSlotCount] = {};

/// 已发布快照的槽（`nullptr` = 未绑定）。
std::atomic<XnHostCallbacks*> g_published{nullptr};

/// 每槽的读者计数（写侧复用某槽前等待其归零；读侧复制期间自增）。
std::atomic<int32_t> g_slotReaders[kSlotCount] = {};

/// 写侧游标（下一个待填充的槽）。仅在 `g_writerLock` 保护下访问。
int32_t g_nextSlot = 0;

/// 写侧互斥（冷路径：绑定整体替换）。
std::mutex g_writerLock;

/// 同线程分发深度（> 0 表示当前线程正在宿主回调内）。
thread_local int32_t g_dispatchDepth = 0;

// ── 取槽下标：已发布指针必指向池内某槽 ───────────────────────────────────
int32_t sSlotIndex(const XnHostCallbacks* p)
{
    return static_cast<int32_t>(p - g_slots);
}

// ── 发布一份新快照（`cb` 为空 = 解绑）────────────────────────────────────
//
// 写侧不取读侧的锁，而是"等该槽读者退场"：读侧复制期间自增所在槽的读者计数，
// 写侧复用该槽前等待计数归零。读侧另做指针复检，故复用与复制交错时读侧要么
// 读到旧快照（完整）、要么读到新快照（完整），不会读到写了一半的快照。
void sPublish(const XnHostCallbacks* cb)
{
    std::lock_guard<std::mutex> lock(g_writerLock);

    if (cb == nullptr) {
        g_published.store(nullptr, std::memory_order_release);
        return;
    }

    const int32_t k = g_nextSlot;
    g_nextSlot = (k + 1) % kSlotCount;
    // 等待目标槽的读者退场（目标槽不是当前发布槽，但可能是若干轮前的旧槽）
    while (g_slotReaders[k].load(std::memory_order_acquire) != 0) {
        std::this_thread::yield();
    }
    g_slots[k] = *cb;                              // 填充的是**尚未发布**的槽
    g_published.store(&g_slots[k], std::memory_order_release);
}

// ── 取当前快照的一份副本（无锁；`out` 必非空）─────────────────────────────
//
// 读侧自增所在槽的读者计数 → 复检发布指针（变了就重试）→ 复制 → 计数回落。
// 与写侧的"等读者退场"共同保证读到的永远是完整快照。
void sLoadSnapshot(XnHostCallbacks* out)
{
    for (;;) {
        const XnHostCallbacks* p = g_published.load(std::memory_order_acquire);
        if (p == nullptr) {
            // 未绑定：回调槽与 user 全部置零（契约的"全零绑定"）
            *out = XnHostCallbacks{};
            // 结构体版本号保持当前布局尺寸：它是**入参校验依据**，置 0 会让调用方
            // 无法就地复用该缓冲（XK 同款处理）
            out->structSize = static_cast<int32_t>(sizeof(XnHostCallbacks));
            return;
        }
        const int32_t k = sSlotIndex(p);
        g_slotReaders[k].fetch_add(1, std::memory_order_acq_rel);
        if (g_published.load(std::memory_order_acquire) != p) {
            g_slotReaders[k].fetch_sub(1, std::memory_order_release);
            continue;                               // 指针已变：重试
        }
        *out = *p;
        g_slotReaders[k].fetch_sub(1, std::memory_order_release);
        return;
    }
}

}  // namespace

// ── 绑定宿主回调（整体替换；`cb` 为空 = 解绑）──────────────────────────────
XnStatus XnHost_SetCallbacks(const XnHostCallbacks* cb)
{
    if (cb != nullptr && cb->structSize != static_cast<int32_t>(sizeof(XnHostCallbacks))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    sPublish(cb);
    return XN_OK;
}

// ── 读回当前回调绑定（纯读；回调内可安全调用）──────────────────────────────
XnStatus XnHost_Ask(XnHostCallbacks* out)
{
    if (out == nullptr || out->structSize != static_cast<int32_t>(sizeof(XnHostCallbacks))) {
        return XN_BAD_PARAM;
    }
    sLoadSnapshot(out);
    return XN_OK;
}

// ── 查宿主回调能力位（纯读；回调内可安全调用）──────────────────────────────
XnStatus XnHost_AskCaps(XnHostCaps* caps)
{
    if (caps == nullptr || caps->structSize != static_cast<int32_t>(sizeof(XnHostCaps))) {
        return XN_BAD_PARAM;
    }
    XnHostCallbacks cb{};
    sLoadSnapshot(&cb);
    caps->cancel   = (cb.cancel   != nullptr) ? 1 : 0;
    caps->progress = (cb.progress != nullptr) ? 1 : 0;
    caps->log      = (cb.log      != nullptr) ? 1 : 0;
    caps->reserved0 = 0;
    return XN_OK;
}

// ── 上报进度（引擎 → 宿主的供各层调用入口）────────────────────────────────
XnStatus XnHost_ReportProgress(const XnHostProgress* progress)
{
    if (progress == nullptr || progress->structSize != static_cast<int32_t>(sizeof(XnHostProgress))) {
        return XN_BAD_PARAM;
    }
    XnHostCallbacks cb{};
    sLoadSnapshot(&cb);
    if (cb.progress == nullptr) {
        return XN_OK;                               // 未绑定：无操作
    }
    if (g_dispatchDepth > 0) {
        // 同线程重入：拒绝分发（不崩溃、不改引擎状态），并记诊断
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "host callback re-entry: progress dispatch suppressed");
        return XN_OK;
    }
    g_dispatchDepth++;
    cb.progress(progress, cb.user);
    g_dispatchDepth--;
    return XN_OK;
}

// ── 上报叙述日志（引擎 → 宿主的供各层调用入口）────────────────────────────
XnStatus XnHost_ReportLog(XnHostLogLevel level, const char* msg)
{
    if (msg == nullptr) {
        return XN_BAD_PARAM;
    }
    XnHostCallbacks cb{};
    sLoadSnapshot(&cb);
    if (cb.log == nullptr) {
        return XN_OK;                               // 未绑定：叙述丢弃
    }
    if (g_dispatchDepth > 0) {
        // 同线程重入：拒绝分发（不崩溃、不改引擎状态），并记诊断
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "host callback re-entry: log dispatch suppressed");
        return XN_OK;
    }
    g_dispatchDepth++;
    cb.log(level, msg, cb.user);
    g_dispatchDepth--;
    return XN_OK;
}

// ── 询问宿主是否已请求取消（取消检查点的实现落点）──────────────────────────
XnStatus XnHost_IsCancelRequested(int32_t* outRequested)
{
    if (outRequested == nullptr) {
        return XN_BAD_PARAM;
    }
    XnHostCallbacks cb{};
    sLoadSnapshot(&cb);
    if (cb.cancel == nullptr) {
        *outRequested = 0;                          // 不可取消不是错误
        return XN_OK;
    }
    if (g_dispatchDepth > 0) {
        // 同线程重入：返回"未取消"（宁可多算，不可因重入误杀一次正常加工）
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "host callback re-entry: cancel query suppressed");
        *outRequested = 0;
        return XN_OK;
    }
    g_dispatchDepth++;
    const int32_t requested = cb.cancel(cb.user);
    g_dispatchDepth--;
    *outRequested = (requested != 0) ? 1 : 0;
    return XN_OK;
}
