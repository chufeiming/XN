/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Defeature.cpp
 *  模块:   geomprep（L4 几何准备） / defeature（工艺去特征）
 *  职责:   按刀具有效半径判定不可加工特征，承载不可达报告与所需最小刀具半径
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层是"工艺可达性"的执行者，不是几何简化的执行者**（《04 篇》§2.1 核心
 *      裁决）。零件 B-Rep 是 L9 仿真比对、L11 加工报表与 G6 门禁的**验收基准**，
 *      故本层**一个字都不改零件几何**：它只产出"此处必然欠切"的判定结果。
 *      因此本文件的输出是**判定记录**，不是简化后的新体。
 *
 *      **判据是纯算术，几何是唯一的外部依赖**：判定表（《04 篇》§2.2）的六条
 *      判据（内圆角 / 外圆角 / 台阶 / 窄槽 / 深径比 / 薄壁）全部只依赖两个量——
 *      特征的量化尺寸与刀具有效半径。判据部分由 sJudgeRec 完整实现，**不依赖
 *      任何几何内核**；真正的几何依赖只有一处：把零件的面与边识别成带量化
 *      尺寸的特征清单（sCollectFeatures）。这一拆分是本文件的核心设计：几何
 *      缺席时，判据逻辑仍可被逐条复核，而不会连坐成"整层掏空"。
 *
 *      **容差只有一个来源**（《04 篇》§3.3）：`tolEff` 取自 XK 的有效容差，
 *      本层**只消费、不自行计算**。故 sResolveTolEff 在无 XK 的构型下返回
 *      `XN_NOT_IMPLEMENTED`——**不**用臆造的容差填出参（那会让"换精度设置后
 *      报告仍可复现"这条纪律形同虚设）。
 *
 *      **诚实桩原则（本组最关键的纪律）**：本工程以 `-DXN_WITH_XK=OFF` 构建，
 *      XK 的面遍历、圆角识别与精确量测**不可用**。凡必须做真实几何运算的入口
 *      一律返回 `XN_NOT_IMPLEMENTED`（Core 段、MILD 级），并在下段逐条登记缺
 *      哪一块能力、接上 XK 后要做什么。**绝不**用假坐标 / 随机数 / 臆造清单
 *      糊过去：几何准备未完成却报成功，会让上层以为可以出刀路。
 *
 *      **XK 能力缺口清单**（本文件涉及，逐条对应《04 篇》）：
 *        ① `XnDefeat_Analyze`：缺 **XK 的面/边遍历与特征识别**（内圆角半径、
 *           台阶高、窄槽宽、薄壁厚、深径比）+ **XK 的有效容差**。其余三档
 *           判据的算术与本层的记录承载均已就绪，接上 XK 后只需补这两块。
 *
 *      **契约缺口登记**（如实登记，不在实现里偷偷绕过）：
 *        ① 实体表类别表（`Store.h` 的 `XnStoreClass`）没有"去特征判定"一类，
 *           故本实体与几何集合共用 `XN_STORE_GEOMSET` 槽位，载荷自带魔数区分
 *           （同 `Tool.cpp` 的"刀具与刀具库同槽位、载荷带判别标签"先例）。魔数
 *           常量在本组两个实现文件中各持一份（本组不新增内部共享头）——**待裁**。
 *        ② `A_p_min` 的引擎默认值未在任何冻结契约或设计文档中给出，本实现取
 *           0.5mm 作工程默认值（台阶判据与余量分配共用）——**待裁**。
 *        ③ 外圆角判据《04 篇》§2.2 写的是 `ρ < r_edge_min`，但 `XnDefeatOpts`
 *           无 `r_edge_min` 字段，本实现以 `minFeatRadius` 兼任锐边保留下限
 *           ——**待裁**（应追加独立字段并提 `structSize`）。
 *        ④ 记录字段 `reqREff` 的头文件措辞是"所需的**最小**刀具半径"，而几何
 *           语义上它是"该特征允许的**最大**刀具半径"（刀具半径越大越进不去）。
 *           本实现按后者取值并据此判定可达性——**待裁**（措辞与语义二选一）。
 *        ⑤ 深径比记录的 `size` 量纲是比值 `h/w`（无量纲），与其余五类的长度
 *           量纲不同——**待裁**（应另设字段承载比值）。
 *        ⑥ **逐条判定日志无公共读出口（rev2 登记）**：`keepLog != 0` 时日志区随
 *           判定实体一次性分配（定容、不引入动态内存），逐条判定按序写入
 *           （与记录同序、一一对应），"审计决定"另发一条诊断（诊断通道面向开发
 *           与审计）。但**公共头没有读取该日志的入口**（`XnDefeat_AskRecs` 只给
 *           `XnDefeatRec`）⇒ 轨迹**留存在实体载荷内**，宿主当前只能看到"已启用"
 *           这条诊断。**待裁**（须公共头裁决，本组无权改公共头）：追加
 *           `XnDefeat_AskLogs(h, buf, cap, n)`（只追加 ⇒ ABI 不破），或给
 *           `XnDefeatRec` 增一个"判决"字段（改 ABI ⇒ 版本递增）。**反向风险**：
 *           在读出口补上之前，日志区只增内存不增信息量（占用：2048 条 × 40 B
 *           = 80 KiB / 实体，仅在调用方显式要求时才有）。
 *------------------------------------------------------------------------------
 *  依赖:   core/diag、core/handle、core/status、core/store、core/thread、
 *          math/pos、tool/tool、geomprep/defeature、geomprep/geomset
 *  导出:   XnDefeat_Analyze、XnDefeat_Ask、XnDefeat_AskRecs、XnDefeat_CheckTool、
 *          XnDefeat_Delete
 *  不变量: 记录下标 elem ∈ [-1, 判定体的面数)；size > 0；
 *          report->tolEff 与全部 rec[i].tolEff 相等；
 *          report->minFeatRadius >= report->toolREff（判据不得宽于刀具能力）；
 *          `keepLog == 0` ⇒ 日志区不存在（`payload->logs == nullptr`、nLog = 0）
 *          且不发诊断；`keepLog != 0` ⇒ 日志条数与记录条数一一对应且同序；
 *          失败路径不改写调用方出参（XN_OVERFLOW 除外，它必须写需求数）
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（W20b 实现组：判据表与记录承载完整实现，
 *                    几何采集与有效容差按诚实桩原则降级）
 *      2026-10-20  rev2  **`keepLog` 兑现**（D-61 死选项组 W43）：逐条判定日志
 *                    真的被消费——非 0 时日志区随判定实体一次性分配（定容、无动态
 *                    内存）、逐条判定按序写入（与记录同序一一对应），并发一条
 *                    审计诊断；关闭时日志区根本不存在（占用可观测）。公共头无
 *                    读出口一事如实登记为待裁（见说明段缺口 ⑥）。
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomSet.h"

#include <math.h>

namespace {

// ── 载荷判别魔数（与几何集合载荷区分，见文件头缺口 ①）─────────────────────
//
// 用 64 位魔数而非 32 位标签：两个实现文件各持一份常量，无需新增内部共享头，
// 而碰撞概率可忽略——标签若撞上，载荷布局会被误读，后果是随机越界。
constexpr int64_t kDefeatMagic = 0x584E5F4446454154LL;  ///< "XN_DFEAT"

// ── 记录数组定容 ──────────────────────────────────────────────────────────
//
// 实体载荷由实体表一次性分配（无单个释放），故记录数在**建实体前**不可知，
// 只能取定容。超限按头契约报 `XN_OOM`（"记录数组超出 Arena 配额"）。
// 2048 条覆盖绝大多数零件的特征数；百万面件的特征数可能超出，届时报 OOM
// 而非截断——截断会让报告"少判了几百处不可达"（漏检级错误）。
constexpr int32_t kDefeatMaxRecs = 2048;  ///< 记录数组容量（元素数）

// ── 逐条判定日志容量（`keepLog != 0` 时才分配）──────────────────────────────
//
// 日志与记录**一一对应**（同一特征、同一次判定）⇒ 容量取记录容量。日志区是
// **载荷尾部的定容区**（同一次实体分配内，不另开分配、不引入动态内存）⇒
// `keepLog` 关闭时该区**根本不存在**（载荷字节数不同 ⇒ 占用可观测）。
constexpr int32_t kDefeatMaxLogs = 2048;  ///< 逐条判定日志容量（元素数）

// ── 引擎默认判据（《04 篇》§2.2 的工程默认值）──────────────────────────
constexpr double kDefaultApMin = 0.5;        ///< 引擎默认最小切深 A_p_min（mm）
constexpr double kDefaultSlenderMax = 5.0;   ///< 引擎默认深径比上限（《04 篇》§2.2）

// ── 判定结论（三值，与"不可达 / 不可分层"两类计数对应）────────────────────
constexpr int32_t kJudgeReachable   = 0;  ///< 可达：正常出刀路
constexpr int32_t kJudgeUnreachable = 1;  ///< 不可达：刀路必然欠切
constexpr int32_t kJudgeUnlayerable = 2;  ///< 不可分层：该层与相邻层合并

// ── 判定实体载荷：汇总视图 + 定容记录数组（+ 可选的逐条判定日志）────────────

/// 逐条判定日志条目（`keepLog != 0` 时保留；**可审计**）。
///
/// 记录数组（`XnDefeatRec`）给出的是"**判了什么**"（特征类别 / 尺寸 / 所需刀半径），
/// 而"**判成了什么**"（可达 / 不可达 / 不可分层）此前只进了汇总计数、**逐条判据
/// 无处可查**——审计者无法回答"第 37 处特征为什么被判不可达"。本条目补上这一段
/// 判决轨迹（与记录**同序**，一一对应）。
typedef struct XnDefeatLogEntry {
    int32_t elem;      ///< 定位下标（判定体的面序；-1 = 不可定位）
    int32_t kind;      ///< 特征类别（`XnUnreachKind` 的值）
    int32_t verdict;   ///< 判定结论（0 可达 / 1 不可达 / 2 不可分层）
    int32_t reserved0; ///< 显式填充（保持 8 字节对齐）
    double  size;      ///< 量化值（mm）
    double  reqREff;   ///< 加工该特征所需的最小刀具半径（mm）
    double  tolEff;    ///< 判定所用有效容差（mm）
} XnDefeatLogEntry;

typedef struct XnDefeatPayload {
    int64_t        magic;                 ///< 载荷魔数（与几何集合载荷区分）
    int32_t        nRec;                  ///< 记录数
    int32_t        nLog;                  ///< 逐条判定日志条数（`keepLog` 关闭时恒 0）
    int32_t        reserved0;             ///< 显式填充（保持 8 字节对齐）
    XnDefeatReport report;                ///< 汇总视图（值拷贝）
    XnDefeatRec    recs[kDefeatMaxRecs];  ///< 记录数组（借用视图，随实体存活）
    XnDefeatLogEntry* logs;               ///< 逐条判定日志（指向载荷尾部的定容区；可空）
} XnDefeatPayload;

// ── 生效判据（把可空 / <= 0 的选项解析成一组确定的数）────────────────────
typedef struct XnDefeatEff {
    double toolREff;      ///< 生效刀具有效半径 R_eff（mm）
    double minFeatRadius; ///< 生效最小特征半径判据（mm）
    double apMin;         ///< 生效最小切深 A_p_min（mm）
    double slenderMax;    ///< 生效深径比上限（无量纲）
} XnDefeatEff;

// ── 几何扫描产物（特征条数 + 参与判定的面数）──────────────────────────────
typedef struct XnDefeatScan {
    int32_t nFace;  ///< 参与判定的面数
    int32_t nRec;   ///< 采集到的特征条数
} XnDefeatScan;

// ── 解析调用线程绑定的分区，并与请求的分区号比对 ─────────────────────────
//
// 引擎不设全局上下文注册表，故"分区号 → 分区对象"的唯一公共路径是当前线程的
// 绑定关系（实体表本就要求调用线程已绑定该分区）。跨区引用在此拦下。
XnStatus sResolvePartition(int32_t part, XnPartition** out)
{
    XnPartition* current = nullptr;
    XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                       // 线程未绑定分区：先绑定再建实体
    }
    int32_t id = -1;
    st = XnThread_PartitionId(current, &id);
    if (st != XN_OK) {
        return st;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;                // 跨区引用：唯一拦截点在此
    }
    *out = current;
    return XN_OK;
}

// ── 取当前线程绑定的分区（供无分区号形参的入口反查）──────────────────────
XnStatus sCurrentPartition(XnPartition** out)
{
    XnPartition* current = nullptr;
    const XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                       // 未绑定分区：无从解析句柄
    }
    *out = current;
    return XN_OK;
}

// ── 句柄 → 判定载荷（世代 + 分区 + 类别 + 魔数四道校验）──────────────────
XnStatus sLookupDefeat(XnPartition* partition, XnHandle h, XnDefeatPayload** out)
{
    void* raw = nullptr;
    XnStatus st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;                                 // 悬垂 ⇒ XN_STALE_HANDLE
    }
    XnStoreClass cls = XN_STORE_NONE;
    st = XnStore_ClassOf(partition, h, &cls);
    if (st != XN_OK) {
        return st;
    }
    if (cls != XN_STORE_GEOMSET) {
        return XN_BAD_PARAM;                       // 句柄不是本类槽位上的实体
    }
    XnDefeatPayload* payload = static_cast<XnDefeatPayload*>(raw);
    if (payload->magic != kDefeatMagic) {
        return XN_BAD_PARAM;                       // 句柄是几何集合实体，不是判定实体
    }
    *out = payload;
    return XN_OK;
}

// ── 解析生效判据（可空 / <= 0 ⇒ 取默认；不自动修正非法值）───────────────
XnStatus sResolveOpts(const XnDefeatOpts* opts, XnDefeatEff* out)
{
    if (!isfinite(opts->toolREff) || opts->toolREff <= 0.0) {
        return XN_BAD_PARAM;                       // 判据必须给出正的刀具有效半径
    }
    out->toolREff = opts->toolREff;
    if (opts->minFeatRadius > 0.0) {
        if (!isfinite(opts->minFeatRadius)) {
            return XN_BAD_PARAM;
        }
        if (opts->minFeatRadius < opts->toolREff) {
            return XN_BAD_PARAM;                   // 判据不得宽于刀具能力
        }
        out->minFeatRadius = opts->minFeatRadius;
    } else {
        out->minFeatRadius = opts->toolREff;       // 零留量：判据 = 刀具有效半径
    }
    if (opts->apMin > 0.0) {
        if (!isfinite(opts->apMin)) {
            return XN_BAD_PARAM;
        }
        out->apMin = opts->apMin;
    } else {
        out->apMin = kDefaultApMin;
    }
    if (opts->slenderMax > 0.0) {
        if (!isfinite(opts->slenderMax)) {
            return XN_BAD_PARAM;
        }
        out->slenderMax = opts->slenderMax;
    } else {
        out->slenderMax = kDefaultSlenderMax;
    }
    return XN_OK;
}

// ── 取本轮判定所用的有效容差（**唯一来源：XK 的有效容差**）───────────────
//
// 《04 篇》§3.3：容差只有一个来源，层内不得自行计算。有效容差由 XK 的容差
// 算子给出（全局与局部取 max，fuzzy 再乘系数）。本工程未接入 XK，故此处
// 如实降级——**不**用臆造值填出参。
XnStatus sResolveTolEff(double* outTolEff)
{
    (void)outTolEff;
    return XN_NOT_IMPLEMENTED;                    // 缺 XK 的有效容差算子
}

// ── 采集判定体的特征清单（**唯一的几何依赖环节**）────────────────────────
//
// 接上 XK 后要做的事：
//   ① 遍历判定体的面与边，识别内圆角 / 外圆角 / 台阶 / 窄槽 / 深径比 / 薄壁；
//   ② 为每条特征给出量化尺寸（ρ / h / w / t / 深径比）、定位面下标与代表点；
//   ③ 输出按面下标升序（确定性优先，《00 篇》P6：同一输入必得同一记录集）。
// 判据本身在 sJudgeRec——那部分是纯算术，与 XK 无关，已完整实现。
XnStatus sCollectFeatures(XnHandle body, const XnDefeatEff& eff,
                          XnDefeatRec* recs, int32_t cap, XnDefeatScan* out)
{
    (void)body;
    (void)eff;
    (void)recs;
    (void)cap;
    (void)out;
    return XN_NOT_IMPLEMENTED;                    // 缺 XK 的面遍历与特征识别
}

// ── 判定单条特征（《04 篇》§2.2 判定表；纯算术，不依赖几何内核）─────────
//
// 入参 rec 已带 kind / size / elem / at；本函数补齐 reqREff 与 tolEff，
// 并给出结论。判定一律在有效容差内进行：临界值按容差让开，避免浮点末位
// 差异把同一特征判成"可达"或"不可达"两种结论。
int32_t sJudgeRec(XnDefeatRec* rec, const XnDefeatEff& eff, double tolEff)
{
    rec->tolEff = tolEff;
    rec->reqREff = 0.0;
    switch (rec->kind) {
    case XN_UNREACH_INFILLET:
        // 内圆角：刀具半径必须 <= 圆角半径 ρ，否则刀具进不去
        rec->reqREff = rec->size;
        return (rec->size < eff.minFeatRadius - tolEff) ? kJudgeUnreachable
                                                         : kJudgeReachable;
    case XN_UNREACH_OUTFILLET:
        // 外圆角：锐边保留下限（缺口 ③：以 minFeatRadius 兼任）
        rec->reqREff = rec->size;
        return (rec->size < eff.minFeatRadius - tolEff) ? kJudgeUnreachable
                                                         : kJudgeReachable;
    case XN_UNREACH_STEP:
        // 台阶：约束是切深而非刀半径；低于最小切深即不可分层（颤振源）
        rec->reqREff = 0.0;
        return (rec->size < eff.apMin - tolEff) ? kJudgeUnlayerable
                                                 : kJudgeReachable;
    case XN_UNREACH_SLOT:
        // 窄槽：刀具直径必须 <= 槽宽 w
        rec->reqREff = 0.5 * rec->size;
        return (rec->size < 2.0 * eff.toolREff - tolEff) ? kJudgeUnreachable
                                                         : kJudgeReachable;
    case XN_UNREACH_SLENDER:
        // 深径比：size 承载比值 h/w（缺口 ⑤）
        rec->reqREff = eff.slenderMax;
        return (rec->size > eff.slenderMax + tolEff) ? kJudgeUnreachable
                                                      : kJudgeReachable;
    case XN_UNREACH_THINWALL:
        // 薄壁：两侧不可同时加工 ⇒ 刀半径 <= 壁厚的一半
        rec->reqREff = 0.5 * rec->size;
        return (rec->size < 2.0 * eff.toolREff - tolEff) ? kJudgeUnreachable
                                                         : kJudgeReachable;
    case XN_UNREACH_NONE:
    default:
        return kJudgeReachable;                    // 哨兵不是有效记录
    }
}

}  // namespace

// ── 执行工艺去特征判定，建判定实体 ───────────────────────────────────────
extern "C" XnStatus XnDefeat_Analyze(int32_t part, XnHandle body,
                                    const XnDefeatOpts* opts, XnHandle* out)
{
    if (opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnDefeatOpts))) {
        return XN_BAD_PARAM;                       // 绝不静默按旧布局解释
    }
    if (part < 0) {
        return XN_BAD_PARAM;                       // 分区号非负
    }
    XnPartition* partition = nullptr;
    XnStatus st = sResolvePartition(part, &partition);
    if (st != XN_OK) {
        return st;
    }
    // 判定体必须仍然活着：悬垂 ⇒ XN_STALE_HANDLE，跨区 ⇒ XN_WRONG_PARTITION
    void* bodyRaw = nullptr;
    st = XnStore_Lookup(partition, body, &bodyRaw);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatEff eff = XnDefeatEff{};
    st = sResolveOpts(opts, &eff);
    if (st != XN_OK) {
        return st;
    }
    // ── **逐条判定日志（`keepLog`）真的被消费**（rev2，D-61 死选项组）──────
    //
    // 头注："非 0 = 保留逐条判定日志（可审计，默认关）"。此前该字段**只被写、
    // 从不被读** ⇒ 调用方承诺"要审计轨迹"却拿不到任何轨迹。本层据此：
    // ① **审计决定入库**：非 0 时发一条诊断（诊断通道是"面向开发与审计"的结构化
    //    记录通道，见 `Core/Diag.h` 文件头）⇒ 宿主可观测"逐条判定日志已启用"；
    // ② **轨迹落进本层已有的簿记**：日志区随判定实体**一次性分配**（定容，不引入
    //    动态内存），逐条判定时按序写入（与记录同序、一一对应）⇒ 审计者可查
    //    "第 i 条特征判成了什么"；③ `keepLog == 0` 时日志区**根本不存在**
    //    （载荷字节数更小 ⇒ 占用可观测），且不发诊断。
    const int32_t keepLog = opts->keepLog;
    if (keepLog != 0) {
        XnDiag_Record(XN_DIAG_INFO, XN_OK,
                      "去特征判定：逐条判定日志已启用（keepLog != 0）");
    }
    // 有效容差：唯一来源是 XK。取不到即如实降级，**不建实体**——
    // 建了又废会留下一个语义空洞的判定实体，且实体表的载荷不归还。
    double tolEff = 0.0;
    st = sResolveTolEff(&tolEff);
    if (st != XN_OK) {
        return st;
    }
    // 建实体：载荷一次性分配（定容记录数组 + 可选的定容日志区）
    const int32_t logCap = (keepLog != 0) ? kDefeatMaxLogs : 0;
    const int64_t logBytes = static_cast<int64_t>(logCap) *
                             static_cast<int64_t>(sizeof(XnDefeatLogEntry));
    const int64_t payloadBytes = static_cast<int64_t>(sizeof(XnDefeatPayload)) + logBytes;
    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(partition, XN_STORE_GEOMSET, payloadBytes, &h);
    if (st != XN_OK) {
        return st;                                 // 配额不足 ⇒ XN_OOM
    }
    void* raw = nullptr;
    st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = static_cast<XnDefeatPayload*>(raw);
    payload->magic  = kDefeatMagic;
    payload->nRec   = 0;
    payload->nLog   = 0;
    payload->logs   = (logCap > 0)
        ? reinterpret_cast<XnDefeatLogEntry*>(reinterpret_cast<char*>(raw) +
                                              sizeof(XnDefeatPayload))
        : nullptr;
    payload->report = XnDefeatReport{};
    payload->report.structSize    = static_cast<int32_t>(sizeof(XnDefeatReport));
    payload->report.fault         = XN_PREPFAULT_OK;
    payload->report.body          = body;
    payload->report.tolEff        = tolEff;
    payload->report.toolREff      = eff.toolREff;
    payload->report.minFeatRadius = eff.minFeatRadius;

    // 采集特征清单（几何依赖环节）
    XnDefeatScan scan = XnDefeatScan{};
    st = sCollectFeatures(body, eff, payload->recs, kDefeatMaxRecs, &scan);
    if (st != XN_OK) {
        (void)XnStore_Destroy(partition, h);       // 回收槽位，不留空洞实体
        return st;
    }
    if (scan.nRec < 0 || scan.nRec > kDefeatMaxRecs) {
        (void)XnStore_Destroy(partition, h);
        return XN_OOM;                             // 记录数组超出配额
    }
    // 逐条判定（按索引升序，确定性遍历）
    int32_t nUnreach = 0;
    int32_t nUnlayerable = 0;
    for (int32_t i = 0; i < scan.nRec; ++i) {
        const int32_t verdict = sJudgeRec(&payload->recs[i], eff, tolEff);
        if (verdict == kJudgeUnreachable) {
            ++nUnreach;
        } else if (verdict == kJudgeUnlayerable) {
            ++nUnlayerable;
        }
        // 逐条判定日志（`keepLog != 0` 时才有日志区）：与记录**同序、一一对应**，
        // 补上"判成了什么"这段判决轨迹（记录本身只给"判了什么"）。
        if (payload->logs != nullptr) {
            XnDefeatLogEntry* entry = &payload->logs[i];
            entry->elem      = payload->recs[i].elem;
            entry->kind      = static_cast<int32_t>(payload->recs[i].kind);
            entry->verdict   = verdict;
            entry->reserved0 = 0;
            entry->size      = payload->recs[i].size;
            entry->reqREff   = payload->recs[i].reqREff;
            entry->tolEff    = payload->recs[i].tolEff;
            payload->nLog    = i + 1;
        }
    }
    payload->nRec                 = scan.nRec;
    payload->report.nRec          = scan.nRec;
    payload->report.nUnreach      = nUnreach;
    payload->report.nUnlayerable  = nUnlayerable;
    payload->report.nFace         = scan.nFace;

    *out = h;
    return XN_OK;
}

// ── 读取去特征判定汇总 ───────────────────────────────────────────────────
extern "C" XnStatus XnDefeat_Ask(XnHandle h, XnDefeatReport* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnDefeatReport))) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    *out = payload->report;                        // 值拷贝（无指针成员）
    return XN_OK;
}

// ── 取判定记录清单（两段式）─────────────────────────────────────────────
extern "C" XnStatus XnDefeat_AskRecs(XnHandle h, XnDefeatRec* buf, int32_t cap,
                                    int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;                       // 有容量却无缓冲：调用方写错了
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;                                 // 失败不写 *n（17 篇 §3.1 主表）
    }
    const int32_t need = payload->nRec;
    if (cap < need) {
        *n = need;                                 // 溢出必须写需求数
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < need; ++i) {
        buf[i] = payload->recs[i];
    }
    *n = need;
    return XN_OK;
}

// ── 校核给定刀具能否加工该判定所覆盖的特征 ─────────────────────────────
extern "C" XnStatus XnDefeat_CheckTool(XnHandle h, XnHandle tool)
{
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    // 刀具的"有效角半径"由 L2 拥有（磨损计入径向膨胀），本层**不重算**——
    // 各层各算一份是同一判据分散到 N 份的典型（《00 篇》P3 要防的事）。
    const XnStatus chk = XnTool_CheckFeature(tool, payload->report.minFeatRadius);
    if (chk == XN_OK || chk == XN_PREP_TOO_FINE) {
        return chk;                                // 段归属与刀具库保持一致
    }
    if (chk == XN_STALE_HANDLE) {
        return XN_TOOL_FAULT;                      // 头契约：刀具句柄悬空 ⇒ TOOL 段
    }
    return chk;
}

// ── 删除去特征判定实体 ───────────────────────────────────────────────────
extern "C" XnStatus XnDefeat_Delete(XnHandle h)
{
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    // 不级联：本实体只是判定结果，删除它不影响零件几何
    return XnStore_Destroy(partition, h);
}
