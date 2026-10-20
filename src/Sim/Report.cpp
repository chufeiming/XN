/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Report.cpp
 *  模块:   sim（L9 仿真与验证） / report（仿真报告聚合与序列化）
 *  职责:   碰撞 / 工时 / 材料结果的聚合、可定位问题清单、覆盖披露与确定性文本
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **门面是聚合入口，本文件是内部结构**（`Sim.h` 冻结在先）。聚合的产物
 *      是 `XnSimReportDetail`：它比门面的 `XnSimReport` 完整得多——装得下问题
 *      清单、装得下"检了什么"的覆盖披露、装得下空切。投影是有损的，丢失的字段
 *      在 detail 形态里仍在。
 *
 *      **"没检"必须与"检过且没问题"在报告里可区分**。碰撞模块的覆盖披露
 *      （`coverage` 与 `skips`）**原样进入报告**：主轴头未建模时，报告会写
 *      "主轴头：已跳过（外形未建模）"，而不是让一行"主轴头碰撞：0"看起来像
 *      "查过了，没事"。后者与消毒器假绿同源。
 *
 *      **"未提供"与"零"必须可区分**（本层最重要的纪律）：三路结果各自可空，
 *      缺哪一路，报告就少哪一路，并在相应段落显示"未提供"——**不**用零值
 *      顶替（零值会被读成"检过了、没问题"）。本层的编码方式是**子结构的
 *      `structSize` 留 0**（未提供的子结果不写 `structSize`），序列化文本里
 *      写 `unprovided` 而不是 0（口径见文件头缺口 ①）。
 *
 *      **检出问题 ≠ 执行失败**（全局铁律）：过切 / 碰撞 / 空切 / 刀具过载都
 *      是"**成功执行并告警**"——仿真跑完了，发现过切，通过**问题记录**披露。
 *      绝不能把"检测到过切"报成 `XN_SIM_FAULT`。本层唯一会置 `fault` 的
 *      情形是"结果不完整"（清单截断 / 子模块自报失败），而截断的返回码**仍
 *      是成功**（与 `XnSimOpts.capHits` 的语义一致）。
 *
 *      **报告必须可定位，否则使用者无法据此改参数**。问题记录逐条带
 *      `moveIndex` + 位置 + 量值 + 单位 + 处置等级：只给"共 37 处过切"的
 *      使用者只能重跑一遍；给出"第 1234 个 Move、坐标 (12.5, -3.0, 8.25)、
 *      过切 0.42 mm"的使用者能直接去改那一刀。
 *
 *      **可序列化形态取确定性文本**（供 UI 消费、供归档、供 CI 比对）：行序、
 *      字段序与数值格式都是契约，故同一份仿真结果的两次序列化**逐字节相同**。
 *      数值格式**不经 printf**（不受 locale 影响），采用定点十进制、**半值
 *      远离零**的四舍五入（与 `Post/NcWriter.h` 的确定性纪律同源）。文本里的
 *      分类名一律是**稳定 ASCII 记号**（`clash_holder` 这类）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **"未提供"的编码方式未在冻结头写死**：`XnSimReportDetail` 的三个
 *         子结果（`clash` / `time` / `material`）都是**按值内嵌**的结构，本
 *         实现取"**子结构的 `structSize` 留 0**"表示未提供（提供了就写入真
 *         实的 `structSize`）。这不改动任何字段布局，也不新增 ABI。待裁：把
 *         该编码写进冻结头，否则各实现对"未提供"的读法可能不同。
 *      ② **门面的 `XnSimReport` 无"未提供"标志位**：投影时未提供的子结果
 *         只能写 0。本实现用门面的 `nSkipped`（"因能力缺失而未执行的检查
 *         项数；> 0 ⇒ 报告不完整"）承担披露：未提供的路数 + 碰撞模块自报
 *         的跳过组件数。**要区分"未磨损"与"不可估算"，须读 detail 形态。**
 *      ③ **命中 → 问题分类的映射未在冻结头写死**：`XnSimHit` 分"部位"与
 *         "对象"两轴，而 `XnSimIssueKind` 是单轴。本实现的规则是"**对象为
 *         夹具 ⇒ 夹具干涉**（不论命中部位），否则按部位映射"。理由：夹具
 *         干涉的后果由对象决定（夹具撞坏 = 事故级后果），而刃口/刃侧的过切
 *         才是设计留量问题。待裁：把映射表写进冻结头。
 *      ④ **空切问题记录的量值单位**：工时模块的定位记录（`XnSimTimeIssue`）
 *         只带**长度**（mm），不带该段工时。本层据实按 `XN_MEASURE_LENGTH`
 *         报，**不**用总空切工时去伪造逐条时间；总空切工时见工时段的
 *         `airCutTimeSec`。
 *      ⑤ **截断时的计数口径**：`nGouge` / `nClash` / `nAirCut` 只覆盖
 *         **已写入**的问题记录——否则会违反冻结头的不变式"`nGouge` +
 *         `nClash` + `nAirCut` <= `nIssues`"。真实总数须读 `clash.nHitsTotal`
 *         并**先判 `fault`**（截断时 `fault = XN_SIM_MEMORY`）。
 *      ⑥ **过载问题记录**：材料统计给出寿命消耗 > 1 时，本层补一条
 *         `XN_ISSUE_OVERLOAD` 记录（量值单位为比例）。冻结头未规定该记录
 *         的存在与否——本实现补上，因为"检出过载"若只躺在一个数字里，上层
 *         很容易在聚合时把它丢掉。
 *      ⑦ **四个子结果此前"写而不读"（rev2 关闭）**：`issues` / `clash` / `time` /
 *         `material` 四个**内嵌子结构**原先只在聚合时**写入**，序列化时逐字段
 *         零散取用（`rep->clash.maxHeadDepth` 之类）——**整节从未被当作一节
 *         消费**，"报告分节"只是文本上的分段，结构上并无分节。rev2 把序列化
 *         改为**分节渲染**：四个子结果各自由一个"整段读出"的渲染函数承担
 *         （`sRenderClashSection` / `sRenderTimeSection` /
 *         `sRenderMaterialSection` / `sRenderIssuesSection`）⇒ 每一节都真的
 *         被读出，且"未提供"只写一行、零值行不写（假绿禁令）仍是硬约束。
 *         **行序与字段序一字未改** ⇒ 同一份报告的两次序列化仍**逐字节相同**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、sim/sim、sim/clash、sim/time、sim/material、
 *           sim/report
 *  导出:   XnSimReport_Build、XnSimReport_Serialize、XnSimReport_ToFacade、
 *          XnSimReport_IssueText、XnSimReport_MeasureText、XnSimReport_TargetText
 *  不变量: `nIssues` == 问题清单中的有效条数；
 *          `nGouge` + `nClash` + `nAirCut` <= `nIssues`；
 *          门面投影后 `XnSimReport.nHits` == `nGouge` + `nClash`；
 *          同一份报告的两次序列化**逐字节相同**
 *  线程:   ctx-confined（只读各模块结果；聚合本身不修改输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（L9 仿真实现组：报告聚合 / 覆盖披露 / 确定性文本）
 *      2026-10-20  rev2  **分节渲染**（D-50 派工）：`issues` / `clash` / `time` /
 *                      `material` 四个子结果改为**整段读出**后逐节渲染（原先只
 *                      写入、序列化时逐字段零散取用 ⇒ 结构上无"分节"）。
 *                      **行序与字段序不变**，两次序列化仍逐字节相同。
 *      2026-10-20  rev3  **W94（第三类浮点入参审计 / D-94 / D-102 ①）**：补
 *                      逐字段 `isfinite` 守卫（判据**只判非有限**、不夹值、不换
 *                      缺省；置于任何落笔之前 ⇒ 出参逐字节未改写，实测）：
 *                      ① `XnSimReport_Build`：命中数组（`depth` / `pt`）、最严重
 *                         空切记录数组（`magnitude` / `pt`）、材料段寿命消耗
 *                         （`toolLifeValid != 0` 时才判）⇒ 非有限 `XN_BAD_PARAM`；
 *                      ② `XnSimReport_ToFacade`：被投影的 7 个读点 ⇒ 非有限
 *                         `XN_BAD_PARAM`（门面无"不可估算"通道 ⇒ NaN 即静默 0）；
 *                      ③ `XnSimReport_Serialize`：**本层自产**的两项摘要量
 *                         （`maxGouge` / `maxClash`）⇒ 非有限 `XN_BAD_PARAM`。
 *                      **子结果里的非有限在文本面透传**（`nan` / `overflow`
 *                      显式可见）⇒ 不拒（不毁掉工时模块既定的"工时不可用"
 *                      披露契约）。既有判据与错误码**一字不动**。
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Time.h"
#include "XN/Sim/Material.h"
#include "XN/Sim/Report.h"

#include <cmath>
#include <math.h>

namespace {

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr int32_t kFixedLenDecimals = 3;        ///< 长度 / 时间 / 体积的小数位
constexpr int32_t kFixedRatioDecimals = 6;      ///< 比例的小数位

// ── 有限性判据（**只判非有限**；`0` / 负值都是合法量，不拒）──────────────────
//
// ⚠️ **判据只有一条**：`!std::isfinite(x)`。D-93：精确可表示量用**位模式硬判据**
// （0 容差）⇒ NaN 与 ±Inf 一律拒，**有限值（含 0 与负值）一个都不动**。
bool sFinite(double v)
{
    return std::isfinite(v);
}

/// 位置向量是否三分量全有限。
bool sVecFinite(const XnVec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}


// ── 问题清单写入器（**内部形态**）──────────────────────────────────────────
typedef struct XnSimIssueWriter {
    XnSimIssue* buf;   ///< 目标缓冲（**借用视图**；可空 = 只计数）
    int32_t cap;       ///< 容量（元素数）
    int32_t nWritten;  ///< 已写入条数
    int32_t nTotal;    ///< 产出的总条数（**不因容量截断**）
    int32_t nGouge;    ///< 已写入的过切类条数
    int32_t nClash;    ///< 已写入的碰撞类条数
    int32_t nAirCut;   ///< 已写入的空切条数
    double  maxGouge;  ///< 已写入的最大过切深度（mm）
    double  maxClash;  ///< 已写入的最大侵入量（mm）
} XnSimIssueWriter;

// ── 命中 → 问题分类（映射规则见文件头缺口 ③）───────────────────────────────
XnSimIssueKind sIssueKindOf(const XnSimHit& hit)
{
    if (hit.target == XN_SIM_FIXTURE) {
        return XN_ISSUE_CLASH_FIXTURE;  // 夹具干涉：后果由对象决定
    }
    switch (hit.kind) {
    case XN_HIT_CUTTING_EDGE:
        return XN_ISSUE_GOUGE_EDGE;
    case XN_HIT_FLANK:
        return XN_ISSUE_GOUGE_FLANK;
    case XN_HIT_HOLDER:
        return XN_ISSUE_CLASH_HOLDER;
    case XN_HIT_SPINDLE_HEAD:
        return XN_ISSUE_CLASH_HEAD;
    default:
        return XN_ISSUE_OTHER;
    }
}

// ── 问题分类 → 处置等级（`XN_DISP_*`）──────────────────────────────────────
int32_t sSeverityOf(XnSimIssueKind kind)
{
    switch (kind) {
    case XN_ISSUE_GOUGE_EDGE:
    case XN_ISSUE_GOUGE_FLANK:
        return XN_DISP_ACCEPT;    // 设计留量内的过切：可接受
    case XN_ISSUE_AIR_CUT:
        return XN_DISP_ACCEPT;    // 空切是工时浪费的诊断项，不是安全缺陷
    case XN_ISSUE_CLASH_HEAD:
        return XN_DISP_ACCIDENT;  // 主轴头碰撞：安全事故
    case XN_ISSUE_CLASH_HOLDER:
    case XN_ISSUE_CLASH_FIXTURE:
    case XN_ISSUE_OVERLOAD:
        return XN_DISP_REWORK;    // 须改刀路或改参数
    default:
        return XN_DISP_REWORK;    // 未登记分类：保守（须改）
    }
}

// ── 写入一条问题记录：容量不足时截断，但**总条数照实计数** ──────────────────
void sEmitIssue(XnSimIssueWriter* w, const XnSimIssue& issue)
{
    w->nTotal += 1;
    if (w->buf == nullptr || w->nWritten >= w->cap) {
        return;  // 截断：总条数已计数（供"需求数"披露）
    }
    w->buf[w->nWritten] = issue;
    w->nWritten += 1;
    if (issue.kind == XN_ISSUE_GOUGE_EDGE || issue.kind == XN_ISSUE_GOUGE_FLANK) {
        w->nGouge += 1;
        if (issue.magnitude > w->maxGouge) {
            w->maxGouge = issue.magnitude;
        }
    } else if (issue.kind == XN_ISSUE_CLASH_HOLDER ||
               issue.kind == XN_ISSUE_CLASH_HEAD ||
               issue.kind == XN_ISSUE_CLASH_FIXTURE) {
        w->nClash += 1;
        if (issue.magnitude > w->maxClash) {
            w->maxClash = issue.magnitude;
        }
    } else if (issue.kind == XN_ISSUE_AIR_CUT) {
        w->nAirCut += 1;
    }
}

// ── 文本接收端：计数模式（`buf == nullptr`）或写入模式 ────────────────────
typedef struct XnSimTextSink {
    char*   buf;  ///< 目标缓冲（NULL = 只计数）
    int32_t cap;  ///< 容量（含结尾 NUL）
    int32_t len;  ///< 已写字符数（不含结尾 NUL）
} XnSimTextSink;

// ── 写一个字符（计数模式只涨计数）────────────────────────────────────────
void sPutChar(XnSimTextSink* s, char c)
{
    if (s->buf != nullptr && s->len + 1 < s->cap) {
        s->buf[s->len] = c;
    }
    s->len += 1;
}

// ── 写一个字符串 ───────────────────────────────────────────────────────────
void sPutStr(XnSimTextSink* s, const char* str)
{
    while (*str != '\0') {
        sPutChar(s, *str);
        ++str;
    }
}

// ── 写一个十进制整数（**不经 printf**，不受 locale 影响）──────────────────
void sPutInt(XnSimTextSink* s, int64_t v)
{
    char tmp[24];
    int32_t n = 0;
    uint64_t u = 0;
    if (v < 0) {
        u = static_cast<uint64_t>(-(v + 1)) + 1u;
    } else {
        u = static_cast<uint64_t>(v);
    }
    do {
        tmp[n] = static_cast<char>('0' + static_cast<int32_t>(u % 10u));
        n += 1;
        u /= 10u;
    } while (u != 0u);
    if (v < 0) {
        sPutChar(s, '-');
    }
    while (n > 0) {
        n -= 1;
        sPutChar(s, tmp[n]);
    }
}

// ── 写一个定点十进制数（**半值远离零**的四舍五入；不经 printf）────────────
//
// 定点化分两步：整数部分取 `floor`，小数部分按 `decimals` 位定点取整。
// 这样小数部分永不溢出（恒 < 1），大数也不会因为 `× 10^decimals` 而失真。
void sPutFixed(XnSimTextSink* s, double v, int32_t decimals)
{
    if (v != v) {
        sPutStr(s, "nan");
        return;
    }
    const bool neg = (v < 0.0);
    const double a = neg ? -v : v;
    if (a > 9.0e18) {
        sPutStr(s, neg ? "-overflow" : "overflow");
        return;
    }
    double scale = 1.0;
    for (int32_t i = 0; i < decimals; ++i) {
        scale *= 10.0;
    }
    double ip = floor(a);
    double fp = a - ip;
    int64_t frac = static_cast<int64_t>(floor(fp * scale + 0.5));
    if (frac >= static_cast<int64_t>(scale)) {
        ip += 1.0;
        frac -= static_cast<int64_t>(scale);
    }
    if (neg && (ip > 0.0 || frac > 0)) {
        sPutChar(s, '-');
    }
    sPutInt(s, static_cast<int64_t>(ip));
    if (decimals <= 0) {
        return;
    }
    sPutChar(s, '.');
    int64_t div = static_cast<int64_t>(scale / 10.0);
    for (int32_t i = 0; i < decimals; ++i) {
        const int64_t digit = (frac / div) % 10;
        sPutChar(s, static_cast<char>('0' + static_cast<int32_t>(digit)));
        div /= 10;
    }
}

// ── 写一个 8 位十六进制（覆盖位用；定宽 ⇒ 逐字节可比对）────────────────────
void sPutHex(XnSimTextSink* s, uint32_t v)
{
    static const char kHex[] = "0123456789abcdef";
    sPutStr(s, "0x");
    for (int32_t i = 7; i >= 0; --i) {
        sPutChar(s, kHex[(v >> (i * 4)) & 0xFu]);
    }
}

// ── 写一行 `key=value` ─────────────────────────────────────────────────────
void sPutLine(XnSimTextSink* s, const char* key, const char* value)
{
    sPutStr(s, key);
    sPutChar(s, '=');
    sPutStr(s, value);
    sPutChar(s, '\n');
}

// ── 写一行 `key=整数` ──────────────────────────────────────────────────────
void sPutLineInt(XnSimTextSink* s, const char* key, int64_t v)
{
    sPutStr(s, key);
    sPutChar(s, '=');
    sPutInt(s, v);
    sPutChar(s, '\n');
}

// ── 写一行 `key=定点数` ────────────────────────────────────────────────────
void sPutLineFixed(XnSimTextSink* s, const char* key, double v, int32_t decimals)
{
    sPutStr(s, key);
    sPutChar(s, '=');
    sPutFixed(s, v, decimals);
    sPutChar(s, '\n');
}

// ── 失败分类的稳定 ASCII 记号 ─────────────────────────────────────────────
const char* sFaultText(XnSimFault fault)
{
    switch (fault) {
    case XN_SIM_OK:
        return "ok";
    case XN_SIM_BVH_FAIL:
        return "bvh_fail";
    case XN_SIM_MEMORY:
        return "memory";
    case XN_SIM_INPUT:
        return "input";
    case XN_SIM_OTHER:
        return "other";
    default:
        return "unknown";
    }
}

// ── "提供 / 未提供"的记号 ─────────────────────────────────────────────────
constexpr char kProvided[] = "provided";      ///< 该路结果已提供
constexpr char kUnprovided[] = "unprovided";  ///< 该路结果未提供（**不是 0**）

// ── 门面的 `nSkipped`：因能力缺失而**未执行**的检查项数 ───────────────────
//
// 口径：① 未提供的子结果各计 1（碰撞 / 工时 / 材料）；② 碰撞结果里被跳过的
// 组件各计 1（刃部 / 刀柄 / 主轴头；刃口与刃侧同属"刃部"，只计一次）。
int32_t sCountSkipped(const XnSimReportDetail* rep)
{
    int32_t n = 0;
    if (rep->clash.structSize == 0) {
        n += 1;
    }
    if (rep->time.structSize == 0) {
        n += 1;
    }
    if (rep->material.structSize == 0) {
        n += 1;
    }
    if (rep->clash.structSize != 0) {
        if (rep->clash.skips[XN_HIT_CUTTING_EDGE] != XN_CLASHSKIP_NONE ||
            rep->clash.skips[XN_HIT_FLANK] != XN_CLASHSKIP_NONE) {
            n += 1;  // 刃部（刃口与刃侧同属一个组件）
        }
        if (rep->clash.skips[XN_HIT_HOLDER] != XN_CLASHSKIP_NONE) {
            n += 1;
        }
        if (rep->clash.skips[XN_HIT_SPINDLE_HEAD] != XN_CLASHSKIP_NONE) {
            n += 1;
        }
    }
    return n;
}

// ── 渲染一段：**问题清单**（逐条可定位；行序 = 清单顺序，**契约**）──────────
//
// **整段读出**：清单结构（`XnSimIssueList`）是报告的一个**分节**，本层按分节
// 渲染——分节与结构一一对应，故清单的容量/条数/截断标志与逐条记录**同源**。
void sRenderIssuesSection(const XnSimIssueList* list, int32_t nIssues, XnSimTextSink* s)
{
    if (list == nullptr) {
        return;
    }
    const XnSimIssue* issues = list->issues;
    if (issues == nullptr) {
        return;
    }
    for (int32_t i = 0; i < nIssues; ++i) {
        const XnSimIssue& item = issues[i];
        sPutStr(s, "issue.");
        sPutInt(s, static_cast<int64_t>(i));
        sPutChar(s, '=');
        sPutStr(s, XnSimReport_IssueText(item.kind));
        sPutChar(s, '|');
        sPutStr(s, XnSimReport_TargetText(item.target));
        sPutChar(s, '|');
        sPutStr(s, XnSimReport_MeasureText(item.measure));
        sPutChar(s, '|');
        sPutInt(s, static_cast<int64_t>(item.severity));
        sPutChar(s, '|');
        sPutInt(s, static_cast<int64_t>(item.moveIndex));
        sPutChar(s, '|');
        sPutFixed(s, item.pt.x, kFixedLenDecimals);
        sPutChar(s, ',');
        sPutFixed(s, item.pt.y, kFixedLenDecimals);
        sPutChar(s, ',');
        sPutFixed(s, item.pt.z, kFixedLenDecimals);
        sPutChar(s, '|');
        sPutFixed(s, item.magnitude,
                  (item.measure == XN_MEASURE_RATIO) ? kFixedRatioDecimals
                                                    : kFixedLenDecimals);
        sPutChar(s, '\n');
    }
}

// ── 渲染一段：**碰撞结果**（覆盖披露原样写出；"未提供"只写一行）──────────
void sRenderClashSection(const XnSimClashResult* clash, XnSimTextSink* s)
{
    if (clash->structSize == 0) {
        sPutLine(s, "clash_state", kUnprovided);
        return;
    }
    sPutLine(s, "clash_state", kProvided);
    sPutLineInt(s, "clash_nhits", static_cast<int64_t>(clash->nHits));
    sPutLineInt(s, "clash_nhits_total", static_cast<int64_t>(clash->nHitsTotal));
    sPutLineInt(s, "clash_truncated", static_cast<int64_t>(clash->truncated));
    sPutStr(s, "clash_coverage=");
    sPutHex(s, clash->coverage);
    sPutChar(s, '\n');
    sPutLineInt(s, "clash_holder_skip_moves",
                static_cast<int64_t>(clash->nHolderSkipMoves));
    sPutLineInt(s, "clash_nojoint_moves", static_cast<int64_t>(clash->nNoJointMoves));
    sPutLineFixed(s, "clash_max_holder", clash->maxHolderDepth, kFixedLenDecimals);
    sPutLineFixed(s, "clash_max_head", clash->maxHeadDepth, kFixedLenDecimals);
    sPutLine(s, "clash_skip_edge", XnSimClash_SkipText(clash->skips[XN_HIT_CUTTING_EDGE]));
    sPutLine(s, "clash_skip_flank", XnSimClash_SkipText(clash->skips[XN_HIT_FLANK]));
    sPutLine(s, "clash_skip_holder", XnSimClash_SkipText(clash->skips[XN_HIT_HOLDER]));
    sPutLine(s, "clash_skip_head", XnSimClash_SkipText(clash->skips[XN_HIT_SPINDLE_HEAD]));
}

// ── 渲染一段：**工时分解**（"未提供"只写一行）─────────────────────────────
void sRenderTimeSection(const XnSimTimeBreakdown* time, XnSimTextSink* s)
{
    if (time->structSize == 0) {
        sPutLine(s, "time_state", kUnprovided);
        return;
    }
    sPutLine(s, "time_state", kProvided);
    sPutLineInt(s, "time_nmoves", static_cast<int64_t>(time->nMoves));
    sPutLineInt(s, "time_ncut", static_cast<int64_t>(time->nCutMoves));
    sPutLineInt(s, "time_nrapid", static_cast<int64_t>(time->nRapidMoves));
    sPutLineInt(s, "time_ndrill", static_cast<int64_t>(time->nDrillMoves));
    sPutLineInt(s, "time_ntoolchange", static_cast<int64_t>(time->nToolChanges));
    sPutLineInt(s, "time_norient", static_cast<int64_t>(time->nOrientEvents));
    sPutLineInt(s, "time_nsettle", static_cast<int64_t>(time->nSettleEvents));
    sPutLineInt(s, "time_nair", static_cast<int64_t>(time->nAirCutMoves));
    sPutLineInt(s, "time_ncapped", static_cast<int64_t>(time->nSpeedCapped));
    sPutLineInt(s, "time_ntopair", static_cast<int64_t>(time->nTopAirCut));
    sPutLineFixed(s, "time_cut_len", time->cutLength, kFixedLenDecimals);
    sPutLineFixed(s, "time_rapid_len", time->rapidLength, kFixedLenDecimals);
    sPutLineFixed(s, "time_cut_sec", time->cutTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "time_air_sec", time->airCutTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "time_material_cut_sec", time->materialCutTimeSec,
                  kFixedLenDecimals);
    sPutLineFixed(s, "time_rapid_sec", time->rapidTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "time_toolchange_sec", time->toolChangeTimeSec,
                  kFixedLenDecimals);
    sPutLineFixed(s, "time_orient_sec", time->orientTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "time_settle_sec", time->settleTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "time_total_sec", time->totalTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "time_min_feed", time->minActualFeed, kFixedLenDecimals);
    sPutLineFixed(s, "time_avg_feed", time->avgActualFeed, kFixedLenDecimals);
}

// ── 渲染一段：**材料统计**（口径不改，只改写法；寿命标志位一并写出）───────
void sRenderMaterialSection(const XnMaterialStat* material, XnSimTextSink* s)
{
    if (material->structSize == 0) {
        sPutLine(s, "material_state", kUnprovided);
        return;
    }
    sPutLine(s, "material_state", kProvided);
    sPutLineInt(s, "mat_ncut", static_cast<int64_t>(material->nCutMoves));
    sPutLineInt(s, "mat_nair", static_cast<int64_t>(material->nAirMoves));
    sPutLineInt(s, "mat_nairruns", static_cast<int64_t>(material->nAirRuns));
    sPutLineInt(s, "mat_toollife_valid",
                static_cast<int64_t>(material->toolLifeValid));
    sPutLineFixed(s, "mat_cut_vol", material->cutVolume, kFixedLenDecimals);
    sPutLineFixed(s, "mat_stock_vol", material->stockVolume, kFixedLenDecimals);
    sPutLineFixed(s, "mat_stock_total", material->stockTotal, kFixedLenDecimals);
    sPutLineFixed(s, "mat_util", material->utilization, kFixedRatioDecimals);
    sPutLineFixed(s, "mat_cut_len", material->cutLength, kFixedLenDecimals);
    sPutLineFixed(s, "mat_air_len", material->airLength, kFixedLenDecimals);
    sPutLineFixed(s, "mat_cut_sec", material->cutTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "mat_air_sec", material->airTimeSec, kFixedLenDecimals);
    sPutLineFixed(s, "mat_mrr", material->mrr, kFixedLenDecimals);
    sPutLineFixed(s, "mat_toollife", material->toolLifePct, kFixedRatioDecimals);
}

// ── 渲染整份报告为确定性文本（**纯函数式**：两次渲染逐字节相同）───────────
//
// **"未提供"的段落只写一行 `xxx=unprovided`，不写任何零值行**——零值行会被
// 读成"检过了、没问题"，那正是本层要消灭的假绿。
void sRenderReport(const XnSimReportDetail* rep, XnSimTextSink* s)
{
    sPutStr(s, "xn.sim.report.v1\n");
    sPutLineInt(s, "part", static_cast<int64_t>(rep->part));
    sPutLineInt(s, "issues", static_cast<int64_t>(rep->nIssues));
    sPutLineInt(s, "gouge", static_cast<int64_t>(rep->nGouge));
    sPutLineInt(s, "clash", static_cast<int64_t>(rep->nClash));
    sPutLineInt(s, "aircut", static_cast<int64_t>(rep->nAirCut));
    sPutLine(s, "fault", sFaultText(rep->fault));
    sPutLineFixed(s, "max_gouge", rep->maxGouge, kFixedLenDecimals);
    sPutLineFixed(s, "max_clash", rep->maxClash, kFixedLenDecimals);
    sPutStr(s, "coverage=");
    sPutHex(s, rep->clash.coverage);
    sPutChar(s, '\n');
    sPutLineInt(s, "skipped", static_cast<int64_t>(sCountSkipped(rep)));

    // ── 分节渲染：碰撞 / 工时 / 材料 / 问题清单 ───────────────────────────
    //
    // **分节与结构一一对应**（rev2）：四个子结果各自是报告的一个"分节"，序列化
    // 时**整段读出**（而非逐字段零散取用）⇒ 每一节都真的被消费；节内字段的
    // 口径、行序与"未提供"的写法仍是**契约**（两次渲染逐字节相同）。
    sRenderClashSection(&rep->clash, s);
    sRenderTimeSection(&rep->time, s);
    sRenderMaterialSection(&rep->material, s);
    sRenderIssuesSection(&rep->issues, rep->nIssues, s);
}

}  // namespace

/**
 * @brief 聚合各模块结果为一份报告。[STABLE]
 * @param[in]  in  聚合输入（`structSize` 必须为 `sizeof(XnSimReportInput)`）。
 * @param[out] out 接收报告（`structSize` 必须为 `sizeof(XnSimReportDetail)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_SIM_FAULT 子模块自报**硬失败**（原因见 `out->fault`）。
 * @note **聚合内容**：① 命中数组逐条转成问题记录（保留 `moveIndex`、位置、
 *       量值、处置等级）；② 工时分解里的最严重空切转成空切问题记录；
 *       ③ 碰撞结果里的**覆盖披露原样带入**（覆盖位与各组件跳过原因）；
 *       ④ 材料统计**原样带入**（`XnMaterialStat` 全字段，内嵌不改口径）；
 *       ⑤ 材料给出寿命消耗 > 1 时补一条**过载**记录（比例型量值）。
 * @note **"未提供"与"零"必须可区分**：某一路结果为 NULL（空指针）时，报告的
 *       相应子结构的 `structSize` **留 0**，序列化文本里写 `unprovided`，
 *       **不得**用零值顶替——0 会被读成"检过了、没问题"。
 * @note **检出问题 ≠ 执行失败**：过切 / 碰撞 / 空切 / 过载都写进问题清单，
 *       返回码**仍是 `XN_OK`**。唯一会置 `fault` 的是"结果不完整"（清单截断
 *       ⇒ `XN_SIM_MEMORY`；子模块自报失败 ⇒ 其自身的分类）。
 * @note **截断不失败，但必须留痕**：问题清单容量不足时**截断**并置
 *       `out->issues.truncated` 与 `out->fault = XN_SIM_MEMORY`；返回码仍为
 *       `XN_OK`。调用方**必须先判 `out->fault`** 再读 `out->nIssues`——
 *       截断后的条数不是总数。
 * @note **计数口径**：过切 / 碰撞 / 空切三类计数只覆盖**已写入**的问题记录
 *       （守"三者之和 <= `nIssues`"的不变式）；真实总数读 `clash.nHitsTotal`。
 * @note 刀路生成三问（离散公差 / 残料更新 / 过切可能性）**不适用**：本函数
 *       只做聚合，不生成刀路。
 * @see XnSimReport_Serialize
 */
XnStatus XnSimReport_Build(const XnSimReportInput* in, XnSimReportDetail* out)
{
    if (in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (in->structSize != static_cast<int32_t>(sizeof(XnSimReportInput))) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnSimReportDetail))) {
        return XN_BAD_PARAM;
    }
    if (in->issues == nullptr) {
        return XN_BAD_PARAM;  // 问题清单必须由调用方预分配
    }
    if (in->issues->structSize != static_cast<int32_t>(sizeof(XnSimIssueList))) {
        return XN_BAD_PARAM;
    }
    if (in->issues->capIssues < 0) {
        return XN_BAD_PARAM;
    }
    if (in->issues->issues == nullptr && in->issues->capIssues > 0) {
        return XN_BAD_PARAM;  // 有容量却无缓冲
    }
    if (in->nHits < 0) {
        return XN_BAD_PARAM;
    }
    if (in->hits == nullptr && in->nHits > 0) {
        return XN_BAD_PARAM;  // 有条数却无数组
    }
    // 子结果的版本校验（**版本不匹配时读出参就是读错位的另一个字段**）
    if (in->clash != nullptr &&
        in->clash->structSize != static_cast<int32_t>(sizeof(XnSimClashResult))) {
        return XN_BAD_PARAM;
    }
    if (in->time != nullptr &&
        in->time->structSize != static_cast<int32_t>(sizeof(XnSimTimeBreakdown))) {
        return XN_BAD_PARAM;
    }
    if (in->material != nullptr &&
        in->material->structSize != static_cast<int32_t>(sizeof(XnMaterialStat))) {
        return XN_BAD_PARAM;
    }

    /* **第三类浮点入参（D-94）·命中数组与空切记录数组**：两处的浮点经
       **指针 / 数组**间接到达（`XnSimHit` / `XnSimTimeIssue` 属 B 类盲区 ⇒
       门禁**枚举不到**逐字段键 ⇒ 本批按**族级**登记），但本层**确实读它们**，
       且读的是**带安全语义的量值**：
         · 命中深度 `hit.depth`：`sEmitIssue` 的聚合判据
           `issue.magnitude > w->maxGouge` 对 NaN **恒假** ⇒ NaN 深度被**静默
           丢弃** ⇒ `maxGouge` 停在 **0.0** ⇒ 报告写"最大过切深度 = 0"
           ⇒ **过切被静默隐藏**（D-98：**漏报 = 过切**，本方向最危险）；
         · 命中 / 空切位置 `pt.*`：报告的**可定位性**是本层的硬要求（文件头
           "报告必须可定位，否则使用者无法据此改参数"）⇒ NaN 位置 ⇒ 不可定位。
       本入口**有错误码通道** ⇒ 沿 D-89 ③：非有限 ⇒ `XN_BAD_PARAM`
       （**不夹值、不换缺省**）；判据置于**任何落笔之前** ⇒ 出参（`out` 与调用方
       的问题清单缓冲）**逐字节未改写**（实测）。
       ⚠️ **只判非有限**：`depth` / `magnitude` 为 0 是合法量（零深度命中）。 */
    for (int32_t i = 0; i < in->nHits; ++i) {
        const XnSimHit& hit = in->hits[i];
        if (!sFinite(hit.depth) || !sVecFinite(hit.pt)) {
            return XN_BAD_PARAM;  // 命中记录带非有限量值 / 位置：不可静默吞掉
        }
    }
    /* **第三类浮点入参（D-94）·材料段的寿命消耗**：本入口**语义读**
       `in->material->toolLifePct`（判据 `toolLifePct > 1.0` ⇒ 记一条过载问题
       记录）⇒ NaN 让该判据**恒假** ⇒ **刀具过载被静默漏报**（D-98：漏报 =
       过切）⇒ 非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**）。
       ⚠️ **不读不判**：`toolLifeValid == 0` ⇒ 该值**不可估算**、本入口**不读**
       ⇒ 此时**不判**（不误拒）。 */
    if (in->material != nullptr && in->material->toolLifeValid != 0 &&
        !sFinite(in->material->toolLifePct)) {
        return XN_BAD_PARAM;  // 寿命消耗非有限 ⇒ 过载判据恒假
    }
    int32_t nTopAir = 0;
    if (in->time != nullptr) {
        nTopAir = in->time->nTopAirCut;
        if (nTopAir < 0) {
            nTopAir = 0;
        }
        if (nTopAir > XN_SIM_TIME_TOP_AIR_MAX) {
            nTopAir = XN_SIM_TIME_TOP_AIR_MAX;
        }
        for (int32_t i = 0; i < nTopAir; ++i) {
            const XnSimTimeIssue& ti = in->time->topAirCut[i];
            if (!sFinite(ti.magnitude) || !sVecFinite(ti.pt)) {
                return XN_BAD_PARAM;  // 空切记录带非有限量值 / 位置：不可定位
            }
        }
    }

    // ── 问题清单写入器（截断时总条数照实计数）────────────────────────────
    XnSimIssueWriter w = {};
    w.buf = in->issues->issues;
    w.cap = in->issues->capIssues;
    w.nWritten = 0;
    w.nTotal = 0;
    w.nGouge = 0;
    w.nClash = 0;
    w.nAirCut = 0;
    w.maxGouge = 0.0;
    w.maxClash = 0.0;

    // ① 命中数组逐条转成问题记录（**保留可定位信息**）────────────────────
    for (int32_t i = 0; i < in->nHits; ++i) {
        const XnSimHit& hit = in->hits[i];
        XnSimIssue issue = {};
        issue.structSize = static_cast<int32_t>(sizeof(XnSimIssue));
        issue.kind = sIssueKindOf(hit);
        issue.target = hit.target;
        issue.moveIndex = hit.moveIndex;
        issue.measure = XN_MEASURE_LENGTH;
        issue.severity = sSeverityOf(issue.kind);
        issue.pt = hit.pt;
        issue.magnitude = hit.depth;
        sEmitIssue(&w, issue);
    }

    // ② 工时分解里的最严重空切转成空切问题记录 ──────────────────────────
    if (in->time != nullptr) {
        const int32_t nTop = nTopAir;
        for (int32_t i = 0; i < nTop; ++i) {
            const XnSimTimeIssue& ti = in->time->topAirCut[i];
            XnSimIssue issue = {};
            issue.structSize = static_cast<int32_t>(sizeof(XnSimIssue));
            issue.kind = XN_ISSUE_AIR_CUT;
            issue.target = XN_SIM_WORKPIECE;  // 非几何类问题的占位目标
            issue.moveIndex = ti.moveIndex;
            issue.measure = XN_MEASURE_LENGTH;  // 定位记录只带长度（mm）
            issue.severity = sSeverityOf(XN_ISSUE_AIR_CUT);
            issue.pt = ti.pt;
            issue.magnitude = ti.magnitude;
            sEmitIssue(&w, issue);
        }
    }

    // ③ 刀具过载（寿命消耗 > 1）补一条比例型记录 ─────────────────────────
    if (in->material != nullptr && in->material->toolLifeValid != 0 &&
        in->material->toolLifePct > 1.0) {
        XnSimIssue issue = {};
        issue.structSize = static_cast<int32_t>(sizeof(XnSimIssue));
        issue.kind = XN_ISSUE_OVERLOAD;
        issue.target = XN_SIM_WORKPIECE;
        issue.moveIndex = -1;  // 无对应 Move（**不得用 0 冒充**）
        issue.measure = XN_MEASURE_RATIO;
        issue.severity = sSeverityOf(XN_ISSUE_OVERLOAD);
        issue.pt = XnVec3();
        issue.magnitude = in->material->toolLifePct;
        sEmitIssue(&w, issue);
    }

    // ── 汇总 ─────────────────────────────────────────────────────────────
    out->structSize = static_cast<int32_t>(sizeof(XnSimReportDetail));
    out->part = in->part;
    out->nIssues = w.nWritten;
    out->nGouge = w.nGouge;
    out->nClash = w.nClash;
    out->nAirCut = w.nAirCut;
    out->pad0 = 0;
    out->maxGouge = w.maxGouge;
    out->maxClash = w.maxClash;

    // 问题清单：**借用视图**（数组仍属调用方），条数与截断标志如实写回
    out->issues = *in->issues;
    out->issues.nIssues = w.nWritten;
    out->issues.truncated = (w.nTotal > w.nWritten) ? 1 : 0;

    // 子结果**原样带入**；未提供者 `structSize` 留 0 ⇒ "未提供"，不是零值
    if (in->clash != nullptr) {
        out->clash = *in->clash;
    } else {
        out->clash = XnSimClashResult();
    }
    if (in->time != nullptr) {
        out->time = *in->time;
    } else {
        out->time = XnSimTimeBreakdown();
    }
    if (in->material != nullptr) {
        out->material = *in->material;
    } else {
        out->material = XnMaterialStat();
    }

    // ── 失败分类：**只有"结果不完整"才是失败**，检出问题不是失败 ─────────
    XnSimFault fault = XN_SIM_OK;
    if (w.nTotal > w.nWritten) {
        fault = XN_SIM_MEMORY;  // 清单截断：结果不完整（返回码仍为成功）
    } else if (in->clash != nullptr && in->clash->fault != XN_SIM_OK) {
        fault = in->clash->fault;
    } else if (in->time != nullptr && in->time->fault != XN_SIM_OK) {
        fault = in->time->fault;
    }
    out->fault = fault;
    if (fault != XN_SIM_OK && fault != XN_SIM_MEMORY) {
        return XN_SIM_FAULT;  // 子模块硬失败
    }
    return XN_OK;
}

/**
 * @brief 把报告序列化为**确定性文本**（供归档与 CI 逐字节比对）。[STABLE]
 * @param[in]  rep 报告（只读）。
 * @param[out] buf 接收文本的缓冲（可空，仅用于查询所需长度）。
 * @param[in]  cap `buf` 容量（字节；含结尾 NUL）。
 * @param[out] n   接收**所需总字节数**（含结尾 NUL）。
 * @return XnStatus 成功返回 `XN_OK`；容量不足返回 `XN_OVERFLOW`。
 * @retval XN_BAD_PARAM 参数非法（`rep` 或 `n` 为空，或 `cap < 0`）。
 * @retval XN_OVERFLOW 容量不足（`*n` 写入所需字节数，**含结尾 NUL**）。
 * @note **行序与字段序是契约**：同一份报告的两次序列化**逐字节相同**，CI 可
 *       直接做字节比对。为此数值采用定点十进制、**半值远离零**的四舍五入，
 *       **不经 printf**（不受 locale 影响）；行尾恒为 `\n`；文本以 NUL 结尾。
 * @note **`buf` 为空时是"长度查询"**：返回 `XN_OK` 并把所需字节数写入 `*n`
 *       （含结尾 NUL），不写任何文本。`buf` 非空而 `cap` 不足时返回
 *       `XN_OVERFLOW`，`*n` 同样写入所需字节数。
 * @note **"未提供"在文本里显式可见**：未提供的子结果只写一行
 *       `xxx_state=unprovided`，**不写任何零值行**——零值行会被读成"检过了、
 *       没问题"，那正是本层要消灭的假绿。
 * @note 文本的分类名一律是**稳定 ASCII 记号**（如 `clash_holder`），
 *       不随语言环境变化；`clash_skip_*` 一行**原样写出各组件的跳过原因**，
 *       故"主轴头未建模"在归档件里是**看得见的**，不是隐含的。
 * @note **材料段的字段映射**（口径不改，只改写法）：`cutVolume` → 去除量、
 *       `stockVolume` → 剩余量、`stockTotal` → 毛坯原始量、`utilization` →
 *       利用率、`toolLifePct` → 寿命消耗，并**同时写出 `mat_toollife_valid`
 *       标志**——寿命未登记额定上限时该值不可估算，报告必须让"不可估算"与
 *       "未磨损"可区分。
 * @note 两段式失败契约：`XN_OVERFLOW` 时写入所需长度（扩容是调用方唯一的
 *       下一步）；其余失败**不写** `*n` 与 `buf`。
 */
XnStatus XnSimReport_Serialize(const XnSimReportDetail* rep, char* buf,
                               int32_t cap, int32_t* n)
{
    if (rep == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (cap < 0) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）·本层自产的聚合量**：`maxGouge` / `maxClash`
       是本层由命中数组**算出来**的两项摘要（`sEmitIssue` 的聚合）⇒ 它们的
       有限性是**本层**的责任（生产者侧的不变量由 `XnSimReport_Build` 对命中
       数组的逐条守卫建立，见该入口的判据块）。
       非有限 ⇒ 摘要本身是错的 ⇒ 本入口**有错误码通道** ⇒ 沿 D-89 ③ 报
       `XN_BAD_PARAM`（**不夹值、不换缺省**）；判据置于**任何落笔之前** ⇒
       `*n` 与 `buf` **逐字节未改写**（实测）。
       ⚠️ **子结果里的浮点不拒（透传）**：碰撞 / 工时 / 材料三段的值由**各自
       的模块**拥有（材料模块的守卫保证其输出恒有限；工时模块**既定**的
       "工时不可用"契约会显式产出 NaN）⇒ 文本面用 `sPutFixed` 把非有限**显式**
       写成 `nan` / `overflow`（**可见**，不是静默的 0）⇒ 拒掉反而会毁掉已
       审计的披露契约（D-102 ①：既有判据与错误码一字不动）。 */
    if (!sFinite(rep->maxGouge) || !sFinite(rep->maxClash)) {
        return XN_BAD_PARAM;  // 摘要量非有限：文本面不写"假摘要"
    }

    // ── 第一遍：只计数（得到所需字节数，含结尾 NUL）────────────────────
    XnSimTextSink counter = {};
    counter.buf = nullptr;
    counter.cap = 0;
    counter.len = 0;
    sRenderReport(rep, &counter);
    const int32_t need = counter.len + 1;

    if (buf == nullptr) {
        *n = need;  // 长度查询
        return XN_OK;
    }
    if (cap < need) {
        *n = need;  // 需求数（**含结尾 NUL**）
        return XN_OVERFLOW;
    }

    // ── 第二遍：写入（与第一遍同源 ⇒ 长度一致，逐字节相同）──────────────
    XnSimTextSink writer = {};
    writer.buf = buf;
    writer.cap = cap;
    writer.len = 0;
    sRenderReport(rep, &writer);
    buf[writer.len] = '\0';
    *n = need;
    return XN_OK;
}

/**
 * @brief 把内部报告**投影**为门面的 `XnSimReport`。[STABLE]
 * @param[in]  rep 内部报告（只读）。
 * @param[out] out 接收门面报告（`structSize` 必须为 `sizeof(XnSimReport)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **投影是有损的，这是刻意的**：门面的字段集固定且已冻结，装不下问题
 *       清单、覆盖披露、空切问题与最大侵入量。故 `out->nHits` 只计**命中类**
 *       问题（`nGouge` + `nClash`），`out->maxGouge` 只带过切深度；
 *       完整信息在 `XnSimReportDetail` 形态里。
 * @note 材料字段的映射：`removedVol` ← `material.cutVolume`、
 *       `stockLeft` ← `material.stockVolume`、`toolLifePct` ←
 *       `material.toolLifePct`（`toolLifeValid` 为 0 时该值**不可估算**，
 *       投影写 0；**门面的 `XnSimReport` 无"不可估算"标志位**，故调用方
 *       若要区分"未磨损"与"不可估算"，须读 detail 形态的 `material`）。
 * @note **覆盖披露上到门面**：`out->coverage` 直取碰撞结果的覆盖位（0 =
 *       什么都没查），`out->nSkipped` 给出"因能力缺失而未执行的检查项数"
 *       （> 0 ⇒ 报告不完整）——**未提供的子结果各计 1**，碰撞结果里被跳过的
 *       组件各计 1。
 */
XnStatus XnSimReport_ToFacade(const XnSimReportDetail* rep, XnSimReport* out)
{
    if (rep == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    const bool hasClash = (rep->clash.structSize != 0);
    const bool hasTime = (rep->time.structSize != 0);
    const bool hasMaterial = (rep->material.structSize != 0);
    /* **第三类浮点入参（D-94）·门面投影的读点**：本入口把 detail 的 7 个浮点
       写进**稳定公开**的门面结构 ⇒ 它们的有限性由**本入口**负责。
       门面**没有"不可估算"通道**（既定约定是"写 0 + 读 detail"）⇒ NaN 进到
       门面 = 每个 `> 0` / `> 1` 判据**恒假** ⇒ **静默的 0**：
         · `maxGouge` 恒假 ⇒ **过切被隐藏**（D-98：**漏报 = 过切**）；
         · `removedVol` / `stockLeft` 恒假 ⇒ "没切到料" / "毛坯全切完了"；
         · `toolLifePct` 恒假 ⇒ **刀具过载被隐藏**；
         · `cutTimeSec` / `totalTimeSec` / `airTimeSec` 恒假 ⇒ **工时 = 0**
           （D-89 ③ 原话："工时 0 是一个看起来合理的错数"）。
       ⇒ 本入口**有错误码通道** ⇒ 非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换
       缺省**）；判据置于**任何落笔之前** ⇒ `out` **逐字节未改写**（实测）。
       ⚠️ **不读不判**：`maxGouge` 是**无条件**读 ⇒ 恒判；而材料段与工时段
       **未提供**时（`structSize == 0`）本入口投影的是 **0**、**不读**那些字段
       ⇒ 此时**不判**（否则会把"没这段"误判成"这段坏了"）。
       ⚠️ **信息不丢**：detail 形态仍持有那些值，工时模块的 NaN 传播契约与
       其诊断照旧；`XnSimReport_Serialize` 的文本面也照旧显式写出 `nan`
       （**披露面 ≠ 机器消费面**）。 */
    if (!sFinite(rep->maxGouge) ||
        (hasMaterial && (!sFinite(rep->material.cutVolume) ||
                          !sFinite(rep->material.stockVolume) ||
                          !sFinite(rep->material.toolLifePct))) ||
        (hasTime && (!sFinite(rep->time.cutTimeSec) ||
                     !sFinite(rep->time.totalTimeSec) ||
                     !sFinite(rep->time.airCutTimeSec)))) {
        return XN_BAD_PARAM;  // 门面无"不可估算"通道：NaN 进去就是静默的 0
    }

    out->fault = rep->fault;
    out->nHits = rep->nGouge + rep->nClash;
    out->nGouge = rep->nGouge;
    out->nClash = rep->nClash;
    out->maxGouge = rep->maxGouge;
    out->cutTimeSec = hasTime ? rep->time.cutTimeSec : 0.0;
    out->totalTimeSec = hasTime ? rep->time.totalTimeSec : 0.0;
    out->removedVol = hasMaterial ? rep->material.cutVolume : 0.0;
    out->stockLeft = hasMaterial ? rep->material.stockVolume : 0.0;
    out->toolLifePct = hasMaterial ? rep->material.toolLifePct : 0.0;
    out->coverage = hasClash ? rep->clash.coverage : 0u;  // 0 = 什么都没查（D-18）
    out->nSkipped = sCountSkipped(rep);
    out->nAirMoves = hasTime ? rep->time.nAirCutMoves : 0;
    out->airTimeSec = hasTime ? rep->time.airCutTimeSec : 0.0;
    out->nSpeedCapped = hasTime ? rep->time.nSpeedCapped : 0;
    return XN_OK;
}

/**
 * @brief 取问题分类的**稳定 ASCII 记号**。[STABLE]
 * @param[in] kind 问题分类（`XnSimIssueKind` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 * @note 记号供 CI 逐字节比对与 UI 解析，**不随语言环境变化**。
 */
const char* XnSimReport_IssueText(XnSimIssueKind kind)
{
    switch (kind) {
    case XN_ISSUE_NONE:
        return "none";
    case XN_ISSUE_GOUGE_EDGE:
        return "gouge_edge";
    case XN_ISSUE_GOUGE_FLANK:
        return "gouge_flank";
    case XN_ISSUE_CLASH_HOLDER:
        return "clash_holder";
    case XN_ISSUE_CLASH_HEAD:
        return "clash_head";
    case XN_ISSUE_CLASH_FIXTURE:
        return "clash_fixture";
    case XN_ISSUE_AIR_CUT:
        return "air_cut";
    case XN_ISSUE_OVERLOAD:
        return "overload";
    case XN_ISSUE_OTHER:
        return "other";
    default:
        return "unknown";
    }
}

/**
 * @brief 取量值单位的**稳定 ASCII 记号**。[STABLE]
 * @param[in] measure 量值单位（`XnSimMeasure` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 */
const char* XnSimReport_MeasureText(XnSimMeasure measure)
{
    switch (measure) {
    case XN_MEASURE_NONE:
        return "none";
    case XN_MEASURE_LENGTH:
        return "length";
    case XN_MEASURE_TIME:
        return "time";
    case XN_MEASURE_RATIO:
        return "ratio";
    case XN_MEASURE_VOLUME:
        return "volume";
    default:
        return "unknown";
    }
}

/**
 * @brief 取命中对象的**稳定 ASCII 记号**。[STABLE]
 * @param[in] target 命中对象（`XnSimTarget` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 */
const char* XnSimReport_TargetText(XnSimTarget target)
{
    switch (target) {
    case XN_SIM_WORKPIECE:
        return "workpiece";
    case XN_SIM_FIXTURE:
        return "fixture";
    case XN_SIM_STOCK:
        return "stock";
    case XN_SIM_HOLDER:
        return "holder";
    default:
        return "unknown";
    }
}
