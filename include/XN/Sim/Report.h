/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Report.h
 *  模块:   sim（L9 仿真与验证） / report（仿真报告聚合与序列化）
 *  职责:   碰撞 / 工时 / 材料（含残料推进）结果的聚合、可定位问题清单与可序列化报告
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **门面是聚合入口，本头是内部结构**（`Sim.h` 冻结在先）。冻结的
 *      `XnSimReport` 是**稳定、扁平、有损**的对外投影：它只有固定字段，装不下
 *      问题清单、装不下"检了什么"的覆盖披露、装不下空切。本头提供结构更完整
 *      的内部形态（`XnSimReportDetail`），并给出两者之间的**单向投影**
 *      （`XnSimReport_ToFacade`）。投影是**有损**的：丢失的字段在
 *      `XnSimReportDetail` 里仍在，调用方若需要它们应直接消费 detail 形态。
 *
 *      **报告必须可定位，否则使用者无法据此改参数**（`Sim.h` 文件头的可审计性
 *      要求在本层的落点）。故本头的问题记录（`XnSimIssue`）**逐条**带
 *      `moveIndex` + 位置 + 量值 + 单位 + 处置等级：只给"共 37 处过切"的使用者
 *      只能重跑一遍；给出"第 1234 个 Move、坐标 (12.5, -3.0, 8.25)、过切
 *      0.42 mm"的使用者能直接去改那一刀。
 *
 *      **"没检"必须与"检过且没问题"在报告里可区分**。碰撞模块的覆盖披露
 *      （`XnSimClashResult.coverage` 与 `skips`）**原样进入报告**：主轴头
 *      未建模时，报告会写"主轴头：已跳过（外形未建模）"，而不是让一行
 *      "主轴头碰撞：0"看起来像"查过了，没事"。后者与消毒器假绿同源。
 *
 *      **可序列化形态取确定性文本**（供 UI 消费、供归档、供 CI 比对）：行序、
 *      字段序与数值格式都是契约，故同一份仿真结果的两次序列化**逐字节相同**，
 *      CI 可直接做字节比对。数值格式**不经 printf**（不受 locale 影响），
 *      采用定点十进制、**半值远离零**的四舍五入（与 `Post/NcWriter.h` 的
 *      确定性纪律同源）。文本里的分类名一律是**稳定 ASCII 记号**
 *      （`clash_holder` 这类），不随语言环境变化。
 *
 *      **材料与空切口径只走一条路径**：材料模块（`Sim/Material.h`）是材料去除与
 *      空切判定的**权威**（它的 `XnMaterialStat` 已含去除量 / 剩余量 / 空切与
 *      切削的分列统计）。本头**直接消费**该结构，不再另立一份材料摘要——两处
 *      各自定义"去除量"必然出现两个对不上的数，而使用者无法判断该信哪一个。
 *      残料推进（`Sim/Remove.h`）的产物经材料模块进入报告，本头**不**直接依赖
 *      它：同一份去除量经两条路径进报告，是"同一个数出现两次"的老毛病。
 *      工时模块的同名口径（切削 / 空切分列）是**工时链**视角，与材料模块的
 *      **切削工作量**视角必须对同一批 Move 给出同一答案——对不上即为缺陷，
 *      本头不代为掩盖，只如实呈现两边的数。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、sim/sim、sim/clash、sim/time、sim/material
 *  导出:   XnSimIssueKind、XnSimMeasure、XnSimIssue、XnSimIssueList、
 *           XnSimReportInput、XnSimReportDetail、XnSimReport_Build、
 *           XnSimReport_Serialize、XnSimReport_ToFacade、XnSimReport_IssueText、
 *           XnSimReport_MeasureText、XnSimReport_TargetText
 *  不变量: `nIssues` == 问题清单中的有效条数；`nGouge` + `nClash` + `nAirCut`
 *          <= `nIssues`；门面投影后 `XnSimReport.nHits` == `nGouge` + `nClash`
 *  线程:   ctx-confined（只读各模块结果；聚合本身不修改输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L9 仿真契约冻结：门面 `Sim.h` 的内部拆分之四）
 *============================================================================*/
#ifndef XN_SIM_REPORT_H
#define XN_SIM_REPORT_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Time.h"
#include "XN/Sim/Material.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 报告问题分类 [STABLE]
typedef enum XnSimIssueKind {
    XN_ISSUE_NONE          = 0,  ///< 哨兵（无问题）
    XN_ISSUE_GOUGE_EDGE    = 1,  ///< 刃口过切（通常在设计留量内，可接受）
    XN_ISSUE_GOUGE_FLANK   = 2,  ///< 刃侧过切
    XN_ISSUE_CLASH_HOLDER  = 3,  ///< 刀柄 / 夹头干涉（不可接受）
    XN_ISSUE_CLASH_HEAD    = 4,  ///< 主轴头碰撞（安全事故）
    XN_ISSUE_CLASH_FIXTURE = 5,  ///< 夹具干涉
    XN_ISSUE_AIR_CUT       = 6,  ///< 空切（不浪费材料，但浪费工时）
    XN_ISSUE_OVERLOAD      = 7,  ///< 刀具过载（寿命消耗 > 1）
    XN_ISSUE_OTHER         = 8   ///< 其它
} XnSimIssueKind;

/// 量值单位 [STABLE]
typedef enum XnSimMeasure {
    XN_MEASURE_NONE   = 0,  ///< 无量值
    XN_MEASURE_LENGTH = 1,  ///< 长度 / 深度 / 侵入量（mm）
    XN_MEASURE_TIME   = 2,  ///< 时间（s）
    XN_MEASURE_RATIO  = 3,  ///< 比例（0..1；> 1 表示过载）
    XN_MEASURE_VOLUME = 4   ///< 体积（mm³）
} XnSimMeasure;

/** 单条可定位的问题 [EVOLVING]
 *
 *  @note 本记录是 `XnSimHit` 的**超集**：几何类问题的分类（`XnSimIssueKind`）
 *        与命中部位（`XnSimHitKind`）一一对应，但本记录另补了两样冻结结构装不
 *        下的东西——**量值单位**（`XnSimHit.depth` 把语义钉死成"深度/侵入量"，
 *        而报告还要承载时间与比例两类量值）与**处置等级**。
 *  @note 非几何类问题（空切等）的 `target` 取 `XN_SIM_WORKPIECE` 占位，
 *        `moveIndex` 指向问题发生的 Move；无对应 Move 时 `moveIndex` 为 -1，
 *        不得用 0 冒充（0 是一个合法的 Move 序号）。
 */
typedef struct XnSimIssue {
    int32_t        structSize;  ///< 必须为 `sizeof(XnSimIssue)`
    XnSimIssueKind kind;        ///< 问题分类
    XnSimTarget    target;      ///< 命中对象（`XnSimTarget` 取值）
    int32_t        moveIndex;   ///< Move 序号（**可审计性要求**；非几何问题为 -1）
    XnSimMeasure   measure;     ///< 量值单位
    int32_t        severity;    ///< 处置等级（`XnSimDisposition`：0 可接受 / 1 须改 / 2 事故）
    XnVec3         pt;          ///< 位置（工件系，mm）
    double         magnitude;   ///< 量值（单位随 `measure`）
} XnSimIssue;

/** 问题清单（**调用方预分配**；与 `XnSimOpts.hits` 同一形态）[EVOLVING]
 *
 *  @note 截断语义与 `XnSimOpts` 一致（`XnSimOpts` 的 `capHits` 截断须置
 *        `fault`）：容量不足时**截断并置 `truncated`**，同时报告的
 *        `fault` 置 `XN_SIM_MEMORY`。读取 `nIssues` 前**必须先判 `fault`**——
 *        把截断后的条数当总数，会得到"只检出 3 处过切"而实际有 3000 处的结果，
 *        那是**过切漏报**，属安全事故。
 */
typedef struct XnSimIssueList {
    int32_t     structSize;  ///< 必须为 `sizeof(XnSimIssueList)`
    int32_t     nIssues;     ///< **已写入**条数（非问题总数）
    int32_t     capIssues;   ///< `issues` 容量
    int32_t     truncated;   ///< 非 0 = 因容量不足被截断（结果不完整）
    XnSimIssue* issues;      ///< 问题数组（**由调用方预分配**；借用视图）
} XnSimIssueList;

/** 聚合输入（**各模块结果的汇流处**）[EVOLVING]
 *
 *  @note 三路结果**各自可空**：缺哪一路，报告就少哪一路，并在相应字段显示
 *        "未提供"——**不**用零值顶替（零值会被读成"检过了，没问题"）。
 *  @note `material` 非空时其 `structSize` 须为 `sizeof(XnMaterialStat)`，
 *        否则本入口返回 `XN_BAD_PARAM`（**版本不匹配时读出参就是读错位的
 *        另一个字段**，见 17 篇 §2.4 规则 4）。
 */
typedef struct XnSimReportInput {
    int32_t                   structSize; ///< 必须为 `sizeof(XnSimReportInput)`
    int32_t                   part;       ///< 分区号（写入报告，便于归档定位）
    int32_t                   nMoves;     ///< 刀路 Move 总数（可空来源；0 = 未知）
    int32_t                   pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnSimHit*           hits;       ///< 命中数组（可空 = 无命中结果）
    int32_t                   nHits;      ///< `hits` 条数
    const XnSimClashResult*   clash;      ///< 碰撞结果（可空 = 未做碰撞检测）
    const XnSimTimeBreakdown* time;       ///< 工时分解（可空 = 未做工时核算）
    const XnMaterialStat*     material;   ///< 材料统计（可空 = 未仿真；**权威口径**）
    XnSimIssueList*           issues;     ///< 问题清单输出（**调用方预分配**）
} XnSimReportInput;

/** 聚合报告（**内部结构**；门面 `XnSimReport` 是它的有损投影）[EVOLVING]
 *
 *  @note `issues.issues` 是**借用视图**：问题数组由调用方预分配，随该缓冲
 *        存活；本结构**不接管所有权**、**不得释放**、**不得改写**调用方缓冲
 *        之外的内容。
 *  @note `material` 内嵌的是材料模块的**原结构**（含其 `structSize`），不是
 *        本层另立的一份副本——材料口径只此一处，报告里出现两个"去除量"的
 *        日子，使用者就不知道该信哪一个。
 */
typedef struct XnSimReportDetail {
    int32_t             structSize; ///< 必须为 `sizeof(XnSimReportDetail)`
    XnSimFault          fault;      ///< 执行失败分类（`XnSimFault`；0 = 无失败）
    int32_t             part;       ///< 分区号
    int32_t             nIssues;    ///< 问题条数（= `issues.nIssues`）
    int32_t             nGouge;     ///< 过切类问题数（刃口 + 刃侧）
    int32_t             nClash;     ///< 碰撞类问题数（刀柄 + 主轴头 + 夹具）
    int32_t             nAirCut;    ///< 空切问题数
    int32_t             pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double              maxGouge;   ///< 最大过切深度（mm）
    double              maxClash;   ///< 最大侵入量（mm）
    XnSimIssueList      issues;     ///< 问题清单（数组为借用视图）
    XnSimClashResult    clash;      ///< 碰撞结果（含**覆盖披露**）
    XnSimTimeBreakdown  time;       ///< 工时分解
    XnMaterialStat      material;   ///< 材料统计（内嵌材料模块的原结构）
} XnSimReportDetail;

/**
 * @brief 聚合各模块结果为一份报告。[STABLE]
 * @param[in]  in  聚合输入（`structSize` 必须为 `sizeof(XnSimReportInput)`）。
 * @param[out] out 接收报告（`structSize` 必须为 `sizeof(XnSimReportDetail)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或**输入的浮点非有限**
 *         （命中记录的 `depth` / `pt`、最严重空切记录的 `magnitude` / `pt`、
 *         材料统计的 `toolLifePct`）。
 * @retval XN_SIM_FAULT 执行失败（原因见 `out->fault`）。
 * @note **非有限 ⇒ 拒（D-94 第三类浮点入参审计）**：本入口**读**这些量并
 *       由此**聚合**出 `maxGouge` / `maxClash` ⇒ 非有限时的后果是**静默的 0**：
 *         · 命中深度 NaN ⇒ `magnitude > maxGouge` **恒假** ⇒ `maxGouge` 停在
 *           **0.0** ⇒ 报告写"最大过切深度 = 0" ⇒ **过切被静默隐藏**
 *           （D-98：**漏报 = 过切**）；
 *         · 寿命消耗 NaN ⇒ `toolLifePct > 1.0` **恒假** ⇒ **刀具过载被静默
 *           漏报**；
 *         · 位置非有限 ⇒ 命中**不可定位**（本层的硬要求）。
 *       ⇒ 一律 `XN_BAD_PARAM`（**不夹值、不换缺省**；判据置于任何落笔之前 ⇒
 *       `out` 与调用方的问题清单缓冲**逐字节未改写**）。
 * @note **不读不判**：材料统计的 `toolLifeValid == 0` ⇒ `toolLifePct` 不可估算、
 *       本入口**不读** ⇒ 此时**不判**（不误拒）。
 * @note **聚合内容**：① 命中数组逐条转成问题记录（保留 `moveIndex`、位置、
 *       量值、处置等级）；② 工时分解里的最严重空切转成空切问题记录；
 *       ③ 碰撞结果里的**覆盖披露原样带入**（覆盖位与各组件跳过原因）。
 * @note **聚合内容**：① 命中数组逐条转成问题记录（保留 `moveIndex`、位置、
 *       量值、处置等级）；② 工时分解里的最严重空切转成空切问题记录；
 *       ③ 碰撞结果里的**覆盖披露原样带入**（覆盖位与各组件跳过原因）；
 *       ④ 材料统计**原样带入**（`XnMaterialStat` 全字段，内嵌不改口径）。
 * @note **"未提供"与"零"必须可区分**：某一路结果为 NULL（空指针）时，报告的
 *       相应段落显示"未提供"；**不得**用零值顶替——0 会被读成"检过了、没问题"。
 * @note **截断不失败，但必须留痕**：问题清单容量不足时**截断**并置
 *       `out->issues.truncated` 与 `out->fault = XN_SIM_MEMORY`；返回码仍为
 *       `XN_OK`（与 `XnSimOpts` 的 `capHits` 语义一致）。调用方**必须先判
 *       `out->fault`** 再读 `out->nIssues`。
 * @note 刀路生成三问（离散公差 / 残料更新 / 过切可能性）**不适用**：本函数
 *       只做聚合，不生成刀路。
 */
XnStatus XnSimReport_Build(const XnSimReportInput* in, XnSimReportDetail* out);

/**
 * @brief 把报告序列化为**确定性文本**（供归档与 CI 逐字节比对）。[STABLE]
 * @param[in]  rep 报告（只读）。
 * @param[out] buf 接收文本的缓冲（可空，仅用于查询所需长度）。
 * @param[in]  cap `buf` 容量（字节；含结尾 NUL）。
 * @param[out] n   接收**所需总字节数**（含结尾 NUL）。
 * @return XnStatus 成功返回 `XN_OK`；容量不足返回 `XN_OVERFLOW`。
 * @retval XN_BAD_PARAM 参数非法（`rep` 或 `n` 为空，或 `cap < 0`），或
 *         `rep->maxGouge` / `rep->maxClash` **非有限**。
 * @retval XN_OVERFLOW 容量不足（`*n` 写入所需字节数，**含结尾 NUL**）。
 * @note **摘要量非有限 ⇒ 拒**（D-94 第三类浮点入参审计）：`maxGouge` /
 *       `maxClash` 是本层**自产**的聚合量 ⇒ 它们的有限性是本层的责任
 *       （生产者侧的不变量由 `XnSimReport_Build` 对命中数组的守卫建立）。
 *       非有限 ⇒ 摘要本身是错的 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**；
 *       判据置于任何落笔之前 ⇒ `*n` 与 `buf` **逐字节未改写**）。
 * @note **子结果里的非有限不拒（透传）**：碰撞 / 工时 / 材料三段的值由**各自
 *       的模块**拥有（材料模块的守卫保证其输出恒有限；工时模块**既定**的
 *       "工时不可用"契约会显式产出 NaN）⇒ 本入口用定点格式把非有限**显式**写成
 *       `nan` / `overflow`（**可见**，不是静默的 0）⇒ 拒掉反而会毁掉已审计的
 *       披露契约（D-102 ①：既有判据与错误码一字不动）。
 * @note **行序与字段序是契约**：同一份报告的两次序列化**逐字节相同**，CI 可
 *       直接做字节比对。为此数值采用定点十进制、**半值远离零**的四舍五入，
 *       **不经 printf**（不受 locale 影响）；行尾恒为 `\n`；文本以 NUL 结尾。
 * @note 文本的分类名一律是**稳定 ASCII 记号**（如 `clash_holder`），
 *       不随语言环境变化；`clash.skips` 一行**原样写出各组件的跳过原因**，
 *       故"主轴头未建模"在归档件里是**看得见的**，不是隐含的。
 * @note **材料段的字段映射**（口径不改，只改写法）：`cutVolume` → 去除量、
 *       `stockVolume` → 剩余量、`stockTotal` → 毛坯原始量、`utilization` →
 *       利用率、`toolLifePct` → 寿命消耗，并**同时写出 `toolLifeValid` 标志**
 *       ——寿命未登记额定上限时该值不可估算，报告必须让"不可估算"与"未磨损"
 *       可区分（见 `Sim/Material.h` 的同款纪律）。
 * @note 两段式失败契约：`XN_OVERFLOW` 时写入所需长度（扩容是调用方唯一的
 *       下一步）；其余失败**不写** `*n` 与 `buf`（见 17 篇 §3.1）。
 */
XnStatus XnSimReport_Serialize(const XnSimReportDetail* rep, char* buf,
                               int32_t cap, int32_t* n);

/**
 * @brief 把内部报告**投影**为门面的 `XnSimReport`。[STABLE]
 * @param[in]  rep 内部报告（只读）。
 * @param[out] out 接收门面报告（`structSize` 必须为 `sizeof(XnSimReport)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或**被投影的浮点非有限**
 *         （`maxGouge`；材料段已提供时的 `cutVolume` / `stockVolume` /
 *         `toolLifePct`；工时段已提供时的 `cutTimeSec` / `totalTimeSec` /
 *         `airTimeSec`）。
 * @note **投影出的浮点非有限 ⇒ 拒**（D-94 第三类浮点入参审计）：门面是**稳定
 *       公开**结构且**没有"不可估算"通道**（既定约定是"写 0 + 读 detail"）
 *       ⇒ NaN 进到门面 = 每个 `> 0` / `> 1` 判据**恒假** ⇒ **静默的 0**：
 *       `maxGouge` 恒假 ⇒ **过切被隐藏**（D-98：漏报 = 过切）；`removedVol` /
 *       `stockLeft` 恒假 ⇒ "没切到料" / "毛坯全切完了"；`toolLifePct` 恒假 ⇒
 *       **刀具过载被隐藏**；工时三项恒假 ⇒ **工时 = 0**（D-89 ③："工时 0 是
 *       一个看起来合理的错数"）。⇒ 一律 `XN_BAD_PARAM`（**不夹值、不换缺省**；
 *       判据置于任何落笔之前 ⇒ `out` **逐字节未改写**）。
 * @note **信息不丢**：detail 形态仍持有那些值，工时模块的 NaN 传播契约与其
 *       诊断照旧；`XnSimReport_Serialize` 的**文本面**也照旧显式写出 `nan`
 *       （**披露面 ≠ 机器消费面**）。
 * @note **不读不判**：材料段 / 工时段**未提供**（`structSize == 0`）时本入口
 *       投影的是 **0**、**不读**那些字段 ⇒ 此时**不判**。
 * @note **投影是有损的，这是刻意的**：门面的字段集固定且已冻结，装不下问题
 *       清单、覆盖披露、空切问题与最大侵入量。故 `out->nHits` 只计**命中类**
 *       问题（`nGouge` + `nClash`），`out->maxGouge` 只带过切深度；
 *       完整信息在 `XnSimReportDetail` 形态里。
 * @note 材料字段的映射：`removedVol` ← `material.cutVolume`、
 *       `stockLeft` ← `material.stockVolume`、`toolLifePct` ←
 *       `material.toolLifePct`（`toolLifeValid` 为 0 时该值**不可估算**，
 *       投影写 0；**门面的 `XnSimReport` 无"不可估算"标志位**，故调用方
 *       若要区分"未磨损"与"不可估算"，须读 detail 形态的 `material`）。
 */
XnStatus XnSimReport_ToFacade(const XnSimReportDetail* rep, XnSimReport* out);

/**
 * @brief 取问题分类的**稳定 ASCII 记号**。[STABLE]
 * @param[in] kind 问题分类（`XnSimIssueKind` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 * @note 记号供 CI 逐字节比对与 UI 解析，**不随语言环境变化**。
 */
const char* XnSimReport_IssueText(XnSimIssueKind kind);

/**
 * @brief 取量值单位的**稳定 ASCII 记号**。[STABLE]
 * @param[in] measure 量值单位（`XnSimMeasure` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 */
const char* XnSimReport_MeasureText(XnSimMeasure measure);

/**
 * @brief 取命中对象的**稳定 ASCII 记号**。[STABLE]
 * @param[in] target 命中对象（`XnSimTarget` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。
 */
const char* XnSimReport_TargetText(XnSimTarget target);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_REPORT_H */
