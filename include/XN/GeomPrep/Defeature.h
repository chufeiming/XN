/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Defeature.h
 *  模块:   geomprep（L4 几何准备） / defeature（工艺去特征）
 *  职责:   按刀具有效半径判定不可加工特征，产出不可达报告与所需最小刀具半径
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层是"工艺可达性"的执行者，不是几何简化的执行者**（《04 篇》§2.1 核心
 *      裁决）。XK 的 `XkRepair_Defeature` 与本层同名不同物：前者以尺寸阈值
 *      `minSize` 判"这个特征不值得保留"，产出**简化后的新体**、源体不变、有损；
 *      本层以**刀具有效半径** `R_eff` 判"这个特征在任何刀路下都必然欠切"，产出
 *      **判定结果**、几何一字不改。二者语义方向相反，故**本层不调用 XK 的
 *      `XkRepair_Defeature`**（《04 篇》§7 边界总表）。
 *
 *      **为什么零件几何一个字都不能动**：零件 B-Rep 是 L9 仿真比对、L11 加工报表
 *      与 G6 门禁的**验收基准**（《04 篇》§2.1 被否决方案 A 第 1 条）。拿简化体
 *      出刀路，会出现"仿真通过却与实物不符"——这比不做去特征更危险。所以本层输出
 *      的模型引用是**几何准备后的体**（缝合/治愈后体，见 `Prep.h` 的 MERGE/SEW
 *      阶段），**不是**"剔除掉小圆角后的体"。
 *
 *      **深径比条目记入报告而不发 `XN_TOOL_FRACTURE_RISK`**：《04 篇》§2.2 判定表
 *      写的是返回 TOOL 段该码，但错误码归属必须等于**实际发出阶段**
 *      （01 篇 §6.5）——本层发出 TOOL 段会把诊断路由甩给刀具库。故 `XN_UNREACH_SLENDER`
 *      作为**记录**落到报告，由真正拥有崩刀判据的 L2/L11 在处置该记录时发出那个
 *      MILD 告警。这样既保留了原文的告警意图，又不违反段归属纪律。
 *
 *      ★ **订正（2026-10-23，W243；台账条目待登记）：上面这段是「假承诺」**
 *      ——它承诺「由真正拥有崩刀判据的 L2/L11 发出那个 MILD 告警」，而
 *      **`XN_TOOL_FRACTURE_RISK` 当前不由任何层发出**（实测：全 `src/` 目录内该码只出现在
 *      注册表 TU `src/Core/Status.cpp` 的文本表与严重级 switch，**无任何 `return`
 *      实站点** ⇒ 零生产者；L2 的 `src/Tool/Tool.cpp` 与 L11 的 `src/Plan/` 下 5 个 TU
 *      **各自 0 次**；那条 `XN_UNREACH_SLENDER` 记录在 `src/` 目录内也只有产出点
 *      `src/GeomPrep/Defeature.cpp` **一处**，**无任何层在处置它**）。
 *      **为什么接不上**：该码属 **TOOL 段** ⇒ 按 01 篇 §6.5「错误码归属必须等于实际
 *      发出阶段」⇒ 应由**拥有崩刀判据的层**发出；而 **L2（刀具库）在依赖方向上低于
 *      L4（几何准备）**（00 篇 §3「依赖方向：只允许向下」）⇒ **L2 不能反向依赖 L4 的
 *      记录** ⇒ 该记录从 L4 流向 L2 的路径**与「依赖只向下」冲突**；L11 在层序上高于
 *      L4（方向不冲突），但**当前同样未接线** ⇒ 「L2/L11」这个含糊表述**在两个候选层
 *      上都不成立**。
 *      ⇒ **这不是「接线未做完」的能力缺口，而是公共契约里的假承诺**（契约违背类
 *      缺陷）⇒ **接线不是一行改动，是一项独立设计**（负责人已单独登记为待办，
 *      **不在本波**）。
 *      **本层行为不变**：深径比条目**仍只作为记录**落到报告（`XN_UNREACH_SLENDER`），
 *      **本层不发** `XN_TOOL_FRACTURE_RISK`；**本波不改任何码值、不新增任何实现**。
 *
 *      **`XN_HAVE_XK` 降级契约**：本头不 `#ifdef`，条件只约束实现。未链接 XK 时
 *      `XnDefeat_Analyze` 返回 `XN_NOT_IMPLEMENTED`（Core 段、MILD 级）；
 *      `Ask*` / `CheckTool` / `Delete` 只读本层已建记录，**完全不受影响**。
 *      本头**不 include 任何 XK 头**（理由同 `GeomSet.h` 文件头：公共头硬 include
 *      会让"无 XK 也能构建"落空，并把公共 ABI 绑到 XK 版本上）。
 *
 *      **失败分类走"失败期出参"而非报告（rev3）**：`XnDefeatReport.fault` 只在
 *      **成功**路径被写 ⇒ 失败路径写它即违反失败契约（17 篇 §3.1）⇒ **失败分类
 *      在结构上就不能由报告承载** ⇒ `XnDefeat_Analyze` 增**专门出参** `faultOut`
 *      （**可空** = 调用方不取分类 ⇒ 本层照常工作）。分类取值域 = `XnPrepFault`
 *      （**只追加**）：无体 / 句柄悬空 / 跨区 ⇒ `XN_PREPFAULT_NO_BODY`；**调用方**
 *      给的判据非法（`toolREff <= 0` / `minFeatRadius` 与刀具能力冲突 / 判据
 *      非有限）⇒ `XN_PREPFAULT_TOL_BAD`；**几何**度量或有效容差非有限 ⇒
 *      `XN_PREPFAULT_NONFINITE`（**几何责任**）；其余 ⇒ `XN_PREPFAULT_OTHER`。
 *      **如实登记**：本入口**不产生** `XN_PREPFAULT_NONMANIFOLD` /
 *      `XN_PREPFAULT_STOCK_SMALL`（这两个分类属于 L4 的**其它**入口——缝合 /
 *      毛坯装入，见 `Prep.h` / `Stock.h`）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、geomprep/geomset
 *  导出:   XnDefeatOpts、XnDefeatRec、XnDefeatVerdict、XnDefeatLogEntry、
 *          XnDefeatReport、XnDefeat_Analyze / _Ask / _AskRecs / _AskLogs /
 *          _CheckTool / _Delete
 *  不变量: 记录下标 `elem` ∈ `[-1, 判定体的面数)`；`size > 0`；
 *          `report->tolEff` 与全部 `rec[i].tolEff` 相等；
 *          `report->minFeatRadius` >= `report->toolREff`（判据不得宽于刀具能力）；
 *          `logs[i]` 与 `recs[i]` 同序一一对应且 `elem` 相等（轨迹与记录同源）
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  **注释订正（零 ABI、零行为变化）**：文件头「深径比条目记入报告
 *                    而不发 `XN_TOOL_FRACTURE_RISK`」一段原承诺「由真正拥有崩刀判据的
 *                    L2/L11 发出那个 MILD 告警」⇒ 实测**当前不由任何层发出**（零生产
 *                    者）⇒ 保留原句作考古线索，并在其后**如实陈述**「当前不由任何层
 *                    发出」与**为什么接不上**（TOOL 段的码由拥有崩刀判据的层发出，而 L2
 *                    在依赖方向上低于 L4 ⇒ 不能反向依赖 L4 的记录）⇒ 接线是**一项独立
 *                    设计**（负责人已单独登记为待办，不在本波）⇒ **本层行为不变**。
 *      2026-10-20  rev3  **签名变更（0.2.0 清单第 9 项）**：`XnDefeat_Analyze` 增
 *                    一个**失败分类出参** `XnPrepFault* faultOut`（**失败期通道**）。
 *                    起因：失败时只报 `XN_PREP_FAULT` ⇒ 调用方拿不到细分（是几何
 *                    非有限？非流形？容差非法？毛坯装不下？）。**为什么不能借用
 *                    报告**：`XnDefeatReport.fault` 只在**成功**路径被写（失败契约
 *                    ——除 `XN_OVERFLOW` 外的一切失败**必须不写**出参，17 篇 §3.1）
 *                    ⇒ 写了就违约、不写就没信息 ⇒ **失败分类在结构上就不能由报告
 *                    承载** ⇒ 必须走**专门的失败期出参**。
 *                    **破坏性面**：仅本入口签名变更（既有类型与字段**一字未改**）
 *                    ⇒ 0.1.0 未发布期间改 ⇒ 无外部兼容负担。
 *      2026-10-13  rev1  初版（阶段一：L4 几何准备契约冻结；输出模型引用取"几何
 *                    准备后的体"而非"剔除后的体"，见《04 篇》§2.1 裁决）
 *      2026-10-20  rev2  **只追加**：补 `XnDefeat_AskLogs` 判决轨迹读出口 +
 *                    `XnDefeatVerdict` / `XnDefeatLogEntry` 两个新类型（D-116）。
 *                    起因：`XnDefeatOpts.keepLog`「非 0 = 保留逐条判定日志
 *                    （可审计）」此前**只被写、从不被读** ⇒ 宿主承诺"要审计轨迹"
 *                    却拿不到任何轨迹 ⇒ "日志区只增内存不增信息量"（80 KiB/实体）。
 *                    处置选**只追加式入口**（不改 `XnDefeatRec` 布局 ⇒ 无需版本
 *                    递增）；既有类型与函数**一字未改**，只追加不重排。
 *============================================================================*/
#ifndef XN_GEOMPREP_DEFEATURE_H
#define XN_GEOMPREP_DEFEATURE_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 工艺去特征判定选项（版本化）[EVOLVING]
typedef struct XnDefeatOpts {
    int32_t structSize;    ///< 必须为 `sizeof(XnDefeatOpts)`；版本化打头
    double  toolREff;      ///< 刀具有效半径 R_eff（mm；> 0；含磨损量，见 Tool.h）
    double  minFeatRadius; ///< 最小特征半径判据（mm；<= 0 = 取 `toolREff`，即零留量）
    double  apMin;         ///< 最小切深 A_p_min（mm；<= 0 = 取引擎默认）
    double  slenderMax;    ///< 深径比上限（<= 0 = 取默认 5，《04 篇》§2.2）
    int32_t keepLog;       ///< 非 0 = 保留逐条判定日志（可审计，默认关）
} XnDefeatOpts;

/// 单条工艺判定记录（每条对应一处被检查的特征）[STABLE]
typedef struct XnDefeatRec {
    XnUnreachKind kind;   ///< 特征类别（决定 `size` 取 ρ / h / w / t 之一）
    int32_t      elem;    ///< 定位下标（索引域为**判定体的面序**；-1 = 不可定位）
    double       size;    ///< 量化值（mm）
    double       reqREff; ///< 加工该特征所需的最小刀具半径（mm）
    XnVec3       at;      ///< 位置代表点（零件系，mm）
    double       tolEff;  ///< 判定所用有效容差（mm；复现性关键）
} XnDefeatRec;

/// 单条工艺判定的**判决结论**（`XnDefeatLogEntry.verdict` 的取值域）[STABLE]
typedef enum XnDefeatVerdict {
    XN_DEFEAT_VERDICT_REACHABLE   = 0,  ///< 可达：刀具能加工该特征
    XN_DEFEAT_VERDICT_UNREACHABLE = 1,  ///< 不可达：任何刀路下都必然欠切
    XN_DEFEAT_VERDICT_UNLAYERABLE = 2   ///< 不可分层：台阶 h < A_p_min
} XnDefeatVerdict;

/// 单条工艺判定的**判决轨迹**（`keepLog != 0` 时随判定实体保留；与记录
/// **同序、一一对应**）[STABLE]
typedef struct XnDefeatLogEntry {
    int32_t        elem;     ///< 定位下标（判定体的面序；-1 = 不可定位）
    XnUnreachKind  kind;     ///< 特征类别（与 `XnDefeatRec.kind` 同义）
    XnDefeatVerdict verdict; ///< 判决结论（可达 / 不可达 / 不可分层）
    int32_t        reserved0;///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double         size;     ///< 量化值（mm）
    double         reqREff;  ///< 加工该特征所需的最小刀具半径（mm）
    double         tolEff;   ///< 判定所用有效容差（mm；复现性关键）
} XnDefeatLogEntry;

/// 去特征判定汇总（`XnDefeat_Analyze` 所建实体的属性视图）[EVOLVING]
typedef struct XnDefeatReport {
    int32_t     structSize;    ///< 必须为 `sizeof(XnDefeatReport)`；版本化打头
    XnPrepFault fault;         ///< 执行失败分类（成功时为 `XN_PREPFAULT_OK`）
    int32_t     nRec;          ///< 记录总数（含判定为"可加工"的特征，不止不可达者；每面至多一条）
    int32_t     nUnreach;      ///< 判定为"不可加工"的记录数
    int32_t     nUnlayerable;  ///< 判定为"不可分层"的台阶数（《04 篇》§2.2）
    int32_t     pad0;          ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnHandle    body;          ///< 判定所依据的模型引用（缝合/治愈后体；0 = 未缝合）
    int32_t     nFace;         ///< 参与判定的面数
    int32_t     pad1;          ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double      tolEff;        ///< 本轮判定所用有效容差（mm）
    double      toolREff;      ///< 本轮生效的刀具有效半径（mm）
    double      minFeatRadius; ///< 本轮生效的最小特征半径判据（mm）
} XnDefeatReport;

/**
 * @brief 执行工艺去特征判定，建判定实体。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  body 判定所依据的模型引用（XK 体的外部引用句柄，通常是缝合后体）。
 * @param[in]  opts 判定选项（`opts->structSize` 必须为 `sizeof(XnDefeatOpts)`）。
 * @param[out] out  接收判定实体句柄。
 * @param[out] faultOut 接收**失败分类**（可空 = 不取；成功时写 `XN_PREPFAULT_OK`；
 *                      失败时写**具体分类**——例如几何度量非有限 ⇒
 *                      `XN_PREPFAULT_NONFINITE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符或 `opts->toolREff <= 0`。
 * @retval XN_STALE_HANDLE `body` 悬空。
 * @retval XN_WRONG_PARTITION `body` 属其它分区。
 * @retval XN_PREPFAULT_NONMANIFOLD 判定体的边/面非流形，邻接关系不可用。
 * @retval XN_OOM 记录数组超出 Arena 配额。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**。
 * @note **判定不修改 `body` 指向的几何**，也不产出任何简化体（《04 篇》§2.1）。
 *       本入口是幂等的：同一 `body` + 同一 `opts` 必得同一记录集（P6 确定性）。
 * @note **失败分类经 `faultOut` 带出（不靠报告——报告只在成功路径被写）**：
 *       `XnDefeatReport.fault` 只在**成功**路径被写 ⇒ 失败路径写它即违反失败
 *       契约（17 篇 §3.1：除 `XN_OVERFLOW` 外的一切失败必须不写调用方出参）
 *       ⇒ **失败分类在结构上就不能由报告承载** ⇒ 必须走**专门的失败期出参**。
 *       `faultOut` **可空**（传 `NULL` = 调用方不取分类 ⇒ 本层照常工作、不崩）。
 * @note **失败路径不改写其它出参**：任何失败路径上 `*out`（判定实体句柄）
 *       **逐字节未改写**；本入口**只**在失败时写 `*faultOut`。
 */
XnStatus XnDefeat_Analyze(int32_t part, XnHandle body, const XnDefeatOpts* opts,
                          XnHandle* out, XnPrepFault* faultOut);

/**
 * @brief 读取去特征判定汇总。[STABLE]
 * @param[in]  h   判定实体句柄。
 * @param[out] out 接收汇总（`out->structSize` 必须为 `sizeof(XnDefeatReport)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 本视图为**值拷贝**（无指针成员），可安全缓存；逐条记录请走
 *       `XnDefeat_AskRecs`（两段式）而不是从本视图取借用指针。
 */
XnStatus XnDefeat_Ask(XnHandle h, XnDefeatReport* out);

/**
 * @brief 取判定记录清单（两段式）。[STABLE]
 * @param[in]  h   判定实体句柄。
 * @param[out] buf 接收记录数组（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap `buf` 的容量（元素数）。
 * @param[out] n   接收记录数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针或 `cap < 0`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **失败契约**（《17 篇》§3.1 主表）：除 `XN_OVERFLOW` 外的一切失败
 *       **必须不写** `*n` 与 `buf`；`*n` 只在 `XN_OK` / `XN_OVERFLOW` 时有意义，
 *       **判码在前、读 `*n` 在后**。
 * @note 记录含"可加工"者（供报表与 UI 展示完整判定过程）；只关心不可达者请按
 *       `rec[i].kind` 过滤，或先用 `XnDefeat_Ask` 读 `nUnreach` 判断是否有。
 * @note **完整判定过程可查**：每条记录对应一处**被判定过的**特征（不只违规者），
 *       判决结论（可达 / 不可达 / 不可分层）在 `XnDefeat_AskLogs` 的 `verdict`
 *       字段里，与记录**同序、一一对应**（`logs[i].elem == recs[i].elem`）。
 */
XnStatus XnDefeat_AskRecs(XnHandle h, XnDefeatRec* buf, int32_t cap, int32_t* n);

/**
 * @brief 取逐条判定判决轨迹（两段式）。[STABLE]
 * @param[in]  h   判定实体句柄。
 * @param[out] buf 接收判决轨迹数组（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap `buf` 的容量（元素数）。
 * @param[out] n   接收轨迹条数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针或 `cap < 0`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **失败契约**（《17 篇》§3.1 主表）：除 `XN_OVERFLOW` 外的一切失败
 *       **必须不写** `*n` 与 `buf`；`*n` 只在 `XN_OK` / `XN_OVERFLOW` 时有意义，
 *       **判码在前、读 `*n` 在后**。
 * @note **`keepLog == 0` 不是错误**：`XnDefeatOpts.keepLog` 的头注是
 *       「非 0 = 保留逐条判定日志（可审计，默认关）」，关闭时判定实体
 *       **根本不含**日志区（载荷更小 ⇒ 占用可观测）⇒ 本入口返回 `XN_OK`
 *       且 `*n = 0`。
 * @note 轨迹条目与 `XnDefeat_AskRecs` 的记录**同序、一一对应**
 *       （`logs[i]` 对应 `recs[i]`）⇒ 审计者可用同一 `elem` 关联两者。
 * @note 本入口是 **`keepLog` 的读出口**（D-116）：在此之前 `keepLog` 只被写、
 *       从不被读 ⇒ 审计者拿不到任何轨迹（"日志区只增内存不增信息量"）。
 */
XnStatus XnDefeat_AskLogs(XnHandle h, XnDefeatLogEntry* buf, int32_t cap, int32_t* n);

/**
 * @brief 校核给定刀具能否加工该判定所覆盖的特征。[STABLE]
 * @param[in] h    判定实体句柄。
 * @param[in] tool 刀具句柄（L2 刀具实体）。
 * @return XnStatus 返回 `XN_OK` 表示可加工；`XN_PREP_TOO_FINE` 表示刀具有效半径
 *         超过最小特征半径，刀具进不去。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_TOOL_FAULT `tool` 句柄悬空或几何不自洽。
 * @note **段归属与 `Tool.h` 保持一致**：`XnTool_CheckFeature` 把"刀具过不了最小
 *       特征"表达为 `XN_PREP_TOO_FINE`（PREP 段而非 TOOL 段），理由是"这是几何
 *       准备阶段的判据"。本入口是该判据在 L4 的执行点，故用**同一个**码——
 *       同一判据在不同层报不同段，会让诊断路由无法归因。
 */
XnStatus XnDefeat_CheckTool(XnHandle h, XnHandle tool);

/**
 * @brief 删除去特征判定实体。[STABLE]
 * @param[in] h 判定实体句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @warning **不级联**：本实体只是判定结果，删除它不影响零件几何，
 *          也不撤销已挂到 `XnGroup.geomSet` 上的几何集合。
 */
XnStatus XnDefeat_Delete(XnHandle h);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_GEOMPREP_DEFEATURE_H */