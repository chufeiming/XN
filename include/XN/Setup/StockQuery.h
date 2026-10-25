/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   StockQuery.h
 *  模块:   setup（L5 工艺建模） / stockquery（残料模型查询接口）
 *  职责:   残料模型的只读查询面：厚度/已加工标记/区域/角区/可达性/来源权威性
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头是清根（Rest Machining）能否真正实现的唯一闸门。** 清根的本质是
 *      "按前一刀的结果定位残余"——没有可查询的残料，这个策略根本不存在
 *      （06 篇 §4.1）。本头把 06 篇 §4.5 反推出的七个查询固化为可编译的契约。
 *
 *      **双表示的分工在本接口上落地**（06 篇 §4.2）：分层高度场支撑区域清除、
 *      等高层轮廓与型腔底面（本头的区域/层轮廓/厚度查询）；边界曲线支撑侧铣
 *      余量、清根刀具可达性与型腔侧壁（本头的侧壁距离/壁面曲线/口袋半径
 *      查询）。两者缺一，高度场表达不了的竖直壁信息就会丢——那是报废级错误。
 *
 *      **"已加工面标记"是本头最要紧的一条**：它**不能**从"厚度 < 毛坯厚度"
 *      推出（毛坯本来就薄的地方永远满足该条件，却从未被加工过）。把"有残留"
 *      与"有资格清"混为一谈，会让清根去切未加工的表面——**过切**。
 *      故本头以 `XnMachinedState` **三态**承载该信息：已加工 / 未加工 /
 *      **不可得**。第三态是预测来源残料的真实处境（预测路径无此信息），
 *      调用方**不得**把它当成"已加工"。
 *
 *      **残料来源三态**（`XnStockSource`）承载权威性：预测 / 仿真权威 / 实测。
 *      06 篇 §4.6 的纪律在此成为可执行闸门——预测残料不得被贴上权威标签，
 *      清根策略据此决定是否拒绝生成（见 `Rest.h` 的信任要求）。
 *
 *      **只读且确定性**：本头的查询入口一律不改写残料状态，且同一残料状态
 *      必给出同一答案（可复现是残差分析的验收前提）。
 *      **"没有残料"是正常结果，不是失败**：查无残料时返回成功并以出参表明
 *      "此处无料"；**查询失败**才返回错误码。两者混为一谈会让清根把
 *      "查不到"当成"没残料"而静默跳过一整片区域。
 *
 *      **写入面与查询面分离**：残料模型的数据归 L5 所有，L9 的仿真更新不得
 *      绕过本组直接改写模型内部结构。故本头末尾另设一组**写入面**入口
 *      （来源声明、已加工标记、残料推进、基准面抬高），仅供 L9 残料更新路径调用；
 *      它们与查询面在命名上以 `XnStockModel_` 前缀区分。
 *
 *      **rev2（2026-10-20，负责人裁决 D-44）——写入面调用方限定放宽至 L11**：
 *      10 篇 §3 的残料三态里，"实测回写"含**在机测量 / 手动修正**两种；其中
 *      "在机测量闭环"按 12 篇 §6 属 MES 层、本期不做，但**"手动修正"是 XN 自己
 *      的职责**（人工输入若干点的残料厚度，XN 回写并驱动工艺闭环校准）。
 *      而 L11 Plan 的实测回写路径此前被这条限定挡在门外，只能把
 *      `XnProbe_ApplyMeasured` 悬成诚实桩——**桩的真正原因是调用方限定，
 *      不是"残料模型无处可写"**（列级写入面 `XnStockModel_MarkMachinedColumn` /
 *      `XnStockModel_TrimColumn` 一直都在）。
 *      故将调用方限定放宽为"L9 残料更新路径 **与** L11 实测回写路径"。
 *      **"仅限调用方"的纪律不变**：写入面仍非查询面，仍不得被 App 层直接调用。
 *
 *      **待新增契约登记**（本组不修改既有头）：
 *      ① `Setup.h` 的 `XnStockModel` 只有二值 `predicted`，承载不了"实测"这
 *         一第三态；建议尾部追加来源字段并提 `structSize`。
 *      ② 残料模型的快照/回滚入口（06 篇 §7 的 L5-d）本头未冻结。
 *      ③ `Rest.h` 需包含本头，并按本头的查询集合实现清根判定。
 *
 *      **层向约束**：本头属 L5，可向下依赖 L4 及以下，**不得**被 L4/L3 依赖。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、geomprep/geomset、setup/setup
 *  导出:   XnStockSource、XnMachinedState、XnStockProbe、XnStockRegion、
 *          XnStockRegionStat、XnStockCornerQuery、XnStockCorner、
 *          XnStockReachQuery、XnStockReach、XnStockBoundary、XnStockModelInfo
 *          及 StockQuery / StockModel 写入面系列入口
 *  不变量: 查询入口只读且确定性——同一残料状态必给出同一答案；
 *          `source == XN_STOCKSRC_PREDICTED` 当且仅当 `predicted != 0`；
 *          除 `XN_OVERFLOW` 外，一切失败**不写**出参
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev7  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                   组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：①
 *                   `XnStockQuery_Region` / `XnStockQuery_Corner` 的 `@retval` **补
 *                   `XN_NOT_IMPLEMENTED`**；② `XnStockQuery_LayerContour` **补齐 D-38
 *                   的第三处**（原文要求 `out->structSize`，而 `XnStockBoundary`
 *                   **无该字段** ⇒ 照 D-38"改契约描述、不改结构体"删掉该措辞）＋补
 *                   `@retval XN_NOT_IMPLEMENTED` ＋**统一借用视图寿命口径**（随
 *                   `XnStockQuery_Boundary`：实现私有暂存区 / 线程局部）。
 *      2026-10-21  rev6  W147：**残料列改为「双底列」**（`{T, F, B}`）+ **新增
 *                    写面** `XnStockModel_SetFloor`（**纯注记 + 追加 1 个符号**）：
 *                    ① `XnStockProbe.capThk` / `floorZ` 的语义补注（**公式一字
 *                    未改**；`floorZ` = 本地已加工基准面、`capThk` = 其上的帽厚
 *                    ⇒ **角区列上有意义**、**未加工列上等于毛坯全高**）；
 *                    ② `Probe` 的 rev9 登记（rev4 里"当前列模型无法表达"那句
 *                    **已消解**；剩余缺口收窄为**角区列无生产者** + 记录级聚合
 *                    不可得）；③ `Corner` 的 rev9 登记（**桩的原因已收窄** +
 *                    **P6 判据与保守带**（带宽 = 1 格 = `cellXY`）的文档化 +
 *                    `minPocketR` **不可用于 P6 判据**的登记）；④ `TrimColumn`
 *                    补"**回滚 ≠ 回填**"；⑤ `WallDist` / `Boundary` 补"**壁含帽
 *                    的侧面**"（**派生壁行为逐位不变**）；⑥ **新增**
 *                    `XnStockModel_SetFloor`（**追加式**、+1 公共符号 ⇒ **ABI
 *                    基线须由负责人重拍**；**零消费者** ⇒ 不是"功能已交付"）。
 *                    **结构体布局、既有函数签名、枚举一个未改** ⇒ 零破坏性变更
 *                    （不触发 D-153 ③）。
 *      2026-10-21  rev5  **D-175 负责人订正（纯注释、零布局变化、零 ABI）**：① 把
 *                    `Boundary` 的 `@note 借用视图` 里"点数组与起点数组均随**残料模型**
 *                    存活"**改写**为实际语义（**实现私有暂存区 / 线程局部** ⇒ 视图
 *                    **在下一次 P4 / P5 调用前有效**）——原句与 W141 新加的注记
 *                    **自相矛盾**（一个说"随模型存活"、一个说"随调用失效"）⇒ 契约里
 *                    不留对撞的两句；② 把 `Boundary` 的 `@param` / `@retval` 里
 *                    "`out->structSize` 须为 `sizeof(XnStockBoundary)`"**订正**为
 *                    事实（该结构体**根本没有 `structSize` 字段** ⇒ 那一项校验
 *                    **不可实现、也不可满足**）⇒ 公开头**不承诺不存在的字段**；
 *                    ③ 补"本结构体**未版本化**"注记（将来加 `structSize` 属
 *                    **破坏性变更**，只能走"新结构体 + 新入口"）。**结构体布局、
 *                    函数签名、枚举一个未改**。
 *      2026-10-21  rev4  W141：补 `WallDist` / `Boundary` 两个入口的**派生壁**注记
 *                    （**纯注释，零 ABI**：壁是**从列高度场的相邻列台阶导出**的
 *                    **轴对齐阶梯壁** ⇒ 距离/位置精度 **O(cellXY)**（0.25mm）⇒
 *                    **不是**精确曲面距离）+ **零消费者**登记（仓内无生产调用方 ⇒
 *                    **为未来铺路**，非"功能已交付"）+ 借用视图**存储寿命**的
 *                    **已登记未决语义**说明。**未新增字段、未改 `structSize`**
 *                    ⇒ 零布局变化（不触发 D-153 ③）
 *      2026-10-20  rev3  W82：补"残料模型包围盒下界角（`model->bbMin`，**可写**
 *                    字段）非有限 ⇒ `XN_BAD_PARAM`"的 `@retval`（`Probe` /
 *                    `TopZ` / `Thickness` / `Machined` / `Region`）——**纯注释，
 *                    零 ABI**
 *      2026-10-20  rev2  W53：补 `Corner` / `Reach` / `Region` 的"**非有限浮点入参
 *                    ⇒ `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，D-94 第三类）
 *      2026-10-19  rev1  初版（阶段一：L5 残料查询契约冻结；残料模型组）
 *============================================================================*/
#ifndef XN_SETUP_STOCKQUERY_H
#define XN_SETUP_STOCKQUERY_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Setup/Setup.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 残料来源（权威性三态）[STABLE]
typedef enum XnStockSource {
    XN_STOCKSRC_NONE      = 0,  ///< 哨兵：来源未指定（非法值，实现须拒绝）
    XN_STOCKSRC_PREDICTED = 1,  ///< 预测更新：刀路生成阶段按扫掠体估算
    XN_STOCKSRC_SIMULATED = 2,  ///< 仿真权威更新：逐 Move 精确判定（L9 回写）
    XN_STOCKSRC_MEASURED  = 3   ///< 实测回写：在机测量 / 手动修正
} XnStockSource;

/// 已加工面标记的三态 [STABLE]
typedef enum XnMachinedState {
    XN_MACHINED_NO  = 0,  ///< 未被前序工序切削过（**无资格被清根**）
    XN_MACHINED_YES = 1,  ///< 已被前序工序切削过（**有资格被清根**）
    XN_MACHINED_NA  = 2   ///< 不可得：残料来源不携带该信息（预测更新）
} XnMachinedState;

/** 残料点查询结果（一次查询答完清根的多数判据）[EVOLVING]
 *
 *  @note **本结构体是"该点有没有资格被加工"的完整回答**——厚度只回答
 *        "还有多少材料"，`machined` 才回答"有没有资格动它"。两者缺一，
 *        清根就会过切（见文件头"已加工面标记"）。
 *  @note `machined` 为 `XN_MACHINED_NA` 时，调用方**不得**据此推断"未加工"，
 *        也**不得**据此推断"已加工"；该态的正确处置是拒绝在此处生成刀路，
 *        或改用仿真权威残料重来。
 * @note **rev9 订正（W147 · 双底列）——`floorZ` 的语义**：本字段是**本地已加工
 *        基准面 F**（= 毛坯下界或实测基准）⇒ **不是**该列自身切到的最低面
 *        （那是**内部量** `baseZ`，**不对外暴露**）⇒ 角区列（工具没够到、自身
 *        从未被切，但邻域已加工到 30）上本字段报 **30**，而该列自身的底面是 0。
 * @note **rev9 订正（W147 · 双底列）——`capThk` 的语义**：本字段 = **残料帽厚度**
 *        = `topZ` − `floorZ` = **本地已加工基准面之上的那一层** ⇒ ① 被
 *        `TrimColumn` **切过**的列**仍恒为 0**（`T = F`）；② **角区列**上
 *        **有意义**（`F ≠ B` ⇒ 帽厚 > 0 —— 此前恒 0 ⇒ **角区残料无处可存**）；
 *        ③ **未加工列**上它等于**毛坯全高**（**事实，不是缺陷**）⇒ 调用方
 *        **须先按 `machined` 过滤**再判窗口（`machined` 为 `XN_MACHINED_NA`
 *        时该字段**不可用于任何判定**）。
 */
typedef struct XnStockProbe {
    int32_t         structSize;  ///< 必须为 `sizeof(XnStockProbe)`；版本化打头
    int32_t         hasResidual; ///< 非 0 = 该列仍有余料（**无余料亦返回 `XN_OK`**）
    XnMachinedState machined;    ///< 该列的已加工面标记（三态；见 `XnMachinedState`）
    int32_t         pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double          topZ;        ///< 残料柱顶高度（工件系 Z，mm）
    double          floorZ;      ///< 该列已加工基准面高度（工件系 Z，mm）；**本地已加工基准面 F**（rev9）
    double          capThk;      ///< 残料帽厚度 = `topZ` − `floorZ`（mm；**被切过的列恒为 0**，见 @note rev4）；**rev9：角区列上为真值**
    double          minPocketR;  ///< 该处刀具可达的最小口袋半径（mm）
} XnStockProbe;

/// 残料查询区域（盒域 + 可选面限定；工件系）[STABLE]
typedef struct XnStockRegion {
    int32_t  structSize; ///< 必须为 `sizeof(XnStockRegion)`；版本化打头
    int32_t  face;       ///< 几何集内面下标（-1 = 不限面）
    int32_t  pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t  pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnHandle geomSet;    ///< 面下标所属几何集（`face >= 0` 时必填；0 = 无）
    XnVec3   bbMin;      ///< 盒域最小角（工件系，mm）
    XnVec3   bbMax;      ///< 盒域最大角（工件系，mm）
} XnStockRegion;

/// 区域残料统计（区域查询的合并出参）[EVOLVING]
typedef struct XnStockRegionStat {
    int32_t structSize;  ///< 必须为 `sizeof(XnStockRegionStat)`；版本化打头
    int32_t hasResidual; ///< 非 0 = 区域内存在残料（**"无残料"是正常结果**）
    int32_t nMachined;   ///< 采样列中已加工标记为 `XN_MACHINED_YES` 的列数
    int32_t nSampled;    ///< 采样列总数
    int32_t pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  thkMin;      ///< 区域内残料帽厚度下界（mm；无残料时 0）
    double  thkMax;      ///< 区域内残料帽厚度上界（mm；无残料时 0）
    double  thkAvg;      ///< 区域内残料帽厚度均值（mm；无残料时 0）
    double  residualVol; ///< 区域内残料体积（mm³；无残料时 0）
} XnStockRegionStat;

/// 角区（前一刀未到的角落）提取请求 [EVOLVING]
typedef struct XnStockCornerQuery {
    int32_t  structSize; ///< 必须为 `sizeof(XnStockCornerQuery)`；版本化打头
    int32_t  face;       ///< 限定几何集内面下标（-1 = 全部面）
    int32_t  pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t  pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnHandle geomSet;    ///< 面下标所属几何集（`face >= 0` 时必填）
    double   prevToolR;  ///< 前一刀的等效半径（mm；用于判定"前刀未到"）
    double   tMin;       ///< 残料帽厚度窗口下界（mm）
    double   tMax;       ///< 残料帽厚度窗口上界（mm）
    double   minPocketR; ///< 角区判定的最小口袋半径阈值（mm）
} XnStockCornerQuery;

/// 角区记录（前刀未到的角落）[STABLE]
typedef struct XnStockCorner {
    int32_t face;       ///< 所属几何集面下标（-1 = 未定面）
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnVec3  center;     ///< 角区代表点（工件系，mm）
    XnVec3  normal;     ///< 所在面外法向（工件系；单位向量）
    double  minPocketR; ///< 角区最小内切圆半径（mm）
    double  maxThk;     ///< 角区内最大残料帽厚度（mm）
    double  area;       ///< 角区面积（mm²）
} XnStockCorner;

/// 可达性判定请求（与不可达报告联动）[EVOLVING]
typedef struct XnStockReachQuery {
    int32_t         structSize; ///< 必须为 `sizeof(XnStockReachQuery)`；版本化打头
    int32_t         nUnreach;   ///< `unreach` 数组长度（>= 0）
    int32_t         pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t         pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnUnreach* unreach;   ///< 不可达特征报告（**只读**；下标域见 `XnGeomSet`）
    double          toolR;      ///< 待判定的刀具等效半径（mm）
    double          tMin;       ///< 残料帽厚度窗口下界（mm；<= 0 = 不限）
    double          tMax;       ///< 残料帽厚度窗口上界（mm；<= 0 = 不限）
} XnStockReachQuery;

/// 可达性判定结果（逐条对应不可达报告记录）[STABLE]
typedef struct XnStockReach {
    int32_t index;       ///< 对应不可达报告中的记录下标
    int32_t reachable;   ///< 非 0 = 该列帽厚落在窗口内**且**以给定刀具半径可进入
    int32_t hasResidual; ///< 非 0 = 该处仍有残料（**无残料亦返回 `XN_OK`**）
    int32_t pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  maxThk;      ///< 该处最大残料帽厚度（mm）
    double  minPocketR;  ///< 该处最小口袋半径（mm）
} XnStockReach;

/// 残料边界折线集合（**借用视图**；随残料模型存活）[STABLE]
typedef struct XnStockBoundary {
    int32_t       nContour; ///< 折线条数（>= 0）
    int32_t       nPt;      ///< 全部折线的点总数（>= 0）
    int32_t       pad0;     ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t       pad1;     ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnVec3* pt;       ///< 折线点（**借用视图**；随残料模型存活）
    const int32_t* start;   ///< 每条折线在 `pt` 中的起点下标（借用视图）
} XnStockBoundary;

/// 残料模型的能力与来源视图（版本化）[EVOLVING]
typedef struct XnStockModelInfo {
    int32_t       structSize; ///< 必须为 `sizeof(XnStockModelInfo)`；版本化打头
    int32_t       predicted;  ///< 与 `XnStockModel.predicted` 同义（非 0 = 预测）
    int32_t       nOps;       ///< 已计入的工序数
    int32_t       nx;         ///< XY 网格列数（X 方向）
    int32_t       ny;         ///< XY 网格列数（Y 方向）
    int32_t       nLayer;     ///< Z 向层数
    int32_t       pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t       pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double        cellXY;     ///< XY 网格边长（mm）
    double        layerDZ;    ///< Z 向层厚（mm）
    XnStockSource source;     ///< 残料来源（三态；权威性判据）
    int32_t       pad2;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnVec3        bbMin;      ///< 覆盖包围盒最小角（工件系，mm）
    XnVec3        bbMax;      ///< 覆盖包围盒最大角（工件系，mm）
} XnStockModelInfo;

/* ───────────────────────────────────────────────────────────────────────────
 * 查询面（只读）
 * ──────────────────────────────────────────────────────────────────────── */

/**
 * @brief 查残料模型的来源三态（权威性判据）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[out] out   接收来源。
 * @note **rev2 订正（2026-10-20，负责人裁决 D-48）**：原文写"`XN_STOCKSRC_NONE`
 *       为非法值，不会被写出"——那是把**输入约束**写成了**输出约束**。本入口的
 *       语义是「**读出模型当前来源**」，而"来源未指定"是一个**合法的可观测
 *       状态**（`XnStockModel_Create` 产出的模型正处于此状态）⇒ 本入口
 *       **如实读出 `XN_STOCKSRC_NONE` 并返回 `XN_OK`**。
 * @note **"拒绝 NONE"的纪律在写入面**：`XN_STOCKSRC_NONE` 作为**输入声明**仍被
 *       拒绝（`XnStockModel_SetSource` 明写"不得为 `XN_STOCKSRC_NONE`"）——
 *       **不接受 NONE 作为声明**与**读不出 NONE 状态**是两件事。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @note **判读纪律**：清根要求仿真权威残料时，本入口返回
 *       `XN_STOCKSRC_PREDICTED` 即须**拒绝生成**——这是 06 篇 §4.6 的纪律
 *       在接口上的落点，不可由调用方自行放行。
 * @note 本入口**只读**：不因调用而改变残料状态。
 * @see XnStockQuery_IsAuthoritative
 */
XnStatus XnStockQuery_Source(const XnStockModel* model, XnStockSource* out);

/**
 * @brief 判残料是否为**权威**来源（预测之反）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[out] out   接收判定（非 0 = 权威：仿真权威或实测）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @note 等价于「`source != XN_STOCKSRC_PREDICTED`」，但**不**等价于
 *       「`model->predicted == 0`」在语义上——前者是三态判据，后者是二值判据。
 *       本入口给出前者，以避免调用方各自拼装判据而漏掉"实测"这一态。
 * @see XnStockQuery_Source
 */
XnStatus XnStockQuery_IsAuthoritative(const XnStockModel* model, int32_t* out);

/**
 * @brief 读残料模型的能力与来源视图（分辨率 / 层厚 / 来源）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[out] out   接收视图（`out->structSize` 必须为 `sizeof(XnStockModelInfo)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **层厚是清根的分辨率下限**：残料厚度窗口下界若小于 `layerDZ`，
 *       残料模型本就分辨不出该厚度的残留——此时清根必须**拒绝生成**
 *       （离散公差无法满足），而不是给出一份分辨率不支持的结果。
 * @note **包围盒非有限 ⇒ 拒收**：`XnStockModel.bbMin`/`bbMax` 是**公共头里的
 *       可写字段** ⇒ 调用方**能**在模型建出后改写它们。本入口把包围盒**转发**
 *       给调用方 ⇒ 非有限值一旦转发，调用方拿到的就是**被毒化的视图**（下游把
 *       `bbMin` 当被减数做列下标换算 ⇒ `(int32_t)NaN`（UB）⇒ 野指针写）。
 *       故非有限 ⇒ `XN_BAD_PARAM`，**只报错、绝不修正**（不夹值、不换缺省），
 *       且失败时 `*out` **逐字节未改写**。`XnStockModel_Create` 产出的模型包围盒
 *       **必为有限** ⇒ 本判据只拦**被改写**的模型，不拦合法模型。
 * @see XnStockQuery_Source
 */
XnStatus XnStockQuery_Info(const XnStockModel* model, XnStockModelInfo* out);

/**
 * @brief 残料点查询（厚度 / 已加工标记 / 列顶 / 基准面 / 口袋半径）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  x     查询点 X（工件系，mm）。
 * @param[in]  y     查询点 Y（工件系，mm）。
 * @param[out] out   接收探针结果（`out->structSize` 必须为 `sizeof(XnStockProbe)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或 `x`/`y` **非有限**（NaN/±Inf）。
 * @retval XN_BAD_PARAM `model->bbMin`（**可写**字段）的 X/Y/Z 任一分量**非有限**
 *              （NaN/±Inf）：`NaN` 让列下标换算恒假 ⇒ 静默答"此处无残料" ⇒
 *              漏料 ⇒ 过切。
 * @note **rev4 订正（D-93 附）**：非有限入参**一律报错**，不夹值、不换缺省、不静默答
 *       "此处无残料"（NaN 与任何值的比较恒为 false ⇒ 落在比较式判据里会让 NaN **穿过**
 *       判据 ⇒ "静默答错"比"报错"危险得多）。**失败时 `*out` 不被改写。**
 * @note **"此处无残料"是正常结果**：返回 `XN_OK` 且 `out->hasResidual == 0`、
 *       `out->capThk == 0`；它与"查询失败"（返回错误码）是两回事。
 * @note 本入口是清根的核心判据入口：**余料高度**（`out->topZ` 相对**毛坯底面**）
 *       落在窗口内**且** `machined == XN_MACHINED_YES` 的点才是"可清"的目标。
 * @note **rev4 订正（D-67）**：`out->capThk` 是"**已加工面之上**的帽厚度"
 *       （`topZ − floorZ`），而残料推进会把 `floorZ` 抬到 `topZ`
 *       ⇒ **被切过的列 `capThk` 恒为 0** ⇒ **判"可清"不可用 `capThk`**，
 *       请改用 `topZ` 相对**毛坯底面**的高度。**当前列模型无法表达"已加工面之上的
 *       余料"（角区残料）** ⇒ 已登记为模型层缺口（待双顶列模型）。
 * @note **rev9 订正（W147 · 双底列）——上条 rev4 的登记已消解**：残料列改为**双底
 *       列**（`T` = 残料总顶、`F` = 本地已加工基准面、`B` = 该列自身切到的最低面；
 *       `B` 是**内部量**、**不对外暴露**）⇒ ① **公式一字未改**（`capThk = topZ −
 *       floorZ`）⇒ **语义变真**：**角区列**（工具没够到、自身从未被切，而邻域已
 *       加工到 30）上 `floorZ` 报 **F = 30**、`capThk` 报 **`T − F` 的真帽厚**
 *       ⇒ **角区残料在模型层已可表达** ⇒ rev4 里**当前列模型无法表达**（角区残料）
 *       **这句登记已消解**（落地的是**双底列**，不是双顶列）；② **被
 *       `TrimColumn` 切过的列** `capThk` **仍恒为 0**（`T = F`）⇒ 上条**判可清
 *       不可用 `capThk`** 的告警**依然成立**；③ **未加工列**上 `capThk` =
 *       **毛坯全高**（**事实，不是缺陷**）⇒ 调用方**须先按 `machined` 过滤**。
 * @note **rev9 登记（剩余缺口已收窄）**：角区残料虽在**模型层**可算，但**角区列
 *       尚无生产者**（分类路径依赖 XK 的扫掠体求交 ⇒ XK 未接入 ⇒ 零生产调用方）
 *       ⇒ ⇒ **本入口零消费者**，**不是功能已交付**。
 * @see XnStockQuery_Thickness
 */
XnStatus XnStockQuery_Probe(const XnStockModel* model, double x, double y,
                             XnStockProbe* out);

/**
 * @brief 查某列的残料柱顶高度。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  x     查询点 X（工件系，mm）。
 * @param[in]  y     查询点 Y（工件系，mm）。
 * @param[out] out   接收柱顶高度（工件系 Z，mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针，或 `x`/`y` **非有限**（NaN/±Inf）。
 * @retval XN_BAD_PARAM `model->bbMin`（**可写**字段）的 X/Y/Z 任一分量**非有限**
 *              （NaN/±Inf）：`NaN` 让列下标换算恒假 ⇒ 静默答"模型之外 ⇒ 无材料"
 *              ⇒ 漏料 ⇒ 过切。
 * @note **rev4 订正（D-93 附）**：非有限入参**一律报错**（不夹值、不换缺省、不静默答
 *       基准面高度）；**失败时 `*out` 不被改写。**
 * @note **无残料不是失败**：该列无余料时返回 `XN_OK`，`out` 为该列的基准面
 *       高度（即残料帽厚度为 0）。与"查询失败"必须可区分。
 * @see XnStockQuery_Probe
 */
XnStatus XnStockQuery_TopZ(const XnStockModel* model, double x, double y,
                            double* out);

/**
 * @brief 查某点处的连续材料厚度（以该点为下界，向上量测）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  x     查询点 X（工件系，mm）。
 * @param[in]  y     查询点 Y（工件系，mm）。
 * @param[in]  z     厚度量测的起点高度（工件系 Z，mm）。
 * @param[out] out   接收材料厚度（mm；该点处无材料时为 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针，或 `x`/`y`/`z` **非有限**（NaN/±Inf）。
 * @retval XN_BAD_PARAM `model->bbMin`（**可写**字段）的 X/Y 任一分量**非有限**
 *              （NaN/±Inf）：`NaN` 让列下标换算恒假 ⇒ 静默答"厚度 0" ⇒
 *              漏料 ⇒ 过切。
 * @note **rev4 订正（D-93 附）**：非有限入参**一律报错**（不夹值、不换缺省、不静默答
 *       厚度 0——"静默答 0"会被下游读成"此处没有材料"⇒ 漏料 ⇒ 过切）；**失败时 `*out` 不被改写。**
 * @note 量测方向恒为 **+Z（向上）**：自 `z` 起材料连续存在的那一段高度。
 *       调用方若要量测"型腔底面以下的残留"，应把 `z` 取在残留下界。
 * @note 本入口的量测基准是**调用方给的 `z`**，与 `XnStockProbe.capThk`
 *       （基准是**已加工面**）不同：**清根用 `topZ` 相对毛坯底面的余料高度**
 *       （见 @note rev4 订正），**靠壁余量核算用本入口**。
 * @see XnStockQuery_Probe
 */
XnStatus XnStockQuery_Thickness(const XnStockModel* model, double x, double y,
                                 double z, double* out);

/**
 * @brief 查某列的已加工面标记（列级三态）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  x     查询点 X（工件系，mm）。
 * @param[in]  y     查询点 Y（工件系，mm）。
 * @param[out] out   接收已加工标记（`XN_MACHINED_NA` = 不可得）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针，或 `x`/`y` **非有限**（NaN/±Inf）。
 * @retval XN_BAD_PARAM `model->bbMin`（**可写**字段）的 X/Y 任一分量**非有限**
 *              （NaN/±Inf）：`NaN` 让列下标换算恒假 ⇒ 静默答"从未被切削" ⇒
 *              清根资格判定失真。
 * @note **rev4 订正（D-93 附）**：非有限入参**一律报错**（不静默答"未加工"——
 *       "静默答未加工"会让清根把**已加工区**当成待清区）；**失败时 `*out` 不被改写。**
 * @note **列级标记是面级标记的聚合**：一列只要被切过即置位；面级标记更严，
 *       它要求"该面被切过"，供清根按面判定资格（见面级入口）。
 * @see XnStockQuery_FaceMachined
 */
XnStatus XnStockQuery_Machined(const XnStockModel* model, double x, double y,
                                XnMachinedState* out);

/**
 * @brief 查某面是否已被前序工序加工过（面级三态）。[STABLE]
 * @param[in]  model   残料模型（只读）。
 * @param[in]  geomSet 几何集句柄（面下标的归属集合）。
 * @param[in]  face    几何集内面下标（取值域见 `XnGeomSet`）。
 * @param[out] out     接收已加工标记（`XN_MACHINED_NA` = 不可得）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或面下标越界。
 * @retval XN_STALE_HANDLE `geomSet` 句柄悬空。
 * @note **这是过切防线的面级入口**：清根只应在 `XN_MACHINED_YES` 的面上动刀。
 *       返回 `XN_MACHINED_NA`（预测来源）时，正确处置是**拒绝**在该面生成
 *       刀路，或改用仿真权威残料重来。
 * @note 面下标只在**同一个几何集内**有意义，不可跨几何集传递。
 * @see XnStockQuery_Machined
 */
XnStatus XnStockQuery_FaceMachined(const XnStockModel* model, XnHandle geomSet,
                                    int32_t face, XnMachinedState* out);

/**
 * @brief 区域残料查询（盒域 / 面域 → 是否有残、厚度区间、残料体积）。[STABLE]
 * @param[in]  model  残料模型（只读）。
 * @param[in]  region 查询区域（盒域；`face >= 0` 时另按面限定）。
 * @param[out] stat   接收区域统计（`stat->structSize` 须为 `sizeof(XnStockRegionStat)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_BAD_PARAM `region` 的**盒域两角任一分量非有限**（NaN/±Inf）：
 *              `bbMin` / `bbMax`。
 * @retval XN_BAD_PARAM `model->bbMin`（**可写**字段）的 X/Y/Z 任一分量**非有限**
 *              （NaN/±Inf）：采样列坐标由它导出 ⇒ `NaN` 让盒域过滤被架空 ⇒
 *              区域外的列被计入统计 ⇒ 静默答错。
 * @retval XN_STALE_HANDLE `region->geomSet` 句柄悬空。
 * @retval XN_NOT_IMPLEMENTED `region->face >= 0`（**按面限定**查询）⇒ 缺"面 → 列"的
 *         几何映射 ⇒ 该形态**未实现**；`stat` **一个字节都不写**。
 * @note **"区域内无残料"是正常结果**：返回 `XN_OK` 且 `stat->hasResidual == 0`，
 *       厚度与体积各项均为 0。它与"查询失败"必须可区分。
 * @note 厚度统计取**残料帽厚度**（基准是该列的已加工面），与清根的厚度
 *       窗口语义一致，故可直接与 `tMin` / `tMax` 比较。
 * @see XnStockQuery_Probe
 */
XnStatus XnStockQuery_Region(const XnStockModel* model,
                              const XnStockRegion* region, XnStockRegionStat* stat);

/**
 * @brief 提取"前一刀未到"的角区（两段式）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  query 角区提取请求（窗口、前面刀半径、口袋半径阈值）。
 * @param[out] buf   接收角区记录（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap   `buf` 的容量（元素数）。
 * @param[out] n     接收角区数（成功时为已写入数；溢出时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法、`cap < 0` 或 `tMin` > `tMax`。
 * @retval XN_BAD_PARAM `query` 的**任一浮点字段非有限**（NaN/±Inf）：
 *              `prevToolR` / `tMin` / `tMax` / `minPocketR`。
 * @note ⚠️ **本入口不产生 `XN_STALE_HANDLE`**：查询面**无分区通道** ⇒
 *        `geomSet` 的存活校验**无处落地**（见实现文件头 ⑤）⇒
 *        `query->geomSet` 仅作记录用途。
 * @note **本入口已于 W-5（2026-10-25）真实实现**：**不再**返回
 *        `XN_NOT_IMPLEMENTED` ⇒ 头承诺的"XN_OK 且 *n == 0"
 *        （**无角区是正常结果**）**已兑现**。
 * @note **失败契约**：除 `XN_OVERFLOW` 外的一切失败**必须不**写 `*n` 与 `buf`
 *       ——写 0 与"没有角区"不可区分。
 * @note **"没有角区"是正常结果**：返回 `XN_OK` 且 `*n == 0`，表示该刀路
 *        已把角区清干净，或该区域本就没有落在窗口内的残料。
 * @note **实现状态（2026-10-25，W-5 起为真实实现）**：本入口**已实现**，
 *        判据**只依赖列高度场**（**零 XK 依赖**）⇒ **不再**返回
 *        `XN_NOT_IMPLEMENTED` ⇒ 头承诺的"XN_OK 且 *n == 0"（无角区是
 *        正常结果）**已兑现**。
 * @note 角区判据（口径见下方 P6 登记）是**三者同时成立**：**资格**
 *        （`machined == XN_MACHINED_YES`）∧ **厚度窗口**（`t = T − F`，
 *        `t > 0` 且落在 `[tMin, tMax]`）∧ **P6**（`r_ub < prevToolR`，
 *        即前一刀进不去）。
 * @note ⚠️ `minPocketR` **不参与 P6 判据**（走 `T` 场会把帽自己的角藏起来）
 *        ⇒ 记录里的 `minPocketR` 仍报 `T` 场值，与判据所用的 `F` 场值
 *        **不是同一个数**。
 * @note **W-5（2026-10-25）——rev9（W147）登记的两条阻塞均已解除**：本入口
 *        **已真实实现**。① **分类不依赖 XK**（判据只读列高度场，`F` 场台阶
 *        估计器给出 `r_est`）⇒ 原「角区列尚无生产者」**不成立**；
 *        ② **记录级聚合真实**（4 连通列集合 ⇒ `area` / `center` / `maxThk` /
 *        `minPocketR` 均为**跨列聚合**，**不是**单列的 `center` / `normal` /
 *        `area = 0` 冒充）⇒ 原「记录级聚合不可得」**已解除**。
 * @note **rev9 登记（W147）——P6 判据与保守带（rev12 订正口径）**：
 *       逐列判据一律取**充分条件**方向 ⇒ **宁可漏清不可过切**。记 `r_est` 为
 *       自由半径的**下界估计**——**自特征点在格内的实际位置**起算，沿 **8 条固定
 *       方向**到最近「本地已加工基准面 `F` 发生变化」的**台阶**的横向距离；该方向
 *       **没有台阶**时取**模型边界**；**轴向**取该墙/该边界的**精确**距离、
 *       **对角**取**角点**到特征点的距离（对角台阶的两张朝向特征点的墙面，其
 *       最近点都是那个角点）⇒ 估计值**不大于**真值；
 *       `r_ub = r_est + cellXY` 为其**保守上界**、带宽 = **1 格 = `cellXY`**
 *       （当前 0.25mm）：
 *       ① 判**角区 / 未清**（前一刀进不去 ⇒ 需清根）：`r_ub < prevToolR`
 *       （⇒ `r_true ≤ r_ub < prevToolR` ⇒ 前刀确定进不去 ⇒ **过切安全**）；
 *       ② 判**已清**（前一刀到过 ⇒ 不需清根）：`r_est ≥ prevToolR`
 *       （⇒ 前刀确定进得去 ⇒ **漏清安全**）；③ **保守带内**
 *       （`r_est < prevToolR ≤ r_ub`）⇒ 两个方向的充分条件**都不成立** ⇒ 判
 *       **不可清**（不产生角区记录 ⇒ 不生成清根刀路）⇒ **宁可漏清不可过切**。
 *       另：厚度窗口用 `t = T − F`（**双底列后才非零**）、资格用 `machined ==
 *       XN_MACHINED_YES`（`XN_MACHINED_NA` 的列**不参与**判定）。
 * @note **rev9 登记（W147）——`minPocketR` 不可用于 P6 判据**：本字段走 **`T`
 *       场**（找**更高**的邻居）⇒ **帽会把自己的角藏起来**（帽列的邻居都比它
 *       低 ⇒ 找不到更高邻居 ⇒ 半径估计被抬到射线步进上限）⇒ ⇒ P6 必须另用
 *       **F 场台阶估计器**（任一 `F` 变化即算台阶）⇒ ⇒ 该判据已在**角区可达性
 *       判定入口**（`XnStockQuery_Reach`）**实现**（口径见上方 P6 登记），
 *        **角区提取入口已于 W-5（2026-10-25）真实实现**（P6 口径同上）；
 *        `minPocketR` 的语义与取值**一字未动**。
 * @see XnStockQuery_Reach
 */
XnStatus XnStockQuery_Corner(const XnStockModel* model,
                              const XnStockCornerQuery* query, XnStockCorner* buf,
                              int32_t cap, int32_t* n);

/**
 * @brief 角区可达性判定（按刀具半径重算，联动不可达报告）（两段式）。[STABLE]
 * @note **实现状态（2026-10-23，rev11 起为真实实现）**：本入口**已实现**，**不再**
 *       返回 `XN_NOT_IMPLEMENTED` ⇒ 头承诺的"XN_OK 且 *n == 0"（**无不可达项
 *       是正常结果**）**已兑现**。判据：以 `toolR` **逐条重算**，取**残料帽厚
 *       窗口** ∧ **半径条件**（口径见上方 P6 登记：`r_est` 为自由半径的**下界
 *       估计**，判据 `r_est ≥ toolR` ⇒ **充分条件方向** ⇒ **宁可漏清不可过切**）。
 *       ⚠️ **残余局限**：判据只依赖**列高度场**（**不依赖 XK**）⇒ **算法可验、
 *       数据不可得**（真实零件的不可达报告来源仍待 XK 接入）。
 * @param[in]  model 残料模型（只读）。
 * @param[in]  query 判定请求（不可达报告 + 刀具等效半径 + 厚度窗口）。
 * @param[out] buf   接收判定结果（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap   `buf` 的容量（元素数）。
 * @param[out] n     接收结果数（成功时为已写入数；溢出时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法或 `cap < 0`。
 * @retval XN_BAD_PARAM `query` 的**任一浮点字段非有限**（NaN/±Inf）：
 *              `toolR` / `tMin` / `tMax`。
 * @retval XN_BAD_PARAM `query->toolR` **为负**（越契约；**只报错不修正**——
 *              不夹 0、不换缺省）——负半径会让半径条件**恒真** ⇒ 把**进不去**的
 *              刀判成进得去 ⇒ **过切方向**。
 * @retval XN_BAD_PARAM **窗口倒置**：`tMin > tMax` 且**两个界都激活**（即
 *              `tMin > 0` 且 `tMax > 0`）——`<= 0` 的一侧**不限** ⇒ 单侧有效时
 *              `tMin > tMax` **不是**倒置（窗口 = `[tMin, ∞)`）。
 * @note **失败契约**：除 `XN_OVERFLOW` 外的一切失败**必须不**写 `*n` 与 `buf`。
 * @note **不可达必须按本刀重算**：几何准备层判定的不可达是针对**当时那把刀**
 *       的（内圆角半径小于该刀有效半径 ⇒ 该刀进不去）。清根用的是**更小的刀**，
 *       那些被判不可达的内圆角**正是清根的目标区域**。故本入口以 `toolR`
 *       逐条重算，而不是直接采信原报告。
 * @note `reachable` 只回答"进不进得去"，**不回答"该不该切"**——资格判定
 *       由已加工面标记承担（见 `XnStockQuery_FaceMachined`）。
 * @note **`reachable` 的确切语义**：非 0 = **该列帽厚落在给定窗口内**（`tMin`/
 *       `tMax`；`<= 0` 的一侧**不限**）**且** **以 `toolR` 可进入**。**窗口外的
 *       列不参与判定** ⇒ `reachable = 0` ⇒ 这**不代表**该列物理上不可进入（只
 *       代表"按本查询的窗口，它不参与判定"）；`hasResidual` / `maxThk` /
 *       `minPocketR` 仍按**实际值**回填。
 * @see XnStockQuery_Corner
 */
XnStatus XnStockQuery_Reach(const XnStockModel* model,
                             const XnStockReachQuery* query, XnStockReach* buf,
                             int32_t cap, int32_t* n);

/**
 * @brief 查残料壁面到某点的距离（沿给定方向）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  p     查询起点（工件系，mm）。
 * @param[in]  dir   查询方向（工件系；**单位向量**，长度非 1 即非法）。
 * @param[out] out   接收距离（mm；方向上无壁面时为 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针、`dir` 长度非 1，或 `p`/`dir` 任一分量 **非有限**（NaN/±Inf）。
 * @retval XN_BAD_PARAM `model` **不是**本实现创建的残料模型，或其包围盒下界角
 *              （`model->bbMin`，**公共头里的可写字段**）的 **X/Y** 分量非有限
 *              （NaN/±Inf）——本入口用它做**网格线坐标**换算 ⇒ 非有限 ⇒ 派生壁
 *              几何恒为 `NaN` ⇒ 壁距恒为 `NaN`（**静默错数**）⇒ **只报错、
 *              绝不修正**（不夹值、不换缺省），失败时 `*out` **逐字节未改写**。
 * @note **rev4 订正（D-93 附）**：非有限入参**一律报错**（NaN 会让 `fabs(len-1)>tol`
 *       判据恒为 false ⇒ 判据被架空 ⇒ 桩入口的"不可表达"会被误读成"合法输入"）。
 * @note 本入口服务于**侧铣余量与靠壁安全边距**的核算（06 篇 §4.5 的第六项），
 *       走的是边界曲线那半边表示，不是高度场。
 * @note **派生壁（rev4 / W141）**：壁是**从列高度场的相邻列台阶导出**的
 *       **轴对齐阶梯壁**（相邻两列顶面不等 ⇒ 该列边界上有一张竖直壁面）⇒
 *       距离与位置的精度 **O(cellXY)**（`cellXY` = 0.25mm，见
 *       `XnStockModelInfo.cellXY`）⇒ **不是**精确曲面距离 ⇒ **不得**用本入口
 *       分辨小于 `cellXY` 的特征。
 * @note **rev9 登记（W147）——壁含帽的侧面**：派生壁仍走 **`T` 场**（相邻两列
 *       **残料总顶**不等 ⇒ 一张竖直壁面）⇒ ⇒ **本入口的行为逐位不变**
 *       （双底列只新增 `F`/`B` 两个内部量，`T` 场的语义与取值**未变** ⇒ 壁集与
 *       壁距**逐位同**）⇒ **零行为变化**。但**口径须写明**：**壁含帽的侧面**
 *       ——角区残料（帽）在本实现里**恒着地**（帽顶 ≡ 残料总顶）⇒ 帽在 `T` 场
 *       上**也是一个台阶** ⇒ 帽的轮廓**也是一张竖直壁面**（它**确实**是残料的
 *       真实侧面）⇒ ⇒ **语义上不算错**，只是调用方须知"壁里可能含帽的轮廓"。
 *       ⚠️ **反向后果**（与 `XnStockQuery_Corner` 的 P6 判据相关）：帽会**把自
 *       己的角藏起来**（帽列的邻居都比它低）⇒ ⇒ **`minPocketR` 不可用于 P6 判据**
 *       （详见 `XnStockQuery_Corner` 的 rev9 登记）。
 * @note **返回值的精确语义**：从 `p` 沿 `dir` 出发的射线遇到的**第一个派生壁**的
 *       距离（mm）。① 射线**起点本身**落在壁面上 ⇒ 距离为 **0**；② **方向上无
 *       壁面** ⇒ **0**；③ 射线从壁面的**上方或下方掠过**（交点高度不在壁面高度
 *       区间内）⇒ 该壁**不构成命中**。
 * @note **零消费者（2026-10-21，W141 登记）**：本入口与 `XnStockQuery_Boundary`
 *       在仓内**无生产调用方**（清根族本身仍是几何桩）⇒ 本波的实现是**为未来
 *       铺路**，**不是"功能已交付"**。
 * @see XnStockQuery_Boundary
 */
XnStatus XnStockQuery_WallDist(const XnStockModel* model, const XnVec3* p,
                                const XnVec3* dir, double* out);

/**
 * @brief 取残料的壁面曲线集合（**借用视图**）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[out] out   接收边界视图（**本结构体无 `structSize` 字段** ⇒ 本入口**不做版本
 *                    校验**——`XnStockBoundary` **未版本化**是既有契约的事实，见
 *                    `@note`"未版本化"一条）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`out == NULL` 等）。
 * @retval XN_BAD_PARAM `model` **不是**本实现创建的残料模型，或其包围盒下界角
 *              （`model->bbMin`，**公共头里的可写字段**）的 **X/Y** 分量非有限
 *              （NaN/±Inf）——**只报错、绝不修正**，失败时 `*out` **逐字节未改写**。
 * @retval XN_OVERFLOW 派生壁集合超出实现私有暂存区容量：`out->nContour` /
 *              `out->nPt` 写出**需求数**（两段式）；`out->pt` / `out->start`
 *              **不可依赖**。
 * @note **借用视图**：点数组与起点数组指向**实现私有的暂存区**（**线程局部**）⇒ 视图
 *       **在下一次 P4 / P5 调用前有效**（**不是**"随残料模型存活"——派生壁是**现算**
 *       的、**不挂模型**）⇒ 调用方**不得**释放或改写；需跨调用 / 跨生命周期持有请深拷贝
 *       到宿主内存。
 * @note **本结构体未版本化**：`XnStockBoundary` **无 `structSize` 字段** ⇒ 本入口
 *       **不做版本校验**（**不是漏做**：该结构体**未版本化**是既有契约的事实）⇒ 若将来
 *       要给它加 `structSize`，那是**破坏性变更**（D-153 ③：给带精确 `structSize`
 *       校验的结构体追加字段 ≡ 破坏性）⇒ 只能走"新结构体 + 新入口"。
 * @note **⚠ 借用视图的存储寿命（已登记的未决语义，W141）**：派生壁是**现算**的、
 *       **不挂模型**（挂上去等于给残料模型**新增存储**）⇒ 视图的**存储**是实现
 *       私有的**暂存区**（**线程局部**），**不是**"随残料模型存活"：① 视图**内容
 *       每次调用整体刷新** ⇒ **永不陈旧**（残料模型是**就地变更**的）；② 但
 *       **下一次调用会覆盖**上一次的内容 ⇒ 调用方**须**在需要时深拷贝（见上）。
 * @note 壁面曲线是高度场表达不了的那一半（立柱 / 型腔侧壁），供侧铣余量与
 *       清根刀具可达性使用。
 * @note **派生壁（rev4 / W141）**：壁是**从列高度场的相邻列台阶导出**的
 *       **轴对齐阶梯壁**（相邻两列顶面不等 ⇒ 该列边界上有一张竖直壁面）⇒
 *       位置与距离的精度 **O(cellXY)**（0.25mm）⇒ **不是**精确曲面 ⇒ **不得**
 *       用本入口分辨小于 `cellXY` 的特征。**每条折线 = 一张派生壁面的边界**
 *       （4 个角点：下沿两点 + 上沿两点）；壁面**本身**无法用 `XnVec3` 点直接
 *       表达（`XnStockBoundary` 无面片类型）⇒ 竖直**面片**以**边界折线**承载；
 *       **棱边**与**per-polyline 标签**本波**不做**（装不进既有结构体，**不擅自
 *       扩结构体**）。
 * @note **零消费者（2026-10-21，W141 登记）**：本入口与 `XnStockQuery_WallDist`
 *       在仓内**无生产调用方**（清根族本身仍是几何桩）⇒ 本波的实现是**为未来
 *       铺路**，**不是"功能已交付"**。
 * @note **rev9 登记（W147）——壁含帽的侧面**：派生壁仍走 **`T` 场** ⇒ ⇒ **本
 *       入口的行为逐位不变**（双底列只新增 `F`/`B` 两个内部量，`T` 场的语义与
 *       取值**未变** ⇒ 壁集**逐位同**）⇒ **零行为变化**；但**口径须写明**：
 *       **壁含帽的侧面**——角区残料（帽）**恒着地**（帽顶 ≡ 残料总顶）⇒ 帽在
 *       `T` 场上**也是一个台阶** ⇒ 帽的轮廓**也是一张竖直壁面**（**确实**是残料
 *       的真实侧面）⇒ ⇒ 语义上不算错，只是调用方须知"壁里可能含帽的轮廓"。
 * @see XnStockQuery_LayerContour
 */
XnStatus XnStockQuery_Boundary(const XnStockModel* model, XnStockBoundary* out);

/**
 * @brief 取某一层的待加工轮廓（**借用视图**）。[STABLE]
 * @param[in]  model 残料模型（只读）。
 * @param[in]  layer 层号（**层号 < 0 即非法**；取值域 = 查询侧派生的
 *                    `ceil((bbMax.z - bbMin.z) / dz)`，`dz` = `cellXY`
 *                    （当前 0.25mm）⇒ 层 0 起且 `<` 该值）。
 * @note ⚠️ `XnStockModelInfo.nLayer` **恒为 0** ⇒ **不可**用作层号取值域依据。
 * @param[out] out   接收轮廓视图（**`XnStockBoundary` 无 `structSize` 字段** ⇒ 本入口
 *                   **不做版本校验**——该结构体**未版本化**是既有契约的事实，见
 *                   `XnStockQuery_Boundary` 的"未版本化"注记）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或层号越界（层号 < 0）。
 * @retval XN_OVERFLOW 环数或点数超实现容量：写出**需求数**
 *          （`out->nContour` / `out->nPt`），`out` 的其余内容**不得依赖**。
 * @note **本入口已于 W-5（2026-10-25）真实实现**：**不再**返回
 *        `XN_NOT_IMPLEMENTED`（层轮廓由查询侧派生的层网格给出）。
 * @note **2026-10-25 契约订正（公共头 vs 实现行为审计批）——D-38 补齐第三处**：原文写
 *       的是「`out->structSize` 须为 `sizeof(XnStockBoundary)`」并把"structSize 不符"
 *       列入 `@retval`——**但 `XnStockBoundary` 根本没有 `structSize` 字段**（首字段
 *       是 `nContour`）⇒ 该要求**无法被实现满足** ⇒ 与本头 `XnStockQuery_Boundary`
 *       的同一出参注记**自相矛盾** ⇒ 照 D-38 的裁决（**改契约描述，不改结构体**）
 *       补齐第三处（实现侧亦**不校验**）。
 * **借用视图**：本入口**已产出视图**（**借用**，不拷贝）⇒ 视图的寿命
 *        口径**随 `XnStockQuery_Boundary`**（同一个 `XnStockBoundary` 出参）：
 *        点数组与起点数组指向**实现私有的暂存区**（**线程局部**）⇒ 视图**在下一次
 *        P4 / P5 调用前有效**（**不是**"随残料模型存活"——派生轮廓是**现算**的、
 *        **不挂模型**）⇒ 调用方**不得**释放或改写；**每次调用整体刷新**。
 * @note 本入口支撑区域清除策略取"待加工轮廓"（06 篇 §4.5 的第五项）。
 * @see XnStockQuery_Boundary
 */
XnStatus XnStockQuery_LayerContour(const XnStockModel* model, int32_t layer,
                                    XnStockBoundary* out);

/* ───────────────────────────────────────────────────────────────────────────
 * 写入面（**非查询**；残料模型归 L5 所有，仅 L9 残料更新路径与 L11 实测回写路径调用）
 * ──────────────────────────────────────────────────────────────────────── */

/**
 * @brief 声明残料模型的来源（写入面；仅 L9 残料更新路径与 L11 实测回写路径调用）。[STABLE]
 * @param[in,out] model 残料模型。
 * @param[in]     src   新来源（不得为 `XN_STOCKSRC_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针、`src` 为哨兵值，或来源切换被纪律拒绝。
 * @warning **不得把预测残料贴上权威标签**：当模型当前已是预测来源
 *          （`model->predicted != 0`）而 `src` 要求权威时，本入口返回
 *          `XN_BAD_PARAM` 并**拒绝**切换。调用方须**从毛坯重建模型**
 *          （经 `XnStockModel_Create`）后再做权威更新。
 *          理由：来源标签一旦被清零，上层就再也无法显示"未经仿真验证"，
 *          而残料其实仍是预测的——这是 06 篇 §4.6 点名的"最危险的错误"。
 * @note 反向切换（权威 → 预测）同样被拒绝：标签必须与内容同生共死。
 * @note 同一来源的重复声明是幂等的（返回 `XN_OK`）。
 * @see XnStockQuery_Source
 */
XnStatus XnStockModel_SetSource(XnStockModel* model, XnStockSource src);

/**
 * @brief 标记某面已被切削（写入面；仅 L9 残料更新路径与 L11 实测回写路径调用）。[STABLE]
 * @param[in,out] model   残料模型。
 * @param[in]     geomSet 几何集句柄。
 * @param[in]     face    几何集内面下标（取值域见 `XnGeomSet`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针、面下标越界，或模型为预测来源。
 * @note **预测来源的模型不得写已加工标记**：预测路径本就不携带该信息
 *       （06 篇 §4.5），给它补上标记等于伪造权威。实现须拒绝并返回
 *       `XN_BAD_PARAM`。
 * @note 幂等：重复标记同一面不改变结果。
 * @see XnStockQuery_FaceMachined
 */
XnStatus XnStockModel_MarkMachinedFace(XnStockModel* model, XnHandle geomSet,
                                        int32_t face);

/**
 * @brief 标记某列已被切削（写入面；仅 L9 残料更新路径与 L11 实测回写路径调用）。[STABLE]
 * @param[in,out] model 残料模型。
 * @param[in]     x     列坐标 X（工件系，mm）。
 * @param[in]     y     列坐标 Y（工件系，mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针，或模型为预测来源，或 `x`/`y` **非有限**（NaN/±Inf）。
 * @note 与面级标记同纪律：**预测来源的模型不得写已加工标记**。
 * @note **rev4 订正（D-93 附）**：非有限入参**一律报错**；列定位判据改为**显式**
 *       有限性检查（不再依赖 `static_cast<int32_t>(NaN)` 的未定义行为偶然兜住）。
 * @note 列级标记是面级标记的聚合来源：面级标记为真时，其覆盖的列亦置位。
 * @see XnStockModel_MarkMachinedFace
 */
XnStatus XnStockModel_MarkMachinedColumn(XnStockModel* model, double x, double y);

/**
 * @brief 残料推进：把某列的材料截到指定高度（写入面）。[STABLE]
 * @param[in,out] model  残料模型。
 * @param[in]     x      列坐标 X（工件系，mm）。
 * @param[in]     y      列坐标 Y（工件系，mm）。
 * @param[in]     zFloor 该列被切到的最低高度（工件系 Z，mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针，`zFloor` 低于该列底面，或**高于该列已推进到
 *         的高度**（后者会把此前移除的材料放回去，实现须拒绝该方向的调用），
 *         或 `x`/`y`/`zFloor` 任一 **非有限**（NaN/±Inf）。
 * @note **rev4 订正（D-93 附）——P0 级**：非有限 `zFloor` 曾返回 `XN_OK` 并把
 *       `residualVol`/`removedVol` 写成 NaN ⇒ **残料模型被永久污染**；更严重的是
 *       污染后该列的**一切合法推进恒被拒**（`floorZ` 变成非有限后，
 *       `zFloor < floorZ` 恒真 ⇒ 列被**永久楔死**，残料再也不更新）⇒ 漏料 ⇒ 过切。
 *       现非有限入参**一律 `XN_BAD_PARAM`**，**失败时 `*residualVol`/`*removedVol`
 *       不被改写**。**失败路径不改写调用方出参**是本仓铁律。
 * @note **本入口是"高度场推进"这一个动作**：把该列 `zFloor` 以上的材料移除，
 *       并把该列的已加工基准面抬到 `zFloor`。刀具扫掠体的**分类**（切到哪些
 *       列、切到多深）由 L9 残料更新路径判定，本入口只执行已判定的结果。
 * @note 幂等且单调：重复推进到同一高度不改变结果；推进到更高的高度属于
 *       **回填**，实现须拒绝——残料推进是单向的，回填会让残料凭空长回去。
 * @note **回滚 ≠ 回填**（rev9 / W147 补注）：本入口的**回填禁令**针对的是**推进
 *       方向**的调用（把 `zFloor` 抬到已推进到的高度之上 ⇒ 残料凭空长回去）
 *       ⇒ **回滚**是**整列状态的还原**（快照回灌，方向相反）⇒ **回滚不触犯本
 *       禁令** ⇒ 两者**不是**一回事。
 * @note **两个写面不是一回事**（rev9 / W147）：本入口（`TrimColumn`）是**回填**
 *       语义——材料只减不增（残料总顶 / 本地已加工基准面 / 该列自身切到的最低面
 *       三者同步下移，体积账扣减）；`XnStockModel_SetFloor` 是**抬高基准面**
 *       语义——**只写本地已加工基准面**，材料量不变 ⇒ 二者**不可互相替代**。
 * @note **下界守卫的取值**（rev9 / W147）：`zFloor` 低于**该列自身切到的最低面**
 *       时拒绝（该量是**内部量**，**不对外暴露**）⇒ **对既有数据逐位同**
 *       （单底列时期二者恒等）⇒ **既有行为与既有断言未变**。
 * @see XnStockModel_MarkMachinedColumn
 */
XnStatus XnStockModel_TrimColumn(XnStockModel* model, double x, double y,
                                  double zFloor);

/**
 * @brief 抬高某列的**本地已加工基准面**（机测量回写用）。[STABLE]
 * @param[in,out] model 残料模型（可写）。
 * @param[in]     x     列坐标（工件系，mm）。
 * @param[in]     y     列坐标（工件系，mm）。
 * @param[in]     z     新的已加工基准面高度（工件系，mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空模型 / 非有限坐标 / 越界坐标）。
 * @note **只抬高本地基准面，不改材料账**：本入口**不**改 `topZ`（残料顶）、**不**改
 *       `baseZ`（该列自身切到的最低面）、**不**改 `machined` 标记、**不**改任何体积字段
 *       （`residualVol` / `removedVol`）⇒ **它表达的是"这里已加工到某个面"的实测事实**，
 *       **不是**"这里被切掉了多少材料"。
 * @note **零消费者（2026-10-21，负责人登记）**：本入口在本波**无生产调用方**（其消费路径
 *       是机测量回写，下一波接线）⇒ **不是"功能已交付"**。
 * @see XnStockModel_TrimColumn
 */
XnStatus XnStockModel_SetFloor(XnStockModel* model, double x, double y, double z);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SETUP_STOCKQUERY_H */
