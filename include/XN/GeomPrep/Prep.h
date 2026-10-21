/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Prep.h
 *  模块:   geomprep（L4 几何准备） / prep（几何准备流水线编排）
 *  职责:   编排缝合/合并/判定/基准面提取/离散/毛坯快检七阶段，产出 XnGeomSet
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **编排在这里是机制而不是语义**（《00 篇》P3 的一处对偶）。总纲要求"机制进
 *      核心、语义交上层"，但流水线的**固定次序、逐阶段容差继承、失败后是否回滚**
 *      恰恰是机制：L5 挂几何集、L6 消费分组视图、L9 消费不可达报告，三方都要走
 *      同一条准备链。若把次序留给每个上层各自实现，同一个零件在导入、仿真、批量
 *      三条路径上会得到三套不同的几何——那不是简化，是不可复现。
 *
 *      **阶段可失败语义分三档**（见 `XnPrepStage` 的逐档注释）：
 *      `hard` 终止并上抛错误码 / `soft` 记录该阶段状态后继续 / `warn` 成功执行并
 *      带告警数据。分档的依据是**该阶段失败后，后续阶段的结论是否仍然可信**——
 *      缝合失败后缝合体不存在，后续判定无从谈起（hard）；合并某级被否决只少一次
 *      压缩，面数回到 MERGE 之前，几何仍然正确（soft）。
 *
 *      **一次性提交而非逐对缝合**（《04 篇》§3.1 被否决方案）：逐对调用会让第
 *      k+1 对的判定基于被第 k 次缝合改变的几何，**顺序依赖直接违反 P6 确定性**。
 *      本层据此把全部候选配对**一次**提交给 XK 的缝合算子。
 *
 *      **离散阶段只服务下游网格消费者，不出刀路**（《04 篇》§3.2 被否决方案）：
 *      网格化会丢掉 B-Rep 的解析类型（平面变成上百三角面），法向提取随即退回
 *      §1 的第二坑。因此网格化在本层的合法用途只有两个——毛坯快检的快速通道，
 *      与给 L9 仿真的近似输入；刀路仍出在 B-Rep 上。
 *
 *      **容差只有一个来源**（《04 篇》§3.3）：`tolEff` 取自 XK 有效容差，本层
 *      **不自行计算**。另有一条 L4 特有的下限——缝合容差不得小于零件最小壁厚的
 *      `1e-3`，否则会把两道 0.1mm 的壁缝成一道，而 `tolEff` 通常是 `1e-5` 量级，
 *      两者差四个数量级。
 *
 *      **本头是 L4 的编排面，自身不实现几何算法**：缝合走 XK 缝合算子，判定走
 *      本层 `Defeature.h`，毛坯走本层 `Stock.h`，合并的分级提交是本层唯一的
 *      自研保形逻辑。**不新增错误码**：失败一律取已登记的 `XN_PREP_FAULT` /
 *      `XN_PREP_UNSEWN` / `XN_PREP_TOO_FINE`（《04 篇》§8）。
 *
 *      **`XN_HAVE_XK` 降级契约**：本头不 `#ifdef`，条件只约束实现。未链接 XK 时
 *      `XnGeomPrep_Build` / `XnPrep_CheckStock` / `XnPrep_AskTol` 返回
 *      `XN_NOT_IMPLEMENTED`（Core 段、MILD 级）；`XnPrep_AskDefaults` 是纯值函数，
 *      **完全不受影响**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、
 *          geomprep/geomset、geomprep/defeature、geomprep/stock
 *  导出:   XnPrepStage、XnPrepStageStat、XnPrepTol、XnPrepOpts、
 *          XnPrepStockCheck、XnPrepReport、XnGeomPrep_Build、
 *          XnPrep_AskDefaults、XnPrep_AskTol、XnPrep_CheckStock
 *  不变量: `stageCount <= 8` 且 `stage[0..stageCount)` 按执行序排列；
 *          `rep->tolEff >= rep->tCam` 不成立（`tCam = max(tolEff, tChord, tSurface)`）；
 *          `faceOut <= faceIn`；`volDrift > 1e-3` 的那一级必已回滚
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev3  W199：毛坯的**值定义下沉到 L4**（`GeomPrep/Stock.h`）
 *                    ⇒ 本头改为**前置声明** `XnStock`（本层的流水线入口只用
 *                    指针引用毛坯）⇒ L4 不再需要 L5 的任何东西。
 *      2026-10-20  rev2  W85：补**非有限浮点入参**的契约说明（**只改注释**，
 *                    零 ABI）：`XnPrep_CheckStock`（毛坯 `size` / 坐标系 /
 *                    `chordTol`）、`XnPrep_AskTol`（`chordTol` / `sewTol`）、
 *                    `XnGeomPrep_Build`（`sewTol` / `chordTol`）⇒ 非有限一律
 *                    `XN_BAD_PARAM`（既有判据与错误码**不变**）。
 *      2026-10-13  rev1  初版（阶段一：L4 几何准备契约冻结；七阶段可失败语义按
 *                    "该阶段失败后下游结论是否仍可信"分档，见 XnPrepStage 注释）
 *============================================================================*/
#ifndef XN_GEOMPREP_PREP_H
#define XN_GEOMPREP_PREP_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/Stock.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 毛坯（**属性视图**；值定义在同层的 `GeomPrep/Stock.h`，此处仅前置声明）。[STABLE]
 *
 *  @note 本层的流水线入口只用 `const XnStock*` **指针**引用毛坯定义
 *        （`XnPrep_CheckStock` / `XnGeomPrep_Build`）⇒ 前置声明即足够。
 *        同名重复 typedef 在 C11 与 C++ 中均合法。
 */
typedef struct XnStock XnStock;

/**
 * 几何准备流水线阶段（执行序固定，非 0 值为 `XnPrepReport.stage[]` 的下标 + 1）。
 *
 *  可失败语义三档——判据是**该阶段失败后下游结论是否仍然可信**：
 *
 *  | 阶段 | 语义 | 失败码与后果 |
 *  |---|---|---|
 *  | `CHECK_STOCK` | warn / hard | 越界 ⇒ **hard** `XN_PREP_FAULT`；余量不足、
 *  体积比 > 0.98 ⇒ **warn**，写入快检结果不失败 |
 *  | `SEW` | hard | 缝隙超容差或非流形 ⇒ **hard** `XN_PREP_UNSEWN`（SERIOUS） |
 *  | `MERGE` | soft | 保形约束否决该级 ⇒ **soft** 跳过该级；体积漂移 > `1e-3` ⇒ **soft** 且回滚本级 |
 *  | `DEFEATURE` | soft / warn | 判定执行失败 ⇒ **soft**（几何仍可用，仅缺报告）；检出不可达 ⇒ **warn**，成功执行并带记录 |
 *  | `EXTRACT` | soft | 基准面提取失败 ⇒ **soft**，退化为"全部面归入加工面" |
 *  | `TESSELLATE` | soft | 弦高公差导致点数超配额 ⇒ **soft** 跳过离散，`mesh = 0` |
 *  | `ASSEMBLE` | hard | 几何集合创建失败 ⇒ **hard** `XN_PREP_FAULT` / `XN_OOM`，流水线无产物 |
 *
 *  [STABLE]
 */
typedef enum XnPrepStage {
    XN_PREP_STAGE_NONE        = 0, ///< 哨兵：未执行
    XN_PREP_STAGE_CHECK_STOCK = 1, ///< 毛坯干涉快检（包围盒 + 粗网格，《04 篇》§5.1）
    XN_PREP_STAGE_SEW         = 2, ///< 缝合（算子走 XK；本层决定缝什么、给什么容差）
    XN_PREP_STAGE_MERGE       = 3, ///< 保形合并面（同族分桶 → 精度校验 → 分级提交）
    XN_PREP_STAGE_DEFEATURE   = 4, ///< 工艺可达性判定（走 `Defeature.h`）
    XN_PREP_STAGE_EXTRACT     = 5, ///< 加工基准面提取（法向聚类 → 面积过滤 → 连通合并）
    XN_PREP_STAGE_TESSELLATE  = 6, ///< 离散（弦高公差；只供 L9 与快检，不出刀路）
    XN_PREP_STAGE_ASSEMBLE    = 7  ///< 组装 `XnGeomSet`（产出 `XnGroup.geomSet` 所指实体）
} XnPrepStage;

/// 单阶段执行结果（编排层的可诊断性出口）[STABLE]
typedef struct XnPrepStageStat {
    XnPrepStage stage;  ///< 阶段
    XnStatus    status; ///< 该阶段返回码（`XN_OK` 表示该阶段成功）
    int32_t     nElem;  ///< 该阶段产出元素数（缝后面数/合并后面数/不可达条数…）
    int32_t     pad0;   ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double      tolEff; ///< 该阶段生效的有效容差（mm）
} XnPrepStageStat;

/// 生效容差（可复现性出口）[STABLE]
typedef struct XnPrepTol {
    int32_t structSize; ///< 必须为 `sizeof(XnPrepTol)`；版本化打头
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  tolEff;     ///< XK 有效容差 tolEff（mm；本层只消费，不自行计算）
    double  tChord;     ///< 弦高公差（mm）
    double  tSurface;   ///< 表面质量公差（mm）
    double  tCam;       ///< 合成公差 max(tolEff, tChord, tSurface)（mm）
    double  minWallTol; ///< 缝合容差下限 = 零件最小壁厚 × 1e-3（mm；《04 篇》§3.3）
} XnPrepTol;

/// 几何准备选项（版本化；全部字段可空 / <= 0 ⇒ 取默认）[EVOLVING]
typedef struct XnPrepOpts {
    int32_t structSize;   ///< 必须为 `sizeof(XnPrepOpts)`；版本化打头
    int32_t doCheckStock; ///< 非 0 = 执行毛坯干涉快检（默认 1）
    int32_t doMerge;      ///< 非 0 = 合并同族面（默认 1）
    int32_t doDefeature;  ///< 非 0 = 产出不可达报告（默认 1）
    int32_t doTessellate; ///< 非 0 = 产出弦高公差离散网格（默认 0）
    int32_t keepLog;      ///< 非 0 = 保留逐阶段判定日志（可审计，默认 0）
    double  sewTol;       ///< 缝合容差（mm；<= 0 = 取 XK 有效容差）
    double  mergeTol;     ///< 合并容差（mm；<= 0 = 取 `sewTol`）
    double  baseAngleDeg; ///< 底面/侧壁分界角（度；<= 0 = 15，《04 篇》§4.1）
    double  minFaceArea;  ///< 最小面面积（mm²；<= 0 = 0.5）
    double  chordTol;     ///< 离散弦高公差（mm；<= 0 = 按 `tCam` 继承）
    XnArena* arena;       ///< 中间体与数组的 Arena（可空 = 分区默认 Arena）
} XnPrepOpts;

/// 毛坯干涉快检结果（`CHECK_STOCK` 阶段产物）[EVOLVING]
typedef struct XnPrepStockCheck {
    int32_t    structSize;   ///< 必须为 `sizeof(XnPrepStockCheck)`；版本化打头
    XnPrepFault fault;       ///< 检查失败分类（成功时为 `XN_PREPFAULT_OK`）
    int32_t    bbContain;    ///< 非 0 = 零件包围盒被毛坯包围盒包含
    int32_t    nUnlayerable; ///< 余量不足（< `A_p_min`）的面数
    int32_t    pad0;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double     bbMargin;     ///< 零件包围盒到毛坯包围盒的最小间隙（mm；负 = 越界）
    double     minAllow;     ///< 零件到毛坯边界的最小距离（mm）
    double     volRatio;     ///< V(零件)/V(毛坯) 粗估；> 0.98 视为"几乎无余量"
    double     tolEff;       ///< 本次判定所用有效容差（mm）
} XnPrepStockCheck;

/// 几何准备流水线报告 [EVOLVING]
typedef struct XnPrepReport {
    int32_t     structSize;      ///< 必须为 `sizeof(XnPrepReport)`；版本化打头
    XnPrepFault fault;           ///< 流水线级失败分类（成功时为 `XN_PREPFAULT_OK`）
    int32_t     stageCount;      ///< `stage[]` 中**已执行**的阶段数（<= 8）
    XnHandle    geomSet;         ///< 产出的几何集合句柄；失败时为 0
    XnHandle    sewBody;         ///< 缝合后的模型引用；未缝合为 0
    XnHandle    mesh;            ///< 离散网格句柄；未离散为 0
    int32_t     faceIn;          ///< `MERGE` 之前的面数（未合并则为原面数）
    int32_t     faceOut;         ///< `MERGE` 之后的面数（未合并则为原面数）
    int32_t     mergeLevel;      ///< 分级提交达成的级数（0 = 未合并）
    int32_t     nUnreach;        ///< 不可达特征条数（转写自 `Defeature.h`）
    XnPrepStageStat stage[8];    ///< 逐阶段结果（按执行序；未执行项 `stage = NONE`）
    double      tolEff;          ///< 全流水线有效容差（mm）
    double      tCam;            ///< 最终生效离散公差 max(tolEff, tChord, tSurface)（mm）
    double      volDrift;        ///< 分级提交复查的体积漂移（mm³）
} XnPrepReport;

/**
 * @brief 取得几何准备选项的默认值。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为空指针。
 * @note 取默认而非就地"填空"：调用方常需要一个**完整的、可直接改单项**的选项
 *       结构，而"部分字段为 0 即默认"的惰性规则会让调用方无法区分"我传了 0"
 *       与"我没填"——例如 `baseAngleDeg = 0` 会被当成 15 度而非非法值。
 */
XnStatus XnPrep_AskDefaults(XnPrepOpts* opts);

/**
 * @brief 查询本体的生效容差族（可复现性出口）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  body 模型引用（XK 体的外部引用句柄）。
 * @param[in]  opts 准备选项（可空 = 全默认）。
 * @param[out] out  接收生效容差（`out->structSize` 必须为 `sizeof(XnPrepTol)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符；或选项 `chordTol` / `sewTol`
 *                   任一**非有限**（`NaN` 会被「`<= 0` 取默认」的隐式换值语义
 *                   静默换成缺省 ⇒ 违反「不自动修正」）。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PREP_FAULT 容差非法（<= 0，或缝合容差与最小壁厚下限冲突）；**具体分类
 *                   见 `XnPrepFault`（`XN_PREPFAULT_TOL_BAD`）——分类枚举值不是
 *                   状态码，不单独作为 @retval**（D-73）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**（有效容差来自 XK）。
 * @note **换精度设置后诊断必须仍可复现**：报告里带的是本入口输出的实际生效值，
 *       不是用户输入的期望值。L6 离散与 L9 仿真应读同一个值，否则二者对
 *       "公差是多少"的理解会不一致。
 */
XnStatus XnPrep_AskTol(int32_t part, XnHandle body, const XnPrepOpts* opts,
                       XnPrepTol* out);

/**
 * @brief 毛坯干涉快检（流水线 `CHECK_STOCK` 阶段的独立出口）。[STABLE]
 * @param[in]  part     所属分区号。
 * @param[in]  partBody 零件体的外部引用句柄。
 * @param[in]  stock    毛坯定义（`XnStock`，字段定义见 `XN/GeomPrep/Stock.h`）。
 * @param[in]  opts     准备选项（可空 = 全默认）。
 * @param[out] out      接收快检结果（`out->structSize` 必须为 `sizeof(XnPrepStockCheck)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针、`structSize` 不符、选项 `chordTol` 非有限，
 *                   或毛坯自洽性校验失败。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PREP_FAULT 零件包围盒越出毛坯包围盒（零件比毛坯大，荒谬输入）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**。
 * @note **快检查不能省**（《04 篇》§5.1）：`XN_STRAT_EMPTY_REGION` 只有在策略跑到
 *       一半才发现区域为空时才发出，那时已耗掉全部剖切代价；快检查把这个错误
 *       提前到毫秒级。
 * @note 快通道的三步（包围盒比对 / 余量下界 / 体积粗估）都是**上界近似**，
 *       **绝不作为生成刀路的依据**——可加工性判定必须走 XK 布尔的精通道。
 * @note **非有限毛坯被拒**：毛坯的 `size` 与坐标系任一分量非有限（`NaN` /
 *       `±Inf`）⇒ `XN_BAD_PARAM`（`±Inf` 尺寸 ⇒ 无限毛坯 ⇒ 无界包围盒 ⇒
 *       过切；非有限坐标系 ⇒ 坏基座 ⇒ 静默的错误几何）。该拒绝**与是否链接
 *       XK 无关**，且**不改写 `*out`**。
 */
XnStatus XnPrep_CheckStock(int32_t part, XnHandle partBody, const XnStock* stock,
                           const XnPrepOpts* opts, XnPrepStockCheck* out);

/**
 * @brief 执行几何准备流水线，产出几何集合。[STABLE]
 * @param[in]  part     所属分区号。
 * @param[in]  partBody 零件体的外部引用句柄（原始几何，不简化）。
 * @param[in]  stock    毛坯定义（可空 = 跳过毛坯相关阶段；字段定义见
 *                       `XN/GeomPrep/Stock.h`）。
 * @param[in]  opts     准备选项（可空 = 全默认）。
 * @param[out] rep      接收流水线报告（`rep->structSize` 必须为 `sizeof(XnPrepReport)`；
 *                      `rep->geomSet` 为产出的几何集合句柄）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符；或选项 `sewTol` / `chordTol`
 *                   任一**非有限**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PREP_FAULT 零件比毛坯大（`CHECK_STOCK` 的 hard 失败）。
 * @retval XN_PREP_UNSEWN 缝合失败：开口/自交/容差超限/非流形（`SEW` 的 hard 失败）。
 * @retval XN_PREP_TOO_FINE 存在整体无法加工的过细特征（不可分层标记见报告）。
 * @retval XN_OOM Arena 配额不足（离散阶段点数或中间体超配额）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**。
 * @note **三问（01 篇 §3.5）**：① 离散——本层不生成刀路，但它**决定**下游刀轨的
 *       离散公差，收敛为 `rep->tCam = max(tolEff, tChord, tSurface)`；② 残料——
 *       **不更新**残料模型，残料模型的唯一权威更新源是 L9 仿真（`Setup.h` 更新
 *       纪律）；③ 过切——**不产生刀路**，故无过切可能；不可达记录是"欠切预警"，
 *       其处置在 L9/L11，不在本层。
 * @note **soft 阶段失败不改变返回码**：若 `rep->stage[]` 中有阶段 `status != XN_OK`
 *       而本函数返回 `XN_OK`，调用方**必须**读 `rep->stage[]` 才能知道哪些结论
 *       降级了——这是编排层唯一可能"成功但不完整"的地方。
 * @note 本函数**幂等**：同一 `partBody` + 同一 `opts` 必得同一几何集合（P6）。
 */
XnStatus XnGeomPrep_Build(int32_t part, XnHandle partBody, const XnStock* stock,
                          const XnPrepOpts* opts, XnPrepReport* rep);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_GEOMPREP_PREP_H */