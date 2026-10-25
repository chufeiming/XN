/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Remove.h
 *  模块:   sim（L9 仿真与验证） / remove（材料去除与残料推进）
 *  职责:   刀路扫掠体的残料推进算法契约：精度分级、预测/权威分路、增量推进
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头是残料模型的"执行面"，`Setup/StockQuery.h` 是它的"观察面"。**
 *      残料模型的数据归 L5 所有，本层**不得**直接改写其内部结构——本层通过
 *      L5 的写入面入口（来源声明、已加工标记、残料推进）去更新它。边界在此：
 *      **L5 拥有数据，L9 决定切什么。**
 *
 *      **预测更新与仿真权威更新必须分路实现，不得互相污染**（06 篇 §4.6 的核心
 *      裁决）。本头把它们做成**两个独立入口**而非一个带开关的入口，理由是
 *      一个带开关的入口迟早会被"顺手传错开关"地调用，而那条路径的后果是
 *      静默的：残料不准，而上层以为它是准的。
 *        · 预测更新：按刀轨扫掠体与毛坯的**布尔差集**估算（快、不精确），
 *          结果必须带 `predicted` 标记，**不可作为清根的唯一依据**。
 *        · 权威更新：逐 Move 的**实际材料去除**判定（慢、准），是清根、
 *          半精留量与最终验收的正式依据。
 *
 *      **两级精度策略**（10 篇 §2）在本层落地为 `XnRemovePrecision`：
 *      过切检测与残料体积走**网格**（快、保守——宁可假阳性不可漏检），
 *      残差轮廓走 **B-Rep**（准——成品面精度是质量问题，可由后续工序兜底）。
 *      默认取 `XN_REMOVE_HYBRID`：网格推进 + B-Rep 精化轮廓。
 *      理由：刀路有百万级 Move，每 Move 做一次精确求交的代价是分钟级，
 *      全流程退化到小时级；全网格则秒级——差三个数量级，而过切检测的有效性
 *      在网格精度下已经足够。
 *
 *      **增量推进**：残料推进按刀路**分段**进行，游标记录已推进到的 Move
 *      序号，避免每次整条重算。游标与**残料来源**绑定——来源一变，游标即
 *      作废（实现须重置并全量重推，不得静默跳过已推进段），否则会把
 *      "已按预测扫过的段"当成"已按权威判定过的段"而漏检。
 *
 *      **本层不做的事**：不做全 B-Rep 精确布尔过切检测（时间成本三个数量级）；
 *      不自动修正过切（与 ADR"不自动修正"一致）；不在机测量闭环（属 MES 层）。
 *
 *      **选项的浮点必须有限**（D-94 / D-102 ①；W70）：`XnRemoveOpts` 的
 *      `cellXY` / `layerDZ` / `minThk` **逐字段**判**非有限** ⇒ 推进入口返回
 *      `XN_BAD_PARAM`；**`<= 0` 合法**（"用残料模型自身分辨率 / 自身层厚"）
 *      ⇒ **只判非有限**。理由见 `XnRemoveOpts` 的 @note：残料模型被非有限
 *      阈值污染 ⇒ **模型被永久污染**（不是一次算错）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、tool/tool、motion/toolpath、setup/setup、
 *           setup/stockquery
 *  导出:   XnRemovePrecision、XnRemoveOpts、XnRemoveCursor、XnRemoveStat、
 *          XnRemoveRequest、XnRemove_DefaultOpts、XnRemove_Predict、
 *          XnRemove_Apply、XnRemove_ResidualContour
 *  不变量: 预测更新后 `predicted != 0`；权威更新后 `predicted == 0`；
 *          已加工面标记只在权威路径写入；推进方向单调（不得回填材料）
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev4  ★ **残料推进体素档真实化后的契约订正**（0.7.0 第 5 波 ·
 *                   组员 A2 落地、负责人验收；**纯注释、零契约变更、零 ABI 漂移**）：
 *                   ① 两个推进入口的 `@retval XN_NOT_IMPLEMENTED` 由「残料推进
 *                   **引擎尚未实现**（骨架期桩）」改为「**B-Rep / 混合档**的
 *                   诚实桩（精化那半边依赖几何内核）」⇒ **体素档已真实现**
 *                   （纯算术、**不依赖 XK**）；② `XN_BAD_PARAM` 增列两条**真实
 *                   的拒绝理由**：分辨率选项与残料模型自身不一致、推进与模型状态
 *                   不相容（目标列已被更浅的推进冻结 ⇒ 写入面无法表达更深的推进 ⇒
 *                   **如实报错，不静默少推进**——少推进 ＝ 残料高估 ＝ 清根多切
 *                   ＝ **过切方向**）；③ `XnRemoveOpts` 增注「分辨率选项**只在与
 *                   残料模型自身一致时可兑现**」与「残料模型当前 **Z 向连续**
 *                   （`layerDZ` 恒为 0）⇒ `layerDZ` **现无可兑现正值**」；
 *                   ④ `XnRemoveStat.nLayers` 增注「Z 向连续 ⇒ **触及层数恒为 0**
 *                   （**不是漏算**）」。
 *      2026-10-25  rev3  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                   组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：
 *                   `XnRemove_ResidualContour` 的 `@retval` **补
 *                   `XN_NOT_IMPLEMENTED`**（B-Rep 精化视图依赖 XK ⇒ 参数与层号校验
 *                   通过后**恒返此码**；`out` 一个字节都不写）。
 *      2026-10-20  rev2  W70：`XnRemoveOpts` 的三个浮点（`cellXY` / `layerDZ` /
 *                     `minThk`）**非有限 ⇒ `XN_BAD_PARAM`** 的契约明文化
 *                     （D-94 / D-102 ①）；**`<= 0` 仍合法**；**纯注释、零 ABI**
 *      2026-10-19  rev1  初版（阶段一：L9 材料去除契约冻结；残料模型组）
 *============================================================================*/
#ifndef XN_SIM_REMOVE_H
#define XN_SIM_REMOVE_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 残料推进的精度分级 [STABLE]
typedef enum XnRemovePrecision {
    XN_REMOVE_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_REMOVE_VOXEL  = 1,  ///< 体素推进（网格近似；快、保守）
    XN_REMOVE_BREP   = 2,  ///< B-Rep 精确（慢；用于残差轮廓与成品面）
    XN_REMOVE_HYBRID = 3   ///< 分级：网格推进 + B-Rep 精化残差轮廓
} XnRemovePrecision;

/** 残料推进选项（版本化）[EVOLVING]
 *
 *  @note **三个浮点字段必须有限**（D-94 第三类浮点入参 / D-102 ①）：`cellXY` /
 *        `layerDZ` / `minThk` **逐字段**判**非有限**（NaN / ±Inf）⇒ 推进入口
 *        返回 `XN_BAD_PARAM`（**失败时出参 `cursor` / `stat` 逐字节未改写**）。
 *        **`<= 0` 仍是合法值**（`cellXY` / `layerDZ` = 用残料模型自身分辨率 /
 *        自身层厚；`minThk` = 不设门槛）⇒ 守卫**只判非有限**，**不判 0**。
 *  @note 理由：残料模型被**非有限**阈值污染的后果**不是一次算错，而是模型被
 *        永久污染**——网格边长 / 层厚非有限 ⇒ 可能制造退化网格（零长 /
 *        负长 / NaN 步距）⇒ 触发"列被永久楔死"那类 P0；最小可加工厚度非
 *        有限 ⇒ 厚度判据失效（`NaN` ⇒ 比较恒假 ⇒ **判不出该停下的地方**）。
 *  @note 本选项经 `XnRemoveRequest.opts` 承载（宿主形参是**出参方向** ⇒
 *        浮点**不可逐字段枚举**）⇒ 门禁按**族级**登记（见
 *        `tools/structfloat-audit.txt` 的 `XnRemoveOpts` 族级条目）。
 *  @note ★ **分辨率选项的「可兑现性」（0.7.0 第 5 波 / W-5 体素档落地后订正）**：
 *        `cellXY` / `layerDZ` **只在与残料模型自身分辨率 / 层厚一致时才可兑现**
 *        ⇒ **不一致 ⇒ `XN_BAD_PARAM`**（**只报错、不静默改用模型分辨率**）——
 *        静默改用会让宿主以为自己指定了精度、实际却是另一套。
 *        ⚠️ **残料模型当前 Z 向连续**（`XnStockModelInfo.layerDZ` **恒为 0**
 *        ⇒ 分层体素只存在于**查询侧派生**视图）⇒ ⇒ **`layerDZ` 现无可兑现
 *        正值**（给了正值 ⇒ 报 `XN_BAD_PARAM`，**不是**"用了就生效"）。
 */
typedef struct XnRemoveOpts {
    int32_t structSize;  ///< 必须为 `sizeof(XnRemoveOpts)`；版本化打头
    int32_t precision;   ///< 精度分级（`XnRemovePrecision`）
    int32_t markFaces;   ///< 非 0 = 把刀路覆盖的面标记为"已加工"
    int32_t incremental; ///< 非 0 = 允许增量推进（须同时给出游标）
    int32_t pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t pad1;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  cellXY;      ///< 网格边长（mm；<= 0 = 用残料模型自身分辨率）
    double  layerDZ;     ///< Z 向层厚（mm；<= 0 = 用残料模型自身层厚）
    double  minThk;      ///< 最小可加工厚度（mm；低于此值的残料不再推进）
} XnRemoveOpts;

/// 残料推进游标（记录某一来源下已推进到的 Move 序号）[EVOLVING]
typedef struct XnRemoveCursor {
    int32_t       structSize; ///< 必须为 `sizeof(XnRemoveCursor)`；版本化打头
    int32_t       lastMove;   ///< 已推进到的最后一个 Move 序号（-1 = 未开始）
    int32_t       nApplied;   ///< 累计推进的 Move 数
    int32_t       pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnStockSource source;     ///< 该游标绑定的残料来源（**与来源绑定**）
    int32_t       pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double        volRemoved; ///< 累计去除材料体积（mm³）
} XnRemoveCursor;

/// 残料推进统计 [EVOLVING]
typedef struct XnRemoveStat {
    int32_t structSize; ///< 必须为 `sizeof(XnRemoveStat)`；版本化打头
    int32_t nMoves;     ///< 本次推进覆盖的 Move 数
    int32_t nColumns;   ///< 本次推进触及的残料列数
    int32_t nLayers;    ///< 本次推进触及的残料层数（⚠️ **残料模型 Z 向连续**
                        ///< ⇒ `layerDZ` 恒为 0 ⇒ **该值恒为 0**（**不是漏算**））
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  volRemoved; ///< 本次去除材料体积（mm³）
    double  maxDepth;   ///< 本次最大切深（mm）
} XnRemoveStat;

/** 残料推进请求（版本化；进参面与出参面打包在一起）[EVOLVING]
 *
 *  @note **入参成员**：`tp` / `tool` / `opts`（只读）。
 *  @note **出参成员**：`cursor` / `stat`（由推进入口改写；二者均可为空）。
 *  @note 打包而非拆成多段形参，是为了守住"参数 ≤ 5"的纪律，并让
 *        "推进一次"的全部上下文显式可见——漏传游标与漏传阈值都会静默
 *        改变结果，而静默改变结果正是残料模型最不能出的错。
 */
typedef struct XnRemoveRequest {
    int32_t            structSize; ///< 必须为 `sizeof(XnRemoveRequest)`
    int32_t            pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnToolpath*  tp;         ///< 刀路（只读）
    const XnTool*      tool;       ///< 刀具（只读；提供扫掠体包络）
    const XnRemoveOpts* opts;      ///< 精度与阈值选项（可空 = 默认）
    XnRemoveCursor*    cursor;     ///< 增量游标（可空 = 全条推进）
    XnRemoveStat*      stat;       ///< 接收推进统计（可空 = 不取统计）
} XnRemoveRequest;

/**
 * @brief 写入残料推进的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认精度取 `XN_REMOVE_HYBRID`：网格推进（快、保守）+ B-Rep 精化
 *       残差轮廓（准）——与 10 篇 §2 的两级精度策略一致。
 * @note 默认 `markFaces` 为**开**：权威路径必须记录"哪些面被切过"，否则残料
 *       模型将无法回答"这个面有没有资格被清根"。
 */
XnStatus XnRemove_DefaultOpts(XnRemoveOpts* opts);

/**
 * @brief 预测更新残料（刀路生成阶段；快、不精确）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] req   推进请求（`cursor` / `stat` 由本入口改写）。
 * @param[in,out] stock 残料模型（就地更新）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法，或 `req->opts->precision` 为哨兵值，或
 *         `req->opts` 的**三个浮点字段非有限**（`cellXY` / `layerDZ` /
 *         `minThk`；NaN / ±Inf）——**`<= 0` 不拒**（是合法的"用缺省"语义）；
 *         或**分辨率选项与残料模型自身不一致**（不可兑现 ⇒ 只报错、不静默改用
 *         模型分辨率）；或**推进与模型状态不相容**（目标列已被更浅的推进冻结 ⇒
 *         写入面无法表达更深的推进 ⇒ **如实报错，不静默少推进**）。
 * @retval XN_NOT_IMPLEMENTED 精度分级为 `XN_REMOVE_BREP` / `XN_REMOVE_HYBRID`
 *         （**B-Rep 精化那半边依赖几何内核** ⇒ 诚实桩）；**`XN_REMOVE_VOXEL` 档
 *         已真实现**（纯算术、**不依赖 XK** ⇒ 默认构型下即可用）。
 * @note **本入口的结果必须带 `predicted` 标记**：推进后模型的
 *       `predicted` 恒为非 0，来源为 `XN_STOCKSRC_PREDICTED`。
 *       未仿真的残料**不可作为清根的唯一依据**（06 篇 §4.6）。
 * @note **本入口不得写已加工面标记**：预测路径不携带该信息
 *       （06 篇 §4.5），给它补上标记等于伪造权威。故 `opts->markFaces`
 *       在本入口**被忽略**。
 * @note 预测路径只做"刀具扫掠体 ∩ 毛坯"的布尔差集，**不区分"材料被切掉了"
 *       与"材料本来就薄"**——薄壁件上，预测残料会把从未加工过的薄处也
 *       标成待清。这是预测残料与权威残料的**能力差异**，不是精度差异。
 * @see XnRemove_Apply
 */
XnStatus XnRemove_Predict(int32_t part, XnRemoveRequest* req, XnStockModel* stock);

/**
 * @brief 仿真权威更新残料（逐 Move 精确判定；慢、准）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] req   推进请求（`cursor` / `stat` 由本入口改写）。
 * @param[in,out] stock 残料模型（就地更新）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法，或 `req->opts->precision` 为哨兵值，或
 *         `req->opts` 的**三个浮点字段非有限**（`cellXY` / `layerDZ` /
 *         `minThk`；NaN / ±Inf）——**`<= 0` 不拒**（是合法的"用缺省"语义），
 *         或**分辨率选项与残料模型自身不一致**，或**推进与模型状态不相容**
 *         （目标列已被更浅的推进冻结 ⇒ 写入面无法表达更深的推进），
 *         或**模型已被预测更新污染**（预测来源的模型不得做权威更新）。
 * @retval XN_NOT_IMPLEMENTED 精度分级为 `XN_REMOVE_BREP` / `XN_REMOVE_HYBRID`
 *         （**B-Rep 精化那半边依赖几何内核** ⇒ 诚实桩）；**`XN_REMOVE_VOXEL` 档
 *         已真实现**（纯算术、**不依赖 XK** ⇒ 默认构型下即可用）。
 * @note **本入口是残料模型的唯一权威更新源**（10 篇 §3）。推进后模型的
 *       `predicted` 恒为 0，来源为 `XN_STOCKSRC_SIMULATED`。
 * @warning **不得在预测残料上做权威更新**：若模型当前为预测来源
 *          （`predicted != 0`），本入口返回 `XN_BAD_PARAM` 并**拒绝**推进。
 *          权威更新须作用在**从毛坯重建**的模型上。
 *          理由：来源标签一旦被清零，上层就再也无法显示"未经仿真验证"，
 *          而残料其实仍是预测的——这是 06 篇 §4.6 点名的"最危险的错误"。
 * @note 本入口**写已加工面标记**（`opts->markFaces` 为开时）：权威路径
 *       逐 Move 判定"材料是否真的被切掉"，据此标记被切过的面与列。
 *       这正是清根"只动有资格动的面"所依赖的信息来源。
 * @see XnRemove_Predict
 */
XnStatus XnRemove_Apply(int32_t part, XnRemoveRequest* req, XnStockModel* stock);

/**
 * @brief 取残差轮廓（B-Rep 精化视图；**借用视图**）。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  stock 残料模型（只读）。
 * @param[in]  layer 层号（取值域见 `XnStockModelInfo.nLayer`）。
 * @param[out] out   接收轮廓（**借用视图；`XnStockBoundary` 无 `structSize` 字段**，
 *                   故本入口**不校验版本**——见下方注记）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或层号越界。
 * @retval XN_NOT_IMPLEMENTED B-Rep 精化视图依赖 XK ⇒ **参数与层号校验通过后恒返此码**
 *         （诚实桩；`out` **一个字节都不写**）。
 * @note **2026-10-20 修正契约描述**（负责人裁定 D-38）：原文写的是
 *       「`out->structSize` 须为 `sizeof(XnStockBoundary)`」并把"structSize
 *       不符"列入 `@retval`——**但 `XnStockBoundary` 根本没有 `structSize`
 *       字段**（它是 `StockQuery.h` 里的**无版本借用视图**结构体，首字段是
 *       `nContour`）。该要求**无法被实现满足**，实现组如实报告后由负责人裁决。
 *       裁决：**改契约描述，不改结构体**——理由见 D-38。本 API 的版本化点
 *       另有其处：`XnRemoveOpts` / `XnRemoveCursor` / `XnRemoveStat` /
 *       `XnRemoveRequest` 四者都带 `structSize`，出参的版本自检落在它们身上；
 *       借用视图不需要版本化（它的生命周期由残料模型约束，不是由版本约束）。
 * @note **借用视图**：点数组随**残料模型**存活，调用方**不得**释放或改写；
 *       需跨生命周期持有请深拷贝到宿主内存。
 * @note **本入口是两级精度策略的"准"那一半**：残料推进走网格（快、保守），
 *       而残差轮廓——即成品面与残料的分界——走 B-Rep（准）。
 *       网格导出的轮廓是层级阶梯状的，直接用于成品面会让表面精度失真。
 * @note 与网格层轮廓的分工：网格轮廓供快速判定与区域清除取形，
 *       本入口供成品面精度与靠壁余量核算。
 * @see XnStockQuery_LayerContour
 */
XnStatus XnRemove_ResidualContour(int32_t part, const XnStockModel* stock,
                                   int32_t layer, XnStockBoundary* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_REMOVE_H */
