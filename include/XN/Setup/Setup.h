/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Setup.h
 *  模块:   setup（L5 工艺建模） / setup（工艺树与残料模型）
 *  职责:   毛坯/夹具/Setup/Group/Operation 工艺树的实体定义与残料模型接口
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **三层工艺树 Setup → Group → Operation 是五家商业 CAM 的公共抽象**
 *      （Mastercam 的 Setup/Group/Op、NX 的 Geometry Group/Operation、
 *      hyperMILL 的 Strategy Block）。选它不是因为哪家更强，而是因为**只有它
 *      能表达"一次装夹下的多工序"这一工业现实**：
 *
 *          Setup（一次装夹：工件坐标系 + 毛坯 + 夹具 + 机床）
 *            └── Group（一组加工阶段共享的目标几何，如"5 轴粗加工全部面"）
 *                  └── Operation（策略 + 刀具 + 参数 + 生成的一条刀路）
 *
 *      **残料模型（Stock Model）是本层的隐藏主角**（P7 / ADR-3）。它不是"加工完
 *      就算了"的副产品，而是**跨工序累积的状态**：上一道工序切掉的材料决定下一道
 *      的进刀区域，清根（Rest Machining）更是直接读取它来定位前刀未到的角落。
 *      PowerMill / hyperMILL 的核心竞争力正是这个模型。本引擎把它建成显式实体，
 *      理由见 ADR-3：纯高度场丢竖直壁信息，纯边界曲线撑不起区域清除。
 *
 *      **残料模型的更新纪律**：仿真（L9）是唯一的**权威**更新源。刀路生成阶段
 *      可以基于"预测"更新（快速但不精确），但该更新必须带 `predicted` 标记；
 *      未仿真的残料不可作为清根的唯一依据。这一条写进契约，是为了让上层 UI
 *      有办法显示"该结果未经仿真验证"。
 *
 *      **本层不解释工艺语义**：为什么先粗后精、留多少余量、怎么排序——这些是
 *      L11 Plan 的事。本层只提供承载它们的结构（`00 篇 §1` P3）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath（IR 类型引用，不产生实现期反向依赖）
 *  导出:   XnStockType、XnStock、XnFixture、XnSetup、XnGroup、XnOperation、
 *          XnStockModel、Setup/Group/Operation/StockModel 系列接口
 *          （含 rev2 增补的 XnGroup_Ask / XnOperation_Ask 读入口）
 *  不变量: 毛坯包围盒体积 > 0；Operation 必须挂在某个 Group 下；
 *          残料模型的包围盒覆盖其全部毛坯
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-12  rev1  初版（阶段一：L5 工艺建模契约冻结）
 *============================================================================*/
#ifndef XN_SETUP_SETUP_H
#define XN_SETUP_SETUP_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 毛坯类型 [STABLE]
typedef enum XnStockType {
    XN_STOCK_BLOCK    = 0,  ///< 长方体（最常见）
    XN_STOCK_CYLINDER = 1,  ///< 圆柱（棒料）
    XN_STOCK_MESH     = 2,  ///< 网格毛坯（扫描件 / 锻造件）
    XN_STOCK_SOLID    = 3,  ///< 实体毛坯（由 XK B-Rep 定义；精度最高）
    XN_STOCK_NONE     = 4   ///< 无毛坯（钣金 / 增材 / 线切割）
} XnStockType;

/// 毛坯 [EVOLVING]
typedef struct XnStock {
    XnStockType type;      ///< 类型
    XnFrame     frame;     ///< 毛坯坐标系（Box/Cylinder 的定位）
    XnVec3      size;      ///< 尺寸（mm：Box=长宽高；Cylinder=直径×直径×高）
    XnHandle    solid;     ///< 实体/网格毛坯句柄（type 为 SOLID/MESH 时有效）
} XnStock;

/// 夹具 [EVOLVING]
typedef struct XnFixture {
    XnHandle   solid;      ///< 夹具实体句柄（0 表示无）
    XnVec3     clearance;  ///< 安全间隙（mm；刀具与夹具的最小允许距离）
    int32_t    clampPt;    ///< 需避让的压板点索引（无则 -1）
    int32_t    active;     ///< 非 0 = 参与碰撞检查
} XnFixture;

/// 工序属性 [EVOLVING]
typedef struct XnOperation {
    int32_t    number;     ///< 工序号（1 起；NC 中的 O 号）
    XnHandle   strategy;   ///< 刀路策略标识（注册表键，见 Strategy/Strategy.h）
    XnHandle   tool;       ///< 刀具句柄
    XnHandle   group;      ///< 所属 Group 句柄
    int32_t    seq;        ///< 工序顺序（可重排；由 Plan 层维护）
    int32_t    enabled;    ///< 0 = 抑制（保留参数但不生成刀路）
    int32_t    simulated;  ///< 非 0 = 已通过仿真验证
    double     stockAllow; ///< 本工序目标留量（mm；半精加工用）
    const char* comment;   ///< 工序注释（借用视图；写入 NC 头部）
} XnOperation;

/// Group 属性（共享目标几何的一组工序）[EVOLVING]
typedef struct XnGroup {
    XnHandle   setup;      ///< 所属 Setup 句柄
    XnHandle   geomSet;    ///< 目标几何集合句柄（GeomPrep 产出）
    int32_t    seq;        ///< 组顺序
    const char* name;      ///< 组名（借用视图）
} XnGroup;

/// Setup 属性（一次装夹）[EVOLVING]
typedef struct XnSetup {
    XnHandle   machine;    ///< 机床句柄
    XnHandle   part;       ///< 零件体句柄（XK Body）
    XnStock    stock;      ///< 毛坯
    XnFixture  fixture;    ///< 夹具
    XnHandle   fixtureSetup; ///< 夹具定位（三坐标找正结果）
    int32_t    seq;        ///< 装夹顺序（多件套料时）
    const char* name;      ///< Setup 名（借用视图）
} XnSetup;

/** 残料模型（跨工序累积的加工状态）[EVOLVING]
 *
 *  @note `predicted` 非 0 表示该模型由刀路**预测**更新而非仿真**权威**更新。
 *        上层据此决定是否显示"未经仿真验证"标记（见文件头更新纪律）。
 *
 *  @note **rev2（2026-10-13，负责人裁定 D-15）**：残料来源实为**三态**
 *        （预测 / 仿真权威 / 实测回写），二值 `predicted` 表达不了第三态。
 *        尾部追加 `source` 字段承载三态；`predicted` 降级为 `source` 的**派生量**
 *        （`source == 预测` 时为 1），保持既有调用方源码兼容。
 *        **三态为什么必需**：清根（`Strategy/Rest.h`）必须区分
 *        "预测残料"（**没有**已加工面标记 ⇒ 不具备清根资格）与
 *        "仿真权威残料"（有标记 ⇒ 可清）。二值标志只能表达"不是权威"，
 *        无法表达"权威但来自实测"——那会��实测残料误判为不可信而白白放弃清根。
 *        详见 `Setup/StockQuery.h` 的 `XnStockSource` 与 `XnMachinedState`。
 */
typedef struct XnStockModel {
    int32_t  structSize;  ///< 必须为 `sizeof(XnStockModel)`
    int32_t  predicted;   ///< 非 0 = 预测更新（**派生量**：`source` 为预测时为 1）
    int32_t  nOps;        ///< 已计入的工序数
    XnVec3   bbMin;       ///< 覆盖包围盒最小角
    XnVec3   bbMax;       ///< 覆盖包围盒最大角
    double   residualVol; ///< 剩余材料体积（mm³）
    double   removedVol;  ///< 已去除材料体积（mm³）
    int32_t  source;      ///< 残料来源（`XnStockSource` 三态：0=预测 1=仿真权威 2=实测）
                           ///< **rev2 追加**；`XnStockSource` 定义在
                           ///< `Setup/StockQuery.h`（L5 同目录）
} XnStockModel;

/**
 * @brief 创建 Setup（一次装夹）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts Setup 属性。
 * @param[out] out  接收 Setup 句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_MACH_UNKNOWN `opts->machine` 句柄悬空。
 * @note Setup 句柄是 Group 的父引用；删除 Setup 时本引擎**不级联删除**子节点
 *       （见 `XnSetup_Delete` 的说明），因为工序树的重排/抑制是上层语义（P3）。
 */
XnStatus XnSetup_Create(int32_t part, const XnSetup* opts, XnHandle* out);

/**
 * @brief 删除 Setup。[STABLE]
 * @param[in] h Setup 句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @warning **不级联**：若该 Setup 下仍有 Group，删除后这些 Group 成为孤儿。
 *        本引擎不做隐式级联，因为"删除时如何处置子工序"是上层工艺语义。
 *        调用方须先自行删除子树，或使用 `XnSetup_CanDelete` 预检。
 */
XnStatus XnSetup_Delete(XnHandle h);

/**
 * @brief 预检 Setup 是否可删（无子 Group）。[STABLE]
 * @param[in]  h    Setup 句柄。
 * @param[out] out  接收结果（可空）：0 = 可删，非 0 = 仍有子 Group。
 * @return XnStatus 成功返回 `XN_OK`。
 */
XnStatus XnSetup_CanDelete(XnHandle h, int32_t* out);

/**
 * @brief 创建 Group 并挂到 Setup 下。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  setup 父 Setup 句柄。
 * @param[in]  geomSet 目标几何集合句柄（0 表示"用零件整体"）。
 * @param[out] out    接收 Group 句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_WRONG_PARTITION `setup` 属其它分区。
 */
XnStatus XnGroup_Create(int32_t part, XnHandle setup, XnHandle geomSet,
                        XnHandle* out);

/**
 * @brief 读取 Group 属性。[STABLE]
 * @param[in]  h    Group 句柄。
 * @param[out] out  接收属性拷贝（含 `setup` / `geomSet` / `seq` / `name`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配）。
 * @note **rev2 增补（2026-10-13，负责人裁决 W3 提的阻塞项）**：此前
 *       `XnGroup_Create` 只写不读——`group.geomSet` **没有读入口**。
 *       而 L6 策略族必须靠 `geomSet` 分派加工面（侧壁面/底面/自由曲面），
 *       缺读入口会逼**每个策略各写一套解引用**，那正是"机制进核心、
 *       语义交上层"（00 篇 P3）要防的事：同一份取法分散到 N 份，
 *       将来改一次要改 N 处。
 *       ⇒ 读入口进内核（这里），分派规则进策略层（各自按 `XnFaceGroup` 决定
 *       用哪些面），两者的边界不动。
 * @note 与 `XnTool_Ask` / `XnMachine_Ask` 同族：**无 `part` 形参**——
 *       句柄自带分区号（`partition:16`），分区归属由实体表校验，
 *       失败返回 `XN_STALE_HANDLE`。**不需要**全局 current-context。
 */
XnStatus XnGroup_Ask(XnHandle h, XnGroup* out);

/**
 * @brief 读取 Operation 属性。[STABLE]
 * @param[in]  h    Operation 句柄。
 * @param[out] out  接收属性拷贝（含 `group` / `strategy` / `tool` / `seq` /
 *                  `enabled` / `simulated` / `stockAllow` / `comment`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **rev2 增补**：与 `XnGroup_Ask` 同理——工序属性此前只写不读，
 *       而 L9 仿真与 L11 编排都需要读出 `enabled` / `simulated` / `stockAllow`。
 */
XnStatus XnOperation_Ask(XnHandle h, XnOperation* out);

/**
 * @brief 设置工序的**抑制状态**（启用 / 停用）。[STABLE]
 * @param[in] h       工序句柄。
 * @param[in] enabled 非 0 = 启用；0 = 抑制（保留全部参数，仅跳过生成）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **rev3 增补（2026-10-13，负责人裁定 D-20）**：此前工序属性**只写不读也不改**
 *       （`Create` 写、`Ask` 读），L11 工序编排要**抑制**某道工序却**无处下手**——
 *       `XnOperation.enabled` 只能建时定，建完改不了。⇒ 补可变属性更新入口。
 * @note **抑制保留全部参数**：抑制 ≠ 删除。参数是**工艺资产**，
 *       恢复工序时必须还能拿回原来的刀与参数（`Plan/Template.h` 的模板同理）。
 */
XnStatus XnOperation_SetEnabled(XnHandle h, int32_t enabled);

/**
 * @brief 设置工序顺序（工序树内的排序位）。[STABLE]
 * @param[in] h   工序句柄。
 * @param[in] seq 新顺序号（>= 0；同组内唯一性由实现保证）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **rev3 增补**：L11 `Plan/Workflow.h` 的排序与换刀优化需要能改工序顺序。
 */
XnStatus XnOperation_SetSeq(XnHandle h, int32_t seq);

/**
 * @brief 列出某个 Setup 下的全部 Group。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  h    Setup 句柄。
 * @param[out] buf  接收 Group 句柄数组（**调用方预分配**）。
 * @param[in]  cap  `buf` 容量。
 * @param[out] n    接收实际数量。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `cap < 0`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_OVERFLOW 容量不足（`n` 写入**需求数**）。
 * @note **rev3 增补**：L11 编排需要遍历工艺树；此前只有"建"与"读单个"，
 *       **没有列举**入口。
 * @note **两段式失败契约**（17 篇 §3.1）：`XN_OVERFLOW` **必须**写需求数；
 *       其余失败**不得**写出参（写 0 与"结果为空"不可区分）。
 */
XnStatus XnSetup_EnumerateGroups(int32_t part, XnHandle h, XnHandle* buf,
                                 int32_t cap, int32_t* n);

/**
 * @brief 列出某个 Group 下的全部 Operation。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  h    Group 句柄。
 * @param[out] buf  接收 Operation 句柄数组（**调用方预分配**）。
 * @param[in]  cap  `buf` 容量。
 * @param[out] n    接收实际数量。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `cap < 0`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_OVERFLOW 容量不足（`n` 写入**需求数**）。
 * @note **rev3 增补**：同 `XnSetup_EnumerateGroups`。
 */
XnStatus XnGroup_EnumerateOperations(int32_t part, XnHandle h, XnHandle* buf,
                                     int32_t cap, int32_t* n);

/**
 * @brief 创建 Operation 并挂到 Group 下。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  group 父 Group 句柄。
 * @param[in]  op    工序属性（`strategy`/`tool` 必须有效）。
 * @param[out] out   接收 Operation 句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STRAT_FAULT `op->strategy` 未在策略注册表登记。
 * @retval XN_TOOL_FAULT  `op->tool` 句柄悬空或几何不自洽。
 */
XnStatus XnOperation_Create(int32_t part, XnHandle group, const XnOperation* op,
                            XnHandle* out);

/**
 * @brief 生成一条 Operation 的刀路。[STABLE]
 * @param[in]     part  所属分区号（与 op 同区）。
 * @param[in]     op    工序句柄。
 * @param[in]     arena Arena（刀路在其中分配；由调用方持有并释放）。
 * @param[out]    out   接收刀路（借用视图，随 Arena 生命周期）。
 * @param[in,out] stock 残料模型（可空；非空时按预测结果就地更新）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STRAT_EMPTY_REGION 加工区域为空（无材料可去除）。
 * @retval XN_STRAT_TOL_NOT_MET  离散公差严于几何能力。
 * @note **这是 L6 策略族对上层暴露的唯一形态**：等高/平行/流线/区域清除/
 *       侧铣/5 轴等**全部**共用本入口，靠 `op->strategy` 分派。调用方不需要
 *       为每种策略写一次调用，编译期也不会因新增策略而改签名（ADR-2 收益）。
 */
XnStatus XnOperation_Generate(int32_t part, XnHandle op, XnArena* arena,
                              XnToolpath** out, XnStockModel* stock);

/**
 * @brief 创建残料模型（由毛坯初始化）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in]     stock 毛坯。
 * @param[in]     arena Arena（模型数据在其中分配）。
 * @param[out]    out   接收残料模型（借用视图，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_OOM 模型体积分辨率导致的体素量超出 Arena 配额。
 */
XnStatus XnStockModel_Create(int32_t part, const XnStock* stock, XnArena* arena,
                             XnStockModel** out);

/**
 * @brief 汇总残料模型统计。[STABLE]
 * @param[in]  model 残料模型。
 * @param[out] stats 接收统计（`stats->structSize` 必须为 `sizeof(XnStockModel)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 */
XnStatus XnStockModel_Stats(const XnStockModel* model, XnStockModel* stats);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SETUP_SETUP_H */