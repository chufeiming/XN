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
 *
 *      **毛坯的值类型在 L4，工序建模的归属在本层**：`XnStock` / `XnStockType`
 *      的**值定义**在 `XN/GeomPrep/Stock.h`（L4 几何准备——毛坯的**算法**与
 *      **值类型**同层），本头 include 它复用（L5 → L4 向下，合法）⇒ 毛坯作为
 *      **一次装夹的属性**仍归本层（`XnSetup.stock` 字段与毛坯不变量在此）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           geomprep/stock（毛坯的**值类型** `XnStock`/`XnStockType` 归 L4，
 *           本头 include 复用）、
 *           motion/toolpath（IR 类型引用，不产生实现期反向依赖）
 *  导出:   XnFixture、XnSetup、XnGroup、XnOperation、XnSkipReason、XnStockModel、
 *          Setup/Group/Operation/StockModel 系列接口
 *          （含 rev2 增补的 XnGroup_Ask / XnOperation_Ask 读入口，
 *           rev3 增补的 XnSetup_Ask 读入口；
 *           rev7：`XnStock` / `XnStockType` 的**值定义**改由
 *           `XN/GeomPrep/Stock.h`（L4）持有，本头只 include 复用）
 *  不变量: 毛坯包围盒体积 > 0；Operation 必须挂在某个 Group 下；
 *          残料模型的包围盒覆盖其全部毛坯
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev10  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                    组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：
 *                    `XnStockModel_Create` 的 `@retval` **补
 *                    `XN_NOT_IMPLEMENTED`**（毛坯类型非 `XN_STOCK_BLOCK` /
 *                    `XN_STOCK_CYLINDER` ⇒ 该两类的全局包围盒查询缺 XK ⇒ **纯降级**，
 *                    本入口不建模型）。
 *      2026-10-23  rev9  W300 单③：**把 `XnOperation_Generate` 的 @note 订正为
 *                   "分派在 L11"的事实**（纯注释，零 ABI、零行为改动）——分派机制
 *                   **已冻结**，但落在 **L11**（L11 → L6 是**向下依赖**，合法），
 *                   而 L5 → L6 是**向上依赖** ⇒ 本入口**保持桩**；分派入口是
 *                   `XnWorkflow_Dispatch`（`XN/Plan/Workflow.h`）。
 *      2026-10-23  rev8  W299：**订正 `XnOperation_Generate` 的"L6 唯一入口"承诺为
 *                   事实**（纯注释，零 ABI）——原 @note 写"等高/平行/流线/区域清除/
 *                   侧铣/5 轴等**全部**共用本入口，靠 `op->strategy` 分派"
 *                   ⇒ **该承诺为假**：本入口**整体降级 `XN_NOT_IMPLEMENTED`**
 *                   （`src/Setup/Setup.cpp` 的 `XnOperation_Generate` 末行）
 *                   ⇒ **没有任何一族**能从本入口产出刀路。**降级的真实理由不是
 *                   "L6 未实现"**（`XnStrategy_Run` 已完整实现）**而是"L5 → L6
 *                   的分派机制未冻结"**（L5 → L6 是向上依赖，违反"依赖只向下"）
 *                   ⇒ 分派落在 L11（台账 D-261 ③②）。⇒ @note 改为事实描述，并
 *                   **补齐缺失的 @retval**（`XN_NOT_IMPLEMENTED` /
 *                   `XN_WRONG_PARTITION` / `XN_STALE_HANDLE`——三者均为实现
 *                   **实际返回**的码，此前未列；17 篇 §3.1 的两段式失败契约）。
 *      2026-10-22  rev7  W199：**`XnStock` / `XnStockType` 的值定义下沉到 L4**
 *                   `XN/GeomPrep/Stock.h`（毛坯的**值类型**与毛坯的**算法**
 *                   同层）⇒ 本头改为 include 它（L5 → L4 **向下**，合法）⇒
 *                   `src/GeomPrep/Stock.cpp` 不再向上 include ⇒ G4 门禁 D002
 *                   消红。**值布局与语义一字未改**（四字段 + 五个枚举值逐值
 *                   不变 ⇒ 零 ABI 漂移）。毛坯在**工序建模**中的归属不变。
 *      2026-10-21  rev6  负责人（D-183 ③）：**订正 `XnStockModel.source` 的注释**——
 *                       曾写"`XnStockSource` 三态：0=预测 1=仿真权威 2=实测"，**三项全错**
 *                       （真值：`XN_STOCKSRC_NONE`(0) 是**哨兵**「来源未指定、非法值、
 *                       实现须拒绝」、`PREDICTED`(1)、`SIMULATED`(2)、`MEASURED`(3)
 *                       ⇒ 是**三态 + 一个哨兵**，不是三态）⇒ 按真值订正
 *                       ——**纯注释，零 ABI**
 *      2026-10-20  rev5  W98（负责人）：`XnStockModel_Stats` 的**包围盒**非有限改为
 *                       拒收（`XN_BAD_PARAM`，只报错不修正，失败时出参逐字节未改写）
 *                       ——rev4 的"如实透传"理由（"不参与算术"）对 `bbMin`/`bbMax`
 *                       **不成立**（下游拿它当列下标换算的被减数 ⇒ `(int32_t)NaN`
 *                       ⇒ 野指针写，W90 实测）；**体量字段维持 rev4 原样**并登记
 *                       为待裁（D-131）——**纯注释，零 ABI**
 *      2026-10-20  rev4  W82：补"非有限入参拒绝"语义（`XnSetup_Create` 的毛坯
 *                       尺寸 `+Inf`、`XnStockModel_Create` 的毛坯原点 ⇒
 *                       `XN_BAD_PARAM`；`XnStockModel_Stats` 的浮点字段为**出参
 *                       方向**⇒ 如实透传）——**纯注释，零 ABI**
 *      2026-10-12  rev1  初版（阶段一：L5 工艺建模契约冻结）
 *      2026-10-20  rev3  增补 `XnSetup_Ask` 读入口（D-41）与 `XnOperation.skipReason`
 *                       字段 + `XnSkipReason` 枚举（D-42）；均为**末尾追加**，不改既有字段
 *============================================================================*/
#ifndef XN_SETUP_SETUP_H
#define XN_SETUP_SETUP_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif


/// 夹具 [EVOLVING]
typedef struct XnFixture {
    XnHandle   solid;      ///< 夹具实体句柄（0 表示无）
    XnVec3     clearance;  ///< 安全间隙（mm；刀具与夹具的最小允许距离）
    int32_t    clampPt;    ///< 需避让的压板点索引（无则 -1）
    int32_t    active;     ///< 非 0 = 参与碰撞检查
} XnFixture;

/** 工序跳过原因（"为什么这一步没有生成刀路"）[EVOLVING]
 *
 *  @note **与 `XnOperation.enabled` 分工**：抑制是**用户意图**（`enabled == 0`，
 *        用户主动按下的），跳过是**系统判定结果**（条件不成立、毛坯不足、
 *        约束冲突……）。12 篇 §3.2 要求"抑制与跳过**保留参数**"——参数是工艺资产，
 *        恢复时不能丢。故"没跑"这件事必须**持久可查**：重启工程后仍要能回答
 *        "这步为什么被跳过"，否则使用者只会看到一道空洞的缺口。
 *  @note **rev3 追加（2026-10-20，负责人裁决 D-42）**：此前本层自持侧表记录跳过原因，
 *        侧表**不随工程文件持久化** ⇒ 语义在持久化边界处丢失。改为落在工序属性上。
 *  @note **rev3 附注——枚举自 `Plan/Workflow.h` 迁入本头**：本枚举原本定义在 L11
 *        Plan 头，但 `skipReason` 字段在 **L5** 的 `XnOperation` 上，而 L5 **不得**
 *        依赖 L11（依赖只向下）⇒ 枚举必须与字段同层可及，故迁至本头。
 *        **既有枚举值逐值不变**（`XN_SKIP_NONE = 0` / `XN_SKIP_DISABLED = 1` /
 *        `XN_SKIP_CONDITION = 2`），仅**追加** 4 个新值 ⇒ 枚举即 ABI 的约束满足。
 */
typedef enum XnSkipReason {
    XN_SKIP_NONE       = 0,  ///< 未跳过（本工序已正常参与排序与生成）
    XN_SKIP_DISABLED   = 1,  ///< 人工抑制（`enabled = 0`；**参数保留**）
    XN_SKIP_CONDITION  = 2,  ///< 条件不成立（如"仅当毛坯为棒料时才执行"）
    XN_SKIP_NO_STOCK   = 3,  ///< 毛坯不足（该工序无任何可加工余量）
    XN_SKIP_NO_TOOL    = 4,  ///< 无刀在库（刀库中无所需刀具）
    XN_SKIP_CONSTRAINT = 5,  ///< 约束冲突（残料依赖 / 刀具冲突 / 机床能力未解）
    XN_SKIP_UNRESOLVED = 6   ///< 判据不可得（如机床能力表缺项；计入"未判定"而非"无违反"）
} XnSkipReason;

/// 工序属性 [EVOLVING]
typedef struct XnOperation {
    int32_t    number;     ///< 工序号（1 起；NC 中的 O 号）
    XnHandle   strategy;   ///< 刀路策略标识（**分区实体表内的策略实体句柄**；
                           ///< 键表是描述符的唯一权威，句柄是它在分区的投影；
                           ///< 见 Strategy/Strategy.h。rev3 订正 D-49）
    XnHandle   tool;       ///< 刀具句柄
    XnHandle   group;      ///< 所属 Group 句柄
    int32_t    seq;        ///< 工序顺序（可重排；由 Plan 层维护）
    int32_t    enabled;    ///< 0 = 抑制（保留参数但不生成刀路）
    int32_t    simulated;  ///< 非 0 = 已通过仿真验证
    double     stockAllow; ///< 本工序目标留量（mm；半精加工用）
    const char* comment;   ///< 工序注释（借用视图；写入 NC 头部）
    int32_t    skipReason; ///< 跳过原因（`XnSkipReason`；`XN_SKIP_NONE` = 未跳过）
                           ///< **rev3 追加**（2026-10-20，负责人裁决 D-42）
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
 *        无法表达"权威但来自实测"——那会把实测残料误判为不可信而白白放弃清根。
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
    int32_t  source;      ///< 残料来源（`XnStockSource`：**三态 + 一个哨兵**——
                           ///< `XN_STOCKSRC_NONE`(0) 是**哨兵**（来源未指定；**非法值**，
                           ///< 实现须拒绝）、`XN_STOCKSRC_PREDICTED`(1) 预测更新、
                           ///< `XN_STOCKSRC_SIMULATED`(2) 仿真权威更新、
                           ///< `XN_STOCKSRC_MEASURED`(3) 实测回写）
                           ///< **rev2 追加**；`XnStockSource` 定义在
                           ///< `Setup/StockQuery.h`（L5 同目录）
                           ///< **rev6 订正（D-183 ③）**：本注释曾写成"三态：0=预测
                           ///< 1=仿真权威 2=实测"——**三项全错**（真值是 1/2/3；且 0 是
                           ///< 「来源未指定」的**哨兵**，**不是**「预测」）⇒ 按上列订正
                           ///< ——**纯注释，零 ABI**
} XnStockModel;

/**
 * @brief 创建 Setup（一次装夹）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts Setup 属性。
 * @param[out] out  接收 Setup 句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_MACH_UNKNOWN `opts->machine` 句柄悬空。
 * @note **rev4 补充（2026-10-20，W82）**：毛坯尺寸的**非有限**值（`+Inf`）在
 *       本入口被拒 ⇒ `XN_BAD_PARAM`（失败时 `*out` 不被改写）；`NaN` 与非正
 *       尺寸仍由 L4 的 `XnStock_Validate` 判 ⇒ `XN_PREP_FAULT`（**既有判据与
 *       错误码不变**）。`opts->fixture.clearance` 与 `opts->stock` 的其余浮点
 *       字段在本入口**只作属性存储**（原样入库），不参与算术或判据 ⇒ 不在此
 *       校验（避免过度校验）。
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
 * @brief 读取 Setup 属性。[STABLE]
 * @param[in]  h    Setup 句柄。
 * @param[out] out  接收属性拷贝（含 `machine` / `part` / `stock` / `fixture` /
 *                  `fixtureSetup` / `seq` / `name`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配）。
 * @note **rev3 追加（2026-10-20，负责人裁决 D-41）**：此前本层只写不读——
 *       `XnSetup` 无读入口，而 **12 篇 §3 的排序键第一条就是"装夹顺序（`Setup.seq`）
 *       —— 硬约束：不同装夹不能混排"**。上层于是绕开本层公共接口，直接经
 *       `XnStore_Lookup` 读 `XN_STORE_SETUP` 的载荷——那是**存储层后门**：
 *       绕过层接口读私有载荷，使本层的字段语义失去唯一出处。
 *       故补此读入口；上层**应当**改用它，不得再走后门。
 */
XnStatus XnSetup_Ask(XnHandle h, XnSetup* out);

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
 * @retval XN_WRONG_PARTITION `op->strategy` / `op->tool` 属**其它分区**（D-58 / D-69：
 *                     "属别的分区"与"未登记"是两种病因，错误码必须能区分）。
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
 * @retval XN_BAD_PARAM 参数非法（`part` 为负 / `arena` 或 `out` 为空）。
 * @retval XN_WRONG_PARTITION 线程未绑定分区，或绑定的分区与 `part` 不符。
 * @retval XN_STALE_HANDLE 工序句柄悬空，或不是 Operation 类实体。
 * @retval XN_NOT_IMPLEMENTED **当前实现整体降级**（见下方 @note）：**分派落在
 *         L11**（L11 → L6 是**向下依赖**，合法）⇒ 本层**不得**跨层分派 ⇒ 本入口
 *         **保持桩**（**不因 L6 已实现而改称"已实现"**）。
 * @retval XN_STRAT_EMPTY_REGION 加工区域为空（无材料可去除）。**解冻后才可达**。
 * @retval XN_STRAT_TOL_NOT_MET  离散公差严于几何能力。**解冻后才可达**。
 * @note **这是 L5 侧对 L6 策略族暴露的形态**（**签名层面**：调用方不需要
 *       为每种策略写一次调用，编译期也不会因新增策略而改签名 —— ADR-2 收益）。
 * @note ⚠️ **当前实现状态（rev9 订正，W300 单③ 实测）——"共用本入口、靠
 *       `op->strategy` 分派"**仍未发生**：本入口**整体降级**
 *       `XN_NOT_IMPLEMENTED`（`src/Setup/Setup.cpp` 的 `XnOperation_Generate`
 *       末行）⇒ 等高/平行/流线/区域清除/侧铣/5 轴等**没有任何一族**能从
 *       本入口产出刀路。**分派机制已冻结，但落在 L11**（L11 → L6 是**向下
 *       依赖**，合法；L5 → L6 是**向上依赖**，违反"依赖只向下"）⇒ 本入口
 *       **保持桩**（台账 D-261 ③②）。**分派入口在 L11**：`XnWorkflow_Dispatch`
 *       （`XN/Plan/Workflow.h`）——它**经 L6 的策略注册表**取族实现。
 *       **已真实实现的部分**：参数校验（分区号、工序句柄、Arena 与刀路出参
 *       非空）⇒ 相应失败返回 `XN_BAD_PARAM` / `XN_STALE_HANDLE` / `XN_WRONG_PARTITION`。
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
 * @retval XN_PREP_FAULT 毛坯本身非法（`XnStock_Validate` 拦下：尺寸/包围盒越界或**非有限**）。
 * @retval XN_OOM 模型体积分辨率导致的体素量超出 Arena 配额。
 * @retval XN_NOT_IMPLEMENTED 毛坯类型**非** `XN_STOCK_BLOCK` / `XN_STOCK_CYLINDER`
 *         （该两类的全局包围盒查询缺 XK）⇒ **纯降级**：本入口**不建模型**，
 *         `*out` **不被改写**。
 * @note **D-98 补注**：本入口对**非有限**毛坯尺寸返回 `XN_PREP_FAULT`（**L4 校验拦下**，
 *       非本层自判）⇒ 该码此前**未列在本入口的 `@retval` 里**（契约分叉）⇒ 现补上。
 *       注意与 `XN_BAD_PARAM` 的分工：**参数形态非法**（空指针 / `structSize` 不符）⇒
 *       `XN_BAD_PARAM`；**参数值非法**（尺寸非有限 / 越界）⇒ `XN_PREP_FAULT`（由 L4 判）。
 * @note **rev4 补充（2026-10-20，W82）**：毛坯**坐标系原点**的非有限值
 *       （`NaN`/`±Inf`）由本入口判 ⇒ `XN_BAD_PARAM`（失败时 `*out` 不被改写）。
 *       毛坯**尺寸**的 `+Inf` 同理 ⇒ `XN_BAD_PARAM`；`NaN` 与非正尺寸仍由 L4
 *       判 ⇒ `XN_PREP_FAULT`（既有判据与错误码不变）。
 */
XnStatus XnStockModel_Create(int32_t part, const XnStock* stock, XnArena* arena,
                             XnStockModel** out);

/**
 * @brief 汇总残料模型统计。[STABLE]
 * @param[in]  model 残料模型。
 * @param[out] stats 接收统计（`stats->structSize` 必须为 `sizeof(XnStockModel)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **rev4 补充（2026-10-20，W82）**：本入口是**逐字段原样回报**（统计值
 *       即模型自身的摘要字段）⇒ 浮点字段在本入口是**出参方向**、不参与任何
 *       算术或判据 ⇒ 非有限值**如实透传**（不静默改写、也不在此拒收）。
 * @note **rev5 修订（2026-10-20，W98）——rev4 的前提对"包围盒"不成立**：rev4 的
 *       理由是"不参与任何算术或判据"，但 `bbMin`/`bbMax` 是**下游算术的几何
 *       基准**（`XnMaterial_Account` 把 `info.bbMin` 当列下标换算的**被减数**
 *       ⇒ `(int32_t)NaN`（UB）⇒ 野指针写 ⇒ SIGSEGV，W90 实测）。故**包围盒
 *       （`bbMin`/`bbMax` 六分量）非有限 ⇒ `XN_BAD_PARAM`**，且只报错、绝不修正
 *       （不夹值、不换缺省），失败时 `*stats` **逐字节未改写**。
 *       **体量字段（`residualVol`/`removedVol`）非有限 ⇒ `XN_BAD_PARAM`**
 *       （rev7 / W102）：本入口是**整结构转发**（`*stats = *model`）⇒ 非有限体量
 *       **原样落进**调用方的统计出参 ⇒ 下游拿它做算术（材料去除率、剩余体积
 *       百分比）⇒ 污染下游 ⇒ 与包围盒**同一判据**（0.2.0 第 7 项：基准与结果
 *       一视同仁）。**只判非有限**（`0` 是合法值：还没切 / 还没去除）。
 *       ⚠️ `XnStockQuery_Info` 的出参**不含**体量字段 ⇒ 该入口**不读**体量
 *       ⇒ 维持 **NA**（不读 ⇒ 不判，D-94）。
 *       `XnStockModel_Create` 产出的模型包围盒**必为有限** ⇒ 本判据只拦**被调用方
 *       改写**的模型，不拦合法模型。
 */
XnStatus XnStockModel_Stats(const XnStockModel* model, XnStockModel* stats);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SETUP_SETUP_H */