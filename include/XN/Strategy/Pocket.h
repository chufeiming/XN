/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Pocket.h
 *  模块:   strategy（L6 刀路策略） / pocket（区域清除策略族）
 *  职责:   区域清除的族契约：填充方式族、陡浅分流、底面基准与留角残料交接
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **填充方式是"区域属性"，不是"策略属性"，但注册表是按策略键组织的**
 *      （`XnStrategyDesc.key`）。07 篇 §5.2 的判据是**逐胞**判定：胞内最大
 *      内接圆直径 >= 3·步距时用平行带，胞两端张角 >= 150° 时用 Voronoi，
 *      边数 4..8 用四边形元，其余用三角元。同一块区域里宽处与窄处需要
 *      **不同的填充算法**——统一用平行带则窄区必然产生大量"半刀宽"短段与
 *      重叠切削（薄刃崩刀的主因），统一用 Voronoi 则宽区退化成稀疏切削。
 *      故本族把填充方式表达成**族内枚举**（正交维度），由实现按胞切换；
 *      族内枚举而不是新增策略族，是因为切换判据本身跨胞、跨算法共用。
 *
 *      **Steeple/Despill 是"一次生成内的两段"，不是二选一**。07 篇 §5.4：
 *      面倾角超过阈值的陡面组用等高类算法清除（高效去料、允许重切削），
 *      浅面组用留角类算法清除（不重复切削），**两段必须在同一次生成中
 *      都跑完并各自更新残料预测**——否则残料模型漏算陡面段切掉的量，
 *      清根阶段会在同一块材料上重复下刀。
 *      为此本族用 `steepDespill` 标志表达"本次生成跑两段"，而 `fillMode`
 *      取陡面组或浅面组的那一个值时，表达"只跑其中一段"——那是 Plan 层
 *      把两段编成两道独立工序的用法（工序级编排属 L11）。
 *
 *      **留角残料必须显式交接给清根族**：角区（胞腔内切半径小于刀具半径）
 *      刀根本进不去，强行清的结果是薄刃切削与过切。本族默认**不**在角区
 *      重复下刀，角区残料保留在残料模型里，交 `XN_FAM_REST` 族用更小的
 *      刀清（07 篇 §9 的多刀接力）。`cornerResidual` 标志表达这一交接：
 *      它直接影响**残料预测的扣减量**——置 0 时本族声称已清掉角区，残料
 *      预测必须相应扣减，接缝处便没有余量给清根刀。
 *
 *      **底面基准属本族**：`XN_FACEGRP_BASE`（零件底面）与"区域包围盒底"、
 *      "毛坯底"是三种不同的终点。型腔侧铣切到零件底面即止（不切穿），
 *      而清根到毛坯底是完全不同的工艺意图。把终点写进本族而不让上层猜，
 *      是因为猜错的后果是**切穿零件底面**——而底面基准同时是残料预测
 *      扣减的边界，猜错还会让清根阶段无料可清。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：区域体积≈0（毛坯已切空、
 *         留量过大、几何选错面）或底面基准之下无材料可去——**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：角区胞腔的内切半径小于
 *         刀具有效半径，而 `cornerResidual` 又置 0（要求本族清角但刀
 *         进不去）——**不产出刀路**；置 1 时该角区改为留残料交清根族，
 *         本族照常产出。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的离散弦高公差严于
 *         几何能力，**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判
 *         过切（陡浅分流阈值设置不当致切深失控、Voronoi 胞腔被剔除过多
 *         致残料超出留量）——**刀路仍然产出并写入出参**。
 *      ①②③ 属"操作失败"：残料与刀路回滚到操作前状态，出参不写；
 *      ④ 属"成功执行并报告告警"：残料按**预测**更新（`predicted = 1`），
 *      未仿真的残料不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      **离散**：本族不自算公差，一律继承 `XnGeomSet.tolEff` 与 L1 的
 *      弦高自适应结果（ADR-8）。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnPocketFill、XnPocketBase、XnPocketOpts、
 *           XnPocket_DefaultOpts、XnPocket_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnPocketOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_LEAD_IN`、
 *          `XN_MOVE_LEAD_OUT`（07 篇 §2 硬约束）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W63：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 A）
 *============================================================================*/
#ifndef XN_STRATEGY_POCKET_H
#define XN_STRATEGY_POCKET_H

#include <stdint.h>

#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Strategy.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 本族的策略键（注册表用；ASCII，<= 48）[STABLE]
#define XN_STRAT_KEY_POCKET "rough_pocket"

/// 本族的策略族归属（粗加工族）[STABLE]
#define XN_STRAT_FAMILY_POCKET XN_FAM_ROUGH

/// 区域清除的填充方式（同一族内的正交维度，由实现按胞切换）[EVOLVING]
typedef enum XnPocketFill {
    XN_POCKET_FILL_NONE    = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_POCKET_FILL_ZIGZAG  = 1,  ///< 平行带往复：宽区效率最高，窄区会重叠
    XN_POCKET_FILL_VORONOI = 2,  ///< Voronoi 胞腔：刀位到边界距离 >= 刀半径
    XN_POCKET_FILL_PENTA   = 3,  ///< 四边形元：元内取等距中线（4..8 边胞）
    XN_POCKET_FILL_TETRA   = 4,  ///< 三角元：约束 Delaunay 剖分
    XN_POCKET_FILL_STEEPLE = 5,  ///< 陡面组：等高式清除（允许重切削）
    XN_POCKET_FILL_DESPILL = 6   ///< 浅面组：留角式清除（不重复切削）
} XnPocketFill;

/// 底面基准（区域清除的深度终点）[EVOLVING]
typedef enum XnPocketBase {
    XN_POCKET_BASE_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_POCKET_BASE_FACE   = 1,  ///< 零件底面（`XN_FACEGRP_BASE`）：切到即止，不切穿
    XN_POCKET_BASE_REGION = 2,  ///< 加工区包围盒底面：切穿到区域底
    XN_POCKET_BASE_STOCK  = 3   ///< 毛坯底面：切到毛坯底（型腔不穿透）
} XnPocketBase;

/**
 * 区域清除选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点（07 篇 §14.1）。
 *  @note **步距在本族是"带间距/胞腔目标尺度"**：平行带模式下是相邻带的
 *        间距，Voronoi 模式下是胞腔的目标尺度，语义统一但作用对象不同。
 *        它与等高族（XY 平面内的层内步距）同名不同义，故族内定义。
 *  @note **本族不承载留量、离散公差与刀具半径**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *        留量在本族尤其关键：留量即残料，留量被清完则清根无料可清。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 4 个
 *        double（`stepOver` / `cutAngle` / `steepAngle` / `minCellW`）与通用参数
 *        `XnStratCommon` 的 3 个 double（`chordTol` / `stepover` / `safeZ`）任一
 *        为 NaN / ±Inf ⇒ 消费方（`XnStrategy_Run` 与**本族族入口**）返回
 *        `XN_BAD_PARAM`，**失败时出参逐字节未改写**。理由：NaN 与任何值比较
 *        **恒为 false** ⇒ 穿过所有 `> tol` 类判据 ⇒ **判据静默失效**（带间距/
 *        陡浅分流判据失效 ⇒ 切深失控；离散步长判据失效 ⇒ 刀轨点分布不受控；
 *        `safeZ` 非有限 ⇒ 抬刀判据失效 ⇒ 抬不过腔口 ⇒ 快移穿工件）。
 *        **不夹值、不换缺省**。`safeZ` 的**负值合法**（负值 = 取毛坯顶面）
 *        ⇒ 只拒**非有限**，不拒负值。
 */
typedef struct XnPocketOpts {
    int32_t       structSize;     ///< 必须为 `sizeof(XnPocketOpts)`；版本化打头
    int32_t       pad0;           ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double        stepOver;       ///< 带间距/胞腔目标尺度（mm；0 = 按刀径派生 0.6·D）
    double        cutAngle;       ///< 平行带方向角（deg；绕 +Z，自 +X 起算）
    double        steepAngle;     ///< 陡/浅分流阈值（deg；面法向与刀轴夹角）
    double        minCellW;       ///< 最小胞腔宽度（mm；0 = 按刀具有效半径派生）
    XnPocketFill  fillMode;       ///< 填充方式（陡浅两段时的浅面侧算法）
    XnPocketBase  baseRef;        ///< 底面基准（深度终点）
    int32_t       steepDespill;   ///< 非 0 = 本次生成跑陡面组 + 浅面组两段
    int32_t       cornerResidual; ///< 非 0 = 角区残料保留（交清根族清）
} XnPocketOpts;

/**
 * @brief 写入区域清除的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note **写入的默认值必须与 `XnPocket_AskParams` 参数表的 `defVal` 逐项
 *       一致**：参数面板显示的默认值与实际生成行为不符，是最难排查的一类缺陷。
 * @note 默认填充方式取平行带往复，底面基准取零件底面，陡浅两段关闭
 *       （单段运行），角区残料保留（交清根族）。
 */
void XnPocket_DefaultOpts(XnPocketOpts* opts);

/**
 * @brief 查询区域清除的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnPocketOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带族前缀**（本族为 `pk_`）：族前缀在全部策略族间唯一，
 *       同一族前缀在全组只对应一个策略族。参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnPocket_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_POCKET_H */
