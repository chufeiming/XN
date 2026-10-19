/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Spiral.h
 *  模块:   strategy（L6 刀路策略） / spiral（螺旋加工策略族）
 *  职责:   螺旋加工的族契约：径向螺距、层高、旋向、中心来源与进刀方式
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **螺旋的三个长度量分属两个方向，混用是最常见的参数误用**：
 *      `radialPitch` 是**径向**螺距（相邻两圈刀心轨迹之间的距离，在投影
 *      平面内量取），`stepDown` 是 **Z 向**层高（每层下降多少）。
 *      沿螺旋边下刀时，刀具每转下降**一个层高**，故螺旋进刀的有效螺距
 *      等于 `stepDown` 而不是 `radialPitch`——这两个量同名近义却分属两轴，
 *      故本族在参数说明里逐个写明其量取方向。
 *
 *      **螺旋半径与刀具半径的关系是三条硬判据**，它们共同决定"这条螺旋
 *      能不能切干净"：
 *      ① **首圈贴壁**：刀心轨迹恒等于轮廓内偏 R（R 为刀具有效半径，含磨损
 *         量），故壁面到刀心的距离就是刀具半径——本族**不提供偏置量参数**，
 *         偏置量由 L2 承载，提供它会让"贴壁"这件事变得可调且不可验证。
 *      ② **圈间覆盖**：刀具一圈扫过的环带宽度是 2R，故径向螺距须
 *         **不大于刀径 2R**，否则相邻两圈之间会留下一圈未切的残料环带；
 *         反过来螺距过小则重复切削比例上升、效率下降。
 *      ③ **末圈可达**：末圈刀心到螺旋中心的距离不得为负（刀心不能越过
 *         中心）；对**非圆形**轮廓，内圈刀心轨迹的最小曲率半径若小于 R，
 *         刀具在该圈切不到底——该圈不应生成，残区交清根族。
 *
 *      **圆腔效率优势有前提，缺一不可**：圆腔的轮廓是等距线，螺旋的每一
 *      圈都是同心圆，**切宽恒定**——这是螺旋相对平行带的核心优势（无进给
 *      停顿、无换向冲击、恒定啮合角）。该优势在两种情况下消失：
 *      ① 腔形**不是圆形**（锥形或异形腔里，相邻圈的切宽随方位变化，腹部
 *         过宽、颈部过窄，且颈部先触发上述③的不可达判据）；
 *      ② 腔内**有障碍**（螺旋是从壁面向中心连续收缩的路径，立柱或夹具
 *         必然挡在路上，且无处绕行——这是螺旋相对 Voronoi 的结构性劣势）。
 *
 *      **族归属的说明**（与 07 篇 §2 的表存在差异，特此登记）：07 篇把
 *      `fin_spiral` 列在精加工族，而本族按负责人裁定归入**粗加工族**——
 *      螺旋以"连续去料"为目标，其径向螺距与层高是去料参数而非表面质量
 *      参数。差异待 07 篇同步（见报告的待裁项清单）。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：轮廓相对刀半径内偏后已
 *         无材料可去，或腔体半径不足以容下一整圈刀——**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：末圈刀心轨迹的最小曲率
 *         半径小于刀具有效半径（非圆腔颈部切不到底），或腔内障碍物挡住
 *         向心收缩的路径——**不产出刀路**；后一种情况螺旋无处绕行，
 *         应改用 Voronoi 式区域清除。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的离散弦高公差严于
 *         几何能力，**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判
 *         过切（径向螺距大于刀径致圈间残料环带、螺旋中心偏心致切宽不均
 *         而局部切深超限）——**刀路仍然产出并写入出参**。
 *      ①②③ 属"操作失败"：残料与刀路回滚到操作前状态，出参不写；
 *      ④ 属"成功执行并报告告警"：残料按**预测**更新（`predicted = 1`），
 *      未仿真的残料不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      **离散**：本族不自算公差，一律继承 `XnGeomSet.tolEff` 与 L1 的
 *      弦高自适应结果（ADR-8）。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnSpiralTurn、XnSpiralCenter、XnSpiralEntry、XnSpiralOpts、
 *           XnSpiral_DefaultOpts、XnSpiral_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnSpiralOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_ARC`、
 *          `XN_MOVE_HELIX`、`XN_MOVE_LEAD_IN`、`XN_MOVE_LEAD_OUT`
 *          （较 07 篇 §2 的表多 `XN_MOVE_ARC`：螺旋的圈由圆弧段构成，
 *           不发圆弧就无法表达螺旋，见报告的待裁项清单）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W63：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 A）
 *============================================================================*/
#ifndef XN_STRATEGY_SPIRAL_H
#define XN_STRATEGY_SPIRAL_H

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
#define XN_STRAT_KEY_SPIRAL "rough_spiral"

/// 本族的策略族归属（粗加工族）[STABLE]
#define XN_STRAT_FAMILY_SPIRAL XN_FAM_ROUGH

/// 螺旋旋向（刀心绕中心的行进方向）[EVOLVING]
typedef enum XnSpiralTurn {
    XN_SPIRAL_TURN_NONE = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_SPIRAL_TURN_CCW  = 1,  ///< 逆时针（与 `XN_ARC_CCW` 同向）
    XN_SPIRAL_TURN_CW   = 2   ///< 顺时针（与 `XN_ARC_CW` 同向）
} XnSpiralTurn;

/// 螺旋中心来源（决定螺旋绕谁收缩）[EVOLVING]
typedef enum XnSpiralCenter {
    XN_SPIRAL_CENTER_NONE      = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_SPIRAL_CENTER_CENTROID  = 1,  ///< 区域形心（面积矩心）——通用且确定
    XN_SPIRAL_CENTER_INSCIRCLE = 2,  ///< 最大内切圆圆心——圆腔下与中心重合
    XN_SPIRAL_CENTER_BBOX      = 3   ///< 区域包围盒中心——最简单但偏心时切宽不均
} XnSpiralCenter;

/// 进刀方式（螺旋怎么下到第一层）[EVOLVING]
typedef enum XnSpiralEntry {
    XN_SPIRAL_ENTRY_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_SPIRAL_ENTRY_HELIX  = 1,  ///< 沿螺旋边下刀：边走边降，切宽恒定
    XN_SPIRAL_ENTRY_RAMP   = 2,  ///< 直线斜坡下刀：起步冲击小于直插
    XN_SPIRAL_ENTRY_PLUNGE = 3   ///< 直插：仅平底刀且带中心刃时允许
} XnSpiralEntry;

/**
 * 螺旋加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点（07 篇 §14.1）。
 *  @note **本族不提供"偏置量"参数**：刀心轨迹与壁面的距离恒等于刀具半径
 *        （L2 承载），可调的偏置量会让"贴壁"不可验证。
 *  @note **本族不承载留量、离散公差与刀具半径**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 2 个
 *        double（`radialPitch` / `stepDown`）与通用参数 `XnStratCommon` 的 3 个
 *        double（`chordTol` / `stepover` / `safeZ`）任一为 NaN / ±Inf ⇒ 消费方
 *        （`XnStrategy_Run` 与**本族族入口**）返回 `XN_BAD_PARAM`，**失败时出参
 *        逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有
 *        `> tol` 类判据 ⇒ **判据静默失效**（螺距/层高判据失效能产出重叠刀路；
 *        离散步长判据失效 ⇒ 刀轨点分布不受控；`safeZ` 非有限 ⇒ 抬刀判据失效
 *        ⇒ 抬不过腔口 ⇒ 快移穿工件）。**不夹值、不换缺省**。`safeZ` 的**负值
 *        合法**（负值 = 取毛坯顶面）⇒ 只拒**非有限**，不拒负值。
 */
typedef struct XnSpiralOpts {
    int32_t        structSize; ///< 必须为 `sizeof(XnSpiralOpts)`；版本化打头
    int32_t        pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double         radialPitch; ///< 径向螺距（mm；相邻圈刀心间距；0 = 按刀径派生 0.5·D）
    double         stepDown;   ///< 层高（mm；Z 向；0 = 按刀径派生 0.25·D）
    XnSpiralTurn   turnSense;  ///< 螺旋旋向
    XnSpiralCenter centerMode; ///< 螺旋中心来源
    XnSpiralEntry  entryMode;  ///< 进刀方式
} XnSpiralOpts;

/**
 * @brief 写入螺旋加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note **写入的默认值必须与 `XnSpiral_AskParams` 参数表的 `defVal` 逐项
 *       一致**：参数面板显示的默认值与实际生成行为不符，是最难排查的一类缺陷。
 * @note 默认逆时针旋向、中心取区域形心、进刀方式取沿螺旋边下刀——后者
 *       在切宽恒定这一点上优于直线斜坡与直插。
 */
void XnSpiral_DefaultOpts(XnSpiralOpts* opts);

/**
 * @brief 查询螺旋加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnSpiralOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带族前缀**（本族为 `sp_`）：族前缀在全部策略族间唯一，
 *       同一族前缀在全组只对应一个策略族。参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnSpiral_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_SPIRAL_H */
