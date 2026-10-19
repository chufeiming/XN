/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Flowline.h
 *  模块:   strategy（L6 刀路策略） / flowline（流线精加工策略族）
 *  职责:   流线精加工的族契约：刀轨间距的确定方式、曲率自适应、扇贝高与刀轴倾角
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **流线的核心取舍是"参数空间等距"还是"真实等距"**（07 篇 §6.1）。参数空间
 *      等距是纯函数式的（给定 u_k 即得 u_{k+1}），天然满足 P6 的逐位一致性；真实
 *      等距要逐点解测地距离方程，代价约 5–10 倍，且在参数域退化点（E = 0 或
 *      G = 0）不收敛。XN 的默认是**参数空间等距 + 曲率自适应补偿**：物理步距在
 *      局部超限时**细分该处的参数步长**，而不是把整条刀轨改判为真实等距——
 *      后者会因迭代初值依赖上一条刀轨而随浮点舍入漂移，直接违反 P6。
 *
 *      **扇贝高必须用刀具的有效角半径而非名义直径**（07 篇 §6.2）。球头刀
 *      `XnTool.cornerR == XnTool.dia / 2`，牛鼻刀的有效角半径是 `cornerR`，平底
 *      刀的角半径为 0——平底刀在平面上根本没有扇贝（圆柱扫掠出的槽底是平的），
 *      此时约束退化，步距改由**曲面曲率**单独决定。拿 `dia / 2` 代入公式会在
 *      平底刀上凭空造出一个并不存在的扇贝，并把步距收得过小。
 *
 *      **刀心偏置在几何侧做，不交给控制器**（07 篇 §6.3）：精加工的刀心轨迹在
 *      阶段②就已偏置到位，故本族发射的 `XnMove.comp` 恒为 `XN_COMP_OFF`——控制
 *      器再补偿一次就是二次补偿；五轴联动时多数控制器本就不支持刀轴相关的
 *      C41/C42。故本族**不提供**偏置模式开关：偏置量由刀具几何唯一确定，
 *      可调的偏置量会让"贴壁"不可验证。
 *
 *      **跨族量一律不重复定义**（本族不定义的项及其宿主）：
 *      留量 → `XnOperation.stockAllow`（L5）；离散公差 → `XnGeomSet.tolEff`
 *      （L4，叠加 L1 的弦高自适应，ADR-8）；刀具半径与圆角 → `XnTool.dia` /
 *      `XnTool.cornerR`（L2）；面语义分组 → `XnFaceGroup`（L4）。
 *      07 篇 §2 列出的本族参数 `uStep` / `tol` / `tiltAngle` 中，**`tol` 归
 *      通用层**（它约束的是曲线逼近曲面的偏差，不是相邻刀轨之间的残留）。
 *      另两项中，**`uStep` 与 `tiltAngle` 属本族**：`uStep` 是**参数域**的步长
 *      （无量纲），与通用层的毫米制步距不同源；`tiltAngle` 相对的是**曲面法向**
 *      且在进给方向平面内度量，作用是让球头刀接触点的线速度不为零（07 篇
 *      §11.1），三轴机床刀轴固定时该参数不生效。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：目标面集内无有效加工面，或该
 *         面集上的残料已为空——无材料可去，**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：目标面最大曲率半径小于刀具有效
 *         角半径（刀具"漂浮"于曲面之上，表面质量不可控）——应换更小刀径，
 *         诊断须给出建议刀径，**不产出刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的扇贝高超过刀具有效角
 *         半径（严于刀具几何能力）——放宽扇贝高或改用更小的有效角半径，
 *         **不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：局部细分补偿后
 *         自检预判仍过切——**刀路仍然产出并写入出参**，调用方按
 *         `XnStatus_Severity` 弹警告并高亮命中的 Move。
 *      ①②③ 属"操作失败"：残料与刀路回滚到操作前状态，出参不写；④ 属"成功
 *      执行并报告告警"：残料按**预测**更新（`predicted = 1`），未仿真的残料
 *      不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      **真实等距模式的 Newton 迭代不收敛返回 `XN_MATH_NO_CONVERGE`**（数学段），
 *      而不是伪装成策略段失败——诊断路由要能把它指回 L1 的收敛问题。
 *------------------------------------------------------------------------------
 *  依赖:   tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnFlowlineDir、XnFlowlineSpacing、XnFlowlineCurv、XnFlowlineOpts、
 *           XnFlowline_DefaultOpts、XnFlowline_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnFlowlineOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_ARC`、
 *          `XN_MOVE_ARC_MORPH`（07 篇 §2 硬约束），且 `comp` 恒为
 *          `XN_COMP_OFF`
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W60：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 B）
 *============================================================================*/
#ifndef XN_STRATEGY_FLOWLINE_H
#define XN_STRATEGY_FLOWLINE_H

#include <stdint.h>

#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Strategy.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 本族的策略键（注册表用；ASCII，<= 48）[STABLE]
#define XN_STRAT_KEY_FLOWLINE "fin_flowline"

/// 本族的策略族归属（精加工族）[STABLE]
#define XN_STRAT_FAMILY_FLOWLINE XN_FAM_FINISH

/// 流线推进方向（刀轨在参数域中的走向）[EVOLVING]
typedef enum XnFlowlineDir {
    XN_FLOWLINE_DIR_NONE  = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_FLOWLINE_DIR_U     = 1,  ///< 沿参数域 U 方向推进（刀轨横跨 V 向）
    XN_FLOWLINE_DIR_V     = 2,  ///< 沿参数域 V 方向推进（刀轨横跨 U 向）
    XN_FLOWLINE_DIR_MIXED = 3   ///< 混合：按连通域交替 U/V 推进（岛状件常用）
} XnFlowlineDir;

/// 刀轨间距的确定方式（07 篇 §6.1 的核心取舍）[EVOLVING]
typedef enum XnFlowlineSpacing {
    XN_FLOWLINE_SPACING_NONE  = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_FLOWLINE_SPACING_PARAM = 1,  ///< 参数空间等距（默认；纯函数式，逐位可复现）
    XN_FLOWLINE_SPACING_REAL  = 2   ///< 真实等距（解测地等距线；贵且可能不收敛）
} XnFlowlineSpacing;

/// 曲率自适应策略（凸区收步距的方式）[EVOLVING]
typedef enum XnFlowlineCurv {
    XN_FLOWLINE_CURV_NONE    = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_FLOWLINE_CURV_SCALLOW = 1,  ///< 恒定扇贝高（按局部曲率半径收步距）
    XN_FLOWLINE_CURV_FIXED  = 2   ///< 固定步距（不随曲率收；高曲率区可能过切）
} XnFlowlineCurv;

/**
 * 流线精加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点，插入字段会让已存档的
 *        工艺文件整体错位（07 篇 §14.1）。
 *  @note **本族不承载留量、离散公差与刀具半径**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *  @note **本族不提供步距（毫米制）参数**：物理步距由扇贝高与曲率**导出**
 *        （Δ = 2·sqrt(2·R·h - h²)，凸区再按曲率半径收步距），可调的步距输入
 *        会让"扇贝高"这一质量承诺失效。`uStep` / `vStep` 是**参数域**的步长
 *        上限（无量纲），只约束参数推进的粗细，不等于物理刀距。
 *  @note `scallop` 与 `tiltAngle` 是本族的**语义核心**，不属通用层：
 *        前者约束的是**相邻两条刀轨之间**的残留高度（填充方式专属），后者
 *        相对**曲面法向**度量（球头刀接触点零速的唯一解法）。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 5 个
 *        double（`scallop` / `uStep` / `vStep` / `minCutLen` / `tiltAngle`）与
 *        通用参数 `XnStratCommon` 的 3 个 double（`chordTol` / `stepover` /
 *        `safeZ`）任一为 NaN / ±Inf ⇒ 消费方（`XnStrategy_Run` 与**本族族入口**）
 *        返回 `XN_BAD_PARAM`，**失败时出参逐字节未改写**。理由：NaN 与任何值
 *        比较**恒为 false** ⇒ 穿过所有 `> tol` 类判据 ⇒ **判据静默失效**
 *        （扇贝高判据失效 ⇒ 残留高度超差；离散步长判据失效 ⇒ 刀轨点分布不受控；
 *        `safeZ` 非有限 ⇒ 抬刀判据失效 ⇒ 抬不过腔口 ⇒ 快移穿工件）。
 *        **不夹值、不换缺省**。`safeZ` 的**负值合法**（负值 = 取毛坯顶面）
 *        ⇒ 只拒**非有限**，不拒负值。
 */
typedef struct XnFlowlineOpts {
    int32_t         structSize; ///< 必须为 `sizeof(XnFlowlineOpts)`；版本化打头
    int32_t         pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double          scallop;    ///< 允许扇贝高 h（mm；相邻刀轨间的残留高度）
    double          uStep;      ///< 参数空间 U 步长上限（无量纲；参数域跨度占比）
    double          vStep;      ///< 参数空间 V 步长上限（无量纲；参数域跨度占比）
    double          minCutLen;  ///< 最短切削段长（mm；短于此的刀轨段并入相邻段）
    double          tiltAngle;  ///< 刀轴相对曲面法向的倾角（deg；仅刀轴可控时生效）
    XnFlowlineDir   dir;        ///< 流线推进方向
    XnFlowlineSpacing spacing;  ///< 刀轨间距的确定方式
    XnFlowlineCurv  curv;       ///< 曲率自适应策略
} XnFlowlineOpts;

/**
 * @brief 写入流线精加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note 默认推进方向取 U、间距取参数空间等距、曲率策略取恒定扇贝高；扇贝高
 *       取 0.005 mm（5 µm）——它**必须与刀具有效角半径联动校验**，故不写成
 *       与刀径无关的魔数。
 */
void XnFlowline_DefaultOpts(XnFlowlineOpts* opts);

/**
 * @brief 查询流线精加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnFlowlineOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带 `fl_` 前缀**：参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnFlowline_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_FLOWLINE_H */
