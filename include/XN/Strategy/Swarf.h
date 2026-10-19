/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Swarf.h
 *  模块:   strategy（L6 刀路策略） / swarf（侧铣策略族）
 *  职责:   侧铣的族契约：偏置模式、刀轴前后角、刀轨排布方向与侧壁残留厚度
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **侧铣的核心取舍是"恒定偏置"还是"恒定刀轴角"**（07 篇 §10.1）。两者的
 *      差别不在参数多少，而在**"角度相对哪个点的法向度量"**：
 *        · 恒定法向偏置：刀心轨迹沿**刀心落点处**的曲面法向等距偏置固定距离
 *          `offset` 生成。实现最简、确定性强；但刀轴与**接触点处**法向的夹角
 *          会随曲率与切向偏移变化 ⇒ 切宽变化 ⇒ 载荷波动。
 *        · 恒定刀轴角：刀轴与**接触点处**局部法向的夹角恒为 λ。切宽与切深
 *          恒定 ⇒ 载荷均匀；但刀心轨迹不再严格落在等距面上，偏置量随曲率
 *          变化 ⇒ 侧壁残留厚度不均匀。
 *      在非零倾角下二者**不等价、也不能同时满足**——这正是必须让用户显式二
 *      选一而不是给一个"折中参数"的原因：折中值在两种工况下都不是最优，
 *      却让"我选了什么"变得不可验证。
 *
 *      **叶片/整体叶盘要求恒定刀轴角**（07 篇 §10.2、§11.1）：叶身厚度沿展
 *      向均匀是硬要求，切宽随曲率波动会直接变成叶身厚度波动。因此本族默认
 *      `XN_SWARF_MODE_AXIS`；整体叶盘的五轴形态（刀轴策略）由五轴族承担，
 *      本族只负责"沿型面扫掠"的算法，二者在阶段②汇合。
 *
 *      **残留厚度是本族的第二个硬约束**（07 篇 §10.2）：叶片根部圆角处型面
 *      曲率突变、刀具半径与曲面半径接近，**相邻刀轨之间的残留**会骤然超限，
 *      必须在该处把刀轨排布步距收到 Δ(h) 公式的极限值。故本族以 `resThk`
 *      作为该上限并据此反推步距。
 *      **注意**：`resThk` 与流线族的 `scallop` **物理量同源**（相邻刀轨之间
 *      的残留），但**方向不同**（本族沿刀轨排布方向、流线沿横向刀距），故
 *      各自独立定义；若日后由通用层统一承载，必须保留两个独立语义，不得合
 *      并成一个字段。
 *
 *      **跨族量一律不重复定义**（本族不定义的项及其宿主）：
 *      留量 → `XnOperation.stockAllow`（L5，侧壁留量即此，本族不另设
 *      `wallAllow`——两个真值源会让"侧壁该留多少"取决于读哪个字段）；
 *      离散公差 → `XnGeomSet.tolEff`（L4）；刀具半径与角半径 → `XnTool.dia` /
 *      `XnTool.cornerR`（L2）；面语义分组 → `XnFaceGroup`（L4）。
 *      **刀轴倾角属本族**：它相对**曲面法向**、在进给方向平面内度量，与五轴
 *      族相对切向的倾角不是同一取值空间，不可合并。
 *
 *      **族归属的说明**（与 07 篇 §2 的表存在差异，特此登记）：07 篇把
 *      `fin_swarf` 列在**精加工族**，而本族按负责人裁定归入**轮廓/型腔侧铣
 *      族**——侧铣的产物是"沿型面的扫掠包络"，与等距轮廓族同属型腔侧壁加工，
 *      且刀心偏置与侧壁留量的耦合方式一致。差异待 07 篇同步（见报告的待裁项
 *      清单）。`XN_FAM_CONTOUR` 是 `Strategy.h` 已冻结的族值，本族不新增族。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：目标型面无有效区域——无材料
 *         可去，**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：型面半径小于刀具有效半径
 *         （刀具进不去型腔），或刀轴总倾角超出刀具刚性允许范围，或让刀间隙
 *         不足致刀身与型面干涉——**不产出刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的侧壁残留厚度严于刀具
 *         几何能力——**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判刀身
 *         或刀后跟切入保留面——**刀路仍然产出并写入出参**。
 *      **等距面在叶片根部圆角处自交返回 `XN_MATH_SELF_INTERSECT`**（数学段），
 *      不得用近似裁剪静默清理——那会产生非流形环，后续逐层遍历将不确定，
 *      违反 P6（07 篇 §8）。
 *------------------------------------------------------------------------------
 *  依赖:   tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnSwarfMode、XnSwarfSweep、XnSwarfOpts、XnSwarf_DefaultOpts、
 *           XnSwarf_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnSwarfOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_ARC`、
 *          `XN_MOVE_ARC_MORPH`（07 篇 §2 硬约束）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W58：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 B）
 *============================================================================*/
#ifndef XN_STRATEGY_SWARF_H
#define XN_STRATEGY_SWARF_H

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
#define XN_STRAT_KEY_SWARF "fin_swarf"

/// 本族的策略族归属（轮廓/型腔侧铣族）[STABLE]
#define XN_STRAT_FAMILY_SWARF XN_FAM_CONTOUR

/// 侧铣的偏置模式（恒定偏置与恒定刀轴角互斥）[EVOLVING]
typedef enum XnSwarfMode {
    XN_SWARF_MODE_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_SWARF_MODE_OFFSET = 1,  ///< 恒定法向偏置：偏置量恒定，刀轴角随曲率变化
    XN_SWARF_MODE_AXIS   = 2   ///< 恒定刀轴角：切宽恒定，偏置量随曲率变化
} XnSwarfMode;

/// 刀轨阵列在型面上的排布方向[EVOLVING]
typedef enum XnSwarfSweep {
    XN_SWARF_SWEEP_NONE  = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_SWARF_SWEEP_SPAN  = 1,  ///< 沿展向排布（叶片：刀轨横跨弦向）
    XN_SWARF_SWEEP_CHORD = 2,  ///< 沿弦向排布（叶盆与型腔：刀轨横跨展向）
    XN_SWARF_SWEEP_ISO   = 3   ///< 沿等距线排布（等半径壁面：刀轨与边界恒距）
} XnSwarfSweep;

/**
 * 侧铣加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点，插入字段会让已存档的
 *        工艺文件整体错位（07 篇 §14.1）。
 *  @note **本族不承载留量、离散公差与刀具几何**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *  @note **偏置模式与刀轴角互斥**：`XN_SWARF_MODE_OFFSET` 用 `offset` 定偏
 *        置量，`XN_SWARF_MODE_AXIS` 用 `leadAngle` - `trailAngle` 定实际倾角。
 *        实现须按模式取用对应项，**被忽略的那一项不得参与任何计算**。
 *  @note **刀轴总倾角 = `leadAngle` - `trailAngle`**：两者均以度计、均相对
 *        接触点处的曲面法向，前角朝进给反方向为正、后角朝进给方向为正。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：`leadAngle` /
 *        `trailAngle` / `offset` / `resThk` 任一为 NaN / ±Inf ⇒ 消费方
 *        （`XnStrategy_Run` 与本族族入口）返回 `XN_BAD_PARAM`，**失败时出参
 *        逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有
 *        `> tol` 类判据 ⇒ **判据静默失效**（如残留厚度判据失效能产出超差侧壁）。
 *        **不夹值、不换缺省**。
 */
typedef struct XnSwarfOpts {
    int32_t      structSize; ///< 必须为 `sizeof(XnSwarfOpts)`；版本化打头
    int32_t      pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double       leadAngle;  ///< 刀轴前角 λ（deg；相对曲面法向，朝进给反方向为正）
    double       trailAngle; ///< 刀轴后角 τ（deg；相对曲面法向，朝进给方向为正）
    double       offset;     ///< 法向偏置量（mm；OFFSET 模式；<= 0 = 由刀具角半径导出）
    double       resThk;     ///< 允许的侧壁残留厚度（mm；据此反推刀轨排布步距）
    XnSwarfMode  mode;       ///< 偏置模式
    XnSwarfSweep sweep;      ///< 刀轨阵列的排布方向
} XnSwarfOpts;

/**
 * @brief 写入侧铣加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note 默认偏置模式取**恒定刀轴角**（`XN_SWARF_MODE_AXIS`）——叶片与整体
 *       叶盘要求切宽恒定，默认前角取 15°（07 篇 §11.1 的工程默认），排布方向
 *       取等距线。**这些是工程默认值**，不是算法正确性的依据。
 */
void XnSwarf_DefaultOpts(XnSwarfOpts* opts);

/**
 * @brief 查询侧铣加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnSwarfOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带 `sw_` 前缀**：参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnSwarf_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_SWARF_H */
