/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Trochoid.h
 *  模块:   strategy（L6 刀路策略） / trochoid（摆线与高速加工策略族）
 *  职责:   摆线加工的族契约：摆动半径、径向切深、切削弧角窗口与单齿进给
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **摆线的全部物理收益是"径向切深由摆动几何导出"**（07 篇 §7.1）。刀具中心
 *      以半径 `rc` 做圆周摆动、相邻摆动路径的径向间距为 ae，则切削弧角与摆动
 *      自动提供的下凹深度为：
 *          θ = 2·arctan( ae / (2·rc) )          （切削弧角，全角）
 *          ap_rad = 2·rc·(1 - cos(θ/2)) ≈ ae² / (4·rc)   （小角近似）
 *      用户给的是**宽度**（经 `rc` 与 `apRad` 定），切深被动得到且天然平滑——
 *      这正是 HSM 追求的"恒定径向切深"（07 篇 §13）。故本族**不提供独立的
 *      切深与步距输入**：步距由 `rc` 与 `apRad` 反解，重复给出会造出第二个真值源。
 *
 *      **最小切削弧的判据取"可推导的弧角"而非"弧长经验公式"**（07 篇 §13 的
 *      待核对项）。3D 动态铣削文献另有一种以"最小切削弧长"表述的经验公式，其
 *      适用前提（弧长的确切定义、R 是刀尖半径还是刀球半径）各文献口径不一，
 *      直接引用有编造风险，**本族不把它作为硬约束、也不提供对应参数**。
 *      弧角判据的优越性在于它是**无量纲的**：弧长阈值随 `rc` 变化而语义漂移
 *      （同一弧长在不同 `rc` 下对应完全不同的啮合状态），弧角则与 `rc` 无关，
 *      恒等于"刀具在材料中啮合了多大比例的圆周"。
 *
 *      **刀轴夹角会改变有效径向切深**：上式的 ap_rad 成立于**刀轴垂直于行进
 *      方向**的情形。刀轴相对路径法向倾斜 φ 时，有效径向切深为
 *      `ap_rad·cos φ`，切宽另按 `sin φ` 变化——故 `axisTiltDeg` 是本族参数，
 *      且约束校验必须在倾斜后进行，否则倾斜会把切深悄悄放大。
 *
 *      **跨族量一律不重复定义**（本族不定义的项及其宿主）：
 *      留量 → `XnOperation.stockAllow`（L5）；离散公差 → `XnGeomSet.tolEff`
 *      （L4）；刀具半径、角半径与额定切深 → `XnTool.dia` / `XnTool.cornerR` /
 *      `XnTool.maxAp`（L2）；面语义分组 → `XnFaceGroup`（L4）。
 *      07 篇 §2 列出的本族参数 `rc` / `stepOver` / `fz` 中，**`stepOver` 归
 *      本族但改由几何导出**（见上）；`rc` 与 `fz` 属本族：`rc` 是摆线填充
 *      方式的**定义量**（离开摆动没有意义），`fz` 则因约束④（单齿未切刃间距
 *      不得超过摆线提供的切深）而与本族几何量**绑定**，故不复用通用进给。
 *
 *      **与 HSM 族的关系**（07 篇 §13）：`rough_hsm` 与 `rough_trochoid` 在
 *      多数场景可合并——HSM 求的"恒定径向切深 + 高进给"，摆线是它的几何解。
 *      二者共用同一实现内核，仅参数缺省不同；本头提供的是摆线一侧的契约。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：摆线路径在给定区域上无有效
 *         走向——无材料可去，**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：目标径向切深超过刀具额定切深
 *         的允许比例，或单齿进给超过摆线提供的切深，或摆动半径超出刀具悬伸
 *         与夹持的允许范围——**不产出刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的切削弧角窗口在当前
 *         `rc` 与刀具能力下**无解**（按固定优先级调整 `rc` 与 `apRad` 后仍
 *         越界），**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判摆动
 *         段扫掠体与已加工面干涉——**刀路仍然产出并写入出参**。
 *      **摆动幅度非法（`rc <= 0`）返回 `XN_MATH_SELF_INTERSECT`**（数学段，
 *      其码面注记明确覆盖"摆线幅度非法"），而不是伪装成策略段失败。
 *------------------------------------------------------------------------------
 *  依赖:   tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnTrochoidOpts、XnTrochoid_DefaultOpts、XnTrochoid_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnTrochoidOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_TROCHOID`
 *          （07 篇 §2 硬约束）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 B）
 *      2026-10-20  rev2  `XnTrochoidOpts` **末尾追加** `stepDown`（z 向层高）。
 *                      负责人裁定 D-37：07 篇 §2 把 `stepDown` 列为摆线/HSM
 *                      两族的典型参数，但两族共用同一选项结构体后无字段承载；
 *                      三个候选（追加到共享 opts 末尾 / 由共享内核派生 /
 *                      改判为通用层量）中取**追加到末尾**——只有末尾追加
 *                      不动既有字段的 `offset`。本族与 HSM 族的
 *                      `XnStrategyDesc.version` 随之递增（布局变更必须递增）。
 *      2026-10-20  rev3  W58：补**非有限浮点入参的拒绝契约**与"`rc` 非有限 vs
 *                      摆幅非法"的分流说明（纯注释，零 ABI；D-94 第三类浮点入参）。
 *      2026-10-20  rev4  W68：补 @note 登记与 L1 的"同名不同义"**已由 W64
 *                      （D-109）解除**（L1 侧改名 `XnEntryTrochoidOpts`，布局零
 *                      变化），并说明本族公式**直接调用 L1 的 `XnEntry_Trochoid*`
 *                      入口**。**纯注释，零 ABI**（字段、类型、签名一字未动）。
 *============================================================================*/
#ifndef XN_STRATEGY_TROCHOID_H
#define XN_STRATEGY_TROCHOID_H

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
#define XN_STRAT_KEY_TROCHOID "rough_trochoid"

/// 本族的策略族归属（粗加工族）[STABLE]
#define XN_STRAT_FAMILY_TROCHOID XN_FAM_ROUGH

/**
 * 摆线加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点，插入字段会让已存档的
 *        工艺文件整体错位（07 篇 §14.1）。
 *  @note **本族不承载留量、离散公差与刀具几何**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *  @note **本族不提供步距与切深的独立输入**：二者由 `rc` 与 `apRad` 按
 *        07 篇 §7.1 的几何关系导出；给出第二组自相矛盾的输入会造出两个真值源。
 *  @note **`rc` 与 `fz` 属本族**：`rc` 是摆动填充的定义量；`fz` 因约束④
 *        （单齿未切刃间距不得超过摆线提供的切深）而与本族几何量绑定。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 8 个
 *        double（`rc` / `apRad` / `apRatio` / `arcMinDeg` / `arcMaxDeg` /
 *        `axisTiltDeg` / `fz` / `stepDown`）任一为 NaN / ±Inf ⇒ 消费方
 *        （`XnStrategy_Run` 与本族族入口）返回 `XN_BAD_PARAM`，**失败时出参
 *        逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有
 *        `> tol` 类判据 ⇒ **判据静默失效**（如弧角窗口判据失效能产出过载摆线）。
 *        **不夹值、不换缺省**。
 *        ⚠️ **与"摆幅非法"严格分开**：`rc` **有限**但 `<= 0` 仍按本头明文报
 *        `XN_MATH_SELF_INTERSECT`（那是工艺/几何问题）；**非有限**才报
 *        `XN_BAD_PARAM`（入参不是数）。两者混用会让调用方把垃圾输入误读成
 *        "这把刀摆不动"。
 *  @note **与 L1 的"同名不同义"历史（已解除）**：本类型曾与 L1
 *        `XN/Math/Entry.h` 的摆线选项**同名（struct 标签与 typedef 均同名）但
 *        布局不同**（L1 那个 5 个 double，本类型 8 个）⇒ 同一程序内同时存在即
 *        违反 **ODR**（W64 实测：Release+LTO 报 2 条 `-Wodr`）。
 *        **W64（D-109）已把 L1 侧改名 `XnEntryTrochoidOpts`**（**布局零变化**：
 *        字段、偏移、`sizeof` 一字未动）⇒ 冲突解除；**本类型保持原名与布局
 *        不变**（它被 `XnHsmOpts` 类型别名、两个族实现与参数描述表广泛引用）。
 *        本族的摆线公式（步距反解 / 弧角 / 正向复算）**直接调用 L1 的
 *        `XnEntry_TrochoidStepFromApRad` / `XnEntry_TrochoidEngage` 入口**
 *        ⇒ §7.1/§7.2 的公式在库内**只有一份**（单一真值源）。
 */
typedef struct XnTrochoidOpts {
    int32_t structSize;  ///< 必须为 `sizeof(XnTrochoidOpts)`；版本化打头
    int32_t pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  rc;          ///< 摆动半径 Rc（mm；刀具中心的圆周摆动半径；摆幅 = 2·Rc）
    double  apRad;       ///< 目标径向切深（mm；步距由 Rc 与本值反解）
    double  apRatio;     ///< 径向切深占刀具额定切深的上限比例（0..1）
    double  arcMinDeg;   ///< 切削弧角下限 θ_min（deg；啮合不足的告警线）
    double  arcMaxDeg;   ///< 切削弧角上限 θ_max（deg；单齿负荷过载的告警线）
    double  axisTiltDeg; ///< 刀轴相对路径法向的倾角（deg；有效径向切深按 cos 折减）
    double  fz;          ///< 单齿进给（mm/z；不得超过摆线提供的径向切深）
    double  stepDown;    ///< z 向层高（mm；0 = 按刀径自动派生）
                           ///< **2026-10-20 rev2 追加**（负责人裁定 D-37）：07 篇 §2
                           ///< 把 `stepDown` 列为摆线/HSM 两族的典型参数，但两族共用
                           ///< 同一选项结构体后**无字段可承载**。按"只追加不重排"的
                           ///< 版本化规则补在末尾——**追加在末尾是唯一安全位**：
                           ///< 插在中间会使既有字段的 `offset` 全部平移，参数描述表
                           ///< 与已存档的工艺文件同时失效。
                           ///< 语义为 **z 向**层高（与 `ZLevel.h` 的 `stepDown` 同向），
                           ///< 0 = 按刀径自动派生：摆线取 0.25·D（同 ZLevel 口径），
                           ///< HSM 取 0.03·D（07 篇 §13 的 0.02–0.05 D 中值）。
} XnTrochoidOpts;

/**
 * @brief 写入摆线加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note 默认弧角窗口取 07 篇 §7.2 表中"一般钢"档（40°–90°）、切深比例取
 *       0.5、单齿进给取 0.02 mm/z、摆动半径取 0.6 mm。**这些是工程默认值**，
 *       不是算法正确性的依据：硬材料档（50°–100°）须由工艺按材料改写，
 *       外部调研报告（`refs/01`）生成后须回来交叉核对（07 篇 §18）。
 */
void XnTrochoid_DefaultOpts(XnTrochoidOpts* opts);

/**
 * @brief 查询摆线加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnTrochoidOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带 `tc_` 前缀**：参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnTrochoid_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_TROCHOID_H */
