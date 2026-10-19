/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ZLevel.h
 *  模块:   strategy（L6 刀路策略） / zlevel（等高铣策略族）
 *  职责:   等高铣的族契约：层高、层内填充方式、层间连接方式与抬刀参考面
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **层高是本族的语义主干，不是"通用层"的一个字段**。等高铣的定义就是
 *      "由 zTop 按 dz 递推的层序列 Z_k = zTop - k·dz"（07 篇 §4.2 Step 1）：
 *      层数、层间连接、陡面分流的判据全部以 dz 为自变量。dz 一旦移出本族，
 *      算法骨架便无处安放。
 *      同理，层内步距在本族是"XY 平面内、且与刀半径耦合"的量——刀心区域 =
 *      截面 ⊕ (se - R_tool)（07 篇 §4.2 Step 3）。它与轮廓族的"沿壁法向偏置"、
 *      平行族的"投影平面内带间距"**同名不同义**；放进通用层就会出现
 *      "一个字段三种含义"的静默错用，而且错用不会编译失败、只会在工件上
 *      表现为切深超限或过切。
 *
 *      **跨族量一律不重复定义**（本族不定义的项及其宿主）：
 *      留量 → `XnOperation.stockAllow`（L5）；离散公差 → `XnGeomSet.tolEff`
 *      （L4，叠加 L1 的弦高自适应，ADR-8）；刀具半径与圆角 → `XnTool.dia` /
 *      `XnTool.cornerR`（L2）；面语义分组 → `XnFaceGroup`（L4）。
 *      但**安全平面/抬刀高度**与**自检开关**在已冻结头里**没有宿主**——
 *      这是一处已登记的契约缺口（07 篇 §17 待新增契约 D-11 / D-12）。
 *      本族因此**只定义"抬刀参考面取哪一面组"，不定义"抬多高"**：
 *      高度属通用层，参考面属本族。
 *
 *      **抬刀参考面必须显式，且不能默认取加工区包围盒顶面**。型腔的顶面
 *      低于毛坯顶面，若以包围盒顶面为抬刀参考，抬刀高度会**够不到腔口**，
 *      换刀与快移将穿过工件。以 `XN_FACEGRP_TOP`（工件顶面）为参考才是
 *      工业界通行的"抬到工件顶面之上"；毛坯顶面（最保守）与加工区包围盒
 *      顶面（最经济）作为另两种显式选项并存，由工艺按现场选。
 *
 *      **陡面不得静默继续**（07 篇 §4.5）：面法向与刀轴夹角超过
 *      `steepAngle` 时，水平步距 Δ_xy = Δ_tool / cos θ 发散，单层内横扫会
 *      一次切掉整层高度（切深失控）。本族的处置是**一级分流**——把陡面移出
 *      等高面集，交给区域清除族（见 `Pocket.h`）；未分流而硬切是契约违规，
 *      不是"效果差一点"。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：层高序列为空（区域顶面
 *         不高于底面）或区域体积≈0——无材料可去，**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：区域内最小内圆角半径小于
 *         刀具有效半径（或夹具阻挡），刀具进不去——应换更小的刀，或把该
 *         角区交清根族，**不产出刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的离散弦高公差严于
 *         几何能力，**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判
 *         过切（陡面未分流、层高超出刀具额定切深、斜坡角过大致侧滑）——
 *         **刀路仍然产出并写入出参**，调用方按 `XnStatus_Severity` 弹警告
 *         并高亮命中的 Move。
 *      ①②③ 属"操作失败"：残料与刀路回滚到操作前状态，出参不写；
 *      ④ 属"成功执行并报告告警"：残料按**预测**更新（`predicted = 1`），
 *      未仿真的残料不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      **离散**：本族不自算公差，一律继承 `XnGeomSet.tolEff` 与 L1 的
 *      弦高自适应结果（ADR-8）。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnZLevelFill、XnZLevelLink、XnZLevelRef、XnZLevelOpts、
 *           XnZLevel_DefaultOpts、XnZLevel_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnZLevelOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_LEAD_IN`、
 *          `XN_MOVE_LEAD_OUT`、`XN_MOVE_HELIX`（07 篇 §2 硬约束）；
 *          层序列由整数运算递推（层数不随浮点累积漂移，见 07 篇 §4.2）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W58：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 A）
 *============================================================================*/
#ifndef XN_STRATEGY_ZLEVEL_H
#define XN_STRATEGY_ZLEVEL_H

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
#define XN_STRAT_KEY_ZLEVEL "rough_zlevel"

/// 本族的策略族归属（粗加工族）[STABLE]
#define XN_STRAT_FAMILY_ZLEVEL XN_FAM_ROUGH

/// 层内填充方式（层内刀轨的排布算法）[EVOLVING]
typedef enum XnZLevelFill {
    XN_ZLEVEL_FILL_NONE     = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_ZLEVEL_FILL_ZIGZAG   = 1,  ///< 之字形：平行带内往复，端点换向
    XN_ZLEVEL_FILL_SPIRAL   = 2,  ///< 层内向心螺旋（圆形腔效率最高）
    XN_ZLEVEL_FILL_PARALLEL = 3   ///< 单向平行带：层内不换向（见说明段"与平行族的区别"）
} XnZLevelFill;

/// 层间连接方式（层与层之间如何下刀）[EVOLVING]
typedef enum XnZLevelLink {
    XN_ZLEVEL_LINK_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_ZLEVEL_LINK_RAMP   = 1,  ///< 斜坡：斜线进给，倾角取 `rampAngle`
    XN_ZLEVEL_LINK_HELIX  = 2,  ///< 螺旋：圆弧与 Z 同步推进（`XN_MOVE_HELIX`）
    XN_ZLEVEL_LINK_PLUNGE = 3   ///< 直插：仅平底刀且带中心刃时允许
} XnZLevelLink;

/// 抬刀/快移的参考面（决定"抬到多高"所依据的面）[EVOLVING]
typedef enum XnZLevelRef {
    XN_ZLEVEL_REF_NONE   = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_ZLEVEL_REF_TOP    = 1,  ///< 工件顶面（`XN_FACEGRP_TOP`）之上——推荐
    XN_ZLEVEL_REF_REGION = 2,  ///< 加工区包围盒顶面之上——最经济，须确认不碰工件
    XN_ZLEVEL_REF_STOCK  = 3   ///< 毛坯顶面之上——最保守（毛坯信息见 `XnStock`）
} XnZLevelRef;

/**
 * 等高铣选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点，插入字段会让已存档的
 *        工艺文件整体错位（07 篇 §14.1）。
 *  @note **0 是被定义过的合法值，不是"未填"哨兵**：`stepDown` / `stepOver`
 *        取 0 的含义是"按 `XnTool` 直径自动派生"（层高 0.25·D、步距 0.6·D，
 *        07 篇 §4.4）。默认值与刀径耦合，故不写成与刀具无关的魔数。
 *        这与"静默把 0 当成别的值"是两件事——此处 0 有明确语义。
 *  @note **本族不承载留量、离散公差、刀具半径与安全平面高度**：它们分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 与（尚缺的）
 *        通用层承担，重复定义会让同一工艺量出现两个真值源。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 6 个
 *        double（`stepDown` / `stepOver` / `cutAngle` / `rampAngle` /
 *        `helixDiaFactor` / `steepAngle`）任一为 NaN / ±Inf ⇒ 消费方
 *        （`XnStrategy_Run` 与本族族入口）返回 `XN_BAD_PARAM`，**失败时出参
 *        逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有
 *        `> tol` 类判据 ⇒ **判据静默失效**（如层高/步距判据失效能产出自交刀路；
 *        陡面阈值失效则陡面不分流 ⇒ 切深失控）。**不夹值、不换缺省**。
 */
typedef struct XnZLevelOpts {
    int32_t      structSize;     ///< 必须为 `sizeof(XnZLevelOpts)`；版本化打头
    int32_t      pad0;           ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double       stepDown;       ///< 层高 dz（mm；0 = 按刀径自动派生 0.25·D）
    double       stepOver;       ///< 层内步距 se（mm；0 = 按刀径自动派生 0.6·D）
    double       cutAngle;       ///< 扫描方向角（deg；绕 +Z，自 +X 起算）
    double       rampAngle;      ///< 斜坡角（deg；仅 RAMP 连接方式有效）
    double       helixDiaFactor; ///< 螺旋下刀直径系数（× 刀径 D；1.2..3.0）
    double       steepAngle;     ///< 陡面分流阈值（deg；面法向与刀轴夹角）
    XnZLevelFill fillMode;       ///< 层内填充方式
    XnZLevelLink linkMode;       ///< 层间连接方式
    XnZLevelRef  refFace;        ///< 抬刀/快移参考面
} XnZLevelOpts;

/**
 * @brief 写入等高铣的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证——这与
 *       `XnPrep_AskDefaults` 返回 `XnStatus` 的取舍不同：后者是跨层的
 *       默认值来源，需要失败通道；本族的默认值是**编译期常量**。
 * @note **写入的默认值必须与 `XnZLevel_AskParams` 参数表的 `defVal` 逐项
 *       一致**：参数面板显示的默认值与实际生成行为不符，是最难排查的一类缺陷。
 * @note 默认填充方式取之字形、层间连接取螺旋、抬刀参考面取工件顶面。
 */
void XnZLevel_DefaultOpts(XnZLevelOpts* opts);

/**
 * @brief 查询等高铣的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnZLevelOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带族前缀**（本族为 `zl_`）：族前缀在全部策略族间唯一，
 *       同一族前缀在全组只对应一个策略族。参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽
 *       （跨族的"步距"在等高与轮廓两族含义不同，见说明段）。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnZLevel_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_ZLEVEL_H */
