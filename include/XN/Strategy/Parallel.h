/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Parallel.h
 *  模块:   strategy（L6 刀路策略） / parallel（平行加工策略族）
 *  职责:   平行加工的族契约：投影平面、单双向刀路与切削方向相对残料的关系
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **"平行"必须显式给出投影平面的法向，因为平行只在"某��个平面内"成立**。
 *      隐含取 XY 平面的做法在斜面加工里会静默产出**方向错误**的刀路：
 *      带的走向贴着零件的等高线走而不是贴着投影平面的等距线走，切宽随之
 *      沿面变化，工件上留下一条宽窄不匀的刀痕——而这一切不产生任何错误码。
 *      故本族强制给出两个向量：平面法向 `planeNormal`（投影平面的姿态）与
 *      平面内参考方向 `planeRef`（`cutAngle` 的角度零点载体）。二者必须正交，
 *      非法即 `XN_BAD_PARAM`。给参考方向而不是只给法向，是为了让角度零点
 *      **没有退化情形**：若改用"全局 +X 在平面内的投影"作零点，+X 与法向
 *      近乎平行时零点会跳变，同一批零件的刀路方向会随姿态微调而翻转。
 *
 *      **切削方向必须相对"残料"判定，而不是相对零件外形**。平行粗加工里
 *      残料是**加工过程中不断变化**的量：先前刀路切掉的部分使残料边界
 *      与零件外形不再重合。若按外形定向，刀具会在某一段"切离"残料——即
 *      朝着残料的反方向推进，在残料边缘留下一圈立壁（后续清根要为此付出
 *      额外工时，且立壁根部往往是不可达的角区）。本族用 `dirMode` 表达
 *      三种取向：自动按残料梯度定向（推荐）、强制顺铣、强制逆铣。
 *      **自动定向不是"随便挑一个"**，它取残料梯度的主方向，故依赖残料模型
 *      处于可用状态；残料不可用时必须显式降级为顺铣或逆铣，不得静默取常量。
 *
 *      **单向与双向的取舍是工时与安全性的取舍，不是精度取舍**：双向（往复）
 *      没有空行程，但换向处在残料不均时会出现"切深突变"；单向每刀必须抬刀
 *      退回空程（工时近乎翻倍），换来的是每刀的切深一致、换向处无冲击。
 *      残料分布均匀时用双向，残料杂乱或薄壁时用单向。
 *
 *      **族归属的说明**（与 07 篇 §2 的表存在差异，特此登记）：07 篇把
 *      `fin_parallel` 列在精加工族，而本族按负责人裁定归入**粗加工族**——
 *      因为本族的刀路是"带状覆盖"而非"贴面等距"，其步距与层高参数面向
 *      去料而非表面质量。差异待 07 篇同步（见报告的待裁项清单）。
 *
 *      **本族类型名带 `Strat` 中缀是刻意的，不是笔误**：L0 的
 *      `Core/Thread.h` 已冻结 `XnParallelOpts`（并行**域**的执行参数，
 *      与本族毫无关系）。同名会让同时 include 两个头的翻译单元**重定义
 *      编译失败**——实测 gcc 报 "redefinition of struct XnParallelOpts"，
 *      且两个毫不相干的概念共用一个名字，会让读码的人把"并行度"当成
 *      "平行刀路参数"。已发布的公共头符号是契约、不改名（20 篇 §3 冻结
 *      纪律），故**新符号让位**：类型名 `XnParallelStratOpts`，函数名同族
 *      前缀 `XnParallelStrat_`。其余四族无此冲突，保持 `Xn<族名>Opts`。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：投影平面与目标面组的
 *         可投影交集为空，或步距大于区域宽度以致一条有效带都排不下——
 *         **不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：目标面组的局部曲率半径
 *         小于刀具有效半径（刀尖过不去），或腔内障碍物阻断带的通路——
 *         **不产出刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的离散弦高公差严于
 *         几何能力，**不产出刀路**。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判
 *         过切（带方向与残料梯度相反而"切离"残料、投影法向与实际面法向
 *         夹角过大导致切深超限）——**刀路仍然产出并写入出参**。
 *      ①②③ 属"操作失败"：残料与刀路回滚到操作前状态，出参不写；
 *      ④ 属"成功执行并报告告警"：残料按**预测**更新（`predicted = 1`），
 *      未仿真的残料不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      **离散**：本族不自算公差，一律继承 `XnGeomSet.tolEff` 与 L1 的
 *      弦高自适应结果（ADR-8）。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnParallelDir、XnParallelFace、XnParallelStratOpts、
 *           XnParallelStrat_DefaultOpts、XnParallelStrat_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnParallelStratOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_LEAD_IN`、
 *          `XN_MOVE_LEAD_OUT`（07 篇 §2 硬约束）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W60：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 A）
 *============================================================================*/
#ifndef XN_STRATEGY_PARALLEL_H
#define XN_STRATEGY_PARALLEL_H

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
#define XN_STRAT_KEY_PARALLEL "rough_parallel"

/// 本族的策略族归属（粗加工族）[STABLE]
#define XN_STRAT_FAMILY_PARALLEL XN_FAM_ROUGH

/// 切削方向相对残料的取向 [EVOLVING]
typedef enum XnParallelDir {
    XN_PARALLEL_DIR_NONE         = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_PARALLEL_DIR_AUTO         = 1,  ///< 自动：按残料梯度主方向定向（推荐）
    XN_PARALLEL_DIR_CLIMB        = 2,  ///< 顺铣：始终朝残料侧推进（不依赖残料模型）
    XN_PARALLEL_DIR_CONVENTIONAL = 3   ///< 逆铣：背离残料侧推进（工件表面质量优先）
} XnParallelDir;

/// 目标面组（决定在哪些面上铺带）[EVOLVING]
typedef enum XnParallelFace {
    XN_PARALLEL_FACE_NONE = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_PARALLEL_FACE_AUTO = 1,  ///< 自动：按区域语义与面法向夹角择面
    XN_PARALLEL_FACE_MACH = 2,  ///< 自由曲面组（`XN_FACEGRP_MACH`）
    XN_PARALLEL_FACE_WALL = 3   ///< 侧壁组（`XN_FACEGRP_WALL`）
} XnParallelFace;

/**
 * 平行加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数/向量在前、枚举在后"排布**，且新增字段只能追加到
 *        末尾：参数描述表的 `offset` 是存档与模板的绑定点（07 篇 §14.1）。
 *  @note **步距与层高在本族是"投影平面内"与"沿投影法向"两个方向的量**：
 *        `stepOver` 是带间距（在投影平面内量取），`stepDown` 是沿
 *        `planeNormal` 的推进量。它们与等高族（XY 平面内的步距、Z 向层高）
 *        **同名不同义**，故各自族内定义。
 *  @note **本族不承载留量、离散公差与刀具半径**：分别由
 *        `XnOperation.stockAllow`、`XnGeomSet.tolEff`、`XnTool` 承担。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 3 个
 *        double（`cutAngle` / `stepOver` / `stepDown`）、两个向量
 *        （`planeNormal` / `planeRef`）的分量，与通用参数 `XnStratCommon` 的
 *        3 个 double（`chordTol` / `stepover` / `safeZ`）任一为 NaN / ±Inf ⇒
 *        消费方（`XnStrategy_Run` 与**本族族入口**）返回 `XN_BAD_PARAM`，
 *        **失败时出参逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒
 *        穿过所有 `> tol` 类判据 ⇒ **判据静默失效**（带间距/层高判据失效 ⇒
 *        产出自交刀路；离散步长判据失效 ⇒ 刀轨点分布不受控；`safeZ` 非有限 ⇒
 *        抬刀判据失效 ⇒ 抬不过腔口 ⇒ 快移穿工件）。**不夹值、不换缺省**。
 *        `safeZ` 的**负值合法**（负值 = 取毛坯顶面）⇒ 只拒**非有限**，不拒负值。
 */
typedef struct XnParallelStratOpts {
    int32_t      structSize;    ///< 必须为 `sizeof(XnParallelStratOpts)`；版本化打头
    int32_t      pad0;          ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnVec3       planeNormal;   ///< 投影平面法向（单位向量；与 `planeRef` 正交）
    XnVec3       planeRef;      ///< 平面内参考方向（单位向量；`cutAngle` 的零点）
    double       cutAngle;      ///< 带方向角（deg；绕 `planeNormal`，自 `planeRef`）
    double       stepOver;      ///< 带间距（mm；投影平面内；0 = 按刀径派生 0.6·D）
    double       stepDown;      ///< 层高（mm；沿 `planeNormal`；0 = 按刀径派生 0.25·D）
    int32_t      bidirectional; ///< 非 0 = 双向往复（无空行程）；0 = 单向（每刀退回）
    XnParallelDir  dirMode;      ///< 切削方向相对残料的取向
    XnParallelFace faceSet;      ///< 目标面组
} XnParallelStratOpts;

/**
 * @brief 写入平行加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note **写入的默认值必须与 `XnParallelStrat_AskParams` 参数表的 `defVal` 逐项
 *       一致**：参数面板显示的默认值与实际生成行为不符，是最难排查的一类缺陷。
 * @note 默认投影平面为 XY（法向 +Z、参考 +X），带方向取 0°，双向往复，
 *       切削方向取自动（按残料梯度定向），目标面组取自动。
 */
void XnParallelStrat_DefaultOpts(XnParallelStratOpts* opts);

/**
 * @brief 查询平行加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnParallelStratOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带族前缀**（本族为 `pl_`）：族前缀在全部策略族间唯一，
 *       同一族前缀在全组只对应一个策略族。参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnParallelStrat_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_PARALLEL_H */
