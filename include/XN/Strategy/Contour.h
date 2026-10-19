/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Contour.h
 *  模块:   strategy（L6 刀路策略） / contour（轮廓与型腔侧铣策略族）
 *  职责:   轮廓加工的族契约：偏置方向、半径补偿归属、侧壁面组与尖角处置
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **几何偏置与控制器补偿互斥，二者不能都做**。这是本族最重要的一条
 *      契约：`comp` 取几何偏置时，策略在 L6 侧就把轮廓偏成刀心轨迹（偏置量
 *      恒等于刀具有效半径 R），产出 Move 的 `comp` 为 `XN_COMP_OFF`；
 *      `comp` 取控制器补偿时，策略**不得**做任何几何偏置，产出的是轮廓
 *      轨迹本身，Move 的 `comp` 为 `XN_COMP_LEFT` 或 `XN_COMP_RIGHT`。
 *      两者都做 ⇒ **双倍偏置**：刀心已经离壁面 R，控制器再按 R 偏一次，
 *      成品轮廓尺寸偏出一个直径——而且这不是错误码能拦住的，它是"合法地"
 *      切在错误的位置上，只能靠事后测量发现。
 *      为何默认走几何偏置：控制器补偿在圆弧段与切点突变处的行为不可预测，
 *      且五轴联动时多数控制器不支持与刀轴相关的 C41/C42（07 篇 §6.3）；
 *      几何侧偏置的结果可被仿真验证（见 `Sim.h` 的过切检出）。
 *
 *      **补偿侧必须与切削方向匹配，本族不代为判定**：顺铣配左补偿、
 *      逆铣配右补偿。填反的后果与"两者都做"同样是双倍偏置，只是方向相反。
 *      把它做成显式枚举而不是布尔量，就是为了让"填反"在参数面板上是
 *      可分辨的选项，而不是一个含义模糊的开关。
 *
 *      **内/外偏置决定"切掉哪一侧的材料"**：内偏置的刀心在轮廓内侧，
 *      去掉轮廓以内的材料（型腔侧壁）；外偏置的刀心在轮廓外侧，去掉
 *      轮廓以外的余料（外轮廓修边）。方向填反不会报错，只会让刀具去切
 *      零件的另一边——所以它是**必填项**而非可推断项。
 *
 *      **本族是三轴轮廓/型腔侧铣，层是等 Z 层**。三轴机床的深度方向唯一
 *      （Z），故多层侧铣只能沿 Z 下降；"层沿面法向等距推进"的随动侧铣
 *      属五轴族（`XN_FAM_SW`），二者不可混用同一套语义——07 篇 §8 的
 *      "层间用等距而非等 Z（贴壁加工必须）"说的是随动侧铣那一种。
 *
 *      **尖角处置是工艺决定，尖角圆弧的构造是 L7 的事**（08 篇）。本族只
 *      表达"凸角怎么处理"：过补偿（按刀尖圆角切掉，成品尖角变圆角）、
 *      留残料（交清根族）或按理论轮廓走（凸角留料、凹角过切）。尖角处
 *      的圆弧插入由 L7 承担，本族不重复构造。
 *
 *      **失败语义（四类码，性质分两档）**：
 *      ① `XN_STRAT_EMPTY_REGION`（**可失败**）：轮廓线在所选偏置方向上
 *         没有任何材料可去（轮廓内侧或外侧已是空的）——**不产出刀路**。
 *      ② `XN_STRAT_UNREACHABLE`（**可失败**）：轮廓局部曲率半径小于刀具
 *         有效半径（内凹处刀进不去），该段应交清根族——**不产出刀路**。
 *      ③ `XN_STRAT_TOL_NOT_MET`（**可失败**）：要求的离散弦高公差严于
 *         几何能力，**不产出刀路**；轮廓偏置自交另报
 *         `XN_MATH_SELF_INTERSECT`（L1 段，偏置只允许拒绝或保留中间结果，
 *         **不得**裁剪成非流形环——那会让逐层遍历顺序不确定，违反 P6）。
 *      ④ `XN_STRAT_GOUGE_PREDICT`（**MILD，带告警，可继续**）：自检预判
 *         过切（补偿侧与切削方向不匹配造成的双倍偏置、凸角过补偿切进
 *         成品面）——**刀路仍然产出并写入出参**。
 *      ①②③ 属"操作失败"：残料与刀路回滚到操作前状态，出参不写；
 *      ④ 属"成功执行并报告告警"：残料按**预测**更新（`predicted = 1`），
 *      未仿真的残料不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      **离散**：本族不自算公差，一律继承 `XnGeomSet.tolEff` 与 L1 的
 *      弦高自适应结果（ADR-8）。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/strategy（仅允许向下依赖）
 *  导出:   XnContourSide、XnContourComp、XnContourTarget、XnContourCorner、
 *           XnContourOpts、XnContour_DefaultOpts、XnContour_AskParams
 *  不变量: 选项结构体首字段为 `structSize` 且等于 `sizeof(XnContourOpts)`；
 *          参数描述表的每一项 `offset` 落在本结构体内且与字段一一对应；
 *          产出 Move 仅限 `XN_MOVE_RAPID`、`XN_MOVE_FEED`、`XN_MOVE_LEAD_IN`、
 *          `XN_MOVE_LEAD_OUT`（07 篇 §2 硬约束）；
 *          `comp` 取控制器补偿时，产出 Move 的 `comp` 不得为 `XN_COMP_OFF`
 *          且刀心轨迹**不得**已做几何偏置（互斥规则，见说明段）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W60：补**非有限浮点入参的拒绝契约**（纯注释，零 ABI；
 *                    D-94 第三类浮点入参）。
 *      2026-10-19  rev1  初版（阶段一：L6 策略契约冻结；策略组 A）
 *============================================================================*/
#ifndef XN_STRATEGY_CONTOUR_H
#define XN_STRATEGY_CONTOUR_H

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
#define XN_STRAT_KEY_CONTOUR "contour_wall"

/// 本族的策略族归属（轮廓/型腔侧铣族）[STABLE]
#define XN_STRAT_FAMILY_CONTOUR XN_FAM_CONTOUR

/// 轮廓偏置方向（刀心相对成品轮廓的走向）[EVOLVING]
typedef enum XnContourSide {
    XN_CONTOUR_SIDE_NONE = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_CONTOUR_SIDE_IN   = 1,  ///< 内偏置：刀心在轮廓内侧（型腔侧壁）
    XN_CONTOUR_SIDE_OUT  = 2   ///< 外偏置：刀心在轮廓外侧（外轮廓修边）
} XnContourSide;

/// 刀具半径补偿的归属（**与几何偏置互斥**）[EVOLVING]
typedef enum XnContourComp {
    XN_CONTOUR_COMP_NONE       = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_CONTOUR_COMP_GEOM       = 1,  ///< 几何侧偏置（L6 偏成刀心；Move 补偿关闭）
    XN_CONTOUR_COMP_CTRL_LEFT  = 2,  ///< 控制器左补偿（L6 不偏置；顺铣侧）
    XN_CONTOUR_COMP_CTRL_RIGHT = 3   ///< 控制器右补偿（L6 不偏置；逆铣侧）
} XnContourComp;

/// 轮廓来源面组（决定取哪条边界当轮廓线）[EVOLVING]
typedef enum XnContourTarget {
    XN_CONTOUR_TARGET_NONE = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_CONTOUR_TARGET_WALL = 1,  ///< 侧壁面组（`XN_FACEGRP_WALL`）：三轴侧铣
    XN_CONTOUR_TARGET_BASE = 2,  ///< 底面组（`XN_FACEGRP_BASE`）：型腔底轮廓
    XN_CONTOUR_TARGET_AUTO = 3   ///< 自动：按区域语义选壁优先、底面兜底
} XnContourTarget;

/// 凸角处置（尖角圆弧的**构造**归 L7，本族只表达处置意图）[EVOLVING]
typedef enum XnContourCorner {
    XN_CONTOUR_CORNER_NONE     = 0,  ///< 哨兵：未指定（非法值，实现须拒绝）
    XN_CONTOUR_CORNER_THEORY   = 1,  ///< 按理论轮廓走：凸角留料、凹角过切
    XN_CONTOUR_CORNER_OVERCUT  = 2,  ///< 过补偿：按刀尖圆角切掉，凸角变圆角
    XN_CONTOUR_CORNER_RESIDUAL = 3   ///< 留残料：凸角残料交清根族
} XnContourCorner;

/**
 * 轮廓加工选项（版本化）[EVOLVING]
 *
 *  @note **字段顺序按"实数在前、枚举在后"排布**，且新增字段只能追加到末尾：
 *        参数描述表的 `offset` 是存档与模板的绑定点（07 篇 §14.1）。
 *  @note **本族不定义"偏置量"**：几何偏置的偏置量恒等于刀具有效半径
 *        （`XnTool.dia` / `XnTool.cornerR` 与磨损量），由 L2 承载；
 *        允许用户覆盖偏置量会让"补偿 + 偏置"的互斥判定失去基准。
 *  @note **本族不承载留量、离散公差与层数**：留量由 `XnOperation.stockAllow`
 *        承载、离散公差由 `XnGeomSet.tolEff` 承载、层数由区域深度与层高
 *        相除得出（不作为独立参数，避免与层高不自洽）。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：本结构的 2 个
 *        double（`stepDown` / `leadLen`）与通用参数 `XnStratCommon` 的 3 个
 *        double（`chordTol` / `stepover` / `safeZ`）任一为 NaN / ±Inf ⇒ 消费方
 *        （`XnStrategy_Run` 与**本族族入口**）返回 `XN_BAD_PARAM`，**失败时出参
 *        逐字节未改写**。理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有
 *        `> tol` 类判据 ⇒ **判据静默失效**（层高/引刀判据失效能产出自交刀路；
 *        离散步长判据失效 ⇒ 刀轨点分布不受控；`safeZ` 非有限 ⇒ 抬刀判据失效
 *        ⇒ 抬不过腔口 ⇒ 快移穿工件）。**不夹值、不换缺省**。
 *        `safeZ` 的**负值合法**（负值 = 取毛坯顶面）⇒ 只拒**非有限**，不拒负值。
 */
typedef struct XnContourOpts {
    int32_t          structSize; ///< 必须为 `sizeof(XnContourOpts)`；版本化打头
    int32_t          pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double           stepDown;   ///< 层高（mm；Z 向下降；0 = 按刀径派生 0.25·D）
    double           leadLen;    ///< 引刀长度（mm；0 = 按刀径派生 1.0·D）
    XnContourSide    side;       ///< 轮廓偏置方向
    XnContourComp    comp;       ///< 刀具半径补偿归属（与几何偏置互斥）
    XnContourTarget  target;     ///< 轮廓来源面组
    XnContourCorner  corner;     ///< 凸角处置
} XnContourOpts;

/**
 * @brief 写入轮廓加工的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @retval 无（`void` 返回：本入口无失败分支，故不产生状态码）。
 * @note **本入口不会失败**：它只做字段写入，无可失败分支。`opts` 为空指针
 *       属调用方错误（行为未定义），调用方须自行保证。
 * @note **写入的默认值必须与 `XnContour_AskParams` 参数表的 `defVal` 逐项
 *       一致**：参数面板显示的默认值与实际生成行为不符，是最难排查的一类缺陷。
 * @note 默认内偏置、几何侧偏置（补偿关闭）、轮廓取侧壁面组、凸角按理论
 *       轮廓走——这是最保守的一组：既不切到零件另一侧，也不擅自改成品尖角。
 */
void XnContour_DefaultOpts(XnContourOpts* opts);

/**
 * @brief 查询轮廓加工的参数描述表。[STABLE]
 * @param[out] params 接收参数描述数组指针（**借用视图**，指向静态常量表）。
 * @param[out] n      接收参数个数（表项数；表以 `name == NULL` 结尾）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `params` 或 `n` 为空指针。
 * @note 表项与 `XnContourOpts` 的字段**一一对应**，`offset` 取 `offsetof`；
 *       `structSize` 本身**不**出现在表中——它是版本协商字段，不是工艺参数。
 * @note **参数键一律带族前缀**（本族为 `ct_`）：族前缀在全部策略族间唯一，
 *       同一族前缀在全组只对应一个策略族。参数键会出现在模板、存档与批处理变量
 *       的同一作用域里，不加前缀会让两个策略族的同名键互相遮蔽。
 * @note 键名是 ASCII 稳定键，一经发布不得改名——改名等于让已存档的工艺
 *       模板静默丢参数。
 */
XnStatus XnContour_AskParams(const XnParamDesc** params, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_CONTOUR_H */
