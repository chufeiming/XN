/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Toolpath.h
 *  模块:   motion（L7 运动合成） / toolpath（刀路中间表示 IR）
 *  职责:   刀路 IR 的 Move 记录、Move 流容器与写入契约（`00 篇 §5` ADR-1/ADR-2）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头是整个引擎的架构枢纽。** 引擎采用"编译器三段式"（ADR-2）：
 *
 *          策略（前端，L6）──▶ Move IR（中端，本头）──▶ 后处理（后端，L10）
 *
 *      L8 运动学与 L9 仿真**只认 IR、不认策略**。由此得到四条关键性质：
 *      ① 新增一个加工策略**不需要改动后处理与仿真**；② 更换机床**不需要重算
 *      刀路**（刀轨与机床解耦，ADR-5）；③ 后处理缺陷可单独回归；④ 刀路可导出
 *      可 diff，是 G6 黄金快照的天然基线。
 *
 *      **为什么 IR 必须是"扁平记录数组"而不是图**（ADR-1 否决理由）：
 *      NC 控制器的插补是严格顺序的——机器不知道"分支"。图结构利于并行，却让
 *      下游无法流式消费。折中做法是：**数据是扁平数组，跳转用显式索引表达**
 *      （子程序/循环用 `XnLinkKind` 标记），既保顺序语义，又不丢跳转能力。
 *
 *      **Move 与"机床指令"的距离**：一条 `XnMove` 表达的是**加工意图**
 *      （到某点、用某刀轴、以某进给切削），不是某控制器的某行代码。G 代码的
 *      方言差异全部由 L10 承担。这条边界是"一条刀轨多机复用"的前提。
 *
 *      **关节角字段为何内嵌而非外置**（ADR-5）：IK 算出的 A/B/C 与刀轨点一一
 *      对应，若外置到并行数组，遍历时要多一次间接寻址且两者可能失步；内嵌则
 *      移动整条 Move 时角度自动跟随。代价是每条 Move 多 24 字节——对千万级
 *      刀路是 240 MB，故以 `jointValid` 标记按需填充，三轴刀路完全不承担此开销。
 *
 *      **rev2 勘误（2026-10-12，交叉校验发现并当场修正，两处均为初版埋下的错）**：
 *
 *      ① `XN_MOVE_DRILL` 初版注记写"次数由 `cycleCount` 给出"，但 `XnMove` **并无
 *         该字段**——注释承诺了一个不存在的契约。现改为与 ADR-1 一致的表达：
 *         **连续若干条 `XN_MOVE_DRILL` 构成一个循环，分组边界由 `link` 标记**，
 *         后处理负责聚合成一次循环调用。
 *         **为何不加 `cycleCount` 字段**：`XnMove` 在千万级刀路里是内存主体，
 *         多一个字段就是多 40 MB；而"循环"在 IR 里本就是**顺序片段**而非**数量**，
 *         加了反而要维护"数量与实际条数一致"这条会漂移的不变量。
 *      ② "导出"字段曾列出 `XnToolpath_Mark`，但**无对应原型**。已移除——
 *         回滚粒度由 **Arena 整体重置**承担（见 `Mem.h`），不需要刀路级 Mark。
 *         真要细粒度回滚，应在阶段二随 Session/Delta 层一并落地（见 20 篇），
 *         而不是现在占一个名字。
 *
 *      **rev3 勘误（2026-10-13，负责人裁定 D-07）——`a/b/c` 最多承载 3 个旋转关节**：
 *      `a`/`b`/`c` 是 IR 里**唯一**能带关节角的字段，而五轴/六轴构型（MIXED）
 *      可能有 **4 个以上**旋转关节 ⇒ 现有 IR **表达不了**。
 *      两个选项：
 *        (a) 给 `XnMove` 加 `d`/`e` 字段 ⇒ 每条 Move 多 16 字节，
 *            千万级刀路 = **160 MB** 额外内存，且**绝大多数刀路（三轴/五轴）
 *            一个字节都用不上**；
 *        (b) **裁剪 MIXED 构型的旋转轴上限为 3**。
 *      ⇒ **裁剪 (b)**。理由：`XnKinType` 已把 MIXED 定义为"混合（头+台+附加轴）"，
 *      而工业界真正的混合五轴机型旋转轴普遍 ≤3（T+A+B+C / A+B+C）；
 *      为一个罕见场景给**每一条**刀路加 160 MB 内存，是把少数派的需求
 *      摊给全体用户。⇒ `Machine.h` 的 `XnKinType` 注释已同步写明该上限。
 *
 *      **同时明确 `a/b/c` 的语义**：它们是"**链中按物理串联序排列的旋转关节角**"，
 *      **不是** `joints[3..5]`。后者在 T-T（物理序 `[旋1][旋2][X][Y][Z]`）上会把
 *      **平移的毫米值**写进 A 角——极隐蔽，因为数值范围看着"像角度"，
 *      直到上机才炸。详见 `Machine.h` 的 rev2 勘误与《09 篇》§10.1 的 2026-10-19 修正。
 *      ⚠️ 例子里的 `旋1`/`旋2` 是**该机的旋转轴名**（运动学举例），**不是** NC 的
 *      `A`/`B`/`C` 字（NC 的旋转字按**位置序**落位 ⇒ 见本结构体 `a`/`b`/`c` 的注记）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos
 *  导出:   XnMoveKind、XnArcPlane、XnArcSense、XnCompMode、XnSpeedMode、
 *          XnLinkKind、XnMove、XnToolpath、XnToolpathStats、
 *          XnToolpath_Create / _Reserve / _Push / _Count / _At / _Stats
 *  不变量: XnMove.structSize == sizeof(XnMove)；axis 为单位向量；
 *          kind >= ARC 时 center/radius/arcPlane/arcSense 有效；
 *          feed > 0 当且仅当该 Move 参与切削（kind != RAPID/DWELL）；
 *          **a/b/c 最多承载 3 个旋转关节**（见下方 rev3 勘误）
 *  线程:   ctx-confined（Toolpath 归属创建它的 Arena 与 Context）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev8  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                   组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：
 *                   `XnToolpath_Push` / `XnToolpath_Reserve` 的 `@param tp` 方向由
 *                   `[in]` 订正为 `[in,out]`（前者追加 Move、后者改写容量 ⇒ 流被改写；
 *                   属 C 界惯用歧义 ⇒ 提示调用方别把 `tp` 当只读共享）。
 *      2026-10-21  rev7  **D-208 ①：写明「`XN_MOVE_ARC_MORPH` 的 `pt` 必须与前一条
 *                    Move 逐位相同」由**写入门强制**（W194 落地；零 ABI、零行为变化）：
 *                    ① `@retval XN_MATH_DEGENERATE` 扩写（原先只说 `radius <= 0`）；
 *                    ② 新增 `@note`（契约原文在 `MultiAxis.h` / `Toolpath.h` / `Smooth.h`
 *                    **三处**冻结 ⇒ 实现此前**未强制** ⇒ 违反时 L9 过切判据
 *                    （**刻意排除** `ARC_MORPH`）会漏判该段材料去除）；
 *                    ③ 枚举项文档补「写入门强制其 pt 与前一条 Move 逐位相同」。
 *                    ——**只改注释**：字段布局、枚举值与 ABI 一字未动。
 *      2026-10-21  rev6  **写死两条 `jointValid` 的契约**（零 ABI、零行为变化）：
 *                    ① **坐标系契约**：`jointValid = 1` 的 `a`/`b`/`c` 必须是
 *                    **最终系**（**已含**门面 α 旋转与机床 β）的关节解 ⇒ 写出器
 *                    **逐字采用**、**不**再对其施加 α/β（重解会与宿主自己的 IK
 *                    **重复旋转**）⇒ 宿主若未把 α/β 算进 IK，NC 的坐标与关节角
 *                    将**互相不自洽** ⇒ **责任在宿主**，引擎只发一条告警。
 *                    ② **A/B/C 是"物理串联序"、不是机床轴名**（与 `Inverse.h`
 *                    同源）：控制器 A/B/C 轴与该顺序的对应关系**本仓库无权威
 *                    来源** ⇒ 登记为设计级待裁（W166 查实中）。
 *                    **纯注释**：字段布局、枚举与 ABI 一字未动。
 *      2026-10-21  rev5  **注释订正 + 一条物理约束的写明**（零 ABI、零行为变化）：
 *                    ① `XN_LINK_STATION` 的消费方清单里"仿真按工位分段（**每工位一份
 *                    残料模型**）"按 D-153 ① 的裁定**不成立** ⇒ 改为"**残料状态跨工位
 *                    连续**；**每工位一份毛坯包络与刃径**"（工件系跨工位不变 ⇒ 残料
 *                    模型**不必**按工位变换）。
 *                    ② **写明一条物理约束**：本标记**只切换工件坐标系、不产生换刀
 *                    动作** ⇒ 真正的换面需要**机床侧换刀/换装夹事件** ⇒ 标记所在
 *                    Move 的**起点**仍按旧系解释、**终点**按新系解释 ⇒ **一次坐标
 *                    跳变**（连刀/进刀层只能**最小化**、**不能消除**）⇒ **换面点
 *                    应由调用方放在换刀事件上**（W119 如实报出、负责人裁定，见 23 篇
 *                    D-160 ③）。
 *      2026-10-20  rev4  **注释订正**（零 ABI、零行为变化）：`XN_LINK_STATION` 的
 *                    消费方清单里"**不做**逐刀位的工位归属（那是
 *                    `XnIkMoveSolve.station`，另一波）"已**陈旧**——该归属**已接通**
 *                    （W111：批量解算逐刀位回填工位号）⇒ 改为"`XnIkMoveSolve.station`
 *                    承担（**已接通**）"。**枚举值、值域、布局一个未动。**
 *                    ⚠️ 同句中的"仿真按工位分段（每工位一份残料模型）"**暂不改**
 *                    ——该语义**正在核实**（换面是"同一工件重新装夹"⇒ 已切材料
 *                    **不重置** ⇒ 残料未必是"每工位一份独立毛坯"）；核实结论回来
 *                    前**不把未证实的判断留在契约里改写**（见 23 篇 D-152 ⑥）。
 *      2026-10-20  rev3  **枚举追加** `XN_LINK_STATION`（D-149）：换面/换装夹的**段级**
 *                    标记——此 Move 起属于新工位（工位序号 = 该标记的出现序号，0 起）。
 *                    **既有值一个未改** ⇒ **零布局变化**、零破坏；消费方：L10 写出器
 *                    （切换 G54 族坐标系）、L9 仿真（按工位分段）。
 *      2026-10-12  rev2  交叉校验修正（见下方"rev2 勘误"段）
 *      2026-10-12  rev1  初版（阶段一：IR 契约冻结，架构枢纽）
 *============================================================================*/
#ifndef XN_MOTION_TOOLPATH_H
#define XN_MOTION_TOOLPATH_H

#include <stdint.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/// Move 类型（IR 的指令集）[STABLE]
typedef enum XnMoveKind {
    XN_MOVE_RAPID    = 0,  ///< 快移（非切削；feed 不参与）
    XN_MOVE_FEED     = 1,  ///< 直线切削（刀尖直线插补到 pt）
    XN_MOVE_ARC      = 2,  ///< 圆弧切削（受 arcPlane/arcSense/center/radius 控制）
    XN_MOVE_HELIX    = 3,  ///< 螺旋切削（圆弧 + Z 同步推进）
    XN_MOVE_TROCHOID = 4,  ///< 摆线切削（沿 path 行进并叠加圆周摆动）
    XN_MOVE_LEAD_IN  = 5,  ///< 进刀段（切入材料前的过渡）
    XN_MOVE_LEAD_OUT = 6,  ///< 退刀段（切出材料后的过渡）
    XN_MOVE_DRILL    = 7,  ///< 钻削循环（连续若干条 DRILL 构成一个循环；分组边界由 `link` 标记）
    XN_MOVE_DWELL    = 8,  ///< 停留（无运动；feed 不参与）
    XN_MOVE_ARC_MORPH= 9   ///< 刀轴渐变过渡（5 轴定向段；只动 axis 不动 pt；写入门强制其 pt 与前一条 Move 逐位相同）
} XnMoveKind;

/// 圆弧所在平面 [STABLE]
typedef enum XnArcPlane {
    XN_ARC_NONE = 0,  ///< 非圆弧（占位）
    XN_ARC_XY   = 1,  ///< XY 平面（机床 G17）
    XN_ARC_XZ   = 2,  ///< XZ 平面（机床 G18）
    XN_ARC_YZ   = 3   ///< YZ 平面（机床 G19）
} XnArcPlane;

/// 圆弧旋向 [STABLE]
typedef enum XnArcSense {
    XN_ARC_CCW = 0,  ///< 逆时针（机床 G03）
    XN_ARC_CW  = 1   ///< 顺时针（机床 G02）
} XnArcSense;

/// 刀具半径补偿模式 [STABLE]
typedef enum XnCompMode {
    XN_COMP_OFF   = 0,  ///< 无补偿（刀心轨迹即编程轨迹）
    XN_COMP_LEFT  = 1,  ///< 左补偿（顺铣方向外侧；机床 G41）
    XN_COMP_RIGHT = 2   ///< 右补偿（逆铣方向外侧；机床 G42）
} XnCompMode;

/// 转速模式 [STABLE]
typedef enum XnSpeedMode {
    XN_SPEED_RPM     = 0,  ///< 恒转速（rpm 直接取用）
    XN_SPEED_SURFACE = 1   ///< 恒线速（rpm 由刀径与线速反算；遇 `rpmMax` 封顶）
} XnSpeedMode;

/// Move 上的连接标记（IR 的"跳转"表达，见文件头 ADR-1 折中说明）[STABLE]
typedef enum XnLinkKind {
    XN_LINK_NONE     = 0,  ///< 无标记
    XN_LINK_CUT      = 1,  ///< 切削段起点（用于模态压缩与仿真分段）
    XN_LINK_RETRACT  = 2,  ///< 抬刀段起点（安全平面）
    XN_LINK_SUB_BEGIN= 3,  ///< 子程序/工序段开始
    XN_LINK_SUB_END  = 4,  ///< 子程序/工序段结束
    XN_LINK_STATION = 5   ///< 工位/换面段开始：此 Move 起属于**新工位**
                         ///<   （工位序号 = 本标记在刀路中的**出现序号**，0 起）。
                         ///<   消费方：写出器在段边界**切换工件坐标系**（G54 族，
                         ///<   字面量取自方言表 `wcsWords`）；仿真按工位分段
                         ///<   （**残料状态跨工位连续**；**每工位一份毛坯包络与刃径**）。
                         ///<   **逐刀位的工位归属**由 `XnIkMoveSolve.station` 承担
                         ///<   （**已接通**，W111）。
                         ///<   ⚠️ **本标记只切换工件坐标系，不产生换刀动作**——真正的
                         ///<   换面需要**机床侧换刀/换装夹事件**（抬到换刀高度 → 换刀
                         ///<   → 复位）⇒ 标记所在 Move 的**起点**仍按旧系解释、**终点**
                         ///<   按新系解释 ⇒ **一次坐标跳变**（连刀/进刀层只能**最小化**、
                         ///<   **不能消除**）⇒ **换面点应由调用方放在换刀事件上**。
} XnLinkKind;

/** 刀路 IR 记录（引擎的中端表示）[EVOLVING]
 *
 *  @invariant axis 恒为单位向量（策略生成时经 `XnAxis_Normalize` 强制）。
 *  @invariant `kind ∈ {XN_MOVE_ARC, XN_MOVE_HELIX, XN_MOVE_TROCHOID}` 时
 *            center/radius/arcPlane/arcSense 均有效。
 *            **2026-10-20 修正措辞**（负责人裁定 D-39）：原文写「`kind >=
 *            XN_MOVE_ARC` 时」——但 `XN_MOVE_ARC = 2`，而 `kind >= 2` 还包括
 *            `LEAD_IN`(5) / `LEAD_OUT`(6) / `DRILL`(7) / `DWELL`(8) /
 *            `ARC_MORPH`(9)，它们**并不带圆弧字段**（`radius = 0` 是常规情形）。
 *            IR 实现（`src/Motion/Toolpath.cpp`）与 CL 导入（`src/IO/CL.cpp`）
 *            一直用的是**枚举集合**口径，本条措辞是**范围比较写错了**。
 *            纯注释修正，**零 ABI 影响**。
 *  @note 结构体以 `structSize` 打头并参与版本演进；**新增字段只能追加到末尾**，
 *       且必须同步提高 `XN_MOVE_VERSION`。
 *  @note **`jointValid = 1` 的坐标系契约**（D-196 ③ 裁定）：`a`/`b`/`c` 必须是
 *       **最终系**（**已含**门面 α 旋转与机床 β）的关节解 ⇒ 写出器对这条路径
 *       **逐字采用**宿主的值，**不**再对其施加 α/β（若重解，会与宿主自己的
 *       IK 结果**重复旋转**）。宿主若未把 α/β 算进 IK，NC 的坐标与关节角将
 *       **互相不自洽**（量级见 23 篇 D-196 ③）⇒ **责任在宿主**；引擎侧只发
 *       一条告警，**不代为修正**。
 *  @note **A/B/C 是"物理串联序"，不是机床轴名**（与 `Inverse.h` 的
 *       `XnIk_SolvePathDetail` @note 同源）：按链的物理顺序取第 1/2/3 个旋转
 *       关节；控制器 A/B/C 轴与该顺序的对应关系**本仓库无权威来源**。
 */
typedef struct XnMove {
    int32_t     structSize; ///< 必须为 `sizeof(XnMove)`；版本化打头（ABI 契约）
    XnMoveKind  kind;       ///< Move 类型
    int32_t     tool;       ///< 刀具号（**T 号**，1 起，0 = 不换刀）；**由
                           ///< `XnWorkflow_AssembleStations` 在原值为 0 时补写**
                           ///< （本工序的刀号；原值非 0 者**不改写**）⇒ 策略层直接
                           ///< 产出的刀路里它**恒为 0**
    XnVec3      pt;         ///< 刀尖位置（工件坐标系，mm）
    XnAxis      axis;       ///< 刀轴单位向量（工件坐标系）
    double      feed;       ///< 进给（mm/min）；RAPID/DWELL 不参与
    XnSpeedMode speedMode;  ///< 转速模式
    double      rpm;        ///< 转速（rpm）
    double      rpmMax;     ///< 恒线速封顶转速（speedMode=SURFACE 时有效）
    XnArcPlane  arcPlane;   ///< 圆弧平面（kind >= ARC 时有效）
    XnArcSense  arcSense;   ///< 圆弧旋向（kind >= ARC 时有效）
    int32_t     arcFull;    ///< 非 0 = 整圆（终点与起点重合）
    XnVec3      center;     ///< 圆弧圆心（kind >= ARC 时有效）
    double      radius;     ///< 圆弧半径（kind >= ARC 时有效，> 0）
    XnCompMode  comp;       ///< 刀具半径补偿模式
    XnLinkKind  link;       ///< 连接标记
    int32_t     jointValid; ///< 非 0 = 下列 A/B/C 有效（IK 产物；**须为最终系
                           ///< 的解**——**已含**门面 α 旋转与机床 β）
    int32_t     pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double      a;          ///< A 轴角（度；jointValid 时有效；= 链中**物理串联
                           ///< 序**第 1 个旋转关节；**非**机床轴名）
    double      b;          ///< B 轴角（度；jointValid 时有效；= 物理串联序第 2
                           ///< 个旋转关节；**非**机床轴名）
    double      c;          ///< C 轴角（度；jointValid 时有效；= 物理串联序第 3
                           ///< 个旋转关节；**非**机床轴名）
} XnMove;

/// Move IR 版本号（`XnMove.structSize` 与之配套，用于版本协商）[STABLE]
#define XN_MOVE_VERSION 1  ///< 当前 Move 记录版本（属 ABI）

/** 刀路流容器（不透明；驻留于宿主提供的 Arena）[STABLE] */
typedef struct XnToolpath XnToolpath;

/// 刀路统计（供工时估算、报表与门禁基准）[STABLE]
typedef struct XnToolpathStats {
    int32_t structSize;    ///< 必须为 `sizeof(XnToolpathStats)`
    int32_t nMoves;        ///< Move 总数
    int32_t nCut;          ///< 参与切削的 Move 数（含 LEAD_IN/OUT）
    double  cutLength;     ///< 切削总长（mm，含近似弧长）
    double  rapidLength;   ///< 快移总长（mm）
    double  cutTime;       ///< 估算切削时间（s）
    double  rapidTime;     ///< 估算快移时间（s）
    XnVec3  bbMin;         ///< 包围盒最小角
    XnVec3  bbMax;         ///< 包围盒最大角
    double  minFeed;       ///< 最小切削进给（mm/min）
    double  maxFeed;       ///< 最大切削进给（mm/min）
    double  maxAxisTurn;   ///< 相邻 Move 刀轴最大夹角（度）——机床平稳性关键指标
} XnToolpathStats;

/**
 * @brief 在 Arena 中创建空的刀路流。[STABLE]
 * @param[in]  arena Arena（容器本体在 Arena 中分配，无独立销毁入口）。
 * @param[out] out   接收刀路指针。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `arena` 或 `out` 为 NULL。
 * @retval XN_OOM Arena 配额不足。
 * @note **无 Destroy 是刻意的**（见 `Mem.h` 文件头：只有整体释放一种纪律）。
 *       需要中途释放请 `XnArena_Reset` 或改用子 Arena。
 */
XnStatus XnToolpath_Create(XnArena* arena, XnToolpath** out);

/**
 * @brief 预留容量，避免逐条 Push 的反复扩容。[STABLE]
 * @param[in,out] tp     刀路（**本入口改写容量**（必要时重分配 Move 缓冲）⇒ 流被改写；
 *                       Move 条数不变）。
 * @param[in] nMoves 预计 Move 数（必须 > 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @note 预留**只增不减**：后续 Push 超过预留量会自动扩容，不会失败。
 */
XnStatus XnToolpath_Reserve(XnToolpath* tp, int32_t nMoves);

/**
 * @brief 追加一条 Move。[STABLE]
 * @param[in,out] tp  刀路（**本入口追加 Move ⇒ 流被改写**；`tp->count` 增长）。
 * @param[in] mv  待追加记录（`mv->structSize` 必须为 `sizeof(XnMove)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `tp`/`mv` 为空、`structSize` 不符，或 `axis` 长度非 1，
 *         或 `mv` 的**枚举字段越界**（`kind` / `arcPlane` / `arcSense` /
 *         `speedMode` / `comp` / `link` 的取值不在其枚举域内）。
 * @retval XN_MATH_DEGENERATE `kind >= ARC` 但 `radius <= 0`；或 `XN_MOVE_ARC_MORPH`
 *         的 `pt` 与**前一条** Move 的 `pt` **不逐位相同**（违反「只动 axis 不动 pt」
 *         ——首条即 morph 时无前一条可比，不适用）。
 * @note **枚举字段越界 ⇒ 拒绝（`XN_BAD_PARAM`）**：枚举值域口径与
 *       `src/IO/CL.cpp` 的 `ValidateMove` **同一份**（全仓只有一处定义）。
 *       理由：`XnMove` 是**公共结构体**，宿主可自行构造 ⇒ 越界枚举值若被
 *       收进 IR，后续任何按位读取它的模块都**读到的是 UB**（编译器假定
 *       取值必在域内）⇒ 后果是**静默的错误几何 / 错误工时**
 *       （实测：越界 `kind` 改前被收进 IR 并**当成切削段计工时**）。
 *       ⇒ **在写入门拦住**（流长不增长），比在每个读点设防更省、也更早。
 * @note **「只动 axis 不动 pt」由写入门强制**：`XN_MOVE_ARC_MORPH` 的 `pt` 必须与
 *       **前一条** Move 的 `pt` **逐位相同**（**首条即 morph** ⇒ 无前一条可比 ⇒
 *       空真，放行）。违反 ⇒ `XN_MATH_DEGENERATE`，**流长不变**、**不静默改写
 *       `pt`**。理由：该契约是 IR 的**几何自洽**前提——morph 是**刀轴节点**、不是
 *       **路径顶点** ⇒ 它的 `pt` 必须停在锚点上；违反时 L9 的过切判据（**刻意排除**
 *       `ARC_MORPH`，见 `src/Sim/CutKind.h`）会把该段的材料去除**漏判**。
 * @note 本入口**校验而不修正**：不替调用方归一化 axis，也不替它补圆心。
 *       静默修正会掩盖策略层的 bug——那类 bug 在五轴阶段才会以"角度突变"的形式
 *       暴露，届时定位成本远高于此刻的显式失败。
 */
XnStatus XnToolpath_Push(XnToolpath* tp, const XnMove* mv);

/**
 * @brief 取第 i 条 Move 的只读视图。[STABLE]
 * @param[in]  tp 刀路。
 * @param[in]  i  序号（须在 `[0, XnToolpath_Count)` 内）。
 * @param[out] mv 接收视图指针（**借用**，生命周期随刀路，调用方不得释放或改写）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 越界或空指针。
 * @note 借用视图是本引擎出参的通例；需要长期持有请自行深拷贝到宿主内存。
 */
XnStatus XnToolpath_At(const XnToolpath* tp, int32_t i, const XnMove** mv);

/**
 * @brief 查 Move 总数。[STABLE]
 * @param[in] tp 刀路（可空 ⇒ 返回 0）。
 * @return Move 总数。
 */
int32_t XnToolpath_Count(const XnToolpath* tp);

/**
 * @brief 汇总刀路统计。[STABLE]
 * @param[in]  tp    刀路。
 * @param[out] stats 接收统计（`stats->structSize` 必须为 `sizeof(XnToolpathStats)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note `maxAxisTurn` 是五轴机床平稳性的**先行指标**：该值过大说明刀轴未做
 *       平滑（见《08_运动合成与刀路IR设计.md》§5"刀轴平滑"），应在生成阶段修，
 *       而非上机后靠伺服调参。
 */
XnStatus XnToolpath_Stats(const XnToolpath* tp, XnToolpathStats* stats);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MOTION_TOOLPATH_H */