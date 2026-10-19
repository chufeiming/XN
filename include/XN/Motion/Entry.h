/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Entry.h
 *  模块:   motion（L7 运动合成） / entry（进退刀构造）
 *  职责:   进刀与退刀段的构造契约：四法几何构造、刀具半径约束与可失败语义
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **进退刀是崩刀率的第一因子**（《08 篇》§1）：同一个型腔，进刀构造得
 *      好刀具受力均匀，构造得差刀具在切入瞬间就折。策略层（L6）只决定"从哪里
 *      进、往哪里出"，**怎么进**属刀轨工程，归本层。
 *
 *      **四种构造方式**（完整数学见《08 篇》§3.1）：
 *
 *          ① 插入 `XN_ENTRY_PLUNGE`：沿 −刀轴 直插。无横向过渡，长度即深度。
 *             适用：有中心刃的刀具（平底/牛鼻/钻）且切入点已在已加工面上。
 *          ② 斜坡 `XN_ENTRY_RAMP`：直线下降，倾角 α（3–10°），长度
 *             L = 深度 / sin α。适用：无中心刃刀具的型腔。
 *          ③ 螺旋 `XN_ENTRY_HELIX`：圆弧 + 轴向同步推进，半径 ρ = 系数·R 且
 *             **必须 ρ ≥ 1.2·R**，螺距 = 每圈下沉量。适用：圆形腔。
 *          ④ 圆弧 `XN_ENTRY_ARC`：平面圆弧 + 轴向下降，弧角 ψ（90–180°），
 *             弧半径 ≥ R。适用：轮廓精加工的侧向进刀。
 *
 *      **"装不下"必须显式失败**：螺旋半径小于 1.2R 时外圈先切到硬料；斜坡
 *      长度超出可用空间时装不下；斜坡角超过刀具的犁削能力上限
 *      （α ≤ 2·arctan(fz_max / 2R)）时刀刃被"犁"而不是"切"。这些**不能悄悄
 *      降级**——悄悄降级会让崩刀率在事后统计里表现为"策略问题"，而根因在合成
 *      层。故本层给出 `XN_MOTION_LEAD_INFEASIBLE`（状态）+ `XnEntryFault`
 *      （分类）两级定位。
 *
 *      **进刀在材料中的瞬时切深不得超过名义切深的 50%**（插入瞬间径向力峰值
 *      翻倍）：螺旋进刀的每圈下沉量（螺距）即该切深；插入进刀的瞬时切深即
 *      下插深度。**留量**（进刀点落在已加工面与目标面之间）由 L6 负责——本层
 *      不判留量，只判构造。
 *
 *      **切块（cut block）由 `XN_LINK_CUT` 标记界定**：带标记的 Move 及其后
 *      连续 Move 构成一个切块；本层在每个切块的切削主体之前插入进刀段、之后
 *      插入退刀段，并保证切块首条 Move 带 `XN_LINK_CUT`（《08 篇》§2.2 R3）。
 *      流中无标记时整条流视为**单一切块**（层内连续切削的最简形态）。
 *
 *      **进刀段与切削主体之间不得有 `XN_MOVE_RAPID`**（R1）：后处理的"切削中"
 *      上下文靠这条邻接关系维持。退刀段同理。
 *
 *      **确定性（P6）**：同一输入流 + 同一选项 + 同一刀具 ⇒ 逐位一致的输出流。
 *      本层只做**单趟前向扫描**，不依赖哈希表迭代序，不做随机化，不使用全局
 *      状态；浮点运算顺序固定（禁 FMA 重排，编译须关 `-ffast-math`）。
 *
 *      **进刀深度只有一个真源**（负责人裁决 D-92，关闭"深度口径双轨"缺口⑥）：
 *      `XnEntry_Build` 产出的进刀段深度与 `XnEntry_DeriveDepth` 的返回值**同源**
 *      （实现内**唯一真源**）⇒ 两者**逐位相等**。调用方算进刀路径长度时**必须**
 *      把 `XnEntry_DeriveDepth` 的返回值作为 `XnEntry_LeadLength` 的 `depth` 入参
 *      ——否则预估与实际会**错向**（预估值进入工时估算与碰撞路径长度 ⇒ 真实后果是
 *      过切/欠切）。
 *
 *      **退刀是"位移镜像"，不是"形状镜像"**（负责人裁决 D-92，缺口⑤）：退刀 = 进刀
 *      位移向量的**镜像平移**（**单条直线**）⇒ **圆弧进刀的退刀因此是直线**（进/
 *      退不对称）。这是本版本的**确定行为**，语义已**契约明文化**（见 `XnEntry_Build`
 *      的"退刀段的 IR 形态"）。
 *
 *      **失败语义**：本层**只读输入流、只写输出流**，从不改写输入流。失败时
 *      返回非 `XN_OK` 状态，并通过可空的 `XnEntryFault` 出参给出失败分类；
 *      输出流可能已含部分 Move，调用方按引擎的 Arena 整体回滚纪律丢弃该流，
 *      不得部分续用。
 *
 *      **本层不提供参数描述表**：`XnParamDesc` 定义在 L6 的
 *      `Strategy/Strategy.h`，而 L6 依赖 L7（L6 产出的刀轨点由 L7 合成），
 *      L7 反向 include L6 会形成层环。⇒ L7 的参数由 L6 策略头在**组合**时
 *      统一描述，本层只提供版本化选项结构体与默认构造。
 *
 *      ⚠️ **与冻结 IR 契约的一处已知冲突**（不修改 `Toolpath.h`，登记为待
 *      新增契约）：`XnMove` 的不变式写作「`kind >= XN_MOVE_ARC` 时
 *      center/radius/arcPlane/arcSense 均有效」，而 `XN_MOVE_LEAD_IN`(5) 至
 *      `XN_MOVE_ARC_MORPH`(9) 的数值均 ≥ `XN_MOVE_ARC`(2)，该**数值比较**把
 *      它们一并纳入——但它们语义上无圆弧（`XnToolpath_Push` 的
 *      `XN_MATH_DEGENERATE` 校验同源于此）。正确表述应是 **kind 集合**
 *      （`XN_MOVE_ARC` / `XN_MOVE_HELIX` / `XN_MOVE_TROCHOID`）。修订落地前
 *      本层按"无圆弧的 kind 写零值圆弧字段"产出，**不代填无意义的占位半径**
 *      ——填占位值会让后处理拿到"看似有效的圆"。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、tool/tool、motion/toolpath
 *  导出:   XnEntryKind、XnEntryFault、XnEntryOpts、XN_MOTION_LEAD_INFEASIBLE、
 *          XnEntry_Default / _Build / _LeadLength / _DeriveDepth
 *  不变量: 产出流满足《08 篇》§2.2 的 R1/R2/R3；进退刀段与切削主体邻接；
 *          `jointValid` 恒为 0；`tool`/`comp`/`rpm` 沿用切削主体
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev5  W62：补 3 个入口的"**刀具（`XnTool`）被读取的浮点字段
 *                    非有限 ⇒ `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，
 *                    D-94 第三类浮点入参；守卫范围按**各入口实际读取的字段**
 *                    划分 ⇒ `DeriveDepth` 不含 `maxFz`）
 *      2026-10-20  rev4  W56：补 3 个入口的"**结构体入参的浮点字段非有限 ⇒
 *                    `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，D-94 第三类
 *                    浮点入参；`LeadLength` 另补标量入参 `depth` 的非有限拒绝）
 *      2026-10-20  rev3  **D-92**：新增 `XnEntry_DeriveDepth`（**只追加**，零 ABI 破坏）
 *                     —— 关闭**深度口径双轨**（缺口⑥）：进刀深度自此**唯一真源**，
 *                     `Build` 的产出深度与本入口返回值**同源**；`LeadLength` 的
 *                     `depth` 入参**必须**取自本入口。另把**退刀段几何**（缺口⑤：
 *                     位移镜像的**单条直线**，非形状镜像）**契约明文化**（纯注释）
 *      2026-10-20  rev2  `XN_ENTRY_ARC` 的长度口径订正为**两段式实际路径长之和**
 *                     `depth + R_arc·ψ`（负责人裁决 D-79；**纯注释订正，零 ABI**）
 *      2026-10-19  rev1  初版（阶段二：L7 运动合成契约冻结）
 *============================================================================*/
#ifndef XN_MOTION_ENTRY_H
#define XN_MOTION_ENTRY_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/// L7 段失败码：进退刀构造不可行（原因分类见 `XnEntryFault`）[STABLE]
/// @note 段内序号 1 归本头占用；L7 其余子模块的失败码自 2 起顺延（段内序号
///       只追加不复用，见 `Status.h` 的错误码分段纪律）。
#define XN_MOTION_LEAD_INFEASIBLE XN_MAKE_STATUS(XN_SEG_MOTION, 1)

/// 进刀方式（退刀沿用同一构造，按镜像方向执行）[STABLE]
typedef enum XnEntryKind {
    XN_ENTRY_NONE   = 0,  ///< 不构造进退刀（保留 L6 已有的进退刀段）
    XN_ENTRY_PLUNGE = 1,  ///< 插入：沿负刀轴直插（要求刀具带中心刃）
    XN_ENTRY_RAMP   = 2,  ///< 斜坡：直线下降（倾角 α）
    XN_ENTRY_HELIX  = 3,  ///< 螺旋：圆弧加轴向同步推进（半径 ρ ≥ 1.2·R）
    XN_ENTRY_ARC    = 4   ///< 圆弧：平面圆弧加轴向下降（弧平面须可表达）
} XnEntryKind;

/// 进刀构造的失败分类（`XN_MOTION_LEAD_INFEASIBLE` 的原因出参）[STABLE]
typedef enum XnEntryFault {
    XN_ENTRY_FAULT_NONE   = 0,  ///< 无失败
    XN_ENTRY_FAULT_RADIUS = 1,  ///< 半径约束不满足（螺旋 ρ < 1.2R 或弧半径 < R）
    XN_ENTRY_FAULT_LENGTH = 2,  ///< 长度不足（所需过渡长度超出可用空间）
    XN_ENTRY_FAULT_ANGLE  = 3,  ///< 角度约束不满足（斜坡角超刀具能力或刀轴夹角超限）
    XN_ENTRY_FAULT_TOOL   = 4,  ///< 刀具不适用（无中心刃刀具做插入进刀）
    XN_ENTRY_FAULT_PLANE  = 5,  ///< 平面不可表达（刀轴不平行于机床基准轴）
    XN_ENTRY_FAULT_BUDGET = 6   ///< 产出膨胀超出预算
} XnEntryFault;

/// 进退刀选项（版本化）[EVOLVING]
typedef struct XnEntryOpts {
    int32_t     structSize;    ///< 必须为 `sizeof(XnEntryOpts)`；版本化打头
    XnEntryKind kind;          ///< 进刀方式
    int32_t     allowFallback; ///< 非 0 = 构造不可行时降级为直线插入（降级事实进诊断）
    int32_t     hasEntryDir;   ///< 非 0 = `entryDir` 有效（给出进刀的水平方向）
    double      length;        ///< 过渡长度（mm；<= 0 表示按 `lengthFactor`·R 自动取）。
                               ///< **口径随进刀方式而异（分支相关，D-96）**：
                               ///< `PLUNGE`/`HELIX`/`ARC` = **轴向深度**；
                               ///< `RAMP` = **斜坡路径长**（其轴向深度 = `length`·sin α，
                               ///< α = `rampAngleDeg`）——因为 RAMP 的 `LEAD_IN` 是斜线，
                               ///< 只有轴向投影才是深度。**跨进刀方式复用同一个 `length`
                               ///< 值时物理含义不同** ⇒ 调用方须按 `kind` 理解；
                               ///< 需要**统一的轴向深度**时请用 `XnEntry_DeriveDepth`。
    double      lengthFactor;  ///< 自动长度系数（× 刀具半径 R；仅 `length` <= 0 时生效）
    double      rampAngleDeg;  ///< 斜坡倾角 α（度；3–10；仅 `XN_ENTRY_RAMP` 有效）
    double      helixFactor;   ///< 螺旋半径系数（× R；ρ = 系数·R；1.2–2.0）
    double      helixPitch;    ///< 螺旋螺距（mm/圈；<= 0 表示按 `stepDown` 自动取）
    double      stepDown;      ///< 名义切深（mm；<= 0 表示未知，跳过切深比例校验）
    double      arcAngleDeg;   ///< 圆弧进刀的弧角 ψ（度；90–180；仅 `XN_ENTRY_ARC` 有效）
    double      arcRadius;     ///< 圆弧进刀半径（mm；<= 0 表示按刀具半径取）
    double      maxAxisTiltDeg;///< 进刀段允许的刀轴夹角（度；五轴约束，默认 30）
    double      maxGrowFactor; ///< 产出膨胀预算（× 输入 Move 数；<= 0 表示不限）
    XnVec3      entryDir;      ///< 进刀的水平方向（垂直于刀轴；`hasEntryDir` 时有效）
} XnEntryOpts;

/**
 * @brief 填入进退刀选项的默认值。[STABLE]
 * @param[out] opts 接收默认选项（写入后 `opts->structSize` 为 `sizeof(XnEntryOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为空。
 * @note 默认值：方式为斜坡（`XN_ENTRY_RAMP`）、倾角 5°、螺旋半径系数 1.5、
 *       圆弧弧角 90°、自动长度系数 2.0、刀轴夹角上限 30°、膨胀预算 1.5×、
 *       **不允许**降级。
 * @note 调用方改写选项时**保持 `opts->structSize` 不变**——它标识结构体布局，
 *       只在结构体尾部追加字段、随引擎版本递增时才变。
 */
XnStatus XnEntry_Default(XnEntryOpts* opts);

/**
 * @brief 构造进刀段与退刀段并写出新流。[STABLE]
 * @param[in]  opts  进退刀选项（`opts->structSize` 必须为 `sizeof(XnEntryOpts)`）。
 * @param[in]  tool  刀具几何（提供半径、刀刃类型与单齿进给上限；不可空）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败分类（可空；本入口**总是**写入它：成功且无降级
 *                    时为 `XN_ENTRY_FAULT_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）。
 * @retval XN_BAD_PARAM `opts` 的**任一浮点字段非有限**（NaN/±Inf）：
 *              `length` / `lengthFactor` / `rampAngleDeg` / `helixFactor` /
 *              `helixPitch` / `stepDown` / `arcAngleDeg` / `arcRadius` /
 *              `maxAxisTiltDeg` / `maxGrowFactor` / `entryDir` 的三分量。
 * @retval XN_BAD_PARAM `tool` 的**被本入口读取的浮点字段非有限**（NaN/±Inf）：
 *              `dia` / `cornerR` / `wearR`（刀具有效半径）/ `maxFz`（斜坡角上限）。
 * @retval XN_MOTION_LEAD_INFEASIBLE 进刀构造不可行（原因见 `fault`）。
 * @retval XN_OVERFLOW 产出膨胀超出 `opts->maxGrowFactor` 预算。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **切深与刀轴夹角约束**：进刀在材料中的瞬时切深不得超过名义切深的
 *       50%（螺旋进刀的每圈下沉量即该切深，插入进刀的即下插深度）；进刀段
 *       内的刀轴夹角不得超过 `opts->maxAxisTiltDeg`（五轴默认 30°）——刀轴在
 *       进刀中突变是五轴撞刀的高频来源。
 * @note **只读输入、只写输出**：输入流不被改写，故失败**不会留下半改的 IR**；
 *       但输出流可能已含部分 Move，调用方须按 Arena 整体回滚纪律丢弃它。
 * @note **切块划分**：以 `XN_LINK_CUT` 标记切分；流中无标记时整条流为一个
 *       切块。每个切块的切削主体（`kind` 不属 `XN_MOVE_RAPID` 与
 *       `XN_MOVE_DWELL` 的连续区间）之前插入进刀段、之后插入退刀段；纯快移
 *       切块不加进退刀。
 * @note **进刀段的 IR 形态**：`XN_ENTRY_PLUNGE` 与 `XN_ENTRY_RAMP` 产出
 *       一条 `XN_MOVE_LEAD_IN`；`XN_ENTRY_HELIX` 产出一条 `XN_MOVE_HELIX`；
 *       `XN_ENTRY_ARC` 产出一条 `XN_MOVE_ARC`。三者的 `pt` 均为切削主体的
 *       首点，其**起点**是本层算出的接近点 A；本层同时产出到达 A 的那条
 *       `XN_MOVE_RAPID`（接近快移）——连刀层负责把它改写为安全三段式，故 A
 *       在 IR 中始终可读（它是切块首条 Move 的 `pt`）。
 * @note **退刀段的 IR 形态**：与进刀段同构，`kind` 取 `XN_MOVE_LEAD_OUT`；但
 *       **几何是"进刀位移向量的镜像平移"（单条直线）**——退刀的位移 = 进刀的位移
 *       （A − P0），施于切削主体的末点 Pc（E = Pc + (A − P0)）⇒ **不是**进刀路径
 *       的**形状镜像** ⇒ **圆弧进刀的退刀因此是直线**（进是"直线 + 平面弧"两段，
 *       退是一条直线 ⇒ 进/退**不对称**；《23 篇》D-92 缺口⑤）。
 * @note **退刀几何的确定行为与下一版候选**（D-92 缺口⑤）：本版本的退刀形状**已
 *       确定**为上述"单条直线的位移镜像"，**不随进刀方式而变**（不改几何形状是
 *       D-92 的裁决：形状镜像要求"主体末端刀轴姿态与进刀末端**共面且同向**"，
 *       一般**无解** ⇒ 强行实现只能是"假镜像"，比直线更危险）。下一版候选修法是
 *       "弧 + 直线**逆序回退**"（形状镜像），其**可构造性前提**同上；前提不成立
 *       时**不构造**（而不是退化近似）。"退刀直线与工件是否干涉"属 Sim 层的
 *       干涉判定，**不是**本层的职责。
 * @note 圆弧与螺旋进刀要求刀轴**平行于某机床基准轴**（弧平面须可由
 *       `XN_ARC_XY` / `XN_ARC_XZ` / `XN_ARC_YZ` 表达），否则返回
 *       `XN_MOTION_LEAD_INFEASIBLE` 且 `fault` 为 `XN_ENTRY_FAULT_PLANE`。
 */
XnStatus XnEntry_Build(const XnEntryOpts* opts, const XnTool* tool,
                        const XnToolpath* in, XnToolpath* out, XnEntryFault* fault);

/**
 * @brief 计算进退刀段的路径长度（与刀具半径的关系由本入口裁定）。[STABLE]
 * @param[in]  opts   进退刀选项（`opts->structSize` 必须为 `sizeof(XnEntryOpts)`）。
 * @param[in]  tool   刀具几何（提供半径与单齿进给上限；不可空）。
 * @param[in]  depth  进刀的轴向深度（mm；必须 > 0；**必须**等于
 *                    `XnEntry_DeriveDepth(opts, tool, &d)` 的返回值 `d`——见下方
 *                    "调用方义务"）。
 * @param[out] length 接收进刀段路径长度（mm）。
 * @param[out] fault  接收失败分类（可空；本入口**总是**写入它：成功且无降级
 *                    时为 `XN_ENTRY_FAULT_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`depth` <= 0）。
 * @retval XN_BAD_PARAM `depth` **非有限**（NaN/±Inf）。
 * @retval XN_BAD_PARAM `opts` 的**任一浮点字段非有限**（NaN/±Inf）：
 *              `length` / `lengthFactor` / `rampAngleDeg` / `helixFactor` /
 *              `helixPitch` / `stepDown` / `arcAngleDeg` / `arcRadius` /
 *              `maxAxisTiltDeg` / `maxGrowFactor` / `entryDir` 的三分量。
 * @retval XN_BAD_PARAM `tool` 的**被本入口读取的浮点字段非有限**（NaN/±Inf）：
 *              `dia` / `cornerR` / `wearR`（刀具有效半径）/ `maxFz`（斜坡角上限）。
 * @retval XN_MOTION_LEAD_INFEASIBLE 构造不可行（原因见 `fault`）。
 * @note 长度口径：`XN_ENTRY_PLUNGE` 为 `depth`；`XN_ENTRY_RAMP` 为
 *       `depth / sin α`；`XN_ENTRY_HELIX` 为整圈数下的螺旋弧长
 *       `N·sqrt((2πρ)² + p²)`；`XN_ENTRY_ARC` 为**两段式实际路径长之和**
 *       `depth + R_arc·ψ`（ψ 以**弧度**计，等价于 `(ψ/360)·2π·R_arc` 的弧长再加
 *       下切段）。
 * @note **2026-10-20 订正**（负责人裁决 D-79）：`XN_ENTRY_ARC` 的长度原写为
 *       `sqrt(((ψ/360)·2π·R_arc)² + depth²)`（**斜边式**），出自"单条复合路径"
 *       （XY 圆弧 + Z 下降）的旧设想；而进刀已落成"下切直线 + 平面圆弧"**两段**
 *       ⇒ 实际路径长是**两段之和**。斜边式**系统性偏小**——低估路径长是**不安全**
 *       的方向（该数进入工时估算与碰撞路径长度），故订正为上式的两段之和。
 *       （`XN_ENTRY_HELIX` 的口径**不变**：螺旋是单条连续路径 ⇒ 其
 *       `N·sqrt((2πρ)² + p²)` 是**真实螺旋弧长**，不是近似。）
 * @note **与刀具半径的关系**：`XN_ENTRY_HELIX` 的 ρ = `opts->helixFactor`·R 且
 *       必须不小于 1.2·R（否则外圈先切硬料）；`XN_ENTRY_RAMP` 的倾角上限为
 *       `2·arctan(tool->maxFz / 2R)`（刀刃被"犁"而非"切"）；其余方式的长度与
 *       半径无线性关系。
 * @note **调用方义务**（负责人裁决 D-92，缺口⑥）：`depth` 入参**必须**等于
 *       `XnEntry_DeriveDepth(opts, tool, &d)` 的返回值 `d`（同一 `opts`/`tool`）。
 *       `XnEntry_DeriveDepth` 与 `XnEntry_Build` 的产出深度**同源**（实现内唯一
 *       真源）⇒ 按此调用即**自洽**；否则**预估与实际会错向**——该预估值进入
 *       **工时估算**与**碰撞路径长度**，真实后果是**过切/欠切**。
 * @note 本入口只回答"要多长"，**不回答"装不装得下"**——可用空间是几何事实，
 *       由 `XnEntry_Build` 在拿到实际点位后判定。
 */
XnStatus XnEntry_LeadLength(const XnEntryOpts* opts, const XnTool* tool,
                             double depth, double* length, XnEntryFault* fault);

/**
 * @brief 派生进刀的**轴向深度**（与 `XnEntry_Build` 的产出深度**同源**）。[STABLE]
 * @param[in]  opts     进退刀选项（`opts->structSize` 必须为 `sizeof(XnEntryOpts)`）。
 * @param[in]  tool     刀具几何（提供有效半径；不可空）。
 * @param[out] outDepth 接收进刀的轴向深度（mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**任一浮点字段非有限**（NaN/±Inf）：
 *              `length` / `lengthFactor` / `rampAngleDeg` / `helixFactor` /
 *              `helixPitch` / `stepDown` / `arcAngleDeg` / `arcRadius` /
 *              `maxAxisTiltDeg` / `maxGrowFactor` / `entryDir` 的三分量。
 * @retval XN_BAD_PARAM `tool` 的**被本入口读取的浮点字段非有限**（NaN/±Inf）：
 *              `dia` / `cornerR` / `wearR`（刀具有效半径）。本入口**不读**
 *              `maxFz`（斜坡域）⇒ 该字段非有限**不**被本入口拒绝。
 * @retval XN_MOTION_LEAD_INFEASIBLE 派生不出正深度（`opts->length` 与
 *         `lengthFactor`·R 均非正 ⇒ 进退刀构造不可行；与 `XnEntry_Build` 的
 *         `XN_ENTRY_FAULT_LENGTH` 同一条件）。
 * @note **本入口是"进刀深度"的唯一真源**：`XnEntry_Build` 的产出深度与本入口的
 *       返回值由**同一个内部派生函数**给出 ⇒ 对同一组 `opts`/`tool`，两者**逐位
 *       相等**（同源；《23 篇》D-92 缺口⑥ 的关闭条件）。
 * @note **口径**：`opts->length` > 0 时取之，否则取 `lengthFactor`·R（刀具的有效
 *       半径）；再**按进刀方式**折算为**轴向深度**——`XN_ENTRY_RAMP` 的 `length`
 *       是**斜坡路径长**（非轴向量）⇒ 轴向深度 = 路径长·sin α；`XN_ENTRY_PLUNGE` /
 *       `XN_ENTRY_HELIX` / `XN_ENTRY_ARC` 的 `length` **就是**轴向深度。
 * @note `XN_ENTRY_NONE`（不构造进退刀）返回 0（与 `XnEntry_LeadLength` 同口径）。
 * @note **失败不改写调用方出参**：非 `XN_OK` 时 `*outDepth` **保持原值**。
 * @note 本入口**不**复核刀具的切削能力（斜坡角上限、螺旋半径下限等）——那些是
 *       `XnEntry_Build` 的可行性判定，不影响深度的派生。
 */
XnStatus XnEntry_DeriveDepth(const XnEntryOpts* opts, const XnTool* tool,
                             double* outDepth);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MOTION_ENTRY_H */
