/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Corner.h
 *  模块:   motion（L7 运动合成） / corner（角点圆角过渡与角点限速）
 *  职责:   角点圆角过渡（G2/G3）的几何契约、复杂度跃迁与退化分类
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **圆角过渡是 L7 唯一的越权例外**（《08 篇》§1）：它必然改变"切到的材料
 *      集合"，故**只在调用方显式开启**（`mode` 取 `XN_CORNER_ROUND` 或
 *      `XN_CORNER_CUT`）时生效，且其几何影响须走 `XN_STRAT_GOUGE_PREDICT` 路径
 *      报告。默认（`XN_CORNER_NONE`）是角点原样保留。
 *
 *      **几何构造**（§4.1）：
 *          转角 α = angle(d_in, d_out)，切距 T = ρ·tan(α/2)，
 *          切点 T1 = P − T·d_in，T2 = P + T·d_out，
 *          圆心 O = P + (ρ / cos(α/2))·n（n 为 d_in 到 d_out 的转向法向），
 *          几何可行性 T ≤ min(len_in, len_out) / 2。
 *      产出形态：原角点 Move 被替换为三段——`P_{i-1}→T1` 的直线、**G2/G3 的
 *      圆弧 `T1→T2`**、`T2→P_{i+1}` 的直线。圆弧 Move 的 `kind` 为
 *      `XN_MOVE_ARC`，并填 `arcPlane` / `arcSense` / `center` / `radius`。
 *
 *      **两种模式**（§4.1）：`XN_CORNER_ROUND` 保圆角（平底刀的实际零件角
 *      圆角半径 = max(ρ − R, 0)——要"尖角"取 ρ = R，要"圆角"取 ρ = R + 目标
 *      圆角）；`XN_CORNER_CUT` 保尖角（保持 ρ = R，改用角点处的短下刀加降速
 *      实现，不插圆弧）。
 *
 *      **复杂度跃迁（外部调研已核验的结论，必须让调用方看见）**：角点圆角过渡
 *      在几何上等价于对刀轨折线做半径 ρ 的**等距偏移**，再取偏移曲线与原折线
 *      的交点作为切点。
 *          ① **单连通轮廓**（一条无嵌套的闭合折线，或若干互不相交的开放折
 *             线）：等距偏移曲线族可由扫描线在 **O(n log n)** 内求出全部交点。
 *          ② **带洞轮廓**（外轮廓加至少一个内孔或岛屿轮廓）：偏移曲线之间的
 *             交点检测退化为**轮廓对之间两两求交**，最坏 **O(n²)**。
 *      ⇒ **规模预警**：n 为轮廓总点数。带洞时 n ≈ 2000 已可达秒级，n > 5000
 *      时圆角过渡的耗时将超过多数工序的合理预算。调用方应在带洞大轮廓上
 *      **关闭圆角**（`XN_CORNER_NONE`）或按轮廓分块处理。
 *
 *      **退化情形**（本层分类报告，不静默降级）：
 *          ① **夹角过小**（α → 0）：T = ρ·tan(α/2) → 0，圆角退化为无操作；
 *             该点按 `maxTurnDeg` 判据不算角点，不进入本层的处理范围。
 *          ② **夹角过大**（α → π 的折返）：T → ∞，相邻段放不下 ⇒ 装不下。
 *          ③ **切距超段长**：T 超过 min(len_in, len_out)·`minSegRatio` ⇒ 装
 *             不下（典型于短段夹一个大转角）。
 *          ④ **曲率不匹配**：球头刀的零件表面不是刀心轨迹的等距面，直接套用
 *             圆角公式会在球面区域过切。正确做法是按**球面偏置后**求解（走
 *             L1 的包络计算），本层不求解球面偏置——调用方须预先按偏置算好
 *             半径填入 `radius`，否则按退化处理。
 *          ⑤ **平面不可表达**：角点所在平面不平行于任何机床基准面（一般曲面
 *             上的五轴刀路），IR 的 `XN_ARC_XY` / `XN_ARC_XZ` / `XN_ARC_YZ`
 *             表达不了该圆弧 ⇒ 不能插圆弧。
 *
 *      **确定性（P6）**：同一输入流 + 同一选项 + 同一刀具 ⇒ 逐位一致的输出
 *      流。本层只做**单趟前向扫描**（逐角点处理，角点序即点序），不依赖哈希
 *      表迭代序，不做随机化；浮点运算顺序固定（禁 FMA 重排，编译须关
 *      `-ffast-math`）。
 *
 *      **失败语义**：本层**只读输入流、只写输出流**，从不改写输入流。失败时
 *      返回非 `XN_OK` 状态并通过可空的 `XnCornerFault` 出参给出分类；输出流
 *      可能已含部分 Move，调用方按 Arena 整体回滚纪律丢弃该流。
 *
 *      **第三类浮点入参**（D-94）：`XnCornerOpts` 与 `XnTool` 里的 `double`
 *      字段藏在**结构体指针**里 ⇒ 按入口签名枚举必然漏掉 ⇒ 本层对**各入口实际
 *      读取**的浮点字段做非有限拒绝（非有限 ⇒ `XN_BAD_PARAM`），且**不自动
 *      修正**（不夹值、不换缺省、不静默忽略）。校验置于**任何落笔之前** ⇒
 *      失败时输出流仍为空流、调用方原值未改写。
 *
 *      **本层不提供参数描述表**：`XnParamDesc` 属 L6 的 `Strategy/Strategy.h`，
 *      而 L6 依赖 L7，L7 反向 include L6 会形成层环。⇒ L7 的参数由 L6 策略
 *      头在**组合**时统一描述，本层只提供版本化选项结构体与默认构造。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、tool/tool、motion/toolpath
 *  导出:   XnCornerMode、XnCornerFault、XnCornerOpts、XN_MOTION_CORNER_DEGENERATE、
 *          XnCorner_Default / _Apply / _LimitSpeed
 *  不变量: 产出流中每个圆弧 Move 的 `center`/`radius`/`arcPlane`/`arcSense`
 *          自洽；圆弧前后各有一段直线且相切；`jointValid` 恒为 0
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev3  **D-208 ②：补 `XN_MOVE_ARC_MORPH` 的定位注记**（W194 落地；
 *                    零 ABI、零行为变化）：morph 是**刀轴节点**、不是**路径顶点**
 *                    ⇒ 取邻段时**跳过**它（它**既不产生**拐角、**也不抹掉**拐角）；
 *                    圆角产出弧时，**锚在该拐角点上的** morph 随拐角移到**弧的终点**
 *                    （保持路径连续 ＋「只动 axis 不动 pt」不变式）。
 *                    ——**只改注释**：字段布局、枚举值与 ABI 一字未动。
 *      2026-10-20  rev2  **D-94 第三类浮点入参 / D-102 A 批**：补 `XnCorner_Apply`
 *                     与 `XnCorner_LimitSpeed` 的非有限浮点入参 `@retval` 与
 *                     说明（**纯注释，零 ABI**）
 *      2026-10-19  rev1  初版（阶段二：L7 运动合成契约冻结）
 *============================================================================*/
#ifndef XN_MOTION_CORNER_H
#define XN_MOTION_CORNER_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/// L7 段失败码：圆角过渡退化（原因分类见 `XnCornerFault`）[STABLE]
/// @note 段内序号 4 归本头占用；L7 段内序号只追加不复用（见 `Status.h`）。
#define XN_MOTION_CORNER_DEGENERATE XN_MAKE_STATUS(XN_SEG_MOTION, 4)

/// 角点处理模式（圆角过渡是 L7 唯一的越权例外，须显式开启）[STABLE]
typedef enum XnCornerMode {
    XN_CORNER_NONE  = 0,  ///< 不处理（角点原样保留；**默认**）
    XN_CORNER_ROUND = 1,  ///< 圆角过渡（保圆角）：插入 G2/G3 圆弧
    XN_CORNER_CUT   = 2   ///< 保尖角：保持半径等于刀具半径，改用短下刀加降速
} XnCornerMode;

/// 圆角过渡的失败分类（`XN_MOTION_CORNER_DEGENERATE` 的原因出参）[STABLE]
typedef enum XnCornerFault {
    XN_CORNER_FAULT_NONE      = 0,  ///< 无失败
    XN_CORNER_FAULT_ANGLE     = 1,  ///< 夹角过大（折返）或过小（退化为无操作）
    XN_CORNER_FAULT_LENGTH    = 2,  ///< 切距超出相邻段可让出的长度
    XN_CORNER_FAULT_CURVATURE = 3,  ///< 曲率不匹配（球面偏置未预解或平面不可表达）
    XN_CORNER_FAULT_TOOL      = 4,  ///< 刀具不适用（半径与刀刃几何冲突）
    XN_CORNER_FAULT_BUDGET    = 5   ///< 产出膨胀超出预算
} XnCornerFault;

/// 角点处理选项（版本化）[EVOLVING]
typedef struct XnCornerOpts {
    int32_t      structSize;    ///< 必须为 `sizeof(XnCornerOpts)`；版本化打头
    XnCornerMode mode;          ///< 角点处理模式
    int32_t      allowFallback; ///< 非 0 = 退化时降级（保尖角或原样保留）而非失败
    int32_t      pad0;          ///< 显式填充（保持 8 字节对齐）
    double       radius;        ///< 圆角半径 ρ（mm；<= 0 表示按 `radiusFactor`·R 取）
    double       radiusFactor;  ///< 自动半径系数（× 刀具半径 R）
    double       maxTurnDeg;    ///< 判定为角点的最小转角（度；小于者不是角点）
    double       minSegRatio;   ///< 相邻段可让出的切距占比上限（× 段长；0.5 = 各让一半）
    double       maxGrowFactor; ///< 产出膨胀预算（× 输入 Move 数；<= 0 表示不限）
    double       accelMax;      ///< 主导轴最大加速度（mm/min²；供限速用；<= 0 表示不约束）
    double       jerkMax;       ///< 加加速度上限（mm/min³；0 表示不约束）
    double       feedMinRatio;  ///< 无圆角处的进给上限占比（× 名义进给；默认 0.2；<= 0 表示不设该上限）
} XnCornerOpts;

/**
 * @brief 填入角点处理选项的默认值。[STABLE]
 * @param[out] opts 接收默认选项（写入后 `opts->structSize` 为 `sizeof(XnCornerOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为空。
 * @note 默认值：**不处理角点**（`XN_CORNER_NONE`）、半径系数 1.0（即 ρ = R，
 *       保持尖角）、角点判定阈 30°、切距占比上限 0.5、膨胀预算 1.5×、
 *       **不**降级（退化即失败）。
 */
XnStatus XnCorner_Default(XnCornerOpts* opts);

/**
 * @brief 角点圆角过渡：把折线角点替换为相切的 G2/G3 圆弧。[STABLE]
 * @param[in]  opts  角点处理选项（`opts->structSize` 必须为 `sizeof(XnCornerOpts)`）。
 * @param[in]  tool  刀具几何（提供半径与刀刃剖面；不可空）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败或降级分类（可空；本入口**总是**写入它）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）；**或本入口**读取**的
 *         任一浮点字段为 NaN / ±Inf**——`opts` 的 `radius` / `radiusFactor` /
 *         `maxTurnDeg` / `minSegRatio` / `maxGrowFactor`，`tool` 的 `dia` /
 *         `cornerR` / `wearR`（**第三类浮点入参**，D-94）。
 * @retval XN_MOTION_CORNER_DEGENERATE 圆角过渡退化（原因见 `fault`）。
 * @retval XN_OVERFLOW 产出膨胀超出 `opts->maxGrowFactor` 预算。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **越权例外**：本入口改变"切到的材料集合"，故 `mode` 为
 *       `XN_CORNER_NONE` 时**不做任何事**（逐位复制输入流）。调用方须显式
 *       开启，并自行承担几何影响（走 `XN_STRAT_GOUGE_PREDICT` 路径报告）。
 * @note **产出形态**：每个角点由三段替换——`P_{i-1}→T1` 的直线、圆弧
 *       `T1→T2`、`T2→P_{i+1}` 的直线。圆弧 Move 的 `kind` 为 `XN_MOVE_ARC`，
 *       `arcSense` 由 `d_in→d_out` 的转向决定（对应 G02/G03），`arcPlane` 为
 *       该圆弧所在平面对应的机床基准面，`center` 为圆心 O，`radius` 为 ρ。
 * @note **相切条件**（圆弧几何的自洽判据）：圆弧在 `T1` / `T2` 处分别与前 /
 *       后段直线**相切**（半径向量 ⊥ 段方向）；圆心到两段所在直线的**垂距**
 *       均等于 `radius`（⇒ 圆心 = 两条边的**偏移线**交点）；圆弧的**张角**
 *       等于拐角的转角。
 * @note **只处理折线角点**：相邻段为圆弧类 Move（`kind` 落在 `XN_MOVE_ARC` 到
 *       `XN_MOVE_TROCHOID` 之间）时，其切向取该段**在角点处**的切向（直线段取
 *       段方向；圆弧段取圆心指向端点的半径方向之垂线），但该段本身不参与
 *       "切距让出"的缩短。
 * @note **`XN_MOVE_ARC_MORPH` 不是路径顶点**：它是**刀轴节点**（只动 axis 不动 pt）
 *       ⇒ 取邻段时**跳过**它（它**既不产生**拐角、**也不抹掉**拐角）；圆角产出弧
 *       时，**锚在该拐角点上的** morph 随拐角移到**弧的终点**（保持路径连续 ＋
 *       「只动 axis 不动 pt」不变式）。
 * @note **平面限制**：圆弧必须位于平行于 `XN_ARC_XY` / `XN_ARC_XZ` /
 *       `XN_ARC_YZ` 的平面内，否则无法用机床基准面表达（退化分类
 *       `XN_CORNER_FAULT_CURVATURE`）。一般曲面上的五轴刀路因此**不能**做
 *       圆角过渡。
 * @note **球头刀**（`XN_GEOM_BALL`）：零件表面不是刀心轨迹的等距面，调用方
 *       须按球面偏置**预先算好**半径填入 `opts->radius`；未预解即按退化处理
 *       （`XN_CORNER_FAULT_CURVATURE`）。
 * @note **降级**：`opts->allowFallback` 非 0 时，退化不返回失败，而是降级为
 *       `XN_CORNER_CUT`（保尖角）或原样保留角点，**降级事实写入 `fault`**
 *       （不静默）。`allowFallback` 为 0 时任何退化都返回
 *       `XN_MOTION_CORNER_DEGENERATE`。
 * @note **第三类浮点入参一律拒绝**（D-94）：浮点藏在结构体指针里 ⇒ 按入口签名
 *       枚举必然漏掉 ⇒ 本入口**读取**的浮点字段为 NaN / ±Inf 时显式报
 *       `XN_BAD_PARAM`（**不夹值、不换缺省、不静默忽略**）；校验置于**任何落笔
 *       之前** ⇒ 失败时输出流仍为空流、调用方原值未改写。
 * @note **只读输入、只写输出**：输入流不被改写，失败不会留下半改的 IR。
 */
XnStatus XnCorner_Apply(const XnCornerOpts* opts, const XnTool* tool,
                         const XnToolpath* in, XnToolpath* out, XnCornerFault* fault);

/**
 * @brief 尖角限速：按向心加速度约束重写 `feed`（《08 篇》§5.2）。[STABLE]
 * @param[in]  opts  角点处理选项（`opts->structSize` 必须为 `sizeof(XnCornerOpts)`）。
 * @param[in]  tool  刀具几何（提供半径；无圆角处的等效曲率半径取刀具半径）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败分类（可空；本入口**总是**写入它）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）；**或本入口**读取**的
 *         任一浮点字段为 NaN / ±Inf**——`opts` 的 `accelMax` / `jerkMax` /
 *         `feedMinRatio` / `maxTurnDeg`，`tool` 的 `dia` / `cornerR` / `wearR`
 *         （**第三类浮点入参**，D-94）。
 * @retval XN_MOTION_CORNER_DEGENERATE 限速求解退化（原因见 `fault`）。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **限速口径**：有圆弧处取该圆弧半径为等效曲率半径，无圆角处取刀具
 *       半径；允许进给 v ≤ sqrt(`opts->accelMax` · ρ_c)。无圆角处另设**上限**
 *       v ≤ `opts->feedMinRatio` · 名义进给——**仅 `feedMinRatio > 0` 时生效**；
 *       `<= 0` 表示"不设该上限"（与 `opts->accelMax` / `opts->jerkMax` 的
 *       "不约束"哨兵口径一致）。该式是**上界**（尖角须降速），不是下界。
 * @note **加加速度约束**：`opts->jerkMax` > 0 时，相邻 Move 的进给差满足
 *       |Δv| / Δs ≤ `jerkMax`（Δs 为两 Move 间的路径长）。
 * @note **只降不升**：进给的重写是一次**前向传播**，只做下降不做回升——上升
 *       沿是控制器 look-ahead 的职责（《08 篇》§4.4）。因此单段结果与串行
 *       逐位一致（P6），且可按段并行。
 * @note **顺序纪律**：限速必须排在光顺与合并**之后**——限速需要知道最终的
 *       转角与等效曲率半径。
 * @note **第三类浮点入参一律拒绝**（D-94）：本入口**读取**的浮点字段为
 *       NaN / ±Inf 时显式报 `XN_BAD_PARAM`（**不夹值、不换缺省、不静默忽略**）；
 *       校验置于**任何落笔之前** ⇒ 失败时输出流仍为空流、调用方原值未改写。
 * @note 本入口**只改 `feed`**，不改 `pt`、不改 `axis`、不改 Move 的条数。
 */
XnStatus XnCorner_LimitSpeed(const XnCornerOpts* opts, const XnTool* tool,
                              const XnToolpath* in, XnToolpath* out, XnCornerFault* fault);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MOTION_CORNER_H */
