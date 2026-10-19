/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Smooth.h
 *  模块:   motion（L7 运动合成） / smooth（刀路光顺）
 *  职责:   位置域与刀轴域的**分离**光顺契约：两套独立参数与各自的禁光顺清单
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层最重要的决定：位置与刀轴必须分开光顺**（《08 篇》§4.3）。这不是
 *      代码组织上的偏好，而是四条物理理由的合力：
 *
 *          ① **量纲不同**：`pt` 是毫米位置（受弦高公差约束），`axis` 是方向
 *             （受角度步长约束）。两套公差体系互不相通。
 *          ② **约束来源不同**：位置的约束来自表面质量（`tolSurf`），刀轴的
 *             约束来自机床平稳性（`limit.accel` 与 `maxAxisTurn`）。用同一个
 *             滤波器，必然有一方让步。
 *          ③ **耦合方向不对称**：改 `axis` 不改 `pt`（刀尖不动），但改 `axis`
 *             会改变刀身朝向与被切的材料；改 `pt` 不影响 `axis` 的合法性。
 *          ④ **物理意义相反**：球头刀在曲率峰处，`pt` 需求是**加密**（曲面
 *             精度），`axis` 需求是**减速转**（机床平稳）。联合滤波会让刀轴
 *             被点的疏密调制（密处转得多），恰好与需求相反 → 机床抖动。
 *
 *      ⇒ 契约上的落实是**结构性的**而非文档性的：本层提供两个独立入口
 *      `XnSmooth_Positions` 与 `XnSmooth_Axes`，前者**只读** `opts->pos`、
 *      后者**只读** `opts->axis`；两个入口各自改写一个量，**没有任何入口能
 *      同时改写两者**。所谓"联合滤波"在本契约下**无法表达**。
 *
 *      **明确禁止的写法**（《08 篇》§4.2）：① 分量线性插值再归一化（改变角
 *      速度分布）；② 对 `(pt, axis)` 用同一个低通滤波器；③ 按"到邻居的平均"
 *      做加权滑动平均（权重依赖遍历序，破坏 P6）。刀轴插值只允许 **Slerp**。
 *
 *      **本层不改采样密度**：加密与抽稀属 L6 的自适应离散（ADR-8）。§4.3 的
 *      球面反例说明的是**两个滤波器必须独立**，不是要求 L7 自行加密——密处的
 *      密度需求由策略在离散阶段满足，本层只保证不破坏它。
 *
 *      **不得光顺的三类点**（各自有各自的清单，位置与刀轴不同）：
 *          ① **端点**：切块的首末点。位置端点是切出的边界，刀轴端点是姿态
 *             的起止锚点。
 *          ② **拐角**：仅对位置域成立——转角超过 `maxTurnDeg` 的点是"拐角"，
 *             改写它会改变材料集合，属圆角过渡（`Corner.h`）的事。刀轴域
 *             没有"拐角"概念：轴转角由机床平稳性单独裁定。
 *          ③ **限位点**：调用方用 `XnSmoothPin` 指定（策略边界、机床限位
 *             点、干涉规避点），可分别钉住位置与刀轴。
 *      此外，**快移与停留段的邻接点一律不参与光顺**：快移期间刀轴必须保持
 *      不变（《08 篇》§2.2 R5），且快移段终点漂移会改变碰撞判定的基准。
 *
 *      **确定性（P6）**：同一输入流 + 同一选项 ⇒ 逐位一致的输出流。位置光顺
 *      是**单趟前向扫描**；刀轴光顺的插入步数由转角与步长**唯一**确定
 *      （n = ceil(θ / θ_step)），不存在遍历序依赖；短段合并**删除后不回溯**
 *      （《08 篇》§5.1，回溯会让结果依赖点序的邻接关系，破坏 P6）。
 *
 *      **失败语义**：本层**只读输入流、只写输出流**，从不改写输入流。失败时
 *      返回非 `XN_OK` 状态并通过可空的 `XnSmoothFault` 出参给出分类；输出流
 *      可能已含部分 Move，调用方按 Arena 整体回滚纪律丢弃该流。
 *
 *      **本层不提供参数描述表**：`XnParamDesc` 属 L6 的 `Strategy/Strategy.h`，
 *      而 L6 依赖 L7，L7 反向 include L6 会形成层环。⇒ L7 的参数由 L6 策略
 *      头在**组合**时统一描述，本层只提供版本化选项结构体与默认构造。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、motion/toolpath
 *  导出:   XnSmoothScope、XnSmoothPin、XnSmoothPosOpts、XnSmoothAxisOpts、
 *          XnSmoothOpts、XnSmoothFault、XN_MOTION_SMOOTH_DEGENERATE、
 *          XnSmooth_Default / _Positions / _Axes / _MergeShort
 *  不变量: 位置入口不改写 `axis`、刀轴入口不改写 `pt`；被钉住的点其对应量
 *          逐位不变；`jointValid` 恒为 0；`ARC_MORPH` 的 `pt` 与其锚点相同
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W56：补 3 个入口的"**结构体入参的浮点字段非有限 ⇒
 *                    `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，D-94 第三类
 *                    浮点入参）
 *      2026-10-19  rev1  初版（阶段二：L7 运动合成契约冻结）
 *============================================================================*/
#ifndef XN_MOTION_SMOOTH_H
#define XN_MOTION_SMOOTH_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/// L7 段失败码：光顺退化（原因分类见 `XnSmoothFault`）[STABLE]
/// @note 段内序号 2 归本头占用；L7 段内序号只追加不复用（见 `Status.h`）。
#define XN_MOTION_SMOOTH_DEGENERATE XN_MAKE_STATUS(XN_SEG_MOTION, 2)

/// 光顺钉住范围（`XnSmoothPin.scope` 的按位组合）[STABLE]
typedef enum XnSmoothScope {
    XN_SMOOTH_SCOPE_NONE = 0,  ///< 哨兵：不钉住任何量
    XN_SMOOTH_SCOPE_POS  = 1,  ///< 钉住位置（该点的 `pt` 不得被光顺改写）
    XN_SMOOTH_SCOPE_AXIS = 2,  ///< 钉住刀轴（该点的 `axis` 不得被光顺改写）
    XN_SMOOTH_SCOPE_ALL  = 3   ///< 同时钉住位置与刀轴
} XnSmoothScope;

/// 光顺钉住点（调用方指定的"不得光顺"位置）[STABLE]
typedef struct XnSmoothPin {
    int32_t index;  ///< Move 序号（0 基；须落在输入流范围内）
    int32_t scope;  ///< 钉住范围（`XnSmoothScope` 的按位组合）
} XnSmoothPin;

/// 位置光顺参数（**只被** `XnSmooth_Positions` 读取）[EVOLVING]
typedef struct XnSmoothPosOpts {
    int32_t structSize;  ///< 必须为 `sizeof(XnSmoothPosOpts)`；版本化打头
    int32_t pad0;        ///< 显式填充（保持 8 字节对齐）
    double  tolChord;    ///< 弦高公差（mm；> 0；位置改写的**硬上限**）
    double  maxTurnDeg;  ///< 可光顺的最大转角（度；超过者视为拐角，不改写）
    double  relaxFactor; ///< 角点松弛比例（× `tolChord`；0 表示只做限幅不做松弛）
} XnSmoothPosOpts;

/// 刀轴光顺参数（**只被** `XnSmooth_Axes` 读取）[EVOLVING]
typedef struct XnSmoothAxisOpts {
    int32_t structSize;      ///< 必须为 `sizeof(XnSmoothAxisOpts)`；版本化打头
    int32_t pad0;            ///< 显式填充（保持 8 字节对齐）
    double  maxStepDeg;      ///< 相邻刀轴最大转角（度；超过则插入 morph 链）
    double  morphStepDeg;    ///< morph 链的单步转角（度；> 0）
    int32_t maxMorphPerSite; ///< 单处插入的 morph 条数上限（预算护栏；0 表示不限）
    int32_t pad1;            ///< 显式填充（保持 8 字节对齐）
} XnSmoothAxisOpts;

/// 光顺选项（版本化；位置与刀轴两套参数**并列且互不引用**）[EVOLVING]
typedef struct XnSmoothOpts {
    int32_t            structSize;  ///< 必须为 `sizeof(XnSmoothOpts)`；版本化打头
    int32_t            pad0;        ///< 显式填充（保持 8 字节对齐）
    XnSmoothPosOpts    pos;         ///< 位置域参数（只被位置入口读取）
    XnSmoothAxisOpts   axis;        ///< 刀轴域参数（只被刀轴入口读取）
    const XnSmoothPin* pins;        ///< 钉住点表（借用视图；可空）
    int32_t            nPins;       ///< 钉住点数（>= 0）
    double             maxGrowFactor;///< 产出膨胀预算（× 输入 Move 数；<= 0 表示不限）
    int32_t            pad1;        ///< 显式填充（保持 8 字节对齐）
} XnSmoothOpts;

/// 光顺的失败分类（`XN_MOTION_SMOOTH_DEGENERATE` 的原因出参）[STABLE]
typedef enum XnSmoothFault {
    XN_SMOOTH_FAULT_NONE   = 0,  ///< 无失败
    XN_SMOOTH_FAULT_TURN   = 1,  ///< 转角不可解（相邻点重合或方向退化）
    XN_SMOOTH_FAULT_AXIS   = 2,  ///< 刀轴跳变跨越快移段（该处不得插 morph）
    XN_SMOOTH_FAULT_PIN    = 3,  ///< 钉住点越界或范围非法
    XN_SMOOTH_FAULT_BUDGET = 4   ///< 产出膨胀超出预算
} XnSmoothFault;

/**
 * @brief 填入光顺选项的默认值。[STABLE]
 * @param[out] opts 接收默认选项（写入后 `opts->structSize` 为 `sizeof(XnSmoothOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为空。
 * @note 默认值：位置域弦高公差 0.01 mm、可光顺最大转角 30°、松弛比例 1.0；
 *       刀轴域最大步长 1.5°（五轴精加工的工程默认）、morph 单步 1.0°、
 *       单处 morph 上限 64 条；膨胀预算 1.5×；**无钉住点**。
 *       两套默认值**各管各的**：改位置参数不影响刀轴参数，反之亦然。
 */
XnStatus XnSmooth_Default(XnSmoothOpts* opts);

/**
 * @brief 位置域光顺：改写 `pt`，**绝不改写 `axis`**。[STABLE]
 * @param[in]  opts  光顺选项（`opts->structSize` 必须为 `sizeof(XnSmoothOpts)`）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败分类（可空；本入口**总是**写入它：成功且无降级
 *                    时为 `XN_SMOOTH_FAULT_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `pos.tolChord` / `pos.maxTurnDeg` / `pos.relaxFactor` /
 *              `maxGrowFactor`。
 * @retval XN_MOTION_SMOOTH_DEGENERATE 光顺退化（原因见 `fault`）。
 * @retval XN_OVERFLOW 产出膨胀超出 `opts->maxGrowFactor` 预算。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **改写被限制在容差包络内**：被改写的点与原折线的偏差恒 ≤
 *       `opts->pos.tolChord`。包络内的差异本就在策略的容差承诺之内，故不
 *       构成"改语义"；**超出包络的改写不属于本层**（那属圆角过渡，须显式
 *       开启，见 `Corner.h`）。
 * @note **只做角点松弛**：可光顺角点沿角平分线朝弦侧移动，移动量 δ 取"使
 *       转角首次降到 `opts->pos.maxTurnDeg`"的值且不超过
 *       `opts->pos.tolChord`（`relaxFactor` 为 0 时不做松弛只做限幅）。
 *       沿角平分线的单调移动使转角单调不增，故 δ 唯一 ⇒ 结果逐位可复现。
 * @note **不得光顺的点**：切块首末点；转角超过 `maxTurnDeg` 的拐角；被
 *       `XN_SMOOTH_SCOPE_POS` 钉住的点；`XN_MOVE_RAPID` 与 `XN_MOVE_DWELL`
 *       的邻接点；圆弧类 Move（`kind` 落在 `XN_MOVE_ARC` 到 `XN_MOVE_TROCHOID`
 *       之间）上的点；进退刀段（`XN_MOVE_LEAD_IN` 与 `XN_MOVE_LEAD_OUT`）的
 *       点——进退刀的形状是刻意构造出来的，不是噪声。
 * @note **不改采样密度**：点的疏密属 L6 的自适应离散（ADR-8），本层不增删
 *       点（增删属 `XnSmooth_MergeShort`）。
 * @note **只读输入、只写输出**：输入流不被改写，失败不会留下半改的 IR。
 */
XnStatus XnSmooth_Positions(const XnSmoothOpts* opts, const XnToolpath* in,
                             XnToolpath* out, XnSmoothFault* fault);

/**
 * @brief 刀轴域光顺：插入 `XN_MOVE_ARC_MORPH` 以压低 `maxAxisTurn`。[STABLE]
 * @param[in]  opts  光顺选项（`opts->structSize` 必须为 `sizeof(XnSmoothOpts)`）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败分类（可空；本入口**总是**写入它：成功且无降级
 *                    时为 `XN_SMOOTH_FAULT_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `axis.maxStepDeg` / `axis.morphStepDeg` / `maxGrowFactor`。
 * @retval XN_MOTION_SMOOTH_DEGENERATE 光顺退化（原因见 `fault`）。
 * @retval XN_OVERFLOW 产出膨胀超出 `opts->maxGrowFactor` 预算。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **只改刀轴、绝不改 `pt`**：插入的 `XN_MOVE_ARC_MORPH` 的 `pt` 与其
 *       锚点**逐位相同**（`XN_MOVE_ARC_MORPH` 的契约是"只动 axis 不动 pt"）。
 * @note **插入判据**：相邻刀轴转角 θ 由 `atan2(|a×b|, a·b)` 求得（不用
 *       `acos`，后者在接近 0 时数值病态）；θ 超过
 *       `opts->axis.maxStepDeg` 时插入 n = ceil(θ / `opts->axis.morphStepDeg`)
 *       条 morph，轴按 **Slerp** 均匀插值。n 由 θ 与步长唯一确定 ⇒ 确定性。
 * @note **不得光顺的点**：切块首末点的刀轴；被 `XN_SMOOTH_SCOPE_AXIS` 钉住
 *       的点；`XN_MOVE_RAPID` 与 `XN_MOVE_DWELL` 的邻接点（快移期间刀轴
 *       必须保持不变，见《08 篇》§2.2 R5）。
 * @note **跨快移段的刀轴跳变不插 morph**：那属策略边界或避让跳变，本层只
 *       报告（`fault` 为 `XN_SMOOTH_FAULT_AXIS`）交调用方决策，不得用一段
 *       定向插补把快移与姿态变化混在一起——快移中转刀轴等于撞机。
 * @note **morph 的 `feed`**：沿用该处切削段的进给（> 0）。`XnMove` 的不变式
 *       要求非 `XN_MOVE_RAPID` 与 `XN_MOVE_DWELL` 的 Move 必有正进给；仿真
 *       层按契约跳过 morph 的材料去除，二者不冲突。
 */
XnStatus XnSmooth_Axes(const XnSmoothOpts* opts, const XnToolpath* in,
                        XnToolpath* out, XnSmoothFault* fault);

/**
 * @brief 短段合并：删除纯噪声的中间点（《08 篇》§5.1）。[STABLE]
 * @param[in]  opts  光顺选项（`opts->structSize` 必须为 `sizeof(XnSmoothOpts)`；
 *                   只用 `opts->pos.tolChord`）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败分类（可空；本入口**总是**写入它：成功且无降级
 *                    时为 `XN_SMOOTH_FAULT_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `pos.tolChord` / `maxGrowFactor`。
 * @retval XN_MOTION_SMOOTH_DEGENERATE 合并退化（相邻点重合或方向退化）。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **删除判据**：设两段长 a、b，内角 φ，合并后弦长 c；删除中间点的
 *       最大几何偏差 d = a·b·|sin φ| / c。**d ≤ `opts->pos.tolChord`** 且
 *       两段方向均为切削（不得跨越 `XN_MOVE_RAPID`、`XN_MOVE_LEAD_IN`、
 *       `XN_MOVE_LEAD_OUT`）时删除该中间点。
 * @note **单趟前向扫描，删除后不回溯**：回溯会让结果依赖点序的邻接关系，
 *       破坏 P6（《08 篇》§5.1）。
 * @note **顺序纪律**：合并必须排在光顺之后、限速之前——合并会改变转角集合，
 *       让光顺的参数失去意义；而限速需要知道最终的转角。
 * @note 本入口只删点，**不改任何点的坐标**。
 */
XnStatus XnSmooth_MergeShort(const XnSmoothOpts* opts, const XnToolpath* in,
                              XnToolpath* out, XnSmoothFault* fault);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MOTION_SMOOTH_H */
