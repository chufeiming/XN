/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Singular.h
 *  模块:   ik（L8 机床运动学） / ik（奇异性检测与处置）
 *  职责:   奇异成因判别、锁死轴位掩码、奇异距离度量与退化处置
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **奇异是"解不唯一"而不是"解不存在"**。当刀轴与某旋转关节轴共线时，
 *      该关节绕自身转不改变任何几何量，其角不唯一——正确行为是**固定该轴、
 *      沿用上一刀位的值**并保持连续，而不是报错。把奇异当异常会拒掉大量
 *      本可加工的刀位（研究资料 §4.1：IK 解不唯一是常态而非例外）。
 *
 *      **为什么本层不能自己给锁死轴挑一个值**：若本层取一个"看起来合理"的
 *      角度（如 0），该值与控制器实际保持的值必然不同，于是该轴角速度出现
 *      **瞬时跳变**；而这个跳变在 NC 程序里**看不见**（NC 只写角度、不写
 *      角速度），只会在机床上表现为莫名的抖动甚至撞刀。故本层的义务止于
 *      **报告"哪根轴该保持"**，具体数值由上游沿用上一刀位给出。
 *
 *      **奇异距离是一等实数输出，不是"是否奇异"的布尔量**。它度量"当前刀轴
 *      距最近奇异位形还有多远"（以刀轴转角的度数计）：值越大越安全。避奇只能
 *      告诉你"此处危险"，离奇（主动把刀路推离奇异面）要告诉你"往哪边走更
 *      安全"——后者才可能进刀路优化器。
 *
 *      **掩码是 L8 自己的产物，但冻结的 `XnIkResult` 装不下它**：多轴同时
 *      锁死时调用方无法区分是哪几根轴，只能"全部固定"，那会把没锁的轴也
 *      钉死。故本头定义位掩码并由 `Inverse.h` 的明细结果承载；是否把字段
 *      追加进 `XnIkResult` 属上层裁决事项（本层不私改已冻结的头）。
 *
 *      **非有限浮点入参一律拒**（D-94 结构体承载浮点审计；D-123 ⑦ 补记）：
 *      ① `XnSingular_Detect` 读**刀轴**三分量 ⇒ 非有限 ⇒ `XN_BAD_PARAM`，
 *      失败时 `cause` / `lockedMask` / `lockedAxis` / `singDist` **逐字节
 *      未改写**；它读的链取自**机床句柄**（建机期已逐字段校验）⇒ 本入口
 *      **不重复校验**；
 *      ② `XnSingular_Distance` 读**刀轴**三分量与**调用方给的链**里旋转关节
 *      的零位轴 `dir` 三分量 ⇒ 非有限 ⇒ `XN_BAD_PARAM`，失败时 `*outDeg`
 *      **逐字节未改写**。⚠️ 链是**调用方**给的 ⇒ "建机期已校验"这条推理
 *      **对它不成立** ⇒ 必须由本入口自己守；
 *      ③ `XnSingular_Resolve` 读 `prevJoints[]` 的**前 `nPrev` 个元素** ⇒
 *      逐元素非有限 ⇒ `XN_BAD_PARAM`，失败时 `joints[]` **逐字节未改写**。
 *      **只报错、绝不修正**（不夹 0、不换缺省）；`XN_IK_SINGULAR_DIST_NA`
 *      （−1.0）与 90.0 都是**合法返回值**，不与非有限判据冲突。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine、ik/ik
 *  导出:   XnIkLockedMask、XN_IK_LOCK_BIT、XN_IK_SINGULAR_SIN_TOL、
 *          XN_IK_SINGULAR_DIST_NA、XnSingularCause、XnSingularReport、
 *          XnSingular_Detect、XnSingular_Distance、XnSingular_Resolve
 *  不变量: 掩码的每一位对应一个**链内关节号**（与 `XnIkOpts.lockAxis` 同一
 *          编号空间）；单轴锁死不改变 `XnStatus`；≥2 轴锁死返回
 *          `XN_MACH_AXIS_LOCK`；奇异距离恒非负（不适用时取
 *          `XN_IK_SINGULAR_DIST_NA`）
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  D-123 ⑦：补**非有限浮点入参**的 `@note`（三个入口各自
 *                    读取的浮点字段与处置；字段清单与实现一致）——**只补注释**，
 *                    零 ABI 变化（未动任何字段 / 类型 / 签名）。
 *      2026-10-19  rev1  初版（阶段一：L8 奇异性子契约冻结）
 *============================================================================*/
#ifndef XN_IK_SINGULAR_H
#define XN_IK_SINGULAR_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Core/Handle.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/IK/IK.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 锁死轴位掩码（bit j = 链内关节 j 被锁死；与 `XnIkOpts.lockAxis` 同一编号空间）[STABLE]
typedef int32_t XnIkLockedMask;

/// 取锁死掩码的第 j 位（j 为链内关节号）[STABLE]
#define XN_IK_LOCK_BIT(j)          (XN_CAST(int32_t, 1) << (j))

/// 奇异平行性判据容差（`|dot(V, dir_j)| > 1 − 该值` 即判为共线）[STABLE]
#define XN_IK_SINGULAR_SIN_TOL     1e-6

/// 奇异距离"不适用"哨兵（构型无旋转关节时返回该值）[STABLE]
#define XN_IK_SINGULAR_DIST_NA     (-1.0)

/// 奇异性成因分类 [STABLE]
///
/// @note **「≥2 根轴同时锁死 ⇒ 该构型禁止运动」的计数口径（0.3.0 A18 修订）**：
///       **IK 求解路径**（`XnIk_SolveDetail` / `XnIk_SolvePathDetail`）的致命计数
///       **剔除「结构性 no-op 轴」**——该旋转轴的零位轴向 ∥ 零位刀轴，**且**其后
///       每根旋转轴的零位轴向也都 ∥ 零位刀轴 ⇒ 该轴的**有效轴恒 ∥ 刀轴** ⇒ 它对
///       刀轴是**恒等 no-op**（只改刀尖、不改刀轴）⇒ 它**不占用**一个「用来满足
///       刀轴约束」的自由度 ⇒ **不计入**该计数；但它**仍如实报进 `lockedMask`**
///       （对刀轴确实不唯一 ⇒ 上游仍可沿用上一刀位的该轴值）。
/// @note **诊断路径另走一路（口径不同，不可互相代入）**：`XnSingular_Detect` 用
///       **零位轴**判据（不看位形），其计数**含全部锁死轴** ⇒ 与 IK 求解路径
///       的计数**不是同一口径**；二者返回同一个 `XN_MACH_AXIS_LOCK` 码，但触发
///       条件不同。
typedef enum XnSingularCause {
    XN_SING_NONE           = 0,  ///< 无奇异（刀轴与所有旋转轴均不共线）
    XN_SING_AXIS_COLLINEAR = 1,  ///< 刀轴与某旋转轴共线 ⇒ 该轴角不唯一
    XN_SING_DETERMINANT    = 2,  ///< 闭式解的代数判据越零（cos A / sin E / cos B）
    XN_SING_BRANCH_MERGE   = 3,  ///< 分支退化：两个候选分支重合（判别式为零）
    XN_SING_REDUNDANT      = 4   ///< ≥2 根轴同时锁死：该构型禁止运动（真失败；结构性 no-op 轴不计入）
} XnSingularCause;

/// 奇异诊断报告（版本化）[STABLE]
typedef struct XnSingularReport {
    int32_t         structSize; ///< 必须为 `sizeof(XnSingularReport)`
    XnSingularCause cause;      ///< 成因分类
    XnIkLockedMask  lockedMask; ///< 锁死轴位掩码（bit j = 链内关节 j 锁死）
    int32_t         lockedAxis; ///< 首个被锁死的链内关节号（-1 = 无锁死轴）
    double          singDist;   ///< 奇异距离（度；`XN_IK_SINGULAR_DIST_NA` = 不适用）
} XnSingularReport;

/**
 * @brief 判别奇异位形并给出锁死轴位掩码。[STABLE]
 * @param[in]  mach 机床句柄。
 * @param[in]  axis 目标刀轴（**机床系**；单位向量）。
 * @param[out] rep  接收奇异报告（`rep->structSize` 必须为 `sizeof(XnSingularReport)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_STALE_HANDLE 机床句柄悬空。
 * @retval XN_MACH_AXIS_LOCK **≥2 根轴同时锁死**：该构型禁止运动，真失败。
 *       ⚠️ **计数口径与 IK 求解路径不同**（0.3.0 A18）：本函数用**零位轴**判据
 *       （不看位形），计数**含全部锁死轴**；而 `XnIk_SolveDetail` /
 *       `XnIk_SolvePathDetail` 的致命计数**剔除「结构性 no-op 轴」**（见
 *       `XnSingularCause` 的 @note）⇒ **同一返回码在两处的触发条件不同**，
 *       调用方**不可**互相代入。
 * @note **单轴锁死不是失败**：此时返回 `XN_OK` 且 `rep->lockedMask` 非 0，
 *       由上游沿用上一刀位的该轴值保持连续（见 `XnSingular_Resolve`）。
 * @note 判据分三层：① 几何平行性（刀轴与关节零位轴共线）；② 各闭式解的
 *       代数判据（`cos A` / `sin E` / `cos B` 越零）；③ 混合构型逐轴平行性。
 * @note `axis` 必须是**机床系**的刀轴：关节零位轴 `dir` 定义在机床系，
 *       两者不在同一系里比较会得到无意义的结论。工件系刀轴须先经
 *       `PostXf.h` 的坐标变换。
 * @warning 本函数**不修改任何关节角**——它只报告"哪根轴该保持"。
 *          本层自行赋值会造成角速度瞬时跳变，且该跳变在 NC 上不可见。
 * @note **非有限浮点入参一律拒**（D-94）：`axis` 的三分量出现 NaN 或 ±Inf ⇒
 *       `XN_BAD_PARAM`，且**失败路径不改写 `rep`**（`cause` / `lockedMask` /
 *       `lockedAxis` / `singDist` 四者逐字节未改写）。**为什么**——NaN 刀轴让
 *       共线判据恒假 ⇒ 奇异位形被**静默漏报**（D-98：**漏报 = 过切**）。
 *       本入口读的链取自**机床句柄** ⇒ 建机期已逐字段校验，本层不重复校验。
 */
XnStatus XnSingular_Detect(XnHandle mach, const XnAxis* axis, XnSingularReport* rep);

/**
 * @brief 计算奇异距离：当前刀轴距最近奇异位形还有多远。[STABLE]
 * @param[in]  chain  运动链（只读借用）。
 * @param[in]  axis   刀轴（**机床系**；单位向量）。
 * @param[out] outDeg 接收奇异距离（度）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @note **定义**：对链中每根旋转关节 `j` 取 `θ_j = acos(|dot(V, dir_j)|)`（度），
 *       奇异距离 = `min_j θ_j`。刀轴与关节轴共线时 `θ_j = 0`（正是奇异处），
 *       刀轴与关节轴垂直时 `θ_j = 90°`（离奇异最远）。
 * @note **为何以"度"而非"mm"**：奇异面定义在刀轴方向空间里，用刀轴转角
 *       度量才能与"刀路怎么走"直接对应；长度量纲的奇异距离还须额外指定一个
 *       运动方向才能定义，反而引入假设。
 * @note 链中无旋转关节（如三轴构型）时返回 `XN_IK_SINGULAR_DIST_NA`——
 *       那是"不适用"，不是"距离为零"。
 * @note 本函数是**纯函数**：不读句柄、不写状态，故可用于离奇优化的内层循环。
 * @note **非有限浮点入参一律拒**（D-94）：`axis` 的三分量与**调用方给的链**里
 *       旋转关节零位轴 `dir` 的三分量出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且
 *       **失败路径不改写 `*outDeg`**（逐字节未改写）。**为什么**——NaN 的 `dir`
 *       让 `acos(|dot|)` 得 NaN，而 **NaN 与任何值的比较恒为 false** ⇒ "最小
 *       角距"**永不更新** ⇒ 报出 90.0（"离奇异最远"）的**假安全**信号
 *       （D-98：**漏报 = 过切**）。⚠️ 链由**调用方**给出 ⇒ "建机期已校验"这条
 *       推理**对本入口不成立** ⇒ 必须自己守。**不读 ⇒ 不判**：`minT` /
 *       `maxT` / `origin`（过度校验）。
 */
XnStatus XnSingular_Distance(const XnKinChain* chain, const XnAxis* axis,
                             double* outDeg);

/**
 * @brief 按奇异报告把被锁轴回填为上一刀位的值（保持角速度连续）。[STABLE]
 * @param[in]     rep        奇异报告（`rep->structSize` 须为 `sizeof(XnSingularReport)`）。
 * @param[in]     prevJoints 上一刀位的关节角（长度须 == 链内关节数）。
 * @param[in]     nPrev      `prevJoints` 的有效长度。
 * @param[in,out] joints     本刀位的关节角（就地回填被锁轴；其余轴不动）。
 * @param[in]     nJoints    `joints` 的有效长度。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或长度不匹配。
 * @note 这是"退化到可用"（而非"退化到无穷"）的唯一落点：被锁轴取上一刀位的
 *       值，该轴角速度因而连续；其余轴仍由本刀位解出。
 * @note `prevJoints` 与 `joints` 的下标是**链内关节号**（与掩码位一一对应），
 *       不是"第几根旋转轴"——这个区别在 T-T 构型上尤其要紧（旋转轴在链首）。
 * @note **非有限浮点入参一律拒**（D-94）：`prevJoints` 的**前 `nPrev` 个元素**
 *       逐元素非有限 ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `joints`**（逐字节
 *       未改写）。**为什么**——被锁轴的角**直接取自** `prevJoints[j]` ⇒ 非有限
 *       值被**原样回填**进 `joints[]` ⇒ 该轴角速度出现 NaN 跳变（NC 只写角度
 *       ⇒ 该跳变在程序里**不可见** ⇒ 现场表现为莫名抖动甚至撞刀）。
 */
XnStatus XnSingular_Resolve(const XnSingularReport* rep, const double* prevJoints,
                             int32_t nPrev, double* joints, int32_t nJoints);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IK_SINGULAR_H */
