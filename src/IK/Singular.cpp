/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Singular.cpp
 *  模块:   ik（L8 机床运动学） / ik（奇异性检测与处置）
 *  职责:   奇异成因判别、锁死轴位掩码、奇异距离度量与退化处置
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **奇异是"解不唯一"而不是"解不存在"**。当刀轴与某旋转关节轴共线时，
 *      该关节绕自身转不改变任何几何量，其角不唯一——正确行为是**固定该轴、
 *      沿用上一刀位的值**并保持连续，而不是报错。
 *
 *      **为什么本层不能自己给锁死轴挑一个值**：若本层取一个"看起来合理"的
 *      角度（如 0），该值与控制器实际保持的值必然不同，于是该轴角速度出现
 *      **瞬时跳变**；而这个跳变在 NC 程序里**看不见**（NC 只写角度、不写
 *      角速度），只会在机床上表现为莫名的抖动甚至撞刀。故本层的义务止于
 *      **报告"哪根轴该保持"**，具体数值由上游沿用上一刀位给出——
 *      `XnSingular_Resolve` 是这条链上唯一的"回填"落点。
 *
 *      **奇异距离是一等实数输出，不是"是否奇异"的布尔量**：它度量"当前刀轴
 *      距最近奇异位形还有多远"（以刀轴转角的度数计）：值越大越安全。避奇
 *      只能告诉你"此处危险"，离奇（主动把刀路推离奇异面）要告诉你"往哪边
 *      走更安全"——后者才可能进刀路优化器。
 *
 *      **判据分两层，本文件实现的是可判定的第一层**：
 *        ① **几何平行性**（刀轴与关节**零位轴**共线）：`|dot(V, dir_j)| >
 *           1 − sinTol`。这是本文件实现的判据（`XnSingular_Detect`）。
 *        ② **位形感知的有效轴**（关节在**当前位形**下的实际轴向与刀轴共线）：
 *           求解器（`Inverse.cpp`）用这一层判"该轴角是否真的不唯一"，因为
 *           链连乘下**次侧旋转轴**的零位轴会被基座轴的旋转带动——用零位轴
 *           判会把次侧轴**误报**为锁死。两者差异已登记为契约缺口 ⑧。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① `XnSingular_Detect` 的入参只有"机床句柄 + 刀轴"，**没有关节角**，
 *         故只能用**零位轴**判共线：这是接口所限，不是判据偷懒（更精确的
 *         位形感知判据由求解器内部使用）。
 *      ② 冻结头未给 L8 段（`XN_SEG_IK`）定义任何错误码，故本层只能借用既有
 *         段码：`XN_MACH_AXIS_LOCK`（≥2 轴锁死）、`XN_BAD_PARAM`（入参非法）。
 *         **如实陈述（L8 至今无自有段码）**：L8 段**没有任何自有命名码** ⇒ 本层
 *         **借用 MACHINE 段的 `XN_MACH_AXIS_LOCK`** ⇒ **宿主看到的段号是 L3、不是 L8**
 *         ⇒ 宿主**不能**据返回码判「问题来自 L8」。
 *         **为什么这样借**：01 篇 §6.5「错误码归属 = 实际发出阶段」对**本层**不可用
 *         （本层是发出方却无自有段）⇒ 借既有段的码是当前**唯一不新增契约**的选择；
 *         **代价**就是上面那句「段号与发出层不一致」。
 *         ★ 订正（2026-10-23，W243；台账条目待登记）：原注记把「段码缺失已登记」
 *         指向 `Status.h` 里的一个**并不存在**的位置（改前全仓「段码表」仅此一处
 *         命中）⇒ 该**悬挂指针已删除**，改为上面这段如实陈述。**是否给 L8 追加
 *         自有码**属**待裁项** ⇒ 本文件**不自行拍板**、本波**不新增段码**。
 *
 *      **非有限浮点入参（D-88 / D-64 全树审计；rev2 已兑现，rev3 补齐）**：
 *      ① `XnSingular_Distance` 的 `axis`（刀轴）三分量须有限；②
 *      `XnSingular_Resolve` 的 `prevJoints[]` **逐元素**须有限；③
 *      **rev3 补齐** `XnSingular_Detect` 的 `axis` 三分量（**rev2 漏了它** ⇒
 *      NaN 刀轴让共线判据恒假 ⇒ 奇异位形被**静默漏报**）。非有限 ⇒
 *      `XN_BAD_PARAM`。**为什么**——NaN 与任何值的比较恒为 false ⇒ NaN 刀轴
 *      穿过 `acos(|dot|)` 得 NaN 奇异距离（而"距离恒非负"的不变量随即失效，
 *      离奇优化器会拿 NaN 参与比较）；NaN 上一刀位角则被**原样回填**进
 *      `joints[]` ⇒ 被锁轴角速度出现 NaN 跳变（NC 只写角度、不写角速度 ⇒ 该
 *      跳变在程序里**不可见** ⇒ 现场表现为莫名抖动甚至撞刀）。
 *      **实测**（W48 离屏探针，修复前）：两入口对 NaN / ±Inf 一律返回 `XN_OK`
 *      且出参被改写。**处置**——只补校验、只报错，**绝不修正**（不夹 0、不换缺
 *      省：那属"自动修正"，`00 篇` §3.3 禁）；校验在落笔之前 ⇒ **失败路径不
 *      改写调用方出参**（哨兵 0x5A5A5A5A 实测未被改写）；**合法入参逐位不变**。
 *      **校验口径**：只管**本入口读取的浮点入参**。`XnSingular_Detect` 的链取自
 *      **机床句柄**（机床自有数据，由机床层在创建时校验 ⇒ 本层不重复校验）；
 *      ⚠️ **但 `XnSingular_Distance` 的链由**调用方**给出**（`const XnKinChain*`
 *      入参）⇒ "建机期已校验"这条推理**对它不成立** ⇒ 它读到的关节零位轴
 *      **必须由本入口自己拒**（rev4，见下）。`XnSingularReport.singDist` 不被
 *      本层读取（它由 `XnSingular_Detect` 产出、只随报告携带），故不纳入。
 *
 *      **rev4：`XnSingular_Distance` 的链侧守卫（W86 P0）**——本入口读旋转关节
 *      的零位轴 `dir`（三分量）⇒ 非有限 ⇒ `XN_BAD_PARAM`，**失败不改写
 *      `*outDeg`**。**为什么**——改前实测（W84 离屏探针）：`joints[0].dir.x = NaN`
 *      ⇒ `AxisAngleDegAbs` 得 NaN ⇒ **`NaN < best` 恒为 false**（NaN 与任何值
 *      的比较恒假）⇒ "最小角距"**永不更新** ⇒ `*outDeg` 停在初值 **90.0** ⇒
 *      报出"**离奇异最远**"的**假安全**信号（D-98：**漏报 = 过切**）。**处置**——
 *      只报错、**绝不修正**；校验在**任何落笔之前** ⇒ 失败路径不改写出参；合法
 *      入参逐位不变。**口径**：只判本入口**实际读取**的字段（旋转关节 `dir` 的
 *      三分量）；`minT` / `maxT` / `origin` 本入口不读 ⇒ 不判（过度校验）。
 *      另补**链关节数越界**守卫（`nJoints` 由调用方给出 ⇒ 越界会越界读
 *      `joints[6]`）——判在**任何遍历之前**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine、ik/ik、
 *           ik/singular
 *  导出:   XnSingular_Detect、XnSingular_Distance、XnSingular_Resolve
 *           （`XnIkLockedMask`、`XN_IK_LOCK_BIT`、`XN_IK_SINGULAR_SIN_TOL`、
 *             `XN_IK_SINGULAR_DIST_NA`、`XnSingularCause`、`XnSingularReport`
 *             为冻结头中的类型与宏，实现在头里）
 *  不变量: 掩码的每一位对应一个**链内关节号**（与 `XnIkOpts.lockAxis` 同一
 *          编号空间）；单轴锁死不改变 `XnStatus`；≥2 轴锁死返回
 *          `XN_MACH_AXIS_LOCK`；奇异距离恒非负（不适用时取
 *          `XN_IK_SINGULAR_DIST_NA`）
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe；`XnSingular_Distance`
 *          是纯函数，可用于离奇优化的内层循环）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev5  W210：补 `XnSingular_Distance` 的**关节类型枚举值域守卫**——
 *                    `chain->joints[j].type` 是**宿主可写**的公共枚举字段（链由
 *                    **调用方**给出）⇒ 域外取值**一读即 UB**（D-109 ③）⇒ 本入口
 *                    在**任何读取之前**按位取值（`sEnumRaw`）并判域，域外 ⇒
 *                    `XN_BAD_PARAM`（**只报错、绝不修正**）；置于**任何落笔之前**
 *                    ⇒ 失败时 `*outDeg` 逐字节未改写；合法入参逐位不变。
 *                    **零 ABI**（未动公共头）；**既有守卫的行为一字未动**。
 *      2026-10-20  rev4  W86 P0（D-94 / D-123）：`XnSingular_Distance` 补**链侧**
 *                    关节零位轴 `dir` 的非有限守卫——非有限 ⇒ `XN_BAD_PARAM`；
 *                    失败时 `*outDeg` 逐字节未改写（哨兵实测）；合法入参逐位不变。
 *                    另补**链关节数越界**守卫（`nJoints > 6` ⇒ 越界读 `joints[6]`）。
 *      2026-10-19  rev1  初版（L8 运动学实现组：奇异判别 / 奇异距离 / 锁轴回填）
 *      2026-10-20  rev3  D-88（W81 组）：补 `XnSingular_Detect` 的**刀轴三分量**
 *                    非有限守卫——NaN / ±Inf ⇒ `XN_BAD_PARAM`；失败时出参
 *                    （`cause` / `lockedMask` / `lockedAxis` / `singDist`）逐字节
 *                    未改写（哨兵实测）；合法入参逐位不变。
 *      2026-10-20  rev2  D-88：奇异距离与锁轴回填拒非有限浮点入参
 *                    （`XN_BAD_PARAM`；失败不改写出参；合法入参逐位不变）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/IK/IK.h"
#include "XN/IK/Singular.h"

#include <cmath>
#include <string.h>

namespace xn_ik {

// ── 层内共享内核（定义在 `Inverse.cpp`；本 TU 只声明，不重复实现）──────────
//
// **只有一份实现**是这里的要点：奇异距离与锁死判据若在两个 TU 各写一遍，
// 两份公式迟早分叉，而分叉的后果是"求解器说没锁、诊断说锁了"——最难查
// 的一类不一致。
double Dot(const XnVec3& a, const XnVec3& b);          ///< 向量点积
double AxisAngleDegAbs(const XnAxis& a, const XnAxis& b);///< 共线取锐角语义
int32_t RotJointIdx(const XnKinChain& chain, int32_t idx[3]);///< 旋转关节链内号

}  // namespace xn_ik

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// `memcpy` 只拷**对象表示**（字节），**不做**枚举转换 ⇒ 对越界值安全；形参取
// **const 引用** ⇒ 不在调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

/// 判定关节类型枚举是否合法（**按整数值判**；未登记值按参数非法处理）。
///
/// **值域集合与 `src/Machine/Machine.cpp` 的 `sValidJointType` 同一集合**
/// （LINEAR / ROTARY / MILLAR）⇒ 两处口径一致（判据集合一字未动，D-102 ①）。
bool sValidJointTypeRaw(int32_t raw)
{
    switch (raw) {
    case XN_JOINT_LINEAR:
    case XN_JOINT_ROTARY:
    case XN_JOINT_MILLAR:
        return true;
    default:
        return false;
    }
}

}  // namespace

// ── 判别奇异位形并给出锁死轴位掩码 ────────────────────────────────────────
extern "C" XnStatus XnSingular_Detect(XnHandle mach, const XnAxis* axis,
                                       XnSingularReport* rep)
{
    if (axis == nullptr || rep == nullptr) {
        return XN_BAD_PARAM;
    }
    if (rep->structSize != static_cast<int32_t>(sizeof(XnSingularReport))) {
        return XN_BAD_PARAM;
    }
    // **D-88：刀轴三分量须有限**（NaN / ±Inf ⇒ 参数值非法 ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么必须判**（与同文件 `XnSingular_Distance` 的守卫同源，但**本入口
    // 漏了它** ⇒ 改前的实测危害）：
    // ① `NaN` 刀轴穿过 `Dot` / `AxisAngleDegAbs` 得 NaN ⇒
    //    `c > 1 − sinTol` 恒为 false ⇒ **共线判据恒不成立** ⇒ 奇异位形被
    //    **静默漏报**（`cause = XN_SING_NONE`、`lockedMask = 0`、`singDist = 90`）
    //    ⇒ D-98 口径下"漏报 = 过切"（本该锁死的轴被当成可动轴 ⇒ 角速度跳变）。
    // ② `+Inf` 刀轴让 `c` 变成 Inf ⇒ `c > 1` 后被夹到 1 ⇒ 判据恒真 ⇒
    //    **误报**为共线（实测 `lockedMask = 0x2`，错轴）。
    // **处置**——只报错、**绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动
    // 修正"）；校验在**任何落笔之前**（本入口的 `rep` 只在末尾写 ⇒ 失败路径
    // **不改写调用方出参**：`cause` / `lockedMask` / `lockedAxis` / `singDist`
    // 四者均保持调用方原值）；合法入参的返回值与出参**逐位不变**。
    if (!std::isfinite(axis->x) || !std::isfinite(axis->y) || !std::isfinite(axis->z)) {
        return XN_BAD_PARAM;
    }
    XnMachine machInfo;
    const XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;                                     // 句柄悬空 ⇒ XN_STALE_HANDLE
    }
    const XnKinChain& chain = machInfo.chain;

    int32_t idx[3] = { -1, -1, -1 };
    const int32_t nRot = xn_ik::RotJointIdx(chain, idx);

    XnIkLockedMask mask = 0;
    int32_t first = -1;
    int32_t nLocked = 0;
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain.nJoints) {
            continue;
        }
        double c = xn_ik::Dot(*axis, chain.joints[j].dir);
        if (c < 0.0) {
            c = -c;
        }
        if (c > 1.0) {
            c = 1.0;
        }
        if (c > 1.0 - XN_IK_SINGULAR_SIN_TOL) {
            mask = mask | XN_IK_LOCK_BIT(j);
            ++nLocked;
            if (first < 0) {
                first = j;
            }
        }
    }
    if (nLocked >= 2) {
        return XN_MACH_AXIS_LOCK;                      // ≥2 根轴同时锁死：真失败
    }

    // 奇异距离（度）：`min_j acos(|dot(V, dir_j)|)`；无旋转关节则"不适用"
    double singDist = XN_IK_SINGULAR_DIST_NA;
    if (nRot > 0) {
        singDist = 90.0;
        for (int32_t i = 0; i < nRot; ++i) {
            const int32_t j = idx[i];
            if (j < 0 || j >= chain.nJoints) {
                continue;
            }
            const double d = xn_ik::AxisAngleDegAbs(*axis, chain.joints[j].dir);
            if (d < singDist) {
                singDist = d;
            }
        }
    }

    rep->cause = (mask != 0) ? XN_SING_AXIS_COLLINEAR : XN_SING_NONE;
    rep->lockedMask = mask;
    rep->lockedAxis = first;
    rep->singDist = singDist;
    return XN_OK;
}

// ── 计算奇异距离 ────────────────────────────────────────────────────────────
extern "C" XnStatus XnSingular_Distance(const XnKinChain* chain, const XnAxis* axis,
                                        double* outDeg)
{
    if (chain == nullptr || axis == nullptr || outDeg == nullptr) {
        return XN_BAD_PARAM;
    }
    // **D-88：刀轴三分量须有限**（NaN / ±Inf ⇒ 参数值非法 ⇒ `XN_BAD_PARAM`）。
    // 放在**任何落笔之前**（`nRot == 0` 的"不适用"分支也写 `*outDeg`）⇒ 失败
    // 路径**不改写调用方出参**（哨兵 0x5A5A5A5A 实测未被改写）。
    // **只报错、绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动修正"）。
    // 合法入参的返回值与出参**逐位不变**。
    if (!std::isfinite(axis->x) || !std::isfinite(axis->y) || !std::isfinite(axis->z)) {
        return XN_BAD_PARAM;
    }
    // **链关节数越界**（`joints[6]` 的容量）：本入口的链由**调用方**给出 ⇒
    // `nJoints` 越界会让 `RotJointIdx` 与下面的遍历**越界读** `chain.joints[]`
    // （UB）⇒ 判在**任何遍历之前**。
    if (chain->nJoints < 0 || chain->nJoints > 6) {
        return XN_BAD_PARAM;
    }
    // **枚举值域守卫（W210）**：`chain->joints[j].type` 是**公共结构 `XnJoint` 的
    // 字段**、宿主**可构造**（本入口的链由**调用方**给出 ⇒ "建机期已校验"这条
    // 推理对它**不成立**，见文件头 rev4 的同一段推理）⇒ 域外取值**一读即 UB**
    // （D-109 ③）⇒ 必须在**任何读取之前**按位取值并判域。
    // **只报错、绝不修正**（不钳位、不换缺省：`00 篇` §3.3 禁"自动修正"）。
    // 置于**任何落笔之前**（本入口唯一的落笔是末尾的 `*outDeg`）⇒ 失败路径
    // **不改写调用方出参**；合法入参的返回值与出参**逐位不变**。
    for (int32_t j = 0; j < chain->nJoints; ++j) {
        if (!sValidJointTypeRaw(sEnumRaw(chain->joints[j].type))) {
            return XN_BAD_PARAM;
        }
    }
    int32_t idx[3] = { -1, -1, -1 };
    const int32_t nRot = xn_ik::RotJointIdx(*chain, idx);
    if (nRot == 0) {
        *outDeg = XN_IK_SINGULAR_DIST_NA;              // "不适用"，不是"距离为零"
        return XN_OK;
    }
    // **D-94 / D-123：链侧关节零位轴 `dir` 须有限**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么必须判**（改前实测，W84 离屏探针）：`chain.joints[0].dir.x = NaN`
    // ⇒ `AxisAngleDegAbs` 得 NaN ⇒ **`NaN < best` 恒为 false**（NaN 与任何值的
    // 比较恒假）⇒ "最小角距"**永远不更新** ⇒ `*outDeg` 停在初值 **90.0** ⇒
    // 报出的是"**离奇异最远**"的**假安全**信号（D-98：**漏报 = 过切**——本该
    // 锁死的轴被判成可动轴 ⇒ 角速度跳变）。
    //
    // **口径**：只判本入口**实际读取**的字段——旋转关节的 `dir` 三分量
    // （`minT` / `maxT` / `origin` 本入口不读 ⇒ 不判，属过度校验）。
    // **处置**——只报错、**绝不修正**（不夹 0、不换缺省）；校验在**任何落笔之前**
    // （本入口的唯一落笔是末尾的 `*outDeg = best`）⇒ 失败路径**不改写调用方
    // 出参**（`*outDeg` 逐字节未改写，哨兵实测）；合法入参逐位不变。
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain->nJoints) {
            continue;
        }
        const XnVec3& d = chain->joints[j].dir;
        if (!std::isfinite(d.x) || !std::isfinite(d.y) || !std::isfinite(d.z)) {
            return XN_BAD_PARAM;
        }
    }
    double best = 90.0;
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain->nJoints) {
            continue;
        }
        const double d = xn_ik::AxisAngleDegAbs(*axis, chain->joints[j].dir);
        if (d < best) {
            best = d;
        }
    }
    *outDeg = best;
    return XN_OK;
}

// ── 按奇异报告把被锁轴回填为上一刀位的值 ──────────────────────────────────
extern "C" XnStatus XnSingular_Resolve(const XnSingularReport* rep, const double* prevJoints,
                                      int32_t nPrev, double* joints, int32_t nJoints)
{
    if (rep == nullptr || prevJoints == nullptr || joints == nullptr) {
        return XN_BAD_PARAM;
    }
    if (rep->structSize != static_cast<int32_t>(sizeof(XnSingularReport))) {
        return XN_BAD_PARAM;
    }
    if (nPrev < 0 || nJoints < 0) {
        return XN_BAD_PARAM;
    }
    // **D-88：上一刀位的关节角逐元素须有限**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么必须逐元素**：被锁轴的角**直接取自** `prevJoints[j]` ⇒ 非有限值
    // 被**原样回填**进 `joints[]` ⇒ 该轴角速度出现 NaN 跳变（NC 只写角度、不写
    // 角速度 ⇒ 该跳变在程序里**不可见** ⇒ 现场表现为莫名抖动甚至撞刀）。
    // 放在**回填之前** ⇒ 失败路径**不改写调用方出参**（`joints[]` 逐字节保持调
    // 用方原值，哨兵实测未被改写）；**只报错、绝不修正**（不夹 0、不换缺省：
    // `00 篇` §3.3 禁"自动修正"）；合法入参的返回值与出参**逐位不变**。
    // 遍历上界取 `nPrev`（`prevJoints` 的**声明有效长度**）⇒ 不越界读取。
    for (int32_t j = 0; j < nPrev; ++j) {
        if (!std::isfinite(prevJoints[j])) {
            return XN_BAD_PARAM;
        }
    }
    const XnIkLockedMask mask = rep->lockedMask;
    for (int32_t j = 0; j < 32; ++j) {
        if ((mask & (XN_CAST(int32_t, 1) << j)) == 0) {
            continue;
        }
        if (j >= nPrev || j >= nJoints) {
            continue;                                  // 长度不足：不越界回填
        }
        joints[j] = prevJoints[j];                     // 沿用上一刀位的值
    }
    return XN_OK;
}
