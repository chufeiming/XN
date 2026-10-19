/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Link.h
 *  模块:   motion（L7 运动合成） / link（连刀与安全高度）
 *  职责:   切块之间的连接契约：安全高度体系、跨面避障与快移段的 IR 表达
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **分工：L6 决定"连什么"，L7 决定"怎么连"**。调用方给出切块计划
 *      （哪些 Move 属于哪一块、该块在哪个区域与哪一层、块间是否有壁面），
 *      本层据此把切块之间接成一条控制器能安全执行的序列。**本层不规划绕行**
 *      ——绕行是工艺决策（可能大幅增加刀具路径），属 L6 与 L11（《08 篇》§6.2）。
 *
 *      **安全高度与安全面的关系**（§6.1）：本层有两级高度，缺一不可：
 *          ① **全局安全高度** `zSafeGlobal`：抬刀段的目标 Z，默认取
 *             `max(各块 zTop) + clearance`——即"加工区域顶面之上留一个余量"。
 *             用于**刀间**与**区域间**的连接。
 *          ② **局部安全高度** `zLocal`：型腔内的逐层抬升，取
 *             `当前层顶 zTop + zLocalRise`。用于**层内**与**层间**的连接。
 *             理由是工时：型腔深且有侧壁时抬到全局高度会让快移时间成倍增加
 *             （研究资料 §2.2 的工时痛点）。默认策略即"区域内部用局部安全
 *             高度，区域之间用全局安全高度"。
 *
 *      **快移禁区**：任何 `XN_MOVE_RAPID` 的**终点** Z 不得低于它所属连接的
 *      安全高度。违反即 `XN_MOTION_LINK_FAULT`（原因分类 `XN_LINK_FAULT_HEIGHT`）。
 *      快移段的**起点**由上一段的终点决定，故抬刀组是"先竖直抬到安全高度、
 *      再水平横移、最后竖直下到接近点"三段——**不允许一条斜着的快移**，
 *      斜快移会在横移途中蹭到侧壁。
 *
 *      **跨面连接（壁面爬升）**：两块之间有壁面时（调用方在块计划中给出
 *      `hasWall` 与 `wallNormal`），水平快移改为：沿壁面法向偏移
 *      `wallClearance` 贴壁 → 抬到墙顶 → 横移 → 沿壁下降回目标接近点。
 *      该段**必须整体参与 L9 的碰撞检查**（§6.3）：刀柄在快移中的扫掠体
 *      与切削段同样可能撞夹具——"仿真里看着没事、上机撞刀"的经典原因。
 *
 *      **本层不做碰撞判定**：本层不持有零件与夹具几何，无从判定"会不会撞"。
 *      被夹具或压板阻断的情形由调用方在块计划中以 `blocked` 告知，本层
 *      **只报告不绕行**（返回 `XN_MOTION_LINK_FAULT`，原因分类
 *      `XN_LINK_FAULT_BLOCKED`）。
 *
 *      **快移段的 IR 表达**：`XN_MOVE_RAPID` + 抬刀组首条打
 *      `XN_LINK_RETRACT`（《08 篇》§2.2 R4）。`XN_LINK_CUT` 打在切块首条
 *      Move 上（R3）——**切块的权威划分是调用方给出的块计划**，标记只是它在
 *      IR 里的表现。
 *
 *      **确定性（P6）**：同一输入流 + 同一块计划 + 同一选项 ⇒ 逐位一致的输出
 *      流。本层只做**单趟前向扫描**（逐块处理，块序即计划序），不依赖哈希表
 *      迭代序，不做随机化；浮点运算顺序固定（禁 FMA 重排，编译须关
 *      `-ffast-math`）。
 *
 *      **失败语义**：本层**只读输入流、只写输出流**，从不改写输入流。失败时
 *      返回非 `XN_OK` 状态并通过可空的 `XnLinkFault` 出参给出分类；输出流
 *      可能已含部分 Move，调用方按 Arena 整体回滚纪律丢弃该流。
 *
 *      **本层不提供参数描述表**：`XnParamDesc` 属 L6 的 `Strategy/Strategy.h`，
 *      而 L6 依赖 L7，L7 反向 include L6 会形成层环。⇒ L7 的参数由 L6 策略
 *      头在**组合**时统一描述，本层只提供版本化选项结构体与默认构造。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、motion/toolpath
 *  导出:   XnLinkBlock、XnLinkPlan、XnLinkOpts、XnLinkFault、
 *          XN_MOTION_LINK_FAULT、XnLink_Default / _Connect
 *  不变量: 产出流中每个 `XN_MOVE_RAPID` 的终点 Z 不低于其连接的安全高度；
 *          抬刀组首条带 `XN_LINK_RETRACT`；切块首条带 `XN_LINK_CUT`；
 *          `jointValid` 恒为 0
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（阶段二：L7 运动合成契约冻结）
 *============================================================================*/
#ifndef XN_MOTION_LINK_H
#define XN_MOTION_LINK_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/// L7 段失败码：连刀构造不可行（原因分类见 `XnLinkFault`）[STABLE]
/// @note 段内序号 3 归本头占用；L7 段内序号只追加不复用（见 `Status.h`）。
#define XN_MOTION_LINK_FAULT XN_MAKE_STATUS(XN_SEG_MOTION, 3)

/// 切块描述（连接几何信息；由调用方按块序给出）[STABLE]
typedef struct XnLinkBlock {
    int32_t first;        ///< 该块首条 Move 在输入流中的序号（0 基）
    int32_t count;        ///< 该块的 Move 条数（> 0）
    int32_t regionId;     ///< 区域标识（相同者视为同一连通区域）
    int32_t tool;         ///< 该块所用刀号（> 0）
    int32_t hasWall;      ///< 非 0 = 与下一块之间存在壁面（按 `wallNormal` 爬升）
    int32_t blocked;      ///< 非 0 = 与下一块之间的连接被外部阻断（本层不绕行）
    XnVec3  wallNormal;   ///< 壁面法向（单位向量；`hasWall` 时有效，指向可通行侧）
    double  zTop;         ///< 该块所在层的顶面 Z（mm；局部安全高度的基准）
    double  zBottom;      ///< 该块所在层的底面 Z（mm）
    XnVec3  bbMin;        ///< 该块包围盒最小角（mm）
    XnVec3  bbMax;        ///< 该块包围盒最大角（mm）
} XnLinkBlock;

/// 切块计划（**权威的**切块划分；`XN_LINK_CUT` 标记只是它的 IR 表现）[STABLE]
typedef struct XnLinkPlan {
    const XnLinkBlock* blocks;  ///< 切块描述数组（借用视图；不可空）
    int32_t            nBlocks; ///< 切块数（> 0）
} XnLinkPlan;

/// 连刀选项（版本化）[EVOLVING]
typedef struct XnLinkOpts {
    int32_t structSize;    ///< 必须为 `sizeof(XnLinkOpts)`；版本化打头
    int32_t pad0;          ///< 显式填充（保持 8 字节对齐）
    double  zSafeGlobal;   ///< 全局安全高度 Z（mm；<= 0 表示由块计划的 zTop 推得）
    double  clearance;     ///< 安全高度之上的余量（mm）
    double  zLocalRise;    ///< 局部安全高度相对层顶的抬升量（mm）
    double  wallClearance; ///< 贴壁爬升的法向偏置（mm）
    double  maxGrowFactor; ///< 快移段膨胀预算（× 输入 Move 数；<= 0 表示不限）
    int32_t wallRamp;      ///< 非 0 = 跨面连接走壁面爬升
    int32_t markCut;       ///< 非 0 = 在切块首条 Move 上补打 `XN_LINK_CUT`
    int32_t pad1;          ///< 显式填充（保持 8 字节对齐）
} XnLinkOpts;

/// 连刀的失败分类（`XN_MOTION_LINK_FAULT` 的原因出参）[STABLE]
typedef enum XnLinkFault {
    XN_LINK_FAULT_NONE    = 0,  ///< 无失败
    XN_LINK_FAULT_PLAN    = 1,  ///< 块计划与输入流不自洽（切块未连续覆盖全流）
    XN_LINK_FAULT_HEIGHT  = 2,  ///< 安全高度不可满足（快移终点低于禁区高度）
    XN_LINK_FAULT_BLOCKED = 3,  ///< 连接被阻断（调用方告知；本层不绕行）
    XN_LINK_FAULT_BUDGET  = 4   ///< 快移段膨胀超出预算
} XnLinkFault;

/**
 * @brief 填入连刀选项的默认值。[STABLE]
 * @param[out] opts 接收默认选项（写入后 `opts->structSize` 为 `sizeof(XnLinkOpts)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为空。
 * @note 默认值：全局安全高度由块计划推得（`zSafeGlobal` = 0）、余量 2 mm、
 *       局部抬升 2 mm、贴壁偏置 1 mm、膨胀预算 1.5×、**不**走壁面爬升、
 *       **补打** `XN_LINK_CUT`。
 */
XnStatus XnLink_Default(XnLinkOpts* opts);

/**
 * @brief 按块计划把切块连接成一条可安全执行的刀路流。[STABLE]
 * @param[in]  opts  连刀选项（`opts->structSize` 必须为 `sizeof(XnLinkOpts)`）。
 * @param[in]  plan  切块计划（不可空；`nBlocks` > 0）。
 * @param[in]  in    输入刀路流（只读借用；非空）。
 * @param[out] out   输出刀路流（**必须为空流且不得与 `in` 同一指针**）。
 * @param[out] fault 接收失败分类（可空；本入口**总是**写入它：成功且无降级
 *                    时为 `XN_LINK_FAULT_NONE`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符、`out` 非空流或
 *         `out == in`、输入流含 `jointValid` 非 0 的 Move）。
 * @retval XN_MOTION_LINK_FAULT 连刀构造不可行（原因见 `fault`）。
 * @retval XN_OVERFLOW 快移段膨胀超出 `opts->maxGrowFactor` 预算。
 * @retval XN_OOM 输出流的 Arena 配额不足。
 * @note **块计划必须连续覆盖输入流**：`blocks[0].first` 须为 0，后一块的
 *       `first` 须等于前一块的 `first + count`，末块的 `first + count` 须等于
 *       输入流的 Move 总数。任一条不满足即 `XN_BAD_PARAM`（`fault` 为
 *       `XN_LINK_FAULT_PLAN`）——**静默接受错位的计划会产出错位的刀路**。
 * @note **每块之前的连接序列**：`XN_MOVE_RAPID` 竖直抬到该连接的安全高度
 *       → `XN_MOVE_RAPID` 水平横移到目标接近点正上方 → `XN_MOVE_RAPID` 竖直
 *       下到接近点。**抬刀组的第一条带 `XN_LINK_RETRACT`**；只有当当前点
 *       低于安全高度时才插入抬刀（避免零长快移）。
 * @note **接近快移由本层改写而非另加**：若切块首条 Move 本身是快移（进退刀
 *       层产出的接近快移），本层**改写**它为上述安全三段式，而不是在其前
 *       另加三段——另加会留下一条零长的重复快移。
 * @note **接近点的来源**：目标接近点取**下一块首条 Move 的 `pt`**。若该块
 *       首条是快移（进退刀层产出的接近快移），它就是接近点；若不是，接近点
 *       即该块的首个切削点。
 * @note **安全高度按连接类型选取**：同区域同刀同层 → 局部安全高度；同区域
 *       同刀不同层 → 局部安全高度（取较高一层的 `zTop`）；刀号不同 → 全局
 *       安全高度；区域不同 → 全局安全高度。
 * @note **末块之后**同样插入一段抬刀到安全高度（带 `XN_LINK_RETRACT`），
 *       保证刀路以"刀在安全面之上"结束。
 * @note **被阻断即失败不绕行**：块的 `blocked` 非 0 时返回
 *       `XN_MOTION_LINK_FAULT`（`fault` 为 `XN_LINK_FAULT_BLOCKED`）。绕行是
 *       工艺决策，属 L6 与 L11。
 * @note **只读输入、只写输出**：输入流不被改写，失败不会留下半改的 IR。
 */
XnStatus XnLink_Connect(const XnLinkOpts* opts, const XnLinkPlan* plan,
                         const XnToolpath* in, XnToolpath* out, XnLinkFault* fault);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MOTION_LINK_H */
