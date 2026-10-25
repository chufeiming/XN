/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Clash.h
 *  模块:   sim（L9 仿真与验证） / clash（碰撞检测：刀具 / 刀柄 / 主轴头 / 夹具）
 *  职责:   碰撞判定的组件分解、段范围取舍、姿态重建与"检了什么"的覆盖披露
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **三件不同的事，不合并成一个布尔值**（10 篇 §4）。刃口过切、刀柄干涉、
 *      主轴头碰撞的**处置完全不同**：刃口过切通常落在设计留量内，可接受；刀柄
 *      干涉不可接受；主轴头碰撞是安全事故。故本头用 `XnSimHitKind` 的四个取值
 *      分开表达，并追加 `XnSimDisposition` 把"处置等级"固化成契约——调用方拿到
 *      结果后据此决策，而不是拿到一个"有碰撞"的 bool 然后自己猜严重性。
 *
 *      **刀柄只检 RAPID / LEAD_IN / LEAD_OUT 段，这是有意的性能取舍**
 *      （10 篇 §4 关键取舍）：切削段刀柄离材料远，全程检测白白吃掉 5–10 倍
 *      时间而零收益。**代价是"切削段的刀柄碰撞检不出"——这是本头最大的漏检
 *      边界**，必须随结果一并披露（`nHolderSkipMoves` 计数 + 覆盖位
 *      `XN_CLASHCOV_HOLDER_NONCUT`），不得让调用方把"没查"读成"查过且没问题"。
 *      缓解手段在策略层：五轴策略生成后自动插一次抬刀段。
 *
 *      **未建模的东西必须如实报告，不得静默放行**（10 篇 §5）。XN 本体只建模
 *      运动链，不建模机床外形（那是机床厂商数据的职责），故主轴头包络在本头是
 *      一个**显式注入点**（`XnSimHeadEnv`）：未注入时本头**不检**主轴头，且必须
 *      在结果里写明"已跳过（外形未建模）"——这与"消毒器假绿"是同一类错误：
 *      让"没查"看起来像"查过且没问题"。
 *
 *      **五轴判定用关节角，不用笛卡尔近似**（ADR-5 / `IK.h`）：同一刀尖在不同
 *      姿态下刀柄朝向不同，只按刀轴向量摆位会漏掉真实干涉。本头消费 `XnMove`
 *      内嵌的 `a`/`b`/`c`（`XnIk_SolvePath` 的就地回填产物）；关节角缺失
 *      （`jointValid` 为 0）时，按 `IK.h` 的约定**不得沿用上一组角度**，故该
 *      Move 的 5 轴姿态判定被**跳过并计数**，而不是悄悄用 3 轴近似顶替。
 *
 *      **几何求交是注入点，不是本头的实现**：求交 / 布尔 / 加速结构一律走 XK
 *      （`depscan` D007）。本头只定义"发什么问、期待什么答"的契约
 *      （`XnSimClashQuery` / `XnSimClashAnswer` / `XnSimClashBackend`），
 *      并要求后端**保守**：宁可假阳性不可漏检。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath、ik/ik、sim/sim
 *  导出:   XnSimDisposition、XnSimClashSkip、XnSimClashSegScope、XnSimClashQuery、
 *           XnSimClashAnswer、XnSimClashQueryFn、XnSimClashBackend、XnSimHeadEnv、
 *           XnSimClashOpts、XnSimClashResult、XnSimClash_Check、
 *           XnSimClashReq、XnSim_RunClash、
 *           XnSimClash_Disposition、XnSimClash_SkipText，以及组件 / 对象 / 覆盖
 *           三组位掩码宏 `XN_CLASHCMP_*` / `XN_CLASHTGT_*` / `XN_CLASHCOV_*`
 *  不变量: 每个 hit 的 `moveIndex` 落在 `[0, XnToolpath_Count)`；
 *          覆盖位 `XN_CLASHCOV_*` 置位 ⟺ 对应检查**确实执行过**（未置位即"未检"）；
 *          检出碰撞时绝不修改刀路（只报告）
 *  线程:   ctx-confined（内部可并行只读阶段；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L9 仿真契约冻结：门面 `Sim.h` 的内部拆分之二）
 *      2026-10-25  rev2  ★ **追加**门面级碰撞接线（Q-04b / 0.6.0）：新增
 *                    `XnSimClashReq`（14 字段 / 96 B / align 8 / 隐式填充洞 0）
 *                    与 `XnSim_RunClash` ⇒ **纯追加**（既有结构体一个字段未加、
 *                    既有声明一行未改）⇒ 既有调用方**零迁移**；碰撞判定**委派**
 *                    `XnSimClash_Check`（算法唯一）⇒ 门面**零算法复制**；
 *                    失败走**两段式契约**（前置检查在前 ⇒ 失败时 `rep` 逐字节未改写）。
 *      2026-10-25  rev3  ★ **仅注记订正**（**零契约变更、零 ABI 漂移** —— ABI 快照只收
 *                    枚举值 / 字段名序 / 函数签名，**注释不进快照**）：`XnSimClashSkip` 的
 *                    **维度约定**补注（唯一存储位 `skips[4]` 是**组件**维度 ⇒ 目标维度
 *                    原因装不进 ⇒ 塞进去**会说谎**）＋ `XN_CLASHSKIP_NO_FIXTURE` 的括注
 *                    订正（原写「无夹具（未请求检夹具）」，实为「**被请求但无实体**」且
 *                    **当前无写入方** ⇒ 门面层改由 `XnSimReport.nSkipped` 如实披露，见 D-293）。
 *      2026-10-25  rev4  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                   组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：
 *                   `XnSimClash_Check` 的 `@retval` **补 `XN_NOT_IMPLEMENTED`**
 *                   （**无几何后端** ⇒ 一项都检不了 ⇒ 返回 `XN_OK` 等于宣告"检过且
 *                   干净"，那是**假绿**）。★ 本 rev **不含** rev3 的 `XnSimClashSkip`
 *                   维度约定（那一条**未触碰**）。
 *============================================================================*/
#ifndef XN_SIM_CLASH_H
#define XN_SIM_CLASH_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/Sim/Sim.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── 刀具组件位掩码（可按位或）──────────────────────────────────────────────
 * 取值与 `XnSimHitKind` 一一对应（刃口 0 / 刃侧 1 / 刀柄 2 / 主轴头 3），
 * 但语义是"**本次检查参与哪些组件**"，不是"命中了哪个部位"。
 * ------------------------------------------------------------------------ */

/** 参与刃口检测（`XnSimHitKind` 的 CUTTING_EDGE）。[STABLE] */
#define XN_CLASHCMP_EDGE    0x0001u  ///< 刃口（过切判定的主战场在材料模块）
/** 参与刃侧检测（`XnSimHitKind` 的 FLANK）。[STABLE] */
#define XN_CLASHCMP_FLANK   0x0002u  ///< 刃侧 / 刀刃圆柱面
/** 参与刀柄与夹头检测（`XnSimHitKind` 的 HOLDER）。[STABLE] */
#define XN_CLASHCMP_HOLDER  0x0004u  ///< 刀柄 / 夹头（干涉不可接受）
/** 参与主轴头检测（`XnSimHitKind` 的 SPINDLE_HEAD）。[STABLE] */
#define XN_CLASHCMP_HEAD    0x0008u  ///< 主轴头（碰撞是安全事故）
/** 全部四个组件。 [STABLE] */
#define XN_CLASHCMP_ALL     0x000Fu  ///< 刃口 + 刃侧 + 刀柄 + 主轴头

/* ── 检测对象位掩码（可按位或）──────────────────────────────────────────────
 * 取值与 `XnSimTarget` 一一对应。**四类对象分开**，因为它们的几何来源、
 * 处置等级与漏检代价都不同。
 * ------------------------------------------------------------------------ */

/** 检测对象为工件。 [STABLE] */
#define XN_CLASHTGT_WORKPIECE 0x0001u  ///< 工件（叶片 / 模具型腔 / 毛坯）
/** 检测对象为夹具。 [STABLE] */
#define XN_CLASHTGT_FIXTURE   0x0002u  ///< 夹具（虎钳 / 卡盘 / 真空吸盘）
/** 检测对象为毛坯。 [STABLE] */
#define XN_CLASHTGT_STOCK     0x0004u  ///< 毛坯（未切除部分）
/** 检测对象为刀柄与夹头。 [STABLE] */
#define XN_CLASHTGT_HOLDER    0x0008u  ///< 刀柄 / 夹头自身（刀柄撞主轴头）
/** 全部四类检测对象。 [STABLE] */
#define XN_CLASHTGT_ALL       0x000Fu  ///< 工件 + 夹具 + 毛坯 + 刀柄

/* ── 覆盖位（**"确实执行过"才置位**；未置位即"未检"，不得读作"通过"）───── */

/** 刃口与刃侧参与了本次检查。 [STABLE] */
#define XN_CLASHCOV_EDGE          0x0001u  ///< 刃口 / 刃侧已检
/** 刀柄与夹头参与了本次检查。 [STABLE] */
#define XN_CLASHCOV_HOLDER        0x0002u  ///< 刀柄 / 夹头已检
/** 主轴头参与了本次检查。 [STABLE] */
#define XN_CLASHCOV_HEAD          0x0004u  ///< 主轴头已检
/** 夹具参与了本次检查。 [STABLE] */
#define XN_CLASHCOV_FIXTURE       0x0008u  ///< 夹具已检
/** 关节角姿态可用（**全部**被检 Move 均有有效关节角）。 [STABLE] */
#define XN_CLASHCOV_JOINT         0x0010u  ///< 5 轴姿态由关节角重建（部分缺失则不置位）
/** 刀柄检测**仅覆盖非切削段**（漏检边界存在）。 [STABLE] */
#define XN_CLASHCOV_HOLDER_NONCUT 0x0020u  ///< 存在"切削段刀柄未检"的漏检边界
/** 刀柄检测覆盖**全部** Move 段（无漏检边界）。 [STABLE] */
#define XN_CLASHCOV_HOLDER_ALLSEG 0x0040u  ///< 全程检测（代价 5–10 倍时间）
/** **过切**的"高度场可判类别"参与了本次检查（刀刃包络**越出毛坯边界** / 穿出底面）。 [EVOLVING] */
#define XN_CLASHCOV_GOUGE_STOCK   0x0080u  ///< 过切（刀刃越出毛坯边界一类）已检

/// 碰撞处置等级（**三件不同的事**；不合并成一个布尔值）[STABLE]
typedef enum XnSimDisposition {
    XN_DISP_ACCEPT   = 0,  ///< 可接受（如设计留量内的刃口 / 刃侧过切）
    XN_DISP_REWORK   = 1,  ///< 须改刀路或改参数（刀柄 / 夹头干涉）
    XN_DISP_ACCIDENT = 2   ///< 事故（主轴头碰撞——安全事故）
} XnSimDisposition;

/// 跳过原因（**"没检"必须能说清为什么没检**）[STABLE]
///
///  @note **维度约定（追加说明）**：本枚举的**唯一**存储位是 `XnSimClashResult.skips[4]`，
///        其**下标是组件维度**（`XnSimHitKind`：刃口 0 / 刃侧 1 / 刀柄 2 / 主轴头 3）
///        ⇒ ⇒ **目标维度**（`XnSimTarget`：工件 / 夹具 / 毛坯 / 刀柄）的原因**装不进这里**：
///        塞进组件位**会说谎**（刃口与刀柄对工件、毛坯的检测**照做**了）。
///  @note **`XN_CLASHSKIP_NO_FIXTURE` 当前无写入方**（2026-10-25，D-293）：「夹具被请求参与
///        检测、但**无夹具实体**」这一事实由**门面层**如实披露 —— 计入 `XnSimReport.nSkipped`
///        （与「材料去除未执行」「主轴头未建模」**同款口径**），而**覆盖位
///        `XN_CLASHCOV_FIXTURE` 不置位**（覆盖位语义不变：**置位 ⟺ 确实执行过**）。
///        ⇒ ⇒ **三种情形两两可分**：「已检」＝覆盖位置位；「被请求但无实体」＝覆盖位**未置位**
///        ＋ `nSkipped` **含夹具这一项**；「未请求」＝覆盖位**未置位** ＋ `nSkipped` **不含**。
typedef enum XnSimClashSkip {
    XN_CLASHSKIP_NONE           = 0,  ///< 未跳过
    XN_CLASHSKIP_NO_MACHINE     = 1,  ///< 无机床模型（无机床无从定义主轴头与行程）
    XN_CLASHSKIP_NO_TOOL        = 2,  ///< 无刀具模型（刀柄尺寸未知）
    XN_CLASHSKIP_HEAD_UNMODELED = 3,  ///< 主轴头外形未建模（**如实报告，不静默放行**）
    XN_CLASHSKIP_NO_JOINT       = 4,  ///< 关节角缺失（`jointValid` 为 0）
    XN_CLASHSKIP_NO_FIXTURE     = 5,  ///< 无夹具实体（**被请求但无实体**；**当前无写入方** ⇒ 门面层改由 `nSkipped` 披露）
    XN_CLASHSKIP_NO_BACKEND     = 6,  ///< 无几何后端（无法判定相交）
    XN_CLASHSKIP_OTHER          = 7   ///< 其它
} XnSimClashSkip;

/// 刀柄 / 主轴头检测的段范围（**有意的性能取舍**）[STABLE]
typedef enum XnSimClashSegScope {
    XN_CLASHSEG_NONCUT = 0,  ///< 默认：仅 RAPID / LEAD_IN / LEAD_OUT 段参与
    XN_CLASHSEG_ALL     = 1   ///< 全程参与（含切削段；慢 5–10 倍，无漏检边界）
} XnSimClashSegScope;

/** 一次"组件 × 对象"求交请求（**几何后端的输入契约**）[EVOLVING]
 *
 *  @note 组件分解的取值规则（10 篇 §5①；本头把它落成可直接喂给后端的参数）：
 *
 *        | 组件   | 半径            | 长度 / 延伸         | 近端距刀尖      |
 *        |--------|-----------------|---------------------|-----------------|
 *        | 刃部   | dia/2 + wearR   | fluteLen            | 0               |
 *        | 刀柄   | shankDia/2      | 半无限（柄长未建模）| fluteToHolder   |
 *        | 夹头   | 由 taper 定     | 半无限（锥高未建模）| 刀柄末端        |
 *        | 主轴头 | 注入值          | 注入值              | standoff        |
 *
 *        **"半无限"是保守取值**：柄长与锥高在机床 / 刀具模型中均无字段
 *        （`XnTool` 只有 `fluteToHolder`），取无限长只会多报、不会漏报。
 *        磨损带 `wearR` 计入刃部半径——过切判定须按**磨损后的实际刃口**，
 *        否则新刀合格、旧刀漏报的假绿会出现在批次后半程。
 */
typedef struct XnSimClashQuery {
    int32_t      structSize;  ///< 必须为 `sizeof(XnSimClashQuery)`
    XnSimHitKind comp;        ///< 被查询的刀具组件（`XnSimHitKind` 取值）
    XnSimTarget  target;      ///< 被查询的检测对象（`XnSimTarget` 取值）
    int32_t      moveIndex;   ///< 触发本次查询的 Move 序号（**可审计性要求**）
    XnVec3       tip;         ///< 刀尖位置（工件系，mm）
    XnAxis       axis;        ///< 刀轴（工件系，单位向量）
    double       compLength;  ///< 组件沿刀轴的长度（mm；半无限时取约定上限）
    double       compRadius;  ///< 组件半径（mm）
    double       compOffset;  ///< 组件近端距刀尖的距离（mm）
    double       jointA;      ///< 第 1 个旋转关节角（度；**位置序** = 链中物理串联序的
                              ///<   第 1 个旋转关节，**非**机床轴名；`jointValid` 为 0
                              ///<   时无意义）
    double       jointB;      ///< 第 2 个旋转关节角（度；同上）
    double       jointC;      ///< 第 3 个旋转关节角（度；同上）
    int32_t      jointValid;  ///< 非 0 = 上述关节角有效（5 轴姿态由其重建）
    int32_t      pad1;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
} XnSimClashQuery;

/** 一次求交的结论（**几何后端的输出契约**）[EVOLVING] */
typedef struct XnSimClashAnswer {
    int32_t structSize;  ///< 必须为 `sizeof(XnSimClashAnswer)`
    int32_t hit;         ///< 非 0 = 相交（后端须保守：宁可假阳性不可漏检）
    XnVec3  pt;          ///< 命中位置（工件系，mm）
    double  depth;       ///< 侵入深度（mm）
} XnSimClashAnswer;

/** 碰撞查询回调（**几何能力注入点**；本头不建几何，只消费查询结论）[EVOLVING]
 *
 *  @param[in]  ctx 调用方上下文（**由调用方持有**；本层不解释其生命周期）。
 *  @param[in]  q   求交请求（只读；实现方不得修改）。
 *  @param[out] ans 接收求交结论。
 *  @return 0 表示查询成功；非 0 表示查询本身失败。
 *  @note 实现方须满足：① 坐标一律工件系；② 结果**保守**（宁可假阳性不可漏检）；
 *        ③ 不得抛出异常（核心禁异常，见 01 篇 §1.3）。
 */
typedef int32_t (*XnSimClashQueryFn)(void* ctx, const XnSimClashQuery* q,
                                     XnSimClashAnswer* ans);

/** 碰撞查询后端（**几何能力注入点**的承载结构）[EVOLVING]
 *
 *  @note 本结构**不持有任何几何数据**——它只把"怎么问"与"往哪问"两件事
 *        交出去。求交 / 布尔 / 加速结构一律走 XK（`depscan` D007），本层不
 *        重造几何能力。
 */
typedef struct XnSimClashBackend {
    int32_t           structSize;  ///< 必须为 `sizeof(XnSimClashBackend)`
    int32_t           pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnSimClashQueryFn query;       ///< 求交回调（为空即"无几何后端"）
    void*             ctx;         ///< 回调上下文（**由调用方持有**；借用视图）
} XnSimClashBackend;

/** 主轴头外形包络（**圆柱近似**；机床型号表落地前的注入点）[EVOLVING]
 *
 *  @note XN 本体只建模运动链、不建模机床外形（10 篇 §5）。该结构是"外形从
 *        哪来"的**唯一入口**：调用方不注入它，主轴头检测就是**未执行**，
 *        结果里会写明"已跳过（外形未建模）"。
 */
typedef struct XnSimHeadEnv {
    int32_t structSize;  ///< 必须为 `sizeof(XnSimHeadEnv)`
    int32_t valid;       ///< 非 0 = 下列外形有效
    double  radius;      ///< 包络半径（mm）
    double  height;      ///< 包络高度（mm；自近端沿刀轴向外量取）
    double  standoff;    ///< 刀尖参考系到包络近端的距离（mm）
} XnSimHeadEnv;

/// 碰撞检测选项（版本化）[EVOLVING]
typedef struct XnSimClashOpts {
    int32_t                 structSize;   ///< 必须为 `sizeof(XnSimClashOpts)`
    uint32_t                components;   ///< 参与检测的刀具组件位掩码（`XN_CLASHCMP_*`）
    uint32_t                targets;      ///< 检测对象位掩码（`XN_CLASHTGT_*`）
    XnSimClashSegScope      segScope;     ///< 段范围（0 = 默认非切削段；1 = 全程）
    int32_t                 skipNoJoint;  ///< 非 0 = 关节角缺失即跳过该 Move（默认 1）
    int32_t                 pad0;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double                  clearance;    ///< 最小允许间隙（mm；0 = 用夹具自带间隙）
    XnHandle                mach;         ///< 机床句柄（0 = 不读机床，见 `XN_CLASHSKIP_NO_MACHINE`）
    XnHandle                fixture;      ///< 夹具句柄（0 = 不检夹具）
    XnHandle                tool;         ///< 刀具句柄（0 = 不检刀柄 / 主轴头）
    const XnSimClashBackend* backend;     ///< 几何后端（可空 = 无法判定相交）
    const XnSimHeadEnv*     head;         ///< 主轴头外形（可空 = **已跳过主轴头**）
    XnSimHit*               hits;         ///< 命中数组（**由调用方预分配**）
    int32_t                 capHits;      ///< `hits` 容量（超出时截断并置 `truncated`）
    int32_t                 pad1;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
} XnSimClashOpts;

/** 碰撞检测结果（**含"检了什么 / 没检什么"的如实披露**）[EVOLVING]
 *
 *  @note 覆盖位语义：**置位 ⟺ 对应检查确实执行过**。未置位表示"未检"，
 *        调用方不得把它读成"检查通过"。部分覆盖（如部分 Move 缺关节角）
 *        由计数项披露，计数非零即视为**未达成全量覆盖**。
 */
typedef struct XnSimClashResult {
    int32_t         structSize;       ///< 必须为 `sizeof(XnSimClashResult)`
    XnSimFault      fault;            ///< 执行失败分类（`XnSimFault`；0 = 无失败）
    int32_t         nHits;            ///< **已写入**的命中数（非命中总数）
    int32_t         nHitsTotal;       ///< 命中总数（> `nHits` 表示被截断）
    int32_t         nEdgeHits;        ///< 刃口 / 刃侧命中数
    int32_t         nHolderHits;      ///< 刀柄 / 夹头命中数
    int32_t         nHeadHits;        ///< 主轴头命中数
    int32_t         nFixtureHits;     ///< 夹具命中数
    int32_t         nHolderSkipMoves; ///< **未做刀柄检测的 Move 数**（漏检边界规模）
    int32_t         nNoJointMoves;    ///< 关节角缺失而跳过姿态判定的 Move 数
    int32_t         nQueries;         ///< 发出的求交查询次数（性能预算口径）
    int32_t         truncated;        ///< 非 0 = 因 `capHits` 截断（结果不完整）
    uint32_t        coverage;         ///< 覆盖位掩码（`XN_CLASHCOV_*`）
    XnSimClashSkip  skips[4];         ///< 各组件的跳过原因（下标 = `XnSimHitKind` 取值）
    int32_t         pad0;             ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double          maxHolderDepth;   ///< 最大刀柄 / 夹头侵入量（mm）
    double          maxHeadDepth;     ///< 最大主轴头侵入量（mm）
} XnSimClashResult;

/**
 * @brief 对一条刀路执行碰撞检测（刀柄 / 主轴头 / 夹具）。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts 选项（`structSize` 必须为 `sizeof(XnSimClashOpts)`；可空 = 全部默认）。
 * @param[in]  tp   刀路（只读；本函数**绝不修改**刀路）。
 * @param[out] res  接收结果（`structSize` 必须为 `sizeof(XnSimClashResult)`）。
 * @return XnStatus 成功返回 `XN_OK`（**含检出碰撞**：检测成功才是成功）。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或 `opts->head` 的包络
 *         （`radius` / `height` / `standoff`）**非有限**（且 `valid != 0`）。
 * @retval XN_SIM_FAULT 执行失败（原因见 `res->fault`；几何后端查询失败
 *         ⇒ `XN_SIM_OTHER`，**后端给出非有限的深度 / 位置**亦走此路）。
 * @retval XN_SIM_CLASH_FOUND 检出碰撞（刀柄或主轴头；严重级 SERIOUS）。
 * @retval XN_NOT_IMPLEMENTED **无几何后端**（`backend` 为空或 `backend->query` 为空）
 *         ⇒ **一项都检不了**（诚实桩）：`res` **一个字节都不写** ⇒ 返回 `XN_OK`
 *         等于宣告"检过且干净"，那是**假绿**（本头文件头"消毒器假绿"同款）。
 * @note **命中不是失败**：检出碰撞时返回 `XN_SIM_CLASH_FOUND`，调用方据
 *       `res->nHolderHits` / `res->nHeadHits` 与 `XnSimClash_Disposition` 决策。
 * @note **检测流程（契约）**：① 逐 Move 分段，按 `opts->segScope` 决定本 Move
 *       是否进入刀柄 / 主轴头检测；② 摆位——3 轴用 `pt` + `axis`，5 轴用
 *       `jointValid` 的 `a`/`b`/`c` 重建姿态，关节角缺失则跳过该 Move 并计入
 *       `nNoJointMoves`；③ 组件分解（见 `XnSimClashQuery` 的表）；④ 对每个
 *       （组件 × 检测对象）发一次 `backend->query`；⑤ 命中写入 `opts->hits`，
 *       写满 `capHits` 即停并置 `truncated`。
 * @note **漏检边界（必须随结果转述）**：默认 `segScope` 为 `XN_CLASHSEG_NONCUT`，
 *       即**切削段（FEED / ARC / HELIX / TROCHOID / DRILL）的刀柄碰撞检不出**。
 *       结果里的 `nHolderSkipMoves` 给出漏检规模，覆盖位
 *       `XN_CLASHCOV_HOLDER_NONCUT` 标记该边界生效；改用 `XN_CLASHSEG_ALL`
 *       可消除该边界，代价是 5–10 倍时间。
 * @note **未建模即如实报告**：主轴头外形未注入（`opts->head` 为空）时，
 *       主轴头**不参与检测**，结果中 `skips[3]` 为 `XN_CLASHSKIP_HEAD_UNMODELED`
 *       且覆盖位 `XN_CLASHCOV_HEAD` 不置位——**不得**据此得出"主轴头无碰撞"。
 * @note **非有限 ⇒ 拒（D-94 第三类浮点入参审计）**：① 主轴头包络
 *       （`XnSimHeadEnv`）非有限 ⇒ 求交请求的 `compRadius` 是 NaN ⇒ 后端多半
 *       回"不相交" ⇒ **主轴头碰撞被静默漏检**（本层的头注：主轴头碰撞是
 *       **安全事故**）⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**；`valid == 0`
 *       ⇒ 外形未建模、该组字段**不被读** ⇒ **不判**）；② **后端答案**的深度
 *       / 位置非有限 ⇒ `depth > maxHolderDepth` 对 NaN **恒假** ⇒ 最大侵入量
 *       停在 **0.0** ⇒ **碰撞被静默隐藏**（D-98：漏报 = 过切）⇒ 按本入口既有的
 *       **"后端失败"**路径报 `XN_SIM_FAULT`（`res->fault = XN_SIM_OTHER`）
 *       ——**不**新造 `XN_BAD_PARAM`：调用方的参数没问题，是**注入的后端违约**
 *       ⇒ 报"参数非法"是**误归因**；且本入口的结果结构在进循环**之前**已被
 *       初始化 ⇒ 失败原因**必须**经 `res->fault` 披露（否则调用方拿到的是一份
 *       "0 命中 / fault=OK"的**看起来干净**的结果 = 假绿）。
 * @note 刀路生成三问（离散公差 / 残料更新 / 过切可能性）**不适用**：本函数
 *       只读刀路，不生成刀路。
 */
XnStatus XnSimClash_Check(int32_t part, const XnSimClashOpts* opts,
                          const XnToolpath* tp, XnSimClashResult* res);

/**
 * @brief 取某命中部位的处置等级。[STABLE]
 * @param[in] kind 命中部位（`XnSimHitKind` 取值）。
 * @return 对应的处置等级；刃口 / 刃侧为 `XN_DISP_ACCEPT`，刀柄为
 *         `XN_DISP_REWORK`，主轴头为 `XN_DISP_ACCIDENT`。
 * @note **这是"不合并成一个布尔值"的落点**：三个部位的处置不同，调用方必须
 *       按等级分别决策（刃口可接受、刀柄须改、主轴头是事故）。
 */
XnSimDisposition XnSimClash_Disposition(XnSimHitKind kind);

/**
 * @brief 取跳过原因的文本描述。[STABLE]
 * @param[in] skip 跳过原因（`XnSimClashSkip` 取值）。
 * @return 文本常量，恒非 NULL；未登记值返回哨兵文本 `unknown`
 *         （**该串是字面量、不是符号**）。记号为稳定 ASCII 记号，供 CI 逐字节
 *         比对与 UI 解析，不随语言环境变化。
 * @note 与 `XnStatus_Text` 同风格：诊断路径上不得再失败。
 */
const char* XnSimClash_SkipText(XnSimClashSkip skip);

/* ═══════════════════════════════════════════════════════════════════════════
 * 门面级碰撞入口（**追加式**；`XnSimClash_Check` 一个字节未改）
 * ═══════════════════════════════════════════════════════════════════════════
 *
 * **为什么落本头而不落 `Sim.h`**：`XnSimClashBackend` / `XnSimHeadEnv` /
 * `XnSimClashResult` 三者都定义在**本头**，而本头已 include `Sim.h`
 * ⇒ 本请求结构体**必须**落本头（落 `Sim.h` 会成环：Sim.h → Clash.h → Sim.h）。
 */

/** 仿真门面的**碰撞请求**（**追加式**；既有结构体一个字段未加）[EVOLVING]
 *
 *  @note **两段式失败契约**（与本仓全局纪律同款）：
 *        ① **前置检查**由门面入口自己做，判据**全部置于任何落笔之前**
 *           ⇒ 失败路径 `rep` **逐字节未改写**；
 *        ② **判定结果**委派 `XnSimClash_Check`（**本头唯一的碰撞算法**）
 *           ⇒ 命中写入 `clashHits`、覆盖位置位、`rep` 落账。
 *  @note **失败路径零改写调用方出参**：碰撞段结果先落**内部临时对象**，
 *        **成功之后**才拷给 `clashRes` ⇒ 前置检查失败时 `clashRes` 亦未被改写。
 *  @note **能力缺失 ≠ 参数错误**：无几何后端（`backend` 为空或 `backend->query`
 *        为空）⇒ `XN_NOT_IMPLEMENTED`（**一项都检不了** ⇒ 返回 `XN_OK` 等于
 *        宣告"检过且干净"，那是**假绿**）；并行档（`opts->parallel > 1`）⇒ 同款
 *        `XN_NOT_IMPLEMENTED`（门面**只有串行档**）。
 */
typedef struct XnSimClashReq {
    int32_t             structSize;    ///< 必须为 `sizeof(XnSimClashReq)`
    int32_t             part;          ///< 分区号（>= 0）
    XnHandle            op;            ///< 工序句柄（**刀具来源**；可空 = 不用工序上下文）
    const XnToolpath*   tp;            ///< 刀路（只读；本入口**绝不修改**刀路）
    XnHandle            mach;          ///< 机床句柄（可空 = 机床未建模）
    const XnSimOpts*    opts;          ///< 门面选项（可空 = 用缺省）
    XnStockModel*       stock;         ///< 残料模型（可空 = 不用）
    XnSimReport*        rep;           ///< 门面报告（**必填**；`structSize` 必须为 `sizeof(XnSimReport)`）
    const XnSimClashBackend* backend;  ///< 几何后端（**必填**；空 ⇒ `XN_NOT_IMPLEMENTED`）
    const XnSimHeadEnv* head;          ///< 主轴头外形（可空 ⇒ 主轴头**未检**，如实披露）
    XnSimHit*            clashHits;    ///< 碰撞命中缓冲（**由调用方预分配**）
    XnSimClashResult*    clashRes;     ///< 碰撞段结果（可空 = 只取汇总）
    int32_t              clashCapHits; ///< `clashHits` 的容量（条；与缓冲**互斥自洽**）
    int32_t              pad0;         ///< 显式填充（ABI 保留位）
} XnSimClashReq;

/**
 * @brief 门面级碰撞检测（刀柄 / 主轴头 / 夹具）。[EVOLVING]
 * @param[in,out] req 请求（`structSize` 必须为 `sizeof(XnSimClashReq)`）。
 * @return XnStatus 成功返回 `XN_OK`（**含检出碰撞**：检测成功才是成功）。
 * @retval XN_OK 执行完成且**未检出**碰撞（过切仍只写 `rep->nGouge`，**不改码**）。
 * @retval XN_SIM_CLASH_FOUND 检出刀柄 / 主轴头碰撞（**原样上抛**委派入口的同款码）。
 * @retval XN_SIM_FAULT 执行失败（原因见 `rep->fault`；委派入口的失败**原样上抛**）。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符、`rep` 为空或句柄跨区。
 * @retval XN_WRONG_PARTITION `op` / `mach` 属其它分区。
 * @retval XN_STALE_HANDLE 句柄悬空（**原样传播**，不归一为 `XN_BAD_PARAM`）。
 * @retval XN_NOT_IMPLEMENTED **无几何后端**（`backend` 为空或 `backend->query`
 *         为空）**或**请求了并行档（`opts->parallel > 1`）——门面**只有串行档**。
 * @note **检出碰撞不是错误码**：碰撞是"**成功执行并告警**"，走 `rep->nClash`
 *       与覆盖位披露（全局铁律），**不走** `XN_SIM_FAULT`。
 * @note **覆盖披露上到门面**（D-18）：`rep->coverage` **被置位 ⟺ 该检查确实
 *       执行过**；未置位即"未检"，**不得**读作"检过且没问题"。碰撞段的逐组件
 *       跳过原因见 `clashRes->skips[]`（下标 = `XnSimHitKind` 取值）。
 * @note **算法唯一**：碰撞判定**委派** `XnSimClash_Check`（本头唯一的算法）
 *       ⇒ 门面**不复制**任何求交 / 摆位 / 组件分解逻辑。
 * @note **失败路径不改写调用方出参**：前置检查失败 ⇒ `rep` / `clashRes`
 *       **逐字节未改写**（碰撞段结果先落内部临时对象，成功后才拷给 `clashRes`）。
 */
XnStatus XnSim_RunClash(XnSimClashReq* req);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_CLASH_H */
