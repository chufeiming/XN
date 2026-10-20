/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Batch.h
 *  模块:   plan（L11 工艺规划） / batch（批处理）
 *  职责:   批处理的零件列表、模板绑定、变量替换的安全边界与额定校核
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L11 属 Component，不进 `xn_core`**（21 篇 §3.2）：材料—刀具—参数的
 *      推荐组合是**数据**，且演化极快；内核只守额定上限这一条硬边界
 *      （见 `Tool.h` 的 `XnTool_AskLimits` 注记），两处都做就是规则打架
 *      （12 篇 §5 的表）。
 *
 *      **批处理解决的是"重复件"**（12 篇 §1）：同一零件的几十台，工艺必须
 *      完全一致（参数、刀具、顺序）；手工复制必然漂移。故批处理的产出不是
 *      "一批刀路"，而是**一批可复现的工艺**。
 *
 *      **变量替换的安全边界是本层的核心纪律**（12 篇 §4 的三条）。真实事故
 *      模式是"改材料时顺手把切深也改了"——它的机理是**隐式耦合**：一个
 *      "材料"变量顺手带出"切深"参数的变化。本层用**三条机制**切断它：
 *
 *        ① **显式标记**：只有模板里把参数值写成 `@变量名` 的参数才成为变量
 *           引用；未标记的参数**一律不动**。变量替换**不按参数名猜**。
 *        ② **语义白名单**：即使被标记，参数所属的**工艺角色**也必须允许
 *           被替换。允许替换的只有三类：**切削用量**（线速 / 每齿进给）、
 *           **刀具额定比例**（切深、切宽占额定的比例）、**留量**。
 *           **不可替换**的是：几何定义量（步距 / 层高 / 摆动半径 / 弧角窗口）、
 *           精度承诺（离散公差）、工艺组织（走刀次数 / 安全面 / 连接方式）、
 *           刀具实体几何（属刀具绑定，不属参数）。理由：这些量一旦被批量
 *           改动，改动的不是"切削条件"而是**刀路拓扑与精度承诺**——而调用
 *           的人只以为自己在换材料。
 *           白名单是**默认拒绝**制：未在角色表登记的参数**不可替换**。
 *        ③ **替换后必须重跑约束检查**：材料变了，切深可能超刀具额定
 *           （12 篇 §4 第 2 条）。故 `XnBatch_Substitute` 之后必须走
 *           `XnBatch_CheckLimits`。
 *
 *      **违反额定上限时"报错"而非"钳位"**（12 篇 §4 第 3 条）：钳位会让
 *      使用者以为参数已被合理化，而"我明明填了 3 mm 却被悄悄改成 1.5 mm"
 *      在工件上表现为无法复现的差异，且事后从存档里看不出来。宁可停下报错。
 *
 *      **未定义变量必须失败**（07 篇 §14.2）：不得替换为 0 或留空——静默
 *      默认值会让整批零件用错参数，且事后无法从存档看出。本层返回
 *      `XN_PLAN_FAULT`（`XN_PLANFAULT_VAR_UNDEF`）而非跨段复用 `XN_BAD_PARAM`：
 *      按 01 篇 §6.5"错误码归属必须与实际发出阶段一致"，工艺段的问题
 *      不该记到内核账上。
 *
 *      **不做什么**：本层不执行工艺文件与 NC 的写出（属 L12 与上层），
 *      只声明**输出绑定**；也不决定"跑哪一批"（属上层决策，12 篇 §7）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、tool/tool、machine/machine、
 *           setup/setup、strategy/strategy、plan/template
 *  导出:   XnParamRole、XnLimitKind、XnParamRoleEntry、XnBatchVar、
 *          XnBatchPart、XnBatchOutput、XnBatchOpts、XnBatch、XnBatch_Create /
 *          _Ask / _Delete / _AddPart / _BindTemplate / _BindMachine / _SetVar /
 *          _SetOutput / _DeclareRole / _LookupRole / _RoleReplaceable /
 *          _Substitute / _CheckLimits
 *  不变量: 角色表中**未登记**的参数一律**不可替换**（默认拒绝）；
 *          变量替换**只**作用于模板中显式标记 `@变量名` 的参数；
 *          替换后**不钳位**：超限一律失败（`XN_PLAN_FAULT` / `XN_PLANFAULT_LIMIT`）；
 *          未定义变量**不**替换为 0 或留空（失败）
 *  线程:   ctx-confined（数据头；角色登记表在引擎级共享，初始化期写、
 *           运行期只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（阶段一：L11 工艺规划契约冻结；工艺规划组）
 *============================================================================*/
#ifndef XN_PLAN_BATCH_H
#define XN_PLAN_BATCH_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Plan/Template.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 参数的工艺角色（决定它能否被批处理变量替换）。[EVOLVING]
 *
 *  @note 角色表由**工艺知识库**（21 篇 §3.2 的 Component）填充，属**数据**；
 *        引擎只消费它、只按它裁决"能不能替换"与"替换后校核哪条额定"。
 */
typedef enum XnParamRole {
    XN_PROLE_NONE      = 0,  ///< 哨兵：未分类（未登记 ⇒ 不可替换）
    XN_PROLE_CUTCOND   = 1,  ///< 切削用量（线速 / 每齿进给 / 每转进给）——**可替换**
    XN_PROLE_RATIO     = 2,  ///< 刀具额定比例（切深、切宽占额定切深/切宽之比）——**可替换**
    XN_PROLE_STOCK     = 3,  ///< 留量（目标余量）——**可替换**
    XN_PROLE_DIMENSION = 4,  ///< 几何定义量（步距 / 层高 / 摆动半径 / 弧角窗口）——**不可替换**
    XN_PROLE_TOLERANCE = 5,  ///< 精度承诺（离散公差）——**不可替换**
    XN_PROLE_ORG       = 6,  ///< 工艺组织（走刀次数 / 安全面 / 连接方式）——**不可替换**
    XN_PROLE_TOOLGEOM  = 7   ///< 刀具实体几何（直径 / 圆角 / 刃长）——**不可替换**（属刀具绑定）
} XnParamRole;

/// 参数与刀具额定量的对应关系（决定替换后校核哪一条额定）[EVOLVING]
typedef enum XnLimitKind {
    XN_LIMIT_NONE = 0,  ///< 不对应任何额定量（不参与超限校核）
    XN_LIMIT_VC   = 1,  ///< 切削速度（对应 `XnTool.maxVc`）
    XN_LIMIT_FZ   = 2,  ///< 单齿进给（对应 `XnTool.maxFz`）
    XN_LIMIT_AE   = 3,  ///< 径向切宽（对应 `XnTool.maxAe`）
    XN_LIMIT_AP   = 4   ///< 切深（对应 `XnTool.maxAp`）
} XnLimitKind;

/// 参数角色登记项（角色 + 额定对应；**白名单表**）[EVOLVING]
typedef struct XnParamRoleEntry {
    const char* stratKey; ///< 策略键（空 = 跨策略通用登记）
    const char* paramKey; ///< 参数键
    XnParamRole role;     ///< 工艺角色
    XnLimitKind limit;    ///< 对应的刀具额定量
} XnParamRoleEntry;

/// 批处理变量（名称 → 实值）[EVOLVING]
typedef struct XnBatchVar {
    const char* name;  ///< 变量名（**不含** `@`；ASCII，<= 32）
    double      value; ///< 实值（统一以 double 承载；语义由目标参数类型解释）
    const char* unit;  ///< 单位（借用视图；可空；如 "mm"）
} XnBatchVar;

/// 批处理的零件条目 [EVOLVING]
typedef struct XnBatchPart {
    const char* id;        ///< 零件标识（件号 / 文件名；借用视图）
    const char* path;      ///< 零件来源路径（可空；借用视图）
    XnHandle    part;      ///< 零件体句柄（0 = 由路径加载）
    XnHandle    templateH; ///< 绑定的模板句柄（0 = 用批级绑定）
    XnHandle    machine;   ///< 绑定的机床句柄（0 = 用批级绑定）
} XnBatchPart;

/// 批处理的输出绑定 [EVOLVING]
typedef struct XnBatchOutput {
    const char* dir;         ///< 输出目录（借用视图）
    const char* partPattern; ///< 零件文件命名模板（如 "%id%%.nc"）
    const char* ncDir;       ///< NC 输出目录（可空 = 与 `dir` 同）
} XnBatchOutput;

/// 批处理创建选项（版本化）[EVOLVING]
typedef struct XnBatchOpts {
    int32_t    structSize; ///< 必须为 `sizeof(XnBatchOpts)`；版本化打头
    const char* key;       ///< 批处理键（全局唯一；ASCII，<= 64）
    const char* parentKey; ///< 父批处理键（可空 = 无）
} XnBatchOpts;

/// 批处理实体视图 [EVOLVING]
typedef struct XnBatch {
    int32_t              structSize; ///< 必须为 `sizeof(XnBatch)`；版本化打头
    const char*          key;        ///< 批处理键（借用视图）
    const char*          parentKey;  ///< 父批处理键（借用视图；可空）
    XnHandle             templateH;  ///< 批级模板绑定（0 = 未绑定）
    XnHandle             machine;    ///< 批级机床绑定（0 = 未绑定）
    int32_t              nParts;     ///< 零件条目数
    const XnBatchPart*   parts;      ///< 零件数组（借用视图）
    int32_t              nVars;      ///< 变量数
    const XnBatchVar*    vars;       ///< 变量数组（借用视图）
    int32_t              nRoles;     ///< 本批登记的角色条数
    const XnParamRoleEntry* roles;   ///< 本批角色表（借用视图）
    XnBatchOutput        output;     ///< 输出绑定
} XnBatch;

/**
 * @brief 创建批处理实体。[STABLE]
 * @param[in]  part 所属分区号（批处理注册表在引擎级共享，part 仅用于诊断路由）。
 * @param[in]  opts 批处理属性（`opts->structSize` 必须为 `sizeof(XnBatchOpts)`）。
 * @param[out] out  接收批处理句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_PLAN_FAULT 批处理键已被占用（**不覆盖**：静默覆盖会让已存档的
 *         批处理指向另一批零件）。
 */
XnStatus XnBatch_Create(int32_t part, const XnBatchOpts* opts, XnHandle* out);

/**
 * @brief 读取批处理实体属性。[STABLE]
 * @param[in]  h   批处理句柄。
 * @param[out] out 接收属性拷贝（零件、变量、角色表与输出绑定）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `out->structSize` 不符。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 标量字段为**值拷贝**；各数组为**借用视图**：生命周期随实体表，
 *       一律 `const`、调用方不得释放或改写。
 */
XnStatus XnBatch_Ask(XnHandle h, XnBatch* out);

/**
 * @brief 删除批处理实体。[STABLE]
 * @param[in] h 批处理句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @warning **不级联**：不删除零件实体、模板与机床——它们是**共享资产**，
 *          删掉批处理不该让别人的模板一起消失。
 */
XnStatus XnBatch_Delete(XnHandle h);

/**
 * @brief 追加一个零件条目。[STABLE]
 * @param[in] h    批处理句柄。
 * @param[in] part 零件条目（`id` 不得为空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 零件**来源有两条**（12 篇 §4：来自工程文件 / 目录扫描 / MES 接口）：
 *       已载入的给 `part` 句柄，未载入的给 `path`。两者都不给则失败——
 *       批处理不是"空跑"，每个条目都必须有明确的零件来源。
 */
XnStatus XnBatch_AddPart(XnHandle h, const XnBatchPart* part);

/**
 * @brief 绑定批级模板（键 + 版本）。[STABLE]
 * @param[in] h   批处理句柄。
 * @param[in] key 模板键。
 * @param[in] ver 模板版本（可空 = 最新版本）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT 模板不存在或版本不匹配。
 * @note 零件条目可**覆盖**批级绑定（`XnBatchPart.templateH` 非 0 时以其为准），
 *       这正是"同一批里大部分零件用标准模板、个别件用特殊模板"的现场做法。
 */
XnStatus XnBatch_BindTemplate(XnHandle h, const char* key, const XnSemVer* ver);

/**
 * @brief 绑定批级机床。[STABLE]
 * @param[in] h       批处理句柄。
 * @param[in] machine 机床句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 机床句柄非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 机床绑定是**必填项**：工序的机床能力检查（`Workflow.h` 的
 *       `XN_WFC_MACHINE`）与换刀路径（`Schedule.h`）都依赖它；不绑定机床
 *       的批处理无法通过约束检查。
 */
XnStatus XnBatch_BindMachine(XnHandle h, XnHandle machine);

/**
 * @brief 登记一个批处理变量。[STABLE]
 * @param[in] h   批处理句柄。
 * @param[in] var 变量（`name` 不得为空；**不含** `@`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 同名变量**再次登记即替换**（而非追加）：同一变量名出现两个值会让
 *       替换结果取决于查表顺序，破坏可复现性（违反 P6）。
 */
XnStatus XnBatch_SetVar(XnHandle h, const XnBatchVar* var);

/**
 * @brief 声明批处理的输出绑定。[STABLE]
 * @param[in] h 批处理句柄。
 * @param[in] o  输出绑定（`dir` 不得为空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **本层不写文件**：工程文件与 NC 的实际写出属 L12 与上层
 *       （12 篇 §4 把"输出"列为批处理的一环，但写出机制不在工艺规划内）。
 *       本入口只声明"写到哪、怎么命名"，让上层拿到确定的落点。
 */
XnStatus XnBatch_SetOutput(XnHandle h, const XnBatchOutput* o);

/**
 * @brief 登记一条参数角色（**引擎级白名单表**）。[STABLE]
 * @param[in] e 角色登记项（`paramKey` 不得为空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_PLAN_FAULT 同一 (策略键, 参数键) 已登记且角色**不同**。
 * @note **登记只在引擎初始化期允许**（与策略注册表同纪律）：运行期改角色
 *       等于让"某参数能不能被替换"在进程生命周期内漂移，破坏工艺存档的
 *       可复现性。
 * @note 同键同角色**幂等**（重复登记不报错）；同键异角色**失败**——
 *       那意味着工艺知识库里对同一参数有两种互相矛盾的定义。
 */
XnStatus XnBatch_DeclareRole(const XnParamRoleEntry* e);

/**
 * @brief 查询某参数的角色登记。[STABLE]
 * @param[in]  stratKey 策略键（空 = 查跨策略通用登记）。
 * @param[in]  paramKey 参数键。
 * @param[out] out      接收角色登记项。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_PLAN_FAULT 该参数**未登记**（⇒ 默认不可替换）。
 * @note 查表顺序：先查 (策略键, 参数键) 的专有登记，再查 (空, 参数键)
 *       的通用登记；**两者都未登记即为"未登记"**，按默认拒绝处理。
 */
XnStatus XnBatch_LookupRole(const char* stratKey, const char* paramKey,
                             XnParamRoleEntry* out);

/**
 * @brief 判定某工艺角色是否允许被变量替换。[STABLE]
 * @param[in] role 工艺角色。
 * @return 非 0 = 允许被变量替换；0 = 不允许。
 * @note 允许替换的只有三类：**切削用量**、**刀具额定比例**、**留量**。
 *       其余（几何定义量 / 精度承诺 / 工艺组织 / 刀具实体几何 / 未分类）
 *       一律不允许——理由见文件头"变量替换的安全边界"。
 */
int32_t XnBatch_RoleReplaceable(XnParamRole role);

/**
 * @brief 按批处理变量替换模板中的变量引用。[STABLE]
 * @param[in]  h     批处理句柄（提供变量表与角色表）。
 * @param[in]  tmpl  模板句柄（提供待替换的参数集合）。
 * @param[in]  ctx   解析上下文（可空）。
 * @param[in]  arena Arena（结果数组在其中分配；由调用方持有并释放）。
 * @param[out] out   接收替换后的参数集合（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT 变量未定义（XN_PLANFAULT_VAR_UNDEF）、或目标参数的
 *         工艺角色不允许替换（XN_PLANFAULT_VAR_ROLE）。
 * @note **只替换被显式标记的参数**：模板里参数值为 `@变量名` 的项才进入
 *       替换流程；其余项**原样带出**，绝不按名字猜、也绝不"顺手"改。
 * @note **未定义变量直接失败**，不替换为 0、不留空（07 篇 §14.2）。
 * @note **替换结果不钳位**：本入口只做替换，额定校核由 `XnBatch_CheckLimits`
 *       独立完成——两件事分开，失败时能说清是"替换失败"还是"超限"。
 */
XnStatus XnBatch_Substitute(XnHandle h, XnHandle tmpl, const XnResolveCtx* ctx,
                            XnArena* arena, XnParamSet** out);

/**
 * @brief 按刀具额定上限校核替换后的参数集。[STABLE]
 * @param[in] h    批处理句柄（提供角色表里的额定对应关系）。
 * @param[in] set  待校核的参数集（通常来自 `XnBatch_Substitute`）。
 * @param[in] tool 刀具句柄（提供 `maxVc` / `maxFz` / `maxAe` / `maxAp`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或刀具句柄非法；参数集的**长度与数组不一致**
 *         （`n < 0`，或 `items` 为空而 `n > 0`）；被校核项的 `v` 为 `NaN` 或
 *         `-Inf`（**非有限**）。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PLAN_FAULT 超出刀具额定上限（XN_PLANFAULT_LIMIT）。
 * @note **报错而非钳位**（12 篇 §4 第 3 条）：超限时**不做**任何"合理化"，
 *       原值照报。钳位会让使用者以为参数已被合理化，而"我明明填了 3 mm
 *       却被悄悄改成 1.5 mm"在工件上表现为无法复现的差异。
 * @note **替换后必须调本入口**（12 篇 §4 第 2 条）：材料变了，切深可能超
 *       刀具额定——材料不换而参数照抄的批处理，恰恰是这类事故的温床。
 * @note **非有限 ⇒ `XN_BAD_PARAM`**（rev3，2026-10-20，W93；承接 W91/W92 的 Plan 层残余）：本入口读的
 *       `set->items[i].v` 经**指针数组**到达 ⇒ 门禁**枚举不到**（`XnParamSet`
 *       自身无 `double` 字段）⇒ 本入口**自守**。危害：`v = NaN` 让
 *       `v > limit` **恒假** ⇒ **超额定校核被静默跳过**（漏报 ⇒ 过切侧）⇒
 *       参数集带着 NaN 通过额定闸门。**只判非有限**：`v <= 0` 是合法值 ⇒
 *       不判 0 / 负值；**不夹值、不换缺省**。超限的既有判据与错误码
 *       （`XN_PLAN_FAULT`）**原样保留**（`+Inf` 走既有判据）。
 */
XnStatus XnBatch_CheckLimits(XnHandle h, const XnParamSet* set, XnHandle tool);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_PLAN_BATCH_H */
