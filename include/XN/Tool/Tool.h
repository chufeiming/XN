/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Tool.h
 *  模块:   tool（L2 刀具库） / tool（刀具实体与刀具库）
 *  职责:   刀具几何/齿形/材料/磨损/刀柄的实体定义与刀具库管理
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **刀具是一等实体而非参数**，这是 L2 独立成层的理由（`00 篇 §3.1`）。
 *      刀具的几何（球头/牛鼻/盘铣/钻/丝锥/成形刀）直接决定刀轨的**包络**计算
 *      方式——球头刀按球面包络走刀，平底刀按圆柱包络，牛鼻刀按圆环包络。若把
 *      刀具降格为"直径 + 圆角半径"两个数，这些形态就无处安放，每加一种刀具
 *      都要改遍全部策略签名。故本层给出显式的 `XnToolGeom` 判别式。
 *
 *      **刀柄/夹头为什么在刀具而非机床**：刀柄干涉是 CAM 的高频问题（研究资料
 *      §4.3 列为五轴头号干涉源），它由**刀**决定而非由**机床**决定。同一把刀
 *      在不同机床上干涉结论不同，但那是因为机床行程不同，不是刀变了。
 *
 *      **磨损模型**：刀具不是理想刚体。磨损改变有效刃口半径，进而改变残料与
 *      表面质量估算。本引擎把磨损建成**一等属性**而非事后修正量——因为它是
 *      多工序排程的输入（何时换刀）。
 *      **rev2（2026-10-13，负责人裁定 D-19）——修一处"导出承诺了不存在的符号"**：
 *      初版的"导出"字段列了 XnToolType 与 `XnToolLib_*`，但**全仓无任何对应声明**
 *      （由 L11 工艺规划组在审读时发现并报出）。这是"头注释承诺了实现侧不存在的
 *      东西"这一类缺陷的又一实例——与 `Status.h` 的 `XnPrepFault`、
 *      `Toolpath.h` 的 `cycleCount` 同源，**只有交叉审读能发现**（编译器与
 *      lint 都看不见"导出列表"与"实际声明"是否一致）。
 *      处置：
 *        ① XnToolType —— **删除**。它与已冻结的 `XnToolKind`（用途分类）
 *           职责重复，且从未有过定义；补一个空壳类型不如删。
 *        ② `XnToolLib_*` —— **补上真实声明**（刀具库 = ATC 刀位表）。
 *           它是**真实需求**而非想象：换刀时间估算（L9 `Sim/Time.h`）与
 *           换刀路径优化（L11 `Plan/Schedule.h`）都需要"刀位 ↔ 刀具"的绑定。
 *           与其删掉一个将来必然要用的概念，不如现在把契约定清楚。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos
 *  导出:   XnToolGeom、XnToolKind、XnTool、XnToolOpts、
 *          XnTool_Create、XnTool_Ask、XnTool_AskLimits、XnTool_CheckFeature、
 *          XnToolLibEntry、XnToolLib、XnToolLib_Create / _Ask /
 *          _FindByStation / _Delete
 *          （**rev2**：删除了初版导出字段里的 XnToolType 与 XnToolLib_* 系列——
 *           前者全仓无声明且与 `XnToolKind` 职责重复；后者当时**同样无声明**，
 *           属"头注释承诺了不存在的符号"这类缺陷，本 rev 补上**真实声明**。
 *           详见文件头 rev2 勘误）
 *  不变量: 直径 > 0；ball 时 cornerR == dia/2；cornerR <= dia/2；
 *          刀柄直径 >= 刀刃直径；刃长 > 0
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev9  W87：L2 刀具层的浮点入参**审计复核**（D-94）——**只改
 *                    注释、零 ABI 变化**：① 补写**非有限拒绝的精确语义**：
 *                    `fluteToHolder` 的 NaN / +Inf ⇒ `XN_BAD_PARAM`（形态非法），
 *                    而 `-Inf` 被**既有**守卫（`fluteToHolder < 0`）先拦 ⇒
 *                    `XN_TOOL_FAULT`（D-102 ①：既有守卫的判据与错误码**不动**）；
 *                    ② `XnToolLib_FindByStation` 新增 `XN_BAD_PARAM` 一支
 *                    （**读出口复检**补偿偏置的有限性——`entries` 是借用视图，
 *                    调用方可在建库后改写它），并写明 `XnToolLib_Ask` **不复检**
 *                    的理由（它交出的是调用方自己递进来的那个数组的指针）。
 *      2026-10-12  rev1  初版（阶段一：L2 刀具契约冻结）
 *============================================================================*/
#ifndef XN_TOOL_TOOL_H
#define XN_TOOL_TOOL_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 刀刃几何剖面（决定包络计算方式）[STABLE]
typedef enum XnToolGeom {
    XN_GEOM_FLAT    = 0,  ///< 平底（圆柱包络）
    XN_GEOM_BALL    = 1,  ///< 球头（球面包络；cornerR == dia/2）
    XN_GEOM_BULL    = 2,  ///< 牛鼻（圆环包络；0 < cornerR < dia/2）
    XN_GEOM_DISC    = 3,  ///< 盘铣/面铣（径向外缘切削）
    XN_GEOM_SPHERE  = 4,  ///< 球形（成形/雕刻）
    XN_GEOM_TORUS   = 5   ///< 圆环面（成形刀）
} XnToolGeom;

/// 刀具用途分类（决定默认工艺与安全校验规则）[STABLE]
typedef enum XnToolKind {
    XN_TOOL_MILL     = 0,  ///< 铣刀（端/球/牛鼻/面铣）
    XN_TOOL_DRILL    = 1,  ///< 钻头
    XN_TOOL_TAP      = 2,  ///< 丝锥
    XN_TOOL_BORE     = 3,  ///< 镗刀
    XN_TOOL_REAM     = 4,  ///< 铰刀
    XN_TOOL_CENTER   = 5,  ///< 中心钻（须先打点，故 XN_MOVE_DRILL 有导向语义）
    XN_TOOL_THREAD   = 6,  ///< 螺纹铣刀
    XN_TOOL_GROOVE   = 7,  ///< 切槽刀
    XN_TOOL_FORM     = 8   ///< 成形刀（成形轮廓专用，刀形参与计算）
} XnToolKind;

/** 刀具实体（不透明句柄所指的实体）[EVOLVING] */
typedef struct XnTool {
    int32_t       number;   ///< 刀号（T 号，1 起）
    XnToolKind   kind;     ///< 用途分类
    XnToolGeom   geom;     ///< 刀刃几何剖面
    double       dia;      ///< 直径（mm，> 0）
    double       cornerR;  ///< 刀刃圆角半径（mm；FLAT 取 0，BALL 取 dia/2）
    double       fluteLen; ///< 刃长（mm，> 0）
    double       fluteZ;   ///< 刃数（> 0）
    double       shankDia; ///< 刀柄直径（mm，>= dia）
    double       fluteToHolder; ///< 刃尖到刀柄端面距离（mm；干涉计算用）
    double       fluteRake; ///< 前角（度）
    double       fluteHelix; ///< 螺旋角（度）
    double       wearR;    ///< 当前磨损半径（mm；参与残料与表面质量估算）
    double       maxVc;    ///< 额定切削速度上限（m/min）
    double       maxFz;    ///< 单齿最大进给（mm/z）
    double       maxAe;    ///< 最大径向切宽（mm）
    double       maxAp;    ///< 最大切深（mm）
    double       balance;  ///< 动平衡等级（0 = 不校验；工业要求 > 0）
    int32_t      gauge;    ///< 刀号占用号（多刀同型时区分）
    const char*  name;     ///< 刀具名（借用视图，生命周期随实体表）
} XnTool;

/// 刀具创建选项（版本化）[EVOLVING]
typedef struct XnToolOpts {
    int32_t      structSize; ///< 必须为 `sizeof(XnToolOpts)`
    int32_t      number;     ///< 刀号（> 0）
    XnToolKind  kind;       ///< 用途分类
    XnToolGeom  geom;       ///< 刀刃几何剖面
    double      dia;        ///< 直径（mm，> 0）
    double      cornerR;    ///< 刀刃圆角半径（mm；FLAT 传 0）
    int32_t     fluteLen;   ///< 刃长（mm，> 0）
    int32_t     fluteZ;     ///< 刃数（> 0）
    double      shankDia;   ///< 刀柄直径（mm；0 表示默认 = dia）
    double      fluteToHolder; ///< 刃尖到刀柄端面距离（mm；0 表示默认 = fluteLen）
    double      maxVc;      ///< 额定切削速度上限（m/min；<= 0 表示不限）
    double      maxFz;      ///< 单齿最大进给（mm/z；<= 0 表示不限）
    const char* name;       ///< 刀具名（可空）
} XnToolOpts;

/** 刀具库条目（一个 ATC 刀位 ↔ 一把刀的绑定）[EVOLVING]
 *
 *  @note **rev2（2026-10-20，W57，负责人授权）——`tool` 的类型由 `int32_t` 改为
 *        `XnHandle`**：`XnHandle` 是 **64 位**（`Core/Handle.h`：`partition:16 |
 *        slot:36 | gen:12`），而 `int32_t` 字段会把它**截断** ⇒ 条目里的刀具
 *        句柄恒为 0 ⇒ `XnToolLib_Create` 对**任何合法条目**都返回
 *        `XN_TOOL_FAULT` ⇒ **整条 ATC 刀位库路径不可用**。该字段**主动有害**
 *        （不是"没用"，是"用了就坏"），且"只追加"救不了它（追加新字段会把坏字段
 *        永久留在契约里）。0.1.0 **未发布** ⇒ 无外部调用方 ⇒ 改类型的代价只是
 *        **重拍 ABI 基线**。**全仓仅 `src/Tool/Tool.cpp` 一处使用** ⇒ 爆炸半径
 *        = 1 头 + 1 实现 + 测试。
 *  @note 布局：`station` / `toolNumber` / `tool` / `offX` / `offY` / `offZ` /
 *        `prefer` 的**偏移与 `sizeof` 均未变**（48 字节）——只有 `tool` 的**类型
 *        文本**变（`int32_t` → `XnHandle`），故 ABI 快照只有该字段一行漂移。
 */
typedef struct XnToolLibEntry {
    int32_t station;    ///< ATC 刀位号（>= 1；1 起）
    int32_t toolNumber; ///< 刀号（T 号，> 0；NC 里的 T 字）
    XnHandle tool;      ///< 刀具实体句柄（`XnHandle`；`XnTool_Create` 的产出）
    double  offX;       ///< 刀长补偿 X 偏置（mm；0 = 用刀具实体值）
    double  offY;       ///< 刀长补偿 Y 偏置（mm；0 = 用刀具实体值）
    double  offZ;       ///< 刀长补偿 Z 偏置（mm；0 = 用刀具实体值）
    int32_t prefer;     ///< 非 0 = 优先选用（同规格有多个刀位时）
} XnToolLibEntry;

/** 刀具库（命名的一组刀位绑定）[EVOLVING] */
typedef struct XnToolLib {
    int32_t             structSize; ///< 必须为 `sizeof(XnToolLib)`
    const char*         name;       ///< 库名（借用视图；ASCII，<= 64）
    int32_t             nEntries;   ///< 条目数（>= 0）
    const XnToolLibEntry* entries;  ///< 条目数组（**借用视图**，随实体表）
    int32_t             nPresets;   ///< 预设刀规格数（>= 0）
    const XnToolOpts*   presets;    ///< 预设刀规格数组（**借用视图**）
} XnToolLib;

/**
 * @brief 创建刀具库。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts 刀具库属性（`opts->structSize` 必须为 `sizeof(XnToolLib)`）。
 * @param[out] out  接收刀具库句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或 `entries` 的任一条目
 *         的补偿偏置（`offX` / `offY` / `offZ`）或 `presets` 的任一条规格的
 *         **本批新增覆盖**字段为 NaN / +Inf**——**形态非法**。
 * @retval XN_TOOL_FAULT  条目自相矛盾（如刀位号 <= 0、刀号 <= 0、刀具句柄悬空）；
 *         **或** `presets` 里 `fluteToHolder < 0`（**含 `-Inf`**——既有守卫先拦）。
 * @note **刀具库 = ATC 刀位表**：它把"机床刀位"与"刀具实体"绑定，
 *       是换刀时间估算（W10 组）与换刀路径优化（L11 `Plan/Schedule.h`）的共同输入。
 * @note `entries` / `presets` 数组是**借用视图**，生命周期随实体表；
 *       库实体只持有引用，不拷贝内容。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：补偿偏置会直接进
 *       NC 坐标，非有限值会让程序里出现 `nan` 坐标。校验置于**任何落笔之前**
 *       ⇒ 失败时 `*out` 逐字节未改写。
 * @note **借出视图可被事后改写**：调用方在建库**之后**改写 `entries` 数组 ⇒
 *       建库时的有限性校验拦不住。`XnToolLib_FindByStation`（唯一把条目**物化**
 *       进出参的出口）在**读出口复检** ⇒ 非有限 ⇒ `XN_BAD_PARAM`；
 *       `XnToolLib_Ask` 交出的是**指针**（那个数组本就是调用方递进来的）⇒
 *       调用方仍可直接读自己那份数组，引擎无从拦截。
 */
XnStatus XnToolLib_Create(int32_t part, const XnToolLib* opts, XnHandle* out);

/**
 * @brief 读取刀具库属性。[STABLE]
 * @param[in]  h   刀具库句柄。
 * @param[out] out 接收属性拷贝（含借用视图指针）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 */
XnStatus XnToolLib_Ask(XnHandle h, XnToolLib* out);

/**
 * @brief 按刀位号查刀具库条目。[STABLE]
 * @param[in]  h       刀具库句柄。
 * @param[in]  station 刀位号（>= 1）。
 * @param[out] out     接收条目拷贝（借用视图字段按值拷贝）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法；**或该条目的补偿偏置（`offX` / `offY` /
 *         `offZ`）非有限**（NaN / ±Inf）——**形态非法**，与建库路径同码。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_TOOL_FAULT 该刀位号在库中不存在（**不静默返回"无刀"**——
 *         调用方必须能区分"没有这把刀"与"查错了库"）。
 * @note **读出口复检**：`entries` 是**借用视图** ⇒ 调用方可在建库后改写它 ⇒
 *       本出口是唯一把条目**物化**进出参的地方 ⇒ 交出的值必须满足建库时立下
 *       的不变式（偏置有限）⇒ 非有限 ⇒ `XN_BAD_PARAM`，校验置于**任何落笔之前**
 *       ⇒ 失败时 `*out` 逐字节未改写。
 */
XnStatus XnToolLib_FindByStation(XnHandle h, int32_t station, XnToolLibEntry* out);

/**
 * @brief 删除刀具库。[STABLE]
 * @param[in] h 刀具库句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 删除**不级联**删除其中的刀具实体（刀具可能被多个库引用）。
 */
XnStatus XnToolLib_Delete(XnHandle h);

/**
 * @brief 创建刀具实体。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts 创建选项（`opts->structSize` 必须为 `sizeof(XnToolOpts)`）。
 * @param[out] out  接收刀具句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或本批新增覆盖的浮点
 *         字段为 NaN / +Inf**（`fluteToHolder`）——**形态非法**。
 * @retval XN_TOOL_FAULT 几何不自洽（如 BULL 给了 cornerR > dia/2）——**值非法**
 *         （有限但越界）；**既有守卫已覆盖的浮点字段非有限也归此码**
 *         （`dia` / `cornerR` / `shankDia` / `maxVc` / `maxFz`——判据与错误码
 *         **原样保留**，D-102 ①：全树统一到 `XN_BAD_PARAM` 是下一版本的专门动作）。
 *         `fluteToHolder < 0`（**含 `-Inf`**）亦归此码——既有守卫先拦，不改判据。
 * @note 引擎**不替调用方修正**非法几何：一把 cornerR 超界的刀柄在几何上是
 *       可表达的，但它会让包络计算静默出错，故此处显式拒绝。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：入参是结构体指针
 *       ⇒ 浮点字段藏在签名之外 ⇒ `NaN` 会让 `> tol` / `>=` 类判据**恒为假**
 *       ⇒ 判据静默失效。校验置于**任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
 */
XnStatus XnTool_Create(int32_t part, const XnToolOpts* opts, XnHandle* out);

/**
 * @brief 读取刀具完整属性。[STABLE]
 * @param[in]  h    刀具句柄。
 * @param[out] out  接收属性拷贝。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配）。
 * @note 输出为**值拷贝**（而非借用视图）：刀具属性会被上层频繁读取与缓存，
 *       借用视图会把实体表生命周期泄漏到上层。
 */
XnStatus XnTool_Ask(XnHandle h, XnTool* out);

/**
 * @brief 查询刀具在给定材料下的允许切削参数上限。[STABLE]
 * @param[in]  h       刀具句柄。
 * @param[in]  vcMax   期望线速（m/min；<= 0 表示不约束）。
 * @param[in]  fzMax   期望单齿进给（mm/z；<= 0 表示不约束）。
 * @param[in]  aeMax   期望径向切宽（mm；<= 0 表示不约束）。
 * @param[in]  apMax   期望切深（mm；<= 0 表示不约束）。
 * @param[out] allowed 接收允许的参数（各项均取 min(期望, 额定)）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @warning **本入口不做材料匹配**：材料—刀具的推荐组合表属工艺知识库
 *          （L11 Plan），内核只守额定上限这一硬边界。上下两层都做 ⇒ 规则打架。
 */
XnStatus XnTool_AskLimits(XnHandle h, double vcMax, double fzMax,
                          double aeMax, double apMax, XnTool* allowed);

/**
 * @brief 判定刀具能否加工给定特征尺寸。[STABLE]
 * @param[in]  h        刀具句柄。
 * @param[in]  minFeatRadius 零件最小内圆角半径（mm）。
 * @return XnStatus 返回 `XN_OK` 表示可加工；`XN_PREP_TOO_FINE` 表示刀具半径
 *         超过最小特征半径（无法进入）。
 * @note 返回"不可加工"用 `XN_PREP_TOO_FINE`（PREP 段）而非 TOOL 段：这是
 *       **几何准备阶段的判据**，错误段归属必须与实际发出阶段一致，否则诊断
 *       路由会把锅甩给刀具库。
 */
XnStatus XnTool_CheckFeature(XnHandle h, double minFeatRadius);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_TOOL_TOOL_H */