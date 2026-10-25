/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Material.h
 *  模块:   sim（L9 仿真与验证） / material（材料模型与去除量核算）
 *  职责:   去除/剩余体积核算、材料利用率、空切与切削分列统计、刀具寿命估算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头回答报价与排程要问的三个问题**：切掉了多少料、还剩多少料、
 *      刀还能用多久。三个答案的精度要求不同，故分列而非合并成一个"汇总数"。
 *
 *      **空切与切削是两类问题，绝不可合并成一个数字。** 空切不浪费材料
 *      （根本没切掉东西），但**浪费工时**——刀具在空气中走完全程。两者混报
 *      时，材料利用率看起来正常而工时成本被低估，报价就错了。故本头把切削
 *      与空切的 Move 数、长度、工时**分列**统计，并单独给出连续空切段清单
 *      （`XnMaterial_AskAirRuns`）——空切段是**可改**的（抬刀高度、区域
 *      选择、切入方式），报出它的位置才有诊断价值。
 *
 *      **材料利用率的定义必须写死**（10 篇 §6）：`cutVolume / stockTotal`，
 *      即**去除占比**。若上层需要"零件体积 / 毛坯体积"意义上的坯料利用率，
 *      须另立字段，**不得复用本项**——两者的极值方向相反，复用会让上层
 *      静默地把一个数当成另一个。
 *
 *      **刀具寿命消耗是估算，不是测量**：`toolLifePct` 由实际材料去除率与
 *      刀具额定去除率之比，乘刀具磨损系数与材料加工性系数得到。两个系数
 *      由调用方给定——**工艺知识库属 L11，本层只消费不裁决**。
 *      刀具未登记额定上限时本项**不可估算**，此时 `toolLifeValid` 为 0，
 *      调用方**不得**把 `toolLifePct` 读成"刀具未磨损"。
 *
 *      **与残料推进同源**：本层的去除量来自 L9 残料推进的判读结果，
 *      空切判定即"该 Move 的扫掠体在推进时是否遇到材料"。故本层与残料
 *      推进引擎给出的数字**必须一致**——同一个数出现在两份报告里而对不上，
 *      会让用户无法判断该信哪一份。
 *
 *      **宿主递入的非有限浮点一律拒绝**（D-94 第三类浮点入参）：`req->tool` /
 *      `req->stock` / `req->opts` 与刀路 IR 的 Move 载荷都是**宿主递入的结构体
 *      指针** ⇒ 浮点藏在签名之外 ⇒ `NaN` 与任何值的比较**恒为假** ⇒ 它能穿
 *      过 `dia <= 0.0` / `maxVc > 0.0` 这类判据 ⇒ 判据**静默失效**（不是"值不
 *      准"）。最重的后果是**野指针写**：`tool->dia = NaN` ⇒ 扫掠半径为 `NaN`
 *      ⇒ 残料列下标换算得 `NaN` ⇒ `(int32_t)NaN` 是 **UB**（**不是**"取 0"）
 *      ⇒ 野指针写 ⇒ **SIGSEGV**；而 `maxVc = NaN` ⇒ 寿命判据恒假 ⇒ **刀具寿命
 *      被静默清零**（D-98：漏报 = 过切）。⇒ 本头的两个核算入口对**它们读到的
 *      每一个**宿主浮点做有限性校验 ⇒ 非有限 ⇒ **`XN_BAD_PARAM`**，校验**置于
 *      任何落笔之前** ⇒ 失败时出参**逐字节未改写**。**绝不夹值**（夹成 0 /
 *      1.0 会把坏值变成"看起来合理的错数"⇒ 掩盖问题）。**既有判据与错误码一字
 *      不动**（D-102 ①）——本批只**新增**有限性判据。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、tool/tool、motion/toolpath、setup/setup、
 *           sim/remove
 *  导出:   XnMaterialOpts、XnMaterialStat、XnMaterialAirRun、XnMaterialRequest、
 *          XnMaterial_DefaultOpts、XnMaterial_Account、XnMaterial_AskAirRuns
 *  不变量: 切削与空切的 Move 数之和等于参与判读的 Move 总数；
 *          `cutVolume` 只统计切削（空切恒不贡献材料去除）；
 *          `utilization` = `cutVolume` / `stockTotal`
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev4  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                   组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：
 *                   `XnMaterial_Account` / `XnMaterial_AskAirRuns` 的**分区闸门口径
 *                   订正为实况**——原文写"残料模型不属本分区"，但 `XnStockModel`
 *                   **没有分区字段** ⇒ 该条件**在数据模型上不可判定** ⇒ 改为**线程
 *                   绑定分区**口径（`XN_WRONG_PARTITION` = 线程已绑定分区且与 `part`
 *                   不符；**线程未绑定分区时不做分区校验**）。
 *      2026-10-21  rev3  **W139 查实 / D-174 登记：补“不可按段核算”的警告**
 *                    （**纯注记、零布局变化、零 ABI 破坏**）：本入口的“切到料 / 空切”
 *                    判定依赖**跨 Move 的去除历史**（本地“有效顶面”场随扫掠逐次推
 *                    进，且**每次调用重建**）⇒ 切片式分段核算会**双向错**（实测少算
 *                    58% / 多算 28%）⇒ **材料核算必须整条算一次**。
 *                    **函数签名、结构体、枚举一个未改**。
 *      2026-10-20  rev2  W90：补**宿主递入非有限浮点的拒绝语义**（D-94 第三类
 *                    浮点入参）——两个核算入口读到的**任一**宿主浮点为 NaN / ±Inf
 *                    ⇒ `XN_BAD_PARAM`，且**出参逐字节未改写**（校验置于**任何
 *                    落笔之前**）。**纯注释，零 ABI**（既有判据与错误码**一字不
 *                    动**，D-102 ①：只**新增**有限性判据）
 *      2026-10-19  rev1  初版（阶段一：L9 材料核算契约冻结；残料模型组）
 *============================================================================*/
#ifndef XN_SIM_MATERIAL_H
#define XN_SIM_MATERIAL_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Remove.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 材料核算选项（版本化）[EVOLVING]
typedef struct XnMaterialOpts {
    int32_t structSize;  ///< 必须为 `sizeof(XnMaterialOpts)`；版本化打头
    int32_t  airDetect;  ///< 非 0 = 启用空切判定（逐 Move 比对材料存在性）
    int32_t  toolLife;   ///< 非 0 = 估算刀具寿命消耗
    int32_t  pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t  pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double   wearFactor; ///< 刀具磨损系数（1.0 = 基准；越大越快磨损）
    double   matFactor;  ///< 材料加工性系数（1.0 = 基准；越大越难加工）
    double   stockTotal; ///< 毛坯原始体积（mm³；<= 0 = 由残料模型推导）
} XnMaterialOpts;

/// 材料与工时统计（版本化）[EVOLVING]
typedef struct XnMaterialStat {
    int32_t structSize;    ///< 必须为 `sizeof(XnMaterialStat)`；版本化打头
    int32_t  nCutMoves;    ///< 切到材料的 Move 数（**有效切削**）
    int32_t  nAirMoves;    ///< 空切的 Move 数（**未切到材料**）
    int32_t  nAirRuns;     ///< 连续空切段数
    int32_t  toolLifeValid;///< 非 0 = `toolLifePct` 有意义（否则该项不可估算）
    int32_t  pad0;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double   cutVolume;    ///< 去除材料体积（mm³；**只统计切削**）
    double   stockVolume;  ///< 剩余材料体积（mm³）
    double   stockTotal;   ///< 毛坯原始体积（mm³）
    double   utilization;  ///< 材料利用率 = `cutVolume` / `stockTotal`
    double   cutLength;    ///< 有效切削长度（mm）
    double   airLength;    ///< 空切长度（mm）
    double   cutTimeSec;   ///< 切削工时（s）
    double   airTimeSec;   ///< 空切工时（s）
    double   mrr;          ///< 材料去除率（mm³/min；切削段平均）
    double   toolLifePct;  ///< 刀具寿命消耗估计（0..1；> 1 = 过载）
} XnMaterialStat;

/// 连续空切段记录 [STABLE]
typedef struct XnMaterialAirRun {
    int32_t firstMove; ///< 段首 Move 序号（含）
    int32_t lastMove;  ///< 段尾 Move 序号（含）
    int32_t pad0;      ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t pad1;      ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double  length;    ///< 该段长度（mm）
    double  timeSec;   ///< 该段工时（s）
} XnMaterialAirRun;

/// 材料核算请求（版本化；打包以守住"参数 ≤ 5"的纪律）[EVOLVING]
typedef struct XnMaterialRequest {
    int32_t              structSize; ///< 必须为 `sizeof(XnMaterialRequest)`
    int32_t              pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnToolpath*    tp;         ///< 刀路（只读）
    const XnTool*        tool;       ///< 刀具（只读；提供直径/刃数/额定参数）
    const XnStockModel*  stock;      ///< 残料模型（只读；提供剩余体积）
    const XnMaterialOpts* opts;      ///< 核算选项（可空 = 默认）
} XnMaterialRequest;

/**
 * @brief 写入材料核算的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认**开启**空切判定与刀具寿命估算：两者都是工业报价与排程的必需
 *       输入，默认关闭等于让上层拿到一份"看起来干净"的错账。
 * @note 默认两个系数取 1.0（基准材料 + 基准磨损）；真实值属工艺知识库，
 *       由 L11 给出。
 */
XnStatus XnMaterial_DefaultOpts(XnMaterialOpts* opts);

/**
 * @brief 核算一条刀路的材料去除与工时（切削与空切分列）。[STABLE]
 * @param[in]  part 所属分区号（★ 本入口的分区闸门是**线程绑定分区**口径——见下方
 *                    `XN_WRONG_PARTITION` 与"分区闸门的实况"注记）。
 * @param[in]  req  核算请求（刀路 / 刀具 / 残料模型 / 选项）。
 * @param[out] out  接收统计（`out->structSize` 必须为 `sizeof(XnMaterialStat)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或本入口读到的任一宿主
 *         递入浮点为非有限**（NaN / ±Inf）——见文件头"宿主递入的非有限浮点一律
 *         拒绝"（失败时 `*out` **逐字节未改写**）。
 * @retval XN_WRONG_PARTITION **线程已绑定分区**、且**绑定的分区与 `part` 不符**（跨区
 *         引用被拒）。★ **线程未绑定分区时本入口不做分区校验**（直接返回 `XN_OK`）
 *         ——本层是**只读核算**，无分区上下文时**不存在**"跨区串用实体"的事实
 *         （不可知就报不可知，不报"没有"）。
 * @note **2026-10-25 契约订正（公共头 vs 实现行为审计批）——分区闸门的实况**：原文写
 *       的是「`@param[in] part`：残料模型须与本分区同属」与「`@retval
 *       XN_WRONG_PARTITION`：残料模型不属本分区」——**但 `XnStockModel` 没有分区
 *       字段** ⇒ 残料模型**不可携带分区** ⇒ 该条件**在数据模型上不可判定** ⇒
 *       **不可能成立**。实况：分区闸门校验的是**线程当前绑定的分区**与 `part` 是否
 *       一致（`XnThread_CheckPartition`）⇒ 上列 `@param` / `@retval` 已按实况改写。
 *       ⇒ **残料模型的跨区使用由调用方自负责**（本入口**无法**代为拦截）。
 * @note **切削与空切必须分列读**：`cutVolume` 只统计切削；空切不贡献任何
 *       材料去除量，但它的长度与工时计入 `airLength` / `airTimeSec`。
 *       两者不可相加成一个"总工作量"——那正是把两类问题混为一谈。
 * @note `utilization` 的口径是 **去除占比**（`cutVolume / ` `stockTotal`），
 *       见 10 篇 §6。坯料利用率（零件体积 / 毛坯体积）**不是**本项。
 * @note `stockTotal` 取 `opts->stockTotal`；该值 <= 0 时由残料模型的剩余量
 *       与已去除量之和推导。
 * @note `toolLifePct` > 1 表示**刀具过载**，调用方应据此触发换刀或报警
 *       （与刀具段的过载告警联动）。
 * @note **被读的宿主浮点**（非有限 ⇒ `XN_BAD_PARAM`）：刀具几何域
 *       （`dia` / `wearR`）、寿命额定域（`maxVc` / `maxFz` / `fluteZ`，**仅在
 *       `opts->toolLife != 0` 时**才被读）、寿命系数（`wearFactor` /
 *       `matFactor`，同上）、毛坯体积（`opts->stockTotal`）、残料体量
 *       （`stock->residualVol` / `removedVol`）、残料包围盒下界角
 *       （`stock->bbMin`）、刀路 Move 的刀尖位置（`pt`）与**圆弧类** Move 的
 *       圆心 / 半径（`center` / `radius`）。**不读 ⇒ 不判**（本入口**不读**的
 *       浮点**不拒**——避免过度校验）。
 * @warning **本入口不可按段核算**（W139 查实 / D-174 登记为缺陷）：本入口的“切到料
 *       / 空切”判定依赖**跨 Move 的去除历史**——它在**本地**维护一份“有效顶面”场
 *       （`effTop[]`）并**随扫掠逐次推进**（推进即判据），而该场**每次调用重建**
 *       （惰性探测 + 单调下降）⇒ **把刀路切成多段分别核算 ⇒ 每段各自从“未切过”
 *       的料高起步** ⇒ 去除历史丢失 ⇒ 结果**双向错**（实测：整条 `cutVolume` =
 *       232.5 mm³；切在 k=1 且**不补喂** ⇒ 97.5 mm³（**少算 58%**）；切在 k=1 且
 *       **补喂末点** ⇒ 297.5 mm³（**多算 28%**））。
 *       ⇒ **材料核算必须整条算一次**；宿主**不得**用“切片 + 逐段求和”做材料核算，
 *       也**不得**指望“补喂”修好它（补喂只修工时，修不了材料）。要分段材料口径，
 *       须由**引擎侧单遍判读 + 按段归属**给出（23 篇 D-164）。
 * @see XnMaterial_AskAirRuns
 */
XnStatus XnMaterial_Account(int32_t part, const XnMaterialRequest* req,
                             XnMaterialStat* out);

/**
 * @brief 取连续空切段清单（两段式）。[STABLE]
 * @param[in]  part 所属分区号（★ 本入口的分区闸门是**线程绑定分区**口径——见下方
 *                    `XN_WRONG_PARTITION` 与"分区闸门的实况"注记）。
 * @param[in]  req  核算请求（与核算入口同一组输入）。
 * @param[out] buf  接收空切段（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap  `buf` 的容量（元素数）。
 * @param[out] n    接收段数（成功时为已写入数；溢出时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法或 `cap < 0`；**或本入口读到的任一宿主递入浮点
 *         为非有限**（NaN / ±Inf）——失败时 `*n` 与 `buf` **均不写**。
 * @retval XN_WRONG_PARTITION **线程已绑定分区**、且**绑定的分区与 `part` 不符**（跨区
 *         引用被拒）。★ **线程未绑定分区时本入口不做分区校验**（直接返回 `XN_OK`）
 *         ——本层是**只读核算**，无分区上下文时**不存在**"跨区串用实体"的事实
 *         （不可知就报不可知，不报"没有"）。
 * @note **2026-10-25 契约订正（公共头 vs 实现行为审计批）——分区闸门的实况**：原文写
 *       的是「`@param[in] part`：残料模型须与本分区同属」与「`@retval
 *       XN_WRONG_PARTITION`：残料模型不属本分区」——**但 `XnStockModel` 没有分区
 *       字段** ⇒ 残料模型**不可携带分区** ⇒ 该条件**在数据模型上不可判定** ⇒
 *       **不可能成立**。实况：分区闸门校验的是**线程当前绑定的分区**与 `part` 是否
 *       一致（`XnThread_CheckPartition`）⇒ 上列 `@param` / `@retval` 已按实况改写。
 *       ⇒ **残料模型的跨区使用由调用方自负责**（本入口**无法**代为拦截）。
 * @note **失败契约**：除 `XN_OVERFLOW` 外的一切失败**必须不**写 `*n` 与
 *       `buf`——写 0 与"没有空切段"不可区分。
 * @note **"没有空切段"是正常结果**：返回 `XN_OK` 且 `*n == 0`。
 * @note 本入口与核算入口复用同一套判读，**同输入必给同输出**；实现层
 *       应当缓存判读结果以避免重复计算，但该优化**不得**改变输出。
 * @note 空切段是**可改**的诊断项：报出它的 Move 区间与工时占比，用户才
 *       能判断是抬刀过高还是区域选择有误。
 * @see XnMaterial_Account
 */
XnStatus XnMaterial_AskAirRuns(int32_t part, const XnMaterialRequest* req,
                                XnMaterialAirRun* buf, int32_t cap, int32_t* n);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_MATERIAL_H */
