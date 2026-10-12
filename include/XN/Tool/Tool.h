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
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos
 *  导出:   XnToolGeom、XnToolKind、XnToolType、XnTool、XnToolOpts、
 *          XnTool_Create、XnTool_Ask、XnToolLib_* 系列
 *  不变量: 直径 > 0；ball 时 cornerR == dia/2；cornerR <= dia/2；
 *          刀柄直径 >= 刀刃直径；刃长 > 0
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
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

/**
 * @brief 创建刀具实体。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts 创建选项（`opts->structSize` 必须为 `sizeof(XnToolOpts)`）。
 * @param[out] out  接收刀具句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_TOOL_FAULT 几何不自洽（如 BULL 给了 cornerR > dia/2）。
 * @note 引擎**不替调用方修正**非法几何：一把 cornerR 超界的刀柄在几何上是
 *       可表达的，但它会让包络计算静默出错，故此处显式拒绝。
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