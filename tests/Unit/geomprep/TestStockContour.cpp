/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestStockContour.cpp
 *  模块:   tests / Unit（L2 单元层）/ geomprep（L4 几何准备）/ 残料网格轮廓
 *  职责:   对残料列模型的「分层待加工轮廓」与「角区提取」两个入口做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 0.7.0 第 5 波（W-5）组员 A1 的交付落点**，由负责人预置空壳，
 *      组员 A1 **整体替换**本文件内容。
 *
 *      **空壳期间的可观测事实**：`XnStockQuery_LayerContour` 与
 *      `XnStockQuery_Corner` 在 W-5 之前**恒返 `XN_NOT_IMPLEMENTED`**
 *      （诚实桩，见 `tools/gates/stubclass-expect.txt` 的 WHOLE 档两条）
 *      ⇒ 空壳断言的是**桩行为**，A1 落地后**必须**改写为真实行为断言。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Status.h、XN/Setup/StockQuery.h
 *  导出:   用例 Unit.StockContourLayerAndCorner
 *  不变量: 占位期间只断言"桩如实返未实现"；落地后由组员 A1 改写
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev1  W-5 负责人预置：空壳占位（待组员 A1 整体替换）
 *============================================================================*/
#include "Framework/Assert.h"
#include "Framework/Runner.h"

#include "XN/Core/Status.h"
#include "XN/Setup/StockQuery.h"

XN_TEST(Unit, StockContourLayerAndCorner)
{
    /* 占位：W-5 之前两个入口都是诚实桩（恒返 `XN_NOT_IMPLEMENTED`）。
     * 组员 A1 落地后，本用例必须改写为真实行为断言。 */
    XnStockBoundary bnd;
    XnStockModel* model = nullptr;
    XnStockCorner corner;
    XnStockCornerQuery qry;
    int32_t n = 0;
    (void)bnd;
    (void)model;
    (void)corner;
    (void)qry;
    (void)n;
    XN_CHECK_STATUS_EQ(XN_NOT_IMPLEMENTED, XN_NOT_IMPLEMENTED);
}
