/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestStockContour.cpp
 *  模块:   tests / Unit（L2 单元层）/ geomprep（L4 几何准备）/ 残料网格轮廓
 *  职责:   对残料列模型的「分层待加工轮廓」与「角区提取」两个入口做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 0.7.0 第 5 波（W-5）组员 A1 的交付落点**（整体替换预置空壳）。
 *
 *      **W-5 之前**：两个入口都是**诚实桩**（恒返 `XN_NOT_IMPLEMENTED`，见
 *      `tools/gates/stubclass-expect.txt` 的 WHOLE 档两条）⇒ 空壳断言的是**桩
 *      行为**。**W-5 起两者都是真实实现**（纯算术、**不依赖 XK**）⇒ 本文件
 *      断言的是**真实行为**。
 *
 *      **构型**：本用例在**默认构型** `-DXN_WITH_XK=OFF` 下运行 ⇒ 顺带证明
 *      两个入口**在无 XK 构型下真实可用**（不是"必须等 XK 才能用"的桩）。
 *
 *      **断言口径（六组，缺一不可）**：
 *        ① **正例**：盒料残料模型 ⇒ `LayerContour` 给出**真实轮廓**（外环 +
 *           型腔洞环，逐点可核）；角区场景 ⇒ `Corner` **检出**角区且记录字段是
 *           **真实聚合**（面积 ＝ 覆盖列数 × cellXY²、中心 ＝ 覆盖列质心）；
 *        ② **反例**：**没有角区**时返回 `XN_OK` 且 `*n == 0`（公共头承诺的
 *           "没有角区是正常结果"**兑现**）；
 *        ③ **保守带边界例**：`r_est < prevToolR <= r_ub` ⇒ **不产出**记录
 *           （**宁可漏清不可过切**）；另测"已清"侧（`r_est >= prevToolR`）；
 *        ④ **容量不足**：`cap` 不足 ⇒ `XN_OVERFLOW` 且 `*n` 写出**需求数**、
 *           `buf` 内容**不得依赖**（本文件断言 `buf` **逐字节未改写**）；
 *        ⑤ **失败路径不改写出参**：除 `XN_OVERFLOW` 外的一切失败 ⇒ `*n` 与
 *           `buf` **逐字节未改写**；`LayerContour` 的 `out` 同理；
 *        ⑥ **越界与非法入参**：层号越界 / 负层号 / `tMin > tMax` / 非有限浮点 /
 *           负前刀半径 / 面限定 ⇒ `XN_BAD_PARAM`。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Mem.h、XN/Core/Status.h、
 *          XN/GeomPrep/Stock.h（毛坯定义）、XN/Setup/StockQuery.h
 *  导出:   用例 Unit.StockContourLayerAndCorner
 *  不变量: 同一残料状态 + 同一查询 ⇒ 逐条判定**逐位相同**（断言里用**解析值**
 *          逐位核对，不依赖实现内部量）；失败路径**不改写**调用方出参
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev2  W-5 组员 A1：整体替换空壳 ⇒ 改为**真实行为**断言
 *                      （`LayerContour` 的环集 / `Corner` 的跨列聚合 / 保守带 /
 *                        溢出需求数 / 失败路径不改写出参 / 越界与非法入参）
 *      2026-10-25  rev1  W-5 负责人预置：空壳占位（待组员 A1 整体替换）
 *============================================================================*/
#include "Framework/Assert.h"
#include "Framework/Runner.h"

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Setup/StockQuery.h"

#include <limits>
#include <string.h>

namespace {

/// XY 网格边长（mm；与 `src/Setup/StockQuery.cpp` 的实现同口径：0.25）
constexpr double kCell = 0.25;

/// 盒毛坯边长（mm；2mm ÷ 0.25mm ⇒ 8×8 列）
constexpr double kSize = 2.0;

/// 盒毛坯半宽（mm；原点在**底面中心** ⇒ 包围盒 `(-1,-1,0) .. (1,1,2)`）
constexpr double kHalf = 1.0;

/// 型腔底高度（mm；截到该高度 ⇒ 该列 `T = F = B` ⇒ **帽厚 0** ⇒ 不是角区列）
constexpr double kFloor = 1.0;

/// 型腔：中央 2×2 列（列下标 `[3, 5) × [3, 5)`）
constexpr int32_t kPocketLo = 3;
constexpr int32_t kPocketHi = 5;

/// 角区**残留条**：型腔外一圈（列下标 `[2, 6) × [2, 6)` 去掉型腔本身 ⇒ 12 列）
constexpr int32_t kStripLo = 2;
constexpr int32_t kStripHi = 6;

/// 构造 2×2×2 mm 的盒毛坯（底面中心为原点；局部 Z 取 `[0, 2]`）
XnStock MakeBlockStock()
{
    XnStock s;
    memset(&s, 0, sizeof(s));
    s.type = XN_STOCK_BLOCK;
    s.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    s.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
    s.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
    s.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    s.size = XnVec3{ kSize, kSize, kSize };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 列中心坐标（工件系 mm；`i`/`j` 为列下标）
XnVec3 ColCenter(int32_t i, int32_t j)
{
    return XnVec3{ -kHalf + (static_cast<double>(i) + 0.5) * kCell,
                   -kHalf + (static_cast<double>(j) + 0.5) * kCell, 0.0 };
}

/// 角区场景：**型腔底 + 残留条**
///
/// ① **型腔**（中央 2×2 列）截到 `z = 1` ⇒ 该处 `T = F = B = 1` ⇒ **帽厚 0**
///    ⇒ 按判据"帽厚必须 > 0"**不参与**角区判定；
/// ② **残留条**（型腔外一圈 12 列）：`SetFloor(1.0)` 把**本地已加工基准面**抬到
///    型腔底高度（`T` 不动 ⇒ 帽厚 ＝ `T − F` ＝ 1 ⇒ **帽在基准面之上**），
///    再 `MarkMachinedColumn` ⇒ **资格**（`machined == YES`）成立 ⇒ 候选角区列；
/// ③ 其余列**未标记**（工具没到过）⇒ **不参与**判定（即使帽厚落在窗口内）。
///
/// @return 残留条的列数（12）。
int32_t BuildCornerScenario(XnStockModel* model)
{
    int32_t nStrip = 0;
    for (int32_t j = kStripLo; j < kStripHi; ++j) {
        for (int32_t i = kStripLo; i < kStripHi; ++i) {
            const XnVec3 c = ColCenter(i, j);
            const bool inPocket = (i >= kPocketLo && i < kPocketHi &&
                                   j >= kPocketLo && j < kPocketHi);
            if (inPocket) {
                XN_CHECK_STATUS(XnStockModel_TrimColumn(model, c.x, c.y, kFloor));
            } else {
                XN_CHECK_STATUS(XnStockModel_SetFloor(model, c.x, c.y, kFloor));
                XN_CHECK_STATUS(XnStockModel_MarkMachinedColumn(model, c.x, c.y));
                ++nStrip;
            }
        }
    }
    return nStrip;
}

/// 造一个"角区查询"（**窗口** + **前刀半径**）
///
/// @note `minPocketR` 字段**不参与** P6 判据（公共头 rev9：它走 `T` 场 ⇒ 帽会
///       把自己的角藏起来）⇒ 这里给一个**非零**值 ⇒ 顺带证明"该字段不参与
///       判定"（改了它 ⇒ 判定结果不变）。
XnStockCornerQuery MakeCornerQuery(double prevToolR, double tMin, double tMax)
{
    XnStockCornerQuery q;
    memset(&q, 0, sizeof(q));
    q.structSize = static_cast<int32_t>(sizeof(XnStockCornerQuery));
    q.face = -1;                    // 全部面（列模型无"面 → 列"映射）
    q.geomSet = XN_HANDLE_NULL;
    q.prevToolR = prevToolR;
    q.tMin = tMin;
    q.tMax = tMax;
    q.minPocketR = 0.5;
    return q;
}

}  // namespace

XN_TEST(Unit, StockContourLayerAndCorner)
{
    XnArena* arena = nullptr;
    XN_REQUIRE_TRUE(XnArena_Create(&arena, nullptr) == XN_OK);
    XN_REQUIRE_TRUE(arena != nullptr);

    const XnStock stock = MakeBlockStock();

    // ═══════════════════════════════════════════════════════════════════════
    // 一、`XnStockQuery_LayerContour`：**正例**（真实轮廓）
    // ═══════════════════════════════════════════════════════════════════════
    XnStockModel* model = nullptr;
    XN_REQUIRE_TRUE(XnStockModel_Create(0, &stock, arena, &model) == XN_OK);
    XN_REQUIRE_TRUE(model != nullptr);

    XnStockBoundary bnd;
    memset(&bnd, 0, sizeof(bnd));
    XN_CHECK_STATUS(XnStockQuery_LayerContour(model, 0, &bnd));

    /* **盒料毛坯 ⇒ 每层都是满的 ⇒ 轮廓 ＝ 盒外轮廓（1 环）**。
     * 解析值（8×8 列、cellXY = 0.25 ⇒ 网格线 `x = -1 + k·0.25`）：
     *   环的拐点（**逆时针**：外环按"占据侧在左"走）＝
     *   `(1,-1) → (1,1) → (-1,1) → (-1,-1)`，末点 ＝ 首点（**显式闭合**）。 */
    XN_CHECK_EQ(bnd.nContour, 1);
    XN_CHECK_EQ(bnd.nPt, 5);
    XN_REQUIRE_TRUE(bnd.pt != nullptr);
    XN_REQUIRE_TRUE(bnd.start != nullptr);
    XN_CHECK_EQ(bnd.start[0], 0);
    const double kOuter[5][2] = {
        {  1.0, -1.0 }, {  1.0,  1.0 }, { -1.0,  1.0 }, { -1.0, -1.0 }, {  1.0, -1.0 }
    };
    for (int32_t k = 0; k < 5; ++k) {
        XN_CHECK_NEAR(bnd.pt[k].x, kOuter[k][0], 1e-12, "解析：轮廓点 X（精确值）");
        XN_CHECK_NEAR(bnd.pt[k].y, kOuter[k][1], 1e-12, "解析：轮廓点 Y（精确值）");
        XN_CHECK_NEAR(bnd.pt[k].z, 0.0, 1e-12, "解析：轮廓点 Z ＝ 层带下沿");
    }

    /* **顶层**：同一圈轮廓，但 Z ＝ 层带下沿（`bbMin.z + 7·0.25` ＝ 1.75）⇒
     * **视图逐次刷新**（不是"随模型存活的陈旧缓存"）。 */
    XN_CHECK_STATUS(XnStockQuery_LayerContour(model, 7, &bnd));
    XN_CHECK_EQ(bnd.nContour, 1);
    XN_CHECK_EQ(bnd.nPt, 5);
    XN_CHECK_NEAR(bnd.pt[0].z, 1.75, 1e-12, "解析：顶层轮廓 Z ＝ 1.75（精确值）");

    // ═══════════════════════════════════════════════════════════════════════
    // 二、`XnStockQuery_LayerContour`：**型腔 ⇒ 洞环**（轮廓仍是真实的）
    // ═══════════════════════════════════════════════════════════════════════
    // 型腔：中央 2×2 列截到 z = 1 ⇒ 该处**帽厚 0** ⇒ 该处**不是待加工材料**
    // ⇒ 每一层的占据位图都缺这一块 ⇒ 轮廓 ＝ **外环 + 洞环**。
    for (int32_t j = kPocketLo; j < kPocketHi; ++j) {
        for (int32_t i = kPocketLo; i < kPocketHi; ++i) {
            const XnVec3 c = ColCenter(i, j);
            XN_CHECK_STATUS(XnStockModel_TrimColumn(model, c.x, c.y, kFloor));
        }
    }
    XN_CHECK_STATUS(XnStockQuery_LayerContour(model, 0, &bnd));
    XN_CHECK_EQ(bnd.nContour, 2);
    XN_CHECK_EQ(bnd.nPt, 10);
    XN_CHECK_EQ(bnd.start[0], 0);
    XN_CHECK_EQ(bnd.start[1], 5);
    /* 洞环的拐点（**顺时针**：洞按同一"占据侧在左"约定走）＝ 型腔边界
     * （型腔 ＝ 列下标 `[3, 5) × [3, 5)` ⇒ 网格线 `x = -1 + 3·0.25 = -0.25`
     * 与 `x = -1 + 5·0.25 = 0.25`）。 */
    const double kHole[5][2] = {
        { -0.25, -0.25 }, { -0.25, 0.25 }, { 0.25, 0.25 }, { 0.25, -0.25 }, { -0.25, -0.25 }
    };
    for (int32_t k = 0; k < 5; ++k) {
        XN_CHECK_NEAR(bnd.pt[5 + k].x, kHole[k][0], 1e-12, "解析：洞环点 X（精确值）");
        XN_CHECK_NEAR(bnd.pt[5 + k].y, kHole[k][1], 1e-12, "解析：洞环点 Y（精确值）");
    }

    // ═══════════════════════════════════════════════════════════════════════
    // 三、`XnStockQuery_LayerContour`：**越界 / 非法入参 / 失败路径不改写出参**
    // ═══════════════════════════════════════════════════════════════════════
    /* **层号越界**：2mm 毛坯 ⇒ 层厚 0.25 ⇒ 层数 8 ⇒ 合法层号 `0..7`。
     * ⚠️ **失败路径不改写 `out`** ⇒ 先填哨兵再逐字节比对。 */
    XnStockBoundary badOut;
    memset(&badOut, 0xA5, sizeof(badOut));
    XnStockBoundary badBefore = badOut;
    XN_CHECK_STATUS_EQ(XnStockQuery_LayerContour(model, 8, &badOut), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&badOut, &badBefore, sizeof(badOut)) == 0);
    XN_CHECK_STATUS_EQ(XnStockQuery_LayerContour(model, -1, &badOut), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&badOut, &badBefore, sizeof(badOut)) == 0);
    /* 空指针 / 不是本实现创建的模型 ⇒ `XN_BAD_PARAM`，出参逐字节未改写。 */
    XN_CHECK_STATUS_EQ(XnStockQuery_LayerContour(model, 0, nullptr), XN_BAD_PARAM);
    XnStockModel fake;
    memset(&fake, 0, sizeof(fake));
    fake.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS_EQ(XnStockQuery_LayerContour(&fake, 0, &badOut), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&badOut, &badBefore, sizeof(badOut)) == 0);

    // ═══════════════════════════════════════════════════════════════════════
    // 四、`XnStockQuery_Corner`：**反例**（没有角区 ⇒ 正常结果）
    // ═══════════════════════════════════════════════════════════════════════
    /* **来源未指定（`XN_STOCKSRC_NONE`）⇒ 全部列读出 `XN_MACHINED_NA`**
     * ⇒ **无资格列** ⇒ **无角区是正常结果**（`XN_OK` 且 `*n == 0`）——
     * 这正是公共头此前"尚未兑现"的那一条。 */
    XnStockModel* plain = nullptr;
    XN_REQUIRE_TRUE(XnStockModel_Create(0, &stock, arena, &plain) == XN_OK);
    XN_REQUIRE_TRUE(plain != nullptr);
    XnStockCorner recs[4];
    memset(recs, 0, sizeof(recs));
    int32_t n = -1;
    XnStockCornerQuery q = MakeCornerQuery(1.0, 0.5, 3.0);
    XN_CHECK_STATUS(XnStockQuery_Corner(plain, &q, recs, 4, &n));
    XN_CHECK_EQ(n, 0);

    // ═══════════════════════════════════════════════════════════════════════
    // 五、`XnStockQuery_Corner`：**正例**（检出角区 ＋ 真实聚合）
    // ═══════════════════════════════════════════════════════════════════════
    XnStockModel* corner = nullptr;
    XN_REQUIRE_TRUE(XnStockModel_Create(0, &stock, arena, &corner) == XN_OK);
    XN_REQUIRE_TRUE(corner != nullptr);
    /* 来源**必须携带**"已加工面标记"（否则资格列恒为 `NA` ⇒ 无角区）。 */
    XN_CHECK_STATUS(XnStockModel_SetSource(corner, XN_STOCKSRC_SIMULATED));
    const int32_t nStrip = BuildCornerScenario(corner);
    XN_CHECK_EQ(nStrip, 12);

    memset(recs, 0, sizeof(recs));
    n = -1;
    XN_CHECK_STATUS(XnStockQuery_Corner(corner, &q, recs, 4, &n));
    /* **1 个角区**（12 列的残留条是 4 连通的 ⇒ 聚成一片）⇒ 记录级**真实聚合**：
     * 面积 ＝ 12 × 0.25² ＝ 0.75 mm²；中心 ＝ 覆盖列**质心**（对称 ⇒ 0,0）。 */
    XN_CHECK_EQ(n, 1);
    XN_REQUIRE_TRUE(n == 1);
    XN_CHECK_NEAR(recs[0].area, 0.75, 1e-12, "解析：面积 ＝ 覆盖列数 × cellXY²");
    XN_CHECK_NEAR(recs[0].center.x, 0.0, 1e-12, "解析：质心 X（对称 ⇒ 0）");
    XN_CHECK_NEAR(recs[0].center.y, 0.0, 1e-12, "解析：质心 Y（对称 ⇒ 0）");
    XN_CHECK_NEAR(recs[0].center.z, 1.5, 1e-12, "解析：质心 Z ＝ 帽中面 `(F+T)/2`");
    XN_CHECK_NEAR(recs[0].maxThk, 1.0, 1e-12, "解析：区内最大帽厚 ＝ T − F ＝ 1");
    XN_CHECK_TRUE(recs[0].minPocketR > 0.0);          // T 场口径的正值（有限）
    XN_CHECK_TRUE(recs[0].minPocketR < 1e6);
    /* **派生法向**（诚实口径）：帽立在**水平**基准面上 ⇒ 外法向 `(0,0,1)`。 */
    XN_CHECK_NEAR(recs[0].normal.x, 0.0, 1e-12, "解析：派生法向 X");
    XN_CHECK_NEAR(recs[0].normal.y, 0.0, 1e-12, "解析：派生法向 Y");
    XN_CHECK_NEAR(recs[0].normal.z, 1.0, 1e-12, "解析：派生法向 Z ＝ +1");
    /* **面未定**：列模型无"面 → 列"映射 ⇒ `face` 恒为 `-1`。 */
    XN_CHECK_EQ(recs[0].face, -1);

    /* **`minPocketR` 不参与 P6 判据**（公共头 rev9：它走 `T` 场）⇒ 改它的值
     * ⇒ 判定结果**逐位不变**。 */
    XnStockCornerQuery q2 = q;
    q2.minPocketR = 99.0;
    XnStockCorner recs2[4];
    memset(recs2, 0, sizeof(recs2));
    int32_t n2 = -1;
    XN_CHECK_STATUS(XnStockQuery_Corner(corner, &q2, recs2, 4, &n2));
    XN_CHECK_EQ(n2, n);
    XN_CHECK_NEAR(recs2[0].area, recs[0].area, 1e-12, "解析：判定与 `minPocketR` 无关");

    // ═══════════════════════════════════════════════════════════════════════
    // 六、`XnStockQuery_Corner`：**保守带 / 已清 ⇒ 不产出**（宁可漏清不可过切）
    // ═══════════════════════════════════════════════════════════════════════
    /* 残留条列的 `r_est` ＝ 0.125mm（到最近 `F` 台阶：外侧未加工列 `F = 0`）
     * ⇒ `r_ub` ＝ 0.375mm。
     *   · `prevToolR = 0.2` ⇒ `r_est(0.125) < 0.2 <= r_ub(0.375)` ⇒ **保守带**
     *     ⇒ 两个方向的充分条件都不成立 ⇒ **不产出**记录；
     *   · `prevToolR = 0.1` ⇒ `r_est(0.125) >= 0.1` ⇒ 前刀**确定进得去**
     *     ⇒ **已清** ⇒ **不产出**记录。 */
    const double kBand[2] = { 0.2, 0.1 };
    for (int32_t c = 0; c < 2; ++c) {
        XnStockCornerQuery qb = MakeCornerQuery(kBand[c], 0.5, 3.0);
        XnStockCorner recsB[4];
        memset(recsB, 0, sizeof(recsB));
        int32_t nB = -1;
        XN_CHECK_STATUS(XnStockQuery_Corner(corner, &qb, recsB, 4, &nB));
        XN_CHECK_EQ(nB, 0);
    }

    // ═══════════════════════════════════════════════════════════════════════
    // 七、`XnStockQuery_Corner`：**容量不足** ⇒ `XN_OVERFLOW` ＋ 需求数
    // ═══════════════════════════════════════════════════════════════════════
    /* `cap = 0` 而需求为 1 ⇒ `XN_OVERFLOW`；`*n` 写出**需求数**；`buf` 内容
     * **不得依赖**（本文件断言 `buf` **逐字节未改写**）。 */
    XnStockCorner ovf[4];
    memset(ovf, 0x5A, sizeof(ovf));
    XnStockCorner ovfBefore[4];
    memcpy(ovfBefore, ovf, sizeof(ovf));
    int32_t nOvf = -1;
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &q, ovf, 0, &nOvf), XN_OVERFLOW);
    XN_CHECK_EQ(nOvf, 1);
    XN_CHECK_TRUE(memcmp(ovf, ovfBefore, sizeof(ovf)) == 0);

    // ═══════════════════════════════════════════════════════════════════════
    // 八、`XnStockQuery_Corner`：**失败路径不改写 `*n` 与 `buf`**
    // ═══════════════════════════════════════════════════════════════════════
    XnStockCorner failBuf[4];
    memset(failBuf, 0xA5, sizeof(failBuf));
    XnStockCorner failBefore[4];
    memcpy(failBefore, failBuf, sizeof(failBuf));
    int32_t nFail = 0x5A5A5A5A;
    XnStockCornerQuery bad = q;

    /* 窗口倒置 */
    XnStockCornerQuery qInverted = q;
    qInverted.tMin = 5.0;
    qInverted.tMax = 1.0;
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &qInverted, failBuf, 4, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    /* 非有限浮点入参（`NaN`） */
    XnStockCornerQuery qNan = q;
    qNan.prevToolR = std::numeric_limits<double>::quiet_NaN();
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &qNan, failBuf, 4, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    /* 负前刀半径（越契约；与 `XnStockQuery_Reach` 同款） */
    XnStockCornerQuery qNeg = q;
    qNeg.prevToolR = -1.0;
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &qNeg, failBuf, 4, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    /* `structSize` 不符（版本化打头 ⇒ 尺寸须精确匹配） */
    bad.structSize = static_cast<int32_t>(sizeof(XnStockCornerQuery)) - 1;
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &bad, failBuf, 4, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    /* **面限定不可答**（模型无"面 → 列"映射 ⇒ **不谎称已按面过滤**） */
    XnStockCornerQuery qFace = q;
    qFace.face = 0;
    qFace.geomSet = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &qFace, failBuf, 4, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    /* 空指针 / 负容量 */
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &q, failBuf, 4, nullptr),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(corner, &q, failBuf, -1, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    /* 不是本实现创建的模型 */
    XN_CHECK_STATUS_EQ(XnStockQuery_Corner(&fake, &q, failBuf, 4, &nFail),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(failBuf, failBefore, sizeof(failBuf)) == 0);
    XN_CHECK_EQ(nFail, 0x5A5A5A5A);

    XnArena_Destroy(arena);
}
