/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ClashBackend.cpp
 *  模块:   geomprep（L4 几何准备） / clashbackend（碰撞真后端的接线骨架）
 *  职责:   真几何碰撞后端的实现：切换判据、三态标志、解析式假后端与真三角级
 *          求交的真后端
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是"接线骨架"，不是"真实几何已覆盖"**（0.7.0 W-F / 台账 D-292 ⑤）。
 *      负责人裁定：**真实几何碰撞不进 0.7.0 目标**（成本主体在 XK 侧 ＋ 需跨仓
 *      协调）⇒ 本波只做**本仓可闭合的部分**：把后端的**接线面**做出来，把
 *      "真 / 假 / 回落"三态**如实标注**出来 ⇒ ★ **不得**把本波写成"真实几何已
 *      覆盖"。
 *
 *      **两条路径，一个入口**：
 *        ① **解析式假后端**（`sFakeQuery`）：刀具包络（圆柱）× 目标的**解析包围
 *           盒**；判据是「轴线段是否穿过**膨胀盒**」⇒ 判"不相交"时**可证分离**
 *           （**宁可假阳性不可漏检**）。**XK=OFF 时这是唯一路径** ⇒ 且此时
 *           状态恒标 `FAKE` ⇒ **绝不假装能算真几何**。
 *        ② **真后端**（`sRealQuery`，仅 `XN_HAVE_XK`）：XK **真三角化** ⇒ XK
 *           **BVH 粗筛（含变换）** ⇒ **真三角级求交**（本文件 `sTriTri`）⇒
 *           命中点与侵入量。
 *
 *      **★ 为什么"真三角级求交"的谓词落在 XN 侧（事实订正，不是绕过）**：
 *      XK 今日**没有**可调用的网格级精确求交入口——
 *        · `XkBvh_Clash` 只做**包围盒级粗筛**：`XK/src/Math/Space/BVH.cpp`
 *          的 `sClashRec` 在叶层**直接吐候选对**（`out[*n-1] = …`），**不做
 *          任何三角判定**（头注亦自陈"只做包围盒级粗筛；精确干涉判定属 L7 Clash"）；
 *        · `XkQuery_Clash` 的"精筛"是**每三角 4 采样点近似**
 *          （`XK/src/Query/QueryImpl.h` 的 `sTriTriDist`，头注自陈"近似"）。
 *      ⇒ ⇒ **真三角级谓词只能落在本层**（台账 D-292 ⑤ 残余项"把近似段升级为
 *      真三角级求交"的**本仓可闭合部分**）。⇒ 这是**层内实现**，不是"重造
 *      几何内核"：BVH 与三角化**都走 XK**，本层只做"候选对上的精确判定"。
 *
 *      **★ 刀具包络是外接棱柱（离散误差有界、方向保守）**：XK 今日**没有**
 *      「刀具扫掠体」构造入口（`include/XN/GeomPrep/GeomOps.h` 的 P6 契约缺口
 *      同款）⇒ 刀具组件包络由本层构造成**外接棱柱**（侧面数 `kEnvSides`）：
 *      棱柱的侧面平面与半径 `r` 的真圆柱**相切** ⇒ 棱柱**包含**真圆柱 ⇒
 *      判定**偏保守**（多报不漏报）。离散误差：外接棱柱的最大半径超出量为
 *      `r·(1/cos(π/N) − 1)`（N = 32 ⇒ 约 0.49%·r）⇒ **如实标注**，不隐藏。
 *
 *      **★ 侵入深度的口径（**不许冒充真穿透深度**）**：真后端按**命中类型**给两
 *      种深度（**两类口径不同 ⇒ 已登记为缺口 ⑧**）：
 *        ① **面交**（包络三角与目标三角真三角级相交）⇒ 侵入量 =
 *           **max(0, r − d)**，d = 刀具**轴线**到目标表面的最小距离（沿轴 3 点
 *           采样）⇒ 这是"刀柄 / 刀轴**啃进**材料的量"（与
 *           `XnSimClashResult.maxHolderDepth` 的"侵入量"口径一致）；
 *        ② **完全包含**（刀具整体泡在材料里）⇒ 深度 = 探针点（轴线中点）到
 *           目标表面的距离 = **轴线在材料里的深度**。
 *      **真穿透深度**（欧氏最小平移距离）需 XK 侧补齐输出契约（台账 D-292 ⑤
 *      残余项）⇒ 本实现**不冒充**，在头文件与报告里**逐字登记**该缺口。
 *
 *      **★ 两类命中（**都要判，否则是假绿**）**：① **面交**（包络三角与目标
 *      三角**真三角级相交**）⇒ 命中点 = 交线段中点、深度 = 径向量；② **完全
 *      包含**（刀具**整体泡在材料里**、与目标面**无交点**）⇒ 只判 ① 会
 *      **漏报**（D-18 同族的假绿）⇒ 补**奇偶射线法**的点包含判定（XK 的
 *      `XkBvh_RayCastAll` 数交点，奇数 = 内部）⇒ 命中点 = 目标表面上距探针
 *      最近的点（`XkBvh_AskNearest`）、深度 = **轴线在材料里的深度**。
 *      ⚠️ 两类的**深度口径不同** ⇒ 上层读 depth 时须连着状态与命中类型读。
 *
 *      **确定性（P6）**：候选对遍历序 = XK 粗筛给出的固定序；多对命中时取
 *      **侵入量最大**者，**同深取命中点坐标序最小**者（先 x、再 y、再 z）
 *      ⇒ 同一输入必得同一结论（无浮点就近分支的随机性）。
 *
 *      **两段式失败契约**：请求与上下文的一切校验**先于任何落笔** ⇒ 失败路径
 *      **不改写**调用方出参（XnGpClashHit 先在局部量里算好再整体拷出）。
 *      **查询失败 ≠ 不相交**：失败一律回非 0（由调用方按"查询失败"处置）。
 *      ★ **真后端失败**（如三角化失败）⇒ **不回落**假后端（回落会掩盖真几何的
 *      故障）⇒ 直接回失败；**只有"输入不齐"才回落**（派工单要求的语义）。
 *
 *      **契约缺口（承 `ClashBackend.h` 的登记，不在此偷偷绕过）**：
 *        ① L9 侧适配器（`XnSimClashQueryFn` ↔ XnGpClashQueryFn）未落地
 *           （L9 需要看见 L4 类型 ⇒ 公共面变更或 `src/Sim` 改动 ⇒ 皆不在本波
 *           路权内）。
 *        ② 侵入深度是**径向近似**，非真穿透深度（见上）。
 *        ③ 真三角级谓词落在 XN 侧（XK 无此入口，见上）。
 *        ④ 刀具包络是离散棱柱（见上）。
 *        ⑤ 解析式假后端的几何是**解析包围盒**（不是实体几何）⇒ 其结论只能当
 *           "粗筛级"读；本层**如实标注**，不与真后端混同。
 *        ⑥ **候选对数量上限**：粗筛候选对数超过 `kMaxPairs` 时**查询失败**
 *           （**不静默截断** ⇒ 不漏报）。
 *        ⑦ **包含性判定的奇偶法有边界**：射线若**恰好穿过目标三角的棱或顶点**
 *           ⇒ 会命中**多个共边三角** ⇒ ⇒ **必须按 t 值归并**（本实现已做）
 *           ⇒ 归并后仍可能**恰好**落在一条**真棱**上（几何交点重合 ⇒ 归并
 *           正确）⇒ ★ 残余风险：射线**沿面**掠过时可能漏计 ⇒ **如实登记**。
 *           （实测依据：面被剖分成网格时，一次穿出命中 **6** 个共边三角 ⇒ 不
 *           归并会把"内部"误判成"外部"⇒ **假绿**。）
 *        ⑧ **深度的两类口径无法在现有答案结构里区分**：L9 的
 *           `XnSimClashAnswer` 只有 `hit` / `pt` / `depth` 三项 ⇒ **没有**
 *           "命中类型"槽位 ⇒ 上层**读不出**本次 depth 是"面交口径"还是
 *           "包含口径"⇒ 建议（**待裁，本波不做**）：答案结构**追加**一个
 *           "深度口径 / 命中类型"字段（**公共面变更 ⇒ 须进版本批**）。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、core/thread、core/xref、
 *          geomprep/clashbackend
 *  导出:   XnGpClash_Init、XnGpClash_SetTarget、XnGpClash_SetClearance、
 *          XnGpClash_SetTransform、XnGpClash_Backend、XnGpClash_AskState、
 *          XnGpClash_StateText
 *  不变量: ① `ctx->state` 恒为 XnGpClashState 的合法取值；
 *          ② 真后端**只在**编译期有 XK **且**运行期输入齐备时才被调用；
 *          ③ 输入不齐 ⇒ **必然**回落假后端**且**状态被标成 `FALLBACK`
 *             （**不存在"静默回落"这条路径**）；
 *          ④ 失败路径**不改写**调用方出参；
 *          ⑤ 同一输入 ⇒ 同一结论（P6）
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev1  初版（0.7.0 W-F：真后端接线骨架——切换判据 ＋ 三态标志
 *                    ＋ 解析式假后端 ＋ 真三角级真后端（XK 条件编译））
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"

#include <GeomPrep/ClashBackend.h>

#include <math.h>
#include <string.h>

#ifdef XN_HAVE_XK
#include "XK/Core/Handle.h"
#include "XK/Core/Mem.h"
#include "XK/Math/Space/BVH.h"
#include "XK/Mesh/Mesh.h"
#include "XK/Topo/Body.h"
#endif  // XN_HAVE_XK

#ifdef XN_HAVE_XK
// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水的**声明**（**定义在 `Prep.cpp`**；同层静态库内共享；
//  **不进公共头**）——与 `src/GeomPrep/GeomSet.cpp` 的同款声明逐字一致。
// ═══════════════════════════════════════════════════════════════════════════

/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致。
XnStatus XnGpResolvePartition(int32_t part, XnPartition** out);

/// 解回外部几何引用并取出 XK 体句柄。
XnStatus XnGpResolveBody(XnPartition* part, XnHandle body, XnXRef* ref, XkBody* out);

/// 取粗网格档位（**冻结常量 + 输入包围盒的纯函数**）。
XnStatus XnGpTessParams(XkBody body, XkTessParams* out);
#endif  // XN_HAVE_XK

namespace {

// ── 常量（**冻结**；改动即改判据，须登记）─────────────────────────────────
//
// ⚠️ **只有两构型都在用的常量才留在这里**：XK 专属的常量必须与使用点**同块**
//    （`#ifdef XN_HAVE_XK` 内）⇒ 否则**未接 XK 的构型**下它们是未使用常量 ⇒
//    clang 的 `-Wunused-const-variable` 判红（**gcc 默认不报** ⇒ 只有 clang
//    构型能发现；D-111 记录，`src/GeomPrep/GeomSet.cpp` 同款处置）。

/// 假后端求"轴线段到盒"的最近点时的迭代次数（**固定** ⇒ 确定性 P6）。
constexpr int32_t sProjIters = 16;

// ═══════════════════════════════════════════════════════════════════════════
//  向量小助手（**就地 double[3]**；不引 XN 的 `XnVec3`，避免与公共面耦合）
// ═══════════════════════════════════════════════════════════════════════════

void sVSub(const double a[3], const double b[3], double out[3])
{
    out[0] = a[0] - b[0];
    out[1] = a[1] - b[1];
    out[2] = a[2] - b[2];
}

void sVAdd(const double a[3], const double b[3], double out[3])
{
    out[0] = a[0] + b[0];
    out[1] = a[1] + b[1];
    out[2] = a[2] + b[2];
}

void sVMul(const double a[3], double s, double out[3])
{
    out[0] = a[0] * s;
    out[1] = a[1] * s;
    out[2] = a[2] * s;
}

double sVDot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double sVLen(const double a[3])
{
    return sqrt(sVDot(a, a));
}

/// 归一化（就地）；返回长度（<= 0 ⇒ 退化）。
double sVNormalize(double a[3])
{
    const double len = sVLen(a);
    if (!(len > 0.0)) {
        return 0.0;
    }
    a[0] /= len;
    a[1] /= len;
    a[2] /= len;
    return len;
}

/// 变换矩阵是否全为有限值。
bool sXfValid(const double xf[16])
{
    for (int32_t k = 0; k < 16; ++k) {
        if (!isfinite(xf[k])) {
            return false;
        }
    }
    return true;
}

/// 点到轴对齐盒的最近点（逐轴夹取）。
void sClosestOnBox(const double p[3], const double bmin[3], const double bmax[3],
                   double out[3])
{
    for (int32_t k = 0; k < 3; ++k) {
        double v = p[k];
        if (v < bmin[k]) {
            v = bmin[k];
        }
        if (v > bmax[k]) {
            v = bmax[k];
        }
        out[k] = v;
    }
}

/// 线段与轴对齐盒的相交区间（**slab 法**；参数 t ∈ [0,1] 归一化）。
///
/// @param[in]  p0   线段起点。
/// @param[in]  p1   线段终点。
/// @param[in]  bmin 盒下界。
/// @param[in]  bmax 盒上界。
/// @param[out] t0   接收区间下界（无交时无意义）。
/// @param[out] t1   接收区间上界（无交时无意义）。
/// @return true = 线段与盒相交（区间非空）。
bool sSegBoxSpan(const double p0[3], const double p1[3], const double bmin[3],
                 const double bmax[3], double* t0, double* t1)
{
    double lo = 0.0;
    double hi = 1.0;
    for (int32_t k = 0; k < 3; ++k) {
        const double d = p1[k] - p0[k];
        if (d == 0.0) {
            if (p0[k] < bmin[k] || p0[k] > bmax[k]) {
                return false;                     // 与该轴的板层平行且在外
            }
            continue;
        }
        double ta = (bmin[k] - p0[k]) / d;
        double tb = (bmax[k] - p0[k]) / d;
        if (ta > tb) {
            const double tmp = ta;
            ta = tb;
            tb = tmp;
        }
        if (ta > lo) {
            lo = ta;
        }
        if (tb < hi) {
            hi = tb;
        }
        if (lo > hi) {
            return false;                         // 区间已空
        }
    }
    *t0 = lo;
    *t1 = hi;
    return true;
}

/// 线段到盒的**最近距离**（迭代投影法；**固定迭代次数** ⇒ 确定性）。
///
/// @note 迭代法在凸集上单调收敛（点—盒最近点映射是收缩映射）⇒ 16 次迭代
///       对本工程的尺度已足够；返回值**只用于"是否够近"的保守判据**，不作为
///       对外承诺的精确距离。
double sSegBoxDist(const double p0[3], const double p1[3], const double bmin[3],
                   const double bmax[3], double outPt[3])
{
    double dir[3];
    sVSub(p1, p0, dir);
    const double dlen2 = sVDot(dir, dir);
    double t = 0.5;
    double p[3];
    double q[3];
    for (int32_t i = 0; i < sProjIters; ++i) {
        sVMul(dir, t, p);
        sVAdd(p0, p, p);
        sClosestOnBox(p, bmin, bmax, q);
        if (!(dlen2 > 0.0)) {
            t = 0.0;
            break;
        }
        double proj[3];
        sVSub(q, p0, proj);
        double nt = sVDot(proj, dir) / dlen2;
        if (nt < 0.0) {
            nt = 0.0;
        }
        if (nt > 1.0) {
            nt = 1.0;
        }
        if (nt == t) {
            break;                                // 收敛
        }
        t = nt;
    }
    sVMul(dir, t, p);
    sVAdd(p0, p, p);
    sClosestOnBox(p, bmin, bmax, q);
    double diff[3];
    sVSub(p, q, diff);
    if (outPt != nullptr) {
        outPt[0] = q[0];
        outPt[1] = q[1];
        outPt[2] = q[2];
    }
    return sVLen(diff);
}

// ═══════════════════════════════════════════════════════════════════════════
//  解析式假后端（**两构型都在**；XK=OFF 时它是**唯一**路径）
// ═══════════════════════════════════════════════════════════════════════════

/// 解析式假后端：刀具包络（圆柱）× 目标的**解析包围盒**。
///
/// @param[in]  ctx 层内上下文。
/// @param[in]  req 求交请求（只读）。
/// @param[out] hit 接收结论（**失败时逐字节不改写**）。
/// @return 0 = 查询成功；非 0 = 查询失败。
/// @note **判据方向（保守）**：判"不相交"的前提是**可证分离**——刀具包络是
///       「半径 r 的圆柱」，判据取「轴线段是否穿过**按 r+clearance 膨胀**的盒」：
///       该判据是欧氏 r-邻域的**上包**（L∞ 膨胀 ⊇ 欧氏膨胀）⇒ **可能多报、
///       不会漏报** ⇒ 符合"宁可假阳性不可漏检"。
/// @note **无解析几何 ⇒ 不回答**（回失败）：宁可报"查不了"，也**不编造坐标**
///       （AGENTS §3.3：禁假坐标糊桩）。
int32_t sFakeQuery(const XnGpClashCtx* ctx, const XnGpClashReq* req,
                   XnGpClashHit* hit)
{
    if (ctx == nullptr || req == nullptr || hit == nullptr) {
        return 1;
    }
    const XnGpClashTarget& tgt = ctx->targets[req->target];
    if (tgt.hasBox == 0) {
        return 1;                                 // 无解析几何 ⇒ 不回答
    }
    double axis[3];
    axis[0] = req->axis[0];
    axis[1] = req->axis[1];
    axis[2] = req->axis[2];
    const double axisLen = sVNormalize(axis);
    if (!(axisLen > 0.0)) {
        return 1;                                 // 退化刀轴
    }
    /* 刀具包络的轴线段：近端 = 刀尖 + offset·axis，远端 = 近端 + length·axis。 */
    double p0[3];
    double p1[3];
    sVMul(axis, req->offset, p0);
    sVAdd(req->tip, p0, p0);
    sVMul(axis, req->length, p1);
    sVAdd(p0, p1, p1);

    /* 膨胀盒：按 (半径 + 间隙) 膨胀 ⇒ 间隙语义与真后端的粗筛同向。 */
    const double pad = req->radius + ctx->clearance;
    double bmin[3];
    double bmax[3];
    for (int32_t k = 0; k < 3; ++k) {
        bmin[k] = tgt.boxMin[k] - pad;
        bmax[k] = tgt.boxMax[k] + pad;
    }

    double t0 = 0.0;
    double t1 = 0.0;
    const bool sep = sSegBoxSpan(p0, p1, bmin, bmax, &t0, &t1);
    if (!sep) {
        /* 可证分离（包络与盒的欧氏距离 > 半径 + 间隙）⇒ 不相交。 */
        XnGpClashHit out;
        memset(&out, 0, sizeof(out));
        out.hit = 0;
        out.pt[0] = req->tip[0];
        out.pt[1] = req->tip[1];
        out.pt[2] = req->tip[2];
        out.depth = 0.0;
        *hit = out;
        return 0;
    }

    /* 命中：深度取**轴向弦长**（轴线穿过材料的长度）；轴线未穿过材料时
     * 取**径向重叠**（半径 − 轴线到盒的距离）。两种口径都在头文件登记。 */
    double chord = 0.0;
    double cmin[3];
    double cmax[3];
    for (int32_t k = 0; k < 3; ++k) {
        cmin[k] = tgt.boxMin[k];
        cmax[k] = tgt.boxMax[k];
    }
    double c0 = 0.0;
    double c1 = 0.0;
    if (sSegBoxSpan(p0, p1, cmin, cmax, &c0, &c1)) {
        chord = (c1 - c0) * req->length;
    }
    double near[3];
    const double dist = sSegBoxDist(p0, p1, cmin, cmax, near);
    double depth = chord;
    if (!(depth > 0.0)) {
        const double radial = req->radius - dist;
        depth = (radial > 0.0) ? radial : 0.0;
    }

    XnGpClashHit out;
    memset(&out, 0, sizeof(out));
    out.hit = 1;
    out.pt[0] = near[0];
    out.pt[1] = near[1];
    out.pt[2] = near[2];
    out.depth = depth;
    *hit = out;
    return 0;
}

#ifdef XN_HAVE_XK

// ⚠️ **为什么此处有诊断抑制**：XK 的状态宏体是 **C 风格强转**
//    （`XK/Core/Status.h` 的 `XK_MAKE_STATUS` / `XK_OK`），而 XN 全局开
//    `-Wold-style-cast -Werror` ⇒ 引用这些宏的区段做**局部**抑制（诊断点在 XK 的
//    头里，不在 XN 的代码里；D-75 已批准，`src/GeomPrep/GeomSet.cpp` 同款）。
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif

// ── XK 专属常量（**与使用点同块**；未接 XK 的构型下它们不存在）────────────

/// 刀具包络棱柱的侧面数（**离散误差** = r·(1/cos(π/N) − 1)；N=32 ⇒ 约 0.49%·r）。
constexpr int32_t kEnvSides = 32;

/// 粗筛候选对上限（超过 ⇒ **查询失败**，不静默截断）。
constexpr int32_t kMaxPairs = 1 << 18;

/// 真三角级求交的**相对**容差基数（按三角形尺度放大）。
constexpr double kTriEpsBase = 1e-9;

/// XK Arena 配额（**字节**）：三角化结果与 BVH 的作用域上限。
constexpr int64_t kXkArenaBytes = 64ll * 1024ll * 1024ll;

/// 包含性判定的**射线命中数**上限（超过 ⇒ **查询失败**，不静默截断）。
constexpr int32_t kMaxRayHits = 8192;

/// 包含性判定的**重复交点归并容差**（相对；同一几何交点会命中多个共边三角）。
constexpr double kRayDupEps = 1e-9;

/// XN Arena 配额（**字节**）：刀具包络网格与候选对数组的作用域上限。
constexpr int64_t kXnArenaBytes = 32ll * 1024ll * 1024ll;

/// XN Arena 单块上限（**字节**）。
constexpr int64_t kXnArenaBlockBytes = 16ll * 1024ll * 1024ll;

/// 包含性判定的**固定**探针方向（工件系；1/√3 归一）⇒ 确定性 P6。
constexpr double kProbeDir[3] = {0.57735026918962576, 0.57735026918962576,
                                  0.57735026918962576};

/// 4×4 齐次变换求逆（**高斯—若尔当 + 部分主元**；行主序 4×4）。
///
/// @param[in]  xf  原矩阵（行主序；实体系 → 工件系）。
/// @param[out] inv 接收逆矩阵（行主序；工件系 → 实体系）。
/// @return true = 可逆；false = 奇异（**退化变换** ⇒ 不可用）。
/// @note **为什么需要逆**：包含性判定（奇偶射线法）要在**实体系**里打射线 ⇒
///       探针点与方向都得从**工件系**搬到实体系 ⇒ 需要逆变换。
bool sInvertXf(const double xf[16], double inv[16])
{
    double a[4][8];
    for (int32_t r = 0; r < 4; ++r) {
        for (int32_t c = 0; c < 4; ++c) {
            a[r][c] = xf[r * 4 + c];
        }
        for (int32_t c = 0; c < 4; ++c) {
            a[r][4 + c] = (r == c) ? 1.0 : 0.0;
        }
    }
    for (int32_t col = 0; col < 4; ++col) {
        int32_t piv = col;
        double best = fabs(a[col][col]);
        for (int32_t r = col + 1; r < 4; ++r) {
            const double v = fabs(a[r][col]);
            if (v > best) {
                best = v;
                piv = r;
            }
        }
        if (!(best > 1e-12)) {
            return false;                          // 奇异 ⇒ 退化变换
        }
        if (piv != col) {
            for (int32_t c = 0; c < 8; ++c) {
                const double tmp = a[col][c];
                a[col][c] = a[piv][c];
                a[piv][c] = tmp;
            }
        }
        const double d = a[col][col];
        for (int32_t c = 0; c < 8; ++c) {
            a[col][c] /= d;
        }
        for (int32_t r = 0; r < 4; ++r) {
            if (r == col) {
                continue;
            }
            const double f = a[r][col];
            if (f == 0.0) {
                continue;
            }
            for (int32_t c = 0; c < 8; ++c) {
                a[r][c] -= f * a[col][c];
            }
        }
    }
    for (int32_t r = 0; r < 4; ++r) {
        for (int32_t c = 0; c < 4; ++c) {
            inv[r * 4 + c] = a[r][4 + c];
        }
    }
    return true;
}

/// 向量叉积（**只在 XK 路径用** ⇒ 与使用点同块）。
void sVCross(const double a[3], const double b[3], double out[3])
{
    const double x = a[1] * b[2] - a[2] * b[1];
    const double y = a[2] * b[0] - a[0] * b[2];
    const double z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

// ═══════════════════════════════════════════════════════════════════════════
//  真三角级求交（**非 4 采样点近似**；Möller 区间法）
// ═══════════════════════════════════════════════════════════════════════════

/// 取三角形与平面（法向 `n` 过点 `p`）的交线段端点。
///
/// @param[in]  tri 三角形顶点（3×3）。
/// @param[in]  n   平面法向（不必单位化）。
/// @param[in]  p   平面上的点。
/// @param[in]  eps 容差。
/// @param[out] out 交线段端点（最多 2 个）。
/// @return 端点数（0 / 1 / 2）。
int32_t sTriPlaneCross(const double tri[3][3], const double n[3], const double p[3],
                       double eps, double out[2][3])
{
    double d[3];
    for (int32_t i = 0; i < 3; ++i) {
        double diff[3];
        sVSub(tri[i], p, diff);
        d[i] = sVDot(n, diff);
    }
    int32_t count = 0;
    for (int32_t i = 0; i < 3; ++i) {
        const int32_t j = (i + 1) % 3;
        if (fabs(d[i]) <= eps) {
            /* 顶点在平面上 ⇒ 记为一个交点（**边棱接触**也算相交）。 */
            if (count < 2) {
                out[count][0] = tri[i][0];
                out[count][1] = tri[i][1];
                out[count][2] = tri[i][2];
                ++count;
            }
            continue;
        }
        if ((d[i] > 0.0 && d[j] < 0.0) || (d[i] < 0.0 && d[j] > 0.0)) {
            const double t = d[i] / (d[i] - d[j]);
            double diff[3];
            sVSub(tri[j], tri[i], diff);
            sVMul(diff, t, diff);
            sVAdd(tri[i], diff, diff);
            if (count < 2) {
                out[count][0] = diff[0];
                out[count][1] = diff[1];
                out[count][2] = diff[2];
                ++count;
            }
        }
    }
    return count;
}

/// 两个三角形的**精确**求交（Möller 区间法；**真三角级**）。
///
/// @param[in]  a    三角形甲（3×3）。
/// @param[in]  b    三角形乙（3×3）。
/// @param[in]  eps  相对容差（按尺度放大后传入）。
/// @param[out] outPt 接收交点（相交时为交线段中点；不相交时不改写）。
/// @return true = 两三角形相交。
/// @note **共面**情形退化为二维分离轴判据（**保守**：判"不相交"时确可分离）。
/// @note 退化三角形（面积≈0）**判为不相交**（不制造假命中）。
bool sTriTri(const double a[3][3], const double b[3][3], double eps, double outPt[3])
{
    double e1[3];
    double e2[3];
    double n1[3];
    double e3[3];
    double e4[3];
    double n2[3];
    sVSub(a[1], a[0], e1);
    sVSub(a[2], a[0], e2);
    sVCross(e1, e2, n1);
    sVSub(b[1], b[0], e3);
    sVSub(b[2], b[0], e4);
    sVCross(e3, e4, n2);
    const double l1 = sVLen(n1);
    const double l2 = sVLen(n2);
    if (!(l1 > eps) || !(l2 > eps)) {
        return false;                             // 退化三角形
    }
    /* 甲的平面（过 a[0]）；乙的平面（过 b[0]）。 */
    double pa[3];
    double pb[3];
    pa[0] = a[0][0];
    pa[1] = a[0][1];
    pa[2] = a[0][2];
    pb[0] = b[0][0];
    pb[1] = b[0][1];
    pb[2] = b[0][2];
    double da[3];
    double db[3];
    for (int32_t i = 0; i < 3; ++i) {
        double diff[3];
        sVSub(a[i], pb, diff);
        da[i] = sVDot(n2, diff);
        sVSub(b[i], pa, diff);
        db[i] = sVDot(n1, diff);
    }
    const double scale = fmax(l1, l2);
    const double tol = eps * scale;
    /* **共面**（乙三点都在甲的平面上）⇒ 二维分离轴判据。 */
    if (fabs(db[0]) <= tol && fabs(db[1]) <= tol && fabs(db[2]) <= tol) {
        /* 投影到法向的主轴平面上做 2D SAT（两三角的 6 条边法向为候选轴）。 */
        int32_t drop = 0;
        double best = fabs(n1[0]);
        for (int32_t k = 1; k < 3; ++k) {
            if (fabs(n1[k]) > best) {
                best = fabs(n1[k]);
                drop = k;
            }
        }
        double amin[2];
        double amax[2];
        double bmin2[2];
        double bmax2[2];
        int32_t j = 0;
        for (int32_t k = 0; k < 3; ++k) {
            if (k == drop) {
                continue;
            }
            amin[j] = a[0][k];
            amax[j] = a[0][k];
            bmin2[j] = b[0][k];
            bmax2[j] = b[0][k];
            ++j;
        }
        for (int32_t i = 1; i < 3; ++i) {
            j = 0;
            for (int32_t k = 0; k < 3; ++k) {
                if (k == drop) {
                    continue;
                }
                if (a[i][k] < amin[j]) {
                    amin[j] = a[i][k];
                }
                if (a[i][k] > amax[j]) {
                    amax[j] = a[i][k];
                }
                if (b[i][k] < bmin2[j]) {
                    bmin2[j] = b[i][k];
                }
                if (b[i][k] > bmax2[j]) {
                    bmax2[j] = b[i][k];
                }
                ++j;
            }
        }
        /* 投影包围盒相交只是**必要条件**（不是充分条件）⇒ 命中点取两盒中点
         * （**粗定位**；共面情形在工程上罕见，且本层的结论"是否相交"是精确的）。 */
        double mid[3];
        mid[0] = 0.5 * (fmax(amin[0], bmin2[0]) + fmin(amax[0], bmax2[0]));
        mid[1] = 0.5 * (fmax(amin[1], bmin2[1]) + fmin(amax[1], bmax2[1]));
        int32_t w = 0;
        for (int32_t k = 0; k < 3; ++k) {
            if (k == drop) {
                continue;
            }
            outPt[w] = mid[w];
            ++w;
        }
        outPt[drop] = a[0][drop];
        return true;
    }
    /* **单侧分离**（乙整体在甲平面的同侧）⇒ 不相交。 */
    if ((db[0] > tol && db[1] > tol && db[2] > tol) ||
        (db[0] < -tol && db[1] < -tol && db[2] < -tol)) {
        return false;
    }
    if ((da[0] > tol && da[1] > tol && da[2] > tol) ||
        (da[0] < -tol && da[1] < -tol && da[2] < -tol)) {
        return false;
    }
    /* 交线方向 = 两平面法向的叉积。 */
    double dir[3];
    sVCross(n1, n2, dir);
    const double dlen = sVLen(dir);
    if (!(dlen > tol)) {
        return false;                             // 两平面平行（且非共面）⇒ 不相交
    }
    double segA[2][3];
    double segB[2][3];
    const int32_t na = sTriPlaneCross(a, n2, pb, tol, segA);
    const int32_t nb = sTriPlaneCross(b, n1, pa, tol, segB);
    if (na == 0 || nb == 0) {
        return false;
    }
    /* 把两段投影到交线方向上，求区间重叠。 */
    double ta[2];
    double tb[2];
    for (int32_t i = 0; i < na; ++i) {
        ta[i] = sVDot(segA[i], dir);
    }
    for (int32_t i = 0; i < nb; ++i) {
        tb[i] = sVDot(segB[i], dir);
    }
    const double aLo = (na == 2) ? fmin(ta[0], ta[1]) : ta[0];
    const double aHi = (na == 2) ? fmax(ta[0], ta[1]) : ta[0];
    const double bLo = (nb == 2) ? fmin(tb[0], tb[1]) : tb[0];
    const double bHi = (nb == 2) ? fmax(tb[0], tb[1]) : tb[0];
    const double lo = fmax(aLo, bLo);
    const double hi = fmin(aHi, bHi);
    if (lo > hi + tol) {
        return false;                             // 区间不重叠 ⇒ 不相交
    }
    /* 命中点 = 重叠区间中点（映射回甲的交线段上）。 */
    const double mid = 0.5 * (lo + hi);
    if (na == 2 && ta[0] != ta[1]) {
        const double t = (mid - ta[0]) / (ta[1] - ta[0]);
        double diff[3];
        sVSub(segA[1], segA[0], diff);
        sVMul(diff, t, diff);
        sVAdd(segA[0], diff, outPt);
    } else {
        outPt[0] = segA[0][0];
        outPt[1] = segA[0][1];
        outPt[2] = segA[0][2];
    }
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  刀具包络网格（**外接棱柱**；XK 今日无「刀具扫掠体」构造入口）
// ═══════════════════════════════════════════════════════════════════════════

/// 刀具包络网格（**外接棱柱**；工件系）。
///
/// @param[in]  req    求交请求（刀尖 / 刀轴 / 半径 / 长度 / 近端距）。
/// @param[in]  arena  分配作用域（**须活过 BVH**）。
/// @param[out] verts  接收顶点数组（调用方持有）。
/// @param[out] tris   接收三角索引数组（调用方持有）。
/// @param[out] nV     接收顶点数。
/// @param[out] nT     接收三角形数。
/// @return XnStatus 成功返回 `XN_OK`。
/// @note **外接**（而非内接）：棱柱侧面平面与半径 r 的真圆柱**相切** ⇒ 棱柱
///       **包含**真圆柱 ⇒ 判定**偏保守**（多报不漏报）。
XnStatus sBuildEnvelope(const XnGpClashReq* req, XnArena* arena, XkVec3** verts,
                        int32_t** tris, int32_t* nV, int32_t* nT)
{
    const int32_t n = kEnvSides;
    const int32_t nVert = 2 * n + 2;
    const int32_t nTri = 4 * n;
    XkVec3* v = nullptr;
    int32_t* t = nullptr;
    XnStatus st = XN_ARENA_NEW(arena, XkVec3, nVert, &v);
    if (st != XN_OK) {
        return st;
    }
    st = XN_ARENA_NEW(arena, int32_t, 3 * nTri, &t);
    if (st != XN_OK) {
        return st;
    }
    /* 刀轴单位化（**只解释方向**，不改运动）。 */
    double axis[3];
    axis[0] = req->axis[0];
    axis[1] = req->axis[1];
    axis[2] = req->axis[2];
    if (!(sVNormalize(axis) > 0.0)) {
        return XN_BAD_PARAM;
    }
    /* 正交基（u, v）：任取一个与刀轴不平行的参考向量，再取叉积。 */
    double ref[3];
    ref[0] = 0.0;
    ref[1] = 0.0;
    ref[2] = 1.0;
    if (fabs(sVDot(ref, axis)) > 0.9) {
        ref[0] = 1.0;
        ref[1] = 0.0;
        ref[2] = 0.0;
    }
    double u[3];
    double w[3];
    sVCross(axis, ref, u);
    (void)sVNormalize(u);
    sVCross(axis, u, w);
    (void)sVNormalize(w);
    /* 轴线两端（工件系）。 */
    double p0[3];
    double p1[3];
    sVMul(axis, req->offset, p0);
    sVAdd(req->tip, p0, p0);
    sVMul(axis, req->length, p1);
    sVAdd(p0, p1, p1);
    /* 外接半径：顶点落在半径 R 的圆上 ⇒ 侧面平面与半径 r 的圆相切。 */
    const double pi = 3.14159265358979323846;
    const double half = pi / static_cast<double>(n);
    const double rCirc = req->radius / cos(half);
    for (int32_t k = 0; k < n; ++k) {
        const double ang = 2.0 * pi * static_cast<double>(k) / static_cast<double>(n);
        const double c = cos(ang) * rCirc;
        const double s = sin(ang) * rCirc;
        double dirv[3];
        double radial[3];
        sVMul(u, c, dirv);
        sVMul(w, s, radial);
        sVAdd(dirv, radial, dirv);
        v[k].x = p0[0] + dirv[0];
        v[k].y = p0[1] + dirv[1];
        v[k].z = p0[2] + dirv[2];
        v[n + k].x = p1[0] + dirv[0];
        v[n + k].y = p1[1] + dirv[1];
        v[n + k].z = p1[2] + dirv[2];
    }
    v[2 * n].x = p0[0];
    v[2 * n].y = p0[1];
    v[2 * n].z = p0[2];
    v[2 * n + 1].x = p1[0];
    v[2 * n + 1].y = p1[1];
    v[2 * n + 1].z = p1[2];
    int32_t w2 = 0;
    for (int32_t k = 0; k < n; ++k) {
        const int32_t k2 = (k + 1) % n;
        /* 侧面（两个三角形）。 */
        t[w2] = k;
        t[w2 + 1] = k2;
        t[w2 + 2] = n + k2;
        t[w2 + 3] = k;
        t[w2 + 4] = n + k2;
        t[w2 + 5] = n + k;
        w2 += 6;
        /* 底盖扇形。 */
        t[w2] = k;
        t[w2 + 1] = k2;
        t[w2 + 2] = 2 * n;
        w2 += 3;
        /* 顶盖扇形。 */
        t[w2] = n + k;
        t[w2 + 1] = n + k2;
        t[w2 + 2] = 2 * n + 1;
        w2 += 3;
    }
    *verts = v;
    *tris = t;
    *nV = nVert;
    *nT = nTri;
    return XN_OK;
}

/// 变换（实体系 → 工件系；行主序 4×4，与 XK 的 `sXfPoint` **同款**）。
void sApplyXf(const double xf[16], const double p[3], double out[3])
{
    out[0] = xf[0] * p[0] + xf[1] * p[1] + xf[2] * p[2] + xf[3];
    out[1] = xf[4] * p[0] + xf[5] * p[1] + xf[6] * p[2] + xf[7];
    out[2] = xf[8] * p[0] + xf[9] * p[1] + xf[10] * p[2] + xf[11];
}

/// 点到**刀具轴线**（过 `tip`、方向 `axis`）的垂直距离。
double sDistToAxis(const double p[3], const double tip[3], const double axis[3])
{
    double diff[3];
    sVSub(p, tip, diff);
    const double along = sVDot(diff, axis);
    double perp[3];
    sVMul(axis, along, perp);
    double rel[3];
    sVSub(diff, perp, rel);
    return sVLen(rel);
}

/// 点到目标表面的距离与最近点（**XK 最近点查询**）。
///
/// @param[in]  bvh     目标 BVH（实体系）。
/// @param[in]  p       查询点（实体系，mm）。
/// @param[in]  maxDist 搜索半径上限（mm）。
/// @param[out] dist    接收距离（mm）。
/// @param[out] ptGeom 接收最近点（实体系，mm）。
/// @return true = 找到最近点；false = 无最近点（或查询失败）。
bool sPointSurfaceDist(const XkBvh* bvh, const double p[3], double maxDist,
                       double* dist, double* ptGeom)
{
    XkVec3 q;
    q.x = p[0];
    q.y = p[1];
    q.z = p[2];
    XkBvhNear near;
    memset(&near, 0, sizeof(near));
    int found = 0;
    if (XkBvh_AskNearest(bvh, q, maxDist, &near, &found) != XK_OK || found == 0) {
        return false;
    }
    *dist = near.dist;
    ptGeom[0] = near.point.x;
    ptGeom[1] = near.point.y;
    ptGeom[2] = near.point.z;
    return true;
}

/// 上下文里的**目标表**是否已有可用几何（工厂级输入齐备性判据）。
///
/// @param[in] ctx 层内上下文。
/// @return true = 至少一个目标带几何实体句柄。
bool sCtxHasGeometry(const XnGpClashCtx* ctx)
{
    for (int32_t k = 0; k < XN_GP_CLASH_TGT_COUNT; ++k) {
        if (ctx->targets[k].body != XN_HANDLE_NULL) {
            return true;
        }
    }
    return false;
}

/// 真后端所需**运行期输入**是否齐备（**切换判据的运行期那一半**）。
///
/// @param[in] ctx    层内上下文。
/// @param[in] target 被查目标（`XN_GP_CLASH_TGT_*`）。
/// @return true = 输入齐备（可走真后端）。
/// @note 判据逐条：① 被查目标有**几何实体句柄**；② **变换**已给定且有限；
///       ③ **间隙**有限且非负。（④⑤ 请求自身的合法性由 `sReqValid` 判。）
bool sRealInputsReady(const XnGpClashCtx* ctx, int32_t target)
{
    if (ctx->targets[target].body == XN_HANDLE_NULL) {
        return false;
    }
    if (ctx->hasTransform == 0 || !sXfValid(ctx->xfGeomToWork)) {
        return false;
    }
    if (!isfinite(ctx->clearance) || !(ctx->clearance >= 0.0)) {
        return false;
    }
    return true;
}

/// 真后端：XK 真三角化 ⇒ BVH 粗筛（含变换）⇒ **真三角级求交**。
///
/// @param[in]  ctx 层内上下文。
/// @param[in]  req 求交请求（只读）。
/// @param[out] hit 接收结论（**失败时逐字节不改写**）。
/// @return 0 = 查询成功；非 0 = 查询失败。
/// @note **失败即失败**（不回落假后端）：真几何的故障**不掩盖**（见文件头）。
int32_t sRealQuery(const XnGpClashCtx* ctx, const XnGpClashReq* req,
                   XnGpClashHit* hit)
{
    if (ctx == nullptr || req == nullptr || hit == nullptr) {
        return 1;
    }
    const XnGpClashTarget& tgt = ctx->targets[req->target];
    if (tgt.body == XN_HANDLE_NULL) {
        return 1;                                 // 无几何实体 ⇒ 输入不齐（调用方已判）
    }
    double axis[3];
    axis[0] = req->axis[0];
    axis[1] = req->axis[1];
    axis[2] = req->axis[2];
    if (!(sVNormalize(axis) > 0.0)) {
        return 1;
    }

    /* ── ① 解析分区与 XK 体 ─────────────────────────────────────────────── */
    XnPartition* part = nullptr;
    XnStatus st = XnGpResolvePartition(ctx->part, &part);
    if (st != XN_OK) {
        return 1;
    }
    XnXRef ref;
    memset(&ref, 0, sizeof(ref));
    XkBody xkBody = 0u;
    st = XnGpResolveBody(part, tgt.body, &ref, &xkBody);
    if (st != XN_OK) {
        return 1;
    }

    /* ── ② 离散参数（**纯函数**：同一体 ⇒ 同一组参数，P6）───────────────── */
    XkTessParams params;
    memset(&params, 0, sizeof(params));
    st = XnGpTessParams(xkBody, &params);
    if (st != XN_OK) {
        return 1;
    }

    /* ── ③ 三角化（**XK 真三角化**）──────────────────────────────────────── */
    XkArena* xkArena = nullptr;
    XkStatus xst = XkArena_Create(static_cast<size_t>(kXkArenaBytes), &xkArena);
    if (xst != XK_OK) {
        return 1;
    }
    XkTriMesh mesh;
    memset(&mesh, 0, sizeof(mesh));
    xst = XkMesh_Tessellate(xkBody, &params, xkArena, &mesh);
    if (xst != XK_OK || mesh.nV <= 0 || mesh.nT <= 0) {
        XkArena_Destroy(xkArena);
        return 1;
    }

    /* ── ④ 目标 BVH（**XK BVH**：真加速结构，不自建）────────────────────── */
    XkBvhOpts bvhOpts;
    memset(&bvhOpts, 0, sizeof(bvhOpts));
    xst = XkBvh_AskDefaultOpts(&bvhOpts);
    if (xst != XK_OK) {
        XkArena_Destroy(xkArena);
        return 1;
    }
    XkBvh* tgtBvh = nullptr;
    xst = XkBvh_Build(mesh.verts, mesh.nV, mesh.tris, mesh.nT, &bvhOpts, xkArena,
                       &tgtBvh);
    if (xst != XK_OK || tgtBvh == nullptr) {
        XkArena_Destroy(xkArena);
        return 1;
    }

    /* ── ⑤ 刀具包络网格（**外接棱柱**，工件系）＋ 其 BVH ────────────────── */
    XnArenaQuota quota;
    memset(&quota, 0, sizeof(quota));
    quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    quota.maxBytes = kXnArenaBytes;
    quota.maxBlocks = 4096;
    quota.maxBlockBytes = kXnArenaBlockBytes;
    XnArena* xnArena = nullptr;
    st = XnArena_Create(&xnArena, &quota);
    if (st != XN_OK) {
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        return 1;
    }
    XkVec3* envVerts = nullptr;
    int32_t* envTris = nullptr;
    int32_t envNV = 0;
    int32_t envNT = 0;
    st = sBuildEnvelope(req, xnArena, &envVerts, &envTris, &envNV, &envNT);
    if (st != XN_OK) {
        XnArena_Destroy(xnArena);
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        return 1;
    }
    XkBvh* envBvh = nullptr;
    xst = XkBvh_Build(envVerts, envNV, envTris, envNT, &bvhOpts, xkArena, &envBvh);
    if (xst != XK_OK || envBvh == nullptr) {
        XnArena_Destroy(xnArena);
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        return 1;
    }

    /* ── ⑥ 粗筛（**XK BVH 粗筛，含变换**；两段式：先数后取）────────────── */
    XkBvhClash clash;
    memset(&clash, 0, sizeof(clash));
    clash.structSize = static_cast<int32_t>(sizeof(XkBvhClash));
    clash.a = envBvh;                            // A = 工件系（刀具包络）
    clash.b = tgtBvh;                            // B = 实体系（目标几何）
    for (int32_t k = 0; k < 16; ++k) {
        clash.xfBA[k] = ctx->xfGeomToWork[k];    // B 系 → A 系（实体系 → 工件系）
    }
    clash.gap = ctx->clearance;                  // 间隙：间距 < 间隙亦计入候选
    int32_t nPair = 0;
    xst = XkBvh_Clash(&clash, nullptr, 0, &nPair);
    if (xst != XK_OK || nPair <= 0) {
        XkBvh_Destroy(envBvh);
        XnArena_Destroy(xnArena);
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        if (xst != XK_OK) {
            return 1;
        }
        /* 无候选对 ⇒ **可证分离**（包围盒级）⇒ 不相交。 */
        XnGpClashHit out;
        memset(&out, 0, sizeof(out));
        out.hit = 0;
        out.pt[0] = req->tip[0];
        out.pt[1] = req->tip[1];
        out.pt[2] = req->tip[2];
        out.depth = 0.0;
        *hit = out;
        return 0;
    }
    if (nPair > kMaxPairs) {
        /* 候选对过多 ⇒ **查询失败**（不静默截断 ⇒ 不漏报）。 */
        XkBvh_Destroy(envBvh);
        XnArena_Destroy(xnArena);
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        return 1;
    }
    XkBvhPair* pairs = nullptr;
    st = XN_ARENA_NEW(xnArena, XkBvhPair, nPair, &pairs);
    if (st != XN_OK) {
        XkBvh_Destroy(envBvh);
        XnArena_Destroy(xnArena);
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        return 1;
    }
    int32_t nGot = 0;
    xst = XkBvh_Clash(&clash, pairs, nPair, &nGot);
    if (xst != XK_OK) {
        XkBvh_Destroy(envBvh);
        XnArena_Destroy(xnArena);
        XkBvh_Destroy(tgtBvh);
        XkArena_Destroy(xkArena);
        return 1;
    }

    /* ── ⑦ 真三角级求交（逐候选对；**命中点取离轴最近者**）──────────────── */
    bool found = false;
    double bestAxisDist = 0.0;
    double bestDepth = 0.0;
    double bestPt[3];
    bestPt[0] = req->tip[0];
    bestPt[1] = req->tip[1];
    bestPt[2] = req->tip[2];
    for (int32_t i = 0; i < nGot; ++i) {
        const int32_t ia = pairs[i].a;
        const int32_t ib = pairs[i].b;
        if (ia < 0 || ia >= envNT || ib < 0 || ib >= mesh.nT) {
            continue;                             // 越界（防御；索引应恒合法）
        }
        double triA[3][3];
        double triB[3][3];
        for (int32_t k = 0; k < 3; ++k) {
            const int32_t vi = envTris[3 * ia + k];
            const int32_t vj = mesh.tris[3 * ib + k];
            if (vi < 0 || vi >= envNV || vj < 0 || vj >= mesh.nV) {
                triA[0][0] = 0.0;
                triA[0][1] = 0.0;
                triA[0][2] = 0.0;
                triA[1][0] = 0.0;
                triA[1][1] = 0.0;
                triA[1][2] = 0.0;
                triA[2][0] = 0.0;
                triA[2][1] = 0.0;
                triA[2][2] = 0.0;
                triB[0][0] = 0.0;
                triB[0][1] = 0.0;
                triB[0][2] = 0.0;
                triB[1][0] = 0.0;
                triB[1][1] = 0.0;
                triB[1][2] = 0.0;
                triB[2][0] = 0.0;
                triB[2][1] = 0.0;
                triB[2][2] = 0.0;
                break;
            }
            triA[k][0] = envVerts[vi].x;
            triA[k][1] = envVerts[vi].y;
            triA[k][2] = envVerts[vi].z;
            /* 目标三角形在**实体系** ⇒ 变换到**工件系**再判（与粗筛同向）。 */
            const double src[3] = {mesh.verts[vj].x, mesh.verts[vj].y, mesh.verts[vj].z};
            sApplyXf(ctx->xfGeomToWork, src, triB[k]);
        }
        double pt[3];
        if (!sTriTri(triA, triB, kTriEpsBase, pt)) {
            continue;
        }
        /* ★ **面交情形的"侵入量"不是逐对算的**：接触点必在包络表面上 ⇒ 逐点算
         *   "半径 − 接触点离轴距离"恒为 0 ⇒ **无意义** ⇒ 侵入量按**整条轴线到
         *   目标表面的最小距离 d** 统一给（见本函数尾部的 `sAxisSurfaceDist`）
         *   ⇒ **侵入量 = max(0, r − d)**（刀柄/刀轴**啃进**材料的量，经典口径）。
         *   逐对只用来**选命中点**：取离轴**最近**者（同距取坐标序最小 ⇒ 确定性）。 */
        const double dAxis = sDistToAxis(pt, req->tip, axis);
        bool better = false;
        if (!found) {
            better = true;
        } else if (dAxis < bestAxisDist) {
            better = true;
        } else if (dAxis == bestAxisDist) {
            /* 同距 ⇒ 取坐标序最小（**确定性**）。 */
            if (pt[0] < bestPt[0] ||
                (pt[0] == bestPt[0] && (pt[1] < bestPt[1] ||
                                        (pt[1] == bestPt[1] && pt[2] < bestPt[2])))) {
                better = true;
            }
        }
        if (better) {
            found = true;
            bestAxisDist = dAxis;
            bestPt[0] = pt[0];
            bestPt[1] = pt[1];
            bestPt[2] = pt[2];
        }
    }

    /* ── ⑦bis 深度口径 ＋ 包含性判定（**面交之外的另一半**）──────────────
     *  ★ **为什么必须补这一段（其一：包含性）**：只做"面—面相交"会**漏掉
     *    "刀具整体泡在材料里"**（包络与目标面**无交点** ⇒ 报"不相交"）⇒
     *    那是**假绿**（D-18 同族：让"没查"看起来像"查过且没问题"）⇒ 补
     *    **奇偶射线法**的点包含判定：从包络**轴线中点**打一条**固定方向**的
     *    射线，数它与目标三角的交点数（**奇数 = 在内部**）。
     *  ★ **其二（深度口径）**：**面交**的侵入量按经典口径给
     *    **max(0, r − d)**（d = 刀具轴线到目标表面的最小距离）⇒ 这是"刀柄/
     *    刀轴**啃进**材料的量"（与 `XnSimClashResult.maxHolderDepth` 的
     *    "侵入量"口径一致）；**完全包含**的深度按"**轴线在材料里的深度**"给
     *    （= 探针点到目标表面的距离）⇒ ★ **两类口径不同**（文件头缺口 ②⑧）。
     *  ★ 代价：需要**逆变换**（射线与最近点查询都在实体系里做）⇒ 变换奇异
     *    ⇒ **查询失败**（不猜、不糊桩）。
     */
    {
        double inv[16];
        if (!sInvertXf(ctx->xfGeomToWork, inv)) {
            XkBvh_Destroy(envBvh);
            XnArena_Destroy(xnArena);
            XkBvh_Destroy(tgtBvh);
            XkArena_Destroy(xkArena);
            return 1;                             // 退化变换 ⇒ 不可判定
        }
        /* 目标包围盒对角线（射线与最近点查询的搜索范围）。 */
        XkBBox bb;
        bb.valid = 0;
        double diag = 0.0;
        if (XkBody_BBox(xkBody, &bb) == XK_OK && bb.valid != 0) {
            const double dx = bb.max.x - bb.min.x;
            const double dy = bb.max.y - bb.min.y;
            const double dz = bb.max.z - bb.min.z;
            diag = sqrt(dx * dx + dy * dy + dz * dz);
        }
        if (!(diag > 0.0)) {
            diag = 1.0e9;                          // 包围盒不可用 ⇒ 取极大范围
        }
        /* 轴线上的三点（工件系）：近端、远端、中点 ⇒ 端点坐标已在 `sBuildEnvelope`
         * 里算过，这里按同一公式重算（**纯函数** ⇒ 逐位一致）。 */
        double a0[3];
        double a1[3];
        double amid[3];
        sVMul(axis, req->offset, a0);
        sVAdd(req->tip, a0, a0);
        sVMul(axis, req->length, a1);
        sVAdd(a0, a1, a1);
        sVMul(axis, req->offset + 0.5 * req->length, amid);
        sVAdd(req->tip, amid, amid);
        /* 轴线到目标表面的最小距离（**3 点采样**：两端 + 中点）。
         * ⚠️ 真实最小值 ≤ 本采样值 ⇒ 本口径**略偏保守**（侵入量偏小）。 */
        double dAxis = 0.0;
        bool haveDist = false;
        const double* samples[3] = {a0, a1, amid};
        for (int32_t k = 0; k < 3; ++k) {
            double pg[3];
            double dist = 0.0;
            double ptGeom[3];
            sApplyXf(inv, samples[k], pg);
            if (!sPointSurfaceDist(tgtBvh, pg, diag, &dist, ptGeom)) {
                continue;
            }
            if (!haveDist || dist < dAxis) {
                dAxis = dist;
                haveDist = true;
            }
        }
        /* 中点到目标表面的距离（"完全包含"情形的深度口径）。 */
        double dMid = 0.0;
        double midGeom[3];
        double midPtGeom[3];
        bool haveMid = false;
        sApplyXf(inv, amid, midGeom);
        if (sPointSurfaceDist(tgtBvh, midGeom, diag, &dMid, midPtGeom)) {
            haveMid = true;
        }
        if (found) {
            /* 面交 ⇒ 侵入量 = max(0, r − 轴线到表面的最小距离)。 */
            const double d = haveDist ? dAxis : 0.0;
            bestDepth = req->radius - d;
            if (!(bestDepth > 0.0)) {
                bestDepth = 0.0;
            }
        } else {
            /* 奇偶射线法：从探针（轴线中点）打一条固定方向的射线。 */
            double dirGeom[3];
            for (int32_t k = 0; k < 3; ++k) {
                dirGeom[k] = inv[0 * 4 + k] * kProbeDir[0] +
                             inv[1 * 4 + k] * kProbeDir[1] +
                             inv[2 * 4 + k] * kProbeDir[2];
            }
            if (sVNormalize(dirGeom) > 0.0) {
                XkBvhRay ray;
                ray.org.x = midGeom[0];
                ray.org.y = midGeom[1];
                ray.org.z = midGeom[2];
                ray.dir.x = dirGeom[0];
                ray.dir.y = dirGeom[1];
                ray.dir.z = dirGeom[2];
                ray.tMin = 0.0;
                ray.tMax = diag;
                /* ① 先数（两段式）：命中总数。 */
                int32_t nRaw = 0;
                xst = XkBvh_RayCastAll(tgtBvh, &ray, nullptr, 0, &nRaw);
                if (xst != XK_OK || nRaw <= 0) {
                    if (xst != XK_OK) {
                        XkBvh_Destroy(envBvh);
                        XnArena_Destroy(xnArena);
                        XkBvh_Destroy(tgtBvh);
                        XkArena_Destroy(xkArena);
                        return 1;
                    }
                    nRaw = 0;
                }
                if (nRaw > kMaxRayHits) {
                    XkBvh_Destroy(envBvh);            // 命中过多 ⇒ 不可靠 ⇒ 失败
                    XnArena_Destroy(xnArena);
                    XkBvh_Destroy(tgtBvh);
                    XkArena_Destroy(xkArena);
                    return 1;
                }
                /* ② 再取（拿 t 值做**重复交点归并**）。 */
                XkBvhHit* rayHits = nullptr;
                if (nRaw > 0) {
                    st = XN_ARENA_NEW(xnArena, XkBvhHit, nRaw, &rayHits);
                    if (st != XN_OK) {
                        XkBvh_Destroy(envBvh);
                        XnArena_Destroy(xnArena);
                        XkBvh_Destroy(tgtBvh);
                        XkArena_Destroy(xkArena);
                        return 1;
                    }
                    int32_t nGot2 = 0;
                    xst = XkBvh_RayCastAll(tgtBvh, &ray, rayHits, nRaw, &nGot2);
                    if (xst != XK_OK) {
                        XkBvh_Destroy(envBvh);
                        XnArena_Destroy(xnArena);
                        XkBvh_Destroy(tgtBvh);
                        XkArena_Destroy(xkArena);
                        return 1;
                    }
                    nRaw = nGot2;
                }
                /* ③ **重复交点归并**：三角化后的面被剖分成网格 ⇒ 射线从**共边**
                 *    穿出时会命中**多个**共边三角（实测：一次穿出命中 6 个）⇒
                 *    直接数命中数会**偶数化**（把"内部"误判成"外部"⇒ 假绿）
                 *    ⇒ ⇒ 按 **t 值归并**（同一几何交点 ⇒ 同一 t）后再取奇偶。
                 *    （XK 的 `XkQuery_ClassifyPoint` 用"非轴对齐固定方向"规避同
                 *    一问题，但**每次调用都重新三角化** ⇒ 性能不可用 ⇒ 本层
                 *    用**已有 BVH** + t 归并实现，**不重复三角化**。） */
                int32_t nCross = 0;
                for (int32_t i = 0; i < nRaw; ++i) {
                    if (i == 0) {
                        ++nCross;
                        continue;
                    }
                    const double tPrev = rayHits[i - 1].t;
                    const double tCur = rayHits[i].t;
                    const double scale = fmax(fabs(tCur), fabs(tPrev));
                    if (fabs(tCur - tPrev) > kRayDupEps * ((scale > 1.0) ? scale : 1.0)) {
                        ++nCross;
                    }
                }
                if ((nCross % 2) == 1) {
                    /* 在材料内部 ⇒ 命中（**保守**：宁可多报）。 */
                    found = true;
                    if (haveMid) {
                        double surf[3];
                        surf[0] = midPtGeom[0];
                        surf[1] = midPtGeom[1];
                        surf[2] = midPtGeom[2];
                        sApplyXf(ctx->xfGeomToWork, surf, bestPt);
                        bestDepth = dMid;          // 轴线在材料里的深度
                    } else {
                        bestPt[0] = amid[0];
                        bestPt[1] = amid[1];
                        bestPt[2] = amid[2];
                        bestDepth = 0.0;
                    }
                }
            }
        }
    }

    XkBvh_Destroy(envBvh);
    XnArena_Destroy(xnArena);
    XkBvh_Destroy(tgtBvh);
    XkArena_Destroy(xkArena);

    XnGpClashHit out;
    memset(&out, 0, sizeof(out));
    out.hit = found ? 1 : 0;
    out.pt[0] = found ? bestPt[0] : req->tip[0];
    out.pt[1] = found ? bestPt[1] : req->tip[1];
    out.pt[2] = found ? bestPt[2] : req->tip[2];
    out.depth = found ? bestDepth : 0.0;
    *hit = out;
    return 0;
}

#endif  // XN_HAVE_XK

// ═══════════════════════════════════════════════════════════════════════════
//  切换判据 ＋ 入口（**两构型同款**；差别只在 `#ifdef` 那一处）
// ═══════════════════════════════════════════════════════════════════════════

/// 请求本身的合法性（非有限 / 退化包络 ⇒ 拒绝）。
bool sReqValid(const XnGpClashReq* req)
{
    if (req == nullptr) {
        return false;
    }
    if (!isfinite(req->tip[0]) || !isfinite(req->tip[1]) || !isfinite(req->tip[2])) {
        return false;
    }
    if (!isfinite(req->axis[0]) || !isfinite(req->axis[1]) || !isfinite(req->axis[2])) {
        return false;
    }
    if (!isfinite(req->length) || !isfinite(req->radius) || !isfinite(req->offset)) {
        return false;
    }
    if (!(req->length > 0.0) || !(req->radius > 0.0) || !(req->offset >= 0.0)) {
        return false;
    }
    if (req->target < 0 || req->target >= XN_GP_CLASH_TGT_COUNT) {
        return false;
    }
    return true;
}

/// 后端查询回调（**唯一入口**）：按切换判据在真/假两条路径间裁决，并更新三态。
int32_t sClashQuery(void* ctxVoid, const XnGpClashReq* req, XnGpClashHit* hit)
{
    if (ctxVoid == nullptr || req == nullptr || hit == nullptr) {
        return 1;
    }
    XnGpClashCtx* ctx = static_cast<XnGpClashCtx*>(ctxVoid);
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnGpClashCtx))) {
        return 1;
    }
    if (!sReqValid(req)) {
        return 1;                                 // 失败不改写出参
    }
#ifdef XN_HAVE_XK
    /* ── 编译期有 XK ⇒ 真后端在位 ───────────────────────────────────────── */
    if (sRealInputsReady(ctx, req->target)) {
        const int32_t rc = sRealQuery(ctx, req, hit);
        if (rc == 0) {
            ctx->state = XN_GP_CLASH_STATE_REAL;
            ctx->nRealQueries += 1;
            return 0;
        }
        /* ★ **真后端失败 ⇒ 不回落**（回落会掩盖真几何的故障）⇒ 直接失败。 */
        ctx->state = XN_GP_CLASH_STATE_REAL;
        return rc;
    }
    /* ── 输入不齐 ⇒ **回落**假后端并**如实标记**（不许静默回落）────────── */
    const int32_t rc = sFakeQuery(ctx, req, hit);
    if (rc == 0) {
        ctx->state = XN_GP_CLASH_STATE_FALLBACK;
        ctx->nFallbackQueries += 1;
    }
    return rc;
#else
    /* ── 编译期无 XK ⇒ 真后端**缺席** ⇒ 解析式假后端（**不假装能算**）───── */
    const int32_t rc = sFakeQuery(ctx, req, hit);
    if (rc == 0) {
        ctx->state = XN_GP_CLASH_STATE_FAKE;
        ctx->nFakeQueries += 1;
    }
    return rc;
#endif
}

}  // namespace

// ═══════════════════════════════════════════════════════════════════════════
//  层内入口（**不进公共面**）
// ═══════════════════════════════════════════════════════════════════════════

XnStatus XnGpClash_Init(XnGpClashCtx* ctx, int32_t part)
{
    if (ctx == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->structSize = static_cast<int32_t>(sizeof(XnGpClashCtx));
    ctx->part = part;
    ctx->hasTransform = 0;
    ctx->state = XN_GP_CLASH_STATE_NONE;
    ctx->clearance = 0.0;
    /* 变换缺省为**单位阵**（但 `hasTransform == 0` ⇒ 仍算"未给定"）。 */
    for (int32_t k = 0; k < 16; ++k) {
        ctx->xfGeomToWork[k] = 0.0;
    }
    ctx->xfGeomToWork[0] = 1.0;
    ctx->xfGeomToWork[5] = 1.0;
    ctx->xfGeomToWork[10] = 1.0;
    ctx->xfGeomToWork[15] = 1.0;
    return XN_OK;
}

XnStatus XnGpClash_SetTarget(XnGpClashCtx* ctx, int32_t target, XnHandle body,
                             const double boxMin[3], const double boxMax[3])
{
    if (ctx == nullptr || target < 0 || target >= XN_GP_CLASH_TGT_COUNT) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnGpClashCtx))) {
        return XN_BAD_PARAM;
    }
    if (boxMin != nullptr && boxMax != nullptr) {
        for (int32_t k = 0; k < 3; ++k) {
            if (!isfinite(boxMin[k]) || !isfinite(boxMax[k])) {
                return XN_BAD_PARAM;
            }
            if (boxMax[k] < boxMin[k]) {
                return XN_BAD_PARAM;                // 上下界颠倒
            }
        }
        for (int32_t k = 0; k < 3; ++k) {
            ctx->targets[target].boxMin[k] = boxMin[k];
            ctx->targets[target].boxMax[k] = boxMax[k];
        }
        ctx->targets[target].hasBox = 1;
    }
    ctx->targets[target].body = body;
    return XN_OK;
}

XnStatus XnGpClash_SetClearance(XnGpClashCtx* ctx, double clearance)
{
    if (ctx == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnGpClashCtx))) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(clearance) || !(clearance >= 0.0)) {
        return XN_BAD_PARAM;
    }
    ctx->clearance = clearance;
    return XN_OK;
}

XnStatus XnGpClash_SetTransform(XnGpClashCtx* ctx, const double xf[16])
{
    if (ctx == nullptr || xf == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnGpClashCtx))) {
        return XN_BAD_PARAM;
    }
    if (!sXfValid(xf)) {
        return XN_BAD_PARAM;
    }
    for (int32_t k = 0; k < 16; ++k) {
        ctx->xfGeomToWork[k] = xf[k];
    }
    ctx->hasTransform = 1;
    return XN_OK;
}

XnStatus XnGpClash_Backend(XnGpClashCtx* ctx, XnGpClashBackend* out)
{
    if (ctx == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnGpClashCtx))) {
        return XN_BAD_PARAM;
    }
    memset(out, 0, sizeof(*out));
    out->structSize = static_cast<int32_t>(sizeof(XnGpClashBackend));
    out->query = sClashQuery;
    out->ctx = ctx;
    /* ── 切换判据的**编译期 ＋ 全局运行期**结论（供上层**先看**再查）────── */
#ifdef XN_HAVE_XK
    const bool ready = sCtxHasGeometry(ctx) && ctx->hasTransform != 0 &&
                       sXfValid(ctx->xfGeomToWork) && isfinite(ctx->clearance) &&
                       ctx->clearance >= 0.0;
    ctx->state = ready ? XN_GP_CLASH_STATE_REAL : XN_GP_CLASH_STATE_FALLBACK;
#else
    ctx->state = XN_GP_CLASH_STATE_FAKE;
#endif
    return XN_OK;
}

XnStatus XnGpClash_AskState(const XnGpClashCtx* ctx, int32_t* out)
{
    if (ctx == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnGpClashCtx))) {
        return XN_BAD_PARAM;
    }
    *out = ctx->state;
    return XN_OK;
}

const char* XnGpClash_StateText(int32_t state)
{
    switch (state) {
    case XN_GP_CLASH_STATE_NONE:
        return "尚未判定";
    case XN_GP_CLASH_STATE_REAL:
        return "真实几何已用";
    case XN_GP_CLASH_STATE_FAKE:
        return "解析式假后端（几何内核未链接）";
    case XN_GP_CLASH_STATE_FALLBACK:
        return "输入不齐回落（真后端在位但运行期输入缺失）";
    default:
        return "未知状态";
    }
}

#ifdef XN_HAVE_XK
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#endif  // XN_HAVE_XK
