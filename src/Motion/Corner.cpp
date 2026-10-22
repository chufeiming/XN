/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Corner.cpp
 *  模块:   motion（L7 运动合成） / corner（角点圆角过渡与角点限速）
 *  职责:   角点圆角过渡（G2/G3）的实现与尖角限速（向心加速度约束）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **圆角过渡是 L7 唯一的越权例外**（《08 篇》§1）：它必然改变"切到的材料
 *      集合"，故**只在调用方显式开启**（`mode` 取 `XN_CORNER_ROUND` 或
 *      `XN_CORNER_CUT`）时生效，且其几何影响须走 `XN_STRAT_GOUGE_PREDICT` 路径
 *      报告。默认（`XN_CORNER_NONE`）是角点原样保留——本实现对 `NONE` 与 `CUT`
 *      两种模式均**逐位复制**输入流，不做任何几何改动。
 *
 *      **几何构造**（§4.1）：转角 α = angle(d_in, d_out)，切距
 *      T = ρ·tan(α/2)，切点 T1 = P − T·d_in、T2 = P + T·d_out，
 *      圆心 O = P + (ρ/cos(α/2))·w，w = normalize(d_out − d_in)。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **圆心公式的"转向法向"不可直译**：《08 篇》§4.1 写「圆心
 *         O = P + (ρ/cos(α/2))·n_in」，若把 n_in 读作"转向法向"（即
 *         cross(d_in, d_out)，**垂直于**转向平面），圆心会跑到转向平面之外，
 *         所得圆弧与两段直线**不相切**——几何不成立。本实现取
 *         w = normalize(d_out − d_in)（转向平面内、垂直于前后向角平分线），
 *         该式可反证 |O − T1| = |O − T2| = ρ 且两半径垂直于相邻直线。
 *         待裁：修订《08 篇》§4.1 的 n_in 定义。
 *      ② **"三段替换"的 Move 数**：冻结头写「每个角点由三段替换——P_{i-1}→T1
 *         的直线、圆弧 T1→T2、T2→P_{i+1} 的直线」。若字面理解为**新增三条
 *         Move**，则第三条与紧随其后的原 Move 终点重合（零长 Move），且**相邻
 *         两个拐角无法同时圆角**（零长段使后一个拐角的转角不可解）。本实现
 *         取**路径形状口径**：三段是局部路径的三段，其中第三段（T2→P_{i+1}）
 *         即**原有的下一条 Move**（其 `pt` 本就是 P_{i+1}，隐含起点变为 T2），
 *         故每拐角**新增两条 Move**（直线到 T1 + 圆弧到 T2）。局部路径与文义
 *         完全一致，且相邻拐角可同时圆角。待裁：冻结头明确"新增两条"。
 *      ③ **平面不可表达的归类**：一般曲面上的五轴刀路，其拐角所在平面不平行
 *         于任何机床基准面，IR 的 `XN_ARC_XY` / `XN_ARC_XZ` / `XN_ARC_YZ`
 *         表达不了该圆弧。本实现按冻结头的分类归 `XN_CORNER_FAULT_CURVATURE`
 *         （该枚举把"曲率不匹配"与"平面不可表达"合并在一起）。
 *      ④ **球头刀的球面偏置不求解**：`Corner.h` 要求调用方**预先**按球面偏置
 *         算好半径填入 `opts->radius`；未预解即按退化处理（`CURVATURE`）。
 *         本实现据此拒绝"球头刀 + 未给半径"的组合——**不代算**球面偏置
 *         （那属 L1 的包络计算，且本工程未接入 XK 几何内核）。
 *      ⑤ **`XN_CORNER_CUT` 的"短下刀"不可表达**：`CUT` 模式要求"保持 ρ = R，
 *         改用角点处的短下刀 + 降速实现"，但 IR 没有"短下刀"字段（`LEAD_IN`
 *         是整段进刀，非角点处的微降）。本实现对 `CUT` 模式**逐位复制**输入
 *         流，其"降速"部分由 `XnCorner_LimitSpeed` 承担（尖角按 ρ_c = R 限速）。
 *      ⑥ **收缩预算的"写出需求数"无处落地**：工程纪律要求 `XN_OVERFLOW` 必须
 *         写出需求数，但本入口无承载该数的出参。待裁同 `Smooth.cpp` 缺口 ⑤。
 *      ⑦ **加加速度约束与安全限值冲突时的优先级未定**：冻结头要求相邻 Move 满
 *         足 |Δv| / Δs ≤ `jerkMax`，而尖角的向心加速度限值往往要求**更急**的降
 *         速——两者在短段上直接冲突。L7 不做前瞻（《08 篇》§4.4 明文否决），
 *         故无法"提前减速"来同时满足二者。本实现取**安全优先**：尖角限值（及
 *         圆弧曲率限值）**压过**加加速度约束，冲突时以限值为准（宁可违限也
 *         不可在尖角上超速）；加加速度约束在无尖角限值处照常生效。待裁：明确
 *         二者的优先级，或改由后处理层按控制器能力降速（§4.4 的分工）。
 *      ⑧ **第三类浮点入参（结构体指针承载）**（D-94 / D-102 A 批）——四段：
 *         **现象**——`XnCornerOpts` 的 8 个 `double` 与 `XnTool` 的 14 个 `double`
 *         **全部**无有限性校验；非有限时比较判据恒为假 ⇒ 判据**静默失效**：
 *         `maxTurnDeg` = NaN ⇒ `o->maxTurnDeg >= 0.0` 恒假 ⇒ **拐角永不被
 *         识别** ⇒ 圆角过渡整条不发生（静默无操作）；`accelMax` = NaN ⇒
 *         `o->accelMax > 0.0` 恒假 ⇒ **尖角向心加速度限速整条消失** ⇒ 尖角
 *         超速；`minSegRatio` = NaN ⇒ 切距超段长的判据恒假 ⇒ 切距可超段长
 *         （几何不自洽）；`maxGrowFactor` = +Inf ⇒ 预算恒判不超限 ⇒ 膨胀预算
 *         失效；`radius` = NaN ⇒ `!(rho > 0.0)` 恒真 ⇒ **静默换用**
 *         `radiusFactor·R`（调用方给的半径被丢弃）。
 *         **依据**——《23 篇》**D-94**（按入口签名枚举 ⇒ 必然漏掉这一类）、
 *         **D-88**（`NaN` 让比较判据恒为 false ⇒ 判据静默失效）、**D-102 §2**。
 *         **处置**——逐字段 `isfinite` 校验，置于**任何落笔之前**（失败时输出
 *         流逐字节未改写；`fault` 按本层契约"总是写入"⇒ `XN_CORNER_FAULT_NONE`）；
 *         **不自动修正**：不夹值、不换缺省、不静默忽略。
 *         **待裁**——校验范围按**该入口实际读取的字段**划分（圆角域与限速域
 *         互不引用 ⇒ 跨域校验即过度校验）；`XnTool` 的其余 11 个 `double` 本层
 *         **不读** ⇒ 台账记 `NA`；刀具实体侧（`src/Tool/Tool.cpp`）属 Tool 层，
 *         **不在本批**。
 *      ⑨ **度→弧度的换算因子写错 ⇒ 圆角过渡（`XN_CORNER_ROUND`）整体失效**（已修，W61）：
 *         **现象**——`half = alphaDeg * 0.5 * (kPi / kDegPerRad)`，而 `kDegPerRad`
 *         是**弧度转度**（180/π）⇒ 因子比正确的 π/180 **大了整整 π 倍** ⇒ 90° 拐角
 *         半角算成 2.4674（应 0.7854）⇒ `tanT` **为负** ⇒ 切点落在拐角的**错误一侧**
 *         ⇒ 圆弧**不在圆上** ⇒ 写入端（D-56）以 `XN_MATH_DEGENERATE` 拒 ⇒
 *         **任何真实拐角都产不出圆弧**（实测 Apply 返回 65540，产出流只到第 2 条）。
 *         **依据**——**全树孤例**：其余 9 处同类换算（`Entry.cpp:452/453/825`、
 *         `Post.cpp:176`、`MultiAxis.cpp:126`、`HSM.cpp:135`、`Parallel.cpp:174`、
 *         `GeomSet.cpp:576`、`Math/Entry.cpp:144`）一律用 `deg / kDegPerRad` 或
 *         `deg * (π/180)` ⇒ 是**笔误**，不是口径分歧。
 *         **处置（W61）**——因子改为 `alphaDeg * 0.5 / kDegPerRad`（与 `Entry.cpp` 同口径），
 *         并删除随之失效的 `kPi`（**零 ABI**）。⚠️ **本批判据与前几批相反**：修它**就是**要
 *         改合法入参的产出 ⇒ 判据改为「**产出几何正确**」⇒ 补 `XN_CORNER_ROUND` 的**几何
 *         回归断言**（半径/切点/圆心/张角/Move 链/D-56）。**全树复核全部使用点 ⇒ 无第二
 *         处同类错误**；**待裁**——《08 篇》§4.1 圆心式仍写 "n_in = 转向法向"（缺口 ①）。
 *      ⑩ **`feedMinRatio = 0` ⇒ 尖角进给塌到 IR 下限**（已修，W61；实测
 *         9.9999999999999995e-07 mm/min，而向心限值 77.459666924148337 ⇒ 塌
 *         7.746e7 倍 ⇒ 工时/报价爆炸）：
 *         **判定**——**不是"比例语义搞反了"**：上限取 `min(a, feedMinRatio·feed)`
 *         与《08 篇》§5.2 原式「无圆角处仍需降速：**v ≤** v_min（默认 0.2·feed）」
 *         **一致**（该式是**上界**）⇒ 缺陷是「**0 未兜住**」：本结构其余 5 个同类选项
 *         一律以 `0` / `<= 0` 作"不设 / 不限"的哨兵，且 D-94 守卫**只**拒 NaN/±Inf
 *         ⇒ `0` 从未被判为非法。
 *         **处置（W61）**——上限**仅在 `feedMinRatio > 0` 时生效**（`<= 0` = "不设该
 *         上限"，**零 ABI**：只改公共头注释）；**不自动修正**。**待裁**——《08 篇》§5.2
 *         的 `v_min` 命名与"v ≤ v_min"的**上界**语义自相矛盾 ⇒ 建议负责人修订措辞。
 *      ⑪ **morph（刀轴渐变）被当成路径顶点 ⇒ 抹掉该处的拐角**（W194 修）：
 *         **现象**——`XN_MOVE_ARC_MORPH` 的契约是「**只动 axis 不动 pt**」
 *         （公共头三处逐字冻结：`Toolpath.h:139` / `Smooth.h:208-209` /
 *         `MultiAxis.h:21-23`）⇒ 它的 `pt` 与**锚点逐位相同** ⇒ 它是**刀轴姿态
 *         的插值节点**、**不是路径顶点**。本实现此前**按索引**取邻段
 *         （`v−1 / v / v+1`）⇒ morph 占了一个路径点 ⇒ 该段**长度恒 0** ⇒
 *         方向退化 ⇒ **该拐角被判「不是拐角」** ⇒ **既不限速、也不生成圆角**
 *         （W191 实测：拐角进给 44.721359549995796 → 1000；`XN_CORNER_ROUND` 的
 *         输出**无圆弧**）。
 *         **依据**——《08 篇》§4（morph 是刀轴节点，不是路径顶点）＋ 公共头契约
 *         （三处逐字）＋ W191 只读查实（D-c）。
 *         **处置（W194）**——**按 kind 跳 `ARC_MORPH` 为主 ＋ 零长段兜底**：
 *         取邻段时先按 `kind` 剔除 morph（它不是路径顶点），再在**跨越过 morph**
 *         时跳过零长段（否则该拐角仍会被零长段吞掉）。**两个现场同修**
 *         （限速的方向计算 ＋ 圆角的生成）——只修一个，另一个仍坏。
 *         ⚠️ 零长段兜底**只在跨越过 morph 时启用**：否则会翻转「**非 morph** 的
 *         零长段」的既有语义（「零长 ⇒ 不限速」）⇒ 违反「**不含 morph 的刀路
 *         逐位不变**」。
 *         **配套**——圆角把拐角点 P 换成弧 T1→T2 ⇒ 锚在 P 上的 morph 必须**跟着
 *         换到 T2**（否则它在输出流里**脱离路径**，刀尖会从 T2 跳回 P，且违反
 *         「只动 axis 不动 pt」——morph 的 `pt` 必须与**前一条** Move 的 `pt`
 *         逐位相同，而前一条是弧 ⇒ 弧的 `pt` = T2）。
 *         **待裁**——morph 的**刀轴值**是否需要随拐角重算（轴插值在**轴域**做，
 *         圆角改的是**刀尖域**）⇒ 本实现只搬**位置**、**不动 axis**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、tool/tool、motion/toolpath、motion/corner
 *  导出:   XnCorner_Default / _Apply / _LimitSpeed
 *  不变量: 产出流中每个圆弧 Move 的 `center`/`radius`/`arcPlane`/`arcSense`
 *          自洽；圆弧前后各有一段直线且相切；`jointValid` 恒为 0；
 *          限速入口只改 `feed`，不改 `pt`/`axis`/Move 条数
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev7  W210：补 `XnCorner_Apply` 的**刀具几何枚举值域守卫**——
 *                     `tool->geom` 是**宿主可写**的公共枚举字段 ⇒ 域外取值
 *                     **一读即 UB**（D-109 ③）⇒ 本入口在**任何读取之前**按位取值
 *                     （`sEnumRaw`）并判域，域外 ⇒ `XN_BAD_PARAM`（**只报错、
 *                     绝不修正**）；置于**任何落笔之前** ⇒ 失败时输出流仍为空流、
 *                     调用方原值未改写；合法入参逐位不变。读点 `:598` 的
 *                     `tool->geom` 直读改**按位取值** ⇒ 与同文件 `sToolRadius`
 *                     （`:281`）**口径统一**。**零 ABI**（未动公共头）。
 *      2026-10-21  rev6  W194：**修 D-c**（morph 抹掉拐角）——取邻段改为
 *                     **按 kind 跳 `XN_MOVE_ARC_MORPH`**（它**不是路径顶点**）
 *                     ＋ **零长段兜底**（**仅在跨越过 morph 时**启用）；**两个
 *                     现场同修**（`sCornerAllow` 的方向计算 ＋ `XnCorner_Apply`
 *                     的圆角生成）；圆角时**锚在拐角上的 morph 随拐角搬到弧终点**
 *                     （保持路径连续 ＋「只动 axis 不动 pt」）。**零 ABI**。
 *      2026-10-20  rev5  **清掉「读枚举判越界」UB（IR 载荷侧 + 刀具侧）**：本文件读
 *                     `XnMove` 的枚举字段（`kind` / `arcPlane` / `arcSense`）与
 *                     `XnTool.geom` 一律改**按位取值**（`sEnumRaw`）+ **按整数值**
 *                     判；按值枚举形参
 *                     （`sIsArcKind` / `sIsHoldKind` / `sIsCutting` / `sArcSense`）
 *                     改取 `const E&` ⇒ 调用点不再触发 lvalue-to-rvalue 转换。
 *                     **判据与错误码一字不动**（越界取值走既有 `default` 分支）。
 *      2026-10-20  rev4  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——按位取整数值再判范围。
 *      2026-10-20  rev3  **修缺口 ⑨ + ⑩（W61 专批）**：① 度→弧度因子改为
 *                     `alphaDeg * 0.5 / kDegPerRad`（删随之失效的 `kPi`）⇒ 圆角
 *                     过渡**首次真正可产出**；② `feedMinRatio` 的**上界**仅在 `> 0`
 *                     时生效（`<= 0` = "不设该上限"）⇒ 修掉进给塌到 IR 下限。
 *      2026-10-20  rev2  **D-94 第三类浮点入参 / D-102 A 批**：补 `XnCornerOpts`
 *                     与 `XnTool` 的**非有限入参**守卫（非有限 ⇒ `XN_BAD_PARAM`，
 *                     失败时输出流逐字节未改写；不自动修正）
 *      2026-10-19  rev1  初版（L7 运动合成实现组：圆角过渡与尖角限速）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Motion/Corner.h"

#include <math.h>
#include <string.h>

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 常量 ──────────────────────────────────────────────────────────────────
constexpr double kDegPerRad = 57.29577951308232087680;  ///< 弧度转度（**度 → 弧度 = deg / kDegPerRad**）
constexpr double kTinyEps   = 1e-12;  ///< 方向退化判据
constexpr double kPlaneEps  = 1e-6;   ///< 平面判别（法向与机床轴的平行度）
constexpr double kFeedFloor = 1e-6;   ///< 切削进给下限（IR 不变量要求 feed > 0）

// ── 向量工具 ──────────────────────────────────────────────────────────────
/// 三维向量长度
double sLen(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

/// 两点距离
double sDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 叉积
XnVec3 sCross(const XnVec3& a, const XnVec3& b)
{
    XnVec3 r = {a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x};
    return r;
}

/// 单位化（长度过小 ⇒ 置零并返回 false）
bool sUnit(const XnVec3& v, XnVec3* out)
{
    const double l = sLen(v);
    if (!(l > kTinyEps)) {
        out->x = 0.0;
        out->y = 0.0;
        out->z = 0.0;
        return false;
    }
    out->x = v.x / l;
    out->y = v.y / l;
    out->z = v.z / l;
    return true;
}

/// 两个向量的夹角（度）：atan2(|a×b|, a·b)，**不用 acos**（后者近 0 时病态）
double sAngleDeg(const XnVec3& a, const XnVec3& b)
{
    const XnVec3 c = sCross(a, b);
    return atan2(sLen(c), a.x * b.x + a.y * b.y + a.z * b.z) * kDegPerRad;
}

// ── kind 判别 ────────────────────────────────────────────────────────────
/// 圆弧类 kind（`XN_MOVE_ARC` 到 `XN_MOVE_TROCHOID` 的连续区间）
bool sIsArcKind(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k == XN_MOVE_ARC || k == XN_MOVE_HELIX || k == XN_MOVE_TROCHOID;
}

/// 快移/停留类 kind
bool sIsHoldKind(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k == XN_MOVE_RAPID || k == XN_MOVE_DWELL;
}

/// 参与切削的 kind
bool sIsCutting(const XnMoveKind& kind)
{
    return !sIsHoldKind(kind);
}

/// **morph（刀轴渐变）** kind
///
/// @note `XN_MOVE_ARC_MORPH` 的契约是「**只动 axis 不动 pt**」（公共头三处逐字：
///       `Toolpath.h:139` / `Smooth.h:208-209` / `MultiAxis.h:21-23`）⇒ 它是
///       **刀轴姿态的插值节点**、**不是路径顶点** ⇒ 它**既不产生**拐角，
///       **也不抹掉**拐角（见文件头缺口 ⑪）。
bool sIsMorphKind(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k == XN_MOVE_ARC_MORPH;
}

/// 两点是否**逐位相同**
bool sSamePt(const XnVec3& a, const XnVec3& b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

// ── 判定几何族枚举是否合法（**按整数值判**；未登记值按参数非法处理）────────
//
// **值域集合与 `src/Tool/Tool.cpp` 的 `sValidGeomRaw` 同一集合**（同一个枚举
// `XnToolGeom`）⇒ 两处口径一致（判据集合一字未动，D-102 ①）。
bool sValidGeomRaw(int32_t raw)
{
    switch (raw) {
    case XN_GEOM_FLAT:
    case XN_GEOM_BALL:
    case XN_GEOM_BULL:
    case XN_GEOM_DISC:
    case XN_GEOM_SPHERE:
    case XN_GEOM_TORUS:
        return true;
    default:
        return false;
    }
}

// ── 刀具的有效角半径（与 L2 刀具库同口径：决定能进入的最小内圆角）────────
double sToolRadius(const XnTool& tool)
{
    double r = tool.dia * 0.5;
    const int32_t g = sEnumRaw(tool.geom);              // **按位取值**（不读枚举值）
    if (g == XN_GEOM_BULL || g == XN_GEOM_BALL || g == XN_GEOM_SPHERE) {
        r = tool.cornerR;
    }
    return r + tool.wearR;
}

// ── 圆弧段的切向（用于与圆弧相邻的拐角；直线段取段方向）──────────────────
///
/// @param[in]  mv    圆弧类 Move
/// @param[in]  atEnd true = 取终点切向；false = 取起点切向
/// @param[in]  start 圆弧的起点（终点切向时忽略）
///
/// @note 切向 = 半径向量的垂线，旋向由 `arcSense` 决定（G17/G18/G19 的正方向
///       分别为绕 +Z/+Y/+X）。
bool sArcTangent(const XnMove& mv, const XnVec3& start, bool atEnd, XnVec3* out)
{
    const XnVec3 p = atEnd ? mv.pt : start;
    const XnVec3 r = {p.x - mv.center.x, p.y - mv.center.y, p.z - mv.center.z};
    XnVec3 tan = {0.0, 0.0, 0.0};
    switch (sEnumRaw(mv.arcPlane)) {                   // **按位取值**（不读枚举值）
    case XN_ARC_XZ:
        tan = XnVec3{r.z, 0.0, -r.x};
        break;
    case XN_ARC_YZ:
        tan = XnVec3{0.0, -r.z, r.y};
        break;
    case XN_ARC_XY:
    default:
        tan = XnVec3{-r.y, r.x, 0.0};
        break;
    }
    if (sEnumRaw(mv.arcSense) == XN_ARC_CW) {          // **按位取值**（不读枚举值）
        tan.x = -tan.x;
        tan.y = -tan.y;
        tan.z = -tan.z;
    }
    return sUnit(tan, out);
}

// ── 拐角所在平面是否可由机床基准面表达 ───────────────────────────────────
///
/// @param[out] plane 接收基准面代码
///
/// @return true = 可表达
///
/// @note 判据：转向法向须与某机床基准轴**平行**（正负皆可——平面的朝向由
///       `arcSense` 表达，法向反号不改变"在哪个平面内"这一事实）。
bool sMachinePlane(const XnVec3& dIn, const XnVec3& dOut, XnArcPlane* plane)
{
    XnVec3 n = {0.0, 0.0, 0.0};
    if (!sUnit(sCross(dIn, dOut), &n)) {
        return false;                                // 转向退化（α → 0 或 π）
    }
    const double ax = fabs(n.x);
    const double ay = fabs(n.y);
    const double az = fabs(n.z);
    if (az >= 1.0 - kPlaneEps) {
        *plane = XN_ARC_XY;
        return true;
    }
    if (ay >= 1.0 - kPlaneEps) {
        *plane = XN_ARC_XZ;
        return true;
    }
    if (ax >= 1.0 - kPlaneEps) {
        *plane = XN_ARC_YZ;
        return true;
    }
    return false;                                    // 一般曲面 ⇒ 平面不可表达
}

// ── 圆弧的旋向（相对**机床基准面**的正方向判定，而非相对转向法向）───────
///
/// @note 这是《08 篇》未写明的一处：IR 的 `arcSense` 表达的是 G02/G03，即相对
///       基准面正方向的旋向；而转向法向可能与基准轴**反号**（如 XY 面内的顺时针
///       转向，其法向为 −Z）。若按转向法向判旋向，顺时针弯会被误报为逆时针。
XnArcSense sArcSense(const XnVec3& t1, const XnVec3& t2, const XnVec3& center,
                     const XnArcPlane& plane)
{
    const XnVec3 u1 = {t1.x - center.x, t1.y - center.y, t1.z - center.z};
    const XnVec3 u2 = {t2.x - center.x, t2.y - center.y, t2.z - center.z};
    const XnVec3 cr = sCross(u1, u2);
    double s = 0.0;
    switch (sEnumRaw(plane)) {                         // **按位取值**（不读枚举值）
    case XN_ARC_XZ:
        s = cr.y;                                   // 基准面法向 +Y
        break;
    case XN_ARC_YZ:
        s = cr.x;                                   // 基准面法向 +X
        break;
    case XN_ARC_XY:
    default:
        s = cr.z;                                   // 基准面法向 +Z
        break;
    }
    return (s > 0.0) ? XN_ARC_CCW : XN_ARC_CW;
}

// ── 流访问助手 ────────────────────────────────────────────────────────────
/// 取第 i 条 Move（失败即 false）
bool sGet(const XnToolpath* tp, int32_t i, XnMove* out)
{
    const XnMove* mv = nullptr;
    if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
        return false;
    }
    *out = *mv;
    return true;
}

/// 顶点的**邻段（路径顶点）**搜索：取顶点 `v` 的上一个/下一个**路径顶点**
///
/// @param[in]  in      输入流
/// @param[in]  v       顶点序号（Move 序号；顶点在 Move `v` 的 `pt`）
/// @param[in]  mid     顶点 Move（`v` 那一条）
/// @param[in]  forward true = 向后找（下一个路径顶点）；false = 向前找（上一个）
/// @param[out] nb      找到的邻段 Move（未找到时逐位清零）
/// @param[out] dir     该邻段给出的方向（单位向量；未找到时为零）
///
/// @return true = 找到**方向可用**的邻段
///
/// @note **规则（选项 ④）**——**按 kind 跳 `ARC_MORPH` 为主**（它不是路径顶点 ⇒
///       它的零长段**不得**参与方向计算）＋ **零长段兜底**（搜索**跨越过 morph**
///       后仍落在零长段上时，继续向外找：否则该拐角仍会被零长段吞掉）。
/// @note ⚠️ **零长段兜底只在"跨越过 morph"时启用**：否则会翻转「**非 morph** 的
///       零长段」的既有语义（「零长 ⇒ 不限速」）⇒ 违反「**不含 morph 的刀路
///       逐位不变**」（见文件头缺口 ⑪）。
/// @note 圆弧邻段用**切向**代替弦向（`sArcTangent`）：入射取**终点**切向，出射取
///       **起点**切向（起点 = 顶点 `mid.pt`——morph 不动刀尖 ⇒ 弧的起点仍是顶点）。
bool sNeighborVertex(const XnToolpath* in, int32_t v, const XnMove& mid, bool forward,
                      XnMove* nb, XnVec3* dir)
{
    const int32_t n = XnToolpath_Count(in);
    *nb = XnMove{};
    *dir = XnVec3{0.0, 0.0, 0.0};
    bool skippedMorph = false;
    int32_t i = forward ? (v + 1) : (v - 1);
    while (forward ? (i < n) : (i >= 0)) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return false;
        }
        if (sIsMorphKind(mv.kind)) {
            skippedMorph = true;                      // **主判据**：morph 不是路径顶点
            i += forward ? 1 : -1;
            continue;
        }
        XnVec3 d = {0.0, 0.0, 0.0};
        if (sIsArcKind(mv.kind)) {
            if (forward) {
                (void)sArcTangent(mv, mid.pt, false, &d);   // 圆弧起点切向
            } else {
                (void)sArcTangent(mv, mv.pt, true, &d);     // 圆弧终点切向
            }
        } else {
            const XnVec3 seg = forward
                ? XnVec3{mv.pt.x - mid.pt.x, mv.pt.y - mid.pt.y, mv.pt.z - mid.pt.z}
                : XnVec3{mid.pt.x - mv.pt.x, mid.pt.y - mv.pt.y, mid.pt.z - mv.pt.z};
            (void)sUnit(seg, &d);
        }
        if (sLen(d) > kTinyEps) {
            *nb = mv;
            *dir = d;
            return true;
        }
        if (!skippedMorph) {
            return false;                            // 零长段 ⇒ 方向退化 ⇒ 不是拐角
        }
        i += forward ? 1 : -1;                       // **零长段兜底**：继续向外找
    }
    return false;
}

/// 公共入参校验（两个产出型入口共用）
XnStatus sValidateCommon(const XnCornerOpts* opts, const XnTool* tool,
                          const XnToolpath* in, XnToolpath* out)
{
    if (opts == nullptr || tool == nullptr || in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnCornerOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    if (out == in) {
        return XN_BAD_PARAM;                        // 输出流不得与输入流同一指针
    }
    if (XnToolpath_Count(out) != 0) {
        return XN_BAD_PARAM;                        // 输出流必须为空流
    }
    const int32_t n = XnToolpath_Count(in);
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(in, i, &mv) != XN_OK || mv == nullptr) {
            return XN_BAD_PARAM;
        }
        if (mv->jointValid != 0) {
            return XN_BAD_PARAM;                    // L6/L7 一律写 jointValid = 0
        }
    }
    return XN_OK;
}

/// 产出膨胀预算校验（超预算 ⇒ XN_OVERFLOW；见文件头缺口 ⑥）
bool sWithinBudget(const XnCornerOpts* opts, int32_t inCount, int32_t outCount)
{
    if (opts->maxGrowFactor <= 0.0) {
        return true;                                // <= 0 表示不限
    }
    const double limit = static_cast<double>(inCount) * opts->maxGrowFactor;
    return static_cast<double>(outCount) <= limit;
}

// ── 第三类浮点入参守卫（D-94 / D-102 A 批）────────────────────────────────
///
/// @note **口径**——浮点藏在**结构体指针**里 ⇒ 按入口签名枚举必然漏掉（D-94）。
///       守卫范围 = **该入口实际读取的 double 字段**：不读的字段**不拒**（跨域
///       校验就是过度校验）⇒ 台账 `tools/structfloat-audit.txt` 记 `NA`。
///       非有限 ⇒ `XN_BAD_PARAM`；**置于任何落笔之前** ⇒ 失败时输出流逐字节
///       未改写；**不自动修正**：不夹值、不换缺省、不静默忽略。

/// 刀具侧守卫：只校验 `sToolRadius` **真的读**的三个 double 字段
///
/// @note `XnTool` 的其余 11 个 `double`（刃长 / 刃数 / 刀柄 / 螺旋角 / 切削
///       限值等）本层**不读** ⇒ 不拒（台账记 `NA`）。
bool sToolFinite(const XnTool* t)
{
    return isfinite(t->dia) && isfinite(t->cornerR) && isfinite(t->wearR);
}

/// 圆角过渡入口（`XnCorner_Apply`）的选项守卫
///
/// @note 该入口只读**圆角域**的五个 `double`：`radius` / `radiusFactor` /
///       `maxTurnDeg` / `minSegRatio` / `maxGrowFactor`；`accelMax` / `jerkMax` /
///       `feedMinRatio` 属**限速域**，本入口**不读** ⇒ 不拒。
bool sApplyOptsFinite(const XnCornerOpts* o)
{
    return isfinite(o->radius) && isfinite(o->radiusFactor) &&
           isfinite(o->maxTurnDeg) && isfinite(o->minSegRatio) &&
           isfinite(o->maxGrowFactor);
}

/// 尖角限速入口（`XnCorner_LimitSpeed`）的选项守卫
///
/// @note 该入口只读**限速域**的四个 `double`：`accelMax` / `jerkMax` /
///       `feedMinRatio` / `maxTurnDeg`；`radius` / `radiusFactor` /
///       `minSegRatio` / `maxGrowFactor` 属**圆角域**，本入口**不读** ⇒ 不拒。
bool sLimitOptsFinite(const XnCornerOpts* o)
{
    return isfinite(o->accelMax) && isfinite(o->jerkMax) &&
           isfinite(o->feedMinRatio) && isfinite(o->maxTurnDeg);
}

}  // namespace

// ── 填入角点处理选项的默认值 ─────────────────────────────────────────────
extern "C" XnStatus XnCorner_Default(XnCornerOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    XnCornerOpts o = {};
    o.structSize      = static_cast<int32_t>(sizeof(XnCornerOpts));
    o.mode            = XN_CORNER_NONE;            // 默认不处理角点
    o.allowFallback   = 0;                         // 默认不降级
    o.pad0            = 0;
    o.radius          = 0.0;                       // <= 0 表示按 radiusFactor·R 取
    o.radiusFactor    = 1.0;                       // ρ = R ⇒ 保持尖角
    o.maxTurnDeg      = 30.0;                      // 角点判定阈 30°
    o.minSegRatio     = 0.5;                       // 切距占比上限 0.5
    o.maxGrowFactor   = 1.5;                       // 膨胀预算 1.5×
    o.accelMax        = 0.0;                       // <= 0 表示不约束
    o.jerkMax         = 0.0;                       // 0 表示不约束
    o.feedMinRatio    = 0.2;                       // 尖角最小进给占比 0.2
    *opts = o;
    return XN_OK;
}

// ── 角点圆角过渡：把折线角点替换为相切的 G2/G3 圆弧 ─────────────────────
extern "C" XnStatus XnCorner_Apply(const XnCornerOpts* opts, const XnTool* tool,
                                   const XnToolpath* in, XnToolpath* out,
                                   XnCornerFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_CORNER_FAULT_NONE;             // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, tool, in, out);
    if (st != XN_OK) {
        return st;
    }
    /* **第三类浮点入参（D-94）**：校验置于**任何落笔之前**（本入口会往输出流里
       推 Move）⇒ 失败时输出流仍为空流、调用方原值未改写。 */
    if (!sApplyOptsFinite(opts) || !sToolFinite(tool)) {
        return XN_BAD_PARAM;
    }
    /* **枚举值域守卫（W210）**：`tool->geom` 是**公共结构 `XnTool` 的字段**、
       宿主**可构造**（本入口的刀具由**调用方**给出）⇒ 域外取值**一读即 UB**
       （D-109 ③）⇒ 必须在**任何读取之前**按位取值（`sEnumRaw`）并判域。
       域外 ⇒ `XN_BAD_PARAM`（**只报错、绝不修正**：不钳位、不换缺省——
       `00 篇` §3.3 禁"自动修正"）。置于**任何落笔之前**（本入口的落笔是往输出流
       里推 Move）⇒ 失败时输出流仍为空流、调用方原值未改写；合法入参逐位不变。
       ⚠️ 本入口的 `*fault` 由开头的固定落笔写入（既有契约："本入口总是写入
       fault"）⇒ 失败路径上 `*fault` 的取值与既有的浮点守卫失败路径**完全一致**。 */
    if (!sValidGeomRaw(sEnumRaw(tool->geom))) {
        return XN_BAD_PARAM;
    }
    const XnCornerOpts* o = opts;
    const int32_t n = XnToolpath_Count(in);
    const double toolR = sToolRadius(*tool);

    // ── 非 ROUND 模式：逐位复制输入流（圆角过渡是唯一的越权例外）─────────
    if (sEnumRaw(o->mode) != XN_CORNER_ROUND) {   // **按位取值**（不读枚举值）
        for (int32_t i = 0; i < n; ++i) {
            XnMove mv = {};
            if (!sGet(in, i, &mv)) {
                return XN_BAD_PARAM;
            }
            st = XnToolpath_Push(out, &mv);
            if (st != XN_OK) {
                return st;
            }
        }
        return XN_OK;
    }

    // ── 圆角半径：球头刀须由调用方预先算好球面偏置半径 ───────────────────
    double rho = o->radius;
    if (!(rho > 0.0)) {
        const int32_t geomRaw = sEnumRaw(tool->geom);       // **按位取值**（不读枚举值）
        if (geomRaw == XN_GEOM_BALL || geomRaw == XN_GEOM_SPHERE) {
            if (fault != nullptr) {
                *fault = XN_CORNER_FAULT_CURVATURE;  // 未预解球面偏置
            }
            return XN_MOTION_CORNER_DEGENERATE;
        }
        rho = o->radiusFactor * toolR;
        if (!(rho > 0.0)) {
            if (fault != nullptr) {
                *fault = XN_CORNER_FAULT_TOOL;        // 刀具无有效半径
            }
            return XN_MOTION_CORNER_DEGENERATE;
        }
    }

    // ── 主循环：单趟前向扫描，逐拐角处理 ────────────────────────────────
    XnVec3 cur = {0.0, 0.0, 0.0};                  // 路径当前终点（上一个已产出点）
    bool haveCur = false;
    int32_t outCount = 0;
    XnCornerFault degraded = XN_CORNER_FAULT_NONE;  // 首个降级事实
    /* **morph 随拐角搬家**（D-c 修法的配套，见文件头缺口 ⑪）：圆角把拐角点 P
       换成弧 T1→T2 ⇒ **锚在 P 上的 morph**（刀轴节点）必须**跟着换到 T2** ⇒
       ① 否则它在输出流里**脱离路径**（刀尖会从 T2 跳回 P ⇒ 真实的跳刀）；② 且
       违反「只动 axis 不动 pt」（morph 的 `pt` 必须与**前一条** Move 的 `pt`
       逐位相同，而前一条是弧 ⇒ 弧的 `pt` = T2）。**只搬位置、不动 axis**。 */
    XnVec3 anchorOld = {0.0, 0.0, 0.0};            // 被圆角替换掉的拐角原坐标
    XnVec3 anchorNew = {0.0, 0.0, 0.0};            // 圆角后的等价坐标（弧的终点）
    bool hasAnchor = false;
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        XnMove nxt = {};
        XnVec3 dOut = {0.0, 0.0, 0.0};
        /* 邻段按**路径顶点**取（**跳过 morph**）：morph 不是路径顶点 ⇒ 它的零长
           段不得参与方向计算（否则它会抹掉它所在的那个拐角——D-c）。 */
        const bool hasNext = sNeighborVertex(in, i, mv, true, &nxt, &dOut);
        if (!haveCur) {
            cur = mv.pt;
            haveCur = true;
        }
        // 拐角判据：本点是直线切削 Move、不是首末点、转角超阈
        bool isCorner = (i > 0) && hasNext && (sEnumRaw(mv.kind) == XN_MOVE_FEED) &&
                        (o->maxTurnDeg >= 0.0);
        if (isCorner) {
            XnVec3 dIn = {0.0, 0.0, 0.0};
            const bool okIn = sUnit(XnVec3{mv.pt.x - cur.x, mv.pt.y - cur.y,
                                           mv.pt.z - cur.z}, &dIn);
            if (!okIn || sLen(dOut) <= kTinyEps) {
                isCorner = false;                    // 方向退化 ⇒ 不是拐角
            } else if (sAngleDeg(dIn, dOut) <= o->maxTurnDeg) {
                isCorner = false;                    // 转角未超阈 ⇒ 不是拐角
            }
        }
        if (!isCorner) {
            XnMove outMv = mv;
            if (hasAnchor && sIsMorphKind(mv.kind) && sSamePt(mv.pt, anchorOld)) {
                outMv.pt = anchorNew;               // **morph 随拐角搬家**（见上）
            }
            st = XnToolpath_Push(out, &outMv);
            if (st != XN_OK) {
                return st;
            }
            outCount += 1;
            cur = outMv.pt;
            if (!sIsMorphKind(mv.kind)) {
                hasAnchor = false;                  // 非 morph ⇒ morph 链结束
            }
            if (!sWithinBudget(o, n, outCount)) {
                return XN_OVERFLOW;                 // 预算超限（见文件头缺口 ⑥）
            }
            continue;
        }

        // ── 拐角处理：构造相切圆弧 ──────────────────────────────────────
        XnVec3 dIn = {0.0, 0.0, 0.0};
        (void)sUnit(XnVec3{mv.pt.x - cur.x, mv.pt.y - cur.y, mv.pt.z - cur.z}, &dIn);
        /* `dOut` 已由 `sNeighborVertex` 给出（**跳过 morph** 的邻段方向）⇒ 不重算。 */
        const double alphaDeg = sAngleDeg(dIn, dOut);
        /* **度 → 弧度**：`kDegPerRad` 是**弧度转度**（180/π）⇒ 除以它才是弧度
           （= deg·π/180）。此前此处误写成 `alphaDeg * 0.5 * (kPi / kDegPerRad)`
           ⇒ 因子大了整整 π 倍 ⇒ `tanT` 为负 ⇒ 圆弧不在圆上 ⇒ 被写端 D-56 拒
           （见文件头缺口 ⑨）。 */
        const double half = alphaDeg * 0.5 / kDegPerRad;
        const double lenIn = sDist(cur, mv.pt);
        const double lenOut = sDist(mv.pt, nxt.pt);
        const double tanT = rho * tan(half);
        XnCornerFault local = XN_CORNER_FAULT_NONE;
        if (alphaDeg <= 0.0 || alphaDeg >= 180.0) {
            local = XN_CORNER_FAULT_ANGLE;           // 夹角退化（折返）
        } else if (tanT > lenIn * o->minSegRatio || tanT > lenOut * o->minSegRatio) {
            local = XN_CORNER_FAULT_LENGTH;          // 切距超出可让出的长度
        }
        XnArcPlane plane = XN_ARC_NONE;
        if (local == XN_CORNER_FAULT_NONE && !sMachinePlane(dIn, dOut, &plane)) {
            local = XN_CORNER_FAULT_CURVATURE;       // 平面不可表达
        }
        if (local != XN_CORNER_FAULT_NONE) {
            if (o->allowFallback == 0) {
                if (fault != nullptr) {
                    *fault = local;
                }
                return XN_MOTION_CORNER_DEGENERATE;
            }
            if (degraded == XN_CORNER_FAULT_NONE) {
                degraded = local;                    // 降级事实写入 fault（不静默）
            }
            st = XnToolpath_Push(out, &mv);          // 降级：角点原样保留
            if (st != XN_OK) {
                return st;
            }
            outCount += 1;
            cur = mv.pt;
            hasAnchor = false;                      // 拐角原样保留 ⇒ 无 morph 搬家
            if (!sWithinBudget(o, n, outCount)) {
                return XN_OVERFLOW;
            }
            continue;
        }

        // 切点与圆心（见文件头缺口 ①：w = normalize(d_out − d_in)）
        const double cosHalf = cos(half);
        XnVec3 w = {0.0, 0.0, 0.0};
        if (!sUnit(XnVec3{dOut.x - dIn.x, dOut.y - dIn.y, dOut.z - dIn.z}, &w)) {
            if (fault != nullptr) {
                *fault = XN_CORNER_FAULT_ANGLE;
            }
            return XN_MOTION_CORNER_DEGENERATE;
        }
        const XnVec3 t1 = {mv.pt.x - tanT * dIn.x, mv.pt.y - tanT * dIn.y,
                           mv.pt.z - tanT * dIn.z};
        const XnVec3 t2 = {mv.pt.x + tanT * dOut.x, mv.pt.y + tanT * dOut.y,
                           mv.pt.z + tanT * dOut.z};
        const double k = rho / cosHalf;
        const XnVec3 center = {mv.pt.x + k * w.x, mv.pt.y + k * w.y, mv.pt.z + k * w.z};

        // 第一段：直线 P_{i-1} → T1（继承原拐点 Move 的刀号/刀轴/进给/补偿）
        XnMove line1 = mv;
        line1.kind = XN_MOVE_FEED;
        line1.pt = t1;
        line1.arcPlane = XN_ARC_NONE;
        line1.arcSense = XN_ARC_CCW;
        line1.arcFull = 0;
        line1.center = XnVec3{0.0, 0.0, 0.0};
        line1.radius = 0.0;
        st = XnToolpath_Push(out, &line1);
        if (st != XN_OK) {
            return st;
        }
        outCount += 1;

        // 第二段：圆弧 T1 → T2
        XnMove arc = mv;
        arc.kind = XN_MOVE_ARC;
        arc.pt = t2;
        arc.center = center;
        arc.radius = rho;
        arc.arcPlane = plane;
        arc.arcSense = sArcSense(t1, t2, center, plane);
        arc.arcFull = 0;
        st = XnToolpath_Push(out, &arc);
        if (st != XN_OK) {
            return st;
        }
        outCount += 1;
        cur = t2;                                   // 路径终点推进到 T2
        /* **登记 morph 搬家锚点**：锚在拐角点 P 上的 morph（刀轴节点）必须跟着
           换到 T2（见文件头缺口 ⑪）⇒ 此刻登记，循环里遇到该 morph 时改写。 */
        anchorOld = mv.pt;
        anchorNew = t2;
        hasAnchor = true;
        if (!sWithinBudget(o, n, outCount)) {
            return XN_OVERFLOW;
        }
    }
    if (fault != nullptr && degraded != XN_CORNER_FAULT_NONE) {
        *fault = degraded;                          // 降级事实不静默
    }
    return XN_OK;
}

/// 拐角（顶点 v）处的进给上限
///
/// @param[in]  in     输入流
/// @param[in]  v      顶点序号（Move 序号；顶点位于 Move v 的 `pt`）
/// @param[out] allow  进给上限（mm/min）
///
/// @return true = 该顶点是拐角（转角超阈）且已给出上限
///
/// @note 拐角的"等效曲率半径"：相邻有圆角（圆弧类 Move）时取该圆弧半径，
///       否则取刀具半径（无圆角处另设 `feedMinRatio` 的**上限**，> 0 时才生效）。
bool sCornerAllow(const XnToolpath* in, int32_t v, const XnCornerOpts* o,
                  double toolR, double* allow)
{
    const int32_t n = XnToolpath_Count(in);
    if (v <= 0 || v + 1 >= n) {
        return false;                               // 顶点须有左右邻居
    }
    XnMove mid = {};
    if (!sGet(in, v, &mid)) {
        return false;
    }
    if (sIsMorphKind(mid.kind)) {
        return false;                               // **morph 不是路径顶点** ⇒ 不是拐角
    }
    XnMove prev = {};
    XnMove next = {};
    XnVec3 dIn = {0.0, 0.0, 0.0};
    XnVec3 dOut = {0.0, 0.0, 0.0};
    /* 邻段按**路径顶点**取（**跳过 morph**）：morph 是刀轴节点、不是路径顶点 ⇒
       它的零长段不得参与方向计算（否则它会抹掉它所在的那个拐角——D-c）。 */
    if (!sNeighborVertex(in, v, mid, false, &prev, &dIn) ||
        !sNeighborVertex(in, v, mid, true, &next, &dOut)) {
        return false;                               // 方向退化 ⇒ 不是拐角
    }
    if (sAngleDeg(dIn, dOut) <= o->maxTurnDeg) {
        return false;                               // 转角未超阈 ⇒ 不是拐角
    }
    double filletR = 0.0;
    if (sIsArcKind(prev.kind)) {
        filletR = prev.radius;
    } else if (sIsArcKind(next.kind)) {
        filletR = next.radius;
    }
    const double rhoC = (filletR > 0.0) ? filletR : toolR;
    double a = 1e300;                              // 无约束
    if (o->accelMax > 0.0) {
        const double lim = sqrt(o->accelMax * rhoC);
        if (lim < a) {
            a = lim;
        }
    }
    if (!(filletR > 0.0) && o->feedMinRatio > 0.0) {
        /* 无圆角处另设**上限**：v ≤ feedMinRatio · 名义进给（《08 篇》§5.2：
           "无圆角处仍需降速：v ≤ v_min（默认 0.2·feed）"——该式是**上界**，不是下界）。
           `feedMinRatio <= 0` = **不设该上限**（与 `accelMax` / `jerkMax` /
           `maxGrowFactor` 的哨兵口径一致）⇒ 此前 0 会把上限压成 0 ⇒ 进给被兜到
           IR 下限 `kFeedFloor` = 1e-6（见文件头缺口 ⑩）。 */
        const double hi = o->feedMinRatio * mid.feed;
        if (hi < a) {
            a = hi;
        }
    }
    *allow = a;
    return true;
}

// ── 尖角限速：按向心加速度约束重写 `feed`（只降不升的前向传播）──────────
extern "C" XnStatus XnCorner_LimitSpeed(const XnCornerOpts* opts, const XnTool* tool,
                                        const XnToolpath* in, XnToolpath* out,
                                        XnCornerFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_CORNER_FAULT_NONE;             // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, tool, in, out);
    if (st != XN_OK) {
        return st;
    }
    /* **第三类浮点入参（D-94）**：校验置于**任何落笔之前**（本入口会往输出流里
       推 Move）⇒ 失败时输出流仍为空流、调用方原值未改写。 */
    if (!sLimitOptsFinite(opts) || !sToolFinite(tool)) {
        return XN_BAD_PARAM;
    }
    const XnCornerOpts* o = opts;
    const double toolR = sToolRadius(*tool);
    const int32_t n = XnToolpath_Count(in);
    const double kInf = 1e300;
    double vPrev = kInf;                           // 上一条 Move 的最终进给
    XnMove prevMove = {};
    bool havePrev = false;
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        if (!sIsCutting(mv.kind)) {
            // 快移/停留：feed 不参与；且是**段边界** ⇒ 传播值复位
            st = XnToolpath_Push(out, &mv);
            if (st != XN_OK) {
                return st;
            }
            vPrev = kInf;
            prevMove = mv;
            havePrev = true;
            continue;
        }
        // (1) 圆弧自身的曲率约束（等效曲率半径 = 该弧半径）
        double allow = mv.feed;                     // 名义进给
        if (sIsArcKind(mv.kind) && o->accelMax > 0.0) {
            const double lim = sqrt(o->accelMax * mv.radius);
            if (lim < allow) {
                allow = lim;
            }
        }
        // (2) 相邻两顶点的拐角约束
        double cornerAllow = kInf;
        double a = 0.0;
        if (i >= 1 && sCornerAllow(in, i - 1, o, toolR, &a) && a < cornerAllow) {
            cornerAllow = a;
        }
        if (sCornerAllow(in, i, o, toolR, &a) && a < cornerAllow) {
            cornerAllow = a;
        }
        if (cornerAllow < allow) {
            allow = cornerAllow;
        }
        // (3) 前向传播（只降不升；段内 ⇒ 与串行逐位一致，P6）
        const double vProp = (vPrev < kInf) ? ((vPrev < mv.feed) ? vPrev : mv.feed)
                                            : mv.feed;
        double v = (vProp < allow) ? vProp : allow;
        // (4) 加加速度约束：降速不得快于 jerkMax；**安全限值优先**（见缺口 ⑦）
        if (o->jerkMax > 0.0 && havePrev && vPrev < kInf) {
            const double ds = sDist(prevMove.pt, mv.pt);
            const double floorV = vPrev - o->jerkMax * ds;
            if (v < floorV) {
                v = (floorV < allow) ? floorV : allow;
            }
        }
        if (!(v > kFeedFloor)) {
            v = kFeedFloor;                         // IR 不变量要求 feed > 0
        }
        mv.feed = v;                                // 只改 feed，其余逐位保留
        st = XnToolpath_Push(out, &mv);
        if (st != XN_OK) {
            return st;
        }
        vPrev = v;
        prevMove = mv;
        havePrev = true;
    }
    return XN_OK;
}
