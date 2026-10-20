/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Entry.cpp
 *  模块:   motion（L7 运动合成） / entry（进退刀构造）
 *  职责:   进刀与退刀段的构造实现：四法几何构造、刀具半径约束与可失败语义
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **进退刀是崩刀率的第一因子**（《08 篇》§1）：构造得好刀具受力均匀，构造得差
 *      切入瞬间就折；"怎么进"属刀轨工程，归本层（策略层只决定"从哪里进、往哪里出"）。
 *
 *      **四种构造**（§3.1）：① 插入（沿负刀轴直插）；② 斜坡（直线下降，倾角 α）；
 *      ③ 螺旋（圆弧 + 轴向同步推进，ρ ≥ 1.2R）；④ 圆弧（平面圆弧 + 轴向下降，ψ）；
 *      退刀按**镜像位移**执行（缺口 ④）。
 *
 *      **"装不下"必须显式失败**：螺旋半径 < 1.2R 时外圈先切硬料；斜坡角超过
 *      刀具犁削能力上限时刀刃被"犁"而不是"切"。**不能悄悄降级**（悄悄降级会让崩刀
 *      率在事后统计里表现为"策略问题"，根因却在合成层）⇒ 本层给出
 *      `XN_MOTION_LEAD_INFEASIBLE`（状态）+ `XnEntryFault`（分类）两级定位；调用方
 *      显式打开 `allowFallback` 时才降级为直线插入，且**降级事实写入 `fault`**。
 *
 *      **只读输入、只写输出**：本层从不改写输入流，故失败不会留下半改的 IR；
 *      但输出流可能已含部分 Move，调用方须按 Arena 整体回滚纪律丢弃它。
 *
 *      **工位/换面标记的优先级与放置规则**（W119 / D-149）：`XnLinkKind` 是**单值**
 *      枚举 ⇒ 一条 Move 只能带一个标记 ⇒ 冲突时必须取舍。本层取**工位标记优先**
 *      （`XN_LINK_STATION` > `XN_LINK_CUT` > `XN_LINK_RETRACT` > `XN_LINK_NONE`）：
 *      丢失工位标记 ⇒ 写出器**不切换工件坐标系** ⇒ **程序与刀路不一致 ⇒ 实际过切**；
 *      丢失 CUT 只让模态压缩与仿真分段**略粗**（多写一行 / 分段粗一点）⇒ 两侧代价
 *      **不对等** ⇒ 工位标记优先。
 *      **放置规则（标记"骑"在它所标注的那条 Move 的身份上）**：
 *        ① 切块首条是**切削** Move 且带工位标记 ⇒ 本层把它**改写**成"接近快移 +
 *           进刀段"⇒ 标记**前移**到**接近快移**——它就是该切块产出流的**第一条**
 *           = **该工位几何段的起点**（写出器在标记处切工件坐标系 ⇒ **接近路径必须
 *           落在新坐标系里**）⇒ 原切块首条上的标记**清零**（否则一个工位**两个**
 *           标记 ⇒ 工位序号全体错位）；
 *        ② 切块首条**不是**切削 Move（本层未插进刀段）⇒ 该条**原地不动** ⇒ 标记
 *           留在它身上（它就是该切块产出流的第一条）；
 *        ③ 标记落在切块**中间** ⇒ 该条**原地不动**（照原样产出）；
 *        ④ **补打的 CUT 不得覆盖工位标记**（CUT 让位 ⇒ **顺延**到下一条不带工位
 *           标记的 Move）；**合成的退刀段**（主体末条的拷贝）**不得携带**工位标记。
 *      **本层对工位标记的承诺**：产出流里 `XN_LINK_STATION` 的个数 **==** 输入流里
 *      的个数（**不多不少**）⇒ 工位序号（= 标记在刀路中的**出现序号**，0 起）不破；
 *      标记的**相对顺序**与输入一致；标记落在**该工位几何段的起点**（**不得后移**到
 *      下一工位的几何里）。**输入里没有工位标记的刀路 ⇒ 产出流逐字节不变**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **螺旋进刀的终点几何不自洽（仍未关闭）**：`XnMove` 的圆弧字段（center /
 *         radius / arcPlane / arcFull）只能表达**等半径的圆柱面螺旋**——其终点
 *         位于半径 ρ 处而**不在刀轴上**；而冻结头要求进刀 Move 的 `pt` 是
 *         "切削主体的首点"（在刀轴上）。二者不可同时满足。本实现按**冻结头**
 *         写 `pt`（轴上的主体首点），圆弧字段按"以刀轴为轴的圆柱螺旋"填写，
 *         并把该不自洽登记在此：IR 缺"螺旋起止方位角/螺距"字段。待裁：给 IR
 *         追加螺距与起始方位角字段，或改约定（`pt` 写螺旋终点）。
 *         ⚠ 螺旋**不受写入端 D-56 圆弧几何门约束**（该门按**几何语义**限定作用域
 *         为 `XN_MOVE_ARC`）⇒ 螺旋进刀当前仍可用，本轮**未动**螺旋路径。
 *      ② **斜坡角上限公式与默认角不自洽**：《08 篇》§3.2 与 `Entry.h` 的
 *         @note 给出 α ≤ 2·arctan(fz_max / 2R)，而 `XnEntry_Default` 的默认
 *         `rampAngleDeg` 是 5°。对常见刀具（fz_max ≈ 0.05 mm/z、R ≈ 5 mm）
 *         该上限仅约 0.57°，故**默认选项下的斜坡进刀几乎必然被判 ANGLE 不
 *         可行**。本实现按公式**字面执行**（不擅自放宽——放宽会让"犁削"这一
 *         崩刀机理失去拦截），并把冲突登记待裁：公式的量纲/口径有误（如应为
 *         fz_max·n/R），还是默认值应下调。
 *      ③ **切深比例校验的"名义切深"来源**：`Entry.h` 要求"进刀在材料中的瞬时
 *         切深 ≤ 名义切深的 50%"，而名义切深只能由调用方经 `opts->stepDown`
 *         给出（<= 0 表示未知、跳过校验）。本实现按此执行：未知即跳过（不
 *         代为猜测切深）。
 *      ④ **退刀段的镜像口径**（**含圆弧进刀的退刀**；负责人裁决 **D-92**：形状**不改**，
 *         作为本版本的**确定行为**，语义已**契约明文化**）：
 *         现象——冻结头只说"与进刀段同构"，未定义退刀的几何。本实现取**位移镜像**：
 *         退刀的位移向量 = 进刀的位移向量（A − P0），施于切削主体的末点 Pc 上
 *         （E = Pc + (A − P0)）——对插入进刀即纯轴向抬刀，对斜坡即"上抬 + 反向
 *         退出"；**对圆弧进刀，退刀是一条**直线**（不是镜像弧）** ⇒ 圆弧进刀的
 *         "进退对称"在 IR 里**不成立**（进是"直线 + 平面弧"两段，退是一条直线）。
 *         依据——冻结头 `Entry.h` 的"退刀沿用同一构造，按镜像方向执行"；《08 篇》§3.1；
 *         负责人裁决 D-92（缺口⑤：形状镜像**一般不可构造** ⇒ 本版不改形状）。
 *         处置——**不改几何**（保持单条直线的位移镜像，作为本版本的确定行为）；但把
 *         该语义**写进公共头 @note**（从"实现里的隐性行为"升为"契约里的明示行为"）。
 *         待裁——下一版候选："弧 + 直线**逆序回退**"（形状镜像），其**可构造性前提**
 *         是"主体末端刀轴姿态与进刀末端共面且同向"，前提不成立则**不构造**。
 *      ⑤ **收缩预算的"写出需求数"无处落地**：`XN_OVERFLOW` 必须写出需求数，但本入口无承载该数的出参。待裁同 `Smooth.cpp` 缺口 ⑤。
 *      ⑥ **刀轴夹角约束在本构造下恒为 0**：`Entry.h` 要求"进刀段内的刀轴夹角
 *         不得超过 `maxAxisTiltDeg`"，但本层构造的进刀段**整体沿用切削主体的
 *         刀轴**（单一姿态），段内夹角恒为 0 ⇒ 该约束在本构造下**不产生约束
 *         作用**。本实现仍显式计算并校验（值恒为 0），把"约束空转"登记待裁。
 *      ⑦ **圆弧进刀必须拆成"轴向下切直线 + 平面圆弧"两段**（D-56 写入端校验的
 *         连带处置；本轮已处置，残留缺口见末）：
 *         现象——《08 篇》§3.1 的圆弧进刀是"XY 圆弧 + Z 下降"的**复合**运动，
 *         而 IR 的 `XN_MOVE_ARC` 是**平面**圆弧（圆弧平面 ⟂ 刀轴 ⇒ 平面内的轴向
 *         下沉量恒 0）⇒ 单条 ARC Move **表达不了**下沉量；而 D-56 的写入端校验
 *         要求弧的**起点与终点都落在圆上** ⇒ 把主体首点（刀轴上）当作弧终点必然
 *         被拒（终点到圆心 = depth ≠ radius）⇒ 圆弧进刀整条路径不可用。
 *         依据——《08 篇》§3.1；负责人裁决 D-56（写入端**通用**拒绝畸形弧，作用域
 *         限定 `XN_MOVE_ARC`）；`src/Motion/Toolpath.cpp` 文件头缺口 ⑦ 的"待裁"条。
 *         处置——**修产出侧**（不放宽校验、不特判、不改公共头）：圆弧进刀改为
 *         **两段**——① 一条 `XN_MOVE_LEAD_IN` 直线段，沿刀轴把刀尖由接近点 A 下切
 *         到**圆上的弧起点 S**（下切量 = depth）；② 一条 `XN_MOVE_ARC` 平面圆弧，
 *         **终点 = 切削主体首点 p0**（p0 亦在圆上）⇒ 起点与终点**同时**落在圆上 ⇒
 *         通过 D-56 校验，且进刀段与主体**首尾相接**（无跳变）。圆心取
 *         `p0 + ρ·(n×h)`（n = 基准面正方向、h = 进刀水平方向）⇒ 弧在 p0 处的切向
 *         = h ⇒ **进刀与主体行进方向相切**（真正的"侧向进刀"）。
 *         残留缺口——① **长度口径不一致** ⇒ **已由负责人裁决 D-79 关闭**：预估改按
 *         **两段式实际路径长之和** `depth + ρ·ψ`（弧段用 D-55 的**真实扫角**口径），
 *         冻结头 `Entry.h` 的 @note 同步订正（**纯注释、零 ABI**）⇒ 预估即**事实**。
 *         ② 《08 篇》§3.1 的"XY 圆弧 + Z 下降"仍是**复合**语义，IR 无复合表达 ⇒
 *         资料与实现的差异在此如实登记（负责人裁定 **D-78**：这是**IR 表达能力缺口**
 *         （缺口 ①：缺螺距/起始方位角字段）逼出来的，**不是**实现问题；与螺旋缺口
 *         ① **合并**排入后续公共头变更）。
 *         ③ R1（《08 篇》§2.2）原文写"`LEAD_IN` 必须**紧邻**切削主体"：两段式进刀下
 *         `LEAD_IN` 与主体之间隔着一条 ARC（**中间没有 RAPID** ⇒ "不得跨 RAPID"成立，"紧邻"字面不成立）——此差异在此登记待裁。
 *         **长度口径为何螺旋与圆弧不同**（D-79 的定调）——螺旋是**单条连续路径**
 *         （圆弧 + Z 同步）⇒ 有**真实螺旋弧长** `N·sqrt((2πρ)²+p²)`；圆弧进刀因 IR
 *         无"平面弧 + 轴向下沉"的复合表达而**落成两段** ⇒ 长度是**两段之和** `depth + ρ·ψ`。
 *      ⑧ **深度口径双轨**（D-84 §3 / D-92 缺口⑥）——四段全文落在 `sDeriveDepth` 函数头注释。
 *      ⑨ **第三类浮点入参（结构体指针承载）**（D-94）——四段全文落在 `sEntryOptsFinite` 与两个刀具守卫的函数头注释。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、tool/tool、motion/toolpath、motion/entry
 *  导出:   XnEntry_Default / _Build / _LeadLength / _DeriveDepth
 *  不变量: 产出流满足《08 篇》§2.2 的 R1/R2/R3；进退刀段与切削主体邻接；
 *          `jointValid` 恒为 0；`tool`/`comp`/`rpm` 沿用切削主体；
 *          **产出流里 `XN_LINK_STATION` 的个数 == 输入流里的个数，且其相对顺序
 *          与输入一致**（工位序号因此不破；标记不后移到下一工位的几何里）
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev8  **W119 / D-149：工位标记（`XN_LINK_STATION`）贯通进刀层**：
 *                     修"进刀层吞掉工位标记"的三处——① `emit` 助手里 `blockFirst`
 *                     补打 CUT **无条件覆盖**首条的 `link` ⇒ 切块首条**不是**切削
 *                     Move 时，该条上的 STATION **被覆盖丢失**；② 补打的 CUT 落在
 *                     **接近快移**上，而该快移是首条的拷贝（**继承**了首条的
 *                     STATION）⇒ 一个工位**两个**标记（工位序号全体错位）；③
 *                     **合成的退刀段**（主体末条的拷贝）**继承** STATION ⇒ 同样
 *                     一个工位**两个**标记。**处置**——**工位标记优先**（STATION >
 *                     CUT > RETRACT > NONE）+ "标记骑在其 Move 的身份上"的放置规则
 *                     （见说明段）：标记**前移**到接近快移、原条清零、退刀段不带
 *                     标记、补打的 CUT **顺延**；**数量守恒 / 顺序守恒 / 不后移**三条
 *                     不变量落地；**输入无工位标记 ⇒ 产出逐字节不变**（既有判据与
 *                     错误码一字未动）
 *      2026-10-20  rev7  **清掉「读枚举判越界」UB（IR 载荷侧 + 刀具侧）**：本文件读
 *                     `XnMove` 的枚举字段（`kind` / `link`）与 `XnTool.geom` 一律改
 *                     **按位取值**（`sEnumRaw`）+ **按整数值**判；按值枚举形参
 *                     （`sIsHoldKind` / `sIsCutting`）改取 `const XnMoveKind&` ⇒ 调用点
 *                     不再触发 lvalue-to-rvalue 转换。**判据与错误码一字不动**。
 *      2026-10-20  rev6  W62：刀具侧（`XnTool`）浮点入参拒非有限 ⇒ `XN_BAD_PARAM`（D-94 第三类）
 *      2026-10-20  rev5  W56：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）
 *      2026-10-20  rev4  **D-92 缺口⑥**：新增 `XnEntry_DeriveDepth`（**只追加**，零 ABI
 *                     破坏）⇒ 进刀深度的派生收敛到**内部唯一真源** `sDeriveDepth`，
 *                     `Build` 的产出深度与该入口**同源**（逐位相等）；**缺口⑤**：退刀
 *                     语义**契约明文化**（几何**不改**，作为本版本的确定行为）
 *      2026-10-20  rev3  **D-79**：圆弧进刀的长度预估改按**两段式实际路径长之和**
 *                     （`depth + ρ·ψ`，弧段用 D-55 的**真实扫角**口径）⇒ 消除
 *                     斜边式旧口径的**系统性偏小**（低估路径长不安全）；冻结头
 *                     `Entry.h` 的 @note 同步订正（纯注释、零 ABI）。同时登记：
 *                     退刀段的**位移镜像**缺口与圆弧进刀"退刀非镜像弧"**合并**
 *                     （缺口 ④，下一波处置，本轮不做）
 *      2026-10-20  rev2  圆弧进刀改为**两段式**（下切直线 `LEAD_IN` + 平面圆弧
 *                     `ARC`）：圆弧段的起点与终点**同时**落在圆上 ⇒ 通过写入端
 *                     D-56 校验（此前圆弧进刀整条路径不可用）；直线进刀、螺旋
 *                     进刀与其它进刀种类**逐位不变**
 *      2026-10-19  rev1  初版（L7 运动合成实现组：进退刀四法构造与失败语义）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Motion/Entry.h"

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
constexpr double kPi        = 3.14159265358979323846;  ///< 圆周率
constexpr double kDegPerRad = 57.29577951308232087680;  ///< 弧度转度
constexpr double kTinyEps   = 1e-12;  ///< 方向退化判据
constexpr double kPlaneEps  = 1e-6;   ///< 平面判别（刀轴与机床轴的平行度）
constexpr double kHelixMin  = 1.2;    ///< 螺旋半径下限系数（ρ ≥ 1.2R）

// ── 向量工具 ──────────────────────────────────────────────────────────────
/// 三维向量长度
double sLen(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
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

// ── kind 判别 ────────────────────────────────────────────────────────────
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

// ── 刀具的有效角半径（与 L2 刀具库同口径）────────────────────────────────
double sToolRadius(const XnTool& tool)
{
    double r = tool.dia * 0.5;
    const int32_t g = sEnumRaw(tool.geom);              // **按位取值**（不读枚举值）
    if (g == XN_GEOM_BULL || g == XN_GEOM_BALL || g == XN_GEOM_SPHERE) {
        r = tool.cornerR;
    }
    return r + tool.wearR;
}

/// 该刀具是否带中心刃（可做插入进刀）
///
/// @note 盘铣刀（`XN_GEOM_DISC`）与圆环面成形刀（`XN_GEOM_TORUS`）的中心是空的
///       （或非切削刃），沿刀轴直插会"啃"工件边沿 ⇒ 插入进刀不适用。
bool sHasCenterEdge(const XnTool& tool)
{
    const int32_t g = sEnumRaw(tool.geom);              // **按位取值**（不读枚举值）
    return g != XN_GEOM_DISC && g != XN_GEOM_TORUS;
}

// ── 刀轴所在平面对应的机床基准面（螺旋/圆弧进刀要求可表达）──────────────
///
/// @return true = 刀轴平行于某机床基准轴（弧平面可由基准面表达）
bool sMachinePlaneForAxis(const XnAxis& z, XnArcPlane* plane)
{
    const double ax = fabs(z.x);
    const double ay = fabs(z.y);
    const double az = fabs(z.z);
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
    return false;
}

// ── 基准面正方向（右手定则）：G17/+Z、G18/+Y、G19/+X ─────────────────────
//
// ⚠ 与 `src/Motion/Toolpath.cpp` 的 `sArcBaseAxis` **同源同值**：IR 的 `arcSense`
//    表达的是 G02/G03，即相对**基准面正方向**的旋向（不是"平面内看起来的逆时针"）
//    ⇒ 圆弧的几何构造（圆心方位、弧起点方位、扫角方向）必须用同一个基准，否则
//    产出侧与统计侧会按相反的旋向解读同一条弧。
XnVec3 sArcBaseAxis(const XnArcPlane& plane)
{
    XnVec3 n = {0.0, 0.0, 0.0};
    switch (sEnumRaw(plane)) {                         // **按位取值**（不读枚举值）
    case XN_ARC_XZ:
        n.y = 1.0;                                 // G18 基准面法向 +Y
        break;
    case XN_ARC_YZ:
        n.x = 1.0;                                 // G19 基准面法向 +X
        break;
    case XN_ARC_XY:
    default:
        n.z = 1.0;                                 // G17 基准面法向 +Z
        break;
    }
    return n;
}

/// 与刀轴垂直的确定性单位向量（用于在无进刀方向时取默认方向）
///
/// @note 取"与刀轴最不平行的坐标轴"与刀轴的叉积 ⇒ 结果**只依赖刀轴**，故
///       同一输入必得同一输出（P6）。
bool sPerpDir(const XnAxis& z, XnVec3* out)
{
    XnVec3 helper = {0.0, 0.0, 1.0};
    const double ax = fabs(z.x);
    const double ay = fabs(z.y);
    const double az = fabs(z.z);
    if (ax <= ay && ax <= az) {
        helper.x = 1.0;
    } else if (ay <= az) {
        helper.y = 1.0;
    } else {
        helper.z = 1.0;
    }
    return sUnit(sCross(z, helper), out);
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

/// 进刀的水平方向（垂直于刀轴）
///
/// @param[in]  opts   进退刀选项
/// @param[in]  z      刀轴（单位向量）
/// @param[in]  travel 切削主体的行进方向（可为零向量 ⇒ 退回确定性垂线）
/// @param[out] h      接收水平方向（单位向量）
///
/// @return true = 取得方向
bool sEntryHorizDir(const XnEntryOpts* opts, const XnAxis& z, const XnVec3& travel,
                    XnVec3* h)
{
    if (opts->hasEntryDir != 0) {
        // 调用方给定的方向须投影到与刀轴垂直的平面内
        const double d = opts->entryDir.x * z.x + opts->entryDir.y * z.y +
                         opts->entryDir.z * z.z;
        const XnVec3 proj = {opts->entryDir.x - d * z.x,
                             opts->entryDir.y - d * z.y,
                             opts->entryDir.z - d * z.z};
        return sUnit(proj, h);
    }
    // 默认取切削主体的行进方向在水平面内的投影
    const double d = travel.x * z.x + travel.y * z.y + travel.z * z.z;
    const XnVec3 proj = {travel.x - d * z.x, travel.y - d * z.y, travel.z - d * z.z};
    if (sUnit(proj, h)) {
        return true;
    }
    return sPerpDir(z, h);
}

/// 螺旋/圆弧进刀的螺距（按整数圈数调整，避免尾圈碎弧）
///
/// @note 《08 篇》§3.1：螺距 p = stepDown / ceil(stepDown / dzPerTurn)——整数圈
///       数使末圈不下沉半圈（"不得产生 < 5° 的碎弧"）。
double sAdjustedPitch(double depth, double pitchTarget, int32_t* turns)
{
    int32_t n = static_cast<int32_t>(ceil(depth / pitchTarget));
    if (n < 1) {
        n = 1;
    }
    *turns = n;
    return depth / static_cast<double>(n);
}

/// 螺旋/圆弧进刀的路径长（与 `XnEntry_LeadLength` 的口径一致）
double sHelixLength(int32_t turns, double rho, double pitch)
{
    const double circ = 2.0 * kPi * rho;
    return static_cast<double>(turns) * sqrt(circ * circ + pitch * pitch);
}

/// 判定进退刀选项的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）
///
/// @note 入参本身是**结构体指针** ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名
///       枚举**必然漏掉**这一类（D-94 的审计方法论补一条）。
///
/// @note **契约缺口 ⑨（第三类浮点入参，D-94）——四段全文**：
///       **现象**——`XnEntryOpts` 的 10 个 `double` 字段与嵌套的 `entryDir`
///       向量**全部**无有限性校验：`length` 非有限时被 `(o->length > 0.0)`
///       判成"未指定"⇒**静默换用** `lengthFactor·R`；`helixPitch` / `arcRadius`
///       非有限时同样被判成"未指定"⇒ 静默换用 `stepDown` / 刀具半径；
///       `maxGrowFactor` 非有限时预算上限退化为 `NaN`（恒判超限）或 `+Inf`
///       （恒判不超限）⇒ **预算判据静默失效**；`maxAxisTiltDeg` 非有限时刀轴
///       夹角判据**恒为 false** ⇒ 五轴撞刀约束消失；`entryDir` 非有限 ⇒ 接近点
///       A 带 `NaN` 进 IR。
///       **依据**——《23 篇》**D-94**（按入口签名枚举 ⇒ 必然漏掉这一类）、
///       **D-88**（"探针优先于读码"的方法论；`NaN` 让比较判据恒为 false ⇒
///       判据静默失效）。
///       **处置**——逐字段 `isfinite` 校验，置于**任何落笔之前**（失败时出参
///       逐字节未改写；`fault` 按本层契约"总是写入"，故为 `XN_ENTRY_FAULT_NONE`）；
///       **不自动修正**：不夹值、不换缺省、不静默忽略。
///       **待裁**——全树同类入口由门禁 `tools/structfloat.py` 驱动清零（台账
///       `tools/structfloat-audit.txt`）；另：`XnEntry_LeadLength` 的**标量**
///       入参 `depth` 的非有限拒绝（D-88 登记项）在本批一并补上（见该入口）。
bool sEntryOptsFinite(const XnEntryOpts* o)
{
    return isfinite(o->length) && isfinite(o->lengthFactor) &&
           isfinite(o->rampAngleDeg) && isfinite(o->helixFactor) &&
           isfinite(o->helixPitch) && isfinite(o->stepDown) &&
           isfinite(o->arcAngleDeg) && isfinite(o->arcRadius) &&
           isfinite(o->maxAxisTiltDeg) && isfinite(o->maxGrowFactor) &&
           isfinite(o->entryDir.x) && isfinite(o->entryDir.y) &&
           isfinite(o->entryDir.z);
}

/// 刀具侧守卫（**半径域**）：`sToolRadius` **真的读**的三个 `double` 字段
///
/// @note `sToolRadius` 读 `dia`（直径）/ `cornerR`（刀刃圆角半径，仅 BULL /
///       BALL / SPHERE 几何取用）/ `wearR`（磨损半径）⇒ 这三个是本层从刀具
///       取用的**全部**浮点量。`XnTool` 的其余 11 个 `double`（刃长 / 刃数 /
///       刀柄 / 刃尖到刀柄 / 前角 / 螺旋角 / 切削限值 / 动平衡）本层**不读**
///       ⇒ 不拒（不误拒；台账记 `NA`）。
/// @note **口径**：`cornerR` 虽只在三种几何下取用，但与 `dia` / `wearR` 同属
///       "半径"一组 ⇒ 与 `src/Motion/Corner.cpp` 的 `sToolFinite` **同口径**
///       （统一守卫，不按几何分支分裂）。
/// @note **危害**（非有限 ⇒ 半径非有限 ⇒ 比较判据恒 false ⇒ 判据静默失效）：
///       ① `arcR < radius` 在 `radius` 为 `NaN` 时恒为 false ⇒ **圆弧进刀的
///          弧半径约束被静默架空**（弧半径可以小于刀具半径而不报 `FAULT_RADIUS`
///          ⇒ 外圈先切硬料）；② `radius > 0.0` 为 false ⇒ **斜坡角上限判据被
///          跳过**（犁削崩刀的拦截消失）；③ `lengthFactor·R` 为 `NaN` ⇒ 进刀
///          深度派生失败。
bool sToolRadiusFinite(const XnTool* t)
{
    return isfinite(t->dia) && isfinite(t->cornerR) && isfinite(t->wearR);
}

/// 刀具侧守卫（**斜坡域**）：斜坡角上限判据读的 `maxFz`（单齿最大进给）
///
/// @note `maxFz` 只在 `XN_ENTRY_RAMP` 分支被读（上限公式 `2·arctan(fz_max/2R)`
///       ⇒ 刀刃被"犁"而非"切"）⇒ 非有限时 `maxFz > 0.0` 恒 false ⇒ **上限
///       判据被静默跳过** ⇒ 入口级守卫显式失败（不夹值、不换缺省）。
bool sToolRampFinite(const XnTool* t)
{
    return isfinite(t->maxFz);
}

/// 公共入参校验
XnStatus sValidateCommon(const XnEntryOpts* opts, const XnTool* tool,
                         const XnToolpath* in, XnToolpath* out)
{
    if (opts == nullptr || tool == nullptr || in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryOpts))) {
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

/// 产出膨胀预算校验（超预算 ⇒ XN_OVERFLOW；见文件头缺口 ⑤）
bool sWithinBudget(const XnEntryOpts* opts, int32_t inCount, int32_t outCount)
{
    if (opts->maxGrowFactor <= 0.0) {
        return true;                                // <= 0 表示不限
    }
    const double limit = static_cast<double>(inCount) * opts->maxGrowFactor;
    return static_cast<double>(outCount) <= limit;
}

/// 进刀构造的派生量（`opts` + 刀具半径的**纯函数**）
struct XnEntryDerived {
    double len;    ///< 过渡长度（mm）：`opts->length`（> 0 时）或 `lengthFactor`·R
    double depth;  ///< 进刀的**轴向深度**（mm）：按进刀方式折算（见 `sDeriveDepth`）
    double sinA;   ///< 斜坡倾角正弦（仅 `XN_ENTRY_RAMP`；其余为 0）
    double cosA;   ///< 斜坡倾角余弦（仅 `XN_ENTRY_RAMP`；其余为 0）
};

/// 派生进刀的过渡长度与轴向深度（**实现内唯一真源**）
///
/// @param[in]  o      进退刀选项
/// @param[in]  radius 刀具有效半径（`sToolRadius`）
/// @param[out] d      接收派生量
///
/// @return true = 过渡长度可派生（`len` > 0）
///
/// @note **口径**：过渡长度 `len` = `opts->length`（> 0 时）或 `lengthFactor`·R；
///       **轴向深度** `depth` 再**按进刀方式**折算——`XN_ENTRY_RAMP` 的
///       `opts->length` 是**斜坡路径长**（非轴向量）⇒ 轴向深度 = 路径长·sin α；
///       `XN_ENTRY_PLUNGE` / `XN_ENTRY_HELIX` / `XN_ENTRY_ARC` 的 `opts->length`
///       **就是**轴向深度。（`XN_ENTRY_NONE` 不构造进退刀 ⇒ 深度为 0。）
/// @note 本函数**不做可行性判定**（斜坡角上限、螺旋半径下限、平面可表达性等）
///       ——那些是 `sPlanEntry` 的职责，且**不影响深度的派生**。
/// @note **契约缺口⑧**（台账 D-84 §3 / D-92 的"缺口⑥"：**深度口径双轨**）——
///       **四段齐全**：
///       现象——`XnEntry_LeadLength` 的 `depth` 是**入参**，而产出侧 `XnEntry_Build`
///       的深度自 `opts->length` 或 `lengthFactor`·R 派生 ⇒ **两者不是同一个量**
///       ⇒ 调用方若传入与产出侧不一致的 depth，**预估与实际仍会错向**（该预估值
///       进入工时估算与碰撞路径长度 ⇒ 真实后果是过切/欠切）。
///       依据——《23 篇》**D-84 §3**（缺口⑥ 的登记）、**D-92**（缺口⑥ 的裁决）；
///       冻结头 `Entry.h` 的 `XnEntry_LeadLength` 与 `XnEntry_Build`。
///       处置——**已关闭**（D-92 ①/②/③）：本函数是**唯一真源**，产出侧
///       `sPlanEntry` 与公开入口 `XnEntry_DeriveDepth` **都**调用它 ⇒ 二者**同源**、
///       **逐位相等**；冻结头已注明**调用方义务**（`LeadLength` 的 `depth` 入参
///       必须取自 `XnEntry_DeriveDepth` 的返回值）。
///       待裁——D-84 ②（取消 `depth` 入参、改为由 `opts` 内部派生）是**破坏性公共头
///       变更**（ABI 破坏须版本递增）⇒ 与"只追加不重排"（D-38）冲突 ⇒ **保留为
///       下一版候选**。
bool sDeriveDepth(const XnEntryOpts* o, double radius, XnEntryDerived* d)
{
    d->len   = (o->length > 0.0) ? o->length : o->lengthFactor * radius;
    d->depth = 0.0;
    d->sinA  = 0.0;
    d->cosA  = 0.0;
    switch (sEnumRaw(o->kind)) {                     // **按位取值**（不读枚举值）
    case XN_ENTRY_RAMP: {
        const double alpha = o->rampAngleDeg;
        d->sinA  = sin(alpha / kDegPerRad);
        d->cosA  = cos(alpha / kDegPerRad);
        d->depth = d->len * d->sinA;               // 路径长 ⇒ 轴向深度
        break;
    }
    case XN_ENTRY_PLUNGE:
    case XN_ENTRY_HELIX:
    case XN_ENTRY_ARC:
        d->depth = d->len;                         // `length` 即轴向深度
        break;
    case XN_ENTRY_NONE:
    default:
        break;                                     // 不构造进退刀 ⇒ 无深度
    }
    return d->len > 0.0;
}

}  // namespace

// ── 填入进退刀选项的默认值 ───────────────────────────────────────────────
extern "C" XnStatus XnEntry_Default(XnEntryOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    XnEntryOpts o = {};
    o.structSize     = static_cast<int32_t>(sizeof(XnEntryOpts));
    o.kind           = XN_ENTRY_RAMP;              // 默认斜坡
    o.allowFallback  = 0;                          // 默认不允许降级
    o.hasEntryDir    = 0;                          // 默认不给进刀方向
    o.length         = 0.0;                        // <= 0 表示按 lengthFactor·R 取
    o.lengthFactor   = 2.0;                        // 自动长度系数 2.0
    o.rampAngleDeg   = 5.0;                        // 斜坡倾角 5°
    o.helixFactor    = 1.5;                        // 螺旋半径系数 1.5
    o.helixPitch     = 0.0;                        // <= 0 表示按 stepDown 自动取
    o.stepDown       = 0.0;                        // <= 0 表示未知（跳过切深校验）
    o.arcAngleDeg    = 90.0;                       // 圆弧弧角 90°
    o.arcRadius      = 0.0;                        // <= 0 表示按刀具半径取
    o.maxAxisTiltDeg = 30.0;                       // 刀轴夹角上限 30°
    o.maxGrowFactor  = 1.5;                        // 膨胀预算 1.5×
    o.entryDir       = XnVec3{0.0, 0.0, 0.0};
    *opts = o;
    return XN_OK;
}

// ── 计算进退刀段的路径长度 ───────────────────────────────────────────────
extern "C" XnStatus XnEntry_LeadLength(const XnEntryOpts* opts, const XnTool* tool,
                                       double depth, double* length, XnEntryFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_ENTRY_FAULT_NONE;              // 本入口总是写入 fault
    }
    if (opts == nullptr || tool == nullptr || length == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryOpts))) {
        return XN_BAD_PARAM;
    }
    if (!(depth > 0.0)) {
        return XN_BAD_PARAM;                        // 深度必须 > 0
    }
    /* **D-88 登记项（本批补落地）**：`depth` 是**标量**浮点入参，`!(depth > 0.0)`
       拦得住 `NaN` 却拦不住 `+Inf` ⇒ `*length` 会被写成 `Inf`（该数进入工时估算
       与碰撞路径长度）⇒ 非有限一律拒绝。 */
    if (!isfinite(depth)) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）**：`opts` 的浮点字段非有限 ⇒ 显式报错（不夹值、
       不换缺省、不静默忽略）。校验置于**任何落笔之前** ⇒ 失败时 `*length`
       逐字节未改写。 */
    if (!sEntryOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本入口读**刀具半径域**的三个字段
       （`dia` / `cornerR` / `wearR`）与**斜坡域**的 `maxFz` ⇒ 非有限一律
       显式报错（不夹值、不换缺省、不静默忽略）。校验置于**任何落笔之前**
       ⇒ 失败时 `*length` 逐字节未改写。 */
    if (!sToolRadiusFinite(tool) || !sToolRampFinite(tool)) {
        return XN_BAD_PARAM;
    }
    const double radius = sToolRadius(*tool);
    double result = 0.0;
    XnEntryFault local = XN_ENTRY_FAULT_NONE;
    switch (sEnumRaw(opts->kind)) {                  // **按位取值**（不读枚举值）
    case XN_ENTRY_NONE:
        result = 0.0;                              // 不构造进退刀
        break;
    case XN_ENTRY_PLUNGE:
        if (!sHasCenterEdge(*tool)) {
            local = XN_ENTRY_FAULT_TOOL;           // 无中心刃刀具不可插入进刀
        } else {
            result = depth;
        }
        break;
    case XN_ENTRY_RAMP: {
        const double alpha = opts->rampAngleDeg;
        if (!(alpha > 0.0) || !(alpha < 90.0)) {
            local = XN_ENTRY_FAULT_ANGLE;
            break;
        }
        // 倾角上限 2·arctan(fz_max / 2R)（刀刃被"犁"而非"切"）；见文件头缺口 ②
        if (tool->maxFz > 0.0 && radius > 0.0) {
            const double alphaMax =
                2.0 * atan(tool->maxFz / (2.0 * radius)) * kDegPerRad;
            if (alpha > alphaMax) {
                local = XN_ENTRY_FAULT_ANGLE;
                break;
            }
        }
        const double sinA = sin(alpha / kDegPerRad);
        if (!(sinA > kTinyEps)) {
            local = XN_ENTRY_FAULT_ANGLE;
            break;
        }
        result = depth / sinA;
        break;
    }
    case XN_ENTRY_HELIX: {
        const double rho = opts->helixFactor * radius;
        if (!(rho > 0.0) || rho < kHelixMin * radius) {
            local = XN_ENTRY_FAULT_RADIUS;          // 外圈先切硬料
            break;
        }
        const double pitchTarget = (opts->helixPitch > 0.0) ? opts->helixPitch
                                                            : opts->stepDown;
        if (!(pitchTarget > 0.0)) {
            local = XN_ENTRY_FAULT_LENGTH;          // 螺距不可确定
            break;
        }
        int32_t turns = 0;
        const double pitch = sAdjustedPitch(depth, pitchTarget, &turns);
        result = sHelixLength(turns, rho, pitch);
        break;
    }
    case XN_ENTRY_ARC: {
        const double arcR = (opts->arcRadius > 0.0) ? opts->arcRadius : radius;
        if (!(arcR > 0.0) || arcR < radius) {
            local = XN_ENTRY_FAULT_RADIUS;          // 弧半径不得小于刀具半径
            break;
        }
        if (!(opts->arcAngleDeg > 0.0) || !(opts->arcAngleDeg <= 360.0)) {
            local = XN_ENTRY_FAULT_ANGLE;
            break;
        }
        // 圆弧进刀是**两段式**（见文件头缺口 ⑦）：① 沿刀轴的下切直线段（长度 =
        // `depth`）＋ ② 平面圆弧段（长度 = 半径 × **真实扫角**；D-55 口径 ⇒ 扫角
        // 就是 ψ，**不是**端点的带符号小角差）⇒ 预估 = **两段之和**，即实际产出的
        // 两条 Move 的长度之和（"预估即事实"：两段的长度只由选项决定，与点位/方向
        // 无关——下切段沿刀轴长 `depth`，平面弧段的扫角由 ψ 唯一确定）。
        // ⚠ **不再用斜边式** `sqrt((ρ·ψ)² + depth²)`：那是"单条复合路径"（XY 圆弧
        // + Z 下降）的旧设想，与实际产出的两条 Move 不符 ⇒ **系统性偏小**（低估
        // 路径长是**不安全**的方向：该数进入工时估算与碰撞路径长度）⇒ 已由负责人
        // 裁决 **D-79** 订正（冻结头 `Entry.h` 的 @note 同步订正，纯注释、零 ABI）。
        const double arcLen = arcR * ((opts->arcAngleDeg / 360.0) * 2.0 * kPi);
        result = depth + arcLen;
        break;
    }
    default:
        local = XN_ENTRY_FAULT_PLANE;               // 未登记的进刀方式
        break;
    }
    if (local != XN_ENTRY_FAULT_NONE) {
        if (fault != nullptr) {
            *fault = local;
        }
        return XN_MOTION_LEAD_INFEASIBLE;           // 失败路径不写出参
    }
    *length = result;
    return XN_OK;
}

// ── 派生进刀的轴向深度（与产出侧**同源**；缺口⑧ / 负责人裁决 D-92）──────────
//
// 产出侧 `sPlanEntry` 与本入口**都**调用 `sDeriveDepth`（唯一真源）⇒ 二者逐位相等。
// 失败路径**不改写调用方出参**（`outDepth` 保持原值）。
extern "C" XnStatus XnEntry_DeriveDepth(const XnEntryOpts* opts, const XnTool* tool,
                                         double* outDepth)
{
    if (opts == nullptr || tool == nullptr || outDepth == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnEntryOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    /* **第三类浮点入参（D-94）**：校验置于**任何落笔之前** ⇒ 失败时
       `*outDepth` 逐字节未改写。 */
    if (!sEntryOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本入口**只**读刀具的**有效半径**
       （`sToolRadius` 的 `dia` / `cornerR` / `wearR`）⇒ 守卫范围仅此三项
       （`maxFz` 属斜坡域，本入口**不读** ⇒ 不拒，不误拒）。校验置于**任何
       落笔之前** ⇒ 失败时 `*outDepth` 逐字节未改写。 */
    if (!sToolRadiusFinite(tool)) {
        return XN_BAD_PARAM;
    }
    const double radius = sToolRadius(*tool);
    XnEntryDerived dv;
    const bool ok = sDeriveDepth(opts, radius, &dv);
    if (sEnumRaw(opts->kind) == XN_ENTRY_NONE) {     // **按位取值**（不读枚举值）
        *outDepth = 0.0;                            // 不构造进退刀 ⇒ 无深度
        return XN_OK;
    }
    if (!ok || !(dv.depth > 0.0)) {
        return XN_MOTION_LEAD_INFEASIBLE;           // 失败路径不改写调用方出参
    }
    *outDepth = dv.depth;
    return XN_OK;
}

/// 进刀构造的中间结果（接近点 A + 进刀 Move + 失败分类）
struct XnEntryPlan {    XnVec3     approach;  ///< 接近点 A（进刀段的起点）
    XnMove     move;      ///< 进刀 Move（LEAD_IN / HELIX / ARC）
    XnMove     lead;      ///< 进刀的**直线段**（仅圆弧进刀用；其余种类为零填充）
    int32_t    hasLead;   ///< 非 0 = 需在 `move` 之前额外产出 `lead`（见文件头缺口 ⑦）
    XnEntryFault fault;    ///< 失败分类（XN_ENTRY_FAULT_NONE = 构造成功）
};

/// 两个向量的夹角（度）：atan2(|a×b|, a·b)，**不用 acos**
double sAngleDeg(const XnVec3& a, const XnVec3& b)
{
    const XnVec3 c = sCross(a, b);
    return atan2(sLen(c), a.x * b.x + a.y * b.y + a.z * b.z) * kDegPerRad;
}

/// 构造进刀段（几何 + 约束校验）
///
/// @param[out] plan 接收接近点、进刀 Move 与失败分类
///
/// @return true = 构造成功
///
/// @note 失败时 `plan->fault` 给出分类；调用方据此决定失败还是降级。
bool sPlanEntry(const XnEntryOpts* o, const XnTool* tool, double radius,
                const XnMove& body0, const XnVec3& travel, XnEntryPlan* plan)
{
    plan->fault  = XN_ENTRY_FAULT_NONE;
    plan->move   = body0;
    plan->lead   = body0;
    plan->hasLead = 0;
    plan->approach = body0.pt;
    const XnAxis& z = body0.axis;
    const XnVec3& p0 = body0.pt;
    // 深度与过渡长度**唯一真源**（缺口⑧ / D-92）：与 `XnEntry_DeriveDepth` 同源
    XnEntryDerived dv;
    if (!sDeriveDepth(o, radius, &dv)) {
        plan->fault = XN_ENTRY_FAULT_LENGTH;
        return false;
    }
    // 进刀的水平方向（垂直于刀轴）
    XnVec3 h = {0.0, 0.0, 0.0};
    if (!sEntryHorizDir(o, z, travel, &h)) {
        plan->fault = XN_ENTRY_FAULT_ANGLE;
        return false;
    }
    // 进刀 Move 的公共字段：沿用切削主体（刀号/补偿/转速/进给）
    XnMove mv = body0;
    mv.jointValid = 0;
    mv.a = 0.0;
    mv.b = 0.0;
    mv.c = 0.0;
    mv.link = XN_LINK_NONE;
    mv.arcPlane = XN_ARC_NONE;
    mv.arcSense = XN_ARC_CCW;
    mv.arcFull = 0;
    mv.center = XnVec3{0.0, 0.0, 0.0};
    mv.radius = 0.0;

    switch (sEnumRaw(o->kind)) {                     // **按位取值**（不读枚举值）
    case XN_ENTRY_PLUNGE: {
        if (!sHasCenterEdge(*tool)) {
            plan->fault = XN_ENTRY_FAULT_TOOL;       // 无中心刃刀具不可插入进刀
            return false;
        }
        const double depth = dv.depth;
        if (o->stepDown > 0.0 && depth > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;      // 瞬时切深 > 名义切深的 50%
            return false;
        }
        plan->approach = XnVec3{p0.x + depth * z.x, p0.y + depth * z.y,
                                 p0.z + depth * z.z};
        mv.kind = XN_MOVE_LEAD_IN;
        mv.pt = p0;
        break;
    }
    case XN_ENTRY_RAMP: {
        const double alpha = o->rampAngleDeg;
        if (!(alpha > 0.0) || !(alpha < 90.0)) {
            plan->fault = XN_ENTRY_FAULT_ANGLE;
            return false;
        }
        if (tool->maxFz > 0.0 && radius > 0.0) {
            // 倾角上限 2·arctan(fz_max / 2R)；见文件头缺口 ②
            const double alphaMax = 2.0 * atan(tool->maxFz / (2.0 * radius)) * kDegPerRad;
            if (alpha > alphaMax) {
                plan->fault = XN_ENTRY_FAULT_ANGLE;
                return false;
            }
        }
        // 深度与 sin/cos 来自**唯一真源**（`sDeriveDepth`）⇒ 与 `XnEntry_DeriveDepth`
        // 逐位同源（缺口⑧ / D-92）
        const double depth = dv.depth;
        if (o->stepDown > 0.0 && depth > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;
            return false;
        }
        plan->approach = XnVec3{p0.x + depth * z.x - dv.len * dv.cosA * h.x,
                                 p0.y + depth * z.y - dv.len * dv.cosA * h.y,
                                 p0.z + depth * z.z - dv.len * dv.cosA * h.z};
        mv.kind = XN_MOVE_LEAD_IN;
        mv.pt = p0;
        break;
    }
    case XN_ENTRY_HELIX: {
        const double rho = o->helixFactor * radius;
        if (!(rho > 0.0) || rho < kHelixMin * radius) {
            plan->fault = XN_ENTRY_FAULT_RADIUS;      // 外圈先切硬料
            return false;
        }
        const double pitchTarget = (o->helixPitch > 0.0) ? o->helixPitch : o->stepDown;
        if (!(pitchTarget > 0.0)) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;      // 螺距不可确定
            return false;
        }
        XnArcPlane plane = XN_ARC_NONE;
        if (!sMachinePlaneForAxis(z, &plane)) {
            plan->fault = XN_ENTRY_FAULT_PLANE;       // 弧平面不可由基准面表达
            return false;
        }
        const double depth = dv.depth;
        int32_t turns = 0;
        const double pitch = sAdjustedPitch(depth, pitchTarget, &turns);
        if (o->stepDown > 0.0 && pitch > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;      // 每圈下沉量即瞬时切深
            return false;
        }
        // 螺旋圆心在刀轴上（起始高度）；见文件头缺口 ①（终点几何不自洽）
        const XnVec3 c = {p0.x + depth * z.x, p0.y + depth * z.y, p0.z + depth * z.z};
        plan->approach = XnVec3{c.x + rho * h.x, c.y + rho * h.y, c.z + rho * h.z};
        mv.kind = XN_MOVE_HELIX;
        mv.pt = p0;
        mv.center = c;
        mv.radius = rho;
        mv.arcPlane = plane;
        mv.arcSense = XN_ARC_CCW;
        mv.arcFull = 1;                              // 整圈推进（螺距按整数圈调整）
        break;
    }
    case XN_ENTRY_ARC: {
        const double arcR = (o->arcRadius > 0.0) ? o->arcRadius : radius;
        if (!(arcR > 0.0) || arcR < radius) {
            plan->fault = XN_ENTRY_FAULT_RADIUS;      // 弧半径不得小于刀具半径
            return false;
        }
        if (!(o->arcAngleDeg > 0.0) || !(o->arcAngleDeg <= 360.0)) {
            plan->fault = XN_ENTRY_FAULT_ANGLE;
            return false;
        }
        XnArcPlane plane = XN_ARC_NONE;
        if (!sMachinePlaneForAxis(z, &plane)) {
            plan->fault = XN_ENTRY_FAULT_PLANE;
            return false;
        }
        const double depth = dv.depth;
        if (o->stepDown > 0.0 && depth > 0.5 * o->stepDown) {
            plan->fault = XN_ENTRY_FAULT_LENGTH;
            return false;
        }
        // ── 圆弧进刀 = **两段**：① 沿刀轴的下切直线（LEAD_IN）+ ② 平面圆弧（ARC）──
        //
        // 为什么必须拆：《08 篇》§3.1 的圆弧进刀是"XY 圆弧 + Z 下降"的**复合**
        // 运动，而 IR 的 `XN_MOVE_ARC` 是**平面**圆弧（圆弧平面 ⟂ 刀轴 ⇒ 平面内
        // 的轴向下沉量恒 0）⇒ 单条 ARC Move **表达不了**下沉量。且写入端 D-56 要求
        // 弧的**起点与终点都落在圆上** ⇒ 把主体首点（刀轴上）当作弧终点必然被拒
        // （终点到圆心 = depth ≠ radius）⇒ 圆弧进刀整条路径不可用。
        // ⇒ **修产出侧**（不放宽校验、不特判、不改公共头）：下沉量放进直线段，
        //    弧段只留**平面**圆弧。
        //
        // 几何（记 h = 进刀水平方向（⟂ 刀轴）、n = 基准面正方向、ρ = 弧半径、
        //       ψ = 弧角、p0 = 切削主体首点）：
        //   圆心     c = p0 + ρ·(n×h)         ⇒ p0 落在圆上（|p0 − c| = ρ）
        //   弧起点   S = c + ρ·Rot(−(n×h), −ψ) ⇒ S 亦落在圆上（|S − c| = ρ）
        //   切向     p0 处 = n×(p0 − c)/ρ = h  ⇒ **进刀与主体行进方向相切**
        //   接近点   A = S + depth·z           ⇒ 下切直线段 A→S 沿刀轴、长度 = depth
        //   圆弧段   S→p0（逆时针，扫角 = ψ） ⇒ 终点 = 主体首点 ⇒ 首尾相接无跳变
        const XnVec3 n = sArcBaseAxis(plane);        // 基准面正方向（G17/+Z…）
        const XnVec3 w = sCross(n, h);                // 平面内：h 逆时针转 90°
        const XnVec3 c = {p0.x + arcR * w.x, p0.y + arcR * w.y, p0.z + arcR * w.z};
        const double psi = o->arcAngleDeg / kDegPerRad;
        const double cosPsi = cos(psi);
        const double sinPsi = sin(psi);
        // 弧起点方向：Rot(u, −ψ)，其中 u = (p0 − c)/ρ = −w，且 n×u = +h
        const XnVec3 sdir = {-w.x * cosPsi - h.x * sinPsi,
                             -w.y * cosPsi - h.y * sinPsi,
                             -w.z * cosPsi - h.z * sinPsi};
        const XnVec3 arcStart = {c.x + arcR * sdir.x, c.y + arcR * sdir.y,
                                 c.z + arcR * sdir.z};
        // 接近点 A（沿刀轴上方 depth 处）⇒ 下切直线段 A → 弧起点
        plan->approach = XnVec3{arcStart.x + depth * z.x, arcStart.y + depth * z.y,
                                arcStart.z + depth * z.z};
        // 进刀直线段：`LEAD_IN`（A → 弧起点）；无圆弧的 kind 写零值圆弧字段
        plan->lead = mv;
        plan->lead.kind = XN_MOVE_LEAD_IN;
        plan->lead.pt = arcStart;
        plan->lead.arcPlane = XN_ARC_NONE;
        plan->lead.arcSense = XN_ARC_CCW;
        plan->lead.arcFull = 0;
        plan->lead.center = XnVec3{0.0, 0.0, 0.0};
        plan->lead.radius = 0.0;
        plan->hasLead = 1;
        // 圆弧段：`ARC`（弧起点 → 主体首点 p0）；圆心与半径使起点与终点**同在圆上**
        mv.kind = XN_MOVE_ARC;
        mv.pt = p0;
        mv.center = c;
        mv.radius = arcR;
        mv.arcPlane = plane;
        mv.arcSense = XN_ARC_CCW;
        mv.arcFull = (o->arcAngleDeg >= 360.0) ? 1 : 0;   // 整圆（起终点重合）
        break;
    }
    default:
        plan->fault = XN_ENTRY_FAULT_PLANE;           // 未登记的进刀方式
        return false;
    }
    // 刀轴夹角约束（本构造下进刀段整体沿用主体刀轴 ⇒ 恒为 0；见文件头缺口 ⑥）
    const double tilt = sAngleDeg(z, body0.axis);
    if (o->maxAxisTiltDeg > 0.0 && tilt > o->maxAxisTiltDeg) {
        plan->fault = XN_ENTRY_FAULT_ANGLE;
        return false;
    }
    plan->move = mv;
    return true;
}

// ── 构造进刀段与退刀段并写出新流 ─────────────────────────────────────────
extern "C" XnStatus XnEntry_Build(const XnEntryOpts* opts, const XnTool* tool,
                                  const XnToolpath* in, XnToolpath* out,
                                  XnEntryFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_ENTRY_FAULT_NONE;                // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, tool, in, out);
    if (st != XN_OK) {
        return st;
    }
    /* **第三类浮点入参（D-94）**：校验置于**任何落笔之前**（本入口会往输出流里
       推 Move）⇒ 失败时输出流仍为空流、调用方原值未改写。 */
    if (!sEntryOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本入口读**刀具半径域**的三个字段
       （`dia` / `cornerR` / `wearR`）与**斜坡域**的 `maxFz` ⇒ 非有限一律
       显式报错。校验置于**任何落笔之前**（本入口会往输出流里推 Move）⇒
       失败时输出流仍为空流、调用方原值未改写。 */
    if (!sToolRadiusFinite(tool) || !sToolRampFinite(tool)) {
        return XN_BAD_PARAM;
    }
    const XnEntryOpts* o = opts;
    const int32_t n = XnToolpath_Count(in);
    const double radius = sToolRadius(*tool);

    // ── 不构造进退刀：逐位复制输入流 ─────────────────────────────────────
    if (sEnumRaw(o->kind) == XN_ENTRY_NONE) {         // **按位取值**（不读枚举值）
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

    int32_t outCount = 0;
    bool blockFirst = true;                         // 本块首条 Move 待打 CUT 标记
    int32_t state = 0;                              // 0=块首待进刀 1=主体中 2=主体毕
    XnVec3 bodyStart = {0.0, 0.0, 0.0};             // 主体首点（进刀终点）
    XnVec3 bodyEnd = {0.0, 0.0, 0.0};               // 主体末点（退刀起点）
    XnVec3 approach = {0.0, 0.0, 0.0};              // 接近点 A
    XnMove bodyLast = {};                           // 主体末条 Move（退刀沿用其字段）
    XnEntryFault degraded = XN_ENTRY_FAULT_NONE;    // 首个降级事实

    // 产出一条 Move（首条按需打上 XN_LINK_CUT；并校验膨胀预算）
    // **工位标记优先**（W119 / D-149）：带 `XN_LINK_STATION` 的 Move **不被补打的
    // CUT 覆盖**（CUT 让位 ⇒ **顺延**到下一条不带工位标记的 Move）⇒ 工位标记的
    // **个数与顺序**不破（工位序号 = 标记的出现序号 ⇒ 一旦个数变化即全体错位）。
    auto emit = [&](XnMove& m) -> XnStatus {
        if (blockFirst) {
            if (sEnumRaw(m.link) != XN_LINK_STATION) {        // **按位取值**（不读枚举值）
                m.link = XN_LINK_CUT;                   // 切块首条 Move 打 CUT（R3）
                blockFirst = false;
            }
        }
        const XnStatus pushSt = XnToolpath_Push(out, &m);
        if (pushSt != XN_OK) {
            return pushSt;
        }
        outCount += 1;
        if (!sWithinBudget(o, n, outCount)) {
            return XN_OVERFLOW;                     // 预算超限（见文件头缺口 ⑤）
        }
        return XN_OK;
    };

    // 收束当前切块：主体仍在进行 ⇒ 补退刀段
    auto closeBody = [&]() -> XnStatus {
        if (state != 1) {
            return XN_OK;
        }
        XnMove out2 = bodyLast;
        out2.kind = XN_MOVE_LEAD_OUT;
        // 退刀位移 = 进刀位移（镜像口径，见文件头缺口 ④）
        out2.pt = XnVec3{bodyEnd.x + (approach.x - bodyStart.x),
                         bodyEnd.y + (approach.y - bodyStart.y),
                         bodyEnd.z + (approach.z - bodyStart.z)};
        out2.jointValid = 0;
        out2.a = 0.0;
        out2.b = 0.0;
        out2.c = 0.0;
        out2.arcPlane = XN_ARC_NONE;
        out2.arcSense = XN_ARC_CCW;
        out2.arcFull = 0;
        out2.center = XnVec3{0.0, 0.0, 0.0};
        out2.radius = 0.0;
        // **退刀段是合成拷贝** ⇒ **不得携带工位标记**（标记已在原条上产出过 ⇒ 再带
        // 一个 ⇒ 一个工位**两个**标记 ⇒ 工位序号全体错位）
        if (sEnumRaw(out2.link) == XN_LINK_STATION) {         // **按位取值**
            out2.link = XN_LINK_NONE;
        }
        state = 2;
        return emit(out2);
    };

    for (int32_t i = 0; i < n; ++i) {
        XnMove mv = {};
        if (!sGet(in, i, &mv)) {
            return XN_BAD_PARAM;
        }
        const bool cutting = sIsCutting(mv.kind);
        if (sEnumRaw(mv.link) == XN_LINK_CUT) {        // **按位取值**（不读枚举值）
            // 切块边界：收束上一块，进入新块
            st = closeBody();
            if (st != XN_OK) {
                return st;
            }
            state = 0;
            blockFirst = true;
        } else if (state == 1 && !cutting) {
            // 切削主体结束（遇到快移/停留）⇒ 补退刀段
            st = closeBody();
            if (st != XN_OK) {
                return st;
            }
        }
        if (state == 0 && cutting) {
            // ── 切削主体开始 ⇒ 插入进刀段（接近快移 + 进刀 Move）─────────
            XnMove nxt = {};
            XnVec3 travel = {0.0, 0.0, 0.0};
            if (i + 1 < n && sGet(in, i + 1, &nxt) && sIsCutting(nxt.kind)) {
                travel = XnVec3{nxt.pt.x - mv.pt.x, nxt.pt.y - mv.pt.y,
                                nxt.pt.z - mv.pt.z};
            }
            XnEntryPlan plan;
            if (!sPlanEntry(o, tool, radius, mv, travel, &plan)) {
                if (o->allowFallback == 0) {
                    if (fault != nullptr) {
                        *fault = plan.fault;
                    }
                    return XN_MOTION_LEAD_INFEASIBLE; // 失败路径不写出参
                }
                // 降级为直线插入（降级事实进诊断，不静默）
                if (degraded == XN_ENTRY_FAULT_NONE) {
                    degraded = plan.fault;
                }
                XnEntryOpts fbOpts = *o;
                fbOpts.kind = XN_ENTRY_PLUNGE;
                if (!sPlanEntry(&fbOpts, tool, radius, mv, travel, &plan)) {
                    // 降级亦不可行 ⇒ 本块不加进退刀（原样保留）
                    state = 1;                      // 仍视为主体（不重复插退刀）
                    bodyStart = mv.pt;
                    bodyEnd = mv.pt;
                    bodyLast = mv;
                    st = emit(mv);
                    if (st != XN_OK) {
                        return st;
                    }
                    continue;
                }
            }
            // 接近快移（连刀层负责把它改写为安全三段式）
            XnMove rap = mv;
            rap.kind = XN_MOVE_RAPID;
            rap.pt = plan.approach;
            rap.feed = 0.0;                         // 快移不参与进给
            rap.jointValid = 0;
            rap.a = 0.0;
            rap.b = 0.0;
            rap.c = 0.0;
            rap.arcPlane = XN_ARC_NONE;
            rap.arcSense = XN_ARC_CCW;
            rap.arcFull = 0;
            rap.center = XnVec3{0.0, 0.0, 0.0};
            rap.radius = 0.0;
            /* **工位标记骑在接近快移上**（W119 / D-149）：切块首条（切削）被进刀段
             * **改写**成"接近快移 + 进刀段"⇒ 标记随之**前移**到接近快移——它就是该
             * 切块产出流的**第一条** = **该工位几何段的起点**（写出器在标记处切工件
             * 坐标系 ⇒ 接近路径必须落在**新**坐标系里）⇒ 原切块首条上的标记**清零**
             * （否则一个工位会有**两个**标记 ⇒ 工位序号全体错位）。 */
            if (sEnumRaw(mv.link) == XN_LINK_STATION) {         // **按位取值**
                mv.link = XN_LINK_NONE;
            }
            st = emit(rap);
            if (st != XN_OK) {
                return st;
            }
            // 进刀 Move（与切削主体紧邻 ⇒ 满足 R1）
            if (plan.hasLead != 0) {
                // 圆弧进刀的**两段式**：先下切直线段（LEAD_IN），再平面圆弧（ARC）
                //（中间**没有 RAPID** ⇒ R1 的"不得跨 RAPID"成立；见文件头缺口 ⑦）
                st = emit(plan.lead);
                if (st != XN_OK) {
                    return st;
                }
            }
            XnMove entry = plan.move;
            st = emit(entry);
            if (st != XN_OK) {
                return st;
            }
            approach = plan.approach;
            bodyStart = mv.pt;
            state = 1;
        }
        if (cutting) {
            bodyEnd = mv.pt;
            bodyLast = mv;
        }
        st = emit(mv);
        if (st != XN_OK) {
            return st;
        }
    }
    // 流末收束（末块的主体同样补退刀段）
    st = closeBody();
    if (st != XN_OK) {
        return st;
    }
    if (fault != nullptr && degraded != XN_ENTRY_FAULT_NONE) {
        *fault = degraded;                          // 降级事实不静默
    }
    return XN_OK;
}
