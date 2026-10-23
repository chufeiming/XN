/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Contour.cpp
 *  模块:   strategy（L6 刀路策略） / contour（轮廓与型腔侧铣策略族）
 *  职责:   轮廓加工的族实现：参数表与默认值、补偿归属互斥、层高引刀派生与失败分类判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **几何偏置与控制器补偿互斥，二者不能都做**——这是本族最重要的一条契约：
 *      `comp` 取几何偏置时，策略在 L6 侧就把轮廓偏成刀心轨迹（偏置量恒等于刀具
 *      有效半径 R），产出 Move 的 `comp` 为 `XN_COMP_OFF`；`comp` 取控制器补偿时，
 *      策略**不得**做任何几何偏置，产出的是轮廓轨迹本身，Move 的 `comp` 为
 *      `XN_COMP_LEFT` 或 `XN_COMP_RIGHT`。两者都做 ⇒ **双倍偏置**：刀心已经离壁面
 *      R，控制器再按 R 偏一次，成品轮廓尺寸偏出一个直径——而且这不是错误码能拦
 *      住的，它是"合法地"切在错误的位置上，只能靠事后测量发现。
 *      为何默认走几何偏置：控制器补偿在圆弧段与切点突变处的行为不可预测，且五轴
 *      联动时多数控制器不支持与刀轴相关的 C41/C42（07 篇 §6.3）；几何侧偏置的
 *      结果可被仿真验证。本族由族内的 XnContour_CompMode（Move 的补偿模式）与
 *      XnContour_OffsetAmount（L6 侧的几何偏置量）**分开给出**，二者不可能
 *      同时生效——这是把互斥从注释变成代码结构。
 *
 *      **补偿侧必须与切削方向匹配，本族不代为判定**：顺铣配左补偿、逆铣配右补偿。
 *      填反的后果与"两者都做"同样是双倍偏置，只是方向相反。把它做成显式枚举而
 *      不是布尔量，就是为了让"填反"在参数面板上是可分辨的选项。故本族只在自检
 *      阶段把它报成 **MILD 级过切预判**（`XN_STRAT_GOUGE_PREDICT`），不代为改。
 *
 *      **内/外偏置决定"切掉哪一侧的材料"**：内偏置的刀心在轮廓内侧（型腔侧壁），
 *      外偏置的刀心在轮廓外侧（外轮廓修边）。方向填反不会报错，只会让刀具去切
 *      零件的另一边——所以它是**必填项**而非可推断项。
 *
 *      **本族是三轴轮廓/型腔侧铣，层是等 Z 层**：三轴机床的深度方向唯一（Z）。
 *      "层沿面法向等距推进"的随动侧铣属五轴族（`XN_FAM_SW`），二者不可混用同
 *      一套语义。
 *
 *      **尖角处置是工艺决定，尖角圆弧的构造是 L7 的事**（08 篇）：本族只表达
 *      "凸角怎么处理"（过补偿 / 留残料 / 按理论轮廓走），不重复构造圆弧。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，轮廓提取、等距
 *      偏置、偏置自交判定等几何能力均不在链接里。凡必须做真实几何运算才能出刀路
 *      的路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写出参**——绝不产出假
 *      坐标刀路。**缺的四块 XK 能力**（接上后本族要做的四件事）：
 *        ① 轮廓提取：按 `target` 选面组并提取边界环；
 *        ② 等距偏置：轮廓按偏置量内偏/外偏得刀心轨迹（自交时**拒绝**，不裁剪）；
 *        ③ 尖角处理：凸角处的圆弧插入与过补偿判定（构造归 L7）；
 *        ④ 扫掠体求交：残料预测的体积扣减（预测更新，predicted = 1）。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      补偿归属与几何偏置量的互斥取值、层高与引刀长度的刀径派生、刀路骨架的
 *      Move 编排。
 *------------------------------------------------------------------------------
 *  依赖:   math/pos、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/common、strategy/strategy、strategy/contour
 *  导出:   XnContour_DefaultOpts、XnContour_AskParams
 *           （族内符号 XnContour_CompMode、XnContour_OffsetAmount、
 *             XnContour_DeriveStepDown、XnContour_DeriveLeadLen、
 *             XnContour_ClassifyEmpty、XnContour_ClassifyReach、
 *             XnContour_ClassifyTolerance、XnContour_ClassifyOffsetSelfInt、
 *             XnContour_ClassifyGouge、XnContour_PlanMoves、
 *             XnContour_StrategyDesc、XnContour_Generate 属 L6 内部接口，
 *             不进公共头）
 *           （族登记锚点 XnStratFamily_Contour 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnContourOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 RAPID / FEED / LEAD_IN / LEAD_OUT（07 篇 §2 硬约束）；
 *          控制器补偿模式下 Move 的 comp 不为 XN_COMP_OFF 且 L6 侧不偏置；
 *          失败路径不改写任何出参（XN_OVERFLOW 除外：它写出需求数）
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 6
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W60：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-20  rev1  初版（L6 策略实现组 B：等距轮廓族实现；几何段为诚实桩）
 *============================================================================*/

#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Contour.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 参数表（借用视图；与 XnContourOpts 的字段一一对应） ────────────────────────
// **键名带族前缀 ct_**：参数键会出现在模板、存档与批处理变量的同一作用域里，不加
//   前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布不得改名。
// **0 是被定义过的合法值**（含义是"按刀径派生"），故 minVal 取 0.0，defVal 亦取 0.0
//   （07 篇 §14.1 的参数表纪律）。
static const XnParamDesc s_params[] = {
    { "ct_stepdown", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnContourOpts, stepDown)),
      0.0, 50.0, 0.0, 1, "mm", "层高（Z 向；0 = 按刀径派生 0.25·D）" },
    { "ct_leadlen", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnContourOpts, leadLen)),
      0.0, 200.0, 0.0, 1, "mm", "引刀长度（0 = 按刀径派生 1.0·D）" },
    { "ct_side", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnContourOpts, side)),
      1.0, 2.0, 1.0, 0, nullptr, "轮廓偏置方向（内 / 外）" },
    { "ct_comp", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnContourOpts, comp)),
      1.0, 3.0, 1.0, 0, nullptr, "刀具半径补偿归属（几何偏置 / 控制器补偿）" },
    { "ct_target", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnContourOpts, target)),
      1.0, 3.0, 1.0, 1, nullptr, "轮廓来源面组" },
    { "ct_corner", XN_PARAM_ENUM, static_cast<int32_t>(offsetof(XnContourOpts, corner)),
      1.0, 3.0, 1.0, 3, nullptr, "凸角处置（理论轮廓 / 过补偿 / 留残料）" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入轮廓加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnContour_DefaultOpts(XnContourOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnContourOpts));
    opts->pad0 = 0;
    opts->stepDown = 0.0;                 // 0 = 按刀径派生 0.25·D
    opts->leadLen = 0.0;                  // 0 = 按刀径派生 1.0·D
    opts->side = XN_CONTOUR_SIDE_IN;      // 内偏置（型腔侧壁）
    opts->comp = XN_CONTOUR_COMP_GEOM;    // 几何侧偏置（控制器补偿关闭）
    opts->target = XN_CONTOUR_TARGET_WALL;// 侧壁面组
    opts->corner = XN_CONTOUR_CORNER_THEORY;   // 按理论轮廓走
}

/// 查询轮廓加工的参数描述表（借用视图）。
extern "C" XnStatus XnContour_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnContourComp'`）。`memcpy` 只拷**对象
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

// ── 补偿归属（**按整数值实现**；哨兵值与越界值一律拒绝）──────────────────────
static XnStatus sCompModeRaw(int32_t compRaw, XnCompMode* modeOut)
{
    switch (compRaw) {
    case XN_CONTOUR_COMP_GEOM:
        *modeOut = XN_COMP_OFF;           // L6 侧已偏成刀心 ⇒ 控制器不再补偿
        return XN_OK;
    case XN_CONTOUR_COMP_CTRL_LEFT:
        *modeOut = XN_COMP_LEFT;
        return XN_OK;
    case XN_CONTOUR_COMP_CTRL_RIGHT:
        *modeOut = XN_COMP_RIGHT;
        return XN_OK;
    case XN_CONTOUR_COMP_NONE:
    default:
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
}

// ── 补偿归属：Move 的补偿模式（与 L6 侧的几何偏置互斥） ───────────────────────
extern "C" XnStatus XnContour_CompMode(XnContourComp comp, XnCompMode* modeOut)
{
    if (modeOut == nullptr) {
        return XN_BAD_PARAM;
    }
    return sCompModeRaw(sEnumRaw(comp), modeOut);
}

extern "C" XnStatus XnContour_OffsetAmount(XnContourComp comp, double rToolEff,
                                           double* offsetOut)
{
    if (offsetOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(rToolEff) || rToolEff < 0.0) {
        return XN_BAD_PARAM;
    }
    const int32_t compRaw = sEnumRaw(comp);        // **按位取值**（不读枚举值）
    if (compRaw == XN_CONTOUR_COMP_GEOM) {
        *offsetOut = rToolEff;            // 几何偏置量恒等于刀具有效半径
        return XN_OK;
    }
    if (compRaw == XN_CONTOUR_COMP_CTRL_LEFT || compRaw == XN_CONTOUR_COMP_CTRL_RIGHT) {
        *offsetOut = 0.0;                 // 控制器补偿 ⇒ L6 侧一律不做几何偏置
        return XN_OK;
    }
    return XN_BAD_PARAM;
}

// ── 刀径派生：层高与引刀长度的缺省值 ──────────────────────────────────────────
extern "C" XnStatus XnContour_DeriveStepDown(double stepDown, double toolDia, double* dzOut)
{
    if (dzOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(stepDown) || stepDown < 0.0) {
        return XN_BAD_PARAM;              // 负值非法；0 = 由刀径派生
    }
    if (stepDown > 0.0) {
        *dzOut = stepDown;
        return XN_OK;
    }
    if (!isfinite(toolDia) || !(toolDia > 0.0)) {
        return XN_BAD_PARAM;              // 派生需要刀径
    }
    *dzOut = 0.25 * toolDia;              // 派生缺省：0.25·D
    return XN_OK;
}

extern "C" XnStatus XnContour_DeriveLeadLen(double leadLen, double toolDia, double* lenOut)
{
    if (lenOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(leadLen) || leadLen < 0.0) {
        return XN_BAD_PARAM;              // 负值非法；0 = 由刀径派生
    }
    if (leadLen > 0.0) {
        *lenOut = leadLen;
        return XN_OK;
    }
    if (!isfinite(toolDia) || !(toolDia > 0.0)) {
        return XN_BAD_PARAM;              // 派生需要刀径
    }
    *lenOut = 1.0 * toolDia;              // 派生缺省：1.0·D
    return XN_OK;
}

// ── 失败分类判据 ①：区域为空（偏置方向上无材料可去） ──────────────────────────
extern "C" XnStatus XnContour_ClassifyEmpty(double areaMm2)
{
    if (!isfinite(areaMm2)) {
        return XN_BAD_PARAM;
    }
    if (!(areaMm2 > 0.0)) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 失败分类判据 ②：刀具够不着（轮廓局部曲率半径小于刀具有效半径） ────────────
extern "C" XnStatus XnContour_ClassifyReach(double curvRadius, double rToolEff)
{
    if (!isfinite(curvRadius) || !isfinite(rToolEff)) {
        return XN_BAD_PARAM;
    }
    if (rToolEff > 0.0 && curvRadius < rToolEff) {
        return XN_STRAT_UNREACHABLE;      // 内凹处刀进不去 ⇒ 该段交清根族
    }
    return XN_OK;
}

// ── 失败分类判据 ③：离散公差严于几何能力 ─────────────────────────────────────
extern "C" XnStatus XnContour_ClassifyTolerance(double chordTol, double geomMinTol)
{
    if (!isfinite(chordTol) || !isfinite(geomMinTol)) {
        return XN_BAD_PARAM;
    }
    if (geomMinTol > 0.0 && chordTol < geomMinTol) {
        return XN_STRAT_TOL_NOT_MET;
    }
    return XN_OK;
}

// ── 失败分类判据 ③'：轮廓偏置自交（**拒绝或保留中间结果，不裁剪**） ───────────
extern "C" XnStatus XnContour_ClassifyOffsetSelfInt(int32_t selfIntersected)
{
    if (selfIntersected == 0) {
        return XN_OK;
    }
    /* 07 篇 §8：轮廓偏移只允许 REJECT 与 ALLOW（中间结果），TRIM 会产生非流形环，
       后续逐层遍历将不确定 → 违反 P6。故自交一律拒绝并报数学段错误码。 */
    return XN_MATH_SELF_INTERSECT;
}

// ── 失败分类判据 ④：自检预判过切（MILD：补偿侧不匹配 / 凸角过补偿） ─────────────
extern "C" XnStatus XnContour_ClassifyGouge(XnContourComp comp, int32_t climbMill,
                                            XnContourCorner corner, double cornerStock)
{
    const int32_t compRaw = sEnumRaw(comp);        // **按位取值**（不读枚举值）
    const int32_t cornerRaw = sEnumRaw(corner);
    if (compRaw != XN_CONTOUR_COMP_GEOM && compRaw != XN_CONTOUR_COMP_CTRL_LEFT &&
        compRaw != XN_CONTOUR_COMP_CTRL_RIGHT) {
        return XN_BAD_PARAM;
    }
    if (cornerRaw != XN_CONTOUR_CORNER_NONE && cornerRaw != XN_CONTOUR_CORNER_THEORY &&
        cornerRaw != XN_CONTOUR_CORNER_OVERCUT && cornerRaw != XN_CONTOUR_CORNER_RESIDUAL) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(cornerStock)) {
        return XN_BAD_PARAM;
    }
    /* 补偿侧与切削方向不匹配 ⇒ 双倍偏置（方向相反）：顺铣配左、逆铣配右。 */
    if (compRaw == XN_CONTOUR_COMP_CTRL_LEFT && climbMill == 0) {
        return XN_STRAT_GOUGE_PREDICT;
    }
    if (compRaw == XN_CONTOUR_COMP_CTRL_RIGHT && climbMill != 0) {
        return XN_STRAT_GOUGE_PREDICT;
    }
    /* 凸角过补偿切进成品面：角部余量已为负仍要按刀尖圆角切掉。 */
    if (cornerRaw == XN_CONTOUR_CORNER_OVERCUT && cornerStock < 0.0) {
        return XN_STRAT_GOUGE_PREDICT;
    }
    return XN_OK;
}

/// 刀路骨架的 Move 条数上限（固定容量；层数由区域深度与层高决定）。
constexpr int32_t kContourMovesMax = 256;

/// 刀路骨架：轮廓的 Move 序列编排（**只定结构，不定坐标**）。
typedef struct XnContourMovePlan {
    int32_t    nMoves;                    ///< 骨架内的 Move 条数
    XnMoveKind kinds[kContourMovesMax];   ///< 每条 Move 的种类
    XnLinkKind links[kContourMovesMax];   ///< 每条 Move 的连接标记
    XnCompMode comp;                      ///< 整条刀路的补偿模式（与几何偏置互斥）
} XnContourMovePlan;

// ── 刀路骨架：RAPID → LEAD_IN → 逐层轮廓段 → LEAD_OUT → RAPID ─────────────────
extern "C" XnStatus XnContour_PlanMoves(int32_t nLayers, XnContourComp comp,
                                        XnContourMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nLayers <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 无层 ⇒ 无材料可去
    }
    XnCompMode mode = XN_COMP_OFF;
    const XnStatus st = sCompModeRaw(sEnumRaw(comp), &mode);
    if (st != XN_OK) {
        return st;                        // 哨兵/越界的补偿取值一律拒绝
    }
    const int32_t nMoves = nLayers + 4;   // 快移 + 引刀 + 逐层 + 切出 + 抬刀
    if (nMoves > kContourMovesMax) {
        out->nMoves = nMoves;             // XN_OVERFLOW 必须写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;        // 快移到起点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_LEAD_IN;      // 引刀段
    out->links[i] = XN_LINK_NONE;
    ++i;
    for (int32_t l = 0; l < nLayers; ++l) {
        out->kinds[i] = XN_MOVE_FEED;     // 本层轮廓段
        out->links[i] = (l == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_LEAD_OUT;     // 切出
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;        // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    out->comp = mode;
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ───────────────────────────────────────
static XnStatus sValidateOpts(const XnContourOpts* o, const XnStratCommon* c)
{
    /* **通用参数也是本族入口的入参**（`const XnStratCommon*`）⇒ 按 D-94 第三类
       浮点入参的规约，本族入口必须审它的**全部**浮点字段：`chordTol` / `stepover`
       / `safeZ`。`XnStrategy_Run` 在分派前已审过一遍（`Strategy.cpp` 的
       `sValidateCommon`），此处**再审一遍**是因为族入口本身是**导出的 C 符号**、
       可被直接链接调用——统一入口不是它唯一的调用者。
       NaN 穿过 `> 0` 类判据（比较恒假）⇒ 离散步长判据静默失效；`safeZ` 决定
       抬刀/快移参考高度，非有限 ⇒ 抬刀判据失效（抬不过腔口 ⇒ 快移穿工件）。*/
    if (!isfinite(c->chordTol) || !(c->chordTol > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(c->stepover) || !(c->stepover > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (c->passes < 1) {
        return XN_BAD_PARAM;                // 走刀次数至少 1
    }
    if (!isfinite(c->safeZ)) {
        return XN_BAD_PARAM;                // 安全面高度必须有限（负值 = 毛坯顶面）
    }
    if (!isfinite(o->stepDown) || o->stepDown < 0.0) {
        return XN_BAD_PARAM;              // 0 = 按刀径派生；负值非法
    }
    if (!isfinite(o->leadLen) || o->leadLen < 0.0) {
        return XN_BAD_PARAM;
    }
    const int32_t sideRaw = sEnumRaw(o->side);          // **按位取值**（不读枚举值）
    const int32_t compRaw = sEnumRaw(o->comp);
    const int32_t targetRaw = sEnumRaw(o->target);
    const int32_t cornerRaw = sEnumRaw(o->corner);
    if (sideRaw != XN_CONTOUR_SIDE_IN && sideRaw != XN_CONTOUR_SIDE_OUT) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (compRaw != XN_CONTOUR_COMP_GEOM && compRaw != XN_CONTOUR_COMP_CTRL_LEFT &&
        compRaw != XN_CONTOUR_COMP_CTRL_RIGHT) {
        return XN_BAD_PARAM;
    }
    if (targetRaw != XN_CONTOUR_TARGET_WALL && targetRaw != XN_CONTOUR_TARGET_BASE &&
        targetRaw != XN_CONTOUR_TARGET_AUTO) {
        return XN_BAD_PARAM;
    }
    if (cornerRaw != XN_CONTOUR_CORNER_THEORY && cornerRaw != XN_CONTOUR_CORNER_OVERCUT &&
        cornerRaw != XN_CONTOUR_CORNER_RESIDUAL) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_CONTOUR,
    "等距轮廓",
    XN_STRAT_FAMILY_CONTOUR,
    1u,                                          // 参数布局版本
    static_cast<int32_t>(sizeof(XnContourOpts)),  // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "等距轮廓为三轴等 Z 层；偏置自交处该段交清根族"
};

extern "C" const XnStrategyDesc* XnContour_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：等距轮廓刀路生成（几何未接入 ⇒ 诚实桩） ────────────────────────
extern "C" XnStatus XnContour_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnContourOpts* o = static_cast<const XnContourOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnContourOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 轮廓提取：按 target 选面组并提取边界环（侧壁组 / 底面组 / 自动）；
         ② 等距偏置：按 side 与补偿归属决定偏置量与方向，得刀心轨迹；偏置自交
            一律拒绝并报 XN_MATH_SELF_INTERSECT，**不裁剪成非流形环**；
         ③ 尖角处理：凸角处的圆弧插入与过补偿判定（圆弧构造归 L7）；
         ④ 扫掠体求交：残料预测的体积扣减（预测更新，predicted = 1）。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：参数校验 → 轮廓提取 → 偏置（几何侧）或标记补偿
       （控制器侧）→ 逐层下降 → 发射 IR → 残料预测更新 → 过切预判。
       注：补偿归属互斥、层高/引刀派生与刀具上限核对在几何接入前即可执行，届时
       由族生成入口取工序刀具后调用。
    */
    return XN_NOT_IMPLEMENTED;
}

// ── 族登记锚点（**新增族不改核心**的接线点） ───────────────────────────────────
//
// @note 本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"**自报**给注册表核心。
//       锚点函数名按**文件名字母序**约定（XnStratFamily_<文件名>）⇒ 构建期的族
//       清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加一个 .cpp**：既不改核心
//       （src/Strategy/Strategy.cpp），也不改构建脚本。
// @note 登记顺序号（ordinal）决定本族在注册表里的**登记次序**（同号则按键名
//       升序）⇒ 既存族的槽位与登记顺序逐位不变；**新增族请取大于既有最大值**
//       的值（当前最大 10），以免既有族槽位位移。
extern "C" XnStatus XnStrategyInternal_RegisterFamily(
    int32_t ordinal,
    XnStatus (*gen)(const void* opts, const XnStratCommon* common, XnHandle op,
                    XnArena* arena, XnToolpath** out),
    const XnStrategyDesc* (*desc)(void),
    XnStatus (*check)(const void* opts, int32_t hasStock));

/// 本族在注册表中的**登记顺序号**（0 起；同号则按键名升序）。
constexpr int32_t kStratRegOrdinal = 6;

extern "C" XnStatus XnStratFamily_Contour(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnContour_Generate,
                                              &XnContour_StrategyDesc,
                                              nullptr);
}
