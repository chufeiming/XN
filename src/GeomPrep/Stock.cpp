/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Stock.cpp
 *  模块:   geomprep（L4 几何准备） / stock（毛坯构造、余量与棒料夹持）
 *  职责:   毛坯定义的纯值校验、毛坯体构造入口、逐面余量分配与棒料装夹判定
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 L4 毛坯面的实现**。四个构造/分配/判定入口依赖几何内核，
 *      一个纯值校验入口不依赖——这个划分是本文件全部取舍的起点。
 *
 *      **诚实桩原则与降级清单**（本工程以 `-DXN_WITH_XK=OFF` 构建，XK 的
 *      几何能力不可用；凡**必须**依赖真实几何的入口一律返回
 *      `XN_NOT_IMPLEMENTED`（Core 段、MILD 级），并逐条登记缺哪一块能力）：
 *        ① `XnStock_Build`：缺 **XK 的解析体 / 网格化算子**（盒/棒/实体/
 *           网格毛坯的体构造）。**参数校验与句柄分区校验已真实实现**——
 *           它们与几何无关，落地即拦掉"句柄悬空"与"跨分区引用"。
 *        ② `XnStock_AskAllowance`：缺 **XK 的面遍历与面面积**（面域下标与
 *           权重归一的分母 `Σw_i` 都要它）与 **L5 的毛坯模型实体**（总余量
 *           Δ 的来源）。**选项自洽性校验已真实实现**。
 *        ③ `XnStock_CheckBarFit`：缺 **XK 的零件最大截面外接圆直径**（判据①）。
 *        ④ `XnStock_BuildClamp`：缺 **XK 的夹持段体构造**。
 *      **不受降级影响**：`XnStock_Validate` 是纯值校验（只看 `XnStock` 的
 *      标量字段与句柄），**完全不受影响**，可在无几何内核时照常做导入期拦截。
 *
 *      **契约缺口登记（现象 → 依据 → 处置 → 待裁）**：
 *
 *      ① **L4 的实现需要 L5 的 `XnStock` 布局**：现象——本层的
 *         `XnStock_Validate` 必须读 `XnStock` 的 `type` / `size` / `solid`，
 *         而 `XnStock` 的定义权在 L5（`XN/Setup/Setup.h:71-76`），本层公共头
 *         只前置声明（`XN/GeomPrep/Stock.h:73`）⇒ 字段在 L4 不可见。
 *         依据——`XN/GeomPrep/Stock.h:12-13`（"构造与校验的职责在本层"）与
 *         `XN/Setup/Setup.h:71`（类型定义权在 L5）之间的张力。
 *         处置——**实现留在本层**（契约要求校验职责归 L4），仅在**本 TU**
 *         向上 include `XN/Setup/Setup.h` 取布局；**公共头保持零向上依赖**
 *         （depscan 只扫 `include/`，公共头仍绿，L001 层升序亦满足）。
 *         另：若改放到 L5 实现，则本层公共头声明的符号会落到 L5 库里，
 *         只链 `xn_geomprep` 的调用方将**链接失败**——那才是真正违反层序。
 *         待裁——是否把 `XnStock` 的**值定义**下沉到 L4 独立头并由 L5 复用
 *         （需解冻公共头）。
 *
 *      ② **`XnStock_BuildClamp` 的失败分类没有出参通道**：现象——
 *         `XN/GeomPrep/Stock.h:218` 记 `@retval XN_PREPFAULT_STOCK_SMALL`，
 *         但 `XnPrepFault` 是**枚举**（`XN/Core/Status.h:202-211`），与
 *         `XnStatus`（错误码宏）分属两个命名空间（D-11），而本入口**没有**
 *         fault 出参 ⇒ 枚举值不能当状态码返回（值 `4` 会落进 Core 段，被
 *         误读成 `XN_WRONG_PARTITION`）。
 *         处置——返回 **`XN_PREP_FAULT`**（L4 段通用失败码），并在此登记。
 *         待裁——是否给本入口补 fault 出参（需解冻公共头）。
 *
 *      ③ **`XnStock_CheckBarFit` 的判据②本可脱离 XK**：现象——判据②
 *         （中心偏心量 > `t_chuck`）只用 `XnBarClamp` 的标量，不依赖几何；
 *         但 `XN/GeomPrep/Stock.h:34-38` 把本入口整体列入"未链接 XK 时
 *         返回 `XN_NOT_IMPLEMENTED`"的降级清单。
 *         处置——**遵契约**：本实现返回 `XN_NOT_IMPLEMENTED`，不擅自提前给
 *         结论（少给信息 ≠ 给错信息，但契约怎么说就怎么做）。
 *         待裁——是否允许在无 XK 时给出"判据②已成立 ⇒ 装不下"的确定结论。
 *
 *      ④ **逐面余量的权重索引域未定**：现象——`XnAllowOpts` 同时给出
 *         `nFaces`/`faces` 与 `nFaceWeight`/`faceWeight`
 *         （`XN/GeomPrep/Stock.h:78-85`），但未规定权重是按**参与面列表**
 *         索引还是按**全部面**索引。
 *         处置——本实现只校验**指针与计数的自洽**（声明了元素数却给空指针
 *         ⇒ `XN_BAD_PARAM`），**不**校验两个计数之间的关系。
 *         待裁——权重索引域的定义。
 *
 *      ⑤ **毛坯坐标系轴向合法性未校验**：现象——`XnFrame` 的 `z`/`x`/`y`
 *         应为单位正交向量，但契约不变量只列"体积 > 0"与"size 分量 > 0"
 *         （`XN/GeomPrep/Stock.h:43-44`），且**零帧**在现有调用方中可能是
 *         合法默认（`{0}` 不是单位坐标系）。
 *         处置——不判红、不静默修正。
 *         待裁——是否把轴向合法性纳入毛坯校验。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、geomprep/stock
 *          （实现 TU 另向上 include setup/setup 取 `XnStock` 布局，见缺口 ①）
 *  导出:   XnStock_Validate、XnStock_Build、XnStock_AskAllowance、
 *          XnStock_CheckBarFit、XnStock_BuildClamp
 *  不变量: 毛坯包围盒体积 > 0；盒/棒毛坯的 `size` 各分量 > 0；实体/网格毛坯
 *          必须持有非空句柄；除 `*fault`（失败原因通道）外，失败路径不改写
 *          调用方出参
 *  线程:   partition-confined（`XnStock_Validate` 为 immutable 纯函数）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W20d 实现组：纯值校验完整实现，四个几何依赖
 *                    入口按诚实桩原则降级为 `XN_NOT_IMPLEMENTED`）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#include "XN/GeomPrep/Stock.h"

// ⚠️ **向上 include（L4 → L5）**：只为取 `XnStock` 的字段布局，见文件头缺口 ①。
// 公共头不得这样做（depscan 扫 `include/`），本 TU 是唯一的例外点，且已登记。
#include "XN/Setup/Setup.h"

namespace {

/// 圆周率（毛坯棒料标称体积用；不引 `<math.h>` 的 `M_PI`，其可移植性无保证）
constexpr double kPi = 3.14159265358979323846;

/// 毛坯的**标称**体积（mm³）：盒 = x·y·z；棒 = π·(d/2)²·h。
///
/// @note 棒料的直径取 `size.x`（`XN/Setup/Setup.h:74` 记 "Cylinder=直径×直径×高"，
///       `size.y` 冗余）；两者不一致时**不静默取平均**——契约未规定该情形，
///       见文件头缺口 ⑤（不自动修正）。
/// @note 实体/网格毛坯没有解析体积（须网格化 ⇒ XK），故返回 0。
double stockNominalVolume(const XnStock* def)
{
    if (def->type == XN_STOCK_BLOCK) {
        return def->size.x * def->size.y * def->size.z;
    }
    if (def->type == XN_STOCK_CYLINDER) {
        const double radius = def->size.x * 0.5;
        return kPi * radius * radius * def->size.z;
    }
    return 0.0;
}

/// 写入失败分类（出参可空；失败路径**只**改这一条原因通道）
void setFault(XnPrepFault* fault, XnPrepFault value)
{
    if (fault != nullptr) {
        *fault = value;
    }
}

}  // namespace

// ── 毛坯定义的几何自洽性校验（纯值，不依赖几何内核）─────────────────────────
//
// **这是 `Setup.h` 不变量"毛坯包围盒体积 > 0"的执行点**：把荒谬毛坯拦在导入期
// （毫秒级），而不是等到策略跑一半才以 `XN_STRAT_EMPTY_REGION` 暴露。
//
// **失败原因走 `*fault` 出参**（`XN_PREP_FAULT` 的原因分类），这是契约明写的
// 用途（`XN/Core/Status.h:161`："几何准备失败（原因见 XnPrepFault 出参）"），
// 与"失败路径不改写调用方出参"并不冲突：后者针对的是**主出参**（结果、计数、
// 缓冲），`*fault` 存在的意义就是承载失败原因。
//
// **NaN 的处理**：判据一律写成 `!(x > 0.0)` 而非 `x <= 0.0`——前者对 NaN
// 成立（NaN 与 0 的比较皆假 ⇒ 取反为真 ⇒ 判红），后者对 NaN 为假 ⇒ 漏放。
// 荒谬输入必须被拦下，而不是带着 NaN 流入策略层。
//
// 接上 XK 后要做的事：对实体/网格毛坯追加**包围盒体积 > 0** 的判定（须 XK 的
// 包围盒查询）；其余判据不变。
XnStatus XnStock_Validate(const XnStock* def, XnPrepFault* fault)
{
    if (def == nullptr) {
        return XN_BAD_PARAM;                    // 空指针：无原因可写，不动出参
    }
    switch (def->type) {
    case XN_STOCK_NONE:
        // 无毛坯（钣金/增材/线切割）：没有包围盒可校验，恒通过。
        break;
    case XN_STOCK_BLOCK:
    case XN_STOCK_CYLINDER:
        // 盒/棒：尺寸各分量必须为正，否则包围盒体积不 > 0。
        if (!(def->size.x > 0.0) || !(def->size.y > 0.0) || !(def->size.z > 0.0)) {
            setFault(fault, XN_PREPFAULT_STOCK_SMALL);
            return XN_PREP_FAULT;
        }
        if (!(stockNominalVolume(def) > 0.0)) {
            setFault(fault, XN_PREPFAULT_STOCK_SMALL);
            return XN_PREP_FAULT;
        }
        break;
    case XN_STOCK_MESH:
    case XN_STOCK_SOLID:
        // 实体/网格毛坯：尺寸由句柄指向的几何决定，本层只能校验句柄在位。
        // **包围盒体积 > 0 的判定须 XK 的包围盒查询**，见上方"接上 XK 后要做的事"。
        if (!XnHandle_Valid(def->solid)) {
            setFault(fault, XN_PREPFAULT_NO_BODY);
            return XN_PREP_FAULT;
        }
        break;
    default:
        // 未登记的毛坯类型：不猜、不裁剪，直接判为其它失败。
        setFault(fault, XN_PREPFAULT_OTHER);
        return XN_PREP_FAULT;
    }
    setFault(fault, XN_PREPFAULT_OK);
    return XN_OK;
}

// ── 由毛坯定义构造毛坯实体 ──────────────────────────────────────────────────
//
// **降级点**：体构造须 XK 的解析体 / 网格化算子（BLOCK/CYLINDER 走解析体，
// SOLID/MESH 走解引用）。参数与句柄校验**已真实实现**——它们与几何无关，
// 落地即拦掉"句柄悬空"与"跨分区引用"。
//
// 接上 XK 后要做的事：按 `type` 分派——BLOCK/CYLINDER 由 `frame`/`size` 构造
// 解析体（省掉一次"网格近似 → 体积误差"传导），SOLID/MESH 解引用 `def->solid`；
// 分配走调用方给的 `arena`，配额不足返回 `XN_OOM`。
XnStatus XnStock_Build(int32_t part, const XnStock* def, XnArena* arena,
                        XnHandle* out)
{
    if (part < 0 || def == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus check = XnStock_Validate(def, nullptr);
    if (check != XN_OK) {
        return check;                           // 毛坯不自洽：原因见校验入口
    }
    if (def->type == XN_STOCK_MESH || def->type == XN_STOCK_SOLID) {
        // 句柄在位性（世代号非零）与分区归属是**纯值**判据，不依赖几何。
        if (!XnHandle_Valid(def->solid)) {
            return XN_STALE_HANDLE;
        }
        if (XN_HANDLE_PARTITION(def->solid) != part) {
            return XN_WRONG_PARTITION;
        }
    }
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 的体构造算子
}

// ── 逐面余量分配（两段式）───────────────────────────────────────────────────
//
// **降级点**：① 面域下标与**面面积**（权重归一的分母 `Σw_i` 靠面面积加权）
// 来自几何集合 ⇒ 须 XK 的面遍历；② 总余量 Δ = 毛坯尺寸 − 零件尺寸 的毛坯侧
// 来自毛坯模型实体（L5）⇒ 本层无该实体的定义权。**选项自洽性校验已真实实现**。
//
// **失败契约**（《17 篇》§3.1 主表）：除 `XN_OVERFLOW` 外的一切失败**不写**
// `*n` 与 `buf`；**判码在前、读 `*n` 在后**。本入口当前只走失败路径，故
// `*n` 与 `buf` 一律不动。
//
// 接上 XK 后要做的事：取几何集合的面域与面面积 → 解析毛坯模型得 Δ（Δ 按参与
// 面所属方向分解为各方向余量）→ 按 `δ_face = Δ · w_face / Σw_i` 分配 →
// `θ_min = atan(δ_face / R_eff)`；余量小于 `A_p_min` 的面以
// `XnFaceAllow.unlayerable` **逐面**标记并照常返回（整体失败另走
// `XN_PREP_TOO_FINE`）。
XnStatus XnStock_AskAllowance(int32_t part, XnHandle geomSet,
                              const XnAllowOpts* opts, XnFaceAllow* buf,
                              int32_t cap, int32_t* n)
{
    if (part < 0 || opts == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnAllowOpts))) {
        return XN_BAD_PARAM;
    }
    if (cap < 0) {
        return XN_BAD_PARAM;
    }
    if (opts->toolREff <= 0.0) {
        return XN_BAD_PARAM;                    // R_eff 必须为正（θ_min 的分母）
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    // 计数与指针的自洽：声明了元素数就必须给出指针（反之不强制——允许"给指针
    // 但不参与分配"的宽松写法）。两个计数之间的关系**不校验**，见缺口 ④。
    if (opts->nFaces > 0 && opts->faces == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->nFaceWeight > 0 && opts->faceWeight == nullptr) {
        return XN_BAD_PARAM;
    }
    (void)geomSet;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 的面域/面面积与 L5 毛坯模型
}

// ── 校核棒料装夹方案是否成立 ────────────────────────────────────────────────
//
// **降级点**：判据①（棒料直径 ≥ 零件最大截面外接圆直径）需要**零件**的最大
// 截面外接圆直径 ⇒ 须 XK 的面遍历与截面计算。
//
// **为何不提前给判据②的结论**：判据②（偏心量 > `t_chuck`）只用标量，本可
// 脱离 XK 判定，但 `XN/GeomPrep/Stock.h:34-38` 把本入口整体列入降级清单——
// **遵契约**，见文件头缺口 ③。
//
// 接上 XK 后要做的事：求零件最大截面外接圆直径 → 两条判据取"或"：① 棒料直径
// < 该直径；② 偏心量 > `t_chuck`。任一成立即 `fits = 0` +
// `fault = XN_PREPFAULT_STOCK_SMALL`，**返回 `XN_OK`**（成功的判定结论，
// 不是执行失败）。
XnStatus XnStock_CheckBarFit(int32_t part, XnHandle geomSet,
                             const XnBarClamp* clamp, XnBarFit* out)
{
    if (part < 0 || clamp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (clamp->structSize != static_cast<int32_t>(sizeof(XnBarClamp))) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnBarFit))) {
        return XN_BAD_PARAM;
    }
    (void)geomSet;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 的零件最大截面外接圆直径
}

// ── 构造棒料夹持段实体 ──────────────────────────────────────────────────────
//
// **降级点**：夹持段是**刀路不可进入区**（车削策略读它限制 Z 向起点，碰撞检查
// 读它判断刀柄是否撞夹爪），其体构造须 XK 的 B-Rep 算子。
//
// `XN_CLAMP_NONE` 的处置是**契约明写**的分支（`XN/GeomPrep/Stock.h:218`）：
// 不建模夹持 ⇒ 失败。失败码用 `XN_PREP_FAULT`（原因分类
// `XN_PREPFAULT_STOCK_SMALL` 无出参通道），见文件头缺口 ②。
//
// 接上 XK 后要做的事：按 `mode` 构造夹持段体（CHUCK = 圆柱面、COLLET = 可带
// 锥度、TAILSTOCK = 尾座端夹持段、SOFT = 软爪块且夹持壁厚加大），并在
// `arena` 中分配；配额不足返回 `XN_OOM`。
XnStatus XnStock_BuildClamp(int32_t part, const XnStock* stock,
                            const XnBarClamp* clamp, XnArena* arena,
                            XnHandle* out)
{
    if (part < 0 || stock == nullptr || clamp == nullptr || arena == nullptr ||
        out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (clamp->structSize != static_cast<int32_t>(sizeof(XnBarClamp))) {
        return XN_BAD_PARAM;
    }
    if (clamp->mode == XN_CLAMP_NONE) {
        return XN_PREP_FAULT;                   // 不建模夹持（缺口 ②）
    }
    (void)stock;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 的夹持段体构造
}
