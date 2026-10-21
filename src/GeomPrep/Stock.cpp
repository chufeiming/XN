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
 *      **XK 接入阶段 2（2026-10-20）：四个几何依赖入口已真实实现**。链接几何
 *      内核的构型（`-DXN_WITH_XK=ON` ⇒ `XN_HAVE_XK=1`）下：
 *        ① `XnStock_Build`：盒/棒走 **XK 解析体**（`XkModel_MakeBox` /
 *           `XkModel_MakeCylinder`），实体/网格毛坯解引用既有体并登记为外部
 *           引用；**不依赖几何的簿记与判据（校验、句柄在位性、分区归属）照旧
 *           真实实现**。
 *        ② `XnStock_AskAllowance`：逐面面积取自 **XK 单面离散**（冻结档位），
 *           逐面外法向取**面积加权**的三角法向平均；总余量 Δ 由零件包围盒与
 *           毛坯体包围盒的**逐轴间隙**给出。
 *        ③ `XnStock_CheckBarFit`：判据①取零件的**最大截面外接圆直径上界**
 *           （横向包围盒对角线），判据②取标量。
 *        ④ `XnStock_BuildClamp`：按夹持方式构造**解析体**（圆柱 / 软爪块）。
 *      未链接 XK 时四个入口**仍是诚实桩**（`XN_NOT_IMPLEMENTED`），且**不改写
 *      调用方出参**。
 *
 *      **不依赖 XK 的簿记与判据必须真实实现**（AGENTS.md §3.4 后半句）：
 *      `XnStock_Validate` 是纯值校验（只看 `XnStock` 的标量字段与句柄），
 *      **完全不受影响**，可在无几何内核时照常做导入期拦截。
 *
 *      **契约缺口登记（现象 → 依据 → 处置 → 待裁）**：
 *
 *      ① **已闭合（W199）：L4 的实现不再需要 L5 的 `XnStock` 布局**——
 *         现象（本波前）——本层的 `XnStock_Validate` 必须读 `XnStock` 的
 *         `type` / `frame` / `size` / `solid`，而 `XnStock` 的定义权在 L5
 *         （`XN/Setup/Setup.h`），本层公共头只前置声明 ⇒ 字段在 L4 不可见
 *         ⇒ 本 TU 只能向上 include（L4 → L5 ⇒ G4 门禁 D002 判红）。
 *         依据——毛坯的**值类型**必须与毛坯的**算法**同层（值与算法分离
 *         ⇒ 每个算法 TU 都得向上取布局）；21 篇 §3.1 的归属表只登记了
 *         毛坯的**工序建模归属**，未登记值类型归属（规范侧的补记由负责人
 *         裁定，本波不改 `txt/` 下的规范正文）。
 *         处置——**值定义下沉到 L4**：`XnStock` / `XnStockType` 的完整定义
 *         移入 `XN/GeomPrep/Stock.h`（本层公共头），L5 `Setup/Setup.h`
 *         改为 include 它（L5 → L4 向下，合法）⇒ 本 TU 的向上 include
 *         **删除** ⇒ D002 消红。**值布局与语义一字未改**（四字段逐个
 *         偏移不变、五个枚举值逐值不变 ⇒ 零 ABI 漂移）。
 *         待裁——**规范侧补记**（毛坯值类型归 L4 / 工序建模归属留 L5）
 *         仍由负责人裁定，本波只报不改。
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
 *         处置——**遵契约**：未链接 XK 时本实现返回 `XN_NOT_IMPLEMENTED`，
 *         不擅自提前给结论（少给信息 ≠ 给错信息，但契约怎么说就怎么做）。
 *         待裁——是否允许在无 XK 时给出"判据②已成立 ⇒ 装不下"的确定结论。
 *
 *      ④ **逐面余量的权重索引域未定**：现象——`XnAllowOpts` 同时给出
 *         `nFaces`/`faces` 与 `nFaceWeight`/`faceWeight`
 *         （`XN/GeomPrep/Stock.h:78-85`），但未规定权重是按**参与面列表**
 *         索引还是按**全部面**索引。
 *         处置——本实现取**参与面列表序**口径（`faceWeight[i]` 对应参与面
 *         列表的第 i 项，与 `faces[i]` 同行）；两个计数之间的关系**不校验**
 *         （只校验"声明了元素数就必须给出指针"）。**就地裁定，待裁**。
 *
 *      ⑤ **毛坯坐标系轴向合法性未校验**：现象——`XnFrame` 的 `z`/`x`/`y`
 *         应为单位正交向量，但契约不变量只列"体积 > 0"与"size 分量 > 0"
 *         （`XN/GeomPrep/Stock.h:43-44`），且**零帧**在现有调用方中可能是
 *         合法默认（`{0}` 不是单位坐标系）。
 *         处置——**全零帧按世界坐标系处理**（缺省而非修正；非零但不合法的
 *         轴向**原样交给 XK**，由 XK 判 `XK_MATH_SINGULAR` 后如实上抛）。
 *         待裁——是否把轴向合法性纳入毛坯校验。
 *
 *      ⑥ **`XnAllowOpts.stock == 0` 时总余量无来源**：现象——契约写"0 = 由毛坯
 *         包围盒推得总余量"，但本入口的签名**没有**毛坯定义入参，只有一个
 *         毛坯模型引用句柄 ⇒ 无引用时"毛坯包围盒"无处可取。
 *         处置——`stock == 0` 判 `XN_BAD_PARAM`（不自洽的输入），**不**用零件
 *         自身的包围盒冒充毛坯（那会把"无余量"报成"有余量"）。
 *         待裁——是否给本入口追加毛坯定义入参（公共头追加，须 api-review）。
 *
 *      ⑦ **棒料判据①取的是上界**：现象——"零件最大截面外接圆直径"需要逐层
 *         剖切求最大截面；XK 侧有剖切算子但本层**未接入**逐层剖切。
 *         处置——取**横向包围盒对角线**作该直径的**上界**（对 Z 向为棒轴的
 *         情形成立），偏保守（偏向下"装不下"的结论），并在输出中如实给出该
 *         数值。**待裁**：是否接入 `XkSection_Body` 逐层剖切求真值。
 *
 *      ⑧ **非有限浮点入参一律拒绝**（rev4，2026-10-20，W85）：现象——
 *         本层的判据全是 `!(x > 0.0)` / `x <= 0.0` / `w >= 0.0` 一类 ⇒ `NaN`
 *         与任何值的比较**恒为假**（D-88 ⇒ 判据静默失效），而 **`+Inf` 穿得
 *         过 `!(x > 0.0)`**（`Inf > 0.0` 为真）⇒ 无限大的毛坯入库 ⇒ 后续建体
 *         得到无界包围盒 ⇒ 加工区域无界 ⇒ **过切**（D-98：漏报 = 过切）；非
 *         有限毛坯坐标系经 `makeAxis3` **原样透传**给几何内核 ⇒ 坐标系坏 ⇒
 *         后续所有几何计算都建立在坏基座上 ⇒ **静默的错误几何**。
 *         依据——D-94（结构体指针承载的浮点必须逐字段审计）+ D-93（精确可表
 *         达量用位模式硬判据）+ D-102 ①（既有守卫的判据与错误码**一律不动**）。
 *         处置——**逐字段 `isfinite` 守卫**：非有限 ⇒ `XN_BAD_PARAM`（**新增**
 *         拒绝码；既有守卫照旧：`NaN` 与非正值在 `XnStock_Validate` 仍报
 *         `XN_PREP_FAULT`）；**只判有限性**——不夹值、不换缺省、不判正交性
 *         （缺口 ⑤ 的处置不变：全零帧仍是合法缺省）。
 *         **守卫置于既有守卫之后**（D-102 ①）⇒ 既有判据与错误码逐字保留。
 *         **守卫置于诚实桩之前** ⇒ 与几何内核在否**无关**（本工程出厂即
 *         `-DXN_WITH_XK=OFF`，AGENTS.md §11 ⇒ 装在 XK 块里的守卫**保护不了**
 *         出厂构型）；参数合法性本就先于能力检查（本层既有先例：空指针与
 *         `structSize` 检查都在诚实桩之前）。
 *         待裁——`XnStock_Validate` **不读** `frame`（故毛坯坐标系的有限性
 *         判据落在**读它**的四个入口上；`XnStock_Validate` 的 12 条 `frame`
 *         键仍登记为 `NA`，不虚登记）；缺口 ⑤ 的"轴向合法性是否纳入毛坯校
 *         验"仍是待裁项（**有限性 ≠ 合法性**，两者不互相替代）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、geomprep/stock
 *          （`XnStock` 的值定义已在同层的 `XN/GeomPrep/Stock.h` ⇒ 本 TU
 *           **零向上依赖**）
 *  导出:   XnStock_Validate、XnStock_Build、XnStock_AskAllowance、
 *          XnStock_CheckBarFit、XnStock_BuildClamp；
 *          内部跨 TU 共享（定义在 Prep.cpp）：XnGpMakeStockBody
 *  不变量: 毛坯包围盒体积 > 0；盒/棒毛坯的 `size` 各分量 > 0；实体/网格毛坯
 *          必须持有非空句柄；除 `*fault`（失败原因通道）外，失败路径不改写
 *          调用方出参；**非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类）
 *  线程:   partition-confined（`XnStock_Validate` 为 immutable 纯函数）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev5  W199：**删除本 TU 对 L5 的向上 include**
 *                    （`XN/Setup/Setup.h`）——`XnStock` / `XnStockType` 的值
 *                    定义已下沉到同层的 `XN/GeomPrep/Stock.h` ⇒ 本 TU **零向上
 *                    依赖** ⇒ G4 门禁 D002 消红。**判据与行为一字未改**
 *                    （字段与枚举值逐值不变 ⇒ 零 ABI 漂移）。
 *      2026-10-20  rev4  W85：L4 几何准备层的**第三类浮点入参**（D-94）逐条
 *                    审计与补齐——① `XnStock_Validate` 既有判据 `!(x > 0.0)`
 *                    **漏放 `+Inf`** ⇒ 补逐字段 `isfinite` 守卫（`NaN` 与非正值
 *                    仍报 `XN_PREP_FAULT`，**新增覆盖**的 `±Inf` 报
 *                    `XN_BAD_PARAM`；D-102 ①）；② `makeAxis3` **无任何有限性判
 *                    判** ⇒ 非有限毛坯坐标系被**原样透传**给几何内核 ⇒ 改为
 *                    带返回码的构造并在入口层（配置无关）拒绝；③ 夹持参数
 *                    （`chuckDia` / `chuckLen` / `jawWidth` / `overhang[0..1]`）
 *                    与装夹判定参数（`chuckDia` / `tChuck` / `eccentricity`）
 *                    逐字段 `isfinite`；④ 余量选项（`toolREff` / `apMin` /
 *                    `tSurface` / `faceWeight`）逐字段 `isfinite`（`NaN` 会被
 *                    "`<= 0` 取默认"的**隐式换值**语义静默换成缺省 ⇒ 违反
 *                    AGENTS.md §3.3「不自动修正」）。全部守卫**置于既有守卫之
 *                    后**（既有判据与错误码**逐字不动**）、**置于任何落笔之
 *                    前**（失败时出参逐字节未改写）、**置于诚实桩之前**（与几
 *                    何内核在否无关 ⇒ 出厂构型也受保护）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  XK 接入阶段 2：四个几何依赖入口真实实现（毛坯体构造 /
 *                    逐面余量分配 / 棒料装夹判定 / 夹持段建模），未链接 XK 时
 *                    仍按诚实桩降级；新增 XnGpMakeStockBody（跨 TU 共享）
 *      2026-10-20  rev1  初版（W20d 实现组：纯值校验完整实现，四个几何依赖
 *                    入口按诚实桩原则降级为 `XN_NOT_IMPLEMENTED`）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"

#include "XN/Math/Pos.h"

#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Stock.h"


#include <math.h>
#include <string.h>

#ifdef XN_HAVE_XK
#include "XK/Core/Handle.h"
#include "XK/Core/Mem.h"
#include "XK/Math/Tol.h"
#include "XK/Mesh/Mesh.h"
#include "XK/Model/Model.h"
#include "XK/Session/Partition.h"
#include "XK/Session/Session.h"
#include "XK/Topo/Body.h"
#endif

namespace {

/// 圆周率（毛坯棒料标称体积用；不引 `<math.h>` 的 `M_PI`，其可移植性无保证）
constexpr double kPi = 3.14159265358979323846;

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举对象的**有效值域**只含它列出的那几个值；调用方塞进来的越界值使该对象的
// 值落在值域之外 ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷
// （UBSan：`load of value 99, which is not a valid value for type 'XnStockType'`）。
// `memcpy` 只拷**对象表示**（字节），不做枚举转换 ⇒ 对越界值安全。形参取
// **const 引用** ⇒ 不在调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

/// 诚实桩的**唯一**返回码（未接几何内核时"能力缺失"的标准表达）。
constexpr XnStatus kHonestStub = XN_NOT_IMPLEMENTED;

/// 引擎默认最小切深 A_p_min（mm；《04 篇》§2.2；与 `Defeature.cpp` 同值）。
// ⚠️ 该常量**只在 `XN_HAVE_XK` 块内被使用**（余量核算在 XK 路径里）
//    ⇒ 必须与使用点同块，否则未接 XK 的构型下它是未使用常量
//    ⇒ clang 的 `-Wunused-const-variable` 判红（gcc 默认不报 ⇒ 只有 clang 构型能发现）。
#ifdef XN_HAVE_XK
constexpr double kDefaultApMin = 0.5;
#endif  // XN_HAVE_XK

/// 毛坯的**标称**体积（mm³）：盒 = x·y·z；棒 = π·(d/2)²·h。
///
/// @note 棒料的直径取 `size.x`（`XN/GeomPrep/Stock.h` 的 `size` 字段记
///       "Cylinder=直径×直径×高"，
///       `size.y` 冗余）；两者不一致时**不静默取平均**——契约未规定该情形，
///       见文件头缺口 ⑤（不自动修正）。
/// @note 实体/网格毛坯没有解析体积（须网格化 ⇒ XK），故返回 0。
double stockNominalVolume(const XnStock* def)
{
    const int32_t typeRaw = sEnumRaw(def->type);      // **按位取值**（不读枚举值）
    if (typeRaw == XN_STOCK_BLOCK) {
        return def->size.x * def->size.y * def->size.z;
    }
    if (typeRaw == XN_STOCK_CYLINDER) {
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

// ── 非有限浮点入参的逐字段判据（第三类浮点入参，D-94）────────────────────
//
// **为什么单独成判据**：结构体指针承载的浮点字段藏在签名之外，只按入口签名
// 枚举必然漏掉这一类（D-94 的审计方法论）。`NaN` 与任何值的比较**恒为假**
// ⇒ 穿得过一切 `>` / `>=` 类判据（D-88 ⇒ 判据静默失效）；`+Inf` 则穿得过
// `!(x > 0.0)` 类判据 ⇒ 两者都必须用**全序判据**（有限性）单独拦下。
//
// **只判有限性**：不夹值、不换缺省、不判正交性、不判单位长 ⇒ 合法输入的
// 行为**逐位不变**（D-93：这些量精确可表示 ⇒ 用位模式硬判据核对）。
//
// **判据的粒度 = 入口实际读到的分量**：不读的字段不做校验（D-94 的 `NA`
// 口径）⇒ 对不读的字段做非有限校验属**过度校验**。

/// 判定毛坯坐标系的**全部 12 个分量**是否有限。
///
/// @param[in] frame 毛坯坐标系。
/// @return 非 0 = 全部有限（可安全转交几何内核）。
/// @note 坐标系坏 ⇒ 后续所有几何计算都建立在坏基座上 ⇒ **静默的错误几何**
///       （D-98：漏报 = 过切）；故非有限一律拒绝，**不静默归一化**。
bool stockFrameFinite(const XnFrame& frame)
{
    return isfinite(frame.origin.x) && isfinite(frame.origin.y) &&
           isfinite(frame.origin.z) && isfinite(frame.x.x) && isfinite(frame.x.y) &&
           isfinite(frame.x.z) && isfinite(frame.y.x) && isfinite(frame.y.y) &&
           isfinite(frame.y.z) && isfinite(frame.z.x) && isfinite(frame.z.y) &&
           isfinite(frame.z.z);
}

/// 判定**夹持段构造**（`XnStock_BuildClamp`）实际读到的夹持参数分量是否有限。
///
/// @param[in] clamp 夹持建模参数。
/// @return 非 0 = 全部有限。
/// @note 只判本入口读到的五个分量（`chuckDia` / `chuckLen` / `jawWidth` /
///       `overhang[0]` / `overhang[1]`）⇒ `tChuck` 与 `eccentricity` 不在此判
///       （它们由 `XnStock_CheckBarFit` 读，见 `barClampFitFinite`）。
bool barClampBuildFinite(const XnBarClamp& clamp)
{
    return isfinite(clamp.chuckDia) && isfinite(clamp.chuckLen) &&
           isfinite(clamp.jawWidth) && isfinite(clamp.overhang[0]) &&
           isfinite(clamp.overhang[1]);
}

/// 判定**装夹判定**（`XnStock_CheckBarFit`）实际读到的夹持参数分量是否有限。
///
/// @param[in] clamp 夹持建模参数。
/// @return 非 0 = 全部有限。
/// @note 只判本入口读到的三个分量（`chuckDia` / `tChuck` / `eccentricity`）：
///       `NaN` 让两条判据的比较**恒为假** ⇒ `fits` 恒为 1 ⇒ **静默答"装得
///       下"**（D-98：漏报 = 过切）；`chuckLen` / `jawWidth` 本入口不读 ⇒ 不判。
bool barClampFitFinite(const XnBarClamp& clamp)
{
    return isfinite(clamp.chuckDia) && isfinite(clamp.tChuck) &&
           isfinite(clamp.eccentricity);
}

}  // namespace

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水（**定义在本 TU**，供 `Prep.cpp` 引用；**不进公共头**）
// ═══════════════════════════════════════════════════════════════════════════

/// 毛坯定义的**非有限浮点**判据（第三类浮点入参，D-94；rev4）。
///
/// @param[in] def 毛坯定义（可空）。
/// @return XnStatus 全部有限返回 `XN_OK`；任一分量非有限返回 `XN_BAD_PARAM`。
/// @note **定义在本 TU**（`Prep.cpp` 需要同一判据 ⇒ 经本胶水调用（与本文件里已有的
///       内部胶水同向：定义在 `Stock.cpp`、被 `Prep.cpp` 引用）。
/// @note 判据内容：`size` 三分量 + 坐标系十二分量**全部有限**。
/// @note **只判有限性**：不判正交性、不判单位长、**不夹值、不换缺省**
///       （缺口 ⑤ 的待裁项不受影响）⇒ 合法入参的行为**逐位不变**（D-93）。
/// @note **不判 `size` 的正负与体积**：那些是 `XnStock_Validate` 的既有判据
///       （`!(x > 0.0)` ⇒ `XN_PREP_FAULT`），**判据与错误码一律不动**
///       （D-102 ①）⇒ 本胶水**只**拦既有判据漏下的 `±Inf`（`NaN` 被既有判据
///       拦下 ⇒ 仍报 `XN_PREP_FAULT`）。
XnStatus XnGpCheckStockFinite(const XnStock* def)
{
    if (def == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(def->size.x) || !isfinite(def->size.y) ||
        !isfinite(def->size.z)) {
        return XN_BAD_PARAM;                    // 非有限尺寸（rev4 新增覆盖）
    }
    if (!stockFrameFinite(def->frame)) {
        return XN_BAD_PARAM;                    // 非有限坐标系（rev4 新增覆盖）
    }
    return XN_OK;
}

#ifdef XN_HAVE_XK

// ⚠️ **为什么此处有诊断抑制**：XK 的状态宏体是 **C 风格强转**
//    （`XK/Core/Status.h:130,135` 的 `XK_MAKE_STATUS` / `XK_OK`），而 XN 全局
//    开 `-Wold-style-cast -Werror` ⇒ 在**非系统头**引入路径下展开这些宏会命中
//    该告警。诊断点在 **XK 的头里**，不在 XN 的代码里，故此处**局部**抑制
//    （D-75 已批准的做法；XN 侧的同类问题有 `XN_CAST` 助手，见
//    `XN/Core/Status.h`；XK 侧没有对应助手，本文件是消费方）。
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水的**声明**（定义在 `Prep.cpp`；同层静态库内共享）
// ═══════════════════════════════════════════════════════════════════════════

/// XK 状态码 → XN 状态码（语义等价逐条映射；定义在 `Prep.cpp`）。
XnStatus XnGpMapStatus(XkStatus st);
/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致。
XnStatus XnGpResolvePartition(int32_t part, XnPartition** out);

/// 解回外部几何引用并取出 XK 体句柄。
XnStatus XnGpResolveBody(XnPartition* part, XnHandle body, XnXRef* ref, XkBody* out);

/// 取引用的生效容差（**唯一来源：XK 的有效容差**）。
XnStatus XnGpTolEff(const XnXRef* ref, double* out);

/// 取粗网格档位（**冻结常量 + 输入包围盒的纯函数**）。
XnStatus XnGpTessParams(XkBody body, XkTessParams* out);

/// 逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
typedef struct XnGpFaceMetric {
    double area;       ///< 面积（mm²）
    double normal[3];  ///< 外法向（单位向量；退化面为全零）
    double center[3];  ///< 面积加权质心（零件系 mm）
    double extent[3];  ///< 该面自身包围盒的逐轴尺寸（mm）
} XnGpFaceMetric;

/// 取逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
XnStatus XnGpFaceMetrics(const XkTessParams* params,
                         const XkFace* faces, int32_t nFace,
                         XnGpFaceMetric* out);

/// 取体的面清单（两段式：先数后取）。
XnStatus XnGpFaceList(XkBody body, XkFace* faces, int32_t cap, int32_t* n);

/// 取得（或首次建立）本 XN 分区对应的 XK 会话与逻辑分区。
XnStatus XnGpBinding(XnPartition* part, XnArena* arena, XkSession* session,
                     XkPartition* xkPart);

namespace {

/// 毛坯坐标系 → XK 局部坐标系（`XkAxis3`）。
///
/// @param[in]  frame 毛坯坐标系。
/// @param[out] out   接收 XK 局部坐标系。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 坐标系的**任一分量非有限**（`NaN` / `±Inf`）。
/// @note **全零帧按世界坐标系处理**（文件头缺口 ⑤）：`{0}` 是现有调用方的
///       合法缺省，不是"要修正的坏值"。非零但不合法的轴向**原样传递**给 XK
///       （由 XK 判奇异并如实上抛），本层**不静默归一化**。
/// @note **非有限分量一律拒绝**（第三类浮点入参，D-94；rev4）：本函数把坐
///       标系**原样**转交给几何内核 ⇒ 非有限分量会**原样透传**⇒ 坐标系坏 ⇒
///       后续所有几何计算都建立在坏基座上 ⇒ **静默的错误几何**（D-98：漏报
///       = 过切）。**有限性 ≠ 合法性**：本判据只拦非有限值，不判正交性、不
///       判单位长（缺口 ⑤ 的待裁项不受本判据影响）。
XnStatus makeAxis3(const XnFrame& frame, XkAxis3* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!stockFrameFinite(frame)) {
        return XN_BAD_PARAM;                    // 非有限坐标系：不透传（rev4）
    }
    const bool zeroFrame = (frame.origin.x == 0.0 && frame.origin.y == 0.0 &&
                            frame.origin.z == 0.0 &&
                            frame.x.x == 0.0 && frame.x.y == 0.0 && frame.x.z == 0.0 &&
                            frame.y.x == 0.0 && frame.y.y == 0.0 && frame.y.z == 0.0 &&
                            frame.z.x == 0.0 && frame.z.y == 0.0 && frame.z.z == 0.0);
    if (zeroFrame) {
        out->origin.x = 0.0;
        out->origin.y = 0.0;
        out->origin.z = 0.0;
        out->x.x = 1.0; out->x.y = 0.0; out->x.z = 0.0;
        out->y.x = 0.0; out->y.y = 1.0; out->y.z = 0.0;
        out->z.x = 0.0; out->z.y = 0.0; out->z.z = 1.0;
        return XN_OK;
    }
    out->origin.x = frame.origin.x;
    out->origin.y = frame.origin.y;
    out->origin.z = frame.origin.z;
    out->x.x = frame.x.x; out->x.y = frame.x.y; out->x.z = frame.x.z;
    out->y.x = frame.y.x; out->y.y = frame.y.y; out->y.z = frame.y.z;
    out->z.x = frame.z.x; out->z.y = frame.z.y; out->z.z = frame.z.z;
    return XN_OK;
}

}  // namespace

/// 构造毛坯体（**不登记为 XN 实体**；盒/棒走解析体，实体/网格走解引用）。
///
/// @param[in]  part  所属 XN 分区（解引用实体/网格毛坯时需要）。
/// @param[in]  def   毛坯定义。
/// @param[out] out   接收 XK 体句柄。
/// @param[out] owned 接收"该体是否由本函数新建"（新建者由调用方释放）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 毛坯定义不自洽或类型不支持。
/// @note 盒/棒走**解析体**（`XkModel_MakeBox` / `XkModel_MakeCylinder`）而非
///       网格化：残料模型与 L9 仿真都直接消费体，做成解析体可省掉一次
///       "网格近似 → 体积误差"传导。
/// @note 实体/网格毛坯**不复制**几何：解引用既有体并交由调用方使用（所有权
///       仍在引用方，见 `XN/Core/XRef.h` 的"本桥不拥有外部实体的生命周期"）。
XnStatus XnGpMakeStockBody(XnPartition* part, const XnStock* def, XkBody* out,
                           bool* owned)
{
    if (part == nullptr || def == nullptr || out == nullptr || owned == nullptr) {
        return XN_BAD_PARAM;
    }
    *out = 0u;
    *owned = false;
    const XnStatus chk = XnStock_Validate(def, nullptr);
    if (chk != XN_OK) {
        return chk;                             // 毛坯不自洽：原因见校验入口
    }
    const int32_t typeRaw = sEnumRaw(def->type);      // **按位取值**（不读枚举值）
    if (typeRaw == XN_STOCK_BLOCK) {
        XkAxis3 frame;
        const XnStatus stAxis = makeAxis3(def->frame, &frame);
        if (stAxis != XN_OK) {
            return stAxis;                        // 非有限坐标系：不透传（rev4）
        }
        XkBody body = 0u;
        const XkStatus st = XkModel_MakeBox(&frame, def->size.x, def->size.y,
                                            def->size.z, &body);
        if (st != XK_OK) {
            return XnGpMapStatus(st);
        }
        *out = body;
        *owned = true;
        return XN_OK;
    }
    if (typeRaw == XN_STOCK_CYLINDER) {
        XkAxis3 frame;
        const XnStatus stAxis = makeAxis3(def->frame, &frame);
        if (stAxis != XN_OK) {
            return stAxis;                        // 非有限坐标系：不透传（rev4）
        }
        XkBody body = 0u;
        const XkStatus st = XkModel_MakeCylinder(&frame, def->size.x * 0.5,
                                                  def->size.z, &body);
        if (st != XK_OK) {
            return XnGpMapStatus(st);
        }
        *out = body;
        *owned = true;
        return XN_OK;
    }
    if (typeRaw == XN_STOCK_SOLID || typeRaw == XN_STOCK_MESH) {
        XnXRef sref;
        XkBody body = 0u;
        const XnStatus st = XnGpResolveBody(part, def->solid, &sref, &body);
        if (st != XN_OK) {
            return st;
        }
        *out = body;
        *owned = false;
        return XN_OK;
    }
    return XN_BAD_PARAM;                        // XN_STOCK_NONE：无毛坯体可言
}

#endif  // XN_HAVE_XK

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
// **`+Inf` 的处理**（rev4，W85）：`!(x > 0.0)` 对 **`+Inf` 不命中**（`Inf >
// 0.0` 为真 ⇒ 取反为假）⇒ **无限大的毛坯尺寸会通过校验**（`NaN` 反而被拦下）
// ⇒ 故在既有判据**之后**另立**有限性**判据（`!isfinite`）⇒ 非有限 ⇒
// `XN_BAD_PARAM`；既有判据与错误码**一字不动**（D-102 ①）。
//
// 接上 XK 后要做的事：对实体/网格毛坯追加**包围盒体积 > 0** 的判定（须 XK 的
// 包围盒查询）；其余判据不变。
XnStatus XnStock_Validate(const XnStock* def, XnPrepFault* fault)
{
    if (def == nullptr) {
        return XN_BAD_PARAM;                    // 空指针：无原因可写，不动出参
    }
    switch (sEnumRaw(def->type)) {                   // **按位取值**（不读枚举值）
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
        // **非有限尺寸的拒绝**（第三类浮点入参，D-94；rev4）：既有判据
        // `!(x > 0.0)` 拒 `NaN` 与 `≤ 0`，但 **`+Inf` 通过**（`Inf > 0.0` 为
        // 真）⇒ 无限大的毛坯被原样放行 ⇒ 后续建体得到无界包围盒 ⇒ 加工区域
        // 无界 ⇒ **过切**（D-98：漏报 = 过切）。本判据**置于既有守卫之后**
        // （D-102 ①：既有守卫的判据与错误码**一律不动**）⇒ `NaN` 与非正值仍
        // 报 `XN_PREP_FAULT`，**新增覆盖**的 `±Inf` 报 `XN_BAD_PARAM`。
        // **不改写 `*fault`**（与空指针路径同处置：无原因可写 ⇒ 不动出参）。
        if (!isfinite(def->size.x) || !isfinite(def->size.y) ||
            !isfinite(def->size.z)) {
            return XN_BAD_PARAM;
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
// **降级点（未链接几何内核时）**：体构造须 XK 的解析体 / 网格化算子（BLOCK/
// CYLINDER 走解析体，SOLID/MESH 走解引用）。参数与句柄校验**已真实实现**——它们
// 与几何无关，落地即拦掉"句柄悬空"与"跨分区引用"。
//
// **链接几何内核后**：按 `type` 分派——BLOCK/CYLINDER 由 `frame`/`size` 构造
// 解析体，SOLID/MESH 解引用 `def->solid`；产物登记为**外部引用**
// （`XN/Core/XRef.h` 的 `XnBody_Attach`），携带 XK 会话/分区号 ⇒ 后续的容差
// 查询（`XnPrep_AskTol`）能解回同一个 XK 分区的生效容差。
//
// **失败路径不改写 `*out`**（AGENTS.md §3.3）。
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
    // 毛坯坐标系的**非有限**拒绝（第三类浮点入参，D-94；rev4）：`frame` 经
    // `makeAxis3` **原样**转交几何内核（缺口 ⑤：不静默归一化）⇒ 非有限分量
    // 会**原样透传**⇒ 坐标系坏 ⇒ 后续所有几何计算都建立在坏基座上 ⇒
    // **静默的错误几何**（D-98：漏报 = 过切）。**置于任何落笔之前** ⇒ 失败
    // 时句柄出参逐字节未改写；**置于诚实桩之前** ⇒ 与几何内核在否**无关**
    // （出厂构型 `-DXN_WITH_XK=OFF` 也受保护）。`makeAxis3` 内部另有同判据
    // 作纵深防御（防止将来新增调用点绕过本入口）。
    if (!stockFrameFinite(def->frame)) {
        return XN_BAD_PARAM;
    }
    const int32_t typeRaw = sEnumRaw(def->type);      // **按位取值**（不读枚举值）
    if (typeRaw == XN_STOCK_MESH || typeRaw == XN_STOCK_SOLID) {
        // 句柄在位性（世代号非零）与分区归属是**纯值**判据，不依赖几何。
        if (!XnHandle_Valid(def->solid)) {
            return XN_STALE_HANDLE;
        }
        if (XN_HANDLE_PARTITION(def->solid) != part) {
            return XN_WRONG_PARTITION;
        }
    }
#ifndef XN_HAVE_XK
    return kHonestStub;                         // 缺 XK 的体构造算子
#else
    // ① 解析分区
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    // ② 取本分区的 XK 会话 / 逻辑分区（首次调用时建立并登记绑定）
    XkSession session = 0u;
    XkPartition xkPart = 0u;
    st = XnGpBinding(partObj, arena, &session, &xkPart);
    if (st != XN_OK) {
        return st;
    }
    // ③ 构造（或解引用）毛坯体
    XkBody body = 0u;
    bool owned = false;
    st = XnGpMakeStockBody(partObj, def, &body, &owned);
    if (st != XN_OK) {
        return st;
    }
    // ④ 登记为外部引用（携带 XK 会话/分区 ⇒ 容差可解回）
    XnXRef ref;
    ref.structSize  = static_cast<int32_t>(sizeof(XnXRef));
    ref.kind        = (typeRaw == XN_STOCK_MESH) ? XN_XREF_MESH : XN_XREF_BODY;
    ref.xkHandle    = static_cast<uint64_t>(body);
    ref.xkSession   = static_cast<uint32_t>(session);
    ref.xkPartition = static_cast<uint32_t>(xkPart);
    XnHandle handle = XN_HANDLE_NULL;
    st = XnBody_Attach(partObj, &ref, &handle);
    if (st != XN_OK) {
        if (owned) {
            (void)XkBody_Delete(body);         // 登记失败 ⇒ 释放本函数新建的体
        }
        return st;
    }
    *out = handle;
    return XN_OK;
#endif
}

// ── 逐面余量分配（两段式）───────────────────────────────────────────────────
//
// **降级点（未链接几何内核时）**：面域下标与**面面积**（权重归一的分母 `Σw_i`
// 靠面面积加权）与**外法向**（方向余量的分解依据）都来自几何 ⇒ 整体降级。
// **选项自洽性校验已真实实现**。
//
// **链接几何内核后的算法**（《04 篇》§5.2）：
//   ① 逐面面积与外法向：面积取 **XK 单面离散**的三角面积和；外法向取**面积
//      加权**的三角法向平均（XK 的三角绕向即外法向）。
//   ② 总余量 Δ：零件包围盒与毛坯体包围盒的**逐轴间隙**（负 = 越界）。
//   ③ 逐面方向余量 Δ_face：取该面外法向的**主轴**，用该轴的间隙。
//   ④ 权重 w_face：调用方给了 `faceWeight` 就用它，否则用**面面积**；
//      权重索引域取**参与面列表序**（文件头缺口 ④ 的就地裁定）。
//   ⑤ `δ_face = Δ_face · w_face / Σw_i`；`θ_min = atan(δ_face / R_eff)`（度）。
//   ⑥ 余量小于 `A_p_min` 的面以 `XnFaceAllow.unlayerable` **逐面**标记并照常
//      返回；**整体**不可分层（总余量为 0）才走 `XN_PREP_TOO_FINE`。
//
// **失败契约**（《17 篇》§3.1 主表）：除 `XN_OVERFLOW` 外的一切失败**不写**
// `*n` 与 `buf`；**判码在前、读 `*n` 在后**。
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
    // 选项浮点的**非有限**拒绝（第三类浮点入参，D-94；rev4）：
    //   ① `toolREff` 是 `θ_min` 的分母 ⇒ `NaN` ⇒ `thetaMin = NaN` ⇒ 静默的
    //      错误几何；既有判据 `toolREff <= 0.0` **漏放 `NaN`**（比较恒假）。
    //   ② `apMin` / `tSurface` 以「`<= 0` 取默认」的**隐式换值**语义消费 ⇒
    //      `NaN` 会被**静默换成缺省** ⇒ 违反 AGENTS.md §3.3「不自动修正」。
    //   ③ `faceWeight` 的 `±Inf` 让归一分母变 `Inf` ⇒ `faceAllow = NaN`。
    // **置于既有守卫之后**（D-102 ①：既有守卫的判据与错误码**一律不动**）⇒
    // `toolREff <= 0` 仍报 `XN_BAD_PARAM`，**新增覆盖**的 `NaN` / `±Inf` 同样
    // 报 `XN_BAD_PARAM`（同一失败码，不新增码）。
    if (!isfinite(opts->toolREff) || !isfinite(opts->apMin) ||
        !isfinite(opts->tSurface)) {
        return XN_BAD_PARAM;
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
#ifndef XN_HAVE_XK
    (void)geomSet;
    return kHonestStub;                         // 缺 XK 的面域/面面积与 L5 毛坯模型
#else
    // ① 解析分区
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    // ② 毛坯模型引用（总余量 Δ 的来源；0 ⇒ 无来源，文件头缺口 ⑥）
    if (!XnHandle_Valid(opts->stock)) {
        return XN_BAD_PARAM;                    // 无毛坯模型 ⇒ 总余量无来源
    }
    XnXRef stockRef;
    XkBody stockBody = 0u;
    st = XnGpResolveBody(partObj, opts->stock, &stockRef, &stockBody);
    if (st != XN_OK) {
        return st;
    }
    // ③ 几何集合 ⇒ 零件体（面域与容差的来源）
    XnGeomSet view;
    view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
    st = XnGeomSet_Ask(geomSet, &view);
    if (st != XN_OK) {
        return st;
    }
    XnXRef partRef;
    XkBody partBody = 0u;
    st = XnGpResolveBody(partObj, view.body, &partRef, &partBody);
    if (st != XN_OK) {
        return st;
    }
    double tolEff = 0.0;
    st = XnGpTolEff(&partRef, &tolEff);
    if (st != XN_OK) {
        return st;
    }
    // ④ 面清单
    int32_t nFaceTotal = 0;
    st = XnGpFaceList(partBody, nullptr, 0, &nFaceTotal);
    if (st != XN_OK) {
        return st;
    }
    if (nFaceTotal <= 0) {
        return XN_PREP_FAULT;                   // 零件没有面 ⇒ 无从分配余量
    }
    // ⑤ 逐面度量（真实几何：面积 + 外法向）
    XkTessParams params;
    st = XnGpTessParams(partBody, &params);
    if (st != XN_OK) {
        return st;
    }
    XkFace* faces = nullptr;
    XnArena* owned = nullptr;
    const XnStatus stScratch = XnArena_Create(&owned, nullptr);
    if (stScratch != XN_OK) {
        return stScratch;
    }
    XnArena* scratch = owned;
    st = XN_ARENA_NEW(scratch, XkFace, nFaceTotal, &faces);
    if (st == XN_OK) {
        int32_t nGot = 0;
        st = XnGpFaceList(partBody, faces, nFaceTotal, &nGot);
        if (st == XN_OK && nGot != nFaceTotal) {
            st = XN_PREP_FAULT;                 // 面数与清单不一致：如实拒答
        }
    }
    XnGpFaceMetric* metric = nullptr;
    if (st == XN_OK) {
        st = XN_ARENA_NEW(scratch, XnGpFaceMetric, nFaceTotal, &metric);
    }
    if (st == XN_OK) {
        st = XnGpFaceMetrics(&params, faces, nFaceTotal, metric);
    }
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;
    }
    // ⑥ 包围盒 ⇒ 逐轴间隙（总余量 Δ 的分解）
    XkBBox partBox;
    partBox.valid = 0;
    XkBBox stockBox;
    stockBox.valid = 0;
    st = XnGpMapStatus(XkBody_BBox(partBody, &partBox));
    if (st == XN_OK) {
        st = XnGpMapStatus(XkBody_BBox(stockBody, &stockBox));
    }
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;
    }
    if (partBox.valid == 0 || stockBox.valid == 0) {
        XnArena_Destroy(owned);
        return XN_PREP_FAULT;
    }
    double axisGap[3];
    {
        const double pMin[3] = {partBox.min.x, partBox.min.y, partBox.min.z};
        const double pMax[3] = {partBox.max.x, partBox.max.y, partBox.max.z};
        const double sMin[3] = {stockBox.min.x, stockBox.min.y, stockBox.min.z};
        const double sMax[3] = {stockBox.max.x, stockBox.max.y, stockBox.max.z};
        for (int32_t a = 0; a < 3; ++a) {
            const double lo = sMin[a] - pMin[a];
            const double hi = sMax[a] - pMax[a];
            axisGap[a] = (lo < hi) ? lo : hi;   // 该轴的可用余量（负 = 越界）
        }
    }
    // ⑦ 参与面列表
    int32_t nPart = 0;
    if (opts->nFaces > 0) {
        nPart = opts->nFaces;
    } else {
        nPart = nFaceTotal;
    }
    if (nPart > nFaceTotal) {
        XnArena_Destroy(owned);
        return XN_BAD_PARAM;                    // 参与面下标越界
    }
    // ⑧ 权重与归一分母
    double wSum = 0.0;
    for (int32_t i = 0; i < nPart; ++i) {
        const int32_t f = (opts->nFaces > 0) ? opts->faces[i] : i;
        if (f < 0 || f >= nFaceTotal) {
            XnArena_Destroy(owned);
            return XN_BAD_PARAM;                // 面下标越界
        }
        double w = 0.0;
        if (opts->nFaceWeight > 0) {
            w = opts->faceWeight[i];            // 参与面列表序（缺口 ④）
        } else {
            w = metric[f].area;                 // 默认权重 = 面面积
        }
        if (!(w >= 0.0)) {
            XnArena_Destroy(owned);
            return XN_BAD_PARAM;                // 负权重 / NaN
        }
        // 权重的**非有限**拒绝（第三类浮点入参，D-94；rev4）：既有判据
        // `!(w >= 0.0)` 拒负值与 `NaN`，但 **`+Inf` 通过**（`Inf >= 0.0` 为真）
        // ⇒ 归一分母 `Σw_i` 变 `Inf` ⇒ `faceAllow = Δ · w / Σw_i = NaN` ⇒ 静默
        // 的错误几何（D-98：漏报 = 过切）。**置于既有守卫之后**，既有判据与
        // 错误码**一字不动**（D-102 ①）。
        if (!isfinite(w)) {
            XnArena_Destroy(owned);
            return XN_BAD_PARAM;                // +Inf 权重（rev4 新增覆盖）
        }
        wSum += w;
    }
    if (!(wSum > 0.0)) {
        XnArena_Destroy(owned);
        return XN_BAD_PARAM;                    // 权重全零 ⇒ 归一化无意义
    }
    // ⑨ 容量检查（两段式：溢出必须写需求数）
    if (nPart > cap) {
        *n = nPart;                             // 溢出必须写需求数
        XnArena_Destroy(owned);
        return XN_OVERFLOW;
    }
    // ⑩ 逐面分配
    const double apMin = (opts->apMin > 0.0) ? opts->apMin : kDefaultApMin;
    // 表面质量公差：面余量若**小于**表面质量公差，则"留出来的材料"与"表面
    // 粗糙度"不可分辨 ⇒ 该面同样**不可分层**（与 A_p_min 同类判据，取更严者）。
    const double tSurface = (opts->tSurface > 0.0) ? opts->tSurface : 0.0;
    for (int32_t i = 0; i < nPart; ++i) {
        const int32_t f = (opts->nFaces > 0) ? opts->faces[i] : i;
        double w = 0.0;
        if (opts->nFaceWeight > 0) {
            w = opts->faceWeight[i];
        } else {
            w = metric[f].area;
        }
        // 该面外法向的主轴 ⇒ 方向余量
        const double nx = metric[f].normal[0];
        const double ny = metric[f].normal[1];
        const double nz = metric[f].normal[2];
        int32_t axis = 0;
        double best = fabs(nx);
        if (fabs(ny) > best) {
            best = fabs(ny);
            axis = 1;
        }
        if (fabs(nz) > best) {
            best = fabs(nz);
            axis = 2;
        }
        double delta = axisGap[axis];
        if (delta < 0.0) {
            delta = 0.0;                         // 越界方向无余量（不报负值）
        }
        const double faceAllow = delta * w / wSum;
        // 经**类型可辨**的指针写回（`buf[i].field` 的数组下标会打断成员访问链，
        // 归属推不出时按**名字级**判定 ⇒ 会把别的结构的同名字段也算成读过）。
        XnFaceAllow* out = &buf[i];
        out->face        = f;
        out->unlayerable = ((faceAllow < apMin) ||
                            (tSurface > 0.0 && faceAllow < tSurface)) ? 1 : 0;
        out->total       = delta;
        out->faceAllow   = faceAllow;
        out->thetaMin    = atan(faceAllow / opts->toolREff) * (180.0 / kPi);
        out->tolEff      = tolEff;
    }
    *n = nPart;
    XnArena_Destroy(owned);
    return XN_OK;
#endif
}

// ── 校核棒料装夹方案是否成立 ────────────────────────────────────────────────
//
// **降级点（未链接几何内核时）**：判据①（棒料直径 ≥ 零件最大截面外接圆直径）
// 需要**零件**的最大截面外接圆直径 ⇒ 须 XK 的面遍历与截面计算。
//
// **为何不提前给判据②的结论**：判据②（偏心量 > `t_chuck`）只用标量，本可
// 脱离 XK 判定，但 `XN/GeomPrep/Stock.h:34-38` 把本入口整体列入降级清单——
// **遵契约**，见文件头缺口 ③。
//
// **链接几何内核后**：求零件的**最大截面外接圆直径上界**（横向包围盒对角线，
// 文件头缺口 ⑦）→ 两条判据取"或"：① 棒料直径 < 该直径；② 偏心量 > `t_chuck`。
// 任一成立即 `fits = 0` + `fault = XN_PREPFAULT_STOCK_SMALL`，**返回 `XN_OK`**
// （成功的判定结论，不是执行失败）。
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
    // 夹持参数的**非有限**拒绝（第三类浮点入参，D-94；rev4）：本入口把
    // `chuckDia` / `tChuck` / `eccentricity` 直接送进两条判据 ⇒ `NaN` 让比较
    // **恒为假**（D-88）⇒ `fits` 恒为 1 ⇒ **静默答"装得下"**（D-98：漏报 =
    // 过切）；`±Inf` 则让判据退化为恒真/恒假的无意义比较。**置于任何落笔之
    // 前** ⇒ 失败时 `*out` 逐字节未改写；**置于诚实桩之前** ⇒ 与几何内核在
    // 否**无关**。`chuckLen` / `jawWidth` 本入口**不读** ⇒ 不判（D-94 的
    // `NA` 口径，不做过度校验）。
    if (!barClampFitFinite(*clamp)) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)geomSet;
    return kHonestStub;                         // 缺 XK 的零件最大截面外接圆直径
#else
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSet view;
    view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
    st = XnGeomSet_Ask(geomSet, &view);
    if (st != XN_OK) {
        return st;
    }
    XnXRef partRef;
    XkBody partBody = 0u;
    st = XnGpResolveBody(partObj, view.body, &partRef, &partBody);
    if (st != XN_OK) {
        return st;
    }
    XkBBox box;
    box.valid = 0;
    st = XnGpMapStatus(XkBody_BBox(partBody, &box));
    if (st != XN_OK) {
        return st;
    }
    if (box.valid == 0) {
        return XN_PREP_FAULT;
    }
    // 横向（绕世界 Z 轴）包围盒对角线 = 最大截面外接圆直径的**上界**（缺口 ⑦）
    const double dx = box.max.x - box.min.x;
    const double dy = box.max.y - box.min.y;
    const double maxSectionDia = sqrt(dx * dx + dy * dy);
    const double barDia = clamp->chuckDia;
    const double ecc = clamp->eccentricity;
    const double tChuck = clamp->tChuck;
    int32_t fits = 1;
    if (barDia < maxSectionDia) {
        fits = 0;                               // 判据①：棒料装不下
    }
    if (ecc > tChuck) {
        fits = 0;                               // 判据②：夹头夹不住
    }
    out->fault       = (fits != 0) ? XN_PREPFAULT_OK : XN_PREPFAULT_STOCK_SMALL;
    out->fits        = fits;
    out->pad0        = 0;
    out->barDia      = barDia;
    out->maxSectionDia = maxSectionDia;
    out->eccentricity = ecc;
    out->tChuck      = tChuck;
    return XN_OK;
#endif
}

// ── 构造棒料夹持段实体 ──────────────────────────────────────────────────────
//
// **降级点（未链接几何内核时）**：夹持段是**刀路不可进入区**（车削策略读它限制
// Z 向起点，碰撞检查读它判断刀柄是否撞夹爪），其体构造须 XK 的 B-Rep 算子。
//
// `XN_CLAMP_NONE` 的处置是**契约明写**的分支（`XN/GeomPrep/Stock.h:218`）：
// 不建模夹持 ⇒ 失败。失败码用 `XN_PREP_FAULT`（原因分类
// `XN_PREPFAULT_STOCK_SMALL` 无出参通道），见文件头缺口 ②。
//
// **链接几何内核后**：按 `mode` 构造夹持段体（CHUCK / COLLET = 圆柱面、
// TAILSTOCK = 尾座端夹持段、SOFT = 软爪块），沿毛坯坐标系主轴摆放；产物登记
// 为外部引用。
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
    const int32_t modeRaw = sEnumRaw(clamp->mode);    // **按位取值**（不读枚举值）
    if (modeRaw == XN_CLAMP_NONE) {
        return XN_PREP_FAULT;                   // 不建模夹持（缺口 ②）
    }
    // 夹持参数与毛坯的**非有限**拒绝（第三类浮点入参，D-94；rev4）：本入口把
    // `chuckDia` / `chuckLen` / `jawWidth` / `overhang[0..1]` 直接交给几何算子，
    // 把 `frame` / `size.z` 交给 `makeAxis3` 与尾座偏移 ⇒ 非有限值会**原样透
    // 传**给几何内核（坐标系坏 ⇒ 坏基座 ⇒ 静默的错误几何；D-98：漏报 = 过切）。
    // **置于任何落笔之前** ⇒ 失败时句柄出参逐字节未改写；**置于诚实桩之前**
    // ⇒ 与几何内核在否**无关**。既有判据（`XN_CLAMP_NONE` ⇒ `XN_PREP_FAULT`）
    // **在前**，判据与错误码**一字不动**（D-102 ①）。
    if (!barClampBuildFinite(*clamp) || !stockFrameFinite(stock->frame) ||
        !isfinite(stock->size.z)) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)stock;
    return kHonestStub;                         // 缺 XK 的夹持段体构造
#else
    if (!(clamp->chuckDia > 0.0) || !(clamp->chuckLen > 0.0)) {
        return XN_BAD_PARAM;                    // 夹持段尺寸非法
    }
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    XkSession session = 0u;
    XkPartition xkPart = 0u;
    st = XnGpBinding(partObj, arena, &session, &xkPart);
    if (st != XN_OK) {
        return st;
    }
    // 夹持段沿毛坯坐标系主轴摆放：**主轴端**的卡盘/夹头落在毛坯起点**之前**
    // （双端余量 overhang[0]），**尾座端**落在毛坯末端**之后**（overhang[1]）
    // ——余量即"工件伸出夹持段之外的那一段长度"（《04 篇》§5.1 的棒料装夹）。
    XkAxis3 frame;
    const XnStatus stAxis = makeAxis3(stock->frame, &frame);
    if (stAxis != XN_OK) {
        return stAxis;                          // 非有限坐标系：不透传（rev4）
    }
    const double over0 = clamp->overhang[0];
    const double over1 = clamp->overhang[1];
    if (modeRaw == XN_CLAMP_TAILSTOCK) {
        const double len = stock->size.z;
        frame.origin.x += frame.z.x * (len + over1);
        frame.origin.y += frame.z.y * (len + over1);
        frame.origin.z += frame.z.z * (len + over1);
    } else {
        frame.origin.x -= frame.z.x * over0;
        frame.origin.y -= frame.z.y * over0;
        frame.origin.z -= frame.z.z * over0;
    }
    XkBody body = 0u;
    if (modeRaw == XN_CLAMP_SOFT) {
        // 软爪块：**卡爪宽度**即软爪块的横向尺寸（软爪是矩形块，宽度由
        // jawWidth 给定；夹持直径由 chuckDia 给定，轴向长度由 chuckLen 给定）
        const XkStatus stBox = XkModel_MakeBox(&frame, clamp->chuckDia,
                                                clamp->jawWidth, clamp->chuckLen,
                                                &body);
        if (stBox != XK_OK) {
            return XnGpMapStatus(stBox);
        }
    } else {
        // 卡盘 / 夹头 / 尾座：圆柱段
        const XkStatus stCyl = XkModel_MakeCylinder(&frame, clamp->chuckDia * 0.5,
                                                     clamp->chuckLen, &body);
        if (stCyl != XK_OK) {
            return XnGpMapStatus(stCyl);
        }
    }
    XnXRef ref;
    ref.structSize  = static_cast<int32_t>(sizeof(XnXRef));
    ref.kind        = XN_XREF_BODY;
    ref.xkHandle    = static_cast<uint64_t>(body);
    ref.xkSession   = static_cast<uint32_t>(session);
    ref.xkPartition = static_cast<uint32_t>(xkPart);
    XnHandle handle = XN_HANDLE_NULL;
    st = XnBody_Attach(partObj, &ref, &handle);
    if (st != XN_OK) {
        (void)XkBody_Delete(body);
        return st;
    }
    *out = handle;
    return XN_OK;
// ⚠️ `#pragma GCC diagnostic pop` 必须与 185 行的 `push` **在同一预处理分支内**
//    （push 在 `#ifdef XN_HAVE_XK` 块**内**）。若把 pop 放在块**外**，
//    则**未接 XK 的构型**下"push 被编译掉、pop 还在"
//    ⇒ clang 报 `pragma diagnostic pop could not pop, no matching push`
//    ⇒ **只有 clang 构型能发现**（gcc 容忍）。D-109 / D-111 记录。
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#endif  // XN_HAVE_XK
}
