/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Stock.h
 *  模块:   geomprep（L4 几何准备） / stock（毛坯构造、余量与棒料夹持）
 *  职责:   毛坯实体的构造与校验、逐面余量分配、棒料装夹可行性判定与夹持段建模
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **`XnStock` / `XnStockType` 的值定义在本头（L4 GeomPrep）**——毛坯的**值
 *      类型**必须与毛坯的**算法**同层：本层的入口按值读它的四个字段
 *      （`type` / `frame` / `size` / `solid`），值定义与算法分处两层时，L4 的
 *      实现只能向上 include L5 取布局 ⇒ **依赖方向倒置**（G4 门禁 D002 判红）。
 *      ⇒ 处置：**值定义下沉到本层**，L5 的 `Setup/Setup.h` 改为 include 本头
 *      （L5 → L4 是**向下**，合法）⇒ 毛坯在**工序建模**中的归属不变
 *      （`XnSetup.stock` 字段与其包围盒体积不变量仍在 L5）。
 *
 *      **为什么值类型归 L4 而不是 L5**：毛坯在 L5 是**一次装夹的属性**（工序树的
 *      载荷），在本层是**被校验、被构造、被分配余量、被判定装夹**的几何对象。
 *      **被算法消费的值类型必须与算法同层**，否则每个算法 TU 都得向上取布局
 *      （本仓此前只有 `src/GeomPrep/Stock.cpp` 一处，那正是 D002 那一条债）。
 *      L5 保有毛坯在工序树中的**归属**（`XnSetup.stock`），两者不冲突：
 *      **值类型在 L4，消费方在 L5**。
 *
 *      **本层的流水线编排面（`GeomPrep/Prep.h`）只用指针引用毛坯**，故在那里
 *      前置声明类型名（`typedef struct XnStock XnStock;`）——同名重复 typedef
 *      在 C11 与 C++ 中均合法。ABI 快照按**文件**记账不透明条目：前置声明与完整
 *      定义分处两个文件时两条并存 ⇒ 本波改前改后快照**逐字节相同**（G5 零漂移）。
 *
 *      **"过细特征"报 `XN_PREP_TOO_FINE` 而不是 `XN_MACH_NO_TOOL`**：余量分配时
 *      若某面的余量只能靠比 `R_eff` 更小的刀才做得出来，那是**几何准备阶段**的
 *      判据，与 `Tool.h` 的 `XnTool_CheckFeature` 同一归属；而"刀库里根本没有那把
 *      刀"才是机床段的 `XN_MACH_NO_TOOL`。两者的处置动作不同——前者改余量方案，
 *      后者换机床排刀，故码必须分开。
 *
 *      **棒料装夹必须在出刀路前拦下**（《04 篇》§5.1）：棒料直径小于零件最大截面
 *      外接圆，或中心偏心量超过夹持壁厚 `t_chuck`，都是**装夹方案不成立**，不是
 *      几何问题。若放过去，它会以策略失败的形式在几百秒后才暴露，且错误信息指向
 *      错误的层——这是本层存在的最硬的现实理由（五轴车铣复合）。
 *
 *      **`XN_HAVE_XK` 降级契约**：本头不 `#ifdef`，条件只约束实现。未链接 XK 时
 *      `XnStock_Build` / `XnStock_BuildClamp` / `XnStock_AskAllowance` /
 *      `XnStock_CheckBarFit` 返回 `XN_NOT_IMPLEMENTED`（Core 段、MILD 级）；
 *      `XnStock_Validate` 是纯值校验（只看 `XnStock` 的标量字段与包围盒），
 *      **完全不受影响**，可在无几何内核时照常做导入期拦截。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos
 *  导出:   XnStockType、XnStock、XnAllowOpts、XnFaceAllow、XnClampMode、
 *          XnBarClamp、XnBarFit、XnStock_Validate / _Build / _AskAllowance /
 *          _CheckBarFit / _BuildClamp
 *  不变量: 毛坯包围盒体积 > 0（与 `Setup.h` 不变量段同一条）；`size` 各分量 > 0；
 *          `XnFaceAllow.thetaMin` 与 `faceAllow`/`toolREff` 同源（同一三角关系）；
 *          棒料直径 >= 零件最大截面外接圆直径，否则判定为装不下
 *  线程:   partition-confined（`XnStock_Validate` 为 immutable 纯函数）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev3  W199：**`XnStock` / `XnStockType` 的值定义由 L5
 *                    `Setup/Setup.h` 下沉到本头（L4）**——毛坯的**值类型**
 *                    与毛坯的**算法**同层；L5 改为 include 本头（L5 → L4
 *                    向下，合法）⇒ `src/GeomPrep/Stock.cpp` 不再需要向上
 *                    include（G4 门禁 D002 消红）。**值布局与语义一字未改**
 *                    （`XnStock` 仍为 `type`/`frame`/`size`/`solid` 四字段、
 *                    `XnStockType` 五个枚举值逐值不变 ⇒ 零 ABI 漂移）。
 *      2026-10-20  rev2  W85：补**非有限浮点入参**的契约说明（**只改注释**，
 *                    零 ABI）：`XnStock_Validate` 的 `size`（`±Inf` 放行 ⇒
 *                    无限毛坯入库 ⇒ 过切）、`XnStock_Build` 的毛坯坐标系、
 *                    `XnStock_BuildClamp` 的夹持参数与毛坯坐标系/长度、
 *                    `XnStock_CheckBarFit` 的夹持判定参数、
 *                    `XnStock_AskAllowance` 的余量选项 ⇒ 非有限一律
 *                    `XN_BAD_PARAM`（既有判据与错误码**不变**）。
 *      2026-10-13  rev1  初版（阶段一：L4 几何准备契约冻结；`XnStock`/`XnStockType`
 *                    由 Setup.h 持有，本头以前置声明引用，避免 L4 → L5 向上依赖）
 *============================================================================*/
#ifndef XN_GEOMPREP_STOCK_H
#define XN_GEOMPREP_STOCK_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 毛坯类型 [STABLE]
typedef enum XnStockType {
    XN_STOCK_BLOCK    = 0,  ///< 长方体（最常见）
    XN_STOCK_CYLINDER = 1,  ///< 圆柱（棒料）
    XN_STOCK_MESH     = 2,  ///< 网格毛坯（扫描件 / 锻造件）
    XN_STOCK_SOLID    = 3,  ///< 实体毛坯（由 XK B-Rep 定义；精度最高）
    XN_STOCK_NONE     = 4   ///< 无毛坯（钣金 / 增材 / 线切割）
} XnStockType;

/// 毛坯 [EVOLVING]
typedef struct XnStock {
    XnStockType type;      ///< 类型
    XnFrame     frame;     ///< 毛坯坐标系（Box/Cylinder 的定位）
    XnVec3      size;      ///< 尺寸（mm：Box=长宽高；Cylinder=直径×直径×高）
    XnHandle    solid;     ///< 实体/网格毛坯句柄（type 为 SOLID/MESH 时有效）
} XnStock;

/// 余量分配选项（版本化）[EVOLVING]
typedef struct XnAllowOpts {
    int32_t        structSize;   ///< 必须为 `sizeof(XnAllowOpts)`；版本化打头
    int32_t        nFaceWeight;  ///< `faceWeight` 的元素数（0 = 等权）
    int32_t        nFaces;       ///< `faces` 的元素数（0 = 几何集全部面）
    int32_t        pad0;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double         toolREff;     ///< 刀具有效半径 R_eff（mm；> 0）
    double         apMin;        ///< 最小切深 A_p_min（mm；<= 0 = 取引擎默认）
    double         tSurface;     ///< 表面质量公差（mm；<= 0 = 取引擎默认）
    const int32_t* faces;        ///< 参与分配的面下标（借用视图，可空 = 全部面）
    const double*  faceWeight;   ///< 逐面重要性权重（借用视图，可空 = 等权）
    XnHandle       stock;        ///< 毛坯模型引用（0 = 由毛坯包围盒推得总余量）
} XnAllowOpts;

/// 逐面余量分配结果 [STABLE]
typedef struct XnFaceAllow {
    int32_t face;         ///< 面下标（几何集内下标域）
    int32_t unlayerable;  ///< 非 0 = 该面余量 < A_p_min，不可分层（颤振源）
    double  total;        ///< 该方向的总余量 Δ = 毛坯尺寸 − 零件尺寸（mm）
    double  faceAllow;    ///< 分配到该面的余量 δ_face（mm；按 `faceWeight` 加权）
    double  thetaMin;     ///< 最小可加工主轴倾角 atan(δ_face / R_eff)（度）
    double  tolEff;       ///< 判定所用有效容差（mm；复现性关键）
} XnFaceAllow;

/// 棒料夹持方式 [STABLE]
typedef enum XnClampMode {
    XN_CLAMP_CHUCK     = 0,  ///< 卡盘三爪（最常见；夹持段为圆柱面）
    XN_CLAMP_COLLET    = 1,  ///< 夹头/弹簧夹（精密小件；夹持段可带锥度）
    XN_CLAMP_TAILSTOCK = 2,  ///< 顶尖 + 尾座（长轴类；夹持段在尾座端）
    XN_CLAMP_SOFT      = 3,  ///< 软爪/夹持镶块（薄壁易变形件；须加大夹持壁厚）
    XN_CLAMP_NONE      = 4   ///< 不建模夹持（工件装第二主轴，或工艺要求固定装夹）
} XnClampMode;

/// 棒料夹持建模参数（版本化）[EVOLVING]
typedef struct XnBarClamp {
    int32_t     structSize;   ///< 必须为 `sizeof(XnBarClamp)`；版本化打头
    XnClampMode mode;         ///< 夹持方式
    int32_t     pad0;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double      chuckDia;     ///< 夹头/卡盘夹持直径（mm）
    double      chuckLen;     ///< 夹持段长度（mm）
    double      jawWidth;     ///< 卡爪宽度（mm）
    double      tChuck;       ///< 夹持壁厚 t_chuck（mm；中心偏心量的判据上限）
    double      overhang[2];  ///< 双端余量/悬伸长度（mm；索引 0 = 主轴端、1 = 尾座端）
    double      eccentricity; ///< 中心偏心量（mm；> `tChuck` 判为夹头夹不住）
} XnBarClamp;

/// 棒料装夹可行性结果 [STABLE]
typedef struct XnBarFit {
    int32_t    structSize;   ///< 必须为 `sizeof(XnBarFit)`；版本化打头
    XnPrepFault fault;       ///< 失败分类（装得下时为 `XN_PREPFAULT_OK`）
    int32_t    fits;         ///< 非 0 = 装得下
    int32_t    pad0;         ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    double     barDia;       ///< 棒料直径（mm）
    double     maxSectionDia;///< 零件最大截面外接圆直径（mm）
    double     eccentricity; ///< 实际中心偏心量（mm）
    double     tChuck;       ///< 允许偏心上限 t_chuck（mm）
} XnBarFit;

/**
 * @brief 校验毛坯定义的几何自洽性（纯值校验，不依赖几何内核）。[STABLE]
 * @param[in]  def   毛坯定义（`XnStock`，字段定义见**本头**）。
 * @param[out] fault 接收失败分类（可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `def` 为空指针；或盒/棒毛坯的 `size` 任一分量**非有限**
 *                   （`NaN` / `±Inf`）——`NaN` 与非正值仍由既有判据判
 *                   `XN_PREP_FAULT`（判据与错误码不变）。
 * @note 这是 `Setup.h` 不变量"毛坯包围盒体积 > 0"的**执行点**：把荒谬毛坯拦在
 *       导入期（毫秒级），而不是等到策略跑一半才以 `XN_STRAT_EMPTY_REGION` 暴露。
 * @note `XN_STOCK_NONE`（钣金/增材/线切割）恒通过——它没有包围盒可校验。
 * @note **非有限尺寸被拒**（`±Inf`）：既有判据 `!(x > 0.0)` 拒 `NaN` 与 `≤ 0`，
 *       但**放行 `+Inf`**（`Inf > 0.0` 为真）⇒ 无限大的毛坯会被原样放行 ⇒ 后续
 *       建体得到无界包围盒 ⇒ 加工区域无界 ⇒ **过切**。故另立有限性判据。
 * @note `XN_BAD_PARAM` 路径**不改写 `*fault`**（与空指针路径同处置：无原因可写
 *       ⇒ 不动出参）；`*fault` 仅在 `XN_PREP_FAULT` 时有意义。
 * @warning 本入口是 `immutable` 纯函数：可在任意分区、任意线程调用，不触碰实体表。
 */
XnStatus XnStock_Validate(const XnStock* def, XnPrepFault* fault);

/**
 * @brief 由毛坯定义构造毛坯实体。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  def   毛坯定义（`type` 为 BLOCK/CYLINDER 时由 `frame`/`size` 解析构造；
 *                    为 SOLID/MESH 时由 `def->solid` 解引用）。
 * @param[in]  arena Arena（构造过程中的临时体在其中分配）。
 * @param[out] out   接收毛坯体的外部引用句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、毛坯自洽性校验失败（原因见 `XnStock_Validate`），
 *                   或毛坯坐标系的任一分量**非有限**（`NaN` / `±Inf`）。
 * @retval XN_STALE_HANDLE `def->solid` 句柄悬空。
 * @retval XN_WRONG_PARTITION `def->solid` 属其它分区。
 * @retval XN_OOM Arena 配额不足。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**。
 * @note BLOCK/CYLINDER 走**解析体**而非网格化：残料模型（`XnStockModel_Create`）
 *       与 L9 仿真都直接消费体，做成解析体可省掉一次"网格近似 → 体积误差"传导。
 * @note **非有限毛坯坐标系被拒**：坐标系会**原样**转交几何内核 ⇒ 非有限分量会
 *       造成坏基座 ⇒ 静默的错误几何 ⇒ 一律 `XN_BAD_PARAM`（`XN_BAD_PARAM` 路径
 *       **不改写 `*out`**）。该拒绝**与是否链接 XK 无关**（参数合法性先于能力
 *       检查，与本层既有先例一致：空指针与 `structSize` 检查同样在降级之前）。
 */
XnStatus XnStock_Build(int32_t part, const XnStock* def, XnArena* arena,
                       XnHandle* out);

/**
 * @brief 逐面余量分配（两段式）。[STABLE]
 * @param[in]  part   所属分区号。
 * @param[in]  geomSet 几何集合句柄（提供面下标域与面面积）。
 * @param[in]  opts   分配选项（`opts->structSize` 必须为 `sizeof(XnAllowOpts)`）。
 * @param[out] buf    接收逐面余量（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap    `buf` 的容量（元素数）。
 * @param[out] n      接收面数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0`、`opts->toolREff <= 0`，或
 *                   `opts->toolREff` / `apMin` / `tSurface` 任一**非有限**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_PREP_TOO_FINE 存在余量小于 `A_p_min` 的面，无法按该方案分层加工。
 * @note **失败契约**（《17 篇》§3.1 主表）：除 `XN_OVERFLOW` 外的一切失败
 *       **必须不写** `*n` 与 `buf`；**判码在前、读 `*n` 在后**。
 * @note `XN_PREP_TOO_FINE` 与"不可分层"是**两件事**：前者整体失败，后者由
 *       `XnFaceAllow.unlayerable` **逐面**标记并照常返回——某一面余量太薄不该
 *       让整个余量方案失败，L11 可以据此把该层与相邻层合并（《04 篇》§2.2）。
 * @note 计算式见《04 篇》§5.2：`δ_face = Δ · w_face / Σw_i`，
 *       `θ_min = atan(δ_face / R_eff)`。
 */
XnStatus XnStock_AskAllowance(int32_t part, XnHandle geomSet,
                              const XnAllowOpts* opts, XnFaceAllow* buf,
                              int32_t cap, int32_t* n);

/**
 * @brief 校核棒料装夹方案是否成立。[STABLE]
 * @param[in]  part   所属分区号。
 * @param[in]  geomSet 几何集合句柄（提供零件最大截面外接圆直径）。
 * @param[in]  clamp  夹持建模参数（`clamp->structSize` 必须为 `sizeof(XnBarClamp)`）。
 * @param[out] out    接收可行性结果（`out->structSize` 必须为 `sizeof(XnBarFit)`）。
 * @return XnStatus 成功返回 `XN_OK`（含"装不下"：**判定成功但结论为否**）。
 * @retval XN_BAD_PARAM 空指针、`structSize` 不符，或 `clamp->chuckDia` /
 *                   `tChuck` / `eccentricity` 任一**非有限**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**。
 * @note 装不下时**不返回错误码**，而是 `XN_OK` + `out->fits = 0` +
 *       `out->fault = XN_PREPFAULT_STOCK_SMALL`：这是一个**成功的判定结论**，
 *       不是执行失败（对照 `Status.h` 对 `XN_SIM_GOUGE_FOUND` 的同类处置）。
 * @note 两条判据（《04 篇》§5.1）：① 棒料直径 < 零件最大截面外接圆直径；
 *       ② 中心偏心量 > `t_chuck`（夹头夹不住）。任一成立即 `fits = 0`。
 * @note **非有限夹持参数被拒**：`NaN` 让两条判据的比较**恒为假** ⇒ `fits` 恒为
 *       1 ⇒ 静默答"装得下"（漏报 ⇒ 过切方向的风险）⇒ 一律 `XN_BAD_PARAM`
 *       （该路径**不改写 `*out`**）。
 */
XnStatus XnStock_CheckBarFit(int32_t part, XnHandle geomSet,
                             const XnBarClamp* clamp, XnBarFit* out);

/**
 * @brief 构造棒料夹持段实体（供 L9 碰撞检查作夹具用）。[STABLE]
 * @param[in]  part   所属分区号。
 * @param[in]  stock  毛坯定义（提供棒料直径与坐标系）。
 * @param[in]  clamp  夹持建模参数（`XN_CLAMP_NONE` 时返回 `XN_PREPFAULT_STOCK_SMALL`）。
 * @param[in]  arena  Arena（夹持段实体在其中分配）。
 * @param[out] out    接收夹持段体的外部引用句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或夹持参数（`chuckDia` /
 *                   `chuckLen` / `jawWidth` / `overhang[0..1]`）与毛坯坐标系、
 *                   毛坯长度 `size.z` 任一**非有限**。
 * @retval XN_PREPFAULT_STOCK_SMALL 夹持方式为 `XN_CLAMP_NONE`（不建模夹持）。
 * @retval XN_OOM Arena 配额不足。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时的**降级返回**。
 * @note 夹持段是**刀路不可进入区**：车削策略读它来限制 Z 向起点，碰撞检查读它
 *       判断刀柄是否撞夹爪。建模它的收益来自五轴车铣复合——该场景下夹爪与
 *       刀尖轨迹的空间关系会直接决定一次撞刀。
 * @note **非有限入参被拒**：这些分量会被**原样**交给几何算子 ⇒ 非有限值会
 *       造成坏几何/坏基座 ⇒ 一律 `XN_BAD_PARAM`（该路径**不改写 `*out`**）；
 *       该拒绝**与是否链接 XK 无关**（参数合法性先于能力检查）。
 */
XnStatus XnStock_BuildClamp(int32_t part, const XnStock* stock,
                            const XnBarClamp* clamp, XnArena* arena,
                            XnHandle* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_GEOMPREP_STOCK_H */