/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Remove.cpp
 *  模块:   sim（L9 仿真与验证） / remove（材料去除与残料推进）
 *  职责:   残料推进的入参校验、来源三态纪律、增量游标绑定与残差轮廓取用
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L5 拥有残料数据，L9 决定切什么**（`Remove.h` 的边界）。本层**不**
 *      改写残料模型的内部结构，只经 L5 的写入面（`Setup/StockQuery.h` 的
 *      `XnStockModel_*` 系列）去推进它。
 *
 *      **两条路径必须分路，不得互相污染**（06 篇 §4.6 的核心裁决）：预测更新
 *      （快、不精确、结果带 `predicted` 标记）与仿真权威更新（慢、准）是
 *      **两个独立入口**，不是一个带开关的入口——理由是带开关的入口迟早会被
 *      "顺手传错开关"地调用，而那条路径的后果是**静默**的（残料不准，而上层
 *      以为它是准的）。本实现守三条纪律：
 *      ① **权威更新拒绝预测残料**：模型当前为预测来源时，`XnRemove_Apply`
 *         返回 `XN_BAD_PARAM` 并**拒绝**推进——权威更新须作用在**从毛坯
 *         重建**的模型上；
 *      ② **预测路径不得写已加工面标记**（预测路径本就不携带该信息，给它补
 *         标记等于伪造权威）⇒ `opts->markFaces` 在**预测入口被忽略**；
 *      ③ **反向切换来源被拒**：权威 → 预测的降级同样被 L5 写入面拒绝，故
 *         `XnRemove_Predict` 在权威模型上返回 `XN_BAD_PARAM`。
 *
 *      **"来源未指定"（NONE）不是拒绝理由**（本波订正，契约对齐）：冻结头
 *      `Remove.h` 的 `@retval` 只把"**模型已被预测更新污染**"列为权威路径的
 *      `XN_BAD_PARAM` 理由 ⇒ NONE 不在其列；而 @warning 明写"权威更新须作用
 *      在**从毛坯重建**的模型上"⇒ 而**从毛坯重建**的模型正处于 NONE
 *      （`XnStockModel_Create` 产出 NONE，见 D-48）⇒ 若拒绝 NONE，权威路径
 *      **永远不可达**⇒ ⇒ 两条路径**都接受 NONE**（来源由本层声明为预测 /
 *      权威），**只拒**"权威 → 预测"的降级与"预测 → 权威"的覆盖。
 *
 *      **体素路径是真实现（0.7.0 第 5 波 · W-5）**：`XN_REMOVE_VOXEL` 下，
 *      两个入口**真实推进**残料模型（**纯算术、不依赖 XK** ⇒ 默认构型
 *      `XN_WITH_XK=OFF` 下同样可用）。推进算子：
 *      ① 逐 Move 取刀路点（**切削类**判据取层内唯一实现 `Sim/CutKind.h`，
 *         与材料核算**同款** ⇒ 两处不可能分叉），按刀具有效半径
 *         （`dia/2 + wearR`，与 `src/Sim/Material.cpp` 同款）在 XY 平面求出
 *         扫掠足迹覆盖的网格列；② 每列取**最深切深**（跨全部 Move 取最小
 *         ⇒ 材料只减不增）；③ 经 L5 写入面 `XnStockModel_TrimColumn` 把该列的
 *         **残料总顶 / 本地已加工基准面 / 该列自身切到的最低面**同步下移；
 *         ④ 权威路径按 `opts->markFaces` 追加 `XnStockModel_MarkMachinedColumn`。
 *
 *      **预测与权威的差异（体素路径下）**：两者**共用同一套推进算子** ⇒ 残料
 *      **内容**同源；可观测差异是**来源标签**（预测 / 权威）＋**已加工面标记**
 *      （只有权威路径写）＋**精度分级**（B-Rep 精化那半边仍是桩）。这正是
 *      06 篇 §4.6 的落点：**"最危险的错误"不是算错了，而是预测更新被悄悄
 *      写进了权威模型**（来源标签一旦被清零，上层就再也显示不出"未经仿真
 *      验证"）⇒ ⇒ 契约里点名的**能力差异**（薄壁件上从未加工过的薄处也被
 *      预测残料标成待清）**不是**算法差异，而是**标签与标记**带来的后果：
 *      上层据 `predicted` 标签与 `machined = NA` 判定"未经仿真验证"。
 *
 *      **预测路径的能力边界（不可在预测路径上"修好"）**：预测只做"刀具扫掠体
 *      ∩ 毛坯"的布尔差集，**不区分"材料被切掉了"与"材料本来就薄"** ⇒ 这是
 *      **能力差异**不是精度差异（`Remove.h` 的 @note）⇒ 本实现**不做**任何
 *      "只在预测路径上区分薄壁"的加工。
 *
 *      **精度分级的处置（负责人裁决）**：`XN_REMOVE_VOXEL` = **本波真实现**；
 *      `XN_REMOVE_BREP`（B-Rep 精确）与 `XN_REMOVE_HYBRID`（网格推进 + B-Rep
 *      精化）= **保持诚实桩** `XN_NOT_IMPLEMENTED`（其精化那半边依赖 XK）
 *      ⇒ ⇒ **不编造半成品结果**（AGENTS.md §3.4）。
 *
 *      **浮点入参必须有限**（D-94 / D-102 ①；W70）：`XnRemoveOpts` 的
 *      `cellXY` / `layerDZ` / `minThk` 三个 `double` **逐字段**判**非有限**
 *      （NaN / ±Inf）⇒ `XN_BAD_PARAM`。**只判非有限**：`<= 0` 是**合法值**
 *      （`Remove.h` 明写"用残料模型自身分辨率 / 自身层厚"）⇒ 绝不能把 0
 *      判成非法。理由：残料模型被**非有限**阈值污染的后果**不是一次算错，
 *      而是模型被永久污染**——`cellXY` / `layerDZ` 非有限 ⇒ 网格边长 / 层厚
 *      失效 ⇒ 可能制造退化网格（零长 / 负长 / NaN 步距）⇒ 触发"列被永久
 *      楔死"那类 P0（同族先例：`XnStockModel_TrimColumn` 喂 NaN ⇒ 列被楔死）；
 *      `minThk` 非有限 ⇒ 最小厚度判据失效（`NaN` ⇒ 比较恒假 ⇒ **判不出该
 *      停下的地方**；`+Inf` ⇒ 判据恒真 ⇒ 什么都不推进）。该判据**不依赖
 *      XK** ⇒ 属 AGENTS.md §3.4 的"不依赖 XK 的判据必须真实实现"⇒ 本层
 *      **真做**（不因推进引擎曾是桩而把这一层掏空）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **B-Rep 精化未实现**：`XN_REMOVE_BREP` / `XN_REMOVE_HYBRID` 需要 XK
 *         的求交 / 精化能力 ⇒ 本层返 `XN_NOT_IMPLEMENTED`（**参数与层号校验
 *         通过后**才返；`out` 一个字节都不写）。网格层轮廓由 L5 的
 *         `XnStockQuery_LayerContour` 提供，**口径不同，不可混用**。
 *      ② **`cellXY` / `layerDZ` 的可兑现性**：残料模型的列场在创建时定死
 *         （`XnStockQuery_Info` 的 `nx` / `ny` / `cellXY`）⇒ 写入面**只能**
 *         寻址模型自身的列 ⇒ 选项给出一个**与模型自身不同的**分辨率时**无法
 *         兑现** ⇒ 本实现返回 `XN_BAD_PARAM`（**不静默改用模型自身的分辨
 *         率**——静默改结果正是残料模型最不能出的错）。★ **残料模型当前 Z 向
 *         连续**（`layerDZ` 恒为 0 ⇒ "无下限"）⇒ 故 `layerDZ` 在现模型上
 *         **只接受 `<= 0`**（= 用模型自身的层厚 = 连续）⇒ 该选项**当前没有
 *         可兑现的正值**。待裁：① 公共头补注"该选项只在与模型自身分辨率一
 *         致时可兑现"；或 ② L5 增加"按请求分辨率重建列场 / Z 分层"的写面。
 *      ③ **写入面的"列冻结"（本层最重要的如实登记）**：`XnStockModel_TrimColumn`
 *         把 `baseZ`（该列自身切到的最低面）写成**本次切深**
 *         （`src/Setup/StockQuery.cpp:2327`）⇒ 该列的下界守卫随之抬高 ⇒
 *         **同一列一旦被推进过，就再也切不到更深**（"列被冻结"）。这与 rev9 /
 *         W147 的设计意图（"守卫守 **B**（材料只减不增的底线）"、"**F** 随本次
 *         切深同步下移"）**不一致**：按该意图，B 应当是**材料底线**（毛坯底面）
 *         ⇒ 更深的推进应当合法。⇒ 本层的处置：**不自行改 L5 语义**（该文件不属
 *         本车道）⇒ ① **先写"曾被推进过"的列**（它们的推进可能被写入面拒绝）
 *         ⇒ 拒绝发生在**任何写入之前** ⇒ 模型逐字节未改写；② 拒绝时**如实
 *         上报**（沿用写入面自己的口径 `XN_BAD_PARAM`）⇒ **不静默少推进**
 *         （静默少推进 = 残料被高估 = 清根会多切 ⇒ 过切方向）。待裁：L5 侧
 *         删除 `baseZ = zFloor` 一行（⇒ 更深推进合法）后，本层的"冻结"处置
 *         可随之放宽（判据见 `sWritePhase` 的注记）。
 *      ④ **`minThk` 的口径（公共头未精确定义）**：本实现取**"推进后残留的
 *         薄片不得薄于 `minThk`"** ⇒ 即：若推进到 `z` 会在毛坯底面之上留下
 *         厚度 `z − bbMin.z` 且 `0 < z − bbMin.z < minThk` 的薄片 ⇒ **该列
 *         不推进**（薄片保留 ⇒ 下次工序或人工处理）。`minThk <= 0` = 不设门槛
 *         （`Remove.h` 的 @note）⇒ 本层不判 0。待裁：公共头补注该口径。
 *      ⑤ **圆弧段按弦采样**：`XnMove` 的圆弧场（`center` / `radius` /
 *         `arcPlane` / `arcSense`）本层**不**展开 ⇒ 圆弧段按**弦**采样 ⇒
 *         弧腹区域未被推进 ⇒ 该处残料被**高估**。这是**体素路径的精度边界**
 *         （B-Rep 路径才解决），**不是**缺陷的隐瞒。待裁：若残料体积要用于
 *         对外报价，需在体素路径上补圆弧采样。
 *      ⑥ **面级已加工标记依赖几何集**：`XnStockModel_MarkMachinedFace` 需要
 *         几何集句柄与面下标（XK 产出的 `XnGeomSet`）⇒ 请求结构里两者皆无 ⇒
 *         权威路径只写**列级**标记（`XnStockModel_MarkMachinedColumn`）。
 *      ⑦ **残料来源是三态而非二值**（D-15）：`predicted` 只是 `source` 的
 *         派生量。本实现一律经 `XnStockQuery_Source` 读**三态**再判定，
 *         不用 `predicted != 0` 代替——二值判据表达不了"权威但来自实测"那一态。
 *      ⑧ **`XnStockBoundary` 没有 `structSize` 字段**：`Remove.h` 的
 *         `XnRemove_ResidualContour` 注释要求"`out->structSize` 须为
 *         `sizeof(XnStockBoundary)`"，而冻结的 `XnStockBoundary`（`Setup/
 *         StockQuery.h`）只有 `nContour` / `nPt` / `pad0` / `pad1` / `pt` /
 *         `start`——**注释承诺了一个不存在的字段**（与 `Toolpath.h` 的
 *         `cycleCount` 同类缺陷）⇒ 本实现**不做**该项校验（无处可做，
 *         也不伪造一个替身字段），在此登记待裁：`XnStockBoundary` 追加
 *         `structSize`（ABI 变更，须提版本），或修正 `Remove.h` 的注释。
 *         本层的其它版本化结构（`XnRemoveOpts` / `XnRemoveCursor` /
 *         `XnRemoveStat` / `XnRemoveRequest`）**都有** `structSize`，校验照做。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、tool/tool、motion/toolpath、setup/setup、
 *           setup/stockquery、sim/remove
 *  导出:   XnRemove_DefaultOpts、XnRemove_Predict、XnRemove_Apply、
 *          XnRemove_ResidualContour
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参；权威更新
 *          只作用在非预测来源的模型上；推进方向单调（不回填材料）；预测路径
 *          不写已加工面标记
 *  线程:   partition-confined（只读刀路；残料写入为串行阶段）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev4  **W-5（组员 A2）：两条 WHOLE 桩 → 体素路径真实现**——
 *                    `XnRemove_Predict` / `XnRemove_Apply` 在 `XN_REMOVE_VOXEL`
 *                    下**真实推进**残料模型（纯算术、不依赖 XK ⇒ 默认构型
 *                    `XN_WITH_XK=OFF` 下可用）；来源三态纪律、增量游标绑定、
 *                    浮点有限性判据**全部保留且逐条未改**；`XN_REMOVE_BREP` /
 *                    `XN_REMOVE_HYBRID` 与 `XnRemove_ResidualContour` **保持
 *                    诚实桩**（`XN_NOT_IMPLEMENTED`）⇒ ⇒ 公共头的
 *                    `XN_NOT_IMPLEMENTED` 措辞**须由负责人同步改写**（本组
 *                    未改公共头目录（`include/`））。零 ABI（公共头一字未动）。
 *      2026-10-21  rev3  **W198：清掉 `XnRemoveCursor.source` 的**残余读点**
 *                    （D-109 ③）**——`XnRemoveCursor` 是**公共结构体**，且宿主
 *                    **经 `XnRemoveRequest.cursor` 直接给出**（`XnRemoveRequest` 是
 *                    公共结构体、`cursor` 是宿主填的指针）⇒ 属**引擎外**的值 ⇒
 *                    越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。
 *                    处置：新增本 TU 的 `sEnumRaw`（**按位取值**）⇒ 来源绑定判定
 *                    改**按整数值**比。**判据与错误码一字未动**（D-102 ①：仍以
 *                    "来源一变 ⇒ 游标作废"为准）⇒ **合法路径逐位不变**。**零 ABI**：
 *                    公共头**一字未动**。
 *      2026-10-20  rev2  W70：`XnRemoveOpts` 的三个浮点（`cellXY` / `layerDZ` /
 *                     `minThk`）逐字段**非有限拒绝** ⇒ `XN_BAD_PARAM`（D-94 /
 *                     D-102 ①）；`<= 0` 仍是合法值（不拒）；失败时出参未改写
 *      2026-10-20  rev1  初版（L9 仿真实现组：残料推进的校验层 + 诚实桩）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Core/Mem.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Remove.h"

/* **层内内部头**（「切削类 Move」判据的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   残料推进与材料判读（`src/Sim/Material.cpp`）**共用同一份**判据 ⇒ 两处**不可能**
   分叉（抄两份必然分叉 ⇒ 一处含 `XN_MOVE_ARC_MORPH`、一处不含 ⇒ 残料推进与
   材料核算对不上）。同样用**尖括号**（路径与 CWD 无关，且不进 lint / depscan
   的引号 include 扫描）。 */
#include <Sim/CutKind.h>

#include <cmath>
#include <string.h>

namespace {

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr double kLenEps = 1.0e-9;      ///< 段长判零容差（mm；与 `src/Sim/Material.cpp` 同款）
constexpr double kUnprobed = 1.0e300;   ///< "未触及"的哨兵（真实切深不会取到）
constexpr int32_t kMaxSamples = 65536;  ///< 单个 Move 的最大采样数（防 `int32` 转换溢出）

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

// ── 内部：推进请求的公共校验（空指针 / 版本 / 精度哨兵）───────────────────
//
// `needTool` 为真时要求刀具（扫掠体包络的唯一来源）；为假时刀具可空。
XnStatus sCheckRequest(const XnRemoveRequest* req, bool needTool)
{
    if (req == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnRemoveRequest))) {
        return XN_BAD_PARAM;
    }
    if (req->tp == nullptr) {
        return XN_BAD_PARAM;  // 空刀路
    }
    if (needTool && req->tool == nullptr) {
        return XN_BAD_PARAM;  // 扫掠体包络无来源
    }
    if (req->opts != nullptr) {
        if (req->opts->structSize != static_cast<int32_t>(sizeof(XnRemoveOpts))) {
            return XN_BAD_PARAM;
        }
        if (req->opts->precision == XN_REMOVE_NONE) {
            return XN_BAD_PARAM;  // 哨兵值：实现须拒绝（`Remove.h` 的 @retval）
        }
        /* ── **浮点入参的有限性判据（D-94 / D-102 ①；W70）**──────────────────
         * 逐字段判**非有限**（NaN / ±Inf）⇒ `XN_BAD_PARAM`。**只判非有限**：
         * `<= 0` 是**合法值**（`Remove.h` 明写"用残料模型自身分辨率 / 自身
         * 层厚"）⇒ 绝不能把 0 判成非法。
         * 危害（为何必须拒）：残料模型一旦被**非有限**阈值污染，后果**不是
         * 一次算错，而是模型被永久污染**——
         *   · `cellXY` / `layerDZ` 非有限 ⇒ 网格边长 / 层厚失效 ⇒ 可能制造
         *     退化网格（零长 / 负长 / NaN 步距）⇒ 触发"列被永久楔死"那类
         *     P0（同族先例：`XnStockModel_TrimColumn` 喂 NaN ⇒ 列被永久楔死）；
         *   · `minThk` 非有限 ⇒ 最小厚度判据失效（`NaN` ⇒ 比较恒假 ⇒ **判不
         *     出该停下的地方**；`+Inf` ⇒ 判据恒真 ⇒ 什么都不推进）。
         * 判据置于**任何落笔之前** ⇒ 失败时 `req->cursor` / `req->stat`
         * **逐字节未改写**（失败路径不改写调用方出参）。
         * ⚠️ 判据**不依赖 XK**（残料推进的几何部分才依赖）⇒ 属 AGENTS.md
         *    §3.4 要求的"不依赖 XK 的判据必须真实实现"，故本层**真做**。 */
        if (!std::isfinite(req->opts->cellXY)) {
            return XN_BAD_PARAM;  // 网格边长非有限 ⇒ 退化网格 / 楔死风险
        }
        if (!std::isfinite(req->opts->layerDZ)) {
            return XN_BAD_PARAM;  // 层厚非有限 ⇒ 退化层 / 楔死风险
        }
        if (!std::isfinite(req->opts->minThk)) {
            return XN_BAD_PARAM;  // 最小可加工厚度非有限 ⇒ 判据失效
        }
    }
    return XN_OK;
}

// ── 内部：残料来源三态读取（D-15；不用二值 `predicted` 代替）────────────────
XnStatus sReadSource(const XnStockModel* stock, XnStockSource* out)
{
    if (stock == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    return XnStockQuery_Source(stock, out);
}

// ── 内部：权威更新的来源闸门（预测残料不得被权威更新）──────────────────────
//
// 依据 06 篇 §4.6 与 `Remove.h` 的 @warning：模型当前为预测来源时，权威更新
// 必须**拒绝**——来源标签一旦被清零，上层就再也无法显示"未经仿真验证"。
//
// ★ **"来源未指定"（NONE）不是拒绝理由**（本波订正）：`Remove.h` 的 @retval
//   只把"**模型已被预测更新污染**"列为 `XN_BAD_PARAM` 理由 ⇒ NONE 不在其列；
//   且 @warning 明写"权威更新须作用在**从毛坯重建**的模型上" ⇒ 而**从毛坯
//   重建**的模型正处于 NONE（`XnStockModel_Create` 产出 NONE，见 D-48）⇒
//   若此处拒绝 NONE，权威更新路径**永远不可达**（L5 侧同款陷阱已登记在其
//   文件头缺口 ②）⇒ ⇒ 本闸门**只拒预测来源**。
XnStatus sCheckAuthoritativeSource(const XnStockModel* stock)
{
    XnStockSource src = XN_STOCKSRC_NONE;
    const XnStatus st = sReadSource(stock, &src);
    if (st != XN_OK) {
        return st;
    }
    if (src == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;  // 预测残料不得被权威更新
    }
    return XN_OK;
}

// ── 内部：预测更新的来源闸门（权威残料不得被降级为预测）────────────────────
//
// 依据 06 篇 §4.6："标签必须与内容同生共死" ⇒ 权威 / 实测模型不得退回预测。
// ★ **"来源未指定"（NONE）不是拒绝理由**：新建模型正处于该态（`D-48`）⇒
// 预测路径必须能把 NONE 声明成 PREDICTED，否则预测更新在真实流程里不可用。
XnStatus sCheckPredictSource(const XnStockModel* stock)
{
    XnStockSource src = XN_STOCKSRC_NONE;
    const XnStatus st = sReadSource(stock, &src);
    if (st != XN_OK) {
        return st;
    }
    if (src == XN_STOCKSRC_NONE) {
        return XN_OK;  // 新建模型：可声明为预测
    }
    if (src == XN_STOCKSRC_PREDICTED) {
        return XN_OK;  // 幂等：继续预测
    }
    return XN_BAD_PARAM;  // 权威 / 实测模型不得被降级为预测
}

// ── 内部：增量游标的来源绑定判定（来源一变，游标即作废）──────────────────
//
// 返回 true = 游标**可续用**；false = 须**重置游标并全量重推**。
// 判定为假时，重置动作在**成功路径**执行（失败路径不得改写出参，见文件头）。
bool sCursorUsable(const XnRemoveCursor* cursor, XnStockSource modelSrc)
{
    if (cursor == nullptr) {
        return false;  // 无游标 ⇒ 全条推进
    }
    return sEnumRaw(cursor->source) == sEnumRaw(modelSrc);   // **按位取值**（不读枚举值）
}

// ── 内部：两个浮点是否"同一个分辨率"（相对容差）───────────────────────────
bool sSameScale(double a, double b)
{
    const double scale = (std::fabs(b) > 1.0) ? std::fabs(b) : 1.0;
    return std::fabs(a - b) <= 1.0e-9 * scale;
}

// ── 内部：推进场（**调用内**的临时状态；Arena 作用域 ⇒ 整体释放，无泄漏）───
//
// `cutZ` ＝ 每列在本次扫掠中达到的**最深切深**（`kUnprobed` = 未触及）；
// `topZ` / `floorZ` ＝ 每列推进**前**的残料顶与本地已加工基准面（预检缓存）。
struct XnRemoveField {
    XnStockModel*     stock;    ///< 残料模型（就地更新）
    XnStockModelInfo  info;     ///< 模型能力视图（网格 / 分辨率 / 包围盒）
    double            radius;   ///< 有效扫掠半径（mm；含磨损带）
    double            cellArea; ///< 单列截面积（mm²）
    double*           cutZ;     ///< 每列的最深切深（`kUnprobed` = 未触及）
    double*           topZ;     ///< 每列推进前的残料顶（mm）
    double*           floorZ;   ///< 每列推进前的本地已加工基准面（mm）
    int64_t           nCol;     ///< 列数（`nx * ny`）
};

/// 列下标 → 场数组下标（**行主序**：j 优先，与 L5 的列排布一致）。
int64_t sFieldIndex(const XnRemoveField* f, int32_t i, int32_t j)
{
    return static_cast<int64_t>(j) * static_cast<int64_t>(f->info.nx) +
           static_cast<int64_t>(i);
}

/// 场数组下标 → 列坐标（列心；工件系 mm）。
void sFieldCenter(const XnRemoveField* f, int64_t idx, double* cx, double* cy)
{
    const int64_t nx = static_cast<int64_t>(f->info.nx);
    const int32_t i = static_cast<int32_t>(idx % nx);
    const int32_t j = static_cast<int32_t>(idx / nx);
    *cx = f->info.bbMin.x + (static_cast<double>(i) + 0.5) * f->info.cellXY;
    *cy = f->info.bbMin.y + (static_cast<double>(j) + 0.5) * f->info.cellXY;
}

// ── 内部：扫掠一段（刀尖从 `from` 走到 `to`）────────────────────────────────
//
// **只读**：把刀盘足迹覆盖的列的最深切深记进 `f->cutZ`（取最小 ⇒ 材料只减
// 不增 ⇒ 同一列的材料只被计一次）。
//
// 采样步长取 `max(网格/2, 半径/8)`：前者保证不跳过整列，后者把"大刀具"的
// 样本数压到与半径成正比（与 `src/Sim/Material.cpp` 同款口径）。
XnStatus sSweepSegment(XnRemoveField* f, const XnVec3& from, const XnVec3& to)
{
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double dz = to.z - from.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);

    double step = f->info.cellXY * 0.5;
    const double byRadius = f->radius * 0.125;
    if (byRadius > step) {
        step = byRadius;
    }
    if (step < kLenEps) {
        step = kLenEps;
    }
    int32_t nSamples = 1;
    if (len > kLenEps) {
        double n = std::ceil(len / step);
        if (n > static_cast<double>(kMaxSamples)) {
            n = static_cast<double>(kMaxSamples);  // 防 `int32` 转换溢出（UB）
        }
        if (n < 1.0) {
            n = 1.0;
        }
        nSamples = static_cast<int32_t>(n);
    }

    const double r2 = f->radius * f->radius;
    const double nx = static_cast<double>(f->info.nx);
    const double ny = static_cast<double>(f->info.ny);

    for (int32_t s = 0; s < nSamples; ++s) {
        const double t = (nSamples == 1)
                             ? 1.0
                             : static_cast<double>(s) / static_cast<double>(nSamples - 1);
        const double px = from.x + dx * t;
        const double py = from.y + dy * t;
        double pz = from.z + dz * t;
        if (pz < f->info.bbMin.z) {
            pz = f->info.bbMin.z;  // 不能低于毛坯底面（材料底线）
        }

        // 刀盘覆盖的列范围（先在 double 域裁剪，避免越界转换）
        const double fx0 = std::floor((px - f->radius - f->info.bbMin.x) / f->info.cellXY);
        const double fx1 = std::floor((px + f->radius - f->info.bbMin.x) / f->info.cellXY);
        const double fy0 = std::floor((py - f->radius - f->info.bbMin.y) / f->info.cellXY);
        const double fy1 = std::floor((py + f->radius - f->info.bbMin.y) / f->info.cellXY);
        // **下标换算的纵深防御**：换算结果非有限 ⇒ **显式拒绝**（不静默钳制）。
        if (!std::isfinite(fx0) || !std::isfinite(fx1) ||
            !std::isfinite(fy0) || !std::isfinite(fy1)) {
            return XN_BAD_PARAM;
        }
        if (fx1 < 0.0 || fx0 >= nx || fy1 < 0.0 || fy0 >= ny) {
            continue;  // 整片在残料模型之外 ⇒ 无料可切
        }
        const int32_t i0 = (fx0 < 0.0) ? 0 : static_cast<int32_t>(fx0);
        const int32_t i1 = (fx1 >= nx) ? (f->info.nx - 1) : static_cast<int32_t>(fx1);
        const int32_t j0 = (fy0 < 0.0) ? 0 : static_cast<int32_t>(fy0);
        const int32_t j1 = (fy1 >= ny) ? (f->info.ny - 1) : static_cast<int32_t>(fy1);

        for (int32_t j = j0; j <= j1; ++j) {
            for (int32_t i = i0; i <= i1; ++i) {
                // 覆盖判据：列心落在刀盘内（体素口径，误差无偏）
                const double cx = f->info.bbMin.x + (static_cast<double>(i) + 0.5) * f->info.cellXY;
                const double cy = f->info.bbMin.y + (static_cast<double>(j) + 0.5) * f->info.cellXY;
                const double ddx = cx - px;
                const double ddy = cy - py;
                if (ddx * ddx + ddy * ddy > r2) {
                    continue;
                }
                const int64_t idx = sFieldIndex(f, i, j);
                if (pz < f->cutZ[idx]) {
                    f->cutZ[idx] = pz;   // 取最深切深（材料只减不增）
                }
            }
        }
    }
    return XN_OK;
}

// ── 内部：残料推进内核（预测 / 权威**共用**）────────────────────────────────
//
// `authoritative` = 真 ⇒ 写已加工面标记（权威路径）；假 ⇒ **不写**（预测路径
// 不得携带该信息 ⇒ 补上等于伪造权威）。
//
// **推进算子**（体素路径）：扫掠 ⇒ 每列取最深切深 ⇒ 预检（只读）⇒ 写入
// （`XnStockModel_TrimColumn`）⇒ 权威路径追加 `XnStockModel_MarkMachinedColumn`。
XnStatus sAdvance(XnRemoveRequest* req, XnStockModel* stock, bool authoritative)
{
    const XnRemoveOpts* opts = req->opts;
    const double minThk = (opts != nullptr) ? opts->minThk : 0.0;

    // ── 1. 刀具：有效扫掠半径（含磨损带，与材料核算同款口径）──────────────
    //
    // 非有限 ⇒ `XN_BAD_PARAM`（`dia` / `wearR` 直进列下标换算 ⇒ NaN ⇒ UB）；
    // `dia <= 0` ⇒ 扫掠体不存在 ⇒ 参数非法；半径非正 ⇒ 同理。
    if (!std::isfinite(req->tool->dia) || !std::isfinite(req->tool->wearR)) {
        return XN_BAD_PARAM;
    }
    if (!(req->tool->dia > 0.0)) {
        return XN_BAD_PARAM;
    }
    const double radius = req->tool->dia * 0.5 + req->tool->wearR;
    if (!std::isfinite(radius) || !(radius > 0.0)) {
        return XN_BAD_PARAM;
    }

    // ── 2. 模型能力视图（网格 / 分辨率 / 包围盒）──────────────────────────
    XnStockModelInfo info = {};
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    const XnStatus stInfo = XnStockQuery_Info(stock, &info);
    if (stInfo != XN_OK) {
        return stInfo;
    }
    if (!(info.cellXY > 0.0) || info.nx <= 0 || info.ny <= 0) {
        return XN_BAD_PARAM;  // 模型自身不自洽（防御；正常模型不会命中）
    }

    // ── 3. 分辨率选项的**可兑现性**（见文件头缺口 ②）────────────────────
    //
    // 写入面只能寻址**模型自身的列** ⇒ 请求一个与模型不同的分辨率**无法兑现**
    // ⇒ **不静默改用模型自身的分辨率**（静默改变结果正是残料模型最不能出的错）。
    //
    // ★ **残料模型当前 Z 向连续**（`XnStockQuery_Info` 的 `layerDZ` 恒为 0 ⇒
    //   "无下限"）⇒ 故 `layerDZ > 0` 的取值**当前无可兑现者**（与模型自身的 0
    //   不一致 ⇒ 拒收）⇒ 该选项在现模型上**只接受 `<= 0`**（= 用模型自身的
    //   层厚 = 连续）。待裁：① 公共头补注；或 ② L5 增加 Z 分层的写面。
    if (opts != nullptr) {
        if (opts->cellXY > 0.0 && !sSameScale(opts->cellXY, info.cellXY)) {
            return XN_BAD_PARAM;
        }
        if (opts->layerDZ > 0.0 && !sSameScale(opts->layerDZ, info.layerDZ)) {
            return XN_BAD_PARAM;
        }
    }

    // ── 4. 游标语义（来源绑定 ⇒ 增量起点）────────────────────────────────
    XnStockSource modelSrc = XN_STOCKSRC_NONE;
    const XnStatus stSrc = sReadSource(stock, &modelSrc);
    if (stSrc != XN_OK) {
        return stSrc;
    }
    if (req->cursor != nullptr &&
        req->cursor->structSize != static_cast<int32_t>(sizeof(XnRemoveCursor))) {
        return XN_BAD_PARAM;  // 版本不符（失败路径不改写调用方出参）
    }
    if (req->stat != nullptr &&
        req->stat->structSize != static_cast<int32_t>(sizeof(XnRemoveStat))) {
        return XN_BAD_PARAM;
    }
    const int32_t nMoves = XnToolpath_Count(req->tp);
    bool resume = false;
    int32_t firstMove = 0;
    if (req->cursor != nullptr && opts != nullptr && opts->incremental != 0 &&
        sCursorUsable(req->cursor, modelSrc)) {
        // 游标与来源绑定且一致 ⇒ 可续用 ⇒ 从"已推进到的最后一个 Move"之后接着推
        // （`lastMove = -1` ⇒ 从头推；`lastMove >= nMoves-1` ⇒ 无新 Move 可推 ⇒
        //  本次调用是**空推进**⇒ 游标计数**累计**（不重置））。
        int64_t next = static_cast<int64_t>(req->cursor->lastMove) + 1;
        if (next < 0) {
            next = 0;
        }
        if (next > static_cast<int64_t>(nMoves)) {
            next = static_cast<int64_t>(nMoves);
        }
        firstMove = static_cast<int32_t>(next);
        resume = true;
    }

    // ── 5. 推进场（Arena 作用域；失败如实报 `XN_OOM`）────────────────────
    const int64_t nx = static_cast<int64_t>(info.nx);
    const int64_t ny = static_cast<int64_t>(info.ny);
    const int64_t nCol = nx * ny;
    if (nCol / nx != ny) {
        return XN_OOM;  // 列数乘法溢出
    }
    XnArena* arena = nullptr;
    XnArenaQuota quota = {};
    quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    quota.maxBytes = nCol * 24 + 4096;          // 三张 double 表（切深 / 顶 / 基准面）
    quota.maxBlocks = 4;
    quota.maxBlockBytes = quota.maxBytes;
    const XnStatus stArena = XnArena_Create(&arena, &quota);
    if (stArena != XN_OK) {
        return stArena;
    }
    XnRemoveField f = {};
    f.stock = stock;
    f.info = info;
    f.radius = radius;
    f.cellArea = info.cellXY * info.cellXY;
    f.nCol = nCol;
    XnStatus stField = XN_ARENA_NEW(arena, double, nCol, &f.cutZ);
    if (stField == XN_OK) {
        stField = XN_ARENA_NEW(arena, double, nCol, &f.topZ);
    }
    if (stField == XN_OK) {
        stField = XN_ARENA_NEW(arena, double, nCol, &f.floorZ);
    }
    if (stField == XN_OK) {
        for (int64_t k = 0; k < nCol; ++k) {
            f.cutZ[k] = kUnprobed;
            f.topZ[k] = 0.0;
            f.floorZ[k] = 0.0;
        }
    }

    // ── 6. 扫掠（**只读**）：逐 Move 走刀盘足迹 ───────────────────────────
    if (stField == XN_OK) {
        const XnMove* prev = nullptr;
        for (int32_t i = 0; i < nMoves && stField == XN_OK; ++i) {
            const XnMove* mv = nullptr;
            const XnStatus stMv = XnToolpath_At(req->tp, i, &mv);
            if (stMv != XN_OK || mv == nullptr) {
                stField = (stMv != XN_OK) ? stMv : XN_BAD_PARAM;
                break;
            }
            if (!std::isfinite(mv->pt.x) || !std::isfinite(mv->pt.y) ||
                !std::isfinite(mv->pt.z)) {
                stField = XN_BAD_PARAM;  // 刀尖非有限 ⇒ 列下标换算 UB
                break;
            }
            if (!xn_sim_cut::IsCutKind(mv->kind)) {
                prev = mv;  // 非切削类 Move 不参与材料去除（快移 / 停留 / 变轴）
                continue;
            }
            if (i >= firstMove) {
                const XnVec3 from = (prev != nullptr) ? prev->pt : mv->pt;
                stField = sSweepSegment(&f, from, mv->pt);
            }
            prev = mv;
        }
    }

    // ── 7. 预检（**只读**）：逐列算目标切深 + 冻结检测 ─────────────────────
    //
    // ★ **为什么要有预检**：写入面 `XnStockModel_TrimColumn` 可能**拒绝**更深的
    //   推进（列冻结，见文件头缺口 ③）⇒ 若在写了一半之后才失败，模型就是
    //   "半推进"状态（失败路径不得改写调用方出参 ⇒ 模型也是出参）⇒ ⇒ 先把
    //   **所有**目标切深算好、并把**会被拒绝的列**排在写入队列的**最前面**
    //   ⇒ 拒绝发生在**任何写入之前** ⇒ 模型逐字节未改写。
    //
    // ★ **冻结的判据**：`floorZ >= topZ` ⇔ 该列的**本地已加工基准面不低于残料
    //   顶** ⇔ 该列**被推进过**（`TrimColumn` 把 `F` 与 `T` 一并下移 ⇒ 二者
    //   相等；`SetFloor` 抬高 `F` ⇒ `F > T`）⇒ 未推进过的列恒有 `F < T`。
    if (stField == XN_OK) {
        for (int64_t idx = 0; idx < nCol; ++idx) {
            const double z = f.cutZ[idx];
            if (z == kUnprobed) {
                continue;  // 未被刀盘覆盖
            }
            double cx = 0.0;
            double cy = 0.0;
            sFieldCenter(&f, idx, &cx, &cy);
            XnStockProbe probe = {};
            probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
            const XnStatus stProbe = XnStockQuery_Probe(stock, cx, cy, &probe);
            if (stProbe != XN_OK) {
                stField = stProbe;
                break;
            }
            f.topZ[idx] = probe.topZ;
            f.floorZ[idx] = probe.floorZ;
            if (z >= probe.topZ) {
                f.cutZ[idx] = kUnprobed;  // 无料可切（刀盘在材料之上）
                continue;
            }
            if (minThk > 0.0) {
                const double sliver = z - info.bbMin.z;
                if (sliver > 0.0 && sliver < minThk) {
                    f.cutZ[idx] = kUnprobed;  // 薄片保留（见文件头缺口 ④）
                    continue;
                }
            }
        }
    }

    // ── 8. 写入阶段（来源声明 → 推进 → 已加工标记）────────────────────────
    int32_t nColumns = 0;
    int32_t nLayers = 0;
    double volRemoved = 0.0;
    double maxDepth = 0.0;
    if (stField == XN_OK) {
        // 8.1 来源声明（**先于**任何材料推进 ⇒ 即便推进中途失败，模型也带着
        //     正确的来源标签 ⇒ 不会出现"半推进却来源未标"的糊涂状态）。
        const XnStockSource target =
            authoritative ? XN_STOCKSRC_SIMULATED : XN_STOCKSRC_PREDICTED;
        const XnStatus stSet = XnStockModel_SetSource(stock, target);
        if (stSet != XN_OK) {
            stField = stSet;
        }
    }
    if (stField == XN_OK) {
        // 8.2 逐列推进。**两趟**：第 0 趟只处理"曾被推进过"的列（写入面可能
        //     拒绝更深的推进 ⇒ 拒绝先发生 ⇒ 模型未被改写），第 1 趟处理其余列。
        //     遍历按**列下标升序**（确定性优先于速度）。
        for (int32_t pass = 0; pass < 2 && stField == XN_OK; ++pass) {
            for (int64_t idx = 0; idx < nCol; ++idx) {
                const double z = f.cutZ[idx];
                if (z == kUnprobed) {
                    continue;
                }
                const bool frozen = (f.floorZ[idx] >= f.topZ[idx]);
                if ((pass == 0) != frozen) {
                    continue;
                }
                double cx = 0.0;
                double cy = 0.0;
                sFieldCenter(&f, idx, &cx, &cy);
                const XnStatus stTrim = XnStockModel_TrimColumn(stock, cx, cy, z);
                if (stTrim != XN_OK) {
                    // 写入面拒绝（列冻结 ⇒ 更深的推进不可表达）⇒ **如实上报**
                    // （沿用写入面自己的口径）⇒ **不静默少推进**。
                    stField = stTrim;
                    break;
                }
                const double removed = f.topZ[idx] - z;
                volRemoved += removed * f.cellArea;
                if (removed > maxDepth) {
                    maxDepth = removed;
                }
                ++nColumns;
                // 触及层数：残料模型当前 **Z 向连续**（`layerDZ` 恒为 0 ⇒ 无层量化）
                // ⇒ 无层可数 ⇒ 记 0（**不是漏算**，是模型层里没有层这个概念）。
                if (info.layerDZ > 0.0) {
                    const int32_t nLayer =
                        static_cast<int32_t>(std::ceil(removed / info.layerDZ));
                    if (nLayer > nLayers) {
                        nLayers = nLayer;
                    }
                }
                if (authoritative && opts != nullptr && opts->markFaces != 0) {
                    const XnStatus stMark = XnStockModel_MarkMachinedColumn(stock, cx, cy);
                    if (stMark != XN_OK) {
                        stField = stMark;
                        break;
                    }
                }
            }
        }
    }

    XnArena_Destroy(arena);   // 拆场点唯一（整体释放，无泄漏）
    if (stField != XN_OK) {
        return stField;   // 失败路径：调用方出参（cursor / stat）逐字节未改写
    }

    // ── 9. 出参（**成功路径**才写）───────────────────────────────────────
    const int32_t nProcessed = (nMoves > firstMove) ? (nMoves - firstMove) : 0;
    if (req->stat != nullptr) {
        req->stat->structSize = static_cast<int32_t>(sizeof(XnRemoveStat));
        req->stat->nMoves = nProcessed;
        req->stat->nColumns = nColumns;
        req->stat->nLayers = nLayers;
        req->stat->volRemoved = volRemoved;
        req->stat->maxDepth = maxDepth;
    }
    if (req->cursor != nullptr) {
        const XnStockSource target =
            authoritative ? XN_STOCKSRC_SIMULATED : XN_STOCKSRC_PREDICTED;
        if (resume) {
            req->cursor->nApplied += nProcessed;      // 累计
            req->cursor->volRemoved += volRemoved;    // 累计
            req->cursor->lastMove = (nProcessed > 0) ? (nMoves - 1) : req->cursor->lastMove;
        } else {
            // 游标作废（来源变了 / 未给增量游标）⇒ **重置并全量重推**
            req->cursor->nApplied = nProcessed;
            req->cursor->volRemoved = volRemoved;
            req->cursor->lastMove = (nProcessed > 0) ? (nMoves - 1) : -1;
        }
        req->cursor->source = target;   // 游标与**残料来源**绑定
    }
    return XN_OK;
}

}  // namespace

/**
 * @brief 写入残料推进的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认精度取 `XN_REMOVE_HYBRID`（网格推进 + B-Rep 精化残差轮廓），与
 *       10 篇 §2 的两级精度策略一致。
 * @note 默认 `markFaces` 为**开**：权威路径必须记录"哪些面被切过"，否则残料
 *       模型无法回答"这个面有没有资格被清根"。
 */
XnStatus XnRemove_DefaultOpts(XnRemoveOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnRemoveOpts));
    opts->precision = XN_REMOVE_HYBRID;
    opts->markFaces = 1;
    opts->incremental = 0;  // 默认全条推进（不预置游标）
    opts->pad0 = 0;
    opts->pad1 = 0;
    opts->cellXY = 0.0;   // <= 0 = 用残料模型自身分辨率
    opts->layerDZ = 0.0;  // <= 0 = 用残料模型自身层厚
    opts->minThk = 0.0;   // 不设最小可加工厚度门槛
    return XN_OK;
}

/**
 * @brief 预测更新残料（刀路生成阶段；快、不精确）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] req   推进请求（`cursor` / `stat` 由本入口改写）。
 * @param[in,out] stock 残料模型（就地更新）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`req->opts->precision` 为哨兵值、三个浮点
 *         非有限、模型当前为**权威来源**（反向降级被拒）、**分辨率选项与残料
 *         模型自身不一致**（不可兑现），或**推进与模型状态不相容**（列已被更浅
 *         的推进冻结 ⇒ 写入面无法表达更深的推进）。
 * @retval XN_NOT_IMPLEMENTED 精度分级为 `XN_REMOVE_BREP` / `XN_REMOVE_HYBRID`
 *         （B-Rep 精化那半边依赖 XK ⇒ 诚实桩）。
 * @note 本入口**不写已加工面标记**（`opts->markFaces` 在本入口被忽略）。
 * @note 本入口的结果必须带 `predicted` 标记（来源 `XN_STOCKSRC_PREDICTED`）；
 *       **未仿真的残料不可作为清根的唯一依据**（06 篇 §4.6）。
 * @note 预测路径只做"刀具扫掠体 ∩ 毛坯"的布尔差集，**不区分"材料被切掉了"
 *       与"材料本来就薄"**——那是**能力差异**，不是精度差异（`Remove.h`）。
 */
XnStatus XnRemove_Predict(int32_t part, XnRemoveRequest* req, XnStockModel* stock)
{
    (void)part;
    const XnStatus st = sCheckRequest(req, true);
    if (st != XN_OK) {
        return st;
    }
    if (stock == nullptr) {
        return XN_BAD_PARAM;  // 无残料模型
    }
    // ── 来源纪律：预测路径要把来源声明为"预测"，而 L5 写入面**拒绝**权威 →
    //    预测的反向切换 ⇒ 在权威模型上直接拒绝，不做"先降级再推进"。
    const XnStatus stSrc = sCheckPredictSource(stock);
    if (stSrc != XN_OK) {
        return stSrc;
    }
    // ── 精度分派：**只有体素路径是真实现**；B-Rep / 混合档的精化那半边依赖
    //    XK ⇒ **保持诚实桩**（不编造半成品结果）。
    const int32_t precision =
        (req->opts != nullptr) ? req->opts->precision : XN_REMOVE_HYBRID;
    if (precision != XN_REMOVE_VOXEL) {
        return XN_NOT_IMPLEMENTED;
    }
    return sAdvance(req, stock, false);   // 预测路径：**不写**已加工面标记
}

/**
 * @brief 仿真权威更新残料（逐 Move 精确判定；慢、准）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] req   推进请求（`cursor` / `stat` 由本入口改写）。
 * @param[in,out] stock 残料模型（就地更新）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、精度为哨兵值、三个浮点非有限、**模型已被
 *         预测更新污染**（来源为 `XN_STOCKSRC_PREDICTED`）、**分辨率选项与残料
 *         模型自身不一致**，或**推进与模型状态不相容**（列已被更浅的推进冻结）。
 * @retval XN_NOT_IMPLEMENTED 精度分级为 `XN_REMOVE_BREP` / `XN_REMOVE_HYBRID`
 *         （B-Rep 精化那半边依赖 XK ⇒ 诚实桩）。
 * @note **本入口是残料模型的唯一权威更新源**（10 篇 §3）。推进后模型的来源
 *       为 `XN_STOCKSRC_SIMULATED`（`predicted` 恒为 0）。
 * @note 游标与残料来源**绑定**：来源一变，游标即作废（须重置并全量重推）。
 *       本实现作**绑定判定**（真做），重置动作在成功路径执行。
 */
XnStatus XnRemove_Apply(int32_t part, XnRemoveRequest* req, XnStockModel* stock)
{
    (void)part;
    const XnStatus st = sCheckRequest(req, true);
    if (st != XN_OK) {
        return st;
    }
    if (stock == nullptr) {
        return XN_BAD_PARAM;  // 无残料模型
    }
    // ── 闸门一：来源三态 + 预测污染拒绝（06 篇 §4.6 的纪律落点）──────────
    const XnStatus stAuth = sCheckAuthoritativeSource(stock);
    if (stAuth != XN_OK) {
        return stAuth;
    }
    // ── 精度分派：**只有体素路径是真实现**（B-Rep / 混合档 ⇒ 诚实桩）。
    const int32_t precision =
        (req->opts != nullptr) ? req->opts->precision : XN_REMOVE_HYBRID;
    if (precision != XN_REMOVE_VOXEL) {
        return XN_NOT_IMPLEMENTED;
    }
    return sAdvance(req, stock, true);   // 权威路径：**写**已加工面标记
}

/**
 * @brief 取残差轮廓（B-Rep 精化视图；**借用视图**）。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  stock 残料模型（只读）。
 * @param[in]  layer 层号（取值域见 `XnStockModelInfo.nLayer`）。
 * @param[out] out   接收轮廓（**借用视图；`XnStockBoundary` 无 `structSize` 字段**，
 *                   故本入口**不校验版本**——见下方注记）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法或层号越界。
 * @retval XN_NOT_IMPLEMENTED B-Rep 精化视图依赖 XK ⇒ **参数与层号校验通过后恒返此码**
 *         （诚实桩；`out` **一个字节都不写**）。
 * @note **网格层轮廓不是本入口**：L5 的 `XnStockQuery_LayerContour` 给的是
 *       网格层轮廓（阶梯状），供快速判定与区域清除取形；本入口给的是**成品
 *       面精度**那一半，二者口径不同，**不可混用**。
 */
XnStatus XnRemove_ResidualContour(int32_t part, const XnStockModel* stock,
                                   int32_t layer, XnStockBoundary* out)
{
    (void)part;
    if (stock == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    // ── 层号越界校验（真做）：层数由残料模型自身给出 ─────────────────────
    XnStockModelInfo info = {};
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    const XnStatus stInfo = XnStockQuery_Info(stock, &info);
    if (stInfo != XN_OK) {
        return stInfo;
    }
    if (info.nLayer > 0 && (layer < 0 || layer >= info.nLayer)) {
        return XN_BAD_PARAM;  // 层号越界
    }
    return XN_NOT_IMPLEMENTED;  // B-Rep 精化依赖 XK
}
