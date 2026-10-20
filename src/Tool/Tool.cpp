/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Tool.cpp
 *  模块:   tool（L2 刀具库） / tool（刀具实体与刀具库）
 *  职责:   刀具实体、刀具几何自洽校验、切削参数上限与 ATC 刀位表的实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **刀具是一等实体**：刀形决定包络算法（球头按球面、平底按圆柱、牛鼻按
 *      圆环），故本层把六种刀刃几何建成显式判别式，并在**创建时**一次性校验
 *      几何自洽——一把圆角半径超界的刀在几何上可表达，却会让包络计算静默出错，
 *      故显式拒绝而不代为修正（`Tool.h` 的 @note）。
 *
 *      **几何自洽校验表**（非法组合 ⇒ `XN_TOOL_FAULT`）：
 *
 *      | # | 非法组合                        | 依据                    |
 *      |---|---------------------------------|-------------------------|
 *      | 1 | 直径 <= 0 或非有限              | 不变量「直径 > 0」       |
 *      | 2 | 刃长 <= 0                       | 不变量「刃长 > 0」       |
 *      | 3 | 刃数 <= 0                       | 字段语义「刃数 > 0」     |
 *      | 4 | 圆角半径 < 0 或 > 直径的一半     | 不变量「圆角 <= 半径」    |
 *      | 5 | 球头 / 球形的圆角 != 直径的一半  | 不变量 + 05 篇 §2.1     |
 *      | 6 | 牛鼻的圆角 <= 0 或 >= 直径的一半 | 05 篇 §2.1 的几何族表    |
 *      | 7 | 刀柄直径 < 刃径                 | 不变量「刀柄 >= 刃径」    |
 *
 *      **刀号 <= 0 与枚举越界归 `XN_BAD_PARAM`**：它们不是"几何不自洽"，而是
 *      入参本身非法——`Tool.h` 的 @retval 把 TOOL 段留给几何，段归属不能混。
 *
 *      **`CheckFeature` 归 PREP 段**：刀具角半径超过零件最小内圆角半径时，正
 *      确诊断是"几何准备阶段判据不满足"，故返回 `XN_PREP_TOO_FINE` 而非 TOOL
 *      段错误码（`Tool.h` 的 @note：错误段归属必须与实际发出阶段一致）。
 *
 *      **磨损是一等属性**：磨损半径参与有效角半径估算（05 篇 §2.2 的径向膨胀），
 *      残料模型与表面质量的消费方经 `XnTool_Ask` 取得该值。
 *
 *      **零异常下的分配失败处置**：本文件不使用任何会隐式分配的容器
 *      （`std::vector` / `std::string` 在 `-fno-exceptions` 下分配失败即
 *      terminate），全部动态内存经实体表走 Arena，失败如实报 `XN_OOM`。
 *
 *      **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类浮点入参）：入参是
 *      **结构体指针** ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**
 *      这一类。`NaN` 与任何值的比较**恒为 false** ⇒ 穿过 `> tol` / `>=` 类判据 ⇒
 *      **判据静默失效**（不是"值不准"）；`+Inf` 则穿得过 `!(x > 0.0)` 类判据。
 *      ⇒ `XnToolOpts` 的 6 个 double 与 `XnToolLibEntry` 的 3 个 double
 *      **逐字段** `isfinite`（本入口没用到的字段同样校验：同一份选项会被复用于
 *      别的入口，字段里的非有限值会在那里静默失效）。
 *      **分工（D-102 ①）**：**既有守卫已覆盖的字段**（`dia` / `cornerR` /
 *      `shankDia` / `maxVc` / `maxFz`）非有限 ⇒ **仍报 `XN_TOOL_FAULT`**（判据与
 *      错误码**一律不动**）；**本批新增覆盖的字段**（`fluteToHolder`、
 *      `XnToolLibEntry.offX/offY/offZ`）非有限 ⇒ `XN_BAD_PARAM`（形态非法）。
 *      全树统一到 `XN_BAD_PARAM` 是**下一版本的专门动作**（需版本递增 + 公共头
 *      `@retval` + 测试同步），**不夹带在缺陷清扫里**。
 *      ⚠️ **第三类浮点入参门禁的清单不覆盖"指针间接承载"的浮点**：
 *      `XnToolLibEntry.offX/offY/offZ`（经 `XnToolLib.entries`）本文件**已逐字段
 *      校验**，但键不在清单里 ⇒ **无法登记**（见 `tools/structfloat-audit.txt`）。
 *
 *      **借出视图的"事后写入"洞（rev5 补）**：`XnToolLib.entries` 是**借用视图**
 *      （库实体只持引用、不拷贝内容）⇒ 调用方**可以**在建库**之后**改写那条数组
 *      ⇒ **建库时**的有限性校验拦不住事后写入的 NaN / ±Inf ⇒ 补偿偏置会**原样**
 *      进 NC 坐标（程序里出现 `nan` 坐标）。`XnToolLib_FindByStation` 是本层唯一
 *      把条目**物化**进出参的出口 ⇒ 引擎在这里是"**交出这个值**"的一方 ⇒ 交出
 *      的值必须满足建库时立下的不变式 ⇒ 该出口**复检**补偿偏置的有限性（非有限
 *      ⇒ `XN_BAD_PARAM`，与建库路径**同码**），校验置于**任何落笔之前** ⇒ 失败时
 *      `*out` 逐字节未改写。**`XnToolLib_Ask` 不复检**：它交出的是**指针**，而那个
 *      数组本来就是调用方自己递进来的 ⇒ 调用方随时可直接读，引擎无从拦截（见
 *      `Tool.h` 的 @note）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 实体表类别表没有"刀具库"一类（`Store.h` 的 `XnStoreClass` 只有
 *         `XN_STORE_TOOL`），故刀具库与刀具同槽位，载荷自带判别标签；代价是
 *         枚举 `XN_STORE_TOOL` 时会混入库实体（消费方须按载荷标签再分一次）。
 *      ② 05 篇 §2.1 的几何族表给出圆环面（成形刀）的圆角半径 **> 直径的一半**，
 *         与已冻结 `Tool.h` 的不变式「圆角半径 <= 直径的一半」**直接冲突**；
 *         本实现以**冻结头**为准（拒绝超界圆角半径），冲突在此登记待裁。
 *      ③ 05 篇 §2.1 指出牛鼻刀的角球段与圆柱段有效半径可差数倍，而 `XnTool`
 *         只有一个圆角半径字段，故"分段判据"无处表达：本层取**角球段**
 *         （决定内圆角能否成形的那一段）作有效角半径。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/status、core/store、core/thread、tool/tool
 *  导出:   XnTool_Create、XnTool_Ask、XnTool_AskLimits、XnTool_CheckFeature、
 *          XnToolLib_Create、XnToolLib_Ask、XnToolLib_FindByStation、XnToolLib_Delete
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参；
 *          同一输入 ⇒ 逐位相同的输出（遍历一律按索引升序）
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev5  W87：L2 刀具层的浮点入参**审计复核**（D-94）——本层
 *                    **全部**浮点承载（`XnToolOpts` 的 6 个 double、`XnToolLibEntry`
 *                    的 3 个 double、直接入参的 5 个 `double` 形参：
 *                    `XnTool_AskLimits` 的 4 个 + `XnTool_CheckFeature` 的 1 个）
 *                    **逐字段**判读完毕：建库路径的有限性判据**一字不动**
 *                    （D-102 ①：既有守卫的判据与错误码一律不动）⇒ 本批**只补一处**：
 *                    读出口 `XnToolLib_FindByStation` 复检**借出视图被事后改写**的
 *                    补偿偏置（非有限 ⇒ `XN_BAD_PARAM`，与建库路径同码；置于任何
 *                    落笔之前 ⇒ `*out` 逐字节未改写）。**零 ABI 变化**（公共头只改
 *                    注释）。
 *      2026-10-20  rev4  W83：清掉 `sEffectiveCornerRadius` 的**残余读点**——`tool.geom`
 *                    原为 `switch (tool.geom)` **直读**枚举 ⇒ 越界值一读即 UB
 *                    （D-109 ③）⇒ 改 `switch (sEnumRaw(tool.geom))`（**按位取值**，
 *                    不做枚举转换）⇒ **按整数值**派发，**判据集合与错误码一字
 *                    不动**（D-102 ①：`default` 分支照旧兜住域外值，行为逐位不变）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——枚举对象的
 *                    值域只含它列出的那几个值，**读取**越界枚举即 UB ⇒ "先读再判"
 *                    的守卫本身成了缺陷。`sEnumRaw` 以 `memcpy` 按位取整数值（不做
 *                    枚举转换），`sValidGeomRaw` / `sValidKindRaw` 按整数值判；
 *                    形参取 const 引用 ⇒ 消除"按值传枚举"在调用点的 UB 读。
 *                    判据与错误码**一律不动**（D-102 ①：仍报 `XN_BAD_PARAM`）。
 *      2026-10-20  rev2  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）——
 *                    `XnToolOpts`（6 个 double）与 `XnToolLibEntry`（3 个 double）
 *                    逐字段 `isfinite`；非有限 ⇒ `XN_BAD_PARAM`（置于任何落笔之前）。
 *      2026-10-19  rev1  初版（L2 刀具实现组：刀具实体 / 几何自洽 / 刀位表）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Tool/Tool.h"

#include <math.h>
#include <string.h>

namespace {

// ── 载荷判别标签（刀具与刀具库共用 XN_STORE_TOOL 槽位，见文件头缺口 ①）──
constexpr int32_t kPayloadKindTool    = 1;  ///< 载荷类别：刀具
constexpr int32_t kPayloadKindToolLib = 2;  ///< 载荷类别：刀具库

/// 刀具库名长度上限（`Tool.h`：库名 ASCII，<= 64）。
constexpr size_t kToolLibNameMax = 64;

// ── 载荷公共头（判别标签）─────────────────────────────────────────────────
typedef struct XnToolPayloadHeader {
    int32_t kind;      ///< 载荷类别：1 = 刀具，2 = 刀具库
    int32_t reserved;  ///< 显式填充（保持 8 字节对齐）
} XnToolPayloadHeader;

// ── 刀具实体载荷：公共属性 + 紧随其后的名称缓冲（借用视图）───────────────
typedef struct XnToolPayload {
    XnToolPayloadHeader header;  ///< 载荷判别标签
    XnTool             tool;     ///< 刀具属性（名称指针指向载荷尾部缓冲）
} XnToolPayload;

// ── 刀具库实体载荷：只持有借用视图，不拷贝内容（`Tool.h` 的 @note）────────
typedef struct XnToolLibPayload {
    XnToolPayloadHeader header;  ///< 载荷判别标签
    XnToolLib          lib;      ///< 库属性（条目与预设数组为借用视图）
} XnToolLibPayload;

// ── 解析调用线程绑定的分区，并与请求的分区号比对 ─────────────────────────
//
// 实体表入口只接受分区指针，而本层入口的签名是**分区号**（已冻结）。引擎不设
// 全局上下文注册表（D-08 裁决），故分区号 → 分区对象的唯一公共路径是**当前
// 线程的绑定关系**：实体表本就要求"调用线程须已绑定该分区"（`Store.h` 的
// @warning），绑定关系因此是分区号解析的**唯一事实源**。
XnStatus sResolvePartition(int32_t part, XnPartition** out)
{
    XnPartition* current = nullptr;
    XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                      // 线程未绑定分区：先绑定再建实体
    }
    int32_t id = -1;
    st = XnThread_PartitionId(current, &id);
    if (st != XN_OK) {
        return st;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;               // 跨区引用：唯一拦截点在此
    }
    *out = current;
    return XN_OK;
}

// ── 取当前线程绑定的分区（供无分区号形参的入口反查）──────────────────────
XnStatus sCurrentPartition(XnPartition** out)
{
    XnPartition* current = nullptr;
    const XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                      // 未绑定分区：无从解析句柄
    }
    *out = current;
    return XN_OK;
}

// ── 取实体载荷与类别（世代 + 分区校验由实体表兑现）──────────────────────
XnStatus sFetchPayload(XnPartition* partition, XnHandle h, void** outRaw,
                        XnStoreClass* outCls)
{
    void* raw = nullptr;
    XnStatus st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;                                // 悬垂 ⇒ XN_STALE_HANDLE
    }
    XnStoreClass cls = XN_STORE_NONE;
    st = XnStore_ClassOf(partition, h, &cls);
    if (st != XN_OK) {
        return st;
    }
    *outRaw = raw;
    *outCls = cls;
    return XN_OK;
}

// ── 句柄 → 刀具载荷（类别与载荷标签双重校验：刀具与刀具库同槽位）────────
XnStatus sLookupTool(XnPartition* partition, XnHandle h, XnToolPayload** out)
{
    void* raw = nullptr;
    XnStoreClass cls = XN_STORE_NONE;
    const XnStatus st = sFetchPayload(partition, h, &raw, &cls);
    if (st != XN_OK) {
        return st;
    }
    if (cls != XN_STORE_TOOL) {
        return XN_BAD_PARAM;                      // 句柄不是刀具类实体
    }
    XnToolPayload* payload = static_cast<XnToolPayload*>(raw);
    if (payload->header.kind != kPayloadKindTool) {
        return XN_BAD_PARAM;                      // 句柄是刀具库实体
    }
    *out = payload;
    return XN_OK;
}

// ── 句柄 → 刀具库载荷（类别与载荷标签双重校验）──────────────────────────
XnStatus sLookupToolLib(XnPartition* partition, XnHandle h, XnToolLibPayload** out)
{
    void* raw = nullptr;
    XnStoreClass cls = XN_STORE_NONE;
    const XnStatus st = sFetchPayload(partition, h, &raw, &cls);
    if (st != XN_OK) {
        return st;
    }
    if (cls != XN_STORE_TOOL) {
        return XN_BAD_PARAM;                      // 句柄不是刀具类实体
    }
    XnToolLibPayload* payload = static_cast<XnToolLibPayload*>(raw);
    if (payload->header.kind != kPayloadKindToolLib) {
        return XN_BAD_PARAM;                      // 句柄是刀具实体
    }
    *out = payload;
    return XN_OK;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举对象的**有效值域**只含它列出的那几个值。调用方塞进来的越界值使该对象的
// 值落在值域之外 ⇒ **读取它**（lvalue-to-rvalue 转换）即 UB ⇒ "读出来再判越界"
// 这个**动作本身就是 UB**（UBSan：`load of value 99, which is not a valid value
// for type 'XnToolGeom'`）⇒ 守卫写成"先读再判"时，守卫本身成了缺陷。
//
// `memcpy` 只拷**对象表示**（字节），**不做**枚举转换 ⇒ 对越界值安全。形参取
// **const 引用**：按值传参会在**调用点**就完成 lvalue-to-rvalue 转换 ⇒ 那里
// 已经 UB 了 ⇒ "按值传枚举"本身就是这一类缺陷的形态之一。
//
// 宽度：枚举底层宽度在 GCC / Clang 下为 4 字节（`unsigned int`）⇒ 静态断言把
// 宽度假设钉死；一旦底层宽度变了，编译期即报错，而不是静默读错。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 判定几何族枚举是否合法（**按整数值判**；未登记值按参数非法处理）────────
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

// ── 判定用途分类枚举是否合法（**按整数值判**；未登记值按参数非法处理）──────
bool sValidKindRaw(int32_t raw)
{
    switch (raw) {
    case XN_TOOL_MILL:
    case XN_TOOL_DRILL:
    case XN_TOOL_TAP:
    case XN_TOOL_BORE:
    case XN_TOOL_REAM:
    case XN_TOOL_CENTER:
    case XN_TOOL_THREAD:
    case XN_TOOL_GROOVE:
    case XN_TOOL_FORM:
        return true;
    default:
        return false;
    }
}

// ── 判定刀具创建选项的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
//
// 入参本身是结构体指针 ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举
// **必然漏掉**这一类（D-94 的审计方法论补一条）。`NaN` 与任何值的比较恒为
// false ⇒ 穿过 `> tol` / `>=` 类判据 ⇒ **判据静默失效**；`±Inf` 让判据
// 退化为无意义的界。
//
// 本判据置于**既有守卫之前**：**形态非法**（NaN / ±Inf）⇒ `XN_BAD_PARAM`；
// **值非法**（有限但越界）⇒ 既有守卫的 `XN_TOOL_FAULT`（几何自洽）。
// 本入口没用到的字段同样校验——同一份选项会被复用于别的入口，字段里的
// 非有限值会在那里静默失效。
bool sToolOptsFinite(const XnToolOpts* o)
{
    return isfinite(o->dia) && isfinite(o->cornerR) && isfinite(o->shankDia) &&
           isfinite(o->fluteToHolder) && isfinite(o->maxVc) && isfinite(o->maxFz);
}

// ── 判定刀具库条目的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
//
// 同 `sToolOptsFinite`：刀长补偿偏置（X/Y/Z）不得携带非有限值——补偿量会
// 直接进 NC 坐标，非有限值会让程序里出现 `nan` 坐标。
bool sToolLibEntryFinite(const XnToolLibEntry* e)
{
    return isfinite(e->offX) && isfinite(e->offY) && isfinite(e->offZ);
}

// ── 刀具几何自洽校验（创建时一次性完成；**不替调用方修正**非法几何）──────
XnStatus sValidateToolGeom(const XnToolOpts* opts)
{
    if (!isfinite(opts->dia) || opts->dia <= 0.0) {
        return XN_TOOL_FAULT;                      // 不变量：直径 > 0
    }
    if (opts->fluteLen <= 0) {
        return XN_TOOL_FAULT;                      // 不变量：刃长 > 0
    }
    if (opts->fluteZ <= 0) {
        return XN_TOOL_FAULT;                      // 字段语义：刃数 > 0
    }
    if (!isfinite(opts->cornerR) || opts->cornerR < 0.0) {
        return XN_TOOL_FAULT;
    }
    const double half = opts->dia * 0.5;
    if (opts->cornerR > half) {
        return XN_TOOL_FAULT;                      // 不变量：圆角半径 <= 半径
    }
    switch (sEnumRaw(opts->geom)) {                    // **按位取值**（不读枚举值）
    case XN_GEOM_BALL:
    case XN_GEOM_SPHERE:
        // 球头 / 球形：圆角半径必须恰为直径的一半（05 篇 §2.1 的几何族表）
        if (opts->cornerR != half) {
            return XN_TOOL_FAULT;
        }
        break;
    case XN_GEOM_BULL:
        // 牛鼻：圆角半径必须落在 (0, 直径的一半) 开区间内
        if (!(opts->cornerR > 0.0)) {
            return XN_TOOL_FAULT;
        }
        break;
    case XN_GEOM_FLAT:
    case XN_GEOM_DISC:
    case XN_GEOM_TORUS:
        break;                                    // 圆角半径取 0 或不大于半径
    default:
        return XN_BAD_PARAM;                       // 几何族枚举越界
    }
    if (opts->shankDia != 0.0) {
        // 刀柄直径 0 = 默认取刃径；显式给出时不得小于刃径
        if (!isfinite(opts->shankDia) || opts->shankDia < opts->dia) {
            return XN_TOOL_FAULT;
        }
    }
    if (opts->fluteToHolder < 0.0) {
        return XN_TOOL_FAULT;                      // 刃尖到刀柄端面距离非负
    }
    if (!isfinite(opts->maxVc) || !isfinite(opts->maxFz)) {
        return XN_TOOL_FAULT;                      // 额定上限不得为 NaN / Inf
    }
    /* **第三类浮点入参（D-94）**：本判据置于**既有守卫之后**（D-102 ①：既有守卫
       的判据与错误码**一律不动**，全树统一到 `XN_BAD_PARAM` 是下一版本的专门
       动作）。既有守卫已覆盖的字段（`dia` / `cornerR` / `shankDia` / `maxVc` /
       `maxFz`）**仍报 `XN_TOOL_FAULT`**（上面已先行拦下）；本批**新增覆盖**的
       字段（`fluteToHolder`：此前 `NaN` 被"0 = 默认取刃长"三元式**静默换成
       缺省**、`+Inf` 被**原样存进实体**）非有限 ⇒ `XN_BAD_PARAM`（形态非法）。
       置于**任何落笔之前** ⇒ 失败时出参逐字节未改写。*/
    if (!sToolOptsFinite(opts)) {
        return XN_BAD_PARAM;                        // 形态非法：NaN / ±Inf
    }
    return XN_OK;
}

// ── 取"最严者"：min(期望, 额定)；额定 <= 0 = 不限，期望 <= 0 = 不约束 ─────
double sCapLimit(double want, double rated)
{
    if (rated <= 0.0) {
        return want;                               // 额定不限 ⇒ 期望即允许
    }
    if (want <= 0.0) {
        return rated;                              // 期望不约束 ⇒ 额定即允许
    }
    return (want < rated) ? want : rated;
}

// ── 刀具的有效角半径：决定它能否进入零件的最小内圆角 ───────────────────
//
// 取**成形内圆角的那一段**：牛鼻取角球段、球头取球半径、平底 / 盘铣 / 圆环面
// 取外缘半径（平底刀无角，其轮廓由外缘圆决定，故以半径论其"能进入的最小特征"）。
// 磨损按径向膨胀计入（05 篇 §2.2）。
double sEffectiveCornerRadius(const XnTool& tool)
{
    double r = 0.0;
    switch (sEnumRaw(tool.geom)) {                    // **按位取值**（不读枚举值）
    case XN_GEOM_BULL:
        r = tool.cornerR;                          // 角球段
        break;
    case XN_GEOM_BALL:
    case XN_GEOM_SPHERE:
        r = tool.cornerR;                          // 球半径（= 直径的一半）
        break;
    case XN_GEOM_FLAT:
    case XN_GEOM_DISC:
    case XN_GEOM_TORUS:
    default:
        r = tool.dia * 0.5;                        // 外缘半径
        break;
    }
    return r + tool.wearR;
}

// ── 刀具库条目自洽校验（刀位号 / 刀号 / 刀具句柄）───────────────────────
XnStatus sValidateLibEntries(XnPartition* partition, const XnToolLibEntry* entries,
                             int32_t nEntries)
{
    for (int32_t i = 0; i < nEntries; ++i) {
        const XnToolLibEntry& e = entries[i];
        if (e.station <= 0) {
            return XN_TOOL_FAULT;                   // 刀位号从 1 起
        }
        if (e.toolNumber <= 0) {
            return XN_TOOL_FAULT;                   // 刀号（T 号）从 1 起
        }
        if (e.tool == XN_HANDLE_NULL) {
            return XN_TOOL_FAULT;                   // 刀具句柄不得为空
        }
        // 刀具句柄必须仍然活着（悬空 ⇒ 条目自相矛盾）
        void* raw = nullptr;
        XnStoreClass cls = XN_STORE_NONE;
        const XnStatus st = sFetchPayload(partition, e.tool, &raw, &cls);
        if (st == XN_STALE_HANDLE) {
            return XN_TOOL_FAULT;                   // 刀具句柄悬空
        }
        if (st != XN_OK) {
            return st;                              // 跨区引用 ⇒ 原码上抛
        }
        if (cls != XN_STORE_TOOL) {
            return XN_TOOL_FAULT;                   // 条目指向的不是刀具类实体
        }
        const XnToolPayloadHeader* header =
            static_cast<const XnToolPayloadHeader*>(raw);
        if (header->kind != kPayloadKindTool) {
            return XN_TOOL_FAULT;                   // 条目指向的是刀具库实体
        }
        // 刀位号不得重复（一个刀位只能绑一把刀）
        for (int32_t j = 0; j < i; ++j) {
            if (entries[j].station == e.station) {
                return XN_TOOL_FAULT;
            }
        }
        /* **第三类浮点入参（D-94）**：本判据置于**既有守卫之后**（D-102 ①）。
           刀长补偿偏置此前**无任何守卫** ⇒ `NaN` / `+Inf` 被静默存进条目
           （补偿量会直接进 NC 坐标 ⇒ 程序里出现 `nan` 坐标）⇒ 本批**新增覆盖**
           ⇒ 非有限 ⇒ `XN_BAD_PARAM`（形态非法）。置于**任何落笔之前** ⇒ 失败时
           `*out` 逐字节未改写。*/
        if (!sToolLibEntryFinite(&e)) {
            return XN_BAD_PARAM;                    // 补偿偏置为 NaN / ±Inf
        }
    }
    return XN_OK;
}

// ── 预设刀规格自洽校验（只查几何；预设的刀号由实际建刀时分配）────────────
XnStatus sValidatePresets(const XnToolOpts* presets, int32_t nPresets)
{
    for (int32_t i = 0; i < nPresets; ++i) {
        const XnToolOpts& p = presets[i];
        if (!sValidGeomRaw(sEnumRaw(p.geom)) || !sValidKindRaw(sEnumRaw(p.kind))) {
            return XN_BAD_PARAM;                    // 枚举越界
        }
        const XnStatus st = sValidateToolGeom(&p);
        if (st != XN_OK) {
            return st;
        }
    }
    return XN_OK;
}

}  // namespace

// ── 创建刀具实体 ──────────────────────────────────────────────────────────
extern "C" XnStatus XnTool_Create(int32_t part, const XnToolOpts* opts, XnHandle* out)
{
    if (opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnToolOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    if (opts->number <= 0) {
        return XN_BAD_PARAM;                        // 刀号（T 号）从 1 起
    }
    const int32_t geomRaw = sEnumRaw(opts->geom);     // **按位取值**（不读枚举值）
    const int32_t kindRaw = sEnumRaw(opts->kind);
    if (!sValidGeomRaw(geomRaw) || !sValidKindRaw(kindRaw)) {
        return XN_BAD_PARAM;                        // 枚举越界
    }
    const XnStatus valid = sValidateToolGeom(opts);
    if (valid != XN_OK) {
        return valid;                               // 几何不自洽 ⇒ TOOL 段
    }

    XnPartition* partition = nullptr;
    XnStatus st = sResolvePartition(part, &partition);
    if (st != XN_OK) {
        return st;
    }

    // 名称缓冲随实体载荷分配（借用视图的存活期 = 实体表的存活期）
    const size_t nameLen = (opts->name != nullptr) ? strlen(opts->name) : 0;
    const int64_t bytes = static_cast<int64_t>(sizeof(XnToolPayload)) +
                          static_cast<int64_t>(nameLen) + 1;
    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(partition, XN_STORE_TOOL, bytes, &h);
    if (st != XN_OK) {
        return st;                                  // 分配失败 ⇒ XN_OOM（不终止）
    }

    void* raw = nullptr;
    st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnToolPayload* payload = static_cast<XnToolPayload*>(raw);
    payload->header.kind     = kPayloadKindTool;
    payload->header.reserved = 0;

    XnTool& tool = payload->tool;
    tool = XnTool{};
    tool.number        = opts->number;
    tool.kind          = static_cast<XnToolKind>(kindRaw);   // 已校验 ⇒ 落在值域内
    tool.geom          = static_cast<XnToolGeom>(geomRaw);
    tool.dia           = opts->dia;
    tool.cornerR       = opts->cornerR;
    tool.fluteLen      = static_cast<double>(opts->fluteLen);
    tool.fluteZ        = static_cast<double>(opts->fluteZ);
    tool.shankDia      = (opts->shankDia > 0.0) ? opts->shankDia : opts->dia;
    tool.fluteToHolder = (opts->fluteToHolder > 0.0) ? opts->fluteToHolder : tool.fluteLen;
    tool.fluteRake     = 0.0;
    tool.fluteHelix    = 0.0;
    tool.wearR         = 0.0;                       // 磨损由上层按工时推进
    tool.maxVc         = opts->maxVc;               // <= 0 表示不限
    tool.maxFz         = opts->maxFz;               // <= 0 表示不限
    tool.maxAe         = 0.0;                       // 额定 <= 0 表示不限
    tool.maxAp         = 0.0;                       // 额定 <= 0 表示不限
    tool.balance       = 0.0;                       // 0 = 不校验
    tool.gauge         = 0;
    tool.name          = nullptr;
    if (nameLen > 0) {
        char* buf = static_cast<char*>(raw) + sizeof(XnToolPayload);
        memcpy(buf, opts->name, nameLen);
        buf[nameLen] = '\0';
        tool.name = buf;
    }

    *out = h;
    return XN_OK;
}

// ── 读取刀具完整属性 ──────────────────────────────────────────────────────
extern "C" XnStatus XnTool_Ask(XnHandle h, XnTool* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnToolPayload* payload = nullptr;
    st = sLookupTool(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    *out = payload->tool;                          // 值拷贝
    return XN_OK;
}

// ── 查询刀具在给定材料下的允许切削参数上限 ──────────────────────────────
extern "C" XnStatus XnTool_AskLimits(XnHandle h, double vcMax, double fzMax,
                                     double aeMax, double apMax, XnTool* allowed)
{
    if (allowed == nullptr) {
        return XN_BAD_PARAM;
    }
    // 期望值非有限（NaN / Inf）不是合法的约束：既非"不限"也非具体上限
    if (!isfinite(vcMax) || !isfinite(fzMax) || !isfinite(aeMax) || !isfinite(apMax)) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnToolPayload* payload = nullptr;
    st = sLookupTool(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    const XnTool& tool = payload->tool;
    XnTool result = tool;
    result.maxVc = sCapLimit(vcMax, tool.maxVc);
    result.maxFz = sCapLimit(fzMax, tool.maxFz);
    result.maxAe = sCapLimit(aeMax, tool.maxAe);
    result.maxAp = sCapLimit(apMax, tool.maxAp);
    *allowed = result;
    return XN_OK;
}

// ── 判定刀具能否加工给定特征尺寸 ─────────────────────────────────────────
extern "C" XnStatus XnTool_CheckFeature(XnHandle h, double minFeatRadius)
{
    if (!isfinite(minFeatRadius)) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnToolPayload* payload = nullptr;
    st = sLookupTool(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    if (minFeatRadius <= 0.0) {
        return XN_OK;                               // 无凹特征：任何刀具都能进入
    }
    if (sEffectiveCornerRadius(payload->tool) > minFeatRadius) {
        return XN_PREP_TOO_FINE;                    // 几何准备阶段的判据
    }
    return XN_OK;
}

// ── 创建刀具库（ATC 刀位表）──────────────────────────────────────────────
extern "C" XnStatus XnToolLib_Create(int32_t part, const XnToolLib* opts, XnHandle* out)
{
    if (opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnToolLib))) {
        return XN_BAD_PARAM;
    }
    if (opts->nEntries < 0 || opts->nPresets < 0) {
        return XN_BAD_PARAM;
    }
    if (opts->nEntries > 0 && opts->entries == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->nPresets > 0 && opts->presets == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->name != nullptr && strlen(opts->name) > kToolLibNameMax) {
        return XN_BAD_PARAM;                        // 库名长度超限（不静默截断）
    }

    XnPartition* partition = nullptr;
    XnStatus st = sResolvePartition(part, &partition);
    if (st != XN_OK) {
        return st;
    }
    st = sValidateLibEntries(partition, opts->entries, opts->nEntries);
    if (st != XN_OK) {
        return st;                                  // 条目自相矛盾 ⇒ TOOL 段
    }
    st = sValidatePresets(opts->presets, opts->nPresets);
    if (st != XN_OK) {
        return st;
    }

    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(partition, XN_STORE_TOOL,
                        static_cast<int64_t>(sizeof(XnToolLibPayload)), &h);
    if (st != XN_OK) {
        return st;
    }
    void* raw = nullptr;
    st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnToolLibPayload* payload = static_cast<XnToolLibPayload*>(raw);
    payload->header.kind     = kPayloadKindToolLib;
    payload->header.reserved = 0;
    payload->lib             = *opts;              // 只持有引用，不拷贝条目内容
    payload->lib.structSize  = static_cast<int32_t>(sizeof(XnToolLib));

    *out = h;
    return XN_OK;
}

// ── 读取刀具库属性 ────────────────────────────────────────────────────────
extern "C" XnStatus XnToolLib_Ask(XnHandle h, XnToolLib* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnToolLibPayload* payload = nullptr;
    st = sLookupToolLib(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    *out = payload->lib;                           // 含借用视图指针
    return XN_OK;
}

// ── 按刀位号查刀具库条目 ─────────────────────────────────────────────────
extern "C" XnStatus XnToolLib_FindByStation(XnHandle h, int32_t station,
                                            XnToolLibEntry* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (station <= 0) {
        return XN_BAD_PARAM;                        // 刀位号从 1 起
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnToolLibPayload* payload = nullptr;
    st = sLookupToolLib(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    const XnToolLib& lib = payload->lib;
    for (int32_t i = 0; i < lib.nEntries; ++i) {     // 按索引升序，确定性遍历
        if (lib.entries[i].station == station) {
            /* **第三类浮点入参（D-94）·读出口**：本出口把条目**物化**进调用方的
               出参 ⇒ 引擎是"**交出这个值**"的一方 ⇒ 交出的值必须满足建库时立下的
               不变式（补偿偏置有限）。`entries` 是**借用视图**（`Tool.h` 的 @note）
               ⇒ 调用方**可以**在建库后改写它 ⇒ 建库时的有限性校验拦不住**事后**
               写入的 NaN / ±Inf ⇒ 非有限偏置会**原样**进 NC 坐标。
               ⇒ 非有限 ⇒ `XN_BAD_PARAM`（形态非法，与建库路径**同码**）；校验置于
               **任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。*/
            if (!sToolLibEntryFinite(&lib.entries[i])) {
                return XN_BAD_PARAM;
            }
            *out = lib.entries[i];
            return XN_OK;
        }
    }
    // 查无该刀位：**不静默返回"无刀"**——调用方须能区分"没有这把刀"与
    // "查错了库"（`Tool.h` 的 @note）
    return XN_TOOL_FAULT;
}

// ── 删除刀具库（**不级联**删除其中的刀具实体）──────────────────────────
extern "C" XnStatus XnToolLib_Delete(XnHandle h)
{
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnToolLibPayload* payload = nullptr;
    st = sLookupToolLib(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    // 刀具实体可能被多个库引用，故只回收本库槽位（载荷随分区 Arena 整体释放）
    return XnStore_Destroy(partition, h);
}
