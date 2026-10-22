/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Machine.cpp
 *  模块:   machine（L3 机床模型） / machine（机床实体与运动链）
 *  职责:   机床实体、运动链自洽校验、行程裁决与关节空间校核的实现
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **链的自洽性在创建时一次性校验**（`Machine.h` 的 @note）：机床定义通常
 *      来自厂商规格书，错了要立刻发现，不能带着错配置跑完整条刀路。
 *
 *      **关节序列 = 物理串联序，不是"线性在前"**（`Machine.h` rev2 勘误）：
 *      T-T 双摆台的物理序是 `[旋1][旋2][X][Y][Z]`（旋转轴在平移轴**之下**）。故本
 *      文件**不做任何"线性在前"的假设**，而是按 `kin` 判构型。
 *
 *      **旋转字 ≠ 轴名**（D-196 ⑤ / W166 实测）：上例的 `旋1`/`旋2` 是**该机
 *      的旋转轴名**（运动学举例），**不是** NC 的 `A`/`B`/`C` 字 ⇒ 写出器按
 *      **物理串联序**（**位置序**）把第 1/2/3 个旋转关节写进 NC 的 `A`/`B`/`C`
 *      字 ⇒ 控制器 A/B/C 轴与物理串联序的对应关系**由宿主保证**（本仓无权威
 *      来源 ⇒ 设计级待裁）。
 *
 *      **构型—链一致性判据表**（旋转关节 = 旋转 + 摆动两类，摆动关节同样绕轴
 *      旋转，故计入；旋转关节相对平移块的分布按**物理串联序**判定）：
 *
 *      | 构型                | 旋转关节数 | 位置判据                | 判据来源       |
 *      |---------------------|-----------|-------------------------|----------------|
 *      | `XN_KIN_3AXIS`      | 0         | 关节数恰为 3 且全为平移  | 05 篇 §3.1     |
 *      | `XN_KIN_TABLE_TABLE`| 2         | 全在平移块**之前**       | 05 篇 §3.2 C1' |
 *      | `XN_KIN_TABLE_HEAD` | 2         | 平移块**前后各一个**     | 05 篇 §3.1     |
 *      | `XN_KIN_HEAD_TABLE` | 2         | 平移块**前后各一个**     | 05 篇 §3.1     |
 *      | `XN_KIN_HEAD_HEAD`  | 2         | 全在平移块**之后**       | 05 篇 §3.1     |
 *      | `XN_KIN_MIXED`      | **恰 3**  | 不限（头 + 台 + 附加轴） | 09 篇 §4.6     |
 *      | `XN_KIN_MILLTURN`   | **恰 2**  | 不限（主轴索引轴参与）   | 09 篇 §4.7     |
 *
 *      ⚠️ **来源订正（W214）**：`MIXED` / `MILLTURN` 两行的判据来源**原注**
 *      「头文件 rev3」与「05 篇 §3.1」**不足为据**——前者是 `XnMove` 的 IR 容量
 *      说明（a/b/c 最多承载 3 个旋转关节，D-14 ②），后者**根本没有 MILLTURN 行**
 *      （该表只列 3AXIS / HEAD_TABLE / TABLE_HEAD / TABLE_TABLE / MIXED）⇒ 属
 *      **误引**。现改挂**逐构型的解法定义**：09 篇 §4.6（MIXED ＝ 3 根旋转轴解
 *      2 维约束、冗余 1 维）／§4.7（MILLTURN ＝ 折叠 `C_lock` 后退化为**两旋转
 *      闭式**）——与**求解期公共核**的要求逐字一致（`XnIk_RotMixed` 要求
 *      `nRot == 3`；`XnIk_RotMillTurn` 要求 `nRot == 2`）⇒ **建机期契约 ＝ 求解期
 *      契约** ⇒ **建不出僵尸机床**（W214 修缺陷②）。
 *      ⚠️ **05 篇 §3.1 的实例化表**（「`XN_KIN_HEAD_TABLE` ＝ 3 直线 + 1 旋转」等）
 *      **不是**旋转轴个数的规范来源：① 该表的列义是「在通用链里的实例化」＋「需要
 *      特判吗」，不是合法性表；② 它对 HEAD_TABLE / TABLE_HEAD 写的「1 旋转」与
 *      **冻结的实现**（2 根 ＋ 平移块前后各一个）**本就不一致** ⇒ 冻结实现优先。
 *      ⇒ **旋转轴个数的规范来源只有两处**：冻结头的**不变式**（数量与位置须与
 *      `chain.kin` 声明的构型一致）＋ 09 篇 §4 的**逐构型解法**。
 *
 *      **台头与头台在链上不可区分**：`XnJoint` 没有"头 / 台"归属标签，故两种
 *      构型的**结构判据相同**（一前一后夹住平移块）。这不是本层的取舍，而是
 *      链模型表达力的边界，缺口在此登记。
 *
 *      **另两条设计建议级判据**（05 篇 §3.2 的 C3 / C4，标为"建议写入校验表"）：
 *      ① 旋转轴的轴向必须单位化——非单位化的轴向会让 IK 解出错误的旋转角；
 *      ② **同一运动链内任意两根**旋转轴的轴向不得平行——平行即双轴锁死构型
 *      子集（**W214 扩了 C4 的取值范围**：原实现只比**相邻**两根 ⇒ 两根旋转轴
 *      **被平移块隔开**时漏检 ⇒ 退化机床建成 ⇒ 56/56 目标报 `XN_MACH_LIMIT`
 *      ——**误导为「超行程」，实为拓扑坏**；判据原文与错误码未动）。
 *      本实现对**零轴向**（宿主未指定）放行并登记为缺口：零轴向在物理上无意义，
 *      但据此拒绝会让"最小合法机床定义"无法建立；非零但不合法的轴向一律拒绝。
 *
 *      **校核在关节空间做**（`Machine.h` 的 @note）：笛卡尔空间校核需要可达性
 *      包络，代价高且对奇异区不准确。有效行程取**最严者**（05 篇 §3.3）：机床
 *      行程与关节自身限位的交集。
 *
 *      **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类浮点入参）：入参是
 *      **结构体指针** ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**
 *      这一类。`NaN` 与任何值的比较**恒为 false** ⇒ 穿过 `> tol` / `>=` 类判据
 *      ⇒ **判据静默失效**；`+Inf` 则穿得过 `!(x > 0.0)` 类判据。
 *      ⇒ 机床定义携带的**全部 double**（链 72 + 限位 24 + 主轴 2 + 工件坐标系
 *      16）**逐字段** `isfinite`。**分工（D-102 ①）**：**既有守卫已覆盖的字段**
 *      （关节限位 / 轴向 / 偏置、主轴功率与扭矩）非有限 ⇒ **仍报
 *      `XN_MACH_TOPO_BAD`**（判据与错误码**一律不动**）；**本批新增覆盖**的字段
 *      （行程限位表、两个参考系、工件坐标系的偏置与旋转角、坐标系四个向量）
 *      非有限 ⇒ `XN_BAD_PARAM`（形态非法）。全树统一到 `XN_BAD_PARAM` 是
 *      **下一版本的专门动作**（需版本递增 + 公共头 `@retval` + 测试同步），
 *      **不夹带在缺陷清扫里**。
 *      ⚠️ **第三类浮点入参门禁的清单不覆盖"数组承载"的浮点**（门禁不递归数组）：
 *      `XnLimit` 的四组 6 元数组与 `XnJoint` 槽位数组本文件**已逐字段校验**
 *      （活轴 / 活关节）⇒ 键不在清单里 ⇒ **无法登记**（见审计台账）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 05 篇 §3.4 / §3.6 提出的主轴档位表与多工件坐标系数组属**未冻结**
 *         契约，本层无法实现；`XnSpindle` 仍是单值功率 + 单值扭矩（恒功率包络）。
 *      ② `XnMachine_CheckJoint` 的出参语义（越限时写什么）冻结头未写明，本层
 *         定义为"首个越限关节的下标；全部在行程内时为 -1"，并按冻结头的
 *         "详见 out" 措辞在**超限路径上写入**该值。
 *      ③ 05 篇 §3.2 建议的"旋转轴不得平行"与"轴向单位化"标为建议级，本层
 *         已按建议实现，但对零轴向放行（见上方说明）；**C4 的取值范围**已由
 *         W214 从「相邻两根」扩到「链内任意两根」（判据原文与错误码未动）。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/status、core/store、core/thread、math/pos、
 *          tool/tool、machine/machine
 *  导出:   XnMachine_Create、XnMachine_Ask、XnMachine_CheckJoint、XnMachine_SetOverride
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参（超限路径按
 *          冻结头"详见 out"写入首个越限关节下标）；同一输入 ⇒ 逐位相同的输出
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev6  W214（D-217 ③）：修**建机期校验的两个洞**（安全面：
 *                    退化机床能被建出来 ⇒ 之后每个目标都报 `XN_MACH_LIMIT`
 *                    ——**误导为「超行程」，实为拓扑坏**）。**零 ABI**（公共头
 *                    `include/` 目录**一字未动**）；**既有判据与错误码一律不动**
 *                    （D-102 ①），只
 *                    **扩取值范围**：
 *                    ① **C4 的取值范围**：由「**相邻**两根旋转轴不得平行」扩到
 *                       「**同一运动链内任意两根**旋转轴不得平行」（05 篇 §3.2
 *                       的 C4 ⇒ 错误码仍为 `XN_MACH_TOPO_BAD`）。原实现只比
 *                       `joints[i-1]` 与 `joints[i]` ⇒ 两根旋转轴**被平移块隔开**
 *                       时**不相邻** ⇒ 判据不触发 ⇒ 退化机床建成（W213 实测：
 *                       TH2 / HT2 建机 `XN_OK` ⇒ 56/56 报 `XN_MACH_LIMIT`）。
 *                    ② **构型—链一致性**：`XN_KIN_MIXED` 的旋转关节数由
 *                       `1..3` 收紧为**恰 3**、`XN_KIN_MILLTURN` 由 `1..3`
 *                       收紧为**恰 2**（错误码仍为 `XN_MACH_TOPO_BAD`）⇒
 *                       **建机期契约 ＝ 求解期契约**（09 篇 §4.6 / §4.7 ＝
 *                       `XnIk_RotMixed` 要求 `nRot == 3`、`XnIk_RotMillTurn`
 *                       要求 `nRot == 2`）⇒ 造不出**僵尸机床**（W213 实测：
 *                       MIXED nRot=1/2、MILLTURN nRot=1/3 建机过、求解恒
 *                       `XN_MACH_TOPO_BAD`）。
 *                    ⚠️ **反向风险（如实登记）**：修 ② 之后，**没有任何构型**
 *                    接受「1 根旋转关节」⇒ 4 轴机（3 平移 + 1 旋转）**建不出来**
 *                    ——但它在**修前也解不了**（求解期要求 MIXED 恰 3 /
 *                    MILLTURN 恰 2 ⇒ 1 根恒 `XN_MACH_TOPO_BAD`）⇒ 本次改动
 *                    **只把「建得出但解不了」改成「建不出」**，未削任何**可解**的
 *                    能力；宿主若要表达固定在零位的第 4 轴 ⇒ 声明 `XN_KIN_3AXIS`。
 *      2026-10-21  rev5  W153（D-183 ①）：实现机床默认倍率的**写入面**
 *                    `XnMachine_SetOverride`（新结构体 `XnMachineOverride`）——
 *                    **两段式**：两字段**全部**校验通过（**有限且 > 0**）后才**一次性**
 *                    落笔 ⇒ 失败时机床的 `feedOverride` / `rapidOverride`
 *                    **逐字节未改写**；非法值一律 `XN_BAD_PARAM`（**不夹值、不静默
 *                    修正**）；`XN_OVERFLOW` / `XN_NOT_IMPLEMENTED` **不返回**。
 *                    另把创建时的初值注释由「倍率上限」订正为「默认倍率（因子）」。
 *      2026-10-20  rev4  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-19  rev1  初版（L2 刀具 + L3 机床实现组：机床实体 / 链校验 /
 *                        关节空间校核）
 *      2026-10-20  rev2  增补**工件坐标系**的创建期校验与归一（`sNormalizeWcs`）：
 *                        `XnWcs.frame.z` 为零向量视为"未设置"⇒ 归一为机床系
 *                        （与 L8 `EffectiveWcs` 的既有约定一致，故零初始化
 *                        `XnMachineOpts` 的调用方不会被拒）；`z` 非单位或 `x`
 *                        为零向量 ⇒ 创建即报 `XN_MACH_TOPO_BAD`。
 *                        起因：退化坐标系会让 L8 的坐标变换带缩放或出现零列，
 *                        外部表现是"所有刀位都不可达"的**误导性**错误码。
 *                        见《23_项目决策记录.md》D-35。
 *      2026-10-20  rev3  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）——
 *                        `XnMachineOpts` 携带的**全部 double**（链 / 限位 / 主轴 /
 *                        工件坐标系）逐字段 `isfinite`；非有限 ⇒ `XN_BAD_PARAM`，
 *                        且置于 `sNormalizeWcs` **之前**（否则 NaN 的坐标系会被
 *                        静默归一 ⇒ 非有限值消失）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"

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

// ── 载荷判别标签 ──────────────────────────────────────────────────────────
constexpr int32_t kPayloadKindMachine = 1;  ///< 载荷类别：机床

/// 旋转轴轴向的单位化容差（05 篇 §3.2 的 C3）。
constexpr double kDirUnitTol = 1e-6;

/// 旋转轴轴向的平行判定容差（05 篇 §3.2 的 C4；**链内任意两根**旋转轴皆适用）。
constexpr double kParallelTol = 1e-9;

// ── 旋转关节相对平移块的分布 ────────────────────────────────────────────
enum XnRotaryLayout {
    XN_LAYOUT_NONE,      ///< 无旋转关节
    XN_LAYOUT_FRONT,     ///< 旋转关节全在平移块之前
    XN_LAYOUT_BACK,      ///< 旋转关节全在平移块之后
    XN_LAYOUT_STRADDLE,  ///< 平移块前后各有旋转关节
    XN_LAYOUT_MIXED,     ///< 旋转关节与平移关节交错
    XN_LAYOUT_ALL_ROTARY ///< 全链皆为旋转关节
};

// ── 机床实体载荷：公共属性 + 紧随其后的名称缓冲（借用视图）───────────────
typedef struct XnMachinePayload {
    int32_t   kind;      ///< 载荷类别：1 = 机床
    int32_t   reserved;  ///< 显式填充（保持 8 字节对齐）
    XnMachine machine;   ///< 机床属性（名称指针指向载荷尾部缓冲）
} XnMachinePayload;

// ── 解析调用线程绑定的分区，并与请求的分区号比对 ─────────────────────────
//
// 实体表入口只接受分区指针，而本层入口的签名是**分区号**（已冻结）。引擎不设
// 全局上下文注册表（D-08 裁决），故分区号 → 分区对象的唯一公共路径是**当前
// 线程的绑定关系**。本函数与 `Tool.cpp` 的同名助手重复：两文件互不共享私有
// 头（实现文件所有权按层切分），重复的是十行级的绑定解析，不共享可变状态。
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

// ── 句柄 → 机床载荷（世代 + 分区 + 类别三重校验）────────────────────────
XnStatus sLookupMachine(XnPartition* partition, XnHandle h, XnMachinePayload** out)
{
    void* raw = nullptr;
    const XnStatus st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;                                // 悬垂 ⇒ XN_STALE_HANDLE
    }
    XnStoreClass cls = XN_STORE_NONE;
    const XnStatus clsSt = XnStore_ClassOf(partition, h, &cls);
    if (clsSt != XN_OK) {
        return clsSt;
    }
    if (cls != XN_STORE_MACHINE) {
        return XN_BAD_PARAM;                      // 句柄不是机床类实体
    }
    XnMachinePayload* payload = static_cast<XnMachinePayload*>(raw);
    if (payload->kind != kPayloadKindMachine) {
        return XN_BAD_PARAM;
    }
    *out = payload;
    return XN_OK;
}

// ── 判定向量是否全部有限 ─────────────────────────────────────────────────
bool sVecFinite(const XnVec3& v)
{
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

// ── 向量模长 ──────────────────────────────────────────────────────────────
double sVecLength(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

// ── 判定坐标系框架的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
//
// 入参是结构体指针 ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**
// 这一类（D-94 的审计方法论补一条）。`NaN` 与任何值的比较恒为 false ⇒ 穿过
// `> tol` / `>=` 类判据 ⇒ **判据静默失效**；`±Inf` 让判据退化为无意义的界。
bool sFrameFinite(const XnFrame& f)
{
    return sVecFinite(f.origin) && sVecFinite(f.z) && sVecFinite(f.x) &&
           sVecFinite(f.y);
}

// ── 判定行程限位的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
//
// 只看**活轴**（`chain.nJoints` 根）：未启用的轴槽不是机床定义的一部分，
// 其内容不参与任何判据（不构成"该结构体携带的浮点字段"）。
bool sLimitFinite(const XnLimit& l, int32_t nAxes)
{
    for (int32_t i = 0; i < nAxes; ++i) {
        if (!isfinite(l.travel[i]) || !isfinite(l.feedMax[i]) ||
            !isfinite(l.rapidMax[i]) || !isfinite(l.accel[i])) {
            return false;
        }
    }
    return true;
}

// ── 判定工件坐标系的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
bool sWcsFinite(const XnWcs& w)
{
    return sFrameFinite(w.frame) && isfinite(w.shift[0]) && isfinite(w.shift[1]) &&
           isfinite(w.shift[2]) && isfinite(w.rotary);
}

// ── 判定运动链的**两个参考系**的浮点字段是否有限（**第三类浮点入参**，D-94）──
//
// 只判**刀尖参考系**与**工件安装参考系**：链上**关节**的浮点字段（限位 / 轴向 /
// 偏置）**已由 `sValidateMachine` 的既有守卫覆盖**（非有限 ⇒ `XN_MACH_TOPO_BAD`，
// 判据与错误码原样保留，D-102 ①）⇒ 此处**不重复**判它，避免改写既有错误码。
bool sChainFramesFinite(const XnKinChain& c)
{
    return sFrameFinite(c.toolFrame) && sFrameFinite(c.partFrame);
}

// ── 判定机床创建选项中**本批新增覆盖**的浮点字段是否有限（**第三类浮点入参**，
//    D-94 / D-102 ①）────────────────────────────────────────────────────────
//
// 机床定义携带**上百个 double**（链 72 + 限位 24 + 主轴 2 + 工件坐标系 16）。
// 本判据只覆盖**此前无任何守卫**的字段：行程限位表、两个参考系、工件坐标系的
// 偏置与旋转角。**既有守卫已覆盖的字段**（关节限位 / 轴向 / 偏置、主轴功率与
// 扭矩）**不在此列** ⇒ 它们的错误码仍是 `XN_MACH_TOPO_BAD`（原样保留）。
bool sMachineOptsFinite(const XnMachineOpts* o)
{
    // 活轴数越界时跳过限位表（`sValidateMachine` 会以 `XN_MACH_TOPO_BAD`
    // 报关节数越界，那是**形态**问题，不该由有限性闸门代答）。
    const int32_t nAxes = (o->chain.nJoints >= 0 && o->chain.nJoints <= 6)
                              ? o->chain.nJoints : 0;
    return sChainFramesFinite(o->chain) && sLimitFinite(o->limit, nAxes) &&
           sWcsFinite(o->wcs);
}

// ── 判定两个轴向是否平行（平行 ⇒ 双轴锁死构型子集，05 篇 §3.2 的 C4）─────
bool sIsParallel(const XnVec3& a, const XnVec3& b)
{
    const double cx = a.y * b.z - a.z * b.y;
    const double cy = a.z * b.x - a.x * b.z;
    const double cz = a.x * b.y - a.y * b.x;
    return sqrt(cx * cx + cy * cy + cz * cz) < kParallelTol;
}

// ── 工件坐标系：未设置 ⇒ 归一为机床系；已设置但畸形 ⇒ 创建即拒 ─────────────
//
// **为什么要在这里管**：`XnWcs.frame` 会被 L8 的坐标变换（`ComposeXf` →
// `MatFromFrame`）直接消费。`MatFromFrame` 只对 `x` 做正交化并派生 `y = z × x`，
// **但 `z` 原样使用**——所以 `z` 非单位化会让整个变换带缩放，坐标系退化。
// 退化坐标系的外部表现是"所有刀位都不可达"（`XN_MACH_LIMIT`），是个
// **误导性错误码**：真正的原因是机床定义错，不是刀路不可达。
//
// **处置**（与 `XnMachine_Create` 的 @note"链的自洽性在创建时一次性校验"同源）：
// - `z` 为零向量 ⇒ 视为"**未设置**"⇒ 归一为机床系（z=+Z, x=+X, y=+Y）。
//   这与 L8 `EffectiveWcs` 对 `XnIkOpts.work` 的既有约定一致（零向量 z 视为
//   "未给"），故调用方零初始化 `XnMachineOpts` **不会**被拒。
// - `z` 非零但未单位化 ⇒ **拒绝**（`XN_MACH_TOPO_BAD`）。
// - `x` 为零向量 ⇒ 正交化后 x 仍是零 ⇒ 变换矩阵出现零列 ⇒ **拒绝**。
// - `x` 非单位 / 与 `z` 不正交 ⇒ **不拒绝**：`MatFromFrame` 会正交化 `x`。
// - **坐标系四个向量任一非有限 ⇒ `XN_BAD_PARAM`**（D-94 第三类浮点入参）：
//   `NaN` 的模长恒为 `NaN` ⇒ `!(lz > 0.0)` 成立 ⇒ **命中"未设置"分支** ⇒
//   宿主给的坐标系被**静默归一**为机床系（非有限值就此消失）⇒ **静默修正**。
//   故该闸门必须**先于**归一判据，且只拦**非有限**（有限但畸形仍报
//   `XN_MACH_TOPO_BAD`，既有判据与错误码原样保留）。
XnStatus sNormalizeWcs(XnWcs* wcs)
{
    if (!sFrameFinite(wcs->frame)) {
        return XN_BAD_PARAM;                        // 形态非法：NaN / ±Inf
    }
    const double lz = sVecLength(wcs->frame.z);
    if (!(lz > 0.0)) {
        wcs->frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
        wcs->frame.z = XnVec3{ 0.0, 0.0, 1.0 };
        wcs->frame.x = XnVec3{ 1.0, 0.0, 0.0 };
        wcs->frame.y = XnVec3{ 0.0, 1.0, 0.0 };
        return XN_OK;                                // 未设置 ⇒ 机床系
    }
    if (fabs(lz - 1.0) > kDirUnitTol) {
        return XN_MACH_TOPO_BAD;                    // z 必须单位化
    }
    if (!(sVecLength(wcs->frame.x) > 0.0)) {
        return XN_MACH_TOPO_BAD;                    // x 为零 ⇒ 变换矩阵退化
    }
    return XN_OK;
}

// ── 关节类型是否合法 ─────────────────────────────────────────────────────
//
// **枚举读取口径（D-109 ③）**：`type` 是**公共结构体 `XnJoint` 的字段**、
// 宿主**可构造**（`XnMachineOpts.chain` 由宿主给出）⇒ 属**引擎外**的值 ⇒ 越界值
// **一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。形参取 **const 引用** ⇒ 调用点
// **不触发** lvalue-to-rvalue 转换；体内**按位取值**（`sEnumRaw`）⇒ **值域集合
// 与错误码一字未动**（D-102 ①：仍只放行 LINEAR / ROTARY / MILLAR、仍报
// `XN_BAD_PARAM`）。
bool sValidJointType(const XnJointType& type)
{
    switch (sEnumRaw(type)) {                   // **按位取值**（不读枚举值）
    case XN_JOINT_LINEAR:
    case XN_JOINT_ROTARY:
    case XN_JOINT_MILLAR:
        return true;
    default:
        return false;
    }
}

// ── 统计旋转关节与平移关节的数量（摆动关节计入旋转）──────────────────────
void sCountJoints(const XnKinChain& chain, int32_t* nRotary, int32_t* nLinear)
{
    int32_t rotary = 0;
    int32_t linear = 0;
    for (int32_t i = 0; i < chain.nJoints; ++i) {
        if (chain.joints[i].type == XN_JOINT_LINEAR) {
            ++linear;
        } else {
            ++rotary;
        }
    }
    *nRotary = rotary;
    *nLinear = linear;
}

// ── 判定旋转关节相对平移块的分布（按物理串联序）──────────────────────────
XnRotaryLayout sRotaryLayout(const XnKinChain& chain)
{
    int32_t firstRotary = -1;
    int32_t lastRotary = -1;
    int32_t firstLinear = -1;
    int32_t lastLinear = -1;
    for (int32_t i = 0; i < chain.nJoints; ++i) {
        if (chain.joints[i].type == XN_JOINT_LINEAR) {
            if (firstLinear < 0) {
                firstLinear = i;
            }
            lastLinear = i;
        } else {
            if (firstRotary < 0) {
                firstRotary = i;
            }
            lastRotary = i;
        }
    }
    if (firstRotary < 0) {
        return XN_LAYOUT_NONE;
    }
    if (firstLinear < 0) {
        return XN_LAYOUT_ALL_ROTARY;
    }
    if (lastRotary < firstLinear) {
        return XN_LAYOUT_FRONT;
    }
    if (firstRotary > lastLinear) {
        return XN_LAYOUT_BACK;
    }
    if (firstRotary < firstLinear && lastRotary > lastLinear) {
        return XN_LAYOUT_STRADDLE;
    }
    return XN_LAYOUT_MIXED;
}

// ── 构型—链一致性：旋转关节的数量与位置必须与 `kin` 声明相符 ─────────────
XnStatus sCheckKinConsistency(const XnKinChain& chain, int32_t nRotary, int32_t nLinear)
{
    switch (sEnumRaw(chain.kin)) {                   // **按位取值**（不读枚举值）
    case XN_KIN_3AXIS:
        // 三轴：无旋转关节，且关节数恰为 3
        if (nRotary != 0 || nLinear != 3) {
            return XN_MACH_TOPO_BAD;
        }
        return XN_OK;
    case XN_KIN_TABLE_TABLE:
        // 台台：两个摆动工作台轴全在平移块之下（[旋1][旋2][X][Y][Z]；⚠️ 此处
        // `旋1`/`旋2` 是**该机的旋转轴名**，**不是** NC 的 `A`/`B`/`C` 字——NC 的
        // 旋转字按**物理串联序**（位置序）落位，见文件头说明）
        if (nRotary != 2 || nLinear < 3) {
            return XN_MACH_TOPO_BAD;
        }
        if (sRotaryLayout(chain) != XN_LAYOUT_FRONT) {
            return XN_MACH_TOPO_BAD;
        }
        return XN_OK;
    case XN_KIN_TABLE_HEAD:
    case XN_KIN_HEAD_TABLE:
        // 台头 / 头台：工作台轴在平移块之下、主轴头轴在其上（前后各一个）
        if (nRotary != 2 || nLinear < 3) {
            return XN_MACH_TOPO_BAD;
        }
        if (sRotaryLayout(chain) != XN_LAYOUT_STRADDLE) {
            return XN_MACH_TOPO_BAD;
        }
        return XN_OK;
    case XN_KIN_HEAD_HEAD:
        // 头头：两个摆动主轴头轴全在平移块之上
        if (nRotary != 2 || nLinear < 3) {
            return XN_MACH_TOPO_BAD;
        }
        if (sRotaryLayout(chain) != XN_LAYOUT_BACK) {
            return XN_MACH_TOPO_BAD;
        }
        return XN_OK;
    case XN_KIN_MIXED:
        // 混合：头 + 台 + **附加轴** ⇒ **恰 3 根**旋转关节。
        //
        // **依据（09 篇 §4.6「`XN_KIN_MIXED`（头 + 台 + 附加轴）」）**：MIXED 的
        // 闭式解是「**3 个旋转轴**解 2 维约束 ⇒ 冗余 1 维」的「冗余参数 ＋ 两轴
        // 闭式」分解（第三根轴最内层 ⇒ 取作冗余参数）⇒ **该构型的解法按 3 根
        // 旋转轴定义**；求解期公共核同样要求 `nRot == 3`（`src/IK/Inverse.cpp`
        // 的 `XnIk_RotMixed`）。
        //
        // **为何必须在建机期卡死（W214：缺陷②的修法）**：本仓的**不变式**是
        // 「链中旋转轴的数量与位置须与 `chain.kin` 声明的构型一致」
        // （`Machine.h` 的不变式段 ＋ @retval `XN_MACH_TOPO_BAD`；05 篇 §3.2
        // 的 C1'）⇒ 建机期放行 1..3 根 ⇒ **建机过、求解恒 `XN_MACH_TOPO_BAD`**
        // ⇒ 造出**僵尸机床**（W213 实测：MIXED nRot=1/2 建机 `XN_OK` ⇒ 56/56
        // 报 `XN_MACH_TOPO_BAD`）。**判据与错误码沿用既有**（D-102 ①）。
        if (nRotary != 3) {
            return XN_MACH_TOPO_BAD;
        }
        return XN_OK;
    case XN_KIN_MILLTURN:
        // 车铣复合：主轴**索引轴** ＋ 铣削主轴**摆轴** ⇒ **恰 2 根**旋转关节。
        //
        // **依据（09 篇 §4.7「`XN_KIN_MILLTURN`（车铣复合）」）**：车削主轴被锁死
        // 在索引角 `C_lock`、只有铣削主轴的摆轴参与 ⇒ 折叠 `C_lock` 后
        // 「退化为 §4.2 / §4.3 的**两旋转闭式**」⇒ 该构型的解法按 2 根旋转轴
        // 定义；求解期公共核同样要求 `nRot == 2`（`XnIk_RotMillTurn`）。
        // ⚠️ **原判据（1..3）无规范依据**：其文件头表注的来源「05 篇 §3.1」
        // **并未列出 MILLTURN**（该表只列 3AXIS / HEAD_TABLE / TABLE_HEAD /
        // TABLE_TABLE / MIXED）⇒ 属**误引**（W214 实查）⇒ 本判据改挂 09 篇 §4.7。
        if (nRotary != 2) {
            return XN_MACH_TOPO_BAD;
        }
        return XN_OK;
    default:
        return XN_BAD_PARAM;                       // 构型枚举越界
    }
}

// ── 机床定义的自洽校验（创建时一次性完成）──────────────────────────────
XnStatus sValidateMachine(const XnMachineOpts* opts)
{
    const XnKinChain& chain = opts->chain;
    if (chain.nJoints < 3 || chain.nJoints > 6) {
        return XN_MACH_TOPO_BAD;                   // 关节数 3..6
    }
    for (int32_t i = 0; i < chain.nJoints; ++i) {
        const XnJoint& joint = chain.joints[i];
        if (!sValidJointType(joint.type)) {
            return XN_BAD_PARAM;                   // 关节类型枚举越界
        }
        if (!isfinite(joint.minT) || !isfinite(joint.maxT)) {
            return XN_MACH_TOPO_BAD;               // 限位不得为 NaN / Inf
        }
        if (joint.minT > joint.maxT) {
            return XN_MACH_TOPO_BAD;               // 限位上下界倒置
        }
        if (!sVecFinite(joint.origin)) {
            return XN_MACH_TOPO_BAD;               // 轴间偏置必须有限
        }
        if (!sVecFinite(joint.dir)) {
            return XN_MACH_TOPO_BAD;               // 轴向必须有限
        }
        const double len = sVecLength(joint.dir);
        if (sEnumRaw(joint.type) == XN_JOINT_LINEAR) {   // **按位取值**（不读枚举值）
            // 平移轴的方向不必单位化（允许斜置轴），但不得为零向量
            if (!(len > 0.0)) {
                return XN_MACH_TOPO_BAD;
            }
        } else if (len > 0.0 && fabs(len - 1.0) > kDirUnitTol) {
            // 旋转轴的零位轴向必须单位化（05 篇 §3.2 的 C3）
            return XN_MACH_TOPO_BAD;
        }
    }
    // **链内任意两根**旋转轴的轴向不得平行（05 篇 §3.2 的 C4）
    //
    // **判据范围（W214：缺陷①的修法）**：C4 的语义是「两根旋转轴平行 ⇒ 双轴锁死
    // 构型子集」；该语义**与两根轴在链上是否相邻无关** ⇒ 判据由「相邻」扩到
    // 「同一运动链内的任意两根」。**判据原文与错误码不变**（05 篇 §3.2 的 C4 ⇒
    // `XN_MACH_TOPO_BAD`；D-102 ①：既有判据与错误码**一律不动**，只扩**取值
    // 范围**——不新增判据、不新增错误码、不改既有判据的**严格性**）。
    // **为何原实现漏检**（W213 实测）：旧判据只比 `joints[i-1]` 与 `joints[i]`
    // ⇒ 两根旋转轴**被平移块隔开**时二者**不相邻** ⇒ 判据根本不触发 ⇒ 退化
    // 机床被建成 ⇒ 建成后 56/56 个目标报 `XN_MACH_LIMIT`（**误导为「超行程」，
    // 实为拓扑坏**）。
    // ⚠️ **旋转关节 ＝ 旋转 ＋ 摆动两类**（摆动关节在运动学上与旋转关节同构，
    //    09 篇 §2.1）⇒ 本判据与 `sCountJoints` / `sRotaryLayout` **同口径**
    //    （以「**非平移**」判定）。
    for (int32_t i = 0; i < chain.nJoints; ++i) {
        if (sEnumRaw(chain.joints[i].type) == XN_JOINT_LINEAR) {  // **按位取值**
            continue;                               // 平移轴不参与
        }
        for (int32_t j = i + 1; j < chain.nJoints; ++j) {
            if (sEnumRaw(chain.joints[j].type) == XN_JOINT_LINEAR) {  // **按位取值**
                continue;
            }
            const XnJoint& a = chain.joints[i];
            const XnJoint& b = chain.joints[j];
            if (!(sVecLength(a.dir) > 0.0) || !(sVecLength(b.dir) > 0.0)) {
                continue;                           // 轴向未指定：不判平行
            }
            if (sIsParallel(a.dir, b.dir)) {
                return XN_MACH_TOPO_BAD;           // 双轴锁死构型子集
            }
        }
    }
    // 构型—链一致性
    int32_t nRotary = 0;
    int32_t nLinear = 0;
    sCountJoints(chain, &nRotary, &nLinear);
    const XnStatus kin = sCheckKinConsistency(chain, nRotary, nLinear);
    if (kin != XN_OK) {
        return kin;
    }
    // 刀库：容量 > 0，装刀数不超过容量
    if (opts->atc.capacity <= 0) {
        return XN_MACH_TOPO_BAD;
    }
    if (opts->atc.nStations < 0 || opts->atc.nStations > opts->atc.capacity) {
        return XN_MACH_TOPO_BAD;
    }
    if (opts->atc.initSta < 0 || opts->atc.initSta > opts->atc.capacity) {
        return XN_MACH_TOPO_BAD;
    }
    // 主轴：转速区间自洽
    if (opts->spindle.rpmMin <= 0 || opts->spindle.rpmMax < opts->spindle.rpmMin) {
        return XN_MACH_TOPO_BAD;
    }
    if (!isfinite(opts->spindle.powerKw) || !isfinite(opts->spindle.torqueNm)) {
        return XN_MACH_TOPO_BAD;
    }
    /* **第三类浮点入参（D-94）**：本判据置于**既有守卫之后**（D-102 ①：既有守卫
       的判据与错误码**一律不动**）。既有守卫已覆盖的字段（关节限位 / 轴向 /
       偏置、主轴功率与扭矩）**仍报 `XN_MACH_TOPO_BAD`**（上面已先行拦下）；
       本批**新增覆盖**的字段（行程限位表、刀尖与工件参考系、工件坐标系的
       偏置与旋转角）此前**无任何守卫** ⇒ 非有限值静默进实体 ⇒ 下游的行程判据
       与坐标变换**静默失效** ⇒ 现非有限 ⇒ `XN_BAD_PARAM`（形态非法）。
       置于**任何落笔之前** ⇒ 失败时出参逐字节未改写。*/
    if (!sMachineOptsFinite(opts)) {
        return XN_BAD_PARAM;                        // 形态非法：NaN / ±Inf
    }
    return XN_OK;
}

}  // namespace

// ── 创建机床实体 ──────────────────────────────────────────────────────────
extern "C" XnStatus XnMachine_Create(int32_t part, const XnMachineOpts* opts,
                                    XnHandle* out)
{
    if (opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnMachineOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    // 工件坐标系：未设置 ⇒ 归一为机床系；畸形 ⇒ 创建即拒（见 `sNormalizeWcs`）。
    // 在**副本**上归一，不改动调用方的结构。
    XnMachineOpts norm = *opts;
    const XnStatus wcsSt = sNormalizeWcs(&norm.wcs);
    if (wcsSt != XN_OK) {
        return wcsSt;                               // 坐标系自相矛盾 ⇒ MACH 段
    }
    const XnStatus valid = sValidateMachine(&norm);
    if (valid != XN_OK) {
        return valid;                               // 链自相矛盾 ⇒ MACH 段
    }

    XnPartition* partition = nullptr;
    XnStatus st = sResolvePartition(part, &partition);
    if (st != XN_OK) {
        return st;
    }

    // 名称缓冲随实体载荷分配（借用视图的存活期 = 实体表的存活期）
    const size_t nameLen = (opts->name != nullptr) ? strlen(opts->name) : 0;
    const int64_t bytes = static_cast<int64_t>(sizeof(XnMachinePayload)) +
                          static_cast<int64_t>(nameLen) + 1;
    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(partition, XN_STORE_MACHINE, bytes, &h);
    if (st != XN_OK) {
        return st;                                  // 分配失败 ⇒ XN_OOM（不终止）
    }

    void* raw = nullptr;
    st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnMachinePayload* payload = static_cast<XnMachinePayload*>(raw);
    payload->kind     = kPayloadKindMachine;
    payload->reserved = 0;

    XnMachine& machine = payload->machine;
    machine = XnMachine{};
    machine.chain          = opts->chain;
    machine.limit          = opts->limit;
    machine.spindle        = opts->spindle;
    machine.atc            = opts->atc;
    machine.wcs            = norm.wcs;
    machine.feedOverride   = 1.0;                  // 机床默认进给倍率（因子；1.0 = 100%）
    machine.rapidOverride  = 1.0;                  // 机床默认快移倍率（因子；1.0 = 100%）
    machine.settleTimeMs   = 0;
    machine.name           = nullptr;
    if (nameLen > 0) {
        char* buf = static_cast<char*>(raw) + sizeof(XnMachinePayload);
        memcpy(buf, opts->name, nameLen);
        buf[nameLen] = '\0';
        machine.name = buf;
    }

    *out = h;
    return XN_OK;
}

// ── 读取机床完整属性 ──────────────────────────────────────────────────────
extern "C" XnStatus XnMachine_Ask(XnHandle h, XnMachine* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnMachinePayload* payload = nullptr;
    st = sLookupMachine(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    *out = payload->machine;                       // 值拷贝
    return XN_OK;
}

// ── 校核某刀位是否在机床可加工空间内（关节空间校核）─────────────────────
extern "C" XnStatus XnMachine_CheckJoint(XnHandle h, const double* joints, int32_t n,
                                        int32_t* out)
{
    if (joints == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnMachinePayload* payload = nullptr;
    st = sLookupMachine(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    const XnMachine& machine = payload->machine;
    if (n != machine.chain.nJoints) {
        return XN_BAD_PARAM;                        // 关节数须与链一致
    }

    for (int32_t i = 0; i < n; ++i) {
        const XnJoint& joint = machine.chain.joints[i];
        // 有效行程 = min(机床行程, 关节限位区间)：取最严者（05 篇 §3.3）。
        // 机床行程 <= 0 视为"未设置"，此时只受关节自身限位约束。
        double lo = joint.minT;
        double hi = joint.maxT;
        const double travel = machine.limit.travel[i];
        if (travel > 0.0) {
            if (lo < -travel) {
                lo = -travel;
            }
            if (hi > travel) {
                hi = travel;
            }
        }
        const double value = joints[i];
        if (!isfinite(value) || value < lo || value > hi) {
            // 冻结头写明"超限（详见 out）"⇒ 越限路径上写出首个越限关节下标
            if (out != nullptr) {
                *out = i;
            }
            return XN_MACH_LIMIT;
        }
    }
    if (out != nullptr) {
        *out = -1;                                  // 全部在行程内
    }
    return XN_OK;
}

// ── 设置机床默认倍率（**因子**；D-183 ①）───────────────────────────────────
//
// **两段式**（追加裁定 ③）：本入口**先**把两个字段**全部**校验完（有限且 > 0），
// **再**一次性落笔 ⇒ 任一非法 ⇒ 机床的 `feedOverride` / `rapidOverride`
// **逐字节未改写**（**不得只写了一半**）。
//
// **失败契约的次序**（与同族先例 `XnTemplate_SetOverride` 一致）：
// 空指针 → `structSize` → 句柄查找（悬垂 ⇒ `XN_STALE_HANDLE`）→ **内容**校验。
//
// **值域**：两个倍率都必须是**有限且 > 0** 的**因子**（1.0 = 100%）。`0` / 负数 /
// NaN / ±Inf 一律 `XN_BAD_PARAM`——机床默认倍率**不得**取"不缩放"，否则与仿真侧
// 「**`<= 0` ⇒ 取机床默认**」的回退语义**自相矛盾**（D-183 ① ② / D-187 ①）。
// **不静默钳位、不夹值**（不自动修正运动）。
//
// **不自动重算已算工时**（既有铁律）：倍率改变**不会**回溯修改已算出的工时 ⇒
// 调用方须**重跑**。倍率只进 `feed` ⇒ 只改**时间轴**，不改体积 / 去除率几何。
//
// ⚠️ **不引入「上限」概念**：本入口写的是**因子**；机床**倍率上限**在 XN 内
// **无载体** ⇒ 宿主若需限制须自行判（D-183 ④，登记待裁）。
extern "C" XnStatus XnMachine_SetOverride(XnHandle h, const XnMachineOverride* ov)
{
    if (ov == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ov->structSize != static_cast<int32_t>(sizeof(XnMachineOverride))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnMachinePayload* payload = nullptr;
    st = sLookupMachine(partition, h, &payload);
    if (st != XN_OK) {
        return st;                                  // 句柄悬空 ⇒ XN_STALE_HANDLE
    }
    // ── 内容校验段：**两字段全部**通过才继续（追加裁定 ③）──────────────────
    if (!isfinite(ov->feedOverride) || ov->feedOverride <= 0.0) {
        return XN_BAD_PARAM;                        // 形态非法：非有限 / 非正
    }
    if (!isfinite(ov->rapidOverride) || ov->rapidOverride <= 0.0) {
        return XN_BAD_PARAM;                        // 形态非法：非有限 / 非正
    }
    // ── 落笔段：**一次性**写两个字段（失败路径实体逐字节未改写）─────────────
    payload->machine.feedOverride  = ov->feedOverride;
    payload->machine.rapidOverride = ov->rapidOverride;
    return XN_OK;
}
