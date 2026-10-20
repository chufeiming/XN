/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Link.cpp
 *  模块:   motion（L7 运动合成） / link（连刀与安全高度）
 *  职责:   切块之间的连接实现：安全高度体系、跨面避障与快移段的 IR 表达
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **分工：L6 决定"连什么"，L7 决定"怎么连"**。调用方给出切块计划（哪些
 *      Move 属于哪一块、该块在哪个区域与哪一层、块间是否有壁面），本层据此
 *      把切块接成一条控制器能安全执行的序列。**本层不规划绕行**——绕行是工艺
 *      决策（可能大幅增加刀具路径），属 L6 与 L11（《08 篇》§6.2）。
 *
 *      **两级安全高度**（§6.1）：① **全局安全高度** `zSafeGlobal` = 各块 zTop
 *      的最大值 + 余量，用于**刀间**与**区域间**的连接；② **局部安全高度**
 *      `zLocal` = 层顶 zTop + 抬升量，用于**层内**与**层间**的连接（工时：
 *      型腔深且有侧壁时抬到全局高度会让快移时间成倍增加）。默认策略即"区域
 *      内部用局部安全高度，区域之间用全局安全高度"。
 *
 *      **抬刀组是三段式**：竖直抬到安全高度 → 水平横移到接近点正上方 → 竖直
 *      下到接近点。**不允许一条斜着的快移**（斜快移会在横移途中蹭到侧壁）。
 *      **三段式自上一块的末点（实际刀位）起算**（W142）⇒ 抬刀段恒为**竖直**。
 *      抬刀组首条打 `XN_LINK_RETRACT`。
 *
 *      **工位/换面标记的优先级与放置规则**（W119 / D-149）：`XnLinkKind` 是**单值**
 *      枚举 ⇒ 一条 Move 只能带一个标记 ⇒ 冲突时必须取舍。本层取**工位标记优先**
 *      （`XN_LINK_STATION` > `XN_LINK_CUT` > `XN_LINK_RETRACT` > `XN_LINK_NONE`）：
 *      丢失工位标记 ⇒ 写出器**不切换工件坐标系** ⇒ 换面处的坐标跳变不可见 ⇒
 *      **程序与刀路不一致 ⇒ 实际过切**；丢失 CUT 只让模态压缩与仿真分段**略粗**
 *      （多写一行 / 分段粗一点）⇒ 两侧代价**不对等**。
 *      **放置规则（标记"骑"在它所标注的那条 Move 的身份上）**：
 *        ① 该 Move **未被改写** ⇒ 标记**原地不动**（该 Move 照原样产出）；
 *        ② 该 Move 是**切块首条**且是**接近快移** ⇒ 本层把它**改写**成三段式的
 *           **下降段**（终点相同：同为接近点）⇒ 标记**骑到下降段上**——**几何位置
 *           逐位不变**，只是承载它的 Move 换了身份；
 *        ③ 该 Move 是切块首条的接近快移、但**下降段未产出**（三段式的下降段为空
 *           ⇒ 该首条其实**未被改写**）⇒ **不跳过它** ⇒ 标记**原地不动**（此时刀位
 *           已在接近点 ⇒ 该条是**零长**快移：**本层口径与 IR 链口径一致**，见缺口 ⑧）。
 *      **本层对工位标记的承诺**：产出流里 `XN_LINK_STATION` 的个数 **==** 输入流里
 *      的个数（**不多不少**）⇒ 工位序号（= 标记在刀路中的**出现序号**，0 起）
 *      不破；标记的**相对顺序**与输入一致；第 k 个标记落在**该工位几何段的起点**
 *      （可因下降段的生成而**前移**；**不得后移**到下一工位的几何里）。
 *      **输入里没有工位标记的刀路 ⇒ 产出流逐字节不变**（既有行为一字未动）。
 *
 *      **只读输入、只写输出**：本层从不改写输入流；失败时返回非 `XN_OK` 状态
 *      并通过可空的 `XnLinkFault` 出参给出分类；输出流可能已含部分 Move，调用
 *      方按 Arena 整体回滚纪律丢弃它。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **快移禁区的字面口径与三段式冲突**：`Link.h` 的不变量写「任何
 *         `XN_MOVE_RAPID` 的**终点** Z 不得低于它所属连接的安全高度」，但三段式
 *         的第三段（竖直下到接近点）**必然**以低于安全高度的接近点为终点——
 *         字面执行即三段式自身违规。本实现取**"横移段"口径**：只有那段真正
 *         "掠过材料上空"的快移受禁区约束（三段式里它的高度恒等于安全高度），
 *         竖直段按其语义不受约束。待裁：把不变式改写为"横移快移段的终点 Z"。
 *      ② **壁面顶高未给出**：跨面连接要求"沿壁法向偏移贴壁 → 抬到**墙顶** →
 *         横移 → 沿壁下降"，但块计划只给了 `zTop`/`zBottom`（层的上下限），
 *         **没有壁面自身的高度**。本实现以该连接的**安全高度**代替"墙顶"
 *         （保守：抬得更高 ⇒ 更安全），并把该近似登记待裁。
 *      ③ **块首 Move 的 CUT 标记与"切削块首"的取舍**：`XnLinkKind` 是**单值
 *         枚举**（非位掩码），一条 Move 只能带一个标记；而 R3 要求"切削块首
 *         Move 打 `XN_LINK_CUT`"、R4 要求"抬刀段首 Move 打 `XN_LINK_RETRACT`"。
 *         当切块的首条 Move 恰是抬刀组首条时二者不可兼得。本实现取**切削侧
 *         优先**：抬刀组（切块**之间**的插入段）带 `XN_LINK_RETRACT`，切块
 *         自身的第一条 Move 带 `XN_LINK_CUT`（二者是不同 Move，无冲突）。
 *      ④ **接近点即切削点时的零长 Move**：若切块首条不是快移（调用方未产出
 *         接近快移），接近点即该块首个切削点，三段式的第三段与该切削点重合
 *         ⇒ 产出零长快移 + 零长切削起刀。本实现照此执行（不改语义），并把
 *         "调用方应产出接近快移"的责任登记在此。
 *      ⑤ **收缩预算的"写出需求数"无处落地**：工程纪律要求 `XN_OVERFLOW` 必须
 *         写出需求数，但本入口无承载该数的出参。待裁同 `Smooth.cpp` 缺口 ⑤。
 *      ⑥ **第三类浮点入参（结构体指针承载）**（D-94 / D-102 ①）——四段：
 *         **现象**——`XnLinkOpts` 的 5 个 `double` 与**块计划** `XnLinkBlock` 的
 *         10 个 `double`（经 `plan->blocks` **指针**间接承载 ⇒ 门禁枚举不到 ⇒
 *         台账按**族级**登记）**全部无有限性校验**；非有限时比较判据恒为假 ⇒
 *         判据**静默失效**（D-88），实测（pristine 树，`src/Motion/Link.cpp`
 *         未改前）：① `clearance = NaN` ⇒ 全局安全高度 `maxTop + clearance`
 *         变 `NaN` ⇒ `cur.z < zSafe` 恒假 ⇒ **抬到安全高度的那条快移被静默
 *         省略**（产出 7 条而非 8 条）⇒ 快移**在切削高度横穿**；② `zLocalRise
 *         = NaN` ⇒ 局部安全高度变 `NaN` ⇒ 同上且**横穿快移的 Z = 0.0**（切削
 *         高度）⇒ 撞刀方向（D-98：漏报 ⇒ 过切）；③ `zSafeGlobal = NaN` ⇒ 被
 *         `!(zSafeGlobal > 0.0)` 静默当成"<= 0 ⇒ 由块计划推得"⇒ **非有限入参
 *         被静默换缺省**（违反 AGENTS.md §3.3「不自动修正」）；④ `zSafeGlobal =
 *         +Inf` ⇒ **落笔 7 条之后**才被 IR 写入门拒（`XN_BAD_PARAM`）⇒ 失败时
 *         **输出流已被污染**；⑤ `maxGrowFactor = NaN` ⇒ 预算上限退化为 `NaN` ⇒
 *         预算判据恒判超限 ⇒ **误报 `XN_OVERFLOW`**（且该码本应"写出需求数"，
 *         本入口无处落地，见缺口 ⑤）；⑥ 块 `zTop = NaN` ⇒ 全局安全高度变 `NaN`
 *         ⇒ 抬刀段被静默省略；⑦ 块 `wallNormal.x = NaN` ⇒ 法向长度 `NaN` ⇒
 *         `wn > kTinyEps` 恒假 ⇒ **贴壁爬升被静默跳过** ⇒ 快移**不避壁**。
 *         **依据**——《23 篇》**D-94**（按入口签名枚举 ⇒ 必然漏掉这一类）、
 *         **D-88**（`NaN` 让比较判据恒为 false ⇒ 判据静默失效）、**D-98**
 *         （方向判据：超报 = 保守 / 漏报 = 过切）、**D-102 ①**（既有守卫的判据
 *         与错误码**一字不动**；新增拒绝统一 `XN_BAD_PARAM`）。
 *         **处置**——逐字段 `isfinite` 守卫，置于**任何落笔之前**（失败时输出
 *         流仍为空流、输入流未被改写；`fault` 按本层契约"总是写入"故为
 *         `XN_LINK_FAULT_NONE`）；**只判有限性**——`zSafeGlobal <= 0`（由块计
 *         划推得）与 `maxGrowFactor <= 0`（不限预算）都是**合法语义**，不夹值、
 *         不换缺省、不静默忽略。**判据分域**：选项域 5 项**恒判**（入口级读
 *         域、与数据无关；同层 `Corner.cpp` 的 `sApplyOptsFinite`、
 *         `Smooth.cpp` 的 `sSmoothFieldsFinite` 同此约定）；块域按**读取条件
 *         的镜像**判——`zTop` **恒判**（安全高度的唯一来源）；`wallNormal`
 *         **仅当** `wallRamp != 0` 且该块 `hasWall != 0` 且该块会被当作
 *         `prev` 读（`i < nBlocks - 1`）时判；`zBottom` / `bbMin` / `bbMax`
 *         本入口**不读** ⇒ 不判（不误拒）。
 *         **待裁**——① 选项域**恒判**与**数据条件判**的取舍：`wallClearance`
 *         在 `wallRamp == 0` 时本入口不读，本实现按同层既有约定**恒判** ⇒ 与
 *         探针初判（"未读 ⇒ 不拒"）**相反**（改前实测为 `XN_OK`），属**超报**
 *         （D-98：超报 = 保守）⇒ 登记待裁；② 块 `wallNormal` 依公共头注记
 *         "**`hasWall` 时有效**"**按块判**（无壁不判），末块没有"下一块"⇒
 *         其 `hasWall` 无意义 ⇒ 不判；③ `zBottom` / `bbMin` / `bbMax` 不读
 *         不判。
 *      ⑦ **工位标记与"切块首条打 CUT"的取舍**（D-149）——四段：
 *         **现象**——`XnLinkKind` 是**单值**枚举 ⇒ 一条 Move 只能带一个标记 ⇒ 当
 *         切块首条 Move 该带 `XN_LINK_CUT`（本层 R3）又该带 `XN_LINK_STATION`
 *         （工位/换面段开始）时二者**不可兼得**；改前本层**无条件覆盖**（补打 CUT
 *         ⇒ 工位标记丢失；下降段按"首条是否为 CUT"二选一 ⇒ 首条是 STATION 时降为
 *         NONE；首条是接近快移时被**整体跳过** ⇒ 标记所在的 Move 从产出里消失）
 *         ⇒ 产出流里工位标记**个数归零** ⇒ 写出器**不切换工件坐标系** ⇒ 换面处
 *         坐标跳变不可见 ⇒ **程序与刀路不一致 ⇒ 实际过切**。
 *         **依据**——D-149（工位标记必须存活到写出器；写出器按标记切换工件坐标系）
 *         与本层"两侧代价不对等"的取舍（工位标记丢失 = 过切；CUT 丢失 = 分段略粗）。
 *         **处置**——**工位标记优先**（STATION > CUT > RETRACT > NONE）：带
 *         `XN_LINK_STATION` 的 Move **不被补打的 CUT 覆盖**（CUT 让位）；该切块的
 *         CUT 标记**顺延到块内下一条不带工位标记的 Move**（若整块都带工位标记则
 *         该块无 CUT）；被改写的切块首条（接近快移 ⇒ 三段式下降段）由**下降段承担**
 *         工位标记（终点相同 ⇒ 几何位置逐位不变）。**数量守恒 / 顺序守恒 / 不后移**
 *         三条不变量落地；**输入无工位标记 ⇒ 产出逐字节不变**。
 *         **待裁**——"CUT 让位后**顺延**"与"CUT **直接丢弃**"两种处置的下游差异
 *         （`Smooth.cpp` 以 `XN_LINK_CUT` 划分切块 ⇒ 顺延时该切块的首条 Move 归入
 *         上一块）尚未裁决；本实现取**顺延**（保住"每个切块都带 CUT"这一既有性质）。
 *      ⑧ **连接段的起点取"上一块的**首点**"而非末点**（**W142 已关闭**）——四段：
 *         **现象**——块循环末尾 `cur = approach;`（`approach` = **该块首条**的 `pt`）
 *         ⇒ 下一块的连接段（抬刀/横移/下降）**从上一块的首点**起算，而 IR 链上
 *         刀具此时在上一块的**末点** ⇒ 连接段的首条快移（抬刀组首条）的**起点**
 *         与实际刀位不符 ⇒ 抬刀段**退化为斜快移**（实测：(5,0,0) → (0,0,2)，而
 *         竖直抬刀应是 (5,0,0) → (5,0,2)）⇒ 蹭壁 / 撞刀方向（D-98：漏报 = 过切）；
 *         更糟的情形：上一块**末点已下到切削深度**而**首点仍在安全高度** ⇒ 抬刀段
 *         被**静默省略** ⇒ 横移快移**在切削高度横穿**。
 *         **依据**——《08 篇》§6.1 的两级安全高度（连接段应自**实际刀位**起算）+
 *         本文件头"抬刀组是三段式，**不允许一条斜着的快移**"。
 *         **处置**——**W142 已改**：块循环末尾 `cur` 取**上一块末点的 `pt`**（＝块内
 *         最后一条 Move 的终点 ＝ IR 链上的实际刀位）⇒ 抬刀组首条的起点 ≡ 实际
 *         刀位（**逐块可验**），抬刀段恒为**竖直**。**作用域**：改动**只落在连接
 *         段** ⇒ **无工位标记**刀路的产出除"连接段起点"外**逐字节不变**（实测：
 *         黄金参考流 8 条里**只有**抬刀组首条的**终点 X** 由 0.0 变 5.0，其余 7 条
 *         memcmp 相同）；工位标记链路的**数量守恒 / 顺序守恒 / 不后移**三条不变量
 *         仍全绿。
 *         **待裁**——① 三段式的**横移段**与"切块首条本身是接近快移"的**让位关系**：
 *         当下降段未产出但横移段产出时（刀位在安全高度、XY 与接近点不同），被保留
 *         的切块首条接近快移在 IR 链上成为**零长** Move（本实现照此执行：工位标记
 *         必须**原地保留** ⇒ 不得跳过它）；是否让横移段在这种情况下**让位**给该条
 *         （可消除零长条，但会改变产出结构）**未裁决**；② 壁面爬升的**偏置基点**：
 *         贴壁偏置现取**实际刀位**（同本条修复），其与"墙顶"的近似关系见缺口 ②。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、motion/toolpath、motion/link
 *  导出:   XnLink_Default / _Connect
 *  不变量: 产出流中横移快移段的终点 Z 不低于其连接的安全高度；
 *          抬刀组首条带 `XN_LINK_RETRACT`；切块首条带 `XN_LINK_CUT`
 *          （**该首条同时带工位标记时，工位标记优先**——见说明段与缺口 ⑦）；
 *          **产出流里 `XN_LINK_STATION` 的个数 == 输入流里的个数，且其相对顺序
 *          与输入一致**（工位序号因此不破；标记不后移到下一工位的几何里）；
 *          **抬刀组首条的起点 ≡ 上一块末点（实际刀位）**（W142：抬刀段恒竖直）；
 *          `jointValid` 恒为 0
 *  线程:   ctx-confined（读输入流、产出新流；不改写输入）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev5  **W142：连接段的起点取"上一块的**末点**"（实际刀位）**——
 *                     修"抬刀组首条退化为**斜快移**"的缺陷：块循环末尾 `cur` 由
 *                     **该块首点**改为**该块末点**（＝IR 链上的实际刀位）⇒ 抬刀组
 *                     首条的起点 ≡ 实际刀位（**逐块可验**），抬刀段恒为竖直。
 *                     **作用域**：改动**只落在连接段** ⇒ **无工位标记**刀路的产出
 *                     除"连接段起点"外**逐字节不变**（黄金参考流 8 条里**只有**抬刀
 *                     组首条的**终点 X** 由 0.0 变 5.0，其余 7 条 memcmp 相同）；工位
 *                     标记链路的**数量守恒 / 顺序守恒 / 不后移**三条不变量仍全绿。
 *                     缺口 ⑧ 由"本波未改"改为"**W142 已关闭**"（残余待裁两条已登记）
 *      2026-10-20  rev4  **W119 / D-149：工位标记（`XN_LINK_STATION`）贯通连刀层**：
 *                     修"连刀吞掉工位标记"的三处——① `markCut` 补打 CUT **覆盖**
 *                     首条的 STATION；② 下降段按"首条是否为 CUT"二选一 ⇒ 首条是
 *                     STATION 时降为 NONE；③ 首条是接近快移时被**整体跳过** ⇒ 标记
 *                     所在的 Move 从产出里**消失** ⇒ 产出流里工位标记**个数归零** ⇒
 *                     写出器**不切换工件坐标系** ⇒ **程序与刀路不一致 ⇒ 实际过切**。
 *                     **处置**——工位标记优先（STATION > CUT > RETRACT > NONE）+
 *                     "标记骑在其 Move 的身份上"的放置规则（见说明段）；**数量守恒 /
 *                     顺序守恒 / 不后移**三条不变量落地；**输入无工位标记 ⇒ 产出
 *                     逐字节不变**（既有判据与错误码一字未动）
 *      2026-10-20  rev3  **第三类浮点入参（D-94）守卫**：`XnLinkOpts` 的 5 个
 *                     `double` 与**块计划** `XnLinkBlock` 的 `zTop` / `wallNormal`
 *                     补 `isfinite` 守卫（`sLinkFieldsFinite`），置于**任何落笔
 *                     之前** ⇒ 失败时输出流仍为空流、输入流未被改写；新增拒绝
 *                     统一 `XN_BAD_PARAM`（D-102 ①）；**判据与错误码一字不动**
 *                     （既有守卫与全部有限值路径的行为逐位不变，见文件头缺口 ⑥）
 *      2026-10-20  rev2  **清掉「读枚举判越界」UB（IR 载荷侧）**：本文件读 `XnMove`
 *                     的枚举字段（`kind` / `link`）一律改**按位取值**（`sEnumRaw`）
 *                     + **按整数值**判。**判据与错误码一字不动**（越界取值走既有
 *                     分支 ⇒ 确定性、与 pristine 的可观测行为逐位相同）。
 *      2026-10-19  rev1  初版（L7 运动合成实现组：两级安全高度与三段式连刀）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Motion/Link.h"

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
constexpr double kTinyEps = 1e-12;  ///< 零长段判据

// ── 几何工具 ──────────────────────────────────────────────────────────────
/// 两点距离
double sDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 三维向量长度
double sLen(const XnVec3& v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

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

/// 产出膨胀预算校验（超预算 ⇒ XN_OVERFLOW；见文件头缺口 ⑤）
bool sWithinBudget(const XnLinkOpts* opts, int32_t inCount, int32_t outCount)
{
    if (opts->maxGrowFactor <= 0.0) {
        return true;                                // <= 0 表示不限
    }
    const double limit = static_cast<double>(inCount) * opts->maxGrowFactor;
    return static_cast<double>(outCount) <= limit;
}

/// 公共入参校验
XnStatus sValidateCommon(const XnLinkOpts* opts, const XnLinkPlan* plan,
                         const XnToolpath* in, XnToolpath* out)
{
    if (opts == nullptr || plan == nullptr || in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnLinkOpts))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    if (plan->nBlocks <= 0 || plan->blocks == nullptr) {
        return XN_BAD_PARAM;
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

/// 块计划必须连续覆盖输入流（错位的计划会产出错位的刀路）
bool sPlanCoversStream(const XnLinkPlan* plan, int32_t nMoves)
{
    int32_t expect = 0;
    for (int32_t i = 0; i < plan->nBlocks; ++i) {
        const XnLinkBlock& b = plan->blocks[i];
        if (b.count <= 0 || b.first != expect) {
            return false;
        }
        expect += b.count;
    }
    return expect == nMoves;
}

/// 连刀入口（`XnLink_Connect`）的浮点入参守卫
///
/// @note **选项域恒判**（5 个 `double`）：`zSafeGlobal` / `clearance` /
///       `zLocalRise` / `wallClearance` / `maxGrowFactor`——本入口的**读域**即
///       选项全部 5 项；守卫置于**入口层**、**与数据无关**（同层 `Corner.cpp`
///       的 `sApplyOptsFinite`、`Smooth.cpp` 的 `sSmoothFieldsFinite` 同此约定：
///       字段属不属本入口的读域是**入口级**判定，不随分支条件放宽）。
///       **只判有限性**：`zSafeGlobal <= 0`（由块计划推得）与
///       `maxGrowFactor <= 0`（不限预算）都是**合法语义** ⇒ 不夹值、不换缺省、
///       不静默忽略。
/// @note **块域按"读取条件的镜像"判**：`zTop` **恒判**（全局安全高度与局部
///       安全高度的唯一来源，契约未给条件有效注记）；`wallNormal` **仅当
///       `wallRamp != 0` 且该块 `hasWall != 0` 且该块会被当作 `prev` 读
///       （`i < nBlocks - 1`）时才判**——公共头注记"`hasWall` 时有效"⇒ 无壁
///       时该字段本无意义（不拒）；末块没有"下一块"⇒ 其 `hasWall` 无意义。
/// @note `zBottom` / `bbMin` / `bbMax` 本入口**不读** ⇒ 不判（不误拒）。
/// @note 现象 / 依据 / 处置 / 待裁的**四段全文**见文件头缺口 ⑥。
bool sLinkFieldsFinite(const XnLinkOpts* o, const XnLinkPlan* plan)
{
    if (!isfinite(o->zSafeGlobal) || !isfinite(o->clearance) ||
        !isfinite(o->zLocalRise) || !isfinite(o->wallClearance) ||
        !isfinite(o->maxGrowFactor)) {
        return false;
    }
    for (int32_t b = 0; b < plan->nBlocks; ++b) {
        const XnLinkBlock& blk = plan->blocks[b];
        if (!isfinite(blk.zTop)) {
            return false;                          // 安全高度的唯一来源
        }
        if (b + 1 >= plan->nBlocks) {
            continue;                               // 末块不会被当作 prev 读
        }
        if (o->wallRamp != 0 && blk.hasWall != 0 &&
            (!isfinite(blk.wallNormal.x) || !isfinite(blk.wallNormal.y) ||
             !isfinite(blk.wallNormal.z))) {
            return false;                           // 贴壁爬升的法向
        }
    }
    return true;
}

}  // namespace

// ── 填入连刀选项的默认值 ─────────────────────────────────────────────────
extern "C" XnStatus XnLink_Default(XnLinkOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    XnLinkOpts o = {};
    o.structSize     = static_cast<int32_t>(sizeof(XnLinkOpts));
    o.pad0           = 0;
    o.zSafeGlobal    = 0.0;                         // <= 0 表示由块计划的 zTop 推得
    o.clearance      = 2.0;                         // 安全高度之上的余量 2 mm
    o.zLocalRise     = 2.0;                         // 局部抬升 2 mm
    o.wallClearance  = 1.0;                         // 贴壁偏置 1 mm
    o.maxGrowFactor  = 1.5;                         // 膨胀预算 1.5×
    o.wallRamp       = 0;                           // 默认不走壁面爬升
    o.markCut        = 1;                           // 默认补打 XN_LINK_CUT
    o.pad1           = 0;
    *opts = o;
    return XN_OK;
}

// ── 按块计划把切块连接成一条可安全执行的刀路流 ───────────────────────────
extern "C" XnStatus XnLink_Connect(const XnLinkOpts* opts, const XnLinkPlan* plan,
                                   const XnToolpath* in, XnToolpath* out,
                                   XnLinkFault* fault)
{
    if (fault != nullptr) {
        *fault = XN_LINK_FAULT_NONE;               // 本入口总是写入 fault
    }
    XnStatus st = sValidateCommon(opts, plan, in, out);
    if (st != XN_OK) {
        return st;
    }
    /* **第三类浮点入参（D-94）**：校验置于**任何落笔之前**（本入口会往输出流里
       推 Move）⇒ 失败时输出流仍为空流、输入流未被改写；`fault` 按本层契约
       "总是写入它" ⇒ 失败时仍为 `XN_LINK_FAULT_NONE`（本层无"入参非有限"的
       失败分类；新增拒绝统一 `XN_BAD_PARAM`，见 D-102 ①）。 */
    if (!sLinkFieldsFinite(opts, plan)) {
        return XN_BAD_PARAM;
    }
    const XnLinkOpts* o = opts;
    const int32_t n = XnToolpath_Count(in);
    if (!sPlanCoversStream(plan, n)) {
        if (fault != nullptr) {
            *fault = XN_LINK_FAULT_PLAN;            // 计划与输入流不自洽
        }
        return XN_BAD_PARAM;
    }

    // ── 全局安全高度：各块 zTop 的最大值 + 余量 ──────────────────────────
    double zSafeGlobal = o->zSafeGlobal;
    if (!(zSafeGlobal > 0.0)) {
        double maxTop = 0.0;
        bool first = true;
        for (int32_t b = 0; b < plan->nBlocks; ++b) {
            const double t = plan->blocks[b].zTop;
            if (first || t > maxTop) {
                maxTop = t;
                first = false;
            }
        }
        zSafeGlobal = maxTop + o->clearance;
    }

    int32_t outCount = 0;
    XnVec3 cur = {0.0, 0.0, 0.0};                   // 刀具当前位置
    XnAxis lastAxis = {0.0, 0.0, 1.0};              // 上一条 Move 的刀轴（R5 复制）
    XnMove lastMove = {};                           // 上一条 Move（快移继承其字段）
    bool haveLast = false;
    bool cutMarked = false;                         // 当前切块已带 CUT 标记

    // 产出一条 Move（并校验膨胀预算）
    auto emit = [&](XnMove& m) -> XnStatus {
        const XnStatus pushSt = XnToolpath_Push(out, &m);
        if (pushSt != XN_OK) {
            return pushSt;
        }
        outCount += 1;
        if (!sWithinBudget(o, n, outCount)) {
            return XN_OVERFLOW;                     // 预算超限（见文件头缺口 ⑤）
        }
        lastMove = m;
        lastAxis = m.axis;
        haveLast = true;
        return XN_OK;
    };

    // 产出一条快移（继承上一条 Move 的刀号/补偿/转速；刀轴复制前值）
    auto emitRapid = [&](const XnVec3& target, XnLinkKind link) -> XnStatus {
        XnMove rap = {};
        if (haveLast) {
            rap = lastMove;
        }
        rap.kind = XN_MOVE_RAPID;
        rap.pt = target;
        rap.feed = 0.0;                             // 快移不参与进给
        rap.link = link;
        rap.jointValid = 0;
        rap.a = 0.0;
        rap.b = 0.0;
        rap.c = 0.0;
        rap.arcPlane = XN_ARC_NONE;
        rap.arcSense = XN_ARC_CCW;
        rap.arcFull = 0;
        rap.center = XnVec3{0.0, 0.0, 0.0};
        rap.radius = 0.0;
        rap.axis = lastAxis;                        // R5：快移期间刀轴保持不变
        return emit(rap);
    };

    for (int32_t b = 0; b < plan->nBlocks; ++b) {
        const XnLinkBlock& blk = plan->blocks[b];
        if (blk.count <= 0 || blk.first < 0 || blk.first + blk.count > n) {
            if (fault != nullptr) {
                *fault = XN_LINK_FAULT_PLAN;
            }
            return XN_BAD_PARAM;
        }
        // 被阻断即失败不绕行（绕行属 L6/L11）
        if (b > 0 && plan->blocks[b - 1].blocked != 0) {
            if (fault != nullptr) {
                *fault = XN_LINK_FAULT_BLOCKED;
            }
            return XN_MOTION_LINK_FAULT;
        }
        XnMove first = {};
        if (!sGet(in, blk.first, &first)) {
            return XN_BAD_PARAM;
        }
        const XnVec3 approach = first.pt;
        // 本块的**末点**（块内最后一条 Move 的终点）＝ 块内容跑完后的**实际刀位**
        // （W142）：下一块的连接段（抬刀 / 横移 / 下降）必须**自此起算** ⇒ 抬刀组
        // 首条才是**竖直**的（起点与终点同 XY），不会退化成**斜快移**。
        XnMove lastIn = {};
        if (!sGet(in, blk.first + blk.count - 1, &lastIn)) {
            return XN_BAD_PARAM;                      // 块域已在上方校验 ⇒ 不可达
        }
        const XnVec3 blockEnd = lastIn.pt;
        // 切块首条的 `link`（**按位取值**：读枚举判越界本身是 UB，D-109 ③）
        const int32_t firstLinkRaw = sEnumRaw(first.link);      // **按位取值**
        const bool firstIsStation = (firstLinkRaw == XN_LINK_STATION);
        cutMarked = false;
        for (int32_t k = 0; k < blk.count; ++k) {
            XnMove probe = {};
            if (sGet(in, blk.first + k, &probe) &&
                sEnumRaw(probe.link) == XN_LINK_CUT) {   // **按位取值**（不读枚举值）
                cutMarked = true;
                break;
            }
        }
        // 本块首条 Move 是否会被连接段替代（首条本身是快移 ⇒ 由三段式改写）
        const bool firstIsRapid = (sEnumRaw(first.kind) == XN_MOVE_RAPID);  // **按位取值**
        // 三段式的**下降段**是否产出（**工位标记是否骑在它上面**据此判定）
        bool descentEmitted = false;

        // ── 连接段（切块之间）：三段式抬刀组 ─────────────────────────────
        if (b > 0) {
            const XnLinkBlock& prev = plan->blocks[b - 1];
            // 安全高度：区域或刀号不同 ⇒ 全局；否则局部（取较高一层的 zTop）
            const bool sameRegion = (prev.regionId == blk.regionId);
            const bool sameTool = (prev.tool == blk.tool);
            double zSafe = zSafeGlobal;
            if (sameRegion && sameTool) {
                const double top = (prev.zTop > blk.zTop) ? prev.zTop : blk.zTop;
                zSafe = top + o->zLocalRise;
            }
            // 跨面连接：沿壁面法向偏移贴壁（见文件头缺口 ②：以安全高度代替墙顶）
            if (o->wallRamp != 0 && prev.hasWall != 0) {
                const double wn = sLen(prev.wallNormal);
                if (wn > kTinyEps) {
                    const XnVec3 off = {prev.wallNormal.x / wn * o->wallClearance,
                                        prev.wallNormal.y / wn * o->wallClearance,
                                        prev.wallNormal.z / wn * o->wallClearance};
                    const XnVec3 wall = {cur.x + off.x, cur.y + off.y, cur.z + off.z};
                    st = emitRapid(wall, XN_LINK_RETRACT);   // 贴壁
                    if (st != XN_OK) {
                        return st;
                    }
                    cur = wall;
                }
            }
            // ① 竖直抬到安全高度（仅当当前点低于安全高度时才插入）
            if (cur.z < zSafe) {
                const XnVec3 up = {cur.x, cur.y, zSafe};
                st = emitRapid(up, XN_LINK_RETRACT);        // 抬刀组首条
                if (st != XN_OK) {
                    return st;
                }
                cur = up;
            }
            // ② 水平横移到接近点正上方
            if (sDist(cur, approach) > 0.0 &&
                (cur.x != approach.x || cur.y != approach.y)) {
                const XnVec3 across = {approach.x, approach.y, cur.z};
                st = emitRapid(across, XN_LINK_NONE);
                if (st != XN_OK) {
                    return st;
                }
                cur = across;
                // 快移禁区：横移段的高度恒为安全高度（构造即满足，见缺口 ①）
                if (cur.z < zSafe) {
                    if (fault != nullptr) {
                        *fault = XN_LINK_FAULT_HEIGHT;
                    }
                    return XN_MOTION_LINK_FAULT;
                }
            }
            // ③ 竖直下到接近点
            if (cur.z != approach.z) {
                // 首条本身是快移时，本段即"改写"它（不再另加一条零长快移）
                // **工位标记优先**（W119 / D-149）：首条带 `XN_LINK_STATION` **且
                // 该首条将被本段替代**（首条是快移 ⇒ 原条不单独产出）⇒ **下降段**
                // （= 改写后的替身；终点同为接近点 ⇒ 几何位置逐位不变）**承担**该
                // 工位标记；首条**不是**快移时原条仍单独产出（仍带该标记）⇒ 下降段
                // **不**带标记（否则一个工位会有**两个**标记 ⇒ 工位序号全体错位）。
                const XnLinkKind link = (firstLinkRaw == XN_LINK_STATION)  // **按位取值**
                                            ? (firstIsRapid ? XN_LINK_STATION : XN_LINK_NONE)
                                            : ((firstLinkRaw == XN_LINK_CUT)
                                                   ? XN_LINK_CUT
                                                   : XN_LINK_NONE);
                st = emitRapid(approach, link);
                if (st != XN_OK) {
                    return st;
                }
                descentEmitted = true;
                cur = approach;
            }
        }

        // ── 本块内容 ─────────────────────────────────────────────────────
        // **工位标记原地保留**（W119 / D-149）：切块首条是接近快移、但三段式的
        // **下降段未产出**（三段式为空 ⇒ 该首条**并未被改写**）⇒ **不跳过它**
        // ⇒ 否则它连同工位标记一起从产出里**消失**（数量守恒被破）。它的终点 ==
        // 接近点 == 本层口径下的当前点（`cur`）⇒ 在本层口径下是**零长**快移；
        // **几何位置不变**（见文件头缺口 ⑧：`cur` 取上一块**首点**⇒ IR 链上未必零长）。
        const bool keepStationFirst = (firstIsStation && !descentEmitted);
        for (int32_t k = 0; k < blk.count; ++k) {
            XnMove mv = {};
            if (!sGet(in, blk.first + k, &mv)) {
                return XN_BAD_PARAM;
            }
            if (b > 0 && k == 0 && firstIsRapid && !keepStationFirst) {
                // 接近快移已被三段式改写（其终点即接近点）⇒ 不再另加
                continue;
            }
            // **工位标记优先**（W119 / D-149）：带 `XN_LINK_STATION` 的 Move
            // **不被补打的 CUT 覆盖**（CUT 让位）⇒ 工位标记的个数与顺序不破；
            // 该切块的 CUT 标记**顺延**到块内下一条不带工位标记的 Move。
            if (o->markCut != 0 && !cutMarked &&
                sEnumRaw(mv.link) != XN_LINK_STATION) {      // **按位取值**
                mv.link = XN_LINK_CUT;                 // 切块首条 Move 打 CUT（R3）
                cutMarked = true;
            }
            st = emit(mv);
            if (st != XN_OK) {
                return st;
            }
        }
        cur = blockEnd;                               // 当前位置推进到**块末**（实际刀位，W142）
    }

    // ── 末块之后：抬刀到全局安全高度（带 XN_LINK_RETRACT）───────────────
    const XnLinkBlock& lastBlk = plan->blocks[plan->nBlocks - 1];
    if (lastBlk.blocked != 0) {
        if (fault != nullptr) {
            *fault = XN_LINK_FAULT_BLOCKED;
        }
        return XN_MOTION_LINK_FAULT;
    }
    XnMove lastMoveIn = {};
    if (!sGet(in, n - 1, &lastMoveIn)) {
        return XN_BAD_PARAM;
    }
    cur = lastMoveIn.pt;
    if (cur.z < zSafeGlobal) {
        const XnVec3 up = {cur.x, cur.y, zSafeGlobal};
        st = emitRapid(up, XN_LINK_RETRACT);
        if (st != XN_OK) {
            return st;
        }
    }
    return XN_OK;
}
