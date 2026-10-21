/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   PostXf.h
 *  模块:   ik（L8 机床运动学） / ik（机床坐标变换与后处理映射）
 *  职责:   工件系到机床系的复合变换、换面/换装夹的工位变换、IK 解到 NC 的映射
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **刀轨存工件系，机床系由变换得出**（ADR-5）。换机床时只换 `partFrame`
 *      与运动链，刀轨本身不动——这是"一条刀轨多机复用"的技术前提。因此本层
 *      的职责不是"再算一遍坐标"，而是把**已解出的刀轨**与**选定的机床**之间
 *      的那层变换显式化：谁在哪个坐标系里、换面后往哪转、NC 该写什么。
 *
 *      **复合变换的次序不可交换**：`p_machine = T_part · T_wcs · p_work`。
 *      先 `T_wcs`（工件系内部：绕 z 转 `rotary`、平移 `shift`、按 `frame`
 *      定位），再 `T_part`（工件安装到机床）。次序写反会得到"位置对、方向
 *      错"或反之的结果——这类错误在五轴上表现为刀轴始终差一个固定角，
 *      极难排查。
 *
 *      **换面/换装夹是多工位问题，不是多坐标系问题**：换面后**刀轨不变**，
 *      变的是"这个刀轨相对哪个工位"。故本层用工位（`XnIkStation`）承载
 *      每次装夹的工件系，换面即换工位。**换面处工件系的重定向在刀路 IR
 *      里不可见**——现有链接标记无法表达"此处工件系变了"，仿真与后处理会
 *      把坐标跳变当成连续运动，上机表现是工件突然转到另一个方位。该缺口
 *      已登记（09 篇 D-02），本层不私改已冻结的 IR 头。
 *      **D-135**：站位的浮点承载此前**全树无消费点**（`SelectStation` 只回传
 *      借用视图）⇒ 换面换装夹的**安装位姿不可表达**。⇒ 新增
 *      `XnIkXf_ComposeStation`（**追加式**，零破坏）把站位自带的 `wcs`/`part`
 *      落进复合变换 ⇒ **"换面即换工位"可执行**；**逐刀位**的工位归属
 *      （`XnIkMoveSolve.station`）与 **IR 换面标记**（`XN_LINK_STATION`）已
 *      于 0.2.0 第 8 项**接通**（W111 / D-149）；**仿真侧按工位分段**仍属
 *      0.2.0 待做清单（另一波）。
 *
 *      **后处理要的不是角度而是"这段运动是什么"**：`XnMove` 的 A/B/C 与
 *      `jointValid` 是 L8 就地回填给 L10 的（ADR-5：角度与刀位一一对应，
 *      内嵌可避免两者失步）。而"哪些姿态是解出的、哪些是锁定保持的、是否
 *      发生过等效替换"这三件事**不能**靠 A/B/C 看出来——它们在状态与计数
 *      里。故本层额外给出逐刀位的机床系记录，供 L9 仿真与 L10 写 G54 用。
 *
 *      **非有限浮点入参一律拒**（D-94 结构体承载浮点审计；D-123 ⑦ 补记）：
 *      ① `XnIkXf_Compose` 读 `chain->partFrame`（**十二个**分量）与 `wcs`
 *      （`frame` 十二分量 + `shift[3]` + `rotary`）⇒ 非有限 ⇒ `XN_BAD_PARAM`，
 *      失败时 `out` 未改写；⚠️ `chain->toolFrame` 本入口**不读** ⇒ **不拒**
 *      （对不读的字段做非有限校验属**过度校验**）；
 *      ② `XnIkXf_ApplyPoint` / `XnIkXf_ApplyAxis` 读 `xf`（`part` 十二 +
 *      `wcs` 十六分量）与点 / 方向的三分量；
 *      ③ `XnIkXf_SwappedWcs` 读 `base`（`XnWcs` 全部浮点）、`rotaryDeg`
 *      与 `shift` 的三分量；
 *      ④ `XnIkXf_SolveMove` / `XnIkXf_SolvePath` 读 `XnIkOpts`（`tolDeg`、
 *      `work` 十二分量、`prev[]` 被读槽位）与刀位 / 刀轴的三分量。
 *      **只报错、绝不修正**（不夹 0、不换缺省）；**全零与 `<= 0` 仍是合法值**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine、
 *           motion/toolpath、ik/ik、ik/inverse
 *  导出:   XnIkXf、XnIkStation、XnIkMoveSolve、XnIkPathReq、XnIkXf_Compose、
 *          XnIkXf_ComposeStation、XnIkXf_ApplyPoint、XnIkXf_ApplyAxis、
 *          XnIkXf_SwappedWcs、XnIkXf_SelectStation、XnIkXf_SolveMove、
 *          XnIkXf_SolvePath
 *  不变量: 变换恒为**刚体变换**（旋转保长度、平移不改变方向）；`XnIkXf`
 *          的 `part` 取自 `chain.partFrame`（`Compose`）**或** `station.part`
 *          （`ComposeStation`，**站位优先**）；`XnIkMoveSolve.joints` 恒按
 *          物理串联序、长度 == 链内关节数；`XnIkMoveSolve.tip`/`axis` 恒在
 *          **机床系**；`XnIkMoveSolve.station` 恒为**逐刀位**工位号
 *          （批量解算：标记**之前**为 -1、**标记本身及其后**为该工位号、
 *          **无标记**全为 -1；单点入口恒 -1）
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev8  **只加注释**（W135，零 ABI、零布局变化）：在
 *                    `XnIkXf.wcs` 与 `XnIkXf_SwappedWcs` 附近**追加**一条注记——**「原始
 *                    用途」的现状**（`PostXf.cpp` 明写 **swapped 未实现**、`swapRot`
 *                    **恒未使用** ⇒ `preRotDeg` 的"替 ΔR 通知后处理"这一原始用途**现无
 *                    生产者**）⇒ **当前**以 `wcs.rotary` 为唯一权威承载点（`09 篇` 的
 *                    规定）；待 L9 真正产出 SWAPPED 后，若上游**改用门面通道**通知 ΔR ⇒
 *                    **必须**同时把机床侧 `wcs.rotary` 置零（否则命中「二选一」守卫）⇒
 *                    **登记为待裁**。另补三条**残余**（`frame.z` 不平行 +Z 时退化为两轴
 *                    复合、`jointValid=1` 路径独立不自洽、装夹角归属取决于控制器侧 G54
 *                    约定而本仓库无权威文本）。
 *      2026-10-21  rev7  **著录 W126 的新契约**（零 ABI、零布局变化；**只加注释**）：
 *                    `XnIkXf_SolvePath` 的 @note 补上「**逐元素**校 `structSize`」的
 *                    三条口径（0 ⇒ 未预置 ⇒ 沿用现状；相符 ⇒ 正常；**非 0 且不符**
 *                    ⇒ `XN_BAD_PARAM`，与单点入口**同码**）——此前头里只写了
 *                    "`out->structSize` 必须为 `sizeof(XnIkMoveSolve)`"（**单数**，
 *                    指 `req->out` 本身）⇒ **新行为未在冻结头里著录**（契约先行缺口）。
 *                    起因见 rev5 的措辞订正与 23 篇 D-161 ①：「末尾追加」**不等于**
 *                    「零破坏」——本入口**按 sizeof 步长寻址** ⇒ 旧布局调用方**被越界写**
 *                    ⇒ 故必须逐元素校版本头。
 *      2026-10-20  rev6  **注释订正**（零 ABI、零行为变化）：`station` 字段的尾随
 *                    注释原写"0 起 = 第 1 个 `XN_LINK_STATION` 标记**之前**"——
 *                    **字面读作"工位 0 = 标记之前"**，与实现语义（**标记之前 = -1**，
 *                    标记**本身**属新工位）**相抵**。⇒ 改为"0 起 = 第 1 个
 *                    `XN_LINK_STATION` 标记**所开启**的工位；该标记**之前**的刀位
 *                    为 -1"。**类型、位置、偏移、语义一个未改**（W111 交付时按
 *                    负责人逐字指定照抄并**如实报出**该歧义 ⇒ 订正在此）。
 *      2026-10-20  rev5  W111 / D-149（0.2.0 清单第 8 项后半）：`XnIkMoveSolve`
 *                    **末尾追加** `station`（逐刀位工位号；偏移 112、尺寸
 *                    112→120、对齐仍 8）——**只追加**，既有字段与顺序**一个
 *                    未动** ⇒ 对既有调用方零破坏。批量解算 `XnIkXf_SolvePath`
 *                    按 `XN_LINK_STATION` 标记逐刀位回填；单点入口
 *                    `XnIkXf_SolveMove` **无刀路上下文** ⇒ 恒 -1。
 *      2026-10-20  rev4  **行为变更**（0.2.0 清单第 6 项，IK 侧）：`XnIkXf_SelectStation`
 *                    **新增**校核 `list[seq].structSize` ⇒ 与同族 `Compose`/`SolveMove`/`SolvePath`
 *                    口径统一（此前**只校 `Compose` 等、不校本入口**）。**零布局变化**。
 *      2026-10-20  rev3  D-135：**新增** `XnIkXf_ComposeStation`（**追加式**，零
 *                    破坏）——把**工位**自带的 `wcs`/`part` 落进复合变换，接通
 *                    **换面/换装夹**的安装位姿（此前站位浮点**全树无消费点** ⇒
 *                    不可表达）；不变量随之澄清（`part` 的两个来源：链级 /
 *                    站位级，**站位优先**）；**纯追加 + 注释，零布局变化**。
 *      2026-10-20  rev2  D-123 ⑦：补**非有限浮点入参**的 `@note`（各入口读取的
 *                    浮点字段与处置；字段清单与实现一致）——**只补注释**，零 ABI
 *                    变化（未动任何字段 / 类型 / 签名）。
 *      2026-10-19  rev1  初版（阶段一：L8 坐标变换子契约冻结）
 *============================================================================*/
#ifndef XN_IK_POSTXF_H
#define XN_IK_POSTXF_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Core/Handle.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 工件系到机床系的复合变换描述（版本化）[INTERNAL]
typedef struct XnIkXf {
    int32_t structSize; ///< 必须为 `sizeof(XnIkXf)`
    int32_t station;    ///< 工位号（0 起；换面时递增；-1 = 不适用）
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    int32_t pad1;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnFrame part;       ///< 工件安装参考系（机床系；取自 `chain.partFrame`）
    XnWcs   wcs;        ///< 工件坐标系（偏置 + 旋转；取自 `chain.wcs` 或工位定义）
                        ///< ⚠️ `wcs.rotary` 是"工件系相对机床系绕 Z 的旋转角"的
                        ///<   **权威承载点**（`09 篇` 的规定）⇒ 程序侧的同量声明
                        ///<   `XnPostOpts.preRotDeg` 与之**不得同时非零**（否则命中门面的
                        ///<   「二选一」守卫 ⇒ `XN_BAD_PARAM`）；详见 `XnIkXf_SwappedWcs`
                        ///<   的 @note（「原始用途」的现状）。
} XnIkXf;

/// 加工工位（一次装夹 / 一次换面）[INTERNAL]
typedef struct XnIkStation {
    int32_t structSize; ///< 必须为 `sizeof(XnIkStation)`
    int32_t seq;        ///< 工位序号（0 起）
    int32_t flags;      ///< 位标志：bit0 = 主工位；bit1 = 换面工位
    int32_t pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnWcs   wcs;        ///< 该工位的工件坐标系（偏置 + 旋转）
    XnFrame part;       ///< 该工位的工件安装参考系（机床系）
} XnIkStation;

/// 单刀位的机床系解算记录（版本化；L9 仿真与 L10 后处理的直接输入）[INTERNAL]
typedef struct XnIkMoveSolve {
    int32_t        structSize;  ///< 必须为 `sizeof(XnIkMoveSolve)`
    XnIkStatus     status;      ///< 该刀位的求解分类
    XnIkLockedMask lockedMask;  ///< 锁死轴位掩码（bit j = 链内关节 j 锁死）
    int32_t        nJoints;     ///< 有效关节数（== 链内关节数）
    XnVec3         tip;         ///< 刀尖位置（机床系；mm）
    XnAxis         axis;        ///< 刀轴（机床系；单位向量）
    double         joints[6];   ///< 关节角（平移 mm、旋转 度；物理串联序）
    int32_t        station;     ///< 所属工位号（0 起 = 第 1 个 `XN_LINK_STATION` 标记
                                ///<   所**开启**的工位；该标记**之前**的刀位为 -1；
                                ///<   -1 = 无工位标记 / 单点入口不适用）
} XnIkMoveSolve;

/// 批量解算请求（版本化；承载明细数组与统计出参）[INTERNAL]
typedef struct XnIkPathReq {
    int32_t        structSize; ///< 必须为 `sizeof(XnIkPathReq)`
    int32_t        cap;        ///< `out` 数组容量（0 = 只要统计，不取逐点明细）
    int32_t        nOut;       ///< 输出：实际写入 `out` 的条数
    int32_t        pad0;       ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    XnIkMoveSolve* out;        ///< 逐刀位明细输出数组（可空；容量须 >= `cap`）
    XnIkPathStat*  stat;       ///< 统计输出（可空）
} XnIkPathReq;

/**
 * @brief 由运动链与工件坐标系合成"工件系 → 机床系"的复合变换。[INTERNAL]
 * @param[in]  chain 运动链（只读借用；提供 `partFrame`）。
 * @param[in]  wcs   工件坐标系（可空 ⇒ 取 `chain.wcs`）。
 * @param[out] out   接收复合变换（`out->structSize` 必须为 `sizeof(XnIkXf)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note 复合次序**不可交换**：`p_machine = T_part · T_wcs · p_work`。
 *       `T_wcs` = 绕工件系 z 轴转 `wcs.rotary` 度 → 平移 `wcs.shift`
 *       → 按 `wcs.frame` 的原点与轴向定位；`T_part` = 按 `chain.partFrame`
 *       的原点与轴向定位。
 * @note `out->part` 恒取自 `chain.partFrame`——本层**不**另设工件安装系，
 *       否则"换机床只换 `partFrame`"的复用前提（ADR-5）就被破坏了。
 * @note **非有限浮点入参一律拒**（D-94）：`chain->partFrame` 的**十二个**分量
 *       与 `wcs` 的全部浮点（`frame` 十二分量 + `shift[3]` + `rotary`）出现
 *       NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `out`**。⚠️
 *       `chain->toolFrame` 本入口**不读** ⇒ **不拒**（对不读的字段做非有限
 *       校验属**过度校验**）。**全零仍是合法值**（零偏置 / 零旋转角）。
 */
XnStatus XnIkXf_Compose(const XnKinChain* chain, const XnWcs* wcs, XnIkXf* out);

/**
 * @brief 按**工位**合成"工件系 → 机床系"的复合变换（换面 / 换装夹）。[INTERNAL]
 * @param[in]  st  工位（只读；一次装夹 / 一次换面；`st->structSize` 必须为
 *             `sizeof(XnIkStation)`）。
 * @param[out] out 接收复合变换（`out->structSize` 必须为 `sizeof(XnIkXf)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或**工位的坐标系 /
 *         安装参考系出现 `NaN` / `±Inf`（**非有限**）。
 * @note **换面即换工位**：刀轨（工件系）**不变**，换的是"这个刀轨相对哪个工位"
 *       ⇒ 本入口把**该工位自带**的工件坐标系（`st->wcs`）与工件安装参考系
 *       （`st->part`）落进复合变换 ⇒ `XnIkXf_ApplyPoint` / `_ApplyAxis` 随工位
 *       改变而改变（此前站位的浮点承载**全树无消费点** ⇒ 换面安装位姿
 *       **不可表达**，D-135）。
 * @note **与 `XnIkXf_Compose` 的分工**：两者是**不同维度**——换**机床**换
 *       **链**（`Compose` 取 `chain->partFrame` 与调用方自备的 `wcs`），换**面**
 *       换**工位**（本入口取 `st->part` / `st->wcs`，**站位优先**）。
 * @note 复合次序**不可交换**：`p_machine = T_part · T_wcs · p_work`（先 `T_wcs`
 *       再 `T_part`）——算式由既有实现承担，本入口**不重复实现**。
 * @note **非有限浮点入参一律拒**（D-94）：`st->part`（**十二个**分量）与
 *       `st->wcs`（`frame` 十二 + `shift[3]` + `rotary`）出现 `NaN` 或 `±Inf`
 *       ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `out`**（逐字节未改写）。**只报错、
 *       绝不修正**（不夹 0、不换缺省）；校验置于**任何落笔之前**。
 * @warning **工位号只到本层为止**：`out->station` 填的是工位序号；**逐刀位**
 *       的工位归属（`XnIkMoveSolve.station`）与**刀路 IR 里的换面标记**
 *       （`XN_LINK_STATION`，D-149）**已接通**（W111 / 0.2.0 第 8 项）——
 *       批量解算逐刀位回填工位号（**标记之前**的刀位为 -1，**标记本身
 *       及其后**为该工位号；**整条刀路无标记**则全为 -1）。
 *       **仍未接通**：**仿真侧按工位分段**（每工位一份残料模型）与**后处理
 *       侧按工位切换 G54 族坐标系**（09 篇 D-02）**不在本波** ⇒ 属 0.2.0
 *       待做清单的**另一波**。
 * @see XnIkXf_Compose
 * @see XnIkXf_SelectStation
 */
XnStatus XnIkXf_ComposeStation(const XnIkStation* st, XnIkXf* out);

/**
 * @brief 把工件系的点变换到机床系。[INTERNAL]
 * @param[in]  xf       复合变换（只读借用）。
 * @param[in]  pWork    工件系点（mm）。
 * @param[out] pMachine 接收机床系点（mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @note 刚体变换：距离与角度在两系间保持不变，故本函数**不做**任何缩放。
 * @note **非有限浮点入参一律拒**（D-94）：`xf` 的全部浮点（`part` 十二分量 +
 *       `wcs` 十六分量）与 `pWork` 的三分量出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，
 *       且**失败路径不改写 `pMachine`**。**为什么**——NaN 与任何值的比较恒为
 *       false ⇒ 它能**穿过**任何范围判据直入坐标变换。
 */
XnStatus XnIkXf_ApplyPoint(const XnIkXf* xf, const XnVec3* pWork, XnVec3* pMachine);

/**
 * @brief 把工件系的方向（刀轴）变换到机床系。[INTERNAL]
 * @param[in]  xf       复合变换（只读借用）。
 * @param[in]  aWork    工件系单位向量。
 * @param[out] aMachine 接收机床系单位向量。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @note **方向只受旋转影响**：`V_machine = R_part · R_wcs · V_work`，
 *       平移项对方向无贡献。实现时**不得**把点变换整套套到方向上再归一化
 *       ——那会让"零向量"变成"非零向量"，从而丢掉"此处无有效刀轴"的信息。
 * @note **非有限浮点入参一律拒**（D-94）：`xf` 的全部浮点（`part` 十二分量 +
 *       `wcs` 十六分量）与 `aWork` 的三分量出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，
 *       且**失败路径不改写 `aMachine`**。**为什么**——出参是**机床系刀轴**，
 *       非有限 ⇒ 归一化得 NaN ⇒ "此处无有效刀轴"的信息被 NaN 吞掉（下游一切
 *       比较恒假 ⇒ 缺陷静默传播）。
 */
XnStatus XnIkXf_ApplyAxis(const XnIkXf* xf, const XnAxis* aWork, XnAxis* aMachine);

/**
 * @brief 把等效替换（swapped）的预旋转角落到工件坐标系上。[INTERNAL]
 * @param[in]  base     基准工件坐标系（只读借用）。
 * @param[in]  rotaryDeg 预旋转角（度；来自 `XnIkSolveDetail.swapRot`）。
 * @param[in]  shift    附加平移（可空 ⇒ 不附加；mm）。
 * @param[out] out      接收结果（`out->structSize` 必须为 `sizeof(XnWcs)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **为什么必须落到 WCS 上**：等效替换把台角拆成"台角 − 预旋转"与
 *       "头角"，此时**工件系的 X/Y 轴方向随预旋转转了**。后处理写 G54 时
 *       必须用转后的轴向，否则程序里的工件坐标系与实际不符——表现是
 *       "工件转了但程序没转"，这类错误极难排查。
 * @note 预旋转**只改方向不改位置**：工件的安装原点在换解前后不变。
 * @note **非有限浮点入参一律拒**（D-94）：`base` 的全部浮点（`frame` 十二
 *       分量 + `shift[3]` + `rotary`）、`rotaryDeg` 与 `shift` 的三分量出现
 *       NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `out`**。**为什么**
 *       ——出参是**工件坐标系**，非有限值会一路走到后处理写出的 **G54 轴向**
 *       ⇒ "工件转了但程序没转"。**全零仍是合法值**。
 * @note **「原始用途」的现状**：`PostXf.cpp` 明写 **swapped 未实现**、`swapRot` **恒未使用**
 *       ⇒ `preRotDeg` 的"替 ΔR 通知后处理"这一原始用途**现无生产者** ⇒ ⇒ **当前**以
 *       `wcs.rotary` 为唯一权威承载点（`09 篇` 的规定）；待 L9 真正产出 SWAPPED 后，
 *       若上游**改用门面通道**通知 ΔR ⇒ **必须**同时把机床侧 `wcs.rotary` 置零
 *       （否则命中「二选一」守卫）⇒ **登记为待裁**。
 * @note **残余 ①**：`XnWcs.frame.z` **不平行于 +Z** 时（实测 T 组：两路旋转轴**不同**
 *       ⇒ 不再等价）⇒「重复」退化为**两轴复合**，合法性转由**宿主意图**决定 ⇒ 引擎
 *       **无法判定** ⇒ 门面的「二选一」守卫**仍应触发**（**保守报错**）。
 * @note **残余 ②**：`jointValid=1` 路径**独立不自洽**（门面的 α 改**坐标但不改 A/B**，
 *       而机床侧 β **静默无效**）⇒ 门面**无法**按逐刀 `jointValid` 分流 ⇒ **独立缺口**
 *       ⇒ 登记**待裁**（属另一批）。
 * @note **残余 ③**：**哪一路承载装夹角取决于控制器侧的 G54 约定** ⇒ **本仓库无权威
 *       文本** ⇒ **不能由 XN 单方裁定** ⇒ 调用方须按其控制器约定**择一**提供。
 */
XnStatus XnIkXf_SwappedWcs(const XnWcs* base, double rotaryDeg, const XnVec3* shift,
                            XnWcs* out);

/**
 * @brief 按序号取加工工位（换面 / 换装夹）。[INTERNAL]
 * @param[in]  list 工位数组（只读借用）。
 * @param[in]  n    工位数。
 * @param[in]  seq  工位序号（0 起；须 < `n`）。
 * @param[out] out  接收工位指针（**借用视图**，生命周期随 `list`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、`seq` 越界，**或 `list[seq].structSize` 不符**
 *         （**不静默按旧布局解释**——同族其它入口都校此项）。
 * @note **换面即换工位**：刀轨（工件系）不变，换的是"这个刀轨相对哪个
 *       工位"。故换面后的重解算走的是**同一条刀轨 + 另一个工位**，
 *       而不是重新生成刀路。
 * @warning **换面处的坐标跳变在刀路 IR 里不可见**：仿真与后处理若不显式
 *          知道换面点，会把"工件突然转到另一个方位"当成连续运动。
 *          该标记能力属刀路 IR（09 篇 D-02），本层不私改已冻结的 IR 头。
 */
XnStatus XnIkXf_SelectStation(const XnIkStation* list, int32_t n, int32_t seq,
                              const XnIkStation** out);

/**
 * @brief 求解单个刀位并给出机床系结果（IK + 坐标变换）。[INTERNAL]
 * @param[in]  mach 机床句柄。
 * @param[in]  mv   刀位（只读；`mv->pt` 与 `mv->axis` 在工件系）。
 * @param[in]  opts IK 选项（可空）。
 * @param[out] out  接收解算记录（`out->structSize` 必须为 `sizeof(XnIkMoveSolve)`）。
 * @return XnStatus 成功返回 `XN_OK`（**含 `AXIS_LOCKED`**）。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK ≥2 根轴同时锁死（该构型禁止运动）。
 * @retval XN_MACH_LIMIT 解超出全部行程（**不裁剪**）。
 * @note `out->tip` 与 `out->axis` 是**机床系**量：它们已含工件系到机床系的
 *       复合变换，是后处理写 G54 / 写 IJK 的直接依据。
 * @note `out->status` 为 `XN_IK_SWAPPED` 时，调用方**必须**用
 *       `XnIkXf_SwappedWcs` 把预旋转落到工件系上，否则 G54 轴向会写错。
 * @note `out->station` 恒为 **-1**：本入口**无刀路上下文**（只见单个刀位，
 *       不知其前是否已有 `XN_LINK_STATION` 标记）⇒ 工位归属**不适用**。
 * @note **非有限浮点入参一律拒**（D-94）：`opts` 的 `tolDeg` 与 `work` 帧的
 *       **十二个**分量、`prev[]` 的**被读槽位**、`mv->pt` 与 `mv->axis` 的
 *       三分量出现 NaN 或 ±Inf ⇒ `XN_BAD_PARAM`，且**失败路径不改写 `out`**。
 */
XnStatus XnIkXf_SolveMove(XnHandle mach, const XnMove* mv, const XnIkOpts* opts,
                           XnIkMoveSolve* out);

/**
 * @brief 批量求解整条刀路：就地回填 A/B/C，并可选输出逐刀位明细。[INTERNAL]
 * @param[in]     mach 机床句柄。
 * @param[in,out] tp   刀路（**可写**；就地修改 `jointValid` 与 A/B/C 字段）。
 * @param[in]     opts IK 选项（可空）。
 * @param[in,out] req  批量请求（`req->structSize` 须为 `sizeof(XnIkPathReq)`）。
 * @return XnStatus 成功返回 `XN_OK`；`req->stat` 非空且 `req->stat->nBad > 0`
 *         时返回 `XN_MACH_LIMIT`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @note **回填规则**：`XnMove` 的 A/B/C 依次对应**链中按物理串联序排列的
 *       旋转关节**（最多 3 个），**不是**链的末三个槽位——T-T 双摆台的
 *       物理序是 `[旋1][旋2][X][Y][Z]`，按"末三槽"取会把平移轴的值写进 A/B/C。
 *       ⚠️ 例子里的 `旋1`/`旋2` 是**该机的旋转轴名**（运动学举例），**不是** NC 的
 *       `A`/`B`/`C` 字（NC 的旋转字按**位置序**落位 ⇒ 见 23 篇 D-196 ⑤）。
 * @note `jointValid = 0` 的刀位表示未解出：下游**不得**沿用上一组角度
 *       （那会造成旋转轴瞬时跳变，是机床事故的成因），也不得据此出 NC。
 * @note **逐点明细数组的**长度等于刀路 Move 数**（不是只含解出的点），
 *       使调用方可以用下标直接对应；未解出的点其 `status` 为
 *       `XN_IK_NO_SOLUTION` 或 `XN_IK_OUT_LIMIT`。
 * @note **逐元素校 `structSize`**（W126 / D-161 ①）：本入口**按新步长**
 *       `sizeof(XnIkMoveSolve)` 寻址明细数组 ⇒ **旧布局的调用方会被越界写**
 *       （ASan 实测 `heap-buffer-overflow`）⇒ 故**逐元素**校版本头：
 *       ① `out[i].structSize == 0`（**未预置**）⇒ 沿用现状（引擎按当前布局代写）；
 *       ② `== sizeof(XnIkMoveSolve)` ⇒ 正常；③ 其它（**非 0 且不符**，典型是旧
 *       布局的 112）⇒ **`XN_BAD_PARAM`**（与单点入口 `XnIkXf_SolveMove` **同码**）。
 *       校验在**预检遍**、**任何落笔之前** ⇒ 失败时明细数组与 `stat` **逐字节未改写**、
 *       **刀路不被就地回填**。⇒ **调用方应按当前 `sizeof` 分配并逐元素预置版本头**。
 * @note `out[i].station` 是**逐刀位工位号**（D-149）：按 IR 头
 *       `XN_LINK_STATION` 标记**按索引升序**遍历（P6）——**标记之前**的
 *       刀位为 -1，**标记本身及其后**（直到下一个标记）属于该工位号
 *       （0 起）；**整条刀路无标记** ⇒ 全部 -1（"无工位信息"，**不是 0**）。
 * @note **非有限浮点入参一律拒**（D-94）：`opts` 的 `tolDeg` 与 `work` 帧的
 *       **十二个**分量、`prev[]` 的**被读槽位**出现 NaN 或 ±Inf ⇒
 *       `XN_BAD_PARAM`；校验在**就地回填之前** ⇒ 失败时**刀路不被回填**
 *       （任何 Move 的 `jointValid` 仍为 0）且 `req->nOut` 未被改写。
 * @note **逐 Move 的 `pt` / `axis` 本入口不判**：它们在层内经 `XnIk_LinSolve`
 *       的非有限守卫被拦（目标刀尖 NaN ⇒ 拒；解出的旋转角 NaN ⇒ 拒）⇒ 该刀位
 *       候选作废 ⇒ `jointValid` 仍为 0（**不回填 NaN**）。
 */
XnStatus XnIkXf_SolvePath(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                           XnIkPathReq* req);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IK_POSTXF_H */
