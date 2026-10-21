/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Machine.h
 *  模块:   machine（L3 机床模型） / machine（机床实体与运动链）
 *  职责:   机床构型、运动链、行程/转速限位、刀库、工件坐标系的实体定义
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **机床是刀路的"后端约束"，不是刀路的生成前提**（ADR-5）。一条刀轨在
 *      不知道任何机床的情况下生成，机床模型只在两个地方介入：① 仿真验证阶段
 *      判断碰撞与行程；② 后处理阶段做 IK 解算与限位裁剪。
 *
 *      **运动链用"轴序列 + 参考系"表达，而非硬编码拓扑枚举**。工业现场里
 *      A/C 头、A/B 台、TAB、TBT、混合头/台可达数十种变体，若每种拓扑写一个
 *      分支，代码会变成不可维护的 if 链。本头采用
 *      「线性关节序列 + 每轴的旋转/平移类型 + 轴间偏置」的**通用链模型**，
 *      A/C 头只是"两个旋转关节串在主轴上"的一种实例化，不需特判。
 *
 *      **奇异性是模型的一部分而非异常**（处置见 `XN/IK/IK.h` 的 `XnIkStatus.AXIS_LOCKED`）：
 *      当刀轴与某旋转轴共线时，A/B/C 角不唯一——此时正确行为不是报错，
 *      而是**退化为固定该轴**并由相邻刀位解连续。把它当异常会制造出
 *      大量本不该失败的刀路。
 *
 *      **单位**：行程 mm，主轴 rpm、kW/rpm，扭矩 N·m。
 *
 *      **rev2 勘误（2026-10-12，交叉校验发现）——关节序不许预设"线性在前"**：
 *      初版不变式写的是"关节数 3..6 **且首两轴必为平移**"。该前提在物理上
 *      **对 T-T（双摆动工作台）不成立**：摆台的旋转轴位于 X/Y/Z **之下**，
 *      物理串联序是 `[B][C][X][Y][Z]`。强行要求"线性在前"会导致两种坏结果——
 *      要么拒绝合法的 T-T 机床（整体叶盘主力机型），要么为其编造一条与实物
 *      不符的链（IK 结果整体偏移，且偏移量随摆角变化，**最难查的一类错**）。
 *      现改为：**关节序列 = 物理串联序**；哪几个槽位是旋转轴由 `kin` 决定，
 *      并在 `XnMachine_Create` 时**交叉校验**链与构型是否自洽。
 *      代价是 IK 求解器要按 `kin` 分派而非按槽位下标硬编码——这本来也是
 *      《09_五轴运动学设计.md》§3 的既定做法，不构成额外负担。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool
 *  导出:   XnJointType、XnJoint、XnKinType、XnKinChain、XnLimit、XnSpindle、
 *          XnAtc、XnWcs、XnMachine、XnMachineOpts、XnMachineOverride、
 *          XnMachine_Create / _Ask / _CheckJoint / _SetOverride
 *  不变量: 关节数 3..6；关节序列为**物理串联序**（见上方 rev2 勘误）；
 *          旋转轴的角度限位上下界不倒置；刀库容量 > 0；链长与关节数一致；
 *          **链中旋转轴的数量与位置须与 `chain.kin` 声明的构型一致**；
 *          机床默认倍率恒为**正因子**（`XnMachine_SetOverride` 拒非有限 / 非正值）
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev7  **D-196 ⑤：补一条"轴名 ≠ NC 字"的免责注记**（零 ABI、纯注释）：
 *                    上面 `[B][C][X][Y][Z]` 示例里的 `B`/`C` 是**该机的旋转轴名**
 *                    （运动学举例），**不是 NC 的 `A`/`B`/`C` 字** ⇒ 写出器按**物理
 *                    串联序**（**位置序**）把第 1/2/3 个旋转关节写进 NC 的 `A`/`B`/`C`
 *                    字 ⇒ 本例的第 1 个旋转关节（轴名 `B`）会写进 NC 的 `A` 字。
 *                    ⇒ 控制器 A/B/C 轴与物理串联序的对应关系**由宿主保证**（本仓
 *                    **无权威来源** ⇒ 设计级待裁；W166 查实结论见 23 篇 D-196 ⑤）。
 *                    **纯注释**：字段布局、枚举与 ABI 一字未动。
 *      2026-10-21  rev6  W153 / **D-187 ①**：**订正「缺省来源」半边**——`feedOverride` /
 *                    `rapidOverride` 的缺省来源由「`> 0` 用它 / `== 0` 取机床默认 /
 *                    `< 0` 不缩放」**改为**「**`<= 0` ⇒ 取机床默认**（机床无可用默认 ⇒
 *                    1.0 不缩放）」⇒ **与工时层既有归一逐字同款**（`src/Sim/Time.cpp`：
 *                    `feedOverride <= 0 ⇒ 取机床值 ⇒ 否则 1.0`）⇒ 门面与直调
 *                    **不再分叉**（负数与 0 **同义**）。
 *                    ⚠️ **事实归属**：「`< 0` ⇒ 不缩放」是**负责人**在 D-183 ② 的
 *                    **错规格**（从 D-89 ③ 顺手搬来，而 D-89 ③ 的语境是**没有机床
 *                    默认可回落**的旧纯函数入口）⇒ **组员照做** ⇒ **错在规格，不在
 *                    实现**；本条按 D-187 ① 订正（**其余事实未变**：机床默认倍率恒为
 *                    **正因子**，写入面仍是 `XnMachine_SetOverride`）。
 *                    **零 ABI 变化**（只改注释；`XnMachine` / `XnMachineOpts` 的
 *                    `sizeof` 与字段偏移逐字节不变）。
 *      2026-10-21  rev5  W153（D-183 ①）：追加机床默认倍率的**写入面**——新结构体
 *                    `XnMachineOverride` + 新入口 `XnMachine_SetOverride`（**两段式**：
 *                    两字段全部校验通过后才落笔 ⇒ 失败时机床状态逐字节未改写）；并把
 *                    `XnMachine.feedOverride` / `rapidOverride` 的「倍率**上限**」注释
 *                    **订正**为「机床**默认倍率**（**因子**；1.0 = 100%）」——「上限」
 *                    语义**作废**（全仓无任何判据读「上限」）。**纯追加 + 两处注释
 *                    订正 ⇒ `XnMachine` / `XnMachineOpts` 的字段偏移与 `sizeof`
 *                    逐字节不变（零 ABI 破坏）**。
 *      2026-10-21  rev4  **只改注释**（W135）：`XnWcs.rotary` 补**权威承载点**的
 *                    定位——它是"工件系相对机床系绕 Z 的旋转角"的**唯一**承载点（设计
 *                    规定 ΔR 走 `wcs.rotary`）；程序侧的同量声明 `XnPostOpts.preRotDeg`
 *                    与之**不得同时非零**（同时非零 ⇒ 重复旋转 ⇒ 门面报
 *                    `XN_BAD_PARAM`）。另补三条**残余**（`frame.z` 不平行 +Z 时退化为
 *                    两轴复合、`jointValid=1` 路径独立不自洽、装夹角归属取决于控制器侧
 *                    G54 约定而本仓库无权威文本）。**零 ABI 变化**（只加注释）。
 *      2026-10-20  rev3  W84：补注**浮点字段的有限性契约**（D-94 第三类浮点入参）——
 *                    `XnKinChain` / `XnWcs` 的浮点字段在各**消费入口**按其实际
 *                    读取的字段逐字段拒非有限（`XN_BAD_PARAM`；**既有守卫已覆盖**
 *                    的字段仍报 `XN_MACH_TOPO_BAD`，判据与错误码**原样保留**，
 *                    D-102 ①）⇒ **只改注释，零 ABI 变化**。
 *      2026-10-12  rev2  交叉校验修正：撤除"首两轴必为平移"这一**物理上不成立**
 *                    的不变式，改为"物理串联序 + 与 kin 交叉校验"（见上方勘误）
 *      2026-10-12  rev1  初版（阶段一：L3 机床契约冻结）
 *============================================================================*/
#ifndef XN_MACHINE_MACHINE_H
#define XN_MACHINE_MACHINE_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 关节类型 [STABLE]
typedef enum XnJointType {
    XN_JOINT_LINEAR = 0,  ///< 平移关节（X/Y/Z 类）
    XN_JOINT_ROTARY = 1,  ///< 旋转关节（A/B/C 类）
    XN_JOINT_MILLAR = 2   ///< 摆动关节（弧形行程；如 B 轴 ±120°）
} XnJointType;

/// 运动学构型（用于选择 IK 求解策略，非枚举硬编码）[STABLE]
typedef enum XnKinType {
    XN_KIN_TABLE_TABLE = 0,  ///< 台台（T-T）：双摆动工作台，叶轮/叶盘主流
    XN_KIN_TABLE_HEAD = 1,   ///< 台头（T-H）：工作台转 + 主轴头摆，模具五轴主流
    XN_KIN_HEAD_TABLE = 2,   ///< 头台（H-T）：主轴头转 + 工作台摆
    XN_KIN_HEAD_HEAD = 3,    ///< 头头（H-H）：双摆动主轴头
    XN_KIN_MIXED     = 4,   ///< 混合（头+台+附加轴）。**旋转关节上限 3**（见 `XnMove` rev3 勘误：IR 的 a/b/c 只容 3 个旋转关节）
    XN_KIN_3AXIS     = 5,   ///< 三轴（无旋转关节；IK 退化为恒等映射）
    XN_KIN_MILLTURN  = 6    ///< 车铣复合（主轴索引轴参与）
} XnKinType;

/** 单个关节定义 [STABLE] */
typedef struct XnJoint {
    XnJointType type;     ///< 关节类型
    XnVec3      dir;      ///< 运动方向（平移轴；旋转轴为其零位轴向）
    XnVec3      origin;   ///< 该关节相对前一关节的偏置（mm）
    double      minT;     ///< 行程下界（mm 或度）
    double      maxT;     ///< 行程上界（mm 或 度）
} XnJoint;

/** 运动链 [STABLE]
 *
 * @note **浮点字段的有限性由消费入口逐字段校验**（D-94 第三类浮点入参）：本结构
 *       体被多个入口当作**结构体入参**消费，各入口**按自己实际读取的字段**划定
 *       校验范围（⇒ 不漏拒，也不误拒）：`XnMachine_Create` 逐字段校验链的**全部**
 *       浮点字段（非有限 ⇒ `XN_BAD_PARAM`；其中**既有守卫已覆盖**的字段仍报
 *       `XN_MACH_TOPO_BAD`，判据与错误码**原样保留**，D-102 ①）；IK 层的
 *       `XnIkXf_Compose` 只**读取** `partFrame` ⇒ 只拒它（`toolFrame` 不被读取
 *       ⇒ **不拒**——对不读的字段做非有限校验属**过度校验**）。
 */
typedef struct XnKinChain {
    int32_t     nJoints;          ///< 关节数（3..6）
    XnJoint     joints[6];        ///< 关节序列（**物理串联序**；旋转轴可位于平移轴之前/之后）
                                  ///< ⚠️ **不是"线性在前、旋转在后"**——T-T 双摆台的物理序是
                                  ///< `[B][C][X][Y][Z]`（旋转轴在平移轴**之下**）。
                                  ///< 见本文件 rev2 勘误；写"线性在前"会与该勘误矛盾，
                                  ///< 且导致 IK 把平移 mm 值写进 A/B/C（09 篇 §10.1 的
                                  ///< 旧回填规则就是这么错的，已同步修正）。
                                  ///< ⚠️ **此处 `B`/`C` 是该机的旋转轴名（运动学举例），不是 NC
                                  ///< 的 `A`/`B`/`C` 字**：写出器按**物理串联序**把第 1/2/3 个
                                  ///< 旋转关节写进 NC 的 `A`/`B`/`C` 字（**位置序**）⇒ 本例的
                                  ///< 第 1 个旋转关节（轴名 `B`）会写进 NC 的 `A` 字 ⇒ 控制器
                                  ///< A/B/C 轴与物理序的对应关系**由宿主保证**（本仓无权威
                                  ///< 来源 ⇒ 设计级待裁，见 23 篇 D-196 ⑤）。
    XnKinType   kin;              ///< 构型标识（供求解器选策略）
    XnFrame     toolFrame;        ///< 刀尖参考系（刀轴零点）
    XnFrame     partFrame;        ///< 工件安装参考系
} XnKinChain;

/// 行程与限位 [STABLE]
typedef struct XnLimit {
    double  travel[6];    ///< 各轴行程（mm 或 度）
    double  feedMax[6];   ///< 各轴最大进给（mm/min 或 度/min）
    double  rapidMax[6];  ///< 各轴最大快移速度
    double  accel[6];     ///< 各轴最大加速度
} XnLimit;

/// 主轴 [STABLE]
typedef struct XnSpindle {
    int32_t  rpmMin;     ///< 最低转速（rpm，> 0）
    int32_t  rpmMax;     ///< 最高转速（rpm，>= rpmMin）
    double   powerKw;    ///< 主轴额定功率（kW）
    double   torqueNm;   ///< 最大扭矩（N·m）
    int32_t  orientable; ///< 非 0 = 支持主轴定向（M19；换刀前置位必需）
    int32_t  taper;      ///< 刀柄锥度（40 = BT40；63 = CAT40/HSK63）
} XnSpindle;

/// 刀库 / ATC [STABLE]
typedef struct XnAtc {
    int32_t capacity;   ///< 刀位数（> 0）
    int32_t nStations;  ///< 实际装刀数（<= capacity）
    int32_t initSta;    ///< 初始刀位（用于最短换刀路径排序）
    int32_t random;     ///< 非 0 = 随机换刀（任意刀位可取）
} XnAtc;

/** 工件坐标系 [STABLE]
 *
 * @note **浮点字段的有限性由消费入口逐字段校验**（D-94 第三类浮点入参）：
 *       `XnMachine_Create` 逐字段校验 `frame` 的十二个分量、`shift[3]` 的三项
 *       与 `rotary`（非有限 ⇒ `XN_BAD_PARAM`）；IK 层的 `XnIkXf_Compose` 与
 *       `XnIkXf_SwappedWcs` 同样逐字段拒非有限（`XN_BAD_PARAM`，失败时出参
 *       逐字节未改写）。`shift[3]` 是**数组**承载 ⇒ 门禁不可逐字段枚举 ⇒ 走
 *       **族级登记**（守卫仍逐元素覆盖）。
 */
typedef struct XnWcs {
    XnFrame frame;       ///< 工件坐标系（相对机床零点）
    double  shift[3];    ///< G54 偏置（mm）
    double  rotary;      ///< 工件坐标系旋转角（度）
                        ///< **这是"工件系相对机床系绕 Z 的旋转角"的权威承载点**（设计规定 ΔR 走 `wcs.rotary`）；
                        ///<   程序侧的同量声明是 `XnPostOpts.preRotDeg`，**两者不得同时非零**（同时非零 ⇒ 重复
                        ///<   旋转 ⇒ 门面报 `XN_BAD_PARAM`）。
                        ///< **残余 ①**：`frame.z` **不平行于 +Z** 时（实测 T 组：两路旋转轴**不同** ⇒ 不再
                        ///<   等价）⇒「重复」退化为**两轴复合**，合法性转由**宿主意图**决定 ⇒ 引擎**无法
                        ///<   判定** ⇒ 门面的「二选一」守卫**仍应触发**（**保守报错**）。
                        ///< **残余 ②**：`jointValid=1` 路径**独立不自洽**（机床侧 β **静默无效**）⇒ 门面
                        ///<   **无法**按逐刀 `jointValid` 分流 ⇒ **独立缺口** ⇒ 登记**待裁**（属另一批）。
                        ///< **残余 ③**：**哪一路承载装夹角取决于控制器侧的 G54 约定** ⇒ **本仓库无权威
                        ///<   文本** ⇒ **不能由 XN 单方裁定** ⇒ 调用方须按其控制器约定**择一**提供。
} XnWcs;

/// 机床实体属性（不透明句柄所指）[EVOLVING] */
typedef struct XnMachine {
    const char*   name;    ///< 机床型号（借用视图）
    XnKinChain    chain;   ///< 运动链
    XnLimit       limit;   ///< 限位
    XnSpindle     spindle; ///< 主轴
    XnAtc         atc;     ///< 刀库
    XnWcs         wcs;     ///< 工件坐标系
    double        feedOverride; ///< 机床**默认进给倍率**（**因子**，非上限；1.0 = 100%）
                        ///< **D-183 ①**：「上限」语义**作废**——全仓**无任何判据读「上限」**，
                        ///< 而 Sim 侧按 `feed *= feedOverride` 消费 ⇒ 与 `XnSimOpts.feedOverride`
                        ///< **同型同源** ⇒ 本字段是**机床默认倍率因子**。
                        ///< **缺省来源**：`XnSimOpts.feedOverride > 0` ⇒ 用该值；
                        ///< **`<= 0` ⇒ 取本字段**（机床无可用默认 ⇒ 1.0 不缩放）——
                        ///< **与工时层既有归一逐字同款**（`src/Sim/Time.cpp`：
                        ///< `feedOverride <= 0 ⇒ 取机床值 ⇒ 否则 1.0`）。
                        ///< ⚠️ **D-187 ①**：「`< 0` ⇒ 不缩放」是**我**在 D-183 ② 的
                        ///< **错规格**（从 D-89 ③ 顺手搬来，而 D-89 ③ 的语境是**没有
                        ///< 机床默认可回落**的旧纯函数入口）⇒ **已作废** ⇒ 负数与 0
                        ///< **同义**（都取机床默认）⇒ 门面与直调**不再分叉**。
                        ///< **写入面**：`XnMachine_SetOverride`（**不得**直接改本字段）。
                        ///< **非有限值由写入面拒绝**（`XN_BAD_PARAM`）。
    double        rapidOverride;///< 机床**默认快移倍率**（**因子**，非上限；1.0 = 100%）
                        ///< 口径与 `feedOverride` **逐字同构**（D-183 ①）：**因子**、缺省来源、
                        ///< 写入面、非有限拒绝，四项均见上。
                        ///< **缺省来源**：`XnSimTimeOpts.rapidOverride > 0` ⇒ 用该值；
                        ///< **`<= 0` ⇒ 取本字段**（机床无可用默认 ⇒ 1.0 不缩放）——
                        ///< **与工时层既有归一逐字同款**（`src/Sim/Time.cpp` 的快移侧：
                        ///< `rapidOverride <= 0 ⇒ 取机床值 ⇒ 否则 1.0`）。
                        ///< ⚠️ **D-187 ①**：负数与 0 **同义**（都取机床默认）——
                        ///< 「`< 0` ⇒ 不缩放」是我在 D-183 ② 的**错规格**，**已作废**。
                        ///< ⚠️ **门面 `XnSimOpts` 没有 `rapidOverride` 字段**（D-187 裁定 B：
                        ///< 本轮不开新入口）⇒ 本字段的缺省来源**只**在**时间层**那一条 ⇒
                        ///< 宿主**不能**逐次调用门面显式指定快移倍率（**只能**改机床默认来
                        ///< 影响它）⇒ **已登记为待裁**。
    int32_t       settleTimeMs; ///< 定位稳定时间（ms；影响仿真与工时）
} XnMachine;

/// 机床创建选项（版本化）[EVOLVING]
typedef struct XnMachineOpts {
    int32_t      structSize; ///< 必须为 `sizeof(XnMachineOpts)`
    const char*  name;       ///< 机床型号（可空）
    XnKinChain   chain;      ///< 运动链
    XnLimit      limit;      ///< 限位
    XnSpindle    spindle;    ///< 主轴
    XnAtc        atc;        ///< 刀库
    XnWcs        wcs;        ///< 工件坐标系
} XnMachineOpts;

/** 机床倍率状态（**因子**，非上限；D-183 ①）[EVOLVING]
 *
 * @note **两个字段都是「倍率因子」**（1.0 = 100%），**不是上限**——全仓无任何判据读「上限」。
 * @note **写入面**：本结构体是 `XnMachine_SetOverride` 的**唯一**入参 ⇒ 推荐**读-改-写**：
 *       `XnMachine_Ask` 读旧值 → 改其中一个字段 → `XnMachine_SetOverride` 写回。
 * @note **随工程持久化**：两个字段都住在 `XnMachine` 里 ⇒ 工程存盘**自动**带上
 *       （`src/IO/Project.cpp` 既有持久化路径）⇒ 本入口**零 IO 改动**。
 * @note **W153 事实订正（与上一条相抵 ⇒ 以本条为准）**：`src/IO/Project.cpp` 持久化的
 *       是**另一套结构体** `XnProjectMachine`（`include/XN/IO/Project.h`），它与
 *       `XnMachine` 实体**无任何数据通路** ⇒ 本入口写入的倍率**不会**随工程存盘
 *       ⇒ 宿主从工程文件驱动倍率**另立条目**（D-182 ③ 阴性结论）。IO 层**零改动**。
 * @note **层级职责（追加裁定 ② / D-187 ① 订正）**：机床默认的回落**只发生在门面**
 *       `XnSim_Run` / `XnSim_RunStations`（**有**机床句柄）⇒ 门面**先解析**出最终
 *       因子、再作为**既有实参**传给工时层；**直调** `XnSimTime_EffectiveFeed` /
 *       `XnSimTime_EffectiveFeedEx` **无机床句柄** ⇒ 其倍率实参 `0` = **不缩放**
 *       （**物理上无法**读机床默认）⇒ 该**纯函数族不参与**回落。
 *       `XnSimTime_Compute` / `XnSimTime_ComputeStations` **自带** `opts->mach` ⇒ 其
 *       `opts->feedOverride <= 0` = **取机床默认**（`Sim/Time.h` 的既有注释）⇒
 *       **与门面的解析逐字同款** ⇒ **两条路径不再分叉**（D-187 ①）。
 */
typedef struct XnMachineOverride {
    int32_t structSize;    ///< 必须为 `sizeof(XnMachineOverride)`；版本化打头
    double  feedOverride;  ///< 机床默认进给倍率（因子；**必须有限且 > 0**；1.0 = 100%）
    double  rapidOverride; ///< 机床默认快移倍率（因子；**必须有限且 > 0**；1.0 = 100%）
} XnMachineOverride;

/**
 * @brief 创建机床实体。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts 创建选项（`opts->structSize` 必须为 `sizeof(XnMachineOpts)`）。
 * @param[out] out  接收机床句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或本批新增覆盖的浮点
 *         字段为 NaN / ±Inf**（行程限位表、刀尖与工件参考系、工件坐标系的
 *         原点 / 偏置 / 旋转角）——**形态非法**。
 * @retval XN_MACH_TOPO_BAD 运动链自相矛盾（关节数越界、限位倒置、
 *         **或链中的旋转轴数量/位置与 `chain.kin` 声明的构型不符**）——**值非法**
 *         （有限但越界）；**既有守卫已覆盖的浮点字段非有限也归此码**（关节限位 /
 *         轴向 / 偏置、主轴功率与扭矩——判据与错误码**原样保留**，D-102 ①）。
 * @note 链的自洽性在**创建时**一次性校验，而不是等到 IK 失败才报——机床定义
 *       通常来自机床厂商表格，错了要立刻发现，不能带着错配置跑完整条刀路。
 *       ⚠️ **不做"线性在前"的假设**：T-T 双摆台的物理串联序是 `[旋1][旋2][X][Y][Z]`，
 *       旋转轴在平移轴之下（见文件头 rev2 勘误）。校验判据是"与 `kin` 一致"，
 *       而非某个固定下标布局。
 *       ⚠️ **此处 `旋1`/`旋2` 是该机的旋转轴名（运动学举例），不是 NC 的 `A`/`B`/`C`
 *       字**：写出器按**物理串联序**（**位置序**）把第 1/2/3 个旋转关节写进 NC 的
 *       `A`/`B`/`C` 字 ⇒ 控制器 A/B/C 轴与物理串联序的对应关系**由宿主保证**
 *       （本仓无权威来源 ⇒ 设计级待裁，见 23 篇 D-196 ⑤）。
 * @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：入参是结构体指针
 *       ⇒ 浮点字段藏在签名之外 ⇒ `NaN` 会让比较类判据**恒为假** ⇒ 判据静默失效
 *       （例：`limit.travel[i] = NaN` ⇒ 该轴的机床行程被当成"未设置"⇒ 超限刀位
 *       被判为在行程内）。校验置于**任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
 */
XnStatus XnMachine_Create(int32_t part, const XnMachineOpts* opts, XnHandle* out);

/**
 * @brief 读取机床完整属性。[STABLE]
 * @param[in]  h   机床句柄。
 * @param[out] out 接收属性拷贝。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 */
XnStatus XnMachine_Ask(XnHandle h, XnMachine* out);

/**
 * @brief 校核某刀位是否在机床可加工空间内。[STABLE]
 * @param[in] h     机床句柄。
 * @param[in] joints 关节角（长度须等于 `chain.nJoints`；平移 mm、旋转 度）。
 * @param[in] n     关节数。
 * @param[out] out  接收校核结果（可空）。
 * @return XnStatus `XN_OK` 表示在行程内；`XN_MACH_LIMIT` 表示超限（详见 `out`）。
 * @note 校核在**关节空间**做，不在笛卡尔空间——后者需要可达性包络，代价高
 *       且对奇异区不准确。关节空间校核 + IK 的连续解策略已足够覆盖工业需求。
 */
XnStatus XnMachine_CheckJoint(XnHandle h, const double* joints, int32_t n,
                              int32_t* out);

/**
 * @brief 设置机床默认倍率（**因子**）。[EVOLVING]
 * @param[in] h  机床句柄。
 * @param[in] ov 倍率状态（`ov->structSize` 必须为 `sizeof(XnMachineOverride)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针、`structSize` 不符、**或任一倍率非有限 / 不为正**。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **两段式**：两个字段**全部**校验通过后才落笔 ⇒ 失败时**机床状态逐字节未改写**。
 * @note **不自动重算已算工时**：倍率改变**不会**回溯修改已算出的工时（既有铁律）。
 * @note **不引入「上限」概念**：本入口写的是**因子**；机床**倍率上限**在 XN 内**无载体**
 *       ⇒ 宿主若需限制须自行判。
 */
XnStatus XnMachine_SetOverride(XnHandle h, const XnMachineOverride* ov);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MACHINE_MACHINE_H */