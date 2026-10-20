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
 *          XnAtc、XnWcs、XnMachine、XnMachineOpts、XnMachine_Create / _Ask
 *  不变量: 关节数 3..6；关节序列为**物理串联序**（见上方 rev2 勘误）；
 *          旋转轴的角度限位上下界不倒置；刀库容量 > 0；链长与关节数一致；
 *          **链中旋转轴的数量与位置须与 `chain.kin` 声明的构型一致**
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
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
    double        feedOverride; ///< 进给倍率上限（1.0 = 100%）
    double        rapidOverride;///< 快移倍率上限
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
 *       ⚠️ **不做"线性在前"的假设**：T-T 双摆台的物理串联序是 `[B][C][X][Y][Z]`，
 *       旋转轴在平移轴之下（见文件头 rev2 勘误）。校验判据是"与 `kin` 一致"，
 *       而非某个固定下标布局。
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

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MACHINE_MACHINE_H */