/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Toolpath.cpp
 *  模块:   motion（L7 运动合成） / toolpath（刀路中间表示 IR）
 *  职责:   刀路 IR 容器的实现：Move 流的写入契约、只读视图与统计汇总
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 IR 的落地处**：引擎的三段式（ADR-2）中，L7 之后的一切都只认
 *      `XnMove` 数组——L8 解姿态、L9 扣材料、L10 发 NC，全部以本容器为唯一输入 ⇒
 *      本文件的第一职责是**守住 IR 的不变量**，而非"提供一个好用的数组"。
 *
 *      **写入端只校验、不修正**（`Toolpath.h` 的 @note）：不替调用方归一化
 *      `axis`、不替它补圆心、不替它夹紧进给。静默修正会把策略层的 bug 藏到五轴
 *      阶段才以"角度突变"暴露，那时的定位成本远高于此刻的显式失败 ⇒ 对"不合契约
 *      的入参"一律**显式失败**，绝不代为整理。
 *
 *      **存储纪律**：容器本体与 Move 数组都在宿主的 Arena 里（`Mem.h` 的"只有
 *      整体释放"纪律）。扩容采用**几何增长**：新块在同 Arena 内分配、旧块不回收
 *      （Arena 无单块释放入口），故峰值占用约为有效数据的 2 倍；调用方宜先
 *      `XnToolpath_Reserve` 预留容量。
 *
 *      **统计口径**（《08 篇》§8）：弧长用"起止点对圆心的方位角差"求得（带符号
 *      的小角差，**不用 acos**——后者在接近 0 时数值病态）；刀轴转角用
 *      `atan2(|a×b|, a·b)`；`maxAxisTurn` 单趟扫描、取 max，无顺序依赖 ⇒ 逐位
 *      一致（P6）。
 *
 *      **弧长口径已按 D-55 改为「真实扫角」**：上段"带符号小角差"的口径把
 *      **> 180° 的圆弧归一到 < 180°**（270° 弧按 90° 计 ⇒ 弧长少算 2/3），而弧长
 *      进入刀路长度统计、**工时估算**、碰撞检测的路径长度与进退刀量 ⇒ 低估是
 *      **安全相关**的错误方向。故改按**该段圆弧实际扫过的角**计：整圆恒 2π；非
 *      整圆由「起点/终点/圆心 + 旋向（`arcSense`）+ 整圆标志（`arcFull`）」**唯
 *      一恢复**真实扫角——不新增任何公共头字段。旋向按**机床基准面正方向**判定
 *      （G17/+Z、G18/+Y、G19/+X），与 `Corner.cpp` 的 `sArcSense` 同源。
 *
 *      **写入端按 D-56 拒绝畸形圆弧**：`XnToolpath_Push` 收**平面圆弧**
 *      （`XN_MOVE_ARC`）时，校验其**起点**（前一个 Move 的 `pt`）与**终点**到
 *      `center` 的距离**必须等于 `radius`**（相对容差 1e-4，同 `Emitter.cpp` 的
 *      `kArcTol`）；首条即圆弧亦拒（弧无起点）⇒ 垃圾进就报错（判据**通用**，不
 *         特判某一种形态），不产出"看起来正常"的刀路：畸形弧半径向量退化 ⇒ 真实
 *         扫角不可定 ⇒ 弧长/工时/碰撞路径全失真。作用域按**几何语义**划定：
 *      `XN_MOVE_HELIX`（螺旋 = 圆弧 + Z 同步）与 `XN_MOVE_TROCHOID`（IR 不携带
 *      摆线幅度）**不适用**，见缺口 ⑦。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **圆弧字段的适用范围**：`Toolpath.h` 的不变式写作「`kind >= XN_MOVE_ARC`
 *         时 center/radius/arcPlane/arcSense 均有效」，而 `XN_MOVE_LEAD_IN`(5) 至
 *         `XN_MOVE_ARC_MORPH`(9) 的**数值**均 ≥ `XN_MOVE_ARC`(2)，该数值比较把
 *         它们一并纳入——但它们语义上无圆弧（`Entry.h` 已把同一冲突登记在案）。
 *         本实现按**kind 集合**（`XN_MOVE_ARC` / `XN_MOVE_HELIX` /
 *         `XN_MOVE_TROCHOID`）执行半径校验，其余 kind 不要求半径；`XN_MOVE_LEAD_IN`
 *         等无圆弧的 kind 产出时一律写**零值**圆弧字段（不代填占位半径——填占位值
 *         会让后处理拿到"看似有效的圆"）。
 *      ② **`rapidTime` 不可计算**：《08 篇》§8 规定 `rapidTime` 按机床 `rapidMax`
 *         的三轴合成速度（`1/t = Σ (|di|/vi)²` 的倒数）估算，但
 *         `XnToolpath_Stats` **没有机床参数**，本层也不得依赖 L3。故本实现把
 *         `rapidTime` 置 0（**不**用任何假定的快移速度糊一个数出来——那会把工时
 *         估算的误差伪装成数据）。待裁：`XnToolpathStats` 末尾追加机床引用。
 *      ③ **`TROCHOID` 的摆线弧长不可表达**：《08 篇》§8 要求摆线段按"摆线弧长"
 *         计入 `cutLength`，但 `XnMove` 没有摆线幅度与周期的字段（该信息在策略层
 *         已丢失）。本实现对摆线段按**弦长**计入并在文件头登记；待裁：IR 追加摆线
 *         幅度/周期字段，或在 §8 的表中改口径。
 *      ④ **`HELIX` 的螺距分量未计入弧长**：《08 篇》§8 的表写「ARC/HELIX 用弧长
 *         `radius·Δθ`」，而同文 §3.1 与 `Entry.h` 的长度口径用
 *         `N·sqrt((2πρ)² + p²)`（含螺距）。本实现按 §8 的**统计表**口径执行
 *         （螺旋段的真实路径长被低估）；待裁：§8 表与 §3.1 统一。
 *      ⑤ **`feed` 不变量未在写入端强制**：`Toolpath.h` 的不变量写「feed > 0 当且
 *         仅当该 Move 参与切削」，而 `XnToolpath_Push` 的 @retval 只列了
 *         `structSize` / `axis` 长度 / 半径三项校验。本实现按 @retval 枚举执行
 *         （不额外拒绝 `feed` 违规的入参，避免误伤策略层的既有写法），把该
 *         不变量作为**产出侧**义务承担——L7 各算法产出时恒满足之。
 *      ⑥ **弧长口径与《08 篇》§8 的统计表冲突**（**裁决**：按 D-55 改口径）：§8 的
 *         统计表写「弧的 `Δθ` 由端点方位角差求得（带符号小角差，不用 acos）」，该
 *         口径**无法表达 > 180° 的圆弧**（270° 弧被归一到 90° ⇒ 弧长低估 2/3）。
 *         依据——§8 的统计表；负责人裁决 D-55（登记于 `23 篇`）：弧长必须按**真实
 *         扫角**计算，旋向参与补全，整圆恒 2π。处置——按**裁决**执行（真实扫角
 *         由「起点/终点/圆心 + `arcSense` + `arcFull`」唯一恢复，**不新增公共头
 *         字段**）；§8 原文待负责人同步更新。附带缺口——起/终点落在圆心时扫角**不可
 *         定**（该 Move 本身畸形）：退回旧的"端点极角小角差"口径，**不**静默报 0
 *         长度（低估方向不安全）⇒ **已由 D-56 关闭**（见上段与缺口 ⑦），本分支
 *         仅作纵深防御。
 *      ⑦ **写入端圆弧校验（D-56）与进刀段 `Entry.cpp` 冲突；`XN_MOVE_HELIX` /
 *         `XN_MOVE_TROCHOID` 不适用该判据**（连带后果与作用域依据）：现象①——
 *         `src/Motion/Entry.cpp` 的**圆弧/螺旋进刀**把进刀 Move 的 `pt` 写成**切削
 *         主体的首点**（在刀轴上）、`center` 在刀轴上偏移 `depth` 处 ⇒ 终点到
 *         `center` 的 3D 距离 = `depth` ≠ `radius` ⇒ 该 Move 被拒 ⇒ **圆弧/螺旋进刀
 *         路径不可用**（`XnEntry_Build` 失败）；依据——`Entry.cpp` 缺口 ①。现象②
 *         ——《08 篇》§3.1 写「螺旋 = 圆弧 + Z 同步」⇒ 螺旋终点到 `center` 的 3D
 *         距离**恒大于**半径 ⇒ 该判据对螺旋**恒不成立**（合法螺旋亦被拒）；摆线
 *         同理（IR 不携带摆线幅度，仿真层按弦长计，见缺口 ③）。处置——按 D-56 执行
 *         （**不特判、不放宽**），作用域限定 `XN_MOVE_ARC`（按**几何语义**划定，非
 *         按产出方开豁免）；另二者仍受"半径 > 0"校验（缺口 ①）。待裁——修
 *         `Entry.cpp` 不在本组路权内：给 IR 追加螺距与起始方位角字段（**公共头变更
 *         需负责人审批**），或改约定（`pt` 写弧的真实终点）。
 *      ⑧ **写入端拒非有限浮点（D-64 全树浮点入参审计；rev4 已兑现）**：NaN / Inf 的
 *         `pt` / `center` / `feed` / `rpm` / `rpmMax` / `radius` 一律 `XN_BAD_PARAM`
 *         （`a`/`b`/`c` 仅在 `jointValid != 0` 时要求有限）；失败不改写出参、流长不
 *         变（与"有限但非正"的 `XN_MATH_DEGENERATE` 分两类）。**现象 / 依据 / 处置
 *         / 待裁详见 `sMoveFinite` 的注释**（含实测证据：`pt.x = NaN` 的 Move 原被
 *         写入 IR ⇒ `XnToolpath_Stats` 给出 `bbMin.x = nan`）。
 *      ⑨ **写入端拒**枚举字段越界**（rev5 兑现；「读枚举判越界本身就是 UB」**）：
 *         `XnMove` 的六个枚举字段（`kind` / `speedMode` / `arcPlane` / `arcSense` /
 *         `comp` / `link`）在公共头里对宿主**可写** ⇒ 宿主可写入**值域外**的取值 ⇒
 *         引擎**读**该字段即 UB（越界 kind 在 `sIsCutting` 里被**静默当成切削段**，
 *         在 `src/Sim/Time.cpp` 的 `sIsCutKind` 里被**静默丢弃**）。本实现按
 *         **`src/IO/CL.cpp` 的 `ValidateMove` 同一集合**在**写入门**收口：值域外
 *         一律 `XN_BAD_PARAM`（**新增覆盖**；既有守卫的判据与错误码**一字不动**，
 *         本守卫**排在既有守卫之后**⇒ "既有的坏值组合"仍由既有守卫按原错误码拒绝）。
 *         值域口径**待裁**：公共头的 `@retval` 尚未列本项（**契约缺口**，由负责人
 *         补文档；D-118 ③ 已把"公共头枚举字段改 `int32_t`"登记为 0.2.0 的专门动作）。
 *         **rev6 兑现 D-149 的 `link` 侧**：`XN_LINK_STATION`（工位/换面段开始）已
 *         收录 ⇒ 本层与 `src/IO/CL.cpp` 的集合**重新一致**（两侧都含该值：IO 侧
 *         由 W109 追加，本层由 W108 追加）⇒ 带工位标记的 Move **进得了 IR**，
 *         写出器（`src/Post/Emitter.cpp`，W105 已放行）才能按标记切换工件坐标系。
 *         **只追加这一个具体值**⇒ 值域外的取值（如 6 / 99）**仍** `XN_BAD_PARAM`
 *         （**不**放宽成"任何枚举值都收"）。
 *      ⑩ **连刀层会改写切块首条的 `link` 标记**（D-149 的工位标记在 L7 内**被吞**）：
 *         现象——`src/Motion/Link.cpp` 的 `XnLink_Connect` 在两处**改写**切块首条
 *         Move 的 `link`：① `Link.cpp:486`（`markCut` 补打 CUT）把首条的 `link`
 *         **覆盖**为 `XN_LINK_CUT` ⇒ 首条若带 `XN_LINK_STATION` 则该标记**丢失**；
 *         ② `Link.cpp:464-467` 的"下降段"按"首条是否为 CUT"二选一生成
 *         `XN_LINK_CUT` / `XN_LINK_NONE`，并在 `Link.cpp:481-484` **跳过**原首条
 *         ⇒ 带 `XN_LINK_STATION` 的首条被**整体替换**。依据——D-149（`23 篇` §③ 3）：
 *         工位标记必须在 IR 里**存活到写出器**（写出器按 `XN_LINK_STATION` 切换工件
 *         坐标系）；`Link.cpp` 的补打 CUT 契约（其文件头 R3）只说"切块首条打 CUT"，
 *         **未说**"覆盖既有的 STATION"。处置——**本波不改 `Link.cpp`**（不在本组路权
 *         内）⇒ 本层**如实登记**，不在实现里偷偷绕过；本层写入门**照常放行**
 *         `XN_LINK_STATION`（否则带标记的 Move 连 IR 都进不去 ⇒ 问题只会更靠后暴露）。
 *         待裁——由负责人裁决连刀层的标记优先级（如"STATION 优先于 CUT 补打"，或
 *         "连刀层不覆盖既有非 NONE 标记"），改动落在 `src/Motion/Link.cpp`。
 *      ⑩ **已关闭（W119 / D-153 ⑥）**——负责人裁决：**`XN_LINK_STATION` 优先于
 *         `XN_LINK_CUT`**（`link` 是**单值**字段 ⇒ 冲突必须取舍；丢失工位标记 ⇒ 写出器
 *         不切工件坐标系 ⇒ **实际过切**，而丢失 CUT 只让模态压缩/仿真分段**略粗** ⇒
 *         **代价不对等**）。W119 已落地**两层**（`Link.cpp` 连刀层 + `Entry.cpp` 进刀层
 *         ——后者的同类覆盖由 W118 查实、负责人**扩路权**纳入）：
 *         **标记"骑"在它所标注的那条 Move 的身份上**——该 Move 若被本层改写，标记
 *         随之改挂到替身上（**终点逐位相同 ⇒ 几何位置不变**）；**数量守恒**
 *         （输入 N 个标记 ⇒ 输出恰好 N 个）、**顺序守恒**、**不得后移**；
 *         被让位的 CUT **顺延**到块内下一条不带工位标记的 Move。
 *         **无工位标记的刀路 ⇒ 两层输出逐字节不变**（W119 的字节级差分探针实测
 *         `IDENTICAL`）。本层**未改动**（只改登记文本）。
 *         ⚠️ **残留的物理缺口（W119 如实报出、负责人已裁定，见 `23 篇` D-160 ③）**：
 *         真正的换面需要**机床侧换刀/换装夹事件**；连刀层/进刀层**不建模**换刀
 *         ⇒ 任何标记位置选择都只能把坐标跳变**最小化**、**不能消除**。
 *      ⑪ **写入门不校「morph 只动 axis 不动 pt」**（W194 修；**实现违背公共头**）：
 *         **现象**——`XN_MOVE_ARC_MORPH` 的契约是「**只动 axis 不动 pt**」，公共头
 *         **三处逐字冻结**（`include/XN/Motion/Toolpath.h:139` 枚举项文档 /
 *         `include/XN/Motion/Smooth.h:208-209` **产出入口**的契约 /
 *         `include/XN/Strategy/MultiAxis.h:21-23` 族契约头）⇒ 但 `XnToolpath_Push`
 *         **只校**了 `structSize` / 浮点有限性 / `axis` 单位长 / 半径 / D-56 圆弧自洽
 *         / 枚举值域 ⇒ **`pt` 变了的 morph 被接受**（W191 实测 `rc = 0`）⇒ ⇒
 *         **属「公共头写了、实现没兑现」**（与 D-a `MergeShort` 丢首条 Move、D-b
 *         `cutTime` 单位 60× **同族**）。
 *         **后果**——① 该 morph 的**过切不被检出**（L9 的 `sIsGougeJudged` **刻意排除**
 *         `ARC_MORPH` ⇒ 契约被违反时它仍不参与材料去除 ⇒ 过切**漏判**）；② 行为随
 *         `pt` 漂移（`Corner.cpp` 的方向计算随 morph 的位置而变）。
 *         **处置（W194）**——在**唯一写入口**收口（公共头不暴露容器布局 ⇒ 宿主**绕不
 *         过去**；`src/IO/CL.cpp` 的文本/二进制导入**也走本入口** ⇒ 一处修即全链堵住）
 *         ⇒ **失败闭合**：违反不变量的 morph ⇒ **报错拒绝**（**绝不静默改写 `pt`**——
 *         「不自动修正、只报错」）。**规则化**：判据写成「**kind ⇒ 语义作用域**」的
 *         **表**（`kMoveScopeTable`）⇒ **不是**逐个 `if` 硬编码 ⇒ 以后新增「只动姿态」
 *         的 kind **只加一行**。
 *         **首条即 morph ⇒ 判绿**（**不变量无从比较** ⇒ **空真**）：IR 的**首条 Move
 *         不产生位移**（段长恒 0 ⇒ 刀尖本来就在那儿）⇒ 首条 morph **不可能「动了
 *         pt」** ⇒ 不变量**成立** ⇒ 放行。⚠️ 该判定的**可达性实测**：仓内既有测试
 *         `tests/Unit/sim/TestSim.cpp:2836-2843` 构造**纯 `ARC_MORPH`** 刀路（首条
 *         即 morph）⇒ 判红会**打破既有断言** ⇒ 故判绿。
 *         **错误码**——`XN_MATH_DEGENERATE`（**几何不自洽**，与 D-56 的畸形弧同款；
 *         而「值非法」（NaN / 越界枚举）才是 `XN_BAD_PARAM`）。
 *         **待裁**——表里后续可补 `DWELL`（「停留（无运动）」⇒ 同族的「位置不得漂移」）
 *         与「非 RAPID/DWELL ⇒ `feed > 0`」（公共头 `Smooth.h:220-221` 已写）；本波
 *         **最小批只做 `ARC_MORPH` 一条**。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、math/pos、motion/toolpath
 *  导出:   XnToolpath_Create / _Reserve / _Push / _Count / _At / _Stats
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参；Move 的
 *          `structSize` 恒为 `sizeof(XnMove)`；写入成功 ⇒ Move 的**全部浮点字段
 *          有限**（NaN / Inf 一律拒于写入门）且**全部枚举字段在值域内**（越界
 *          枚举一律拒于写入门）；写入成功 ⇒ **该 kind 的语义作用域不变量成立**
 *          （`ARC_MORPH` ⇒ `pt` 与前一条 Move 逐位相同）；容器归属其创建时的 Arena
 *  线程:   ctx-confined（刀路归属创建它的 Arena 与 Context）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev9  **W204：写入门「值域守卫之前不读枚举的值」由**签名约定**
 *                     **升格为结构约束**——`sHasArcFields` / `sIsPlanarArc` 的形参
 *                     由 `const XnMoveKind&` 改为**原始整数** `int32_t`，写入门在守卫
 *                     之前一次性 `sEnumRaw(mv->kind)` 取出整数值，后续判据一律按整数
 *                     判。**这不是修 bug**（缺陷已由 W79 / `a851057` 修掉，见下）：
 *                     改前 `const XnMoveKind&` 形参**只绑定引用**、不发生
 *                     lvalue-to-rvalue ⇒ 已无 UB；本波把「不读枚举值」从**调用点的
 *                     签名约定**变成**形参类型上的硬约束** ⇒ 判据**结构上**不可能再
 *                     读到域外 `kind`。**判据语义与错误码一字不改**（域外 kind 仍由
 *                     值域守卫以 `XN_BAD_PARAM` 拒绝）；**零 ABI**。
 *      2026-10-21  rev8  **W194（§5.2）：写入门校「morph 只动 axis 不动 pt」**——
 *                     判据写成「**kind ⇒ 语义作用域**」的**表**（`kMoveScopeTable`，
 *                     本波**只登记 `XN_MOVE_ARC_MORPH` 一条**）⇒ 违反不变量的 morph
 *                     **报错拒绝**（`XN_MATH_DEGENERATE`，与 D-56 同款），**绝不静默
 *                     改写 `pt`**；「**首条即 morph**」判**绿**（无从比较 ⇒ 空真，见
 *                     缺口 ⑪）。**零 ABI**（公共头一字未改——契约**早已冻结**）。
 *      2026-10-21  rev7  **W189（D-b）：`XnToolpathStats.cutTime` 的单位由**分钟**改
 *                     为**秒**——契约（`Toolpath.h`）写「估算切削时间（**s**）」，而
 *                     进给是 mm/min ⇒ 修前的 `len / feed` 得**分钟** ⇒ **与契约差
 *                     60×**（工时低估 60 倍）。算式改按 **L9 时间层**（`src/Sim/
 *                     Time.cpp` 的 `kMinToSec`）**同源**：`len / feed * 60.0`；公共头
 *                     **一字未改**（**零 ABI**）；`rapidTime` **未动**（缺口 ② 已登记）
 *      2026-10-19  rev1  初版（L7 运动合成实现组：IR 容器、写入契约与统计）
 *      2026-10-20  rev2  弧长改按**真实扫角**计（D-55）：> 180° 的圆弧不再被
 *                     归一到小角差；旋向按机床基准面正方向补全；整圆恒 2π
 *      2026-10-20  rev3  写入端按 **D-56** 拒绝畸形圆弧：平面圆弧的起点（前一条
 *                     Move 的 `pt`）与终点到 `center` 的距离必须等于 `radius`；首条
 *                     即圆弧亦拒；失败不改写出参、流长不变（作用域见缺口 ⑦）
 *      2026-10-20  rev4  **D-64 全树浮点入参审计**：写入端拒非有限浮点（`pt` /
 *                     `center` / `feed` / `rpm` / `rpmMax` / `radius`；`a`/`b`/`c`
 *                     仅在 `jointValid != 0` 时）⇒ `XN_BAD_PARAM`，失败不改写出参
 *      2026-10-20  rev5  **清掉「读枚举判越界」UB**：全部枚举读点改**按位取值**
 *                     （`sEnumRaw`）+ **按整数值**判；按值枚举形参改 `const E&`；
 *                     写入端**新增**枚举字段值域守卫（`XN_BAD_PARAM`，见缺口 ⑨）
 *      2026-10-20  rev6  W108 / D-149：**写入门放行 `XN_LINK_STATION`**（工位/换面
 *                     段开始）⇒ 带该标记的 Move **进得了 IR**（写出器侧 W105 已放行）
 *                     ⇒ 换面标记贯通。**只追加这一个具体值**：值域外仍 `XN_BAD_PARAM`；
 *                     既有枚举值 0..4 与既有守卫的判据/顺序/错误码**一字不动**。
 *                     连带登记缺口 ⑩（连刀层 `Link.cpp` 会改写切块首条的 `link`
 *                     ⇒ 标记在 L7 内被吞；**本波不改该文件**，待负责人裁决）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"

#include <math.h>
#include <string.h>

// ── 容器私有布局（公共头只暴露不透明句柄；此处是布局的唯一真值源）────────
struct XnToolpath {
    XnArena* arena;    ///< 所属 Arena（借用；扩容在同一 Arena 内进行）
    XnMove*  moves;    ///< Move 数组（Arena 内分配；扩容时旧块不回收）
    int32_t  count;    ///< 已写入的 Move 条数
    int32_t  capacity; ///< 数组容量（恒 >= count）
};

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
constexpr double kAxisLenTol = 1e-9;  ///< 单位向量长度判等的容差
constexpr double kPi         = 3.14159265358979323846;   ///< 圆周率
constexpr double kTwoPi      = 6.28318530717958647692;   ///< 2π
constexpr int32_t kMinCap     = 16;      ///< 首次分配的最小容量（Move 条）
constexpr double kArcDegenerateTol = 1e-9; ///< 圆弧半径向量退化判据（相对半径）
constexpr double kArcRadiusTol = 1e-4;   ///< 圆弧自洽（起终点在圆上）的相对容差（D-56）
constexpr double kMinToSec = 60.0;        ///< 分钟 → 秒（进给 mm/min ⇒ 工时 s；W189 D-b）

// ── 圆弧字段只在"圆弧类 kind"上有效（见文件头缺口 ①）────────────────────
//
// ★ **形参收原始整数**（`int32_t`）而**不收枚举**：这两个判据在**写入门的值域
// 守卫之前**就要被调用 ⇒ 那一刻 `kind` **可能仍是域外值** ⇒ **读枚举的值**
// 本身就是 UB（D-109 ③："先读再判"的守卫自身成了缺陷）⇒ 判据的**入参**
// 必须是「**按字节取出的整数**」（`sEnumRaw` 的产物）⇒ **调用点不发生
// lvalue-to-rvalue 转换**⇒ 域外 `kind` 在此**读不出值**，UB 不可达。
// （守卫**之后**的判据拿到的已是**已验证值**，可用 `const E&` ＋ 体内按位取值。）
bool sHasArcFields(int32_t kindRaw)
{
    return kindRaw == XN_MOVE_ARC || kindRaw == XN_MOVE_HELIX || kindRaw == XN_MOVE_TROCHOID;
}

// ── **平面圆弧**的 kind（D-56 校验的作用域）────────────────────────────────
//
// D-56 的判据「起点与终点到 `center` 的距离必须等于 `radius`」**只对平面圆弧
// 成立**：《08 篇》§3.1 写「螺旋 = 圆弧 + Z 同步」⇒ 螺旋段的**终点天然不在
// 圆上**（轴向下沉量使 3D 距离 > 半径），而 IR 无「螺距/起始方位角」字段可
// 表达真实螺旋终点（`Entry.cpp` 文件头缺口 ①）。故 `XN_MOVE_HELIX` **不适用**
// 本判据。`XN_MOVE_TROCHOID` 同样不适用：IR 不携带摆线幅度，仿真层对摆线段
// 按**弦长**计（见本文件缺口 ③）⇒ 摆线段本就不是 IR 里的圆弧。
// ⇒ 这是按**几何语义**划定作用域，**不是**按产出方开豁免。
//
// ★ **形参收原始整数**（同 `sHasArcFields`）：本判据在**值域守卫之前**被调用 ⇒
// 入参必须是「按字节取出的整数」⇒ 域外 `kind` 的**值**在此**读不出来**（UB 不可达）。
bool sIsPlanarArc(int32_t kindRaw)
{
    return kindRaw == XN_MOVE_ARC;
}

// ── 点 `p` 是否落在以 `center` 为心、`radius` 为半径的圆上（D-56）──────────
//
// 容差口径：**相对容差 1e-4**——与 `src/Post/Emitter.cpp` 的 `kArcTol`
// （"圆弧半径自洽的相对容差"）**同源同值**，且同样以 `max(参考量, 1.0)` 兜底
// （半径 < 1 mm 时按 1 mm 计，避免小半径上的浮点噪声放大成假阳性）。
bool sOnArcCircle(const XnVec3& p, const XnVec3& center, double radius)
{
    const double dx = p.x - center.x;
    const double dy = p.y - center.y;
    const double dz = p.z - center.z;
    const double d = sqrt(dx * dx + dy * dy + dz * dz);
    const double tol = kArcRadiusTol * ((radius > 1.0) ? radius : 1.0);
    return fabs(d - radius) <= tol;
}

// ── 该 Move 是否参与切削（`nCut` 口径：排除 RAPID 与 DWELL）─────────────
bool sIsCutting(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);                  // **按位取值**（不读枚举值）
    return k != XN_MOVE_RAPID && k != XN_MOVE_DWELL;
}

// ── Move 的浮点字段是否**全部有限**（D-64 全树浮点入参审计）────────────────
//
// **为什么 IR 的写入门必须守这条**：IR 是引擎下游的**唯一输入**（L8 解姿态 /
// L9 扣材料 / L10 发 NC 全部以本容器为输入）⇒ **NaN 一旦进入 IR，后续所有比较
// 恒为 false** ⇒ 判据**静默失效**（"沉默的失败比报错危险得多"，D-64），并污染
// P6 确定性（同一输入的结果随栈/内存内容漂移）。**实测**（W45 离屏探针）：
// `XnToolpath_Push` 原先接受 `pt.x = NaN`（返回 `XN_OK`）⇒ 随后的
// `XnToolpath_Stats` 给出 `bbMin.x = nan`；`feed = NaN` 的 Move 在
// `XnSimTime_EffectiveFeed` 里被 `feed > kTimeEps` 判为"不参与切削" ⇒ **工时
// 被静默低估**（L9 的工时链进入报价与排程，低估的代价到车间才结算）。
//
// **只补校验、只报错**：不把 NaN 夹到 0、不替换成缺省值——那属"自动修正"
// （`00 篇` §3.3 禁）。错误码取 `XN_BAD_PARAM`：NaN/Inf 是**参数值非法**
// （与 `src/Tool/Tool.cpp` 的 `XnTool_AskLimits` 同口径）。
//
// **作用域**：只管**恒有意义**的字段。`a`/`b`/`c`（A/B/C 关节角）仅在
// `jointValid != 0` 时有意义（否则按 L6/L7 约定写 0），故只在 `jointValid != 0`
// 时要求有限——否则会误伤"未设置关节角"这一合法状态。`radius` / `center` 对
// 非圆弧 kind 不适用（见本文件头缺口 ①），但**写入端仍要求其有限**：非圆弧 kind
// 的这两个字段按约定恒为 0，故有限性要求不会误伤既有产出方。
bool sMoveFinite(const XnMove& mv)
{
    if (!isfinite(mv.pt.x) || !isfinite(mv.pt.y) || !isfinite(mv.pt.z)) {
        return false;
    }
    if (!isfinite(mv.center.x) || !isfinite(mv.center.y) || !isfinite(mv.center.z)) {
        return false;
    }
    if (!isfinite(mv.feed) || !isfinite(mv.rpm) || !isfinite(mv.rpmMax)) {
        return false;
    }
    if (!isfinite(mv.radius)) {
        return false;
    }
    if (mv.jointValid != 0) {
        return isfinite(mv.a) && isfinite(mv.b) && isfinite(mv.c);
    }
    return true;
}

// ── **kind ⇒ 语义作用域**表（规则化；**不是**逐个 `if` 硬编码）────────────
//
// **规则 R（作用域规则）**：**一条 Move 的每个字段，只在它的 `kind` 的语义作用域
// 内承载语义**。写入门按「kind ⇒ 作用域表」组织判据 ⇒ 以后新增 kind **只加一行**。
//
// 本波（W194）**最小批只登记 `XN_MOVE_ARC_MORPH` 一条**：它的契约「**只动 axis
// 不动 pt**」已被公共头**三处逐字冻结**（`Toolpath.h:139` / `Smooth.h:208-209` /
// `MultiAxis.h:21-23`）⇒ 写入门此前**漏校** = **实现违背公共头**（见文件头
// 缺口 ⑪）。

/// Move 的**附加不变量**（按 `kind` 登记）
enum XnMoveInvariant {
    XN_MOVE_INV_NONE = 0,        ///< 无附加不变量
    XN_MOVE_INV_ANCHOR_PT = 1    ///< 「只动 axis 不动 pt」：`pt` 须与**前一条** Move 逐位相同
};

/// 作用域表的一行：`kind` ⇒ 该 kind 必须满足的不变量
struct XnMoveScopeRule {
    XnMoveKind     kind;        ///< 适用的 kind
    XnMoveInvariant invariant;  ///< 该 kind 的附加不变量
};

/// **作用域表**（**表驱动**：新增「只动姿态」的 kind ⇒ 只加一行）
constexpr XnMoveScopeRule kMoveScopeTable[] = {
    { XN_MOVE_ARC_MORPH, XN_MOVE_INV_ANCHOR_PT },
};
constexpr int32_t kMoveScopeTableCount =
    static_cast<int32_t>(sizeof(kMoveScopeTable) / sizeof(kMoveScopeTable[0]));

/// 查表：取该 kind 的附加不变量（表里没有 ⇒ 无附加不变量）
///
/// @note 线性扫描（表极短）；**不依赖哈希迭代序**（P6 确定性）。
XnMoveInvariant sMoveInvariant(const XnMoveKind& kind)
{
    const int32_t k = sEnumRaw(kind);              // **按位取值**（不读枚举值）
    for (int32_t i = 0; i < kMoveScopeTableCount; ++i) {
        if (sEnumRaw(kMoveScopeTable[i].kind) == k) {
            return kMoveScopeTable[i].invariant;
        }
    }
    return XN_MOVE_INV_NONE;
}

/// 「只动 axis 不动 pt」：`pt` 须与**前一条** Move 的 `pt` **逐位相同**
///
/// @return true = 合规
///
/// @note **首条即 morph ⇒ 判绿**（**空真**）：IR 的**首条 Move 不产生位移**
///       （段长恒 0 ⇒ 刀尖本来就在那儿）⇒ 首条 morph **不可能「动了 pt」** ⇒
///       不变量**无从比较也无从违反** ⇒ 放行（见文件头缺口 ⑪ 的可达性实测）。
/// @note **只报错、不改写**：本守卫**绝不**把 `pt` 改成前一条的值（「不自动修正、
///       只报错」）。
bool sAnchorPtOk(const XnToolpath* tp, const XnMove* mv)
{
    if (tp->count == 0) {
        return true;                                // 首条 ⇒ 无前一条可比 ⇒ 空真
    }
    const XnMove& prev = tp->moves[tp->count - 1];
    return prev.pt.x == mv->pt.x && prev.pt.y == mv->pt.y && prev.pt.z == mv->pt.z;
}

// ── Move 的**枚举字段**是否都在值域内（D-64 的枚举侧对称件）────────────────
//
// **为什么写入门要管枚举**：公共头把 `XnMove` 的枚举字段暴露给宿主 ⇒ 宿主可写入
// **值域外**的取值 ⇒ 引擎**读**该字段即 UB（"读枚举判越界本身就是 UB"）。本守卫
// 在**写入门**一次性收口：值域外的枚举字段一律拒绝 ⇒ IR 里不出现越界枚举 ⇒ 下游
// 读点（本文件与 `src/Sim/Time.cpp` 等）面对的永远是合法取值。
//
// **值域口径与 `src/IO/CL.cpp` 的 `ValidateMove` 同源**：CL 导入器已按**同一集合**
// 校验过文本/二进制记录 ⇒ 全仓只有一份"Move 枚举值域"定义，不另立口径。
//
// **错误码**：`XN_BAD_PARAM`——枚举值越界是**参数值非法**（与"值合法但几何退化"的
// `XN_MATH_DEGENERATE` 是两类问题）。D-102 ①：既有守卫的判据与错误码**一字不动**；
// 本守卫是**新增覆盖**，不改动任何既有判据。
bool sMoveEnumsInDomain(const XnMove& mv)
{
    const int32_t kind = sEnumRaw(mv.kind);           // **按位取值**（不读枚举值）
    if (kind < XN_MOVE_RAPID || kind > XN_MOVE_ARC_MORPH) {
        return false;
    }
    switch (sEnumRaw(mv.speedMode)) {
    case XN_SPEED_RPM:
    case XN_SPEED_SURFACE:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.arcPlane)) {
    case XN_ARC_NONE:
    case XN_ARC_XY:
    case XN_ARC_XZ:
    case XN_ARC_YZ:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.arcSense)) {
    case XN_ARC_CCW:
    case XN_ARC_CW:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.comp)) {
    case XN_COMP_OFF:
    case XN_COMP_LEFT:
    case XN_COMP_RIGHT:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.link)) {
    case XN_LINK_NONE:
    case XN_LINK_CUT:
    case XN_LINK_RETRACT:
    case XN_LINK_SUB_BEGIN:
    case XN_LINK_SUB_END:
    case XN_LINK_STATION:   // 工位/换面段开始（D-149；枚举追加，既有值未动）
        break;
    default:
        return false;
    }
    return true;
}

// ── 两点距离 ──────────────────────────────────────────────────────────────
double sDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// ── 扩容：几何增长；新块在同 Arena 内分配，旧块不回收（Arena 无单块释放）──
XnStatus sGrow(XnToolpath* tp, int32_t need)
{
    if (tp->capacity >= need) {
        return XN_OK;
    }
    int64_t cap = (tp->capacity > 0) ? static_cast<int64_t>(tp->capacity) * 2
                                     : static_cast<int64_t>(kMinCap);
    while (cap < static_cast<int64_t>(need)) {
        cap *= 2;
    }
    // ⚠️ **不用 `XN_ARENA_NEW` 宏**：该宏（`Mem.h`）内部用 C 风格强转，在
    // `-Wold-style-cast -Werror` 下只要被展开就编译失败。直接调用类型化分配
    // 入口，绕开宏的强转（公共头冻结，不得修改）。
    void* raw = nullptr;
    const XnStatus st = XnArena_AllocArray(tp->arena, cap,
                                            static_cast<int64_t>(sizeof(XnMove)), &raw);
    if (st != XN_OK) {
        return st;                                   // 配额不足 ⇒ XN_OOM
    }
    XnMove* buf = static_cast<XnMove*>(raw);
    if (tp->count > 0 && tp->moves != nullptr) {
        memcpy(buf, tp->moves, static_cast<size_t>(tp->count) * sizeof(XnMove));
    }
    tp->moves    = buf;
    tp->capacity = static_cast<int32_t>(cap);
    return XN_OK;
}

// ── 叉积（右手定则）────────────────────────────────────────────────────────
XnVec3 sCrossVec(const XnVec3& a, const XnVec3& b)
{
    XnVec3 c;
    c.x = a.y * b.z - a.z * b.y;
    c.y = a.z * b.x - a.x * b.z;
    c.z = a.x * b.y - a.y * b.x;
    return c;
}

// ── 圆弧的**基准面正方向**（右手定则）：G17/+Z、G18/+Y、G19/+X ─────────────
//
// ⚠️ 与 `Corner.cpp` 的 `sArcSense` 同源：IR 的 `arcSense` 表达的是 G02/G03，
//    即相对**基准面正方向**的旋向（不是相对转向法向——转向法向可能与基准轴
//    反号，如 XY 面内的顺时针弯其法向为 −Z）。故基准轴按机床基准面取，不按
//    平面内"看起来的逆时针"取。
XnVec3 sArcBaseAxis(const XnArcPlane& plane)
{
    XnVec3 n = {0.0, 0.0, 0.0};
    switch (sEnumRaw(plane)) {                         // **按位取值**（不读枚举值）
    case XN_ARC_XZ:
        n.y = 1.0;                                 // G18 基准面法向 +Y
        break;
    case XN_ARC_YZ:
        n.x = 1.0;                                 // G19 基准面法向 +X
        break;
    case XN_ARC_XY:
    default:
        n.z = 1.0;                                 // G17 基准面法向 +Z
        break;
    }
    return n;
}

// ── **旧口径**：端点极角的带符号小角差（仅作退化回退，见 `sArcSweepAngle`）─
//
// ⚠️ 该口径把 270° 弧归一到 90°（端点极角差落在 (-π, π]）⇒ 弧长被低估。
//    故**只在扫角不可定的畸形输入上**使用（文件头缺口 ⑥），不作为常规口径。
double sLegacySignedArcTheta(const XnVec3& start, const XnVec3& end, const XnVec3& center,
                              const XnArcPlane& plane)
{
    double a0 = 0.0;
    double a1 = 0.0;
    switch (sEnumRaw(plane)) {                         // **按位取值**（不读枚举值）
    case XN_ARC_XZ:
        a0 = atan2(start.z - center.z, start.x - center.x);
        a1 = atan2(end.z - center.z, end.x - center.x);
        break;
    case XN_ARC_YZ:
        a0 = atan2(start.z - center.z, start.y - center.y);
        a1 = atan2(end.z - center.z, end.y - center.y);
        break;
    case XN_ARC_XY:
    default:
        a0 = atan2(start.y - center.y, start.x - center.x);
        a1 = atan2(end.y - center.y, end.x - center.x);
        break;
    }
    double d = a1 - a0;
    while (d <= -kPi) {                             // 归一到 (-π, π]
        d += kTwoPi;
    }
    while (d > kPi) {
        d -= kTwoPi;
    }
    return d;
}

// ── 圆弧的**真实扫角**（弧度）：由「起点/终点/圆心 + 旋向 + 整圆标志」恢复 ──
//
// 口径（D-55）：弧长 = `radius × 真实扫角`，真实扫角是**该段圆弧实际扫过的角**，
// 不是端点极角的小角差 ⇒ 270° 弧按 1.5π 计，不再按 0.5π 计（弧长进入工时
// 估算与碰撞路径长度，低估是**安全相关**的错误方向）。
//
// ① 整圆（`arcFull` != 0）：扫角恒 2π。
// ② 非整圆：先求绕基准面正方向 +n 的**带符号小角差** θ ∈ (-π, π]（右手定则：
//    `cosθ = (r0·r1)/(|r0||r1|)`、`sinθ = ((n×r0)·r1)/(|r0||r1|)`），再按**旋向**
//    补全到 [0, 2π)：逆时针取 θ 归一到 [0, 2π)，顺时针取 (-θ) 归一到 [0, 2π)。
//    ⇒ 端点相隔 90° 的 270° 弧，逆/顺时针**都**补成 1.5π。
// ③ 起/终点落在圆心（半径向量退化）⇒ 扫角**不可定**（该 Move 本身畸形）：
//    退回旧口径并在文件头缺口 ⑥ 登记——**不**静默报 0 长度（低估方向不安全）。
//    ⚠ **写入端已拦**（D-56）：本分支**仅作纵深防御，正常路径不应再触发**
//    （它只对"绕过 `XnToolpath_Push` 直接构造 IR"的调用方可见）。
double sArcSweepAngle(const XnVec3& start, const XnVec3& end, const XnVec3& center,
                       double radius, const XnArcPlane& plane, const XnArcSense& sense,
                       bool full)
{
    if (full) {
        return kTwoPi;                              // 整圆：扫角恒 2π
    }
    const XnVec3 r0 = {start.x - center.x, start.y - center.y, start.z - center.z};
    const XnVec3 r1 = {end.x - center.x, end.y - center.y, end.z - center.z};
    const double l0 = sqrt(r0.x * r0.x + r0.y * r0.y + r0.z * r0.z);
    const double l1 = sqrt(r1.x * r1.x + r1.y * r1.y + r1.z * r1.z);
    // 退化判据取相对量（随半径尺度自适应），避免大坐标下的浮点噪声误判
    const double tol = (radius > 0.0) ? (kArcDegenerateTol * radius) : kArcDegenerateTol;
    if ((l0 <= tol) || (l1 <= tol)) {
        return fabs(sLegacySignedArcTheta(start, end, center, plane));
    }
    const XnVec3 n = sArcBaseAxis(plane);
    const XnVec3 cr = sCrossVec(n, r0);
    const double c = (r0.x * r1.x + r0.y * r1.y + r0.z * r1.z) / (l0 * l1);
    const double s = (cr.x * r1.x + cr.y * r1.y + cr.z * r1.z) / (l0 * l1);
    const double theta = atan2(s, c);                // 带符号小角差 ∈ (-π, π]
    double sweep = theta;                           // 逆时针：θ 归一到 [0, 2π)
    if (sEnumRaw(sense) == XN_ARC_CW) {                // **按位取值**（不读枚举值）
        sweep = -theta;                             // 顺时针：(-θ) 归一到 [0, 2π)
    }
    if (sweep < 0.0) {
        sweep += kTwoPi;
    }
    return (sweep > 0.0) ? sweep : 0.0;              // 归一 -0.0 ⇒ 0.0
}

// ── 单条 Move 的路径长（弧长按**真实扫角**口径；其余按弦长）────────────────
double sMoveLength(const XnMove& mv, const XnVec3& prev, bool hasPrev)
{
    if (!hasPrev) {
        return 0.0;                                // 首条无前点，长度不计
    }
    if (sHasArcFields(sEnumRaw(mv.kind))) {         // **按位取值**（不读枚举值）
        const double sweep = sArcSweepAngle(prev, mv.pt, mv.center, mv.radius,
                                            mv.arcPlane, mv.arcSense,
                                            mv.arcFull != 0);
        return mv.radius * sweep;
    }
    return sDist(prev, mv.pt);
}

// ── 相邻两刀轴的夹角（度）：atan2(|a×b|, a·b)，不用 acos ────────────────
double sAxisTurnDeg(const XnVec3& a, const XnVec3& b)
{
    const double cx = a.y * b.z - a.z * b.y;
    const double cy = a.z * b.x - a.x * b.z;
    const double cz = a.x * b.y - a.y * b.x;
    const double crossLen = sqrt(cx * cx + cy * cy + cz * cz);
    const double dot = a.x * b.x + a.y * b.y + a.z * b.z;
    return atan2(crossLen, dot) * (180.0 / kPi);
}

}  // namespace

// ── 创建空的刀路流 ────────────────────────────────────────────────────────
extern "C" XnStatus XnToolpath_Create(XnArena* arena, XnToolpath** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(arena, static_cast<int64_t>(sizeof(XnToolpath)),
                                      16, &raw);
    if (st != XN_OK) {
        return st;                                  // 配额不足 ⇒ XN_OOM
    }
    XnToolpath* tp = static_cast<XnToolpath*>(raw);
    tp->arena    = arena;
    tp->moves    = nullptr;
    tp->count    = 0;
    tp->capacity = 0;
    *out = tp;
    return XN_OK;
}

// ── 预留容量（只增不减；超出预留量时 Push 自动扩容）──────────────────────
extern "C" XnStatus XnToolpath_Reserve(XnToolpath* tp, int32_t nMoves)
{
    if (tp == nullptr || nMoves <= 0) {
        return XN_BAD_PARAM;
    }
    return sGrow(tp, nMoves);
}

// ── 追加一条 Move（校验而不修正）────────────────────────────────────────
extern "C" XnStatus XnToolpath_Push(XnToolpath* tp, const XnMove* mv)
{
    if (tp == nullptr || mv == nullptr) {
        return XN_BAD_PARAM;
    }
    if (mv->structSize != static_cast<int32_t>(sizeof(XnMove))) {
        return XN_BAD_PARAM;                        // 绝不静默按旧布局解释
    }
    // **D-64：Move 的浮点字段一律须有限**（NaN / Inf 拒于 IR 写入门）。
    // 放在 `axis` 与半径判据**之前**：非有限值是**参数值非法**（`XN_BAD_PARAM`），
    // 与"值不合法但有限"（半径非正 ⇒ `XN_MATH_DEGENERATE`）是两类问题。
    // 失败路径**不改写调用方出参**（本入口无出参）且**流长不变**（不写入）。
    if (!sMoveFinite(*mv)) {
        return XN_BAD_PARAM;
    }
    // axis 必须是单位向量：长度非 1 即拒绝（不替调用方归一化）
    const double ax = mv->axis.x;
    const double ay = mv->axis.y;
    const double az = mv->axis.z;
    const double lenSq = ax * ax + ay * ay + az * az;
    if (!isfinite(lenSq)) {
        return XN_BAD_PARAM;
    }
    if (fabs(sqrt(lenSq) - 1.0) > kAxisLenTol) {
        return XN_BAD_PARAM;
    }
    // ── `kind` 的**整数值**（★ **按位取值**：`memcpy` 拷对象表示，不做枚举转换）──
    // **为什么必须在值域守卫之前取**：宿主可往 `kind` 写**值域外**的取值 ⇒
    // **读枚举的值**本身就是 UB（D-109 ③）⇒ 本函数**在值域守卫之前**的任何
    // 判据都**不得读 `kind` 的值** ⇒ 这里一次性按**字节**取整数值，后续判据
    // 一律按**整数**判 ⇒ 域外 `kind` 在此**读不出值**（UB 不可达），
    // 且最终**仍由值域守卫以 `XN_BAD_PARAM` 拒绝**（判据语义与错误码一字不改）。
    const int32_t kindRaw = sEnumRaw(mv->kind);
    // 圆弧类 kind 才要求有效半径（kind 集合口径，见文件头缺口 ①）
    if (sHasArcFields(kindRaw) && !(mv->radius > 0.0)) {
        return XN_MATH_DEGENERATE;
    }
    // D-56：平面圆弧的**起点与终点都必须落在以 `center` 为心、`radius` 为半径的
    // 圆上**。起点 = 前一个 Move 的 `pt`（IR 不携带圆弧起点）；本 Move 若是
    // **首条**（无前点）⇒ 弧没有起点 ⇒ 一并拒绝。判据是**通用**的（不特判
    // "起点落在圆心"一种形态）：起点不在圆上、终点不在圆上、半径与实际距离
    // 不符，一律拒绝——垃圾进就该报错，而不是产出一条"看起来正常"的刀路
    // （畸形弧的半径向量退化 ⇒ 真实扫角不可定 ⇒ 弧长/工时/碰撞路径长度全失真）。
    // 失败路径**不改写调用方出参**：本入口无出参，且**流长不变**（不写入）。
    if (sIsPlanarArc(kindRaw)) {
        if (tp->count == 0) {
            return XN_MATH_DEGENERATE;                // 首条即圆弧 ⇒ 无起点
        }
        const XnMove& prev = tp->moves[tp->count - 1];
        if (!sOnArcCircle(prev.pt, mv->center, mv->radius) ||
            !sOnArcCircle(mv->pt, mv->center, mv->radius)) {
            return XN_MATH_DEGENERATE;                // 起点/终点不在圆上 ⇒ 畸形弧
        }
    }
    // ── 枚举字段的**值域**（**新增覆盖**；既有守卫的判据与错误码一字不动）──
    // 放在**既有守卫之后**：这样"既有的坏值组合"仍由既有守卫按**原错误码**拒绝
    // （如"平面圆弧且 radius <= 0"仍是 `XN_MATH_DEGENERATE`），本守卫只接手
    // **既有守卫都放行、但枚举字段越界**的那一类。失败路径**不改写调用方出参**
    // （本入口无出参）且**流长不变**（不写入）。
    if (!sMoveEnumsInDomain(*mv)) {
        return XN_BAD_PARAM;
    }
    // ── **kind ⇒ 语义作用域表**：校该 kind 的附加不变量（**表驱动**）────────
    // 放在**枚举值域守卫之后、扩容与写入之前** ⇒ 失败路径**不改写调用方出参**
    // （本入口无出参）且**流长不变**（不写入）、**流内容逐字节未变**。
    // 本波（§5.2）**最小批只一条**：`XN_MOVE_ARC_MORPH` 的「只动 axis 不动 pt」
    // （公共头三处逐字冻结）⇒ 违反 ⇒ **报错拒绝**（`XN_MATH_DEGENERATE`，与 D-56
    // 的畸形弧同款：**几何不自洽**，而非「值非法」）。
    // ⚠️ **绝不静默改写 `pt`**：「不自动修正、只报错」（铁律 5）。
    if (sMoveInvariant(mv->kind) == XN_MOVE_INV_ANCHOR_PT && !sAnchorPtOk(tp, mv)) {
        return XN_MATH_DEGENERATE;
    }
    const XnStatus st = sGrow(tp, tp->count + 1);
    if (st != XN_OK) {
        return st;
    }
    tp->moves[tp->count] = *mv;
    tp->count += 1;
    return XN_OK;
}

// ── 取第 i 条 Move 的只读视图（借用；生命周期随刀路）────────────────────
extern "C" XnStatus XnToolpath_At(const XnToolpath* tp, int32_t i, const XnMove** mv)
{
    if (tp == nullptr || mv == nullptr) {
        return XN_BAD_PARAM;
    }
    if (i < 0 || i >= tp->count) {
        return XN_BAD_PARAM;
    }
    *mv = &tp->moves[i];
    return XN_OK;
}

// ── 查 Move 总数 ─────────────────────────────────────────────────────────
extern "C" int32_t XnToolpath_Count(const XnToolpath* tp)
{
    return (tp == nullptr) ? 0 : tp->count;
}

// ── 汇总刀路统计（单趟扫描；弧长与刀轴转角的算法见《08 篇》§8）──────────
extern "C" XnStatus XnToolpath_Stats(const XnToolpath* tp, XnToolpathStats* stats)
{
    if (tp == nullptr || stats == nullptr) {
        return XN_BAD_PARAM;
    }
    if (stats->structSize != static_cast<int32_t>(sizeof(XnToolpathStats))) {
        return XN_BAD_PARAM;
    }

    XnToolpathStats s = {};
    s.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
    s.nMoves     = tp->count;

    XnVec3 prev = {0.0, 0.0, 0.0};
    bool hasPrev = false;
    for (int32_t i = 0; i < tp->count; ++i) {
        const XnMove& mv = tp->moves[i];

        // 包围盒：全部刀尖点（不含刀柄/刀尖偏置）
        if (!hasPrev) {
            s.bbMin = mv.pt;
            s.bbMax = mv.pt;
            hasPrev = true;
        } else {
            if (mv.pt.x < s.bbMin.x) { s.bbMin.x = mv.pt.x; }
            if (mv.pt.y < s.bbMin.y) { s.bbMin.y = mv.pt.y; }
            if (mv.pt.z < s.bbMin.z) { s.bbMin.z = mv.pt.z; }
            if (mv.pt.x > s.bbMax.x) { s.bbMax.x = mv.pt.x; }
            if (mv.pt.y > s.bbMax.y) { s.bbMax.y = mv.pt.y; }
            if (mv.pt.z > s.bbMax.z) { s.bbMax.z = mv.pt.z; }
        }

        const double len = sMoveLength(mv, prev, i > 0);
        if (sIsCutting(mv.kind)) {
            s.nCut += 1;
            s.cutLength += len;
            if (mv.feed > 0.0) {
                /* **W189（D-b）：单位 = 秒**——契约（`include/XN/Motion/Toolpath.h`）：
                 * `double cutTime; ///< 估算切削时间（s）`。进给的单位是 **mm/min**
                 * ⇒ `len / feed` 得的是**分钟** ⇒ 修前与契约**差 60×**（工时低估
                 * 60 倍，进入报价与排程）。
                 * 算式与 **L9 时间层**（`src/Sim/Time.cpp` 的 `kMinToSec`）**同源**：
                 * `len / feed * 60.0`（**同一乘法顺序** ⇒ 与 L9 逐位同源）。
                 * `rapidTime` **未动**（其恒为 0 是文件头缺口 ② 的**已登记**缺口，
                 * 不属本波）。 */
                s.cutTime += len / mv.feed * kMinToSec;
            }
            if (s.nCut == 1) {
                s.minFeed = mv.feed;
                s.maxFeed = mv.feed;
            } else {
                if (mv.feed < s.minFeed) { s.minFeed = mv.feed; }
                if (mv.feed > s.maxFeed) { s.maxFeed = mv.feed; }
            }
        } else {
            s.rapidLength += len;
        }

        if (i > 0) {
            const double turn = sAxisTurnDeg(tp->moves[i - 1].axis, mv.axis);
            if (turn > s.maxAxisTurn) {
                s.maxAxisTurn = turn;
            }
        }
        prev = mv.pt;
    }

    // `rapidTime` 需机床 `rapidMax`，而本入口无机床参数 ⇒ 置 0（见文件头缺口 ②）
    s.rapidTime = 0.0;

    *stats = s;
    return XN_OK;
}
