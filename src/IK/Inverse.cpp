/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Inverse.cpp
 *  模块:   ik（L8 机床运动学） / ik（逆运动学求解器）
 *  职责:   七种构型的旋转闭式解、平移线性解、分支选择与逐位/增量解的边界
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **两步法是本层的骨架**：① 旋转先行——由目标刀轴解出全部旋转角；
 *      ② 平移随后——把旋转结果代入，解一个 3×3 线性方程组出 XYZ。
 *      理由是**刀轴只由旋转关节决定**（平移不改变方向），于是旋转求解是
 *      与位置无关的二维闭式问题，位置则退化为线性系统。
 *
 *      **本文件同时承载本层内部的共享数学内核**（命名空间 `xn_ik`）：
 *      向量 / 3×3 矩阵 / 运动链正运动学 / 两轴闭式解。同层的 `Singular.cpp`、
 *      `IK.cpp`、`PostXf.cpp` 复用这些符号，故它们是**层内实现细节**，
 *      不在公共头中，也不构成对公共契约的扩展。
 *
 *      **旋转解的坐标约定（本层最关键的一处裁决，见文末缺口 ①）**：
 *      《09 篇》§2.1 给出正向运动学的**链连乘**定义
 *      （`T_chain = T_0 · T_1 · … · T_{n-1} · toolFrame`，关节序 = 物理串联序，
 *      基座侧关节的旋转是**最外层**因子），而《09 篇》§4 给出的七种构型
 *      闭式解却把**先列出的那根轴**写成**最内层**因子。两者的旋转次序相反。
 *      本实现的处置是：
 *        · 正向运动学**严格按 §2.1** 实现（它是机床模型的定义，与
 *          `Machine.h` rev2 勘误「关节序列 = 物理串联序」一致）；
 *        · 逆向运动学**按 §2.1 的连乘次序**反解，即用同一套 FK 约定
 *          推导闭式解，使《09 篇》§2.3 规定的 **FK 往返校核**恒等成立；
 *        · 《09 篇》§4 的闭式解在"基座轴 = Y、次轴 = X、零位刀轴 = +Z"的
 *          规范取向下**逐字成立**（T-T：`B = −asin(Vy)`、`C = atan2(Vx, Vz)`；
 *          T-H：`A = asin(Vx)`、`C = atan2(−Vy, Vz)`；H-T：`B = atan2(Vx, Vz)`、
 *          `C = −asin(Vy)`；H-H：`E = ±acos(Vz)`、`D = atan2(Vx, −Vy)`），
 *          本实现在非规范取向下给出其**推广形式**（轴向任意时的闭式解）。
 *
 *      **确定性是硬指标，不是"尽量"**：① 三角函数**调用次序固定**且禁用
 *      `sincos`；② 分支**枚举顺序固定**（规范主支在下标 0）；③ 分支**选择
 *      规则固定**且**禁用 epsilon 判等**——并列时取下标最小者，判据是严格
 *      小于。用浮点容差判并列会让判据随噪声漂移，逐位一致随之失效。
 *
 *      **不裁剪超限解**：超限必须报错。把超限解裁到边界会让刀尖偏离目标
 *      位置，刀具扫过的材料集合与设计不符，是**实际过切**。正确处置是让
 *      上层改刀路。
 *
 *      **W205：增量入口（`XnIk_SolveIncremental`）的三处修**（D-212 ② 第一步；
 *      事实源：`build/wave/w202/w202_incremental_contract.md`，只读查实）——本入口
 *      此前**从不产生增量解**，且**违反本层自己的不变量**：① **D-ω1（伪逆漏乘
 *      `Aᵀ`）** ⇒ 把 ω 的**笛卡尔分量**当成**关节坐标** ⇒ 旋转增量投到**错误
 *      的关节**；② **D-ω2（弧度当度）** ⇒ 增量小了 **57.29578 倍**（＝180/π）
 *      ⇒ ①＋② 合起来 ⇒ 旋转步**几乎不动** ⇒ 公共头承诺的「仅供交互预览」**悬空**；
 *      ③ **补关节行程校核**（**回归契约**，不是加严）⇒ 改前超行程仍报 `XN_OK`
 *      ⇒ 违反公共头不变量「**超限解一律报错而不裁剪**」。**零 ABI**、**不新增
 *      错误码**、**不裁剪**；⚠️ **本波不做位置校核**（D-212 ② 第二步：位置判据
 *      待**修后实测数据**再裁）。逐条根因与实测数字见**变更段 rev13** 与
 *      `XnIk_SolveIncremental` 处的代码注释（本段只留结论，不重复正本）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 《09 篇》§4 的闭式解旋转次序与 §2.1 的链连乘次序相反，且 §4.5
 *         的散文（"D 在已摆过的刀轴上"）与同节公式互相矛盾；本实现以
 *         §2.1 为准并作显式登记，详见文末。
 *      ② 《09 篇》§4.2 断言"T-T 与 H-T 闭式解形式完全相同（同样的 asin /
 *         atan2 配对）"，但同篇 §4.4 与 §4.2 给出的两组公式的配对恰好
 *         **互换**（T-T 是 B 走 asin，H-T 是 C 走 asin）；本实现按各节
 *         自身给出的公式与轴向定义执行。
 *      ③ 《09 篇》§4 的"补支"只改了反三角函数那一根轴，另一根必须随之
 *         平移 180°（否则两组解对应**不同的**刀轴）；本实现按几何正确
 *         的成对分支给出，并在分支排序里体现主支优先。
 *      ④ `XnIkRotCtx` **不带运动链指针**，故 `XnIk_Rot3Axis` 无法在核内
 *         完成"目标刀轴 vs 链上刀轴"的一致性前置检查；该检查由持有机床
 *         句柄的 `XnIk_SolveDetail` 承担。
 *      ⑤ `XnIkSolveDetail` 无"逐刀位"字段，而 `XnIkPathStat` 只给汇总；
 *         逐刀位明细由 `XnIkMoveSolve` 承载，属 `PostXf.h`。
 *      ⑥ 增量解所需的**旋转轴矩阵伪逆**在 `Machine.h` 中无缓存位
 *         （《09 篇》D-05）；本实现按固定 Tikhonov 正则即时求逆（固定 λ，
 *         固定扫描次序 ⇒ 仍逐位可复现），并按头文件要求标注其**不逐位
 *         等于**逐位解。
 *      ⑦ 《09 篇》§6.2 规定 `XN_IK_MIN_TURN` 求**整段**总转角最小。W255 曾因
 *         「本层**无分配入口**」而只能分块 ⇒ W257b 引入 `XnArena` 后改为**两遍法
 *         的全段全局 DP** ⇒ **本项已收口**（缺口 ⑦ 关闭；细节见 `SolvePathCore`）。
 *
 *      **批量解算的块长不变式（本文件的硬约束）**：`SolvePathCore` 的块缓冲
 *      （`PathBlockBuf`）容量 == `kMinTurnBlock` ⇒ **块长必须恒 <= 它**（同一常量
 *      ⇒ 结构上不可能越界；W257b 起该缓冲**经 Arena 分配** ⇒ 栈占用与刀路长度无关）。
 *
 *      **非有限浮点入参（D-94 结构体承载浮点审计；rev4 已兑现）**：
 *      `XnIkOpts` 的**全部浮点字段**——`tolDeg` 与 `work` 帧的**十二个**
 *      分量（`origin` / `z` / `x` / `y` 各三分量）——须有限；非有限 ⇒
 *      `XN_BAD_PARAM`，**失败路径不改写调用方出参**（实测哨兵
 *      0x5A5A5A5A 未被改写），**合法入参逐位不变**。**为什么**——
 *      ① `tolDeg` 是**校核容差**：`+Inf` 让"刀轴夹角 <= 容差"恒成立 ⇒
 *      **FK 往返校核被架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀风险）；
 *      `NaN` 与任何值的比较恒为 false ⇒ 容差被**静默换成默认 0.01** ⇒
 *      调用方要求的容差根本没生效。② `work` 帧的 NaN 让 `EffectiveWcs` 的
 *      `LenSq(f.z) > kTiny` 恒假 ⇒ 调用方的工件系被**静默丢弃**、改用机床
 *      默认系 ⇒ 刀位整体错位。**处置**——只补校验、只报错，**绝不修正**
 *      （不夹 0、不换缺省：`00 篇` §3.3 禁"自动修正"）；校验在**任何落笔
 *      之前** ⇒ 失败不改写出参。**判据只管非有限**：`tolDeg <= 0` 是合法值
 *      （头注：`<= 0` 用默认 0.01）⇒ 不得把 0 判成非法；`work` 全零是
 *      "未给工件系"的合法写法。**覆盖 `work.z.*`**：枚举器因嵌套深度上限 2
 *      未把它列入清单，但本层**确实读它** ⇒ 漏判它就是漏判一条真实读点。
 *
 *      **刀尖 / 刀轴的三分量守卫（rev5 补齐，D-88 / D-94）**：`XnIk_Solve` /
 *      `XnIk_SolveDetail` / `XnIk_SolveIncremental` 的 `tip` 与 `axis`
 *      （`XnAxis` 是 `XnVec3` 的**类型别名** ⇒ 同一组三分量）须有限；非有限 ⇒
 *      `XN_BAD_PARAM`，**失败路径不改写调用方出参**，**合法入参逐位不变**。
 *      **为什么**——`NaN` 与任何值的比较恒为 false ⇒ `axisErr > tol` 恒不成立
 *      ⇒ **FK 往返校核被架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀风险）；且
 *      `tip` 的 NaN 让**解出的关节角本身是 NaN** ⇒ **NaN 进 NC**（NC 只写角度
 *      ⇒ 该跳变在程序里不可见 ⇒ 现场表现为莫名抖动甚至撞刀）；`+Inf` 让同一
 *      比较恒真 ⇒ 校核同样被架空。**处置**——只报错、**绝不修正**（不夹 0、
 *      不换缺省）；校验在**任何落笔之前** ⇒ 失败不改写出参。
 *
 *      **rev6：`XnIk_LinSolve` 的非有限守卫（W86 P0，D-94 / D-123）**——本入口
 *      读取 `ctx` 的 `rotAngle[0..2]` 与 `target` 三分量、链的 `joints[].dir` 与
 *      `joints[].origin` 各三分量、`toolFrame.origin` 三分量 ⇒ 非有限 ⇒
 *      `XN_BAD_PARAM`，**失败路径不改写 `ctx->value[]`**（校验在**任何落笔之前**，
 *      `nLin == 0` 的 `value[] = 0` 早退分支也在其后）。**为什么必须自己守**——
 *      它是本层**唯一直接消费调用方 `ctx` 与链**的入口（形参是**非 const** 指针
 *      ⇒ 门禁按"出参方向"把它排除 ⇒ 这条路径上的浮点**从未被审计**）：改前实测
 *      （W84 离屏探针）`chain.toolFrame.origin.x = NaN` ⇒ 返回 `XN_OK` 且
 *      `ctx->value[0]` = NaN（位模式 0x7ff8000000000000）⇒ **NaN 进刀路 ⇒
 *      NaN 进 NC**；`chain.joints[0].origin.x = NaN` ⇒ 同。**口径**：**不读 ⇒
 *      不判**（`joints[].minT/maxT`、`toolFrame.z/x/y`、`partFrame.*` 本入口不读
 *      ⇒ 判它们属**过度校验**）。另补**链关节数越界**守卫（`nJoints` 由调用方
 *      给出 ⇒ 越界会越界读 `joints[6]`）。
 *
 *      **rev7：两处"直调路径"的非有限守卫（W89；D-98 / D-102 ① / D-94）**——
 *      ① **七个 `XnIk_Rot*` 旋转核**（共用前置 `sRotCtxCheck` **一处**覆盖七核）：
 *      它们读 `ctx->target` 与 `ctx->rot[i].dir` 却**自身无非有限守卫**——树内
 *      `ctx` 来自机床链（建机期已校验）⇒ 树内无危害，但**外部直调**可喂 NaN ⇒
 *      候选角变 NaN 而 `status` 仍报 `XN_IK_OK` ⇒ **又一处假安全**（D-98：
 *      漏报 = 过切）。改前实测（W89 离屏探针）：`ctx->target.x = NaN` ⇒ `XN_OK`
 *      + `out->status = XN_IK_OK` + `out->angle[0][0]` = NaN（0x7ff8000000000000）
 *      ⇒ **NaN 进刀路 ⇒ NaN 进 NC**；`ctx->rot[0].dir.x = NaN` ⇒ 同。处置：非有限
 *      ⇒ `XN_BAD_PARAM`（**置于任何落笔之前** ⇒ `out` 逐字节未改写）；**不读 ⇒
 *      不判**（`prev[]` / `tolDeg` / `rot[i].origin` / `minT` / `maxT` 不读；
 *      `nRot < 2` 时两个字段都不读 ⇒ 既有错误码 `XN_MACH_TOPO_BAD` 一字不动）。
 *      ② **`XnIk_VerifyFk`**（FK 往返校核，本层唯一自检）：读 `vf->joints[0..
 *      nJoints-1]` / `vf->tip` / `vf->axis` ⇒ 非有限 ⇒ `axisErr` / `posErr` 变
 *      NaN ⇒ 调用方"误差 <= 容差"恒假 ⇒ **假安全**（树内无调用者，但它是**公共
 *      导出入口** ⇒ 宿主可直调）。改前实测：`vf->tip.x = NaN` ⇒ `XN_OK` +
 *      `posErr` = NaN。处置：非有限 ⇒ `XN_BAD_PARAM`（**失败不改写 `axisErr` /
 *      `posErr`**）。
 *
 *      **rev9：批量路径的逐元素版本头校核（W126 / D-161 ①）**——W111 在
 *      `XnIkMoveSolve` **末尾追加** `station` ⇒ `sizeof` 112 → 120（偏移 112、
 *      对齐仍 8）。`SolvePathCore` 回填明细时**只写不校**每元素的 `structSize`、
 *      并**以新步长 120** 寻址 ⇒ **旧调用方**（按 112 B/元素分配数组）被
 *      **越界写**（ASan 实测：`heap-buffer-overflow, WRITE of size 4`，一般式
 *      `8N−8` 字节越界）。**单点路径**（`XnIkXf_SolveMove`，
 *      `src/IK/PostXf.cpp`）**校了** `structSize` ⇒ 旧调用方在单点路径上
 *      **响亮失败**，批量路径却**静默越界** ⇒ **两入口口径不一致**。
 *      处置：**回填之前**加一遍**预检**（只读 `out[idx].structSize`，**零写入**）：
 *      ① `== 0`（未预置）⇒ **沿用现状**（引擎按当前布局代写，**不报错**——
 *      未预置的调用方**不可能**声明旧布局 ⇒ 它按当前布局分配）；② `== sizeof
 *      (XnIkMoveSolve)` ⇒ 相符，正常；③ **其它**（典型的旧调用方 112）⇒
 *      **`XN_BAD_PARAM`**（**与单点路径同码** ⇒ 两入口口径一致；**把 UB 换成
 *      显式错误**）。**只扫将被写的元素**（`idx < n && idx < outCap`）⇒ 未被写
 *      的元素**不判**（D-94「不读 ⇒ 不判」）。**既有守卫的判据与错误码一字
 *      不动**（D-102 ①）：新判据置于 `XnMachine_Ask` / `PrevFinite` /
 *      `nAllRot > 3` **之后** ⇒ 既有错误码的优先级**逐位不变**。
 *
 *      **rev10：调用方工件系"整体取代"的可观测化（W155）**——`EffectiveWcs`
 *      在 `opts->work` 给了时**整体取代**机床工件系：机床的 `wcs.rotary`（β）
 *      与 `wcs.shift[0..2]`（G54 偏置）被**清零**（**不叠加**）。改前这次取代
 *      对调用方**完全不可见**（返回码 / 覆盖位 / 诊断**均无差异**）⇒ 宿主
 *      **无法自省**"β 被丢弃"⇒ 而 β 丢弃会**改变解出的 A/B 角**。处置：只在
 *      **取代决策发生的唯一地点**（`EffectiveWcs`）发一条 `XN_DIAG_WARN` 诊断
 *      （状态码 `XN_OK`）——**执行成功并告警**，不是错误码 ⇒ 不改返回码、不让
 *      求解失败；**取代逻辑、判据、求解路径一字未改** ⇒ 关节角输出**逐位不变**。
 *      **判据**：`opts != nullptr` 且 `LenSq(opts->work.z) > kTiny`（**逐字沿用**
 *      取代判据，不另立判据）**且**机床侧存在**被丢弃的非零数值量**
 *      （`wcs.rotary != 0` 或 `wcs.shift[0..2]` 有任一分量 `!= 0`）⇒ 否则
 *      **不发**（没有东西被丢弃 ⇒ 不制造噪声）。**口径**：机床工件系的**姿态**
 *      （`wcs.frame`）被替换**始终发生**，但那是**替换**、不是**丢弃** ⇒ 诊断
 *      针对的是**数值量**的丢失（β 与 G54 偏置）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/diag、core/mem、math/pos、
 *           machine/machine、motion/toolpath、ik/ik、ik/singular、ik/inverse
 *  导出:   XN_IK_MAX_BRANCHES、XnIkRotCtx、XnIkRotBranches、XnIkLinCtx、
 *          XnIkSolveDetail、XnIkPathStat、XnIkVerify、XnIk_RotTableTable、
 *          XnIk_RotTableHead、XnIk_RotHeadTable、XnIk_RotHeadHead、
 *          XnIk_RotMixed、XnIk_RotMillTurn、XnIk_Rot3Axis、XnIk_LinSolve、
 *          XnIk_SolveDetail、XnIk_SolvePathDetail、XnIk_SolveIncremental、
 *          XnIk_VerifyFk
 *  不变量: 输出的关节向量长度恒 == 链内关节数且**按物理串联序**（旋转轴在
 *          链中的位置由构型决定，不得假设"线性在前"）；非 `AXIS_LOCKED` 时
 *          刀轴与目标刀轴的夹角 <= 容差；每个解都过 FK 往返校核；超限解
 *          一律报错而不裁剪；掩码的位号是**链内关节号**；**批量路径与单点
 *          路径对 `structSize` 的口径一致**——两者都校版本头：未预置（0）
 *          ⇒ 沿用现状（引擎代写当前布局）；等于当前 `sizeof` ⇒ 相符；其它
 *          ⇒ `XN_BAD_PARAM`（**不静默按旧布局解释**）
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev22 W3ik（批量 ↔ 逐点**逐位一致**）：**非 MIN_TURN 的「枚举 ＋
 *                    选优」改成逐刀位进行**（用**本刀位的滚动 prev**）⇒ 批量入口
 *                    `XnIk_SolvePath` 与逐点入口 `XnIk_Solve` **逐位一致**。**根因**：候选
 *                    **枚举本身就依赖 `prev`**（度量 ＋ 锁死轴沿用）⇒ 旧写法「整块先枚举、
 *                    后选优」用的是**块入口 prev**（旧注释「分块不改变结果」**是假的** ⇒
 *                    已订正）⇒ 块内深处刀位按陈旧 prev 选支 ⇒ 相邻步长可达 **180°**
 *                    （过切/撞刀风险）。**MIN_TURN 一字不动**；块长恒 32（W41 不回退）；
 *                    零分配；栈帧 -O0 2832 B / -O2 2624 B；零 ABI、公共头零改动。
 *                    ★★ **rev22 前提补正（2026-10-24，负责人独立复算后追加）**：
 *                    「批量 ≡ 逐点」这条断言**有一个前提**：**调用方须逐刀位把上一刀位的
 *                    解回填进 `opts.prev`**（逐点入口的 `nPrev` 须 == 链关节数 ⇒
 *                    `hasPrev` 为真）。**为什么必须写明**：`SolvePathCore` 把
 *                    `eff.nPrev` **无条件**置为 `chain.nJoints`（⇒ 批量路径**恒**有
 *                    有效 prev，**恒**是链式语义）⇒ 与「调用方**不**传 prev 的逐点
 *                    调用」（`hasPrev` 假 ⇒ 度量按 prev=0、锁死轴**不**沿用）
 *                    **本就是两种语义** ⇒ 实测该档位下两者**必然**不一致（探针
 *                    `build/_lead/w3ik/w3ik_probe.cpp` 的 `noprev` 档位：
 *                    T-T / NEAREST / 3721 刀路 ⇒ 逐位不一致 **175** 处）。
 *                    ⇒ 这**不是**修复不完整，而是**两条不同的语义** ⇒ 断言的
 *                    **正确表述**是：「批量入口 ≡ **链式**逐点调用（逐刀位回填 prev）」。
 *      2026-10-23  rev21 W257b：① **MIN_TURN 改成「两遍法 ＋ Arena」的全段全局
 *                    DP**（兑现《09 篇》§6.2「整段最小」；**删掉** W255 的 64 KB
 *                    固定容量栈回溯表 ⇒ 栈占用降到常数级；**取消** >65536 点的分块
 *                    回落 ⇒ 刀位数不再有上限）；② 块内工作缓冲一并**搬进 Arena**
 *                    ⇒ `SolvePathCore` 栈占用与刀路长度无关；③ 失败路径**逐位
 *                    不变**，Arena 分配失败**如实报 `XN_OOM`** 且不改写出参。
 *                    **零 ABI**、余模式逐位不变（细节见 `SolvePathCore` 的 DP 段）。
 *                    兑现《09 篇》§6.2「整段最小，非逐点」；回溯表 ＝ 1 字节/刀位
 *                    （固定容量 65536 刀位）＋ 回填需再枚举一趟 ⇒ 代价见 DP 段注释。
 *      2026-10-23  rev19 W254：MIN_TURN 分块 DP 的前驱判据改成《09 篇》§6.2 的「**累计 ＋
 *                    转移**取最小」（原按局部步长 ⇒ 非全局最优）；`dp` ＝ 自块首位起算的
 *                    累计代价（不可达 ＝ ＋∞）⇒ 零 ABI、余模式逐位不变（详见 DP 段注释）。
 *      2026-10-23  rev18 W252：**修 `XN_IK_MIN_TURN` 分块 DP 的「累计转角从未被
 *                    最小化」缺陷**（根因与逐行分析见 `SolvePathCore` 的 DP 段
 *                    注释）：`dp`/`bt` 从第 2 行起**从不写入** ⇒ 恒取支 0 ⇒ **契约
 *                    违背**（《09 篇》§6.2「整段最小」＋ `IK.h:102`「总转角最小」＋
 *                    `Inverse.h:205`「`turnTotal` ＝ MIN_TURN 的优化目标」）⇒ 本条是
 *                    **缺陷修复**（承诺语义**不变**）。**处置**：DP 递推改成「**首见即
 *                    写入**」的 `first` 标志写法，`bt` **同步**写入（只修 `dp` 会得到
 *                    「代价对、回溯错」的半修状态）。**代价定义一字未改**
 *                    （`Wrap180` ＋ `fabs` 逐轴求和）；**零 ABI**；其余模式逐位不变。
 *      2026-10-23  rev17 W239（0.3.0 版本批 A18）：**IK 求解次序重排 ＋
 *                    「结构性 no-op」判据**——① **次序**：`ProcessOneCand` 的
 *                    「锁死轴判据 ＋ 沿用上一刀位」从「② 平移线性解**之后**」提到
 *                    「② 平移线性解**之前**」，且 ② 的旋转角改取**最终**关节值
 *                    （`lc.rotAngle[i] = joints[sc.ridx[i]]`）⇒ 换值后刀尖仍命中。
 *                    **能力缺口**：改前「锁死轴换值」发生在平移解**之后** ⇒ 换值
 *                    改变刚体位姿 ⇒ ④ 的 FK 往返校核（`posErr` > `kPosTolMm`）把
 *                    候选作废 ⇒ 立式 MIXED3 的「刀轴恰为 ±Y」两目标报
 *                    `XN_MACH_AXIS_LOCK`（**54/56**）；改后为 **56/56**。
 *                    ② **致命计数口径**：新增层内静态判据 `StructuralNoopMask`
 *                    ——旋转轴 j 是「结构性 no-op」当且仅当 `dir_j ∥ toolFrame.z`
 *                    **且**其后每根旋转轴的 `dir` 也都 ∥ `toolFrame.z` ⇒ 该轴对刀轴
 *                    **恒等 no-op** ⇒ 它**不占用**一个「用来满足刀轴约束」的自由度
 *                    ⇒ **不计入**「≥2 轴锁死」的致命计数，但**仍如实报进
 *                    `lockedMask`**。③ **零 ABI**：公共头的**布局 / 枚举值 / 函数
 *                    签名 / 结构体字段一字未动**（只改注释与文档文本）。
 *                    ④ **失败语义不变**：不可表达 ⇒ 仍 `return 0`；致命 ⇒ 仍
 *                    `return -1`（`XN_MACH_AXIS_LOCK`）⇒ **错误码集合零变化**。
 *                    ⑤ **确定性（P6）**：判据只看链的**静态**量（不读关节角）⇒
 *                    无迭代、无随机、无收敛依赖；掩码与旧次序**逐位相同**。
 *      2026-10-22  rev16 W230：**MIXED 冗余参数的候选生成器补「可行弧内部」采样**
 *                    ——**能力缺口**：MIXED 的冗余参数 `q2` 的候选集只有 `{0}` ∪ 4 个
 *                    **可行弧端点**（`MixedQ2Candidates`）⇒ 端点处两轴子链恰在**可达
 *                    边界**（`λ → 0` ⇒ 肘部伸直 ⇒ `|q1| → 180°`）⇒ **健康解所在的弧
 *                    内部从未被采样** ⇒ 几何可达的姿态被判「超限」（卧式 MIXED3 实测
 *                    56 个目标里 **24** 个报 `XN_MACH_LIMIT`，而它们在**连续** `q2` 上
 *                    都有库内 FK 复核通过的解 ⇒ 缺口在**候选生成器**，不在机床能力）。
 *                    **处置**：**主候选优先 + 弧内确定性回退**——① 主候选（今日的
 *                    `{0}` ∪ 4 端点，选法一字未改）**有效**时**直接采用** ⇒ 已解出
 *                    的目标**逐位不变**；② 主候选**未过校核**时，按**固定次序**遍历
 *                    **可行弧内部采样点**（`MixedQ2InteriorSamples`：每弧等分 16 段取
 *                    段中点 ⇒ 32 点；次序 ＝ 离弧端点的**相对深度由深至浅** ⇒ 先试
 *                    **最内部**的点（`λ` 最大 ⇒ 解最不near退化），并列按 `|q2|` 升序、
 *                    同值取小者），每个采样点试**两轴闭式的两支**（**主支优先**，与
 *                    `OrderBranches(kBranchAsin)` 同规则），取**第一个**过完
 *                    「平移线性解 → 限位校核 → FK 往返校核」的候选。
 *                    **仍只产出 1 个候选**：命中即用（`nCandidates` 仍为 1）⇒ 公共头
 *                    `include/XN/IK/Inverse.h:334`「一目标一候选」**一字不改** ⇒
 *                    **零 ABI**（未动任何公共头、未新增错误码、未裁剪超限解）。
 *                    **核内不读行程**：采样与试解都在**上层**（`CollectCandidates`）
 *                    ⇒ 旋转核**仍不读** `minT/maxT`（共同契约 ⑥ 不动）。
 *                    **确定性**：采样集与次序**写死**（无随机初值、不依赖收敛）⇒ 同一
 *                    输入两次跑**逐位相同**（P6）。
 *      2026-10-22  rev15 W215（D-4 主修法）：**零位刀轴预旋转到 +Z**——闭式核的
 *                    **规范形式**假定「零位刀轴 = +Z」（`sSolveTwoAxes` /
 *                    `SolveMixed` 的 `v0 = {0,0,1}`）⇒ 零位刀轴 ≠ +Z 的机床
 *                    （卧式机）解出的姿态**恒偏** `angle(toolFrame.z, +Z)` ⇒ ④ 的
 *                    FK 往返校核（**真链**）把错姿态候选**全部剔除** ⇒ 表现为
 *                    「**全不可解**」（**假阴性**；安全面无恙——错解进不了刀路）。
 *                    **处置**：`MakeSolveCtx` 构造旋转求解上下文时，把**目标刀轴**
 *                    与**每根旋转轴的零位轴向**一起按**最小旋转** `R`
 *                    （`R·toolFrame.z = +Z`）转到 `R` 系 ⇒ 核看到的就是规范问题；
 *                    又因 `R_{R·d}(q) = R·R_d(q)·R⁻¹` 且 `R⁻¹(+Z) = toolFrame.z`
 *                    ⇒ 两式**等价** ⇒ 解出的角度**仍是原链的角度**（FK 复核与
 *                    限位校核**仍在真链上** ⇒ 安全面不变、能力面恢复）。
 *                    **零 ABI**（未动任何公共头：`XnIkRotCtx` **无需**加字段 ⇒
 *                    零位刀轴取自**链**（`chain.toolFrame.z`，公共可写字段），
 *                    且闭式核这条路径**拿得到**——`MakeSolveCtx` 收链）。
 *                    **R 的唯一性**：最短弧旋转在 `t ≠ −(+Z)` 时**唯一**（轴 =
 *                    `normalize(t × +Z)`、角 = `angle(t, +Z)`）⇒ 同一输入两次跑
 *                    **逐位相同**（P6）；`t = +Z` ⇒ `R = I` 且**不碰任何数值**
 *                    ⇒ **立式机结果逐位不变**；`t = −(+Z)` ⇒ 最短弧的轴**不唯一**
 *                    ⇒ 取**规范选取**（绕 +X 轴 180°；确定性 ⇒ 不破坏 P6）。
 *                    **不裁剪**（超限仍报 `XN_MACH_LIMIT`）；**3AXIS 不受影响**
 *                    （`nRot == 0` ⇒ 无轴可转 ⇒ 不预旋转）。
 *      2026-10-22  rev14 W210：清掉 `XnJoint.type` 的**残余直读**——`RotJointIdx`
 *                    （:504）、`SolvePathCore`（:1572）、`LinJointIdx`（:1052）原为
 *                    `chain.joints[j].type` **直读**枚举 ⇒ 宿主塞入域外值时
 *                    **一读即 UB**（D-109 ③）⇒ 改 `sEnumRaw(...)` **按位取值**
 *                    + **按整数值**判。本文件其余 `jt.type` 读点（:529 / :959 /
 *                    :2295 / :2314）本就是按位取值 ⇒ **同文件口径统一**。
 *                    **判据集合与错误码一字未动**（D-102 ①）；**零 ABI**（未动公共头）。
 *      2026-10-22  rev13 W205（D-212 ② 第一步）：**修增量入口
 *                    `XnIk_SolveIncremental` 的三处缺陷**——① **D-ω1**：伪逆
 *                    **漏乘 `Aᵀ`**（实现算的是 `(AᵀA+λI)⁻¹·ω`）⇒ 旋转增量投到
 *                    **错误的关节**（实测 `appliedJ1 = 0`）⇒ 改为
 *                    `(AᵀA+λI)⁻¹·(Aᵀω)`；② **D-ω2**：ω 是**弧度**而关节角是
 *                    **度** ⇒ 增量小了 **57.29578 倍**（180/π）⇒ 改为
 *                    `joints += RadToDeg(dq)`；③ **补关节行程校核**（**回归
 *                    契约**，不是加严）：改前**完全不校**行程 ⇒ 实测 X = 900 mm
 *                    （限 ±500）仍返回 **`XN_OK`**、`joints[2] = 900` ⇒ **违反**
 *                    公共头不变量「超限解一律报错而不裁剪」⇒ 现在超限 ⇒ **回退
 *                    `XnIk_SolveDetail`**（该入口自带同一道校核）⇒ 真正不可达时
 *                    返回**既有错误码 `XN_MACH_LIMIT`**（与主路径同输入同码）。
 *                    **零 ABI**（未动任何公共头）、**不新增错误码**、**不裁剪**。
 *                    **行为变化面**：①＋② 使旋转步**真正生效** ⇒ 增量解的
 *                    **自有解分支**输出**按设计改变**（旧：旋转步几乎不动 ⇒
 *                    报出的刀轴误差 ≈ 完整残余；新：增量落到**正确关节**、
 *                    **量纲比 1.0**）⇒ 回退分支（`XnIk_SolveDetail`）与**主路径
 *                    逐位不变**；③ 只把"今天报成功但超行程"的输入改成报错。
 *                    ⚠️ **本波不做位置校核**（待修后数据）。
 *      2026-10-21  rev12 W192（D-203 ④ 2 的 **D5**）：**修线性段"双计下游旋转"**——
 *                    系数列由 `after[i]·before[i]·dir_i` 改为 **`before[i]·dir_i`**
 *                    （= FK 对平移角的偏导；下游旋转**不**参与位移的再次旋转）
 *                    ⇒ STRADDLE / BACK 布局的刀尖位置误差由 2.025068341 /
 *                    4.747624082 mm 降到 ≤ 1e-6 mm；FRONT（旋转全在平移之前）
 *                    `after[i] ≡ I` ⇒ **逐位不变**。**零 ABI**（未动公共头）。
 *      2026-10-21  rev11 W184：**修 MIXED（3 旋转关节）旋转解的三处缺陷**——
 *                    ① **单位混用**（`theta` 是**弧度**却被写进**度制**的 `q[]`
 *                    与行程限 ⇒ 关节角小了 57.2958 倍 ⇒ 可解倾角被压到
 *                    `tolDeg/0.982547`（默认 0.01° ⇒ ≤ 0.0102°））；② **量纲
 *                    错配**（`:649` 把**绝对量**换成**增量**、`:652` 却减**增量**
 *                    ⇒ 同轴重复时 `theta` 反而变大 ⇒ 必败）；③ **退化分支误判**
 *                    （`V0 ∥ V` 直接判无解 ⇒ **目标刀轴 = +Z 也解不出** ⇒ 连零
 *                    倾斜都编程不了）。**处置**：MIXED 改用**三轴定位的闭式分解**
 *                    ——第三根轴（最内层）取作**冗余参数** `q2`，余下两轴交给
 *                    **已验证的两轴闭式** `SolveTwoAxes`（球面求交 ⇒ 至多两支）
 *                    ⇒ 内部**一律用度**、**只出绝对角**（结构上杜绝绝对/增量
 *                    混用）、**不读** `minT/maxT`（不裁剪超限解 ⇒ 交上层剔候选）、
 *                    退化（同向）⇒ **零位候选**。**零 ABI**（未改任何公共头）；
 *                    **只影响 MIXED 路径**（`SolveMixed` 仅 `XnIk_RotMixed` 调用）
 *                    ⇒ 其余六构型的解**逐位不变**。
 *      2026-10-21  rev10 W155：**调用方工件系"整体取代"机床工件系的
 *                    可观测化**——`EffectiveWcs` 在「`opts->work` 给了」（判据
 *                    **逐字沿用**取代判据 `LenSq(f.z) > kTiny`）**且**机床侧
 *                    存在**被丢弃的非零数值量**（`wcs.rotary != 0` 或
 *                    `wcs.shift[0..2]` 有任一分量 `!= 0`）时，发一条
 *                    `XN_DIAG_WARN` 诊断（状态码 `XN_OK`）：调用方工件系整体
 *                    取代了机床工件系 ⇒ β 与 G54 偏置被丢弃（不叠加）⇒ 已发
 *                    告警；本次求解照常完成。**这是"执行成功并告警"，不是错误
 *                    码**（铁律：检出问题 ≠ 执行失败）⇒ 返回码与求解结果
 *                    **一字未改**（关节角逐位不变）。**消息是静态字面量**
 *                    （`XnDiagRecord.msg` 是借用视图 ⇒ 须静态存储期）。
 *                    **零 ABI 变化**（未改任何公共头）。
 *      2026-10-21  rev9  W126 / D-161 ①：**批量路径的逐元素版本头校核**——
 *                    `SolvePathCore` 回填明细前**新增一遍预检**（只读
 *                    `out[idx].structSize`，**零写入**）：`structSize == 0`
 *                    （未预置）⇒ **沿用现状**（引擎按当前布局代写，不报错）；
 *                    `== sizeof(XnIkMoveSolve)` ⇒ 相符，正常；**其它**（典型
 *                    旧调用方的 112）⇒ **`XN_BAD_PARAM`**（**与单点路径
 *                    `XnIkXf_SolveMove`（`src/IK/PostXf.cpp`）同码** ⇒ 两入口
 *                    口径一致）。**只扫将被写的元素**（`idx < n && idx < outCap`）
 *                    ⇒ 未被写的元素不判（D-94「不读 ⇒ 不判」）。**既有守卫的
 *                    判据与错误码一字不动**（D-102 ①；新判据置于
 *                    `XnMachine_Ask` / `PrevFinite` / `nAllRot > 3` **之后**
 *                    ⇒ 既有错误码优先级逐位不变）。**零布局变化**、**零 ABI
 *                    变化**；合法路径（未预置 / 相符）**逐位不变**。
 *      2026-10-20  rev8  W111 / D-149（0.2.0 清单第 8 项后半）：`SolvePathCore`
 *                    **逐刀位回填** `XnIkMoveSolve.station`（**逐刀位工位号**）——
 *                    按 IR 的 `XN_LINK_STATION` 标记、**按索引升序**遍历（P6）：
 *                    **标记本身属于新工位** ⇒ **先递增再取用**（标记**之前**的
 *                    刀位为 -1、**标记及其后**为该工位号，0 起）；**整条刀路
 *                    无标记** ⇒ 全部 -1。计数器**跨块延续**（函数作用域局部量）
 *                    ⇒ 与"整条刀路一次性计数"等价。**既有解算结果与统计逐位
 *                    不变**（仅新增一个出参字段的写值）。
 *      2026-10-20  rev7  W89（D-98 / D-102 ① / D-94）：两处"直调路径"补**非有限
 *                    浮点入参**守卫——① 七个 `XnIk_Rot*` 旋转核（共用前置
 *                    `sRotCtxCheck` **一处**覆盖七核：`ctx->target` 三分量 +
 *                    `ctx->rot[i].dir` 三分量，i < `nRot` 且 `nRot >= 2`）；
 *                    ② `XnIk_VerifyFk`（`vf->joints[0..nJoints-1]` /
 *                    `vf->tip` / `vf->axis` 各三分量）。非有限 ⇒
 *                    `XN_BAD_PARAM`，**置于任何落笔之前** ⇒ 出参逐字节未改写
 *                    （哨兵实测）；**不读 ⇒ 不判**；合法入参逐位不变。
 *      2026-10-20  rev6  W86 P0（D-94 / D-123）：`XnIk_LinSolve` 补**非有限浮点
 *                    入参**守卫（`ctx->rotAngle[0..2]` / `ctx->target` 三分量 /
 *                    链 `joints[].dir` / `joints[].origin` 各三分量 /
 *                    `toolFrame.origin` 三分量）——非有限 ⇒ `XN_BAD_PARAM`；失败时
 *                    `ctx->value[]` 逐字节未改写（哨兵实测）；合法入参逐位不变。
 *                    另补**链关节数越界**守卫（`nJoints > 6` ⇒ 越界读 `joints[6]`）。
 *      2026-10-20  rev5  D-88 / D-94（W81 组）：补**刀尖 / 刀轴三分量**的非有限守卫
 *                    （`XnIk_Solve` / `XnIk_SolveDetail` / `XnIk_SolveIncremental`）——非有限
 *                    ⇒ `XN_BAD_PARAM`；失败时出参逐字节未改写（哨兵实测）；合法入参逐位不变。
 *      2026-10-20  rev4  D-94：补 `XnIkOpts` 的浮点入参守卫（`tolDeg` + `work` 帧十二
 *                    分量）——非有限 ⇒ `XN_BAD_PARAM`；失败不改写出参；合法入参逐位不变。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-19  rev1  初版（L8 运动学实现组：Step 1 旋转闭式 / Step 2
 *                    平移线性 / 分支选择 / FK 往返校核 / 增量预览解）
 *      2026-10-20  rev2  P0 内存安全：修 `XnIk_SolvePath` 批量解算的**栈
 *                    缓冲区越界写**（Move 数 > 32 ⇒ `bcand`/`bcnt`/`bbad`/
 *                    `pick` 以 `i < n` 索引 32 长的固定容量栈数组）。修复：
 *                    块长恒为 `kMinTurnBlock`（**不截断刀路 / 不只解前 32
 *                    个 / 不以"超长即报错"掩盖 / 不改堆分配**）；非 MIN_TURN
 *                    模式下分块与不分块**逐位一致**（`eff.prev` 逐点推进、
 *                    函数作用域 ⇒ 跨块自然延续）。另补登记契约缺口 ⑦。
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Singular.h"
#include "XN/IK/Inverse.h"
#include "XN/IK/PostXf.h"

#include <cmath>
#include <string.h>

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

namespace xn_ik {

// ── 常量 ────────────────────────────────────────────────────────────────────
// ⚠️ `kPi` 曾因**全文件无使用点**被删（未接 XK 的构型下它是未使用常量 ⇒ clang 的
//    `-Wunused-const-variable` 判红 ⇒ **gcc 默认不报 ⇒ 只有 clang 构型能发现**；
//    D-111）。**D4 预旋转**给了它**唯一**使用点（零位刀轴与 +Z **反向**时的
//    180° 规范旋转）⇒ 故**恢复**（此时它**不是**死常量）。
constexpr double kPi        = 3.14159265358979323846;  ///< π（**唯一使用点**：预旋转反向退化的 180°）
constexpr double kRadToDegC = 57.29577951308232087680;  ///< 弧度 → 度
constexpr double kDegToRadC = 0.01745329251994329577;  ///< 度 → 弧度
constexpr double kTiny      = 1e-12;  ///< 数值零阈（长度 / 角度归一）
constexpr double kAxisTol   = 1e-9;   ///< 两旋转轴正交性判据（1 − |cos|）
constexpr double kBranchEps = 1e-9;   ///< 分支合并判据（度）

/// W155：调用方工件系**整体取代**机床工件系 ⇒ 机床的 β 与 G54 偏置被丢弃时的
/// 告警文本。
///
/// @note **静态字面量**：`XnDiagRecord.msg` 是**借用视图**（指向本常量）⇒ 须
///       **静态存储期** ⇒ **禁** `snprintf` 拼数字（仓内约定：`src/Post/Emitter.cpp`、
///       `src/Sim/Time.cpp` 的诊断消息全是静态字面量）。
/// @note 文本**逐字固定**：诊断文本是宿主的**契约面**（宿主可据此做告警匹配）
///       ⇒ 不做运行时格式化 ⇒ 内容里没有要随实例变化的数量。
constexpr const char* kWcsOverrideMsg =
    "IK：调用方工件系（opts.work 的 z 非零）**整体取代**了机床工件系"
    " ⇒ 机床的 wcs.rotary（β）与 wcs.shift[0..2]（G54 偏置）**被丢弃**（**不叠加**）"
    " ⇒ 已发告警；**本次求解照常完成**（不是失败）";

// ── 向量 ────────────────────────────────────────────────────────────────────
double Dot(const XnVec3& a, const XnVec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

XnVec3 Cross(const XnVec3& a, const XnVec3& b)
{
    return XnVec3{ a.y * b.z - a.z * b.y,
                   a.z * b.x - a.x * b.z,
                   a.x * b.y - a.y * b.x };
}

double LenSq(const XnVec3& a) { return Dot(a, a); }

XnVec3 Add(const XnVec3& a, const XnVec3& b)
{
    return XnVec3{ a.x + b.x, a.y + b.y, a.z + b.z };
}

XnVec3 Sub(const XnVec3& a, const XnVec3& b)
{
    return XnVec3{ a.x - b.x, a.y - b.y, a.z - b.z };
}

XnVec3 Scale(const XnVec3& a, double s)
{
    return XnVec3{ a.x * s, a.y * s, a.z * s };
}

double DegToRad(double d) { return d * kDegToRadC; }
double RadToDeg(double r) { return r * kRadToDegC; }

/// 绕单位轴旋转（Rodrigues 公式）；`axis` 须为单位向量。
inline XnVec3 RotateAxis(const XnVec3& v, const XnVec3& axis, double angRad)
{
    const double c = std::cos(angRad);
    const double s = std::sin(angRad);
    const XnVec3  k = Cross(axis, v);
    const double  d = Dot(axis, v) * (1.0 - c);
    return XnVec3{ v.x * c + k.x * s + axis.x * d,
                   v.y * c + k.y * s + axis.y * d,
                   v.z * c + k.z * s + axis.z * d };
}

/// 有符号夹角（度）：从 `from` 绕单位轴 `axis` 转到 `to`。
///
/// ⚠️ **必须先投影到垂直于轴的平面**：绕轴转 θ 时，两向量的**无向夹角**
/// 一般**小于** θ（只有当向量与轴垂直时才相等）。直接用 `atan2((a×b)·axis,
/// a·b)` 得到的是"两向量的几何夹角"，不是"绕轴的转角"——在轴与向量不垂直
/// 时会解出错误的关节角（本层曾因此在 T-T 构型上把 20° 解成 15°）。
/// 投影后：`(f×t)·axis = sinθ·|f|²`、`f·t = cosθ·|f|²` ⇒ `atan2` 即为转角。
inline double SignedAngleDeg(const XnVec3& axis, const XnVec3& from, const XnVec3& to)
{
    const XnVec3 fp = Sub(from, Scale(axis, Dot(axis, from)));
    const XnVec3 tp = Sub(to, Scale(axis, Dot(axis, to)));
    const double s = Dot(Cross(fp, tp), axis);
    const double c = Dot(fp, tp);
    if (std::fabs(s) <= kTiny && std::fabs(c) <= kTiny) {
        return 0.0;                                   // 向量与轴共线：转角不唯一
    }
    return RadToDeg(std::atan2(s, c));
}

// ── 3×3 矩阵（行主序：m[r*3 + c]）──────────────────────────────────────────
void MatIdentity(double m[9])
{
    m[0] = 1.0; m[1] = 0.0; m[2] = 0.0;
    m[3] = 0.0; m[4] = 1.0; m[5] = 0.0;
    m[6] = 0.0; m[7] = 0.0; m[8] = 1.0;
}

void MatMul(const double a[9], const double b[9], double out[9])
{
    double t[9];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += a[r * 3 + k] * b[k * 3 + c];
            }
            t[r * 3 + c] = s;
        }
    }
    for (int i = 0; i < 9; ++i) {
        out[i] = t[i];
    }
}

XnVec3 MatApply(const double m[9], const XnVec3& v)
{
    return XnVec3{ m[0] * v.x + m[1] * v.y + m[2] * v.z,
                   m[3] * v.x + m[4] * v.y + m[5] * v.z,
                   m[6] * v.x + m[7] * v.y + m[8] * v.z };
}

/// 绕单位轴的旋转矩阵（与《09 篇》§2.1 的 `M_j(q_j)` 同构）。
void MatRotAxis(double m[9], const XnVec3& axis, double angRad)
{
    const double c = std::cos(angRad);
    const double s = std::sin(angRad);
    const double t = 1.0 - c;
    const double x = axis.x;
    const double y = axis.y;
    const double z = axis.z;
    m[0] = t * x * x + c;       m[1] = t * x * y - s * z; m[2] = t * x * z + s * y;
    m[3] = t * x * y + s * z;   m[4] = t * y * y + c;     m[5] = t * y * z - s * x;
    m[6] = t * x * z - s * y;   m[7] = t * y * z + s * x; m[8] = t * z * z + c;
}

/// 由右手系（z, x）构造旋转矩阵：列向量依次为 x、y = z×x、z。
void MatFromFrame(double m[9], const XnFrame& f)
{
    const XnVec3 z = f.z;
    XnVec3 x = f.x;
    const double d = Dot(x, z);
    x = Sub(x, Scale(z, d));                      // 正交化：去掉 z 分量
    const double len = std::sqrt(LenSq(x));
    if (len > kTiny) {
        x = Scale(x, 1.0 / len);
    }
    const XnVec3 y = Cross(z, x);
    m[0] = x.x; m[1] = y.x; m[2] = z.x;
    m[3] = x.y; m[4] = y.y; m[5] = z.y;
    m[6] = x.z; m[7] = y.z; m[8] = z.z;
}

// ── D4：零位刀轴的**预旋转**（零 ABI 的主修法）──────────────────────────────
//
// 闭式核的**规范形式**是 `V = R_{d0}(q0) · R_{d1}(q1) · (+Z)` ⇒ 它**假定**零位刀轴
// 恰为 `+Z`。而 FK 用的是**真** `chain.toolFrame.z` ⇒ 零位刀轴 ≠ +Z 的机床（卧式机）
// 解出的姿态**恒偏** `angle(toolFrame.z, +Z)` ⇒ ④ 的 FK 往返校核（真链）把错姿态
// 候选**全部剔除** ⇒ 表现为「**全不可解**」（假阴性；安全面无恙）。
//
// **修法**：把**目标刀轴**与**每根旋转轴的零位轴向**一起按 `R`（`R·t = +Z`）转到
// `R` 系 ⇒ 核看到的就是规范问题。因 `R_{R·d}(q) = R · R_d(q) · R⁻¹` 且
// `R⁻¹(+Z) = t`，两式**等价** ⇒ 解出的角度**仍是原链的角度**。

/// 把**零位刀轴**转到 `+Z` 的**最小旋转** `R`（`R · t = +Z`）。
///
/// **唯一性（P6 的前提）**：`t ≠ −(+Z)` 时最短弧旋转**唯一**（轴 =
/// `normalize(t × +Z)`、角 = `angle(t, +Z)`）⇒ 同一输入两次跑**逐位相同** ⇒
/// 同一目标不会给出多套候选。`t = +Z` ⇒ `R = I` ⇒ 调用方**不碰任何数值** ⇒
/// **立式机的结果逐位不变**。
/// `t = −(+Z)` ⇒ 最短弧的**轴不唯一**（任意 ⟂ Z 的轴皆可）⇒ 取**规范选取**：
/// 绕 **+X** 轴 180°（**确定性** ⇒ 不破坏 P6；与《09 篇》MIXED 退化条「反向 ⇒
/// 180° 翻转解」同族）。
///
/// @param[in]  toolAxis 零位刀轴（`chain.toolFrame.z`；**未必是单位向量**）。
/// @param[out] m        3×3 行主序旋转矩阵（`R`）。
/// @return true = `R` **非平凡**（调用方据此决定是否改写求解上下文）。
bool PreRotationToZ(const XnVec3& toolAxis, double m[9])
{
    /* **与 `FkChain` 同源的口径**：零位刀轴长度不可判时（退化 / 非有限）FK 取
     * `+Z` 兜底 ⇒ 预旋转也取 `+Z` ⇒ `R = I` ⇒ 与修前**逐位同行为**。 */
    const double len = std::sqrt(LenSq(toolAxis));
    const XnVec3 t = (len > kTiny) ? Scale(toolAxis, 1.0 / len) : XnVec3{ 0.0, 0.0, 1.0 };
    const XnVec3 z{ 0.0, 0.0, 1.0 };
    const XnVec3 cr = Cross(t, z);
    const double s = std::sqrt(LenSq(cr));
    if (s <= kTiny) {
        if (Dot(t, z) > 0.0) {
            MatIdentity(m);
            return false;                     // 同向 ⇒ `R = I`（真·空操作：不改任何数值）
        }
        MatRotAxis(m, XnVec3{ 1.0, 0.0, 0.0 }, kPi);   // 反向 ⇒ 绕 +X 轴 180°（规范选取）
        return true;
    }
    /* 最短弧：轴 = `normalize(t × +Z)`、角 = `angle(t, +Z)`（用 `atan2` 而非
     * `acos`：夹角趋近 0 时 `acos` 丢精度）。 */
    MatRotAxis(m, Scale(cr, 1.0 / s), std::atan2(s, Dot(t, z)));
    return true;
}

// ── 运动链辅助 ──────────────────────────────────────────────────────────────

/// 收集链中旋转关节的**链内关节号**（物理串联序）；返回个数（0..3）。
int32_t RotJointIdx(const XnKinChain& chain, int32_t idx[3])
{
    int32_t n = 0;
    for (int32_t j = 0; j < chain.nJoints && n < 3; ++j) {
        const int32_t tRaw = sEnumRaw(chain.joints[j].type);   // **按位取值**（不读枚举值）
        if (tRaw == XN_JOINT_ROTARY || tRaw == XN_JOINT_MILLAR) {
            idx[n] = j;
            ++n;
        }
    }
    return n;
}

/// 正运动学（《09 篇》§2.1）：`T_chain = T_0 · … · T_{n-1} · toolFrame`。
///
/// 关节变换 `T_j = Trans(origin_j) · M_j(q_j)`；`M_j` 对平移轴是
/// `Trans(q_j · dir_j)`，对旋转/摆动轴是绕 `dir_j` 转 `q_j` 度。
/// 角度**内部一律用弧度**，进出口各换算一次（§1.2）。
void FkChain(const XnKinChain& chain, const double* joints,
                    XnVec3* tip, XnAxis* axis)
{
    double r[9];
    MatIdentity(r);
    XnVec3 p{ 0.0, 0.0, 0.0 };

    for (int32_t j = 0; j < chain.nJoints; ++j) {
        const XnJoint& jt = chain.joints[j];
        const double q = joints[j];
        p = Add(p, MatApply(r, jt.origin));       // 关节偏置
        if (sEnumRaw(jt.type) == XN_JOINT_LINEAR) {   // **按位取值**（不读枚举值）
            p = Add(p, MatApply(r, Scale(jt.dir, q)));
        } else {
            double rr[9];
            MatRotAxis(rr, jt.dir, DegToRad(q));
            double tmp[9];
            MatMul(r, rr, tmp);
            for (int i = 0; i < 9; ++i) {
                r[i] = tmp[i];
            }
        }
    }

    p = Add(p, MatApply(r, chain.toolFrame.origin));
    XnAxis a = MatApply(r, chain.toolFrame.z);
    const double len = std::sqrt(LenSq(a));
    if (len > kTiny) {
        a.x /= len;
        a.y /= len;
        a.z /= len;
    } else {
        a = XnVec3{ 0.0, 0.0, 1.0 };               // 刀尖系未定义轴向 ⇒ 取 +Z
    }
    if (tip != nullptr) {
        *tip = p;
    }
    if (axis != nullptr) {
        *axis = a;
    }
}

/// 关节角 → 刀轴夹角（度）：两单位向量之间的夹角。
double AxisAngleDeg(const XnAxis& a, const XnAxis& b)
{
    double c = Dot(a, b);
    if (c > 1.0) {
        c = 1.0;
    } else if (c < -1.0) {
        c = -1.0;
    }
    return RadToDeg(std::acos(c));
}

/// 关节角 → 刀轴夹角（度）：对**共线**取"锐角"语义（`|dot|`），即奇异距离。
double AxisAngleDegAbs(const XnAxis& a, const XnAxis& b)
{
    double c = Dot(a, b);
    if (c < 0.0) {
        c = -c;
    }
    if (c > 1.0) {
        c = 1.0;
    }
    return RadToDeg(std::acos(c));
}

// ── 两旋转轴闭式解（叉积—圆交法）────────────────────────────────────────────
//
// 推导（与《09 篇》§3 的"旋转先行"一致）：设链中两根旋转轴依次为 d0（基座侧）
// 与 d1（次侧），则 FK 给出
//     V = R_{d0}(q0) · R_{d1}(q1) · V0
// 记 w = R_{d1}(q1) · V0（次轴转完后的刀轴），则 V = R_{d0}(q0) · w。
// 于是 w 同时落在两个球面圆上：
//     w · d1 = V0 · d1   （次轴决定）
//     w · d0 = V  · d0   （基座轴决定）
// 两个线性条件在 R³ 中确定一条直线，与单位球面求交 ⇒ 至多两个解。
//
// 与《09 篇》§4 的规范闭式的关系：取 d0 = Y、d1 = X、V0 = +Z 时本解退化为
// `B = −asin(Vy)`、`C = atan2(Vx, Vz)`（T-T 形态）——§4 的公式是本解在规范
// 轴向下的一次特例；轴向任意时本解给出其推广形式（且仍与 §2.1 的 FK 一致）。
//
// 返回：分支数（0..2）。0 = 该刀位不可达（球面求交无实根）。
int32_t SolveTwoAxes(const XnVec3& d0, const XnVec3& d1,
                      const XnVec3& v0, const XnVec3& v,
                      double q0[2], double q1[2])
{
    const double beta = Dot(d0, d1);
    const double alphaSq = 1.0 - beta * beta;
    if (alphaSq <= kAxisTol) {
        return 0;                                   // 两轴平行：旋转冗余（建机期应拦截）
    }
    const double alpha = std::sqrt(alphaSq);
    const XnVec3 nrm = Cross(d0, d1);
    const double nlen = std::sqrt(LenSq(nrm));
    if (nlen <= kTiny) {
        return 0;
    }
    const XnVec3 nAxis = Scale(nrm, 1.0 / nlen);
    const XnVec3 e1 = Scale(Sub(d0, Scale(d1, beta)), 1.0 / alpha);
    const double c1 = Dot(v0, d1);
    const double c2 = Dot(v, d0);
    const XnVec3 wp = Add(Scale(e1, (c2 - beta * c1) / alpha), Scale(d1, c1));
    const double rest = 1.0 - LenSq(wp);
    if (rest < -kTiny) {
        return 0;                                   // 球面无交点：该姿态不可达
    }
    const double lam = std::sqrt(rest > 0.0 ? rest : 0.0);
    int32_t n = 0;
    for (int32_t k = 0; k < 2; ++k) {
        const double s = (k == 0) ? lam : -lam;
        const XnVec3 w = Add(wp, Scale(nAxis, s));
        q0[n] = SignedAngleDeg(d0, w, v);
        q1[n] = SignedAngleDeg(d1, v0, w);
        ++n;
        if (lam <= kTiny) {
            break;                                  // 两分支重合（球面相切）
        }
    }
    return n;
}

/// 分支排序规则（《09 篇》Inverse.h 共同契约②：主支在下标 0）。
enum BranchOrder {
    kBranchAsin = 0,  ///< asin 型：主支角度落在 [−90°, 90°]
    kBranchAcos = 1   ///< acos 型：主支角度落在 [0°, 180°]
};

/// 按主支优先重排两组分支；判据严格（不含 epsilon 判等），并列时保持原序。
void OrderBranches(double q0[2], double q1[2], int32_t n, BranchOrder rule)
{
    if (n < 2) {
        return;
    }
    const bool firstIsMain = (rule == kBranchAsin)
                           ? (std::fabs(q1[0]) <= 90.0 + kBranchEps)
                           : (q1[0] >= -kBranchEps);
    const bool secondIsMain = (rule == kBranchAsin)
                            ? (std::fabs(q1[1]) <= 90.0 + kBranchEps)
                            : (q1[1] >= -kBranchEps);
    if (!firstIsMain && secondIsMain) {
        const double t0 = q0[0];
        const double t1 = q1[0];
        q0[0] = q0[1];
        q1[0] = q1[1];
        q0[1] = t0;
        q1[1] = t1;
    }
}

/// MIXED 两轴子链**可达弧**的参数（`psi` 与两个半角）。
///
/// 可行集是圆周上的**两段弧**：`c1(q2) = A·cos q2 + B·sin q2 ∈ [lo, hi]` ⇔
/// `q2 − psi ∈ ±[phiHi, phiLo]` ⇒ 弧 ＝ `[psi+phiHi, psi+phiLo]` 与
/// `[psi−phiLo, psi−phiHi]`（`psi = atan2(B, A)`、`phiHi = acos(uHi)`、
/// `phiLo = acos(uLo)`、`uHi/uLo` ＝ 区间端点归一化值）。
struct MixedArc {
    double psi;      ///< 弧中心相位（弧度）
    double phiHi;    ///< **内侧**半角（弧度）：可行弧的近端
    double phiLo;    ///< **外侧**半角（弧度）：可行弧的远端
};

/// 求 MIXED 两轴子链的**可达弧**参数（与 `MixedQ2Candidates` **同式同序**）。
///
/// @param[out] arc 弧参数（`psi` / `phiHi` / `phiLo`）。
/// @return true = 存在非空可行弧（`*arc` 已填）；false = 无可行 `q2`
///         （三种早退，与 `MixedQ2Candidates` 的三个早退**逐条对应**）：
///         ① 两轴平行（`1 − β² <= kAxisTol`）；② `c1` 与 `q2` 无关（`amp <= kTiny`）；
///         ③ 区间与 `[−amp, amp]` 无交。
bool MixedFeasibleArc(const XnJoint rot[3], const XnVec3& v0, const XnVec3& v, MixedArc* arc)
{
    const double beta = Dot(rot[0].dir, rot[1].dir);
    const double oneMinusBetaSq = 1.0 - beta * beta;
    if (oneMinusBetaSq <= kAxisTol) {
        return false;                                // 两轴平行 ⇒ 子链无解（`SolveTwoAxes` 同判）
    }
    const double c0 = Dot(v, rot[0].dir);
    const double s = std::sqrt(oneMinusBetaSq * (1.0 - c0 * c0));
    const double lo = beta * c0 - s;
    const double hi = beta * c0 + s;

    const double a = Dot(v0, rot[1].dir);
    const double b = Dot(Cross(rot[2].dir, v0), rot[1].dir);
    const double amp = std::sqrt(a * a + b * b);
    if (amp <= kTiny) {
        return false;                                // c1 与 q2 无关 ⇒ 换 q2 无用
    }
    double uLo = -1.0;                              // 下界：c1 >= lo
    double uHi = 1.0;                               // 上界：c1 <= hi
    if (lo > amp || hi < -amp) {
        return false;                                // 区间与 [-amp, amp] 无交 ⇒ 无可行 q2
    }
    if (lo > -amp) {
        uLo = lo / amp;
    }
    if (hi < amp) {
        uHi = hi / amp;
    }
    arc->psi = std::atan2(b, a);
    arc->phiHi = std::acos(uHi);
    arc->phiLo = std::acos(uLo);
    return true;
}

/// MIXED 冗余参数 `q2` 的候选（**至多 5 个**）。
///
/// 两轴子链 `(d0, d1)` 从 `U` 指向 `V` 的判据（与 `SolveTwoAxes` 的球面求交**同式**）：
/// 令 `β = d0·d1`、`c0 = V·d0`、`c1 = U·d1`，则直线 ∩ 单位球面有交点 ⇔
///     `c1² − 2β·c0·c1 + c0² ≤ 1 − β²`  ⇔  `c1 ∈ [β·c0 − s, β·c0 + s]`
/// （`s = sqrt((1−β²)·(1−c0²))`；改前 `SolveTwoAxes` 的 `rest = 1 − |wp|²` 正是
/// 左端减右端）。而 `c1` 随 `q2` 变化：`c1(q2) = A·cos q2 + B·sin q2`
/// （`A = V0·d1`、`B = (d2×V0)·d1`）⇒ 可行集是圆周上的**两段弧**，端点为
/// `ψ ± acos(uHi)`、`ψ ± acos(uLo)`（`C = hypot(A,B)`、`ψ = atan2(B,A)`、
/// `uLo/uHi` 为区间端点归一化后的值）⇒ **离零位最近的可行 `q2` 必在端点上**
/// （否则 0 本身可行 ⇒ 已在候选里）⇒ 候选 = {0} ∪ 四个端点。
///
/// ⚠️ 本判据**只用于生成候选**：每个候选仍由 `SolveTwoAxes` **实解**验证 ⇒
/// 判据若与实现漂移，最坏是"漏掉一个候选"，**不会**给出错解。
///
/// @note 顺序：先 0，再按 `|q2|` 升序、同值取小者 ⇒ **确定性**（并行与串行
///       逐位一致，P6）。
inline int32_t MixedQ2Candidates(const XnJoint rot[3], const XnVec3& v0, const XnVec3& v,
                                 double cand[5])
{
    cand[0] = 0.0;                                  // 首选：附加轴留零位
    int32_t nCand = 1;

    MixedArc arc;
    if (!MixedFeasibleArc(rot, v0, v, &arc)) {
        return nCand;                               // 无可行弧（三种早退，见 `MixedFeasibleArc`）
    }
    const double psi = arc.psi;
    const double phiHi = arc.phiHi;
    const double phiLo = arc.phiLo;
    const double ends[4] = { psi + phiHi, psi + phiLo, psi - phiHi, psi - phiLo };
    for (int32_t i = 0; i < 4; ++i) {
        double deg = RadToDeg(ends[i]);
        deg = std::fmod(deg, 360.0);                // 归一到 (-180, 180]：最近零位的代表元
        if (deg > 180.0) {
            deg -= 360.0;
        } else if (deg <= -180.0) {
            deg += 360.0;
        }
        bool dup = false;
        for (int32_t j = 0; j < nCand; ++j) {
            if (cand[j] == deg) {
                dup = true;
                break;
            }
        }
        if (dup) {
            continue;
        }
        int32_t pos = nCand;                        // 插入：|q| 升序、同值取小者
        for (int32_t j = 0; j < nCand; ++j) {
            const double aj = std::fabs(cand[j]);
            const double ad = std::fabs(deg);
            if ((ad < aj) || (ad == aj && deg < cand[j])) {
                pos = j;
                break;
            }
        }
        for (int32_t j = nCand; j > pos; --j) {
            cand[j] = cand[j - 1];
        }
        cand[pos] = deg;
        ++nCand;
    }
    return nCand;
}

/// MIXED：给定冗余参数 `q2`，求**两轴闭式**的解（主支 + 补支）。
///
/// @param[in]  q2  冗余参数（度）。
/// @param[out] out 两支的 `(q0, q1)`（度）：`out[0]` ＝ **主支**（`|q1| <= 90°`，
///             `OrderBranches(kBranchAsin)` 的下标 0）、`out[1]` ＝ 补支（存在时）。
/// @return 支数（0..2）：0 = 该 `q2` 下两轴子链不可达。
/// @note 与 `SolveMixed` 的候选试解**同式同序**（同一段算式）⇒ 逐位一致。
int32_t SolveMixedAtQ2(const XnJoint rot[3], double q2, const XnVec3& v0, const XnVec3& v,
                        double out[2][2])
{
    const XnVec3 u = RotateAxis(v0, rot[2].dir, DegToRad(q2));   // U = R_{d2}(q2)·V0
    double q0[2];
    double q1[2];
    const int32_t n = SolveTwoAxes(rot[0].dir, rot[1].dir, u, v, q0, q1);
    if (n <= 0) {
        return 0;
    }
    OrderBranches(q0, q1, n, kBranchAsin);  // 主支在下标 0（与 `sSolveTwoAxes` 同规则）
    out[0][0] = q0[0];
    out[0][1] = q1[0];
    if (n > 1) {
        out[1][0] = q0[1];
        out[1][1] = q1[1];
    }
    return (n > 1) ? 2 : 1;
}

/// 每条可行弧的**等分数**（⇒ 每弧 `kMixedArcSeg` 个内部采样点）。
constexpr int32_t kMixedArcSeg = 16;

/// 弧内采样点的**次序判据**：相对深度降序 ⇒ `|q2|` 升序 ⇒ `q2` 升序。
inline bool MixedSampleLess(double qa, double da, double qb, double db)
{
    if (da > db) {
        return true;
    }
    if (da < db) {
        return false;
    }
    const double aa = std::fabs(qa);
    const double ab = std::fabs(qb);
    if (aa < ab) {
        return true;
    }
    if (aa > ab) {
        return false;
    }
    return qa < qb;
}

/// MIXED 冗余参数 `q2` 的**可行弧内部采样点**（确定性；至多 `maxOut` 个）。
///
/// **为什么需要它（W229 裁定）**：`MixedQ2Candidates` 只给 `{0}` ∪ 4 个**弧端点**；
/// 端点处两轴子链恰在**可达边界**（`λ → 0` ⇒ 肘部伸直 ⇒ `|q1| → 180°`）⇒
/// **健康解所在的弧内部从未被采样** ⇒ 几何可达的姿态被判「超限」（卧式 MIXED3 实测
/// 56 个目标里 24 个如此；W229 实测：这 24 个在**连续** `q2` 上都有**库内 FK 复核**
/// 通过的解 ⇒ 缺口在**候选生成器**，不在机床能力）。
///
/// **采样规则（确定性，可写进规范）**：
///   ① 每条可行弧等分为 `kMixedArcSeg` 段，取**段中点**（⇒ 每弧 `kMixedArcSeg` 个
///      内部点；**不含**端点 —— 端点已由主候选覆盖，且端点处 `λ → 0` ⇒ 解退化）；
///   ② 次序 ＝ **离弧端点的相对深度由深至浅**（`min(f, 1−f)` 降序 ⇒ 先试**最内部**
///      的点：`λ` 最大 ⇒ 解最不near退化），并列按 **`|q2|` 升序、同值取小者**
///      （与既有候选序**同规则**）；
///   ③ 采样点归一到 `(−180°, 180°]`（与既有端点归一**同规则**）。
///
/// @param[out] out 采样到的 `q2`（度；按次序）。
/// @return 采样点数（0..`maxOut`）：0 = 无可行弧或弧退化（无内部）。
/// @note **不读** `minT/maxT`（与旋转核的共同契约 ⑥ 一致）：本函数只给**候选**，
///       行程与否由上层第 ③ 步（`XnMachine_CheckJoint`）裁定。
int32_t MixedQ2InteriorSamples(const XnJoint rot[3], const XnVec3& v0, const XnVec3& v,
                               double out[], int32_t maxOut)
{
    MixedArc arc;
    if (!MixedFeasibleArc(rot, v0, v, &arc)) {
        return 0;                                   // 无可行弧
    }
    const double len = arc.phiLo - arc.phiHi;       // 弧长（弧度；≥ 0）
    if (!(len > 0.0)) {
        return 0;                                   // 弧退化（无内部）
    }
    double q2[2 * kMixedArcSeg];
    double depth[2 * kMixedArcSeg];
    int32_t n = 0;
    for (int32_t a = 0; a < 2; ++a) {
        const double start = (a == 0) ? (arc.psi + arc.phiHi) : (arc.psi - arc.phiLo);
        for (int32_t j = 0; j < kMixedArcSeg; ++j) {
            const double f = (2.0 * static_cast<double>(j) + 1.0)
                           / (2.0 * static_cast<double>(kMixedArcSeg));
            double deg = RadToDeg(start + len * f);
            deg = std::fmod(deg, 360.0);            // 归一到 (-180, 180]（与端点同规则）
            if (deg > 180.0) {
                deg -= 360.0;
            } else if (deg <= -180.0) {
                deg += 360.0;
            }
            q2[n] = deg;
            depth[n] = std::min(f, 1.0 - f);         // 相对深度（离较近端点的比例）
            ++n;
        }
    }
    for (int32_t i = 1; i < n; ++i) {               // 插入排序（定长、无分配、确定性）
        const double kq = q2[i];
        const double kd = depth[i];
        int32_t j = i - 1;
        while (j >= 0 && MixedSampleLess(kq, kd, q2[j], depth[j])) {
            q2[j + 1] = q2[j];
            depth[j + 1] = depth[j];
            --j;
        }
        q2[j + 1] = kq;
        depth[j + 1] = kd;
    }
    const int32_t nOut = (n < maxOut) ? n : maxOut;
    for (int32_t i = 0; i < nOut; ++i) {
        out[i] = q2[i];
    }
    return nOut;
}

/// MIXED（头 + 台 + 附加轴）旋转解：三轴定位的**闭式分解**（链连乘次序）。
///
/// **链连乘**（《09 篇》§2.1，与 `FkChain` 同序）：
/// `V = R_{d0}(q0) · R_{d1}(q1) · R_{d2}(q2) · V0`
/// ⇒ **第三根轴最内层** ⇒ 把它取作**冗余参数**（三轴 ⇒ 两维约束 ⇒ 一维冗余）：
/// `U = R_{d2}(q2)·V0` ⇒ `V = R_{d0}(q0) · R_{d1}(q1) · U`
/// ⇒ 余下两轴交给**已验证的两轴闭式** `SolveTwoAxes`（球面求交 ⇒ 至多两支）
/// 精确求解 ⇒ `q2` 优先取 **0**（附加轴留零位 ⇒ 解离零位最近）；两轴子链不可达时
/// 取**可行区间**的边界（离零位最近者）——见 `MixedQ2Candidates`。
///
/// @note **单位**：本核内部**一律用度**（`q[]` 与行程、容差同域）；只在旋转轴
///       向量时换算一次（`DegToRad`）。⚠️ 改前 `theta` 是**弧度**却被写进**度制**
///       的 `q[]` 与行程限 ⇒ 关节角小了 57.2958 倍 ⇒ 可解倾角被压到
///       `tolDeg / 0.982547`（默认 0.01° ⇒ ≤ 0.0102°）：W180 实测 61 个网格点
///       只解出 4 个（且**连零倾斜都解不出**）。
/// @note **不裁剪超限解**：超限交上层判（`XnMachine_CheckJoint` ⇒ **剔候选**）
///       ⇒ 本核**不读** `minT/maxT`（与公共头「旋转核只读 `target` 与
///       `rot[i].dir`」一致）。
/// @note **退化**（`V0 ∥ V`）：同向 ⇒ **零位候选**（三轴全 0 ⇒ 零位刀轴即目标）；
///       反向 ⇒ 零位候选**不成立**（零位给的是 `+V0`）⇒ 交给通用路径（行程与轴向
///       允许时给出 180° 翻转解，否则响地失败）。
///
/// 返回：分支数（0 或 1）。0 = 不可达。
int32_t SolveMixed(const XnJoint rot[3], double q[3], const XnVec3& v0, const XnVec3& v)
{
    const XnVec3 cr = Cross(v0, v);
    if (std::sqrt(LenSq(cr)) < kTiny && Dot(v0, v) > 0.0) {
        q[0] = 0.0;                                 // 退化（同向）：零位候选
        q[1] = 0.0;
        q[2] = 0.0;
        return 1;
    }

    double cand[5];
    const int32_t nCand = MixedQ2Candidates(rot, v0, v, cand);
    for (int32_t i = 0; i < nCand; ++i) {
        const double q2 = cand[i];
        double q0q1[2][2];
        const int32_t n = SolveMixedAtQ2(rot, q2, v0, v, q0q1);
        if (n > 0) {
            q[0] = q0q1[0][0];                      // 两轴闭式给的是**绝对角（度）**
            q[1] = q0q1[0][1];                      // 主支（`|q1| <= 90°`）
            q[2] = q2;
            return 1;
        }
    }
    return 0;                                       // 两轴子链在全部候选 q2 下都不可达：该姿态不可达
}

// ── 奇异（锁死轴）判据 ──────────────────────────────────────────────────────

/// 锁死轴位掩码：刀轴与关节**零位轴**共线 ⇒ 该轴角不唯一。
///
/// 判据依据《09 篇》§5.1 与 `Singular.h`：`|dot(V, dir_j)| > 1 − sinTol`。
/// 掩码位号是**链内关节号**（与 `XnIkOpts.lockAxis` 同一编号空间）。
XnIkLockedMask DetectLocked(const XnKinChain& chain, const int32_t idx[3], int32_t nRot,
                             const XnAxis& axis, int32_t* firstLocked)
{
    XnIkLockedMask mask = 0;
    int32_t first = -1;
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain.nJoints) {
            continue;
        }
        double c = Dot(axis, chain.joints[j].dir);
        if (c < 0.0) {
            c = -c;
        }
        if (c > 1.0) {
            c = 1.0;
        }
        if (c > 1.0 - XN_IK_SINGULAR_SIN_TOL) {
            mask = mask | XN_IK_LOCK_BIT(j);
            if (first < 0) {
                first = j;
            }
        }
    }
    if (firstLocked != nullptr) {
        *firstLocked = first;
    }
    return mask;
}

/// 奇异距离（度）：`min_j acos(|dot(V, dir_j)|)`；无旋转关节时为"不适用"。
double SingularDistanceDeg(const XnKinChain& chain, const XnAxis& axis, bool* applicable)
{
    int32_t idx[3] = { -1, -1, -1 };
    const int32_t nRot = RotJointIdx(chain, idx);
    if (nRot == 0) {
        if (applicable != nullptr) {
            *applicable = false;
        }
        return XN_IK_SINGULAR_DIST_NA;
    }
    if (applicable != nullptr) {
        *applicable = true;
    }
    double best = 90.0;
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain.nJoints) {
            continue;
        }
        const double d = AxisAngleDegAbs(axis, chain.joints[j].dir);
        if (d < best) {
            best = d;
        }
    }
    return best;
}

// ── 工件系 → 机床系 复合变换（ADR-5）────────────────────────────────────────
//
// 次序不可交换（`PostXf.h` 与《09 篇》§1.1）：
//     p_machine = T_part · T_wcs · p_work
//     V_machine = R_part · R_wcs · V_work
// `T_wcs` = 绕工件系 z 轴转 `rotary` 度 → 平移 `shift` → 按 `wcs.frame`
// 的原点与轴向定位；`T_part` = 按 `chain.partFrame` 的原点与轴向定位。
//
// 变换载体用**公共头**的 `XnIkXf`（`part` + `wcs`），故本层内部与
// `PostXf.h` 的对外变换是**同一套算式**（无第二份实现 ⇒ 无失同步风险）。

/// 由运动链与工件坐标系合成复合变换（`part` 恒取自 `chain.partFrame`）。
void ComposeXf(const XnKinChain& chain, const XnWcs& wcs, XnIkXf* out)
{
    out->station = -1;
    out->pad0 = 0;
    out->pad1 = 0;
    out->part = chain.partFrame;
    out->wcs = wcs;
}

/// 工件系点 → 机床系点（刚体变换：距离与角度保持不变）。
void ApplyPoint(const XnIkXf& xf, const XnVec3& pWork, XnVec3* pMachine)
{
    double rz[9];
    MatRotAxis(rz, xf.wcs.frame.z, DegToRad(xf.wcs.rotary));
    const XnVec3 p1 = MatApply(rz, pWork);
    const XnVec3 p2{ p1.x + xf.wcs.shift[0], p1.y + xf.wcs.shift[1], p1.z + xf.wcs.shift[2] };
    double rf[9];
    MatFromFrame(rf, xf.wcs.frame);
    const XnVec3 p3 = Add(xf.wcs.frame.origin, MatApply(rf, p2));
    double rp[9];
    MatFromFrame(rp, xf.part);
    *pMachine = Add(xf.part.origin, MatApply(rp, p3));
}

/// 工件系方向 → 机床系方向（**只受旋转影响**，平移项对方向无贡献）。
void ApplyAxis(const XnIkXf& xf, const XnAxis& aWork, XnAxis* aMachine)
{
    double rz[9];
    MatRotAxis(rz, xf.wcs.frame.z, DegToRad(xf.wcs.rotary));
    double rf[9];
    MatFromFrame(rf, xf.wcs.frame);
    double rp[9];
    MatFromFrame(rp, xf.part);
    const XnVec3 v1 = MatApply(rz, aWork);
    const XnVec3 v2 = MatApply(rf, v1);
    const XnVec3 v3 = MatApply(rp, v2);
    const double len = std::sqrt(LenSq(v3));
    if (len > kTiny) {
        aMachine->x = v3.x / len;
        aMachine->y = v3.y / len;
        aMachine->z = v3.z / len;
    } else {
        *aMachine = v3;                          // 零向量：如实保留，交由调用方判
    }
}

// ── 逐刀位解算记录（层内类型）───────────────────────────────────────────────
struct MoveRec {
    XnIkStatus     status;      ///< 求解分类
    XnIkLockedMask lockedMask;  ///< 锁死轴位掩码（位号 = 链内关节号）
    int32_t        nJoints;     ///< 关节数（== 链内关节数）
    XnVec3         tip;         ///< 刀尖（机床系；mm）
    XnAxis         axis;        ///< 刀轴（机床系；单位向量）
    double         joints[6];   ///< 关节角（物理串联序）
    double         axisErr;     ///< 刀轴夹角误差（度）
    double         posErr;      ///< 刀尖位置误差（mm）
    double         singDist;    ///< 奇异距离（度）
    double         turnCost;    ///< 分支距离度量（度²）
    int32_t        nCandidates; ///< 枚举出的候选分支数
    int32_t        branchSel;   ///< 选中的候选下标（-1 = 无有效分支）
};

/// 关节 `j` 在**当前位形**下的有效轴向（机床系）。
///
/// 链连乘下，关节 j 的零位轴 `dir_j` 会被其之前的关节旋转带动：
/// 有效轴 = (R_0 · R_1 · … · R_{j-1}) · dir_j。判"该轴角是否唯一"必须用
/// 有效轴——用零位轴判会把次侧旋转轴**误报**为锁死。
void EffectiveAxis(const XnKinChain& chain, const double* joints, int32_t j, XnAxis* out)
{
    double r[9];
    MatIdentity(r);
    for (int32_t k = 0; k < j && k < chain.nJoints; ++k) {
        const XnJoint& jt = chain.joints[k];
        if (sEnumRaw(jt.type) == XN_JOINT_LINEAR) {   // **按位取值**（不读枚举值）
            continue;
        }
        double rr[9];
        MatRotAxis(rr, jt.dir, DegToRad(joints[k]));
        double tmp[9];
        MatMul(r, rr, tmp);
        for (int i = 0; i < 9; ++i) {
            r[i] = tmp[i];
        }
    }
    XnAxis a = MatApply(r, chain.joints[j].dir);
    const double len = std::sqrt(LenSq(a));
    if (len > kTiny) {
        a.x /= len;
        a.y /= len;
        a.z /= len;
    }
    *out = a;
}

/// 两轴向是否**共线**（`|dot| > 1 − XN_IK_SINGULAR_SIN_TOL`）。
///
/// 判据与《09 篇》§5.1 同源。**本函数是「共线」判据的唯一定义点**：
/// `LockedByPose`（位形感知的锁死判据）与 `StructuralNoopMask`（结构性 no-op
/// 判据）**都必须**用它 ⇒ 二者**同进同退**（若结构性 no-op 判据比锁死判据更宽，
/// 就会出现「被判为结构性 no-op、却根本没被锁死」的轴 ⇒ 计数口径自相矛盾）。
inline bool AxisParallel(const XnAxis& a, const XnAxis& b)
{
    double c = Dot(a, b);
    if (c < 0.0) {
        c = -c;
    }
    if (c > 1.0) {
        c = 1.0;
    }
    return c > 1.0 - XN_IK_SINGULAR_SIN_TOL;
}

/// 锁死轴位掩码（**位形感知**）：有效轴与目标刀轴共线 ⇒ 该轴角不唯一。
///
/// 判据与《09 篇》§5.1 同源（`|dot| > 1 − sinTol`），但用**当前位形的有效轴**
/// 而非零位轴。`XnSingular_Detect` 因接口无关节角只能用零位轴（更保守），
/// 两者差异已登记为契约缺口。
XnIkLockedMask LockedByPose(const XnKinChain& chain, const double* joints,
                            const int32_t idx[3], int32_t nRot, const XnAxis& target)
{
    XnIkLockedMask mask = 0;
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain.nJoints) {
            continue;
        }
        XnAxis eff;
        EffectiveAxis(chain, joints, j, &eff);
        if (AxisParallel(target, eff)) {
            mask = mask | XN_IK_LOCK_BIT(j);
        }
    }
    return mask;
}

/// 掩码的置位数。
inline int32_t PopCount(XnIkLockedMask mask)
{
    int32_t n = 0;
    for (int32_t i = 0; i < 32; ++i) {
        if ((mask & (XN_CAST(int32_t, 1) << i)) != 0) {
            ++n;
        }
    }
    return n;
}

/// **结构性 no-op 轴**（对刀轴恒等）：该轴绕自身旋转**恒不改变刀轴**。
///
/// 判据（**静态、只看链**，无迭代、无随机、无收敛依赖 ⇒ P6）：
///   `dir_j ∥ toolFrame.z`（零位轴向 ∥ 零位刀轴）**且** 其后每根旋转轴的
///   零位轴向也都 ∥ `toolFrame.z`。
/// ⇒ 链连乘把 `dir_j` 转到刀轴方向，而其后的旋转不改 `toolFrame.z`
/// ⇒ 该轴的**有效轴恒 ∥ 刀轴** ⇒ 它对刀轴是**恒等 no-op**（只改刀尖、
///   不改刀轴）⇒ 它的「锁死」是**结构性的**，不是位形奇异的产物。
///
/// 处置：它**不计入**「≥2 轴锁死 ⇒ 禁止运动」的**致命计数**（它不占用一个
///   「用来满足刀轴约束」的自由度），但**仍如实报进 `lockedMask`**（它对刀轴
///   确实不唯一 ⇒ 上游仍可沿用上一刀位的该轴值）。
///
/// @note 层内静态判据：**不读关节角**（不看位形）⇒ 掩码与求解次序**无关**。
/// @note 层内实现细节（公共头一字未动）⇒ 零 ABI。
XnIkLockedMask StructuralNoopMask(const XnKinChain& chain, const int32_t idx[3], int32_t nRot)
{
    XnIkLockedMask m = 0;
    const XnAxis tz = chain.toolFrame.z;
    for (int32_t i = 0; i < nRot; ++i) {
        const int32_t j = idx[i];
        if (j < 0 || j >= chain.nJoints) {
            continue;
        }
        const int32_t jtRaw = sEnumRaw(chain.joints[j].type);   // **按位取值**
        if (jtRaw != XN_JOINT_ROTARY && jtRaw != XN_JOINT_MILLAR) {
            continue;
        }
        if (!AxisParallel(chain.joints[j].dir, tz)) {
            continue;                           // 零位轴向不 ∥ 零位刀轴 ⇒ 非结构性
        }
        bool allParallel = true;
        for (int32_t k = i + 1; k < nRot; ++k) {
            const int32_t jk = idx[k];
            if (jk < 0 || jk >= chain.nJoints) {
                continue;
            }
            const int32_t jtkRaw = sEnumRaw(chain.joints[jk].type);
            if (jtkRaw != XN_JOINT_ROTARY && jtkRaw != XN_JOINT_MILLAR) {
                continue;
            }
            if (!AxisParallel(chain.joints[jk].dir, tz)) {
                allParallel = false;
                break;
            }
        }
        if (allParallel) {
            m = m | XN_IK_LOCK_BIT(j);
        }
    }
    return m;
}

/// 角度环绕到 (−180°, 180°]：**只用于比较**，不改写输出值（《09 篇》§6.1）。
inline double Wrap180(double d)
{
    double w = std::fmod(d + 180.0, 360.0);
    if (w < 0.0) {
        w += 360.0;
    }
    return w - 180.0;
}

/// 分支距离度量：只对**旋转关节**求和（平移是 mm、旋转是 度，同权相加是量纲
/// 错误）。`mode` 为 `XN_IK_MIN_TURN` 时取绝对值之和，否则取平方和。
double BranchMetric(const XnIkRotCtx& ctx, const double* rotAngle, int32_t lockAxis)
{
    double m = 0.0;
    for (int32_t i = 0; i < ctx.nRot && i < 3; ++i) {
        if (ctx.idx[i] == lockAxis) {
            continue;                              // 被锁轴不计距离
        }
        const double d = Wrap180(rotAngle[i] - ctx.prev[i]);
        m += (sEnumRaw(ctx.mode) == XN_IK_MIN_TURN) ? std::fabs(d) : d * d;
    }
    return m;
}

/// 收集链中平移关节的**链内关节号**（物理串联序）；返回个数（0..3）。
inline int32_t LinJointIdx(const XnKinChain& chain, int32_t idx[3])
{
    int32_t n = 0;
    for (int32_t j = 0; j < chain.nJoints && n < 3; ++j) {
        if (sEnumRaw(chain.joints[j].type) == XN_JOINT_LINEAR) {   // **按位取值**（不读枚举值）
            idx[n] = j;
            ++n;
        }
    }
    return n;
}

/// 刀尖位置误差阈值（mm）。平移解是**精确线性解**，误差只可能来自数值
/// 消元（相对误差 ~1e-12）；超过 1e-6 mm 即意味着解不自洽 ⇒ 候选作废。
constexpr double kPosTolMm = 1e-6;

// ── 单刀位候选 ──────────────────────────────────────────────────────────────

/// 一个候选分支的解。
struct Cand {
    double         rot[3];        ///< 旋转角（度；与 `rot` 同序）
    double         joints[6];     ///< 关节角（物理串联序）
    XnIkLockedMask mask;           ///< 锁死轴位掩码（位号 = 链内关节号）
    double         metric;        ///< 到上一刀位的距离度量（度²）
    bool           valid;         ///< 是否通过限位与 FK 往返校核
    bool           limitHit;      ///< 是否因超限被剔除
};

/// 求解上下文（把链、选项与关节索引打包，避免长参数表）。
struct SolveCtx {
    XnHandle          mach;      ///< 机床句柄（限位校核用）
    const XnKinChain* chain;     ///< 运动链（只读借用）
    const XnIkOpts*   opts;      ///< IK 选项（可空）
    XnIkRotCtx        rot;       ///< 旋转求解上下文
    int32_t           nRot;      ///< 旋转关节数
    int32_t           nLin;      ///< 平移关节数
    int32_t           ridx[3];   ///< 旋转关节的链内关节号（物理序）
    int32_t           lidx[3];   ///< 平移关节的链内关节号（物理序）
    bool              hasPrev;   ///< `prev` 是否有效
    int32_t           lockAxis;  ///< 被锁轴的链内关节号（-1 = 无）
};

/// 构造求解上下文（`rot` 与 `idx` 均为**物理串联序**，不得假设"线性在前"）。
void MakeSolveCtx(XnHandle mach, const XnKinChain& chain, const XnAxis& targetAxis,
                  const XnIkOpts* opts, SolveCtx* sc)
{
    const double tol = (opts != nullptr && opts->tolDeg > 0.0) ? opts->tolDeg : 0.01;
    sc->mach = mach;
    sc->chain = &chain;
    sc->opts = opts;
    sc->hasPrev = (opts != nullptr && opts->nPrev == chain.nJoints);
    sc->lockAxis = (opts != nullptr) ? opts->lockAxis : -1;
    sc->nRot = RotJointIdx(chain, sc->ridx);
    sc->nLin = LinJointIdx(chain, sc->lidx);
    sc->rot.structSize = static_cast<int32_t>(sizeof(XnIkRotCtx));
    sc->rot.nRot = sc->nRot;
    /* **按位写入**（D-109 ③）：`opts->mode` 是**调用方给的**枚举字段 ⇒ 直接
       读它就是读取一个可能越界的枚举对象（UB）⇒ 先按位取整数值，再**按位**写进
       目标字段（不经过枚举转换）⇒ 整条链路上**没有任何枚举值的读取**。
       判据与行为**一律不动**：合法取值逐位不变。 */
    const int32_t modeRaw = (opts != nullptr) ? sEnumRaw(opts->mode) : XN_IK_NEAREST;
    memcpy(&sc->rot.mode, &modeRaw, sizeof(modeRaw));
    sc->rot.lockAxis = sc->lockAxis;
    sc->rot.idx[0] = sc->ridx[0];
    sc->rot.idx[1] = sc->ridx[1];
    sc->rot.idx[2] = sc->ridx[2];
    sc->rot.pad0 = 0;
    sc->rot.target = targetAxis;
    sc->rot.tolDeg = tol;
    for (int32_t i = 0; i < 3; ++i) {
        sc->rot.prev[i] = 0.0;
        sc->rot.rot[i] = XnJoint{};
        if (i < sc->rot.nRot) {
            sc->rot.rot[i] = chain.joints[sc->ridx[i]];
            sc->rot.prev[i] = sc->hasPrev ? opts->prev[sc->ridx[i]] : 0.0;
        }
    }
    /* ★ **D4 预旋转**（零 ABI）：闭式核的规范形式假定「零位刀轴 = +Z」⇒ 零位刀轴
     *   ≠ +Z 的机床（卧式机）解出的姿态**恒偏** `angle(toolFrame.z, +Z)` ⇒ ④ 的
     *   FK 往返校核（**真链**）把错姿态候选**全部剔除** ⇒ 表现为「**全不可解**」。
     *   这里把**目标刀轴**与**每根旋转轴的零位轴向**一起转到「零位刀轴 = +Z」的
     *   系 ⇒ 核看到规范问题 ⇒ 解出的角度**仍是原链的角度**（见 `PreRotationToZ`）。
     *   **只改 ctx**（求解上下文）⇒ 求解的 ②③④ 步（线性解 / 限位 / FK 复核）
     *   **仍在真链上** ⇒ 错的解仍会被剔掉（**安全面不变**），能力面恢复。
     *   **只施加在候选枚举之前** ⇒ 候选集合在规范系枚举、逆变换后仍是**同一组**
     *   物理解 ⇒ **分支序与输出长度不变**（输出向量的长度与物理串联序同直接解）。
     *   **3AXIS 不受影响**（`nRot == 0` ⇒ 无旋转轴可转 ⇒ 不预旋转；且 3AXIS 的
     *   刀轴一致性前置检查用的是**真链 FK**，`CollectCandidates` 里另有分支）。 */
    if (sc->nRot >= 2) {
        double m[9];
        if (PreRotationToZ(chain.toolFrame.z, m)) {
            sc->rot.target = MatApply(m, sc->rot.target);
            for (int32_t i = 0; i < sc->nRot && i < 3; ++i) {
                sc->rot.rot[i].dir = MatApply(m, sc->rot.rot[i].dir);
            }
        }
    }
}

/// 处理**一个**旋转候选：① 锁死轴 → ② 平移线性解 → ③ 限位校核 → ④ FK 往返校核。
///
/// @param[in]  sc       求解上下文（链、选项、关节索引）。
/// @param[in]  rotAngle 该候选的三个旋转角（度；与 `rot` 同序）。
/// @param[out] c        候选记录（**全部字段被写**：有效时 `joints`/`mask`/`metric`
///                     有值，无效时 `valid = false`）。
/// @param[out] sawLimit 置位"见过超限候选"（层内分类用）。
/// @return 1 = 该候选**有效**（过限位与 FK 往返校核）；0 = **作废**（平移解退化 /
///         越限 / FK 不过）；-1 = **≥2 轴锁死**（该构型禁止运动 ⇒ 调用方须中止
///         整轮枚举）。**致命计数不含结构性 no-op 轴**（见 `StructuralNoopMask`）。
/// @note 与 `CollectCandidates` 的原内联体**同式同序**（只是抽成函数 ⇒ 逐位一致）。
/// @note **次序（W239 / A18）**：① 锁死轴判据与「沿用上一刀位」**在 ② 之前**
///       （先定锁死轴值、再解平移）——改前是「先解平移、后换锁死轴值」⇒ 换值后
///       刀尖失配 ⇒ 候选被 ④ 作废 ⇒ 表现为「解不出」。
int32_t ProcessOneCand(const SolveCtx& sc, const XnAxis& targetAxis, const XnVec3& targetTip,
                        const double rotAngle[3], Cand* c, bool* sawLimit)
{
    const XnKinChain& chain = *sc.chain;
    for (int32_t i = 0; i < 3; ++i) {
        c->rot[i] = rotAngle[i];
    }
    for (int32_t j = 0; j < 6; ++j) {
        c->joints[j] = 0.0;
    }
    c->mask = 0;
    c->metric = 0.0;
    c->valid = false;
    c->limitHit = false;

    double joints[6] = { 0, 0, 0, 0, 0, 0 };
    for (int32_t i = 0; i < sc.nRot && i < 3; ++i) {
        joints[sc.ridx[i]] = rotAngle[i];
    }

    /* ── ① 锁死轴判据（位形感知）——**先定锁死轴值，再解平移** ──
     *
     * **为什么必须排在平移解之前**（W239 / D-238 体系 A18）：锁死轴要**沿用上一
     * 刀位的值**（09 篇 §5.3：单轴不唯一 ⇒ 该轴角由上游固定 ⇒ 角速度连续）⇒
     * 换值会**改变刚体位姿**⇒ 若平移解**先**按候选角解出、换值**后**才发生，
     * 则平移解与最终位形**不再自洽** ⇒ ④ 的 FK 往返校核（`posErr` > `kPosTolMm`）
     * 把候选**作废** ⇒ 表现为「**解不出**」。
     * ⇒ 机理（可复现，且与布局一致）：只有「被换值的锁死轴位于平移块**上游**」
     * 时才会失配（FRONT 布局：旋转全在平移之前）⇒ 下游/后置布局不失配。
     *
     * **掩码与次序无关（逐位相同）**：`LockedByPose` 的 `EffectiveAxis` 循环体
     * 跳过线性关节（`src/IK/Inverse.cpp` 的 `EffectiveAxis`）⇒ 掩码**只依赖旋转
     * 角** ⇒ 把它提到平移解之前算，掩码**逐位不变**。
     *
     * **致命计数剔除结构性 no-op 轴**（`StructuralNoopMask`）：该轴对刀轴**恒等**
     * ⇒ 它**不占用**一个「用来满足刀轴约束」的自由度 ⇒ **不计入**「≥2 轴锁死」；
     * 但**仍如实报进 `lockedMask`**（它对刀轴确实不唯一 ⇒ 上游仍可沿用其值）。
     */
    const XnIkLockedMask mask = LockedByPose(chain, joints, sc.ridx, sc.nRot, targetAxis);
    const XnIkLockedMask fatalMask = mask & ~StructuralNoopMask(chain, sc.ridx, sc.nRot);
    if (PopCount(fatalMask) >= 2) {
        return -1;                                 // ≥2 轴锁死：该构型禁止运动
    }
    c->mask = mask;
    if (mask != 0 && sc.hasPrev) {
        for (int32_t j = 0; j < chain.nJoints; ++j) {
            if ((mask & XN_IK_LOCK_BIT(j)) != 0) {
                joints[j] = sc.opts->prev[j];
            }
        }
    }

    // ② 平移线性解（Step 2）—— **用最终旋转角**（含锁死轴沿用上一刀位的值）
    //    ⇒ 「锁死轴保持」与「平移解」**联立** ⇒ 刀尖仍命中目标。
    XnIkLinCtx lc;
    lc.structSize = static_cast<int32_t>(sizeof(XnIkLinCtx));
    lc.nLin = sc.nLin;
    lc.nRot = sc.nRot;
    lc.pad0 = 0;
    lc.chain = &chain;
    for (int32_t i = 0; i < 3; ++i) {
        lc.rotAngle[i] = 0.0;
    }
    for (int32_t i = 0; i < sc.nRot && i < 3; ++i) {
        lc.rotAngle[i] = joints[sc.ridx[i]];       // **最终**旋转角（含沿用值）
    }
    lc.target = targetTip;
    for (int32_t i = 0; i < 3; ++i) {
        lc.value[i] = 0.0;
    }
    if (XnIk_LinSolve(&lc) != XN_OK) {
        return 0;                                   // 该候选的平移解退化
    }
    for (int32_t i = 0; i < sc.nLin && i < 3; ++i) {
        joints[sc.lidx[i]] = lc.value[i];
    }

    // ③ 关节空间限位校核（**不裁剪**）
    int32_t bad = -1;
    const XnStatus cst = XnMachine_CheckJoint(sc.mach, joints, chain.nJoints, &bad);
    if (cst != XN_OK) {
        if (cst == XN_MACH_LIMIT) {
            c->limitHit = true;
            *sawLimit = true;
        }
        return 0;                                   // 越界候选剔除
    }

    // ④ FK 往返校核（本层唯一的自检）
    XnVec3 tip;
    XnAxis axis;
    FkChain(chain, joints, &tip, &axis);
    const double axisErr = AxisAngleDeg(axis, targetAxis);
    const XnVec3 dp = Sub(tip, targetTip);
    const double posErr = std::sqrt(LenSq(dp));
    if (axisErr > sc.rot.tolDeg || posErr > kPosTolMm) {
        return 0;                                   // 未过校核：候选作废
    }

    for (int32_t j = 0; j < 6; ++j) {
        c->joints[j] = joints[j];
    }
    c->metric = BranchMetric(sc.rot, c->rot, sc.lockAxis);
    c->valid = true;
    return 1;
}

/// 试一个 MIXED 冗余取值 `q2`（两轴闭式的**两支**，**主支优先**）。
///
/// @param[out] out 候选记录（**仅在返回 1 时有效**）。
/// @return 1 = 命中（过完限位与 FK 校核）；0 = 该 `q2` 的两支都作废；-1 = ≥2 轴锁死。
int32_t TryMixedQ2(const SolveCtx& sc, const XnAxis& targetAxis, const XnVec3& targetTip,
                    double q2, const XnVec3& v0, Cand* out, bool* sawLimit)
{
    double q0q1[2][2];
    const int32_t nB = SolveMixedAtQ2(sc.rot.rot, q2, v0, sc.rot.target, q0q1);
    for (int32_t b = 0; b < nB; ++b) {
        const double rotAngle[3] = { q0q1[b][0], q0q1[b][1], q2 };
        const int32_t r = ProcessOneCand(sc, targetAxis, targetTip, rotAngle, out, sawLimit);
        if (r != 0) {
            return r;
        }
    }
    return 0;
}

/// MIXED 专属回退（W230）：主候选**未过校核** ⇒ 改用**其它冗余取值**。
///
/// **试的取值（确定性次序）**：
///   ① **可行弧内部**采样点（`MixedQ2InteriorSamples`）：弧**端点**处两轴子链恰在
///      **可达边界**（`λ → 0` ⇒ 肘部伸直 ⇒ `|q1| → 180°`）⇒ 健康解**不在端点上**
///      ⇒ 端点候选救不回来的目标靠弧内部救；
///   ② 主候选**没用上**的其余 `q2` 候选（弧端点）：弧**退化**（可行集退化成孤立点）
///      时弧内部为空 ⇒ 这是唯一的出路。
///
/// @param[in]  usedQ2 主候选用掉的 `q2`（`hasUsed` 为 false 时忽略）。
/// @param[out] out    命中的候选（**仅在返回 1 时有效**）。
/// @return 1 = 命中；0 = 全部候选作废；-1 = ≥2 轴锁死（调用方须中止枚举）。
int32_t MixedFallback(const SolveCtx& sc, const XnAxis& targetAxis, const XnVec3& targetTip,
                       double usedQ2, bool hasUsed, Cand* out, bool* sawLimit)
{
    const XnVec3 v0{ 0.0, 0.0, 1.0 };                // 规范系零位刀轴（与旋转核同值）
    double samples[2 * kMixedArcSeg];
    const int32_t nS = MixedQ2InteriorSamples(sc.rot.rot, v0, sc.rot.target, samples,
                                               2 * kMixedArcSeg);
    for (int32_t i = 0; i < nS; ++i) {
        const int32_t r = TryMixedQ2(sc, targetAxis, targetTip, samples[i], v0, out, sawLimit);
        if (r != 0) {
            return r;
        }
    }
    double cand[5];
    const int32_t nC = MixedQ2Candidates(sc.rot.rot, v0, sc.rot.target, cand);
    for (int32_t i = 0; i < nC; ++i) {
        if (hasUsed && cand[i] == usedQ2) {
            continue;                               // 主候选已试过
        }
        const int32_t r = TryMixedQ2(sc, targetAxis, targetTip, cand[i], v0, out, sawLimit);
        if (r != 0) {
            return r;
        }
    }
    return 0;
}

/// 枚举并校核全部候选分支（Step 1 旋转 + ① 锁死轴 + Step 2 平移 + 限位 +
/// FK 往返校核）。
///
/// 返回候选数（0..`XN_IK_MAX_BRANCHES`）。`*status` 回报旋转步的结果：
/// `XN_OK` 表示枚举完成（可能一个候选都没有）；`XN_MACH_AXIS_LOCK` 表示
/// ≥2 根轴同时锁死（该构型禁止运动，真失败；**结构性 no-op 轴不计入**）。
int32_t CollectCandidates(const SolveCtx& sc, const XnAxis& targetAxis,
                          const XnVec3& targetTip, Cand* cands, bool* sawLimit,
                          XnStatus* status)
{
    const XnKinChain& chain = *sc.chain;
    *sawLimit = false;
    *status = XN_OK;

    XnIkRotBranches br;
    br.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
    br.n = 0;
    br.lockedMask = 0;
    br.status = XN_IK_NO_SOLUTION;
    for (int32_t i = 0; i < XN_IK_MAX_BRANCHES; ++i) {
        for (int32_t k = 0; k < 3; ++k) {
            br.angle[i][k] = 0.0;
        }
    }

    XnStatus st = XN_BAD_PARAM;
    switch (sEnumRaw(chain.kin)) {                   // **按位取值**（不读枚举值）
        case XN_KIN_TABLE_TABLE: st = XnIk_RotTableTable(&sc.rot, &br); break;
        case XN_KIN_TABLE_HEAD:  st = XnIk_RotTableHead(&sc.rot, &br);  break;
        case XN_KIN_HEAD_TABLE:  st = XnIk_RotHeadTable(&sc.rot, &br);  break;
        case XN_KIN_HEAD_HEAD:   st = XnIk_RotHeadHead(&sc.rot, &br);   break;
        case XN_KIN_MIXED:       st = XnIk_RotMixed(&sc.rot, &br);       break;
        case XN_KIN_3AXIS:       st = XnIk_Rot3Axis(&sc.rot, &br);      break;
        case XN_KIN_MILLTURN:    st = XnIk_RotMillTurn(&sc.rot, &br);   break;
        default:                 st = XN_BAD_PARAM;                  break;
    }
    if (st != XN_OK) {
        *status = st;
        return 0;
    }

    // **三轴机没有旋转关节**：候选集为空，但位置仍可解（平移块恒等映射）。
    // 三轴机的刀轴是**机床属性**不是刀路属性，故此处做一致性前置检查：
    // 目标刀轴与链上刀轴的夹角 > 容差 ⇒ 无解（不能"求解"出不存在的姿态）。
    if (sc.nRot == 0) {
        double zero[6] = { 0, 0, 0, 0, 0, 0 };
        XnAxis chainAxis;
        FkChain(chain, zero, nullptr, &chainAxis);
        if (AxisAngleDeg(chainAxis, targetAxis) > sc.rot.tolDeg) {
            *status = XN_IK_NO_SOLUTION;
            return 0;
        }
        br.n = 1;                                     // 唯一候选：旋转角全 0
        for (int32_t k = 0; k < 3; ++k) {
            br.angle[0][k] = 0.0;
        }
    }

    int32_t nc = 0;
    for (int32_t b = 0; b < br.n && b < XN_IK_MAX_BRANCHES; ++b) {
        const int32_t r = ProcessOneCand(sc, targetAxis, targetTip, br.angle[b], &cands[nc],
                                         sawLimit);
        if (r < 0) {
            *status = XN_MACH_AXIS_LOCK;            // ≥2 轴锁死：该构型禁止运动
            return 0;
        }
        ++nc;
    }

    /* ── MIXED 专属回退（W230）：主候选**未过校核** ⇒ 改用**可行弧内部**采样点 ──
     *
     * **为什么**：MIXED 的冗余参数 `q2` 的主候选只有 `{0}` ∪ 4 个**可行弧端点**
     * ⇒ 端点处两轴子链恰在**可达边界**（`λ → 0` ⇒ 肘部伸直 ⇒ `|q1| → 180°`）⇒
     * **健康解所在的弧内部从未被采样** ⇒ 几何可达的姿态被判「超限」（卧式 MIXED3
     * 实测 56 个目标里 24 个报 `XN_MACH_LIMIT`，而它们在**连续** `q2` 上都有**库内
     * FK 复核**通过的解 ⇒ 缺口在**候选生成器**，不在机床能力）。
     *
     * **做法**：主候选**有效**时**不进入**本段 ⇒ 已解出的目标**逐位不变**；否则按
     * **固定次序**遍历**弧内部采样点**（`MixedQ2InteriorSamples`：确定性、无随机
     * 初值、不依赖收敛 ⇒ P6），每个采样点试**两轴闭式的两支**（**主支优先**，与
     * `OrderBranches(kBranchAsin)` 同规则），取**第一个**过完「锁死轴判据 → 平移
     * 线性解 → 限位校核 → FK 往返校核」的候选。
     *
     * **仍只产出 1 个候选**：命中即写回 `cands[0]` ⇒ `nCandidates` 仍为 1 ⇒ 公共头
     * `include/XN/IK/Inverse.h:334`「一目标一候选」**一字不改** ⇒ **零 ABI**。
     * **核内不读行程**：采样与试解都在**本层**（上层），旋转核**仍不读** `minT/maxT`
     * （共同契约 ⑥ 不动）；行程与否由第 ③ 步 `XnMachine_CheckJoint` 裁定。 */
    if (sEnumRaw(chain.kin) == XN_KIN_MIXED && sc.nRot == 3 && (nc == 0 || !cands[0].valid)) {
        const bool hasUsed = (br.n >= 1);
        const double usedQ2 = hasUsed ? br.angle[0][2] : 0.0;
        Cand trial;
        const int32_t r = MixedFallback(sc, targetAxis, targetTip, usedQ2, hasUsed, &trial,
                                        sawLimit);
        if (r < 0) {
            *status = XN_MACH_AXIS_LOCK;            // ≥2 轴锁死：该构型禁止运动
            return 0;
        }
        if (r > 0) {
            cands[0] = trial;                     // 命中：仍只产出 1 个候选
            if (nc == 0) {
                nc = 1;
            }
        }
    }
    return nc;
}

/// 选出最优候选：**严格最小**度量；并列取下标最小（禁用 epsilon 判等）。
int32_t SelectCandidate(const Cand* cands, int32_t n)
{
    int32_t best = -1;
    double bestMetric = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        if (!cands[i].valid) {
            continue;
        }
        if (best < 0 || cands[i].metric < bestMetric) {
            best = i;
            bestMetric = cands[i].metric;
        }
    }
    return best;
}

/// 清空层内解算记录（失败路径也写分类，但公共出参不写）。
void ResetRec(MoveRec* out, int32_t nJoints)
{
    out->status = XN_IK_NO_SOLUTION;
    out->lockedMask = 0;
    out->nJoints = nJoints;
    out->tip = XnVec3{ 0.0, 0.0, 0.0 };
    out->axis = XnAxis{ 0.0, 0.0, 1.0 };
    out->axisErr = 0.0;
    out->posErr = 0.0;
    out->singDist = XN_IK_SINGULAR_DIST_NA;
    out->turnCost = 0.0;
    out->nCandidates = 0;
    out->branchSel = -1;
    for (int32_t j = 0; j < 6; ++j) {
        out->joints[j] = 0.0;
    }
}

/// 用解出的关节角填写层内解算记录（FK 复核 + 误差 + 奇异距离）。
void FillRec(const XnKinChain& chain, const double* joints, XnIkLockedMask mask,
             const XnAxis& targetAxis, const XnVec3& targetTip, MoveRec* out)
{
    out->status = (mask != 0) ? XN_IK_AXIS_LOCKED : XN_IK_OK;
    out->lockedMask = mask;
    out->nJoints = chain.nJoints;
    for (int32_t j = 0; j < 6; ++j) {
        out->joints[j] = joints[j];
    }
    XnVec3 tip;
    XnAxis axis;
    FkChain(chain, joints, &tip, &axis);
    out->tip = tip;
    out->axis = axis;
    out->axisErr = AxisAngleDeg(axis, targetAxis);
    const XnVec3 dp = Sub(tip, targetTip);
    out->posErr = std::sqrt(LenSq(dp));
    bool applicable = false;
    out->singDist = SingularDistanceDeg(chain, axis, &applicable);
}

/// 单刀位求解（逐位解；目标已在**机床系**）。
///
/// 流程（与《09 篇》§6.1 一致）：① 枚举候选分支；② 逐候选解平移；
/// ③ 逐候选做**关节空间**限位校核（越界者剔除）；④ 逐候选做 **FK 往返
/// 校核**（误差 > 容差者剔除）；⑤ 按度量选一个。
///
/// `out` 是**层内**记录，失败时也写入分类（供批量解算区分"无解"与
/// "超限"）；公共 API 的出参在失败时**不**写入（两段式失败契约）。
XnStatus SolveOne(XnHandle mach, const XnKinChain& chain, const XnAxis& targetAxis,
                  const XnVec3& targetTip, const XnIkOpts* opts, MoveRec* out)
{
    SolveCtx sc;
    MakeSolveCtx(mach, chain, targetAxis, opts, &sc);

    Cand cands[XN_IK_MAX_BRANCHES];
    bool sawLimit = false;
    XnStatus status = XN_OK;
    const int32_t nc = CollectCandidates(sc, targetAxis, targetTip, cands, &sawLimit, &status);

    ResetRec(out, chain.nJoints);
    if (status != XN_OK) {
        out->status = (status == XN_MACH_AXIS_LOCK) ? XN_IK_AXIS_LOCKED : XN_IK_NO_SOLUTION;
        return status;
    }
    if (nc <= 0) {
        out->status = sawLimit ? XN_IK_OUT_LIMIT : XN_IK_NO_SOLUTION;
        return XN_MACH_LIMIT;                      // 不可达与超限共用同一 XnStatus，
                                                  // 由 `status` 区分（文末缺口 ④）
    }

    const int32_t best = SelectCandidate(cands, nc);
    if (best < 0) {
        out->status = sawLimit ? XN_IK_OUT_LIMIT : XN_IK_NO_SOLUTION;
        return XN_MACH_LIMIT;
    }

    FillRec(chain, cands[best].joints, cands[best].mask, targetAxis, targetTip, out);
    out->turnCost = cands[best].metric;
    out->nCandidates = nc;
    out->branchSel = best;
    return XN_OK;
}

// ── 批量解算 ────────────────────────────────────────────────────────────────

/// MIN_TURN 的分块 DP 规模（刀位/块）。块划分固定 ⇒ 逐位可复现（P6）。
constexpr int32_t kMinTurnBlock = 32;

/// DP 的「**不可达**」哨兵（契约视作 ＋∞）。取**有限**大值而非 `inf` ⇒ 无需新增
/// 标准库头；且「不可达前驱一律跳过」⇒ 该值**永不参与加法**（不会产生 inf±finite
/// 的传播，也不会污染任何有限代价）。
constexpr double kDpUnreach = 1.0e300;

/// **块内工作缓冲**（Arena 分配 ⇒ **栈占用与刀路长度无关**）。
///
/// **为什么必须搬出栈（W257b）**：本缓冲原是 `SolvePathCore` 的**固定容量栈数组**
/// （`cand`/`cnt`/`bad`/`dp`/`bt`/`pick`），其中候选数组单是
/// `32 × 4 × sizeof(Cand)` ≈ **11 KB** ⇒ 固定容量栈数组 **≥ 4 KB** ⇒ 而公共入口
/// `XnIkXf_SolvePath`（`PostXf.h:386`）允许宿主在**任意线程**调用 ⇒ **栈占用多少
/// 是宿主的事** ⇒ 宿主线程栈若是常见的 64 KB（甚至更小）⇒ 直接栈溢出 ⇒ ⇒ 栈占用
/// 不能由引擎单方面决定。⇒ 按 AGENTS §3.1「动态内存一律经实体表 / Arena」搬进
/// Arena ⇒ 本函数的栈占用降到**常数级**（只剩若干标量与 4 元素小数组）。
///
/// @note 容量 == `kMinTurnBlock`，与块长取**同一常量** ⇒ 下标恒 < 容量。
struct PathBlockBuf {
    Cand   cand[kMinTurnBlock][XN_IK_MAX_BRANCHES];     ///< 各刀位的候选分支
    int32_t cnt[kMinTurnBlock];                          ///< 各刀位的候选数
    bool   bad[kMinTurnBlock];                           ///< 各刀位是否不可解
    double dp[(kMinTurnBlock + 1) * XN_IK_MAX_BRANCHES]; ///< DP 累计代价（不可达 ＝ ＋∞）
    int32_t bt[kMinTurnBlock * XN_IK_MAX_BRANCHES];      ///< DP 前驱指针（回溯用）
    int32_t pick[kMinTurnBlock];                         ///< 本块各刀位的选支下标
};

/// **跨块状态**：一块末位的「全段累计代价向量 ＋ 末位候选」（前向遍产出、回溯遍消费）。
///
/// **为什么只存末位**：块内 DP 的回溯指针只在**块内**有效 ⇒ 跨块只需要
/// ①「上一块末位**各候选**的累计代价」（算跨块进入代价要用）＋②「上一块末位
/// 各候选的旋转角」（算转移代价要用）⇒ 空间 ＝ 块数 × O(候选数)，与刀路长度
/// **线性**（每块 136 B ⇒ 约 4.25 字节/刀位）。
struct MinTurnTail {
    double dp[XN_IK_MAX_BRANCHES];     ///< 末位各候选的**全段累计**代价
    double rot[XN_IK_MAX_BRANCHES][3]; ///< 末位各候选的旋转角（度）
    bool   valid[XN_IK_MAX_BRANCHES];  ///< 末位各候选是否有效
    int32_t n;                         ///< 末位候选数（0..`XN_IK_MAX_BRANCHES`）
};

/// 块首位的**进入代价**（块内 DP 的边界条件）。
struct MinTurnEntry {
    double cost[XN_IK_MAX_BRANCHES]; ///< 块首位选候选 k 的进入代价（`kDpUnreach` ＝ 不可达）
    int32_t arg[XN_IK_MAX_BRANCHES]; ///< 块首位选候选 k 的**前驱**（跨块时 ＝ 上一块末位候选下标）
};

/// **Arena 守卫**：持有 Arena 指针、**析构时释放**（RAII：任何提前返回路径都不泄漏）。
///
/// **为什么需要它**：`SolvePathCore` 的主循环里有若干条提前 `return`（刀路读取
/// 失败 / 轴锁死）⇒ 若靠「函数末尾统一 `XnArena_Destroy`」，这些路径会**泄漏
/// Arena** ⇒ 释放必须与返回路径无关。
///
/// **拷贝语义刻意不可用**（私有且不定义）——拷贝一份守卫会导致两次析构释放同一
/// Arena（写法理由与 `src/Core/Diag.cpp` 的**自旋锁守卫**同款：lint 的裸分配
/// 扫描不区分「删除运算符」与「删除语义声明」，`= delete` 会被判成裸 delete）。
class XnIkArenaGuard
{
public:
    XnIkArenaGuard() : m_arena(nullptr) {}
    ~XnIkArenaGuard() { XnArena_Destroy(m_arena); m_arena = nullptr; }
    void Attach(XnArena* arena) { m_arena = arena; }

private:
    XnIkArenaGuard(const XnIkArenaGuard&);
    XnIkArenaGuard& operator=(const XnIkArenaGuard&);

    XnArena* m_arena; ///< 持有的 Arena（可空 ⇒ 析构是无操作）
};

/// 枚举一块内各刀位的**全部候选分支**（与批量主循环 Pass 1 **同码** ⇒ 逐位一致）。
///
/// @return 真 iff 全块候选枚举成功（某点**无候选**或**轴锁死** ⇒ 假 ⇒ 调用方
///         回落现行分块 DP ⇒ **失败语义逐位不变**）。
bool EnumerateBlockCandidates(XnHandle mach, const XnToolpath* tp, const XnKinChain& chain,
                              const XnIkXf& xf, const XnIkOpts& eff, int32_t blockStart,
                              int32_t blockLen, PathBlockBuf* blk)
{
    for (int32_t i = 0; i < blockLen; ++i) {
        const XnMove* view = nullptr;
        if (XnToolpath_At(tp, blockStart + i, &view) != XN_OK) {
            return false;
        }
        XnVec3 pMach;
        XnAxis aMach;
        ApplyPoint(xf, view->pt, &pMach);
        ApplyAxis(xf, view->axis, &aMach);
        SolveCtx sc;
        MakeSolveCtx(mach, chain, aMach, &eff, &sc);
        bool sawLimit = false;
        XnStatus cstatus = XN_OK;
        const int32_t nc = CollectCandidates(sc, aMach, pMach, blk->cand[i], &sawLimit, &cstatus);
        if (cstatus == XN_MACH_AXIS_LOCK) {
            return false;                       // ★ 主循环会原样报错（语义不变）
        }
        blk->cnt[i] = nc;
        blk->bad[i] = (nc <= 0);
        if (blk->bad[i]) {
            return false;                       // ★ 有点不可解 ⇒ 回落（语义不变）
        }
    }
    return true;
}

/// 块首位的进入代价（**首块**口径）：相对 `opts->prev` 的滚动初值。
///
/// @note 代价口径与《09 篇》§6.2 一致：`Σ_r |wrap180(候选角 − prev 角)|`。
void MinTurnEntryFirst(const Cand (&first)[XN_IK_MAX_BRANCHES], int32_t nFirst,
                       const double* initRot, int32_t nRot, MinTurnEntry* e)
{
    for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
        double entry = kDpUnreach;
        int32_t arg = 0;
        if (k < nFirst && first[k].valid) {
            entry = 0.0;
            for (int32_t r = 0; r < nRot; ++r) {
                entry += std::fabs(Wrap180(first[k].rot[r] - initRot[r]));
            }
        }
        e->cost[k] = entry;
        e->arg[k] = arg;
    }
}

/// 块首位的进入代价（**跨块**口径）：上一块末位各候选的**全段累计代价** ＋ 跨块
/// 转移代价。
///
/// ★ **这是「全段最优」的关键**（与《09 篇》§6.2 的递推逐字同型）：进入代价取
///   「上一块末位**每个候选**的累计代价」的最小值，而**不是**「上一块末位的最优
///   解」——只传最优那个就退化回贪心边界（⇒ 分块最优 ≠ 全段最优）。
void MinTurnEntryCross(const Cand (&first)[XN_IK_MAX_BRANCHES], int32_t nFirst,
                       const MinTurnTail* prev, int32_t nRot, MinTurnEntry* e)
{
    for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
        double entry = kDpUnreach;
        int32_t arg = 0;
        if (k < nFirst && first[k].valid) {
            for (int32_t kp = 0; kp < prev->n; ++kp) {
                if (!prev->valid[kp]) {
                    continue;
                }
                if (prev->dp[kp] >= kDpUnreach) {
                    continue;
                }
                double c = 0.0;
                for (int32_t r = 0; r < nRot; ++r) {
                    const double d = Wrap180(first[k].rot[r] - prev->rot[kp][r]);
                    c += std::fabs(d);
                }
                const double tot = prev->dp[kp] + c;      // ★ 累计 ＋ 转移
                if (entry >= kDpUnreach || tot < entry) {
                    entry = tot;
                    arg = kp;
                }
            }
        }
        e->cost[k] = entry;
        e->arg[k] = arg;
    }
}

/// 块内 DP（《09 篇》§6.2 递推；W254 判据）：在给定的**首位进入代价**之下，算出
/// 块内各刀位的**累计代价** `dp[i][k]` 与**前驱指针** `bt[i][k]`。
///
/// @note **口径**：① `dp[i][k]`（i ≥ 1）＝ 自块首位起算的**累计**代价（契约的
///       递推值）⇒ 前驱判据是「**累计 ＋ 转移**取最小」（W254）⇒ `dp` 本身**不得**
///       再叠加前驱；② 不可达（候选无效 / 无**可达**前驱）⇒ `dp` ＝ `kDpUnreach`
///       （＝ ＋∞）、`bt` 保持 0（契约视作 ＋∞）；③ `bt[0][k]` ＝ 块首位的**跨块
///       前驱**（由 `e->arg` 带入）。
void MinTurnBlockDp(const Cand (&cand)[kMinTurnBlock][XN_IK_MAX_BRANCHES],
                    const int32_t* cnt, int32_t len, int32_t nRot,
                    const MinTurnEntry& e, double* dp, int32_t* bt)
{
    for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
        dp[k] = e.cost[k];
        bt[k] = e.arg[k];
    }
    for (int32_t i = 1; i < len; ++i) {
        for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
            dp[i * XN_IK_MAX_BRANCHES + k] = kDpUnreach;
            bt[i * XN_IK_MAX_BRANCHES + k] = 0;
        }
        for (int32_t k = 0; k < cnt[i]; ++k) {
            if (!cand[i][k].valid) {
                continue;
            }
            double bestTotal = kDpUnreach;
            int32_t bestK = 0;
            bool first = true;
            for (int32_t kp = 0; kp < cnt[i - 1]; ++kp) {
                if (!cand[i - 1][kp].valid) {
                    continue;
                }
                const double prevDp = dp[(i - 1) * XN_IK_MAX_BRANCHES + kp];
                if (prevDp >= kDpUnreach) {
                    continue;
                }
                double cost = 0.0;
                for (int32_t r = 0; r < nRot; ++r) {
                    const double d = Wrap180(cand[i][k].rot[r] - cand[i - 1][kp].rot[r]);
                    cost += std::fabs(d);
                }
                const double total = prevDp + cost;      // ★ 累计 ＋ 转移
                if (first || total < bestTotal) {
                    bestTotal = total;
                    bestK = kp;
                    first = false;
                }
            }
            if (first) {
                continue;
            }
            dp[i * XN_IK_MAX_BRANCHES + k] = bestTotal;
            bt[i * XN_IK_MAX_BRANCHES + k] = bestK;
        }
    }
}

/// 取第 i 条 Move 的**可写**借用视图。
///
/// ⚠️ **契约缺口（已登记）**：`Toolpath.h` 的 `XnToolpath_At` 只给出**只读**
/// 借用视图并明文要求"调用方不得修改或改写"，而 L8 的三份冻结契约
/// （`IK.h` / `Inverse.h` / `PostXf.h`）都要求**就地回填** Move 的 A/B/C 与
/// `jointValid`（ADR-5：角度与刀位一一对应，内嵌可避免两者失步）。两侧无法
/// 同时满足：本层按 **L8 契约**执行就地回填（回填目标是 `XnToolpath_At`
/// 返回的同一块活存储，不新分配、不改变记录数），并在此登记该冲突。
inline XnMove* AtMutable(XnToolpath* tp, int32_t i)
{
    const XnMove* view = nullptr;
    if (XnToolpath_At(tp, i, &view) != XN_OK) {
        return nullptr;
    }
    return const_cast<XnMove*>(view);
}

/// `XnVec3`（刀尖 / 刀轴）的**三分量**是否有限（NaN / ±Inf ⇒ 否）。
///
/// @param v 向量（刀尖或刀轴；`XnAxis` 是 `XnVec3` 的**类型别名** ⇒ 同一组分量）。
/// @return 真 iff `x` / `y` / `z` 三者均有限。
/// @note **为什么必须逐分量判**：`NaN` 与任何值的比较恒为 false ⇒ NaN 刀轴穿过
///       `acos(|dot|)` 得 NaN 夹角 ⇒ 一切"夹角 <= 容差"的校核**恒不成立** ⇒
///       **未校核的解被当成合法解**（过切 / 撞刀风险）；`+Inf` 让比较恒真 ⇒
///       校核被**架空**。**只报错、绝不修正**（不夹 0、不换缺省：`00 篇` §3.3
///       禁"自动修正"）；校验在**任何落笔之前** ⇒ 失败路径不改写调用方出参。
bool Vec3Finite(const XnVec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// `XnIkOpts` 的**全部浮点字段**是否有限（NaN / ±Inf ⇒ 否）。
///
/// @param opts IK 选项（可空 ⇒ 无浮点入参 ⇒ 恒为真）。
/// @return 真 iff `tolDeg` 与 `work` 帧的**十二个**分量均有限。
/// @note **判据只管非有限**：`tolDeg <= 0` 是**合法值**（头注：`<= 0` 用默认
///       0.01）⇒ 不得把 0 判成非法；`work` 全零是"未给工件系"的合法写法
///       （`EffectiveWcs` 以 `LenSq(f.z) > kTiny` 判"未给"）。
/// @note **覆盖 `work.z.*`**：枚举器（`tools/structfloat.py`）因嵌套深度上限 2
///       未把刀轴向量列入清单，但本层**确实读它**（`EffectiveWcs` 以 `f.z` 判
///       "未给"、`ApplyPoint` 以 `wcs.frame.z` 为旋转轴）⇒ 漏判它就是漏判一条
///       真实读点。
bool OptsFinite(const XnIkOpts* opts)
{
    if (opts == nullptr) {
        return true;
    }
    if (!std::isfinite(opts->tolDeg)) {
        return false;
    }
    const XnFrame& f = opts->work;
    return std::isfinite(f.origin.x) && std::isfinite(f.origin.y) && std::isfinite(f.origin.z) &&
           std::isfinite(f.z.x) && std::isfinite(f.z.y) && std::isfinite(f.z.z) &&
           std::isfinite(f.x.x) && std::isfinite(f.x.y) && std::isfinite(f.x.z) &&
           std::isfinite(f.y.x) && std::isfinite(f.y.y) && std::isfinite(f.y.z);
}

/// `XnIkOpts.prev[]` 的**被读槽位**是否有限（NaN / ±Inf ⇒ 否）。
///
/// @param opts IK 选项（可空 ⇒ 无浮点入参 ⇒ 恒为真）。
/// @param nJoints 链内关节数（`chain.nJoints`）。
/// @return 真 iff `prev` 的六个槽位均有限，**或** `prev` 本次根本没被读。
/// @note **只在 `prev` 真被读时才判**：`prev` 的全部读取点都以
///       `opts->nPrev == chain.nJoints` 为前提（`MakeSolveCtx` 的
///       `sc->hasPrev`、`SolvePathCore` / `XnIk_SolveIncremental` 的
///       `opts->nPrev == chain.nJoints` 拷贝循环、`CollectCandidates` 的锁死
///       轴回填 `mask != 0 && sc.hasPrev`）⇒ `nPrev` 不匹配时该数组**一个
///       字节都不读** ⇒ 判它属**过度校验**（D-94：只判**被读**的浮点）。
/// @note **为什么必须判**：`prev` 的 NaN 会经 `sc.rot.prev[]` 进入
///       `BranchMetric` 的 `Wrap180(rotAngle[i] - ctx.prev[i])` ⇒ 度量变 NaN
///       ⇒ **选支比较恒不成立** ⇒ 静默选中**非就近**的分支；它还会经锁死轴
///       回填 `joints[j] = sc.opts->prev[j]` **原样写进刀路的 A/B/C**
///       ⇒ **NaN 进 NC**。
bool PrevFinite(const XnIkOpts* opts, int32_t nJoints)
{
    if (opts == nullptr || opts->nPrev != nJoints) {
        return true;                     // prev 未被读 ⇒ 无需判
    }
    for (int32_t j = 0; j < 6; ++j) {
        if (!std::isfinite(opts->prev[j])) {
            return false;
        }
    }
    return true;
}

/// 有效工件坐标系：`opts->work` 给了就用它（零向量 z 视为"未给"），
/// 否则取机床的默认工件坐标系。
///
/// @note **rev10（W155）：调用方工件系的"整体取代"现在是**可观测**的**。
///       `opts->work` 给了（判据与取代判据**逐字一致**：`LenSq(f.z) > kTiny`
///       ⇒ "给了"）⇒ 机床工件系被**整体取代**：`wcs.frame` 换成调用方的帧，
///       且机床的 `wcs.rotary`（**β**）与 `wcs.shift[0..2]`（**G54 偏置**）
///       被**清零**（**不叠加**）。改的是**局部副本** ⇒ 机床实体不被改写。
///       改前这次取代对调用方**完全不可见**（返回码 / 覆盖位 / 诊断**均无
///       差异**）⇒ 宿主**无法自省**"β 被丢弃"⇒ 而 β 丢弃会**改变解出的 A/B
///       角**。故此处（**取代决策发生的唯一地点** ⇒ 三个调用点自然一致）
///       发一条 `XN_DIAG_WARN` 诊断（状态码 `XN_OK`：**执行成功并告警**，不是
///       错误码 ⇒ 不改返回码、不让求解失败）。
/// @note **诊断的充要条件**：① `opts != nullptr` 且 `LenSq(opts->work.z) >
///       kTiny`（**不另立判据**）；**且** ② 机床侧存在**被丢弃的非零数值量**
///       （`mach.wcs.rotary != 0.0` 或 `mach.wcs.shift[0..2]` 有任一分量
///       `!= 0.0`）。②不成立（机床 β=0 且 shift 全 0 ⇒ **没有东西被丢弃**）
///       ⇒ **不发**（不制造噪声）。
/// @note **口径**：机床工件系的**姿态**（`wcs.frame`）被替换**始终发生**，
///       但那是**替换**、不是**丢弃** ⇒ 诊断针对的是**数值量**的丢失：
///       **β 与 G54 偏置**。
/// @note **零求解语义变化**：取代逻辑、判据、求解路径**一字未改** ⇒ 关节角
///       输出**逐位不变**；新增的只是**一条诊断**（单点路径每次调用 1 条；
///       批量路径 `SolvePathCore` 每批 1 条）。
XnWcs EffectiveWcs(const XnMachine& mach, const XnIkOpts* opts)
{
    XnWcs wcs = mach.wcs;
    if (opts != nullptr) {
        const XnFrame& f = opts->work;
        if (LenSq(f.z) > kTiny) {
            /* **被丢弃的非零数值量**（读**机床侧原值** `mach.wcs`，不是已被
             * 清零的副本 `wcs`）：β（`wcs.rotary`）与 G54 偏置
             * （`wcs.shift[0..2]`）。判据用 `!= 0.0`（**精确比较**）——
             * 这两个量在别处也是按"是否为零"判定有无的（`ApplyPoint` 直接加到
             * 目标点上）⇒ 任何非零值都**真的**改变了目标点 ⇒ 都属"被丢弃"。 */
            const bool dropRotary = (mach.wcs.rotary != 0.0);
            const bool dropShift = (mach.wcs.shift[0] != 0.0) ||
                                  (mach.wcs.shift[1] != 0.0) ||
                                  (mach.wcs.shift[2] != 0.0);
            wcs.frame = f;
            wcs.shift[0] = 0.0;
            wcs.shift[1] = 0.0;
            wcs.shift[2] = 0.0;
            wcs.rotary = 0.0;
            /* **告警**（W155）：这次取代对调用方**原本完全不可见**（返回码、
             * 覆盖位、诊断均无差异）⇒ 宿主无法自省"β 被丢弃"⇒ 而 β 被丢弃
             * 会**改变解出的 A/B 角**。**这是"执行成功并告警"，不是错误码**
             * （铁律：检出问题 ≠ 执行失败）⇒ 不改返回码、不让求解失败。
             * **零求解语义变化**：关节角输出逐位不变。 */
            if (dropRotary || dropShift) {
                XnDiag_Record(XN_DIAG_WARN, XN_OK, kWcsOverrideMsg);
            }
        }
    }
    return wcs;
}

/// 把解出的关节角回填到 Move 的 A/B/C（**物理串联序的旋转关节**，≤3 个）。
///
/// ⚠️ **不是** `joints[3..5]`——后者在 T-T 构型下会把**平移的毫米值**写进
/// A 角（度）。这是《09 篇》§10.1 在 2026-10-19 的三处修正的落点。
void BackfillAbc(XnMove* mv, const int32_t* ridx, int32_t nRot, const double* joints)
{
    mv->a = (nRot > 0) ? joints[ridx[0]] : 0.0;
    mv->b = (nRot > 1) ? joints[ridx[1]] : 0.0;
    mv->c = (nRot > 2) ? joints[ridx[2]] : 0.0;
    mv->jointValid = 1;
}

/// 批量求解核心：逐点求解 + 就地回填 A/B/C + 统计。
///
/// `out`（可空）为逐刀位明细输出数组，容量 `outCap`；超出容量的刀位
/// **不**写明细（但统计与回填照常）——调用方按 `XnIkPathReq.cap` 预分配。
///
/// `XN_IK_MIN_TURN` 走**两遍算法**（《09 篇》§6.2）：第一遍算出每个刀位的
/// 全部候选分支，第二遍在（刀位, 分支）的 DAG 上做动态规划求最小总转角。
/// 逐点贪心只得到局部最优，且与 `NEAREST` 在多数路径上结果相同（无收益
/// 却多一个模式）——故本层实现 DP。
///
/// ⚠️ DP 的回溯表是 O(刀位数)，而本层**无分配入口**（`XnArena` 不可达），
/// 故按固定块长（`kMinTurnBlock`）分块求解 ⇒ 结果是**分块最优**而非全段
/// 全局最优（已登记为契约缺口 ⑦）。块划分固定 ⇒ 逐位可复现（P6）。
XnStatus SolvePathCore(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                        XnIkMoveSolve* out, int32_t outCap, XnIkPathStat* stat)
{
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);

    XnMachine machInfo;
    XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;
    }
    const XnKinChain& chain = machInfo.chain;
    // **D-94：`prev[]` 的被读槽位须有限**（理由见 `PrevFinite`）。判在**任何
    // 就地回填之前** ⇒ 失败时刀路不被改写（`jointValid` 仍为 0）。
    if (!xn_ik::PrevFinite(opts, chain.nJoints)) {
        return XN_BAD_PARAM;
    }

    int32_t ridx[3] = { -1, -1, -1 };
    const int32_t nRot = RotJointIdx(chain, ridx);
    int32_t nAllRot = 0;
    for (int32_t j = 0; j < chain.nJoints; ++j) {
        const int32_t tRaw = sEnumRaw(chain.joints[j].type);   // **按位取值**（不读枚举值）
        if (tRaw == XN_JOINT_ROTARY || tRaw == XN_JOINT_MILLAR) {
            ++nAllRot;
        }
    }
    if (nAllRot > 3) {
        return XN_MACH_TOPO_BAD;                   // A/B/C 装不下（见文末缺口 ⑤）
    }

    /* **逐元素版本头校核（W126 / D-161 ①）——预检遍（只读，绝不写）。**
     *
     * **为什么必须校（真实越界写，ASan 实测）**：W111 在 `XnIkMoveSolve` **末尾
     * 追加** `station` ⇒ `sizeof` 112 → 120（偏移 112、对齐仍 8）。本函数回填
     * 明细时**只写不校**每元素的 `structSize`、并**以新步长 120** 寻址 ⇒ **旧
     * 调用方**（按 112 B/元素分配数组）被**越界写**（ASan 实测：
     * `heap-buffer-overflow, WRITE of size 4`，一般式 `8N−8` 字节越界）。
     * **单点路径**（`XnIkXf_SolveMove`，`src/IK/PostXf.cpp`）**校了** `structSize`
     * ⇒ 旧调用方在单点路径上**响亮失败**；批量路径却**静默越界** ⇒ **两入口口径
     * 不一致**。⇒ 本条把**越界写（UB）**换成**显式错误**。
     *
     * **判据（三条，与单点路径同码）**：
     *   ① `structSize == 0` ⇒ **未预置** ⇒ **沿用现状**（引擎按当前布局代写）
     *      ⇒ **不报错**（未预置的调用方**不可能**声明旧布局 ⇒ 它按当前布局分配
     *      ⇒ 安全）。
     *   ② `structSize == sizeof(XnIkMoveSolve)` ⇒ **相符** ⇒ 正常处理。
     *   ③ 其它（非 0 且不等于当前尺寸）⇒ **调用方声明了别的布局**（典型的旧
     *      调用方：112）⇒ **`XN_BAD_PARAM`**（**与单点路径 `PostXf.cpp` 的既有
     *      `XN_BAD_PARAM` 同码** ⇒ 两入口口径一致）。
     *
     * **只扫将被写的元素**（`idx < n && idx < outCap`）⇒ 与本函数的落笔集合
     * **逐点相同** ⇒ 未被写的元素**不判**（D-94「不读 ⇒ 不判」）。
     *
     * **零写入**：本遍在**落笔之前**扫完全部元素（只读 `structSize`）⇒ 不符时
     * `out` 数组与 `stat` 出参**逐字节未改写**，且**刀路不被就地回填**
     * （`jointValid` 仍为 0）⇒ 失败路径不改写调用方出参。
     *
     * **既有守卫一字不动**（D-102 ①）：本条是**新增覆盖**；位置在
     * `XnMachine_Ask` / `PrevFinite` / `nAllRot > 3` **之后** ⇒ 既有错误码的
     * 优先级**逐位不变**。 */
    if (out != nullptr) {
        const int32_t nCheck = (n < outCap) ? n : outCap;
        for (int32_t idx = 0; idx < nCheck; ++idx) {
            const int32_t ss = out[idx].structSize;
            if (ss == 0 || ss == static_cast<int32_t>(sizeof(XnIkMoveSolve))) {
                continue;                            // 未预置 / 相符 ⇒ 沿用现状
            }
            return XN_BAD_PARAM;                     // 调用方声明了别的布局（旧的 112）
        }
    }

    /* ══ W257b：**局部 Arena**（块工作缓冲 ＋ 跨块状态 ＋ 选支结果）══════════
     *
     * **为什么本层首次引入分配入口**：① 块内工作缓冲（`cand`/`cnt`/`bad`/`dp`/
     *   `bt`/`pick`）原是**固定容量栈数组**（候选数组单是 32×4×`sizeof(Cand)`
     *   ≈ **11 KB**）⇒ 固定容量栈数组 **≥ 4 KB** ⇒ 而公共入口
     *   `XnIkXf_SolvePath`（`PostXf.h:386`）允许宿主在**任意线程**调用 ⇒
     *   **栈占用多少是宿主的事** ⇒ 宿主线程栈若是常见的 64 KB（甚至更小）⇒
     *   直接栈溢出 ⇒ ⇒ 栈占用不能由引擎单方面决定；② MIN_TURN 的**跨块状态**
     *   与**选支结果**是 O(刀位数) 的 ⇒ 也放不进固定容量栈数组。
     *   ⇒ 按 AGENTS §3.1「动态内存一律经实体表 / Arena，分配失败**如实报
     *   `XN_OOM`**」走 Arena。
     *
     * **配额算法**（按刀路长度定量 ⇒ **线性空间**，且**刀位数不再有上限**）：
     *   `块缓冲(常量 ≈ 13 KB) + 块数 × sizeof(MinTurnTail) + 刀位数 × 1 字节
     *    + 4096 余量` ⇒ 约 **5.25 字节/刀位**（⇒ W255 的「> 65536 点回落分块
     *   DP」兜底由此**取消**）。
     *
     * **失败路径不改写调用方出参**：Arena 的创建与分配都在**任何写入之前**
     * （刀路回填 / `out[]` 明细 / `stat` 统计都还没发生）⇒ 分配失败时
     * **出参逐字节未改写**、**刀路未被就地回填** ⇒ 直接 `return XN_OOM`。
     */
    const int32_t nBlocks = (n > 0) ? ((n + kMinTurnBlock - 1) / kMinTurnBlock) : 0;
    XnIkArenaGuard arenaGuard;
    XnArena* arena = nullptr;
    PathBlockBuf* blk = nullptr;
    uint8_t* pickAll = nullptr;
    {
        const int64_t quotaBytes = static_cast<int64_t>(sizeof(PathBlockBuf))
                                 + static_cast<int64_t>(nBlocks) * static_cast<int64_t>(sizeof(MinTurnTail))
                                 + static_cast<int64_t>(n)
                                 + 4096;                       // 余量（对齐填充 ＋ 扩展）
        XnArenaQuota quota = {};
        quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
        quota.maxBytes = quotaBytes;
        quota.maxBlocks = 8;
        quota.maxBlockBytes = quotaBytes;
        const XnStatus stArena = XnArena_Create(&arena, &quota);
        if (stArena != XN_OK) {
            return stArena;                    // ★ XN_OOM（尚未写任何出参）
        }
        arenaGuard.Attach(arena);
        void* rawBlk = nullptr;
        const XnStatus stBlk = XnArena_AllocArray(arena, 1,
                                                  static_cast<int64_t>(sizeof(PathBlockBuf)),
                                                  &rawBlk);
        if (stBlk != XN_OK) {
            return stBlk;                      // ★ XN_OOM（尚未写任何出参）
        }
        blk = static_cast<PathBlockBuf*>(rawBlk);
    }

    const XnWcs wcs = EffectiveWcs(machInfo, opts);
    XnIkXf xf;
    ComposeXf(chain, wcs, &xf);

    // 滚动的 `prev`：首刀位取 `opts->prev`（缺省全 0），其后取本刀位的解。
    double prev[6] = { 0, 0, 0, 0, 0, 0 };
    if (opts != nullptr && opts->nPrev == chain.nJoints) {
        for (int32_t j = 0; j < 6; ++j) {
            prev[j] = opts->prev[j];
        }
    }

    XnIkOpts eff;
    eff.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    /* **按位写入**（D-109 ③）：同 `sc->rot.mode`——`opts->mode` 是调用方给的
       枚举字段 ⇒ 按位取整数值后按位写入 ⇒ 整条链路上没有枚举值的读取。 */
    const int32_t modeRaw = (opts != nullptr) ? sEnumRaw(opts->mode) : XN_IK_NEAREST;
    memcpy(&eff.mode, &modeRaw, sizeof(modeRaw));
    eff.lockAxis = (opts != nullptr) ? opts->lockAxis : -1;
    eff.work = (opts != nullptr) ? opts->work : XnFrame{};
    eff.tolDeg = (opts != nullptr) ? opts->tolDeg : 0.0;
    for (int32_t j = 0; j < 6; ++j) {
        eff.prev[j] = prev[j];
    }
    /* ★ `eff.nPrev` **无条件**置为 `chain.nJoints` ⇒ 批量路径**恒**是**链式**
     *   语义（`hasPrev` 恒真 ⇒ 度量按 prev、锁死轴沿用 prev）。
     *   **为什么不是 `opts->nPrev`**：批量入口的 prev 由本函数**内部滚动**
     *   （首刀位取 `opts->prev`，其后取本刀位的解）⇒ 长度**必然**是链关节数。
     *   ⇒ 由此，批量入口与「调用方**不**传 prev 的逐点调用」**本就是两种语义**
     *   （见本文件 rev22 的前提补正）。 */
    eff.nPrev = chain.nJoints;

    int32_t nOk = 0;
    int32_t nBad = 0;
    int32_t nLocked = 0;
    int32_t nSwapped = 0;
    XnIkLockedMask lockedUnion = 0;
    double turnTotal = 0.0;

    const bool minTurn = (sEnumRaw(eff.mode) == XN_IK_MIN_TURN);

    // 块长**恒等于**块缓冲容量 `kMinTurnBlock`（两者同一常量 ⇒ 结构上不可能越界）。
    //
    //   · MIN_TURN：块内 DP 的回溯表是 O(刀位数)，而本层**无分配入口**
    //     （`XnArena` 不可达）⇒ 必须按固定块长分块（契约缺口 ⑦：结果是
    //     **分块最优**而非全段全局最优；块划分固定 ⇒ 逐位可复现，P6）。
    //   · 其余模式（NEAREST / FIXED / FIXED_AXIS）：逐点贪心，**本不需要分块**，
    //     但与 MIN_TURN 共用同一条块循环 ⇒ 块长同样取 `kMinTurnBlock`。
    //
    // ★★ **W3ik-fix（2026-10-24）：「分块不改变结果」这条断言**改前是假的**
    //   （它写在**本注释**里，却与实现矛盾）：旧写法是「**整块先枚举（Pass 1）、
    //   后选优（Pass 2）**」⇒ 枚举与选优用的都是**块入口 prev** ⇒ 块内深处刀位
    //   按**陈旧 prev** 选支 ⇒ 与逐点入口 `XnIk_Solve` **分道**（实测相邻关节
    //   步长可达 **180°** ⇒ 机床抖动 ⇒ 过切/撞刀风险）。
    //   ⇒ **根因**：候选**枚举本身就依赖 `prev`**（`BranchMetric` 的**度量** ＋
    //   `ProcessOneCand` 的**锁死轴沿用值**）⇒ 「选优只依赖本刀位的候选集与
    //   `eff.prev`」这句话**漏了前半句**（候选集**本身就是 prev 的函数**）。
    //   ⇒ **修法**：其余模式的「枚举 ＋ 选优」改成**逐刀位**进行（**用本刀位的
    //   滚动 prev**，并与 `eff.prev` 的推进**交错**）⇒ 批量入口与逐点入口
    //   **逐位一致**（P6）⇒ 这条断言**现在才成立**。
    //   ⚠️ **MIN_TURN 的 DP 依赖块级候选集** ⇒ 该模式的枚举与 DP **一字不动**
    //     （语义不变：契约缺口 ⑦ 的口径保持）。
    //
    // ⚠️ **历史缺陷（W41 修复，2026-10-20）**：此前非 MIN_TURN 模式取
    //    `blockSize = (n > 0 ? n : 1)`（`n` = Move 数，可达数万）⇒
    //    `blockLen = n` ⇒ `bcand[i]` / `bcnt[i]` / `bbad[i]` / `pick[i]` 以
    //    `i < n` 索引**只有 `kMinTurnBlock`（32）长**的**固定容量栈数组**
    //    ⇒ **栈缓冲区越界写**（内存破坏 / SIGSEGV；不是"结果不准"）。
    //    真实 CAM 刀路的 Move 数动辄数百至数万 ⇒ 该入口在真实输入下不可用。
    //    修复：块长恒为 `kMinTurnBlock`（**不截断刀路、不只解前 32 个、
    //    不以"超长即报错"掩盖、不改堆分配**——堆分配会引入新的失败路径，
    //    且本层**零分配入口**）。
    const int32_t blockSize = kMinTurnBlock;

    // 块内状态（Arena 分配 ⇒ **栈占用与刀路长度无关**）。其容量 == `kMinTurnBlock`，
    // 与上面的 `blockSize` 同一常量 ⇒ 下标恒 < 容量。
    // ★ W257b：**别名**指向 Arena 里的缓冲 ⇒ 既有代码的下标写法**一字不改**
    //   （6 个固定容量栈数组 ⇒ 6 个指针/引用 ⇒ 栈帧从 ≈ 13 KB 降到**常数级**）。
    Cand (&bcand)[kMinTurnBlock][XN_IK_MAX_BRANCHES] = blk->cand;
    int32_t* const bcnt = blk->cnt;
    bool* const bbad = blk->bad;
    double* const dp = blk->dp;
    int32_t* const bt = blk->bt;

    /* **逐刀位工位号**（D-149 / W111，0.2.0 清单第 8 项后半）——
       初值 -1 = "**尚无工位标记**" ⇒ **第一个 `XN_LINK_STATION` 标记之前**的
       刀位恒为 -1（"无工位信息"，**不是 0**）。计数器跨块延续（函数作用域
       局部量）⇒ 与"整条刀路一次性计数"等价。 */
    int32_t station = -1;

    /* ══ W257b：MIN_TURN 的**全段全局 DP**（两遍法 ＋ Arena）═════════════════
     *
     * **为什么要全段全局**（契约依据：《09 篇》§6.2 —— `XN_IK_MIN_TURN` 的
     * `Distance` 是「**整段**最小，非逐点」，DP 是 `dp[i][k] = min_k' { dp[i-1][k']
     * + 各轴 wrap180 差之和 }`，「**回溯得到全局最优分支序列**」）：
     *
     *   **逐块**跑 DP（块长 `kMinTurnBlock` = 32）时，每块的**首位**入口代价相对
     *   「**上一块末位解**」计算 ⇒ ⇒ **跨块边界的那一次选择是被贪心定死的**
     *   （块内 DP 看不到下一块）⇒ 结果是**分块最优**而非**全段最优**。
     *   ★ **实测该偏差不是理论缺口**：T-T 实例（35 点，块 0 的 32 点取
     *   `(B,C)=(80,80)`、块 1 的 3 点取 `(130,80)` ⇒ 块 1 首点的**主支超行程**
     *   ⇒ 被迫换族）实测：**分块值 309.99999999999994 度 vs 独立全局 DP 的
     *   250.00000000000003 度 ⇒ gap ≈ 60 度**。
     *
     * **两遍法**（W257b 定稿）：
     *   ① **前向遍**：跨块 DP 跑完，**只保存每块末位**的「累计代价向量 ＋ 末位
     *      候选」（`MinTurnTail`，Arena 分配）⇒ 块内的回溯指针**不必跨块保存**。
     *   ② **回溯遍**：从最后一块起，用前一块末位的 dp 向量作**进入代价**，
     *      **重跑该块的块内 DP**（代价口径与前向遍**完全一致** ⇒ 逐位相同）⇒
     *      回溯出该块的选支 ⇒ **零跨块回溯存储**。
     *   ⇒ 代价：多跑一遍块内 DP ＋ 多枚举一遍候选（实测见交付报告）。
     *
     * **跨块进入代价**（全段最优的关键）：块 b 首位的 dp ＝
     * `min_k' { tail[b−1].dp[k'] + Σ_r |wrap180(cand_b[0][k].rot[r]
     * − tail[b−1].rot[k'][r])| }` —— `tail[b−1].dp[k']` ＝ 上一块末位选 k' 时的
     * **全段累计**代价 ⇒ **不是**「只传最优那个」（只传最优就退化回贪心边界 ⇒
     * 分块最优）。
     *
     * ★★ **正确性（为何这就是全段最优）**：两遍的 dp 与《09 篇》§6.2 的递推
     *   **逐字同型**，只是**不在块边界断开**：块 b 的首位 dp 取上式 ⇒ 由归纳，
     *   块 b 的每个 dp 值都是**全段前缀**的最优累计代价 ⇒ 末位的 `min_k dp[k]`
     *   ＝ **全刀路**的最小总转角 ⇒ 回溯得到**全局最优分支序列**。
     *
     * **回溯遍 ≡ 前向遍（逐位）**：回溯遍用的是**同一进入代价**与**同一候选
     *   枚举**（同一 `eff` 快照 ⇒ 同一 `prev`）⇒ 块内 DP 的 `dp`/`bt` **逐位
     *   相同** ⇒ 回溯遍另与前向遍存下的**末位 dp 向量**逐位比对（不一致 ⇒ 判为
     *   内部不一致 ⇒ 回落分块 DP ⇒ 语义安全）。
     *
     * **失败路径逐位不变**：任一刀位**不可解**（候选为空）或**轴锁死** ⇒ 本趟
     *   放弃 ⇒ 主循环走**现行分块 DP** ⇒ 与改前**逐位一致**（该失败就失败，
     *   不另找一条路）。
     *
     * **刀位数不再有上限**：跨块状态与选支结果**全部经 Arena**（按刀路长度定量
     *   ⇒ 线性空间）⇒ **取消 W255 的「> 65536 点回落分块 DP」兜底**（契约缺口
     *   ⑦ 由此收口）。
     */
    bool globalDp = false;
    if (minTurn && (n > 0)) {
        /* ── 跨块状态 ＋ 选支结果（Arena；配额见上方 Arena 段）──────────────── */
        MinTurnTail* tails = nullptr;
        void* rawT = nullptr;
        void* rawP = nullptr;
        XnStatus stAlloc = XnArena_AllocArray(arena, nBlocks,
                                             static_cast<int64_t>(sizeof(MinTurnTail)), &rawT);
        if (stAlloc == XN_OK) {
            stAlloc = XnArena_AllocArray(arena, n, 1, &rawP);
        }
        if (stAlloc != XN_OK) {
            return stAlloc;                    // ★ XN_OOM（尚未写任何出参）
        }
        tails = static_cast<MinTurnTail*>(rawT);
        pickAll = static_cast<uint8_t*>(rawP);

        /* ── 首块进入代价的基准：`opts->prev` 的旋转初值（与主循环同源）────── */
        double initRot[3] = { 0.0, 0.0, 0.0 };
        for (int32_t r = 0; r < nRot; ++r) {
            initRot[r] = eff.prev[ridx[r]];
        }

        /* ── 前向遍：跨块 DP（只算，不回填）────────────────────────────────── */
        bool ok = true;
        for (int32_t b = 0; b < nBlocks; ++b) {
            const int32_t blockStart = b * blockSize;
            const int32_t blockLen = ((n - blockStart) < blockSize) ? (n - blockStart) : blockSize;
            if (!EnumerateBlockCandidates(mach, tp, chain, xf, eff, blockStart, blockLen, blk)) {
                ok = false;                       // ★ 不可解 ⇒ 回落（语义不变）
                break;
            }
            MinTurnEntry e;
            if (b == 0) {
                MinTurnEntryFirst(blk->cand[0], blk->cnt[0], initRot, nRot, &e);
            } else {
                MinTurnEntryCross(blk->cand[0], blk->cnt[0], &tails[b - 1], nRot, &e);
            }
            MinTurnBlockDp(blk->cand, blk->cnt, blockLen, nRot, e, blk->dp, blk->bt);
            /* ── 存本块末位的跨块状态（累计代价向量 ＋ 末位候选）───────────── */
            MinTurnTail& tail = tails[b];
            tail.n = blk->cnt[blockLen - 1];
            for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
                tail.dp[k] = blk->dp[(blockLen - 1) * XN_IK_MAX_BRANCHES + k];
                tail.valid[k] = (k < tail.n) ? blk->cand[blockLen - 1][k].valid : false;
                for (int32_t r = 0; r < 3; ++r) {
                    tail.rot[k][r] = (k < tail.n) ? blk->cand[blockLen - 1][k].rot[r] : 0.0;
                }
            }
        }

        /* ── 回溯遍：从最后一块起，**重跑块内 DP** ⇒ 回溯出每块选支 ─────────── */
        if (ok) {
            int32_t kPrev = -1;            // 上一块末位选中的候选（跨块前驱）
            for (int32_t b = nBlocks - 1; b >= 0; --b) {
                const int32_t blockStart = b * blockSize;
                const int32_t blockLen = ((n - blockStart) < blockSize) ? (n - blockStart) : blockSize;
                if (!EnumerateBlockCandidates(mach, tp, chain, xf, eff, blockStart, blockLen, blk)) {
                    ok = false;            // ★ 理论上不可能（前向遍已过）⇒ 仍按回落处理
                    break;
                }
                MinTurnEntry e;
                if (b == 0) {
                    MinTurnEntryFirst(blk->cand[0], blk->cnt[0], initRot, nRot, &e);
                } else {
                    MinTurnEntryCross(blk->cand[0], blk->cnt[0], &tails[b - 1], nRot, &e);
                }
                MinTurnBlockDp(blk->cand, blk->cnt, blockLen, nRot, e, blk->dp, blk->bt);
                /* ── 逐位比对：回溯遍重算的末位 dp 向量 ＝ 前向遍存下的向量 ──── */
                for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
                    if (blk->dp[(blockLen - 1) * XN_IK_MAX_BRANCHES + k] != tails[b].dp[k]) {
                        ok = false;        // ★ 内部不一致 ⇒ 回落（语义安全）
                        break;
                    }
                }
                if (!ok) {
                    break;
                }
                /* ── 本块末位选中的候选 ─────────────────────────────────── */
                int32_t kEnd = kPrev;
                if (b == nBlocks - 1) {
                    kEnd = -1;
                    double best = kDpUnreach;
                    for (int32_t kk = 0; kk < XN_IK_MAX_BRANCHES; ++kk) {
                        const double c = blk->dp[(blockLen - 1) * XN_IK_MAX_BRANCHES + kk];
                        if (c < best) {
                            best = c;
                            kEnd = kk;
                        }
                    }
                }
                if (kEnd < 0) {
                    ok = false;            // ★ 末位不可达 ⇒ 回落
                    break;
                }
                /* ── 块内回溯（跨块连成一条链）────────────────────────────── */
                int32_t k = kEnd;
                for (int32_t i = blockLen - 1; i >= 0; --i) {
                    pickAll[blockStart + i] = static_cast<uint8_t>(k);
                    if (i > 0) {
                        k = blk->bt[i * XN_IK_MAX_BRANCHES + k];
                    }
                }
                kPrev = blk->bt[k];        // ★ 块首位的**跨块前驱**（上一块末位候选）
            }
        }
        globalDp = ok;
    }

    for (int32_t blockStart = 0; blockStart < n; blockStart += blockSize) {
        const int32_t blockLen = ((n - blockStart) < blockSize) ? (n - blockStart) : blockSize;

        /* ══ Pass 1：枚举每个刀位的全部候选分支 ═════════════════════════════
         *
         * ⚠️ **仅 MIN_TURN 在此枚举**（**块级 prev** ⇒ 块内 DP 的候选集口径
         *   **一字不变** ⇒ MIN_TURN 语义不变）。
         *   其余模式的枚举在**下方的 Pass 2'** 里**逐刀位**进行（**用本刀位的
         *   滚动 prev**）—— 原因见本段末尾的「★ W3ik-fix」。
         */
        if (minTurn) {
            for (int32_t i = 0; i < blockLen; ++i) {
                const XnMove* view = nullptr;
                st = XnToolpath_At(tp, blockStart + i, &view);
                if (st != XN_OK) {
                    return st;
                }
                XnVec3 pMach;
                XnAxis aMach;
                ApplyPoint(xf, view->pt, &pMach);
                ApplyAxis(xf, view->axis, &aMach);
                SolveCtx sc;
                MakeSolveCtx(mach, chain, aMach, &eff, &sc);
                bool sawLimit = false;
                XnStatus cstatus = XN_OK;
                const int32_t nc = CollectCandidates(sc, aMach, pMach, bcand[i], &sawLimit, &cstatus);
                if (cstatus == XN_MACH_AXIS_LOCK) {
                    return XN_MACH_AXIS_LOCK;
                }
                bcnt[i] = nc;
                bbad[i] = (nc <= 0);
            }
        }

        // ── Pass 2：DP（仅 MIN_TURN 需要；其余模式逐点选优）────────────
        int32_t* const pick = blk->pick;
        if (!minTurn) {
            /* ★★ **W3ik-fix（2026-10-24）——非 MIN_TURN 的「枚举 ＋ 选优」逐刀位
             *   进行**（**用本刀位的滚动 prev**）⇒ 与逐点入口 `XnIk_Solve`
             *   **逐位一致**（P6）。
             *
             * **为什么必须交错**（根因）：**候选枚举本身就依赖 `prev`**——
             *   ① `BranchMetric`（本文件）用 `ctx.prev` 算**度量** ⇒ 选支结果
             *      依赖 prev；② `ProcessOneCand` 的**锁死轴沿用**
             *      （`joints[j] = sc.opts->prev[j]`）用 prev ⇒ **候选的有效性**
             *      也依赖 prev。⇒ 旧写法「整块先枚举、后选优」里，两处用的都是
             *      **块入口 prev** ⇒ 块内深处刀位按**陈旧 prev** 选支 ⇒ 与逐点解
             *      分道（实测相邻关节步长可达 **180°** ⇒ 机床抖动 ⇒ 过切/撞刀）。
             *
             * **逐点语义**（= 公共头 `include/XN/IK/IK.h` 对 `XnIk_SolvePath`
             *   的「就地回填 ＋ 逐点解」）：本刀位的候选集由**上一刀位的解**
             *   （首个刀位则是 `opts->prev`）判定 ⇒ 选优后再把 `eff.prev` 推进到
             *   **本刀位的解** ⇒ 下一刀位以它为基准 ⇒ 与逐点入口同码同序。
             *   ★ **前提**：这里的「逐点」指**链式**逐点调用（调用方**逐刀位**把上一
             *   刀位的解回填进 `opts.prev`，且 `nPrev` == 链关节数 ⇒ `hasPrev` 为真）。
             *   本路径把 `eff.nPrev` **无条件**置为 `chain.nJoints`（⇒ 批量**恒**是
             *   链式语义）⇒ 与「调用方**不**传 prev 的逐点调用」**本就是两种语义**
             *   ⇒ 那种档位下两者**必然**不一致，**不是**本修复不完整。
             *
             * **失败语义不变**：块内任一刀位**轴锁死**（`XN_MACH_AXIS_LOCK`）或
             *   **刀路读取失败** ⇒ 本块**就地中止** ⇒ 本块**未回填**、明细
             *   **未写**（失败路径不改写调用方出参 —— 与改前逐位一致）。
             *   **无解刀位**（候选为空）不中止：按改前口径记为坏点
             *   （`jointValid = 0`、`nBad++`），且**不推进** `eff.prev`。
             *
             * **转角累计也在此进行**：此处 `eff.prev` 才是**本刀位**的滚动 prev
             *   （回填循环里的 `eff.prev` 已是块末值）⇒ 累计**次序**（块序 ＋
             *   刀位序）与改前一致 ⇒ 求和**逐位**同序。
             *
             * **实测**（2026-10-24，自撰独立探针 `build/_lead/ikfix/ikdiv.cpp`）：
             *   多候选夹具（T-T／T-H，12／40／5000 条 Move；**每刀位候选数 ≥ 2**）
             *   批量 vs 逐点**逐位不一致刀位数**：改前 **4／6／24／24／4975／4975**
             *   ⇒ 改后 **0／0／0／0／0／0**（关节角 double 位模式 ＋ 状态 ＋
             *   锁死掩码 ＋ `jointValid` ＋ 计数全同）；相邻刀位步长最大值由
             *   **196.81°**（批量，改前）降到 **0.5625°**（＝ 逐点解的值）。
             *   批量入口耗时（bench `K-01`，medium 档 50000 Move，11 采样取 min，
             *   同场对照）**无回退**：374.700 → 372.425 ms（CPU 时间主判据）。
             *
             * **负责人独立复算**（2026-10-24，**自撰探针**
             *   `build/_lead/w3ik/w3ik_probe.cpp`，与上条组员探针**互不依赖**）：
             *   夹具自撰（FK 61×61 栅格扫描 ＋ 按 `XnIkSolveDetail.nCandidates`
             *   筛「候选数 ≥ 2」⇒ T-T／T-H 各 **3721** 条刀位）。
             *   ① **突变体自证**（判据有鉴别力）：同一探针对着**修复前**的库
             *      （HEAD 版 `Inverse.cpp` 换回重编）⇒ T-T／NEAREST／40 刀路
             *      逐位不一致 **4** 处（首个下标 **9**）⇒ 探针**咬得住**缺陷。
             *   ② 修复后：T-T／T-H × {NEAREST, FIXED, FIXED_AXIS} × {40, 3721}
             *      ⇒ 逐位不一致刀位数**全部 = 0**。
             *   ③ MIN_TURN：修复前／修复后**逐字节相同**（T-T／T-H × {40, 3721}
             *      四组全同）⇒ 语义**未变**。
             *   ④ ctest **32/32 全绿**；`-fstack-usage` 双档（O0／O2）
             *      **≥4096 字节的函数数 = 0**（O0 最大 2832 B＝`SolvePathCore`；
             *      O2 最大 2624 B）。 */
            for (int32_t i = 0; i < blockLen; ++i) {
                const XnMove* view = nullptr;
                st = XnToolpath_At(tp, blockStart + i, &view);
                if (st != XN_OK) {
                    return st;
                }
                XnVec3 pMach;
                XnAxis aMach;
                ApplyPoint(xf, view->pt, &pMach);
                ApplyAxis(xf, view->axis, &aMach);
                SolveCtx sc;
                MakeSolveCtx(mach, chain, aMach, &eff, &sc);   // ★ 用**滚动** prev
                bool sawLimit = false;
                XnStatus cstatus = XN_OK;
                const int32_t nc = CollectCandidates(sc, aMach, pMach, bcand[i], &sawLimit, &cstatus);
                if (cstatus == XN_MACH_AXIS_LOCK) {
                    return XN_MACH_AXIS_LOCK;                 // ★ 本块中止（未回填）
                }
                bcnt[i] = nc;
                bbad[i] = (nc <= 0);
                const int32_t b = SelectCandidate(bcand[i], bcnt[i]);
                pick[i] = b;
                if (b >= 0) {
                    /* ★ 转角累计（**先**）：此刻 `eff.prev` ＝ 本刀位的滚动 prev。 */
                    for (int32_t r = 0; r < nRot; ++r) {
                        const double d = Wrap180(bcand[i][b].joints[ridx[r]] - eff.prev[ridx[r]]);
                        turnTotal += std::fabs(d);
                    }
                    /* ★ 推进 `eff.prev`（**后**）⇒ 下一刀位以**本刀位的解**为基准
                     *   （＝ 逐点入口的语义）。坏点（`b < 0`）**不推进**。 */
                    for (int32_t j = 0; j < 6; ++j) {
                        eff.prev[j] = bcand[i][b].joints[j];
                    }
                }
            }
        } else {
            for (int32_t i = 0; i < blockLen; ++i) {
                pick[i] = -1;
                if (globalDp) {
                    /* ★ W257b：全局 DP 的回溯结果（**全刀路单次 DP**）⇒ 直接取用
                     *   （本块不再跑块内 DP ⇒ 跨块边界不再是贪心）。 */
                    pick[i] = static_cast<int32_t>(pickAll[blockStart + i]);
                    continue;
                }
                for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
                    dp[i * XN_IK_MAX_BRANCHES + k] = kDpUnreach;   // 「本槽位不可达」
                    bt[i * XN_IK_MAX_BRANCHES + k] = 0;
                }
            }
        }

        if (minTurn && !globalDp) {
            /* ── W252 + W254：`dp` / `bt` 的语义（本块的 DP 状态）─────────────────
             *   `dp[0][k]` = 本块**第 0 位**选候选 k 的**进入代价**
             *                = Σ_r |wrap180(bcand[0][k].rot[r] − eff.prev[ridx[r]])|
             *                （到**滚动 prev**（上一块末位解 / `opts->prev`）的转角距离）；
             *   ★★ **W254：`dp[i][k]`（i ≥ 1）的最终语义 ＝ 「自本块第 0 位起算的
             *                **累计**代价」**，即**契约**（《09 篇》§6.2）的递推值：
             *                    dp[i][k] = min_k' { dp[i−1][k'] + Σ_r |wrap180(bcand[i][k].rot[r]
             *                                                    − bcand[i−1][k'].rot[r])| }
             *                ⇒ `min` 取在**和**之外 ⇒ 前驱判据是「**累计 ＋ 转移**取最小」
             *                ⇒ `dp[i][k]` **本身已是累计代价** ⇒ 递推时**不得**再把
             *                `dp[i−1][k']` 叠加一次（否则**重复累加**）。
             *                「本槽位不可达」（候选无效 / 无**可达**前驱）⇒ `dp` ＝
             *                `kDpUnreach`（＝ ＋∞）、`bt` 保持 0（契约视作 ＋∞）。
             *   `bt[i][k]` = 取得 `dp[i][k]` 的**前驱候选下标**（回溯指针；`i == 0` 不用）。
             *
             * ★★ **W252 缺陷修复（`dp` 的第 2 行起**从未**被写入 ⇒ 累计转角从未被
             *   最小化）**：原写法是「**零初始化 + 比较**」
             *       dp[i][k] = 0.0;                                // ★ 零初始化
             *       …
             *       if (i == 1 || total < cur) { dp[i][k] = total; bt[i][k] = bestK; }
             *   ⇒ ★ `i ≥ 2` 时 `cur == 0.0` 而 `total ≥ 0`（代价恒非负）⇒ `total < cur`
             *   **恒假** ⇒ ⇒ `dp[i][k]`（i ≥ 2）与 `bt[i][k]`（i ≥ 2）**恒为初值**
             *   ⇒ ⇒ 回溯时末位所有候选代价**都是 0** ⇒ 取「最小下标」⇒ ⇒ **恒取支 0**
             *   ⇒ ⇒ 《09 篇》§6.2 的 DP 契约（求最小总转角）**形同虚设**。
             *   ⇒ **修法**：改成「**首见即写入**」的 `first` 标志写法（与**同函数内前驱
             *   搜索**的 `first` 用法**同型**：那里是「尚未找到最优前驱」，这里是「尚未
             *   落笔」）——`dp[i][k]` 的槽位由 `k` 唯一确定 ⇒ 第一次（也是唯一一次）
             *   拿到代价即写入终值。
             *   ★ **`dp` 与 `bt` 必须同改**：只修 `dp` 会得到「代价对、回溯错」的半修
             *   状态（`bt` 仍恒为 0 ⇒ 回溯走出的前驱链与 `dp` 的最小化**不一致**）。
             *
             * ★★ **W254 缺陷修复（前驱判据与契约不等价 ⇒ 仍非全局最优）**：W252 修好后
             *   `dp[i-1][kp]` **已是累计代价**，但前驱搜索仍在**只比较转移代价**的
             *   口径上选前驱（「**先按转移代价选前驱、再累加**」）⇒ 与契约的
             *   「**累计 ＋ 转移**取最小」**不等价** ⇒ 修好 `dp` 的写入后 DP **仍然不是
             *   严格全局最优**（实测反例：`tests/Unit/TestIk.cpp` 的 W254 断言体 ＝ T-T 的
             *   **2 点**实例，旧口径 **360** 度 vs 真最优 **300** 度，gap **60** 度）。
             *   ⇒ **修法**：前驱搜索比较 `dp[i−1][kp] + cost(kp)`（**累计 ＋ 转移**），
             *   且 `dp[i][k]` **直接取该和**（**不再**叠加 `dp[i−1][bestK]`）。 */
            for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
                double entry = kDpUnreach;                 // ★ 不可达初值（＋∞）
                if (!bbad[0] && k < bcnt[0] && bcand[0][k].valid) {
                    entry = 0.0;
                    for (int32_t r = 0; r < nRot; ++r) {
                        const double d = Wrap180(bcand[0][k].rot[r] - eff.prev[ridx[r]]);
                        entry += std::fabs(d);
                    }
                }
                dp[k] = entry;
            }
            for (int32_t i = 1; i < blockLen; ++i) {
                for (int32_t k = 0; k < XN_IK_MAX_BRANCHES; ++k) {
                    dp[i * XN_IK_MAX_BRANCHES + k] = kDpUnreach;   // 「本槽位不可达」
                    bt[i * XN_IK_MAX_BRANCHES + k] = 0;
                }
                for (int32_t k = 0; k < bcnt[i]; ++k) {
                    if (!bcand[i][k].valid) {
                        continue;
                    }
                    double bestTotal = kDpUnreach;      // ★ 「累计 ＋ 转移」的最小值
                    int32_t bestK = 0;
                    bool first = true;
                    for (int32_t kp = 0; kp < bcnt[i - 1]; ++kp) {
                        if (!bcand[i - 1][kp].valid) {
                            continue;
                        }
                        const double prevDp = dp[(i - 1) * XN_IK_MAX_BRANCHES + kp];
                        if (prevDp >= kDpUnreach) {
                            continue;                   // ★ 不可达前驱（契约视作 ＋∞）
                        }
                        double cost = 0.0;
                        for (int32_t r = 0; r < nRot; ++r) {
                            const double d = Wrap180(bcand[i][k].rot[r] - bcand[i - 1][kp].rot[r]);
                            cost += std::fabs(d);
                        }
                        /* ★★ W254：前驱判据 ＝ 「**累计 ＋ 转移**取最小」（契约《09 篇》
                         *   §6.2：`dp[i][k] = min_k' { dp[i-1][k'] + |wrap180(...)| }`
                         *   ⇒ `min` 取在**和**之外）。原写法只比较**转移代价** `cost`
                         *   ⇒ 「先按转移代价选前驱、再累加」⇒ 与契约**不等价** ⇒
                         *   修好 `dp` 的写入后仍**不是全局最优**（W254 实测反例：T-T 的
                         *   2 点实例，旧口径 360 vs 真最优 300，gap 60 度）。
                         *   严格小于 ⇒ 并列取最小下标（与旧口径的并列规则一致）。 */
                        const double total = prevDp + cost;      // ★ 累计 ＋ 转移
                        if (first || total < bestTotal) {
                            bestTotal = total;
                            bestK = kp;
                            first = false;
                        }
                    }
                    if (first) {
                        continue;                            // 无可达前驱 ⇒ 本槽位不可达
                    }
                    /* ★ `dp[i][k]` 此刻**已是累计代价**（`bestTotal` ＝ `dp[i−1][bestK]`
                     *   ＋ 转移代价）⇒ **不得**再叠加 `dp[i−1][bestK]`（否则重复累加）。 */
                    dp[i * XN_IK_MAX_BRANCHES + k] = bestTotal;
                    bt[i * XN_IK_MAX_BRANCHES + k] = bestK;    // ★ 与 `dp` 同步写入
                }
            }
            // 回溯
            int32_t bestK = -1;
            double bestCost = 0.0;
            for (int32_t k = 0; k < bcnt[blockLen - 1]; ++k) {
                if (!bcand[blockLen - 1][k].valid) {
                    continue;
                }
                const double c = dp[(blockLen - 1) * XN_IK_MAX_BRANCHES + k];
                if (c >= kDpUnreach) {
                    continue;                     // ★ 不可达末位（契约视作 ＋∞）
                }
                if (bestK < 0 || c < bestCost) {
                    bestCost = c;
                    bestK = k;
                }
            }
            if (bestK < 0) {
                for (int32_t i = 0; i < blockLen; ++i) {
                    pick[i] = -1;
                }
            } else {
                int32_t k = bestK;
                for (int32_t i = blockLen - 1; i >= 0; --i) {
                    pick[i] = k;
                    if (i > 0) {
                        k = bt[i * XN_IK_MAX_BRANCHES + k];
                    }
                }
            }
        }

        // ── 回填与统计 ───────────────────────────────────────────────────
        for (int32_t i = 0; i < blockLen; ++i) {
            const int32_t idx = blockStart + i;
            /* **逐刀位工位号**（D-149 / W111）：**标记本身属于新工位** ⇒
               **先递增再取用** ⇒ 标记**之前**的刀位为 -1、**标记及其后**
               （直到下一个标记）属于该工位号（0 起）。按**索引升序**遍历
               （P6）⇒ 同一刀路两次解算的 `station` 序列**逐位相同**。
               枚举**按位取值**（不读枚举值，D-109 ③）。 */
            const XnMove* view = nullptr;
            (void)XnToolpath_At(tp, idx, &view);
            if (view != nullptr && sEnumRaw(view->link) == XN_LINK_STATION) {
                ++station;
            }
            MoveRec rec;
            ResetRec(&rec, chain.nJoints);
            const int32_t chosen = pick[i];
            if (chosen >= 0 && chosen < bcnt[i] && bcand[i][chosen].valid) {
                XnVec3 pMach;
                XnAxis aMach;
                ApplyPoint(xf, view->pt, &pMach);
                ApplyAxis(xf, view->axis, &aMach);
                FillRec(chain, bcand[i][chosen].joints, bcand[i][chosen].mask, aMach, pMach, &rec);
                rec.turnCost = bcand[i][chosen].metric;
                XnMove* w = AtMutable(tp, idx);
                if (w != nullptr) {
                    BackfillAbc(w, ridx, nRot, rec.joints);
                }
                ++nOk;
                if (rec.status == XN_IK_AXIS_LOCKED) {
                    ++nLocked;
                }
                lockedUnion = lockedUnion | rec.lockedMask;
                /* ★ **W3ik-fix**：转角累计与 `eff.prev` 的推进**只**在 MIN_TURN
                 *   路径于此进行 —— 其余模式已在 Pass 2' 里**逐刀位**完成
                 *   （那里的 `eff.prev` 才是**本刀位**的滚动 prev；此处它已是
                 *   块末值 ⇒ 不能再用来算本刀位的转角）。
                 *   MIN_TURN 的候选是按**块级 prev** 枚举的 ⇒ 此处**一字不动**
                 *   （语义不变）。 */
                if (minTurn) {
                    for (int32_t r = 0; r < nRot; ++r) {
                        const double d = Wrap180(rec.joints[ridx[r]] - eff.prev[ridx[r]]);
                        turnTotal += std::fabs(d);
                    }
                    for (int32_t j = 0; j < 6; ++j) {
                        prev[j] = rec.joints[j];
                        eff.prev[j] = rec.joints[j];
                    }
                }
            } else {
                XnMove* w = AtMutable(tp, idx);
                if (w != nullptr) {
                    w->jointValid = 0;                   // 不得沿用上一组（IK.h 明文）
                }
                rec.status = XN_IK_NO_SOLUTION;
                ++nBad;
            }
            if (out != nullptr && idx < outCap) {
                out[idx].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
                out[idx].status = rec.status;
                out[idx].lockedMask = rec.lockedMask;
                out[idx].nJoints = rec.nJoints;
                out[idx].tip = rec.tip;
                out[idx].axis = rec.axis;
                for (int32_t j = 0; j < 6; ++j) {
                    out[idx].joints[j] = rec.joints[j];
                }
                out[idx].station = station;        // 逐刀位工位号（D-149）
            }
        }
    }

    if (stat != nullptr) {
        stat->nOk = nOk;
        stat->nBad = nBad;
        stat->nLocked = nLocked;
        stat->lockedMask = lockedUnion;
        stat->nSwapped = nSwapped;
        stat->pad0 = 0;
        stat->pad1 = 0;
        stat->turnTotal = turnTotal;
    }
    if (nBad > 0) {
        return XN_MACH_LIMIT;                      // 有坏点：拒绝出 NC
    }
    return XN_OK;
}

}  // namespace xn_ik

// ═══════════════════════════════════════════════════════════════════════════
//  七种 `XnKinType` 的 Step 1（旋转闭式）内核
// ═══════════════════════════════════════════════════════════════════════════

namespace {

/// 公共前置校验（入参 / 版本头 / 关节数 / 被读浮点的有限性）。
///
/// @note **有限性判据是新增的**（W89；D-102 ①：既有判据与错误码**一字不动**，
///       本条只是**追加**一道拒绝 ⇒ 统一 `XN_BAD_PARAM`）。
/// @note **口径：不读 ⇒ 不判**（D-94）。七个核真正读到的浮点只有 `ctx->target`
///       与 `ctx->rot[i].dir`（i < `nRot`）；`prev[]` / `tolDeg` / `rot[i].origin` /
///       `rot[i].minT` / `rot[i].maxT` **一个字节都不读** ⇒ **不判**。
/// @note `nRot < 2` 时（3AXIS 的 `nRot = 0`、构型不符的 `nRot = 1`）求解与锁死
///       判据**都在构型校验之后**⇒ 两个字段**一个都不读** ⇒ **不判**（顺带保证
///       既有错误码 `XN_MACH_TOPO_BAD` 一字不动）。
XnStatus sRotCtxCheck(const XnIkRotCtx* ctx, const XnIkRotBranches* out)
{
    if (ctx == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnIkRotCtx))) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnIkRotBranches))) {
        return XN_BAD_PARAM;
    }
    if (ctx->nRot < 0 || ctx->nRot > 3) {
        return XN_BAD_PARAM;
    }
    // **W89：非有限浮点入参守卫**（新增判据；既有判据与错误码**一字不动**，
    // D-102 ①）。非有限（NaN / ±Inf）⇒ `XN_BAD_PARAM`。
    //
    // **为什么必须判**——`ctx->target` 与 `ctx->rot[i].dir` 穿进闭式解与锁死
    // 判据：① `NaN` 与任何值的比较恒为 false ⇒ 锁死判据 `c > 1 − sinTol` 恒不
    //    成立 ⇒ 掩码恒为 0 ⇒ `out->status` 报 `XN_IK_OK`（**假安全**：D-98
    //    **漏报 = 过切**）；候选角同时变 NaN ⇒ **NaN 进刀路 ⇒ NaN 进 NC**。
    //    ② `+Inf` 让同一比较恒真 ⇒ 锁死判据被**架空**（误报轴锁死）。
    //    改前实测（W89 离屏探针）：`ctx->target.x = NaN` ⇒ 返回 `XN_OK`、
    //    `out->status = XN_IK_OK`、`out->angle[0][0]` = NaN（0x7ff8000000000000）。
    //
    // **处置**——只报错、**绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动
    // 修正"）；校验在**任何落笔之前**（`sRotBranchesClear` 之前）⇒ 失败路径
    // **不改写调用方出参**（`out` 逐字节未改写，哨兵实测）；合法入参逐位不变。
    if (ctx->nRot >= 2) {
        if (!xn_ik::Vec3Finite(ctx->target)) {
            return XN_BAD_PARAM;
        }
        for (int32_t i = 0; i < ctx->nRot && i < 3; ++i) {
            if (!xn_ik::Vec3Finite(ctx->rot[i].dir)) {
                return XN_BAD_PARAM;
            }
        }
    }
    return XN_OK;
}

/// 清空候选集（失败路径不改写调用方出参 ⇒ 先填确定值再逐项写）。
void sRotBranchesClear(XnIkRotBranches* out)
{
    out->n = 0;
    out->lockedMask = 0;
    out->status = XN_IK_NO_SOLUTION;
    for (int32_t i = 0; i < XN_IK_MAX_BRANCHES; ++i) {
        for (int32_t k = 0; k < 3; ++k) {
            out->angle[i][k] = 0.0;
        }
    }
}

/// 锁死轴位掩码（**零位轴**判据）：刀轴与关节零位轴共线 ⇒ 该轴角不唯一。
///
/// 依据《09 篇》§5.1 与 `Singular.h`：`abs(dot(V, dir_j)) > 1 − sinTol`。
/// 掩码位号是**链内关节号**（`ctx->idx`）。
XnIkLockedMask sLockedMask(const XnIkRotCtx* ctx)
{
    XnIkLockedMask mask = 0;
    for (int32_t i = 0; i < ctx->nRot && i < 3; ++i) {
        const int32_t j = ctx->idx[i];
        if (j < 0) {
            continue;
        }
        double c = xn_ik::Dot(ctx->target, ctx->rot[i].dir);
        if (c < 0.0) {
            c = -c;
        }
        if (c > 1.0) {
            c = 1.0;
        }
        if (c > 1.0 - XN_IK_SINGULAR_SIN_TOL) {
            mask = mask | XN_IK_LOCK_BIT(j);
        }
    }
    return mask;
}

/// 报告锁死状态：≥2 根轴锁死 ⇒ `XN_MACH_AXIS_LOCK`（该构型禁止运动）。
XnStatus sReportLock(XnIkRotBranches* out, XnIkLockedMask mask)
{
    out->lockedMask = mask;
    if (mask == 0) {
        out->status = XN_IK_OK;
        return XN_OK;
    }
    int32_t n = 0;
    for (int32_t i = 0; i < 32; ++i) {
        if ((mask & (XN_CAST(int32_t, 1) << i)) != 0) {
            ++n;
        }
    }
    if (n >= 2) {
        out->status = XN_IK_AXIS_LOCKED;
        return XN_MACH_AXIS_LOCK;
    }
    out->status = XN_IK_AXIS_LOCKED;
    return XN_OK;
}

/// 两旋转轴构型的公共实现（T-T / T-H / H-T / MILLTURN 共用内核）。
///
/// 分支次序（《09 篇》Inverse.h 共同契约②：主支在下标 0）：
/// `rule` 决定主支的判据——asin 型主支的角度落在 [−90°, 90°]，
/// acos 型主支的角度落在 [0°, 180°]。
XnStatus sSolveTwoAxes(const XnIkRotCtx* ctx, XnIkRotBranches* out, xn_ik::BranchOrder rule)
{
    if (ctx->nRot != 2) {
        out->status = XN_IK_NO_SOLUTION;
        return XN_MACH_TOPO_BAD;      // 链与构型不符（建机期应已交叉校验）
    }
    const XnVec3 v0{ 0.0, 0.0, 1.0 };     // 零位刀轴（《09 篇》§4 的 V0 约定）
    double q0[2] = { 0.0, 0.0 };
    double q1[2] = { 0.0, 0.0 };
    const int32_t n = xn_ik::SolveTwoAxes(ctx->rot[0].dir, ctx->rot[1].dir,
                                           v0, ctx->target, q0, q1);
    if (n <= 0) {
        out->status = XN_IK_NO_SOLUTION;
        return XN_OK;                 // 该刀位不可达（不是失败：无解可报）
    }
    xn_ik::OrderBranches(q0, q1, n, rule);
    out->n = (n > XN_IK_MAX_BRANCHES) ? XN_IK_MAX_BRANCHES : n;
    for (int32_t b = 0; b < out->n; ++b) {
        out->angle[b][0] = q0[b];     // 链中**第一**根旋转轴（基座侧）
        out->angle[b][1] = q1[b];     // 链中**第二**根旋转轴
        out->angle[b][2] = 0.0;
    }
    return sReportLock(out, sLockedMask(ctx));
}

}  // namespace

// ── T-T（双摆台）───────────────────────────────────────────────────────────
extern "C" XnStatus XnIk_RotTableTable(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    return sSolveTwoAxes(ctx, out, xn_ik::kBranchAsin);
}

// ── T-H（台转 + 头摆）──────────────────────────────────────────────────────
extern "C" XnStatus XnIk_RotTableHead(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    return sSolveTwoAxes(ctx, out, xn_ik::kBranchAsin);
}

// ── H-T（头摆 + 台转）──────────────────────────────────────────────────────
extern "C" XnStatus XnIk_RotHeadTable(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    return sSolveTwoAxes(ctx, out, xn_ik::kBranchAsin);
}

// ── H-H（双摆动主轴头）────────────────────────────────────────────────────
extern "C" XnStatus XnIk_RotHeadHead(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    return sSolveTwoAxes(ctx, out, xn_ik::kBranchAcos);
}

// ── MILLTURN（车铣复合）───────────────────────────────────────────────────
extern "C" XnStatus XnIk_RotMillTurn(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    if (ctx->nRot != 2) {
        out->status = XN_IK_NO_SOLUTION;
        return XN_MACH_TOPO_BAD;
    }
    // 车削主轴的索引角 `C_lock` 必须**先**折叠进工件系（成为 WCS 的 rotary），
    // 折叠后的坐标系才当作零件系参与求解——未折叠就求解等于把主轴转角丢掉。
    // 折叠由工件系一侧完成（`XnIkOpts.work` / 机床 WCS），本核只解折叠后的
    // 两轴闭式：`ctx->rot[0]` 为台摆轴、`ctx->rot[1]` 为主轴摆轴。
    return sSolveTwoAxes(ctx, out, xn_ik::kBranchAsin);
}

// ── MIXED（头 + 台 + 附加轴）─────────────────────────────────────────────
extern "C" XnStatus XnIk_RotMixed(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    if (ctx->nRot != 3) {
        out->status = XN_IK_NO_SOLUTION;
        return XN_MACH_TOPO_BAD;
    }
    const XnVec3 v0{ 0.0, 0.0, 1.0 };
    double q[3] = { 0.0, 0.0, 0.0 };
    const int32_t n = xn_ik::SolveMixed(ctx->rot, q, v0, ctx->target);
    if (n <= 0) {
        out->status = XN_IK_NO_SOLUTION;
        return XN_OK;                 // 两轴子链在全部候选 q2 下都不可达 ⇒ 该姿态不可达
    }
    out->n = 1;                       // 冗余参数取定（附加轴留零位）⇒ 只一个候选
    out->angle[0][0] = q[0];
    out->angle[0][1] = q[1];
    out->angle[0][2] = q[2];
    return sReportLock(out, sLockedMask(ctx));
}

// ── 3AXIS（三轴：无旋转关节）─────────────────────────────────────────────
extern "C" XnStatus XnIk_Rot3Axis(const XnIkRotCtx* ctx, XnIkRotBranches* out)
{
    const XnStatus st = sRotCtxCheck(ctx, out);
    if (st != XN_OK) {
        return st;
    }
    sRotBranchesClear(out);
    if (ctx->nRot != 0) {
        out->status = XN_IK_NO_SOLUTION;
        return XN_MACH_TOPO_BAD;
    }
    // **三轴机的刀轴是机床属性，不是刀路属性**：本核无法在此完成"目标刀轴 vs
    // 链上刀轴"的一致性前置检查（`XnIkRotCtx` 不带运动链指针，见文末缺口 ④），
    // 该检查由持有机床句柄的 `XnIk_SolveDetail` 承担。
    // 候选集恒为空：三轴机没有旋转关节，也就没有分支。
    out->n = 0;
    out->status = XN_IK_OK;
    return XN_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  Step 2：平移关节线性解
// ═══════════════════════════════════════════════════════════════════════════

namespace {

/// n×n 线性方程组求解（**带部分主元的高斯消元**；固定主元策略 + 固定扫描
/// 次序 ⇒ 同一输入逐位一致，P6）。`n` ≤ 3。
///
/// 失败（主元过小 ⇒ 系数矩阵退化）返回 false，调用方报 `XN_MACH_TOPO_BAD`
/// 或 `XN_MATH_NO_CONVERGE`。
bool sSolveN(double a[3][3], int32_t n, const double b[3], double x[3])
{
    double m[3][4];
    for (int32_t r = 0; r < n; ++r) {
        for (int32_t c = 0; c < n; ++c) {
            m[r][c] = a[r][c];
        }
        m[r][n] = b[r];
        for (int32_t c = n + 1; c < 4; ++c) {
            m[r][c] = 0.0;
        }
    }
    for (int32_t k = 0; k < n; ++k) {
        int32_t piv = k;
        double best = std::fabs(m[k][k]);
        for (int32_t r = k + 1; r < n; ++r) {
            const double v = std::fabs(m[r][k]);
            if (v > best) {            // 严格大于 ⇒ 并列取下标最小
                best = v;
                piv = r;
            }
        }
        if (best <= 1e-9) {
            return false;              // 系数矩阵退化
        }
        if (piv != k) {
            for (int32_t c = 0; c <= n; ++c) {
                const double t = m[k][c];
                m[k][c] = m[piv][c];
                m[piv][c] = t;
            }
        }
        for (int32_t r = k + 1; r < n; ++r) {
            const double f = m[r][k] / m[k][k];
            for (int32_t c = k; c <= n; ++c) {
                m[r][c] -= f * m[k][c];
            }
        }
    }
    for (int32_t k = n - 1; k >= 0; --k) {
        double s = m[k][n];
        for (int32_t c = k + 1; c < n; ++c) {
            s -= m[k][c] * x[c];
        }
        x[k] = s / m[k][k];
    }
    return true;
}

}  // namespace

/// 平移关节线性求解（Step 2；旋转解已知时的 3×3 线性系统）。
extern "C" XnStatus XnIk_LinSolve(XnIkLinCtx* ctx)
{
    if (ctx == nullptr || ctx->chain == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ctx->structSize != static_cast<int32_t>(sizeof(XnIkLinCtx))) {
        return XN_BAD_PARAM;
    }
    if (ctx->nLin < 0 || ctx->nLin > 3 || ctx->nRot < 0 || ctx->nRot > 3) {
        return XN_BAD_PARAM;
    }
    const XnKinChain& chain = *ctx->chain;
    // **链关节数越界**（`joints[6]` 的容量）：`nJoints` 由**调用方**给定 ⇒ 越界
    // 会让下面的遍历**越界读** `chain.joints[]`（UB）⇒ 判在**任何遍历之前**。
    // （层内两个调用点的链都来自机床句柄 ⇒ 建机期已校；此处守的是**直调路径**。）
    if (chain.nJoints < 0 || chain.nJoints > 6) {
        return XN_BAD_PARAM;
    }
    // **D-94 / D-123：非有限浮点入参一律拒**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么本入口必须自己守**——它是本层**唯一直接消费调用方 `ctx` 与链**的
    // 入口（形参是**非 const** 指针 ⇒ 门禁按"出参方向"把它排除 ⇒ 链与 `ctx`
    // 的浮点在这条路径上**从未被审计**）。改前实测（W84 离屏探针）：
    // `chain.toolFrame.origin.x = NaN` ⇒ 返回 `XN_OK` 且 `ctx->value[0]` = NaN
    // （位模式 0x7ff8000000000000）⇒ **NaN 进刀路 ⇒ NaN 进 NC**；
    // `chain.joints[0].origin.x = NaN` ⇒ 同。
    //
    // **本入口读取的浮点字段清单**（逐个判；**不读 ⇒ 不判**——对不读的字段做
    // 非有限校验属**过度校验**）：
    //   ① `ctx->rotAngle[0..2]`：已解出的旋转角（度）⇒ 进 FK 的旋转矩阵；
    //   ② `ctx->target.x/y/z`：目标刀尖（机床系；mm）⇒ 进 3×3 右端项；
    //   ③ `chain.joints[j].dir.x/y/z`：平移轴方向 / 旋转轴零位轴向 ⇒ 进旋转
    //      矩阵与系数列；
    //   ④ `chain.joints[j].origin.x/y/z`：关节相对前一关节的偏置 ⇒ 进基点 FK；
    //   ⑤ `chain.toolFrame.origin.x/y/z`：刀尖参考系原点 ⇒ 进基点 FK。
    // **不读 ⇒ 不判**：`joints[].minT/maxT`（行程，本入口不校核）、
    // `toolFrame.z/x/y`（刀轴向，本入口只取原点）、`partFrame.*`（工件安装系）。
    //
    // **处置**——只报错、**绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动
    // 修正"）；校验在**任何落笔之前**（`nLin == 0` 的 `value[] = 0` 早退分支也在
    // 其后）⇒ 失败路径**不改写调用方出参**（`ctx->value[]` 逐字节未改写，哨兵
    // 实测）；合法入参的返回值与出参**逐位不变**。
    for (int32_t i = 0; i < 3; ++i) {
        if (!std::isfinite(ctx->rotAngle[i])) {
            return XN_BAD_PARAM;
        }
    }
    if (!std::isfinite(ctx->target.x) || !std::isfinite(ctx->target.y) ||
        !std::isfinite(ctx->target.z)) {
        return XN_BAD_PARAM;
    }
    for (int32_t j = 0; j < chain.nJoints; ++j) {
        const XnJoint& jt = chain.joints[j];
        if (!std::isfinite(jt.dir.x) || !std::isfinite(jt.dir.y) ||
            !std::isfinite(jt.dir.z)) {
            return XN_BAD_PARAM;
        }
        if (!std::isfinite(jt.origin.x) || !std::isfinite(jt.origin.y) ||
            !std::isfinite(jt.origin.z)) {
            return XN_BAD_PARAM;
        }
    }
    if (!std::isfinite(chain.toolFrame.origin.x) ||
        !std::isfinite(chain.toolFrame.origin.y) ||
        !std::isfinite(chain.toolFrame.origin.z)) {
        return XN_BAD_PARAM;
    }
    if (ctx->nLin == 0) {
        for (int32_t i = 0; i < 3; ++i) {
            ctx->value[i] = 0.0;
        }
        return XN_OK;
    }

    // 关节角：旋转轴按**物理串联序**取 `rotAngle`，平移轴先置 0。
    double joints[6] = { 0, 0, 0, 0, 0, 0 };
    int32_t rotOrder = 0;
    for (int32_t j = 0; j < chain.nJoints; ++j) {
        const XnJoint& jt = chain.joints[j];
        if (sEnumRaw(jt.type) == XN_JOINT_ROTARY ||
            sEnumRaw(jt.type) == XN_JOINT_MILLAR) {   // **按位取值**（不读枚举值）
            if (rotOrder < 3) {
                joints[j] = ctx->rotAngle[rotOrder];
            }
            ++rotOrder;
        }
    }

    // ① 基点：平移值全 0 时的刀尖位置（FK）
    double r[9];
    xn_ik::MatIdentity(r);
    XnVec3 p0{ 0.0, 0.0, 0.0 };
    double before[3][9];              // 每个平移关节之前的累积旋转
    int32_t linIdx[3] = { -1, -1, -1 };
    int32_t nLin = 0;
    for (int32_t j = 0; j < chain.nJoints; ++j) {
        const XnJoint& jt = chain.joints[j];
        p0 = xn_ik::Add(p0, xn_ik::MatApply(r, jt.origin));
        if (sEnumRaw(jt.type) == XN_JOINT_LINEAR) {   // **按位取值**（不读枚举值）
            if (nLin < 3) {
                for (int32_t i = 0; i < 9; ++i) {
                    before[nLin][i] = r[i];
                }
                linIdx[nLin] = j;
            }
            ++nLin;
        } else {
            double rr[9];
            xn_ik::MatRotAxis(rr, jt.dir, xn_ik::DegToRad(joints[j]));
            double tmp[9];
            xn_ik::MatMul(r, rr, tmp);
            for (int32_t i = 0; i < 9; ++i) {
                r[i] = tmp[i];
            }
        }
    }
    p0 = xn_ik::Add(p0, xn_ik::MatApply(r, chain.toolFrame.origin));

    // ② 系数列：平移关节 i 对最终刀尖位置的贡献系数
    //    = (i 之前的旋转连乘) · dir_i
    //
    //    **推导**（《09 篇》§2.1 的链连乘 `T_chain = T_0·T_1·…·T_{n-1}·toolFrame`）：
    //    平移关节 i 的变换是 `Trans(origin_i) · Trans(q_i·dir_i)` ⇒ 它对刀尖的
    //    贡献恒为 `R_{<i} · (q_i · dir_i)`（`R_{<i}` = i **之前**的旋转连乘）——
    //    **下游旋转不参与**：位移随刚体一起带走，不会再被下游旋转转一次。
    //    ⇒ 系数列（FK 对 q_i 的偏导）**就是** `R_{<i} · dir_i`。
    //
    //    ⚠️ **W192（D-203 ④ 2 的 D5）**：改前这里算的是
    //    `after[i] · before[i] · dir_i`（`after[i]` = i **之后**的旋转连乘）
    //    ⇒ **双计下游旋转**：旋转关节夹在平移关节之间（STRADDLE）或排在平移关节
    //    之后（BACK）时 `after[i] ≠ I` ⇒ 系数列被多乘了一个下游旋转 ⇒ 线性解与
    //    FK **不自洽** ⇒ 刀尖位置系统性错（实测 2.025068341 / 4.747624082 mm）
    //    ⇒ 求解层的 FK 往返校核（候选淘汰判据）把候选**全部作废** ⇒
    //    T-H / H-T / H-H 几乎全废（**解不出**，不是给错姿态）。
    //    FRONT（旋转全在平移之前）`after[i] ≡ I` ⇒ 该布局原本就对 ⇒ **逐位不变**。
    double a[3][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };
    for (int32_t i = 0; i < nLin && i < 3; ++i) {
        const XnVec3 d = chain.joints[linIdx[i]].dir;
        const XnVec3 col = xn_ik::MatApply(before[i], d);
        a[0][i] = col.x;
        a[1][i] = col.y;
        a[2][i] = col.z;
    }

    // ③ 解 3×3 线性系统
    const XnVec3 rhs = xn_ik::Sub(ctx->target, p0);
    const double b[3] = { rhs.x, rhs.y, rhs.z };
    double q[3] = { 0.0, 0.0, 0.0 };
    if (!sSolveN(a, 3, b, q)) {
        return XN_MACH_TOPO_BAD;      // 方向矩阵退化（建机期应已拦截）
    }
    for (int32_t i = 0; i < 3; ++i) {
        ctx->value[i] = 0.0;
    }
    for (int32_t i = 0; i < nLin && i < 3; ++i) {
        ctx->value[i] = q[i];
    }
    return XN_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  FK 往返校核
// ═══════════════════════════════════════════════════════════════════════════

/// FK 往返校核：把关节角正解回刀尖 + 刀轴并与目标比对。
extern "C" XnStatus XnIk_VerifyFk(XnHandle mach, XnIkVerify* vf)
{
    if (vf == nullptr) {
        return XN_BAD_PARAM;
    }
    if (vf->structSize != static_cast<int32_t>(sizeof(XnIkVerify))) {
        return XN_BAD_PARAM;
    }
    XnMachine machInfo;
    const XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;
    }
    if (vf->nJoints != machInfo.chain.nJoints) {
        return XN_BAD_PARAM;
    }
    // **W89：非有限浮点入参守卫**（新增判据；既有判据与错误码**一字不动**，
    // D-102 ①）。非有限（NaN / ±Inf）⇒ `XN_BAD_PARAM`。
    //
    // **为什么必须判**——本入口是本层**唯一的自检**（每个 IK 解都必须过它）：
    // ① `NaN` 与任何值的比较恒为 false ⇒ **调用方**的"误差 <= 容差"判据恒不
    //    成立（既不报错也不通过）⇒ **FK 往返校核被架空** ⇒ 未校核的解被写进
    //    刀路（过切 / 撞刀风险；D-98：**漏报 = 过切**）；改前实测（W89 离屏
    //    探针）：`vf->tip.x = NaN` ⇒ 返回 `XN_OK` 且 `posErr` = NaN
    //    （0x7ff8000000000000）⇒ 调用方的"位置误差 <= 容差"**恒假**。
    // ② `vf->joints[0]` = NaN 时 NaN 穿进 FK 链连乘 ⇒ 刀轴归一化被
    //    `len > kTiny` 的**取 +Z 兜底**吞掉 ⇒ `axisErr` 报出一个**貌似正常**的
    //    17.963860129831343°（实测）⇒ NaN **连诊断位都看不见**；而 `posErr`
    //    仍是 NaN ⇒ 校核照样被架空。
    // ③ `+Inf` 让同一比较恒真 ⇒ 校核同样被架空。
    //
    // **口径：不读 ⇒ 不判**（D-94）。本入口读 `vf->joints[0..nJoints-1]`
    // （`FkChain` 只读 `chain.nJoints` 个）与 `vf->tip` / `vf->axis` 各三分量
    // ⇒ **只判这些**；`joints[nJoints..5]`（`nJoints` 之外的槽位）**不被读**
    // ⇒ **不判**（判它属**过度校验**）。
    // **次序**：本守卫排在 `nJoints` 一致性校验**之后**——读点集合
    // （`joints[0..nJoints-1]`）须先知道 `nJoints` ⇒ 句柄非法时先报句柄错误
    // （既有判据与错误码不变）。
    //
    // **处置**——只报错、**绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动
    // 修正"）；校验在**任何落笔之前**（`axisErr` / `posErr` 的写之前）⇒ 失败
    // 路径**不改写调用方出参**（哨兵实测）；合法入参逐位不变。
    for (int32_t j = 0; j < vf->nJoints; ++j) {
        if (!std::isfinite(vf->joints[j])) {
            return XN_BAD_PARAM;
        }
    }
    if (!xn_ik::Vec3Finite(vf->tip) || !xn_ik::Vec3Finite(vf->axis)) {
        return XN_BAD_PARAM;
    }
    XnVec3 tip;
    XnAxis axis;
    xn_ik::FkChain(machInfo.chain, vf->joints, &tip, &axis);
    vf->axisErr = xn_ik::AxisAngleDeg(axis, vf->axis);
    const XnVec3 dp = xn_ik::Sub(tip, vf->tip);
    vf->posErr = std::sqrt(xn_ik::LenSq(dp));
    return XN_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  逆解明细 / 批量明细 / 增量预览解
// ═══════════════════════════════════════════════════════════════════════════

/// 逆运动学求解（含明细：锁死掩码、奇异距离、分支与等效替换）。
extern "C" XnStatus XnIk_SolveDetail(XnHandle mach, const XnVec3* tip, const XnAxis* axis,
                                    const XnIkOpts* opts, XnIkSolveDetail* res)
{
    if (tip == nullptr || axis == nullptr || res == nullptr) {
        return XN_BAD_PARAM;
    }
    if (res->structSize != static_cast<int32_t>(sizeof(XnIkSolveDetail))) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }
    // **D-94 / D-88：IK 选项的浮点入参须有限**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么**——`tolDeg` 是**校核容差**：`+Inf` 让"刀轴夹角 <= 容差"恒成立
    // ⇒ **FK 往返校核被架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀风险）；
    // `NaN` 与任何值的比较恒为 false ⇒ 容差被**静默换成默认 0.01** ⇒ 调用方
    // 要求的容差根本没生效。`work` 帧的 NaN 则让 `EffectiveWcs` 的
    // `LenSq(f.z) > kTiny` 恒假 ⇒ 调用方的工件系被**静默丢弃**、改用机床默认
    // 系 ⇒ 刀位整体错位（写出的 G54 与实际不符）。
    //
    // **只报错、绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动修正"）；
    // 校验在**任何落笔之前** ⇒ 失败路径**不改写调用方出参**；合法入参逐位不变。
    // **次序**：非有限校验先于句柄校验（参数合法性优先）——两个守卫的判据与
    // 错误码各自不变，只在"入参与句柄同时非法"时决定谁先报。
    if (!xn_ik::OptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    // **D-88 / D-94：刀尖与刀轴的**三分量**须有限**（NaN / ±Inf ⇒ 参数值非法
    // ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么必须判**——`tip` / `axis` 经 `ApplyPoint` / `ApplyAxis` 进入
    // 坐标变换，再进入 FK 与"夹角 <= 容差"的一致性校核：
    // ① `NaN` 与任何值的比较恒为 false ⇒ `axisErr > tol` 恒不成立 ⇒ **FK 往返
    //    校核被架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀风险）；`tip` 的 NaN
    //    还会让解出的**关节角本身是 NaN** ⇒ **NaN 进 NC**（NC 只写角度 ⇒ 该
    //    跳变在程序里不可见 ⇒ 现场表现为莫名抖动甚至撞刀）。
    // ② `+Inf` 让同一比较恒真 ⇒ 校核同样被架空。
    // **为什么报 `XN_BAD_PARAM` 而不是别的**——非有限是"**参数值非法**"（D-88
    // 口径），不是"数学上退化"（D-102 ①：既有错误码一律不动，本条是**新增**的
    // 非有限拒绝 ⇒ 统一报 `XN_BAD_PARAM`）。
    // **处置**——只报错、**绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动
    // 修正"）；校验在**任何落笔之前** ⇒ 失败路径**不改写调用方出参**（`res`
    // 保持调用方原值，哨兵 0x5A5A5A5A 实测未被改写）；合法入参逐位不变。
    if (!xn_ik::Vec3Finite(*tip) || !xn_ik::Vec3Finite(*axis)) {
        return XN_BAD_PARAM;
    }
    XnMachine machInfo;
    XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;
    }
    const XnKinChain& chain = machInfo.chain;
    // **D-94：`prev[]` 的被读槽位须有限**（理由见 `PrevFinite`）。
    if (!xn_ik::PrevFinite(opts, chain.nJoints)) {
        return XN_BAD_PARAM;
    }
    const double tol = (opts != nullptr && opts->tolDeg > 0.0) ? opts->tolDeg : 0.01;

    // 工件系 → 机床系（ADR-5：刀轨存工件系，机床系由变换得出）
    const XnWcs wcs = xn_ik::EffectiveWcs(machInfo, opts);
    XnIkXf xf;
    xn_ik::ComposeXf(chain, wcs, &xf);
    XnVec3 pMach;
    XnAxis aMach;
    xn_ik::ApplyPoint(xf, *tip, &pMach);
    xn_ik::ApplyAxis(xf, *axis, &aMach);

    // 三轴机的刀轴是**机床属性**不是刀路属性：不匹配即无解（ADR-5 的直接体现）
    if (sEnumRaw(chain.kin) == XN_KIN_3AXIS) {   // **按位取值**（不读枚举值）
        double zero[6] = { 0, 0, 0, 0, 0, 0 };
        XnAxis chainAxis;
        xn_ik::FkChain(chain, zero, nullptr, &chainAxis);
        if (xn_ik::AxisAngleDeg(chainAxis, aMach) > tol) {
            return XN_MACH_LIMIT;                  // 无解（`status` 见批量明细）
        }
    }

    xn_ik::MoveRec rec;
    st = xn_ik::SolveOne(mach, chain, aMach, pMach, opts, &rec);
    if (st != XN_OK) {
        return st;                                 // 失败路径不改写调用方出参
    }

    res->status = rec.status;
    res->cause = (rec.lockedMask != 0) ? XN_SING_AXIS_COLLINEAR : XN_SING_NONE;
    res->nJoints = rec.nJoints;
    res->nCandidates = rec.nCandidates;
    res->branchSel = rec.branchSel;
    res->lockedMask = rec.lockedMask;
    res->pad0 = 0;
    for (int32_t j = 0; j < 6; ++j) {
        res->joints[j] = rec.joints[j];
    }
    res->axisErr = rec.axisErr;
    res->singDist = rec.singDist;
    res->turnCost = rec.turnCost;
    res->swapRot = 0.0;
    return XN_OK;
}

/// 批量求解整条刀路（含明细统计；就地回填 Move 的 A/B/C）。
extern "C" XnStatus XnIk_SolvePathDetail(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                                        XnIkPathStat* stat)
{
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    if (stat != nullptr && stat->structSize != static_cast<int32_t>(sizeof(XnIkPathStat))) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }
    // **D-94 / D-88：浮点入参须有限**（理由见 `XnIk_SolveDetail` 处的注释）。
    // 校验在 `SolvePathCore` **之前** ⇒ 批量解算**不就地回填**任何 Move，
    // 失败路径**不改写调用方出参**（`stat` 保持调用方原值）。
    if (!xn_ik::OptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    XnIkPathStat local;
    local.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    if (stat == nullptr) {
        stat = &local;
    }
    // ⚠️ `nBad > 0` 时返回 `XN_MACH_LIMIT`，但**统计照写**：统计正是本次
    // 批量解算的交付物（"哪些刀位坏了"），此处不适用"失败不得写出参"。
    return xn_ik::SolvePathCore(mach, tp, opts, nullptr, 0, stat);
}

/// 增量求解（伪逆投影）：**仅供交互预览**，不得用于门禁基线。
extern "C" XnStatus XnIk_SolveIncremental(XnHandle mach, const XnVec3* tip, const XnAxis* axis,
                                         const XnIkOpts* opts, XnIkSolveDetail* res)
{
    if (tip == nullptr || axis == nullptr || res == nullptr) {
        return XN_BAD_PARAM;
    }
    if (res->structSize != static_cast<int32_t>(sizeof(XnIkSolveDetail))) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }
    // **D-94 / D-88：浮点入参须有限**（理由见 `XnIk_SolveDetail` 处的注释）。
    // 本入口是**增量预览**（伪逆投影），其残差校核同样以 `tolDeg` 为门槛 ⇒
    // `+Inf` 会把校核架空；`NaN` 会让校核恒假（比较恒不成立）⇒ 回落直解。
    if (!xn_ik::OptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    // **D-88 / D-94：刀尖与刀轴的**三分量**须有限**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    // 理由见 `XnIk_SolveDetail` 处的同款注释（逐分量判、只报错不修正、置于任何
    // 落笔之前 ⇒ 失败路径不改写调用方出参）。
    // ⚠️ 本入口的危害**最重**：改前 `tip` 含 NaN 时返回 `XN_OK` 且
    // `res->joints[2..4]` 是 **NaN**（**报成功却写出 NaN 关节角** ⇒ NaN 进 NC）。
    if (!xn_ik::Vec3Finite(*tip) || !xn_ik::Vec3Finite(*axis)) {
        return XN_BAD_PARAM;
    }
    XnMachine machInfo;
    XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;
    }
    const XnKinChain& chain = machInfo.chain;
    // **D-94：`prev[]` 的被读槽位须有限**（理由见 `PrevFinite`）。
    if (!xn_ik::PrevFinite(opts, chain.nJoints)) {
        return XN_BAD_PARAM;
    }
    const double tol = (opts != nullptr && opts->tolDeg > 0.0) ? opts->tolDeg : 0.01;

    const XnWcs wcs = xn_ik::EffectiveWcs(machInfo, opts);
    XnIkXf xf;
    xn_ik::ComposeXf(chain, wcs, &xf);
    XnVec3 pMach;
    XnAxis aMach;
    xn_ik::ApplyPoint(xf, *tip, &pMach);
    xn_ik::ApplyAxis(xf, *axis, &aMach);

    int32_t ridx[3] = { -1, -1, -1 };
    const int32_t nRot = xn_ik::RotJointIdx(chain, ridx);
    if (nRot == 0) {
        // 无旋转关节 ⇒ 增量解退化为直接解
        return XnIk_SolveDetail(mach, tip, axis, opts, res);
    }

    // 当前位形（`opts->prev` 承载上一刀位的关节角；长度不符时按全 0 处理）
    double joints[6] = { 0, 0, 0, 0, 0, 0 };
    if (opts != nullptr && opts->nPrev == chain.nJoints) {
        for (int32_t j = 0; j < 6; ++j) {
            joints[j] = opts->prev[j];
        }
    }
    XnAxis curAxis;
    xn_ik::FkChain(chain, joints, nullptr, &curAxis);

    // 残余旋转：由当前刀轴转到目标刀轴的最小旋转，取其旋转向量 ω
    XnVec3 cr = xn_ik::Cross(curAxis, aMach);
    const double crLen = std::sqrt(xn_ik::LenSq(cr));
    const double cosA = xn_ik::Dot(curAxis, aMach);
    const double ang = std::atan2(crLen, cosA);
    XnVec3 omega{ 0.0, 0.0, 0.0 };
    if (crLen > 1e-12) {
        omega = xn_ik::Scale(cr, ang / crLen);
    }

    // 伪逆 A⁺ = (AᵀA + λI)⁻¹·Aᵀ（固定 λ ⇒ 逐位可复现；见文末缺口 ⑥）
    //
    // **W205 / D-ω1：`Aᵀ` 不可省**——`A` 是 **3 × nRot**（第 k 列 = 第 k 根旋转
    // 轴的单位方向），故 `Aᵀω` 才是"ω 在**关节基**下的坐标"。改前实现算的是
    // `(AᵀA+λI)⁻¹·ω`（**漏乘 `Aᵀ`**）⇒ 把 ω 的**笛卡尔分量**当成**关节坐标**
    // ⇒ 增量被投到**错误的关节**（W202 实测：目标绕 joint1（X 轴）转 δ，实测
    // 增量落在 joint0（Y 轴）上、`appliedJ1 = 0`）。**本块与上面的注释此前是
    // 自相矛盾的**（注释写的是 `A⁺ = (AᵀA+λI)⁻¹·Aᵀ`，代码少乘 `Aᵀ`）。
    constexpr double kLambda = 1e-9;
    double ata[3][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };
    for (int32_t i = 0; i < nRot; ++i) {
        for (int32_t j = 0; j < nRot; ++j) {
            ata[i][j] = xn_ik::Dot(chain.joints[ridx[i]].dir, chain.joints[ridx[j]].dir);
        }
        ata[i][i] += kLambda;
    }
    double ataInv[3][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };
    for (int32_t i = 0; i < nRot; ++i) {
        double unit[3] = { 0.0, 0.0, 0.0 };
        unit[i] = 1.0;
        double col[3] = { 0.0, 0.0, 0.0 };
        if (!sSolveN(ata, nRot, unit, col)) {
            return XN_MATH_NO_CONVERGE;
        }
        for (int32_t r = 0; r < 3; ++r) {
            ataInv[i][r] = col[r];
        }
    }
    // `Aᵀω`：ω 的**关节基坐标**（弧度）。`A` 的第 k 列 = 第 k 根旋转轴的方向。
    double atw[3] = { 0.0, 0.0, 0.0 };
    for (int32_t k = 0; k < nRot; ++k) {
        atw[k] = xn_ik::Dot(chain.joints[ridx[k]].dir, omega);
    }
    // `dq = A⁺·ω = (AᵀA + λI)⁻¹·(Aᵀω)`（**弧度**；`A⁺` 无量纲 ⇒ `dq` 随 ω 同量纲）。
    double dq[3] = { 0.0, 0.0, 0.0 };
    for (int32_t i = 0; i < nRot; ++i) {
        double s = 0.0;
        for (int32_t k = 0; k < nRot; ++k) {
            s += ataInv[i][k] * atw[k];
        }
        dq[i] = s;
    }
    // **W205 / D-ω2：弧度 → 度**。关节角单位是**度**（`FkChain` 内部才换算成
    // 弧度：`MatRotAxis(rr, jt.dir, DegToRad(q))`）⇒ 改前把**弧度当度**加
    // ⇒ 增量小了 **57.29578 倍**（＝ 180/π；W202 实测比值 57.29578）⇒ 与
    // D-ω1 合起来 ⇒ 旋转步**几乎不产生任何效果**（报出的刀轴误差 ≈ 完整残余）
    // ⇒ 真实运动下 200/200 全部回退到直接解。**同类先例**：《09 篇》§4.6 的
    // MIXED 闭式解曾有**同型**缺陷（"θ 是弧度却按度用"，W184 已修规范）。
    for (int32_t i = 0; i < nRot; ++i) {
        joints[ridx[i]] += xn_ik::RadToDeg(dq[i]);
    }

    // 残差校核：未过则**回退到直接解**兜底
    XnAxis incAxis;
    xn_ik::FkChain(chain, joints, nullptr, &incAxis);
    if (xn_ik::AxisAngleDeg(incAxis, aMach) > tol) {
        return XnIk_SolveDetail(mach, tip, axis, opts, res);
    }

    // 平移步（与直接解同一条线性解）
    XnIkLinCtx lc;
    lc.structSize = static_cast<int32_t>(sizeof(XnIkLinCtx));
    lc.nLin = 0;
    lc.nRot = nRot;
    lc.pad0 = 0;
    lc.chain = &chain;
    int32_t lidx[3] = { -1, -1, -1 };
    lc.nLin = xn_ik::LinJointIdx(chain, lidx);
    for (int32_t i = 0; i < 3; ++i) {
        lc.rotAngle[i] = (i < nRot) ? joints[ridx[i]] : 0.0;
        lc.value[i] = 0.0;
    }
    lc.target = pMach;
    if (XnIk_LinSolve(&lc) != XN_OK) {
        return XN_MATH_NO_CONVERGE;
    }
    for (int32_t i = 0; i < lc.nLin && i < 3; ++i) {
        joints[lidx[i]] = lc.value[i];
    }

    // **W205 / D-ω3：关节空间限位校核（**不裁剪**）**——与主路径
    // `CollectCandidates` 的**第 ③ 步同源**（同一入口 `XnMachine_CheckJoint`、
    // 同一判据「关节值 ∈ [minT, maxT] ∩ 机床行程」）。
    //
    // **为什么必须补（回归契约，不是加严）**：公共头 `Inverse.h:65-68` 的
    // **不变量**段写着「**超限解一律报错而不裁剪**」，而本入口改前**完全不校
    // 行程** ⇒ 实测（W202 P4）目标刀尖 X = 900 mm（该关节限 ±500）时本入口
    // 返回 **`XN_OK`** 且 `joints[2] = 900.000000` ⇒ **报成功却给出机床执行
    // 不了的关节值**（撞软限位 / 现场报警）⇒ 直接违反本头自己的不变量。
    //
    // **处置**：超限 ⇒ **回退 `XnIk_SolveDetail`**（与本入口既有的"残差超差
    // ⇒ 回退"同构）⇒ 该入口自带同一道限位校核 ⇒ 真正不可达时返回**既有错误码
    // `XN_MACH_LIMIT`**（与主路径同输入同错误码）⇒ **不产生新的失败模式**、
    // **不新增错误码**、**零 ABI**（未动任何公共头）。
    // **不裁剪**：超限解**绝不**被夹到边界（裁剪 ⇒ 实际过切；见文件头「不裁剪
    // 超限解」段）。
    //
    // **次序**：放在**平移步之后**（此刻最终关节向量才完整：旋转关节 = 上一刀位
    // + 增量，平移关节 = 线性解）⇒ 校的是**将要写出的那组关节角**；且在**写
    // `res` 之前** ⇒ 失败路径**不改写调用方出参**（两段式失败契约）。
    {
        int32_t bad = -1;
        if (XnMachine_CheckJoint(mach, joints, chain.nJoints, &bad) != XN_OK) {
            return XnIk_SolveDetail(mach, tip, axis, opts, res);
        }
    }

    XnVec3 tipMach;
    XnAxis axisMach;
    xn_ik::FkChain(chain, joints, &tipMach, &axisMach);
    res->status = XN_IK_OK;
    res->cause = XN_SING_NONE;
    res->nJoints = chain.nJoints;
    res->nCandidates = 1;
    res->branchSel = 0;
    res->lockedMask = 0;
    res->pad0 = 0;
    for (int32_t j = 0; j < 6; ++j) {
        res->joints[j] = joints[j];
    }
    res->axisErr = xn_ik::AxisAngleDeg(axisMach, aMach);
    res->singDist = xn_ik::SingularDistanceDeg(chain, axisMach, nullptr);
    res->turnCost = 0.0;
    res->swapRot = 0.0;
    return XN_OK;
}

